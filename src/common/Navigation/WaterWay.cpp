/*
 * This file is part of the AzerothCore Project. See AUTHORS file for Copyright information
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT
 * ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
 * FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for
 * more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with this program. If not, see <http://www.gnu.org/licenses/>.
 */

#include "WaterWay.h"
#include "PricedEnds.h"
#include <algorithm>
#include <cmath>
#include <optional>
#include <set>
#include <tuple>
#include <utility>

namespace Acore::WaterWay
{
namespace
{
namespace CP = CornerPath;
using WaterBoxes::Point;

// Where the water is left: how far the floor may lie from the place, in yards. On the map the surface's own polygon is
// straight under it; a door's floor starts where the mesh leaves room for a body. Never over it by more than a cell:
// that is a bridge, a lid or the next floor. The surface's own polygon may lie higher: the place to breathe is the
// middle of the top cell, the water's level may be a yard over it, and the mesh rounds up from there.
constexpr float SURFACE_ACROSS = 2.0f;
constexpr float DOOR_ACROSS = 3.0f;
constexpr float BELOW = 7.0f;
constexpr float ABOVE = 1.0f;
constexpr float SURFACE_ABOVE = 1.5f;
// Of the places on one polygon the nearest in each square of so many yards is enough
constexpr double SQUARE = 8.0;
// How many ways a dive may lose its place to leave the water before the search gives the look up, and from how many
// pieces of floor a way over the surface is tried
constexpr int TRIES = 8;
constexpr std::size_t FLOORS = 4;
// Two places this near on the map are one point of the way
constexpr double SAME_PLACE = 0.05;

double YardsBetween(Point const& a, Point const& b)
{
    return std::hypot(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
}

double MapYards(Point const& a, Point const& b)
{
    return std::hypot(a.X - b.X, a.Y - b.Y);
}

// Detour's axes are the world's y, height, x
Point FromMesh(float const* pos)
{
    return {pos[2], pos[0], pos[1]};
}

// A place where the water can be left, with the floor there
struct Landing
{
    CP::Place Floor;
    Point Exit;
    // Swum to the exit and on to the floor
    double Yards = 0.0;
};

// A way between a place under water and one on floor: the dive as swum from the water, the walk as walked
struct Crossing
{
    Word Is = Word::Blocked;
    Landing At;
    WaterBoxes::Way Dive;
    CP::Answer Walk;
    double Cost = 0.0;
};

class Finder
{
public:
    explicit Finder(Question const& question) : _ask(question)
    {
        _water = *question.Settings.filter;
        _water.setIncludeFlags(static_cast<unsigned short>(_water.getIncludeFlags() & question.Settings.waterFlags));
    }

    Answer Run()
    {
        // Asked first and without a look at the boxes: most ways are dry
        if (!_ask.Start.Under && !_ask.Goal.Under && _ask.Start.Floor.ref && _ask.Goal.Floor.ref)
        {
            if ((_ask.Start.Afloat || _ask.Goal.Afloat) &&
                _ask.Pieces->Apart(_ask.Start.Floor.ref, _ask.Goal.Floor.ref))
            {
                if (_ask.Start.Afloat)
                    OverSurface(true);

                Word const off = _answer.Is;
                if (_ask.Goal.Afloat && off != Word::Found && off != Word::Cut)
                {
                    OverSurface(false);
                    if (_answer.Is == Word::NoWater && off != Word::NoDive)
                        _answer.Is = off;
                }
            }

            return std::move(_answer);
        }

        std::optional<Point> const start = InBox(_ask.Start);
        std::optional<Point> const goal = InBox(_ask.Goal);
        bool const startWet = _ask.Start.Under || !_ask.Start.Floor.ref;
        bool const goalWet = _ask.Goal.Under || !_ask.Goal.Floor.ref;
        if ((startWet && !start) || (goalWet && !goal))
        {
            _answer.Is = Word::NoWater;
            return std::move(_answer);
        }

        // The way starts where the swimmer is
        double const startLimit = _ask.StartLimit - (startWet ? YardsBetween(_ask.Start.At, *start) : 0.0);
        if (startWet && goalWet)
            Both(*start, *goal, startLimit);
        else
        {
            CP::Place const& floor = startWet ? _ask.Goal.Floor : _ask.Start.Floor;
            Point const& wet = startWet ? *start : *goal;
            Crossing const found = Cross(floor, wet, startWet ? startLimit : _ask.GoalLimit, startWet);
            _answer.Is = found.Is;
            if (found.Is == Word::Found && startWet)
            {
                AddDive(found.At, found.Dive, true, &_ask.Start.At);
                AddWalk(found.Walk);
            }
            else if (found.Is == Word::Found)
            {
                AddWalk(found.Walk);
                AddDive(found.At, found.Dive, false, nullptr);
            }
        }

        return std::move(_answer);
    }

private:
    std::optional<Point> InBox(End const& end) const
    {
        if (!_ask.Water || (!end.Under && end.Floor.ref))
            return std::nullopt;

        return _ask.Water->BoxAt(end.At) != WaterBoxes::NONE ? end.At : _ask.Water->Near(end.At, BOX_REACH);
    }

    // The shorter of the ways there and back: neither is always the shortest (Water::Between)
    WaterBoxes::Way Swim(Point const& from, Point const& to, double limit) const
    {
        WaterBoxes::Way way = _ask.Water->Between(from, to, limit);
        bool const found = way.Is == WaterBoxes::Answer::Found;
        if ((found && !way.Opened) || (!found && way.Is != WaterBoxes::Answer::Deep))
            return way;

        WaterBoxes::Way back = _ask.Water->Between(to, from, limit);
        if (back.Is != WaterBoxes::Answer::Found || (found && way.Yards <= back.Yards))
            return way;

        std::reverse(back.Points.begin(), back.Points.end());
        return back;
    }

    // The floor where the water is left there
    std::optional<CP::Place> FloorAt(WaterBoxes::Exit const& exit)
    {
        ++_answer.Places;
        bool const door = exit.Door != WaterBoxes::NONE;
        Point const& at = door ? _ask.Water->GetDoors()[exit.Door].Room : exit.Place;
        float const height = static_cast<float>(at.Z);
        // From the middle of what a door's floor may lie in: the nearest one over it is often another room's
        float const point[3] = {static_cast<float>(at.Y), door ? height - (BELOW - ABOVE) / 2.0f : height,
            static_cast<float>(at.X)};
        float const across = door ? DOOR_ACROSS : SURFACE_ACROSS;
        float const extents[3] = {across, door ? (BELOW + ABOVE) / 2.0f : BELOW, across};
        CP::Place place;
        auto const look = [&](dtQueryFilter const& filter, float above)
        {
            place.ref = CP::NearestPlace(*_ask.Query, point, extents, filter, place.pos);
            return place.ref && place.pos[1] <= height + above;
        };
        // Up: the surface, not a pier beside it. Where the water is shallow the mesh has the ground there instead.
        if ((!door && look(_water, SURFACE_ABOVE)) || look(*_ask.Settings.filter, ABOVE))
            return place;

        return std::nullopt;
    }

    // Whether the floor search could lead between the two at all, in the walk's direction
    bool Apart(dtPolyRef floor, dtPolyRef landing, bool fromWater) const
    {
        return fromWater ? _ask.Pieces->Apart(landing, floor) : _ask.Pieces->Apart(floor, landing);
    }

    // Where the water is left within the limit. floor: only what is joined to it; 0 for all.
    std::vector<Landing> LandingsOf(Point const& wet, double limit, dtPolyRef floor, bool fromWater)
    {
        std::vector<Landing> landings;
        std::set<std::tuple<dtPolyRef, int, int>> taken;
        for (WaterBoxes::Exit const& exit : _ask.Water->Exits(wet, limit))
        {
            std::optional<CP::Place> const place = FloorAt(exit);
            if (!place || (floor && Apart(floor, place->ref, fromWater)))
                continue;

            double const yards = exit.Yards + YardsBetween(exit.Place, FromMesh(place->pos));
            std::tuple const square{place->ref, static_cast<int>(std::floor(place->pos[0] / SQUARE)),
                static_cast<int>(std::floor(place->pos[2] / SQUARE))};
            if (yards <= limit && taken.insert(square).second)
                landings.push_back({*place, exit.Place, yards});
        }

        return landings;
    }

    // How far to look for places to leave the water, in turn
    static std::vector<double> Looks(double limit)
    {
        limit = std::min(limit, PricedEnds::FARTHEST);
        std::vector<double> looks;
        for (double const look : FIRST_LOOKS)
            if (look < limit)
                looks.push_back(look);

        if (limit > 0.0)
            looks.push_back(limit);

        return looks;
    }

    // The cheapest way between a place on floor and one in a box, within the limit under water
    Crossing Cross(CP::Place const& floor, Point const& wet, double limit, bool fromWater)
    {
        Crossing best;
        bool tooLong = false;
        std::optional<bool> joined;
        double const apart = MapYards(FromMesh(floor.pos), wet);
        for (double const look : Looks(limit))
        {
            if (Word const word = Try(best, floor, wet, look, fromWater); word == Word::Cut && best.Is != Word::Found)
            {
                best.Is = Word::Cut;
                return best;
            }
            else
                tooLong = tooLong || word == Word::TooLong;

            // A place farther off costs its own swim, more than the look, and the walk from there
            double const least = apart + (SWIM_PRICE - 1.0) * look;
            if (best.Is == Word::Found && best.Cost <= CHEAP_ENOUGH * least)
                break;

            // Before a wider look: is there anything to find? Where nothing is, this is the cheaper question
            if (best.Is != Word::Found && !tooLong && !joined)
                joined = OutOf(wet, floor.ref, fromWater);

            if (joined && !*joined)
                break;
        }

        if (best.Is != Word::Found)
            best.Is = tooLong ? Word::TooLong
                : joined.value_or(false) || (!joined && OutOf(wet, floor.ref, fromWater)) ? Word::Deep : Word::Blocked;

        return best;
    }

    // One look of Cross: puts the way it finds in best when it is cheaper
    Word Try(Crossing& best, CP::Place const& floor, Point const& wet, double limit, bool fromWater)
    {
        std::vector<Landing> landings = LandingsOf(wet, limit, floor.ref, fromWater);
        CP::Settings settings = _ask.Settings;
        settings.backwards = fromWater;
        // Only a cheaper way than the one there is
        if (best.Is == Word::Found)
            settings.maxCost = settings.maxCost > 0.0 ? std::min(settings.maxCost, best.Cost) : best.Cost;

        CP::Region region;
        region.centre[0] = static_cast<float>(wet.Y);
        region.centre[1] = static_cast<float>(wet.Z);
        region.centre[2] = static_cast<float>(wet.X);
        PricedEnds::Fit fit;
        std::erase_if(landings, [&](Landing const& landing)
        {
            float const* at = landing.Floor.pos;
            return !fit.Take(double(at[0]) - region.centre[0], double(at[2]) - region.centre[2],
                double(at[1]) - region.centre[1]);
        });
        region.greatest = fit.Greatest();
        region.below = fit.Below();
        region.above = fit.Above();
        for (Landing const& landing : landings)
            region.points.emplace_back(landing.Floor, SWIM_PRICE * landing.Yards);

        for (int tries = 0; tries < TRIES && !region.points.empty(); ++tries)
        {
            CP::Answer walk = CP::FindRegion(*_ask.Mesh, settings, _ask.Walls, floor, region, _ask.Pieces, _ask.Rims);
            _answer.Nodes += walk.counters.nodesMade;
            std::optional<std::size_t> const chosen = PricedEnds::ChosenPoint(walk, region);
            if (!chosen)
                return walk.status == CP::Status::LIMIT ? Word::Cut
                    : walk.status == CP::Status::TOO_LONG ? Word::TooLong : Word::Blocked;

            Landing const landing = landings[*chosen];
            landings.erase(landings.begin() + *chosen);
            region.points.erase(region.points.begin() + *chosen);
            double const rest = YardsBetween(landing.Exit, FromMesh(landing.Floor.pos));
            WaterBoxes::Way dive = Swim(wet, landing.Exit, limit - rest);
            if (dive.Is != WaterBoxes::Answer::Found)
                continue;

            // Asked backwards the walk's points run against it: the way itself is asked once more, the way it is walked
            if (fromWater)
            {
                walk = CP::FindPath(*_ask.Mesh, _ask.Settings, _ask.Walls, landing.Floor, floor, _ask.Pieces,
                    _ask.Rims);
                _answer.Nodes += walk.counters.nodesMade;
                if (walk.status == CP::Status::LIMIT)
                    return Word::Cut;

                if (walk.status != CP::Status::FOUND)
                    continue;
            }

            double const cost = walk.cost - walk.endPrice + SWIM_PRICE * (dive.Yards + rest);
            if (best.Is != Word::Found || cost < best.Cost)
                best = {Word::Found, landing, std::move(dive), std::move(walk), cost};

            return Word::Found;
        }

        return Word::Blocked;
    }

    // Both ends in boxes: through the water, else over the floor between two dives
    void Both(Point const& start, Point const& goal, double startLimit)
    {
        double const maxCost = _ask.Settings.maxCost;
        auto const tooDear = [maxCost](double cost) { return maxCost > 0.0 && cost > maxCost; };
        WaterBoxes::Way const through = Swim(start, goal, std::min(startLimit, _ask.GoalLimit));
        if (through.Is == WaterBoxes::Answer::Found)
        {
            _answer.Is = Word::Found;
            Leg leg;
            Put(leg, _ask.Start.At);
            for (Point const& place : through.Points)
                Put(leg, place);

            // The two are one place
            if (leg.Swim.size() < 2)
                leg.Swim.push_back(leg.Swim.front());

            Add(std::move(leg));
            if (tooDear(_answer.Cost))
                Refuse(Word::TooLong);

            return;
        }

        bool tooLong = false;
        bool deep = through.Is == WaterBoxes::Answer::Deep;
        std::vector<dtPolyRef> tried;
        for (double const look : Looks(std::max(startLimit, _ask.GoalLimit)))
        {
            std::vector<Landing> landings = LandingsOf(start, std::min(look, startLimit), 0, true);
            std::vector<Landing> const others = LandingsOf(goal, std::min(look, _ask.GoalLimit), 0, false);
            auto const cost = [&goal](Landing const& landing)
            { return SWIM_PRICE * landing.Yards + MapYards(landing.Exit, goal); };
            std::sort(landings.begin(), landings.end(), [&cost](Landing const& a, Landing const& b)
                { return cost(a) < cost(b); });
            for (Landing const& landing : landings)
            {
                // Another place of the same floor leads to the same places
                if (tried.size() >= FLOORS || IsKnown(tried, landing.Floor.ref) ||
                    std::none_of(others.begin(), others.end(), [&](Landing const& other)
                        { return !_ask.Pieces->Apart(landing.Floor.ref, other.Floor.ref); }))
                    continue;

                double const rest = YardsBetween(landing.Exit, FromMesh(landing.Floor.pos));
                WaterBoxes::Way const up = Swim(start, landing.Exit, startLimit - rest);
                if (up.Is != WaterBoxes::Answer::Found)
                    continue;

                tried.push_back(landing.Floor.ref);
                Crossing const down = Cross(landing.Floor, goal, _ask.GoalLimit, false);
                if (down.Is == Word::Cut)
                {
                    _answer.Is = Word::Cut;
                    return;
                }

                bool const dear = down.Is == Word::Found && tooDear(down.Cost + SWIM_PRICE * landing.Yards);
                tooLong = tooLong || dear || down.Is == Word::TooLong;
                deep = deep || down.Is == Word::Deep;
                if (down.Is != Word::Found || dear)
                    continue;

                _answer.Is = Word::Found;
                AddDive(landing, up, true, &_ask.Start.At);
                AddWalk(down.Walk);
                AddDive(down.At, down.Dive, false, nullptr);
                return;
            }
        }

        if (tooLong)
            _answer.Is = Word::TooLong;
        else if (deep)
            _answer.Is = Word::Deep;
        else
        {
            // Not in one piece of water. Does the floor join any place where the two can be left?
            _answer.Is = Word::Blocked;
            std::vector<dtPolyRef> floors;
            for (WaterBoxes::Exit const& exit : _ask.Water->AllExits(_ask.Water->BoxAt(start)))
                if (std::optional<CP::Place> const place = FloorAt(exit); place && !IsKnown(floors, place->ref))
                    floors.push_back(place->ref);

            if (std::any_of(floors.begin(), floors.end(), [&](dtPolyRef floor) { return OutOf(goal, floor, false); }))
                _answer.Is = Word::Deep;
        }
    }

    // Between a surface and a floor that nothing joins to it. leaves: the start is afloat, down into its water and up
    // where the goal is joined; else the goal is, and the way goes the other way round. Such a surface may lie under a
    // rock with no place to breathe, so its water is not asked for its exits there; and more than one water may lie
    // under it, not all with a way on. So places of the surface are looked at in squares round the swimmer, the
    // nearest first.
    void OverSurface(bool leaves)
    {
        _answer.Is = Word::NoWater;
        if (!_ask.Water)
            return;

        CP::Place const& own = leaves ? _ask.Start.Floor : _ask.Goal.Floor;
        Point const middle = FromMesh(own.pos);
        std::vector<std::uint32_t> failed;
        int const rings = static_cast<int>(SURFACE_REACH / SQUARE);
        for (int ring = 0; ring <= rings; ++ring)
            for (int x = -ring; x <= ring; ++x)
                for (int y = -ring; y <= ring; y += std::abs(x) == ring ? 1 : 2 * ring)
                {
                    std::optional<CP::Place> const place = ring ? SurfaceAt({middle.X + x * SQUARE,
                        middle.Y + y * SQUARE, middle.Z}, own, leaves) : own;
                    if (!place)
                        continue;

                    Point const entry = FromMesh(place->pos);
                    std::optional<Point> const wet =
                        _ask.Water->BoxAt(entry) != WaterBoxes::NONE ? entry : _ask.Water->Near(entry, BOX_REACH);
                    if (!wet)
                        continue;

                    std::uint32_t const piece = _ask.Water->GetBoxes()[_ask.Water->BoxAt(*wet)].Piece;
                    if (std::find(failed.begin(), failed.end(), piece) != failed.end())
                        continue;

                    Word const word = OverSurfaceBy(*place, *wet, ring != 0, leaves);
                    if (word == Word::Found || word == Word::Cut)
                    {
                        _answer.Is = word;
                        return;
                    }

                    // Of the refusals the one that says most
                    if (_answer.Is == Word::NoWater || _answer.Is == Word::Blocked)
                        _answer.Is = word;

                    failed.push_back(piece);
                }
    }

    // The swimmer's own surface at a place of the map, or nothing
    std::optional<CP::Place> SurfaceAt(Point const& at, CP::Place const& own, bool leaves) const
    {
        float const point[3] = {static_cast<float>(at.Y), static_cast<float>(at.Z), static_cast<float>(at.X)};
        float const extents[3] = {SURFACE_ACROSS, SURFACE_ACROSS, SURFACE_ACROSS};
        CP::Place place;
        place.ref = CP::NearestPlace(*_ask.Query, point, extents, _water, place.pos);
        if (!place.ref || Apart(own.ref, place.ref, !leaves))
            return std::nullopt;

        return place;
    }

    // By that place of the surface and the water beside it; the legs only when a way is found
    Word OverSurfaceBy(CP::Place const& place, Point const& wet, bool walks, bool leaves)
    {
        CP::Place const& own = leaves ? _ask.Start.Floor : _ask.Goal.Floor;
        CP::Place const& other = leaves ? _ask.Goal.Floor : _ask.Start.Floor;
        // The cheapest question first: does the water join the other end at all?
        if (!OutOf(wet, other.ref, leaves))
            return Word::Blocked;

        CP::Answer walk;
        if (walks)
        {
            walk = CP::FindPath(*_ask.Mesh, _ask.Settings, _ask.Walls, leaves ? own : place, leaves ? place : own,
                _ask.Pieces, _ask.Rims);
            _answer.Nodes += walk.counters.nodesMade;
            if (walk.status != CP::Status::FOUND)
                return walk.status == CP::Status::LIMIT ? Word::Cut
                    : walk.status == CP::Status::TOO_LONG ? Word::TooLong : Word::Blocked;
        }

        Point const entry = FromMesh(place.pos);
        double const aside = YardsBetween(entry, wet);
        Crossing const across = Cross(other, wet, (leaves ? _ask.StartLimit : _ask.GoalLimit) - aside, leaves);
        if (across.Is != Word::Found)
            return across.Is;

        if (_ask.Settings.maxCost > 0.0 && walk.cost + SWIM_PRICE * aside + across.Cost > _ask.Settings.maxCost)
            return Word::TooLong;

        if (leaves && walks)
            AddWalk(walk);

        if (!leaves)
            AddWalk(across.Walk);

        AddDive(across.At, across.Dive, leaves, &entry);
        if (leaves)
            AddWalk(across.Walk);
        else if (walks)
            AddWalk(walk);

        return Word::Found;
    }

    // Whether one of them lies on the polygon's own piece of floor
    bool IsKnown(std::vector<dtPolyRef> const& floors, dtPolyRef ref) const
    {
        return std::any_of(floors.begin(), floors.end(),
            [&](dtPolyRef floor) { return _ask.Pieces->Same(floor, ref); });
    }

    // Whether the water can be left, however far off, at a place that is joined to the floor. A steep start is no floor
    // the pieces know: from there nothing is known to be apart.
    bool OutOf(Point const& wet, dtPolyRef floor, bool fromWater)
    {
        for (WaterBoxes::Exit const& exit : _ask.Water->AllExits(_ask.Water->BoxAt(wet)))
            if (std::optional<CP::Place> const place = FloorAt(exit);
                place && !Apart(floor, place->ref, fromWater))
                return true;

        return false;
    }

    static void Put(Leg& leg, Point const& place)
    {
        if (!leg.Swim.empty())
        {
            double const yards = YardsBetween(leg.Swim.back(), place);
            if (yards < SAME_PLACE)
                return;

            leg.Yards += yards;
        }

        leg.Swim.push_back(place);
    }

    void Add(Leg leg)
    {
        _answer.SwimYards += leg.Yards;
        _answer.Cost += SWIM_PRICE * leg.Yards;
        _answer.Legs.push_back(std::move(leg));
    }

    // The dive between its place in the water and the floor where the water is left; up: it is swum towards the floor.
    // own: the swimmer's place beside that in the water, where the way starts (up) or ends
    void AddDive(Landing const& landing, WaterBoxes::Way const& dive, bool up, Point const* own)
    {
        std::vector<Point> places;
        if (own)
            places.push_back(*own);

        places.insert(places.end(), dive.Points.begin(), dive.Points.end());
        // The water's level lies in the cell over the place to breathe, and the walk goes on from there: one point
        Point const floor = FromMesh(landing.Floor.pos);
        if (places.size() > 1 && MapYards(places.back(), floor) < SAME_PLACE &&
            std::abs(places.back().Z - floor.Z) <= ABOVE)
            places.back().Z = floor.Z;
        else
            places.push_back(floor);

        if (!up)
            std::reverse(places.begin(), places.end());

        Leg leg;
        for (Point const& place : places)
            Put(leg, place);

        // However short, a dive has two ends
        if (leg.Swim.size() < 2)
            leg.Swim.push_back(leg.Swim.front());

        Add(std::move(leg));
    }

    void AddWalk(CP::Answer const& walk)
    {
        Leg leg;
        leg.Walk = walk;
        _answer.WalkYards += walk.mapLength;
        _answer.Cost += walk.cost - walk.endPrice;
        _answer.Legs.push_back(std::move(leg));
    }

    void Refuse(Word word)
    {
        std::uint64_t const nodes = _answer.Nodes;
        std::uint32_t const places = _answer.Places;
        _answer = {};
        _answer.Is = word;
        _answer.Nodes = nodes;
        _answer.Places = places;
    }

    Question const& _ask;
    // The settings' floor where it is water
    dtQueryFilter _water;
    Answer _answer;
};
}

Answer Find(Question const& question)
{
    return Finder(question).Run();
}

void Step(Answer& answer, double yards)
{
    for (Leg& leg : answer.Legs)
    {
        if (!leg.IsDive())
            continue;

        std::vector<Point> places{leg.Swim.front()};
        for (Point const& to : std::span(leg.Swim).subspan(1))
        {
            Point const from = places.back();
            int const steps = std::max(1, static_cast<int>(std::ceil(YardsBetween(from, to) / yards)));
            for (int step = 1; step < steps; ++step)
            {
                double const t = double(step) / steps;
                places.push_back({std::lerp(from.X, to.X, t), std::lerp(from.Y, to.Y, t), std::lerp(from.Z, to.Z, t)});
            }

            places.push_back(to);
        }

        leg.Swim = std::move(places);
    }
}
}
