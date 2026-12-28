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

#include "NearMove.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>
#include <utility>

#include "JumpCrossing.h"

namespace Acore::NearMove
{
namespace
{
constexpr float NOWHERE = std::numeric_limits<float>::infinity();
// Of a walk that counts as the straight line
constexpr float LINE_SLACK = 0.1f;

struct Candidate
{
    JumpArc::Question takeoff;
    JumpArc::Answer arc;
    float yards = 0.0f;  // walked and flown up to the landing, in yards of walking
};

float Across(Point const& from, Point const& to) { return std::hypot(to.x - from.x, to.y - from.y); }

class Chooser
{
public:
    Chooser(Question const& question, Floor& floor, JumpArc::CollisionProbe const& probe,
            JumpArc::FloorPlaces const& places)
        : _question(question), _floor(floor), _probe(probe), _places(places)
    {
    }

    Answer Choose()
    {
        if (!(_question.way ? WeighWay(*_question.way) : WeighWalk()))
            return _answer;

        JumpArc::Question const& body = _question.body;
        float const ahead = Across(body.from, _question.goal) > LINE_SLACK
                                ? std::atan2(_question.goal.y - body.from.y, _question.goal.x - body.from.x)
                                : body.angle;
        Try(ahead);
        for (int side = 1; side <= DIRECTIONS_PER_SIDE; ++side)
        {
            Try(ahead + DIRECTION_STEP * static_cast<float>(side));
            Try(ahead - DIRECTION_STEP * static_cast<float>(side));
        }

        TakeFastest();
        return std::move(_answer);
    }

private:
    // False: the answer stands without an arc
    bool WeighWalk()
    {
        JumpArc::Question const& body = _question.body;
        _walk = _floor.WalkToGoal();
        if (_walk.found)
        {
            _answer.kind = Kind::Walk;
            _answer.seconds = _walk.cost / body.speed;
            if (_walk.yards <= Across(body.from, _walk.end) + LINE_SLACK)
                return false;
        }

        _most = (_walk.found ? _walk.cost : NO_WALK_REACH) - _question.price;
        if (!MayHelp(0.0f, body.from))
            return false;

        _cutOff = !_walk.found && !(_walk.polygon && _floor.ReachesMainFloor(_walk.polygon));
        return true;
    }

    // The same at a connection's take-off, by what the way over it costs
    bool WeighWay(float way)
    {
        JumpArc::Question const& body = _question.body;
        bool const crosses = way < NOWHERE;
        if (crosses)
        {
            _answer.kind = Kind::Walk;
            _answer.seconds = way / body.speed;
        }

        _most = (crosses ? way : NO_WALK_REACH) - _question.price;
        if (!MayHelp(0.0f, body.from))
            return false;

        // The mesh leads every way over the connection, one that nothing crosses too. Whatever has such a way and lies
        // on this side is no nearer to the goal than the take-off, so only a landing that is nearer counts.
        _walk = _floor.WalkToGoal();
        _restMost = _walk.cost - TAKEOFF_STEP;
        return _walk.found && _restMost > 0.0f;
    }

    // Whether a jump from there can be faster than the walk: in the air the unit is no faster than on the ground.
    bool MayHelp(float walked, Point const& from) const
    {
        return walked + std::max(0.0f, Across(from, _question.goal) - _question.goalRadius) < _most;
    }

    void Try(float angle)
    {
        Line const line = _question.way ? Line{0.0f, _question.body.from, true} : _floor.LineFrom(angle, LINE_LENGTH);
        if (!line.stopped)
            return;

        JumpArc::Question const& body = _question.body;
        // The walk to the edge goes on from the line's end, so farther back a run-off is the same.
        if (MayHelp(line.yards, line.end))
            AskArc(TakeoffAt(body, angle, line.yards, line.end.z, _probe), angle, line.yards, JumpArc::Takeoff::RunOff);

        // Back from the end up to the first jump that lands where the unit wants to go: from farther back it only lands
        // shorter.
        for (float back = 0.0f; back <= TAKEOFFS_BEFORE; back += TAKEOFF_STEP)
        {
            std::optional<float> const beyond = JumpFrom(line, angle, back);
            if (beyond && *beyond > TAKEOFF_STEP && back < line.yards)
                JumpNearer(line, angle, back, *beyond);

            if (beyond || back >= line.yards)
                return;
        }
    }

    // A jump flies over the goal: from so much farther back it lands at it. Where that fails (it no longer clears the
    // edge), halves the way to the farthest take-off that does not.
    void JumpNearer(Line const& line, float angle, float back, float beyond)
    {
        float farther = std::min(line.yards, back + beyond);
        if (JumpFrom(line, angle, farther))
            return;

        while (farther - back > TAKEOFF_STEP)
        {
            float const middle = (back + farther) * 0.5f;
            (JumpFrom(line, angle, middle) ? back : farther) = middle;
        }
    }

    std::optional<float> JumpFrom(Line const& line, float angle, float back)
    {
        float const walked = std::max(0.0f, line.yards - back);
        Point const onMesh = back > 0.0f && walked > 0.0f ? _floor.LineFrom(angle, walked).end : line.end;
        Point const from = TakeoffAt(_question.body, angle, walked, onMesh.z, _probe);
        return MayHelp(walked, from) ? AskArc(from, angle, walked, JumpArc::Takeoff::Jump) : std::nullopt;
    }

    // Notes the arc when its landing counts, and answers how far beyond the goal that lies along the arc.
    std::optional<float> AskArc(Point const& from, float angle, float walked, JumpArc::Takeoff how)
    {
        Candidate candidate;
        candidate.takeoff = _question.body;
        candidate.takeoff.from = from;
        candidate.takeoff.angle = angle;
        candidate.takeoff.how = how;
        candidate.takeoff.walk = _walk.polygon ? JumpArc::Question().walk : OFF_FLOOR_WALK;
        candidate.takeoff.forced = false;
        candidate.takeoff.stopAtContact = true;
        candidate.takeoff.damageLimit = _question.damageOfHealth * _question.health;
        candidate.arc = JumpArc::Ask(candidate.takeoff, _probe, _places);
        ++_answer.arcs;
        if (candidate.arc.block != JumpArc::Block::None || !Counts(candidate.arc.polygon))
            return {};

        Point const landing = candidate.arc.arc.landing;
        Point const at = _floor.OnPolygon(candidate.arc.polygon, landing);
        if (!LandsOn(candidate.arc, at))
            return {};

        candidate.yards = walked + YardsOf(candidate.arc.arc, candidate.takeoff.speed);
        _landings.push_back({candidate.arc.polygon, at});
        _candidates.push_back(std::move(candidate));
        return (landing.x - _question.goal.x) * std::cos(angle) + (landing.y - _question.goal.y) * std::sin(angle) -
               _question.goalRadius;
    }

    // Whether the unit wants to land there: the goal is walked to from it, or a unit cut off from the main floor gets
    // off onto it.
    bool Counts(uint64 polygon) const
    {
        return _floor.ReachesGoal(polygon) || (_cutOff && _floor.ReachesMainFloor(polygon));
    }

    void TakeFastest()
    {
        if (_candidates.empty())
            return;

        float nearest = NOWHERE;
        for (Candidate const& candidate : _candidates)
            nearest = std::min(nearest, candidate.yards);

        ++_answer.searches;
        std::vector<float> const costs = _floor.CostsToGoal(_landings, std::clamp(_most - nearest, 0.0f, _restMost));
        if (Take(costs, _most))
        {
            _answer.reachesGoal = true;
            return;
        }

        // Nothing leads to the goal: off onto the main floor, on the goal's side.
        if (!_cutOff)
            return;

        std::vector<float> lines;
        for (Place const& place : _landings)
            lines.push_back(_floor.ReachesMainFloor(place.polygon) ? Across(place.at, _question.goal) : NOWHERE);

        Take(lines, NOWHERE);
    }

    bool Take(std::vector<float> const& rest, float most)
    {
        std::size_t best = _candidates.size();
        for (std::size_t i = 0; i < _candidates.size(); ++i)
            if (_candidates[i].yards + rest[i] < most)
            {
                most = _candidates[i].yards + rest[i];
                best = i;
            }

        if (best == _candidates.size())
            return false;

        _answer.kind = Kind::Jump;
        _answer.takeoff = _candidates[best].takeoff;
        _answer.arc = std::move(_candidates[best].arc);
        _answer.seconds = most / _question.body.speed;
        return true;
    }

    Question const& _question;
    Floor& _floor;
    JumpArc::CollisionProbe const& _probe;
    JumpArc::FloorPlaces const& _places;
    Walk _walk;
    bool _cutOff = false;       // no walk leads to the goal nor to the main floor
    float _most = 0.0f;         // a jump's way costs less than this, or it is not taken
    float _restMost = NOWHERE;  // and so much at most from its landing on
    std::vector<Candidate> _candidates;
    std::vector<Place> _landings;  // the candidates', in their order
    Answer _answer;
};
}  // namespace

Point TakeoffAt(JumpArc::Question const& body, float angle, float walked, float floorZ,
                JumpArc::CollisionProbe const& probe)
{
    if (walked <= 0.0f)
        return body.from;

    Point from{body.from.x + std::cos(angle) * walked, body.from.y + std::sin(angle) * walked, floorZ};
    float const half = body.collisionHeight * 0.5f;
    float const ground = probe.FloorZ(from.x, from.y, from.z + half, half + JumpArc::FLOOR_SEARCH_MARGIN);
    from.z = (ground > JumpArc::NO_HEIGHT ? ground : from.z) + body.hoverHeight;
    return from;
}

bool LandsOn(JumpArc::Answer const& answer, Point const& on)
{
    Point const& landing = answer.arc.landing;
    float const rise = landing.z - on.z;
    bool const level = answer.arc.outcome == JumpArc::Outcome::Liquid
                           ? rise <= JumpArc::LANDING_ACROSS && rise >= -JumpArc::WATER_LANDING_DEPTH
                           : std::fabs(rise) <= JumpArc::LANDING_HIGH;
    return level && Across(landing, on) <= PLACE_ACROSS;
}

Answer Choose(Question const& question, Floor& floor, JumpArc::CollisionProbe const& probe,
              JumpArc::FloorPlaces const& places)
{
    return Chooser(question, floor, probe, places).Choose();
}
}  // namespace Acore::NearMove
