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

#ifndef ACORE_WATERWAY_H
#define ACORE_WATERWAY_H

#include "CornerPath.h"
#include "PathStretches.h"
#include "WaterBoxes.h"
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

// The way of a swimmer with an end under water: a dive through the water boxes, joined to a corner search over the
// floor at a place where the water can be left (water movement WM7b). On the mesh the top of deep water is floor, so
// every way over the water is the corner search's; what the mesh has no way for is below. Detour, CornerPath and the
// standard library only: the selftest compiles it without the core (tests/corner-path-selftest.cpp).
//
// What is asked:
//   - One end under water: every place where its water can be left within the limit is an end of one region search,
//     priced with its yards of swimming (Water::Exits, CornerPath::FindRegion). So the way comes up, or goes down,
//     where the walk and the swim together are cheapest.
//   - Both ends: through the boxes when the limits allow it, else up, over the floor, and down again.
//   - An end afloat on a piece of surface that no floor joins to the other end: over that surface to its water, through
//     it and out where the other end's floor is joined; or the other way round.
//   - Else, with no end under water: nothing, Word::NoDive. A way from floor to floor through a flooded tunnel is asked
//     as two, by way of a place in the tunnel.
// A dry room under water is floor: its door is a place to leave the water like any other.
namespace Acore::WaterWay
{
// Yards on the floor that a yard of swimming under water weighs: the swim is slower than the run
inline constexpr double SWIM_PRICE = 1.5;
// How far from the nearest box a place under water may lie, in yards. The hub's builder keeps the water within as many
// yards of every place it knows of (water-merge.js, REACH).
inline constexpr double BOX_REACH = 5.0;
// How far from an end on a closed surface its water is looked for: the boxes leave out the water that leads nowhere
inline constexpr double SURFACE_REACH = 80.0;
// Places to leave the water are looked for within so many yards first, then within all of the limit: in open water
// their number grows with the square. A wider look follows when the one before found no way, or one that costs more
// than CHEAP_ENOUGH times the least that a place farther off could cost.
inline constexpr double FIRST_LOOKS[] = {60.0, 150.0};
inline constexpr double CHEAP_ENOUGH = 2.0;

struct End
{
    WaterBoxes::Point At;
    // The head is under water there (Unit::IsUnderWater), whatever floor lies below
    bool Under = false;
    // Else its place on the floor. Without one (ref 0) it is taken to be in the water when a box is near: the open
    // sea has no mesh everywhere.
    CornerPath::Place Floor;
    // Not under water, but at the surface of water to swim in, with its Floor
    bool Afloat = false;
};

struct Question
{
    dtNavMesh const* Mesh = nullptr;
    dtNavMeshQuery const* Query = nullptr;
    // As the corner search is asked for a way from floor to floor; maxCost bounds the whole way's Cost
    CornerPath::Settings Settings;
    CornerPath::Walls Walls;
    // Required: the settings' floor
    CornerPath::Pieces const* Pieces = nullptr;
    CornerPath::Rims const* Rims = nullptr;
    // Null: a map without boxes
    WaterBoxes::Water const* Water = nullptr;
    End Start;
    End Goal;
    // Yards that may be swum under water in one breath: from the start, and to the goal after breathing. A way that
    // never comes up between keeps to both.
    double StartLimit = 0.0;
    double GoalLimit = 0.0;
};

// PathGenerator.h declares it without this header: 0 is a path that asked nothing here
enum class Word : std::uint8_t
{
    NoDive,   // neither end is under water, nor afloat apart from the other: not a question here
    Found,
    NoWater,  // an end is in water that has no boxes, or in neither water nor on floor
    Blocked,  // the boxes, and the floor where the water can be left, do not join the two
    Deep,     // they do, but no way was found within the limits
    TooLong,  // a way there is, but it costs more than Settings::maxCost
    Cut       // a corner search gave up at Settings::maxNodes: nothing is known
};

// Whether the search knew the water and gave no way: a question that is not asked again at once
constexpr bool IsRefusal(Word word)
{
    return word == Word::Blocked || word == Word::Deep || word == Word::TooLong || word == Word::Cut;
}

// The refusals of this search alone, as the logs and the module's rows name them; empty for the other words, which a
// corner search has too
constexpr char const* RefusalOf(Word word)
{
    return word == Word::NoWater ? "no_water" : word == Word::Blocked ? "dive_blocked"
        : word == Word::Deep ? "dive_deep" : "";
}

// A piece of the way: under water, or over the floor
struct Leg
{
    // The places to swim to in turn, two at least; empty for a walk. Between two of them the line stays in the boxes,
    // to a few hundredths of a yard at a corner of the rock (of points closer than that one is kept). Not in a box: the
    // line from a start beside the boxes, up to BOX_REACH long, and the last yards to the floor or the first from it.
    std::vector<WaterBoxes::Point> Swim;
    // Swum, in yards
    double Yards = 0.0;
    // The walk; its first point is the last leg's end, its end the next leg's start
    CornerPath::Answer Walk;

    [[nodiscard]] bool IsDive() const { return !Swim.empty(); }
};

struct Answer
{
    Word Is = Word::NoDive;
    // Empty unless Found. Dives and walks in turn. A goal under water that lies in no box is answered with the end of
    // the way in the box nearest to it.
    std::vector<Leg> Legs;
    // The walks' costs (CornerPath, rule 7) and SWIM_PRICE for each yard swum
    double Cost = 0.0;
    double SwimYards = 0.0;
    double WalkYards = 0.0;
    // Of all corner searches, and the places whose floor was looked up
    std::uint64_t Nodes = 0;
    std::uint32_t Places = 0;
};

// Any thread may ask, for a mesh and boxes that nobody changes during the call.
Answer Find(Question const& question);

// Puts points into the way's dives, so that no two of them in turn lie farther apart than so many yards. The lines and
// their lengths stay.
void Step(Answer& answer, double yards);

// Writes a found way as one list of points with its dives marked in stretches. toPoint makes the caller's point from a
// WaterBoxes::Point; addWalk(walk, points, stretches) adds the points of a walk after its first, and its own stretches.
template <class Points, class ToPoint, class AddWalk>
void Lay(Answer const& answer, Points& points, PathStretches::Stretches& stretches, ToPoint const& toPoint,
         AddWalk const& addWalk)
{
    for (Leg const& leg : answer.Legs)
    {
        if (!leg.IsDive())
        {
            if (points.empty())
            {
                float const* first = leg.Walk.points.front().pos;
                points.push_back(toPoint(WaterBoxes::Point{first[2], first[0], first[1]}));
            }

            addWalk(leg.Walk, points, stretches);
            continue;
        }

        if (points.empty())
            points.push_back(toPoint(leg.Swim.front()));

        std::uint32_t const from = static_cast<std::uint32_t>(points.size() - 1);
        for (WaterBoxes::Point const& place : std::span(leg.Swim).subspan(1))
            points.push_back(toPoint(place));

        stretches.push_back({from, static_cast<std::uint32_t>(points.size() - 1), PathStretches::StretchKind::Dive});
    }
}
}

#endif
