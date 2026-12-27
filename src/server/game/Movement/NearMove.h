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

#ifndef ACORE_NEARMOVE_H
#define ACORE_NEARMOVE_H

#include <cmath>
#include <cstddef>
#include <optional>
#include <vector>

#include "JumpAsk.h"
#include "PathStretches.h"

// How a unit gets to a goal within some 30 yd: the walk, or one jump or run-off that is faster. The arcs start on the
// line to the goal and on three directions to each side of it, where the floor ends or something stands in the way.
// The world, the walks and the floor are handed in, so the choice is proven without a server. It keeps nothing between
// two calls.
namespace Acore::NearMove
{
using JumpArc::Point;

constexpr int DIRECTIONS_PER_SIDE = 3;
constexpr float DIRECTION_STEP = 0.26179939f;  // 15 degrees
constexpr float TAKEOFFS_BEFORE = 4.0f;  // so far before the end of a line jumps are tried, farther to land at the goal
constexpr float TAKEOFF_STEP = 0.5f;
constexpr float LINE_LENGTH = 30.0f;
// What a jump must save, in yards of walking
constexpr float PRICE_FIGHT = 2.0f;  // to or from an enemy
constexpr float PRICE_CALM = 10.0f;
constexpr float DAMAGE_OF_HEALTH = 0.15f;  // of the current health
// Without a walk to compare with, a landing's way to the goal may cost this much.
constexpr float NO_WALK_REACH = 100.0f;
// A unit that stands beside the floor (a crate, a ledge without a polygon) walks so far to an edge.
constexpr float OFF_FLOOR_WALK = 8.0f;
// A landing belongs to a polygon this near on the map: the floor's edges stand back from walls and ledges. In height
// JumpCrossing.h's bounds hold; the place rule alone takes a roof 7 yd over the floor for it.
constexpr float PLACE_ACROSS = 1.0f;

// Costs are yards walked, and what an entry into water costs the unit's path search.
struct Walk
{
    // False also for a unit more than a step above its floor. One beside its floor (against a wall) walks, though it
    // stands on no polygon.
    bool found = false;
    float yards = 0.0f;
    float cost = 0.0f;
    Point end;           // in the goal's region
    uint64 polygon = 0;  // the unit's own; 0: it stands on none
};

struct Line
{
    float yards = 0.0f;
    Point end;  // at the floor's height
    // The floor ends, water begins or something stands in the way before the length asked for
    bool stopped = false;
};

struct Place
{
    uint64 polygon = 0;
    Point at;
};

// The unit's floor and its walks
class Floor
{
public:
    virtual ~Floor() = default;

    // The unit's walk to the goal, by the search it walks by. Once, before anything else.
    virtual Walk WalkToGoal() = 0;
    // The straight line from the unit over its floor, without a search. A unit on no polygon: 0 yards, stopped.
    virtual Line LineFrom(float angle, float yards) = 0;
    // The point of the polygon nearest to this one
    virtual Point OnPolygon(uint64 polygon, Point const& point) = 0;
    // What the walk from each place to the goal costs, by one search backwards from the goal; infinite where there is
    // none that costs at most `most`. A unit that comes from dry floor and lands in water has entered it: that entry
    // counts here. At most once.
    virtual std::vector<float> CostsToGoal(std::vector<Place> const& places, float most) = 0;
    // Whether a walk of any length leads from the polygon to the goal, or to the map's main floor; without a search,
    // once or twice for an arc
    virtual bool ReachesGoal(uint64 polygon) = 0;
    virtual bool ReachesMainFloor(uint64 polygon) = 0;
};

struct Question
{
    // The unit's body, its place (from), its speed, and the direction to try when it stands right over or under the
    // goal (angle). `how`, `walk`, `damageLimit` and `stopAtContact` are the choice's own.
    JumpArc::Question body;
    Point goal;
    float goalRadius = 0.0f;  // the goal is a region this wide round its point
    float price = PRICE_CALM;
    float health = 1.0f;                      // the current one, as a share of the maximum
    float damageOfHealth = DAMAGE_OF_HEALTH;  // the most a landing may cost, as a share of the current health
    // The unit stands at the take-off of a connection on its way to the goal: what that way costs from here by the
    // connection's own arc or line, in yards of walking; infinite: nothing crosses it now. It is weighed in the walk's
    // place, and a jump leaves from where the unit stands. Kind::Walk then says: go that way.
    std::optional<float> way;
};

enum class Kind : uint8
{
    None,  // no walk, and no arc that helps
    Walk,
    Jump
};

struct Answer
{
    Kind kind = Kind::None;
    // A jump's: where the walk to it ends, and how it leaves the ground there. A run-off walks on to its edge.
    JumpArc::Question takeoff;
    JumpArc::Answer arc;
    // Whether the goal is walked to from the landing. False: the jump only gets the unit off onto the main floor.
    bool reachesGoal = false;
    // From here to the goal; without a way on from the landing, in a line from there. The price is not in it.
    float seconds = 0.0f;
    uint32 arcs = 0;      // asked
    uint32 searches = 0;  // beside the walk's
};

inline float SecondsOf(JumpArc::Trajectory const& arc)
{
    uint32 ms = 0;
    for (JumpArc::Segment const& segment : arc.segments)
        ms += segment.durationMs;

    return static_cast<float>(ms) / 1000.0f;
}

// The yards the unit would walk in the time of that flight
inline float YardsOf(JumpArc::Trajectory const& arc, float speed) { return SecondsOf(arc) * speed; }

// Where the body leaves the ground after so many yards of floor that way; floorZ: the mesh's height there, which lies
// up to 0.7 yd off the true floor's.
Point TakeoffAt(JumpArc::Question const& body, float angle, float walked, float floorZ,
                JumpArc::CollisionProbe const& probe);
// Whether an arc without a block lands on its polygon: beside its nearest point `on` and level with it
bool LandsOn(JumpArc::Answer const& answer, Point const& on);

struct Ahead
{
    Point goal;
    float yards = 0.0f;  // walked to it from the connection's far end
};

// The goal for a unit at the connection its way starts with: the way's point LINE_LENGTH behind the far end, or its
// end, or where the next stretch begins that is not walked on floor.
template <class Points>
Ahead AheadOf(Points const& way, PathStretches::Stretches const& stretches)
{
    std::size_t at = stretches.front().to;
    std::size_t const end = stretches.size() > 1 ? stretches[1].from : way.size() - 1;
    Ahead ahead{{way[at].x, way[at].y, way[at].z}};
    for (++at; at <= end; ++at)
    {
        Point const next{way[at].x, way[at].y, way[at].z};
        float const step = std::hypot(next.x - ahead.goal.x, next.y - ahead.goal.y);
        if (ahead.yards + step > LINE_LENGTH)
        {
            float const share = (LINE_LENGTH - ahead.yards) / step;
            ahead.goal.x += (next.x - ahead.goal.x) * share;
            ahead.goal.y += (next.y - ahead.goal.y) * share;
            ahead.goal.z += (next.z - ahead.goal.z) * share;
            ahead.yards = LINE_LENGTH;
            break;
        }

        ahead.goal = next;
        ahead.yards += step;
    }

    return ahead;
}

Answer Choose(Question const& question, Floor& floor, JumpArc::CollisionProbe const& probe,
              JumpArc::FloorPlaces const& places);
}  // namespace Acore::NearMove

#endif
