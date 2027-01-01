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

#ifndef ACORE_JUMPASK_H
#define ACORE_JUMPASK_H

#include "JumpArc.h"
#include <functional>
#include <limits>

// One question about one arc: from this place, in this direction, at this speed, by a jump or a run off an edge: where
// does it land, and what does it cost; or what blocks it. The world is handed in (CollisionProbe, FloorPlaces), so the
// answers are proven without a server; JumpProbe.h asks it of a map. It keeps nothing between two calls.
namespace Acore::JumpArc
{
// Which polygon of the unit's floor a point belongs to.
class FloorPlaces
{
public:
    virtual ~FloorPlaces() = default;

    // 0: none
    virtual uint64 PolygonAt(Point const& point) const = 0;
};

enum class Takeoff : uint8
{
    Jump,   // leaves the ground at `from`
    RunOff  // walks on over the edge, at most `walk` yards ahead, and falls
};

struct Question
{
    Point from;
    float angle = 0.0f;  // the game's orientation
    float speed = 0.0f;  // over the ground; the caller keeps it within the unit's own
    Takeoff how = Takeoff::Jump;
    float walk = 2.0f;  // ends of a connection lie closer than this to the edge
    // A fall the unit did not choose: a wall or a ceiling blocks nothing, it slides down it.
    bool forced = false;
    // Only whether it lands is wanted: a flight that a wall or a ceiling blocks is not followed to its floor, and the
    // answer's landing is not told then.
    bool stopAtContact = false;

    // The most a landing may cost, as a share of the maximum health; infinite: any.
    float damageLimit = std::numeric_limits<float>::infinity();
    float damageRate = 1.0f;    // the server's
    int32 safeFall = 0;         // yards off the fall
    bool harmlessFall = false;  // no fall costs anything

    float terminalVelocity = TERMINAL_VELOCITY;
    float collisionHeight = 2.03f;
    float stepHeight = DEFAULT_COLLISION_RADIUS * STEP_HEIGHT_PER_RADIUS;
    float hoverHeight = 0.0f;
    bool waterWalking = false;
};

enum class Block : uint8
{
    None,
    Wall,     // met a wall, or a ledge too high to step onto, before it landed
    Ceiling,  // the head met something on the way up
    NoFloor,  // no edge to run off within `walk`, or still in the air after MAX_STEPS pieces
    OffMesh,  // landed, on floor or in water, where the unit's floor has no polygon; on a map without a mesh: always
    TooDeep,  // the landing costs more than the limit, or the fall went deeper than any landing within it: a fall
              // cut there may have ended in the void or on a deeper floor, nobody looked
    Void      // fell below the map's lowest point
};

// The names as commands and logs write them: "none", "wall", "ceiling", "no_floor", "off_mesh", "too_deep", "void"
char const* BlockName(Block block);
// Where a flight ended: "floor", "water", "void"; and what is no end: "cut", "airborne"
char const* OutcomeName(Outcome outcome);

struct Answer
{
    Block block = Block::None;
    // The flight: its segments, its landing and whether that is floor or water (outcome). A landing blocked as TooDeep
    // or OffMesh, or beyond a wall or ceiling, is told here too. A run-off's first segment is the walk to the edge.
    Trajectory arc;
    uint64 polygon = 0;    // the landing's; looked up only when nothing else blocks
    float airTime = 0.0f;  // seconds from leaving the ground to the end of the segments
    float damage = 0.0f;   // of the landing, as a share of the maximum health; above 1 when it kills from full health
};

// The question's body where it leaves the ground, for the sweep; cut below any landing within the damage limit.
Launch LaunchOf(Question const& question);
Answer Ask(Question const& question, CollisionProbe const& probe, FloorPlaces const& places);

// The flight of a unit that a knock throws off the ground with the launch's velocity. Where the throw ends on no floor,
// or on floor that `leaves` refuses, the unit goes up and comes down in place instead. A landing in liquid is not asked
// about: a unit swims to the shore. No segments when it stays where it is: a knock that does not lift it, or no floor
// in place either.
struct Knock
{
    Trajectory arc;
    bool inPlace = false;
};
Knock ThrowOff(Launch launch, CollisionProbe const& probe, std::function<bool(Point const&)> const& leaves);
}  // namespace Acore::JumpArc

#endif
