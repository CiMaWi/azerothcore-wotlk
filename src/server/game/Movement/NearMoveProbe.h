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

#ifndef ACORE_NEARMOVEPROBE_H
#define ACORE_NEARMOVEPROBE_H

#include <optional>

#include "DetourNavMeshQuery.h"
#include "JumpCrossing.h"
#include "MoveSplineInitArgs.h"
#include "NearMove.h"

class Map;
class Unit;

// The near move (NearMove.h) asked of a map
namespace Acore::NearMove
{
// Whether the unit walks to the goal, a region of that radius round it, or takes one jump or run-off that saves more
// than the price; damageOfHealth: the most its landing may cost, as a share of the current health. On the unit's map
// thread; it moves nothing.
// A unit that no arc is asked for gets Kind::Walk with 0 seconds and nothing searched, so its own order decides: in
// liquid, flying, aboard a transport or vehicle, on a map without a mesh, on a moving floor away from its rest for a
// goal on such a floor. MotionMaster::MoveNear carries a jump out.
// way: at a connection's take-off, as Question::way says.
Answer Ask(Unit const& unit, Point const& goal, float goalRadius, float price, float damageOfHealth = DAMAGE_OF_HEALTH,
           std::optional<float> way = std::nullopt);
// The same with no unit: the question's body, in a phase, on the floor of the filter. On the query's thread; where that
// is not the map's, as MapProbe says (JumpProbe.h).
Answer Ask(Map& map, uint32 phaseMask, dtNavMeshQuery const& query, dtQueryFilter const& filter,
           Question const& question);

struct JumpWay
{
    Movement::PointsArray points;  // from the unit to the take-off, and then the landing
    PathStretches::Stretches stretches;
};

// The unit's way over the answer's jump: walked to the take-off, with one connection from there to the landing. None:
// no jump, no way on floor leads to the take-off, or the unit stands there and the arc does not get to the landing
// from its own height. On the unit's map thread.
std::optional<JumpWay> WayOver(Unit const& unit, Answer const& answer);

struct WayCrossingChoice
{
    JumpArc::CrossingChoice crossing;
    // The arc is the near move's: it leaves the way, which is searched again from the landing
    bool leavesWay = false;
};

// How the unit gets on where it stands at the take-off of the connection its way starts with: over it (JumpArc::Cross),
// or by a near move that is faster, or that lands where nothing crosses the connection now. The near move is asked when
// the unit is new there, and when it would give up; not while it waits. On the unit's map thread.
WayCrossingChoice CrossWay(Unit const& unit, Movement::PointsArray const& way,
                           PathStretches::Stretches const& stretches, bool newThere);
}  // namespace Acore::NearMove

#endif
