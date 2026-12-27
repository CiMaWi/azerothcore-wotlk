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

#include "DetourNavMeshQuery.h"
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
Answer Ask(Unit const& unit, Point const& goal, float goalRadius, float price, float damageOfHealth = DAMAGE_OF_HEALTH);
// The same with no unit: the question's body, in a phase, on the floor of the filter. On the query's thread; where that
// is not the map's, as MapProbe says (JumpProbe.h).
Answer Ask(Map& map, uint32 phaseMask, dtNavMeshQuery const& query, dtQueryFilter const& filter,
           Question const& question);
}  // namespace Acore::NearMove

#endif
