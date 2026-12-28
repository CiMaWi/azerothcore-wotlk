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

#ifndef ACORE_SWIMSTATE_H
#define ACORE_SWIMSTATE_H

#include "JumpArc.h"

// Whether a body without a client swims: what its client would report. Depth is the water over the bed, not over the
// body: a way over a lake may hold the body anywhere from the surface down to its draught. No core types, so it is
// tested without a server (tests/swim-state-selftest.cpp).
namespace Acore::SwimState
{
constexpr float IN_DEPTH = JumpArc::SWIM_DEPTH;  // shares of the collision height
constexpr float OUT_DEPTH = 0.6f;                // shallower, so an uneven bed at the shore does not turn it on and off
constexpr float SURFACE_MARGIN = 0.3f;           // a body this far over the surface still floats: a mesh is that rough

struct Place
{
    float z = 0.0f;
    float level = 0.0f;  // the surface
    float bed = 0.0f;
    float collisionHeight = 0.0f;
    bool water = false;  // water or ocean; lava and slime are not swum in
    bool flies = false;
    bool carried = false;  // by a transport, a vehicle or a taxi
    bool walksOnWater = false;
};

inline bool Swims(Place const& place, bool swimsNow)
{
    if (!place.water || place.flies || place.carried)
        return false;

    // The spell holds a body on the surface; one whose head is under has nothing to walk on
    if (place.walksOnWater && place.level - place.z <= place.collisionHeight)
        return false;

    if (place.z > place.level + SURFACE_MARGIN)
        return false;

    return place.level - place.bed > place.collisionHeight * (swimsNow ? OUT_DEPTH : IN_DEPTH);
}
}

#endif
