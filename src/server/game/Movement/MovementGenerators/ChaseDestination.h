/*
 * Copyright (C) 2016+     AzerothCore <www.azerothcore.org>, released under GNU GPL v2 license, you may redistribute it
 * and/or modify it under version 2 of the License, or (at your option), any later version.
 */

#ifndef _ACORE_CHASE_DESTINATION_H
#define _ACORE_CHASE_DESTINATION_H

#include <cmath>

// The chase's destination (pathing PA159): a near point on the ring around the victim takes the height of the floor
// found under it, so a ring point over a drop lies on the level below, which may be reached only by a long detour (a
// ranged creature on a ledge asked a point 34 yd under its victim, whose way was 1.3 km). A walker then asks for the
// victim itself and stops once in range, as a chase without a near point does; the test is the one the chase's
// fallbacks already make (TargetedMovementGenerator.cpp). A flyer keeps its point: its height is not taken from a
// floor. Standard library only: the core's selftest compiles it.
namespace Acore::Chase
{
    // Whether the chase asks its near point (at height pointZ) rather than its victim (at victimZ); maxTarget is the
    // farthest the chaser may stand from the victim
    inline bool UsesNearPoint(float pointZ, float victimZ, float maxTarget, bool ownerFlies)
    {
        return ownerFlies || std::fabs(pointZ - victimZ) < maxTarget;
    }
}

#endif
