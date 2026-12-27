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

    // Whether the chaser reaches its victim from where it stands: yards between the two, and the chase's reach (melee
    // range or its own range, both reaches included). Such a victim is never marked "cannot reach" (pathing-3 PD10a)
    inline bool InReach(float yards, float reach, bool sees)
    {
        return sees && yards < reach;
    }

    struct AskFacts
    {
        bool NeverAsked = false;    // no way was asked since the start, a pause or a way that ended short
        bool Moved = false;         // the victim is not where it was at the last question
        bool MutualChanged = false; // the two began or ceased to chase each other
        bool RecheckDue = false;    // this update makes the chase's periodic check
        bool Stands = false;        // the chaser is on no way of its chase
        bool Sees = true;
    };

    // Whether the chase asks for its way again. A victim out of sight is no news in itself: a walker is on its way to
    // it, and a stander without a way asks once per recheck, not at every update
    inline bool AsksAgain(AskFacts const& facts)
    {
        return facts.NeverAsked || facts.Moved || facts.MutualChanged ||
            (facts.RecheckDue && facts.Stands && !facts.Sees);
    }
}

#endif
