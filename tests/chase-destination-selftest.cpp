/*
 * Copyright (C) 2016+     AzerothCore <www.azerothcore.org>, released under GNU GPL v2 license, you may redistribute it
 * and/or modify it under version 2 of the License, or (at your option), any later version.
 */

// Offline selftest of the chase's destination (src/server/game/Movement/MovementGenerators/ChaseDestination.h;
// pathing PA159): a near point on another level than the victim's is not asked, the victim is. Run by the hub's
// tools/selftests.js (tests/selftests.json).

#include <iostream>
#include <string>

#include "ChaseDestination.h"

namespace
{
int passed = 0;
int failed = 0;

void Check(bool ok, std::string const& what)
{
    if (ok)
        ++passed;
    else
    {
        ++failed;
        std::cout << "FAIL " << what << "\n";
    }
}

// The told row of a Stockade Archer (6237) on a ledge: its near point 22.5 yd out lay on the floor 33.4 yd under its
// victim; its chase reaches 21 yd plus both reaches (3 yd)
void ToldRow()
{
    float const maxTarget = 24.0f;
    Check(!Acore::Chase::UsesNearPoint(59.4562f, 92.88931f, maxTarget, false), "told row: the victim is asked");
    Check(Acore::Chase::UsesNearPoint(59.4562f, 92.88931f, maxTarget, true), "told row, a flyer: its near point");
}

// A ranged chase (maxTarget 24 yd) and a melee one (3.5 yd: contact plus both reaches)
void Heights()
{
    Check(!Acore::Chase::UsesNearPoint(60.0f, 94.0f, 24.0f, false), "34 yd under: the victim");
    Check(!Acore::Chase::UsesNearPoint(128.0f, 94.0f, 24.0f, false), "34 yd over: the victim");
    Check(Acore::Chase::UsesNearPoint(92.0f, 94.0f, 24.0f, false), "2 yd under (a slope): the near point");
    Check(Acore::Chase::UsesNearPoint(94.0f, 94.0f, 24.0f, false), "the same floor: the near point");
    Check(Acore::Chase::UsesNearPoint(92.0f, 94.0f, 3.5f, false), "melee, 2 yd under: the near point");
    Check(!Acore::Chase::UsesNearPoint(89.0f, 94.0f, 3.5f, false), "melee, 5 yd under: the victim");
    Check(Acore::Chase::UsesNearPoint(0.0f, 94.0f, 3.5f, true), "a flyer, far under: the near point");
}

// The boundary: a point as far from the victim's height as the chase's reach is another level
void Boundary()
{
    Check(!Acore::Chase::UsesNearPoint(70.0f, 94.0f, 24.0f, false), "24 yd under, reach 24: the victim");
    Check(Acore::Chase::UsesNearPoint(70.01f, 94.0f, 24.0f, false), "just under 24 yd: the near point");
    Check(!Acore::Chase::UsesNearPoint(118.0f, 94.0f, 24.0f, false), "24 yd over, reach 24: the victim");
}
}

int main()
{
    ToldRow();
    Heights();
    Boundary();
    std::cout << "chase-destination: " << passed << " passed, " << failed << " failed\n";
    return failed ? 1 : 0;
}
