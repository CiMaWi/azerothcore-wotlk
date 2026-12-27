/*
 * Copyright (C) 2016+     AzerothCore <www.azerothcore.org>, released under GNU GPL v2 license, you may redistribute it
 * and/or modify it under version 2 of the License, or (at your option), any later version.
 */

// Offline selftest of the chase's destination (src/server/game/Movement/MovementGenerators/ChaseDestination.h;
// pathing PA159): a near point on another level than the victim's is not asked, the victim is; which victim is in reach
// and when the chase asks for its way again (pathing-3 PD10a). Run by the hub's tools/selftests.js
// (tests/selftests.json).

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

// A failed way marks its victim "cannot reach" only when it is not in reach
void Reach()
{
    Check(Acore::Chase::InReach(0.0f, 5.0f, true), "at the victim, seen: in reach, no mark");
    Check(Acore::Chase::InReach(4.9f, 5.0f, true), "melee, in reach and seen: no mark");
    Check(Acore::Chase::InReach(20.0f, 24.0f, true), "ranged, in reach and seen: no mark");
    Check(!Acore::Chase::InReach(4.9f, 5.0f, false), "in reach, unseen: the mark");
    Check(!Acore::Chase::InReach(5.0f, 5.0f, true), "at the reach: the mark");
    Check(!Acore::Chase::InReach(30.0f, 24.0f, true), "out of reach, seen: the mark");
    Check(!Acore::Chase::InReach(30.0f, 24.0f, false), "out of reach, unseen: the mark");
}

// The questions of one second (10 updates of 100 ms, a recheck at every fourth) with nothing but sight to ask by
int AsksInASecond(bool stands, bool sees)
{
    int asks = 0;
    for (int update = 0; update < 10; ++update)
    {
        Acore::Chase::AskFacts facts;
        facts.RecheckDue = update % 4 == 0;
        facts.Stands = stands;
        facts.Sees = sees;
        asks += Acore::Chase::AsksAgain(facts);
    }
    return asks;
}

void Asks()
{
    Check(AsksInASecond(true, false) == 3, "a stander without sight: once per recheck");
    Check(AsksInASecond(false, false) == 0, "a walker without sight: never by sight");
    Check(AsksInASecond(true, true) == 0, "a stander with sight: nothing to ask");

    // What asks at every update, whether the chaser stands or walks, sees or not, recheck or none
    for (int bits = 0; bits < 8; ++bits)
    {
        Acore::Chase::AskFacts facts;
        facts.RecheckDue = bits & 1;
        facts.Stands = bits & 2;
        facts.Sees = bits & 4;
        std::string const state = " (state " + std::to_string(bits) + ")";

        Acore::Chase::AskFacts never = facts;
        never.NeverAsked = true;
        Check(Acore::Chase::AsksAgain(never), "never asked: asks" + state);

        Acore::Chase::AskFacts moved = facts;
        moved.Moved = true;
        Check(Acore::Chase::AsksAgain(moved), "a moved victim: asks" + state);

        Acore::Chase::AskFacts mutual = facts;
        mutual.MutualChanged = true;
        Check(Acore::Chase::AsksAgain(mutual), "the mutual chase changed: asks" + state);
    }
}
}

int main()
{
    ToldRow();
    Heights();
    Boundary();
    Reach();
    Asks();
    std::cout << "chase-destination: " << passed << " passed, " << failed << " failed\n";
    return failed ? 1 : 0;
}
