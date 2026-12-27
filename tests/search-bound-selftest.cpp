/*
 * Copyright (C) 2016+     AzerothCore <www.azerothcore.org>, released under GNU GPL v2 license, you may redistribute it
 * and/or modify it under version 2 of the License, or (at your option), any later version.
 */

// Offline selftest of the search bound (src/common/Navigation/SearchBound.h; pathing PA158, PA.46 item 3): the cost
// bound per straight distance, the range, which callers take them, which are told at them, the callers' words, and
// the rule one search gets (RuleFor), an unmarked caller's included. Run by the hub's tools/selftests.js
// (tests/selftests.json).

#include <cmath>
#include <cstddef>
#include <iostream>
#include <set>
#include <string>

#include "SearchBound.h"

namespace
{
namespace CP = Acore::CornerPath;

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

bool Near(float a, float b)
{
    return std::fabs(a - b) < 0.001f;
}

void Bound()
{
    struct Row
    {
        float straight;
        float bound;
    };
    Row const rows[] = {{0.0f, 100.0f},     {10.0f, 100.0f},   {25.0f, 100.0f},
                        {25.01f, 100.04f}, {100.0f, 400.0f}, {1000.0f, 4000.0f}};
    for (Row const& row : rows)
        Check(Near(CP::CostBound(row.straight), row.bound),
              "the cost bound at " + std::to_string(row.straight) + " yd is " + std::to_string(row.bound));
    Check(CP::APPROACH_FLOOR_YARDS == 100.0f && CP::APPROACH_STRETCH == 4.0f, "the floor and the stretch");
}

void Range()
{
    Check(CP::SEARCH_RANGE_YARDS == 200.0f, "the range is 200 yd");
    Check(!CP::OverRange(200.0f), "200 yd straight is within the range");
    Check(CP::OverRange(200.01f), "200.01 yd straight is over the range");
    Check(!CP::OverRange(0.0f), "0 yd straight is within the range");
}

void Callers()
{
    std::set<std::string> words;
    std::size_t takers = 0;
    for (std::size_t i = 0; i < CP::CALLER_COUNT; ++i)
    {
        CP::Caller const caller = CP::Caller(i);
        bool const takes = caller == CP::Caller::Chase || caller == CP::Caller::Follow ||
                           caller == CP::Caller::FightApproach || caller == CP::Caller::LineOfSight;
        std::string const word = CP::CallerWord(caller);
        Check(CP::TakesRange(caller) == takes, "caller " + word + (takes ? " takes" : " does not take") + " the bound");
        Check(CP::TellsAtBound(caller) == (takes && caller != CP::Caller::Follow),
              "caller " + word + (takes && caller != CP::Caller::Follow ? " is" : " is not") + " told at the bound");
        Check(!word.empty() && word != "unknown", "caller " + std::to_string(i) + " has a word");
        words.insert(word);
        takers += takes ? 1 : 0;
    }
    Check(words.size() == CP::CALLER_COUNT, "every caller's word is its own");
    Check(takers == 4, "exactly four callers take the bound");
    Check(std::string(CP::CallerWord(CP::Caller::Other)) == "other", "an unmarked caller is other");
    Check(std::string(CP::CallerWord(CP::Caller::FightApproach)) == "fight approach" &&
              std::string(CP::CallerWord(CP::Caller::LineOfSight)) == "line of sight",
          "the words the night check reads");
    Check(std::string(CP::CallerWord(CP::Caller::PointOrder)) == "point order" &&
              std::string(CP::CallerWord(CP::Caller::Loot)) == "loot",
          "the words of the path cost rows");
}

void Rule()
{
    // an unmarked caller: neither bounded nor refused, near or far
    for (float straight : {0.0f, 50.0f, 200.01f, 5000.0f})
    {
        CP::BoundRule const rule = CP::RuleFor(CP::Caller::Other, straight, false);
        Check(!rule.refused && rule.costBound == 0.0f,
              "other at " + std::to_string(straight) + " yd: no bound, no refusal");
    }
    // nor a caller with its own walk (a travel walk, a flee, a charge)
    Check(!CP::RuleFor(CP::Caller::TravelWalk, 900.0f, false).refused, "a travel walk is not refused far away");
    Check(CP::RuleFor(CP::Caller::Flee, 50.0f, true).costBound == 0.0f, "a flee keeps its own limit only");

    // a chase within the range: the cost bound; over it: refused, no search
    CP::BoundRule const near = CP::RuleFor(CP::Caller::Chase, 50.0f, false);
    Check(!near.refused && Near(near.costBound, 400.0f), "a chase at 50 yd searches within 400 yd");
    CP::BoundRule const close = CP::RuleFor(CP::Caller::Chase, 18.5f, false);
    Check(!close.refused && Near(close.costBound, 400.0f), "a chase at 18.5 yd searches within 400 yd (a 152 yd way)");
    CP::BoundRule const edge = CP::RuleFor(CP::Caller::Chase, 200.0f, false);
    Check(!edge.refused && Near(edge.costBound, 400.0f), "a chase at 200 yd searches within 400 yd");
    Check(CP::FIGHT_COST_BOUND_YARDS == 400.0f, "the fight's bound is 400 yd, twice the range");
    for (CP::Caller caller :
         {CP::Caller::Chase, CP::Caller::Follow, CP::Caller::FightApproach, CP::Caller::LineOfSight})
    {
        CP::BoundRule const far = CP::RuleFor(caller, 200.01f, false);
        Check(far.refused && far.costBound == 0.0f,
              std::string(CP::CallerWord(caller)) + " over the range is refused without a search");
    }

    // a caller's own limit stands before the bound; the range still holds
    CP::BoundRule const own = CP::RuleFor(CP::Caller::FightApproach, 50.0f, true);
    Check(!own.refused && own.costBound == 0.0f, "a fight approach with its own limit keeps it");
    Check(CP::RuleFor(CP::Caller::FightApproach, 250.0f, true).refused, "its own limit does not lift the range");
}

// A creature's chase over the range (pathing-2 PB47a)
void Refusals()
{
    CP::RangeRefusal chase;
    chase.Update(60000);
    Check(chase.MayAsk() && chase.IsAnswer(false) && chase.IsAnswer(true), "a chase never refused asks freely");

    chase.Refuse();
    Check(!chase.MayAsk(), "a refused chase does not ask at its next tick");
    chase.Update(399);
    Check(!chase.MayAsk(), "nor within 400 ms");
    chase.Update(1);
    Check(chase.MayAsk(), "it asks again after 400 ms");
    Check(!chase.IsAnswer(false), "outside an instance the second refusal is a fault");
    Check(chase.IsAnswer(true), "in an instance the engine's 10 s timer runs still");

    chase.Refuse();
    Check(!chase.MayAsk(), "each refusal begins the pause anew");
    chase.Update(9599);
    Check(chase.IsAnswer(true), "in an instance 9,999 ms after the first refusal is its answer still");
    chase.Update(1);
    Check(chase.MayAsk() && !chase.IsAnswer(true), "in an instance a refusal after 10 s is a fault");

    chase.Clear();
    Check(chase.MayAsk() && chase.IsAnswer(false), "a way found or a new chase begins anew");
}
}  // namespace

int main()
{
    Bound();
    Range();
    Callers();
    Rule();
    Refusals();
    std::cout << "search-bound: " << passed << " passed, " << failed << " failed\n";
    return failed ? 1 : 0;
}
