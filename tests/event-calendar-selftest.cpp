/*
 * Copyright (C) 2016+     AzerothCore <www.azerothcore.org>, released under GNU GPL v2 license, you may redistribute it
 * and/or modify it under version 2 of the License, or (at your option), any later version.
 */

// Offline selftest of the event calendar's rule (src/server/game/Events/EventCalendar.h; events WHE13): the three
// Darkmoon Faire sites in order, one phase per server start, when a phase ends, what an unknown stored phase becomes and
// which events the calendar governs. Run by the hub's tools/selftests.js (tests/selftests.json).

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <set>
#include <string>
#include <vector>

#include "EventCalendar.h"

namespace
{
using namespace Acore::EventCalendar;

constexpr std::int64_t Hour = 3600;
constexpr std::int64_t T0 = 1'800'000'000;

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

// Sessions of one length, the downtime already taken out of the clock: the phase each session has, repeats dropped
std::vector<std::uint32_t> Play(std::int64_t sessionHours, std::uint32_t levelCap, std::size_t sessions)
{
    std::vector<std::uint32_t> seen;
    State state;
    for (std::size_t i = 0; i < sessions; ++i)
    {
        state = Advance(state, T0 + std::int64_t(i) * sessionHours * Hour, levelCap);
        seen.push_back(state.PhaseId);
    }

    seen.erase(std::unique(seen.begin(), seen.end()), seen.end());
    return seen;
}

void Order()
{
    struct Row
    {
        std::uint32_t LevelCap;
        std::vector<std::uint32_t> Round;
    };

    for (Row const& row : { Row{ 60, { 3, 7 } }, Row{ 69, { 3, 7 } }, Row{ 70, { 3, 7, 11 } },
        Row{ 80, { 3, 7, 11 } } })
        for (std::int64_t hours : { 1, 2, 4, 6, 10 })
        {
            std::vector<std::uint32_t> const seen = Play(hours, row.LevelCap, 100);
            bool inOrder = seen.size() > row.Round.size();
            for (std::size_t i = 0; i < seen.size(); ++i)
                inOrder = inOrder && seen[i] == row.Round[i % row.Round.size()];

            Check(inOrder, "order: cap " + std::to_string(row.LevelCap) + ", " + std::to_string(hours) + " h");
        }
}

void Starts()
{
    State const next = Advance({ 3, T0 }, T0 + 1000 * Hour, 80);
    Check(next == State{ 7, T0 + 1000 * Hour }, "one start moves one phase");
    Check(Advance(next, T0 + 1000 * Hour, 80) == next, "a second call at the same time stays");
    Check(Advance(next, T0 + 1000 * Hour + 60, 80) == next, "a start a minute later stays");

    State const state{ 3, T0 };
    Check(Advance(state, T0 + 6 * Hour - 1, 80) == state, "just under 6 hours stays");
    Check(Advance(state, T0 + 6 * Hour, 80).PhaseId == 7, "6 hours gives way");

    for (std::uint32_t id : { 0, 101, 102, 1, 14 })
        Check(Advance({ id, T0 }, T0 + 5 * Hour, 80) == State{ 3, T0 + 5 * Hour },
            "stored " + std::to_string(id) + " begins phase 3");

    Check(Advance({ 11, T0 }, T0, 60) == State{ 3, T0 }, "phase 11 below cap 70 gives way at once");
    Check(Advance({ 3, T0 + Hour }, T0, 80) == State{ 3, T0 }, "a clock set back");
}

void List()
{
    std::set<std::uint32_t> ids;
    for (Phase const& phase : Phases)
    {
        Check(ids.insert(phase.Id).second, "phase id once: " + std::to_string(phase.Id));
        Check(phase.Minutes > 0 && Runs(phase, phase.Event), "phase has time and event: " + std::to_string(phase.Id));
        Check(!Runs(phase, 0), "no phase runs event 0");
    }

    Check(Phases.front().MinLevelCap == 0, "the first phase needs no level cap");
}

void Governed()
{
    std::set<std::uint32_t> const off = { 1, 2, 7, 8, 9, 10, 11, 12, 24, 26, 52, 6, 50, 51, 72, 23, 70, 71, 77, 91,
        34, 35, 36, 37, 38, 39, 40, 41, 42, 43, 44, 45, 14, 15, 62, 63, 64, 90, 18, 19, 20, 21, 53, 54, 31 };
    for (std::uint32_t id : off)
    {
        bool runs = false;
        for (Phase const& phase : Phases)
            runs = runs || Runs(phase, id);

        Check(IsGoverned(id) && !runs, "off: " + std::to_string(id));
    }

    for (std::uint32_t id : { 3, 4, 5 })
        Check(IsGoverned(id), "governed: " + std::to_string(id));

    for (std::uint32_t id : { 0, 13, 16, 17, 22, 25, 33, 46, 48, 55, 65, 67, 73, 74, 78, 81, 92, 101, 131 })
        Check(!IsGoverned(id), "not governed: " + std::to_string(id));
}
}

int main()
{
    Order();
    Starts();
    List();
    Governed();
    std::cout << "event-calendar: " << passed << " passed, " << failed << " failed\n";
    return failed ? 1 : 0;
}
