/*
 * Copyright (C) 2016+     AzerothCore <www.azerothcore.org>, released under GNU GPL v2 license, you may redistribute it
 * and/or modify it under version 2 of the License, or (at your option), any later version.
 */

// Offline selftest of a chase's and a follow's memory of a refusal by the water (src/common/Navigation/WaterRefusal.h;
// water-movement WM12a). Bounds held here: a pair that stays is searched for once in 5 s, a target that swims on at
// most once a second. Run by the hub's tools/selftests.js (tests/selftests.json).

#include <cstdint>
#include <cstdio>

#include "WaterRefusal.h"

namespace
{
using Acore::WaterWay::RefusedWay;

int passed = 0;
int failed = 0;

void Check(bool ok, char const* what)
{
    ok ? ++passed : ++failed;
    if (!ok)
        std::printf("FAIL %s\n", what);
}

// The searches of 20 s of updates every 50 ms, all refused; the target swims at speed yards a second
int Searches(float speed, std::uint32_t begin)
{
    RefusedWay refusal;
    int searches = 0;
    for (std::uint32_t ms = 0; ms < 20000; ms += 50)
    {
        RefusedWay::Place const from{0.0f, 0.0f, -2.0f};
        RefusedWay::Place const to{30.0f + speed * float(ms) / 1000.0f, 0.0f, -20.0f};
        if (refusal.Holds(from, to, begin + ms))
            continue;

        ++searches;
        refusal.Note(from, to, begin + ms);
    }
    return searches;
}
}  // namespace

int main()
{
    // close to the counter's end: the time wraps between the refusal and the questions
    std::uint32_t const at = 0xFFFFFF00u;
    RefusedWay::Place const from{0.0f, 0.0f, -2.0f};
    RefusedWay::Place const to{30.0f, 0.0f, -20.0f};
    RefusedWay refusal;
    Check(!refusal.Holds(from, to, at), "nothing refused yet");
    refusal.Note(from, to, at);
    Check(refusal.Holds(from, to, at), "held at once");
    Check(refusal.Holds(from, to, at + 4999), "held for 5 s");
    Check(!refusal.Holds(from, to, at + 5000), "asked again after 5 s");
    Check(refusal.Holds({4.9f, 0.0f, -2.0f}, {30.0f, 0.0f, -18.1f}, at + 1000), "both nearly where they were");
    Check(!refusal.Holds({0.0f, 0.0f, -7.1f}, to, at + 1000), "the owner elsewhere, in height alone");
    Check(!refusal.Holds(from, {30.0f, 0.0f, -22.1f}, at + 1000), "the target elsewhere, in height alone");
    Check(refusal.Holds({50.0f, 0.0f, 0.0f}, {90.0f, 0.0f, 0.0f}, at + 999), "the pause holds wherever the two are");
    refusal.Clear();
    Check(!refusal.Holds(from, to, at), "cleared");

    Check(Searches(0.0f, at) == 4, "a target that stays: one search in 5 s");
    Check(Searches(4.7f, at) == 20, "a target that swims on: one search a second");

    std::printf("water-refusal: %d passed, %d failed\n", passed, failed);
    return failed ? 1 : 0;
}
