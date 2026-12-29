/*
 * Copyright (C) 2016+     AzerothCore <www.azerothcore.org>, released under GNU GPL v2 license, you may redistribute it
 * and/or modify it under version 2 of the License, or (at your option), any later version.
 */

// Offline selftest of the swimming state of a body without a client (src/common/Navigation/SwimState.h; water-movement
// WM1a). Bodies of several heights walk profiles of a shore: over a lake and back out, along a bed too shallow to swim,
// through lava, over a bridge, in the air. Held: one change on each side of a crossing and none elsewhere. The same
// profiles must refuse each mutant of the rule. Run by the hub's tools/selftests.js (tests/selftests.json).

#include <algorithm>
#include <cstddef>
#include <cstdio>
#include <functional>
#include <initializer_list>
#include <string>
#include <vector>

#include "SwimState.h"

namespace
{
namespace SW = Acore::SwimState;
using Rule = std::function<bool(SW::Place const&, bool)>;

constexpr float LEVEL = 21.23f;
constexpr float STEP = 0.35f;  // yards between two reads of the terrain
constexpr float NOISE = 0.04f;

int passed = 0;
int failed = 0;

void Check(bool ok, std::string const& what)
{
    if (ok)
        ++passed;
    else
    {
        ++failed;
        std::printf("FAIL %s\n", what.c_str());
    }
}

// A way of 100 yards over a bed that falls from a yard over the surface to `deepest` below it, and rises again. The
// bed is uneven by NOISE. The body stands on the bed, or floats at most `draught` below the surface.
std::vector<SW::Place> Crossing(float height, float deepest, float draught)
{
    std::vector<SW::Place> way;
    for (float at = 0.0f; at <= 100.0f; at += STEP)
    {
        float const inward = std::min(at, 100.0f - at);
        float const depth = std::min(-1.0f + inward * 0.2f, deepest) + (way.size() % 2 ? NOISE : -NOISE);
        SW::Place place;
        place.level = LEVEL;
        place.bed = LEVEL - depth;
        place.z = std::max(place.bed, LEVEL - draught);
        place.collisionHeight = height;
        place.water = true;
        way.push_back(place);
    }
    return way;
}

int Changes(Rule const& rule, std::vector<SW::Place> const& way, bool* swamInTheMiddle = nullptr)
{
    int changes = 0;
    bool swims = false;
    for (std::size_t i = 0; i < way.size(); ++i)
    {
        bool const now = rule(way[i], swims);
        changes += now != swims;
        swims = now;
        if (swamInTheMiddle && i == way.size() / 2)
            *swamInTheMiddle = swims;
    }
    return changes;
}

// The names of the profiles the rule breaks
std::vector<std::string> Broken(Rule const& rule, int& profiles)
{
    std::vector<std::string> broken;
    auto const hold = [&](bool ok, std::string const& name)
    {
        ++profiles;
        if (!ok)
            broken.push_back(name);
    };

    for (float const height : {0.9f, 1.2f, 1.9f, 2.6f})
    {
        std::string const body = " at height " + std::to_string(height);
        float const draught = height * SW::IN_DEPTH;
        for (float const below : {0.0f, 0.1f, draught, 4.0f, -0.2f})
        {
            bool swam = false;
            int const changes = Changes(rule, Crossing(height, 5.0f, below), &swam);
            hold(changes == 2 && swam, "a crossing " + std::to_string(below) + " below the surface" + body);
        }

        // uneven at the very depth where swimming starts, and where it ends
        for (float const share : {SW::IN_DEPTH, SW::OUT_DEPTH})
            hold(Changes(rule, Crossing(height, height * share, draught)) <= 2,
                 "a bed at the depth of a change" + body);

        hold(Changes(rule, Crossing(height, height * SW::IN_DEPTH - 2 * NOISE, draught)) == 0, "wading" + body);

        struct Spoiled
        {
            char const* name;
            std::function<void(SW::Place&)> spoil;
        };
        for (Spoiled const& other : std::initializer_list<Spoiled>{
                 {"lava or slime", [](SW::Place& place) { place.water = false; }},
                 {"a flyer", [](SW::Place& place) { place.flies = true; }},
                 {"a passenger", [](SW::Place& place) { place.carried = true; }},
                 {"a water walker", [](SW::Place& place) { place.walksOnWater = true; }},
                 {"a bridge over the lake", [](SW::Place& place) { place.z = LEVEL + 1.0f; }},
                 {"a pier's floor in the water", [](SW::Place& place) { place.bed = place.z = LEVEL - 0.3f; }}})
        {
            std::vector<SW::Place> way = Crossing(height, 5.0f, draught);
            for (SW::Place& place : way)
                other.spoil(place);
            hold(Changes(rule, way) == 0, other.name + body);

            // a swimmer that comes there stops
            SW::Place middle = way[way.size() / 2];
            hold(!rule(middle, true), std::string("a swimmer that becomes ") + other.name + body);
        }

        // a water walker swims only with its head under
        SW::Place under = Crossing(height, 20.0f, 10.0f)[140];
        under.walksOnWater = true;
        hold(rule(under, false) && rule(under, true), "a water walker deep under" + body);
        under.z = LEVEL - height * 0.9f;
        hold(!rule(under, false) && !rule(under, true), "a water walker with its head out" + body);
    }
    return broken;
}
}

int main()
{
    int profiles = 0;
    std::vector<std::string> const broken = Broken(SW::Swims, profiles);
    for (std::string const& name : broken)
        Check(false, name);
    passed += profiles - int(broken.size());

    struct Mutant
    {
        char const* name;
        Rule rule;
    };
    for (Mutant const& mutant : std::initializer_list<Mutant>{
             {"one depth for in and out", [](SW::Place const& place, bool) { return SW::Swims(place, false); }},
             {"lava counts",
              [](SW::Place place, bool now)
              {
                  place.water = true;
                  return SW::Swims(place, now);
              }},
             {"a water walker swims",
              [](SW::Place place, bool now)
              {
                  place.walksOnWater = false;
                  return SW::Swims(place, now);
              }},
             {"a water walker never swims",
              [](SW::Place place, bool now) { return !place.walksOnWater && SW::Swims(place, now); }},
             {"the depth of the body, not of the water",
              [](SW::Place place, bool now)
              {
                  place.bed = place.z;
                  return SW::Swims(place, now);
              }},
             {"the height over the water is not read",
              [](SW::Place place, bool now)
              {
                  place.z = place.level;
                  return SW::Swims(place, now);
              }}})
    {
        int ignored = 0;
        std::size_t const caught = Broken(mutant.rule, ignored).size();
        std::printf("mutant \"%s\": %d of %d profiles broken\n", mutant.name, int(caught), ignored);
        Check(caught > 0, std::string("the profiles pass the mutant: ") + mutant.name);
    }

    std::printf("swim-state: %d passed, %d failed\n", passed, failed);
    return failed ? 1 : 0;
}
