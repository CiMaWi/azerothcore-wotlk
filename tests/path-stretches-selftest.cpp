/*
 * Copyright (C) 2016+     AzerothCore <www.azerothcore.org>, released under GNU GPL v2 license, you may redistribute it
 * and/or modify it under version 2 of the License, or (at your option), any later version.
 */

// Offline selftest of the stretches of a way (src/common/Navigation/PathStretches.h; jump-movement JM8c). The rule held
// here: random ways with 0 to 3 stretches go through random rows of cuts at the end, cuts at the front, inserted points
// and rebases (the unit's place for the first points); after each step every stretch names the same two places as
// before, none is lost whose places are both left, and none is left that lost one. The exceptions are a rebase over a
// stretch, which starts at the unit then, and a dive whose end is cut off: while a piece of it is left it ends at the
// way's last point. Every point of a way has a number of its own, so a place is told by its number
// and the expected list is kept in numbers, not in indices. Way number 0 to 3 of each row has as many stretches: a way
// without one keeps an empty list. The points themselves are not the operations' to change.
// Run by the hub's tools/selftests.js (tests/selftests.json). Arguments: --seed N, --ways N.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <string>
#include <vector>

#include "PathStretches.h"

namespace
{
namespace PS = Acore::PathStretches;
using PS::StretchKind;

int passed = 0;
int failed = 0;

void Check(bool ok, std::string const& what)
{
    if (ok)
        ++passed;
    else if (++failed <= 20)
        std::printf("FAIL %s\n", what.c_str());
}

// A stretch by the numbers of its two places
struct Named
{
    int from;
    int to;
    StretchKind kind;
};

using Way = std::vector<int>;

bool Has(Way const& way, int number) { return std::find(way.begin(), way.end(), number) != way.end(); }

void Compare(Way const& way, PS::Stretches const& stretches, std::vector<Named> const& expected,
             std::string const& name)
{
    bool same = stretches.size() == expected.size();
    for (std::size_t i = 0; same && i < stretches.size(); ++i)
    {
        PS::Stretch const& stretch = stretches[i];
        same = stretch.from < stretch.to && stretch.to < way.size() && way[stretch.from] == expected[i].from &&
               way[stretch.to] == expected[i].to && stretch.kind == expected[i].kind &&
               (!i || stretches[i - 1].to <= stretch.from);
    }
    Check(same, name);
}

void RandomRow(std::mt19937& random, int w)
{
    auto const below = [&random](std::size_t bound) { return std::uint32_t(random() % bound); };

    Way way(2 + below(60));
    int next = 0;
    for (int& number : way)
        number = next++;

    // the ends of the stretches in order; two neighbours may share a point
    std::vector<std::uint32_t> ends(2 * std::size_t(w % 4));
    for (std::uint32_t& end : ends)
        end = below(way.size());
    std::sort(ends.begin(), ends.end());
    PS::Stretches stretches;
    std::vector<Named> expected;
    for (std::size_t i = 0; i < ends.size(); i += 2)
    {
        if (ends[i] == ends[i + 1])
            continue;

        StretchKind const kind = StretchKind(below(3));
        stretches.push_back({ends[i], ends[i + 1], kind});
        expected.push_back({way[ends[i]], way[ends[i + 1]], kind});
    }

    std::string name = "way " + std::to_string(w) + ":";
    for (int step = 0; step < 8 && way.size() >= 2; ++step)
    {
        std::uint32_t const size = std::uint32_t(way.size());
        switch (below(4))
        {
            case 0:
            {
                std::uint32_t const count = 1 + below(size);
                name += " end " + std::to_string(count);
                for (Named& named : expected)
                {
                    auto const from = std::find(way.begin(), way.end(), named.from) - way.begin();
                    auto const to = std::find(way.begin(), way.end(), named.to) - way.begin();
                    if (named.kind == StretchKind::Dive && to >= std::ptrdiff_t(count) &&
                        from <= std::ptrdiff_t(count) - 2)
                        named.to = way[count - 1];
                }
                way.resize(count);
                PS::CutEnd(stretches, count);
                break;
            }
            case 1:
            {
                std::uint32_t const count = below(size);
                name += " front " + std::to_string(count);
                way.erase(way.begin(), way.begin() + count);
                PS::CutFront(stretches, count);
                break;
            }
            case 2:
            {
                std::uint32_t const at = below(size + 1);
                std::uint32_t const count = 1 + below(4);
                name += " insert " + std::to_string(count) + " at " + std::to_string(at);
                for (std::uint32_t i = 0; i < count; ++i)
                    way.insert(way.begin() + at, next++);
                PS::InsertPoints(stretches, at, count);
                break;
            }
            default:
            {
                std::uint32_t const count = below(size + 1);
                name += " rebase " + std::to_string(count);
                way.erase(way.begin(), way.begin() + count);
                for (Named& named : expected)
                    if (!Has(way, named.from) && Has(way, named.to))
                        named.from = next;
                way.insert(way.begin(), next++);
                PS::ReplaceFront(stretches, count);
                break;
            }
        }

        std::erase_if(expected, [&way](Named const& named) { return !Has(way, named.from) || !Has(way, named.to); });
        Compare(way, stretches, expected, name);
    }
}
}  // namespace

int main(int argc, char** argv)
{
    std::uint32_t seed = 20261227;
    int ways = 20000;
    for (int i = 1; i + 1 < argc; ++i)
    {
        if (!std::strcmp(argv[i], "--seed"))
            seed = std::uint32_t(std::strtoul(argv[++i], nullptr, 10));
        else if (!std::strcmp(argv[i], "--ways"))
            ways = std::atoi(argv[++i]);
    }
    std::printf("path-stretches: seed %u, %d random ways\n", seed, ways);

    std::mt19937 random(seed);
    for (int w = 0; w < ways; ++w)
        RandomRow(random, w);

    // the readers
    PS::Stretches const lake = {{0, 5, StretchKind::Lake}, {7, 8, StretchKind::Connection}};
    Check(PS::LakeEnd(lake) == 5, "a way out of a lake names its shore");
    Check(!PS::LakeEnd({}) && !PS::LakeEnd({{0, 5, StretchKind::Connection}}), "another way names no shore");
    PS::Stretches const dive = {{0, 3, StretchKind::Connection}, {4, 7, StretchKind::Dive}};
    for (std::uint32_t point = 0; point < 10; ++point)
        Check(PS::InsideDive(dive, point) == (point == 5 || point == 6),
              "point " + std::to_string(point) + " of a dive");
    for (std::uint32_t point = 0; point < 10; ++point)
        Check(PS::DivesFrom(dive, point) == (point >= 4 && point <= 6),
              "the step from point " + std::to_string(point) + " of a dive");
    PS::Stretches const jump = {{3, 5, StretchKind::Connection}};
    for (std::uint32_t point = 0; point < 10; ++point)
        Check(PS::Touches(jump, point) == (point >= 3 && point <= 5),
              "point " + std::to_string(point) + " at a connection");

    std::printf("path-stretches: %d passed, %d failed\n", passed, failed);
    return failed ? 1 : 0;
}
