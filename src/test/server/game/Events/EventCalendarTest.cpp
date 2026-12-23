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

#include "EventCalendar.h"
#include "gtest/gtest.h"
#include <algorithm>
#include <set>
#include <vector>

using namespace Acore::EventCalendar;

namespace
{
    constexpr std::int64_t Hour = 3600;
    constexpr std::int64_t T0 = 1'800'000'000;
    constexpr std::uint32_t OldCap = 60;
    constexpr std::uint32_t FullCap = 80;

    std::vector<std::uint32_t> Round(std::uint32_t levelCap)
    {
        std::vector<std::uint32_t> ids;
        for (Phase const& phase : Phases)
            if (phase.MinLevelCap <= levelCap)
                ids.push_back(phase.Id);

        return ids;
    }

    // Sessions of one length, the downtime already taken out of the clock: the phase each session has
    std::vector<std::uint32_t> Play(std::int64_t sessionHours, std::uint32_t levelCap, std::size_t sessions)
    {
        std::vector<std::uint32_t> seen;
        State state;
        for (std::size_t i = 0; i < sessions; ++i)
        {
            state = Advance(state, T0 + std::int64_t(i) * sessionHours * Hour, levelCap);
            seen.push_back(state.PhaseId);
        }

        return seen;
    }
}

TEST(EventCalendar, EverySessionLengthVisitsEveryPhaseInOrder)
{
    for (std::uint32_t levelCap : { OldCap, FullCap })
    {
        std::vector<std::uint32_t> const round = Round(levelCap);
        for (std::int64_t hours : { 1, 2, 4, 6, 10 })
        {
            std::vector<std::uint32_t> seen = Play(hours, levelCap, 300);
            seen.erase(std::unique(seen.begin(), seen.end()), seen.end());
            ASSERT_GT(seen.size(), round.size()) << hours << " h";
            for (std::size_t i = 0; i < seen.size(); ++i)
                ASSERT_EQ(seen[i], round[i % round.size()]) << hours << " h, change " << i;
        }
    }
}

TEST(EventCalendar, StartsPerRound)
{
    // PLAN 3.3 of the events plan: session hours and server starts until the first phase comes again
    for (auto const& [hours, starts] : { std::pair<std::int64_t, std::size_t>{1, 84}, {2, 45}, {4, 32}, {6, 25}, {10, 25} })
    {
        std::vector<std::uint32_t> const seen = Play(hours, OldCap, 200);
        std::size_t second = 1;
        while (!(seen[second] == seen[0] && seen[second - 1] != seen[0]))
            ++second;

        EXPECT_EQ(second, starts) << hours << " h";
    }
}

TEST(EventCalendar, OneStartMovesOnePhaseHoweverLongTheOverrun)
{
    State const state{ 1, T0 };
    State const next = Advance(state, T0 + 1000 * Hour, FullCap);
    EXPECT_EQ(next, (State{ 102, T0 + 1000 * Hour }));
    EXPECT_EQ(Advance(next, T0 + 1000 * Hour, FullCap), next);
    EXPECT_EQ(Advance(next, T0 + 1000 * Hour + 60, FullCap), next);
}

TEST(EventCalendar, PhaseEndsAtThreeQuarters)
{
    State const state{ 1, T0 };
    EXPECT_EQ(Advance(state, T0 + 6 * Hour - 1, FullCap), state);
    EXPECT_EQ(Advance(state, T0 + 6 * Hour, FullCap).PhaseId, 102u);
    State const quiet{ 102, T0 };
    EXPECT_EQ(Advance(quiet, T0 + 90 * 60 - 1, FullCap), quiet);
    EXPECT_EQ(Advance(quiet, T0 + 90 * 60, FullCap).PhaseId, 2u);
}

TEST(EventCalendar, NothingStoredOrUnknownPhaseBeginsQuiet)
{
    for (std::uint32_t id : { 0u, 77u })
    {
        State const state = Advance({ id, T0 }, T0 + 5 * Hour, FullCap);
        EXPECT_EQ(state, (State{ 101, T0 + 5 * Hour }));
        EXPECT_TRUE(IsQuiet(*Find(state.PhaseId)));
        EXPECT_FALSE(Runs(*Find(state.PhaseId), 7));
    }
}

TEST(EventCalendar, LevelCapLeavesTheThirdFairOut)
{
    EXPECT_EQ(Advance({ 10, T0 }, T0 + 8 * Hour, OldCap).PhaseId, 112u);
    EXPECT_EQ(Advance({ 10, T0 }, T0 + 8 * Hour, 70).PhaseId, 111u);
    EXPECT_EQ(Advance({ 11, T0 }, T0, OldCap).PhaseId, 112u);
}

TEST(EventCalendar, ClockSetBack)
{
    EXPECT_EQ(Advance({ 1, T0 + Hour }, T0, FullCap), (State{ 1, T0 }));
}

TEST(EventCalendar, TheListIsSound)
{
    std::set<std::uint32_t> ids;
    for (Phase const& phase : Phases)
    {
        EXPECT_TRUE(ids.insert(phase.Id).second) << phase.Id;
        EXPECT_GT(phase.Minutes, 0u);
        EXPECT_TRUE(phase.Brew >= 34 && phase.Brew <= 45) << phase.Id;
        EXPECT_FALSE(Runs(phase, 0));
        EXPECT_FALSE(Runs(phase, 91) && (Runs(phase, 24) || Runs(phase, 26)));
        for (std::uint32_t building : { 23u, 70u, 71u, 77u, 91u })
            EXPECT_TRUE(!Runs(phase, building) || IsQuiet(phase)) << phase.Id;

        for (std::uint32_t off : OffEvents)
            EXPECT_FALSE(Runs(phase, off));
    }

    EXPECT_EQ(Phases.front().MinLevelCap, 0);
}

TEST(EventCalendar, Governed)
{
    for (std::uint32_t id : { 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 14, 15, 23, 24, 26, 34, 40, 45, 50, 51, 52, 62, 63, 64,
        70, 71, 72, 77, 90, 91 })
        EXPECT_TRUE(IsGoverned(id)) << id;

    for (std::uint32_t id : { 0, 13, 16, 17, 18, 22, 25, 33, 46, 48, 53, 55, 65, 67, 73, 74, 78, 81, 92, 101, 131 })
        EXPECT_FALSE(IsGoverned(id)) << id;
}
