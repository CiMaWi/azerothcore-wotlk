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

#include "WorldDay.h"
#include "gtest/gtest.h"

using Acore::WorldDay::DailyStreak;
using Acore::WorldDay::DailyStreakStep;
using Acore::WorldDay::DaySeconds;

namespace
{
    constexpr std::int64_t Reset = 1'000'000;

    void CheckStreak(std::int64_t day)
    {
        EXPECT_EQ(DailyStreakStep(Reset - day / 2, Reset, day), DailyStreak::Keep);
        EXPECT_EQ(DailyStreakStep(Reset - day, Reset, day), DailyStreak::Keep);
        EXPECT_EQ(DailyStreakStep(Reset - day - 1, Reset, day), DailyStreak::Advance);
        EXPECT_EQ(DailyStreakStep(Reset - 2 * day, Reset, day), DailyStreak::Advance);
        EXPECT_EQ(DailyStreakStep(Reset - 2 * day - 1, Reset, day), DailyStreak::Restart);
    }
}

TEST(WorldDayDailyStreak, RealDay)
{
    EXPECT_EQ(DaySeconds(24.0f), 86400);
    CheckStreak(DaySeconds(24.0f));
}

TEST(WorldDayDailyStreak, FourHourWorldDay)
{
    EXPECT_EQ(DaySeconds(4.0f), 14400);
    CheckStreak(DaySeconds(4.0f));
}

TEST(WorldDayDailyStreak, FourHourDayIsNotJudgedInRealDays)
{
    std::int64_t const day = DaySeconds(4.0f);
    // 20000 s before the reset: one world day passed, under two, so the streak advances (real-day constants say Keep)
    EXPECT_EQ(DailyStreakStep(Reset - 20000, Reset, day), DailyStreak::Advance);
    // 30000 s before the reset: two world days passed, the streak restarts (real-day constants say Keep)
    EXPECT_EQ(DailyStreakStep(Reset - 30000, Reset, day), DailyStreak::Restart);
}

TEST(WorldDayHolidayMail, NextDayFollowsTheWorldDay)
{
    using Acore::WorldDay::HolidayMailDelay;
    EXPECT_EQ(HolidayMailDelay(86400, DaySeconds(24.0f)), 86400u);
    EXPECT_EQ(HolidayMailDelay(86400, DaySeconds(4.0f)), 14400u);
    EXPECT_EQ(HolidayMailDelay(86400, DaySeconds(0.05f)), 180u);
    // the elders' six hours and a quest without a wait
    EXPECT_EQ(HolidayMailDelay(21600, DaySeconds(4.0f)), 21600u);
    EXPECT_EQ(HolidayMailDelay(0, DaySeconds(4.0f)), 0u);
}
