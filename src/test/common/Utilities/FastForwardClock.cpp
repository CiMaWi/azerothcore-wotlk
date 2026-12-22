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

#include "FastForwardClock.h"
#include "gtest/gtest.h"
#include <thread>

namespace
{
    TimePoint const Begin = TimePoint(1h);
}

TEST(FastForwardClockTest, FollowsRealTimeUntilStarted)
{
    FastForwardClock clock;
    clock.Advance(Begin, 20ms);
    EXPECT_FALSE(clock.IsRunning());
    EXPECT_EQ(clock.At(Begin), Begin);
    EXPECT_EQ(clock.At(Begin + 10s), Begin + 10s);
}

TEST(FastForwardClockTest, StartsWithoutAJump)
{
    FastForwardClock clock;
    clock.Start(Begin);
    EXPECT_TRUE(clock.IsRunning());
    EXPECT_EQ(clock.At(Begin), Begin);
    EXPECT_EQ(clock.At(Begin + 2ms), Begin + 2ms);
}

TEST(FastForwardClockTest, LimitsTheProgressInsideATick)
{
    FastForwardClock clock;
    clock.Start(Begin);
    EXPECT_EQ(clock.At(Begin + 10s), Begin + FastForwardClock::MAX_TICK_PROGRESS);
}

TEST(FastForwardClockTest, AdvancesFromTheTimeReached)
{
    FastForwardClock clock;
    clock.Start(Begin);
    clock.Advance(Begin + 2ms, 18ms);
    EXPECT_EQ(clock.At(Begin + 2ms), Begin + 20ms);
    EXPECT_EQ(clock.At(Begin + 3ms), Begin + 21ms);

    // A tick that takes long to compute is not longer in game time
    clock.Advance(Begin + 10s, 15ms);
    EXPECT_EQ(clock.At(Begin + 10s), Begin + 40ms);
}

TEST(FastForwardClockTest, NeverRunsBackwardsForAnEarlierReading)
{
    FastForwardClock clock;
    clock.Start(Begin);
    clock.Advance(Begin + 1ms, 19ms);
    EXPECT_EQ(clock.At(Begin), Begin + 20ms);
}

TEST(FastForwardClockTest, OtherThreadsNeverSeeItRunBackwards)
{
    FastForwardClock clock;
    clock.Start(Begin);

    std::atomic<bool> stop{false};
    std::atomic<bool> backwards{false};
    std::thread reader([&]
    {
        TimePoint last = Begin;
        while (!stop)
        {
            TimePoint const now = clock.At(Begin);
            if (now < last)
                backwards = true;

            last = now;
        }
    });

    for (uint32 i = 1; i <= 200000; ++i)
        clock.Advance(Begin, 1s);

    stop = true;
    reader.join();
    EXPECT_FALSE(backwards);
    EXPECT_EQ(clock.At(Begin), Begin + 200000s);
}
