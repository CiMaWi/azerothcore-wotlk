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
#include <algorithm>

void FastForwardClock::Start(TimePoint realTime)
{
    if (IsRunning())
        return;

    Publish(realTime, realTime);
    _running.store(true, std::memory_order_release);
}

void FastForwardClock::Advance(TimePoint realTime, Milliseconds time)
{
    if (IsRunning())
        Publish(realTime, At(realTime) + time);
}

TimePoint FastForwardClock::At(TimePoint realTime) const
{
    if (!IsRunning())
        return realTime;

    TimePoint::rep realBase = 0;
    TimePoint::rep clockBase = 0;
    uint32 version = 0;
    do
    {
        version = _version.load(std::memory_order_acquire);
        realBase = _realBase.load(std::memory_order_relaxed);
        clockBase = _clockBase.load(std::memory_order_relaxed);
        std::atomic_thread_fence(std::memory_order_acquire);
    } while ((version & 1) || version != _version.load(std::memory_order_relaxed));

    // Negative when another thread read the real clock just before the last Advance()
    TimePoint::duration const progress = realTime - TimePoint(TimePoint::duration(realBase));
    return TimePoint(TimePoint::duration(clockBase)) +
        std::clamp<TimePoint::duration>(progress, TimePoint::duration::zero(), MAX_TICK_PROGRESS);
}

void FastForwardClock::Publish(TimePoint realTime, TimePoint clockTime)
{
    uint32 const version = _version.load(std::memory_order_relaxed);
    _version.store(version + 1, std::memory_order_relaxed);
    std::atomic_thread_fence(std::memory_order_release);
    _realBase.store(realTime.time_since_epoch().count(), std::memory_order_relaxed);
    _clockBase.store(clockTime.time_since_epoch().count(), std::memory_order_relaxed);
    _version.store(version + 2, std::memory_order_release);
}
