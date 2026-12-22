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

#ifndef ACORE_FAST_FORWARD_CLOCK_H
#define ACORE_FAST_FORWARD_CLOCK_H

#include "Define.h"
#include "Duration.h"
#include <atomic>

/// A steady clock that the world loop moves forward instead of sleeping. Equals the real clock until it is started.
/// Between two Advance() calls it follows real time for at most MAX_TICK_PROGRESS, so the length of a world tick does
/// not depend on how long the tick takes to compute. One thread calls Start() and Advance(), any thread calls At().
class AC_COMMON_API FastForwardClock
{
public:
    static constexpr Milliseconds MAX_TICK_PROGRESS = 5ms;

    void Start(TimePoint realTime);
    void Advance(TimePoint realTime, Milliseconds time);

    [[nodiscard]] bool IsRunning() const { return _running.load(std::memory_order_acquire); }
    [[nodiscard]] TimePoint At(TimePoint realTime) const;

private:
    void Publish(TimePoint realTime, TimePoint clockTime);

    std::atomic<bool> _running{false};
    // Odd while the two times below are being replaced
    std::atomic<uint32> _version{0};
    std::atomic<TimePoint::rep> _realBase{0};
    std::atomic<TimePoint::rep> _clockBase{0};
};

#endif
