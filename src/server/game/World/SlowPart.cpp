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

#include "SlowPart.h"

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <ctime>
#endif

SlowPart::HookFn SlowPart::Hook = nullptr;
uint32 SlowPart::LimitMs = 0;

uint64 SlowPart::ThreadCpuNanos()
{
#ifdef _WIN32
    FILETIME creation, exit, kernel, user;
    if (!GetThreadTimes(GetCurrentThread(), &creation, &exit, &kernel, &user))
        return 0;

    uint64 const kernelTicks = (uint64(kernel.dwHighDateTime) << 32) | kernel.dwLowDateTime;
    uint64 const userTicks = (uint64(user.dwHighDateTime) << 32) | user.dwLowDateTime;
    return (kernelTicks + userTicks) * 100;
#elif defined(CLOCK_THREAD_CPUTIME_ID)
    timespec time{};
    if (clock_gettime(CLOCK_THREAD_CPUTIME_ID, &time))
        return 0;

    return uint64(time.tv_sec) * 1000000000 + uint64(time.tv_nsec);
#else
    return 0;
#endif
}

SlowPart::SlowPart(char const* name) : _name(name), _hook(Hook)
{
    if (!_hook)
        return;

    _start = std::chrono::steady_clock::now();
    _cpuStart = ThreadCpuNanos();
}

SlowPart::~SlowPart()
{
    if (!_hook)
        return;

    auto const elapsed = std::chrono::steady_clock::now() - _start;
    uint32 const wallMs = uint32(std::chrono::duration_cast<std::chrono::milliseconds>(elapsed).count());
    if (wallMs <= LimitMs)
        return;

    _hook(_name, wallMs, uint32((ThreadCpuNanos() - _cpuStart) / 1000000));
}
