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

#ifndef _SLOW_PART_H
#define _SLOW_PART_H

#include "Define.h"
#include <chrono>

// Names a part of a thread's work that took too long, so a stall has a cause. The core cannot call a module, so a
// module's performance monitor sets the hook and the limit once at load; without a hook a scope reads no clock.
class AC_GAME_API SlowPart
{
public:
    using HookFn = void (*)(char const* name, uint32 wallMs, uint32 cpuMs);

    // Called on the scope's thread when a scope's wall time is over LimitMs
    static HookFn Hook;
    static uint32 LimitMs;

    // CPU time of the calling thread, 0 where the platform cannot tell. Windows counts it in steps of about 15.6 ms.
    static uint64 ThreadCpuNanos();

    // name must outlive the scope: a string literal
    explicit SlowPart(char const* name);
    ~SlowPart();

    SlowPart(SlowPart const&) = delete;
    SlowPart& operator=(SlowPart const&) = delete;

private:
    char const* _name;
    HookFn _hook;
    std::chrono::steady_clock::time_point _start;
    uint64 _cpuStart = 0;
};

#endif
