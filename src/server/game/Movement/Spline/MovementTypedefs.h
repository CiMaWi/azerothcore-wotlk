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

#ifndef AC_TYPEDEFS_H
#define AC_TYPEDEFS_H

#include "Common.h"
#include <atomic>

namespace G3D
{
    class Vector2;
    class Vector3;
    class Vector4;
}

namespace Movement
{
    using G3D::Vector2;
    using G3D::Vector3;
    using G3D::Vector4;

    inline uint32 SecToMS(float sec)
    {
        return static_cast<uint32>(sec * 1000.f);
    }

    inline float MSToSec(uint32 ms)
    {
        return ms / 1000.f;
    }

    float computeFallTime(float path_length, bool isSafeFall);
    float computeFallElevation(float t_passed, bool isSafeFall, float start_velocity = 0.0f);

    // Counts up to the limit, then from 0 again; every map's threads and chunk tasks take their ids from one counter
    template<class T, T limit>
    class counter
    {
    public:
        T NewId()
        {
            T last = m_counter.load(std::memory_order_relaxed);
            T next;
            do
                next = last == limit ? T(0) : T(last + 1);
            while (!m_counter.compare_exchange_weak(last, next, std::memory_order_relaxed));

            return next;
        }

        T getCurrent() const { return m_counter.load(std::memory_order_relaxed); }

    private:
        std::atomic<T> m_counter{0};
    };

    typedef counter<uint32, 0xFFFFFFFF> UInt32Counter;

    extern double gravity;
    extern UInt32Counter splineIdGen;
}

#endif // AC_TYPEDEFS_H
