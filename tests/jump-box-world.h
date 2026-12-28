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

// A world built of boxes, for the selftests that ask arcs of it (jump-arc-ask, move-pieces).

#ifndef ACORE_TESTS_JUMP_BOX_WORLD_H
#define ACORE_TESTS_JUMP_BOX_WORLD_H

#include "JumpAsk.h"
#include <algorithm>
#include <cmath>
#include <vector>

namespace Acore::JumpArc
{
constexpr float BACKOFF = 0.3f;

struct Box
{
    float min[3];
    float max[3];

    bool Over(float x, float y) const { return x >= min[0] && x <= max[0] && y >= min[1] && y <= max[1]; }
};

// Solid boxes: rays meet their sides, feet their tops. No terrain. A pool's water fills everything under its surface
// over its box.
struct BoxWorld : CollisionProbe
{
    std::vector<Box> boxes;
    std::vector<Box> pools;
    float lowest = -1.0e9f;

    BoxWorld& Add(float minX, float maxX, float minZ, float maxZ)
    {
        boxes.push_back({{minX, -5.0f, minZ}, {maxX, 5.0f, maxZ}});
        return *this;
    }

    bool RayHit(Point const& from, Point const& to, Point& hit) const override
    {
        float const start[3] = {from.x, from.y, from.z};
        float const way[3] = {to.x - from.x, to.y - from.y, to.z - from.z};
        float nearest = 2.0f;
        for (Box const& box : boxes)
        {
            float enter = -1.0f;
            float leave = 2.0f;
            for (int axis = 0; axis < 3; ++axis)
            {
                if (std::fabs(way[axis]) < 1.0e-6f)
                {
                    if (start[axis] < box.min[axis] || start[axis] > box.max[axis])
                        enter = 3.0f;

                    continue;
                }

                float const a = (box.min[axis] - start[axis]) / way[axis];
                float const b = (box.max[axis] - start[axis]) / way[axis];
                enter = std::max(enter, std::min(a, b));
                leave = std::min(leave, std::max(a, b));
            }

            if (enter >= 0.0f && enter <= 1.0f && enter <= leave)
                nearest = std::min(nearest, enter);
        }

        if (nearest > 1.0f)
            return false;

        float const pulled = std::max(0.0f, nearest - BACKOFF / std::hypot(way[0], way[1], way[2]));
        hit = {start[0] + way[0] * pulled, start[1] + way[1] * pulled, start[2] + way[2] * pulled};
        return true;
    }

    float TerrainZ(float, float) const override { return NO_HEIGHT; }

    float FloorZ(float x, float y, float zFrom, float maxSearch) const override
    {
        float best = NO_HEIGHT;
        for (Box const& box : boxes)
            if (box.Over(x, y) && box.max[2] <= zFrom && zFrom - box.max[2] <= maxSearch)
                best = std::max(best, box.max[2]);

        return best;
    }

    float LiquidZ(float x, float y, float z) const override
    {
        for (Box const& pool : pools)
            if (pool.Over(x, y) && z >= pool.min[2] && z <= pool.max[2])
                return pool.max[2];

        return NO_HEIGHT;
    }

    float MinZ(float, float) const override { return lowest; }
};

// Polygon i + 1 covers part i on the map, within 7 yd of its top. Without parts the mesh is everywhere (polygon 99).
struct Mesh : FloorPlaces
{
    std::vector<Box> parts;

    uint64 PolygonAt(Point const& point) const override
    {
        for (std::size_t i = 0; i < parts.size(); ++i)
            if (parts[i].Over(point.x, point.y) && std::fabs(point.z - parts[i].max[2]) <= 7.0f)
                return i + 1;

        return parts.empty() ? 99 : 0;
    }
};
}  // namespace Acore::JumpArc

#endif
