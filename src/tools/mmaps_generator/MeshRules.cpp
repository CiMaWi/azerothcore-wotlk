/*
 * This file is part of the AzerothCore Project. See AUTHORS file for Copyright information
 *
 * This program is free software; you can redistribute it and/or modify it
 * under the terms of the GNU General Public License as published by the
 * Free Software Foundation; either version 2 of the License, or (at your
 * option) any later version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT
 * ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
 * FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for
 * more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with this program. If not, see <http://www.gnu.org/licenses/>.
 */

#include "MeshRules.h"
#include <cmath>
#include <cstddef>

namespace MMAP::MeshRules
{
    bool MarkedBox::Contains(float x, float y, float z) const
    {
        if (x < minX || x > maxX || y < minY || y > maxY || z < minZ || z > maxZ)
            return false;
        if (outline.empty())
            return true;

        // even-odd rule over the outline's edges
        bool inside = false;
        for (std::size_t i = 0, j = outline.size() - 1; i < outline.size(); j = i++)
        {
            auto const& [xi, yi] = outline[i];
            auto const& [xj, yj] = outline[j];
            if ((yi > y) != (yj > y) && x < (xj - xi) * (y - yi) / (yj - yi) + xi)
                inside = !inside;
        }
        return inside;
    }

    void modAlmostUnwalkableTriangles(float playerSlopeAngle, float const* verts, int const* tris, int nt,
                                      unsigned char* areas)
    {
        float const walkableThr = std::cos(playerSlopeAngle / 180.0f * static_cast<float>(3.14159265358979323846));

        float norm[3];

        for (int i = 0; i < nt; ++i)
        {
            if (areas[i] == RC_NULL_AREA)
                continue;

            int const* tri = &tris[i * 3];

            float e0[3], e1[3];
            rcVsub(e0, &verts[tri[1] * 3], &verts[tri[0] * 3]);
            rcVsub(e1, &verts[tri[2] * 3], &verts[tri[0] * 3]);
            rcVcross(norm, e0, e1);
            rcVnormalize(norm);

            if (norm[1] <= walkableThr)
                areas[i] = AREA_STEEP;
        }
    }

    std::vector<int> walkableTriangles(std::vector<MarkedBox const*> const& areas, float const* verts, int const* tris,
                                       int nt)
    {
        std::vector<int> marked;
        if (areas.empty())
            return marked;

        for (int i = 0; i < nt; ++i)
        {
            float c[3] = { 0.0f, 0.0f, 0.0f };
            for (int k = 0; k < 3; ++k)
                rcVadd(c, c, &verts[tris[i * 3 + k] * 3]);
            for (MarkedBox const* area : areas)
            {
                if (area->Contains(c[2] / 3.0f, c[0] / 3.0f, c[1] / 3.0f))
                {
                    marked.push_back(i);
                    break;
                }
            }
        }
        return marked;
    }

    int stepFaceReach(int walkableClimb, double cellSize, double cellHeight, float steepSlopeAngle)
    {
        // the run of a face one step high at the steep angle, along the grid's diagonal in links (a link at a time
        // covers a cell's side), and two links more for the heights' rounding
        double const run = walkableClimb * cellHeight / std::tan(double(steepSlopeAngle) * 3.14159265358979323846 /
                                                                 180.0);
        return static_cast<int>(std::ceil(std::sqrt(2.0) * run / cellSize)) + 2;
    }
}
