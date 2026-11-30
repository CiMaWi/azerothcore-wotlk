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
#include <algorithm>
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

    CellFrame CellFrame::Of(float const* bmin, float cs, float ch)
    {
        CellFrame frame;
        rcVcopy(frame.bmin, bmin);
        frame.cs = cs;
        frame.ch = ch;
        return frame;
    }

    void CellFrame::Centre(int x, int z, int top, float& worldX, float& worldY, float& worldZ) const
    {
        if (onGrid)
        {
            worldX = static_cast<float>((static_cast<double>(z0 + z) + 0.5) * cellSize);
            worldY = static_cast<float>((static_cast<double>(x0 + x) + 0.5) * cellSize);
            worldZ = static_cast<float>(static_cast<double>(y0 + top) * cellHeight);
            return;
        }
        worldX = bmin[2] + (z + 0.5f) * cs;
        worldY = bmin[0] + (x + 0.5f) * cs;
        worldZ = bmin[1] + top * ch;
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

    MarkedBox const* cellArea(std::vector<MarkedBox const*> const& areas, CellFrame const& frame, int x, int z,
                              int top)
    {
        float worldX, worldY, worldZ;
        frame.Centre(x, z, top, worldX, worldY, worldZ);
        for (auto it = areas.rbegin(); it != areas.rend(); ++it)
            if ((*it)->Contains(worldX, worldY, worldZ))
                return *it;
        return nullptr;
    }

    // rcFilterLedgeSpans with its slope check taken between the floors `reach` cells away along each axis, reached
    // cell by cell over steps of at most walkableClimb (and within walkableClimb of the span itself); the drop check
    // stays one cell away. At reach 1 it is Recast's filter, which the caller then runs instead.
    static void filterLedgeSpansReach(int walkableHeight, int walkableClimb, int reach, rcHeightfield& hf)
    {
        int const w = hf.width;
        int const h = hf.height;
        int const maxHeight = 0xffff;
        auto topOf = [](rcSpan const* s) { return s->next ? int(s->next->smin) : maxHeight; };
        std::vector<rcSpan const*> from;
        std::vector<rcSpan const*> next;
        for (int y = 0; y < h; ++y)
        {
            for (int x = 0; x < w; ++x)
            {
                for (rcSpan* s = hf.spans[x + y * w]; s; s = s->next)
                {
                    if (s->area == RC_NULL_AREA)
                        continue;
                    int const bot = int(s->smax);
                    int const top = topOf(s);
                    int minh = maxHeight;
                    int asmin = bot;
                    int asmax = bot;
                    for (int dir = 0; dir < 4; ++dir)
                    {
                        int const ox = rcGetDirOffsetX(dir);
                        int const oy = rcGetDirOffsetY(dir);
                        if (x + ox < 0 || y + oy < 0 || x + ox >= w || y + oy >= h)
                        {
                            minh = rcMin(minh, -walkableClimb - bot);
                            continue;
                        }
                        // from minus infinity to the neighbour's first span (the drop, as Recast)
                        rcSpan const* first = hf.spans[x + ox + (y + oy) * w];
                        if (rcMin(top, first ? int(first->smin) : maxHeight) - rcMax(bot, -walkableClimb) >
                            walkableHeight)
                            minh = rcMin(minh, -walkableClimb - bot);
                        from.assign(1, s);
                        bool complete = true;
                        for (int step = 1; step <= reach && !from.empty(); ++step)
                        {
                            int const cx = x + ox * step;
                            int const cy = y + oy * step;
                            if (cx < 0 || cy < 0 || cx >= w || cy >= h)
                            {
                                complete = false;
                                break;
                            }
                            next.clear();
                            for (rcSpan const* p : from)
                            {
                                int const pbot = int(p->smax);
                                int const ptop = topOf(p);
                                for (rcSpan const* ns = hf.spans[cx + cy * w]; ns; ns = ns->next)
                                {
                                    int const nbot = int(ns->smax);
                                    if (rcMin(ptop, topOf(ns)) - rcMax(pbot, nbot) <= walkableHeight)
                                        continue;
                                    if (step == 1)
                                        minh = rcMin(minh, nbot - bot);
                                    if (rcAbs(nbot - pbot) <= walkableClimb &&
                                        std::find(next.begin(), next.end(), ns) == next.end())
                                        next.push_back(ns);
                                }
                            }
                            from.swap(next);
                        }
                        if (!complete)
                            continue;
                        for (rcSpan const* p : from)
                        {
                            int const nbot = int(p->smax);
                            if (rcAbs(nbot - bot) > walkableClimb)
                                continue;
                            asmin = rcMin(asmin, nbot);
                            asmax = rcMax(asmax, nbot);
                        }
                    }
                    if (minh < -walkableClimb || asmax - asmin > walkableClimb)
                        s->area = RC_NULL_AREA;
                }
            }
        }
    }

    void filterLedgeSpans(rcContext* ctx, std::vector<MarkedBox const*> const& walkable, CellFrame const& frame,
                          int walkableHeight, int walkableClimb, int ledgeReach, rcHeightfield& hf)
    {
        std::vector<std::pair<rcSpan*, unsigned char>> kept;
        if (!walkable.empty())
            for (int y = 0; y < hf.height; ++y)
                for (int x = 0; x < hf.width; ++x)
                    for (rcSpan* span = hf.spans[x + y * hf.width]; span; span = span->next)
                        if (span->area != RC_NULL_AREA && cellArea(walkable, frame, x, y, int(span->smax)))
                            kept.emplace_back(span, span->area);
        if (ledgeReach > 1)
            filterLedgeSpansReach(walkableHeight, walkableClimb, ledgeReach, hf);
        else
            rcFilterLedgeSpans(ctx, walkableHeight, walkableClimb, hf);
        for (auto const& [span, area] : kept)
            span->area = area;
    }

    void markCells(std::vector<MarkedBox const*> const& areas, CellFrame const& frame, rcCompactHeightfield& chf)
    {
        for (int y = 0; y < chf.height; ++y)
        {
            for (int x = 0; x < chf.width; ++x)
            {
                rcCompactCell const& cell = chf.cells[x + y * chf.width];
                for (unsigned int i = cell.index, end = cell.index + cell.count; i < end; ++i)
                {
                    if (chf.areas[i] == RC_NULL_AREA)
                        continue;
                    MarkedBox const* area = cellArea(areas, frame, x, y, chf.spans[i].y);
                    if (!area)
                        continue;
                    if (area->kind == MarkedKind::Blocked)
                        chf.areas[i] = RC_NULL_AREA;
                    else if (area->kind == MarkedKind::Plain && chf.areas[i] == rasterArea(AREA_STEEP))
                        chf.areas[i] = rasterArea(AREA_GROUND);
                }
            }
        }
    }

    bool addLiquidSpan(rcContext* ctx, rcHeightfield& hf, int x, int z, unsigned short smin, unsigned short smax,
                       unsigned char area, int flagMergeThr, LiquidMerge& merge, unsigned char& stock)
    {
        // the spans rcAddSpan merges: those that overlap or touch the new span as it grows (a column's spans are
        // ordered and apart)
        bool merged = false;
        unsigned short low = smin;
        unsigned short high = smax;
        unsigned short top = smax;
        unsigned char topArea = area;
        stock = area;
        for (rcSpan const* s = hf.spans[x + z * hf.width]; s && s->smin <= high; s = s->next)
        {
            if (s->smax < low)
                continue;
            merged = true;
            low = std::min(low, static_cast<unsigned short>(s->smin));
            high = std::max(high, static_cast<unsigned short>(s->smax));
            if (std::abs(int(high) - int(s->smax)) <= flagMergeThr)
                stock = std::max(stock, static_cast<unsigned char>(s->area));
            if (s->smax > top)
            {
                top = s->smax;
                topArea = s->area;
            }
            else if (s->smax == top)
                topArea = std::max(topArea, static_cast<unsigned char>(s->area));
        }
        unsigned char result = area;
        if (!merged)
            merge = LiquidMerge::Alone;
        else if (top == smax)
        {
            merge = LiquidMerge::Surface;
            result = topArea;
        }
        else if (topArea != RC_NULL_AREA)
        {
            merge = LiquidMerge::UnderFloor;
            result = topArea;
        }
        else
        {
            merge = LiquidMerge::UnderRemoved;
            result = rasterArea(AREA_GROUND);
        }
        // a merge threshold below zero keeps the id given
        return rcAddSpan(ctx, hf, x, z, smin, smax, result, -1);
    }
}
