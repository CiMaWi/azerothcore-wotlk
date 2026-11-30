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

#include "MeshBorders.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <unordered_map>

namespace MMAP::MeshBorders
{
    namespace
    {
        // A compact heightfield links a span to the 63 lowest spans of the neighbouring column (RC_NOT_CONNECTED)
        constexpr int MAX_COLUMN_FLOORS = RC_NOT_CONNECTED;

        using Clock = std::chrono::steady_clock;

        double since(Clock::time_point& mark)
        {
            Clock::time_point const now = Clock::now();
            double const seconds = std::chrono::duration<double>(now - mark).count();
            mark = now;
            return seconds;
        }

        // The cell of the map's grid that holds coordinate c: k * size <= c < (k + 1) * size by the very products
        // that place the cells' lines
        std::int64_t cellOf(double c, double size)
        {
            std::int64_t k = static_cast<std::int64_t>(std::floor(c / size));
            while (static_cast<double>(k + 1) * size <= c)
                ++k;
            while (static_cast<double>(k) * size > c)
                --k;
            return k;
        }

        constexpr int MAX_CORNERS = 16; // a triangle cut by four lines has at most 11 (two more a cut)

        struct Polygon
        {
            double v[MAX_CORNERS][3];
            int n = 0;

            void Add(double const* p)
            {
                if (n == MAX_CORNERS)
                    return;
                v[n][0] = p[0];
                v[n][1] = p[1];
                v[n][2] = p[2];
                ++n;
            }
        };

        // The two halves of Recast's dividePoly (RecastRasterization.cpp), each on its own and in double: the part
        // of a convex polygon at or beyond a line (`beyond`), or up to it. A corner on the line belongs to both.
        void keepSide(Polygon const& in, Polygon& out, double line, int axis, bool beyond)
        {
            double d[MAX_CORNERS];
            for (int i = 0; i < in.n; ++i)
                d[i] = line - in.v[i][axis];

            out.n = 0;
            for (int i = 0, j = in.n - 1; i < in.n; j = i, ++i)
            {
                bool const ina = d[j] >= 0.0;
                bool const inb = d[i] >= 0.0;
                if (ina != inb)
                {
                    double const s = d[j] / (d[j] - d[i]);
                    double const cut[3] = { in.v[j][0] + (in.v[i][0] - in.v[j][0]) * s,
                                            in.v[j][1] + (in.v[i][1] - in.v[j][1]) * s,
                                            in.v[j][2] + (in.v[i][2] - in.v[j][2]) * s };
                    out.Add(cut);
                    if (beyond ? d[i] < 0.0 : d[i] > 0.0)
                        out.Add(in.v[i]);
                }
                else if (beyond ? d[i] <= 0.0 : d[i] >= 0.0)
                    out.Add(in.v[i]);
            }
        }

        // One memory window: a heightfield over the window's own cells [x0, x1) x [z0, z1) of the tile and `margin`
        // cells round them
        struct Window
        {
            int x0 = 0;
            int x1 = 0;
            int z0 = 0;
            int z1 = 0;
            int w = 0;                // the heightfield's cells along x
            int h = 0;                // and along z
            std::int64_t gridX = 0;   // the heightfield's cell (0, 0) on the map's grid
            std::int64_t gridZ = 0;
            int traceX = -1;          // the traced column in the heightfield, or -1
            int traceZ = -1;
        };

        // The window's floor, row by row: per cell its number of floors, then the floors as TileFloor holds them
        struct WindowFloor
        {
            std::vector<std::uint32_t> rowStart;
            std::vector<std::uint8_t> count;
            std::vector<std::uint16_t> height;
            std::vector<std::uint8_t> area;
            std::vector<std::uint8_t> link;
            std::vector<RemovedSpan> removed;
        };

        // What every window of a tile shares
        struct Tile
        {
            FloorInput const* in = nullptr;
            FloorParams const* p = nullptr;
            int margin = 0;
            std::int64_t y0 = 0;   // the grid height of span height 0
            std::int64_t high = 0; // the tile's triangles in cells of height
            int stepReach = 0;     // MeshRules::stepFaceReach, 0 without the rule
            std::vector<unsigned char> solidAreas; // per solid triangle, shifted as rasterArea says
            std::vector<MeshRules::MarkedBox const*> walkable;
            std::vector<MeshRules::MarkedBox const*> cellAreas;
        };

        std::string areaText(unsigned char area)
        {
            return area == RC_NULL_AREA ? std::string("none") : std::to_string(int(MeshRules::navArea(area)));
        }

        std::string spanText(Tile const& tile, int smin, int smax, unsigned char area)
        {
            char text[96];
            std::snprintf(text, sizeof(text), "[%.2f..%.2f yd %s]",
                          static_cast<double>(tile.y0 + smin) * tile.p->cellHeight,
                          static_cast<double>(tile.y0 + smax) * tile.p->cellHeight, areaText(area).c_str());
            return text;
        }

        // the traced column's spans (world z of their bottom and top, Detour's area id or none)
        void traceColumn(Tile const& tile, Window const& win, rcHeightfield const& hf, char const* when)
        {
            if (!tile.p->trace || win.traceX < 0)
                return;
            std::string& out = *tile.p->trace;
            out += std::string("  ") + when + ":";
            for (rcSpan const* s = hf.spans[win.traceX + win.traceZ * win.w]; s; s = s->next)
                out += " " + spanText(tile, s->smin, s->smax, s->area);
            out += "\n";
        }

        void traceCompact(Tile const& tile, Window const& win, rcCompactHeightfield const& chf, char const* when)
        {
            if (!tile.p->trace || win.traceX < 0)
                return;
            std::string& out = *tile.p->trace;
            out += std::string("  ") + when + ":";
            rcCompactCell const& cell = chf.cells[win.traceX + win.traceZ * win.w];
            for (unsigned i = cell.index, end = cell.index + cell.count; i < end; ++i)
                out += " " + spanText(tile, chf.spans[i].y, chf.spans[i].y, chf.areas[i]);
            out += "\n";
        }

        // Recast's rasterizeTri on the map's grid. Recast cuts a triangle row by row from its heightfield's first row
        // and places the lines from the heightfield's own origin in float, so the same triangle leaves other spans
        // in another heightfield. Here a cell's part of the triangle is cut from the whole triangle by the cell's
        // four lines (k * cellSize), and its height is counted from the grid's height 0: the span depends on the
        // cell and the triangle alone. A triangle whose corner or edge lies on a line belongs to the cell beyond it,
        // as in Recast. A liquid's span is added by MeshRules::addLiquidSpan (a floor above the surface is ground).
        bool rasterTriangle(rcContext* ctx, float const* a, float const* b, float const* c, unsigned char area,
                            Tile const& tile, Window const& win, rcHeightfield& hf, bool liquid, FloorStats& stats)
        {
            double const cs = tile.p->cellSize;
            double const ch = tile.p->cellHeight;
            Polygon tri;
            for (float const* v : { a, b, c })
            {
                double const p[3] = { double(v[0]), double(v[1]), double(v[2]) };
                tri.Add(p);
            }
            double const minZ = std::min({ tri.v[0][2], tri.v[1][2], tri.v[2][2] });
            double const maxZ = std::max({ tri.v[0][2], tri.v[1][2], tri.v[2][2] });
            std::int64_t const zFirst = std::max(cellOf(minZ, cs), win.gridZ);
            std::int64_t const zLast = std::min(cellOf(maxZ, cs), win.gridZ + win.h - 1);

            Polygon beyond;
            Polygon row;
            Polygon cell;
            for (std::int64_t gz = zFirst; gz <= zLast; ++gz)
            {
                keepSide(tri, beyond, static_cast<double>(gz) * cs, 2, true);
                if (beyond.n < 3)
                    continue;
                keepSide(beyond, row, static_cast<double>(gz + 1) * cs, 2, false);
                if (row.n < 3)
                    continue;

                double minX = row.v[0][0];
                double maxX = row.v[0][0];
                for (int i = 1; i < row.n; ++i)
                {
                    minX = std::min(minX, row.v[i][0]);
                    maxX = std::max(maxX, row.v[i][0]);
                }
                std::int64_t const xFirst = std::max(cellOf(minX, cs), win.gridX);
                std::int64_t const xLast = std::min(cellOf(maxX, cs), win.gridX + win.w - 1);
                for (std::int64_t gx = xFirst; gx <= xLast; ++gx)
                {
                    keepSide(row, beyond, static_cast<double>(gx) * cs, 0, true);
                    if (beyond.n < 3)
                        continue;
                    keepSide(beyond, cell, static_cast<double>(gx + 1) * cs, 0, false);
                    if (cell.n < 3)
                        continue;

                    double low = cell.v[0][1];
                    double top = cell.v[0][1];
                    for (int i = 1; i < cell.n; ++i)
                    {
                        low = std::min(low, cell.v[i][1]);
                        top = std::max(top, cell.v[i][1]);
                    }
                    std::int64_t smin = static_cast<std::int64_t>(std::floor(low / ch)) - tile.y0;
                    std::int64_t smax = static_cast<std::int64_t>(std::ceil(top / ch)) - tile.y0;
                    if (smax < 0 || smin > tile.high)
                        continue;
                    smin = std::clamp<std::int64_t>(smin, 0, RC_SPAN_MAX_HEIGHT);
                    smax = std::clamp<std::int64_t>(smax, smin + 1, RC_SPAN_MAX_HEIGHT);
                    int const hx = static_cast<int>(gx - win.gridX);
                    int const hz = static_cast<int>(gz - win.gridZ);
                    unsigned short const lo = static_cast<unsigned short>(smin);
                    unsigned short const hi = static_cast<unsigned short>(smax);
                    if (!liquid)
                    {
                        if (!rcAddSpan(ctx, hf, hx, hz, lo, hi, area, tile.p->walkableClimb))
                            return false;
                        continue;
                    }
                    MeshRules::LiquidMerge merge = MeshRules::LiquidMerge::Alone;
                    unsigned char stock = RC_NULL_AREA;
                    if (!MeshRules::addLiquidSpan(ctx, hf, hx, hz, lo, hi, area, tile.p->walkableClimb, merge, stock))
                        return false;
                    if (hx >= tile.margin && hz >= tile.margin && hx < win.w - tile.margin && hz < win.h - tile.margin)
                    {
                        stats.liquidUnderFloor += merge == MeshRules::LiquidMerge::UnderFloor ? 1 : 0;
                        stats.liquidUnderRemoved += merge == MeshRules::LiquidMerge::UnderRemoved ? 1 : 0;
                    }
                    if (hx == win.traceX && hz == win.traceZ)
                    {
                        static char const* const names[4] = { "touches no span", "its top is the top",
                                                               "under a floor above the surface",
                                                               "under a top that was no floor" };
                        *tile.p->trace += "  liquid " + spanText(tile, lo, hi, area) + ": " +
                                          names[static_cast<int>(merge)] + ", Recast's merge gives area " +
                                          areaText(stock) + "\n";
                        traceColumn(tile, win, hf, "  column now");
                    }
                }
            }
            return true;
        }

        // Per window the triangles that reach it or its margin, in the triangles' own order (the order in which
        // spans meet decides the area where two surfaces lie within the climb height)
        std::vector<std::vector<int>> windowLists(float const* verts, int const* tris, int nt, Tile const& tile,
                                                  int windows)
        {
            FloorParams const& p = *tile.p;
            std::vector<std::vector<int>> lists(static_cast<std::size_t>(windows) * static_cast<std::size_t>(windows));
            for (int t = 0; t < nt; ++t)
            {
                float const* a = &verts[tris[t * 3] * 3];
                float const* b = &verts[tris[t * 3 + 1] * 3];
                float const* c = &verts[tris[t * 3 + 2] * 3];
                std::int64_t const ax = cellOf(std::min({ a[0], b[0], c[0] }), p.cellSize) - p.cellX0;
                std::int64_t const bx = cellOf(std::max({ a[0], b[0], c[0] }), p.cellSize) - p.cellX0;
                std::int64_t const az = cellOf(std::min({ a[2], b[2], c[2] }), p.cellSize) - p.cellZ0;
                std::int64_t const bz = cellOf(std::max({ a[2], b[2], c[2] }), p.cellSize) - p.cellZ0;
                if (bx < -tile.margin || bz < -tile.margin || ax >= p.cells + tile.margin ||
                    az >= p.cells + tile.margin)
                    continue;
                auto firstWindow = [&](std::int64_t cell)
                {
                    return cell <= tile.margin ? 0 : static_cast<int>((cell - tile.margin) / p.window);
                };
                auto lastWindow = [&](std::int64_t cell)
                {
                    return static_cast<int>(std::min<std::int64_t>((cell + tile.margin) / p.window, windows - 1));
                };
                for (int j = firstWindow(az), j1 = lastWindow(bz); j <= j1; ++j)
                    for (int i = firstWindow(ax), i1 = lastWindow(bx); i <= i1; ++i)
                        lists[static_cast<std::size_t>(i) + static_cast<std::size_t>(j) *
                                                                static_cast<std::size_t>(windows)].push_back(t);
            }
            return lists;
        }

        bool buildWindow(rcContext& ctx, Tile const& tile, Window const& win, std::vector<int> const& solid,
                         std::vector<int> const& liquid, WindowFloor& out, FloorStats& stats, std::string& error)
        {
            FloorInput const& in = *tile.in;
            FloorParams const& p = *tile.p;
            Clock::time_point mark = Clock::now();

            std::unique_ptr<rcHeightfield, void (*)(rcHeightfield*)> hf(rcAllocHeightfield(), rcFreeHeightField);
            // the bounds only describe the window (nothing below reads them to place a cell)
            float const bmin[3] = { static_cast<float>(static_cast<double>(win.gridX) * p.cellSize),
                                    static_cast<float>(static_cast<double>(tile.y0) * p.cellHeight),
                                    static_cast<float>(static_cast<double>(win.gridZ) * p.cellSize) };
            float const bmax[3] = { static_cast<float>(static_cast<double>(win.gridX + win.w) * p.cellSize),
                                    static_cast<float>(static_cast<double>(tile.y0 + tile.high) * p.cellHeight),
                                    static_cast<float>(static_cast<double>(win.gridZ + win.h) * p.cellSize) };
            if (!hf || !rcCreateHeightfield(&ctx, *hf, win.w, win.h, bmin, bmax, static_cast<float>(p.cellSize),
                                            static_cast<float>(p.cellHeight)))
            {
                error = "out of memory for a window's heightfield";
                return false;
            }
            MeshRules::CellFrame frame;
            frame.onGrid = true;
            frame.cellSize = p.cellSize;
            frame.cellHeight = p.cellHeight;
            frame.x0 = win.gridX;
            frame.z0 = win.gridZ;
            frame.y0 = tile.y0;

            int const cellsX = win.x1 - win.x0;
            int const cellsZ = win.z1 - win.z0;
            auto columnOf = [&](int x, int z)
            {
                return static_cast<std::uint32_t>(win.x0 + x) +
                       static_cast<std::uint32_t>(win.z0 + z) * static_cast<std::uint32_t>(p.cells);
            };
            // Which walkable spans of the window's own cells a step takes (PA.14): the walkable state of every span
            // in a fixed order, compared after the step (the steps change ids only, not the spans)
            std::vector<std::uint8_t> walkable;
            auto taken = [&](int cause)
            {
                std::size_t k = 0;
                for (int z = 0; z < cellsZ; ++z)
                    for (int x = 0; x < cellsX; ++x)
                        for (rcSpan const* s = hf->spans[x + tile.margin + (z + tile.margin) * win.w]; s;
                             s = s->next, ++k)
                        {
                            bool const now = s->area != RC_NULL_AREA;
                            if (cause < 0)
                                walkable.push_back(now ? 1 : 0);
                            else if (walkable[k] && !now)
                                out.removed.push_back({ columnOf(x, z), static_cast<std::uint16_t>(s->smax),
                                                        static_cast<std::uint8_t>(cause) });
                            walkable[k] = now ? 1 : 0;
                        }
            };

            // the front half in the sub-tile build's order (MapBuilder.cpp, buildMoveMapTile): solid triangles, the
            // three filters, then the liquid, which no filter may take
            bool ok = true;
            for (int t : solid)
                ok = ok && rasterTriangle(&ctx, &in.solidVerts[in.solidTris[t * 3] * 3],
                                          &in.solidVerts[in.solidTris[t * 3 + 1] * 3],
                                          &in.solidVerts[in.solidTris[t * 3 + 2] * 3],
                                          tile.solidAreas[static_cast<std::size_t>(t)], tile, win, *hf, false, stats);
            stats.rasterSeconds += since(mark);
            traceColumn(tile, win, *hf, "solid");
            rcFilterLowHangingWalkableObstacles(&ctx, p.walkableClimb, *hf);
            traceColumn(tile, win, *hf, "low hanging obstacles");
            taken(-1);
            MeshRules::filterLedgeSpans(&ctx, tile.walkable, frame, p.walkableHeight, p.walkableClimb, p.ledgeReach,
                                        *hf);
            taken(CUT_LEDGE);
            traceColumn(tile, win, *hf, "ledges");
            rcFilterWalkableLowHeightSpans(&ctx, p.walkableHeight, *hf);
            taken(CUT_LOW_CEILING);
            traceColumn(tile, win, *hf, "low ceilings");
            stats.filterSeconds += since(mark);
            for (int t : liquid)
                ok = ok && rasterTriangle(&ctx, &in.liquidVerts[in.liquidTris[t * 3] * 3],
                                          &in.liquidVerts[in.liquidTris[t * 3 + 1] * 3],
                                          &in.liquidVerts[in.liquidTris[t * 3 + 2] * 3],
                                          MeshRules::rasterArea(in.liquidAreas[t]), tile, win, *hf, true, stats);
            stats.rasterSeconds += since(mark);
            traceColumn(tile, win, *hf, "liquids");
            // a removed span that a liquid's merge made floor again (its top is a walkable span's) is no loss
            auto floorAgain = [&](RemovedSpan const& r)
            {
                int const x = static_cast<int>(r.column % static_cast<std::uint32_t>(p.cells)) - win.x0;
                int const z = static_cast<int>(r.column / static_cast<std::uint32_t>(p.cells)) - win.z0;
                for (rcSpan const* s = hf->spans[x + tile.margin + (z + tile.margin) * win.w]; s; s = s->next)
                    if (s->smax == r.height && s->area != RC_NULL_AREA)
                        return true;
                return false;
            };
            if (!liquid.empty())
                out.removed.erase(std::remove_if(out.removed.begin(), out.removed.end(), floorAgain),
                                  out.removed.end());
            if (!ok)
            {
                error = "out of memory for a window's spans";
                return false;
            }

            // Recast's limits, which it passes silently: a compact heightfield indexes its spans in 24 bits and
            // links a span to the 63 lowest of the neighbouring column
            std::uint64_t spans = 0;
            int most = 0;
            for (int i = 0, n = win.w * win.h; i < n; ++i)
            {
                int walkable = 0;
                for (rcSpan const* s = hf->spans[i]; s; s = s->next)
                    walkable += s->area != RC_NULL_AREA ? 1 : 0;
                spans += static_cast<std::uint64_t>(walkable);
                most = std::max(most, walkable);
            }
            if (most > MAX_COLUMN_FLOORS)
            {
                error = "a column holds " + std::to_string(most) + " floors above each other, a compact heightfield "
                        "links " + std::to_string(MAX_COLUMN_FLOORS);
                return false;
            }
            if (spans > p.maxWindowSpans)
            {
                error = "a memory window holds " + std::to_string(spans) + " walkable spans, a compact heightfield "
                        "indexes " + std::to_string(p.maxWindowSpans) + ": take a smaller window";
                return false;
            }
            stats.peakWindowSpans = std::max(stats.peakWindowSpans, static_cast<std::uint32_t>(spans));

            std::unique_ptr<rcCompactHeightfield, void (*)(rcCompactHeightfield*)> chf(rcAllocCompactHeightfield(),
                                                                                      rcFreeCompactHeightfield);
            if (!chf || !rcBuildCompactHeightfield(&ctx, p.walkableHeight, p.walkableClimb, *hf, *chf))
            {
                error = "out of memory for a window's compact heightfield";
                return false;
            }
            hf.reset();
            auto takenCompact = [&](int cause)
            {
                std::size_t k = 0;
                for (int z = 0; z < cellsZ; ++z)
                {
                    for (int x = 0; x < cellsX; ++x)
                    {
                        rcCompactCell const& cell = chf->cells[x + tile.margin + (z + tile.margin) * win.w];
                        for (unsigned i = cell.index, end = cell.index + cell.count; i < end; ++i, ++k)
                        {
                            bool const now = chf->areas[i] != RC_NULL_AREA;
                            if (cause < 0)
                                walkable.push_back(now ? 1 : 0);
                            else if (walkable[k] && !now)
                                out.removed.push_back({ columnOf(x, z), static_cast<std::uint16_t>(chf->spans[i].y),
                                                        static_cast<std::uint8_t>(cause) });
                            walkable[k] = now ? 1 : 0;
                        }
                    }
                }
            };
            traceCompact(tile, win, *chf, "compact");
            if (tile.stepReach > 0)
            {
                MeshRules::StepFaces faces(p.walkableClimb, tile.stepReach);
                if (p.trace && win.traceX >= 0)
                {
                    rcCompactCell const& cell = chf->cells[win.traceX + win.traceZ * win.w];
                    for (unsigned i = cell.index, end = cell.index + cell.count; i < end; ++i)
                    {
                        if (chf->areas[i] != MeshRules::rasterArea(MeshRules::AREA_STEEP))
                            continue;
                        int lower = 0;
                        int upper = 0;
                        bool const step = faces.IsStep(*chf, win.traceX, win.traceZ, static_cast<int>(i), lower, upper);
                        char text[160];
                        std::snprintf(text, sizeof(text), "  step face at %.2f yd: lower %.2f, upper %.2f yd: %s\n",
                                      static_cast<double>(tile.y0 + chf->spans[i].y) * p.cellHeight,
                                      static_cast<double>(tile.y0 + lower) * p.cellHeight,
                                      static_cast<double>(tile.y0 + upper) * p.cellHeight,
                                      step ? "a step, ground" : "above one step, steep");
                        *p.trace += text;
                    }
                }
                std::uint64_t kept = 0;
                stats.stepFacesFreed += faces.Free(*chf, tile.margin, tile.margin, tile.margin + cellsX,
                                                   tile.margin + cellsZ, kept);
                stats.steepKept += kept;
                traceCompact(tile, win, *chf, "step faces");
            }
            walkable.clear();
            takenCompact(-1);
            if (!tile.cellAreas.empty())
                MeshRules::markCells(tile.cellAreas, frame, *chf);
            takenCompact(CUT_BLOCKED);
            traceCompact(tile, win, *chf, "marked areas");
            if (!rcErodeWalkableArea(&ctx, p.walkableRadius, *chf))
            {
                error = "out of memory for a window's erosion";
                return false;
            }
            takenCompact(CUT_RADIUS);
            traceCompact(tile, win, *chf, "radius");
            stats.compactSeconds += since(mark);

            // the window's own cells into the table's form
            out.rowStart.reserve(static_cast<std::size_t>(cellsZ) + 1);
            out.count.reserve(static_cast<std::size_t>(cellsX) * static_cast<std::size_t>(cellsZ));
            for (int z = 0; z < cellsZ; ++z)
            {
                out.rowStart.push_back(static_cast<std::uint32_t>(out.height.size()));
                for (int x = 0; x < cellsX; ++x)
                {
                    int const hx = x + tile.margin;
                    int const hz = z + tile.margin;
                    rcCompactCell const& cell = chf->cells[hx + hz * win.w];
                    std::uint8_t floors = 0;
                    for (unsigned i = cell.index, end = cell.index + cell.count; i < end; ++i)
                    {
                        if (chf->areas[i] == RC_NULL_AREA)
                            continue;
                        ++floors;
                        out.height.push_back(chf->spans[i].y);
                        out.area.push_back(MeshRules::navArea(chf->areas[i]));
                        for (int dir = 0; dir < 4; ++dir)
                        {
                            std::uint8_t link = LINK_NONE;
                            int const con = rcGetCon(chf->spans[i], dir);
                            if (con != RC_NOT_CONNECTED)
                            {
                                int const ox = rcGetDirOffsetX(dir);
                                int const oz = rcGetDirOffsetY(dir);
                                rcCompactCell const& to = chf->cells[hx + ox + (hz + oz) * win.w];
                                unsigned const target = to.index + static_cast<unsigned>(con);
                                if (chf->areas[target] != RC_NULL_AREA)
                                {
                                    int const tx = win.x0 + x + ox;
                                    int const tz = win.z0 + z + oz;
                                    int below = 0;
                                    for (unsigned k = to.index; k < target; ++k)
                                        below += chf->areas[k] != RC_NULL_AREA ? 1 : 0;
                                    link = tx < 0 || tz < 0 || tx >= p.cells || tz >= p.cells
                                               ? LINK_OFF_TILE
                                               : static_cast<std::uint8_t>(below);
                                }
                            }
                            out.link.push_back(link);
                        }
                    }
                    out.count.push_back(floors);
                    stats.maxFloorsInColumn = std::max(stats.maxFloorsInColumn, int(floors));
                }
            }
            out.rowStart.push_back(static_cast<std::uint32_t>(out.height.size()));
            stats.tableSeconds += since(mark);
            return true;
        }
    }

    int floorMargin(FloorParams const& params)
    {
        if (params.margin >= 0)
            return params.margin;
        int const faces = params.stepFaces ? MeshRules::stepFaceReach(params.walkableClimb, params.cellSize,
                                                                      params.cellHeight, params.steepSlopeAngle) + 1
                                           : 0;
        return std::max(params.walkableRadius, faces) + params.ledgeReach + 1;
    }

    int inputSquares(FloorParams const& params)
    {
        double const square = static_cast<double>(533.3333f) / 128.0;
        return static_cast<int>(std::ceil((floorMargin(params) + 1) * params.cellSize / square - 1e-9));
    }

    bool takesSquare(int dx, int dz, int sx, int sz, int squares)
    {
        auto reaches = [squares](int d, int s) { return d == 0 || (d > 0 ? s < squares : s >= 128 - squares); };
        return reaches(dx, sx) && reaches(dz, sz);
    }

    std::uint32_t TileFloor::Neighbour(std::uint32_t floor, int x, int z, int dir) const
    {
        std::uint8_t const to = link[floor * std::size_t(4) + static_cast<std::size_t>(dir)];
        if (to >= LINK_OFF_TILE)
            return NO_FLOOR;
        std::size_t const column = static_cast<std::size_t>(x + rcGetDirOffsetX(dir)) +
                                   static_cast<std::size_t>(z + rcGetDirOffsetY(dir)) * static_cast<std::size_t>(size);
        return first[column] + to;
    }

    bool buildTileFloor(FloorInput const& input, FloorParams const& params, TileFloor& floor, FloorStats& stats,
                        std::string& error)
    {
        floor = TileFloor();
        stats = FloorStats();
        error.clear();
        if (params.cells <= 0 || params.cellSize <= 0.0 || params.cellHeight <= 0.0 || params.window <= 0 ||
            params.walkableHeight < 1 || params.walkableClimb < 0 || params.walkableRadius < 0 ||
            params.ledgeReach < 1)
        {
            error = "the floor's parameters are not a grid and a walker";
            return false;
        }

        Tile tile;
        tile.in = &input;
        tile.p = &params;
        // What a cell's floor depends on: the ledge filter reads `ledgeReach` cells away, a link the neighbouring
        // cell, the erosion the cells nearer than the radius, and a link's end is itself eroded or not.
        tile.margin = floorMargin(params);
        tile.stepReach = params.stepFaces ? MeshRules::stepFaceReach(params.walkableClimb, params.cellSize,
                                                                     params.cellHeight, params.steepSlopeAngle)
                                          : 0;
        stats.margin = tile.margin;

        std::size_t const columns = static_cast<std::size_t>(params.cells) * static_cast<std::size_t>(params.cells);
        floor.size = params.cells;
        floor.cellSize = params.cellSize;
        floor.cellHeight = params.cellHeight;
        floor.cellX0 = params.cellX0;
        floor.cellZ0 = params.cellZ0;

        double minY = 0.0;
        double maxY = 0.0;
        bool any = false;
        auto reach = [&](float const* verts, int count)
        {
            for (int i = 0; i < count; ++i)
            {
                double const y = verts[i * 3 + 1];
                minY = any ? std::min(minY, y) : y;
                maxY = any ? std::max(maxY, y) : y;
                any = true;
            }
        };
        reach(input.solidVerts, input.solidVertCount);
        reach(input.liquidVerts, input.liquidVertCount);
        if (!any)
        {
            floor.first.assign(columns + 1, 0);
            return true;
        }
        // span height 0 lies on the grid, one cell below the lowest triangle: the same floor has the same grid
        // height in every tile
        tile.y0 = static_cast<std::int64_t>(std::floor(minY / params.cellHeight)) - 1;
        tile.high = static_cast<std::int64_t>(std::ceil(maxY / params.cellHeight)) - tile.y0 + 1;
        floor.cellY0 = tile.y0;
        if (tile.high + params.walkableHeight + 2 > RC_SPAN_MAX_HEIGHT)
        {
            error = "the tile's triangles lie over " + std::to_string(tile.high) + " cells of height, a span holds " +
                    std::to_string(RC_SPAN_MAX_HEIGHT) + ": the tile is too high for this cell";
            return false;
        }

        rcContext ctx(false);
        if (input.marked)
            for (MeshRules::MarkedBox const& box : *input.marked)
                (box.kind == MeshRules::MarkedKind::Walkable ? tile.walkable : tile.cellAreas).push_back(&box);

        // the triangles' areas as the sub-tile build sets them: ground, none beyond the slope angle, the steep tag,
        // ground in a walkable area, and the ids in the order of the rasterization
        tile.solidAreas.assign(static_cast<std::size_t>(input.solidTriCount), MeshRules::AREA_GROUND);
        rcClearUnwalkableTriangles(&ctx, params.walkableSlopeAngle, input.solidVerts, input.solidVertCount,
                                   input.solidTris, input.solidTriCount, tile.solidAreas.data());
        MeshRules::modAlmostUnwalkableTriangles(params.steepSlopeAngle, input.solidVerts, input.solidTris,
                                                input.solidTriCount, tile.solidAreas.data());
        for (int t : MeshRules::walkableTriangles(tile.walkable, input.solidVerts, input.solidTris,
                                                  input.solidTriCount))
            tile.solidAreas[static_cast<std::size_t>(t)] = MeshRules::AREA_GROUND;
        for (unsigned char& area : tile.solidAreas)
            area = MeshRules::rasterArea(area);

        int const windows = (params.cells + params.window - 1) / params.window;
        std::vector<std::vector<int>> const solid =
            windowLists(input.solidVerts, input.solidTris, input.solidTriCount, tile, windows);
        std::vector<std::vector<int>> const liquid =
            windowLists(input.liquidVerts, input.liquidTris, input.liquidTriCount, tile, windows);

        // a guess that spares the tables their growth: a floor in every column and a fifth more
        std::size_t const guess = columns + columns / 5;
        floor.first.reserve(columns + 1);
        floor.height.reserve(guess);
        floor.area.reserve(guess);
        floor.link.reserve(guess * 4);
        floor.first.push_back(0);

        // a row of windows at a time, then its rows of cells into the tile's table in the table's order
        std::vector<Window> wins(static_cast<std::size_t>(windows));
        for (int j = 0; j < windows; ++j)
        {
            std::vector<WindowFloor> band(static_cast<std::size_t>(windows));
            for (int i = 0; i < windows; ++i)
            {
                Window& win = wins[static_cast<std::size_t>(i)];
                win.x0 = i * params.window;
                win.x1 = std::min(win.x0 + params.window, params.cells);
                win.z0 = j * params.window;
                win.z1 = std::min(win.z0 + params.window, params.cells);
                win.w = win.x1 - win.x0 + 2 * tile.margin;
                win.h = win.z1 - win.z0 + 2 * tile.margin;
                win.gridX = params.cellX0 + win.x0 - tile.margin;
                win.gridZ = params.cellZ0 + win.z0 - tile.margin;
                bool const traced = params.trace && params.traceX >= win.x0 && params.traceX < win.x1 &&
                                    params.traceZ >= win.z0 && params.traceZ < win.z1;
                win.traceX = traced ? params.traceX - win.x0 + tile.margin : -1;
                win.traceZ = traced ? params.traceZ - win.z0 + tile.margin : -1;
                std::size_t const at = static_cast<std::size_t>(i) + static_cast<std::size_t>(j) *
                                                                         static_cast<std::size_t>(windows);
                if (!buildWindow(ctx, tile, win, solid[at], liquid[at], band[static_cast<std::size_t>(i)], stats,
                                 error))
                    return false;
                ++stats.windows;
            }

            Clock::time_point mark = Clock::now();
            for (int z = wins[0].z0; z < wins[0].z1; ++z)
            {
                std::size_t const row = static_cast<std::size_t>(z - wins[0].z0);
                for (int i = 0; i < windows; ++i)
                {
                    Window const& win = wins[static_cast<std::size_t>(i)];
                    WindowFloor const& part = band[static_cast<std::size_t>(i)];
                    std::size_t const cellsX = static_cast<std::size_t>(win.x1 - win.x0);
                    std::uint32_t at = static_cast<std::uint32_t>(floor.height.size());
                    for (std::size_t x = 0; x < cellsX; ++x)
                    {
                        at += part.count[row * cellsX + x];
                        floor.first.push_back(at);
                    }
                    std::size_t const begin = part.rowStart[row];
                    std::size_t const end = part.rowStart[row + 1];
                    if (floor.height.size() + (end - begin) >= NO_FLOOR)
                    {
                        error = "the tile holds more floors than its table counts";
                        return false;
                    }
                    floor.height.insert(floor.height.end(), part.height.data() + begin, part.height.data() + end);
                    floor.area.insert(floor.area.end(), part.area.data() + begin, part.area.data() + end);
                    floor.link.insert(floor.link.end(), part.link.data() + begin * 4, part.link.data() + end * 4);
                }
            }
            for (WindowFloor const& part : band)
                floor.removed.insert(floor.removed.end(), part.removed.begin(), part.removed.end());
            stats.tableSeconds += since(mark);
        }
        // the removed spans in an order no window size changes: by column, height and cause
        std::sort(floor.removed.begin(), floor.removed.end(),
                  [](RemovedSpan const& a, RemovedSpan const& b)
                  {
                      if (a.column != b.column)
                          return a.column < b.column;
                      return a.height != b.height ? a.height < b.height : a.cause < b.cause;
                  });
        for (RemovedSpan const& r : floor.removed)
            ++stats.removed[r.cause];
        return true;
    }

    namespace
    {
        constexpr int DIR_X[4] = { -1, 0, 1, 0 }; // Recast's directions
        constexpr int DIR_Z[4] = { 0, 1, 0, -1 };
        // The four columns round the corner (px, pz) in the order of a walk round it: column (px + QUAD_X[q],
        // pz + QUAD_Z[q]). QUAD_ON is the direction from a column to the next one, QUAD_BACK to the one before.
        constexpr int QUAD_X[4] = { -1, 0, 0, -1 };
        constexpr int QUAD_Z[4] = { -1, -1, 0, 0 };
        constexpr int QUAD_ON[4] = { 2, 1, 0, 3 };
        constexpr int QUAD_BACK[4] = { 1, 0, 3, 2 };
        constexpr int MAX_CORNER_STEPS = 4 * 256;
        constexpr int MAX_TABLE_SIZE = 32000; // corners and cell sides are numbered in 32 bits
        constexpr std::uint32_t SIDE_VOID = 0xffffffffu;
        constexpr std::uint32_t SIDE_BEYOND = 0x80000000u;

        // The floors that meet at a corner
        struct Corner
        {
            std::uint32_t at[4] = { NO_FLOOR, NO_FLOOR, NO_FLOOR, NO_FLOOR }; // by column round the corner
            std::uint32_t lowest = NO_FLOOR; // the lowest floor index of them: the corner's name
            std::uint16_t height = 0;        // the lowest height of them
            bool stacked = false;            // they wind round the corner into a column twice
        };

        struct Table
        {
            TileFloor const& f;
            std::vector<std::uint32_t> const& pieceOf;
            int size;
            int apron;
            int climb;
            int reach;

            Table(TileFloor const& floor, std::vector<std::uint32_t> const& pieces, BorderParams const& params)
                : f(floor), pieceOf(pieces), size(floor.size), apron(params.apron), climb(params.walkableClimb),
                  reach(std::max(1, params.selfReach))
            {
            }

            bool inTable(int x, int z) const { return x >= 0 && z >= 0 && x < size && z < size; }
            bool own(int x, int z) const { return x >= apron && z >= apron && x < size - apron && z < size - apron; }

            std::size_t column(int x, int z) const
            {
                return static_cast<std::size_t>(x) + static_cast<std::size_t>(z) * static_cast<std::size_t>(size);
            }

            // the floor that floor i of column (x, z) steps onto in a direction and that steps back onto it
            std::uint32_t mutual(std::uint32_t i, int x, int z, int dir) const
            {
                std::uint32_t const to = f.Neighbour(i, x, z, dir);
                if (to == NO_FLOOR)
                    return NO_FLOOR;
                return f.Neighbour(to, x + DIR_X[dir], z + DIR_Z[dir], dir ^ 2) == i ? to : NO_FLOOR;
            }

            // the piece's floor in a column
            std::uint32_t pieceFloor(int x, int z, std::uint32_t piece) const
            {
                std::size_t const c = column(x, z);
                for (std::uint32_t k = f.first[c]; k < f.first[c + 1]; ++k)
                    if (pieceOf[k] == piece)
                        return k;
                return NO_FLOOR;
            }

            // For a floor with none beside it at the corner: the floor diagonally across that is alone there too
            // and within the climb, the nearest in height (the lower of two as near)
            std::uint32_t facing(std::uint32_t i, int quad, int px, int pz) const
            {
                int const across = (quad + 2) & 3;
                int const ox = px + QUAD_X[across];
                int const oz = pz + QUAD_Z[across];
                if (!inTable(ox, oz))
                    return NO_FLOOR;
                std::uint32_t best = NO_FLOOR;
                int bestGap = climb + 1;
                std::size_t const c = column(ox, oz);
                for (std::uint32_t k = f.first[c]; k < f.first[c + 1]; ++k)
                {
                    int const gap = std::abs(static_cast<int>(f.height[k]) - static_cast<int>(f.height[i]));
                    if (gap >= bestGap || mutual(k, ox, oz, QUAD_ON[across]) != NO_FLOOR ||
                        mutual(k, ox, oz, QUAD_BACK[across]) != NO_FLOOR)
                        continue;
                    best = k;
                    bestGap = gap;
                }
                return best;
            }

            // the floors that meet floor i at the corner (px, pz); the floor's column is `quad` of the corner's
            Corner corner(std::uint32_t i, int quad, int px, int pz) const
            {
                Corner c;
                c.at[quad] = i;
                c.lowest = i;
                c.height = f.height[i];
                bool round = false;
                for (int way = 0; way < 2 && !round; ++way)
                {
                    int const* const dirs = way ? QUAD_BACK : QUAD_ON;
                    int const turn = way ? 3 : 1;
                    std::uint32_t cur = i;
                    int q = quad;
                    for (int steps = 0; steps < MAX_CORNER_STEPS; ++steps)
                    {
                        std::uint32_t const next = mutual(cur, px + QUAD_X[q], pz + QUAD_Z[q], dirs[q]);
                        if (next == NO_FLOOR)
                            break;
                        if (next == i)
                        {
                            round = true;
                            break;
                        }
                        q = (q + turn) & 3;
                        if (c.at[q] == NO_FLOOR)
                            c.at[q] = next;
                        else
                            c.stacked = true;
                        c.lowest = std::min(c.lowest, next);
                        c.height = std::min(c.height, f.height[next]);
                        cur = next;
                    }
                }
                int const across = (quad + 2) & 3;
                if (!round && c.at[(quad + 1) & 3] == NO_FLOOR && c.at[(quad + 3) & 3] == NO_FLOOR)
                {
                    std::uint32_t const other = facing(i, quad, px, pz);
                    if (other != NO_FLOOR && facing(other, across, px, pz) == i)
                    {
                        c.at[across] = other;
                        c.lowest = std::min(c.lowest, other);
                        c.height = std::min(c.height, f.height[other]);
                    }
                }
                return c;
            }

            // whether the piece can take floor i of column (x, z) without lying over itself (the header's rule)
            bool fits(std::uint32_t i, int x, int z, std::uint32_t piece) const
            {
                if (pieceFloor(x, z, piece) != NO_FLOOR)
                    return false;
                for (int dir = 0; dir < 4; ++dir)
                {
                    std::uint32_t cur = i;
                    int cx = x;
                    int cz = z;
                    for (int step = 0; step < reach; ++step)
                    {
                        int const nx = cx + DIR_X[dir];
                        int const nz = cz + DIR_Z[dir];
                        if (!inTable(nx, nz))
                            break;
                        std::uint32_t const has = pieceFloor(nx, nz, piece);
                        std::uint32_t const next = mutual(cur, cx, cz, dir);
                        if (next == NO_FLOOR)
                        {
                            // side by side with the piece and no step between them
                            if (!step && has != NO_FLOOR)
                                return false;
                            break;
                        }
                        if (has != NO_FLOOR && has != next)
                            return false;
                        cur = next;
                        cx = nx;
                        cz = nz;
                    }
                }
                // corner to corner with the piece, the two must share the corner's point
                for (int quad = 0; quad < 4; ++quad)
                {
                    int const px = x - QUAD_X[quad];
                    int const pz = z - QUAD_Z[quad];
                    int const across = (quad + 2) & 3;
                    int const ox = px + QUAD_X[across];
                    int const oz = pz + QUAD_Z[across];
                    if (!inTable(ox, oz))
                        continue;
                    std::uint32_t const has = pieceFloor(ox, oz, piece);
                    if (has != NO_FLOOR && corner(i, quad, px, pz).at[across] != has)
                        return false;
                }
                return true;
            }
        };

        std::uint32_t rootOf(std::vector<std::uint32_t>& parent, std::uint32_t a)
        {
            while (parent[a] != a)
            {
                parent[a] = parent[parent[a]];
                a = parent[a];
            }
            return a;
        }

        void unite(std::vector<std::uint32_t>& parent, std::uint32_t a, std::uint32_t b)
        {
            a = rootOf(parent, a);
            b = rootOf(parent, b);
            if (a != b)
                parent[std::max(a, b)] = std::min(a, b);
        }

        std::uint64_t mixed(std::uint64_t v)
        {
            v += 0x9e3779b97f4a7c15ull;
            v = (v ^ (v >> 30)) * 0xbf58476d1ce4e5b9ull;
            v = (v ^ (v >> 27)) * 0x94d049bb133111ebull;
            return v ^ (v >> 31);
        }

        std::uint64_t bitsOf(float v)
        {
            std::uint32_t bits = 0;
            std::memcpy(&bits, &v, sizeof(bits));
            return bits;
        }

        std::string numberOf(double v)
        {
            char buf[40];
            std::snprintf(buf, sizeof(buf), "%.9g", v);
            return buf;
        }

        bool tableFits(TileFloor const& floor, BorderParams const& params, std::string& error)
        {
            std::size_t const columns = static_cast<std::size_t>(std::max(floor.size, 0)) *
                                        static_cast<std::size_t>(std::max(floor.size, 0));
            if (floor.size <= 0 || floor.size > MAX_TABLE_SIZE || params.apron < 0 ||
                floor.size - 2 * params.apron <= 0 || floor.first.size() != columns + 1 ||
                floor.link.size() != floor.height.size() * 4 || floor.area.size() != floor.height.size() ||
                params.walkableClimb < 0)
            {
                error = "the floor's table is none the borders can be made from";
                return false;
            }
            return true;
        }
    }

    bool buildBorders(TileFloor const& floor, BorderParams const& params, Borders& out, std::string& error)
    {
        out = Borders();
        error.clear();
        if (!tableFits(floor, params, error))
            return false;
        int const size = floor.size;
        int const apron = params.apron;
        std::uint32_t const floors = floor.Floors();
        out.pieceOf.assign(floors, NO_PIECE);
        Table const t(floor, out.pieceOf, params);
        BorderStats& stats = out.stats;
        Clock::time_point mark = Clock::now();

        // 1. The pieces, grown breadth first. Pieces that a link joins are one island (of any kind) and one floor
        // of a kind (of the same).
        struct Seat
        {
            std::uint32_t floor;
            std::uint16_t x;
            std::uint16_t z;
        };
        std::vector<Seat> queue;
        std::vector<std::uint8_t> pieceArea;
        std::vector<std::uint32_t> pieceCells;
        std::vector<std::uint8_t> open; // reaches the tile's edge
        std::vector<std::uint32_t> island;
        std::vector<std::uint32_t> kind;
        for (int z = apron; z < size - apron; ++z)
        {
            for (int x = apron; x < size - apron; ++x)
            {
                std::size_t const col = t.column(x, z);
                for (std::uint32_t seed = floor.first[col]; seed < floor.first[col + 1]; ++seed)
                {
                    if (out.pieceOf[seed] != NO_PIECE)
                        continue;
                    if (pieceArea.size() >= DROPPED_PIECE)
                    {
                        error = "the tile holds more pieces than its tables count";
                        return false;
                    }
                    std::uint32_t const piece = static_cast<std::uint32_t>(pieceArea.size());
                    pieceArea.push_back(floor.area[seed]);
                    pieceCells.push_back(0);
                    open.push_back(0);
                    island.push_back(piece);
                    kind.push_back(piece);
                    out.pieceOf[seed] = piece;
                    queue.clear();
                    queue.push_back({ seed, static_cast<std::uint16_t>(x), static_cast<std::uint16_t>(z) });
                    std::size_t head = 0;
                    while (head < queue.size())
                    {
                        Seat const s = queue[head++];
                        ++pieceCells[piece];
                        // a floor whose corner on the tile's edge is a point of floor beyond it reaches the edge
                        if (apron && !open[piece] && (s.x == apron || s.z == apron || s.x == size - apron - 1 ||
                                                      s.z == size - apron - 1))
                        {
                            for (int quad = 0; quad < 4; ++quad)
                            {
                                int const px = s.x - QUAD_X[quad];
                                int const pz = s.z - QUAD_Z[quad];
                                Corner const c = t.corner(s.floor, quad, px, pz);
                                for (int q = 0; q < 4; ++q)
                                    if (c.at[q] != NO_FLOOR && !t.own(px + QUAD_X[q], pz + QUAD_Z[q]))
                                        open[piece] = 1;
                            }
                        }
                        for (int dir = 0; dir < 4; ++dir)
                        {
                            std::uint8_t const link = floor.link[s.floor * std::size_t(4) + std::size_t(dir)];
                            if (link == LINK_NONE)
                                continue;
                            if (link == LINK_OFF_TILE)
                            {
                                open[piece] = 1;
                                continue;
                            }
                            std::uint32_t const to = t.mutual(s.floor, s.x, s.z, dir);
                            if (to == NO_FLOOR)
                            {
                                ++stats.oneWayLinks;
                                continue;
                            }
                            int const nx = s.x + DIR_X[dir];
                            int const nz = s.z + DIR_Z[dir];
                            if (!t.own(nx, nz))
                            {
                                open[piece] = 1;
                                continue;
                            }
                            std::uint32_t const other = out.pieceOf[to];
                            if (other != NO_PIECE)
                            {
                                if (other != piece)
                                {
                                    unite(island, piece, other);
                                    if (pieceArea[other] == pieceArea[piece])
                                        unite(kind, piece, other);
                                }
                                continue;
                            }
                            if (floor.area[to] != pieceArea[piece] || !t.fits(to, nx, nz, piece))
                                continue;
                            out.pieceOf[to] = piece;
                            queue.push_back({ to, static_cast<std::uint16_t>(nx), static_cast<std::uint16_t>(nz) });
                        }
                        if (head >= 65536 && head * 2 >= queue.size())
                        {
                            queue.erase(queue.begin(), queue.begin() + static_cast<std::ptrdiff_t>(head));
                            head = 0;
                        }
                    }
                }
            }
        }

        // 2. Islands: counted, and the small ones dropped where the run says so
        std::uint32_t const grown = static_cast<std::uint32_t>(pieceArea.size());
        std::vector<std::uint64_t> islandCells(grown, 0);
        std::vector<std::uint8_t> islandOpen(grown, 0);
        for (std::uint32_t p = 0; p < grown; ++p)
        {
            std::uint32_t const root = rootOf(island, p);
            islandCells[root] += pieceCells[p];
            islandOpen[root] = static_cast<std::uint8_t>(islandOpen[root] | open[p]);
        }
        std::vector<std::uint32_t> renumber(grown, 0);
        std::uint32_t kept = 0;
        std::uint32_t kinds = 0;
        for (std::uint32_t p = 0; p < grown; ++p)
        {
            std::uint32_t const root = rootOf(island, p);
            bool const closed = !islandOpen[root];
            kinds += rootOf(kind, p) == p ? 1 : 0;
            if (root == p)
            {
                ++stats.islands;
                if (closed && islandCells[root] < params.smallIslandCells)
                {
                    ++stats.smallIslands;
                    stats.smallIslandCells += islandCells[root];
                }
            }
            if (closed && islandCells[root] < params.minIslandCells)
            {
                renumber[p] = DROPPED_PIECE;
                stats.droppedIslands += root == p ? 1 : 0;
                stats.droppedCells += pieceCells[p];
            }
            else
                renumber[p] = kept++;
        }
        stats.cuts = grown - kinds;
        stats.pieces = kept;
        if (kept != grown)
            for (std::uint32_t& p : out.pieceOf)
                if (p != NO_PIECE)
                    p = renumber[p];
        MeshStage::Stage& stage = out.stage;
        stage.pieces.resize(kept);
        for (std::uint32_t p = 0; p < grown; ++p)
            if (renumber[p] != DROPPED_PIECE)
                stage.pieces[renumber[p]].area = pieceArea[p];
        stats.pieceSeconds = since(mark);

        // 3. The cell sides on a border: no step, or a step into another piece or off the tile
        std::vector<std::uint8_t> border(floors, 0);
        for (int z = apron; z < size - apron; ++z)
        {
            for (int x = apron; x < size - apron; ++x)
            {
                std::size_t const col = t.column(x, z);
                for (std::uint32_t i = floor.first[col]; i < floor.first[col + 1]; ++i)
                {
                    std::uint32_t const piece = out.pieceOf[i];
                    if (piece >= DROPPED_PIECE)
                        continue;
                    ++stats.cells;
                    ++stats.cellsByArea[std::min<std::size_t>(floor.area[i], 16)];
                    for (int dir = 0; dir < 4; ++dir)
                    {
                        std::uint32_t const to = t.mutual(i, x, z, dir);
                        if (to != NO_FLOOR && out.pieceOf[to] == piece)
                            continue;
                        border[i] = static_cast<std::uint8_t>(border[i] | (1 << dir));
                        ++stats.steps;
                    }
                }
            }
        }

        // 4. The loops, each walked with its piece on the right, and the points on the way
        std::unordered_map<std::uint64_t, std::uint32_t> pointAt;
        std::uint64_t const cornersAcross = static_cast<std::uint64_t>(size) + 1;
        auto point = [&](std::uint32_t i, int x, int z, int px, int pz) -> std::uint32_t
        {
            int const quad = x == px ? (z == pz ? 2 : 1) : (z == pz ? 3 : 0);
            Corner const c = t.corner(i, quad, px, pz);
            std::uint64_t const cornerIndex =
                static_cast<std::uint64_t>(px) + static_cast<std::uint64_t>(pz) * cornersAcross;
            std::uint32_t const fresh = static_cast<std::uint32_t>(out.pointCorner.size());
            auto const found = pointAt.try_emplace(cornerIndex << 32 | c.lowest, fresh);
            if (!found.second)
                return found.first->second;

            float const wx = static_cast<float>(static_cast<double>(floor.cellZ0 + pz) * floor.cellSize);
            float const wy = static_cast<float>(static_cast<double>(floor.cellX0 + px) * floor.cellSize);
            float const wz = static_cast<float>(static_cast<double>(floor.cellY0 + c.height) * floor.cellHeight);
            stage.points.push_back(wx);
            stage.points.push_back(wy);
            stage.points.push_back(wz);
            out.pointCorner.push_back(static_cast<std::uint32_t>(cornerIndex));
            stats.stackedCorners += c.stacked ? 1 : 0;

            // the sides round the point
            std::uint32_t side[4];
            for (int q = 0; q < 4; ++q)
            {
                std::uint32_t const a = c.at[q];
                std::uint32_t const piece = a == NO_FLOOR ? DROPPED_PIECE : out.pieceOf[a];
                side[q] = piece == DROPPED_PIECE ? SIDE_VOID : piece == NO_PIECE ? SIDE_BEYOND | floor.area[a] : piece;
            }
            int changes = 0;
            for (int q = 0; q < 4; ++q)
            {
                int const n = (q + 1) & 3;
                bool joined = side[q] == side[n];
                if (joined && side[q] != SIDE_VOID)
                    joined = t.mutual(c.at[q], px + QUAD_X[q], pz + QUAD_Z[q], QUAD_ON[q]) == c.at[n];
                changes += joined ? 0 : 1;
            }
            std::uint8_t flags = 0;
            if (changes >= 3)
            {
                flags = static_cast<std::uint8_t>(flags | MeshStage::POINT_JUNCTION);
                ++stats.junctions;
            }
            if (px == apron || pz == apron || px == size - apron || pz == size - apron)
            {
                flags = static_cast<std::uint8_t>(flags | MeshStage::POINT_TILE_EDGE);
                ++stats.edgePoints;
                // the edges across which a neighbouring tile holds floor of this point
                int sides = 0;
                for (int q = 0; q < 4; ++q)
                {
                    if (c.at[q] == NO_FLOOR)
                        continue;
                    int const cx = px + QUAD_X[q];
                    int const cz = pz + QUAD_Z[q];
                    int const sx = cx < apron ? 0 : cx >= size - apron ? 2 : -1;
                    int const sz = cz < apron ? 3 : cz >= size - apron ? 1 : -1;
                    if ((sx < 0) != (sz < 0))
                        sides |= 1 << (sx < 0 ? sz : sx);
                }
                std::uint64_t const hash = mixed(mixed(mixed(bitsOf(wx)) ^ bitsOf(wy)) ^ bitsOf(wz));
                for (int s = 0; s < 4; ++s)
                {
                    if (!(sides & (1 << s)))
                        continue;
                    ++stats.edges[s].points;
                    stats.edges[s].hash += hash;
                }
            }
            stage.flags.push_back(flags);
            return fresh;
        };

        std::vector<std::uint32_t> loop;
        for (int z = apron; z < size - apron; ++z)
        {
            for (int x = apron; x < size - apron; ++x)
            {
                std::size_t const col = t.column(x, z);
                for (std::uint32_t i = floor.first[col]; i < floor.first[col + 1]; ++i)
                {
                    for (int dir = 0; dir < 4 && border[i]; ++dir)
                    {
                        if (!(border[i] & (1 << dir)))
                            continue;
                        loop.clear();
                        std::uint32_t ci = i;
                        int cx = x;
                        int cz = z;
                        int cd = dir;
                        do
                        {
                            if (border[ci] & (1 << cd))
                            {
                                // the end of this cell side, the cell on the right
                                int const px = cx + (cd == 1 || cd == 2 ? 1 : 0);
                                int const pz = cz + (cd == 0 || cd == 1 ? 1 : 0);
                                loop.push_back(point(ci, cx, cz, px, pz));
                                border[ci] = static_cast<std::uint8_t>(border[ci] & ~(1 << cd));
                                cd = (cd + 1) & 3;
                            }
                            else
                            {
                                ci = floor.Neighbour(ci, cx, cz, cd);
                                if (ci == NO_FLOOR)
                                {
                                    error = "a loop left its piece's floor";
                                    return false;
                                }
                                cx += DIR_X[cd];
                                cz += DIR_Z[cd];
                                cd = (cd + 3) & 3;
                            }
                        } while (ci != i || cd != dir);
                        if (out.pointCorner.size() >= 0xfffffffeu)
                        {
                            error = "the tile holds more points than the stage file counts";
                            return false;
                        }

                        // twice the loop's area in world x, y: an outer loop's is positive
                        std::int64_t area2 = 0;
                        for (std::size_t k = 0; k < loop.size(); ++k)
                        {
                            std::uint64_t const a = out.pointCorner[loop[k]];
                            std::uint64_t const b = out.pointCorner[loop[(k + 1) % loop.size()]];
                            std::int64_t const ax = static_cast<std::int64_t>(a % cornersAcross);
                            std::int64_t const az = static_cast<std::int64_t>(a / cornersAcross);
                            std::int64_t const bx = static_cast<std::int64_t>(b % cornersAcross);
                            std::int64_t const bz = static_cast<std::int64_t>(b / cornersAcross);
                            area2 += az * bx - bz * ax;
                        }
                        MeshStage::Piece& piece = stage.pieces[out.pieceOf[i]];
                        if (piece.loops.empty() != (area2 > 0) || !area2)
                        {
                            error = "piece " + std::to_string(out.pieceOf[i]) + " is not one outer loop and its "
                                    "holes (at cell " + std::to_string(x - apron) + ", " + std::to_string(z - apron) +
                                    ")";
                            return false;
                        }
                        piece.loops.push_back(loop);
                        ++stats.loops;
                    }
                }
            }
        }
        stats.points = static_cast<std::uint32_t>(out.pointCorner.size());

        // 5. The header: the run's values, its numbers, the edges' digests and the links
        stage.map = params.map;
        stage.tileX = params.tileX;
        stage.tileY = params.tileY;
        stage.stage = "borders";
        stage.params = { { "cell", floor.cellSize },
                         { "cellHeight", floor.cellHeight },
                         { "selfReach", static_cast<double>(t.reach) },
                         { "minIslandCells", static_cast<double>(params.minIslandCells) } };
        if (params.links && !params.links->empty())
        {
            std::unordered_map<std::uint32_t, std::vector<float>> ends; // by corner: the heights of the ends there
            std::string json = "[";
            for (LinkInput const& link : *params.links)
            {
                json += json.size() > 1 ? ",[" : "[";
                for (float const* end : { link.from, link.to })
                {
                    double const px = std::round(end[1] / floor.cellSize - static_cast<double>(floor.cellX0));
                    double const pz = std::round(end[0] / floor.cellSize - static_cast<double>(floor.cellZ0));
                    if (px >= 0.0 && pz >= 0.0 && px <= size && pz <= size)
                        ends[static_cast<std::uint32_t>(static_cast<std::uint64_t>(px) +
                                                        static_cast<std::uint64_t>(pz) * cornersAcross)]
                            .push_back(end[2]);
                    json += (end == link.from ? "" : ",") + numberOf(end[0]) + "," + numberOf(end[1]) + "," +
                            numberOf(end[2]);
                }
                json += "]";
            }
            stage.fields.push_back({ "links", json + "]" });
            for (std::size_t k = 0; k < out.pointCorner.size(); ++k)
            {
                auto const at = ends.find(out.pointCorner[k]);
                if (at == ends.end())
                    continue;
                for (float h : at->second)
                {
                    if (std::fabs(h - stage.points[k * 3 + 2]) > params.linkHeight)
                        continue;
                    stats.linkEnds += stage.flags[k] & MeshStage::POINT_LINK_END ? 0 : 1;
                    stage.flags[k] = static_cast<std::uint8_t>(stage.flags[k] | MeshStage::POINT_LINK_END);
                }
            }
        }
        int const toX[4] = { 0, -1, 0, 1 };
        int const toY[4] = { 1, 0, -1, 0 };
        std::string edges = "[";
        for (int s = 0; s < 4; ++s)
        {
            char hash[24];
            std::snprintf(hash, sizeof(hash), "%016llx", static_cast<unsigned long long>(stats.edges[s].hash));
            edges += std::string(s ? "," : "") + "{\"to\":[" + std::to_string(params.tileX + toX[s]) + "," +
                     std::to_string(params.tileY + toY[s]) + "],\"points\":" + std::to_string(stats.edges[s].points) +
                     ",\"hash\":\"" + hash + "\"}";
        }
        stage.fields.push_back({ "edges", edges + "]" });
        std::string byArea;
        for (int a = 0; a < 17; ++a)
            if (stats.cellsByArea[a])
                byArea += std::string(byArea.empty() ? "" : ",") + "\"" + std::to_string(a) +
                          "\":" + std::to_string(stats.cellsByArea[a]);
        stage.fields.push_back(
            { "report",
              "{\"cells\":" + std::to_string(stats.cells) + ",\"cellsByArea\":{" + byArea + "},\"pieces\":" +
                  std::to_string(stats.pieces) + ",\"loops\":" + std::to_string(stats.loops) + ",\"points\":" +
                  std::to_string(stats.points) + ",\"steps\":" + std::to_string(stats.steps) + ",\"junctions\":" +
                  std::to_string(stats.junctions) + ",\"edgePoints\":" + std::to_string(stats.edgePoints) +
                  ",\"linkEnds\":" + std::to_string(stats.linkEnds) + ",\"cuts\":" + std::to_string(stats.cuts) +
                  ",\"islands\":" + std::to_string(stats.islands) + ",\"smallIslands\":" +
                  std::to_string(stats.smallIslands) + ",\"smallIslandCells\":" +
                  std::to_string(stats.smallIslandCells) + ",\"smallIslandBelow\":" +
                  std::to_string(params.smallIslandCells) + ",\"droppedIslands\":" +
                  std::to_string(stats.droppedIslands) + ",\"droppedCells\":" + std::to_string(stats.droppedCells) +
                  ",\"oneWayLinks\":" + std::to_string(stats.oneWayLinks) + ",\"stackedCorners\":" +
                  std::to_string(stats.stackedCorners) + "}" });
        stats.loopSeconds = since(mark);
        return true;
    }

    bool removedCells(TileFloor const& floor, BorderParams const& params, MeshStage::FloorHeights& out,
                      std::string& error)
    {
        out = MeshStage::FloorHeights();
        error.clear();
        int const size = floor.size;
        int const apron = params.apron;
        if (size - 2 * apron <= 0 || size - 2 * apron > 0xffff)
        {
            error = "the table's cells are not a tile's";
            return false;
        }
        out.map = params.map;
        out.tileX = params.tileX;
        out.tileY = params.tileY;
        out.cells = size - 2 * apron;
        out.cellSize = floor.cellSize;
        out.cellHeight = floor.cellHeight;
        out.x0 = floor.cellZ0 + apron;
        out.y0 = floor.cellX0 + apron;
        out.z0 = floor.cellY0;

        struct Entry
        {
            std::uint32_t piece;
            std::uint16_t row;
            std::uint16_t col;
            std::uint16_t height;
        };
        std::vector<Entry> entries;
        entries.reserve(floor.removed.size());
        std::uint32_t pieces = CUT_CAUSES;
        std::uint32_t lastColumn = NO_FLOOR;
        std::uint32_t layer[CUT_CAUSES] = {};
        for (RemovedSpan const& r : floor.removed) // by column, then height
        {
            if (r.cause >= CUT_CAUSES)
            {
                error = "a removed span has no cause";
                return false;
            }
            if (r.column != lastColumn)
                std::fill(layer, layer + CUT_CAUSES, 0u);
            lastColumn = r.column;
            int const x = static_cast<int>(r.column % static_cast<std::uint32_t>(size));
            int const z = static_cast<int>(r.column / static_cast<std::uint32_t>(size));
            if (x < apron || z < apron || x >= size - apron || z >= size - apron)
                continue;
            std::uint32_t const piece = layer[r.cause]++ * CUT_CAUSES + r.cause;
            pieces = std::max(pieces, (piece / CUT_CAUSES + 1) * CUT_CAUSES);
            entries.push_back({ piece, static_cast<std::uint16_t>(z - apron), static_cast<std::uint16_t>(x - apron),
                                r.height });
        }
        std::sort(entries.begin(), entries.end(),
                  [](Entry const& a, Entry const& b)
                  {
                      if (a.piece != b.piece)
                          return a.piece < b.piece;
                      return a.row != b.row ? a.row < b.row : a.col < b.col;
                  });
        out.pieceRuns.assign(static_cast<std::size_t>(pieces) + 1, 0);
        out.heights.reserve(entries.size());
        for (std::size_t i = 0; i < entries.size(); ++i)
        {
            Entry const& e = entries[i];
            bool const fresh = !i || entries[i - 1].piece != e.piece || entries[i - 1].row != e.row ||
                               entries[i - 1].col + 1 != e.col;
            if (fresh)
            {
                out.runRow.push_back(e.row);
                out.runCol.push_back(e.col);
                out.runLen.push_back(0);
                ++out.pieceRuns[static_cast<std::size_t>(e.piece) + 1];
            }
            ++out.runLen.back();
            out.heights.push_back(e.height);
        }
        for (std::size_t p = 1; p < out.pieceRuns.size(); ++p)
            out.pieceRuns[p] += out.pieceRuns[p - 1];
        return true;
    }

    bool floorHeights(TileFloor const& floor, BorderParams const& params, Borders const& borders,
                      MeshStage::FloorHeights& out, std::string& error)
    {
        out = MeshStage::FloorHeights();
        error.clear();
        if (!tableFits(floor, params, error))
            return false;
        int const size = floor.size;
        int const apron = params.apron;
        std::size_t const pieces = borders.stage.pieces.size();
        if (borders.pieceOf.size() != floor.Floors() || size - 2 * apron > 0xffff)
        {
            error = "the borders are not this floor's";
            return false;
        }
        out.map = params.map;
        out.tileX = params.tileX;
        out.tileY = params.tileY;
        out.cells = size - 2 * apron;
        out.cellSize = floor.cellSize;
        out.cellHeight = floor.cellHeight;
        out.x0 = floor.cellZ0 + apron;
        out.y0 = floor.cellX0 + apron;
        out.z0 = floor.cellY0;

        // a piece's cells come in the order of row and column; a run ends where the row's next column is not its
        std::vector<int> lastX(pieces, -2);
        std::vector<int> lastZ(pieces, -2);
        std::vector<std::uint32_t> runs(pieces + 1, 0);
        std::vector<std::uint32_t> cells(pieces + 1, 0);
        std::vector<std::uint32_t> open(pieces, 0); // the run a piece is in
        for (int pass = 0; pass < 2; ++pass)
        {
            std::fill(lastX.begin(), lastX.end(), -2);
            std::fill(lastZ.begin(), lastZ.end(), -2);
            for (int z = apron; z < size - apron; ++z)
            {
                for (int x = apron; x < size - apron; ++x)
                {
                    std::size_t const col = static_cast<std::size_t>(x) +
                                            static_cast<std::size_t>(z) * static_cast<std::size_t>(size);
                    for (std::uint32_t i = floor.first[col]; i < floor.first[col + 1]; ++i)
                    {
                        std::uint32_t const p = borders.pieceOf[i];
                        if (p >= pieces)
                            continue;
                        bool const fresh = lastZ[p] != z || lastX[p] != x - 1;
                        lastX[p] = x;
                        lastZ[p] = z;
                        if (!pass)
                        {
                            runs[p + 1] += fresh ? 1 : 0;
                            ++cells[p + 1];
                            continue;
                        }
                        if (fresh)
                        {
                            open[p] = runs[p]++;
                            out.runRow[open[p]] = static_cast<std::uint16_t>(z - apron);
                            out.runCol[open[p]] = static_cast<std::uint16_t>(x - apron);
                        }
                        if (out.runLen[open[p]] == 0xffff)
                        {
                            error = "a run of the floor is longer than its table counts";
                            return false;
                        }
                        ++out.runLen[open[p]];
                        out.heights[cells[p]++] = floor.height[i];
                    }
                }
            }
            if (pass)
                break;
            // the counts become each piece's first run and first cell
            for (std::size_t p = 0; p < pieces; ++p)
            {
                runs[p + 1] += runs[p];
                cells[p + 1] += cells[p];
            }
            out.pieceRuns = runs;
            out.runRow.assign(runs[pieces], 0);
            out.runCol.assign(runs[pieces], 0);
            out.runLen.assign(runs[pieces], 0);
            out.heights.assign(cells[pieces], 0);
        }
        return true;
    }

    BorderCheck checkBorders(TileFloor const& floor, BorderParams const& params, Borders const& borders,
                             MeshStage::FloorHeights const& heights)
    {
        BorderCheck check;
        auto fault = [&check](std::uint64_t& count, std::string const& text)
        {
            if (check.Ok())
                check.first = text;
            ++count;
        };
        std::string error;
        if (!tableFits(floor, params, error) || borders.pieceOf.size() != floor.Floors() ||
            borders.pointCorner.size() != borders.stage.flags.size() ||
            borders.stage.points.size() != borders.pointCorner.size() * 3 ||
            heights.pieceRuns.size() != borders.stage.pieces.size() + 1 ||
            heights.cells != floor.size - 2 * params.apron)
        {
            fault(check.floorMismatch, "the borders, the heights and the floor are not of one tile");
            return check;
        }
        int const size = floor.size;
        int const apron = params.apron;
        Table const t(floor, borders.pieceOf, params);
        std::uint32_t const cornersAcross = static_cast<std::uint32_t>(size) + 1;
        std::uint32_t const points = static_cast<std::uint32_t>(borders.pointCorner.size());
        std::uint32_t const pieces = static_cast<std::uint32_t>(borders.stage.pieces.size());

        struct Step // a cell side of a loop
        {
            std::uint32_t side;
            std::uint32_t piece;
            std::uint32_t from;
            std::uint32_t to;
        };
        std::vector<Step> steps;
        std::vector<std::uint64_t> rises; // a piece's steps along world x: row, column, and whether the row ends
        std::vector<std::uint64_t> places;
        std::vector<std::uint64_t> uses; // a piece's points, each with the loop that passes it
        for (std::uint32_t p = 0; p < pieces; ++p)
        {
            std::string const name = "piece " + std::to_string(p);
            rises.clear();
            places.clear();
            uses.clear();
            std::vector<std::vector<std::uint32_t>> const& loops = borders.stage.pieces[p].loops;
            for (std::size_t l = 0; l < loops.size(); ++l)
            {
                std::vector<std::uint32_t> const& loop = loops[l];
                bool closed = loop.size() >= 4;
                bool placed = true;
                std::int64_t area2 = 0; // twice the loop's area in world x, y, as buildBorders counts it
                for (std::size_t k = 0; closed && k < loop.size(); ++k)
                {
                    std::uint32_t const from = loop[k];
                    std::uint32_t const to = loop[(k + 1) % loop.size()];
                    if (from >= points || to >= points)
                    {
                        closed = false;
                        break;
                    }
                    std::uint32_t const a = borders.pointCorner[from];
                    std::uint32_t const b = borders.pointCorner[to];
                    int const ax = static_cast<int>(a % cornersAcross);
                    int const az = static_cast<int>(a / cornersAcross);
                    int const bx = static_cast<int>(b % cornersAcross);
                    int const bz = static_cast<int>(b / cornersAcross);
                    if (std::abs(ax - bx) + std::abs(az - bz) != 1)
                    {
                        closed = false;
                        break;
                    }
                    std::uint32_t const low = std::min(a, b);
                    steps.push_back({ low * 2 + (ax == bx ? 1u : 0u), p, from, to });
                    places.push_back(static_cast<std::uint64_t>(a) << 32 | from);
                    // walking up the rows the piece is on the right: the row's cells begin here
                    if (ax == bx)
                        rises.push_back(static_cast<std::uint64_t>(std::min(az, bz)) << 32 |
                                        static_cast<std::uint64_t>(ax) << 1 | (bz > az ? 0u : 1u));
                    area2 += static_cast<std::int64_t>(az) * bx - static_cast<std::int64_t>(bz) * ax;
                    uses.push_back(static_cast<std::uint64_t>(from) << 32 | l);

                    // the step ends at the point of the piece's cell on its right, where buildBorders put it: at
                    // the corner, at the height of the floors that meet the cell there (floors that wind round a
                    // corner have no one height to compare)
                    int const cx = bx > ax ? ax : bx < ax ? bx : bz > az ? ax : ax - 1;
                    int const cz = bx > ax ? az - 1 : bx < ax ? az : bz > az ? az : bz;
                    std::uint32_t const cell = t.inTable(cx, cz) ? t.pieceFloor(cx, cz, p) : NO_FLOOR;
                    if (cell == NO_FLOOR)
                    {
                        placed = false;
                        continue;
                    }
                    Corner const c = t.corner(cell, cx == bx ? (cz == bz ? 2 : 1) : (cz == bz ? 3 : 0), bx, bz);
                    float const* const at = &borders.stage.points[to * std::size_t(3)];
                    if (at[0] != static_cast<float>(static_cast<double>(floor.cellZ0 + bz) * floor.cellSize) ||
                        at[1] != static_cast<float>(static_cast<double>(floor.cellX0 + bx) * floor.cellSize) ||
                        (!c.stacked &&
                         at[2] != static_cast<float>(static_cast<double>(floor.cellY0 + c.height) * floor.cellHeight)))
                        placed = false;
                }
                if (!closed)
                    fault(check.openLoops, name + " has a loop that is no closed walk of single cell sides");
                else if ((area2 > 0) != (l == 0))
                    fault(check.crossings, name + " has a hole before its outer loop or a loop the wrong way round");
                if (closed && !placed)
                    fault(check.misplacedPoints, name + " has a loop with a point that is not its floor's at the "
                                                        "corner");
            }

            std::sort(uses.begin(), uses.end());
            for (std::size_t k = 1; k < uses.size(); ++k)
                if (uses[k] != uses[k - 1] && uses[k] >> 32 == uses[k - 1] >> 32)
                    fault(check.crossings, name + " has two loops that share a point");

            std::sort(places.begin(), places.end());
            for (std::size_t k = 1; k < places.size(); ++k)
                if (places[k] != places[k - 1] && places[k] >> 32 == places[k - 1] >> 32)
                    fault(check.doubledPoints, name + " has two points at one place");

            // row by row the loops must open and close the piece's cells in turn, and these are its runs
            std::sort(rises.begin(), rises.end());
            std::size_t run = heights.pieceRuns[p];
            std::size_t const runEnd = heights.pieceRuns[p + 1];
            bool crossed = rises.size() % 2 != 0;
            bool differs = false;
            for (std::size_t k = 0; !crossed && k + 1 < rises.size(); k += 2)
            {
                std::uint64_t const in = rises[k];
                std::uint64_t const out = rises[k + 1];
                int const x0 = static_cast<int>((in & 0xffffffffu) >> 1);
                int const x1 = static_cast<int>((out & 0xffffffffu) >> 1);
                int const row = static_cast<int>(in >> 32);
                if ((in & 1) || !(out & 1) || in >> 32 != out >> 32 || x1 <= x0)
                {
                    crossed = true;
                    break;
                }
                if (run >= runEnd || heights.runRow[run] + apron != row || heights.runCol[run] + apron != x0 ||
                    heights.runLen[run] != x1 - x0)
                    differs = true;
                ++run;
            }
            if (crossed)
                fault(check.crossings, name + " has loops that cross, lie outside its outer loop or the wrong way "
                                              "round");
            else if (differs || run != runEnd)
                fault(check.floorMismatch, name + " has loops that do not enclose its cells");
        }

        std::sort(steps.begin(), steps.end(), [](Step const& a, Step const& b)
        {
            return a.side != b.side ? a.side < b.side : a.piece < b.piece;
        });
        for (std::size_t k = 1; k < steps.size(); ++k)
            if (steps[k].side == steps[k - 1].side && steps[k].piece == steps[k - 1].piece)
                fault(check.crossings, "piece " + std::to_string(steps[k].piece) + " uses a cell side twice");

        // every step between two pieces is the same two points on both sides, walked the other way
        auto stepOf = [&steps](std::uint32_t side, std::uint32_t piece) -> Step const*
        {
            Step const key{ side, piece, 0, 0 };
            auto const at = std::lower_bound(steps.begin(), steps.end(), key, [](Step const& a, Step const& b)
            {
                return a.side != b.side ? a.side < b.side : a.piece < b.piece;
            });
            return at != steps.end() && at->side == side && at->piece == piece ? &*at : nullptr;
        };
        for (int z = apron; z < size - apron; ++z)
        {
            for (int x = apron; x < size - apron; ++x)
            {
                std::size_t const col = t.column(x, z);
                for (std::uint32_t i = floor.first[col]; i < floor.first[col + 1]; ++i)
                {
                    std::uint32_t const piece = borders.pieceOf[i];
                    if (piece == DROPPED_PIECE)
                        continue;
                    if (piece >= pieces)
                    {
                        fault(check.unpieced, "the floor of cell " + std::to_string(x - apron) + ", " +
                                                  std::to_string(z - apron) + " is in no piece");
                        continue;
                    }
                    for (int dir = 1; dir <= 2; ++dir)
                    {
                        std::uint32_t const to = t.mutual(i, x, z, dir);
                        if (to == NO_FLOOR || borders.pieceOf[to] == piece || borders.pieceOf[to] >= pieces)
                            continue;
                        ++check.sharedSteps;
                        std::uint32_t const cx = static_cast<std::uint32_t>(x + (dir == 2 ? 1 : 0));
                        std::uint32_t const cz = static_cast<std::uint32_t>(z + (dir == 1 ? 1 : 0));
                        std::uint32_t const side = (cx + cz * cornersAcross) * 2 + (dir == 2 ? 1u : 0u);
                        Step const* const mine = stepOf(side, piece);
                        Step const* const theirs = stepOf(side, borders.pieceOf[to]);
                        if (!mine || !theirs || mine->from != theirs->to || mine->to != theirs->from)
                            fault(check.unsharedBorders,
                                  "pieces " + std::to_string(piece) + " and " + std::to_string(borders.pieceOf[to]) +
                                      " do not share their border's points at cell " + std::to_string(x - apron) +
                                      ", " + std::to_string(z - apron));
                    }
                }
            }
        }
        return check;
    }
}
