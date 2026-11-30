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
#include <memory>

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
        };

        // The window's floor, row by row: per cell its number of floors, then the floors as TileFloor holds them
        struct WindowFloor
        {
            std::vector<std::uint32_t> rowStart;
            std::vector<std::uint8_t> count;
            std::vector<std::uint16_t> height;
            std::vector<std::uint8_t> area;
            std::vector<std::uint8_t> link;
        };

        // What every window of a tile shares
        struct Tile
        {
            FloorInput const* in = nullptr;
            FloorParams const* p = nullptr;
            int margin = 0;
            std::int64_t y0 = 0;   // the grid height of span height 0
            std::int64_t high = 0; // the tile's triangles in cells of height
            std::vector<unsigned char> solidAreas; // per solid triangle, shifted as rasterArea says
            std::vector<MeshRules::MarkedBox const*> walkable;
            std::vector<MeshRules::MarkedBox const*> cellAreas;
        };

        // Recast's rasterizeTri on the map's grid. Recast cuts a triangle row by row from its heightfield's first row
        // and places the lines from the heightfield's own origin in float, so the same triangle leaves other spans
        // in another heightfield. Here a cell's part of the triangle is cut from the whole triangle by the cell's
        // four lines (k * cellSize), and its height is counted from the grid's height 0: the span depends on the
        // cell and the triangle alone. A triangle whose corner or edge lies on a line belongs to the cell beyond it,
        // as in Recast.
        bool rasterTriangle(rcContext* ctx, float const* a, float const* b, float const* c, unsigned char area,
                            Tile const& tile, Window const& win, rcHeightfield& hf)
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
                    if (!rcAddSpan(ctx, hf, static_cast<int>(gx - win.gridX), static_cast<int>(gz - win.gridZ),
                                   static_cast<unsigned short>(smin), static_cast<unsigned short>(smax), area,
                                   tile.p->walkableClimb))
                        return false;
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

            // the front half in the sub-tile build's order (MapBuilder.cpp, buildMoveMapTile): solid triangles, the
            // three filters, then the liquid, which no filter may take
            bool ok = true;
            for (int t : solid)
                ok = ok && rasterTriangle(&ctx, &in.solidVerts[in.solidTris[t * 3] * 3],
                                          &in.solidVerts[in.solidTris[t * 3 + 1] * 3],
                                          &in.solidVerts[in.solidTris[t * 3 + 2] * 3],
                                          tile.solidAreas[static_cast<std::size_t>(t)], tile, win, *hf);
            stats.rasterSeconds += since(mark);
            rcFilterLowHangingWalkableObstacles(&ctx, p.walkableClimb, *hf);
            MeshRules::filterLedgeSpans(&ctx, tile.walkable, frame, p.walkableHeight, p.walkableClimb, p.ledgeReach,
                                        *hf);
            rcFilterWalkableLowHeightSpans(&ctx, p.walkableHeight, *hf);
            stats.filterSeconds += since(mark);
            for (int t : liquid)
                ok = ok && rasterTriangle(&ctx, &in.liquidVerts[in.liquidTris[t * 3] * 3],
                                          &in.liquidVerts[in.liquidTris[t * 3 + 1] * 3],
                                          &in.liquidVerts[in.liquidTris[t * 3 + 2] * 3],
                                          MeshRules::rasterArea(in.liquidAreas[t]), tile, win, *hf);
            stats.rasterSeconds += since(mark);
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
            if (!tile.cellAreas.empty())
                MeshRules::markCells(tile.cellAreas, frame, *chf);
            if (!rcErodeWalkableArea(&ctx, p.walkableRadius, *chf))
            {
                error = "out of memory for a window's erosion";
                return false;
            }
            stats.compactSeconds += since(mark);

            // the window's own cells into the table's form
            int const cellsX = win.x1 - win.x0;
            int const cellsZ = win.z1 - win.z0;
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
        tile.margin = params.margin >= 0 ? params.margin : params.walkableRadius + params.ledgeReach + 1;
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
            stats.tableSeconds += since(mark);
        }
        return true;
    }
}
