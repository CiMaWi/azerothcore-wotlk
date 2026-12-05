/*
 * Copyright (C) 2016+     AzerothCore <www.azerothcore.org>, released under GNU GPL v2 license, you may redistribute it
 * and/or modify it under version 2 of the License, or (at your option), any later version.
 */

// Offline selftest of stage 1 of the staged mesh build, the borders (src/tools/mmaps_generator/MeshBorders.h, the
// stage file's writer MeshStage.h and the shared rules MeshRules.h; pathing PA121). Written before the stage. It
// builds its own input:
//   1. a builder of geometry in yards (sheets, boxes, liquid, marked areas) on a plan drawn with x to the right and
//      z up, which are Recast's x and z (world y and world x); h is the height;
//   2. the floor of built scenes, with the answer worked out by rule: open ground; a room with a pillar (the ledge
//      cell and the bot's radius off every edge, cell by cell); a bridge over a road (two floors in the deck's
//      columns, none linked to the other); a ramp that winds over itself (three floors in a column, one linked
//      floor); a pond (water on the surface, ground on its bed where a walker fits under the surface, the shore
//      linked); floors stacked four high;
//   3. the same scenes through Recast's own front half as the sub-tile build runs it, on one heightfield: the
//      stage's floor must be that floor, cell for cell;
//   4. the limits of Recast's structures, each refused by name instead of cut short: a window's spans, the floors
//      of one column, the tile's height in cells;
//   5. random scenes from a logged seed (noisy ground with cliffs, boxes, slabs in the air, a liquid, marked areas
//      of the three kinds) at the cells of 0.27, 0.13 and 0.067 yd, far from the map's origin, and the invariants on
//      them: the floor is the same for every size of memory window (so no window leaves a line); a tile that
//      overlaps the first one gives the same floors in the shared cells (so two neighbours agree along their edge);
//      a window margin that is too small is caught by the same comparison (the mutant);
//   6. the stage file's writer: the bytes of a small stage read back field by field, and what the writer refuses;
//   7. the pieces, loops and points of the built scenes, with the answer worked out by rule: the exit's four (a room
//      with a pillar is one piece with one hole; a bridge over a road two pieces with points of their own; a ramp
//      that winds over itself is cut across, into three; a pond's shore is the same points for water and ground),
//      open ground, a hollow block's small islands (counted, dropped only on request), floors stacked four high, a
//      link's end; and every rule of the stage worked out again the slow way from the floor's table (borderFault);
//   8. tables made by hand for what geometry does not build to order: cells corner to corner, a piece that touches
//      its hole, a floor that comes back to its own corner higher up, a link one way only;
//   9. the random scenes again: the same slow check on each, the same borders from another window size and from a
//      second run, two tiles side by side writing the same points along their edge, and the stage's own check of
//      whole tiles (MeshBorders::checkBorders) against faults made on purpose (the pond's seven, a storey walked
//      on another's points, a touch split into two loops).
// Run by the hub's tools/selftests.js (tests/selftests.json).
//
// Arguments: --seed N (of the random scenes; printed), --scenes N (how many), --write FILE (also writes the small
// stage of 6 there, for `node tools/nav/lib/mesh-stage.js info FILE`), --write-tile DIR (the pond's stage file and
// heights file of 7 there), --bench CELLS (instead of the tests: one
// synthetic map tile of CELLS cells along its edge, 4000 or 8000, with the time and the peak memory of its floor),
// --window N (the bench's memory window in cells).

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <iterator>
#include <map>
#include <numeric>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "MeshBorders.h"
#include "MeshRules.h"
#include "MeshStage.h"
#include "Recast.h"

#ifdef _WIN32
extern "C"
{
    __declspec(dllimport) void* __stdcall GetCurrentProcess();
    __declspec(dllimport) int __stdcall K32GetProcessMemoryInfo(void* process, void* counters, unsigned long size);
}
#endif

namespace
{
using namespace MMAP;
using MeshBorders::FloorInput;
using MeshBorders::FloorParams;
using MeshBorders::FloorStats;
using MeshBorders::TileFloor;

int passed = 0;
int failed = 0;

void check(bool ok, std::string const& what)
{
    if (ok)
    {
        ++passed;
        return;
    }
    ++failed;
    std::cout << "FAIL " << what << "\n";
}

struct Rng
{
    std::uint64_t state;

    explicit Rng(std::uint64_t seed) : state(seed * 0x9e3779b97f4a7c15ull + 0x1234567ull) {}

    std::uint64_t next()
    {
        state += 0x9e3779b97f4a7c15ull;
        std::uint64_t z = state;
        z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ull;
        z = (z ^ (z >> 27)) * 0x94d049bb133111ebull;
        return z ^ (z >> 31);
    }

    double uni() { return static_cast<double>(next() >> 11) / 9007199254740992.0; }
    double range(double a, double b) { return a + (b - a) * uni(); }
    int below(int n) { return static_cast<int>(next() % static_cast<std::uint64_t>(n)); }
};

// A map tile's side as the generator has it (GRID_SIZE)
double const TILE = static_cast<double>(533.3333f);
double const PI = 3.14159265358979323846;

// The generator's cell counts at a number of cells along a map tile's edge (Config.cpp, ScaleCells)
struct Rules
{
    int perEdge;
    double cs;
    int height;
    int climb;
    int radius;
    int reach;
};

Rules rulesFor(int perEdge)
{
    int const scale = perEdge / 2000;
    return { perEdge, TILE / perEdge, 6 * scale, 4 * scale, 2 * scale, scale };
}

struct Geo
{
    std::vector<float> sv;
    std::vector<int> st;
    std::vector<float> lv;
    std::vector<int> lt;
    std::vector<unsigned char> la;
    std::vector<MeshRules::MarkedBox> marked;
    double ox = 0.0; // the plan's origin
    double oz = 0.0;

    int vert(std::vector<float>& v, double x, double h, double z) const
    {
        v.push_back(static_cast<float>(ox + x));
        v.push_back(static_cast<float>(h));
        v.push_back(static_cast<float>(oz + z));
        return static_cast<int>(v.size() / 3) - 1;
    }

    void tri(int a, int b, int c)
    {
        st.push_back(a);
        st.push_back(b);
        st.push_back(c);
    }

    // a triangle facing up, whatever the order of its corners
    void face(double const* a, double const* b, double const* c)
    {
        bool const up = (b[2] - a[2]) * (c[0] - a[0]) - (b[0] - a[0]) * (c[2] - a[2]) > 0.0;
        int const ia = vert(sv, a[0], a[1], a[2]);
        int const ib = vert(sv, b[0], b[1], b[2]);
        int const ic = vert(sv, c[0], c[1], c[2]);
        tri(ia, up ? ib : ic, up ? ic : ib);
    }

    // a sheet facing up, with its heights at (x0, z0), (x0, z1), (x1, z1) and (x1, z0)
    void sheet(double x0, double z0, double x1, double z1, double h00, double h01, double h11, double h10)
    {
        int const a = vert(sv, x0, h00, z0);
        int const b = vert(sv, x0, h01, z1);
        int const c = vert(sv, x1, h11, z1);
        int const d = vert(sv, x1, h10, z0);
        tri(a, b, c);
        tri(a, c, d);
    }

    void flat(double x0, double z0, double x1, double z1, double h) { sheet(x0, z0, x1, z1, h, h, h, h); }

    void box(double x0, double z0, double x1, double z1, double y0, double y1)
    {
        int p[4];
        int t[4];
        double const xs[4] = { x0, x0, x1, x1 };
        double const zs[4] = { z0, z1, z1, z0 };
        for (int k = 0; k < 4; ++k)
        {
            p[k] = vert(sv, xs[k], y0, zs[k]);
            t[k] = vert(sv, xs[k], y1, zs[k]);
        }
        tri(t[0], t[1], t[2]);
        tri(t[0], t[2], t[3]);
        tri(p[0], p[2], p[1]);
        tri(p[0], p[3], p[2]);
        for (int k = 0; k < 4; ++k)
        {
            int const n = (k + 1) % 4;
            tri(p[k], p[n], t[n]);
            tri(p[k], t[n], t[k]);
        }
    }

    void liquid(double x0, double z0, double x1, double z1, double h, unsigned char area)
    {
        int const a = vert(lv, x0, h, z0);
        int const b = vert(lv, x0, h, z1);
        int const c = vert(lv, x1, h, z1);
        int const d = vert(lv, x1, h, z0);
        for (int i : { a, b, c, a, c, d })
            lt.push_back(i);
        la.push_back(area);
        la.push_back(area);
    }

    void mark(MeshRules::MarkedKind kind, double x0, double z0, double x1, double z1, double h0, double h1)
    {
        MeshRules::MarkedBox b;
        b.kind = kind;
        b.minX = static_cast<float>(oz + z0);
        b.maxX = static_cast<float>(oz + z1);
        b.minY = static_cast<float>(ox + x0);
        b.maxY = static_cast<float>(ox + x1);
        b.minZ = static_cast<float>(h0);
        b.maxZ = static_cast<float>(h1);
        marked.push_back(b);
    }

    FloorInput input(bool withMarked = true) const
    {
        FloorInput in;
        in.solidVerts = sv.data();
        in.solidVertCount = static_cast<int>(sv.size() / 3);
        in.solidTris = st.data();
        in.solidTriCount = static_cast<int>(st.size() / 3);
        in.liquidVerts = lv.data();
        in.liquidVertCount = static_cast<int>(lv.size() / 3);
        in.liquidTris = lt.data();
        in.liquidAreas = la.data();
        in.liquidTriCount = static_cast<int>(lt.size() / 3);
        in.marked = withMarked ? &marked : nullptr;
        return in;
    }
};

FloorParams paramsFor(Rules const& r, int cells, std::int64_t x0, std::int64_t z0, int window)
{
    FloorParams p;
    p.cells = cells;
    p.cellSize = r.cs;
    p.cellHeight = r.cs;
    p.cellX0 = x0;
    p.cellZ0 = z0;
    p.walkableHeight = r.height;
    p.walkableClimb = r.climb;
    p.walkableRadius = r.radius;
    p.ledgeReach = r.reach;
    p.window = window;
    return p;
}

struct Built
{
    TileFloor floor;
    FloorStats stats;
    std::string error;
    bool ok = false;
};

Built build(Geo const& geo, FloorParams const& params, bool withMarked = true)
{
    Built b;
    b.ok = MeshBorders::buildTileFloor(geo.input(withMarked), params, b.floor, b.stats, b.error);
    return b;
}

int floorsAt(TileFloor const& f, int x, int z)
{
    std::size_t const c = static_cast<std::size_t>(x) + static_cast<std::size_t>(z) * static_cast<std::size_t>(f.size);
    return static_cast<int>(f.first[c + 1] - f.first[c]);
}

std::uint32_t firstAt(TileFloor const& f, int x, int z)
{
    return f.first[static_cast<std::size_t>(x) + static_cast<std::size_t>(z) * static_cast<std::size_t>(f.size)];
}

// the floor's height in yards
double yardsOf(TileFloor const& f, std::uint32_t i)
{
    return static_cast<double>(f.cellY0 + f.height[i]) * f.cellHeight;
}

// the same tile's floor twice: the number of columns that differ in any way
long long columnsDiffering(TileFloor const& a, TileFloor const& b)
{
    if (a.size != b.size || a.first.size() != b.first.size())
        return -1;
    long long differ = 0;
    for (int z = 0; z < a.size; ++z)
    {
        for (int x = 0; x < a.size; ++x)
        {
            int const n = floorsAt(a, x, z);
            bool same = n == floorsAt(b, x, z);
            std::uint32_t const ia = firstAt(a, x, z);
            std::uint32_t const ib = firstAt(b, x, z);
            for (int k = 0; same && k < n; ++k)
            {
                same = a.cellY0 + a.height[ia + k] == b.cellY0 + b.height[ib + k] && a.area[ia + k] == b.area[ib + k] &&
                       std::memcmp(&a.link[(ia + k) * 4ull], &b.link[(ib + k) * 4ull], 4) == 0;
            }
            differ += same ? 0 : 1;
        }
    }
    return differ;
}

// two tiles on the same grid: the number of shared cells whose floors differ (a link is compared where the cell it
// leads to is shared too)
long long sharedCellsDiffering(TileFloor const& a, TileFloor const& b, long long& shared)
{
    long long differ = 0;
    shared = 0;
    auto inside = [](TileFloor const& f, std::int64_t gx, std::int64_t gz)
    {
        return gx >= f.cellX0 && gx < f.cellX0 + f.size && gz >= f.cellZ0 && gz < f.cellZ0 + f.size;
    };
    for (int z = 0; z < a.size; ++z)
    {
        for (int x = 0; x < a.size; ++x)
        {
            std::int64_t const gx = a.cellX0 + x;
            std::int64_t const gz = a.cellZ0 + z;
            if (!inside(b, gx, gz))
                continue;
            ++shared;
            int const bx = static_cast<int>(gx - b.cellX0);
            int const bz = static_cast<int>(gz - b.cellZ0);
            int const n = floorsAt(a, x, z);
            bool same = n == floorsAt(b, bx, bz);
            std::uint32_t const ia = firstAt(a, x, z);
            std::uint32_t const ib = firstAt(b, bx, bz);
            for (int k = 0; same && k < n; ++k)
            {
                same = a.cellY0 + a.height[ia + k] == b.cellY0 + b.height[ib + k] && a.area[ia + k] == b.area[ib + k];
                for (int dir = 0; same && dir < 4; ++dir)
                {
                    std::int64_t const nx = gx + rcGetDirOffsetX(dir);
                    std::int64_t const nz = gz + rcGetDirOffsetY(dir);
                    if (inside(a, nx, nz) && inside(b, nx, nz))
                        same = a.link[(ia + k) * 4ull + dir] == b.link[(ib + k) * 4ull + dir];
                }
            }
            differ += same ? 0 : 1;
        }
    }
    return differ;
}

struct FloorFacts
{
    bool sound = true;       // the table holds what its description says
    std::string fault;
    long long oneWay = 0;    // links whose floor does not link back
    long long stacked = 0;   // columns with more than one floor
    long long byArea[17] = {};
    int linked = 0;          // the number of sets of floors joined by links
};

// The table's own rules: columns in order, a column's floors rising and a walker's height apart, known areas, a link
// leading to a floor of the neighbouring column within the climb height, LINK_OFF_TILE only across the tile's edge.
FloorFacts factsOf(TileFloor const& f, Rules const& r)
{
    FloorFacts facts;
    auto fault = [&facts](std::string const& text)
    {
        if (facts.sound)
            facts.fault = text;
        facts.sound = false;
    };
    std::size_t const columns = static_cast<std::size_t>(f.size) * static_cast<std::size_t>(f.size);
    if (f.first.size() != columns + 1 || f.first[0] != 0 || f.first[columns] != f.Floors() ||
        f.area.size() != f.height.size() || f.link.size() != f.height.size() * 4)
    {
        fault("the table's sizes");
        return facts;
    }
    for (std::size_t c = 0; c < columns; ++c)
        if (f.first[c + 1] < f.first[c])
        {
            fault("the column table falls");
            return facts;
        }

    std::vector<std::uint32_t> parent(f.Floors());
    std::iota(parent.begin(), parent.end(), 0u);
    auto find = [&parent](std::uint32_t i)
    {
        while (parent[i] != i)
            i = parent[i] = parent[parent[i]];
        return i;
    };
    for (int z = 0; z < f.size; ++z)
    {
        for (int x = 0; x < f.size; ++x)
        {
            std::uint32_t const begin = firstAt(f, x, z);
            int const n = floorsAt(f, x, z);
            facts.stacked += n > 1 ? 1 : 0;
            for (int k = 0; k < n; ++k)
            {
                std::uint32_t const i = begin + static_cast<std::uint32_t>(k);
                unsigned const area = f.area[i];
                if (area != 1 && area != 2 && area != 4 && area != 8 && area != 16)
                {
                    fault("an unknown area");
                    return facts;
                }
                ++facts.byArea[area];
                if (k && int(f.height[i]) - int(f.height[i - 1]) <= r.height)
                    fault("two floors of a column closer than a walker's height");
                for (int dir = 0; dir < 4; ++dir)
                {
                    int const nx = x + rcGetDirOffsetX(dir);
                    int const nz = z + rcGetDirOffsetY(dir);
                    bool const off = nx < 0 || nz < 0 || nx >= f.size || nz >= f.size;
                    std::uint8_t const link = f.link[i * 4ull + dir];
                    if (link == MeshBorders::LINK_NONE)
                        continue;
                    if (off != (link == MeshBorders::LINK_OFF_TILE))
                    {
                        fault("a link beyond the tile's edge, or the edge's mark inside the tile");
                        continue;
                    }
                    if (off)
                        continue;
                    if (int(link) >= floorsAt(f, nx, nz))
                    {
                        fault("a link to a floor its column does not have");
                        continue;
                    }
                    std::uint32_t const to = f.Neighbour(i, x, z, dir);
                    if (to != firstAt(f, nx, nz) + link)
                        fault("Neighbour() and the link disagree");
                    if (std::abs(int(f.height[to]) - int(f.height[i])) > r.climb)
                        fault("a link higher than the climb height");
                    if (f.Neighbour(to, nx, nz, (dir + 2) & 3) != i)
                        ++facts.oneWay;
                    parent[find(i)] = find(to);
                }
            }
        }
    }
    for (std::uint32_t i = 0; i < f.Floors(); ++i)
        facts.linked += find(i) == i ? 1 : 0;
    return facts;
}

// Recast's own front half as the sub-tile build runs it (MapBuilder.cpp, buildMoveMapTile), on one heightfield that
// holds the tile and a margin: the floor of the tile's cells
bool referenceFloor(Geo const& geo, FloorParams const& p, TileFloor& out, bool stockLiquid = false)
{
    rcContext ctx(false);
    FloorInput const in = geo.input();
    // The margin is the same with and without the step faces: Recast places its cell lines from the heightfield's
    // origin in float, where a triangle's edge on a cell's line falls. Faces nearer the tile's edge than the step
    // faces' reach are judged on less (the scenes keep theirs further away).
    int const stepReach =
        p.stepFaces ? MeshRules::stepFaceReach(p.walkableClimb, p.cellSize, p.cellHeight, p.steepSlopeAngle) : 0;
    int const margin = p.walkableRadius + p.ledgeReach + 4;
    int const w = p.cells + 2 * margin;
    double minY = 1e30;
    double maxY = -1e30;
    for (std::size_t i = 1; i < geo.sv.size(); i += 3)
    {
        minY = std::min(minY, double(geo.sv[i]));
        maxY = std::max(maxY, double(geo.sv[i]));
    }
    for (std::size_t i = 1; i < geo.lv.size(); i += 3)
    {
        minY = std::min(minY, double(geo.lv[i]));
        maxY = std::max(maxY, double(geo.lv[i]));
    }
    std::int64_t const y0 = static_cast<std::int64_t>(std::floor(minY / p.cellHeight)) - 2;
    float const bmin[3] = { static_cast<float>(static_cast<double>(p.cellX0 - margin) * p.cellSize),
                            static_cast<float>(static_cast<double>(y0) * p.cellHeight),
                            static_cast<float>(static_cast<double>(p.cellZ0 - margin) * p.cellSize) };
    float const bmax[3] = { static_cast<float>(static_cast<double>(p.cellX0 + p.cells + margin) * p.cellSize),
                            static_cast<float>(maxY + 5.0),
                            static_cast<float>(static_cast<double>(p.cellZ0 + p.cells + margin) * p.cellSize) };
    rcHeightfield* hf = rcAllocHeightfield();
    if (!rcCreateHeightfield(&ctx, *hf, w, w, bmin, bmax, static_cast<float>(p.cellSize),
                             static_cast<float>(p.cellHeight)))
        return false;

    std::vector<MeshRules::MarkedBox const*> walkable;
    std::vector<MeshRules::MarkedBox const*> cellAreas;
    for (MeshRules::MarkedBox const& box : geo.marked)
        (box.kind == MeshRules::MarkedKind::Walkable ? walkable : cellAreas).push_back(&box);
    MeshRules::CellFrame const frame = MeshRules::CellFrame::Of(hf->bmin, hf->cs, hf->ch);

    std::vector<unsigned char> areas(static_cast<std::size_t>(in.solidTriCount), MeshRules::AREA_GROUND);
    rcClearUnwalkableTriangles(&ctx, p.walkableSlopeAngle, in.solidVerts, in.solidVertCount, in.solidTris,
                               in.solidTriCount, areas.data());
    MeshRules::modAlmostUnwalkableTriangles(p.steepSlopeAngle, in.solidVerts, in.solidTris, in.solidTriCount,
                                            areas.data());
    for (int t : MeshRules::walkableTriangles(walkable, in.solidVerts, in.solidTris, in.solidTriCount))
        areas[static_cast<std::size_t>(t)] = MeshRules::AREA_GROUND;
    for (unsigned char& area : areas)
        area = MeshRules::rasterArea(area);
    rcRasterizeTriangles(&ctx, in.solidVerts, in.solidVertCount, in.solidTris, areas.data(), in.solidTriCount, *hf,
                         p.walkableClimb);
    rcFilterLowHangingWalkableObstacles(&ctx, p.walkableClimb, *hf);
    MeshRules::filterLedgeSpans(&ctx, walkable, frame, p.walkableHeight, p.walkableClimb, p.ledgeReach, *hf);
    rcFilterWalkableLowHeightSpans(&ctx, p.walkableHeight, *hf);
    std::vector<unsigned char> liquid(static_cast<std::size_t>(in.liquidTriCount));
    for (std::size_t i = 0; i < liquid.size(); ++i)
        liquid[i] = MeshRules::rasterArea(in.liquidAreas[i]);
    // Recast's rasterizer into a heightfield of their own, then span by span into the solid one by the stage's rule
    // (a floor above a liquid's surface is ground) or, to show what that rule changes, by Recast's own merge
    rcHeightfield* lhf = rcAllocHeightfield();
    if (!rcCreateHeightfield(&ctx, *lhf, w, w, bmin, bmax, static_cast<float>(p.cellSize),
                             static_cast<float>(p.cellHeight)))
        return false;
    rcRasterizeTriangles(&ctx, in.liquidVerts, in.liquidVertCount, in.liquidTris, liquid.data(), in.liquidTriCount,
                         *lhf, p.walkableClimb);
    for (int z = 0; z < w; ++z)
    {
        for (int x = 0; x < w; ++x)
        {
            for (rcSpan const* s = lhf->spans[x + z * w]; s; s = s->next)
            {
                MeshRules::LiquidMerge merge;
                unsigned char stock = 0;
                bool const added = stockLiquid ? rcAddSpan(&ctx, *hf, x, z, static_cast<unsigned short>(s->smin),
                                                           static_cast<unsigned short>(s->smax),
                                                           static_cast<unsigned char>(s->area), p.walkableClimb)
                                               : MeshRules::addLiquidSpan(&ctx, *hf, x, z,
                                                                          static_cast<unsigned short>(s->smin),
                                                                          static_cast<unsigned short>(s->smax),
                                                                          static_cast<unsigned char>(s->area),
                                                                          p.walkableClimb, merge, stock);
                if (!added)
                    return false;
            }
        }
    }
    rcFreeHeightField(lhf);
    rcCompactHeightfield* chf = rcAllocCompactHeightfield();
    if (!rcBuildCompactHeightfield(&ctx, p.walkableHeight, p.walkableClimb, *hf, *chf))
        return false;
    rcFreeHeightField(hf);
    if (stepReach > 0)
    {
        MeshRules::StepFaces faces(p.walkableClimb, stepReach);
        std::uint64_t kept = 0;
        faces.Free(*chf, 0, 0, w, w, kept);
    }
    if (!cellAreas.empty())
        MeshRules::markCells(cellAreas, frame, *chf);
    if (!rcErodeWalkableArea(&ctx, p.walkableRadius, *chf))
        return false;

    out = TileFloor();
    out.size = p.cells;
    out.cellSize = p.cellSize;
    out.cellHeight = p.cellHeight;
    out.cellX0 = p.cellX0;
    out.cellZ0 = p.cellZ0;
    out.cellY0 = y0;
    out.first.push_back(0);
    for (int z = 0; z < p.cells; ++z)
    {
        for (int x = 0; x < p.cells; ++x)
        {
            rcCompactCell const& cell = chf->cells[x + margin + (z + margin) * w];
            for (unsigned i = cell.index; i < cell.index + cell.count; ++i)
            {
                if (chf->areas[i] == RC_NULL_AREA)
                    continue;
                out.height.push_back(chf->spans[i].y);
                out.area.push_back(MeshRules::navArea(chf->areas[i]));
                for (int dir = 0; dir < 4; ++dir)
                {
                    std::uint8_t link = MeshBorders::LINK_NONE;
                    int const con = rcGetCon(chf->spans[i], dir);
                    if (con != RC_NOT_CONNECTED)
                    {
                        int const nx = x + rcGetDirOffsetX(dir);
                        int const nz = z + rcGetDirOffsetY(dir);
                        rcCompactCell const& to = chf->cells[nx + margin + (nz + margin) * w];
                        if (chf->areas[to.index + static_cast<unsigned>(con)] != RC_NULL_AREA)
                        {
                            int below = 0;
                            for (unsigned k = to.index; k < to.index + static_cast<unsigned>(con); ++k)
                                below += chf->areas[k] != RC_NULL_AREA ? 1 : 0;
                            bool const off = nx < 0 || nz < 0 || nx >= p.cells || nz >= p.cells;
                            link = off ? MeshBorders::LINK_OFF_TILE : static_cast<std::uint8_t>(below);
                        }
                    }
                    out.link.push_back(link);
                }
            }
            out.first.push_back(out.Floors());
        }
    }
    rcFreeCompactHeightfield(chf);
    return true;
}

// The stage's floor of a built scene: sound, the same from a small memory window, and Recast's own floor. A scene
// with slopes may differ from Recast's in `slack` columns: there a floor's height falls within float's rounding of a
// cell's line, and Recast counts it from its heightfield's origin in float.
Built builtScene(std::string const& name, Geo const& geo, Rules const& r, int cells, FloorFacts& facts,
                 long long slack = 0)
{
    Built whole = build(geo, paramsFor(r, cells, 0, 0, cells));
    check(whole.ok, name + ": the floor is built (" + whole.error + ")");
    if (!whole.ok)
        return whole;
    facts = factsOf(whole.floor, r);
    check(facts.sound, name + ": the table is sound (" + facts.fault + ")");
    check(facts.oneWay == 0, name + ": every link is answered (" + std::to_string(facts.oneWay) + " are not)");
    Built const windowed = build(geo, paramsFor(r, cells, 0, 0, 23));
    check(windowed.ok && columnsDiffering(whole.floor, windowed.floor) == 0 && windowed.stats.windows > 1,
          name + ": the same floor from windows of 23 cells");
    bool sameRemoved = windowed.ok && windowed.floor.removed.size() == whole.floor.removed.size();
    for (std::size_t i = 0; sameRemoved && i < whole.floor.removed.size(); ++i)
        sameRemoved = whole.floor.removed[i].column == windowed.floor.removed[i].column &&
                      whole.floor.removed[i].height == windowed.floor.removed[i].height &&
                      whole.floor.removed[i].cause == windowed.floor.removed[i].cause;
    check(sameRemoved, name + ": the same removed spans and causes from windows of 23 cells");
    TileFloor reference;
    bool const refOk = referenceFloor(geo, paramsFor(r, cells, 0, 0, cells), reference);
    long long const differ = refOk ? columnsDiffering(whole.floor, reference) : -1;
    check(differ >= 0 && differ <= slack, name + ": Recast's own front half gives the same floor (" +
                                              std::to_string(differ) + " columns differ)");
    return whole;
}

int chamfer(int a, int b)
{
    return 3 * std::min(a, b) + 2 * (std::max(a, b) - std::min(a, b));
}

void ruleScenes()
{
    Rules const r = rulesFor(4000);
    int const cells = 180;
    auto cellOf = [&r](double yards) { return static_cast<int>(std::floor(yards / r.cs)); };
    FloorFacts facts;

    {
        // open ground that goes on beyond the tile: one floor in every column, the edge marked on its links
        Geo geo;
        geo.flat(-5.0, -5.0, 30.0, 30.0, 3.37);
        Built const b = builtScene("open ground", geo, r, cells, facts);
        if (b.ok)
        {
            bool one = b.floor.Floors() == static_cast<std::uint32_t>(cells * cells);
            for (std::uint32_t i = 0; one && i < b.floor.Floors(); ++i)
                one = b.floor.area[i] == MeshRules::AREA_GROUND && yardsOf(b.floor, i) >= 3.37 &&
                      yardsOf(b.floor, i) < 3.37 + r.cs;
            check(one, "open ground: one ground floor per column, at the sheet's height");
            std::uint32_t const corner = firstAt(b.floor, 0, 0);
            std::uint32_t const inner = firstAt(b.floor, 90, 90);
            check(b.floor.link[corner * 4ull + 0] == MeshBorders::LINK_OFF_TILE &&
                      b.floor.link[corner * 4ull + 3] == MeshBorders::LINK_OFF_TILE &&
                      b.floor.link[corner * 4ull + 1] == 0 && b.floor.link[corner * 4ull + 2] == 0 &&
                      b.floor.link[inner * 4ull + 0] == 0 && facts.linked == 1,
                  "open ground: linked all over, the tile's edge marked");
        }
    }
    {
        // A room with a pillar: the floor ends one cell (the ledge) and the bot's radius off the room's edge and the
        // radius off the pillar, by the erosion's own measure (2 a cell along an axis, 3 across). The pillar is a
        // hollow box that stands in the floor, as a model does. A thin one (1 yd) leaves a hole and nothing else; a
        // wide one (1.66 yd) also keeps a patch of the floor it encloses and a patch on its top, each the radius
        // off its walls: the smallest pieces a tile holds.
        struct Room
        {
            char const* name;
            double far;
            int linked;
        };
        Room const rooms[2] = { { "room with a pillar", 12.27, 1 }, { "room with a hollow block", 12.93, 3 } };
        for (Room const& room : rooms)
        {
            std::string const name = room.name;
            Geo geo;
            geo.flat(2.03, 2.03, 22.03, 22.03, 1.11);
            geo.box(11.27, 11.27, room.far, room.far, 0.61, 9.0);
            Built const b = builtScene(name, geo, r, cells, facts);
            if (!b.ok)
                continue;
            int const lo = cellOf(2.03) + 1 + r.radius;
            int const hi = cellOf(22.03) - 1 - r.radius;
            int const p0 = cellOf(11.27);
            int const p1 = cellOf(room.far);
            long long wrong = 0;
            long long roomFloors = 0;
            long long patches = 0;
            std::string firstWrong;
            for (int z = 0; z < cells; ++z)
            {
                for (int x = 0; x < cells; ++x)
                {
                    int const dx = std::max({ p0 - x, x - p1, 0 });
                    int const dz = std::max({ p0 - z, z - p1, 0 });
                    bool const core = x >= p0 + 1 + r.radius && x <= p1 - 1 - r.radius && z >= p0 + 1 + r.radius &&
                                      z <= p1 - 1 - r.radius;
                    bool expect = x >= lo && x <= hi && z >= lo && z <= hi;
                    if (expect && (dx || dz))
                    {
                        int const dist = !dx ? 2 * (dz - 1) : !dz ? 2 * (dx - 1)
                                                                  : std::min(chamfer(dx - 1, dz), chamfer(dx, dz - 1));
                        expect = dist >= 2 * r.radius;
                    }
                    else if (expect)
                        expect = core;
                    int const n = floorsAt(b.floor, x, z);
                    int atRoom = 0;
                    int atTop = 0;
                    for (int k = 0; k < n; ++k)
                    {
                        double const h = yardsOf(b.floor, firstAt(b.floor, x, z) + static_cast<std::uint32_t>(k));
                        atRoom += h >= 1.11 && h < 1.11 + r.cs ? 1 : 0;
                        atTop += h >= 9.0 && h < 9.0 + r.cs ? 1 : 0;
                    }
                    roomFloors += atRoom;
                    patches += core ? 1 : 0;
                    if (atRoom != (expect ? 1 : 0) || atTop != (core ? 1 : 0) || atRoom + atTop != n)
                    {
                        if (!wrong)
                            firstWrong = ", the first at " + std::to_string(x) + ", " + std::to_string(z) + " with " +
                                         std::to_string(n) + " floor(s)";
                        ++wrong;
                    }
                }
            }
            check(wrong == 0 && roomFloors > 15000, name + ": the floor by rule, cell by cell (" +
                                                        std::to_string(wrong) + " cells differ" + firstWrong + ")");
            check(facts.linked == room.linked && facts.stacked == patches && patches == (room.linked == 3 ? 9 : 0),
                  name + ": " + std::to_string(room.linked) + " linked floor(s), " + std::to_string(patches) +
                      " cells enclosed (" + std::to_string(facts.linked) + ", " + std::to_string(facts.stacked) + ")");
        }
    }
    {
        // a bridge over a road: the deck's columns hold two floors and no link joins them
        Geo geo;
        geo.flat(-5.0, -5.0, 30.0, 30.0, 0.4);
        geo.box(-5.0, 10.03, 30.0, 13.03, 4.1, 4.6);
        Built const b = builtScene("bridge over a road", geo, r, cells, facts);
        if (b.ok)
        {
            int const z0 = cellOf(10.03) + 1 + r.radius;
            int const z1 = cellOf(13.03) - 1 - r.radius;
            long long wrong = 0;
            for (int z = 0; z < cells; ++z)
                for (int x = 0; x < cells; ++x)
                    wrong += floorsAt(b.floor, x, z) == (z >= z0 && z <= z1 ? 2 : 1) ? 0 : 1;
            check(wrong == 0 && z1 - z0 + 1 == 13, "bridge over a road: two floors in the deck's columns, one beside");
            check(facts.linked == 2 && facts.stacked == 13ll * cells, "bridge over a road: road and deck are two "
                                                                      "linked floors");
        }
    }
    {
        // a ramp that winds twice round a square: four landings and four ramps a turn, 6 yd a turn
        Geo geo;
        double const in = 3.0;
        double const out = 6.2;
        double const c = 12.0;
        double const rise = 1.5;
        for (int k = 0; k < 8; ++k)
        {
            double const h = 1.0 + rise * k;
            switch (k % 4)
            {
                case 0:
                    geo.flat(c - out, c - out, c - in, c - in, h);
                    geo.sheet(c - in, c - out, c + in, c - in, h, h, h + rise, h + rise);
                    break;
                case 1:
                    geo.flat(c + in, c - out, c + out, c - in, h);
                    geo.sheet(c + in, c - in, c + out, c + in, h, h + rise, h + rise, h);
                    break;
                case 2:
                    geo.flat(c + in, c + in, c + out, c + out, h);
                    geo.sheet(c - in, c + in, c + in, c + out, h + rise, h + rise, h, h);
                    break;
                default:
                    geo.flat(c - out, c + in, c - in, c + out, h);
                    geo.sheet(c - out, c - in, c - in, c + in, h + rise, h, h, h + rise);
                    break;
            }
        }
        geo.flat(c - out, c - out, c - in, c - in, 1.0 + rise * 8);
        Built const b = builtScene("winding ramp", geo, r, cells, facts);
        if (b.ok)
        {
            int const landing = cellOf(c - (in + out) / 2);
            int const side = cellOf(c);
            check(floorsAt(b.floor, landing, landing) == 3 && floorsAt(b.floor, side, landing) == 2 &&
                      floorsAt(b.floor, side, side) == 0 && b.stats.maxFloorsInColumn == 3,
                  "winding ramp: three floors over the first landing, two over a ramp");
            check(facts.linked == 1 && facts.stacked > 1000, "winding ramp: one linked floor that lies over itself");
        }
    }
    {
        // a pond: a bowl with four even sides from its rim (5.03 yd) down to its bed (2.03 yd) over 5 yd, water at
        // 4.07 yd
        Geo geo;
        double const rim = 5.03;
        double const bedY = 2.03;
        double const level = 4.07;
        geo.flat(-5.0, -5.0, 30.0, 4.0, rim);
        geo.flat(-5.0, 20.0, 30.0, 30.0, rim);
        geo.flat(-5.0, 4.0, 4.0, 20.0, rim);
        geo.flat(20.0, 4.0, 30.0, 20.0, rim);
        double const outer[4][3] = { { 4.0, rim, 4.0 }, { 4.0, rim, 20.0 }, { 20.0, rim, 20.0 },
                                     { 20.0, rim, 4.0 } };
        double const inner[4][3] = { { 9.0, bedY, 9.0 }, { 9.0, bedY, 15.0 }, { 15.0, bedY, 15.0 },
                                     { 15.0, bedY, 9.0 } };
        for (int k = 0; k < 4; ++k)
        {
            int const n = (k + 1) % 4;
            geo.face(outer[k], outer[n], inner[n]);
            geo.face(outer[k], inner[n], inner[k]);
        }
        geo.flat(9.0, 9.0, 15.0, 15.0, bedY);
        geo.liquid(4.0, 4.0, 20.0, 20.0, level, MeshRules::AREA_WATER);
        Built const b = builtScene("pond", geo, r, cells, facts, cells * cells / 2000);
        if (b.ok)
        {
            int const mid = cellOf(12.0);
            std::uint32_t const bed = firstAt(b.floor, mid, mid);
            check(floorsAt(b.floor, mid, mid) == 2 && b.floor.area[bed] == MeshRules::AREA_GROUND &&
                      b.floor.area[bed + 1] == MeshRules::AREA_WATER && yardsOf(b.floor, bed + 1) >= level &&
                      yardsOf(b.floor, bed + 1) < level + r.cs && yardsOf(b.floor, bed) < bedY + r.cs,
                  "pond: water on the surface and ground on the bed in the middle");
            std::uint32_t const bank = firstAt(b.floor, cellOf(2.0), cellOf(2.0));
            check(floorsAt(b.floor, cellOf(2.0), cellOf(2.0)) == 1 && b.floor.area[bank] == MeshRules::AREA_GROUND,
                  "pond: ground on the bank");
            // The water's edge by rule: a floor above the surface is ground (PA118), so a cell is water where the
            // highest ground in it lies no higher than the top of the water's span (the surface's cell). On the
            // bowl's sides a cell's highest ground is at its side nearer the rim.
            double const top = std::ceil(level / r.cs) * r.cs;
            double const reach = (rim - top) / ((rim - bedY) / 5.0); // yd in from the bowl's rim
            int const w0 = static_cast<int>(std::ceil((4.0 + reach) / r.cs));
            int const w1 = static_cast<int>(std::floor((20.0 - reach) / r.cs)) - 1;
            long long const expect = static_cast<long long>(w1 - w0 + 1) * (w1 - w0 + 1);
            long long shoreLinks = 0;
            long long high = 0;
            for (int z = 0; z < cells; ++z)
            {
                for (int x = 0; x < cells; ++x)
                {
                    std::uint32_t const begin = firstAt(b.floor, x, z);
                    for (std::uint32_t i = begin; i < begin + static_cast<std::uint32_t>(floorsAt(b.floor, x, z)); ++i)
                    {
                        if (b.floor.area[i] != MeshRules::AREA_WATER)
                            continue;
                        high += yardsOf(b.floor, i) < level || yardsOf(b.floor, i) > level + 3 * r.cs ? 1 : 0;
                        for (int dir = 0; dir < 4; ++dir)
                        {
                            std::uint32_t const to = b.floor.Neighbour(i, x, z, dir);
                            if (to != MeshBorders::NO_FLOOR && b.floor.area[to] == MeshRules::AREA_GROUND)
                                ++shoreLinks;
                        }
                    }
                }
            }
            long long const water = facts.byArea[MeshRules::AREA_WATER];
            check(high == 0 && water == expect,
                  "pond: the water lies on the surface, as wide as the bowl there (" + std::to_string(water) +
                      " cells, by rule " + std::to_string(expect) + ")");
            check(shoreLinks > 300 && facts.linked == 2, "pond: the shore is linked all round (" +
                                                             std::to_string(shoreLinks) + " links); bank and water "
                                                             "are one linked floor, the bed another");
        }
    }
    {
        // floors stacked four high
        Geo geo;
        geo.flat(-5.0, -5.0, 30.0, 30.0, 0.3);
        for (double h : { 2.6, 6.1, 9.6 })
            geo.box(-5.0, -5.0, 30.0, 30.0, h - 0.4, h);
        Built const b = builtScene("stacked floors", geo, r, cells, facts);
        if (b.ok)
            check(b.floor.Floors() == 4u * cells * cells && facts.linked == 4 && b.stats.maxFloorsInColumn == 4,
                  "stacked floors: four floors in every column, four linked floors");
    }

    // the floor of column (x, z) within 0.3 yd of a height, or NO_FLOOR
    auto floorNear = [](TileFloor const& f, int x, int z, double yards)
    {
        std::uint32_t const begin = firstAt(f, x, z);
        for (std::uint32_t i = begin; i < begin + static_cast<std::uint32_t>(floorsAt(f, x, z)); ++i)
            if (std::fabs(yardsOf(f, i) - yards) < 0.3)
                return i;
        return MeshBorders::NO_FLOOR;
    };
    auto areaNear = [&floorNear](TileFloor const& f, int x, int z, double yards)
    {
        std::uint32_t const i = floorNear(f, x, z, yards);
        return i == MeshBorders::NO_FLOOR ? -1 : int(f.area[i]);
    };
    auto removedAt = [](TileFloor const& f, int x, int z, int cause)
    {
        std::uint32_t const column = static_cast<std::uint32_t>(x + z * f.size);
        for (MeshBorders::RemovedSpan const& rs : f.removed)
            if (rs.column == column && rs.cause == cause)
                return true;
        return false;
    };
    auto wall = [](Geo& geo, double x, double z0, double z1, double y0, double y1)
    {
        int const a = geo.vert(geo.sv, x, y0, z0);
        int const b = geo.vert(geo.sv, x, y0, z1);
        int const c = geo.vert(geo.sv, x, y1, z1);
        int const d = geo.vert(geo.sv, x, y1, z0);
        geo.tri(a, b, c);
        geo.tri(a, c, d);
    };
    int const ground = MeshRules::AREA_GROUND;
    int const steep = MeshRules::AREA_STEEP;
    int const water = MeshRules::AREA_WATER;
    {
        // A quay (PA118): water at 2.07 yd beside two streets, 1.6 and 0.85 yd above the surface, each with a wall
        // face down to the bed. Recast's merge gave the liquid's id to the wall's top, a strip at the street's
        // height; by the rule a floor above the surface is ground: the strip is ground, a step down into the water
        // where the street is within a step of it, and taken with the bot's radius where it is not.
        Geo geo;
        double const level = 2.07;
        double const high = level + 1.6;
        double const low = level + 0.85;
        geo.flat(10.0, -5.0, 30.0, 30.0, 0.0);
        geo.flat(-5.0, -5.0, 10.0, 12.0, high);
        geo.flat(-5.0, 12.0, 10.0, 30.0, low);
        wall(geo, 10.0, -5.0, 12.0, 0.0, high);
        wall(geo, 10.0, 12.0, 30.0, 0.0, low);
        geo.liquid(10.0, -5.0, 30.0, 30.0, level, MeshRules::AREA_WATER);
        Built const b = builtScene("quay", geo, r, cells, facts);
        TileFloor stock;
        bool const stockOk = referenceFloor(geo, paramsFor(r, cells, 0, 0, cells), stock, true);
        if (b.ok && stockOk)
        {
            auto raised = [&](TileFloor const& f)
            {
                long long n = 0;
                for (std::uint32_t i = 0; i < f.Floors(); ++i)
                    n += f.area[i] == water && yardsOf(f, i) > level + 3 * r.cs ? 1 : 0;
                return n;
            };
            long long const stockRaised = raised(stock);
            check(raised(b.floor) == 0 && stockRaised > 0,
                  "quay: no water above the surface (Recast's own merge puts " + std::to_string(stockRaised) +
                      " water cells on the streets' height)");
            check(areaNear(b.floor, cellOf(5.0), cellOf(5.0), high) == ground &&
                      areaNear(b.floor, cellOf(5.0), cellOf(20.0), low) == ground &&
                      areaNear(b.floor, cellOf(20.0), cellOf(5.0), level) == water,
                  "quay: both streets ground, water on the surface");
            // the step down: a street floor linked to a water floor, along the low quay only
            long long lowSteps = 0;
            long long highSteps = 0;
            for (int z = 0; z < cells; ++z)
            {
                for (int x = 0; x < cells; ++x)
                {
                    std::uint32_t const begin = firstAt(b.floor, x, z);
                    for (std::uint32_t i = begin; i < begin + static_cast<std::uint32_t>(floorsAt(b.floor, x, z));
                         ++i)
                    {
                        if (b.floor.area[i] != ground)
                            continue;
                        for (int dir = 0; dir < 4; ++dir)
                        {
                            std::uint32_t const to = b.floor.Neighbour(i, x, z, dir);
                            if (to != MeshBorders::NO_FLOOR && b.floor.area[to] == water)
                                ++(std::fabs(yardsOf(b.floor, i) - low) < 0.3 ? lowSteps : highSteps);
                        }
                    }
                }
            }
            check(lowSteps > 50 && highSteps == 0 && b.stats.liquidUnderRemoved > 0,
                  "quay: the low street steps down into the water along its quay (" + std::to_string(lowSteps) +
                      " links; " + std::to_string(highSteps) + " from elsewhere, " +
                      std::to_string(b.stats.liquidUnderRemoved) + " spans under a top that was no floor" +
                      "), the high one nowhere; the wall's top under the street's edge is ground");
        }
    }
    {
        // Marked areas (MAPPING.md): a 55 degree ramp (steep) and a 65 degree ramp (beyond the slope rule) in three
        // bands: under a plain area (steep turns ground, the 65 degree ramp stays none), under a walkable area (both
        // ground) and under none. A blocked area on the upper flat takes its cells and the bot's radius round it.
        Geo geo;
        double const t55 = std::tan(55.0 * PI / 180.0);
        double const t65 = std::tan(65.0 * PI / 180.0);
        double const mid = 2.0 + 3.0 * t55;                // the middle flat
        double const top = mid + 2.0 * t65;                // the upper flat
        double const bands[7] = { -5.0, 0.0, 8.0, 10.0, 18.0, 20.0, 30.0 };
        for (int k = 0; k < 6; ++k)
        {
            double const z0 = bands[k];
            double const z1 = bands[k + 1];
            geo.flat(-5.0, z0, 2.0, z1, 2.0);
            geo.sheet(2.0, z0, 5.0, z1, 2.0, 2.0, mid, mid);
            geo.flat(5.0, z0, 10.0, z1, mid);
            geo.sheet(10.0, z0, 12.0, z1, mid, mid, top, top);
            geo.flat(12.0, z0, 30.0, z1, top);
        }
        geo.mark(MeshRules::MarkedKind::Plain, 1.0, 0.0, 13.0, 8.0, 0.0, top + 1.0);
        geo.mark(MeshRules::MarkedKind::Walkable, 1.0, 10.0, 13.0, 18.0, 0.0, top + 1.0);
        geo.mark(MeshRules::MarkedKind::Blocked, 18.0, 2.0, 24.0, 8.0, top - 1.0, top + 1.0);
        Built const b = builtScene("marked areas", geo, r, cells, facts);
        if (b.ok)
        {
            int const r55 = cellOf(3.5);
            int const r65 = cellOf(11.0);
            int const plain = cellOf(4.0);
            int const walk = cellOf(14.0);
            int const none = cellOf(22.0);
            double const h55 = 2.0 + 1.5 * t55;
            double const h65 = mid + 1.0 * t65;
            check(areaNear(b.floor, r55, none, h55) == steep && areaNear(b.floor, r55, plain, h55) == ground &&
                      areaNear(b.floor, r55, walk, h55) == ground,
                  "marked areas: the 55 degree ramp steep, ground under a plain and under a walkable area (" +
                      std::to_string(areaNear(b.floor, r55, none, h55)) + ", " +
                      std::to_string(areaNear(b.floor, r55, plain, h55)) + ", " +
                      std::to_string(areaNear(b.floor, r55, walk, h55)) + ")");
            check(areaNear(b.floor, r65, none, h65) == -1 && areaNear(b.floor, r65, plain, h65) == -1 &&
                      areaNear(b.floor, r65, walk, h65) == ground,
                  "marked areas: the 65 degree ramp no floor, under a plain area neither, ground under a walkable "
                  "area");
            int const inside = cellOf(21.0);
            int const close = cellOf(18.0 - 0.3);
            int const apart = cellOf(18.0 - 1.0);
            check(areaNear(b.floor, inside, cellOf(5.0), top) == -1 &&
                      areaNear(b.floor, close, cellOf(5.0), top) == -1 &&
                      areaNear(b.floor, apart, cellOf(5.0), top) == ground &&
                      removedAt(b.floor, inside, cellOf(5.0), MeshBorders::CUT_BLOCKED) &&
                      removedAt(b.floor, close, cellOf(5.0), MeshBorders::CUT_RADIUS) &&
                      !removedAt(b.floor, apart, cellOf(5.0), MeshBorders::CUT_RADIUS),
                  "marked areas: a blocked area takes its cells and the bot's radius round them, each with its "
                  "cause");
            // the cut file's form: a piece per cause and layer, every removed span of the tile once
            MeshBorders::BorderParams bp;
            bp.apron = 0;
            MeshStage::FloorHeights cut;
            std::vector<std::uint8_t> bytes;
            std::string error;
            bool const made = MeshBorders::removedCells(b.floor, bp, cut, error) &&
                              MeshStage::serializeFloor(cut, bytes, error);
            bool causes = made && cut.pieceRuns.size() % MeshBorders::CUT_CAUSES == 1;
            std::uint64_t byCause[MeshBorders::CUT_CAUSES] = {};
            for (std::size_t piece = 0; causes && piece + 1 < cut.pieceRuns.size(); ++piece)
                for (std::uint32_t run = cut.pieceRuns[piece]; run < cut.pieceRuns[piece + 1]; ++run)
                    byCause[piece % MeshBorders::CUT_CAUSES] += cut.runLen[run];
            for (int c = 0; c < MeshBorders::CUT_CAUSES; ++c)
                causes = causes && byCause[c] == b.stats.removed[c];
            check(causes && cut.heights.size() == b.floor.removed.size() && b.stats.removed[MeshBorders::CUT_BLOCKED],
                  "marked areas: the cut file holds every removed span under its cause (" + error + ")");
        }
    }
    {
        // PA.1: a face of 55 degrees or a vertical one that rises 1 yd (a step) or 3 yd. Vertical: a step joins the
        // two flats, ground on both sides and on the step's edge; 3 yd parts them. Slanted: the 3 yd face keeps the
        // steep tag, the flats on both sides stay ground where they meet it.
        Geo geo;
        double const t55 = std::tan(55.0 * PI / 180.0);
        double const run1 = 1.0 / t55;
        double const run3 = 3.0 / t55;
        geo.flat(-5.0, -5.0, 5.0, 12.0, 0.0);
        geo.sheet(5.0, -5.0, 5.0 + run1, 12.0, 0.0, 0.0, 1.0, 1.0);
        geo.flat(5.0 + run1, -5.0, 15.0, 12.0, 1.0);
        geo.sheet(15.0, -5.0, 15.0 + run3, 12.0, 1.0, 1.0, 4.0, 4.0);
        geo.flat(15.0 + run3, -5.0, 30.0, 12.0, 4.0);
        geo.flat(-5.0, 12.0, 5.0, 30.0, 0.0);
        wall(geo, 5.0, 12.0, 30.0, 0.0, 1.0);
        geo.flat(5.0, 12.0, 15.0, 30.0, 1.0);
        wall(geo, 15.0, 12.0, 30.0, 1.0, 4.0);
        geo.flat(15.0, 12.0, 30.0, 30.0, 4.0);
        Built const b = builtScene("steps and steep faces", geo, r, cells, facts);
        if (b.ok)
        {
            int const zs = cellOf(4.0);
            int const zv = cellOf(20.0);
            // walk along +x from the low flat: the floors met until the link breaks
            auto walkTo = [&](int z, double fromX)
            {
                int x = cellOf(fromX);
                std::uint32_t i = floorNear(b.floor, x, z, 0.0);
                while (i != MeshBorders::NO_FLOOR && x + 1 < cells)
                {
                    std::uint32_t const to = b.floor.Neighbour(i, x, z, 2);
                    if (to == MeshBorders::NO_FLOOR)
                        break;
                    i = to;
                    ++x;
                }
                return i == MeshBorders::NO_FLOOR ? -1.0 : yardsOf(b.floor, i);
            };
            long long steepCells[2] = { 0, 0 }; // on the 1 yd and the 3 yd slanted face
            for (int x = cellOf(5.0); x <= cellOf(15.0 + run3); ++x)
            {
                std::uint32_t const begin = firstAt(b.floor, x, zs);
                for (std::uint32_t i = begin; i < begin + static_cast<std::uint32_t>(floorsAt(b.floor, x, zs)); ++i)
                    if (b.floor.area[i] == steep)
                        ++steepCells[x < cellOf(10.0) ? 0 : 1];
            }
            check(areaNear(b.floor, cellOf(5.0), zv, 1.0) == ground && walkTo(zv, 2.0) < 1.5 &&
                      walkTo(zv, 2.0) > 0.5,
                  "steps and steep faces: a vertical step of 1 yd is ground on its edge and joins the flats, one of "
                  "3 yd parts them");
            check(steepCells[1] >= 5 && areaNear(b.floor, cellOf(15.0) - 1, zs, 1.0) == ground &&
                      areaNear(b.floor, cellOf(15.0 + run3) + 1, zs, 4.0) == ground,
                  "steps and steep faces: a slanted face of 3 yd keeps the steep tag (" +
                      std::to_string(steepCells[1]) + " cells), the flats beside it ground");
            check(steepCells[0] == 0,
                  "steps and steep faces: a slanted face of 1 yd at 55 degrees is a step, ground across it (" +
                      std::to_string(steepCells[0]) + " steep cells)");
        }
    }
}

// the floor of column (x, z) within half a yard of a height, or NO_FLOOR
std::uint32_t floorAtHeight(TileFloor const& f, int x, int z, double yards)
{
    if (x < 0 || z < 0 || x >= f.size || z >= f.size)
        return MeshBorders::NO_FLOOR;
    std::uint32_t best = MeshBorders::NO_FLOOR;
    double bestOff = 0.5;
    std::uint32_t const begin = firstAt(f, x, z);
    for (std::uint32_t i = begin; i < begin + static_cast<std::uint32_t>(floorsAt(f, x, z)); ++i)
    {
        double const off = std::fabs(yardsOf(f, i) - yards);
        if (off < bestOff)
        {
            best = i;
            bestOff = off;
        }
    }
    return best;
}

// A bot's walk (the steep tag refused): whether floor `to` is reached from floor `from` of column (x, z)
bool botWalk(TileFloor const& f, int x, int z, std::uint32_t from, std::uint32_t to)
{
    if (from == MeshBorders::NO_FLOOR || to == MeshBorders::NO_FLOOR || f.area[from] == MeshRules::AREA_STEEP)
        return false;
    std::vector<std::uint8_t> seen(f.Floors(), 0);
    std::vector<std::array<int, 3>> queue;
    queue.push_back({ static_cast<int>(from), x, z });
    seen[from] = 1;
    for (std::size_t head = 0; head < queue.size(); ++head)
    {
        std::array<int, 3> const node = queue[head];
        for (int dir = 0; dir < 4; ++dir)
        {
            std::uint32_t const n = f.Neighbour(static_cast<std::uint32_t>(node[0]), node[1], node[2], dir);
            if (n == MeshBorders::NO_FLOOR || seen[n] || f.area[n] == MeshRules::AREA_STEEP)
                continue;
            if (n == to)
                return true;
            seen[n] = 1;
            queue.push_back({ static_cast<int>(n), node[1] + rcGetDirOffsetX(dir), node[2] + rcGetDirOffsetY(dir) });
        }
    }
    return false;
}

// A surface over a strip of the plan, turned `dir` degrees from +x and set at (cx, cz): u runs across it (uphill),
// v along it over `length`; its profile across (u, height) at v = -length / 2 is `p0`, at +length / 2 `p1` (the same
// number of points, joined straight)
void strip(Geo& geo, double cx, double cz, double dir, double length, std::vector<std::array<double, 2>> const& p0,
           std::vector<std::array<double, 2>> const& p1)
{
    double const c = std::cos(dir * PI / 180.0);
    double const s = std::sin(dir * PI / 180.0);
    auto place = [&](std::array<double, 2> const& p, double v, double* out)
    {
        out[0] = cx + p[0] * c - v * s;
        out[1] = p[1];
        out[2] = cz + p[0] * s + v * c;
    };
    for (std::size_t j = 0; j + 1 < p0.size(); ++j)
    {
        double a[3];
        double b[3];
        double d[3];
        double e[3];
        place(p0[j], -length / 2.0, a);
        place(p0[j + 1], -length / 2.0, b);
        place(p1[j + 1], length / 2.0, d);
        place(p1[j], length / 2.0, e);
        geo.face(a, b, d);
        geo.face(a, d, e);
    }
}

// One element of the step faces' scene: a strip (or a bump) and what PA.1 expects of it
struct FaceElement
{
    std::string name;
    double cx = 0.0;
    double cz = 0.0;
    double dir = 0.0;
    double length = 5.0;
    std::vector<std::array<double, 2>> p0; // the profile at both ends
    std::vector<std::array<double, 2>> p1;
    double run0 = 0.0; // the face's run across (u from 0) at both ends
    double run1 = 0.0;
    double rise0 = 0.0;
    double rise1 = 0.0;
    int expect = 0; // 0: a step (no steep floor, the flats joined), 1: above one step (nothing freed, parted),
                    // 2: shown only, 3: low here and high there, 4: a bump (no steep floor)
};

// PA.1 at any cell size (pathing PA121c2): a steep face (50 to 60 degrees) that rises no more than one step is a step,
// ground for a bot, slanted or vertical, at any direction to the grid; one that rises above one step keeps the steep
// tag, and the rule changes nothing else. Faces below, at and above one step at three angles and three directions,
// vertical ones, a 70 degree one (beyond the slope rule: shown, not judged), a staircase of low faces that together
// rise above a step, a low bump, a face that is low in one stretch and high in another, and a long cliff. The floor is
// the same from windows of 23 cells, from Recast's own front half and from a tile that overlaps this one.
void stepFaceScenes(int perEdge)
{
    Rules const r = rulesFor(perEdge);
    std::string const at = " at " + std::to_string(perEdge) + " (" + std::to_string(r.cs).substr(0, 5) + " yd)";
    double const step = r.climb * r.cs;
    double const base = 10.0;
    auto rad = [](double degrees) { return degrees * PI / 180.0; };

    std::vector<FaceElement> elements;
    auto face = [&](std::string const& name, double cx, double cz, double dir, double angle, double rise, int expect)
    {
        double const run = angle >= 90.0 ? 0.0 : rise / std::tan(rad(angle));
        FaceElement e;
        e.name = name;
        e.cx = cx;
        e.cz = cz;
        e.dir = dir;
        e.p0 = { { -2.4, base }, { 0.0, base }, { run, base + rise }, { run + 2.4, base + rise } };
        e.p1 = e.p0;
        e.run0 = e.run1 = run;
        e.rise0 = e.rise1 = rise;
        e.expect = expect;
        elements.push_back(e);
    };

    // slanted faces: just below, at and above one step (above by a cell's rise and the heights' rounding) and 3 yd
    double const angles[3] = { 50.5, 55.0, 59.5 };
    double const dirs[3] = { 0.0, 30.0, 45.0 };
    int k = 0;
    for (double angle : angles)
    {
        double const above = step + r.cs * std::sqrt(2.0) * std::tan(rad(angle)) + 2.0 * r.cs;
        double const rises[4] = { 0.5, step - 0.002, above, 3.0 };
        for (int ri = 0; ri < 4; ++ri)
        {
            for (double dir : dirs)
            {
                char name[96];
                std::snprintf(name, sizeof(name), "a %.2f yd face at %.1f degrees, %.0f degrees to the grid",
                              rises[ri], angle, dir);
                face(name, 6.0 + 9.5 * (k % 6), 6.0 + 9.5 * (k / 6), dir, angle, rises[ri], ri < 2 ? 0 : 1);
                ++k;
            }
        }
    }
    // vertical faces, and one of 70 degrees (beyond the slope rule, not the steep tag's)
    double const vertical[3] = { 0.5, step - 0.002, step + 2.0 * r.cs };
    for (int i = 0; i < 6; ++i)
    {
        char name[96];
        std::snprintf(name, sizeof(name), "a vertical %.2f yd face, %.0f degrees to the grid", vertical[i % 3],
                      i < 3 ? 0.0 : 30.0);
        face(name, 6.0 + 9.5 * i, 63.0, i < 3 ? 0.0 : 30.0, 90.0, vertical[i % 3], i % 3 < 2 ? 0 : 1);
    }
    face("a 0.60 yd face at 70 degrees", 63.0, 63.0, 0.0, 70.0, 0.6, 2);
    {
        // a staircase: four faces of 0.6 yd at 55 degrees, treads of 0.5 yd between them
        double const run = 0.6 / std::tan(rad(55.0));
        FaceElement e;
        e.name = "a staircase of four 0.6 yd faces at 55 degrees";
        e.p0 = { { -2.4, base } };
        double u = 0.0;
        for (int stair = 0; stair < 4; ++stair)
        {
            e.p0.push_back({ u, base + 0.6 * stair });
            e.p0.push_back({ u + run, base + 0.6 * (stair + 1) });
            u += run + (stair < 3 ? 0.5 : 2.4);
        }
        e.p0.push_back({ u, base + 2.4 });
        e.p1 = e.p0;
        e.cx = 72.5;
        e.cz = 63.0;
        e.dir = 30.0;
        e.run0 = e.run1 = u - 2.4;
        e.rise0 = e.rise1 = 2.4;
        elements.push_back(e);
    }
    {
        // chains (review of PA121c2): a face at 55 degrees whose two halves each rise above one step, parted by a
        // 0.3 yd ledge, then by a 40 degree band at 30 degrees to the grid: neither half is a step. Shown only: four
        // 0.6 yd faces at 55 degrees with treads of 0.02 yd, and a hillside of 0.5 yd faces at 58 and 46 degrees by
        // turns, 3 yd in all (each steep face lies within one step between two floors, so the rule frees it: G502)
        double const t = std::tan(rad(55.0));
        double const half = step + r.cs * std::sqrt(2.0) * t + 2.0 * r.cs;
        double const u1 = half / t;
        for (int variant = 0; variant < 4; ++variant)
        {
            FaceElement e;
            e.p0 = { { -2.4, base } };
            double u = 0.0;
            double h = base;
            auto rise = [&](double run, double up)
            {
                e.p0.push_back({ u, h });
                u += run;
                h += up;
            };
            if (variant < 2)
            {
                e.name = variant ? "a face at 55 degrees, each half above one step, a 40 degree band between"
                                 : "a face at 55 degrees, each half above one step, a 0.3 yd ledge between";
                rise(u1, half);
                rise(0.3, variant ? 0.3 * std::tan(rad(40.0)) : 0.0);
                rise(u1, half);
                e.expect = 1;
            }
            else if (variant == 2)
            {
                e.name = "four 0.6 yd faces at 55 degrees with treads of 0.02 yd";
                for (int stair = 0; stair < 4; ++stair)
                {
                    rise(0.6 / t, 0.6);
                    if (stair < 3)
                        rise(0.02, 0.0);
                }
                e.expect = 2;
            }
            else
            {
                e.name = "a hillside of 0.5 yd faces at 58 and 46 degrees by turns, 3 yd";
                for (int turn = 0; turn < 6; ++turn)
                    rise(0.5 / std::tan(rad(turn % 2 ? 46.0 : 58.0)), 0.5);
                e.expect = 2;
            }
            e.p0.push_back({ u, h });
            e.p0.push_back({ u + 2.4, h });
            e.p1 = e.p0;
            e.cx = 70.0;
            e.cz = 8.0 + 10.0 * variant;
            e.dir = variant == 1 ? 30.0 : 0.0;
            e.run0 = e.run1 = u;
            e.rise0 = e.rise1 = h - base;
            elements.push_back(e);
        }
    }
    {
        // a face of 55 degrees from 0.4 yd at one end to 3.2 yd at the other, along x
        double const t = std::tan(rad(55.0));
        FaceElement e;
        e.name = "a face low in one stretch and high in another";
        e.p0 = { { -2.4, base }, { 0.0, base }, { 0.4 / t, base + 0.4 }, { 0.4 / t + 2.4, base + 0.4 } };
        e.p1 = { { -2.4, base }, { 0.0, base }, { 3.2 / t, base + 3.2 }, { 3.2 / t + 2.4, base + 3.2 } };
        e.cx = 20.0;
        e.cz = 72.0;
        e.dir = 90.0;
        e.length = 24.0;
        e.run0 = 0.4 / t;
        e.run1 = 3.2 / t;
        e.rise0 = 0.4;
        e.rise1 = 3.2;
        e.expect = 3;
        elements.push_back(e);
    }
    {
        // a long cliff: 3 yd at 55 degrees, 20 yd long, 30 degrees to the grid
        double const run = 3.0 / std::tan(rad(55.0));
        FaceElement e;
        e.name = "a long cliff";
        e.p0 = { { -2.4, base }, { 0.0, base }, { run, base + 3.0 }, { run + 2.4, base + 3.0 } };
        e.p1 = e.p0;
        e.cx = 55.0;
        e.cz = 77.0;
        e.dir = 120.0;
        e.length = 20.0;
        e.run0 = e.run1 = run;
        e.rise0 = e.rise1 = 3.0;
        e.expect = 1;
        elements.push_back(e);
    }
    {
        FaceElement e;
        e.name = "a low bump";
        e.cx = 82.0;
        e.cz = 63.0;
        e.length = 3.0;
        e.rise0 = e.rise1 = 0.4;
        e.expect = 4;
        elements.push_back(e);
    }

    Geo geo;
    for (FaceElement const& e : elements)
    {
        if (e.expect != 4)
        {
            strip(geo, e.cx, e.cz, e.dir, e.length, e.p0, e.p1);
            continue;
        }
        // a pyramid 0.4 yd high on a square of flat ground (its sides 53 degrees)
        geo.flat(e.cx - 1.5, e.cz - 1.5, e.cx + 1.5, e.cz + 1.5, base);
        double const tip[3] = { e.cx, base + 0.4, e.cz };
        double const corner[4][3] = { { e.cx - 0.3, base, e.cz - 0.3 }, { e.cx + 0.3, base, e.cz - 0.3 },
                                      { e.cx + 0.3, base, e.cz + 0.3 }, { e.cx - 0.3, base, e.cz + 0.3 } };
        for (int c = 0; c < 4; ++c)
            geo.face(corner[c], corner[(c + 1) % 4], tip);
    }

    int const cells = static_cast<int>(std::ceil(92.0 / r.cs));
    FloorFacts facts;
    Built const b = builtScene("step faces" + at, geo, r, cells, facts, static_cast<long long>(cells) * cells / 200);
    FloorParams plain = paramsFor(r, cells, 0, 0, cells);
    plain.stepFaces = false;
    Built const without = build(geo, plain);
    if (!b.ok || !without.ok)
        return;

    // only the tag changes: the same floors and links, a steep floor made ground or nothing changed
    long long changed = 0;
    bool onlyTags = b.floor.first == without.floor.first && b.floor.height == without.floor.height &&
                    b.floor.link == without.floor.link;
    for (std::uint32_t i = 0; onlyTags && i < b.floor.Floors(); ++i)
    {
        if (b.floor.area[i] == without.floor.area[i])
            continue;
        onlyTags = without.floor.area[i] == MeshRules::AREA_STEEP && b.floor.area[i] == MeshRules::AREA_GROUND;
        ++changed;
    }
    check(onlyTags && changed > 0 && static_cast<std::uint64_t>(changed) <= b.stats.stepFacesFreed,
          "step faces" + at + ": only steep floors become ground, the floors and links stay (" +
              std::to_string(changed) + " floors; the rule counted " + std::to_string(b.stats.stepFacesFreed) +
              ", some of them then within the bot's radius of an edge)");

    // the same floor from a tile that overlaps this one, its edges through the faces
    {
        Built const moved = build(geo, paramsFor(r, cells, cells / 2, -cells / 3, 41));
        long long shared = 0;
        long long const differ = moved.ok ? sharedCellsDiffering(b.floor, moved.floor, shared) : -1;
        check(differ == 0 && shared > 0, "step faces" + at + ": a tile that overlaps this one gives the same floors "
                                         "in the shared cells (" + std::to_string(differ) + " of " +
                                             std::to_string(shared) + " differ)");
    }

    auto cellOf = [&r](double yards) { return static_cast<int>(std::floor(yards / r.cs)); };
    auto steepIn = [](TileFloor const& f, int x, int z)
    {
        int n = 0;
        std::uint32_t const begin = firstAt(f, x, z);
        for (std::uint32_t i = begin; i < begin + static_cast<std::uint32_t>(floorsAt(f, x, z)); ++i)
            n += f.area[i] == MeshRules::AREA_STEEP ? 1 : 0;
        return n;
    };
    double const zone = 2.5; // yd from where a face's rise passes one step: either may hold there
    for (FaceElement const& e : elements)
    {
        double const c = std::cos(rad(e.dir));
        double const s = std::sin(rad(e.dir));
        // the face's columns away from its ends: steep floors with the rule and without it
        long long faceColumns = 0;
        long long steepWith = 0;
        long long steepWithout = 0;
        long long lowSteep = 0;            // a face low here and high there: where it is low
        long long highSteep[2] = { 0, 0 }; // and where it is high, with and without the rule
        long long nearSteep = 0;
        double const reachOut = e.length / 2.0 + 4.0;
        int const x0 = std::max(0, cellOf(e.cx - reachOut));
        int const x1 = std::min(cells - 1, cellOf(e.cx + reachOut));
        int const z0 = std::max(0, cellOf(e.cz - reachOut));
        int const z1 = std::min(cells - 1, cellOf(e.cz + reachOut));
        double const passes = (step - e.rise0) / (e.rise1 - e.rise0 + 1e-9) * e.length - e.length / 2.0;
        double const highFrom = (step + 1.0 - e.rise0) / (e.rise1 - e.rise0 + 1e-9) * e.length - e.length / 2.0;
        for (int z = z0; z <= z1; ++z)
        {
            for (int x = x0; x <= x1; ++x)
            {
                double const dx = (x + 0.5) * r.cs - e.cx;
                double const dz = (z + 0.5) * r.cs - e.cz;
                double const u = dx * c + dz * s;
                double const v = -dx * s + dz * c;
                double const t = (v + e.length / 2.0) / e.length;
                double const run = e.run0 + (e.run1 - e.run0) * t;
                bool const inside = e.expect == 4 ? std::fabs(dx) < 0.5 && std::fabs(dz) < 0.5
                                                  : std::fabs(v) < e.length / 2.0 - 1.0 && u > -0.3 && u < run + 0.3;
                if (!inside)
                    continue;
                ++faceColumns;
                int const with = steepIn(b.floor, x, z);
                int const plainSteep = steepIn(without.floor, x, z);
                steepWith += with;
                steepWithout += plainSteep;
                if (e.expect != 3)
                    continue;
                if (v < passes - zone)
                    lowSteep += with;
                else if (v > highFrom + zone)
                {
                    highSteep[0] += with;
                    highSteep[1] += plainSteep;
                }
                else
                    nearSteep += with;
            }
        }
        // the flats on both sides, beside the face's middle (near the low end where the face changes)
        double const v = e.expect == 3 ? -e.length / 2.0 + 1.5 : 0.0;
        int const lx = cellOf(e.cx - 1.2 * c - v * s);
        int const lz = cellOf(e.cz - 1.2 * s + v * c);
        double const runHere = e.run0 + (e.run1 - e.run0) * (v + e.length / 2.0) / e.length;
        int const ux = cellOf(e.cx + (runHere + 1.2) * c - v * s);
        int const uz = cellOf(e.cz + (runHere + 1.2) * s + v * c);
        double const top = base + e.rise0 + (e.rise1 - e.rise0) * (v + e.length / 2.0) / e.length;
        std::uint32_t const lower = floorAtHeight(b.floor, lx, lz, base);
        std::uint32_t const upper = floorAtHeight(b.floor, ux, uz, top);
        bool const joined = botWalk(b.floor, lx, lz, lower, upper);
        std::string const counts = " (" + std::to_string(steepWith) + " steep floors, " +
                                   std::to_string(steepWithout) + " without the rule, on " +
                                   std::to_string(faceColumns) + " columns)";
        switch (e.expect)
        {
            case 0:
                check(steepWith == 0 && faceColumns > 0 && joined,
                      "step faces" + at + ": " + e.name + " is a step, a bot walks over it" + counts);
                break;
            case 1:
                check(steepWith == steepWithout && faceColumns > 0 && lower != MeshBorders::NO_FLOOR &&
                          upper != MeshBorders::NO_FLOOR && !joined,
                      "step faces" + at + ": " + e.name + " keeps its steep floors, a bot does not cross it" + counts +
                          (joined ? " joined" : "") + (lower == MeshBorders::NO_FLOOR ? " no lower flat" : "") +
                          (upper == MeshBorders::NO_FLOOR ? " no upper flat" : ""));
                break;
            case 2:
                std::cout << "step faces" << at << ": " << e.name << ": the flats are " << (joined ? "" : "not ")
                          << "joined (beyond the slope rule, not PA.1's tag)" << counts << "\n";
                break;
            case 3:
                check(lowSteep == 0 && highSteep[0] == highSteep[1] && highSteep[0] > 0 && joined,
                      "step faces" + at + ": " + e.name + ": a step where it is low, a bot walks over it there; " +
                          "where it rises above one step its steep floors stay (" + std::to_string(highSteep[0]) +
                          " of " + std::to_string(highSteep[1]) + "), " + std::to_string(nearSteep) +
                          " steep floors within 2.5 yd of where it passes");
                break;
            default:
                check(steepWith == 0 && faceColumns > 0, "step faces" + at + ": " + e.name + " is ground" + counts);
                break;
        }
    }

    // the row across a face of 1 yd at 55 degrees (the cause PA121c found: the span merge frees only the cells the
    // face shares with plain ground)
    if (perEdge == 4000 || perEdge == 8000)
    {
        Geo row;
        double const run = 1.0 / std::tan(rad(55.0));
        row.flat(0.0, 0.0, 3.0, 4.0, base);
        row.sheet(3.0, 0.0, 3.0 + run, 4.0, base, base, base + 1.0, base + 1.0);
        row.flat(3.0 + run, 0.0, 6.0 + run, 4.0, base + 1.0);
        int const n = cellOf(8.0);
        FloorParams p = paramsFor(r, n, 0, 0, n);
        Built const with = build(row, p);
        p.stepFaces = false;
        Built const plainRow = build(row, p);
        int const z = cellOf(2.0);
        std::string text[2];
        for (int x = cellOf(3.0) - 1; with.ok && plainRow.ok && x <= cellOf(3.0 + run) + 1; ++x)
        {
            for (int w = 0; w < 2; ++w)
            {
                TileFloor const& f = w ? with.floor : plainRow.floor;
                std::uint32_t const i = floorAtHeight(f, x, z, base + 0.5);
                char const* kind = i == MeshBorders::NO_FLOOR            ? "none"
                                   : f.area[i] == MeshRules::AREA_STEEP ? "steep"
                                                                         : "ground";
                char cell[48];
                std::snprintf(cell, sizeof(cell), " %.2f:%s", i == MeshBorders::NO_FLOOR ? 0.0 : yardsOf(f, i), kind);
                text[w] += cell;
            }
        }
        std::cout << "step faces" << at << ": the row across a 1 yd face at 55 degrees (yd:kind), span merge only:"
                  << text[0] << "\n  with the step faces:" << text[1] << "\n";
    }
    std::cout << "step faces" << at << ": reach " << MeshRules::stepFaceReach(r.climb, r.cs, r.cs, 50.0f)
              << " links, margin " << b.stats.margin << " cells; " << b.stats.stepFacesFreed
              << " steep floors made ground, " << b.stats.steepKept << " kept\n";
}

void limits()
{
    Rules const r = rulesFor(4000);
    {
        Geo geo;
        geo.flat(-5.0, -5.0, 30.0, 30.0, 3.37);
        FloorParams p = paramsFor(r, 180, 0, 0, 60);
        p.maxWindowSpans = 1000;
        Built const b = build(geo, p);
        check(!b.ok && b.error.find("spans") != std::string::npos,
              "limits: a window with more spans than a compact heightfield indexes is refused (" + b.error + ")");
    }
    {
        Geo geo;
        for (int k = 0; k < 70; ++k)
            geo.flat(-3.0, -3.0, 9.0, 9.0, 1.0 + 2.0 * k);
        Built const b = build(geo, paramsFor(r, 40, 0, 0, 40));
        check(!b.ok && b.error.find("floors") != std::string::npos,
              "limits: a column with more floors than a compact heightfield links is refused (" + b.error + ")");
    }
    {
        Geo geo;
        geo.flat(-3.0, -3.0, 9.0, 9.0, 1.0);
        geo.flat(-3.0, -3.0, 9.0, 9.0, 9000.0);
        Built const b = build(geo, paramsFor(r, 40, 0, 0, 40));
        check(!b.ok && b.error.find("high") != std::string::npos,
              "limits: a tile higher than a span's height holds is refused (" + b.error + ")");
    }
    {
        Geo geo;
        Built const b = build(geo, paramsFor(r, 40, 0, 0, 40));
        check(b.ok && b.floor.Floors() == 0 && b.floor.first.size() == 1601, "limits: no triangles, no floor");
    }
}

// Noisy ground with cliffs, boxes, slabs in the air, a liquid and marked areas of the three kinds, sized in cells
// so that every cell size sees the same kind of scene
Geo randomScene(std::uint64_t seed, Rules const& r, int cells, std::int64_t x0, std::int64_t z0, double base)
{
    Rng rng(seed);
    Geo geo;
    geo.ox = static_cast<double>(x0) * r.cs;
    geo.oz = static_cast<double>(z0) * r.cs;
    double const side = cells * r.cs;
    double const sq = side / 7.3;
    int const n = 12;
    double const amp = sq * rng.range(0.1, 0.8);
    double const fx = rng.range(0.4, 1.3);
    double const fz = rng.range(0.4, 1.3);
    double const px = rng.range(0.0, 6.0);
    double const pz = rng.range(0.0, 6.0);
    std::vector<double> h(static_cast<std::size_t>((n + 1) * (n + 1)));
    for (int j = 0; j <= n; ++j)
        for (int i = 0; i <= n; ++i)
            h[static_cast<std::size_t>(i + j * (n + 1))] =
                base + amp * (std::sin(i * fx + px) + std::sin(j * fz + pz)) + amp * 0.5 * rng.range(-1.0, 1.0) +
                (rng.below(9) == 0 ? amp * 3.0 : 0.0);
    for (int j = 0; j < n; ++j)
    {
        for (int i = 0; i < n; ++i)
        {
            auto at = [&h](int a, int b) { return h[static_cast<std::size_t>(a + b * (n + 1))]; };
            geo.sheet((i - 2) * sq, (j - 2) * sq, (i - 1) * sq, (j - 1) * sq, at(i, j), at(i, j + 1), at(i + 1, j + 1),
                      at(i + 1, j));
        }
    }
    int const boxes = 3 + rng.below(6);
    for (int k = 0; k < boxes; ++k)
    {
        double const x = rng.range(-0.1, 0.9) * side;
        double const z = rng.range(-0.1, 0.9) * side;
        double const y = base + amp * rng.range(-2.0, 1.0);
        geo.box(x, z, x + rng.range(0.02, 0.35) * side, z + rng.range(0.02, 0.35) * side, y,
                y + r.cs * rng.range(2.0, 60.0));
    }
    int const slabs = 1 + rng.below(3);
    for (int k = 0; k < slabs; ++k)
    {
        double const x = rng.range(-0.2, 0.6) * side;
        double const z = rng.range(-0.2, 0.6) * side;
        double const y = base + amp * 2.0 + r.cs * rng.range(8.0, 40.0);
        geo.box(x, z, x + rng.range(0.2, 0.7) * side, z + rng.range(0.1, 0.4) * side, y, y + r.cs * 3.0);
    }
    unsigned char const liquids[3] = { MeshRules::AREA_WATER, MeshRules::AREA_MAGMA, MeshRules::AREA_SLIME };
    double const lx = rng.range(-0.3, 0.5) * side;
    double const lz = rng.range(-0.3, 0.5) * side;
    geo.liquid(lx, lz, lx + rng.range(0.4, 0.9) * side, lz + rng.range(0.4, 0.9) * side,
               base + amp * rng.range(-1.2, 0.6), liquids[rng.below(3)]);
    int const marks = rng.below(4);
    for (int k = 0; k < marks; ++k)
    {
        double const x = rng.range(0.0, 0.7) * side;
        double const z = rng.range(0.0, 0.7) * side;
        MeshRules::MarkedKind const kinds[3] = { MeshRules::MarkedKind::Walkable, MeshRules::MarkedKind::Blocked,
                                                 MeshRules::MarkedKind::Plain };
        geo.mark(kinds[rng.below(3)], x, z, x + rng.range(0.1, 0.4) * side, z + rng.range(0.1, 0.4) * side,
                 base - amp * 4.0, base + amp * rng.range(0.0, 6.0));
    }
    return geo;
}

void randomScenes(std::uint64_t seed, int scenes)
{
    std::cout << "random scenes: seed " << seed << ", " << scenes << " scenes\n";
    int const perEdges[3] = { 4000, 2000, 8000 };
    long long windowRed = 0;
    long long frameRed = 0;
    long long unsound = 0;
    long long mutantCaught = 0;
    long long markedChanged = 0;
    long long stacked = 0;
    long long oneWay = 0;
    long long floors = 0;
    long long byArea[17] = {};
    long long refColumns = 0;
    long long refDiffer = 0;
    for (int s = 0; s < scenes; ++s)
    {
        Rules const r = rulesFor(perEdges[s % 3]);
        Rng rng(seed * 1000003ull + static_cast<std::uint64_t>(s));
        int const cells = 96 + rng.below(64);
        std::int64_t const x0 = rng.below(140000) - 70000;
        std::int64_t const z0 = rng.below(140000) - 70000;
        double const base = rng.range(-60.0, 300.0);
        std::uint64_t const sceneSeed = rng.next();
        Geo const geo = randomScene(sceneSeed, r, cells, x0, z0, base);
        std::string const name = "scene " + std::to_string(s) + " (" + std::to_string(r.perEdge) + ")";

        Built const whole = build(geo, paramsFor(r, cells, x0, z0, cells));
        if (!whole.ok)
        {
            ++unsound;
            std::cout << "FAIL " << name << ": " << whole.error << "\n";
            continue;
        }
        FloorFacts const facts = factsOf(whole.floor, r);
        if (!facts.sound)
        {
            ++unsound;
            std::cout << "FAIL " << name << ": " << facts.fault << "\n";
        }
        stacked += facts.stacked;
        oneWay += facts.oneWay;
        floors += whole.floor.Floors();
        for (int a = 0; a < 17; ++a)
            byArea[a] += facts.byArea[a];

        // every window size gives the whole tile's floor
        for (int window : { cells / 2 + 3, 37, 16 })
        {
            Built const b = build(geo, paramsFor(r, cells, x0, z0, window));
            long long const differ = b.ok ? columnsDiffering(whole.floor, b.floor) : -1;
            if (differ != 0)
            {
                ++windowRed;
                std::cout << "FAIL " << name << ": windows of " << window << " cells change " << differ
                          << " columns\n";
            }
        }

        // a tile that overlaps this one, with another height origin, gives the same floors in the shared cells
        {
            Geo moved = geo;
            moved.flat(-9.0 * cells * r.cs, -9.0 * cells * r.cs, -8.0 * cells * r.cs, -8.0 * cells * r.cs,
                       base - 77.7);
            Built const b = build(moved, paramsFor(r, cells, x0 + cells / 2, z0 - cells / 3, 41));
            long long shared = 0;
            long long const differ = b.ok ? sharedCellsDiffering(whole.floor, b.floor, shared) : -1;
            if (differ != 0 || shared == 0 || b.floor.cellY0 == whole.floor.cellY0)
            {
                ++frameRed;
                std::cout << "FAIL " << name << ": an overlapping tile changes " << differ << " of " << shared
                          << " shared cells\n";
            }
        }

        // the mutant: a margin of one cell is seen
        {
            FloorParams p = paramsFor(r, cells, x0, z0, 16);
            p.margin = 1;
            Built const b = build(geo, p);
            mutantCaught += b.ok && columnsDiffering(whole.floor, b.floor) > 0 ? 1 : 0;
        }

        // the marked areas take part
        if (!geo.marked.empty())
        {
            Built const b = build(geo, paramsFor(r, cells, x0, z0, cells), false);
            markedChanged += b.ok && columnsDiffering(whole.floor, b.floor) > 0 ? 1 : 0;
        }

        // near the map's origin, where float holds a cell's place well: Recast's own front half gives this floor,
        // but for the cells where a triangle's edge lies within rounding of a cell's line
        if (s % 4 == 0)
        {
            Geo const near0 = randomScene(sceneSeed, r, cells, 0, 0, 20.0);
            Built const b = build(near0, paramsFor(r, cells, 0, 0, 50));
            TileFloor reference;
            if (b.ok && referenceFloor(near0, paramsFor(r, cells, 0, 0, cells), reference))
            {
                refColumns += static_cast<long long>(cells) * cells;
                refDiffer += columnsDiffering(b.floor, reference);
            }
            else
                ++unsound;
        }
    }
    check(unsound == 0, "random scenes: every floor is built and its table sound");
    check(windowRed == 0, "random scenes: the floor is the same for every window size (" +
                              std::to_string(windowRed) + " of " + std::to_string(scenes * 3) + " differ)");
    check(frameRed == 0, "random scenes: an overlapping tile gives the same floors in the shared cells (" +
                             std::to_string(frameRed) + " of " + std::to_string(scenes) + " differ)");
    check(mutantCaught * 2 > scenes, "random scenes: a margin of one cell is caught (in " +
                                         std::to_string(mutantCaught) + " of " + std::to_string(scenes) + ")");
    check(markedChanged > 0 && stacked > 0 && byArea[MeshRules::AREA_GROUND] > 0 &&
              byArea[MeshRules::AREA_STEEP] > 0 &&
              byArea[MeshRules::AREA_WATER] + byArea[MeshRules::AREA_MAGMA] + byArea[MeshRules::AREA_SLIME] > 0,
          "random scenes: they hold stacked floors, steep ground, liquid and marked areas that change the floor");
    check(refColumns > 0 && refDiffer * 200 <= refColumns,
          "random scenes: Recast's own front half gives the same floor near the origin (" +
              std::to_string(refDiffer) + " of " + std::to_string(refColumns) + " columns differ)");
    std::cout << "random scenes: " << floors << " floors (ground " << byArea[1] << ", steep " << byArea[16]
              << ", water " << byArea[8] << ", magma " << byArea[2] << ", slime " << byArea[4] << "), " << stacked
              << " stacked columns, " << oneWay << " one-way links, marked areas change " << markedChanged
              << " scenes, the mutant is caught in " << mutantCaught << "\n";
}

std::uint32_t u32At(std::vector<std::uint8_t> const& bytes, std::size_t at)
{
    std::uint32_t v = 0;
    if (at + 4 <= bytes.size())
        std::memcpy(&v, &bytes[at], 4);
    return v;
}

MeshStage::Stage smallStage()
{
    // map tile 48, 30 of map 0: world x -9066.67 to -8533.33, y 533.33 to 1066.67. A square of ground with a hole
    // and a square of water that shares its east edge point for point.
    MeshStage::Stage st;
    st.map = 0;
    st.tileX = 48;
    st.tileY = 30;
    st.stage = "borders";
    st.params = { { "cell", 0.13333333 }, { "ledgeReach", 2.0 } };
    st.fields = { { "by", "\"mesh-borders-selftest\"" }, { "report", "{\"pieces\":2}" } };
    double const xy[10][2] = { { 0, 0 }, { 10, 0 }, { 10, 10 }, { 0, 10 }, { 4, 4 }, { 4, 6 }, { 6, 6 }, { 6, 4 },
                               { 20, 0 }, { 20, 10 } };
    for (auto const& p : xy)
    {
        st.points.push_back(static_cast<float>(-9000.0 + p[0]));
        st.points.push_back(static_cast<float>(600.0 + p[1]));
        st.points.push_back(static_cast<float>(101.5 + p[0] * 0.1));
        st.flags.push_back(0);
    }
    st.flags[1] = MeshStage::POINT_JUNCTION;
    st.flags[2] = MeshStage::POINT_JUNCTION;
    st.pieces.resize(2);
    st.pieces[0].area = 1;
    st.pieces[0].loops = { { 0, 1, 2, 3 }, { 4, 5, 6, 7 } };
    st.pieces[1].area = 8;
    st.pieces[1].loops = { { 1, 8, 9, 2 } };
    return st;
}

// Two neighbouring map tiles beside the corner they share with two more (pathing PA121d), each built from what the
// generator loads for it (MeshBorders::takesSquare): one ground sheet of terrain squares over the four tiles, of it
// the squares the tile takes. The cells the two share hold the same floors, beside the corner too.
void tileInputs()
{
    for (int perEdge : { 4000, 8000 })
    {
        Rules const r = rulesFor(perEdge);
        int const cells = 48;
        std::int64_t const corner = 11ll * perEdge; // the cell line of the shared corner, in x and in z
        double const square = TILE / 128.0;
        auto tile = [&](int tileX, std::int64_t x0)
        {
            FloorParams const p = paramsFor(r, cells + 2, x0, corner - cells - 1, 1000);
            int const squares = MeshBorders::inputSquares(p);
            Geo geo;
            for (int gx = 11 * 128 - 6; gx < 11 * 128 + 6; ++gx)
            {
                for (int gz = 11 * 128 - 6; gz < 11 * 128 + 6; ++gz)
                {
                    if (!MeshBorders::takesSquare(gx / 128 - tileX, gz / 128 - 10, gx % 128, gz % 128, squares))
                        continue;
                    geo.flat(gx * square, gz * square, (gx + 1) * square, (gz + 1) * square, 0.0);
                }
            }
            return std::make_pair(build(geo, p), squares);
        };
        auto const [a, squaresA] = tile(10, corner - cells - 1);
        auto const [b, squaresB] = tile(11, corner - 1);
        long long shared = 0;
        long long const differ = a.ok && b.ok ? sharedCellsDiffering(a.floor, b.floor, shared) : -1;
        std::string const at = " at " + std::to_string(perEdge);
        check(squaresA == 1 && squaresB == 1, "tile inputs" + at + ": the margin reaches one terrain square");
        check(differ == 0 && shared == 2ll * (cells + 2), "tile inputs" + at + ": two neighbours give the same floors "
                                                          "in the cells they share, beside their shared corner too (" +
                                                              std::to_string(differ) + " of " +
                                                              std::to_string(shared) + " differ)");
    }
}

void writer(std::string const& writeTo)
{
    MeshStage::Stage const st = smallStage();
    std::vector<std::uint8_t> bytes;
    std::string error;
    bool const ok = MeshStage::serialize(st, bytes, error);
    check(ok, "writer: the small stage is written (" + error + ")");
    if (ok)
    {
        std::uint32_t const headerBytes = u32At(bytes, 8);
        std::string const header(bytes.begin() + 12, bytes.begin() + 12 + std::min<std::size_t>(headerBytes,
                                                                                               bytes.size() - 12));
        check(u32At(bytes, 0) == 0x4754534du && u32At(bytes, 4) == 1 &&
                  header.find("\"format\":\"mesh-stage\"") != std::string::npos &&
                  header.find("\"map\":0") != std::string::npos &&
                  header.find("\"tile\":[48,30]") != std::string::npos &&
                  header.find("\"stage\":\"borders\"") != std::string::npos &&
                  header.find("\"params\":{\"cell\":0.13333333,\"ledgeReach\":2}") != std::string::npos &&
                  header.find("\"report\":{\"pieces\":2}") != std::string::npos && header.front() == '{' &&
                  header.back() == '}',
              "writer: magic, version and the header's fields (" + header + ")");
        std::size_t at = (12 + headerBytes + 3) & ~static_cast<std::size_t>(3);
        std::uint32_t const expectCounts[7] = { 10, 2, 3, 12, 0, 0, 0 };
        bool counts = true;
        for (int k = 0; k < 7; ++k)
            counts = counts && u32At(bytes, at + 4u * static_cast<unsigned>(k)) == expectCounts[k];
        at += 28;
        bool points = bytes.size() >= at + 120 && std::memcmp(&bytes[at], st.points.data(), 120) == 0;
        at += 120;
        bool const flags = bytes.size() >= at + 12 && std::memcmp(&bytes[at], st.flags.data(), 10) == 0 &&
                           bytes[at + 10] == 0 && bytes[at + 11] == 0;
        at += 12;
        std::uint32_t const rest[] = { 1, 8,          // pieceArea
                                       0, 2, 3,       // pieceLoops
                                       0, 4, 8, 12,   // loopStart
                                       0, 1, 2, 3, 4, 5, 6, 7, 1, 8, 9, 2, // loopIdx
                                       0,             // polyStart
                                       0x444e454du }; // the end mark
        bool tables = true;
        for (std::uint32_t v : rest)
        {
            tables = tables && u32At(bytes, at) == v;
            at += 4;
        }
        check(counts && points && flags && tables && at == bytes.size(),
              "writer: counts, points, flags, tables and the end mark, byte for byte");
    }

    auto refused = [](MeshStage::Stage const& bad, char const* code)
    {
        std::vector<std::uint8_t> out;
        std::string why;
        bool const wrote = MeshStage::serialize(bad, out, why);
        check(!wrote && why.rfind(code, 0) == 0, std::string("writer: refuses ") + code + " (" + why + ")");
    };
    {
        MeshStage::Stage bad = st;
        bad.points.insert(bad.points.end(), { -9000.0f, 700.0f, 100.0f });
        bad.flags.push_back(0);
        refused(bad, "unused-point");
    }
    {
        MeshStage::Stage bad = st;
        bad.flags[3] = 8;
        refused(bad, "bad-flag");
    }
    {
        MeshStage::Stage bad = st;
        bad.pieces[1].loops[0] = { 1, 8 };
        refused(bad, "open-loop");
    }
    {
        MeshStage::Stage bad = st;
        bad.pieces[1].loops[0] = { 1, 8, 9, 2, 1 };
        refused(bad, "open-loop");
    }
    {
        MeshStage::Stage bad = st;
        bad.pieces[1].loops[0] = { 1, 8, 8, 9, 2 };
        refused(bad, "repeated-point");
    }
    {
        MeshStage::Stage bad = st;
        bad.pieces[1].loops[0] = { 1, 8, 10, 2 };
        refused(bad, "bad-index");
    }
    {
        MeshStage::Stage bad = st;
        bad.pieces[1].area = 3;
        refused(bad, "unknown-kind");
    }
    {
        MeshStage::Stage bad = st;
        bad.pieces[1].loops[0] = { 2, 9, 8, 1 };
        refused(bad, "winding");
    }
    {
        MeshStage::Stage bad = st;
        bad.pieces[0].loops[1] = { 7, 6, 5, 4 };
        refused(bad, "winding");
    }
    {
        // a thin triangle beside the world's x axis (tile 48, 31): no area in doubles on absolute coordinates, but
        // counter-clockwise by its exact turn, so the writer and the reader take it (PA124b2); wound the other way or
        // flat it is refused
        MeshStage::Stage thin = st;
        thin.tileY = 31;
        thin.points = { -9000.0f, std::ldexp(1.0f, -28), 100.0f, -8999.5f, 500.75f, 100.0f,
                        -9000.0f, std::ldexp(5.0f, -30), 100.0f };
        thin.flags = { 0, 0, 0 };
        thin.pieces.resize(1);
        thin.pieces[0].area = 1;
        thin.pieces[0].loops = { { 0, 1, 2 } };
        double doubles = 0.0;
        for (int k = 0; k < 3; ++k)
        {
            float const* a = &thin.points[std::size_t(k) * 3];
            float const* b = &thin.points[std::size_t((k + 1) % 3) * 3];
            doubles += double(a[0]) * double(b[1]) - double(b[0]) * double(a[1]);
        }
        check(doubles == 0.0 && MeshStage::orient2d(&thin.points[0], &thin.points[3], &thin.points[6]) == 1,
              "writer: the thin triangle has no area in doubles, a counter-clockwise turn exactly");
        std::vector<std::uint8_t> out;
        std::string why;
        MeshStage::Stage back;
        bool const taken = MeshStage::serialize(thin, out, why) && MeshStage::parse(out.data(), out.size(), back, why);
        check(taken, "writer: takes a thin triangle beside a world axis by its exact turn (" + why + ")");
        thin.pieces[0].loops[0] = { 2, 1, 0 };
        refused(thin, "winding");
        thin.pieces[0].loops[0] = { 0, 1, 2 };
        thin.points[3] = -9000.0f;
        refused(thin, "degenerate");
    }
    {
        MeshStage::Stage bad = st;
        bad.pieces[1].loops.clear();
        refused(bad, "hole-without-outer");
    }
    {
        MeshStage::Stage bad = st;
        bad.points[0] = -9100.0f;
        refused(bad, "outside-tile");
    }
    {
        MeshStage::Stage bad = st;
        bad.stage = "floors";
        refused(bad, "header");
    }
    {
        MeshStage::Stage bad = st;
        bad.tileX = 64;
        refused(bad, "header");
    }
    {
        MeshStage::Stage bad = st;
        bad.flags.pop_back();
        refused(bad, "bad-flag");
    }
    check(MeshStage::fileName(0, 48, 30) == "0004830.mstage" && MeshStage::fileName(571, 5, 7) == "5710507.mstage",
          "writer: the file's name is <MMMXXYY>.mstage");

    if (!writeTo.empty())
    {
        bool const wrote = MeshStage::writeFile(writeTo, st, error);
        check(wrote, "writer: " + writeTo + " is written (" + error + ")");
    }
}

double peakMemoryMb(double& commitMb)
{
    commitMb = 0.0;
#ifdef _WIN32
    struct Counters
    {
        unsigned long cb;
        unsigned long pageFaults;
        std::size_t peakWorkingSet;
        std::size_t rest[7];
    };
    Counters c{};
    c.cb = sizeof(c);
    if (K32GetProcessMemoryInfo(GetCurrentProcess(), &c, sizeof(c)))
    {
        commitMb = static_cast<double>(c.rest[6]) / 1048576.0;
        return static_cast<double>(c.peakWorkingSet) / 1048576.0;
    }
#endif
    return 0.0;
}

// One synthetic map tile of real size: ground in squares of 4.17 yd as a map's terrain (hills and cliffs, one
// square beyond the tile's edge), houses with walls, three floors, a ramp and a roof, small boxes, long decks in the
// air, and a liquid over the whole tile at a height that leaves lakes in the valleys.
Geo benchScene(Rules const& r, std::uint64_t seed, std::int64_t x0, std::int64_t z0)
{
    Rng rng(seed);
    Geo geo;
    geo.ox = static_cast<double>(x0) * r.cs;
    geo.oz = static_cast<double>(z0) * r.cs;
    double const sq = TILE / 128.0;
    auto ground = [](double x, double z)
    {
        return 60.0 + 14.0 * std::sin(x * 0.021 + 1.0) * std::cos(z * 0.017 + 0.3) +
               5.0 * std::sin(x * 0.11 + z * 0.07) + 6.0 * std::tanh((std::sin(x * 0.05) + std::cos(z * 0.043)) * 4.0);
    };
    for (int j = -1; j < 129; ++j)
    {
        for (int i = -1; i < 129; ++i)
        {
            double const xa = i * sq;
            double const xb = xa + sq;
            double const za = j * sq;
            double const zb = za + sq;
            int const a = geo.vert(geo.sv, xa, ground(xa, za), za);
            int const b = geo.vert(geo.sv, xa, ground(xa, zb), zb);
            int const c = geo.vert(geo.sv, xb, ground(xb, zb), zb);
            int const d = geo.vert(geo.sv, xb, ground(xb, za), za);
            int const m = geo.vert(geo.sv, xa + sq / 2, ground(xa + sq / 2, za + sq / 2), za + sq / 2);
            geo.tri(a, b, m);
            geo.tri(b, c, m);
            geo.tri(c, d, m);
            geo.tri(d, a, m);
            geo.liquid(xa, za, xb, zb, 52.0, MeshRules::AREA_WATER);
        }
    }
    for (int k = 0; k < 500; ++k)
    {
        double const x = rng.range(0.0, TILE - 20.0);
        double const z = rng.range(0.0, TILE - 20.0);
        double const w = rng.range(8.0, 20.0);
        double const d = rng.range(8.0, 20.0);
        double const y = ground(x + w / 2, z + d / 2) - 1.0;
        geo.box(x, z, x + w, z + 0.6, y, y + 13.0);
        geo.box(x, z + d - 0.6, x + w, z + d, y, y + 13.0);
        geo.box(x, z, x + 0.6, z + d, y, y + 13.0);
        geo.box(x + w - 0.6, z, x + w, z + d * 0.6, y, y + 13.0);
        for (int level = 0; level < 4; ++level)
            geo.box(x, z, x + w, z + d, y + 0.6 + 4.0 * level, y + 1.0 + 4.0 * level);
        for (int level = 0; level < 2; ++level)
            geo.sheet(x + 1.0, z + 1.0, x + 3.5, z + d - 1.0, y + 1.0 + 4.0 * level, y + 5.0 + 4.0 * level,
                      y + 5.0 + 4.0 * level, y + 1.0 + 4.0 * level);
    }
    for (int k = 0; k < 4000; ++k)
    {
        double const x = rng.range(0.0, TILE - 3.0);
        double const z = rng.range(0.0, TILE - 3.0);
        double const y = ground(x, z) - 0.5;
        geo.box(x, z, x + rng.range(0.5, 2.5), z + rng.range(0.5, 2.5), y, y + rng.range(1.0, 4.0));
    }
    for (int k = 0; k < 40; ++k)
    {
        double const x = rng.range(0.0, TILE - 60.0);
        double const z = rng.range(0.0, TILE - 5.0);
        double const y = ground(x + 30.0, z) + 6.0;
        geo.box(x, z, x + 60.0, z + 4.0, y, y + 0.5);
    }
    return geo;
}

void benchBorders(TileFloor const& floor, Rules const& r);

int bench(int cells, int window)
{
    Rules const r = rulesFor(cells);
    std::int64_t const x0 = static_cast<std::int64_t>(cells);       // world y 533.33 to 1066.67
    std::int64_t const z0 = -17 * static_cast<std::int64_t>(cells); // world x -9066.67 to -8533.33
    Geo const geo = benchScene(r, 121, x0, z0);
    // the tile and the cell round it that the borders read
    FloorParams p = paramsFor(r, cells + 2, x0 - 1, z0 - 1, window);
    auto const start = std::chrono::steady_clock::now();
    Built const b = build(geo, p);
    double const seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    if (!b.ok)
    {
        std::cout << "bench: refused, " << b.error << "\n";
        return 1;
    }
    double commitMb = 0.0;
    double const peakMb = peakMemoryMb(commitMb);
    long long stacked = 0;
    long long with = 0;
    for (std::size_t c = 0; c + 1 < b.floor.first.size(); ++c)
    {
        std::uint32_t const n = b.floor.first[c + 1] - b.floor.first[c];
        stacked += n > 1 ? 1 : 0;
        with += n > 0 ? 1 : 0;
    }
    std::size_t const tableBytes = b.floor.first.size() * 4 + b.floor.height.size() * 2 + b.floor.area.size() +
                                   b.floor.link.size();
    std::printf("bench: %d cells of %.4f yd, windows of %d (+%d) cells: %d windows\n", cells, r.cs, window,
                b.stats.margin, b.stats.windows);
    std::printf("bench: %zu solid and %zu liquid triangles; %u floors in %lld of %lld columns, %lld stacked, at most "
                "%d in a column; a window held at most %u spans\n",
                geo.st.size() / 3, geo.lt.size() / 3, b.floor.Floors(), with,
                static_cast<long long>(cells) * cells, stacked, b.stats.maxFloorsInColumn, b.stats.peakWindowSpans);
    std::printf("bench: %.1f s (raster %.1f, filters %.1f, compact and erosion %.1f, table %.1f); peak working set "
                "%.0f MB, peak commit %.0f MB, the tile's table %.0f MB\n",
                seconds, b.stats.rasterSeconds, b.stats.filterSeconds, b.stats.compactSeconds, b.stats.tableSeconds,
                peakMb, commitMb, static_cast<double>(tableBytes) / 1048576.0);
    benchBorders(b.floor, r);
    return 0;
}

// ---- 7 to 9: the pieces, their loops and their points ----

using MeshBorders::BorderCheck;
using MeshBorders::BorderParams;
using MeshBorders::Borders;
using MeshBorders::DROPPED_PIECE;
using MeshBorders::NO_FLOOR;
using MeshBorders::NO_PIECE;

struct Tile
{
    Built built;
    BorderParams params;
    Borders borders;
    MeshStage::FloorHeights heights;
    BorderCheck check;
    std::string error;
    bool ok = false;
};

BorderParams borderParams(Rules const& r, int apron)
{
    BorderParams p;
    p.map = 0;
    p.tileX = 31;
    p.tileY = 31;
    p.apron = apron;
    p.walkableClimb = r.climb;
    p.selfReach = r.radius + r.reach + 1;
    return p;
}

void bordersOf(Tile& t)
{
    t.ok = false;
    if (!MeshBorders::buildBorders(t.built.floor, t.params, t.borders, t.error) ||
        !MeshBorders::floorHeights(t.built.floor, t.params, t.borders, t.heights, t.error))
        return;
    t.check = MeshBorders::checkBorders(t.built.floor, t.params, t.borders, t.heights);
    t.ok = true;
}

// a tile of `cells` cells from (x0, z0) of the map's grid: its floor with the apron round it, and its borders
Tile tileOf(Geo const& geo, Rules const& r, int cells, std::int64_t x0, std::int64_t z0, int window,
            BorderParams const& params)
{
    Tile t;
    t.params = params;
    t.built = build(geo, paramsFor(r, cells + 2 * params.apron, x0 - params.apron, z0 - params.apron, window));
    if (!t.built.ok)
        t.error = t.built.error;
    else
        bordersOf(t);
    return t;
}

struct PieceFacts
{
    long long pieces = 0;
    long long holes = 0;
    long long cut = 0;       // floors of one kind joined by links that had to be cut
    long long shared = 0;    // cell sides between two pieces
    long long touches = 0;   // places a piece's loops pass twice
    long long junctions = 0;
    long long levels = 0;    // places with more than one point: floors above each other
    long long dropped = 0;   // floors of dropped islands
};

// The stage's rules worked out again the slow way from the floor's table: every floor of the tile in one piece; a
// piece of one kind, one floor in a column, joined by links, never beside or across a corner from itself without a
// step or a shared point; no cut where none is needed; the loops exactly the sides of the piece's cells in the plan,
// the outer loop first and counter-clockwise in world x, y, every hole clockwise and inside it, no loop through
// itself; a point at its corner, at the lowest of the floors that meet there, one point for them all and none for
// two such sets; the flags; a border between two pieces the same two points on both sides; the heights file the
// pieces' cells; two loops of a piece share no point. Returns the first fault in words.
std::string borderFault(Tile const& tile, PieceFacts& facts)
{
    TileFloor const& f = tile.built.floor;
    Borders const& b = tile.borders;
    MeshStage::Stage const& st = b.stage;
    int const size = f.size;
    int const apron = tile.params.apron;
    int const climb = tile.params.walkableClimb;
    int const reach = std::max(1, tile.params.selfReach);
    std::uint32_t const n = f.Floors();
    std::uint32_t const pieces = static_cast<std::uint32_t>(st.pieces.size());
    std::uint32_t const across = static_cast<std::uint32_t>(size) + 1;
    static int const DX[4] = { -1, 0, 1, 0 };
    static int const DZ[4] = { 0, 1, 0, -1 };
    static int const QX[4] = { -1, 0, 0, -1 };
    static int const QZ[4] = { -1, -1, 0, 0 };
    auto inTable = [size](int x, int z) { return x >= 0 && z >= 0 && x < size && z < size; };
    auto own = [size, apron](int x, int z)
    {
        return x >= apron && z >= apron && x < size - apron && z < size - apron;
    };
    auto colOf = [size](int x, int z)
    {
        return static_cast<std::size_t>(x) + static_cast<std::size_t>(z) * static_cast<std::size_t>(size);
    };
    std::vector<int> fx(n);
    std::vector<int> fz(n);
    for (int z = 0; z < size; ++z)
        for (int x = 0; x < size; ++x)
            for (std::uint32_t i = f.first[colOf(x, z)]; i < f.first[colOf(x, z) + 1]; ++i)
            {
                fx[i] = x;
                fz[i] = z;
            }
    auto mutual = [&](std::uint32_t i, int dir) -> std::uint32_t
    {
        std::uint32_t const to = f.Neighbour(i, fx[i], fz[i], dir);
        return to != NO_FLOOR && f.Neighbour(to, fx[to], fz[to], dir ^ 2) == i ? to : NO_FLOOR;
    };
    auto kept = [&](std::uint32_t i) { return b.pieceOf[i] < pieces; };
    auto pieceAt = [&](int x, int z, std::uint32_t piece) -> std::uint32_t
    {
        if (!inTable(x, z))
            return NO_FLOOR;
        for (std::uint32_t i = f.first[colOf(x, z)]; i < f.first[colOf(x, z) + 1]; ++i)
            if (b.pieceOf[i] == piece)
                return i;
        return NO_FLOOR;
    };
    if (b.pieceOf.size() != n || b.pointCorner.size() != st.flags.size() || st.points.size() != st.flags.size() * 3)
        return "the borders' tables do not fit the floor";

    // the floors that meet at a corner, in sets that share a point
    struct Meet
    {
        std::uint32_t floor;
        int quad;
        int set;
    };
    auto meets = [&](int px, int pz) -> std::vector<Meet>
    {
        std::vector<Meet> m;
        for (int q = 0; q < 4; ++q)
        {
            if (!inTable(px + QX[q], pz + QZ[q]))
                continue;
            std::size_t const c = colOf(px + QX[q], pz + QZ[q]);
            for (std::uint32_t i = f.first[c]; i < f.first[c + 1]; ++i)
                m.push_back({ i, q, static_cast<int>(m.size()) });
        }
        auto setOf = [&m](int k)
        {
            while (m[static_cast<std::size_t>(k)].set != k)
                k = m[static_cast<std::size_t>(k)].set;
            return k;
        };
        auto join = [&m, &setOf](int a, int c)
        {
            a = setOf(a);
            c = setOf(c);
            if (a != c)
                m[static_cast<std::size_t>(std::max(a, c))].set = std::min(a, c);
        };
        int const count = static_cast<int>(m.size());
        std::vector<char> beside(m.size(), 0);
        for (int a = 0; a < count; ++a)
        {
            for (int c = 0; c < count; ++c)
            {
                Meet const& ma = m[static_cast<std::size_t>(a)];
                Meet const& mc = m[static_cast<std::size_t>(c)];
                if (((ma.quad + 1) & 3) != mc.quad)
                    continue;
                int dir = 0;
                while (DX[dir] != QX[mc.quad] - QX[ma.quad] || DZ[dir] != QZ[mc.quad] - QZ[ma.quad])
                    ++dir;
                if (mutual(ma.floor, dir) != mc.floor)
                    continue;
                join(a, c);
                beside[static_cast<std::size_t>(a)] = 1;
                beside[static_cast<std::size_t>(c)] = 1;
            }
        }
        auto pick = [&](int a)
        {
            int best = -1;
            int bestGap = climb + 1;
            for (int c = 0; c < count; ++c)
            {
                Meet const& ma = m[static_cast<std::size_t>(a)];
                Meet const& mc = m[static_cast<std::size_t>(c)];
                int const gap = std::abs(static_cast<int>(f.height[mc.floor]) - static_cast<int>(f.height[ma.floor]));
                if (mc.quad != ((ma.quad + 2) & 3) || beside[static_cast<std::size_t>(c)] || gap >= bestGap)
                    continue;
                best = c;
                bestGap = gap;
            }
            return best;
        };
        for (int a = 0; a < count; ++a)
        {
            if (beside[static_cast<std::size_t>(a)])
                continue;
            int const c = pick(a);
            if (c >= 0 && pick(c) == a)
                join(a, c);
        }
        for (int a = 0; a < count; ++a)
            m[static_cast<std::size_t>(a)].set = setOf(a);
        return m;
    };
    auto sameSet = [&](std::uint32_t i, std::uint32_t j, int px, int pz)
    {
        int si = -1;
        int sj = -2;
        for (Meet const& mt : meets(px, pz))
        {
            si = mt.floor == i ? mt.set : si;
            sj = mt.floor == j ? mt.set : sj;
        }
        return si == sj;
    };

    // 1. the pieces
    std::vector<std::uint32_t> joined(n);
    std::vector<std::uint32_t> ofKind(n);
    std::iota(joined.begin(), joined.end(), 0u);
    std::iota(ofKind.begin(), ofKind.end(), 0u);
    auto rootOf = [](std::vector<std::uint32_t>& parent, std::uint32_t a)
    {
        while (parent[a] != a)
            a = parent[a] = parent[parent[a]];
        return a;
    };
    long long keptFloors = 0;
    for (std::uint32_t i = 0; i < n; ++i)
    {
        std::uint32_t const p = b.pieceOf[i];
        if (!own(fx[i], fz[i]))
        {
            if (p != NO_PIECE)
                return "a floor of the apron is in a piece";
            continue;
        }
        if (p == DROPPED_PIECE)
        {
            ++facts.dropped;
            continue;
        }
        if (p >= pieces)
            return "a floor of the tile is in no piece";
        ++keptFloors;
        if (f.area[i] != st.pieces[p].area)
            return "piece " + std::to_string(p) + " holds floor of two kinds";
        for (std::uint32_t j = f.first[colOf(fx[i], fz[i])]; j < i; ++j)
            if (b.pieceOf[j] == p)
                return "piece " + std::to_string(p) + " holds two floors of one column";
        for (int dir = 0; dir < 4; ++dir)
        {
            std::uint32_t const to = mutual(i, dir);
            std::uint32_t const beside = pieceAt(fx[i] + DX[dir], fz[i] + DZ[dir], p);
            if (beside != NO_FLOOR && beside != to)
                return "piece " + std::to_string(p) + " lies beside itself without a step";
            if (to == NO_FLOOR || !own(fx[to], fz[to]) || !kept(to))
                continue;
            if (b.pieceOf[to] == p)
                joined[rootOf(joined, i)] = rootOf(joined, to);
            if (f.area[to] == f.area[i])
                ofKind[rootOf(ofKind, i)] = rootOf(ofKind, to);
        }
        for (int q = 0; q < 4; ++q)
        {
            int const px = fx[i] - QX[q];
            int const pz = fz[i] - QZ[q];
            std::uint32_t const acrossIt = pieceAt(px + QX[(q + 2) & 3], pz + QZ[(q + 2) & 3], p);
            if (acrossIt != NO_FLOOR && !sameSet(i, acrossIt, px, pz))
                return "piece " + std::to_string(p) + " meets itself at a corner in two points";
        }
    }
    {
        std::vector<std::uint32_t> pieceRoot(pieces, NO_FLOOR);
        std::vector<std::uint32_t> kindPiece(n, NO_PIECE); // by a kind's root: its piece, DROPPED_PIECE for several
        std::vector<char> needsCut(n, 0);
        for (std::uint32_t i = 0; i < n; ++i)
        {
            if (!own(fx[i], fz[i]) || !kept(i))
                continue;
            std::uint32_t const p = b.pieceOf[i];
            std::uint32_t const root = rootOf(joined, i);
            if (pieceRoot[p] != NO_FLOOR && pieceRoot[p] != root)
                return "piece " + std::to_string(p) + " is not one floor joined by links";
            pieceRoot[p] = root;
            std::uint32_t const kindRoot = rootOf(ofKind, i);
            kindPiece[kindRoot] = kindPiece[kindRoot] == NO_PIECE || kindPiece[kindRoot] == p ? p : DROPPED_PIECE;
        }
        // where a floor of one kind would lie over itself: its own floor in the column, or on the way straight on
        auto ofKindAt = [&](int x, int z, std::uint32_t kindRoot, std::uint32_t but) -> bool
        {
            if (!inTable(x, z) || !own(x, z))
                return false;
            for (std::uint32_t j = f.first[colOf(x, z)]; j < f.first[colOf(x, z) + 1]; ++j)
                if (j != but && kept(j) && rootOf(ofKind, j) == kindRoot)
                    return true;
            return false;
        };
        for (std::uint32_t i = 0; i < n; ++i)
        {
            if (!own(fx[i], fz[i]) || !kept(i))
                continue;
            std::uint32_t const kindRoot = rootOf(ofKind, i);
            bool cut = ofKindAt(fx[i], fz[i], kindRoot, i);
            for (int dir = 0; dir < 4 && !cut; ++dir)
            {
                std::uint32_t cur = i;
                for (int step = 0; step < reach && !cut; ++step)
                {
                    std::uint32_t const next = mutual(cur, dir);
                    cut = ofKindAt(fx[cur] + DX[dir], fz[cur] + DZ[dir], kindRoot, next);
                    if (next == NO_FLOOR)
                        break;
                    cur = next;
                }
            }
            for (int q = 0; q < 4 && !cut; ++q)
            {
                int const px = fx[i] - QX[q];
                int const pz = fz[i] - QZ[q];
                int const ox = px + QX[(q + 2) & 3];
                int const oz = pz + QZ[(q + 2) & 3];
                if (!inTable(ox, oz) || !own(ox, oz))
                    continue;
                for (std::uint32_t j = f.first[colOf(ox, oz)]; j < f.first[colOf(ox, oz) + 1]; ++j)
                    cut = cut || (kept(j) && rootOf(ofKind, j) == kindRoot && !sameSet(i, j, px, pz));
            }
            needsCut[kindRoot] = needsCut[kindRoot] || cut ? 1 : 0;
        }
        for (std::uint32_t i = 0; i < n; ++i)
        {
            if (kindPiece[i] == NO_PIECE)
                continue;
            facts.cut += needsCut[i] ? 1 : 0;
            if (kindPiece[i] == DROPPED_PIECE && !needsCut[i])
                return "a floor of one kind is cut where it does not lie over itself (cell " +
                       std::to_string(fx[i] - apron) + ", " + std::to_string(fz[i] - apron) + ")";
        }
    }
    facts.pieces += pieces;

    // 2. the loops: exactly the sides of each piece's cells in the plan, each walked once with the cell on the right
    struct Side
    {
        std::uint32_t floor;
        std::uint32_t from = 0xffffffffu; // the points the loop has there
        std::uint32_t to = 0xffffffffu;
        bool walked = false;
    };
    std::map<std::array<std::uint32_t, 3>, Side> sides; // by piece and the two corners
    auto cornerOf = [across](int px, int pz)
    {
        return static_cast<std::uint32_t>(px) + static_cast<std::uint32_t>(pz) * across;
    };
    auto sideKey = [&](std::uint32_t i, int dir) -> std::array<std::uint32_t, 3>
    {
        int const x = fx[i];
        int const z = fz[i];
        int const ends[4][4] = { { x, z, x, z + 1 }, { x, z + 1, x + 1, z + 1 }, { x + 1, z + 1, x + 1, z },
                                 { x + 1, z, x, z } };
        return { b.pieceOf[i], cornerOf(ends[dir][0], ends[dir][1]), cornerOf(ends[dir][2], ends[dir][3]) };
    };
    for (std::uint32_t i = 0; i < n; ++i)
    {
        if (!own(fx[i], fz[i]) || !kept(i))
            continue;
        for (int dir = 0; dir < 4; ++dir)
            if (pieceAt(fx[i] + DX[dir], fz[i] + DZ[dir], b.pieceOf[i]) == NO_FLOOR)
                sides[sideKey(i, dir)].floor = i;
    }
    std::map<std::pair<std::uint32_t, std::uint32_t>, std::uint32_t> named;     // corner and lowest floor: point
    std::vector<std::pair<std::uint32_t, std::uint32_t>> nameOf(st.flags.size(), { 0xffffffffu, 0xffffffffu });
    std::map<std::pair<std::uint32_t, std::uint32_t>, std::uint32_t> pieceHas;  // piece and corner: point
    std::map<std::pair<std::uint32_t, std::uint32_t>, int> visits;              // piece and corner
    std::map<std::pair<std::uint32_t, std::uint32_t>, std::size_t> loopAt;      // piece and corner: its loop
    std::map<std::pair<std::uint32_t, std::uint32_t>, bool> straight;
    std::map<std::uint32_t, std::set<std::uint32_t>> atCorner;
    auto pointFault = [&](std::uint32_t i, std::uint32_t corner, std::uint32_t point) -> std::string
    {
        int const px = static_cast<int>(corner % across);
        int const pz = static_cast<int>(corner / across);
        std::vector<Meet> const m = meets(px, pz);
        int set = -1;
        for (Meet const& mt : m)
            set = mt.floor == i ? mt.set : set;
        std::uint32_t lowest = 0xffffffffu;
        int low = 0x7fffffff;
        std::uint32_t at[4] = { NO_FLOOR, NO_FLOOR, NO_FLOOR, NO_FLOOR };
        bool twice = false;
        for (Meet const& mt : m)
        {
            if (mt.set != set)
                continue;
            lowest = std::min(lowest, mt.floor);
            low = std::min(low, static_cast<int>(f.height[mt.floor]));
            twice = twice || at[mt.quad] != NO_FLOOR;
            at[mt.quad] = mt.floor;
        }
        std::string const where = " at corner " + std::to_string(px - apron) + ", " + std::to_string(pz - apron);
        std::pair<std::uint32_t, std::uint32_t> const name(corner, lowest);
        auto const known = named.find(name);
        if (known != named.end())
            return known->second == point ? "" : "the floors that meet" + where + " have two points";
        if (nameOf[point].first != 0xffffffffu)
            return "one point serves two sets of floors" + where;
        named[name] = point;
        nameOf[point] = name;
        atCorner[corner].insert(point);
        float const wx = static_cast<float>(static_cast<double>(f.cellZ0 + pz) * f.cellSize);
        float const wy = static_cast<float>(static_cast<double>(f.cellX0 + px) * f.cellSize);
        float const wz = static_cast<float>(static_cast<double>(f.cellY0 + low) * f.cellHeight);
        if (st.points[point * 3ull] != wx || st.points[point * 3ull + 1] != wy || st.points[point * 3ull + 2] != wz)
            return "a point is not at its corner and the lowest floor's height" + where;
        if (twice)
            return "";
        std::uint32_t label[4];
        for (int q = 0; q < 4; ++q)
            label[q] = at[q] == NO_FLOOR || b.pieceOf[at[q]] == DROPPED_PIECE ? 0xffffffffu
                       : b.pieceOf[at[q]] == NO_PIECE ? 0x80000000u | f.area[at[q]]
                                                      : b.pieceOf[at[q]];
        int changes = 0;
        for (int q = 0; q < 4; ++q)
        {
            int const next = (q + 1) & 3;
            bool same = label[q] == label[next];
            if (same && label[q] != 0xffffffffu)
            {
                int dir = 0;
                while (DX[dir] != QX[next] - QX[q] || DZ[dir] != QZ[next] - QZ[q])
                    ++dir;
                same = mutual(at[q], dir) == at[next];
            }
            changes += same ? 0 : 1;
        }
        int const expect = (changes >= 3 ? 1 : 0) |
                           (px == apron || pz == apron || px == size - apron || pz == size - apron ? 2 : 0);
        facts.junctions += changes >= 3 ? 1 : 0;
        if ((st.flags[point] & 3) != expect)
            return "a point's flags are " + std::to_string(st.flags[point]) + ", by rule " + std::to_string(expect) +
                   where;
        return "";
    };
    for (std::uint32_t p = 0; p < pieces; ++p)
    {
        std::string const name = "piece " + std::to_string(p);
        auto const& loops = st.pieces[p].loops;
        if (loops.empty())
            return name + " has no loop";
        facts.holes += static_cast<long long>(loops.size()) - 1;
        for (std::size_t l = 0; l < loops.size(); ++l)
        {
            std::vector<std::uint32_t> const& loop = loops[l];
            double area2 = 0.0;
            for (std::size_t k = 0; k < loop.size(); ++k)
            {
                std::uint32_t const a = loop[k];
                std::uint32_t const c = loop[(k + 1) % loop.size()];
                std::uint32_t const before = loop[(k + loop.size() - 1) % loop.size()];
                if (a >= st.flags.size() || c >= st.flags.size())
                    return name + " names a point the table does not hold";
                area2 += static_cast<double>(st.points[a * 3ull]) * st.points[c * 3ull + 1] -
                         static_cast<double>(st.points[c * 3ull]) * st.points[a * 3ull + 1];
                auto const side = sides.find({ p, b.pointCorner[a], b.pointCorner[c] });
                if (side == sides.end() || side->second.walked)
                    return name + " has a loop step that is no side of its cells, or walks one twice";
                side->second.walked = true;
                side->second.from = a;
                side->second.to = c;
                for (std::uint32_t point : { a, c })
                {
                    std::pair<std::uint32_t, std::uint32_t> const place(p, b.pointCorner[point]);
                    auto const has = pieceHas.find(place);
                    if (has != pieceHas.end() && has->second != point)
                        return name + " has two points at one place";
                    pieceHas[place] = point;
                    std::string const fault = pointFault(side->second.floor, b.pointCorner[point], point);
                    if (!fault.empty())
                        return fault;
                }
                std::pair<std::uint32_t, std::uint32_t> const place(p, b.pointCorner[a]);
                ++visits[place];
                if (!loopAt.try_emplace(place, l).second && loopAt[place] != l)
                    return name + " has two loops that share a point";
                if (b.pointCorner[before] + b.pointCorner[c] == 2 * b.pointCorner[a])
                    straight[place] = true;
            }
            if ((area2 > 0.0) != (l == 0) || area2 == 0.0)
                return name + ": loop " + std::to_string(l) + " is wound the wrong way for its place";
            if (!l)
                continue;
            // a hole lies inside the outer loop: a cell of the piece beside it does
            auto const first = sides.find({ p, b.pointCorner[loop[0]], b.pointCorner[loop[1]] });
            int const cx = fx[first->second.floor];
            int const cz = fz[first->second.floor];
            int crossings = 0;
            for (std::size_t k = 0; k < loops[0].size(); ++k)
            {
                std::uint32_t const a = b.pointCorner[loops[0][k]];
                std::uint32_t const c = b.pointCorner[loops[0][(k + 1) % loops[0].size()]];
                if (a % across == c % across && static_cast<int>(a % across) > cx &&
                    static_cast<int>(std::min(a, c) / across) == cz)
                    ++crossings;
            }
            if (crossings % 2 == 0)
                return name + ": hole " + std::to_string(l) + " lies outside the outer loop";
        }
    }
    for (auto const& [key, side] : sides)
        if (!side.walked)
            return "piece " + std::to_string(key[0]) + " has a side of its cells that no loop walks";
    for (auto const& [place, count] : visits)
    {
        if (count < 2)
            continue;
        ++facts.touches;
        if (straight.count(place))
            return "piece " + std::to_string(place.first) + " has a loop that passes through itself";
    }
    for (std::size_t k = 0; k < nameOf.size(); ++k)
        if (nameOf[k].first == 0xffffffffu)
            return "point " + std::to_string(k) + " is on no loop";
    for (auto const& [corner, points] : atCorner)
        facts.levels += points.size() > 1 ? 1 : 0;

    // 3. a step between two pieces is the same two points on both sides
    long long shared = 0;
    for (std::uint32_t i = 0; i < n; ++i)
    {
        if (!own(fx[i], fz[i]) || !kept(i))
            continue;
        for (int dir = 0; dir < 4; ++dir)
        {
            std::uint32_t const to = mutual(i, dir);
            if (to == NO_FLOOR || !own(fx[to], fz[to]) || !kept(to) || b.pieceOf[to] == b.pieceOf[i])
                continue;
            ++shared;
            auto const mine = sides.find(sideKey(i, dir));
            auto const theirs = sides.find(sideKey(to, dir ^ 2));
            if (mine == sides.end() || theirs == sides.end() || mine->second.from != theirs->second.to ||
                mine->second.to != theirs->second.from)
                return "pieces " + std::to_string(b.pieceOf[i]) + " and " + std::to_string(b.pieceOf[to]) +
                       " do not share their border's points";
        }
    }
    shared /= 2;
    facts.shared += shared;

    // 4. the heights file: each piece's cells and their heights
    MeshStage::FloorHeights const& h = tile.heights;
    if (h.pieceRuns.size() != pieces + 1ull || h.cells != size - 2 * apron || h.x0 != f.cellZ0 + apron ||
        h.y0 != f.cellX0 + apron || h.z0 != f.cellY0)
        return "the heights are not of this tile";
    std::size_t cell = 0;
    for (std::uint32_t p = 0; p < pieces; ++p)
    {
        for (std::uint32_t run = h.pieceRuns[p]; run < h.pieceRuns[p + 1]; ++run)
        {
            for (int k = 0; k < h.runLen[run]; ++k)
            {
                std::uint32_t const i = pieceAt(h.runCol[run] + k + apron, h.runRow[run] + apron, p);
                if (i == NO_FLOOR || cell >= h.heights.size() || h.heights[cell] != f.height[i])
                    return "the heights do not hold piece " + std::to_string(p) + "'s cells";
                ++cell;
            }
        }
    }
    if (static_cast<long long>(cell) != keptFloors || cell != h.heights.size())
        return "the heights hold " + std::to_string(cell) + " cells, the pieces " + std::to_string(keptFloors);

    // 5. the stage's own check of whole tiles agrees
    if (!tile.check.Ok())
        return "the stage's own check: " + tile.check.first;
    if (static_cast<long long>(tile.check.sharedSteps) != shared)
        return "the stage's own check counts " + std::to_string(tile.check.sharedSteps) +
               " shared sides, there are " + std::to_string(shared);
    return "";
}

bool sameBorders(Tile const& a, Tile const& b)
{
    MeshStage::Stage const& sa = a.borders.stage;
    MeshStage::Stage const& sb = b.borders.stage;
    if (sa.points != sb.points || sa.flags != sb.flags || sa.pieces.size() != sb.pieces.size() ||
        a.borders.pieceOf != b.borders.pieceOf || a.heights.heights != b.heights.heights ||
        a.heights.runCol != b.heights.runCol || sa.fields != sb.fields)
        return false;
    for (std::size_t p = 0; p < sa.pieces.size(); ++p)
        if (sa.pieces[p].area != sb.pieces[p].area || sa.pieces[p].loops != sb.pieces[p].loops)
            return false;
    return true;
}

// a loop's corners in the tile's cells: lowest and highest x and z
std::array<int, 4> loopBox(Tile const& t, std::vector<std::uint32_t> const& loop)
{
    int const across = t.built.floor.size + 1;
    std::array<int, 4> box = { 1 << 30, 1 << 30, -1, -1 };
    for (std::uint32_t point : loop)
    {
        int const px = static_cast<int>(t.borders.pointCorner[point]) % across - t.params.apron;
        int const pz = static_cast<int>(t.borders.pointCorner[point]) / across - t.params.apron;
        box = { std::min(box[0], px), std::min(box[1], pz), std::max(box[2], px), std::max(box[3], pz) };
    }
    return box;
}

void pieceScenes(std::string const& writeDir)
{
    Rules const r = rulesFor(4000);
    int const cells = 180;
    auto cellOf = [&r](double yards) { return static_cast<int>(std::floor(yards / r.cs)); };
    PieceFacts facts;
    auto scene = [&](std::string const& name, Geo const& geo, BorderParams const& params) -> Tile
    {
        facts = PieceFacts();
        Tile t = tileOf(geo, r, cells, 0, 0, cells + 2 * params.apron, params);
        check(t.ok, name + ": the borders are built (" + t.error + ")");
        if (!t.ok)
            return t;
        std::string const fault = borderFault(t, facts);
        check(fault.empty(), name + ": the pieces, loops and points by rule (" + fault + ")");
        std::vector<std::uint8_t> bytes;
        std::vector<std::uint8_t> floorBytes;
        std::string error;
        bool const written = MeshStage::serialize(t.borders.stage, bytes, error) &&
                             MeshStage::serializeFloor(t.heights, floorBytes, error);
        check(written, name + ": the stage file and its heights file take them (" + error + ")");
        t.ok = fault.empty() && written;
        return t;
    };
    BorderParams const bp = borderParams(r, 1);

    {
        // open ground beyond the tile: one piece whose loop is the tile's edge, every corner a point on the edge
        Geo geo;
        geo.flat(-5.0, -5.0, 30.0, 30.0, 3.37);
        std::vector<MeshBorders::LinkInput> links(1);
        float const cs = static_cast<float>(r.cs);
        float const from[3] = { 0.0f, 5.0f * cs + 0.01f, 3.4f };
        float const to[3] = { 12.0f, 12.0f, 3.4f };
        std::copy(from, from + 3, links[0].from);
        std::copy(to, to + 3, links[0].to);
        BorderParams withLink = bp;
        withLink.links = &links;
        Tile const t = scene("open ground", geo, withLink);
        if (t.ok)
        {
            MeshBorders::BorderStats const* const stats = &t.borders.stats;
            auto const& loops = t.borders.stage.pieces[0].loops;
            bool edge = stats->pieces == 1 && loops.size() == 1 && loops[0].size() == 4u * cells &&
                        stats->junctions == 0 && stats->edgePoints == 4u * cells;
            for (int s = 0; s < 4; ++s)
                edge = edge && stats->edges[s].points == static_cast<std::uint32_t>(cells) + 1;
            check(edge, "open ground: one piece, its loop the tile's edge cell by cell, shared with all four "
                        "neighbours");
            int flagged = 0;
            for (std::size_t k = 0; k < t.borders.stage.flags.size(); ++k)
                flagged += t.borders.stage.flags[k] == 6 && t.borders.pointCorner[k] == 6u + 183u ? 1 : 0;
            check(stats->linkEnds == 1 && flagged == 1 && t.borders.stage.fields.size() == 3 &&
                      t.borders.stage.fields[0].first == "links",
                  "open ground: a link's end on the loop is flagged, the one inside the piece is not, the header "
                  "holds the link");
        }
    }
    {
        // The exit's room with a pillar: one piece, one outer loop, one hole, as wide as the pillar and the bot's
        // radius on every side. The hollow block also keeps the floor it encloses and its top, the smallest pieces
        // a tile holds: counted, and dropped only where the run says so.
        Geo geo;
        geo.flat(2.03, 2.03, 22.03, 22.03, 1.11);
        geo.box(11.27, 11.27, 12.27, 12.27, 0.61, 9.0);
        Tile const t = scene("room with a pillar", geo, bp);
        if (t.ok)
        {
            auto const& loops = t.borders.stage.pieces[0].loops;
            int const p0 = cellOf(11.27) - r.radius;
            int const p1 = cellOf(12.27) + r.radius + 1;
            int const lo = cellOf(2.03) + 1 + r.radius;
            int const hi = cellOf(22.03) - r.radius;
            check(t.borders.stats.pieces == 1 && loops.size() == 2, "room with a pillar: one piece, one outer loop "
                                                                    "and one hole");
            check(loops.size() == 2 && loopBox(t, loops[1]) == std::array<int, 4>{ p0, p0, p1, p1 } &&
                      loopBox(t, loops[0]) == std::array<int, 4>{ lo, lo, hi, hi } &&
                      loops[0].size() == 4u * static_cast<unsigned>(hi - lo) && t.borders.stats.junctions == 0 &&
                      t.borders.stats.edgePoints == 0,
                  "room with a pillar: the outer loop is the room and the hole the pillar, each the bot's radius "
                  "off the wall");
        }
        Geo block;
        block.flat(2.03, 2.03, 22.03, 22.03, 1.11);
        block.box(11.27, 11.27, 12.93, 12.93, 0.61, 9.0);
        BorderParams counting = bp;
        counting.smallIslandCells = 10;
        Tile const kept = scene("room with a hollow block", block, counting);
        if (kept.ok)
            check(kept.borders.stats.pieces == 3 && kept.borders.stats.loops == 4 &&
                      kept.borders.stats.islands == 3 && kept.borders.stats.smallIslands == 2 &&
                      kept.borders.stats.smallIslandCells == 18 && kept.borders.stats.droppedCells == 0,
                  "room with a hollow block: the two patches of nine cells are pieces, and counted as small");
        BorderParams dropping = bp;
        dropping.minIslandCells = 10;
        Tile const dropped = scene("room with a hollow block, small islands dropped", block, dropping);
        if (dropped.ok)
            check(dropped.borders.stats.pieces == 1 && dropped.borders.stats.loops == 2 &&
                      dropped.borders.stats.droppedIslands == 2 && dropped.borders.stats.droppedCells == 18 &&
                      facts.dropped == 18,
                  "room with a hollow block: a run that drops islands under ten cells drops the two and counts "
                  "them");
    }
    {
        // the exit's bridge over a road: two pieces, and where the deck's loop lies over the road's the two have
        // points of their own
        Geo geo;
        geo.flat(-5.0, -5.0, 30.0, 30.0, 0.4);
        geo.box(-5.0, 10.03, 30.0, 13.03, 4.1, 4.6);
        Tile const t = scene("bridge over a road", geo, bp);
        if (t.ok)
        {
            auto const& pieces = t.borders.stage.pieces;
            check(pieces.size() == 2 && pieces[0].loops.size() == 1 && pieces[1].loops.size() == 1 &&
                      pieces[0].loops[0].size() == 4u * cells && pieces[1].loops[0].size() == 2u * (cells + 13),
                  "bridge over a road: two pieces, the road under the deck unbroken");
            check(facts.levels == 28 && facts.shared == 0 && t.check.sharedSteps == 0 &&
                      t.borders.stats.cuts == 0 && t.borders.stats.junctions == 4,
                  "bridge over a road: deck and road share no point; where both reach the tile's edge each has "
                  "its own (" + std::to_string(facts.levels) + " places), and the deck's four corners there are "
                  "junctions (the deck, the floor beyond the edge, nothing)");
        }
    }
    {
        // The exit's ramp that winds over itself: three floors over the first landing, so three pieces; each cut
        // runs across the ramp where it comes over the floor below (no strip of the upper turn is left on the
        // lower one), and both sides of a cut share its points.
        Geo geo;
        double const in = 3.0;
        double const out = 6.2;
        double const c = 12.0;
        double const rise = 1.5;
        for (int k = 0; k < 8; ++k)
        {
            double const h = 1.0 + rise * k;
            switch (k % 4)
            {
                case 0:
                    geo.flat(c - out, c - out, c - in, c - in, h);
                    geo.sheet(c - in, c - out, c + in, c - in, h, h, h + rise, h + rise);
                    break;
                case 1:
                    geo.flat(c + in, c - out, c + out, c - in, h);
                    geo.sheet(c + in, c - in, c + out, c + in, h, h + rise, h + rise, h);
                    break;
                case 2:
                    geo.flat(c + in, c + in, c + out, c + out, h);
                    geo.sheet(c - in, c + in, c + in, c + out, h + rise, h + rise, h, h);
                    break;
                default:
                    geo.flat(c - out, c + in, c - in, c + out, h);
                    geo.sheet(c - out, c - in, c - in, c + in, h + rise, h, h, h + rise);
                    break;
            }
        }
        geo.flat(c - out, c - out, c - in, c - in, 1.0 + rise * 8);
        Tile const t = scene("winding ramp", geo, bp);
        if (t.ok)
        {
            int const width = cellOf(c - in) - cellOf(c - out) + 1;
            check(t.borders.stats.pieces == 3 && t.borders.stats.cuts == 2 && facts.cut == 1 &&
                      t.borders.stats.loops == 3,
                  "winding ramp: cut into three pieces, none with a hole (" +
                      std::to_string(t.borders.stats.pieces) + " pieces, " + std::to_string(t.borders.stats.cuts) +
                      " cuts)");
            check(facts.shared > 0 && facts.shared <= 2 * width,
                  "winding ramp: the two cuts run across the ramp (" + std::to_string(facts.shared) +
                      " cell sides, the ramp is " + std::to_string(width) + " cells wide)");
            // the floors of the upper turn that the lower turn's piece holds over the first landing
            auto overLanding = [&](Tile const& tile)
            {
                TileFloor const& f = tile.built.floor;
                int const corner = cellOf(c - out) + 8 + tile.params.apron;
                std::uint32_t const lower = tile.borders.pieceOf[firstAt(f, corner, corner)];
                long long count = 0;
                for (int z = tile.params.apron; z < cellOf(c - in) + tile.params.apron; ++z)
                    for (int x = tile.params.apron; x <= cellOf(c - in) + tile.params.apron; ++x)
                        for (int k = 0; k < floorsAt(f, x, z); ++k)
                        {
                            std::uint32_t const i = firstAt(f, x, z) + static_cast<std::uint32_t>(k);
                            count += tile.borders.pieceOf[i] == lower && yardsOf(f, i) > 4.0 ? 1 : 0;
                        }
                return count;
            };
            BorderParams plain = bp;
            plain.selfReach = 1;
            Tile const strip = scene("winding ramp, cut only in the column", geo, plain);
            if (strip.ok)
                check(overLanding(t) == 0 && overLanding(strip) > 0,
                      "winding ramp: the cut runs where the upper turn comes over the landing; without the reach "
                      "a strip of the upper turn stays with the lower one over the landing's edge (" +
                          std::to_string(overLanding(strip)) + " cells; with it " + std::to_string(overLanding(t)) +
                          ")");
        }
    }
    {
        // the exit's pond: the shore is the same points for water and ground, in the water's loop and in the hole
        // of the bank; the bed under the water is a piece of its own with its own points
        Geo geo;
        double const rim = 5.03;
        double const bedY = 2.03;
        double const level = 4.07;
        geo.flat(-5.0, -5.0, 30.0, 4.0, rim);
        geo.flat(-5.0, 20.0, 30.0, 30.0, rim);
        geo.flat(-5.0, 4.0, 4.0, 20.0, rim);
        geo.flat(20.0, 4.0, 30.0, 20.0, rim);
        double const outer[4][3] = { { 4.0, rim, 4.0 }, { 4.0, rim, 20.0 }, { 20.0, rim, 20.0 },
                                     { 20.0, rim, 4.0 } };
        double const inner[4][3] = { { 9.0, bedY, 9.0 }, { 9.0, bedY, 15.0 }, { 15.0, bedY, 15.0 },
                                     { 15.0, bedY, 9.0 } };
        for (int k = 0; k < 4; ++k)
        {
            int const next = (k + 1) % 4;
            geo.face(outer[k], outer[next], inner[next]);
            geo.face(outer[k], inner[next], inner[k]);
        }
        geo.flat(9.0, 9.0, 15.0, 15.0, bedY);
        geo.liquid(4.0, 4.0, 20.0, 20.0, level, MeshRules::AREA_WATER);
        Tile const t = scene("pond", geo, bp);
        if (t.ok)
        {
            auto const& pieces = t.borders.stage.pieces;
            MeshStage::Piece const* bank = nullptr;
            MeshStage::Piece const* water = nullptr;
            MeshStage::Piece const* bed = nullptr;
            for (MeshStage::Piece const& piece : pieces)
            {
                if (piece.area == MeshRules::AREA_WATER)
                    water = &piece;
                else if (piece.loops.size() == 2)
                    bank = &piece;
                else
                    bed = &piece;
            }
            check(pieces.size() == 3 && bank && water && bed && water->loops.size() == 1 && bed->loops.size() == 1,
                  "pond: the bank with one hole, the water and the bed are three pieces");
            if (pieces.size() == 3 && bank && water && bed)
            {
                std::vector<std::uint32_t> shore = water->loops[0];
                std::vector<std::uint32_t> hole = bank->loops[1];
                std::sort(shore.begin(), shore.end());
                std::sort(hole.begin(), hole.end());
                std::vector<std::uint32_t> under;
                std::vector<std::uint32_t> bedLoop = bed->loops[0];
                std::sort(bedLoop.begin(), bedLoop.end());
                std::set_intersection(shore.begin(), shore.end(), bedLoop.begin(), bedLoop.end(),
                                      std::back_inserter(under));
                check(shore == hole && static_cast<std::size_t>(facts.shared) == shore.size() &&
                          t.check.sharedSteps == shore.size() && shore.size() > 300,
                      "pond: the shore is the same points for water and ground (" + std::to_string(shore.size()) +
                          " points, each cell side shared)");
                check(under.empty() && t.borders.stats.cuts == 0, "pond: the bed under the water has points of "
                                                                  "its own");
            }

            // what the stage's own check catches on a whole tile: one fault each
            auto broken = [&t](auto const& breakIt)
            {
                Tile bad = t;
                breakIt(bad);
                return MeshBorders::checkBorders(bad.built.floor, bad.params, bad.borders, bad.heights);
            };
            std::size_t bankAt = 0;
            std::size_t waterAt = 0;
            for (std::size_t k = 0; k < pieces.size(); ++k)
            {
                bankAt = pieces[k].loops.size() == 2 ? k : bankAt;
                waterAt = pieces[k].area == MeshRules::AREA_WATER ? k : waterAt;
            }
            BorderCheck const turnedHole = broken([bankAt](Tile& bad)
            {
                auto& hole = bad.borders.stage.pieces[bankAt].loops[1];
                std::reverse(hole.begin(), hole.end());
            });
            BorderCheck const noHole = broken([bankAt](Tile& bad)
            {
                bad.borders.stage.pieces[bankAt].loops.pop_back();
            });
            BorderCheck const swapped = broken([waterAt](Tile& bad)
            {
                auto& loop = bad.borders.stage.pieces[waterAt].loops[0];
                std::swap(loop[1], loop[2]);
            });
            auto ownShore = [waterAt](Tile& bad)
            {
                // the water gets a point of its own on the shore
                MeshStage::Stage& st = bad.borders.stage;
                std::uint32_t const old = st.pieces[waterAt].loops[0][0];
                st.pieces[waterAt].loops[0][0] = static_cast<std::uint32_t>(st.flags.size());
                for (int k = 0; k < 3; ++k)
                    st.points.push_back(st.points[old * 3ull + static_cast<std::size_t>(k)]);
                st.flags.push_back(st.flags[old]);
                bad.borders.pointCorner.push_back(bad.borders.pointCorner[old]);
            };
            BorderCheck const twoShores = broken(ownShore);
            BorderCheck const lostFloor = broken([](Tile& bad)
            {
                for (std::uint32_t& piece : bad.borders.pieceOf)
                {
                    if (piece == NO_PIECE)
                        continue;
                    piece = NO_PIECE;
                    break;
                }
            });
            BorderCheck const holeFirst = broken([bankAt](Tile& bad)
            {
                auto& loops = bad.borders.stage.pieces[bankAt].loops;
                std::swap(loops[0], loops[1]);
            });
            BorderCheck const raised = broken([waterAt](Tile& bad)
            {
                bad.borders.stage.points[bad.borders.stage.pieces[waterAt].loops[0][0] * 3ull + 2] += 1.0f;
            });
            Tile bad = t;
            ownShore(bad);
            PieceFacts ignored;
            check(turnedHole.crossings > 0 && noHole.floorMismatch > 0 && swapped.openLoops > 0 &&
                      twoShores.unsharedBorders > 0 && lostFloor.unpieced > 0 && !borderFault(bad, ignored).empty(),
                  "pond: the stage's check of whole tiles catches a hole turned round, a hole left out, a loop out "
                  "of step, a shore of two sets of points and a floor in no piece");
            check(holeFirst.crossings > 0 && raised.misplacedPoints > 0 && twoShores.misplacedPoints == 0,
                  "pond: the stage's check of whole tiles catches a hole listed before its outer loop and a point "
                  "off its floor's height");

            if (!writeDir.empty())
            {
                std::string error;
                bool const ok =
                    MeshStage::writeFile(writeDir + "/" + MeshStage::fileName(0, 31, 31), t.borders.stage, error) &&
                    MeshStage::writeFloorFile(writeDir + "/" + MeshStage::floorFileName(0, 31, 31), t.heights, error);
                std::cout << (ok ? "wrote the pond's stage and heights files to " + writeDir : "FAIL writing: " + error)
                          << "\n";
            }
        }
    }
    {
        // floors stacked four high: four pieces, each the tile's edge at its own height
        Geo geo;
        geo.flat(-5.0, -5.0, 30.0, 30.0, 0.3);
        for (double h : { 2.6, 6.1, 9.6 })
            geo.box(-5.0, -5.0, 30.0, 30.0, h - 0.4, h);
        Tile const t = scene("stacked floors", geo, bp);
        if (t.ok)
        {
            check(t.borders.stats.pieces == 4 && t.borders.stats.points == 16u * cells &&
                      facts.levels == 4ll * cells,
                  "stacked floors: four pieces, each with its own points over the same places");
            // two storeys of the same plan walked on each other's points: every other fact of the loops still holds
            Tile bad = t;
            if (bad.borders.stage.pieces.size() >= 2)
                std::swap(bad.borders.stage.pieces[0].loops, bad.borders.stage.pieces[1].loops);
            BorderCheck const otherStorey =
                MeshBorders::checkBorders(bad.built.floor, bad.params, bad.borders, bad.heights);
            check(otherStorey.misplacedPoints > 0 && !otherStorey.openLoops && !otherStorey.crossings &&
                      !otherStorey.floorMismatch,
                  "stacked floors: the stage's check of whole tiles catches a piece walked on another storey's "
                  "points");
        }
    }
}

// A floor's table made by hand, a letter a cell ('.' none): the letter is the floor's height in steps of three
// cells, the climb is four, so neighbours a letter apart are joined
Tile handTile(std::vector<std::string> const& rows)
{
    Tile t;
    TileFloor& f = t.built.floor;
    f.size = static_cast<int>(rows.size());
    f.cellSize = 0.5;
    f.cellHeight = 0.25;
    f.first.push_back(0);
    for (std::string const& row : rows)
    {
        for (char cell : row)
        {
            if (cell != '.')
            {
                f.height.push_back(static_cast<std::uint16_t>((cell - 'a') * 3));
                f.area.push_back(MeshRules::AREA_GROUND);
            }
            f.first.push_back(f.Floors());
        }
    }
    f.link.assign(f.height.size() * 4, MeshBorders::LINK_NONE);
    int const dx[4] = { -1, 0, 1, 0 };
    int const dz[4] = { 0, 1, 0, -1 };
    for (int z = 0; z < f.size; ++z)
    {
        for (int x = 0; x < f.size; ++x)
        {
            for (int dir = 0; dir < 4; ++dir)
            {
                int const nx = x + dx[dir];
                int const nz = z + dz[dir];
                if (nx < 0 || nz < 0 || nx >= f.size || nz >= f.size || !floorsAt(f, x, z) || !floorsAt(f, nx, nz))
                    continue;
                std::uint32_t const i = firstAt(f, x, z);
                if (std::abs(static_cast<int>(f.height[i]) - static_cast<int>(f.height[firstAt(f, nx, nz)])) <= 4)
                    f.link[i * 4ull + static_cast<std::size_t>(dir)] = 0;
            }
        }
    }
    t.params.walkableClimb = 4;
    t.params.tileX = 31;
    t.params.tileY = 31;
    return t;
}

void handTables()
{
    PieceFacts facts;
    auto made = [&facts](std::string const& name, Tile& t)
    {
        facts = PieceFacts();
        bordersOf(t);
        std::string const fault = t.ok ? borderFault(t, facts) : t.error;
        check(fault.empty(), name + ": the pieces, loops and points by rule (" + fault + ")");
        return fault.empty();
    };
    {
        Tile t = handTile({ "a.", ".a" });
        if (made("two cells corner to corner", t))
            check(t.borders.stats.pieces == 2 && t.borders.stats.points == 7 && t.borders.stats.junctions == 1 &&
                      facts.levels == 0,
                  "two cells corner to corner: two pieces that share the corner's point, a junction");
    }
    {
        Tile t = handTile({ ".aaa", ".a.a", "..aa", "...." });
        if (made("a piece that touches itself round a hole", t))
            check(t.borders.stats.pieces == 1 && t.borders.stats.loops == 1 && facts.touches == 1 &&
                      t.borders.stage.pieces[0].loops[0].size() == 16 && t.borders.stats.points == 15 &&
                      t.borders.stats.junctions == 1,
                  "a piece that touches itself round a hole: one piece and one loop, which walks the hole too and "
                  "passes the corner twice, never through itself");
        if (t.ok && t.borders.stage.pieces.size() == 1 && t.borders.stage.pieces[0].loops.size() == 1)
        {
            // the same sides as an outer loop and a hole that share the corner's point: not what the stage writes
            Tile bad = t;
            auto& loops = bad.borders.stage.pieces[0].loops;
            std::size_t from = 0;
            std::size_t to = 0;
            for (std::size_t i = 0; i < loops[0].size() && !to; ++i)
                for (std::size_t k = i + 1; k < loops[0].size() && !to; ++k)
                    if (loops[0][i] == loops[0][k])
                    {
                        from = i;
                        to = k;
                    }
            std::vector<std::uint32_t> part(loops[0].begin() + static_cast<std::ptrdiff_t>(from),
                                            loops[0].begin() + static_cast<std::ptrdiff_t>(to));
            loops[0].erase(loops[0].begin() + static_cast<std::ptrdiff_t>(from),
                           loops[0].begin() + static_cast<std::ptrdiff_t>(to));
            loops.push_back(part);
            if (loops[0].size() < loops[1].size())
                std::swap(loops[0], loops[1]); // the hole is one cell, the shorter walk
            BorderCheck const twoLoops =
                MeshBorders::checkBorders(bad.built.floor, bad.params, bad.borders, bad.heights);
            check(to > 0 && twoLoops.crossings == 1 && !twoLoops.openLoops && !twoLoops.floorMismatch &&
                      !twoLoops.misplacedPoints,
                  "a piece that touches itself round a hole: the stage's check catches the walk split into two "
                  "loops that share the corner's point");
        }
    }
    {
        Tile t = handTile({ ".bcd", ".a.e", "..gf", "...." });
        if (made("a floor that comes back to its own corner higher up", t))
            check(t.borders.stats.pieces == 2 && t.borders.stats.cuts == 1 && facts.levels == 1 &&
                      facts.touches == 0,
                  "a floor that comes back to its own corner higher up: cut there, the corner has two points");
    }
    {
        Tile t = handTile({ "aa", ".." });
        t.built.floor.link[1 * 4 + 0] = MeshBorders::LINK_NONE;
        if (made("a link one way only", t))
            check(t.borders.stats.pieces == 2 && t.borders.stats.oneWayLinks == 1 && facts.shared == 0,
                  "a link one way only: a border, and counted");
    }
}

void randomPieces(std::uint64_t seed, int scenes)
{
    int const perEdges[3] = { 4000, 2000, 8000 };
    PieceFacts facts;
    long long faults = 0;
    long long windowRed = 0;
    long long again = 0;
    long long edgeRed = 0;
    long long edgePoints = 0;
    long long islands = 0;
    for (int s = 0; s < scenes; ++s)
    {
        Rules const r = rulesFor(perEdges[s % 3]);
        Rng rng(seed * 1000003ull + static_cast<std::uint64_t>(s));
        int const cells = 96 + rng.below(64);
        std::int64_t const x0 = rng.below(140000) - 70000;
        std::int64_t const z0 = rng.below(140000) - 70000;
        double const base = rng.range(-60.0, 300.0);
        Geo const geo = randomScene(rng.next(), r, cells, x0, z0, base);
        std::string const name = "pieces of scene " + std::to_string(s) + " (" + std::to_string(r.perEdge) + ")";
        BorderParams bp = borderParams(r, 1);
        bp.minIslandCells = s % 2 ? 0 : 20;
        bp.smallIslandCells = 3600;

        Tile const whole = tileOf(geo, r, cells, x0, z0, cells + 2, bp);
        std::string fault = whole.ok ? borderFault(whole, facts) : whole.error;
        if (!fault.empty())
        {
            ++faults;
            std::cout << "FAIL " << name << ": " << fault << "\n";
            continue;
        }
        islands += whole.borders.stats.smallIslands;

        // the same borders from another window size, and from a second run
        Tile const windowed = tileOf(geo, r, cells, x0, z0, 37, bp);
        windowRed += windowed.ok && sameBorders(whole, windowed) ? 0 : 1;
        Tile const second = tileOf(geo, r, cells, x0, z0, cells + 2, bp);
        again += second.ok && sameBorders(whole, second) ? 0 : 1;

        // two tiles side by side write the same points along their edge: counted and hashed in each header, and
        // the points themselves
        int const half = cells / 2;
        Tile const left = tileOf(geo, r, half, x0, z0, 41, bp);
        Tile const right = tileOf(geo, r, half, x0 + half, z0, half + 2, bp);
        bool same = left.ok && right.ok && left.check.Ok() && right.check.Ok() &&
                    left.borders.stats.edges[2].points == right.borders.stats.edges[0].points &&
                    left.borders.stats.edges[2].hash == right.borders.stats.edges[0].hash;
        if (same)
        {
            auto onEdge = [half](Tile const& t, int px)
            {
                std::set<std::array<float, 3>> points;
                for (std::size_t k = 0; k < t.borders.pointCorner.size(); ++k)
                    if (static_cast<int>(t.borders.pointCorner[k]) % (half + 3) == px)
                        points.insert({ t.borders.stage.points[k * 3], t.borders.stage.points[k * 3 + 1],
                                        t.borders.stage.points[k * 3 + 2] });
                return points;
            };
            std::set<std::array<float, 3>> const a = onEdge(left, half + 1);
            std::set<std::array<float, 3>> const b = onEdge(right, 1);
            std::vector<std::array<float, 3>> both;
            std::set_intersection(a.begin(), a.end(), b.begin(), b.end(), std::back_inserter(both));
            same = both.size() == left.borders.stats.edges[2].points;
            edgePoints += static_cast<long long>(both.size());
        }
        if (!same)
        {
            ++edgeRed;
            std::cout << "FAIL " << name << ": two tiles side by side differ along their edge\n";
        }
    }
    check(faults == 0, "random scenes: the pieces, loops and points by rule, and the stage's own check agrees");
    check(windowRed == 0 && again == 0, "random scenes: the borders are the same for another window size and in a "
                                        "second run (" + std::to_string(windowRed) + " and " +
                                            std::to_string(again) + " of " + std::to_string(scenes) + " differ)");
    check(edgeRed == 0 && edgePoints > 0, "random scenes: two tiles side by side write the same points along "
                                          "their edge (" + std::to_string(edgePoints) + " points)");
    check(facts.shared > 0 && facts.junctions > 0 && facts.levels > 0 && facts.holes > 0 && facts.dropped > 0,
          "random scenes: they hold shared borders, junctions, floors above each other, holes and dropped islands");
    std::cout << "random pieces: " << facts.pieces << " pieces, " << facts.holes << " holes, " << facts.cut
              << " floors cut, " << facts.shared << " shared cell sides, " << facts.junctions << " junctions, "
              << facts.touches << " touches, " << facts.levels << " places with floors above each other, "
              << facts.dropped << " cells dropped, " << islands << " islands under 3600 cells\n";
}

// the bench's borders: the tile's pieces, loops and points, its heights, the stage's own check and both files' bytes
void benchBorders(TileFloor const& floor, Rules const& r)
{
    BorderParams bp = borderParams(r, 1);
    bp.tileX = 48;
    bp.tileY = 30;
    unsigned const scale = static_cast<unsigned>(r.perEdge / 2000);
    bp.smallIslandCells = 3600u * scale * scale;
    Borders borders;
    MeshStage::FloorHeights heights;
    std::string error;
    auto mark = std::chrono::steady_clock::now();
    auto lap = [&mark]()
    {
        auto const now = std::chrono::steady_clock::now();
        double const seconds = std::chrono::duration<double>(now - mark).count();
        mark = now;
        return seconds;
    };
    if (!MeshBorders::buildBorders(floor, bp, borders, error))
    {
        std::cout << "bench: the borders are refused, " << error << "\n";
        return;
    }
    lap();
    bool const heightsOk = MeshBorders::floorHeights(floor, bp, borders, heights, error);
    double const heightsSeconds = lap();
    BorderCheck const check = MeshBorders::checkBorders(floor, bp, borders, heights);
    double const checkSeconds = lap();
    std::vector<std::uint8_t> bytes;
    std::vector<std::uint8_t> floorBytes;
    bool const written = heightsOk && MeshStage::serialize(borders.stage, bytes, error) &&
                         MeshStage::serializeFloor(heights, floorBytes, error);
    double const writeSeconds = lap();
    double commitMb = 0.0;
    double const peakMb = peakMemoryMb(commitMb);
    MeshBorders::BorderStats const& s = borders.stats;
    std::printf("bench borders: %u pieces (%u cuts), %u loops, %u points on %llu cell sides, %u junctions, %u on the "
                "tile's edge; %u islands, %u of them under %u cells (%llu cells); %llu one-way links, %u stacked "
                "corners\n",
                s.pieces, s.cuts, s.loops, s.points, static_cast<unsigned long long>(s.steps), s.junctions,
                s.edgePoints, s.islands, s.smallIslands, bp.smallIslandCells,
                static_cast<unsigned long long>(s.smallIslandCells), static_cast<unsigned long long>(s.oneWayLinks),
                s.stackedCorners);
    std::printf("bench borders: pieces %.1f s, loops and points %.1f s, heights %.1f s, the stage's check %.1f s "
                "(%s%s), both files' bytes %.1f s (%s%s): stage file %.1f MB, heights file %.1f MB; peak working set "
                "%.0f MB, peak commit %.0f MB\n",
                s.pieceSeconds, s.loopSeconds, heightsSeconds, checkSeconds, check.Ok() ? "no fault" : "FAULT: ",
                check.first.c_str(), writeSeconds, written ? "taken" : "REFUSED: ", written ? "" : error.c_str(),
                static_cast<double>(bytes.size()) / 1048576.0, static_cast<double>(floorBytes.size()) / 1048576.0,
                peakMb, commitMb);
}
} // namespace

int main(int argc, char** argv)
{
    std::uint64_t seed = 121;
    int scenes = 60;
    int benchCells = 0;
    int window = 1000;
    std::string writeTo;
    std::string writeTile;
    for (int i = 1; i < argc; i += 2)
    {
        std::string const key = argv[i];
        char const* value = i + 1 < argc ? argv[i + 1] : nullptr;
        if (value && key == "--seed")
            seed = std::strtoull(value, nullptr, 10);
        else if (value && key == "--scenes")
            scenes = std::atoi(value);
        else if (value && key == "--bench")
            benchCells = std::atoi(value);
        else if (value && key == "--window")
            window = std::atoi(value);
        else if (value && key == "--write")
            writeTo = value;
        else if (value && key == "--write-tile")
            writeTile = value;
        else
        {
            std::cout << "usage: mesh-borders-selftest [--seed N] [--scenes N] [--write FILE] "
                         "[--write-tile DIR] [--bench CELLS [--window N]]\n";
            return 2;
        }
    }
    if (benchCells)
        return bench(benchCells, window);

    ruleScenes();
    for (int perEdge : { 2000, 4000, 6000, 8000 })
        stepFaceScenes(perEdge);
    limits();
    randomScenes(seed, scenes);
    tileInputs();
    writer(writeTo);
    pieceScenes(writeTile);
    handTables();
    randomPieces(seed, scenes);
    std::cout << "mesh-borders: " << passed << " passed, " << failed << " failed\n";
    return failed ? 1 : 0;
}
