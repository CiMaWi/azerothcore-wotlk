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
//   6. the stage file's writer: the bytes of a small stage read back field by field, and what the writer refuses.
// Run by the hub's tools/selftests.js (tests/selftests.json).
//
// Arguments: --seed N (of the random scenes; printed), --scenes N (how many), --write FILE (also writes the small
// stage of 6 there, for `node tools/nav/lib/mesh-stage.js info FILE`), --bench CELLS (instead of the tests: one
// synthetic map tile of CELLS cells along its edge, 4000 or 8000, with the time and the peak memory of its floor),
// --window N (the bench's memory window in cells).

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <numeric>
#include <string>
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
bool referenceFloor(Geo const& geo, FloorParams const& p, TileFloor& out)
{
    rcContext ctx(false);
    FloorInput const in = geo.input();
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
    rcRasterizeTriangles(&ctx, in.liquidVerts, in.liquidVertCount, in.liquidTris, liquid.data(), in.liquidTriCount,
                         *hf, p.walkableClimb);
    rcCompactHeightfield* chf = rcAllocCompactHeightfield();
    if (!rcBuildCompactHeightfield(&ctx, p.walkableHeight, p.walkableClimb, *hf, *chf))
        return false;
    rcFreeHeightField(hf);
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
            // The water's edge by rule. Recast joins the water's span with a ground span that touches it and the
            // higher area id wins, so a cell is water where the lowest ground in it lies under the top of the
            // water's span and one cell more (the bank up to 0.2 yd above the surface carries the water's tag, as
            // in today's tiles; PA118 is about this join).
            double const top = (std::ceil(level / r.cs) + 1.0) * r.cs;
            double const reach = (rim - top) / ((rim - bedY) / 5.0); // yd in from the bowl's rim
            int const w0 = static_cast<int>(std::ceil((4.0 + reach) / r.cs)) - 1;
            int const w1 = static_cast<int>(std::floor((20.0 - reach) / r.cs));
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

int bench(int cells, int window)
{
    Rules const r = rulesFor(cells);
    std::int64_t const x0 = static_cast<std::int64_t>(cells);       // world y 533.33 to 1066.67
    std::int64_t const z0 = -17 * static_cast<std::int64_t>(cells); // world x -9066.67 to -8533.33
    Geo const geo = benchScene(r, 121, x0, z0);
    FloorParams p = paramsFor(r, cells, x0, z0, window);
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
    return 0;
}
} // namespace

int main(int argc, char** argv)
{
    std::uint64_t seed = 121;
    int scenes = 60;
    int benchCells = 0;
    int window = 1000;
    std::string writeTo;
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
        else
        {
            std::cout << "usage: mesh-borders-selftest [--seed N] [--scenes N] [--write FILE] [--bench CELLS "
                         "[--window N]]\n";
            return 2;
        }
    }
    if (benchCells)
        return bench(benchCells, window);

    ruleScenes();
    limits();
    randomScenes(seed, scenes);
    writer(writeTo);
    std::cout << "mesh-borders: " << passed << " passed, " << failed << " failed\n";
    return failed ? 1 : 0;
}
