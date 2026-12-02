/*
 * Copyright (C) 2016+     AzerothCore <www.azerothcore.org>, released under GNU
 * GPL v2 license, you may redistribute it and/or modify it under version 2 of
 * the License, or (at your option), any later version.
 */

// Offline selftest of stage 4 of the staged mesh build, polygons
// (src/tools/mmaps_generator/MeshPolygons.h; pathing PA124a: the merge into
// convex polygons near the floor, its check and the floor rule on Detour's fan).
// Written before the stage. It builds its own input (points stages by hand or
// through stages 1 and 2, then stage 3's triangles with their heights file):
//   1. one polygon's rules, exactly: a point twice, a fold-back, a right turn, a
//      star that runs round twice, a fan from corner 0 without an area;
//   2. hand-made scenes, each at three places of the map and at both cell
//      sizes: a flat rectangle (one polygon), a wide stair (one sloped polygon),
//      a stair between two flats, a roof whose ridge is a fan diagonal, a
//      pyramid (its apex keeps the polygons apart), a room with a pillar, a
//      collinear run no corner 0 can lie on, a square whose floor bends along
//      one diagonal (corner 0 must be rotated onto it), a pinched loop, two
//      pieces on one border, two pieces over each other that cross in plan;
//      a noisy floor that keeps its triangles;
//   3. random scenes from a logged seed through stages 1, 2 and 3 at the three
//      tolerances;
//   4. every scene at the caps 6, 8, 12 and none; the same bytes twice; each
//      file read back by the reader; the cover and floor checks pass; the
//      cells the triangles did not cover (or covered and are not the piece's)
//      are the same; and for small scenes the test's own count of the floor on
//      the fans with its own plane arithmetic;
//   5. mutants the checks must refuse: a dent, a polygon wound the other way, a
//      polygon without area (G497's three), a missing polygon, a merge across a
//      border, a polygon over a hole, a bad corner 0 (a fan without area; a fan
//      off the floor), more corners than the cap, a fold-back, a dropped border
//      point, a moved point.
// Options: --seed N, --scenes N, --tile DIR MMMXXYY and --set DIR (merge
// triangles stage files at the caps 6, 8, 12 and none and check them; the
// heights file comes from DIR/../borders), --cap N (one cap only), --tolerance
// YD. Nothing is written.

#include "MeshBorders.h"
#include "MeshPoints.h"
#include "MeshPolygons.h"
#include "MeshStage.h"
#include "MeshTriangles.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <functional>
#include <iostream>
#include <map>
#include <string>
#include <tuple>
#include <vector>

using namespace MMAP;
using MeshPolygons::PolygonsCheck;
using MeshPolygons::PolygonsParams;
using MeshPolygons::PolygonsResult;
using MeshStage::FloorHeights;
using MeshStage::Stage;
using MeshTriangles::FloorCheck;
using MeshTriangles::TrianglesParams;
using MeshTriangles::TrianglesResult;

namespace
{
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

double const PI = 3.14159265358979323846;
double const C013 = static_cast<double>(0.4f / 3.0f);
double const C0067 = static_cast<double>(0.2f / 3.0f);
constexpr std::uint8_t GROUND = 1;
constexpr int BASE = 1000; // the scenes' floor height in cells
int const CAPS[4] = { 6, 8, 12, 0 };

double seconds()
{
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

std::string brief(FloorCheck const& c)
{
    return (c.Ok() ? std::string("ok") : "FAULT " + c.first) + ", judged " + std::to_string(c.judged) + ", over " +
           std::to_string(c.over) + ", exempt " + std::to_string(c.exempt) + ", uncovered " +
           std::to_string(c.uncovered) + ", gained " + std::to_string(c.gained) + ", max " +
           std::to_string(c.error.max);
}

// ---------------------------------------------------------------------------
// Floor tables through stages 1 and 2, as the triangles selftest makes them

struct Floor
{
    int h;
    std::uint8_t area;
};

using Floors = std::function<void(int u, int v, std::vector<Floor>&)>;

struct Scene
{
    double cell = C013;
    int climb = 8;
    std::int64_t x0 = 600;
    std::int64_t y0 = 600;
    int cells = 0;
    int apron = 0;
    int margin = 10;
    Floors floors;
};

struct Input
{
    Stage stage;
    FloorHeights heights;
    std::string error;
    bool ok = false;
};

Input bordersOf(Scene const& s)
{
    Input in;
    MeshBorders::TileFloor f;
    int const size = s.cells + 2 * s.apron;
    f.size = size;
    f.cellSize = s.cell;
    f.cellHeight = s.cell;
    f.cellX0 = s.y0 - s.apron;
    f.cellZ0 = s.x0 - s.apron;
    f.cellY0 = 0;
    f.first.push_back(0);
    std::vector<Floor> list;
    for (int z = 0; z < size; ++z)
    {
        for (int x = 0; x < size; ++x)
        {
            list.clear();
            s.floors(static_cast<int>(f.cellZ0 + z - s.x0 - s.margin), static_cast<int>(f.cellX0 + x - s.y0 - s.margin),
                     list);
            std::sort(list.begin(), list.end(), [](Floor const& a, Floor const& b) { return a.h < b.h; });
            for (Floor const& fl : list)
            {
                f.height.push_back(static_cast<std::uint16_t>(fl.h));
                f.area.push_back(fl.area);
            }
            f.first.push_back(f.Floors());
        }
    }
    f.link.assign(f.height.size() * 4, MeshBorders::LINK_NONE);
    int const dx[4] = { -1, 0, 1, 0 };
    int const dz[4] = { 0, 1, 0, -1 };
    for (int z = 0; z < size; ++z)
    {
        for (int x = 0; x < size; ++x)
        {
            std::size_t const col = static_cast<std::size_t>(x) + static_cast<std::size_t>(z) * size;
            for (std::uint32_t i = f.first[col]; i < f.first[col + 1]; ++i)
            {
                for (int dir = 0; dir < 4; ++dir)
                {
                    int const nx = x + dx[dir];
                    int const nz = z + dz[dir];
                    if (nx < 0 || nz < 0 || nx >= size || nz >= size)
                        continue;
                    std::size_t const ncol = static_cast<std::size_t>(nx) + static_cast<std::size_t>(nz) * size;
                    int best = -1;
                    int bestDiff = s.climb + 1;
                    for (std::uint32_t j = f.first[ncol]; j < f.first[ncol + 1]; ++j)
                    {
                        int const diff = std::abs(static_cast<int>(f.height[i]) - static_cast<int>(f.height[j]));
                        if (diff < bestDiff)
                        {
                            bestDiff = diff;
                            best = static_cast<int>(j - f.first[ncol]);
                        }
                    }
                    if (best >= 0)
                        f.link[i * 4ull + static_cast<std::size_t>(dir)] = static_cast<std::uint8_t>(best);
                }
            }
        }
    }
    MeshBorders::BorderParams bp;
    bp.map = 0;
    bp.tileX = 31;
    bp.tileY = 31;
    bp.apron = s.apron;
    bp.walkableClimb = s.climb;
    bp.selfReach = 7;
    MeshBorders::Borders b;
    if (!MeshBorders::buildBorders(f, bp, b, in.error) || !MeshBorders::floorHeights(f, bp, b, in.heights, in.error))
        return in;
    in.stage = b.stage;
    in.stage.params.push_back({ "walkableHeight", std::ceil(1.6 / s.cell - 1e-9) });
    in.stage.params.push_back({ "walkableClimb", static_cast<double>(s.climb) });
    in.stage.params.push_back({ "walkableRadius", std::ceil(0.53 / s.cell - 1e-9) });
    in.ok = true;
    return in;
}

Floors randomFloors(Rng& rng, int n)
{
    struct Blob
    {
        double u, v, r;
        int kind; // 0 nothing, 1 ground, 8 water
        bool rect;
        double a;
    };
    std::vector<Blob> blobs;
    int const count = 2 + rng.below(8);
    for (int k = 0; k < count; ++k)
    {
        int const kinds[3] = { 0, 1, 8 };
        blobs.push_back({ rng.range(0, n), rng.range(0, n), rng.range(1.0, n / 4.0), kinds[rng.below(3)],
                          rng.below(2) == 0, rng.range(0, PI) });
    }
    double const f1 = rng.range(0.02, 0.3);
    double const f2 = rng.range(0.02, 0.3);
    double const amp = rng.range(0, 6);
    double const p1 = rng.range(0, 6.28);
    double const slope = rng.range(-0.4, 0.4);
    double const ca = rng.range(-1, 1);
    double const cb = rng.range(-1, 1);
    double const cc = rng.range(-n / 2.0, n / 2.0);
    bool const cliff = rng.below(2) == 0;
    bool const deck = rng.below(2) == 0;
    double const du0 = rng.range(0, n / 2.0);
    double const dv0 = rng.range(0, n / 2.0);
    double const dw = rng.range(3, n / 2.0);
    return [=](int u, int v, std::vector<Floor>& out)
    {
        if (u < 0 || v < 0 || u >= n || v >= n)
            return;
        int kind = 1;
        for (Blob const& b : blobs)
        {
            double const x = u + 0.5 - b.u;
            double const y = v + 0.5 - b.v;
            double const s = x * std::cos(b.a) + y * std::sin(b.a);
            double const t = -x * std::sin(b.a) + y * std::cos(b.a);
            if (b.rect ? std::fabs(s) < b.r && std::fabs(t) < b.r / 2 : s * s + t * t < b.r * b.r)
                kind = b.kind;
        }
        int h = BASE + static_cast<int>(amp * std::sin(u * f1 + p1) * std::cos(v * f2) + slope * u);
        if (cliff && ca * u + cb * v > cc)
            h += 14;
        if (kind)
            out.push_back({ h, static_cast<std::uint8_t>(kind) });
        if (deck && u >= du0 && u < du0 + dw && v >= dv0 && v < dv0 + 8)
            out.push_back({ h + 40, GROUND });
    };
}

// ---------------------------------------------------------------------------
// Hand-made points stages with their heights files

struct Origin
{
    char const* name;
    int tileX;
    int tileY;
    int offX; // 0.13 yd cells from the tile's low corner to the scene's cell 0 (twice as many at 0.067 yd)
    int offY;
};

Origin const ORIGINS[] = { { "Elwynn, y from 0", 48, 31, 5, 0 },
                           { "across 8192 and 16384", 16, 1, 1420, 2860 },
                           { "from the map's origin", 31, 31, 0, 0 } };

using Loop = std::vector<std::pair<double, double>>; // cell places (u along world x, v along world y)
using FloorOf = std::function<double(std::size_t piece, double u, double v)>; // height cells

struct Hand
{
    Stage st;
    double cell;
    std::int64_t kx;
    std::int64_t ky;
    std::map<std::tuple<long long, long long, int>, std::uint32_t> at;
    std::vector<std::pair<double, double>> uv; // per point: its cell place

    Hand(Origin const& o, double c) : cell(c)
    {
        int const per = c == C013 ? 1 : 2;
        kx = static_cast<std::int64_t>(31 - o.tileX) * 4000 * per + static_cast<std::int64_t>(o.offX) * per;
        ky = static_cast<std::int64_t>(31 - o.tileY) * 4000 * per + static_cast<std::int64_t>(o.offY) * per;
        st.map = 0;
        st.tileX = o.tileX;
        st.tileY = o.tileY;
        st.stage = "points";
        st.params.push_back({ "cell", c });
        st.params.push_back({ "cellHeight", c });
    }

    // the point of a level at a cell place
    std::uint32_t P(double u, double v, int level = 0)
    {
        auto const key = std::make_tuple(std::llround(u * 8), std::llround(v * 8), level);
        auto const it = at.find(key);
        if (it != at.end())
            return it->second;
        st.points.push_back(static_cast<float>((static_cast<double>(kx) + u) * cell));
        st.points.push_back(static_cast<float>((static_cast<double>(ky) + v) * cell));
        st.points.push_back(static_cast<float>(level * 2.5));
        st.flags.push_back(0);
        uv.push_back({ u, v });
        std::uint32_t const i = static_cast<std::uint32_t>(st.flags.size() - 1);
        at[key] = i;
        return i;
    }

    void piece(std::vector<Loop> const& loops, int level = 0)
    {
        MeshStage::Piece pc;
        pc.area = GROUND;
        for (Loop const& l : loops)
        {
            pc.loops.emplace_back();
            for (auto const& [u, v] : l)
                pc.loops.back().push_back(P(u, v, level));
        }
        st.pieces.push_back(std::move(pc));
    }
};

Loop rect(double u0, double v0, double u1, double v1, bool hole = false)
{
    Loop l = { { u0, v0 }, { u1, v0 }, { u1, v1 }, { u0, v1 } };
    if (hole)
        std::reverse(l.begin(), l.end());
    return l;
}

// The heights file of a hand-made stage: a cell whose centre lies in a piece's loops or on them is the piece's, with
// the rounded height `f` gives at its centre; every loop point gets its height there
FloorHeights floorOf(Hand& h, FloorOf const& f)
{
    FloorHeights fl;
    fl.map = h.st.map;
    fl.tileX = h.st.tileX;
    fl.tileY = h.st.tileY;
    fl.cells = h.cell == C013 ? 4000 : 8000;
    fl.cellSize = h.cell;
    fl.cellHeight = h.cell;
    fl.x0 = h.kx;
    fl.y0 = h.ky;
    fl.z0 = 0;
    fl.pieceRuns.push_back(0);
    for (std::size_t p = 0; p < h.st.pieces.size(); ++p)
    {
        MeshStage::Piece const& pc = h.st.pieces[p];
        double lo[2] = { 1e9, 1e9 };
        double hi[2] = { -1e9, -1e9 };
        for (auto const& loop : pc.loops)
        {
            for (std::uint32_t const i : loop)
            {
                lo[0] = std::min(lo[0], h.uv[i].first);
                hi[0] = std::max(hi[0], h.uv[i].first);
                lo[1] = std::min(lo[1], h.uv[i].second);
                hi[1] = std::max(hi[1], h.uv[i].second);
                h.st.points[i * 3ull + 2] = static_cast<float>(f(p, h.uv[i].first, h.uv[i].second) * h.cell);
            }
        }
        auto inside = [&](double x, double y)
        {
            bool in = false;
            for (auto const& loop : pc.loops)
            {
                for (std::size_t k = 0; k < loop.size(); ++k)
                {
                    auto const [ax, ay] = h.uv[loop[k]];
                    auto const [bx, by] = h.uv[loop[(k + 1) % loop.size()]];
                    double const turn = (bx - ax) * (y - ay) - (by - ay) * (x - ax);
                    if (turn == 0.0 && x >= std::min(ax, bx) && x <= std::max(ax, bx) && y >= std::min(ay, by) &&
                        y <= std::max(ay, by))
                        return true;
                    if ((ay > y) != (by > y) && x < ax + (y - ay) / (by - ay) * (bx - ax))
                        in = !in;
                }
            }
            return in;
        };
        int const v1 = static_cast<int>(std::ceil(hi[1]));
        for (int u = static_cast<int>(std::floor(lo[0])); u < static_cast<int>(std::ceil(hi[0])); ++u)
        {
            int start = -1;
            for (int v = static_cast<int>(std::floor(lo[1])); v <= v1; ++v)
            {
                if (v < v1 && inside(u + 0.5, v + 0.5))
                {
                    start = start < 0 ? v : start;
                    fl.heights.push_back(static_cast<std::uint16_t>(std::lround(f(p, u + 0.5, v + 0.5))));
                }
                else if (start >= 0)
                {
                    fl.runRow.push_back(static_cast<std::uint16_t>(u));
                    fl.runCol.push_back(static_cast<std::uint16_t>(start));
                    fl.runLen.push_back(static_cast<std::uint16_t>(v - start));
                    start = -1;
                }
            }
        }
        fl.pieceRuns.push_back(static_cast<std::uint32_t>(fl.runRow.size()));
    }
    return fl;
}

// ---------------------------------------------------------------------------
// What every merge is held to

// Stage 3's triangles of a points stage, with their checks
bool trianglesOf(std::string const& name, Stage const& points, FloorHeights const& fl, double tolerance, Stage& out)
{
    TrianglesParams tp;
    tp.heightTolerance = tolerance;
    TrianglesResult r;
    std::string error;
    bool const ok = MeshTriangles::triangulate(points, &fl, tp, r, error) && r.check.Ok() && r.floor.Ok();
    check(ok, name + ": stage 3 gives the input (" + error + r.check.first + r.floor.first + ")");
    out = std::move(r.stage);
    return ok;
}

// The test's own count of the floor on the fans: every cell centre of a polygon's piece strictly inside one of its
// fan triangles (2 mm off its edges), its height from the triangle's plane by the plane's normal
struct Own
{
    bool done = false;
    std::uint64_t covered = 0;
    std::uint64_t over = 0;
    double max = 0.0;
};

Own ownFloor(Stage const& out, FloorHeights const& fl, double tolerance)
{
    Own own;
    std::vector<std::uint64_t> cells(out.pieces.size(), 0);
    for (std::size_t p = 0; p < out.pieces.size(); ++p)
        for (std::uint32_t r = fl.pieceRuns[p]; r < fl.pieceRuns[p + 1]; ++r)
            cells[p] += fl.runLen[r];
    std::uint64_t work = 0;
    for (MeshStage::Poly const& poly : out.polys)
        work += cells[poly.piece] * poly.corners.size();
    if (work > 30000000ull)
        return own;
    own.done = true;
    std::vector<std::uint32_t> firstCell(fl.runRow.size() + 1, 0);
    for (std::size_t r = 0; r < fl.runRow.size(); ++r)
        firstCell[r + 1] = firstCell[r] + fl.runLen[r];
    for (MeshStage::Poly const& poly : out.polys)
    {
        auto at = [&out](std::uint32_t i, int k) { return static_cast<double>(out.points[i * 3ull + k]); };
        for (std::size_t j = 2; j < poly.corners.size(); ++j)
        {
            std::uint32_t const q[3] = { poly.corners[0], poly.corners[j - 1], poly.corners[j] };
            double const ux = at(q[1], 0) - at(q[0], 0);
            double const uy = at(q[1], 1) - at(q[0], 1);
            double const uz = at(q[1], 2) - at(q[0], 2);
            double const vx = at(q[2], 0) - at(q[0], 0);
            double const vy = at(q[2], 1) - at(q[0], 1);
            double const vz = at(q[2], 2) - at(q[0], 2);
            double const nx = uy * vz - uz * vy;
            double const ny = uz * vx - ux * vz;
            double const nz = ux * vy - uy * vx;
            if (nz <= 0.0)
                continue;
            for (std::uint32_t r = fl.pieceRuns[poly.piece]; r < fl.pieceRuns[poly.piece + 1]; ++r)
            {
                for (std::uint32_t k = 0; k < fl.runLen[r]; ++k)
                {
                    double const x =
                        static_cast<float>((static_cast<double>(fl.x0 + fl.runRow[r]) + 0.5) * fl.cellSize);
                    double const y =
                        static_cast<float>((static_cast<double>(fl.y0 + fl.runCol[r] + k) + 0.5) * fl.cellSize);
                    bool in = true;
                    for (int e = 0; e < 3 && in; ++e)
                    {
                        double const ax = at(q[e], 0);
                        double const ay = at(q[e], 1);
                        double const bx = at(q[(e + 1) % 3], 0);
                        double const by = at(q[(e + 1) % 3], 1);
                        double const length = std::hypot(bx - ax, by - ay);
                        in = ((bx - ax) * (y - ay) - (by - ay) * (x - ax)) / length > 0.002;
                    }
                    if (!in)
                        continue;
                    double const z = at(q[0], 2) - (nx * (x - at(q[0], 0)) + ny * (y - at(q[0], 1))) / nz;
                    double const cellZ =
                        static_cast<double>(fl.z0 + fl.heights[firstCell[r] + k]) * fl.cellHeight;
                    double const error = std::fabs(z - cellZ);
                    ++own.covered;
                    own.max = std::max(own.max, error);
                    own.over += error > tolerance + 1e-6 ? 1 : 0;
                }
            }
        }
    }
    return own;
}

struct Merged
{
    bool ok = false;
    PolygonsResult r;
};

Merged merged(std::string const& name, Stage const& tri, FloorHeights const& fl, int cap, double tolerance = 0.0)
{
    Merged m;
    PolygonsParams pp;
    pp.cornerCap = cap;
    pp.heightTolerance = tolerance;
    std::string error;
    std::string const what = name + " at cap " + std::to_string(cap);
    m.ok = MeshPolygons::mergePolygons(tri, fl, pp, m.r, error);
    check(m.ok, what + ": the triangles are merged (" + error + ")");
    if (!m.ok)
        return m;
    Stage const& out = m.r.stage;
    double const tol = MeshStage::param(out, "heightTolerance", -1.0);
    check(out.stage == "polygons" && out.tris.empty() && out.triPiece.empty() &&
              tol == (tolerance > 0.0 ? tolerance : MeshStage::param(tri, "heightTolerance", -2.0)) &&
              MeshStage::param(out, "cornerCap", -1.0) == cap && MeshStage::field(out, "report") &&
              MeshStage::field(out, "check") && MeshStage::field(out, "floor"),
          what + ": a polygons stage with the tolerance, the cap, the report and both checks");
    check(m.r.check.Ok(), what + ": the polygon check passes (" + m.r.check.Json() + ")");
    check(m.r.floor.Ok() && m.r.floor.tolerance == tol, what + ": the floor rule holds on the fans (" +
                                                            brief(m.r.floor) + ")");
    FloorCheck const before = MeshTriangles::checkFloor(tri, fl, tol);
    check(m.r.floor.uncovered == before.uncovered && m.r.floor.gained == before.gained,
          what + ": the same cells are covered as by the triangles (" + brief(before) + " / " + brief(m.r.floor) +
              ")");
    PolygonsCheck const again = MeshPolygons::checkPolygons(tri, out);
    check(again.Ok() && again.polygons == out.polys.size(), what + ": the check run again agrees");
    std::uint64_t most = 0;
    for (MeshStage::Poly const& poly : out.polys)
        most = std::max<std::uint64_t>(most, poly.corners.size());
    check(most <= static_cast<std::uint64_t>(cap ? cap : MeshPolygons::MAX_CORNERS) &&
              most == m.r.report.maxCorners && out.polys.size() == m.r.report.polygons &&
              out.polys.size() <= tri.triPiece.size(),
          what + ": no polygon has more corners than the cap, and there are no more polygons than triangles");
    std::vector<std::uint8_t> bytes;
    std::vector<std::uint8_t> bytes2;
    Stage back;
    bool const round =
        MeshStage::serialize(out, bytes, error) && MeshStage::parse(bytes.data(), bytes.size(), back, error);
    check(round && back.polys.size() == out.polys.size(), what + ": the file is one the reader takes (" + error + ")");
    PolygonsResult second;
    check(MeshPolygons::mergePolygons(tri, fl, pp, second, error) &&
              MeshStage::serialize(second.stage, bytes2, error) && bytes == bytes2,
          what + ": the same input gives the same bytes");
    Own const own = ownFloor(out, fl, tol);
    if (own.done)
        check(own.over == 0, what + ": the test's own count of the fans' floor finds nothing over the tolerance (" +
                                 std::to_string(own.over) + " of " + std::to_string(own.covered) + ", max " +
                                 std::to_string(own.max) + ")");
    return m;
}

// The four caps; the counts come back in CAPS' order
std::vector<std::uint64_t> allCaps(std::string const& name, Stage const& tri, FloorHeights const& fl,
                                   std::vector<Merged>* keep = nullptr)
{
    std::vector<std::uint64_t> counts;
    for (int const cap : CAPS)
    {
        Merged m = merged(name, tri, fl, cap);
        counts.push_back(m.ok ? m.r.report.polygons : 0);
        if (keep)
            keep->push_back(std::move(m));
    }
    return counts;
}

bool hasPolygon(Stage const& out, std::vector<std::uint32_t> const& corners)
{
    for (MeshStage::Poly const& poly : out.polys)
    {
        if (poly.corners.size() != corners.size())
            continue;
        bool all = true;
        for (std::uint32_t const i : corners)
            all = all && std::find(poly.corners.begin(), poly.corners.end(), i) != poly.corners.end();
        if (all)
            return true;
    }
    return false;
}

// ---------------------------------------------------------------------------
// 1. One polygon's rules

void polygonRules()
{
    std::vector<float> pts;
    auto add = [&pts](double x, double y)
    {
        pts.push_back(static_cast<float>(x));
        pts.push_back(static_cast<float>(y));
        pts.push_back(0.0f);
        return static_cast<std::uint32_t>(pts.size() / 3 - 1);
    };
    std::uint32_t const a = add(0, 0);
    std::uint32_t const b = add(2, 0);
    std::uint32_t const m = add(1, 0);
    std::uint32_t const c = add(1, 1);
    std::uint32_t const d = add(2, 2);
    std::uint32_t const e = add(0, 2);
    std::uint32_t const f = add(3, 0);
    std::size_t at = 0;
    struct Case
    {
        char const* what;
        std::vector<std::uint32_t> corners;
        int fault;
    };
    // a pentagon's corners and its star (every second corner): all left turns, twice round
    std::uint32_t pent[5];
    for (int k = 0; k < 5; ++k)
        pent[k] = add(10 + 3 * std::cos(2 * PI * k / 5), 10 + 3 * std::sin(2 * PI * k / 5));
    Case const cases[] = {
        { "a convex square", { a, b, d, e }, 0 },
        { "a straight corner", { d, e, a, m, b }, 0 },
        { "a straight corner at corner 0", { m, b, d, e, a }, 0 },
        { "a point twice", { a, b, d, a, e }, 1 },
        { "two corners", { a, b }, 1 },
        { "a fold-back", { a, b, m, c }, 2 },
        { "a right turn (a dent)", { a, b, d, c, e }, 3 },
        { "wound clockwise", { a, e, d, b }, 3 },
        { "a star twice round", { pent[0], pent[2], pent[4], pent[1], pent[3] }, 4 },
        { "the pentagon once round", { pent[0], pent[1], pent[2], pent[3], pent[4] }, 0 },
        { "a fan triangle on a line from corner 0", { a, m, b, f, d, e }, 5 },
        { "the same corners from a corner off the line", { d, e, a, m, b, f }, 0 },
        { "three corners on a line", { a, m, b }, 2 },
    };
    for (Case const& k : cases)
    {
        int const got = MeshPolygons::polygonFault(pts, k.corners, at);
        check(got == k.fault, std::string("one polygon: ") + k.what + " gives " + std::to_string(got) + ", wanted " +
                                  std::to_string(k.fault));
    }
}

// ---------------------------------------------------------------------------
// 2. Hand-made scenes

double stairAt(double u) // flat to 20, one height cell up per cell to 40 in risers of two, flat again
{
    return BASE + (u <= 20 ? 0.0 : u >= 40 ? 20.0 : 2.0 * std::floor((u - 20) / 2) + 1.0);
}

double noiseAt(double u, double v) // a floor that jumps by up to 12 height cells from cell to cell
{
    std::uint64_t z = static_cast<std::uint64_t>(std::floor(u) * 7919 + std::floor(v) * 104729 + 100000);
    z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ull;
    z = (z ^ (z >> 27)) * 0x94d049bb133111ebull;
    return BASE + static_cast<double>((z ^ (z >> 31)) % 13);
}

struct Totals
{
    std::uint64_t scenes = 0;
    std::uint64_t triangles = 0;
    std::uint64_t polygons = 0;
    std::uint64_t noStart = 0;
    std::uint64_t otherStarts = 0;
    std::uint64_t floor = 0;
    std::uint64_t straight = 0;
};

void count(Totals& t, Stage const& tri, Merged const& m)
{
    ++t.scenes;
    t.triangles += tri.triPiece.size();
    t.polygons += m.r.report.polygons;
    t.noStart += m.r.report.merge.noStart;
    t.otherStarts += m.r.report.merge.otherStart + m.r.report.merge.newStart;
    t.floor += m.r.report.merge.floor;
    t.straight += m.r.report.straight;
}

void handScenes(Totals& t)
{
    double const tol = 0.5;
    for (Origin const& o : ORIGINS)
    {
        for (double const cell : { C013, C0067 })
        {
            // the scenes are laid out in cells of 0.13 yd: at 0.067 yd every length doubles
            double const k = cell == C013 ? 1.0 : 2.0;
            std::string const at = std::string(" (") + o.name + (cell == C013 ? ", 0.13 yd)" : ", 0.067 yd)");
            auto flat = [](std::size_t, double, double) { return static_cast<double>(BASE); };
            auto L = [k](Loop l)
            {
                for (auto& [u, v] : l)
                {
                    u *= k;
                    v *= k;
                }
                return l;
            };
            Stage tri;
            {
                // a flat rectangle with a point on each side: one polygon of eight corners from cap 8
                Hand h(o, cell);
                h.piece({ L({ { 0, 0 }, { 20, 0 }, { 40, 0 }, { 40, 10 }, { 40, 20 }, { 20, 20 }, { 0, 20 },
                              { 0, 10 } }) });
                FloorHeights const fl = floorOf(h, flat);
                std::string const name = "a flat rectangle" + at;
                if (trianglesOf(name, h.st, fl, tol, tri))
                {
                    std::vector<Merged> ms;
                    std::vector<std::uint64_t> const n = allCaps(name, tri, fl, &ms);
                    check(n[0] == 2 && n[1] == 1 && n[2] == 1 && n[3] == 1,
                          name + ": two polygons at cap 6, one from cap 8 (" + std::to_string(n[0]) + ", " +
                              std::to_string(n[1]) + ")");
                    count(t, tri, ms[3]);
                }
            }
            {
                // the same rectangle with its v = 0 side on the tile's edge: no polygon holds two edges of that
                // side (Detour links one edge per polygon on a tile side), the straight corner is refused
                Hand h(o, cell);
                h.piece({ L(
                    { { 0, 0 }, { 20, 0 }, { 40, 0 }, { 40, 10 }, { 40, 20 }, { 20, 20 }, { 0, 20 }, { 0, 10 } }) });
                FloorHeights const fl = floorOf(h, flat);
                std::string const name = "a flat rectangle on the tile's edge" + at;
                if (trianglesOf(name, h.st, fl, tol, tri))
                {
                    std::uint32_t const a = h.P(0, 0);
                    std::uint32_t const b = h.P(20 * k, 0);
                    std::uint32_t const d = h.P(40 * k, 0);
                    for (std::uint32_t const i : { a, b, d })
                        tri.flags[i] |= MeshStage::POINT_TILE_EDGE;
                    Merged const m = merged(name, tri, fl, 8);
                    bool both = false;
                    for (MeshStage::Poly const& poly : m.r.stage.polys)
                    {
                        std::size_t const n = poly.corners.size();
                        for (std::size_t k = 0; k < n; ++k)
                            both = both || (poly.corners[k] == b &&
                                            ((poly.corners[(k + n - 1) % n] == a && poly.corners[(k + 1) % n] == d) ||
                                             (poly.corners[(k + n - 1) % n] == d && poly.corners[(k + 1) % n] == a)));
                    }
                    check(m.ok && !both && m.r.report.merge.tileLine > 0,
                          name + ": no polygon runs along the tile's edge through the straight corner (" +
                              std::to_string(m.r.report.polygons) + " polygons, " +
                              std::to_string(m.r.report.merge.tileLine) + " refused)");
                }
            }
            {
                // a wide stair alone: one sloped polygon
                Hand h(o, cell);
                h.piece({ L(rect(20, 0, 40, 30)) });
                FloorHeights const fl = floorOf(h, [k](std::size_t, double u, double) { return stairAt(u / k); });
                std::string const name = "a wide stair" + at;
                if (trianglesOf(name, h.st, fl, tol, tri))
                {
                    std::vector<Merged> ms;
                    std::vector<std::uint64_t> const n = allCaps(name, tri, fl, &ms);
                    check(n[3] == 1 && n[0] == 1 &&
                              hasPolygon(ms[3].r.stage,
                                         { h.P(20 * k, 0), h.P(40 * k, 0), h.P(40 * k, 30 * k), h.P(20 * k, 30 * k) }),
                          name + ": one sloped polygon (" + std::to_string(n[3]) + ")");
                }
            }
            {
                // a stair between two flats: the stair joins a flat along a fan diagonal; four points on a line
                // leave no corner 0 for the third
                Hand h(o, cell);
                h.piece({ L({ { 0, 0 }, { 20, 0 }, { 40, 0 }, { 60, 0 }, { 60, 30 }, { 40, 30 }, { 20, 30 },
                              { 0, 30 } }) });
                FloorHeights const fl = floorOf(h, [k](std::size_t, double u, double) { return stairAt(u / k); });
                std::string const name = "a stair between two flats" + at;
                if (trianglesOf(name, h.st, fl, tol, tri))
                {
                    Merged const m = merged(name, tri, fl, 0);
                    check(m.ok && m.r.report.polygons >= 2 && m.r.report.polygons <= 3,
                          name + ": two or three polygons (" + std::to_string(m.r.report.polygons) + ")");
                    if (m.ok)
                        count(t, tri, m);
                }
            }
            {
                // a roof: two slopes meeting at a ridge whose ends are border points; from a ridge end the fan
                // follows the ridge, so it is one polygon
                Hand h(o, cell);
                h.piece({ L({ { 0, 0 }, { 20, 0 }, { 40, 0 }, { 40, 20 }, { 20, 20 }, { 0, 20 } }) });
                FloorHeights const fl = floorOf(
                    h, [k](std::size_t, double u, double) { return BASE + 20.0 - std::fabs(u / k - 20.0); });
                std::string const name = "a roof" + at;
                if (trianglesOf(name, h.st, fl, tol, tri))
                {
                    Merged const m = merged(name, tri, fl, 0);
                    check(m.ok && m.r.report.polygons == 1 &&
                              (m.r.stage.polys[0].corners[0] == h.P(20 * k, 0) ||
                               m.r.stage.polys[0].corners[0] == h.P(20 * k, 20 * k)),
                          name + ": one polygon whose corner 0 is a ridge end");
                    if (m.ok)
                        count(t, tri, m);
                }
            }
            {
                // a pyramid: the apex is an inner point, and the polygons round it cannot become one
                Hand h(o, cell);
                h.piece({ L(rect(0, 0, 30, 30)) });
                FloorHeights const fl = floorOf(
                    h, [k](std::size_t, double u, double v)
                    { return BASE + 30.0 - 2.0 * std::max(std::fabs(u / k - 15.0), std::fabs(v / k - 15.0)); });
                std::string const name = "a pyramid" + at;
                if (trianglesOf(name, h.st, fl, tol, tri))
                {
                    Merged const m = merged(name, tri, fl, 0);
                    check(m.ok && m.r.report.polygons >= 2 && m.r.report.innerKept > 0 && m.r.report.atInner >= 2,
                          name + ": the apex keeps two or more polygons apart");
                    if (m.ok)
                        count(t, tri, m);
                }
            }
            {
                // a room with a pillar: four polygons are the fewest
                Hand h(o, cell);
                h.piece({ L(rect(0, 0, 40, 30)), L(rect(15, 10, 25, 20, true)) });
                FloorHeights const fl = floorOf(h, flat);
                std::string const name = "a room with a pillar" + at;
                if (trianglesOf(name, h.st, fl, tol, tri))
                {
                    Merged const m = merged(name, tri, fl, 0);
                    check(m.ok && m.r.report.polygons == 4,
                          name + ": four polygons (" + std::to_string(m.r.report.polygons) + ")");
                    if (m.ok)
                        count(t, tri, m);
                }
            }
            {
                // four points on every side: every corner lies on the line of an edge it does not touch, so no
                // corner 0 has a fan with areas over the whole square
                Hand h(o, cell);
                h.piece({ L({ { 0, 0 }, { 10, 0 }, { 20, 0 }, { 30, 0 }, { 30, 10 }, { 30, 20 }, { 30, 30 }, { 20, 30 },
                              { 10, 30 }, { 0, 30 }, { 0, 20 }, { 0, 10 } }) });
                FloorHeights const fl = floorOf(h, flat);
                std::string const name = "collinear runs" + at;
                if (trianglesOf(name, h.st, fl, tol, tri))
                {
                    Merged const m = merged(name, tri, fl, 0);
                    check(m.ok && m.r.report.polygons >= 2 && m.r.report.merge.noStart > 0,
                          name + ": split, a join without a corner 0 refused");
                    if (m.ok)
                        count(t, tri, m);
                }
            }
            {
                // a square whose floor bends along the diagonal b-d: one polygon from b or d, never from a or c
                Hand h(o, cell);
                h.piece({ L(rect(0, 0, 20, 20)) });
                FloorHeights const fl = floorOf(
                    h, [k](std::size_t, double u, double v)
                    { return BASE + 24.0 * std::max(0.0, (u / k + v / k) / 20.0 - 1.0); });
                std::string const name = "a square bent along a diagonal" + at;
                if (trianglesOf(name, h.st, fl, tol, tri))
                {
                    Merged const m = merged(name, tri, fl, 0);
                    std::uint32_t const first = m.ok && !m.r.stage.polys.empty() ? m.r.stage.polys[0].corners[0] : 0;
                    check(m.ok && m.r.report.polygons == 1 && (first == h.P(20 * k, 0) || first == h.P(0, 20 * k)),
                          name + ": one polygon, its corner 0 on the bend");
                    if (m.ok)
                        count(t, tri, m);
                }
            }
            {
                // a loop pinched at one point: two polygons
                Hand h(o, cell);
                h.piece({ L({ { 0, 0 }, { 10, 0 }, { 10, 10 }, { 20, 10 }, { 20, 20 }, { 10, 20 }, { 10, 10 },
                              { 0, 10 } }) });
                FloorHeights const fl = floorOf(h, flat);
                std::string const name = "a pinched loop" + at;
                if (trianglesOf(name, h.st, fl, tol, tri))
                {
                    Merged const m = merged(name, tri, fl, 0);
                    check(m.ok && m.r.report.polygons == 2, name + ": two polygons");
                }
            }
            {
                // two pieces on one border and a third over them, crossing in plan: one polygon each
                Hand h(o, cell);
                h.piece({ L(rect(0, 10, 20, 30)) });
                h.piece({ L(rect(20, 10, 40, 30)) });
                h.piece({ L(rect(10, 0, 30, 40)) }, 1);
                FloorHeights const fl =
                    floorOf(h, [](std::size_t p, double, double) { return BASE + (p == 2 ? 40.0 : 0.0); });
                std::string const name = "pieces on one border and over each other" + at;
                if (trianglesOf(name, h.st, fl, tol, tri))
                {
                    Merged const m = merged(name, tri, fl, 0);
                    bool own = m.ok && m.r.report.polygons == 3;
                    for (std::size_t p = 0; own && p < 3; ++p)
                        own = m.r.stage.polys[p].piece == p;
                    check(own, name + ": one polygon per piece");
                }
            }
        }
    }
    // a noisy floor keeps triangles where it must (Elwynn, 0.13 yd, all three tolerances)
    for (double const tolerance : { 0.27, 0.5, 1.0 })
    {
        Hand h(ORIGINS[0], C013);
        h.piece({ rect(0, 0, 30, 30) });
        FloorHeights const fl = floorOf(h, [](std::size_t, double u, double v) { return noiseAt(u, v); });
        std::string const name = "a noisy floor at " + std::to_string(tolerance) + " yd";
        Stage tri;
        if (!trianglesOf(name, h.st, fl, tolerance, tri))
            continue;
        std::vector<Merged> ms;
        allCaps(name, tri, fl, &ms);
        Merged const& m = ms[3];
        check(m.ok && m.r.report.polygons > 1 && m.r.report.innerKept == m.r.report.innerPoints &&
                  (tolerance > 0.5 || m.r.report.merge.floor > 0),
              name + ": several polygons, every inner point kept, joins refused for the floor (" +
                  std::to_string(m.r.report.polygons) + " of " + std::to_string(tri.triPiece.size()) + ")");
        if (m.ok)
            count(t, tri, m);
    }
}

// ---------------------------------------------------------------------------
// 3. Random scenes through stages 1, 2 and 3

void randomScenes(std::uint64_t seed, int scenes, Totals& t)
{
    Rng rng(seed ^ 0x9017a5eedull);
    double const tolerances[3] = { 0.27, 0.5, 1.0 };
    for (int k = 0; k < scenes; ++k)
    {
        double const cell = rng.below(2) ? C013 : C0067;
        int const n = 30 + rng.below(70);
        Scene s;
        s.cell = cell;
        s.cells = n + 20;
        s.floors = randomFloors(rng, n);
        s.apron = rng.below(2);
        double const tolerance = tolerances[rng.below(3)];
        std::string const name = "random scene " + std::to_string(k) + " (seed " + std::to_string(seed) + ", " +
                                 std::to_string(tolerance) + " yd)";
        Input const in = bordersOf(s);
        check(in.ok, name + ": stage 1 builds the scene (" + in.error + ")");
        if (!in.ok)
            continue;
        MeshPoints::PointsResult cut;
        MeshPoints::PointsParams pp;
        pp.heightTolerance = tolerance;
        Stage const* none[4] = {};
        std::string error;
        if (!MeshPoints::cutPoints(in.stage, in.heights, none, pp, cut, error) || !cut.check.Ok())
        {
            check(false, name + ": stage 2 cuts the scene (" + error + ")");
            continue;
        }
        Stage tri;
        if (!trianglesOf(name, cut.stage, in.heights, 0.0, tri))
            continue;
        std::vector<Merged> ms;
        std::vector<std::uint64_t> const counts = allCaps(name, tri, in.heights, &ms);
        if (ms[3].ok)
            count(t, tri, ms[3]);
        if (k < 6)
            std::cout << name << ": " << tri.triPiece.size() << " triangles, polygons at 6/8/12/none " << counts[0]
                      << "/" << counts[1] << "/" << counts[2] << "/" << counts[3] << "\n";
    }
}

// ---------------------------------------------------------------------------
// 4. Mutants

PolygonsCheck checked(Stage const& tri, Stage const& out)
{
    return MeshPolygons::checkPolygons(tri, out);
}

void mutants()
{
    Origin const& o = ORIGINS[0];
    double const tol = 0.5;
    auto flat = [](std::size_t, double, double) { return static_cast<double>(BASE); };
    {
        // an L: the whole L as one polygon has a dent
        Hand h(o, C013);
        h.piece({ { { 0, 0 }, { 20, 0 }, { 20, 10 }, { 10, 10 }, { 10, 20 }, { 0, 20 } } });
        FloorHeights const fl = floorOf(h, flat);
        Stage tri;
        if (trianglesOf("mutants, an L", h.st, fl, tol, tri))
        {
            Merged const m = merged("mutants, an L", tri, fl, 0);
            Stage bad = m.r.stage;
            bad.polys.assign(1, { 0, h.st.pieces[0].loops[0] });
            PolygonsCheck const c = checked(tri, bad);
            check(c.turns > 0 && !c.Ok(), "mutant: a polygon with a dent (G497) is refused (" + c.first + ")");
        }
    }
    Hand h(o, C013);
    h.piece({ { { 0, 0 }, { 20, 0 }, { 40, 0 }, { 40, 10 }, { 40, 20 }, { 20, 20 }, { 0, 20 }, { 0, 10 } } });
    FloorHeights const fl = floorOf(h, flat);
    Stage tri;
    if (!trianglesOf("mutants, a rectangle", h.st, fl, tol, tri))
        return;
    Merged const m = merged("mutants, a rectangle", tri, fl, 0);
    if (!m.ok || m.r.stage.polys.size() != 1)
    {
        check(false, "mutants: the rectangle is one polygon");
        return;
    }
    Stage const& good = m.r.stage;
    std::vector<std::uint32_t> const& corners = good.polys[0].corners;
    auto with = [&good](std::vector<std::uint32_t> const& c)
    {
        Stage s = good;
        s.polys[0].corners = c;
        return s;
    };
    {
        std::vector<std::uint32_t> c = corners;
        std::reverse(c.begin(), c.end());
        PolygonsCheck const r = checked(tri, with(c));
        check(!r.Ok() && r.turns > 0 && r.cover > 0, "mutant: a polygon wound the other way is refused (" + r.first +
                                                         ")");
    }
    {
        Stage s = good;
        s.polys.push_back({ 0, { h.P(0, 0), h.P(20, 0), h.P(40, 0) } });
        PolygonsCheck const r = checked(tri, s);
        check(!r.Ok() && r.turns > 0, "mutant: a polygon without area is refused (" + r.first + ")");
    }
    {
        Stage s = good;
        s.polys.clear();
        PolygonsCheck const r = checked(tri, s);
        check(!r.Ok() && r.cover + r.missingSegments > 0, "mutant: a missing polygon is refused (" + r.first + ")");
    }
    {
        // corner 0 at a corner of the rectangle: its first fan triangle runs along a side
        std::vector<std::uint32_t> c = corners;
        std::rotate(c.begin(), std::find(c.begin(), c.end(), h.P(0, 0)), c.end());
        PolygonsCheck const r = checked(tri, with(c));
        check(!r.Ok() && r.fan > 0, "mutant: a corner 0 whose fan has a triangle without area is refused (" +
                                        r.first + ")");
    }
    {
        Stage s = good;
        for (auto& [name, value] : s.params)
            if (name == "cornerCap")
                value = 6;
        PolygonsCheck const r = checked(tri, s);
        check(!r.Ok() && r.cap > 0, "mutant: more corners than the cap is refused (" + r.first + ")");
    }
    {
        std::vector<std::uint32_t> c = corners;
        auto const a = std::find(c.begin(), c.end(), h.P(20, 0));
        auto const b = std::find(c.begin(), c.end(), h.P(40, 0));
        std::iter_swap(a, b);
        PolygonsCheck const r = checked(tri, with(c));
        check(!r.Ok() && r.turns > 0, "mutant: a fold-back is refused (" + r.first + ")");
    }
    {
        std::vector<std::uint32_t> c = corners;
        c.erase(std::find(c.begin(), c.end(), h.P(40, 10)));
        PolygonsCheck const r = checked(tri, with(c));
        check(!r.Ok() && r.cover + r.missingSegments > 0,
              "mutant: a dropped border point is refused (" + r.first + ")");
    }
    {
        Stage s = good;
        s.points[h.P(40, 10) * 3ull] += 0.01f;
        PolygonsCheck const r = checked(tri, s);
        check(!r.Ok() && r.structure > 0, "mutant: a moved point is refused (" + r.first + ")");
    }
    {
        Stage s = good;
        s.points.insert(s.points.end(), { s.points[0], s.points[1] + 0.5f, s.points[2] });
        s.flags.push_back(0);
        PolygonsCheck const r = checked(tri, s);
        check(!r.Ok() && (r.structure > 0 || r.unusedPoints > 0), "mutant: an added point is refused (" + r.first +
                                                                      ")");
    }
    {
        // two pieces on one border merged into one polygon of the first
        Hand two(o, C013);
        two.piece({ rect(0, 0, 20, 20) });
        two.piece({ rect(20, 0, 40, 20) });
        FloorHeights const fl2 = floorOf(two, flat);
        Stage tri2;
        if (trianglesOf("mutants, two pieces", two.st, fl2, tol, tri2))
        {
            Merged const m2 = merged("mutants, two pieces", tri2, fl2, 0);
            Stage s = m2.r.stage;
            s.polys.assign(1, { 0, { two.P(0, 0), two.P(20, 0), two.P(40, 0), two.P(40, 20), two.P(20, 20),
                                     two.P(0, 20) } });
            PolygonsCheck const r = checked(tri2, s);
            check(!r.Ok() && r.cover + r.missingSegments > 0, "mutant: a merge across a border is refused (" +
                                                                  r.first + ")");
        }
    }
    {
        // a room with a pillar as one polygon over the pillar's hole
        Hand room(o, C013);
        room.piece({ rect(0, 0, 40, 30), rect(15, 10, 25, 20, true) });
        FloorHeights const flr = floorOf(room, flat);
        Stage trir;
        if (trianglesOf("mutants, a room with a pillar", room.st, flr, tol, trir))
        {
            Merged const mr = merged("mutants, a room with a pillar", trir, flr, 0);
            Stage s = mr.r.stage;
            s.polys.assign(1, { 0, room.st.pieces[0].loops[0] });
            PolygonsCheck const r = checked(trir, s);
            check(!r.Ok() && r.cover + r.missingSegments > 0 && r.areaFaults > 0,
                  "mutant: a polygon over a hole is refused (" + r.first + ")");
        }
    }
    {
        // the bent square from a corner off the bend: the fan leaves the floor
        Hand b(o, C013);
        b.piece({ rect(0, 0, 20, 20) });
        FloorHeights const flb = floorOf(
            b, [](std::size_t, double u, double v) { return BASE + 24.0 * std::max(0.0, (u + v) / 20.0 - 1.0); });
        Stage trib;
        if (trianglesOf("mutants, a bent square", b.st, flb, tol, trib))
        {
            Merged const mb = merged("mutants, a bent square", trib, flb, 0);
            if (mb.ok && mb.r.stage.polys.size() == 1)
            {
                Stage s = mb.r.stage;
                std::vector<std::uint32_t>& c = s.polys[0].corners;
                std::rotate(c.begin(), std::find(c.begin(), c.end(), b.P(0, 0)), c.end());
                FloorCheck const f = MeshPolygons::checkPolygonFloor(s, flb, tol);
                check(checked(trib, s).Ok() && !f.Ok() && f.over > 0,
                      "mutant: a corner 0 whose fan leaves the floor is refused by the floor rule (" + f.first + ")");
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Real tiles

bool realTile(std::string const& dir, std::string const& name, double tolerance, int onlyCap)
{
    Stage tri;
    FloorHeights fl;
    std::string error;
    if (!MeshStage::readFile(dir + "/" + name + ".mstage", tri, error) ||
        !MeshStage::readFloorFile(dir + "/../borders/" + name + ".mfloor", fl, error))
    {
        std::cout << name << ": " << error << "\n";
        return false;
    }
    bool good = true;
    std::cout << name << ": " << tri.flags.size() << " points, " << tri.pieces.size() << " pieces, "
              << tri.triPiece.size() << " triangles\n";
    for (int const cap : CAPS)
    {
        if (onlyCap >= 0 && cap != onlyCap)
            continue;
        PolygonsParams pp;
        pp.cornerCap = cap;
        pp.heightTolerance = tolerance;
        PolygonsResult r;
        double const t0 = seconds();
        bool const ok = MeshPolygons::mergePolygons(tri, fl, pp, r, error);
        double const t1 = seconds();
        std::vector<std::uint8_t> bytes;
        std::string werror;
        bool const written = ok && MeshStage::serialize(r.stage, bytes, werror);
        bool const fine = ok && written && r.check.Ok() && r.floor.Ok();
        good = good && fine;
        std::cout << "  cap " << cap << ": "
                  << (fine ? "ok" : ok ? "CHECK FAILS " + werror + r.check.first + r.floor.first : "FAILS " + error)
                  << ", " << r.report.polygons << " polygons, " << t1 - t0 << " s; floor " << brief(r.floor) << "; "
                  << r.report.Json() << "\n";
    }
    return good;
}
}

int main(int argc, char** argv)
{
    std::uint64_t seed =
        static_cast<std::uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count()) % 1000000007ull;
    int scenes = 30;
    double tolerance = 0.0;
    int onlyCap = -1;
    for (int k = 1; k < argc; ++k)
    {
        std::string const arg = argv[k];
        if (arg == "--seed" && k + 1 < argc)
            seed = std::strtoull(argv[++k], nullptr, 10);
        else if (arg == "--scenes" && k + 1 < argc)
            scenes = std::atoi(argv[++k]);
        else if (arg == "--tolerance" && k + 1 < argc)
            tolerance = std::atof(argv[++k]);
        else if (arg == "--cap" && k + 1 < argc)
            onlyCap = std::atoi(argv[++k]);
        else if (arg == "--tile" && k + 2 < argc)
            return realTile(argv[k + 1], argv[k + 2], tolerance, onlyCap) ? 0 : 1;
        else if (arg == "--set" && k + 1 < argc)
        {
            std::vector<std::string> names;
            for (auto const& entry : std::filesystem::directory_iterator(argv[k + 1]))
                if (entry.path().extension() == ".mstage")
                    names.push_back(entry.path().stem().string());
            std::sort(names.begin(), names.end());
            int bad = 0;
            double const t0 = seconds();
            for (std::string const& name : names)
                bad += realTile(argv[k + 1], name, tolerance, onlyCap) ? 0 : 1;
            std::cout << "set: " << names.size() << " tiles, " << bad << " failed, " << seconds() - t0 << " s\n";
            return bad ? 1 : 0;
        }
    }
    std::cout << "seed " << seed << "\n";
    Totals t;
    polygonRules();
    handScenes(t);
    mutants();
    randomScenes(seed, scenes, t);
    std::cout << "scenes: " << t.scenes << " merged without a cap, " << t.triangles << " triangles became "
              << t.polygons << " polygons; joins refused for no corner 0 " << t.noStart << ", for the floor "
              << t.floor << "; corner 0 moved " << t.otherStarts << " times; straight corners " << t.straight << "\n";
    check(t.noStart > 0 && t.floor > 0 && t.otherStarts > 0 && t.straight > 0 && t.polygons < t.triangles,
          "the scenes reach every case (no corner 0, the floor, corner 0 moved, straight corners)");
    std::cout << "mesh-polygons: " << passed << " passed, " << failed << " failed\n";
    return failed ? 1 : 0;
}
