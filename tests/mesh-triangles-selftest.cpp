/*
 * Copyright (C) 2016+     AzerothCore <www.azerothcore.org>, released under GNU
 * GPL v2 license, you may redistribute it and/or modify it under version 2 of
 * the License, or (at your option), any later version.
 */

// Offline selftest of stage 3 of the staged mesh build, triangles
// (src/tools/mmaps_generator/MeshTriangles.h; pathing PA123a: the constrained
// triangulation and its cover check; PA123b: the floor fit and its check).
// Written before the stage. It builds its own input:
//   1. the exact turn (orient2d) against near-straight triples whose sign is
//      known by construction, and against integers;
//   2. hand-made loops, each at three places of the map (Elwynn with world y
//      from 0; across 8192 and 16384, where float32 changes its spacing; from
//      the map's origin) and at both cell sizes: lone half cells, points in a
//      line, slanted lines of cell corners (float32 rounds them off the line),
//      a point passed twice, four times, a pinch that closes a region off, a
//      chain of pinches, holes one cell apart, a long segment through a
//      thousand edges, a spike, two pieces on one border, pieces over each
//      other that cross in plan;
//   3. what is refused by name, with the piece: two points at one place, a
//      point on a segment, crossing segments, a segment twice, a loop wound
//      the wrong way, a hole outside its loop;
//   4. random scenes from a logged seed: floor tables through MeshBorders (every
//      cell corner a point: lines, circles of four, pinches) and through
//      MeshPoints (the real input), and polygons with holes at random places;
//      each triangulated twice to the same bytes;
//   5. the mesh the floor fit works on: points put in and edges flipped at
//      random, still an exact cover;
//   6. a mutant per check, caught by it;
//   7. the floor fit, each scene with its heights file: a ridge that is an
//      edge, a ridge that needs a flip, a pyramid, a stair between two flats (no
//      inner point, its foot and its top are edges) made by hand, made by stages
//      1 and 2, and with border points that trap single flips; noise above the
//      tolerance; two floors over one another; slanted borders through cell
//      centres at the three places of the map; the three tolerances; random
//      scenes with their floors. For each every judged place is within the
//      tolerance by the floor check and by a count of the test's own, the same
//      input gives the same bytes, and the surface mutants are caught.
// For each: the stage is a file the reader takes, the cover check passes (areas
// sum to the piece's, no triangle crosses a border), and for small scenes an
// oracle of its own (every triangle's middle inside its piece, the areas' sum).
// Options: --seed N, --scenes N, --big CELLS (times a large scene), --tile DIR
// MMMXXYY and --set DIR (triangulate points stage files and check them; with
// the heights file in DIR/../borders the floor fit runs, --tolerance YD and
// --look N set its parameters, --no-fit leaves it out), --fit-big CELLS (times
// stages 1 to 3 on a large scene), --traps N (stairs with random border
// points: how often single flips and pairs find the foot and the top).

#include "MeshBorders.h"
#include "MeshPoints.h"
#include "MeshStage.h"
#include "MeshTriangles.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <functional>
#include <iostream>
#include <map>
#include <set>
#include <string>
#include <tuple>
#include <vector>

using namespace MMAP;
using MeshStage::FloorHeights;
using MeshStage::Stage;
using MeshTriangles::FloorCheck;
using MeshTriangles::PieceMesh;
using MeshTriangles::Place;
using MeshTriangles::TrianglesCheck;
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
constexpr std::uint8_t WATER = 8;
constexpr int BASE = 1000; // the scenes' floor height in cells

double seconds()
{
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

// ---------------------------------------------------------------------------
// Floor tables, as the points selftest makes them (stage 1 and 2 build the input)

struct Floor
{
    int h;
    std::uint8_t area;
};

using Floors = std::function<void(int u, int v, std::vector<Floor>&)>;

struct Scene
{
    double cell = C013;
    double cellHeight = C013;
    int climb = 8;
    std::int64_t x0 = 600;
    std::int64_t y0 = 600;
    int cells = 0;
    int apron = 0;
    int margin = 10;
    Floors floors;
};

Scene sceneOf(double cell, int inner, Floors f)
{
    Scene s;
    s.cell = cell;
    s.cells = inner + 20;
    s.floors = std::move(f);
    return s;
}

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
    f.cellHeight = s.cellHeight;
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
    MeshBorders::BorderCheck const bc = MeshBorders::checkBorders(f, bp, b, in.heights);
    if (!bc.Ok())
    {
        in.error = "stage 1's check: " + bc.first;
        return in;
    }
    in.stage = b.stage;
    in.stage.params.push_back({ "walkableHeight", std::ceil(1.6 / s.cellHeight - 1e-9) });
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
    double const ca = rng.range(-1, 1);
    double const cb = rng.range(-1, 1);
    double const cc = rng.range(-n / 2.0, n / 2.0);
    bool const cliff = rng.below(2) == 0;
    bool const deck = rng.below(2) == 0;
    double const du0 = rng.range(0, n / 2.0);
    double const dv0 = rng.range(0, n / 2.0);
    double const dw = rng.range(3, n / 2.0);
    bool const rim = rng.below(3) == 0;
    return [=](int u, int v, std::vector<Floor>& out)
    {
        if (u < (rim ? -20 : 0) || v < (rim ? -20 : 0) || u >= n + (rim ? 20 : 0) || v >= n + (rim ? 20 : 0))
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
        int h = BASE + static_cast<int>(amp * std::sin(u * f1 + p1) * std::cos(v * f2));
        if (cliff && ca * u + cb * v > cc)
            h += 14;
        if (kind)
            out.push_back({ h, static_cast<std::uint8_t>(kind) });
        if (deck && u >= du0 && u < du0 + dw && v >= dv0 && v < dv0 + 8)
            out.push_back({ h + 40, GROUND });
    };
}

// ---------------------------------------------------------------------------
// Hand-made stages

struct Origin
{
    char const* name;
    int tileX;
    int tileY;
    int offX; // 0.13 yd cells from the tile's low corner to the scene's cell 0 (twice as many at 0.067 yd)
    int offY;
    int room; // 0.13 yd cells a scene may be long along x
};

Origin const ORIGINS[] = { { "Elwynn, y from 0", 48, 31, 5, 0, 3900 },
                           { "across 8192 and 16384", 16, 1, 1420, 2860, 1000 },
                           { "from the map's origin", 31, 31, 0, 0, 3900 } };

using Loop = std::vector<std::pair<double, double>>; // cell places (u along world x, v along world y)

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

    // a new point at a cell place, whatever is there already
    std::uint32_t fresh(double u, double v, int level = 0)
    {
        st.points.push_back(static_cast<float>((static_cast<double>(kx) + u) * cell));
        st.points.push_back(static_cast<float>((static_cast<double>(ky) + v) * cell));
        st.points.push_back(static_cast<float>(level * 2.5));
        st.flags.push_back(0);
        uv.push_back({ u, v });
        return static_cast<std::uint32_t>(st.flags.size() - 1);
    }

    // the point of a level at a cell place
    std::uint32_t P(double u, double v, int level = 0)
    {
        auto const key = std::make_tuple(std::llround(u * 8), std::llround(v * 8), level);
        auto const it = at.find(key);
        if (it != at.end())
            return it->second;
        std::uint32_t const i = fresh(u, v, level);
        at[key] = i;
        return i;
    }

    void piece(std::vector<Loop> const& loops, int level = 0, std::uint32_t area = GROUND)
    {
        MeshStage::Piece pc;
        pc.area = area;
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

// ---------------------------------------------------------------------------
// What every scene is held to

double cross(double ax, double ay, double bx, double by, double cx, double cy)
{
    return (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
}

// The selftest's own view of a small result: every triangle's middle lies inside its piece by the crossing rule,
// and the triangles' areas sum to the loops'
void oracle(std::string const& name, Stage const& in, Stage const& out)
{
    std::size_t segments = 0;
    for (MeshStage::Piece const& pc : in.pieces)
        for (auto const& l : pc.loops)
            segments += l.size();
    if (out.triPiece.size() * segments > 20000000ull)
        return;
    auto X = [&](std::uint32_t i) { return static_cast<double>(out.points[i * 3ull]); };
    auto Y = [&](std::uint32_t i) { return static_cast<double>(out.points[i * 3ull + 1]); };
    std::vector<double> triArea(in.pieces.size(), 0.0);
    std::uint64_t outside = 0;
    for (std::size_t k = 0; k < out.triPiece.size(); ++k)
    {
        std::uint32_t const a = out.tris[k * 3];
        std::uint32_t const b = out.tris[k * 3 + 1];
        std::uint32_t const c = out.tris[k * 3 + 2];
        std::uint32_t const p = out.triPiece[k];
        triArea[p] += cross(X(a), Y(a), X(b), Y(b), X(c), Y(c));
        double const mx = (X(a) + X(b) + X(c)) / 3.0;
        double const my = (Y(a) + Y(b) + Y(c)) / 3.0;
        bool inside = false;
        for (auto const& l : in.pieces[p].loops)
        {
            for (std::size_t s = 0; s < l.size(); ++s)
            {
                std::uint32_t const i = l[s];
                std::uint32_t const j = l[(s + 1) % l.size()];
                if ((Y(i) > my) != (Y(j) > my) && mx < X(i) + (my - Y(i)) / (Y(j) - Y(i)) * (X(j) - X(i)))
                    inside = !inside;
            }
        }
        outside += inside ? 0 : 1;
    }
    check(outside == 0, name + ": every triangle's middle lies inside its piece (" + std::to_string(outside) + " not)");
    std::uint64_t areas = 0;
    for (std::size_t p = 0; p < in.pieces.size(); ++p)
    {
        double loopArea = 0.0;
        double const ox = X(in.pieces[p].loops[0][0]);
        double const oy = Y(in.pieces[p].loops[0][0]);
        for (auto const& l : in.pieces[p].loops)
            for (std::size_t s = 0; s < l.size(); ++s)
                loopArea += cross(ox, oy, X(l[s]), Y(l[s]), X(l[(s + 1) % l.size()]), Y(l[(s + 1) % l.size()]));
        areas += std::fabs(loopArea - triArea[p]) > 1e-7 * std::fabs(loopArea) + 1e-9 ? 1 : 0;
    }
    check(areas == 0, name + ": the triangles' areas sum to the piece's (" + std::to_string(areas) + " pieces not)");
}

struct Run
{
    bool ok = false;
    std::string error;
    TrianglesResult r;
};

Run triangles(std::string const& name, Stage const& st, long long expect = -1)
{
    Run run;
    run.ok = MeshTriangles::triangulate(st, run.r, run.error);
    check(run.ok, name + ": the stage is triangulated (" + run.error + ")");
    if (!run.ok)
        return run;
    check(run.r.check.Ok(), name + ": the cover check passes (" + run.r.check.Json() + ")");
    std::vector<std::uint8_t> bytes;
    Stage back;
    std::string error;
    bool const round = MeshStage::serialize(run.r.stage, bytes, error) &&
                       MeshStage::parse(bytes.data(), bytes.size(), back, error);
    check(round, name + ": the triangles stage is a file the reader takes (" + error + ")");
    check(run.r.stage.stage == "triangles" && run.r.stage.pieces.size() == st.pieces.size() &&
              run.r.stage.points == st.points && run.r.stage.flags == st.flags,
          name + ": the stage keeps the points and pieces");
    if (expect >= 0)
        check(static_cast<long long>(run.r.stage.triPiece.size()) == expect,
              name + ": " + std::to_string(expect) + " triangles (" + std::to_string(run.r.stage.triPiece.size()) +
                  ")");
    oracle(name, st, run.r.stage);
    return run;
}

void refused(std::string const& name, Stage const& st, std::string const& word)
{
    TrianglesResult r;
    std::string error;
    bool const ok = MeshTriangles::triangulate(st, r, error);
    check(!ok && error.find(word) != std::string::npos && error.find("piece 0") != std::string::npos,
          name + ": refused by name (\"" + word + "\"), with the piece (" + (ok ? "taken" : error) + ")");
}

// ---------------------------------------------------------------------------
// 1. The exact turn

void turns()
{
    // p, p + d, p + 2 d + (0, e): the turn is the sign of d.x * e, whatever p. All values are float32 exactly.
    struct Case
    {
        float px, py, dx, dy, e;
    };
    Case const cases[] = {
        { -9000.0f, 0.0f, 0.125f, 9.5367431640625e-07f, 9.094947017729282e-13f }, // 2^-20, 2^-40
        { 16384.0f, 0.0f, 0.001953125f, 9.5367431640625e-07f, 9.094947017729282e-13f },
        { 8192.0f, 0.25f, 0.0009765625f, 0.25f, 5.9604644775390625e-08f }, // 2^-24 at 0.75
        { -4096.0f, 100.0f, 3.0f, 0.5f, 7.62939453125e-06f },               // 2^-17 at 101
        { 0.0f, 0.0f, 1.0f, 1.0f, 2.384185791015625e-07f },
    };
    int wrong = 0;
    int plainFails = 0;
    for (Case const& c : cases)
    {
        for (int sign = -1; sign <= 1; ++sign)
        {
            float const a[2] = { c.px, c.py };
            float const b[2] = { c.px + c.dx, c.py + c.dy };
            float const cc[2] = { c.px + 2 * c.dx, c.py + 2 * c.dy + static_cast<float>(sign) * c.e };
            double const exact = static_cast<double>(c.py) + 2 * static_cast<double>(c.dy) +
                                 sign * static_cast<double>(c.e);
            bool const held = static_cast<double>(cc[1]) == exact;
            check(held, "turn case: its values are float32");
            wrong += MeshTriangles::orient2d(a, b, cc) != sign ? 1 : 0;
            wrong += MeshTriangles::orient2d(b, cc, a) != sign ? 1 : 0;
            wrong += MeshTriangles::orient2d(cc, a, b) != sign ? 1 : 0;
            wrong += MeshTriangles::orient2d(b, a, cc) != -sign ? 1 : 0;
            std::vector<float> const pts = { a[0], a[1], 0, b[0], b[1], 0, cc[0], cc[1], 0 };
            double const plain = MeshTriangles::storedArea2(pts, 0, 1, 2);
            plainFails += (plain > 0 ? 1 : plain < 0 ? -1 : 0) != sign ? 1 : 0;
        }
    }
    check(wrong == 0, "the turn is exact on near-straight float32 triples (" + std::to_string(wrong) + " wrong)");
    // the stage file's formula (doubles on absolute coordinates) is not exact, but it holds on these: three float32
    // points of one tile leave it a margin, which is why triangulate only guards against it
    check(plainFails == 0, "the stage file's area formula agrees on these triples (" + std::to_string(plainFails) +
                               " not)");
    // random triples of small integers times a power of two: 64-bit integers are exact
    Rng rng(7);
    int bad = 0;
    for (int k = 0; k < 200000; ++k)
    {
        long long v[6];
        float f[6];
        for (int i = 0; i < 6; ++i)
        {
            v[i] = rng.below(41) - 20 + (rng.below(4) == 0 ? (rng.below(2001) - 1000) * 1024ll : 0);
            f[i] = static_cast<float>(v[i]) * 0.0078125f;
        }
        if (rng.below(3) == 0) // on one line
        {
            v[4] = v[0] + 3 * (v[2] - v[0]);
            v[5] = v[1] + 3 * (v[3] - v[1]);
            f[4] = static_cast<float>(v[4]) * 0.0078125f;
            f[5] = static_cast<float>(v[5]) * 0.0078125f;
        }
        long long const det = (v[2] - v[0]) * (v[5] - v[1]) - (v[3] - v[1]) * (v[4] - v[0]);
        int const want = det > 0 ? 1 : det < 0 ? -1 : 0;
        bad += MeshTriangles::orient2d(f, f + 2, f + 4) != want ? 1 : 0;
    }
    check(bad == 0, "the turn agrees with integers on 200000 triples (" + std::to_string(bad) + " wrong)");
}

// ---------------------------------------------------------------------------
// 2. Hand-made loops

Loop chainOfSquares(int k)
{
    Loop l;
    for (int i = 0; i < k; ++i)
    {
        l.push_back({ 4.0 * i, 4.0 * i });
        l.push_back({ 4.0 * i + 4, 4.0 * i });
    }
    l.push_back({ 4.0 * k, 4.0 * k });
    for (int i = k - 1; i >= 0; --i)
    {
        l.push_back({ 4.0 * i, 4.0 * i + 4 });
        if (i > 0)
            l.push_back({ 4.0 * i, 4.0 * i });
    }
    return l;
}

// a long hole with two long segments between rows of small holes: the segments are no edges of the triangulation
// of the points alone
void corridor(Hand& h, int n)
{
    std::vector<Loop> loops;
    loops.push_back(rect(0, 0, 2.0 * n + 4, 12));
    loops.push_back(rect(1, 5, 2.0 * n + 3, 7, true));
    for (int i = 0; i < n; ++i)
    {
        loops.push_back(rect(2.0 + 2 * i, 8, 3.0 + 2 * i, 9, true));
        loops.push_back(i % 2 ? rect(2.0 + 2 * i, 3, 3.0 + 2 * i, 4, true)
                              : Loop{ { 2.0 + 2 * i, 3 }, { 2.0 + 2 * i, 4 }, { 3.0 + 2 * i, 3 } });
    }
    h.piece(loops);
}

void handScenes()
{
    for (Origin const& o : ORIGINS)
    {
        for (double const cell : { C013, C0067 })
        {
            std::string const at = std::string(" (") + o.name + ", cell " + (cell == C013 ? "0.13" : "0.067") + ")";
            {
                Hand h(o, cell);
                h.piece({ { { 0, 0 }, { 1, 0 }, { 0, 1 } } });
                h.piece({ { { 3, 3 }, { 4, 4 }, { 3, 4 } } });
                h.piece({ { { 6, 0 }, { 7, 0 }, { 7, 1 }, { 6, 1 } } });
                triangles("lone cells" + at, h.st, 4);
            }
            {
                // every cell corner along two long sides: points in a line, four on a circle everywhere
                Hand h(o, cell);
                Loop l;
                for (int u = 0; u <= 60; ++u)
                    l.push_back({ static_cast<double>(u), 0 });
                for (int u = 60; u >= 0; --u)
                    l.push_back({ static_cast<double>(u), 3 });
                h.piece({ l });
                Loop one;
                for (int u = 0; u <= 40; ++u)
                    one.push_back({ static_cast<double>(u), 10 });
                one.push_back({ 20, 14 });
                h.piece({ one });
                triangles("points in a line" + at, h.st, 120 + 40);
            }
            {
                // slanted sides through cell corners: float32 puts them a little off their line, to either side
                Hand h(o, cell);
                Loop l;
                int const n = 40;
                for (int i = 0; i <= n; ++i)
                    l.push_back({ 3.0 * i, static_cast<double>(i) });
                for (int i = 1; i <= n; ++i)
                    l.push_back({ 3.0 * n - 2.0 * i, n + 7.0 * i });
                for (int i = n - 1; i >= 1; --i)
                    l.push_back({ 1.0 * i, 8.0 * i });
                h.piece({ l });
                triangles("slanted lines of cell corners" + at, h.st, 3 * n - 2);
            }
            {
                // thin triangles of one cell's area over a long base: valid stages only where float32 keeps them
                // wound; either way nothing but a triangle or a refusal by name
                int kept = 0;
                for (int k = 2; k <= 300; k += 7)
                {
                    Hand h(o, cell);
                    h.piece({ { { 0, 0 }, { 2.0 * k + 1, 2 }, { static_cast<double>(k), 1 } } });
                    std::vector<std::uint8_t> bytes;
                    std::string error;
                    TrianglesResult r;
                    bool const valid = MeshStage::serialize(h.st, bytes, error);
                    bool const ok = MeshTriangles::triangulate(h.st, r, error);
                    kept += valid ? 1 : 0;
                    check(valid ? ok && r.check.Ok() && r.stage.triPiece.size() == 1
                                : !ok && error.find("piece 0") != std::string::npos,
                          "thin triangle " + std::to_string(k) + at + ": one triangle, or refused where float32 " +
                              "turned it (" + error + ")");
                }
                std::cout << "thin triangles" << at << ": " << kept << " of 43 keep their winding in float32\n";
            }
            {
                Hand h(o, cell);
                h.piece({ { { 0, 0 }, { 4, 0 }, { 4, 4 }, { 8, 4 }, { 8, 8 }, { 4, 8 }, { 4, 4 }, { 0, 4 } } });
                triangles("a point passed twice" + at, h.st, 4);
            }
            {
                Hand h(o, cell);
                h.piece({ { { 10, 10 }, { 14, 9 }, { 14, 11 }, { 10, 10 }, { 11, 14 }, { 9, 14 },
                            { 10, 10 }, { 6, 11 }, { 6, 9 }, { 10, 10 }, { 9, 6 }, { 11, 6 } } });
                triangles("a point passed four times" + at, h.st, 4);
            }
            {
                // the hole reaches the outer loop at a point: one loop, and the region it closes off is no floor
                Hand h(o, cell);
                h.piece({ { { 0, 0 }, { 5, 0 }, { 3, 4 }, { 7, 4 }, { 5, 0 }, { 10, 0 }, { 10, 10 }, { 0, 10 } } });
                Run const r = triangles("a pinch that closes a region off" + at, h.st, 6);
                bool crossed = false;
                for (std::size_t k = 0; r.ok && k < r.r.stage.triPiece.size(); ++k)
                {
                    std::uint32_t const* t = &r.r.stage.tris[k * 3];
                    std::uint32_t const hole[3] = { h.P(5, 0), h.P(3, 4), h.P(7, 4) };
                    crossed = crossed ||
                              (std::count(hole, hole + 3, t[0]) + std::count(hole, hole + 3, t[1]) +
                                   std::count(hole, hole + 3, t[2]) == 3);
                }
                check(!crossed, "a pinch that closes a region off" + at + ": the closed region holds no triangle");
            }
            {
                Hand h(o, cell);
                h.piece({ chainOfSquares(30) });
                triangles("a chain of pinches" + at, h.st, 60);
            }
            {
                // one-cell holes one cell apart and one cell from the outer loop, half cells among them
                Hand h(o, cell);
                std::vector<Loop> loops = { rect(0, 0, 21, 21) };
                for (int i = 0; i < 10; ++i)
                    for (int j = 0; j < 10; ++j)
                    {
                        double const u = 1.0 + 2 * i;
                        double const v = 1.0 + 2 * j;
                        if ((i + j) % 3 == 0)
                            loops.push_back({ { u, v }, { u, v + 1 }, { u + 1, v } });
                        else
                            loops.push_back(rect(u, v, u + 1, v + 1, true));
                    }
                h.piece(loops);
                long long points = 0;
                for (Loop const& l : loops)
                    points += static_cast<long long>(l.size());
                triangles("holes one cell apart" + at, h.st, points + 2 * 100 - 2);
            }
            {
                Hand h(o, cell);
                int const n = std::min(1500, (cell == C013 ? o.room : o.room * 2) / 2 - 4);
                corridor(h, n);
                Run const r = triangles("a long segment through " + std::to_string(n) + " edges" + at, h.st,
                                        4 + 4 + 4 * n + 3 * ((n + 1) / 2) + 4 * (n / 2) + 2 * (2 * n + 1) - 2);
                check(r.ok && r.r.report.mesh.longestCorridor >= static_cast<std::uint64_t>(n),
                      "a long segment" + at + ": it crossed " + std::to_string(r.r.report.mesh.longestCorridor) +
                          " triangles");
            }
            {
                // the loop runs to a point inside and back the same way: floor on both sides of the spike
                Hand h(o, cell);
                h.piece({ { { 0, 0 }, { 6, 0 }, { 6, 6 }, { 3, 6 }, { 3, 3 }, { 3, 6 }, { 0, 6 } } });
                Run const r = triangles("a spike" + at, h.st, 5);
                check(r.ok && r.r.report.mesh.spikes == 1, "a spike" + at + ": counted");
            }
            {
                // a lake in the ground: both pieces use the shore's points
                Hand h(o, cell);
                Loop shore;
                for (int k = 0; k < 24; ++k)
                    shore.push_back({ 20 + std::round(8 * std::cos(k * PI / 12)),
                                      20 + std::round(8 * std::sin(k * PI / 12)) });
                Loop hole = shore;
                std::reverse(hole.begin(), hole.end());
                h.piece({ rect(0, 0, 40, 40), hole });
                h.piece({ shore }, 0, WATER);
                Run const r = triangles("two pieces on one border" + at, h.st, (4 + 24 + 2 - 2) + (24 - 2));
                check(r.ok && h.st.points.size() == 28 * 3, "two pieces on one border" + at + ": 28 points");
            }
            {
                // floors over each other: their borders cross in plan, and two of their points share a place
                Hand h(o, cell);
                h.piece({ rect(0, 2, 10, 4) }, 0);
                h.piece({ rect(4, 0, 6, 10) }, 1);
                h.piece({ rect(0, 2, 10, 4) }, 2);
                triangles("pieces over each other" + at, h.st, 6);
            }
        }
    }
}

// ---------------------------------------------------------------------------
// 3. Refusals

void refusals()
{
    Origin const& o = ORIGINS[0];
    {
        Hand h(o, C013);
        h.piece({ rect(0, 0, 10, 10), { { 5, 5 }, { 5, 7 }, { 7, 5 } } });
        h.st.pieces[0].loops.push_back({ h.fresh(7, 5), h.P(8, 7), h.P(9, 5) });
        refused("two points of a piece at one place", h.st, "one place");
    }
    {
        Hand h(o, C013);
        h.piece({ rect(0, 0, 10, 10), { { 5, 0.5 }, { 3, 4 }, { 7, 4 } } });
        // the hole's low point moved onto the outer loop's segment
        h.st.points[h.P(5, 0.5) * 3ull + 1] = h.st.points[h.P(0, 0) * 3ull + 1];
        refused("a point on a segment", h.st, "on the border segment");
    }
    {
        Hand h(o, C013);
        h.piece({ rect(0, 0, 10, 10), { { 5, 5 }, { 5, 15 }, { 8, 5 } } });
        refused("crossing segments", h.st, "cross");
    }
    {
        Hand h(o, C013);
        h.piece({ rect(0, 0, 10, 10), rect(0, 0, 10, 10) });
        refused("a segment twice", h.st, "twice");
    }
    {
        Hand h(o, C013);
        h.piece({ rect(0, 0, 10, 10, true) });
        refused("a loop wound the wrong way", h.st, "wrong way");
    }
    {
        Hand h(o, C013);
        h.piece({ rect(0, 0, 10, 10), rect(20, 0, 24, 4, true) });
        refused("a hole outside its loop", h.st, "wrong way");
    }
    {
        Hand h(o, C013);
        h.piece({ { { 0, 0 }, { 10, 0 }, { 10, 10 }, { 0, 10 }, { 0, 5 }, { -4, 5 }, { 0, 5 }, { 0, 2 } } });
        refused("a spike outside the piece", h.st, "outside");
    }
}

// ---------------------------------------------------------------------------
// 4. Random scenes

std::uint64_t pinchedLoops(Stage const& st)
{
    std::uint64_t n = 0;
    std::vector<std::uint32_t> sorted;
    for (MeshStage::Piece const& pc : st.pieces)
    {
        for (auto const& l : pc.loops)
        {
            sorted = l;
            std::sort(sorted.begin(), sorted.end());
            n += std::adjacent_find(sorted.begin(), sorted.end()) != sorted.end() ? 1 : 0;
        }
    }
    return n;
}

// a star-shaped loop of n points round a centre, at random radii
void star(Hand& h, std::vector<std::uint32_t>& loop, Rng& rng, double cu, double cv, double r0, double r1, int n,
          bool hole)
{
    for (int i = 0; i < n; ++i)
    {
        double const a = (i + rng.range(0.3, 0.7)) * 2 * PI / n; // no gap of half a turn: the centre is inside
        double const r = rng.range(r0, r1);
        loop.push_back(h.fresh(cu + r * std::cos(a), cv + r * std::sin(a)));
    }
    if (hole)
        std::reverse(loop.begin(), loop.end());
}

Stage starScene(Rng& rng, long long& expect)
{
    Origin const& o = ORIGINS[rng.below(3)];
    Hand h(o, C013);
    MeshStage::Piece pc;
    pc.area = GROUND;
    pc.loops.emplace_back();
    double const cu = 420;
    double const cv = 420;
    star(h, pc.loops.back(), rng, cu, cv, 250, 400, 12 + rng.below(rng.below(4) ? 60 : 600), false);
    int holes = 0;
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j)
        {
            if (rng.below(5) < 2)
                continue;
            pc.loops.emplace_back();
            star(h, pc.loops.back(), rng, cu - 120 + 80 * i, cv - 120 + 80 * j, 4, 36, 3 + rng.below(40), true);
            ++holes;
        }
    h.st.pieces.push_back(std::move(pc));
    expect = static_cast<long long>(h.st.flags.size()) + 2 * holes - 2;
    return h.st;
}

void twice(std::string const& name, Stage const& st, Run const& first)
{
    TrianglesResult again;
    std::string error;
    std::vector<std::uint8_t> a;
    std::vector<std::uint8_t> b;
    bool const ok = first.ok && MeshTriangles::triangulate(st, again, error) &&
                    MeshStage::serialize(first.r.stage, a, error) && MeshStage::serialize(again.stage, b, error);
    check(ok && a == b, name + ": the same input gives the same bytes");
}

// 5. The mesh the floor fit works on: points put in and edges flipped at random; the result is still a cover
struct ApiCounts
{
    std::uint64_t inside = 0;
    std::uint64_t onEdge = 0;
    std::uint64_t flips = 0;
    std::uint64_t refusedBorder = 0;
    std::uint64_t refusedPoint = 0;
    std::uint64_t refusedOutside = 0;
};

void meshApi(std::string const& name, Stage const& st, Rng& rng, ApiCounts& counts)
{
    Stage out = st;
    out.stage = "triangles";
    PieceMesh mesh;
    std::string error;
    std::uint64_t wrong = 0;
    for (std::uint32_t p = 0; p < st.pieces.size(); ++p)
    {
        if (!mesh.Build(out, p, error))
        {
            check(false, name + ": the piece's mesh builds (" + error + ")");
            return;
        }
        // `sure`: the place is known to be `expect`, and the point taken or not
        auto put = [&](float x, float y, std::uint32_t hint, bool sure, Place expect, bool taken)
        {
            Place where = Place::Inside;
            std::uint32_t const before = mesh.Triangles();
            std::string why;
            bool const ok = mesh.Insert(static_cast<std::uint32_t>(out.flags.size()), x, y, hint, where, why);
            if (ok)
            {
                out.points.insert(out.points.end(), { x, y, 0.0f });
                out.flags.push_back(0);
                counts.inside += where == Place::Inside ? 1 : 0;
                counts.onEdge += where == Place::OnEdge ? 1 : 0;
                wrong += mesh.Triangles() != before + 2u || (where != Place::Inside && where != Place::OnEdge) ? 1 : 0;
            }
            else
            {
                wrong += mesh.Triangles() != before || why.empty() || where == Place::Inside ? 1 : 0;
                counts.refusedBorder += where == Place::OnEdge ? 1 : 0;
                counts.refusedPoint += where == Place::OnPoint ? 1 : 0;
                counts.refusedOutside += where == Place::Outside ? 1 : 0;
            }
            if (sure)
                wrong += ok != taken || where != expect ? 1 : 0;
        };
        std::uint32_t const tris0 = mesh.Triangles();
        for (int k = 0; k < 24; ++k)
        {
            std::uint32_t const t = static_cast<std::uint32_t>(rng.below(static_cast<int>(tris0)));
            std::uint32_t const hint = static_cast<std::uint32_t>(rng.below(static_cast<int>(mesh.Triangles())));
            float const ax = mesh.At(t, 0)[0];
            float const ay = mesh.At(t, 0)[1];
            float const bx = mesh.At(t, 1)[0];
            float const by = mesh.At(t, 1)[1];
            float const cx = mesh.At(t, 2)[0];
            float const cy = mesh.At(t, 2)[1];
            float const mx = (ax + bx) / 2;
            float const my = (ay + by) / 2;
            int const kind = rng.below(4);
            if (!mesh.Inside(t))
            {
                // the middle of a triangle beyond the piece: its corners are far apart, so it is strictly inside
                if (mesh.Point(t, 0) != MeshTriangles::FRAME_POINT && mesh.Point(t, 1) != MeshTriangles::FRAME_POINT &&
                    mesh.Point(t, 2) != MeshTriangles::FRAME_POINT && kind == 0)
                    put((ax + bx + cx) / 3, (ay + by + cy) / 3, hint, false, Place::Outside, false);
            }
            else if (kind == 0) // at a point of the mesh
                put(ax, ay, hint, true, Place::OnPoint, false);
            else if (kind == 1 && ay == by && mx != ax && mx != bx)
                // on an edge along an axis: any place between its ends is on it exactly
                put(mx, ay, hint, true, Place::OnEdge, !mesh.Border(t, 0));
            else if (kind == 1 && ax == bx && my != ay && my != by)
                put(ax, my, hint, true, Place::OnEdge, !mesh.Border(t, 0));
            else // somewhere in the triangle (float32 may put it on an edge or beyond: whatever Insert says)
            {
                double const u = rng.range(0.05, 0.9);
                double const v = rng.range(0.05, 0.95 - u);
                put(static_cast<float>(ax + u * (bx - ax) + v * (cx - ax)),
                    static_cast<float>(ay + u * (by - ay) + v * (cy - ay)), hint, false, Place::Inside, false);
            }
        }
        for (int k = 0; k < 60; ++k)
        {
            std::uint32_t const t = static_cast<std::uint32_t>(rng.below(static_cast<int>(mesh.Triangles())));
            int const e = rng.below(3);
            bool const can = mesh.CanFlip(t, e);
            wrong += can && mesh.Border(t, e) ? 1 : 0;
            wrong += mesh.Flip(t, e) != can ? 1 : 0;
            counts.flips += can && mesh.Inside(t) ? 1 : 0;
        }
        if (rng.below(2))
            mesh.Delaunay(std::vector<std::uint32_t>(mesh.Changed()));
        mesh.Emit(out.tris);
        out.triPiece.resize(out.tris.size() / 3, p);
    }
    check(wrong == 0, name + ": the mesh takes and refuses points and flips as it says (" + std::to_string(wrong) +
                          " not)");
    TrianglesCheck const c = MeshTriangles::checkCover(st, out);
    check(c.Ok(), name + ": with points put in and edges flipped, still a cover (" + c.Json() + ")");
}

void randomScenes(std::uint64_t seed, int scenes)
{
    Rng rng(seed);
    std::uint64_t pinched = 0;
    std::uint64_t tris = 0;
    std::uint64_t recovered = 0;
    ApiCounts api;
    for (int k = 0; k < scenes; ++k)
    {
        double const cell = rng.below(2) ? C013 : C0067;
        int const n = 40 + rng.below(100);
        Scene s = sceneOf(cell, n, randomFloors(rng, n));
        s.apron = rng.below(2);
        std::string const name = "random scene " + std::to_string(k) + " (seed " + std::to_string(seed) + ")";
        Input const in = bordersOf(s);
        check(in.ok, name + ": stage 1 builds the scene (" + in.error + ")");
        if (!in.ok)
            continue;
        pinched += pinchedLoops(in.stage);
        Run const raw = triangles(name + ", every cell corner", in.stage);
        twice(name + ", every cell corner", in.stage, raw);
        MeshPoints::PointsResult cut;
        MeshPoints::PointsParams pp;
        Stage const* none[4] = {};
        std::string error;
        bool const ok = MeshPoints::cutPoints(in.stage, in.heights, none, pp, cut, error);
        check(ok && cut.check.Ok(), name + ": stage 2 cuts the scene (" + error + ")");
        if (!ok)
            continue;
        Run const few = triangles(name + ", few points", cut.stage);
        twice(name + ", few points", cut.stage, few);
        if (few.ok)
        {
            tris += few.r.report.triangles;
            recovered += few.r.report.mesh.recovered + raw.r.report.mesh.recovered;
            check(MeshStage::param(few.r.stage, "heightTolerance", -1.0) == pp.heightTolerance &&
                      MeshStage::field(few.r.stage, "edges") && MeshStage::field(few.r.stage, "report") &&
                      MeshStage::field(few.r.stage, "check"),
                  name + ": the header keeps the points stage's params and edges, with a report and a check");
        }
        meshApi(name + ", every cell corner", in.stage, rng, api);
        meshApi(name + ", few points", cut.stage, rng, api);
    }
    for (int k = 0; k < scenes; ++k)
    {
        long long expect = 0;
        Stage const st = starScene(rng, expect);
        std::string const name = "random polygon " + std::to_string(k) + " (seed " + std::to_string(seed) + ")";
        Run const r = triangles(name, st, expect);
        twice(name, st, r);
        recovered += r.ok ? r.r.report.mesh.recovered : 0;
        meshApi(name, st, rng, api);
    }
    std::cout << "random scenes: " << scenes << " floor tables (" << pinched << " loops pass a point twice) and "
              << scenes << " polygons, " << tris << " triangles of few points, " << recovered
              << " segments recovered\n";
    std::cout << "mesh: " << api.inside << " points put inside, " << api.onEdge << " on a free edge, " << api.flips
              << " flips; refused " << api.refusedBorder << " on a border, " << api.refusedPoint << " at a point, "
              << api.refusedOutside << " outside\n";
    check(scenes < 10 || (api.inside > 0 && api.onEdge > 0 && api.flips > 0 && api.refusedBorder > 0 &&
                          api.refusedPoint > 0 && pinched > 0 && recovered > 0),
          "the random scenes reach every case (points inside and on an edge, flips, refusals, pinches, recovery)");
}

// ---------------------------------------------------------------------------
// 6. Mutants

void mutants()
{
    Hand h(ORIGINS[0], C013);
    h.piece({ rect(0, 0, 12, 12), rect(4, 4, 8, 8, true) });
    h.piece({ rect(20, 0, 24, 4) });
    Run const good = triangles("mutants: the scene", h.st, 8 + 2);
    if (!good.ok)
        return;
    Stage const& g = good.r.stage;
    auto verdict = [&](Stage const& m) { return MeshTriangles::checkCover(h.st, m); };
    // the triangle of piece 0 with the directed edge a -> b, and its third corner
    auto find = [&](std::uint32_t a, std::uint32_t b, std::uint32_t& c)
    {
        for (std::size_t k = 0; k < g.triPiece.size(); ++k)
            for (int e = 0; e < 3; ++e)
                if (g.triPiece[k] == 0 && g.tris[k * 3 + e] == a && g.tris[k * 3 + (e + 1) % 3] == b)
                {
                    c = g.tris[k * 3 + (e + 2) % 3];
                    return k;
                }
        return g.triPiece.size();
    };
    {
        Stage m = g;
        m.tris.resize(m.tris.size() - 3);
        m.triPiece.pop_back();
        TrianglesCheck const c = verdict(m);
        check(!c.Ok() && c.cover > 0 && c.areaFaults > 0, "mutant: a missing triangle is caught (" + c.Json() + ")");
    }
    {
        Stage m = g;
        std::swap(m.tris[1], m.tris[2]);
        TrianglesCheck const c = verdict(m);
        check(!c.Ok() && c.triangleFaults > 0 && c.writer > 0,
              "mutant: a reversed triangle is caught (" + c.Json() + ")");
    }
    {
        Stage m = g;
        m.tris.insert(m.tris.end(), { m.tris[0], m.tris[1], m.tris[2] });
        m.triPiece.push_back(m.triPiece[0]);
        TrianglesCheck const c = verdict(m);
        check(!c.Ok() && c.overlaps > 0, "mutant: a triangle twice is caught (" + c.Json() + ")");
    }
    {
        // a border edge flipped: the triangle on the hole's segment and the hole beyond it, joined the other way
        std::vector<std::uint32_t> const& hole = h.st.pieces[0].loops[1];
        bool made = false;
        for (std::size_t s = 0; s < hole.size() && !made; ++s)
        {
            std::uint32_t const a = hole[s];
            std::uint32_t const b = hole[(s + 1) % hole.size()];
            std::uint32_t c = 0;
            std::size_t const k = find(a, b, c);
            if (k == g.triPiece.size())
                continue;
            for (std::uint32_t const d : hole)
            {
                if (d == a || d == b || made)
                    continue;
                float const* const pt = g.points.data();
                if (MeshTriangles::orient2d(pt + a * 3ull, pt + d * 3ull, pt + c * 3ull) <= 0 ||
                    MeshTriangles::orient2d(pt + d * 3ull, pt + b * 3ull, pt + c * 3ull) <= 0)
                    continue;
                Stage m = g;
                m.tris[k * 3] = a;
                m.tris[k * 3 + 1] = d;
                m.tris[k * 3 + 2] = c;
                m.tris.insert(m.tris.end(), { d, b, c });
                m.triPiece.push_back(0);
                TrianglesCheck const cc = verdict(m);
                check(!cc.Ok() && cc.cover > 0 && cc.areaFaults > 0,
                      "mutant: a flipped border edge is caught (" + cc.Json() + ")");
                made = true;
            }
        }
        check(made, "mutant: a border edge to flip was found");
    }
    {
        // a point added on a border segment
        std::uint32_t const a = h.st.pieces[0].loops[0][0];
        std::uint32_t const b = h.st.pieces[0].loops[0][1];
        std::uint32_t c = 0;
        std::size_t const k = find(a, b, c);
        check(k != g.triPiece.size(), "mutant: the triangle on the first segment was found");
        if (k != g.triPiece.size())
        {
            Stage m = g;
            std::uint32_t const mid = static_cast<std::uint32_t>(m.flags.size());
            for (int i = 0; i < 3; ++i)
                m.points.push_back((m.points[a * 3ull + i] + m.points[b * 3ull + i]) / 2);
            m.flags.push_back(0);
            m.tris[k * 3] = a;
            m.tris[k * 3 + 1] = mid;
            m.tris[k * 3 + 2] = c;
            m.tris.insert(m.tris.end(), { mid, b, c });
            m.triPiece.push_back(0);
            TrianglesCheck const cc = verdict(m);
            check(!cc.Ok() && cc.cover > 0 && cc.areaFaults == 0 && cc.triangleFaults == 0,
                  "mutant: a point added on a border segment is caught, by the edges alone (" + cc.Json() + ")");
        }
    }
    {
        Stage m = g;
        m.points[0] += 0.01f;
        TrianglesCheck const c = verdict(m);
        check(!c.Ok() && c.structure > 0, "mutant: a moved point is caught (" + c.Json() + ")");
    }
    {
        Stage m = g;
        for (std::size_t k = 0; k < m.triPiece.size(); ++k)
            if (m.triPiece[k] == 1)
            {
                m.triPiece[k] = 0;
                break;
            }
        TrianglesCheck const c = verdict(m);
        check(!c.Ok() && c.cover > 0, "mutant: a triangle of the wrong piece is caught (" + c.Json() + ")");
    }
    {
        Stage m = g;
        m.points.insert(m.points.end(), { m.points[0], m.points[1], m.points[2] });
        m.flags.push_back(0);
        TrianglesCheck const c = verdict(m);
        check(!c.Ok() && c.unusedPoints > 0 && c.writer > 0,
              "mutant: a point nothing uses is caught (" + c.Json() + ")");
    }
    {
        Stage m = g;
        std::reverse(m.pieces[1].loops[0].begin(), m.pieces[1].loops[0].end());
        TrianglesCheck const c = verdict(m);
        check(!c.Ok() && c.structure > 0, "mutant: a changed loop is caught (" + c.Json() + ")");
    }
}

// ---------------------------------------------------------------------------
// Runs outside the selftest's count

void big(int cells, std::uint64_t seed)
{
    Rng rng(seed);
    Scene const s = sceneOf(C013, cells, randomFloors(rng, cells));
    Input const in = bordersOf(s);
    if (!in.ok)
    {
        std::cout << "big: stage 1 failed: " << in.error << "\n";
        return;
    }
    double const t0 = seconds();
    TrianglesResult r;
    std::string error;
    bool const ok = MeshTriangles::triangulate(in.stage, r, error);
    std::cout << "big " << cells << ": " << (ok ? "ok" : error) << ", " << in.stage.flags.size() << " points, "
              << in.stage.pieces.size() << " pieces, " << r.stage.triPiece.size() << " triangles, " << seconds() - t0
              << " s with the check; " << r.report.Json() << " " << r.check.Json() << "\n";
}

// ---------------------------------------------------------------------------
// 7. The floor fit

using FloorOf = std::function<double(std::size_t piece, double u, double v)>;

std::string brief(FloorCheck const& c)
{
    return "judged " + std::to_string(c.judged) + ", over " + std::to_string(c.over) + ", misplaced " +
           std::to_string(c.misplaced) + ", structure " + std::to_string(c.structure) + ", exempt " +
           std::to_string(c.exempt) + " (" + std::to_string(c.exemptOver) + " over, " + std::to_string(c.exemptThin) +
           " thin, max " + std::to_string(c.exemptMax) + "), uncovered " + std::to_string(c.uncovered) + ", gained " +
           std::to_string(c.gained) + ", inner points " + std::to_string(c.innerPoints) + ", near a bad border " +
           std::to_string(c.nearBadBorder) + ", max error " + std::to_string(c.error.max) +
           (c.first.empty() ? "" : "; " + c.first);
}

// The heights file of a hand-made stage. `f` is the floor's height in height cells at a cell place of a piece: a
// cell whose centre lies in the piece's loops or on them is the piece's, with the rounded height at its centre,
// and every loop point gets its height there.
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

// The test's own count: every cell of every piece against every triangle of the piece, the plane worked out from
// its normal
struct Counted
{
    bool done = false;
    std::uint64_t covered = 0;
    std::uint64_t uncovered = 0;
    std::uint64_t onBorder = 0;
    std::uint64_t over = 0;
    double max = 0.0;
};

Counted countFloor(Stage const& out, FloorHeights const& fl, double tolerance)
{
    Counted c;
    std::vector<std::vector<std::size_t>> byPiece(out.pieces.size());
    for (std::size_t k = 0; k < out.triPiece.size(); ++k)
        byPiece[out.triPiece[k]].push_back(k);
    std::uint64_t work = 0;
    for (std::size_t p = 0; p < out.pieces.size(); ++p)
        for (std::uint32_t r = fl.pieceRuns[p]; r < fl.pieceRuns[p + 1]; ++r)
            work += static_cast<std::uint64_t>(fl.runLen[r]) * byPiece[p].size();
    if (work > 30000000ull)
        return c;
    c.done = true;
    std::vector<std::uint8_t> onLoop(out.flags.size(), 0);
    std::size_t slot = 0;
    for (std::size_t p = 0; p < out.pieces.size(); ++p)
    {
        std::set<std::pair<std::uint32_t, std::uint32_t>> segments;
        for (auto const& loop : out.pieces[p].loops)
        {
            for (std::size_t k = 0; k < loop.size(); ++k)
            {
                onLoop[loop[k]] = 1;
                segments.insert(std::minmax(loop[k], loop[(k + 1) % loop.size()]));
            }
        }
        for (std::uint32_t r = fl.pieceRuns[p]; r < fl.pieceRuns[p + 1]; ++r)
        {
            for (int k = 0; k < fl.runLen[r]; ++k, ++slot)
            {
                float const place[2] = {
                    static_cast<float>((static_cast<double>(fl.x0 + fl.runRow[r]) + 0.5) * fl.cellSize),
                    static_cast<float>((static_cast<double>(fl.y0 + fl.runCol[r] + k) + 0.5) * fl.cellSize)
                };
                double const z = static_cast<double>(fl.z0 + fl.heights[slot]) * fl.cellHeight;
                bool found = false;
                for (std::size_t const t : byPiece[p])
                {
                    std::uint32_t const i[3] = { out.tris[t * 3], out.tris[t * 3 + 1], out.tris[t * 3 + 2] };
                    float const* const q[3] = { &out.points[i[0] * 3ull], &out.points[i[1] * 3ull],
                                                &out.points[i[2] * 3ull] };
                    int turn[3];
                    for (int e = 0; e < 3; ++e)
                        turn[e] = MeshTriangles::orient2d(q[e], q[(e + 1) % 3], place);
                    if (turn[0] < 0 || turn[1] < 0 || turn[2] < 0)
                        continue;
                    found = true;
                    bool border = false;
                    for (int e = 0; e < 3; ++e)
                    {
                        border = border || (turn[e] == 0 && segments.count(std::minmax(i[e], i[(e + 1) % 3])));
                        // at a corner: a loop point
                        border = border || (turn[e] == 0 && turn[(e + 2) % 3] == 0 && onLoop[i[e]]);
                    }
                    if (border)
                    {
                        ++c.onBorder;
                        break;
                    }
                    double const bx = static_cast<double>(q[1][0]) - q[0][0];
                    double const by = static_cast<double>(q[1][1]) - q[0][1];
                    double const bz = static_cast<double>(q[1][2]) - q[0][2];
                    double const cx = static_cast<double>(q[2][0]) - q[0][0];
                    double const cy = static_cast<double>(q[2][1]) - q[0][1];
                    double const cz = static_cast<double>(q[2][2]) - q[0][2];
                    double const nx = by * cz - bz * cy;
                    double const ny = bz * cx - bx * cz;
                    double const nz = bx * cy - by * cx;
                    double plane = q[0][2] - (nx * (static_cast<double>(place[0]) - q[0][0]) +
                                              ny * (static_cast<double>(place[1]) - q[0][1])) / nz;
                    plane = std::min<double>(std::max<double>(plane, std::min({ q[0][2], q[1][2], q[2][2] })),
                                             std::max({ q[0][2], q[1][2], q[2][2] }));
                    c.max = std::max(c.max, std::fabs(plane - z));
                    c.over += std::fabs(plane - z) > tolerance + 1e-3 ? 1 : 0;
                    break;
                }
                ++(found ? c.covered : c.uncovered);
            }
        }
    }
    return c;
}

struct Fitted
{
    bool ok = false;
    std::string error;
    TrianglesResult r;
    std::uint64_t counted = 0; // 1: the test's own count ran
};

Fitted fitted(std::string const& name, Stage const& st, FloorHeights const& fl, double tolerance = 0.0, int look = 2)
{
    Fitted f;
    TrianglesParams tp;
    tp.heightTolerance = tolerance;
    tp.lookAhead = look;
    f.ok = MeshTriangles::triangulate(st, &fl, tp, f.r, f.error);
    check(f.ok, name + ": the stage is triangulated and fitted (" + f.error + ")");
    if (!f.ok)
        return f;
    Stage const& out = f.r.stage;
    double const tol = MeshStage::param(out, "heightTolerance", -1.0);
    check(tol > 0.0 && (tolerance <= 0.0 || tol == tolerance) && MeshStage::field(out, "floor") &&
              MeshStage::param(out, "lookAhead", 0.0) == look,
          name + ": the header holds the tolerance, the look-ahead and the floor check");
    check(f.r.check.Ok(), name + ": the cover check passes (" + f.r.check.Json() + ")");
    check(f.r.floor.Ok() && f.r.floor.tolerance == tol,
          name + ": every judged place is within the tolerance (" + brief(f.r.floor) + ")");
    check(f.r.report.fit.blocked == 0, name + ": no place is left where no point could go");
    std::size_t const n = st.flags.size();
    bool kept = out.stage == "triangles" && out.pieces.size() == st.pieces.size() && out.flags.size() >= n &&
                std::equal(st.points.begin(), st.points.end(), out.points.begin()) &&
                std::equal(st.flags.begin(), st.flags.end(), out.flags.begin());
    for (std::size_t i = n; kept && i < out.flags.size(); ++i)
        kept = out.flags[i] == 0;
    check(kept && out.flags.size() - n == f.r.report.innerPoints && f.r.floor.innerPoints == f.r.report.innerPoints &&
              f.r.report.fit.inside + f.r.report.fit.onEdge - f.r.report.fit.removed == f.r.report.innerPoints,
          name + ": the stage keeps the points and pieces; the inner points follow, without a flag");
    std::vector<std::uint8_t> bytes;
    std::vector<std::uint8_t> bytes2;
    Stage back;
    std::string error;
    bool const round =
        MeshStage::serialize(out, bytes, error) && MeshStage::parse(bytes.data(), bytes.size(), back, error);
    check(round, name + ": the triangles stage is a file the reader takes (" + error + ")");
    TrianglesResult again;
    check(MeshTriangles::triangulate(st, &fl, tp, again, error) && MeshStage::serialize(again.stage, bytes2, error) &&
              bytes == bytes2,
          name + ": the same input gives the same bytes");
    Counted const own = countFloor(out, fl, tol);
    if (own.done)
    {
        f.counted = 1;
        check(own.over <= f.r.floor.exemptThin && own.covered == f.r.floor.judged + f.r.floor.exempt &&
                  own.uncovered == f.r.floor.uncovered && own.onBorder + f.r.floor.exemptThin == f.r.floor.exempt,
              name + ": the test's own count agrees (covered " + std::to_string(own.covered) + ", uncovered " +
                  std::to_string(own.uncovered) + ", on a border " + std::to_string(own.onBorder) + ", over " +
                  std::to_string(own.over) + ", max " + std::to_string(own.max) + "; the check: " + brief(f.r.floor) +
                  ")");
    }
    return f;
}

bool hasEdge(Stage const& out, std::uint32_t i, std::uint32_t j)
{
    for (std::size_t k = 0; k < out.tris.size(); k += 3)
        for (int e = 0; e < 3; ++e)
            if ((out.tris[k + e] == i && out.tris[k + (e + 1) % 3] == j) ||
                (out.tris[k + e] == j && out.tris[k + (e + 1) % 3] == i))
                return true;
    return false;
}

// a stair between two flats along u: flat to 20, one height cell up per cell to 40 in risers of two, flat again
double stairAt(double u)
{
    return BASE + (u <= 20 ? 0.0 : u >= 40 ? 20.0 : 2.0 * std::floor((u - 20) / 2) + 1.0);
}

// A stair 60 cells long and W wide whose border holds the corners, the foot's and the top's ends and more points
// on its sides (cell places on the border); the foot's and the top's ends come back
struct Stair
{
    Hand h;
    FloorHeights fl;
    std::uint32_t foot[2];
    std::uint32_t top[2];

    Stair(Origin const& o, double cell, int w, std::vector<std::pair<int, int>> const& extra) : h(o, cell)
    {
        std::vector<std::pair<int, int>> side[4];
        for (int const u : { 0, 20, 40 })
        {
            side[0].push_back({ u, 0 });
            side[2].push_back({ 60 - u, w });
        }
        side[1].push_back({ 60, 0 });
        side[3].push_back({ 0, w });
        for (auto const& [u, v] : extra)
        {
            int const k = v == 0 ? 0 : u == 60 ? 1 : v == w ? 2 : 3;
            if (std::find(side[k].begin(), side[k].end(), std::make_pair(u, v)) == side[k].end() &&
                !(u == 60 && v == w) && !(u == 0 && v == 0))
                side[k].push_back({ u, v });
        }
        std::sort(side[0].begin(), side[0].end());
        std::sort(side[1].begin(), side[1].end());
        std::sort(side[2].rbegin(), side[2].rend());
        std::sort(side[3].rbegin(), side[3].rend());
        Loop loop;
        for (auto const& list : side)
            for (auto const& [u, v] : list)
                loop.push_back({ u, v });
        h.piece({ loop });
        fl = floorOf(h, [](std::size_t, double u, double) { return stairAt(u); });
        foot[0] = h.P(20, 0);
        foot[1] = h.P(20, w);
        top[0] = h.P(40, 0);
        top[1] = h.P(40, w);
    }

    bool Edges(Stage const& out) const { return hasEdge(out, foot[0], foot[1]) && hasEdge(out, top[0], top[1]); }
};

double hillAt(double u, double v)
{
    return BASE + 20 + 6.0 * std::sin(u * 0.31) * std::cos(v * 0.27) + 0.2 * u;
}

void fitScenes()
{
    Origin const& elwynn = ORIGINS[0];
    {
        // a roof whose ridge joins two border points: the ridge is an edge, nothing more is needed
        Hand h(elwynn, C013);
        h.piece({ { { 0, 0 }, { 40, 0 }, { 40, 10 }, { 40, 20 }, { 0, 20 }, { 0, 10 } } });
        FloorHeights const fl =
            floorOf(h, [](std::size_t, double, double v) { return BASE + 2 * std::min(v, 20 - v); });
        Fitted const f = fitted("ridge", h.st, fl, 0.27);
        check(f.ok && f.r.report.innerPoints == 0 && hasEdge(f.r.stage, h.P(0, 10), h.P(40, 10)),
              "ridge: no inner point, the ridge is an edge");
    }
    {
        // a square with a ridge from corner to corner: one of the two ways to join its corners is the ridge.
        // The same square with the ridge along the other diagonal: whichever the triangulation chose, one of the
        // two needs the flip
        std::uint64_t flips = 0;
        for (int way = 0; way < 2; ++way)
        {
            Hand h(elwynn, C013);
            h.piece({ rect(0, 0, 20, 20) });
            FloorHeights const fl = floorOf(h, [way](std::size_t, double u, double v) {
                return BASE + 20 - std::fabs(way ? u + v - 20 : u - v);
            });
            std::string const name = std::string("ridge on a diagonal, ") + (way ? "second" : "first");
            Fitted const f = fitted(name, h.st, fl, 0.27);
            check(f.ok && f.r.report.innerPoints == 0 &&
                      (way ? hasEdge(f.r.stage, h.P(20, 0), h.P(0, 20)) : hasEdge(f.r.stage, h.P(0, 0), h.P(20, 20))),
                  name + ": no inner point, the ridge is an edge");
            flips += f.ok ? f.r.report.fit.floorFlips : 0;
            if (way == 0 && f.ok)
            {
                // the mutant: the other diagonal
                Stage m = f.r.stage;
                std::uint32_t const a = h.P(0, 0);
                std::uint32_t const b = h.P(20, 0);
                std::uint32_t const c = h.P(20, 20);
                std::uint32_t const d = h.P(0, 20);
                m.tris = { a, b, d, b, c, d };
                check(MeshTriangles::checkCover(h.st, m).Ok(), "mutant: the other diagonal is still a cover");
                FloorCheck const fc = MeshTriangles::checkFloor(m, fl, 0.27);
                check(!fc.Ok() && fc.over > 0, "mutant: a diagonal across the ridge is caught (" + brief(fc) + ")");
            }
        }
        check(flips >= 1, "ridge on a diagonal: an edge was flipped for the floor");
    }
    {
        Hand h(elwynn, C013);
        h.piece({ rect(0, 0, 40, 40) });
        FloorHeights const fl = floorOf(h, [](std::size_t, double u, double v) {
            return BASE + 2 * std::min(std::min(u, 40 - u), std::min(v, 40 - v));
        });
        Fitted const f = fitted("pyramid", h.st, fl, 0.27);
        check(f.ok && f.r.report.innerPoints >= 1 && f.r.report.innerPoints <= 6,
              "pyramid: its top takes a point, and few more (" + std::to_string(f.r.report.innerPoints) + ")");
    }
    for (Origin const& o : ORIGINS)
    {
        for (double const cell : { C013, C0067 })
        {
            std::string const at = std::string(" (") + o.name + ", cell " + (cell == C013 ? "0.13" : "0.067") + ")";
            Stair s(o, cell, 20, {});
            Fitted const f = fitted("stair" + at, s.h.st, s.fl, cell == C013 ? 0.27 : 0.14);
            check(f.ok && f.r.report.innerPoints == 0 && s.Edges(f.r.stage),
                  "stair" + at + ": no inner point, its foot and its top are edges");
        }
    }
    {
        // the stair as stages 1 and 2 make it: its foot and top lie where stage 2 kept points, within its tolerance
        Scene const s = sceneOf(C013, 60, [](int u, int v, std::vector<Floor>& out) {
            if (u >= 0 && u < 60 && v >= 0 && v < 20)
                out.push_back({ static_cast<int>(stairAt(u + 0.5)), GROUND });
        });
        Input const in = bordersOf(s);
        MeshPoints::PointsResult cut;
        MeshPoints::PointsParams pp;
        pp.heightTolerance = 0.27;
        Stage const* none[4] = {};
        std::string error;
        bool const ok = in.ok && MeshPoints::cutPoints(in.stage, in.heights, none, pp, cut, error) && cut.check.Ok();
        check(ok, "stair by stages 1 and 2: the stages build it (" + in.error + error + ")");
        if (ok)
        {
            Fitted const f = fitted("stair by stages 1 and 2", cut.stage, in.heights, 0.5);
            Stage const& out = f.r.stage;
            auto u = [&](std::uint32_t i) { return out.points[i * 3ull] / C013 - 610.0; };
            auto v = [&](std::uint32_t i) { return out.points[i * 3ull + 1] / C013 - 610.0; };
            int rungs[2] = {};
            int across = 0;
            std::string seen;
            for (std::size_t k = 0; f.ok && k < out.tris.size(); k += 3)
            {
                for (int e = 0; e < 3; ++e)
                {
                    std::uint32_t const i = out.tris[k + e];
                    std::uint32_t const j = out.tris[k + (e + 1) % 3];
                    for (int w = 0; w < 2; ++w)
                    {
                        double const line = w ? 40 : 20;
                        if (std::fabs(u(i) - line) <= 4 && std::fabs(u(j) - line) <= 4 && std::fabs(v(i) - v(j)) > 15)
                            ++rungs[w];
                        across += (u(i) < line - 4 && u(j) > line + 4) ? 1 : 0;
                    }
                }
            }
            for (std::size_t i = 0; f.ok && i < cut.stage.flags.size(); ++i)
                seen += " (" + std::to_string(static_cast<int>(std::lround(u(static_cast<std::uint32_t>(i))))) + "," +
                        std::to_string(static_cast<int>(std::lround(v(static_cast<std::uint32_t>(i))))) + ")";
            check(f.ok && f.r.report.innerPoints == 0 && rungs[0] > 0 && rungs[1] > 0 && across == 0,
                  "stair by stages 1 and 2: no inner point, an edge along its foot and one along its top, none " +
                      std::string("across them (") + std::to_string(f.r.report.innerPoints) + " inner points, " +
                      std::to_string(rungs[0]) + " and " + std::to_string(rungs[1]) + " edges, " +
                      std::to_string(across) + " across; border points" + seen + ")");
        }
    }
    {
        // More border points on a wide stair: the triangulation starts with edges across the foot and the top
        // that no single flip mends. The first two were found by --traps (seed 7, stairs 45 and 258): with single
        // flips alone points stay; two flips together and the points taken out again leave none.
        int k = 0;
        for (auto const& [w, extra] : std::vector<std::pair<int, std::vector<std::pair<int, int>>>>{
                 { 200, { { 0, 181 }, { 36, 200 } } },
                 { 160, { { 0, 33 }, { 59, 0 } } },
                 { 200, { { 0, 100 }, { 60, 100 } } },
                 { 120, { { 0, 40 }, { 60, 80 }, { 30, 0 } } } })
        {
            std::string const name = "wide stair " + std::to_string(w) + " with " + std::to_string(extra.size()) +
                                     " more border points";
            Stair s(elwynn, C013, w, extra);
            TrianglesParams single;
            single.heightTolerance = 0.27;
            single.lookAhead = 1;
            TrianglesResult greedy;
            std::string error;
            bool const ran = MeshTriangles::triangulate(s.h.st, &s.fl, single, greedy, error);
            std::cout << name << ": single flips leave " << greedy.report.innerPoints << " inner points, foot and top "
                      << (s.Edges(greedy.stage) ? "edges" : "no edges") << "\n";
            check(ran && greedy.floor.Ok(), name + ": single flips alone still end within the tolerance");
            check(k++ >= 2 || greedy.report.innerPoints > 0, name + ": single flips alone are trapped");
            Fitted const f = fitted(name, s.h.st, s.fl, 0.27);
            std::cout << name << ": pairs leave " << f.r.report.innerPoints << " inner points, foot and top "
                      << (s.Edges(f.r.stage) ? "edges" : "no edges") << ", " << f.r.report.fit.pairs << " pairs, "
                      << f.r.report.fit.removed << " points taken out again\n";
            check(f.ok && f.r.report.innerPoints == 0 && s.Edges(f.r.stage),
                  name + ": no inner point, its foot and its top are edges");
        }
    }
    {
        // noise above the tolerance: a point in most cells, and it ends
        for (Origin const& o : { ORIGINS[0], ORIGINS[1] })
        {
            Hand h(o, C013);
            h.piece({ rect(0, 0, 30, 30), rect(10, 10, 14, 15, true) });
            FloorHeights const fl = floorOf(h, [](std::size_t, double u, double v) {
                std::uint64_t z = static_cast<std::uint64_t>(std::floor(u * 2)) * 0x9e3779b97f4a7c15ull +
                                  static_cast<std::uint64_t>(std::floor(v * 2)) * 0xbf58476d1ce4e5b9ull;
                z = (z ^ (z >> 29)) * 0x94d049bb133111ebull;
                return BASE + static_cast<double>((z >> 40) % 7);
            });
            Fitted const f = fitted(std::string("noise (") + o.name + ")", h.st, fl, 0.27);
            check(f.ok && f.r.report.innerPoints > 100 && f.r.report.innerPoints <= fl.heights.size(),
                  std::string("noise (") + o.name + "): points in many cells, never more than cells (" +
                      std::to_string(f.r.report.innerPoints) + " of " + std::to_string(fl.heights.size()) + ")");
        }
    }
    {
        // two floors over one another, crossing in plan: each reads its own heights
        Hand h(elwynn, C013);
        h.piece({ rect(0, 0, 30, 30) }, 0);
        h.piece({ rect(10, 10, 44, 40) }, 1);
        FloorHeights const fl = floorOf(h, [](std::size_t p, double u, double v) {
            return p ? BASE + 60 - 0.5 * v + 4 * std::sin(u * 0.4) : BASE + 0.5 * u + 3 * std::cos(v * 0.5);
        });
        Fitted const f = fitted("two floors", h.st, fl, 0.27);
        check(f.ok && f.counted && f.r.floor.byArea[GROUND].judged == f.r.floor.judged && f.r.report.innerPoints > 0,
              "two floors: both are fitted to their own heights");
        // the mutant: the two pieces' heights exchanged
        if (f.ok)
        {
            Stage m = f.r.stage;
            std::swap(m.pieces[0], m.pieces[1]);
            for (std::uint32_t& p : m.triPiece)
                p = 1 - p;
            FloorCheck const fc = MeshTriangles::checkFloor(m, fl, 0.27);
            check(!fc.Ok(), "mutant: two floors read from each other's heights are caught (" + brief(fc) + ")");
        }
    }
    {
        // slanted borders through cell centres, a slanted hole, hills that need many points: at each place of the
        // map and both cell sizes every triangle stays one a stage file takes
        std::uint64_t inner = 0;
        std::uint64_t exempt = 0;
        std::uint64_t thin = 0;
        std::uint64_t beside = 0;
        std::uint64_t onEdge = 0;
        for (Origin const& o : ORIGINS)
        {
            for (double const cell : { C013, C0067 })
            {
                std::string const at = std::string(" (") + o.name + ", cell " + (cell == C013 ? "0.13" : "0.067") + ")";
                Hand h(o, cell);
                h.piece({ { { 0, 0 }, { 30, 0 }, { 60, 30 }, { 45, 45 }, { 30, 60 }, { 0, 30 } },
                          { { 20, 20 }, { 25, 30 }, { 30, 25 } } });
                h.piece({ { { 70, 0 }, { 71, 0 }, { 70, 1 } } });
                FloorHeights const fl = floorOf(h, [](std::size_t, double u, double v) {
                    return BASE + 20 + 5.0 * std::sin(u * 0.5) * std::cos(v * 0.4);
                });
                Fitted const f = fitted("slanted borders" + at, h.st, fl, cell == C013 ? 0.27 : 0.14);
                inner += f.r.report.innerPoints;
                exempt += f.r.floor.exempt;
                thin += f.r.floor.exemptThin;
                beside += f.r.report.fit.besideEdge;
                onEdge += f.r.report.fit.onEdge;
            }
        }
        std::cout << "slanted borders: " << inner << " inner points (" << onEdge << " on an edge, " << beside
                  << " beside one), " << exempt << " places exempt on a border (" << thin << " of them beside it)\n";
        check(inner > 100 && exempt > 0, "slanted borders: points are needed, and centres lie on the borders");
    }
    {
        // the three tolerances on one hill, and what a smaller one says about a larger one's stage
        Hand h(elwynn, C013);
        h.piece({ rect(0, 0, 80, 60), rect(30, 20, 40, 30, true) });
        FloorHeights const fl = floorOf(h, [](std::size_t, double u, double v) { return hillAt(u, v); });
        std::uint64_t points[3] = {};
        double const tolerances[3] = { 0.27, 0.5, 1.0 };
        Stage coarse;
        Stage fine;
        for (int k = 0; k < 3; ++k)
        {
            Fitted const f = fitted("hill at " + std::to_string(tolerances[k]), h.st, fl, tolerances[k]);
            points[k] = f.r.report.innerPoints;
            check(f.ok && f.r.floor.error.max <= tolerances[k] && f.r.floor.judged > 4000,
                  "hill at " + std::to_string(tolerances[k]) + ": the largest error is within it");
            (k == 2 ? coarse : k == 0 ? fine : h.st) = k == 1 ? h.st : f.r.stage;
        }
        std::cout << "hill: " << points[0] << ", " << points[1] << ", " << points[2]
                  << " inner points at 0.27, 0.5, 1 yd\n";
        check(points[0] > points[1] && points[1] > points[2] && points[2] > 0,
              "hill: a smaller tolerance takes more points");
        FloorCheck const tight = MeshTriangles::checkFloor(coarse, fl, 0.27);
        check(!tight.Ok() && tight.over > 0 && tight.misplaced == 0,
              "mutant: with the points a tolerance of 1 yd leaves out, 0.27 yd is not met (" + brief(tight) + ")");
        if (!fine.flags.empty() && fine.flags.size() > h.st.flags.size())
        {
            Stage m = fine;
            m.points[(m.flags.size() - 1) * 3 + 2] += 1.0f;
            FloorCheck c = MeshTriangles::checkFloor(m, fl, 0.27);
            check(!c.Ok() && c.misplaced == 1 && c.over > 0,
                  "mutant: an inner point moved up is caught (" + brief(c) + ")");
            m = fine;
            m.points[(m.flags.size() - 1) * 3] += 0.01f;
            c = MeshTriangles::checkFloor(m, fl, 0.27);
            check(!c.Ok() && c.misplaced == 1, "mutant: an inner point moved aside is caught (" + brief(c) + ")");
            FloorHeights other = fl;
            other.pieceRuns.push_back(other.pieceRuns.back());
            c = MeshTriangles::checkFloor(fine, other, 0.27);
            check(!c.Ok() && c.structure > 0, "mutant: another stage's heights file is caught");
            check(MeshTriangles::checkFloor(fine, fl, 0.27).Ok(), "mutants: the stage they were made from passes");
        }
        // refused by name
        Stage named = h.st;
        named.params.push_back({ "heightTolerance", 0.5 });
        TrianglesResult r;
        TrianglesParams tp;
        tp.heightTolerance = 0.27;
        std::string error;
        check(!MeshTriangles::triangulate(named, &fl, tp, r, error) && error.find("smaller") != std::string::npos,
              "a tolerance below the points stage's is refused by name (" + error + ")");
        tp.heightTolerance = 0.0;
        error.clear();
        check(!MeshTriangles::triangulate(h.st, &fl, tp, r, error) &&
                  error.find("no height tolerance") != std::string::npos,
              "no tolerance at all is refused by name (" + error + ")");
        FloorHeights other = fl;
        other.pieceRuns.push_back(other.pieceRuns.back());
        error.clear();
        check(!MeshTriangles::triangulate(named, &other, tp, r, error) &&
                  error.find("heights file") != std::string::npos,
              "another stage's heights file is refused by name (" + error + ")");
        check(MeshTriangles::triangulate(named, &fl, tp, r, error) &&
                  MeshStage::param(r.stage, "heightTolerance", 0) == 0.5,
              "without a tolerance of its own the fit takes the points stage's");
    }
}

// A cell centre a hair beside an edge: the turn is exact and has a sign, but the stage file's arithmetic (doubles
// on absolute coordinates) finds no area between them. It takes an edge from the tile's low y, where float32 steps
// are fine, to several yards up, where the products are coarse, so the edge is searched for and not written down.
// Three scenes on it: the edge a border segment (the centre is exempt, counted as thin), the edge free (it is
// split beside the centre), and the centre on a free edge whose far triangle is a hair wide (no point can go
// there: the place is set aside, the fit ends and the floor check names it).
void hairScenes()
{
    Hand const h(ORIGINS[0], C013);
    int const row = 2000;
    float const place[2] = { static_cast<float>((static_cast<double>(h.kx + row) + 0.5) * C013),
                             static_cast<float>((static_cast<double>(h.ky) + 0.5) * C013) };
    float const step = std::nextafter(place[0], 0.0f) - place[0];
    float const a[2] = { place[0] - step, 0.0f };
    float b[2] = {};
    float g[2] = {};
    bool found = false;
    for (int n = 8; n < 2000 && !found; ++n)
    {
        b[0] = static_cast<float>(place[0] + static_cast<double>(n) * step);
        b[1] = static_cast<float>((n + 1.0) * place[1]);
        if (MeshTriangles::orient2d(a, b, place) <= 0 || MeshTriangles::fileTakes(a, b, place))
            continue;
        // a point beyond the centre on the line from a through it, left of a -> b by a hair the file still takes
        for (int k = 1; k < 64 && k < n && !found; k = k * 2 + 1)
        {
            g[0] = static_cast<float>(place[0] + static_cast<double>(k) * step);
            g[1] = static_cast<float>((k + 1.0) * place[1]);
            found = MeshTriangles::orient2d(a, g, place) == 0 && MeshTriangles::orient2d(a, b, g) > 0 &&
                    MeshTriangles::fileTakes(a, b, g);
        }
    }
    check(found, "hair: a centre left of an edge by a turn the stage file's arithmetic does not see was found");
    if (!found)
        return;
    float const reach = b[1] + 8.0f; // how far the scenes' other points lie from the edge
    float const west[2] = { place[0] - reach, b[1] / 2 };
    float const east[2] = { place[0] + reach, b[1] / 2 };
    auto stageOf = [&h](std::vector<float const*> const& loop)
    {
        Stage st = h.st;
        MeshStage::Piece pc;
        pc.area = GROUND;
        pc.loops.emplace_back();
        for (float const* const p : loop)
        {
            pc.loops.back().push_back(static_cast<std::uint32_t>(st.flags.size()));
            st.points.insert(st.points.end(), { p[0], p[1], 0.0f });
            st.flags.push_back(0);
        }
        st.pieces.push_back(std::move(pc));
        return st;
    };
    // the piece's one cell, 8 height cells over its border
    FloorHeights fl;
    fl.map = h.st.map;
    fl.tileX = h.st.tileX;
    fl.tileY = h.st.tileY;
    fl.cells = 4000;
    fl.cellSize = C013;
    fl.cellHeight = C013;
    fl.x0 = h.kx;
    fl.y0 = h.ky;
    fl.z0 = 0;
    fl.pieceRuns = { 0, 1 };
    fl.runRow.push_back(static_cast<std::uint16_t>(row));
    fl.runCol.push_back(0);
    fl.runLen.push_back(1);
    fl.heights.push_back(8);
    {
        // the edge is a border segment: the centre lies inside the piece, and no point can go there
        float const far0[2] = { west[0], 0.0f };
        float const far1[2] = { west[0], b[1] };
        Fitted const f = fitted("hair beside a border", stageOf({ a, b, far1, far0 }), fl, 0.5);
        check(f.ok && f.r.floor.exempt == 1 && f.r.floor.exemptThin == 1 && f.r.floor.exemptOver == 1 &&
                  f.r.floor.judged == 0 && f.r.report.innerPoints == 0,
              "hair beside a border: the centre is exempt as beside the border, and no point is put (" +
                  brief(f.r.floor) + ")");
    }
    {
        // the edge is free, between two triangles: the centre becomes a point and the edge beside it is split
        Fitted const f = fitted("hair beside a free edge", stageOf({ a, east, b, west }), fl, 0.5);
        check(f.ok && f.r.report.fit.besideEdge == 1 && f.r.report.innerPoints == 1 && f.r.floor.judged == 1 &&
                  f.r.floor.exempt == 0,
              "hair beside a free edge: the centre is a point, the edge beside it split (" + f.r.report.Json() + ")");
    }
    {
        // the centre on a free edge, the triangle beyond it a hair wide: no point can go there
        TrianglesParams tp;
        tp.heightTolerance = 0.5;
        TrianglesResult r;
        std::string error;
        bool const ok = MeshTriangles::triangulate(stageOf({ a, b, g, west }), &fl, tp, r, error);
        check(ok && r.check.Ok() && r.report.fit.blocked == 1 && r.report.innerPoints == 0 && !r.floor.Ok() &&
                  r.floor.over == 1 && r.floor.misplaced == 0,
              "hair on a free edge: the place is set aside, the fit ends and the floor check names it (" + error +
                  " " + brief(r.floor) + ")");
    }
}

// random scenes with their floors: stage 1's borders (every cell corner: no centre lies on one) and stage 2's
void fitRandom(std::uint64_t seed, int scenes)
{
    Rng rng(seed ^ 0x5eedf100dull);
    std::uint64_t inner = 0;
    std::uint64_t judged = 0;
    std::uint64_t exempt = 0;
    std::uint64_t counted = 0;
    std::uint64_t flips = 0;
    std::uint64_t pairs = 0;
    std::uint64_t removed = 0;
    std::uint64_t nearBad = 0;
    double const tolerances[3] = { 0.27, 0.5, 1.0 };
    for (int k = 0; k < scenes; ++k)
    {
        double const cell = rng.below(2) ? C013 : C0067;
        int const n = 40 + rng.below(80);
        Scene s = sceneOf(cell, n, randomFloors(rng, n));
        s.apron = rng.below(2);
        double const tolerance = tolerances[rng.below(3)];
        std::string const name = "fitted scene " + std::to_string(k) + " (seed " + std::to_string(seed) + ", " +
                                 std::to_string(tolerance) + " yd)";
        Input const in = bordersOf(s);
        check(in.ok, name + ": stage 1 builds the scene (" + in.error + ")");
        if (!in.ok)
            continue;
        Fitted const raw = fitted(name + ", every cell corner", in.stage, in.heights, tolerance);
        check(!raw.ok || raw.r.floor.exempt == 0, name + ", every cell corner: no centre lies on a border");
        MeshPoints::PointsResult cut;
        MeshPoints::PointsParams pp;
        pp.heightTolerance = tolerance;
        Stage const* none[4] = {};
        std::string error;
        bool const ok = MeshPoints::cutPoints(in.stage, in.heights, none, pp, cut, error);
        check(ok && cut.check.Ok(), name + ": stage 2 cuts the scene (" + error + ")");
        if (!ok)
            continue;
        Fitted const few = fitted(name + ", few points", cut.stage, in.heights);
        if (few.ok)
        {
            check(MeshStage::param(few.r.stage, "heightTolerance", -1.0) == tolerance,
                  name + ": the fit works to the points stage's tolerance");
            inner += few.r.report.innerPoints;
            judged += few.r.floor.judged;
            exempt += few.r.floor.exempt;
            nearBad += few.r.floor.nearBadBorder;
            flips += few.r.report.fit.floorFlips;
            pairs += few.r.report.fit.pairs;
            removed += few.r.report.fit.removed + (raw.ok ? raw.r.report.fit.removed : 0);
        }
        counted += raw.counted + few.counted;
    }
    std::cout << "fitted scenes: " << scenes << " floor tables, with stage 2's points " << judged << " judged places, "
              << inner << " inner points (" << nearBad << " beside a border off the floor), " << exempt
              << " places exempt, " << flips << " flips for the floor, " << pairs << " pairs, " << removed
              << " points taken out again; the test's own count ran on " << counted << "\n";
    check(scenes < 10 || (inner > 0 && judged > 0 && flips > 0 && counted > 0 && removed > 0),
          "the fitted scenes reach every case (inner points, flips for the floor, the test's own count)");
}

// stairs with random border points: how often single flips, and pairs, find the foot and the top without a point
void traps(std::uint64_t seed, int n)
{
    Rng rng(seed);
    int solved[2] = {};
    int listed = 0;
    for (int k = 0; k < n; ++k)
    {
        int const w = 20 + 20 * rng.below(10);
        std::vector<std::pair<int, int>> extra;
        for (int e = rng.below(7); e > 0; --e)
        {
            int const side = rng.below(4);
            extra.push_back(side == 0 ? std::make_pair(1 + rng.below(59), 0)
                                      : side == 1 ? std::make_pair(60, 1 + rng.below(w - 1))
                                                  : side == 2 ? std::make_pair(1 + rng.below(59), w)
                                                              : std::make_pair(0, 1 + rng.below(w - 1)));
        }
        Stair s(ORIGINS[0], C013, w, extra);
        bool good[2] = {};
        std::uint64_t points[2] = {};
        for (int look = 1; look <= 2; ++look)
        {
            TrianglesParams tp;
            tp.heightTolerance = 0.27;
            tp.lookAhead = look;
            TrianglesResult r;
            std::string error;
            if (!MeshTriangles::triangulate(s.h.st, &s.fl, tp, r, error) || !r.floor.Ok() || !r.check.Ok())
            {
                std::cout << "trap " << k << ": FAILS " << error << " " << brief(r.floor) << "\n";
                continue;
            }
            points[look - 1] = r.report.innerPoints;
            good[look - 1] = r.report.innerPoints == 0 && s.Edges(r.stage);
            solved[look - 1] += good[look - 1] ? 1 : 0;
        }
        if (good[0] && good[1])
            continue;
        if (listed++ < 12)
        {
            std::cout << "trap " << k << ": width " << w << ", single flips " << points[0] << " points, pairs "
                      << points[1] << " points; more border points";
            for (auto const& [u, v] : extra)
                std::cout << " (" << u << "," << v << ")";
            std::cout << "\n";
        }
    }
    std::cout << "traps: " << n << " stairs (seed " << seed << "), no inner point and both edges with single flips "
              << solved[0] << ", with pairs " << solved[1] << "\n";
}

void fitBig(int cells, std::uint64_t seed, double tolerance)
{
    Rng rng(seed);
    Scene const s = sceneOf(C013, cells, randomFloors(rng, cells));
    double const t0 = seconds();
    Input const in = bordersOf(s);
    if (!in.ok)
    {
        std::cout << "fit-big: stage 1 failed: " << in.error << "\n";
        return;
    }
    double const t1 = seconds();
    MeshPoints::PointsResult cut;
    MeshPoints::PointsParams pp;
    pp.heightTolerance = tolerance;
    Stage const* none[4] = {};
    std::string error;
    if (!MeshPoints::cutPoints(in.stage, in.heights, none, pp, cut, error))
    {
        std::cout << "fit-big: stage 2 failed: " << error << "\n";
        return;
    }
    double const t2 = seconds();
    TrianglesResult r;
    TrianglesParams tp;
    bool const ok = MeshTriangles::triangulate(cut.stage, &in.heights, tp, r, error);
    double const t3 = seconds();
    std::cout << "fit-big " << cells << " at " << tolerance << " yd: " << (ok ? "ok" : error) << ", "
              << in.heights.heights.size() << " floor cells, " << cut.stage.flags.size() << " border points, "
              << cut.stage.pieces.size() << " pieces, " << r.report.innerPoints << " inner points, "
              << r.stage.triPiece.size() << " triangles; stage 1 " << t1 - t0 << " s, stage 2 " << t2 - t1
              << " s, stage 3 with its checks " << t3 - t2 << " s; cover " << (r.check.Ok() ? "ok" : r.check.first)
              << "; floor " << brief(r.floor) << "; " << r.report.Json() << "\n";
}

bool realTile(std::string const& dir, std::string const& name, double tolerance, int look, bool fit)
{
    Stage st;
    FloorHeights fl;
    std::string error;
    if (!MeshStage::readFile(dir + "/" + name + ".mstage", st, error))
    {
        std::cout << name << ": " << error << "\n";
        return false;
    }
    bool const floor = fit && MeshStage::readFloorFile(dir + "/../borders/" + name + ".mfloor", fl, error);
    double const t0 = seconds();
    TrianglesResult r;
    TrianglesParams tp;
    tp.heightTolerance = tolerance;
    tp.lookAhead = look;
    bool const ok = MeshTriangles::triangulate(st, floor ? &fl : nullptr, tp, r, error);
    double const t1 = seconds();
    std::vector<std::uint8_t> bytes;
    std::string werror;
    bool const written = ok && MeshStage::serialize(r.stage, bytes, werror);
    bool const good = ok && r.check.Ok() && written && (!floor || r.floor.Ok());
    std::cout << name << ": " << (good ? "ok" : ok ? "CHECK FAILS " + werror + r.check.first : "FAILS " + error) << ", "
              << st.flags.size() << " points, " << st.pieces.size() << " pieces, " << r.report.innerPoints
              << " inner points, " << r.stage.triPiece.size() << " triangles, " << t1 - t0 << " s"
              << (floor ? "; floor at " + std::to_string(r.floor.tolerance) + " yd: " + brief(r.floor) + ", p99 " +
                              std::to_string(r.floor.error.Quantile(0.99))
                        : "; no floor")
              << "; " << r.report.Json() << "\n";
    return good;
}
}

int main(int argc, char** argv)
{
    std::uint64_t seed =
        static_cast<std::uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count()) % 1000000007ull;
    int scenes = 40;
    double tolerance = 0.0;
    int look = 2;
    bool fit = true;
    for (int k = 1; k < argc; ++k)
    {
        std::string const arg = argv[k];
        if (arg == "--seed" && k + 1 < argc)
            seed = std::strtoull(argv[++k], nullptr, 10);
        else if (arg == "--scenes" && k + 1 < argc)
            scenes = std::atoi(argv[++k]);
        else if (arg == "--tolerance" && k + 1 < argc)
            tolerance = std::atof(argv[++k]);
        else if (arg == "--look" && k + 1 < argc)
            look = std::atoi(argv[++k]);
        else if (arg == "--no-fit")
            fit = false;
        else if (arg == "--big" && k + 1 < argc)
        {
            big(std::atoi(argv[++k]), seed);
            return 0;
        }
        else if (arg == "--fit-big" && k + 1 < argc)
        {
            fitBig(std::atoi(argv[++k]), seed, tolerance > 0.0 ? tolerance : 0.5);
            return 0;
        }
        else if (arg == "--traps" && k + 1 < argc)
        {
            traps(seed, std::atoi(argv[++k]));
            return 0;
        }
        else if (arg == "--tile" && k + 2 < argc)
            return realTile(argv[k + 1], argv[k + 2], tolerance, look, fit) ? 0 : 1;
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
                bad += realTile(argv[k + 1], name, tolerance, look, fit) ? 0 : 1;
            std::cout << "set: " << names.size() << " tiles, " << bad << " failed, " << seconds() - t0 << " s\n";
            return bad ? 1 : 0;
        }
    }
    std::cout << "seed " << seed << "\n";
    turns();
    handScenes();
    refusals();
    mutants();
    randomScenes(seed, scenes);
    fitScenes();
    hairScenes();
    fitRandom(seed, scenes);
    std::cout << "mesh-triangles: " << passed << " passed, " << failed << " failed\n";
    return failed ? 1 : 0;
}
