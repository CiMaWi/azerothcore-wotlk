/*
 * Copyright (C) 2016+     AzerothCore <www.azerothcore.org>, released under GNU
 * GPL v2 license, you may redistribute it and/or modify it under version 2 of
 * the License, or (at your option), any later version.
 */

// Offline selftest of stage 3 of the staged mesh build, triangles
// (src/tools/mmaps_generator/MeshTriangles.h; pathing PA123a: the constrained
// triangulation and its cover check). Written before the stage. It builds its
// own input:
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
//   6. a mutant per check, caught by it.
// For each: the stage is a file the reader takes, the cover check passes (areas
// sum to the piece's, no triangle crosses a border), and for small scenes an
// oracle of its own (every triangle's middle inside its piece, the areas' sum).
// Options: --seed N, --scenes N, --big CELLS (times a large scene), --tile DIR
// MMMXXYY and --set DIR (triangulate points stage files and check them).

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
#include <string>
#include <tuple>
#include <vector>

using namespace MMAP;
using MeshStage::FloorHeights;
using MeshStage::Stage;
using MeshTriangles::PieceMesh;
using MeshTriangles::Place;
using MeshTriangles::TrianglesCheck;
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

bool realTile(std::string const& dir, std::string const& name)
{
    Stage st;
    std::string error;
    if (!MeshStage::readFile(dir + "/" + name + ".mstage", st, error))
    {
        std::cout << name << ": " << error << "\n";
        return false;
    }
    double const t0 = seconds();
    TrianglesResult r;
    bool const ok = MeshTriangles::triangulate(st, r, error);
    double const t1 = seconds();
    std::vector<std::uint8_t> bytes;
    std::string werror;
    bool const written = ok && MeshStage::serialize(r.stage, bytes, werror);
    std::cout << name << ": " << (ok ? (r.check.Ok() && written ? "ok" : "CHECK FAILS " + werror) : "FAILS " + error)
              << ", " << st.flags.size() << " points, " << st.pieces.size() << " pieces, " << r.stage.triPiece.size()
              << " triangles, " << t1 - t0 << " s; " << r.report.Json() << " " << r.check.Json() << "\n";
    return ok && r.check.Ok() && written;
}
}

int main(int argc, char** argv)
{
    std::uint64_t seed =
        static_cast<std::uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count()) % 1000000007ull;
    int scenes = 40;
    for (int k = 1; k < argc; ++k)
    {
        std::string const arg = argv[k];
        if (arg == "--seed" && k + 1 < argc)
            seed = std::strtoull(argv[++k], nullptr, 10);
        else if (arg == "--scenes" && k + 1 < argc)
            scenes = std::atoi(argv[++k]);
        else if (arg == "--big" && k + 1 < argc)
        {
            big(std::atoi(argv[++k]), seed);
            return 0;
        }
        else if (arg == "--tile" && k + 2 < argc)
            return realTile(argv[k + 1], argv[k + 2]) ? 0 : 1;
        else if (arg == "--set" && k + 1 < argc)
        {
            std::vector<std::string> names;
            for (auto const& entry : std::filesystem::directory_iterator(argv[k + 1]))
                if (entry.path().extension() == ".mstage")
                    names.push_back(entry.path().stem().string());
            std::sort(names.begin(), names.end());
            int bad = 0;
            for (std::string const& name : names)
                bad += realTile(argv[k + 1], name) ? 0 : 1;
            std::cout << "set: " << names.size() << " tiles, " << bad << " failed\n";
            return bad ? 1 : 0;
        }
    }
    std::cout << "seed " << seed << "\n";
    turns();
    handScenes();
    refusals();
    mutants();
    randomScenes(seed, scenes);
    std::cout << "mesh-triangles: " << passed << " passed, " << failed << " failed\n";
    return failed ? 1 : 0;
}
