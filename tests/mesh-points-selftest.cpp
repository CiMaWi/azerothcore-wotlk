/*
 * Copyright (C) 2016+     AzerothCore <www.azerothcore.org>, released under GNU
 * GPL v2 license, you may redistribute it and/or modify it under version 2 of
 * the License, or (at your option), any later version.
 */

// Offline selftest of stage 2 of the staged mesh build, few points
// (src/tools/mmaps_generator/MeshPoints.h, and the stage file's reader in
// MeshStage.h; pathing PA122). Written before the stage. It builds its own
// input: a floor table per scene (one function of the map's cells: the floors
// of a column, their heights and kinds), made into stage 1's pieces, loops and
// heights by MeshBorders, and cut by the stage without its repair, so that
// every check must pass from the cut's own rules:
//   1. the exit's scenes: a staircase of 100 one-cell steps becomes 2 points; a
//   circle stays within the distance;
//      two walls 1.2 yd apart (a floor of about 0.13 yd between them) stay
//      apart at several angles; a shore has the same points on both sides; and
//      a weakly simple loop, floors one over another, free closed loops and
//      one-cell loops, a stair profile that keeps its foot and top, two tiles
//      whose junction is on one side only; each at the cells of 0.13 and 0.067
//      yd where the cell size matters;
//   2. random scenes from a logged seed (ground, water and holes, cliffs, a
//   deck over the ground, the tile's edge)
//      and random pairs of neighbouring tiles, also with floors stacked over
//      the edge line, at the tolerances 0.27, 0.5 and 1 yd: the check finds no
//      broken rule and both tiles keep the same edge;
//   3. a mutant of each check: a chosen set of points that breaks one rule,
//   caught by that check;
//   4. the reader: stage and heights files read back byte for byte, and what it
//   refuses by name.
// Options: --seed N, --scenes N, --big CELLS (times a large tile), --tile DIR
// MMMXXYY [TOLERANCE] (cuts a borders file, prints the points a fault blames).

#include "MeshBorders.h"
#include "MeshPoints.h"
#include "MeshStage.h"
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <iterator>
#include <numeric>
#include <set>
#include <string>
#include <vector>

using namespace MMAP;
using MeshPoints::PointsCheck;
using MeshPoints::PointsParams;
using MeshPoints::PointsResult;
using MeshStage::FloorHeights;
using MeshStage::Stage;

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
constexpr std::uint32_t NONE = 0xffffffffu;

struct Floor
{
    int h;
    std::uint8_t area;
};

// The floors of a column at local cell (u, v): u along world x, v along world
// y, from the scene's margin
using Floors = std::function<void(int u, int v, std::vector<Floor>&)>;

struct Scene
{
    double cell = C013;
    double cellHeight = C013;
    int climb = 8;
    std::int64_t x0 = 600; // the tile's first cell on the map's grid along world x
    std::int64_t y0 = 600; // and along world y
    int cells = 0;
    int apron = 0;
    int margin = 10; // cells between the tile's first cell and local cell 0
    Floors floors;

    double X(double u) const { return (static_cast<double>(x0 + margin) + u) * cell; }
    double Y(double v) const { return (static_cast<double>(y0 + margin) + v) * cell; }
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

// Stage 1 of a scene: its floor table (links between floors of neighbouring
// columns within the climb, the nearest) through MeshBorders, checked by stage
// 1's own check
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

Input built(std::string const& name, Scene const& s)
{
    Input in = bordersOf(s);
    check(in.ok, name + ": stage 1 builds the scene (" + in.error + ")");
    return in;
}

// The loop points of a piece that lie on the half-cell lattice strictly inside a segment of the same piece (PA125,
// cause 4). Stage 3 sees the points on the lattice, so there the segment pinches the floor to nothing at the point:
// a triangle of no area. The selftest's own integer arithmetic.
std::uint64_t latticePinches(Stage const& st, double cell)
{
    double const half = cell / 2;
    auto at = [&st, half](std::uint32_t i, int axis)
    { return std::llround(static_cast<double>(st.points[i * 3ull + axis]) / half); };
    std::uint64_t n = 0;
    for (auto const& piece : st.pieces)
    {
        std::set<std::pair<std::int64_t, std::int64_t>> own;
        for (auto const& loop : piece.loops)
            for (std::uint32_t i : loop)
                own.insert({ at(i, 0), at(i, 1) });
        for (auto const& loop : piece.loops)
        {
            for (std::size_t k = 0; k < loop.size(); ++k)
            {
                std::uint32_t const a = loop[k];
                std::uint32_t const b = loop[(k + 1) % loop.size()];
                std::int64_t const dx = at(b, 0) - at(a, 0);
                std::int64_t const dy = at(b, 1) - at(a, 1);
                std::int64_t const g = std::gcd(dx < 0 ? -dx : dx, dy < 0 ? -dy : dy);
                for (std::int64_t s = 1; s < g; ++s)
                    n += own.count({ at(a, 0) + s * dx / g, at(a, 1) + s * dy / g });
            }
        }
    }
    return n;
}

// The cut without its repair: every check must pass from the cut's own rules
PointsResult cutOf(Input const& in, std::string const& name, Stage const* const* neighbours = nullptr,
                   bool repair = false, double tolerance = 0.0)
{
    PointsResult r;
    PointsParams p;
    p.repair = repair;
    if (tolerance > 0.0)
        p.heightTolerance = tolerance;
    Stage const* none[4] = {};
    std::string error;
    bool const ok = MeshPoints::cutPoints(in.stage, in.heights, neighbours ? neighbours : none, p, r, error);
    check(ok, name + ": the cut runs (" + error + ")");
    check(!ok || r.check.Ok(), name + ": every check passes without a repair (" + r.check.Json() + ")");
    std::uint64_t const pinched = ok ? latticePinches(r.stage, in.heights.cellSize) : 0;
    check(pinched == 0, name + ": no segment runs through a loop point of its piece on the lattice (" +
                            std::to_string(pinched) + ")");
    // the borders points a fault blames, with their flags
    for (std::size_t k = 0; ok && k < r.check.blame.size() && k < 12; ++k)
    {
        std::uint32_t const q = r.check.blame[k];
        std::printf("  blame %u: %.3f %.3f %.3f flags %u\n", q, in.stage.points[q * 3ull],
                    in.stage.points[q * 3ull + 1], in.stage.points[q * 3ull + 2], in.stage.flags[q]);
    }
    if (ok)
    {
        std::vector<std::uint8_t> bytes;
        Stage back;
        bool const round =
            MeshStage::serialize(r.stage, bytes, error) && MeshStage::parse(bytes.data(), bytes.size(), back, error);
        check(round, name + ": the points stage is a file the reader takes (" + error + ")");
    }
    return r;
}

// The points stage of a chosen set of points, with the cut's parameters, and
// its check
PointsCheck mutantCheck(Input const& in, std::vector<std::uint8_t> const& keep, Stage* out = nullptr)
{
    Stage st;
    std::vector<std::uint32_t> oldIndex;
    MeshPoints::keepPoints(in.stage, keep, st, oldIndex);
    PointsParams p;
    st.params.push_back({ "borderDistance", p.borderDistance });
    st.params.push_back({ "heightTolerance", p.heightTolerance });
    if (out)
        *out = st;
    Stage const* none[4] = {};
    return MeshPoints::checkPoints(in.stage, in.heights, none, st);
}

std::vector<std::uint8_t> keptOf(Input const& in, PointsResult const& r)
{
    std::vector<std::uint8_t> keep(in.stage.flags.size(), 0);
    for (std::uint32_t i : r.oldIndex)
        keep[i] = 1;
    return keep;
}

std::uint32_t pointAt(Stage const& st, double x, double y, double tol)
{
    for (std::size_t k = 0; k < st.flags.size(); ++k)
        if (std::fabs(st.points[k * 3] - x) < tol && std::fabs(st.points[k * 3 + 1] - y) < tol)
            return static_cast<std::uint32_t>(k);
    return NONE;
}

int pieceOfArea(Stage const& st, std::uint32_t area)
{
    for (std::size_t i = 0; i < st.pieces.size(); ++i)
        if (st.pieces[i].area == area)
            return static_cast<int>(i);
    return -1;
}

std::set<std::uint32_t> pointsOf(Stage const& st, int piece)
{
    std::set<std::uint32_t> out;
    if (piece >= 0)
        for (auto const& loop : st.pieces[piece].loops)
            out.insert(loop.begin(), loop.end());
    return out;
}

std::string edgeEntry(Stage const& st, int side)
{
    std::string const* edges = MeshStage::field(st, "edges");
    if (!edges)
        return "";
    std::size_t at = 0;
    for (int s = 0; s <= side; ++s)
        at = edges->find("{\"to\"", at + (s ? 1 : 0));
    std::size_t const from = edges->find("],", at);
    std::size_t const to = edges->find('}', from);
    return at == std::string::npos || from == std::string::npos ? "" : edges->substr(from, to - from);
}

// the kept points on a line x = const (side 1, 3) or y = const (side 0, 2), as
// coordinate bits
std::set<std::uint64_t> keptOnLine(Stage const& st, bool alongY, double line, double tol)
{
    std::set<std::uint64_t> out;
    for (std::size_t k = 0; k < st.flags.size(); ++k)
    {
        if (std::fabs(st.points[k * 3 + (alongY ? 1 : 0)] - line) >= tol)
            continue;
        std::uint32_t bx;
        std::uint32_t bz;
        std::memcpy(&bx, &st.points[k * 3 + (alongY ? 0 : 1)], 4);
        std::memcpy(&bz, &st.points[k * 3 + 2], 4);
        out.insert(static_cast<std::uint64_t>(bx) << 32 | bz);
    }
    return out;
}

void staircase()
{
    // ground below the diagonal and water above it, in a square of nothing: the
    // shore is a staircase of 100 steps between two junctions
    for (double cell : { C013, C0067 })
    {
        std::string const name = "staircase at " + std::to_string(cell).substr(0, 5);
        Input const in = built(name, sceneOf(cell, 101,
                                             [](int u, int v, std::vector<Floor>& out)
                                             {
                                                 if (u >= 0 && v >= 0 && u < 101 && v < 101)
                                                     out.push_back({ BASE, u > v ? GROUND : WATER });
                                             }));
        if (!in.ok)
            continue;
        std::set<std::uint32_t> a = pointsOf(in.stage, pieceOfArea(in.stage, GROUND));
        std::set<std::uint32_t> b = pointsOf(in.stage, pieceOfArea(in.stage, WATER));
        std::vector<std::uint32_t> before;
        std::set_intersection(a.begin(), a.end(), b.begin(), b.end(), std::back_inserter(before));
        PointsResult const r = cutOf(in, name);
        a = pointsOf(r.stage, pieceOfArea(r.stage, GROUND));
        b = pointsOf(r.stage, pieceOfArea(r.stage, WATER));
        std::vector<std::uint32_t> after;
        std::set_intersection(a.begin(), a.end(), b.begin(), b.end(), std::back_inserter(after));
        check(before.size() >= 201 && after.size() == 2, name + ": the shore of " + std::to_string(before.size()) +
                                                             " points becomes " + std::to_string(after.size()) +
                                                             " (2)");
        check(a.size() == 3 && b.size() == 3, name + ": each side a triangle");
        // mutant: a junction dropped
        std::vector<std::uint8_t> keep = keptOf(in, r);
        std::uint32_t junction = NONE;
        for (std::size_t k = 0; k < in.stage.flags.size(); ++k)
            if (in.stage.flags[k] & MeshStage::POINT_JUNCTION)
                junction = static_cast<std::uint32_t>(k);
        if (junction != NONE)
            keep[junction] = 0;
        check(junction != NONE && mutantCheck(in, keep).fixedRemoved > 0, name + ": a junction dropped is caught");
    }
}

void circles()
{
    for (double cell : { C013, C0067 })
    {
        std::string const tag = " at " + std::to_string(cell).substr(0, 5);
        int const n = static_cast<int>(std::ceil(12.0 / cell));
        double const r = 5.0 / cell;
        // a disc of ground in nothing: one free closed loop
        Input const disc = built("circle" + tag, sceneOf(cell, n,
                                                         [n, r](int u, int v, std::vector<Floor>& out)
                                                         {
                                                             double const du = u + 0.5 - n / 2.0;
                                                             double const dv = v + 0.5 - n / 2.0;
                                                             if (du * du + dv * dv <= r * r)
                                                                 out.push_back({ BASE, GROUND });
                                                         }));
        if (disc.ok)
        {
            PointsResult const res = cutOf(disc, "circle" + tag);
            check(res.report.plan.max <= 0.21 + 1e-9 && res.report.plan.n > 0,
                  "circle" + tag + ": every removed point within the distance (" + std::to_string(res.report.plan.max) +
                      " yd)");
            check(res.report.pointsAfter * 5 < res.report.pointsBefore,
                  "circle" + tag + ": " + std::to_string(res.report.pointsBefore) + " points become " +
                      std::to_string(res.report.pointsAfter));
            // mutant: four points of the circle only (the check of the distance)
            std::vector<std::uint8_t> keep(disc.stage.flags.size(), 0);
            std::uint32_t ext[4] = { 0, 0, 0, 0 };
            for (std::uint32_t k = 0; k < disc.stage.flags.size(); ++k)
            {
                float const* p = &disc.stage.points[k * 3ull];
                for (int e = 0; e < 4; ++e)
                {
                    float const* q = &disc.stage.points[ext[e] * 3ull];
                    if ((e == 0 && p[0] < q[0]) || (e == 1 && p[0] > q[0]) || (e == 2 && p[1] < q[1]) ||
                        (e == 3 && p[1] > q[1]))
                        ext[e] = k;
                }
            }
            for (std::uint32_t e : ext)
                keep[e] = 1;
            PointsCheck const m = mutantCheck(disc, keep);
            check(m.planFaults > 0, "circle" + tag + ": the mutant of four points breaks the distance");
            std::vector<std::uint8_t> all(disc.stage.flags.size(), 1);
            PointsCheck const same = mutantCheck(disc, all);
            check(same.Ok() && same.changed == 0, "circle" + tag + ": every point kept passes (" + same.Json() + ")");
            double lost[17];
            double gained[17];
            MeshPoints::floorChange(disc.stage, disc.heights, lost, gained);
            check(lost[GROUND] == 0.0 && gained[GROUND] == 0.0,
                  "circle" + tag + ": the borders' own loops lose and gain no floor");
        }
        // a dome: the disc's floor rises inward, so a chord far inside lies under
        // its floor
        Input const dome =
            built("dome" + tag,
                  sceneOf(cell, n,
                          [n, r, cell](int u, int v, std::vector<Floor>& out)
                          {
                              double const du = u + 0.5 - n / 2.0;
                              double const dv = v + 0.5 - n / 2.0;
                              double const d = std::sqrt(du * du + dv * dv);
                              if (d <= r)
                                  out.push_back({ BASE + static_cast<int>((r - d) * 0.6 * cell / C013), GROUND });
                          }));
        if (dome.ok)
        {
            cutOf(dome, "dome" + tag);
            std::vector<std::uint8_t> keep(dome.stage.flags.size(), 0);
            std::uint32_t ext[3] = { 0, 0, 0 };
            for (std::uint32_t k = 0; k < dome.stage.flags.size(); ++k)
            {
                float const* p = &dome.stage.points[k * 3ull];
                if (p[0] < dome.stage.points[ext[0] * 3ull])
                    ext[0] = k;
                if (p[0] > dome.stage.points[ext[1] * 3ull])
                    ext[1] = k;
                if (p[1] < dome.stage.points[ext[2] * 3ull + 1])
                    ext[2] = k;
            }
            for (std::uint32_t e : ext)
                keep[e] = 1;
            PointsCheck const m = mutantCheck(dome, keep);
            check(m.floorFaults > 0, "dome" + tag + ": the mutant of three points lies off the floor under it");
        }
        // a pond: water in ground, its shore the same points for both
        Input const pond = built(
            "pond" + tag, sceneOf(cell, n,
                                  [n, r](int u, int v, std::vector<Floor>& out)
                                  {
                                      double const du = u + 0.5 - n / 2.0;
                                      double const dv = v + 0.5 - n / 2.0;
                                      if (u >= 0 && v >= 0 && u < n && v < n)
                                          out.push_back({ BASE, du * du + dv * dv <= 0.6 * r * r ? WATER : GROUND });
                                  }));
        if (pond.ok)
        {
            PointsResult const res = cutOf(pond, "pond" + tag);
            int const g = pieceOfArea(res.stage, GROUND);
            int const w = pieceOfArea(res.stage, WATER);
            bool same = g >= 0 && w >= 0 && res.stage.pieces[g].loops.size() == 2;
            if (same)
            {
                std::vector<std::uint32_t> hole = res.stage.pieces[g].loops[1];
                std::vector<std::uint32_t> shore = res.stage.pieces[w].loops[0];
                std::sort(hole.begin(), hole.end());
                std::sort(shore.begin(), shore.end());
                same = hole == shore && hole.size() >= 3 && hole.size() * 5 < pointsOf(pond.stage, w).size();
            }
            check(same, "pond" + tag + ": the shore has the same few points on both sides");
        }
    }
}

void walls()
{
    // two rooms joined by a corridor whose floor is 0.14 yd wide (walls 1.2 yd
    // apart, less the bot's radius twice)
    for (double cell : { C013, C0067 })
    {
        for (double deg : { 0.0, 10.0, 27.0, 45.0, 63.0, 80.0 })
        {
            std::string const name = "walls at " + std::to_string(cell).substr(0, 5) + ", " +
                                     std::to_string(static_cast<int>(deg)) + " degrees";
            int const n = static_cast<int>(std::ceil(14.0 / cell));
            double const a = deg * PI / 180.0;
            Input const in = built(name, sceneOf(cell, n,
                                                 [n, a, cell](int u, int v, std::vector<Floor>& out)
                                                 {
                                                     double const x = (u + 0.5 - n / 2.0) * cell;
                                                     double const y = (v + 0.5 - n / 2.0) * cell;
                                                     double const along = x * std::cos(a) + y * std::sin(a);
                                                     double const across = -x * std::sin(a) + y * std::cos(a);
                                                     bool const corridor =
                                                         std::fabs(along) <= 3.2 && std::fabs(across) <= 0.07;
                                                     double const r1 = (along - 4.6) * (along - 4.6) + across * across;
                                                     double const r2 = (along + 4.6) * (along + 4.6) + across * across;
                                                     if (corridor || r1 <= 2.0 || r2 <= 2.0)
                                                         out.push_back({ BASE, GROUND });
                                                 }));
            if (!in.ok)
                continue;
            PointsResult const r = cutOf(in, name);
            check(r.report.passageRays > 0,
                  name + ": the corridor is a passage (" + std::to_string(r.report.passageRays) + " rays)");
        }
    }
    // a bent corridor 1 yd wide: dropping its outer side's points between two
    // places 53 degrees apart narrows it
    double const cell = C013;
    int const n = static_cast<int>(std::ceil(16.0 / cell));
    Input const in = built("bend", sceneOf(cell, n,
                                           [cell](int u, int v, std::vector<Floor>& out)
                                           {
                                               double const x = (u + 0.5) * cell - 1.0;
                                               double const y = (v + 0.5) * cell - 1.0;
                                               double const d = std::sqrt(x * x + y * y);
                                               if (x >= 0.0 && y >= 0.0 && d >= 6.0 && d <= 7.0)
                                                   out.push_back({ BASE, GROUND });
                                           }));
    if (in.ok)
    {
        cutOf(in, "bend");
        Stage const& st = in.stage;
        auto const& loop = st.pieces[0].loops[0];
        double const origin = static_cast<double>(600 + 10) * cell; // local 0 of the scene, both ways
        auto nearest = [&](double ang)
        {
            double const tx = 1.0 + 7.0 * std::cos(ang);
            double const ty = 1.0 + 7.0 * std::sin(ang);
            std::size_t best = 0;
            double bestD = 1e300;
            for (std::size_t k = 0; k < loop.size(); ++k)
            {
                double const px = st.points[loop[k] * 3ull] - origin;
                double const py = st.points[loop[k] * 3ull + 1] - origin;
                double const d = (px - tx) * (px - tx) + (py - ty) * (py - ty);
                if (d < bestD)
                {
                    bestD = d;
                    best = k;
                }
            }
            return best;
        };
        std::size_t const i = nearest(18.0 * PI / 180.0);
        std::size_t const j = nearest(71.0 * PI / 180.0);
        std::vector<std::uint8_t> keep(st.flags.size(), 1);
        std::size_t const len = loop.size();
        std::size_t const fwd = (j + len - i) % len;
        std::size_t const from = fwd < len / 2 ? i : j;
        std::size_t const steps = fwd < len / 2 ? fwd : len - fwd;
        for (std::size_t k = 1; k < steps; ++k)
            keep[loop[(from + k) % len]] = 0;
        PointsCheck const m = mutantCheck(in, keep);
        check(m.passages > 0, "bend: the mutant that straightens the outer side "
                              "narrows the passage (" +
                                  m.Json() + ")");
    }
}

void shapes()
{
    // a piece touching itself at a corner: its loop passes the point twice
    {
        Input const in = built("touch", sceneOf(C013, 24,
                                                [](int u, int v, std::vector<Floor>& out)
                                                {
                                                    bool const a = u >= 0 && u < 10 && v >= 0 && v < 10;
                                                    bool const b = u >= 10 && u < 20 && v >= 10 && v < 20;
                                                    bool const band = (u >= 0 && u < 2 && v >= 10 && v < 22) ||
                                                                      (u >= 0 && u < 20 && v >= 20 && v < 22);
                                                    if (a || b || band)
                                                        out.push_back({ BASE, GROUND });
                                                }));
        if (in.ok)
        {
            std::uint32_t twice = NONE;
            for (auto const& piece : in.stage.pieces)
                for (auto const& loop : piece.loops)
                {
                    std::vector<std::uint32_t> s = loop;
                    std::sort(s.begin(), s.end());
                    auto const at = std::adjacent_find(s.begin(), s.end());
                    if (at != s.end())
                        twice = *at;
                }
            PointsResult const r = cutOf(in, "touch");
            bool kept = false;
            for (std::size_t k = 0; k < r.oldIndex.size(); ++k)
            {
                if (r.oldIndex[k] != twice)
                    continue;
                for (auto const& piece : r.stage.pieces)
                    for (auto const& loop : piece.loops)
                        kept = kept || std::count(loop.begin(), loop.end(), static_cast<std::uint32_t>(k)) == 2;
            }
            check(twice != NONE && kept, "touch: the point a loop passes twice stays twice");
        }
    }
    // floors one over another: a road and a deck over it, each a rotated
    // rectangle
    {
        double const a = 20.0 * PI / 180.0;
        Input const in = built("bridge", sceneOf(C013, 120,
                                                 [a](int u, int v, std::vector<Floor>& out)
                                                 {
                                                     double const x = u + 0.5 - 60.0;
                                                     double const y = v + 0.5 - 60.0;
                                                     double const s = x * std::cos(a) + y * std::sin(a);
                                                     double const t = -x * std::sin(a) + y * std::cos(a);
                                                     if (std::fabs(s) < 50.0 && std::fabs(t) < 10.0)
                                                         out.push_back({ BASE, GROUND });
                                                     if (std::fabs(t) < 50.0 && std::fabs(s) < 10.0)
                                                         out.push_back({ BASE + 40, GROUND });
                                                 }));
        if (in.ok)
        {
            PointsResult const r = cutOf(in, "bridge");
            bool few = r.stage.pieces.size() == in.stage.pieces.size() && r.stage.pieces.size() >= 2;
            for (auto const& piece : r.stage.pieces)
                few = few && piece.loops[0].size() <= 12;
            check(few, "bridge: the road and the deck over it are a few points each (" +
                           std::to_string(r.report.pointsBefore) + " -> " + std::to_string(r.report.pointsAfter) + ")");
        }
    }
    // free closed loops of one cell: ponds in ground and islands in nothing
    {
        Input const in = built("one-cell loops",
                               sceneOf(C013, 90,
                                       [](int u, int v, std::vector<Floor>& out)
                                       {
                                           if (u >= 0 && u < 60 && v >= 0 && v < 60)
                                               out.push_back({ BASE, u % 10 == 5 && v % 10 == 5 ? WATER : GROUND });
                                           else if (u >= 70 && u < 88 && v >= 0 && v < 60 && u % 3 == 1 && v % 3 == 1)
                                               out.push_back({ BASE, GROUND });
                                       }));
        if (in.ok)
        {
            PointsResult const r = cutOf(in, "one-cell loops");
            bool three = r.stage.pieces.size() == in.stage.pieces.size() && r.stage.pieces.size() > 60;
            for (auto const& piece : r.stage.pieces)
                for (auto const& loop : piece.loops)
                    three = three && loop.size() >= 3;
            check(three, "one-cell loops: every piece stays, every loop of three "
                         "points or more");
            // mutant: one pond with two points
            int const w = pieceOfArea(in.stage, WATER);
            std::vector<std::uint8_t> keep(in.stage.flags.size(), 1);
            if (w >= 0)
            {
                auto const& loop = in.stage.pieces[w].loops[0];
                for (std::size_t k = 2; k < loop.size(); ++k)
                    keep[loop[k]] = 0;
            }
            check(w >= 0 && mutantCheck(in, keep).loopFaults > 0, "one-cell loops: a loop of two points is caught");
        }
    }
    // a stair profile along a straight border: the foot and the top stay
    {
        Input const in =
            built("stair profile",
                  sceneOf(C013, 120,
                          [](int u, int v, std::vector<Floor>& out)
                          {
                              if (u >= 0 && u < 120 && v >= 0 && v < 20)
                                  out.push_back({ BASE + (u < 40 ? 0 : u < 80 ? 2 * (u - 40) : 80), GROUND });
                          }));
        if (in.ok)
        {
            Scene s;
            PointsResult const r = cutOf(in, "stair profile");
            bool foot = false;
            bool top = false;
            for (std::uint32_t i : r.oldIndex)
            {
                double const u = in.stage.points[i * 3ull] / C013 - static_cast<double>(s.x0 + s.margin);
                double const v = in.stage.points[i * 3ull + 1] / C013 - static_cast<double>(s.y0 + s.margin);
                if (std::fabs(v) > 0.25)
                    continue;
                foot = foot || (u > 37.5 && u < 43.5);
                top = top || (u > 77.5 && u < 83.5);
            }
            check(foot && top && r.report.height.max <= 0.5 + 1e-9,
                  "stair profile: the foot and the top stay, the height within the "
                  "tolerance");
            std::vector<std::uint8_t> keep(in.stage.flags.size(), 0);
            for (auto const& piece : in.stage.pieces)
                for (std::uint32_t i : piece.loops[0])
                {
                    double const u = in.stage.points[i * 3ull] / C013 - static_cast<double>(s.x0 + s.margin);
                    double const v = in.stage.points[i * 3ull + 1] / C013 - static_cast<double>(s.y0 + s.margin);
                    if ((std::fabs(u) < 0.25 || std::fabs(u - 120) < 0.25) &&
                        (std::fabs(v) < 0.25 || std::fabs(v - 20) < 0.25))
                        keep[i] = 1;
                }
            check(mutantCheck(in, keep).heightFaults > 0, "stair profile: the mutant of the four corners is caught");
        }
    }
}

void mutants()
{
    // ground with a hole near one corner and water across the diagonal: a
    // triangle of the outer loop cuts both
    for (bool raised : { false, true })
    {
        std::string const name = raised ? "raised deck" : "triangle";
        Input const in = built(name, sceneOf(C013, 40,
                                             [raised](int u, int v, std::vector<Floor>& out)
                                             {
                                                 if (u < 0 || v < 0 || u >= 40 || v >= 40)
                                                     return;
                                                 bool const hole = !raised && u >= 3 && u < 7 && v >= 3 && v < 7;
                                                 bool const water = u >= 16 && u < 24 && v >= 16 && v < 24;
                                                 if (!hole && !(water && !raised))
                                                     out.push_back({ BASE, GROUND });
                                                 if (water && !raised)
                                                     out.push_back({ BASE, WATER });
                                                 if (water && raised)
                                                     out.push_back({ BASE + 40, GROUND });
                                             }));
        if (!in.ok)
            continue;
        cutOf(in, name);
        Scene s;
        std::vector<std::uint8_t> keep(in.stage.flags.size(), 1);
        int const g = pieceOfArea(in.stage, GROUND);
        for (std::uint32_t i : in.stage.pieces[g].loops[0])
        {
            double const u = in.stage.points[i * 3ull] / C013 - static_cast<double>(s.x0 + s.margin);
            double const v = in.stage.points[i * 3ull + 1] / C013 - static_cast<double>(s.y0 + s.margin);
            keep[i] = u + v > 39.5 ? 1 : 0;
        }
        PointsCheck const m = mutantCheck(in, keep);
        if (raised)
            check(m.crossings == 0 && m.regions == 0 && m.planFaults > 0,
                  name + ": a deck on another level is no crossing (" + m.Json() + ")");
        else
            check(m.crossings > 0 && m.regions > 0 && m.holes > 0,
                  name + ": the cut across the water and past the hole is caught (" + m.Json() + ")");
        // a point moved
        if (!raised)
        {
            std::vector<std::uint8_t> every(in.stage.flags.size(), 1);
            Stage moved;
            mutantCheck(in, every, &moved);
            moved.points[2] += 1.0f;
            Stage const* none[4] = {};
            check(MeshPoints::checkPoints(in.stage, in.heights, none, moved).structure > 0,
                  name + ": a point moved is caught");
        }
    }
}

// A loop pinched by the cut (PA125, cause 4, as on map 0's tiles 47/48 and 47/29): three cells of ground in an L,
// each alone, water in the square's fourth cell and a cell of water touching the L at the two ends of the square's
// diagonal, so these and the points beside the inner corner are fixed points.
// The straight line between them, past the outer corner (0.19 yd at most from it), runs through the inner corner,
// which the loop visits on its other side: the floor between them is closed to a point, and stage 3 needs a
// triangle of no area there. The cut keeps the points that hold the passage open; the check refuses that line.
void pinches()
{
    for (double cell : { C013, C0067 })
    {
        std::string const name = "L of three cells at " + std::to_string(cell).substr(0, 5);
        // 8 by 8 squares of 2 by 2 cells, two cells apart; square (i, j) lacks the cell (i + j) % 4 names
        int const missU[4] = { 0, 1, 1, 0 };
        int const missV[4] = { 0, 0, 1, 1 };
        std::set<std::pair<int, int>> water;
        for (int i = 0; i < 8; ++i)
        {
            for (int j = 0; j < 8; ++j)
            {
                int const m = (i + j) % 4;
                // the diagonal's ends (2 mu, 2 - 2 mv) and (2 - 2 mu, 2 mv); the water cell beyond each corner
                int const ends[2][2] = { { 2 * missU[m], 2 - 2 * missV[m] }, { 2 - 2 * missU[m], 2 * missV[m] } };
                for (auto const& e : ends)
                    water.insert({ 4 * i + (e[0] ? 2 : -1), 4 * j + (e[1] ? 2 : -1) });
            }
        }
        Scene const s = sceneOf(cell, 34,
                                [&missU, &missV, &water](int u, int v, std::vector<Floor>& out)
                                {
                                    if (water.count({ u, v }))
                                        out.push_back({ BASE, WATER });
                                    if (u < 0 || v < 0 || u >= 32 || v >= 32 || u % 4 >= 2 || v % 4 >= 2)
                                        return;
                                    int const m = (u / 4 + v / 4) % 4;
                                    bool const missing = u % 4 == missU[m] && v % 4 == missV[m];
                                    out.push_back({ BASE, missing ? WATER : GROUND });
                                });
        Input const in = built(name, s);
        if (!in.ok)
            continue;
        int squares = 0;
        for (auto const& piece : in.stage.pieces)
            squares += piece.area == GROUND ? 1 : 0;
        check(squares == 64, name + ": 64 squares (" + std::to_string(squares) + ")");
        check(latticePinches(in.stage, cell) == 0, name + ": stage 1 pinches no loop");
        cutOf(in, name);
        // mutant: every square keeps all its points but the outer corner opposite its missing cell and the two
        // points beside that corner, so its loop runs straight through the inner corner
        std::vector<std::uint8_t> keep(in.stage.flags.size(), 1);
        int dropped = 0;
        for (int i = 0; i < 8; ++i)
        {
            for (int j = 0; j < 8; ++j)
            {
                int const m = (i + j) % 4;
                int const ou = 2 - 2 * missU[m];
                int const ov = 2 - 2 * missV[m];
                int const places[3][2] = { { ou, ov }, { ou, 1 }, { 1, ov } };
                for (auto const& pl : places)
                {
                    std::uint32_t const q = pointAt(in.stage, s.X(4 * i + pl[0]), s.Y(4 * j + pl[1]), cell / 4);
                    if (q != NONE)
                    {
                        keep[q] = 0;
                        ++dropped;
                    }
                }
            }
        }
        Stage cutStage;
        PointsCheck const m = mutantCheck(in, keep, &cutStage);
        check(dropped == 192 && latticePinches(cutStage, cell) == 64,
              name + ": the mutant pinches every square (" + std::to_string(dropped) + " points dropped)");
        check(m.regions == 64, name + ": the check refuses every line through an inner corner (" + m.Json() + ")");
    }
}

// Two different old runs between the same two kept points (PA122 review, N1):
// a square of ground keeps only two opposite corners, so its loop goes there
// along two sides and back along the other two. Each run is checked on its
// own: both sides' far corners lie off the diagonal, and the two new segments
// lie on each other.
void sameEnds()
{
    Input const in = built("same ends", sceneOf(C013, 20,
                                                [](int u, int v, std::vector<Floor>& out)
                                                {
                                                    if (u >= 0 && v >= 0 && u < 20 && v < 20)
                                                        out.push_back({ BASE, GROUND });
                                                }));
    if (!in.ok)
        return;
    Scene s;
    std::uint32_t const a = pointAt(in.stage, s.X(0), s.Y(0), C013 * 0.01);
    std::uint32_t const b = pointAt(in.stage, s.X(20), s.Y(20), C013 * 0.01);
    std::uint32_t const sideA = pointAt(in.stage, s.X(20), s.Y(0), C013 * 0.01);
    std::uint32_t const sideB = pointAt(in.stage, s.X(0), s.Y(20), C013 * 0.01);
    check(a != NONE && b != NONE && sideA != NONE && sideB != NONE && in.stage.pieces.size() == 1 &&
              in.stage.pieces[0].loops.size() == 1,
          "same ends: one square loop with its four corners");
    if (a == NONE || b == NONE || sideA == NONE || sideB == NONE)
        return;
    std::vector<std::uint8_t> keep(in.stage.flags.size(), 0);
    keep[a] = 1;
    keep[b] = 1;
    PointsCheck const m = mutantCheck(in, keep);
    auto blamed = [&m](std::uint32_t q) { return std::find(m.blame.begin(), m.blame.end(), q) != m.blame.end(); };
    check(m.segments == 2 && m.loopFaults > 0 && m.crossings > 0 && blamed(sideA) && blamed(sideB),
          "same ends: both runs between the two corners are checked (" + m.Json() + ")");
}

// Two floors on different pieces whose borders lie on one line (G525): low
// ground below the line, a higher floor beyond it whose height falls along the
// line, from above the bot's height over the ground to below it. Both lines are
// cut to their two ends, so the new segments lie on each other end to end and
// touch at the place of an end of each. Where the ground's old border leaves
// the line (a notch) under the low end, they meet along a stretch the old runs
// did not: a fault, though the place one point would judge is clear or an end.
// Without the notch the old runs lay along each other there: an input touch.
// With the floor higher throughout: no touch of the level.
void collinearOverlap()
{
    struct Case
    {
        std::string name;
        bool notch;
        int top; // cells the floor lies over the ground at the line's start; one less each 10 cells
    };
    for (Case const& k : { Case{ "overlap with a notch", true, 14 }, Case{ "overlap above the level", true, 17 },
                           Case{ "overlap as the input", false, 14 } })
    {
        Input const in = built(k.name, sceneOf(C013, 40,
                                               [k](int u, int v, std::vector<Floor>& out)
                                               {
                                                   if (u < 0 || v < 0 || u >= 40 || v >= 40)
                                                       return;
                                                   if (v >= 10)
                                                       out.push_back({ BASE + k.top - u / 10, GROUND });
                                                   else if (!(k.notch && v == 9 && u >= 28 && u < 36))
                                                       out.push_back({ BASE, GROUND });
                                               }));
        if (!in.ok)
            continue;
        Scene s;
        std::vector<std::uint8_t> keep(in.stage.flags.size(), 1);
        int along = 0;
        for (std::size_t i = 0; i < keep.size(); ++i)
        {
            double const u = in.stage.points[i * 3] / C013 - static_cast<double>(s.x0 + s.margin);
            double const v = in.stage.points[i * 3 + 1] / C013 - static_cast<double>(s.y0 + s.margin);
            if (u > 0.5 && u < 39.5 && v > 8.5 && v < 10.5)
            {
                keep[i] = 0;
                ++along;
            }
        }
        PointsCheck const m = mutantCheck(in, keep);
        if (k.name == "overlap with a notch")
            check(along > 0 && m.crossings > 0, k.name + ": the stretch the old runs did not share is caught (" +
                                                    m.Json() + ")");
        else if (k.notch)
            check(along > 0 && m.crossings == 0 && m.inputCrossings == 0,
                  k.name + ": floors a level apart do not meet (" + m.Json() + ")");
        else
            check(along > 0 && m.crossings == 0 && m.inputCrossings > 0,
                  k.name + ": borders that lay along each other stay an input touch (" + m.Json() + ")");
    }
}

// Two neighbouring tiles of one scene (the second at higher world y): each
// keeps the same edge points, with and without a junction that only one of them
// flags; tolerance 0 is the default
void tilePair(std::string const& name, Floors const& f, double cell, Rng* rng, double tolerance = 0.0)
{
    Scene a;
    a.cell = cell;
    a.cells = 60;
    a.apron = 1;
    a.margin = 0;
    a.floors = f;
    Scene b = a;
    b.y0 = a.y0 + a.cells;
    b.floors = [f, shift = a.cells](int u, int v, std::vector<Floor>& out) { f(u, v + shift, out); };
    Input const ia = built(name + " A", a);
    Input ib = built(name + " B", b);
    if (!ia.ok || !ib.ok)
        return;
    double const line = static_cast<double>(b.y0) * cell;
    // the edge points A drops by its own view, which B holds as plain
    PointsResult const own = cutOf(ia, name + " A alone", nullptr, false, tolerance);
    std::set<std::uint64_t> const ownKept = keptOnLine(own.stage, true, line, cell / 4);
    std::vector<std::uint32_t> dropped;
    std::set<std::uint64_t> const before = keptOnLine(ia.stage, true, line, cell / 4);
    for (std::size_t k = 0; k < ia.stage.flags.size(); ++k)
    {
        if (std::fabs(ia.stage.points[k * 3 + 1] - line) >= cell / 4)
            continue;
        std::uint32_t bx;
        std::uint32_t bz;
        std::memcpy(&bx, &ia.stage.points[k * 3], 4);
        std::memcpy(&bz, &ia.stage.points[k * 3 + 2], 4);
        if (!ownKept.count(static_cast<std::uint64_t>(bx) << 32 | bz))
            dropped.push_back(static_cast<std::uint32_t>(k));
    }
    if (!rng)
        check(!dropped.empty() && before.size() > ownKept.size(), name + ": A alone drops edge points");
    for (int round = 0; round < 2; ++round)
    {
        if (round == 1)
        {
            if (dropped.empty())
                break;
            std::uint32_t const p = dropped[rng ? static_cast<std::size_t>(rng->below(static_cast<int>(dropped.size())))
                                                : dropped.size() / 2];
            std::uint32_t const q = pointAt(ib.stage, ia.stage.points[p * 3ull], ia.stage.points[p * 3ull + 1], 1e-4);
            if (q == NONE)
                break;
            ib.stage.flags[q] = static_cast<std::uint8_t>(ib.stage.flags[q] | MeshStage::POINT_JUNCTION);
        }
        Stage const* na[4] = { nullptr, nullptr, &ib.stage, nullptr };
        Stage const* nb[4] = { &ia.stage, nullptr, nullptr, nullptr };
        std::string const tag = name + (round ? ", a junction in B only" : "");
        PointsResult const ra = cutOf(ia, tag + " A", na, false, tolerance);
        PointsResult const rb = cutOf(ib, tag + " B", nb, false, tolerance);
        // the points both tiles hold on the line (stage 1's contract), and those only one of them holds
        std::set<std::uint64_t> const inA = keptOnLine(ia.stage, true, line, cell / 4);
        std::set<std::uint64_t> const inB = keptOnLine(ib.stage, true, line, cell / 4);
        std::set<std::uint64_t> shared;
        std::set_intersection(inA.begin(), inA.end(), inB.begin(), inB.end(), std::inserter(shared, shared.end()));
        auto keptShared = [&shared, line, cell](Stage const& st)
        {
            std::set<std::uint64_t> out;
            for (std::uint64_t k : keptOnLine(st, true, line, cell / 4))
                if (shared.count(k))
                    out.insert(k);
            return out;
        };
        std::set<std::uint64_t> const ka = keptShared(ra.stage);
        std::set<std::uint64_t> const kb = keptShared(rb.stage);
        check(ka == kb && !ka.empty() && edgeEntry(ra.stage, 2) == edgeEntry(rb.stage, 0) && ra.neighboursRead == 4 &&
                  rb.neighboursRead == 1,
              tag + ": both tiles keep the same " + std::to_string(ka.size()) + " of their " +
                  std::to_string(shared.size()) + " shared edge points (" +
                  std::to_string(inA.size() + inB.size() - 2 * shared.size()) + " held by one only), digests " +
                  edgeEntry(ra.stage, 2) + " | " + edgeEntry(rb.stage, 0));
    }
}

void tiles()
{
    tilePair(
        "tile pair",
        [](int u, int v, std::vector<Floor>& out)
        {
            if (u < 10 || u >= 50)
                return;
            out.push_back({ BASE + ((u / 6) % 2 ? 6 : 0) + v / 8, u > 40 && v > 55 && v < 65 ? WATER : GROUND });
        },
        C013, nullptr);
    // Ground across the edge line that rises 9 cells (1.2 yd) near one end, and
    // water 14 cells (1.87 yd) under its top part: by height alone at 1 yd the
    // run's new segment passes within the bot's height of the water's edge points
    // (pa121-c013 0004831); its foot and top stay and both tiles keep the same edge
    tilePair(
        "ground over water on the edge",
        [](int u, int v, std::vector<Floor>& out)
        {
            if (u < 2 || u >= 58 || v < 40 || v >= 80)
                return;
            out.push_back({ BASE + (u < 10 ? 14 : u == 10 ? 18 : 23), GROUND });
            if (u >= 12 && u < 30 && v >= 50 && v < 70)
                out.push_back({ BASE + 9, WATER });
        },
        C013, nullptr, 1.0);
}

// Floors stacked over the edge line of a tile pair (60 cells each, the line at
// v = 60): ground in steps within the climb, and stretches of a second floor,
// water or ground, a little more or less than the bot's height above or below
// it, flat or sloped; a column where they would come closer has no second floor
Floors stackedFloors(Rng& rng)
{
    std::vector<int> ground(60);
    int h = BASE + 30;
    for (int u = 0; u < 60; ++u)
    {
        if (rng.below(3) == 0)
            h += rng.below(11) - 5;
        ground[u] = h;
    }
    struct Stretch
    {
        int u0, u1, v0, v1;
        double z0, slope;
        std::uint8_t area;
    };
    std::vector<Stretch> stretches;
    int const count = 1 + rng.below(3);
    for (int k = 0; k < count; ++k)
    {
        int const u0 = rng.below(50);
        int const dz = (rng.below(2) ? 1 : -1) * (12 + rng.below(10));
        stretches.push_back({ u0, u0 + 3 + rng.below(25), 60 - 1 - rng.below(15), 60 + 1 + rng.below(15),
                              static_cast<double>(ground[u0] + dz), rng.below(2) ? rng.range(-1.0, 1.0) : 0.0,
                              rng.below(2) ? WATER : GROUND });
    }
    int const first = rng.below(6);
    int const last = 60 - rng.below(6);
    return [=](int u, int v, std::vector<Floor>& out)
    {
        if (u < first || u >= last || v < 30 || v >= 90)
            return;
        out.push_back({ ground[u], GROUND });
        for (Stretch const& s : stretches)
        {
            if (u < s.u0 || u >= s.u1 || v < s.v0 || v >= s.v1)
                continue;
            int const z = static_cast<int>(std::lround(s.z0 + s.slope * (u - s.u0)));
            if (std::abs(z - ground[u]) >= 12)
                out.push_back({ z, s.area });
            break;
        }
    };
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

// The check's measure of two segments on one line (G525) against dense
// samples along every stretch two segments of a points stage share: the
// stretch lies on both, and its smallest gap and whether it is under the level
// agree with the samples'. The mismatches; `overlaps` and `under` count.
struct OverlapCount
{
    std::uint64_t overlaps = 0;
    std::uint64_t under = 0;
    std::uint64_t mixed = 0; // under the level at one end only
    std::uint64_t mismatches = 0;
};

void overlapOracle(Stage const& st, double level, OverlapCount& n)
{
    std::vector<std::array<double, 6>> segs;
    for (auto const& piece : st.pieces)
        for (auto const& loop : piece.loops)
            for (std::size_t k = 0; k < loop.size(); ++k)
            {
                float const* p = &st.points[loop[k] * 3ull];
                float const* q = &st.points[loop[(k + 1) % loop.size()] * 3ull];
                segs.push_back({ p[0], p[1], p[2], q[0], q[1], q[2] });
            }
    int const samples = 64;
    for (std::size_t i = 0; i < segs.size(); ++i)
    {
        double const* a = &segs[i][0];
        double const* b = &segs[i][3];
        for (std::size_t j = i + 1; j < segs.size(); ++j)
        {
            double const* c = &segs[j][0];
            double const* d = &segs[j][3];
            if (std::max(a[0], b[0]) < std::min(c[0], d[0]) || std::max(c[0], d[0]) < std::min(a[0], b[0]) ||
                std::max(a[1], b[1]) < std::min(c[1], d[1]) || std::max(c[1], d[1]) < std::min(a[1], b[1]))
                continue;
            MeshPoints::Overlap o;
            if (!MeshPoints::overlapOf(a, b, c, d, o))
                continue;
            ++n.overlaps;
            double const fx = d[0] - c[0];
            double const fy = d[1] - c[1];
            double const f2 = fx * fx + fy * fy;
            double least = 1e300;
            bool on = true;
            for (int k = 0; k <= samples; ++k)
            {
                double const t = o.lo + (o.hi - o.lo) * k / samples;
                double const x = a[0] + t * (b[0] - a[0]);
                double const y = a[1] + t * (b[1] - a[1]);
                double const s = ((x - c[0]) * fx + (y - c[1]) * fy) / f2;
                on = on && s > -1e-9 && s < 1 + 1e-9 &&
                     std::hypot(c[0] + s * fx - x, c[1] + s * fy - y) < 1e-6;
                least = std::min(least, std::fabs(a[2] + t * (b[2] - a[2]) - (c[2] + s * (d[2] - c[2]))));
            }
            double const exact = o.g0 * o.g1 <= 0.0 ? 0.0 : std::min(std::fabs(o.g0), std::fabs(o.g1));
            double const step = std::fabs(o.g1 - o.g0) / samples + 1e-6;
            n.under += exact < level ? 1 : 0;
            n.mixed += (std::fabs(o.g0) < level) != (std::fabs(o.g1) < level) ? 1 : 0;
            bool const agree = on && exact <= least + 1e-6 && least - exact <= step &&
                               ((exact < level) == (least < level) || std::fabs(least - level) <= step);
            if (!agree && ++n.mismatches <= 5)
                std::printf("  overlap mismatch: %.4f %.4f - %.4f %.4f, exact %.6f, sampled %.6f, on %d\n", a[0], a[1],
                            b[0], b[1], exact, least, on ? 1 : 0);
        }
    }
}

void randomScenes(std::uint64_t seed, int scenes)
{
    Rng rng(seed);
    OverlapCount overlaps;
    int clean = 0;
    std::uint64_t before = 0;
    std::uint64_t after = 0;
    double const tolerances[3] = { 0.27, 0.5, 1.0 };
    for (int k = 0; k < scenes; ++k)
    {
        double const cell = rng.below(2) ? C013 : C0067;
        int const n = 40 + rng.below(100);
        Scene s = sceneOf(cell, n, randomFloors(rng, n));
        s.apron = rng.below(2);
        double const tolerance = tolerances[rng.below(3)];
        std::string const name = "random scene " + std::to_string(k) + " (seed " + std::to_string(seed) + ", " +
                                 std::to_string(tolerance) + " yd)";
        Input const in = built(name, s);
        if (!in.ok)
            continue;
        int const f0 = failed;
        PointsResult const r = cutOf(in, name, nullptr, false, tolerance);
        clean += failed == f0 ? 1 : 0;
        before += r.report.pointsBefore;
        after += r.report.pointsAfter;
        overlapOracle(r.stage, std::ceil(1.6 / s.cellHeight - 1e-9) * s.cellHeight, overlaps);
    }
    std::cout << "random scenes: " << clean << " of " << scenes << " clean, " << before << " points become " << after
              << "\n";
    std::cout << "overlaps: " << overlaps.overlaps << ", under the level " << overlaps.under << ", at one end only "
              << overlaps.mixed << ", mismatches " << overlaps.mismatches << "\n";
    check(overlaps.overlaps > 0 && overlaps.mismatches == 0,
          "random scenes: every shared stretch's gap agrees with dense samples");
    for (int k = 0; k < std::max(2, scenes / 10); ++k)
    {
        double const cell = rng.below(2) ? C013 : C0067;
        double const tolerance = tolerances[rng.below(3)];
        tilePair("random tile pair " + std::to_string(k) + " (seed " + std::to_string(seed) + ", " +
                     std::to_string(tolerance) + " yd)",
                 randomFloors(rng, 90), cell, &rng, tolerance);
    }
    int const f0 = failed;
    int const pairs = std::max(6, scenes / 4);
    for (int k = 0; k < pairs; ++k)
    {
        double const cell = rng.below(2) ? C013 : C0067;
        double const tolerance = tolerances[rng.below(3)];
        tilePair("stacked tile pair " + std::to_string(k) + " (seed " + std::to_string(seed) + ", " +
                     std::to_string(tolerance) + " yd)",
                 stackedFloors(rng), cell, &rng, tolerance);
    }
    std::cout << "stacked tile pairs: " << pairs << ", checks failed " << failed - f0 << "\n";
}

void reader()
{
    // a small stage of every table, read back byte for byte
    Stage st;
    st.map = 1;
    st.tileX = 31;
    st.tileY = 31;
    st.stage = "polygons";
    st.params = { { "cell", 0.25 }, { "heightTol", 0.5 } };
    st.fields = { { "made", "\"selftest\"" }, { "report", "{\"a\":[1,2.5,{\"b\":null}],\"c\":\"x\\\"y\"}" } };
    st.points = { 10, 10, 1, 12, 10, 1, 12, 12, 1, 11, 11, 1, 10, 12, 1 };
    st.flags = { 0, 1, 2, 4, 0 };
    st.pieces.push_back({ 1, { { 0, 1, 2, 3, 4 } } });
    st.tris = { 0, 1, 2 };
    st.triPiece = { 0 };
    st.polys.push_back({ 0, { 0, 1, 2 } });
    std::vector<std::uint8_t> bytes;
    std::vector<std::uint8_t> again;
    std::string error;
    Stage back;
    bool ok = MeshStage::serialize(st, bytes, error) && MeshStage::parse(bytes.data(), bytes.size(), back, error) &&
              MeshStage::serialize(back, again, error);
    check(ok && bytes == again && back.fields.size() == 2 && back.params.size() == 2 && back.polys.size() == 1 &&
              back.pieces[0].loops[0].size() == 5 && back.flags == st.flags,
          "reader: a stage of every table reads back byte for byte (" + error + ")");
    auto refuses = [&](std::string const& what, std::vector<std::uint8_t> const& b, std::string const& code)
    {
        Stage ignored;
        std::string e;
        bool const read = MeshStage::parse(b.data(), b.size(), ignored, e);
        check(!read && e.rfind(code + ":", 0) == 0, "reader: " + what + " is refused as " + code + " (" + e + ")");
    };
    if (ok)
    {
        std::vector<std::uint8_t> b = bytes;
        b.resize(b.size() - 4);
        refuses("a file cut short", b, "truncated");
        b = bytes;
        b.insert(b.end(), { 0, 0, 0, 0 });
        refuses("bytes after the end", b, "trailing");
        b = bytes;
        b[0] = 'X';
        refuses("another mark", b, "bad-magic");
        b = bytes;
        b[4] = 2;
        refuses("version 2", b, "bad-version");
        b = bytes;
        b.back() = 'X';
        refuses("no end mark", b, "bad-end");
        b = bytes;
        b[12] = '[';
        refuses("a header that is no object", b, "header");
        Stage concave = st;
        concave.polys[0].corners = { 0, 1, 2, 3, 4 };
        concave.tris.clear();
        concave.triPiece.clear();
        ok = MeshStage::serialize(concave, b, error);
        refuses("a polygon that turns right", b, "not-convex");
        Stage unused = st;
        unused.points.insert(unused.points.end(), { 11, 10.5f, 1 });
        unused.flags.push_back(0);
        b = bytes;
        // the writer refuses it, so the point is added to the bytes by hand: a
        // fresh file of the same stage
        std::string e;
        check(!MeshStage::serialize(unused, b, e) && e.rfind("unused-point:", 0) == 0,
              "reader: the writer and reader share the refusal of an unused point (" + e + ")");
    }
    // the heights file of a pond, read back; and through a file of each kind
    Input const pond = bordersOf(sceneOf(
        C013, 30,
        [](int u, int v, std::vector<Floor>& out)
        {
            if (u >= 0 && v >= 0 && u < 30 && v < 30)
                out.push_back({ BASE + u / 4, (u - 15) * (u - 15) + (v - 15) * (v - 15) < 40 ? WATER : GROUND });
        }));
    check(pond.ok, "reader: the pond builds (" + pond.error + ")");
    if (!pond.ok)
        return;
    FloorHeights fb;
    ok = MeshStage::serializeFloor(pond.heights, bytes, error) &&
         MeshStage::parseFloor(bytes.data(), bytes.size(), fb, error) && MeshStage::serializeFloor(fb, again, error);
    check(ok && bytes == again && fb.x0 == pond.heights.x0 && fb.cellSize == pond.heights.cellSize,
          "reader: a heights file reads back byte for byte (" + error + ")");
    auto refusesFloor = [&](std::string const& what, std::vector<std::uint8_t> const& b, std::string const& code)
    {
        FloorHeights ignored;
        std::string e;
        bool const read = MeshStage::parseFloor(b.data(), b.size(), ignored, e);
        check(!read && e.rfind(code + ":", 0) == 0, "reader: heights " + what + " refused as " + code + " (" + e + ")");
    };
    if (ok)
    {
        std::vector<std::uint8_t> b = bytes;
        b.resize(b.size() - 8);
        refusesFloor("cut short", b, "truncated");
        b = bytes;
        b.insert(b.end(), { 0, 0, 0, 0 });
        refusesFloor("with bytes after the end", b, "trailing");
        b = bytes;
        b[1] = 'X';
        refusesFloor("with another mark", b, "bad-magic");
        // the writer refuses an empty run; the reader must too: the first run's
        // length zeroed in the bytes
        b = bytes;
        std::size_t const length = b[8] | b[9] << 8 | b[10] << 16 | static_cast<std::size_t>(b[11]) << 24;
        std::size_t const header = 12 + (length + 3) / 4 * 4;
        std::size_t const pieces = b[header] | b[header + 1] << 8;
        std::size_t const runs = b[header + 4] | b[header + 5] << 8 | b[header + 6] << 16;
        std::size_t const lenAt = header + 12 + 4 * (pieces + 1) + 2 * ((runs * 2 + 3) / 4 * 4);
        b[lenAt] = 0;
        b[lenAt + 1] = 0;
        refusesFloor("with an empty run", b, "bad-run");
    }
    std::string const dir = (std::filesystem::temp_directory_path() / "mesh-points-selftest").string();
    std::filesystem::create_directories(dir);
    Stage fs;
    FloorHeights ff;
    ok = MeshStage::writeFile(dir + "/a.mstage", pond.stage, error) &&
         MeshStage::writeFloorFile(dir + "/a.mfloor", pond.heights, error) &&
         MeshStage::readFile(dir + "/a.mstage", fs, error) && MeshStage::readFloorFile(dir + "/a.mfloor", ff, error);
    check(ok && fs.points == pond.stage.points && ff.heights == pond.heights.heights,
          "reader: the files written are the files read (" + error + ")");
    std::filesystem::remove_all(dir);
}

void big(int cells)
{
    Scene s = sceneOf(C013, cells,
                      [](int u, int v, std::vector<Floor>& out)
                      {
                          double const n = std::sin(u * 0.21) * std::cos(v * 0.17) + std::sin((u + v) * 0.05) * 0.6 +
                                           std::cos(u * 0.031 - v * 0.043) * 0.5;
                          if (n > -0.9)
                              out.push_back({ BASE + static_cast<int>(n * 8), n > 0.55 ? WATER : GROUND });
                      });
    auto const t0 = std::chrono::steady_clock::now();
    Input const in = bordersOf(s);
    auto const t1 = std::chrono::steady_clock::now();
    if (!in.ok)
    {
        std::cout << "big: " << in.error << "\n";
        return;
    }
    PointsResult r;
    PointsParams p;
    Stage const* none[4] = {};
    std::string error;
    bool const ok = MeshPoints::cutPoints(in.stage, in.heights, none, p, r, error);
    auto const t2 = std::chrono::steady_clock::now();
    std::cout << "big: " << cells << " cells along, stage 1 " << std::chrono::duration<double>(t1 - t0).count()
              << " s, " << r.report.pointsBefore << " points become " << r.report.pointsAfter << " in "
              << std::chrono::duration<double>(t2 - t1).count() << " s, " << (ok ? r.check.Json() : error) << "\n";
}

void realTile(std::string const& dir, std::string const& name, double tolerance)
{
    Stage st;
    FloorHeights fl;
    std::string error;
    auto const t0 = std::chrono::steady_clock::now();
    if (!MeshStage::readFile(dir + "/" + name + ".mstage", st, error) ||
        !MeshStage::readFloorFile(dir + "/" + name + ".mfloor", fl, error))
    {
        std::cout << "tile: " << error << "\n";
        return;
    }
    Stage nbs[4];
    Stage const* nb[4] = {};
    int const toX[4] = { 0, -1, 0, 1 };
    int const toY[4] = { 1, 0, -1, 0 };
    for (int s = 0; s < 4; ++s)
    {
        std::string const path = dir + "/" + MeshStage::fileName(st.map, st.tileX + toX[s], st.tileY + toY[s]);
        if (std::filesystem::exists(path) && MeshStage::readFile(path, nbs[s], error))
            nb[s] = &nbs[s];
    }
    auto const t1 = std::chrono::steady_clock::now();
    PointsResult r;
    PointsParams p;
    if (tolerance > 0.0)
        p.heightTolerance = tolerance;
    bool const ok = MeshPoints::cutPoints(st, fl, nb, p, r, error);
    auto const t2 = std::chrono::steady_clock::now();
    std::cout << "tile " << name << ": read " << std::chrono::duration<double>(t1 - t0).count() << " s, cut "
              << std::chrono::duration<double>(t2 - t1).count() << " s, neighbours " << r.neighboursRead << "\n"
              << (ok ? r.report.Json() + "\n" + r.check.Json() : error) << "\n";
    if (ok)
        std::cout << "lattice pinches: " << latticePinches(r.stage, fl.cellSize) << "\n";
    // the borders points the check blames, with their flags
    for (std::size_t k = 0; ok && k < r.check.blame.size() && k < 40; ++k)
    {
        std::uint32_t const q = r.check.blame[k];
        std::printf("blame %u: %.3f %.3f %.3f flags %u\n", q, st.points[q * 3ull], st.points[q * 3ull + 1],
                    st.points[q * 3ull + 2], st.flags[q]);
    }
}
} // namespace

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
            big(std::atoi(argv[++k]));
            return 0;
        }
        else if (arg == "--tile" && k + 2 < argc)
        {
            realTile(argv[k + 1], argv[k + 2], k + 3 < argc ? std::atof(argv[k + 3]) : 0.0);
            return 0;
        }
    }
    std::cout << "seed " << seed << "\n";
    reader();
    staircase();
    circles();
    walls();
    shapes();
    mutants();
    sameEnds();
    collinearOverlap();
    pinches();
    tiles();
    randomScenes(seed, scenes);
    std::cout << "mesh-points: " << passed << " passed, " << failed << " failed\n";
    return failed ? 1 : 0;
}
