/*
 * Copyright (C) 2016+     AzerothCore <www.azerothcore.org>, released under GNU
 * GPL v2 license, you may redistribute it and/or modify it under version 2 of
 * the License, or (at your option), any later version.
 */

// Offline selftest of stage 4 of the staged mesh build, polygons
// (src/tools/mmaps_generator/MeshPolygons.h; pathing PA124a: the convex polygons, their check). The merge itself
// judges fans against a tile's faces (MeshFaceHeights), which only a generated tile has: its runs are the
// stage-check and the zone route's. This selftest holds what needs no faces. It builds its own input:
//   1. one polygon's rules, exactly: a point twice, a fold-back, a right turn, a
//      star that runs round twice, a fan from corner 0 without an area;
//   2. mutants the check must refuse, made of hand-made pieces triangulated by stage 3 and a polygons stage
//      written by hand: a dent, a polygon wound the other way, a polygon without area (G497's three), a missing
//      polygon, a merge across a border, a polygon over a hole, a bad corner 0 (a fan without area), more
//      corners than the cap, a fold-back, a dropped border point, a moved point, an added point.
// Nothing is written.

#include "MeshPolygons.h"
#include "MeshStage.h"
#include "MeshTriangles.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <map>
#include <string>
#include <tuple>
#include <vector>

using namespace MMAP;
using MeshPolygons::PolygonsCheck;
using MeshStage::Stage;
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

double const PI = 3.14159265358979323846;
double const C013 = static_cast<double>(0.4f / 3.0f);
constexpr std::uint8_t GROUND = 1;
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
        st.stage = "pieces";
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
// 2. Mutants

// Stage 3's triangles of a hand-made stage, with their cover check
bool trianglesOf(std::string const& name, Stage const& points, Stage& out)
{
    TrianglesResult r;
    std::string error;
    bool const ok = MeshTriangles::triangulate(points, r, error) && r.check.Ok();
    check(ok, name + ": stage 3 gives the input (" + error + r.check.first + ")");
    out = std::move(r.stage);
    return ok;
}

// A polygons stage of the triangles stage's points and pieces with the polygons given, no cap
Stage polysOf(Stage const& tri, std::vector<MeshStage::Poly> polys)
{
    Stage s = tri;
    s.stage = "polygons";
    s.tris.clear();
    s.triPiece.clear();
    s.polys = std::move(polys);
    s.params.push_back({ "cornerCap", 0.0 });
    return s;
}

PolygonsCheck checked(Stage const& tri, Stage const& out)
{
    return MeshPolygons::checkPolygons(tri, out);
}

void mutants()
{
    Origin const& o = ORIGINS[0];
    {
        // an L: the whole L as one polygon has a dent
        Hand h(o, C013);
        h.piece({ { { 0, 0 }, { 20, 0 }, { 20, 10 }, { 10, 10 }, { 10, 20 }, { 0, 20 } } });
        Stage tri;
        if (trianglesOf("mutants, an L", h.st, tri))
        {
            Stage const bad = polysOf(tri, { { 0, h.st.pieces[0].loops[0] } });
            PolygonsCheck const c = checked(tri, bad);
            check(c.turns > 0 && !c.Ok(), "mutant: a polygon with a dent (G497) is refused (" + c.first + ")");
        }
    }
    Hand h(o, C013);
    h.piece({ { { 0, 0 }, { 20, 0 }, { 40, 0 }, { 40, 10 }, { 40, 20 }, { 20, 20 }, { 0, 20 }, { 0, 10 } } });
    Stage tri;
    if (!trianglesOf("mutants, a rectangle", h.st, tri))
        return;
    // the rectangle as one polygon from corner (20, 20): no fan triangle runs along a side
    std::vector<std::uint32_t> corners = h.st.pieces[0].loops[0];
    std::rotate(corners.begin(), std::find(corners.begin(), corners.end(), h.P(20, 20)), corners.end());
    Stage const good = polysOf(tri, { { 0, corners } });
    {
        PolygonsCheck const r = checked(tri, good);
        check(r.Ok(), "the rectangle as one polygon passes the check (" + r.first + ")");
    }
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
        Stage tri2;
        if (trianglesOf("mutants, two pieces", two.st, tri2))
        {
            Stage const s = polysOf(
                tri2,
                { { 0, { two.P(0, 0), two.P(20, 0), two.P(40, 0), two.P(40, 20), two.P(20, 20), two.P(0, 20) } } });
            PolygonsCheck const r = checked(tri2, s);
            check(!r.Ok() && r.cover + r.missingSegments > 0, "mutant: a merge across a border is refused (" +
                                                                  r.first + ")");
        }
    }
    {
        // a room with a pillar as one polygon over the pillar's hole
        Hand room(o, C013);
        room.piece({ rect(0, 0, 40, 30), rect(15, 10, 25, 20, true) });
        Stage trir;
        if (trianglesOf("mutants, a room with a pillar", room.st, trir))
        {
            Stage const s = polysOf(trir, { { 0, room.st.pieces[0].loops[0] } });
            PolygonsCheck const r = checked(trir, s);
            check(!r.Ok() && r.cover + r.missingSegments > 0 && r.areaFaults > 0,
                  "mutant: a polygon over a hole is refused (" + r.first + ")");
        }
    }
}
}

int main()
{
    polygonRules();
    mutants();
    std::cout << "mesh-polygons: " << passed << " passed, " << failed << " failed\n";
    return failed ? 1 : 0;
}
