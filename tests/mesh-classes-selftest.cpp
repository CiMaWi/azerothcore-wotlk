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
 */

// The stage `classes` after PA.31 (MeshClasses.h): built faces cut into face files, judged, and compared with what the
// rules mean. An accepted riser is floor by rule 5 (the step face) and the file exports no joins: the test reads
// Step's kept rows from the stage's stats (Stats::pairs) as the joins and checks each riser by them.
//   1. stairs between two real floors: 100 steps with shared corners and with risers standing on the treads 0.01 yd
//      apart (every riser a join, every tread held by the steps down from the landing), risers of 1.2 yd (no join:
//      the treads under the landing are no way up), nosings with the first riser sunk into the ground, a spiral
//      whose risers meet at the axis, a bottom riser that reaches 3 yd under the ground;
//   2. objects (placed M2s): no step touches a crate or a barrel and their tops are no way up; a dock the floor
//      runs onto (a shared edge, 0.01 yd, a gap of 0.2 yd) is held, a deck 0.4 yd away is not; an object's size
//      makes no real floor; a rock the terrain's floor under a liquid runs onto is held;
//   3. buildings: a wall's top, a ledge that starts at a wall and a ledge too narrow for a bot are no way up; a
//      raised floor of 5 sq yd is a real floor; a strip on a wall's top is no step's upper side;
//   4. what Step's pairing keeps as built: walls' feet, a door over a foot row, a kerb under a rail, a wall beside
//      a kerb, a band of 55 degrees between two floors (a join, still steep);
//   5. hillsides, as built;
//   6. the rim (PA.13): a small patch cut by a tile that is not loaded, one whose riser lies in the other tile's
//      file and one beside the edge stay floor without that tile and are counted unjudged; with it they are held
//      or no way up; a tile judged alone keeps no join within the guard;
//   7. marks: a floor mark on a riser and a none mark on a floor set the final class only; a model the user marks
//      floor counts as a building; the marks table of version 2 is read without its trailer;
//   8. seeded: the cases and random boxes, the faces shuffled, cut into one to four tiles and loaded in a random
//      order: every face's class, rule and kept joins are those of all faces judged at once; a tile judged alone
//      differs only in faces it reports as unjudged;
//   9. the file: bytes read back and written again are the same bytes; what the reader refuses; a face file that
//      is not the classes' own is refused. The checks named "file v2" (version 2, the joins section) wait for the
//      section's writer.
// Run by the hub's tools/selftests.js (tests/selftests.json).
//
// Arguments: --seed N (the first of the 20 seeds; printed), --write DIR (also writes the face and classes files of
// the built cases there, for the hub's readers).

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <map>
#include <set>
#include <string>
#include <tuple>
#include <vector>

#include "MeshClasses.h"
#include "MeshFaces.h"

namespace
{
using namespace MMAP;
using MeshClasses::Classes;
using MeshFaces::FaceFile;
using MeshFaces::Source;

int passed = 0;
int failed = 0;
std::size_t exportedJoins = 0; // joins the stage itself put into a Classes: none since rule 5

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

    explicit Rng(std::uint64_t seed) : state(seed * 6364136223846793005ull + 1442695040888963407ull) { }

    double Next()
    {
        state = state * 6364136223846793005ull + 1442695040888963407ull;
        return double(state >> 11) / double(1ull << 53);
    }

    double Range(double lo, double hi) { return lo + (hi - lo) * Next(); }
};

constexpr double PI = 3.14159265358979323846;
constexpr double GRID = 1600.0 / 3.0;
constexpr double SQUARE = GRID / 128.0; // a terrain square's side

struct World
{
    double x, y, z;
};

enum Tag
{
    T_ANY,   // not checked (random boxes, terrain between the cases)
    T_RISER, // steep or none by slope, floor by rule 5, with a kept join
    T_HILL,  // floor by rule hillside
    T_NONE,  // none by slope, unchanged, without a kept join
    T_STEEP, // steep by slope, unchanged, without a kept join
    T_FLOOR, // floor by slope, unchanged: its patch is held
    T_NOWAY  // floor by slope, none by rule 6: its patch is not held
};

struct Tri
{
    World p[3];
    Source s;
    int tag;
    int group;
    bool under; // terrain under a liquid's surface: the face file's flag
};

// the built faces in world yards; the cases are placed at `base`
struct Scene
{
    std::vector<Tri> tris;
    std::vector<MeshFaces::Model> models;
    std::vector<std::string> groups;
    World base { 0.0, 0.0, 0.0 };
    Source source;
    std::uint32_t looseTerrain = 0;
    int tag = T_ANY;
    int group = 0;
    bool under = false; // the faces that follow lie under a liquid's surface

    void Case(std::string const& name)
    {
        groups.push_back(name);
        group = int(groups.size()) - 1;
    }

    // the faces that follow belong to a placed model of their own
    void NewModel(bool m2 = false)
    {
        MeshFaces::Model m;
        m.name = "selftest" + std::to_string(models.size()) + (m2 ? ".m2" : ".wmo");
        m.id = 1000u + static_cast<std::uint32_t>(models.size());
        m.m2 = m2;
        m.groupWmo = { 0u };
        m.groupMogp = { 0u };
        models.push_back(m);
        source = Source();
        source.origin = m2 ? MeshFaces::ORIGIN_M2 : MeshFaces::ORIGIN_WMO;
        source.owner = static_cast<std::uint32_t>(models.size() - 1);
    }

    // the faces that follow are terrain off the terrain's lattice (Step judges them, Hillside does not)
    void LooseTerrain()
    {
        source = Source();
        source.origin = MeshFaces::ORIGIN_TERRAIN;
        source.owner = MeshFaces::terrainOwner(1, 1);
        source.group = 255;
        source.index = looseTerrain;
    }

    void AddWorld(World const& a, World const& b, World const& c, Source const& s)
    {
        Tri t;
        t.p[0] = a;
        t.p[1] = b;
        t.p[2] = c;
        t.s = s;
        t.tag = tag;
        t.group = group;
        t.under = under;
        tris.push_back(t);
    }

    // a triangle that looks along n
    void Facing(World a, World b, World c, World const& n)
    {
        double const e0[3] = { b.x - a.x, b.y - a.y, b.z - a.z };
        double const e1[3] = { c.x - a.x, c.y - a.y, c.z - a.z };
        double const m[3] = { e0[1] * e1[2] - e0[2] * e1[1], e0[2] * e1[0] - e0[0] * e1[2],
                              e0[0] * e1[1] - e0[1] * e1[0] };
        if (m[0] * n.x + m[1] * n.y + m[2] * n.z < 0.0)
            std::swap(b, c);
        for (World* p : { &a, &b, &c })
        {
            p->x += base.x;
            p->y += base.y;
            p->z += base.z;
        }
        AddWorld(a, b, c, source);
        ++source.index;
        if (source.origin == MeshFaces::ORIGIN_TERRAIN)
            looseTerrain = source.index;
    }

    void Quad(World const& a, World const& b, World const& c, World const& d, World const& n)
    {
        Facing(a, b, c, n);
        Facing(a, c, d, n);
    }
};

constexpr World UP { 0.0, 0.0, 1.0 };
constexpr World DOWN { 0.0, 0.0, -1.0 };
constexpr World BACK { -1.0, 0.0, 0.0 }; // a riser of a stair that rises along x looks back down the stair

// a floor of quads of 4 yd
void Floor(Scene& s, double x0, double y0, double x1, double y1, double z)
{
    for (double x = x0; x < x1 - 1e-9; x += 4.0)
        for (double y = y0; y < y1 - 1e-9; y += 4.0)
        {
            double const xe = std::fmin(x + 4.0, x1);
            double const ye = std::fmin(y + 4.0, y1);
            s.Quad({ x, y, z }, { xe, y, z }, { xe, ye, z }, { x, ye, z }, UP);
        }
}

// a stair rising along x from (x0, y0, 0), 2 yd wide, to a landing of 3 x 2 yd (a real floor). gap > 0: the risers
// stand on the treads and end under them without a shared corner, the treads reach 0.1 yd under the next riser.
// sunk: the first riser starts this far under the ground. riserTag T_NONE: the risers are higher than a step, so the
// treads under the top one are no way up
void Stair(Scene& s, double x0, double y0, int steps, double tread, double riser, double gap, int riserTag,
           double sunk = 0.0)
{
    s.NewModel();
    double const over = gap > 0.0 ? 0.1 : 0.0;
    for (int k = 1; k <= steps; ++k)
    {
        double const xr = x0 + tread * (k - 1);
        double const zl = k == 1 ? -sunk : riser * (k - 1);
        double const zh = riser * k;
        s.tag = riserTag;
        double const inset = gap > 0.0 ? 0.05 : 0.0;
        s.Quad({ xr, y0 + inset, zl + gap }, { xr, y0 + 2.0 - inset, zl + gap }, { xr, y0 + 2.0 - inset, zh - gap },
               { xr, y0 + inset, zh - gap }, BACK);
        s.tag = riserTag == T_RISER || k == steps ? T_FLOOR : T_NOWAY;
        double const xe = xr + tread + over;
        s.Quad({ xr, y0, zh }, { xe, y0, zh }, { xe, y0 + 2.0, zh }, { xr, y0 + 2.0, zh }, UP);
    }
    s.tag = T_FLOOR;
    double const xl = x0 + tread * steps + over;
    double const zt = riser * steps;
    s.Quad({ xl, y0, zt }, { xl + 3.0, y0, zt }, { xl + 3.0, y0 + 2.0, zt }, { xl, y0 + 2.0, zt }, UP);
}

// a stair whose treads overhang their risers by a nosing (its front 0.04 yd high, its underside 0.03 yd deep) and
// whose first riser starts 0.5 yd under the ground
void NosingStair(Scene& s, double x0, double y0, int steps)
{
    s.NewModel();
    for (int k = 1; k <= steps; ++k)
    {
        double const xr = x0 + 0.5 * (k - 1);
        double const zl = k == 1 ? -0.5 : 0.4 * (k - 1);
        double const zh = 0.4 * k;
        double const xn = xr - 0.03;
        double const zn = zh - 0.04;
        s.tag = T_RISER;
        s.Quad({ xr, y0, zl }, { xr, y0 + 2.0, zl }, { xr, y0 + 2.0, zn }, { xr, y0, zn }, BACK);
        s.tag = T_NONE;
        s.Quad({ xn, y0, zn }, { xr, y0, zn }, { xr, y0 + 2.0, zn }, { xn, y0 + 2.0, zn }, DOWN);
        s.tag = T_RISER;
        s.Quad({ xn, y0, zn }, { xn, y0 + 2.0, zn }, { xn, y0 + 2.0, zh }, { xn, y0, zh }, BACK);
        s.tag = T_FLOOR;
        s.Quad({ xn, y0, zh }, { xr + 0.5, y0, zh }, { xr + 0.5, y0 + 2.0, zh }, { xn, y0 + 2.0, zh }, UP);
    }
    // the landing
    double const xl = x0 + 0.5 * steps;
    double const zt = 0.4 * steps;
    s.Quad({ xl, y0, zt }, { xl + 3.0, y0, zt }, { xl + 3.0, y0 + 2.0, zt }, { xl, y0 + 2.0, zt }, UP);
}

// a spiral stair round (cx, cy): every riser runs from the axis outwards, so all of them meet at the axis
void Spiral(Scene& s, double cx, double cy, int steps)
{
    s.NewModel();
    for (int k = 1; k <= steps; ++k)
    {
        double const a = (k - 1) * PI / 6.0;
        double const b = k * PI / 6.0;
        double const zl = 0.4 * (k - 1);
        double const zh = 0.4 * k;
        World const rimA { cx + 2.0 * std::cos(a), cy + 2.0 * std::sin(a), 0.0 };
        World const rimB { cx + 2.0 * std::cos(b), cy + 2.0 * std::sin(b), 0.0 };
        s.tag = T_RISER;
        s.Quad({ cx, cy, zl }, { rimA.x, rimA.y, zl }, { rimA.x, rimA.y, zh }, { cx, cy, zh },
               { std::sin(a), -std::cos(a), 0.0 });
        s.tag = T_FLOOR;
        s.Facing({ cx, cy, zh }, { rimA.x, rimA.y, zh }, { rimB.x, rimB.y, zh }, UP);
    }
    // the landing: 2 x 3 yd from the last tread's far edge on
    double const b = steps * PI / 6.0;
    double const zt = 0.4 * steps;
    World const rim { cx + 2.0 * std::cos(b), cy + 2.0 * std::sin(b), zt };
    World const on { -3.0 * std::sin(b), 3.0 * std::cos(b), 0.0 };
    s.Quad({ cx, cy, zt }, rim, { rim.x + on.x, rim.y + on.y, zt }, { cx + on.x, cy + on.y, zt }, UP);
}

// a box on the ground at (x0, y0), 1 yd square and `height` high, without a bottom
void Crate(Scene& s, double x0, double y0, double height, int sideTag)
{
    s.NewModel(true);
    double const x1 = x0 + 1.0;
    double const y1 = y0 + 1.0;
    s.tag = sideTag;
    s.Quad({ x0, y0, 0.0 }, { x0, y1, 0.0 }, { x0, y1, height }, { x0, y0, height }, { -1.0, 0.0, 0.0 });
    s.Quad({ x1, y0, 0.0 }, { x1, y1, 0.0 }, { x1, y1, height }, { x1, y0, height }, { 1.0, 0.0, 0.0 });
    s.Quad({ x0, y0, 0.0 }, { x1, y0, 0.0 }, { x1, y0, height }, { x0, y0, height }, { 0.0, -1.0, 0.0 });
    s.Quad({ x0, y1, 0.0 }, { x1, y1, 0.0 }, { x1, y1, height }, { x0, y1, height }, { 0.0, 1.0, 0.0 });
    s.tag = T_NOWAY;
    s.Quad({ x0, y0, height }, { x1, y0, height }, { x1, y1, height }, { x0, y1, height }, UP);
}

// a wall 0.2 yd thick and 3 yd high along y, its sides in three rows of 1 yd, a flat top
void WallOfRows(Scene& s, double x0, double y0)
{
    s.NewModel();
    double const x1 = x0 + 0.2;
    double const y1 = y0 + 4.0;
    s.tag = T_NONE;
    for (int row = 0; row < 3; ++row)
    {
        double const zl = row;
        double const zh = row + 1.0;
        s.Quad({ x0, y0, zl }, { x0, y1, zl }, { x0, y1, zh }, { x0, y0, zh }, { -1.0, 0.0, 0.0 });
        s.Quad({ x1, y0, zl }, { x1, y1, zl }, { x1, y1, zh }, { x1, y0, zh }, { 1.0, 0.0, 0.0 });
        s.Quad({ x0, y0, zl }, { x1, y0, zl }, { x1, y0, zh }, { x0, y0, zh }, { 0.0, -1.0, 0.0 });
        s.Quad({ x0, y1, zl }, { x1, y1, zl }, { x1, y1, zh }, { x0, y1, zh }, { 0.0, 1.0, 0.0 });
    }
    s.tag = T_NOWAY;
    s.Quad({ x0, y0, 3.0 }, { x1, y0, 3.0 }, { x1, y1, 3.0 }, { x0, y1, 3.0 }, UP);
}

// a wall 0.2 yd thick along y that stands on a floor sheet rising 0.6 yd along it: its sides in six rows of 0.6 yd,
// the lowest starting 0.2 yd under the sheet's low end, a flat top
void WallOnSlope(Scene& s, double x0, double y0)
{
    s.NewModel();
    double const y1 = y0 + 4.0;
    s.tag = T_FLOOR;
    s.Quad({ x0, y0, 1.0 }, { x0 + 4.0, y0, 1.0 }, { x0 + 4.0, y1, 1.6 }, { x0, y1, 1.6 }, UP);
    s.NewModel();
    double const xa = x0 + 2.0;
    double const xb = xa + 0.2;
    s.tag = T_NONE;
    for (int row = 0; row < 6; ++row)
    {
        double const zl = 0.8 + 0.6 * row;
        double const zh = zl + 0.6;
        s.Quad({ xa, y0, zl }, { xa, y1, zl }, { xa, y1, zh }, { xa, y0, zh }, { -1.0, 0.0, 0.0 });
        s.Quad({ xb, y0, zl }, { xb, y1, zl }, { xb, y1, zh }, { xb, y0, zh }, { 1.0, 0.0, 0.0 });
        s.Quad({ xa, y0, zl }, { xb, y0, zl }, { xb, y0, zh }, { xa, y0, zh }, { 0.0, -1.0, 0.0 });
        s.Quad({ xa, y1, zl }, { xb, y1, zl }, { xb, y1, zh }, { xa, y1, zh }, { 0.0, 1.0, 0.0 });
    }
    s.tag = T_NOWAY;
    s.Quad({ xa, y0, 4.4 }, { xb, y0, 4.4 }, { xb, y1, 4.4 }, { xa, y1, 4.4 }, UP);
}

// a wall sheet along y between the ground and an inner floor 0.5 yd higher: a foot row that ends at the inner
// floor's height and three rows of 1 yd above it; the inner floor reaches 1 yd past the wall's ends. door: the rows
// leave 1.6 yd open above the middle of the foot row
void WallAtInnerFloor(Scene& s, double x0, double y0, bool door)
{
    s.NewModel();
    double const y1 = y0 + 4.0;
    s.tag = T_FLOOR;
    s.Quad({ x0, y0 - 1.0, 0.5 }, { x0 + 4.0, y0 - 1.0, 0.5 }, { x0 + 4.0, y1 + 1.0, 0.5 },
           { x0, y1 + 1.0, 0.5 }, UP);
    s.tag = door ? T_RISER : T_NONE;
    s.Quad({ x0, y0, 0.0 }, { x0, y1, 0.0 }, { x0, y1, 0.5 }, { x0, y0, 0.5 }, BACK);
    s.tag = T_NONE;
    for (int row = 0; row < 3; ++row)
    {
        double const zl = 0.5 + row;
        double const zh = zl + 1.0;
        if (!door)
        {
            s.Quad({ x0, y0, zl }, { x0, y1, zl }, { x0, y1, zh }, { x0, y0, zh }, BACK);
            continue;
        }
        s.Quad({ x0, y0, zl }, { x0, y0 + 1.2, zl }, { x0, y0 + 1.2, zh }, { x0, y0, zh }, BACK);
        s.Quad({ x0, y1 - 1.2, zl }, { x0, y1, zl }, { x0, y1, zh }, { x0, y1 - 1.2, zh }, BACK);
    }
}

// a wall sheet along y, 6 yd high in eight rows of 0.75 yd, with a walk behind it 0.75 yd under its top and a
// strip of floor on its top. The top row pairs the walk with the strip (a parapet), but the strip is no real floor
// and nothing holds it: no way up, and the step that would lead onto it is none
void WallWithWalk(Scene& s, double x0, double y0)
{
    s.NewModel();
    double const y1 = y0 + 4.0;
    s.tag = T_FLOOR;
    s.Quad({ x0, y0 - 1.0, 5.25 }, { x0 + 3.0, y0 - 1.0, 5.25 }, { x0 + 3.0, y1 + 1.0, 5.25 },
           { x0, y1 + 1.0, 5.25 }, UP);
    s.tag = T_NOWAY;
    s.Quad({ x0, y0, 6.0 }, { x0 + 0.3, y0, 6.0 }, { x0 + 0.3, y1, 6.0 }, { x0, y1, 6.0 }, UP);
    for (int row = 0; row < 8; ++row)
    {
        double const zl = 0.75 * row;
        double const zh = zl + 0.75;
        s.tag = T_NONE;
        s.Quad({ x0, y0, zl }, { x0, y1, zl }, { x0, y1, zh }, { x0, y0, zh }, BACK);
    }
}

// A wall beside a stair's first step, on a terrace 1 yd over the ground, its faces a fan round the corner where
// the kerb's top meets it (the corners are a real one's: the kerb leans 0.016 yd, so the wall's face at the kerb
// has a side edge that is not upright, and the floor in front of the kerb touches that face at one corner).
// p(along the wall, out of it, up)
void WallBesideKerb(Scene& s, double x0, double y0)
{
    s.NewModel();
    auto p = [&](double along, double out, double up) { return World { x0 - out, y0 + along, 1.0 + up }; };
    World const foot = p(0.0, 0.0, 0.0);
    World const top = p(-0.016, 0.0, 0.458);
    World const left = p(-0.591, 0.0, 0.033);
    World const far = p(-3.223, 0.0, 0.002);
    World const ramp = p(0.561, 0.0, 0.881);
    World const ramp2 = p(1.15, 0.0, 1.318);
    World const high = p(-3.36, 0.0, 2.15);
    World const kerbEnd = p(-0.018, 4.068, 0.426);
    World const fan = p(-0.594, 4.035, 0.0);
    World const corner = p(-3.284, 0.856, 0.002);
    s.tag = T_FLOOR;
    s.Facing(foot, fan, p(-0.018, 4.068, 0.0), UP);
    s.Facing(left, fan, foot, UP);
    s.Facing(corner, fan, left, UP);
    s.Facing(far, corner, left, UP);
    s.Facing(ramp, top, kerbEnd, UP);
    s.Facing(ramp2, ramp, kerbEnd, UP);
    // the floor the kerb leads on to: 8 sq yd with the two faces above, a real floor
    s.Facing(ramp2, kerbEnd, p(4.0, 4.068, 1.4), UP);
    s.tag = T_RISER;
    s.Facing(foot, p(-0.018, 4.068, 0.0), kerbEnd, { 0.0, -1.0, 0.0 });
    s.Facing(kerbEnd, top, foot, { 0.0, -1.0, 0.0 });
    s.tag = T_NONE;
    s.Facing(foot, top, left, BACK);
    s.Facing(left, top, far, BACK);
    s.Facing(far, top, ramp, BACK);
    s.Facing(top, p(0.559, 0.0, 0.461), ramp, BACK);
    s.Facing(far, ramp, high, BACK);
    s.Facing(ramp2, high, ramp, BACK);
    s.Facing(high, ramp2, p(-3.36, 0.0, 5.0), BACK);
    s.Facing(ramp2, p(1.15, 0.0, 5.0), p(-3.36, 0.0, 5.0), BACK);
}

// a kerb of 0.3 yd along y between the ground and a floor, and over it, in its plane, a rail on two posts, from
// 0.6 to 1.4 yd over the ground: the opening under the rail is lower than a step, so the kerb is no step
void KerbUnderRail(Scene& s, double x0, double y0)
{
    s.NewModel();
    double const y1 = y0 + 4.0;
    s.tag = T_FLOOR;
    s.Quad({ x0, y0, 0.3 }, { x0 + 4.0, y0, 0.3 }, { x0 + 4.0, y1, 0.3 }, { x0, y1, 0.3 }, UP);
    s.tag = T_NONE;
    s.Quad({ x0, y0, 0.0 }, { x0, y1, 0.0 }, { x0, y1, 0.3 }, { x0, y0, 0.3 }, BACK);
    s.Quad({ x0, y0, 0.3 }, { x0, y0 + 0.2, 0.3 }, { x0, y0 + 0.2, 1.4 }, { x0, y0, 1.4 }, BACK);
    s.Quad({ x0, y1 - 0.2, 0.3 }, { x0, y1, 0.3 }, { x0, y1, 1.4 }, { x0, y1 - 0.2, 1.4 }, BACK);
    s.Quad({ x0, y0 + 0.2, 0.6 }, { x0, y1 - 0.2, 0.6 }, { x0, y1 - 0.2, 1.4 }, { x0, y0 + 0.2, 1.4 }, BACK);
}

// a box of 1 yd on the ground, 1 yd high, each side in two rows of 0.5 yd (a barrel's side in two rows of faces)
void Barrel(Scene& s, double x0, double y0)
{
    s.NewModel(true);
    double const x1 = x0 + 1.0;
    double const y1 = y0 + 1.0;
    s.tag = T_NONE;
    for (int row = 0; row < 2; ++row)
    {
        double const zl = 0.5 * row;
        double const zh = zl + 0.5;
        s.Quad({ x0, y0, zl }, { x0, y1, zl }, { x0, y1, zh }, { x0, y0, zh }, { -1.0, 0.0, 0.0 });
        s.Quad({ x1, y0, zl }, { x1, y1, zl }, { x1, y1, zh }, { x1, y0, zh }, { 1.0, 0.0, 0.0 });
        s.Quad({ x0, y0, zl }, { x1, y0, zl }, { x1, y0, zh }, { x0, y0, zh }, { 0.0, -1.0, 0.0 });
        s.Quad({ x0, y1, zl }, { x1, y1, zl }, { x1, y1, zh }, { x0, y1, zh }, { 0.0, 1.0, 0.0 });
    }
    s.tag = T_NOWAY;
    s.Quad({ x0, y0, 1.0 }, { x1, y0, 1.0 }, { x1, y1, 1.0 }, { x0, y1, 1.0 }, UP);
}

// a ramp of 55 degrees along x between two floor strips 8 yd long, as terrain off the lattice: `rise` high, the
// ramp in quads `pitch` long
void Band(Scene& s, double x0, double y0, double rise, double pitch, int rampTag)
{
    s.LooseTerrain();
    double const xl = x0 + 2.0;
    double const xu = xl + rise / std::tan(55.0 * PI / 180.0);
    double const zl = 5.0;
    double const zu = zl + rise;
    s.tag = T_FLOOR;
    Floor(s, x0, y0, xl, y0 + 8.0, zl);
    Floor(s, xu, y0, xu + 2.0, y0 + 8.0, zu);
    s.tag = rampTag;
    for (double y = y0; y < y0 + 8.0 - 1e-9; y += pitch)
        s.Quad({ xl, y, zl }, { xu, y, zu }, { xu, y + pitch, zu }, { xl, y + pitch, zl }, { -1.0, 0.0, 1.0 });
}

// terrain on its lattice, 7 squares along x and 10 along y, from the lattice corner (i0, j0). Along x: two flat
// squares, three that rise, two flat ones. Rows 0 to 2 rise at 49 degrees with the centre of each square raised, so
// that the quarter at its low edge is steep (54.5 degrees) between three floor quarters; rows 4 to 6 rise at 55
// degrees throughout; rows 8 and 9 hold one square of 65 degrees. The rows between are not checked.
void LatticeTerrain(Scene& s, long long i0, long long j0)
{
    double const g49 = std::tan(49.0 * PI / 180.0);
    double const g55 = std::tan(55.0 * PI / 180.0);
    double const g65 = std::tan(65.0 * PI / 180.0);
    auto height = [&](int i, int j)
    {
        double const along = double(std::min(std::max(i - 2, 0), 3));
        if (j <= 3)
            return g49 * SQUARE * along;
        if (j <= 7)
            return g55 * SQUARE * along;
        return i >= 3 ? g65 * SQUARE : 0.0;
    };
    for (int j = 0; j < 10; ++j)
        for (int i = 0; i < 7; ++i)
        {
            bool const rises = i >= 2 && i <= 4;
            bool const alternating = rises && j <= 2;
            bool const steep = rises && j >= 4 && j <= 6;
            bool const none = i == 2 && j >= 8;
            double const x0 = double(i0 + i) * SQUARE;
            double const x1 = double(i0 + i + 1) * SQUARE;
            double const y0 = double(j0 + j) * SQUARE;
            double const y1 = double(j0 + j + 1) * SQUARE;
            World const c00 { x0, y0, height(i, j) };
            World const c10 { x1, y0, height(i + 1, j) };
            World const c11 { x1, y1, height(i + 1, j + 1) };
            World const c01 { x0, y1, height(i, j + 1) };
            World const mid { 0.5 * (x0 + x1), 0.5 * (y0 + y1),
                              0.25 * (c00.z + c10.z + c11.z + c01.z) + (alternating ? 0.125 * SQUARE : 0.0) };
            // the square's place in its map tile, as the loader names it
            int const xx = int(std::floor(32.0 - mid.x / GRID));
            int const yy = int(std::floor(32.0 - mid.y / GRID));
            long long const sx = (((i0 + i) % 128) + 128) % 128;
            long long const sy = (((j0 + j) % 128) + 128) % 128;
            Source src;
            src.origin = MeshFaces::ORIGIN_TERRAIN;
            src.owner = MeshFaces::terrainOwner(xx, yy);
            src.group = static_cast<std::uint32_t>(sx / 8 + (sy / 8) * 16);
            World const* quarter[4][2] = { { &c00, &c01 }, { &c10, &c11 }, { &c00, &c10 }, { &c01, &c11 } };
            for (int q = 0; q < 4; ++q)
            {
                src.index = static_cast<std::uint32_t>(((sx % 8) + (sy % 8) * 8) * 4 + q);
                s.tag = alternating ? (q == 0 ? T_HILL : T_FLOOR) : steep ? T_STEEP : none ? T_NONE : T_ANY;
                World a = *quarter[q][0];
                World b = *quarter[q][1];
                double const e0[2] = { b.x - a.x, b.y - a.y };
                double const e1[2] = { mid.x - a.x, mid.y - a.y };
                if (e0[0] * e1[1] - e0[1] * e1[0] < 0.0)
                    std::swap(a, b);
                s.AddWorld(a, b, mid, src);
            }
        }
}

// boxes of any size, turned and tilted, half of them along the first stair
void Boxes(Scene& s, Rng& rng, int count)
{
    s.Case("random boxes");
    s.tag = T_ANY;
    for (int n = 0; n < count; ++n)
    {
        s.NewModel(rng.Next() < 0.5);
        double const h[3] = { rng.Range(0.1, 1.5), rng.Range(0.1, 1.5), rng.Range(0.05, 1.0) };
        double const yaw = rng.Range(0.0, 2.0 * PI);
        double const tilt = rng.Next() < 0.35 ? rng.Range(-0.4, 0.4) : 0.0;
        World centre { rng.Range(2.0, 54.0), rng.Range(2.0, 58.0), rng.Range(0.0, 2.5) };
        if (n % 2)
        {
            centre.y = rng.Range(3.0, 13.0);
            centre.z = 0.8 * (centre.x - 4.0) + rng.Range(-0.6, 1.0);
        }
        auto turned = [&](double x, double y, double z)
        {
            double const y2 = y * std::cos(tilt) - z * std::sin(tilt);
            double const z2 = y * std::sin(tilt) + z * std::cos(tilt);
            return World { x * std::cos(yaw) - y2 * std::sin(yaw), x * std::sin(yaw) + y2 * std::cos(yaw), z2 };
        };
        auto corner = [&](int sx, int sy, int sz)
        {
            World const t = turned(sx * h[0], sy * h[1], sz * h[2]);
            return World { centre.x + t.x, centre.y + t.y, centre.z + t.z };
        };
        for (int sign : { -1, 1 })
        {
            s.Quad(corner(sign, -1, -1), corner(sign, 1, -1), corner(sign, 1, 1), corner(sign, -1, 1),
                   turned(sign, 0.0, 0.0));
            s.Quad(corner(-1, sign, -1), corner(1, sign, -1), corner(1, sign, 1), corner(-1, sign, 1),
                   turned(0.0, sign, 0.0));
            s.Quad(corner(-1, -1, sign), corner(1, -1, sign), corner(1, 1, sign), corner(-1, 1, sign),
                   turned(0.0, 0.0, sign));
        }
    }
}

// a building's platform of 4 x 4 yd, 2 yd up (a real floor), and an object's deck of 3 x 4 yd beside it at the same
// height, `gap` away from it
void Dock(Scene& s, double x0, double y0, double gap, int deckTag)
{
    s.NewModel();
    s.tag = T_FLOOR;
    s.Quad({ x0, y0, 2.0 }, { x0 + 4.0, y0, 2.0 }, { x0 + 4.0, y0 + 4.0, 2.0 }, { x0, y0 + 4.0, 2.0 }, UP);
    s.NewModel(true);
    s.tag = deckTag;
    double const xd = x0 + 4.0 + gap;
    s.Quad({ xd, y0, 2.0 }, { xd + 3.0, y0, 2.0 }, { xd + 3.0, y0 + 4.0, 2.0 }, { xd, y0 + 4.0, 2.0 }, UP);
}

// a lake's bed of 4 x 4 yd, 2 yd up: terrain under a liquid's surface, a real floor by its size, and an object's
// top of 3 x 4 yd beside it at the same height, `gap` away from it
void RockInLake(Scene& s, double x0, double y0, double gap, int topTag)
{
    s.LooseTerrain();
    s.under = true;
    s.tag = T_FLOOR;
    s.Quad({ x0, y0, 2.0 }, { x0 + 4.0, y0, 2.0 }, { x0 + 4.0, y0 + 4.0, 2.0 }, { x0, y0 + 4.0, 2.0 }, UP);
    s.under = false;
    s.NewModel(true);
    s.tag = topTag;
    double const xd = x0 + 4.0 + gap;
    s.Quad({ xd, y0, 2.0 }, { xd + 3.0, y0, 2.0 }, { xd + 3.0, y0 + 4.0, 2.0 }, { xd, y0 + 4.0, 2.0 }, UP);
}

// a building's ledge on the ground: a top 1.5 yd up, `width` deep and `length` long, that starts at a wall of 3 yd
// and ends at its own front of 1.5 yd (higher than a step)
void Ledge(Scene& s, double x0, double y0, double width, double length, int topTag)
{
    s.NewModel();
    double const x1 = x0 + width;
    double const y1 = y0 + length;
    s.tag = T_NONE;
    s.Quad({ x1, y0, 0.0 }, { x1, y1, 0.0 }, { x1, y1, 3.0 }, { x1, y0, 3.0 }, BACK);
    s.Quad({ x0, y0, 0.0 }, { x0, y1, 0.0 }, { x0, y1, 1.5 }, { x0, y0, 1.5 }, BACK);
    s.tag = topTag;
    s.Quad({ x0, y0, 1.5 }, { x1, y0, 1.5 }, { x1, y1, 1.5 }, { x0, y1, 1.5 }, UP);
}

// The built cases round the corner of the four tiles 30/31 x 30/31: the cut along x runs at the cases' x = cutX, the
// one along y at y = cutY (outside 0..100 and 0..60: no cut)
Scene Build(double cutX, double cutY)
{
    Scene s;
    s.base = { GRID - cutX, GRID - cutY, 0.0 };
    s.Case("the ground");
    s.NewModel();
    s.tag = T_FLOOR;
    Floor(s, 0.0, 0.0, 56.0, 60.0, 0.0);
    s.Case("stair of 100 steps between two real floors, shared corners: every riser a join, every tread held");
    Stair(s, 4.0, 4.0, 100, 0.5, 0.4, 0.0, T_RISER);
    s.Case("stair of 100 steps, risers standing on the treads 0.01 yd apart: every riser a join");
    Stair(s, 4.0, 10.0, 100, 0.5, 0.4, 0.01, T_RISER);
    s.Case("stair with risers of 1.2 yd: no join, the treads under its landing are no way up");
    Stair(s, 4.0, 16.0, 5, 0.5, 1.2, 0.0, T_NONE);
    s.Case("stair with nosings, the first riser sunk into the ground: riser and front are joins, not the underside");
    NosingStair(s, 4.0, 22.0, 10);
    s.Case("spiral stair, the risers meeting at the axis: every riser a join");
    Spiral(s, 12.0, 32.0, 10);
    s.Case("wall of three rows of 1 yd, ground on both sides: none, its top no way up");
    WallOfRows(s, 30.0, 4.0);
    s.Case("crate of 1 yd, an object: no step touches it, its top is no way up");
    Crate(s, 36.0, 4.0, 1.0, T_NONE);
    s.Case("crate of 1.5 yd, an object: its sides stay none, its top is no way up");
    Crate(s, 40.0, 4.0, 1.5, T_NONE);
    s.Case("band of 55 degrees rising 0.8 yd between two floor strips (terrain off the lattice): joins, still steep");
    Band(s, 44.0, 28.0, 0.8, 2.0, T_RISER);
    s.Case("slope of 55 degrees rising 3 yd between two floor strips: stays steep, no join");
    Band(s, 44.0, 40.0, 3.0, 8.0, T_STEEP);
    s.Case("terrain on the lattice: alternating quarters are hillside, 55 degrees throughout stays steep, 65 none");
    LatticeTerrain(s, static_cast<long long>(std::ceil((s.base.x + 60.0) / SQUARE)),
                   static_cast<long long>(std::ceil((s.base.y + 2.0) / SQUARE)));
    s.Case("wall on a floor sheet that slopes along it: none, its top no way up");
    WallOnSlope(s, 18.0, 30.0);
    s.Case("wall between the ground and an inner floor 0.5 yd higher, the foot row ending at its height: none");
    WallAtInnerFloor(s, 26.0, 30.0, false);
    s.Case("the same wall with a door open above the foot row: the foot row is a join");
    WallAtInnerFloor(s, 26.0, 38.0, true);
    s.Case("wall sheet of low rows with a walk behind it and a strip on its top: the strip is no way up, no join");
    WallWithWalk(s, 38.0, 44.0);
    s.Case("barrel whose side is two rows of faces, an object: no join, its top no way up");
    Barrel(s, 34.0, 30.0);
    s.Case("stair whose bottom riser reaches 3 yd under the ground: every riser a join");
    Stair(s, 34.0, 36.0, 5, 0.5, 0.4, 0.0, T_RISER, 3.0);
    s.Case("wall beside a stair's first step, its faces a fan round the kerb's top corner: none, the kerb a join");
    WallBesideKerb(s, 50.0, 52.0);
    s.Case("kerb under a rail on two posts that leaves an opening of 0.3 yd over it: none");
    KerbUnderRail(s, 18.0, 44.0);
    s.Case("dock the floor runs onto level across a shared edge: an object's floor that is held");
    Dock(s, 4.0, 40.0, 0.0, T_FLOOR);
    s.Case("dock 0.01 yd from the floor that runs onto it: held");
    Dock(s, 4.0, 45.0, 0.01, T_FLOOR);
    s.Case("dock across a gap of 0.2 yd: held");
    Dock(s, 4.0, 50.0, 0.2, T_FLOOR);
    s.Case("deck across a gap of 0.4 yd: no floor runs onto it, an object's size makes no real floor");
    Dock(s, 4.0, 55.0, 0.4, T_NOWAY);
    s.Case("rock 0.2 yd from the terrain's floor under a liquid: that floor is a real floor and runs onto it, held");
    RockInLake(s, 13.0, 55.0, 0.2, T_FLOOR);
    s.Case("ledge of 3 sq yd whose top starts at a wall: no way up");
    Ledge(s, 22.0, 14.0, 1.0, 3.0, T_NOWAY);
    s.Case("ledge of 6.4 sq yd that is 0.8 yd wide: no place for a bot, no way up");
    Ledge(s, 22.0, 18.0, 0.8, 8.0, T_NOWAY);
    s.Case("raised floor of 5 sq yd, 2 yd wide, nothing leading to it: a real floor by its size");
    Ledge(s, 26.0, 14.0, 2.0, 2.5, T_FLOOR);
    return s;
}

using Key = std::tuple<int, std::uint32_t, std::uint32_t, std::uint32_t>;

Key KeyOf(FaceFile const& f, std::size_t i)
{
    std::uint32_t const owner = f.origin[i] == MeshFaces::ORIGIN_TERRAIN ? f.owner[i] : f.models[f.owner[i]].id;
    return { int(f.origin[i]), owner, f.group[i], f.index[i] };
}

Key KeyOf(Scene const& scene, Tri const& t)
{
    std::uint32_t const owner = t.s.origin == MeshFaces::ORIGIN_TERRAIN ? t.s.owner : scene.models[t.s.owner].id;
    return { int(t.s.origin), owner, t.s.group, t.s.index };
}

// the face file of tile (xx, yy) from the scene's triangles in `order`
FaceFile BuildTile(Scene const& scene, std::vector<int> const& order, int xx, int yy)
{
    // the solid faces, and the terrain under a liquid's surface (the builder's hidden list: written with the flag)
    std::vector<float> verts, hiddenVerts;
    std::vector<int> tris, hiddenTris;
    std::vector<Source> sources, hiddenSources;
    for (int t : order)
    {
        Tri const& tri = scene.tris[std::size_t(t)];
        std::vector<float>& into = tri.under ? hiddenVerts : verts;
        std::vector<int>& list = tri.under ? hiddenTris : tris;
        for (World const& p : tri.p)
        {
            list.push_back(int(into.size() / 3));
            into.insert(into.end(), { float(p.y), float(p.z), float(p.x) });
        }
        (tri.under ? hiddenSources : sources).push_back(tri.s);
    }
    MeshFaces::TileInput in;
    in.tileX = xx;
    in.tileY = yy;
    in.solidVerts = verts.data();
    in.solidVertCount = int(verts.size() / 3);
    in.solidTris = tris.data();
    in.solidTriCount = int(tris.size() / 3);
    in.solidSource = sources.data();
    in.hiddenVerts = hiddenVerts.data();
    in.hiddenVertCount = int(hiddenVerts.size() / 3);
    in.hiddenTris = hiddenTris.data();
    in.hiddenTriCount = int(hiddenTris.size() / 3);
    in.hiddenSource = hiddenSources.data();
    in.models = &scene.models;
    FaceFile out;
    MeshFaces::TileStats stats;
    MeshFaces::buildTile(in, out, stats);
    return out;
}

// the four tiles' face files (some without faces); rng: each from the triangles in an order of its own
std::vector<FaceFile> Cut(Scene const& scene, Rng* rng)
{
    std::vector<FaceFile> files;
    for (int xx : { 30, 31 })
        for (int yy : { 30, 31 })
        {
            std::vector<int> order(scene.tris.size());
            for (std::size_t k = 0; k < order.size(); ++k)
                order[k] = int(k);
            if (rng)
                for (std::size_t k = order.size(); k > 1; --k)
                    std::swap(order[k - 1], order[std::size_t(rng->Next() * double(k))]);
            files.push_back(BuildTile(scene, order, xx, yy));
        }
    return files;
}

// all files' faces as one file
FaceFile Merge(std::vector<FaceFile> const& files)
{
    FaceFile m;
    m.tileX = files[0].tileX;
    m.tileY = files[0].tileY;
    for (FaceFile const& f : files)
    {
        std::uint32_t const pointAt = static_cast<std::uint32_t>(m.points.size() / 3);
        std::uint32_t const modelAt = static_cast<std::uint32_t>(m.models.size());
        m.points.insert(m.points.end(), f.points.begin(), f.points.end());
        for (std::uint32_t i : f.tris)
            m.tris.push_back(i + pointAt);
        m.origin.insert(m.origin.end(), f.origin.begin(), f.origin.end());
        m.surface.insert(m.surface.end(), f.surface.begin(), f.surface.end());
        m.cls.insert(m.cls.end(), f.cls.begin(), f.cls.end());
        m.rule.insert(m.rule.end(), f.rule.begin(), f.rule.end());
        m.flags.insert(m.flags.end(), f.flags.begin(), f.flags.end());
        m.mark.insert(m.mark.end(), f.mark.begin(), f.mark.end());
        m.group.insert(m.group.end(), f.group.begin(), f.group.end());
        m.index.insert(m.index.end(), f.index.begin(), f.index.end());
        for (std::size_t i = 0; i < f.Faces(); ++i)
            m.owner.push_back(f.origin[i] == MeshFaces::ORIGIN_TERRAIN ? f.owner[i] : f.owner[i] + modelAt);
        m.neighbour.insert(m.neighbour.end(), f.neighbour.size(), MeshFaces::EDGE_OPEN);
        m.models.insert(m.models.end(), f.models.begin(), f.models.end());
    }
    return m;
}

struct Judged
{
    Classes classes;
    MeshClasses::Stats stats;
};

Judged Classify(FaceFile const& own, std::vector<FaceFile const*> const& around, bool whole,
                MeshClasses::MarkTable const* marks = nullptr)
{
    MeshClasses::Input in;
    in.own = &own;
    in.around = around;
    in.whole = whole;
    in.marks = marks;
    Judged j;
    MeshClasses::classify(in, j.classes, j.stats);
    // the stage exports no joins; the kept rows of Step's pairing, in the order the file's joins had, stand in
    exportedJoins += j.classes.joins.size();
    j.classes.joins.clear();
    for (MeshClasses::Paired const& p : j.stats.pairs)
        if (p.kept)
            j.classes.joins.push_back(p.join);
    return j;
}

// per face: the class the rules give and the rule
using Verdicts = std::map<Key, std::pair<int, int>>;

Verdicts VerdictsOf(FaceFile const& f, Classes const& c)
{
    Verdicts v;
    for (std::size_t i = 0; i < f.Faces() && i < c.Faces(); ++i)
        v[KeyOf(f, i)] = { int(c.rcls[i]), int(c.rule[i]) };
    return v;
}

// the kept joins by identity: per riser the pairs of floors (lower, upper) it leads between
using Floors = std::set<std::pair<Key, Key>>;
using Joins = std::map<Key, Floors>;
using Files = std::map<std::uint32_t, FaceFile const*>; // a face file by the owner its floors are named with

std::uint32_t OwnerOf(FaceFile const& f) { return MeshFaces::terrainOwner(f.tileX, f.tileY); }

// wrong: joins that name no riser of `own` or no floor of the files
void JoinsOf(FaceFile const& own, Classes const& c, Files const& files, Joins& joins, int& wrong)
{
    for (MeshClasses::Join const& j : c.joins)
    {
        auto const lower = files.find(j.lowerOwner);
        auto const upper = files.find(j.upperOwner);
        if (j.riser >= own.Faces() || lower == files.end() || upper == files.end() ||
            j.lowerFace >= lower->second->Faces() || j.upperFace >= upper->second->Faces())
        {
            ++wrong;
            continue;
        }
        joins[KeyOf(own, j.riser)].insert({ KeyOf(*lower->second, j.lowerFace), KeyOf(*upper->second, j.upperFace) });
    }
}

Floors const& FloorsOf(Joins const& joins, Key const& riser)
{
    static Floors const none;
    auto const it = joins.find(riser);
    return it == joins.end() ? none : it->second;
}

struct Kept
{
    int risers = 0;      // faces of the first stair's risers
    int wrongRisers = 0; // of them without the joins meant
    int joins = 0;       // rows of the pairing
    int wrongJoins = 0;
    int ground = 0;      // faces of the ground
    int wrongGround = 0; // of them not in the one patch of the whole ground
    int rimSteps = 0;    // risers with a kept join (all faces judged at once) within the guard of the four tiles' rims
    int wrongRim = 0;    // what a tile judged alone gets wrong there
};

// What the stage keeps of one tile judged with the others round it: the rows of the pairing with what the rules
// made of them, the joins of the first stair's risers (the tread below and the tread above, with their heights at
// both ends of the riser and their patches), the ground as one real floor
void CheckKept(Scene const& scene, FaceFile const& file, Judged const& j, Kept& kept)
{
    MeshClasses::Stats const& st = j.stats;
    std::map<Key, std::size_t> at;
    for (std::size_t i = 0; i < file.Faces(); ++i)
        at[KeyOf(file, i)] = i;
    std::multimap<std::uint32_t, MeshClasses::Paired const*> of;
    std::size_t keptRows = 0;
    std::set<std::uint32_t> keptRisers;
    for (MeshClasses::Paired const& pair : st.pairs)
        if (pair.kept)
            keptRisers.insert(pair.join.riser);
    for (std::size_t k = 0; k < st.pairs.size(); ++k)
    {
        MeshClasses::Paired const& pair = st.pairs[k];
        MeshClasses::Join const& join = pair.join;
        ++kept.joins;
        float const rise0 = join.upperZ0 - join.lowerZ0;
        float const rise1 = join.upperZ1 - join.lowerZ1;
        // a riser with a kept row is floor by rule 5; one whose rows are all refused keeps its class by slope
        bool const step = keptRisers.count(join.riser) != 0;
        bool ok = join.riser < file.Faces() &&
                  j.classes.rule[join.riser] == (step ? MeshClasses::RULE_STEP : MeshClasses::RULE_UNCHANGED) &&
                  j.classes.rcls[join.riser] == (step ? MeshFaces::CLASS_FLOOR : file.cls[join.riser]) &&
                  std::max(rise0, rise1) >= 0.0199f &&
                  std::min(rise0, rise1) <= 1.0701f && pair.lowerPatch < st.floorPatches.size() &&
                  pair.upperPatch < st.floorPatches.size() && (k == 0 || st.pairs[k - 1].join.riser <= join.riser);
        if (ok)
        {
            MeshClasses::FloorPatch const& lower = st.floorPatches[pair.lowerPatch];
            MeshClasses::FloorPatch const& upper = st.floorPatches[pair.upperPatch];
            // no step touches an object; a step exists where its upper side is held, and then holds the lower
            ok = !lower.object && !upper.object && pair.kept == (upper.held != MeshClasses::HELD_NOT) &&
                 (!pair.kept || lower.held != MeshClasses::HELD_NOT) && !pair.rim;
        }
        kept.wrongJoins += ok ? 0 : 1;
        keptRows += pair.kept ? 1 : 0;
        if (ok && pair.kept)
            of.emplace(join.riser, &pair);
    }
    // the file's joins are the kept rows
    kept.wrongJoins += keptRows == j.classes.joins.size() && keptRows == st.joinsKept ? 0 : 1;
    if (st.floorPatch.size() != file.Faces())
    {
        ++kept.wrongJoins;
        return;
    }
    for (Tri const& t : scene.tris)
    {
        auto const it = at.find(KeyOf(scene, t));
        if (it == at.end())
            continue;
        std::size_t const i = it->second;
        std::uint32_t const patch = st.floorPatch[i];
        if (t.group == 0)
        {
            ++kept.ground;
            bool const ok = patch < st.floorPatches.size() &&
                            std::fabs(st.floorPatches[patch].area - 3376.0) < 0.5 && !st.floorPatches[patch].cut &&
                            !st.floorPatches[patch].rim && st.floorPatches[patch].real &&
                            st.floorPatches[patch].held == MeshClasses::HELD;
            kept.wrongGround += ok ? 0 : 1;
            continue;
        }
        if (t.group != 1 || t.tag != T_RISER)
            continue;
        ++kept.risers;
        int const step = int(std::lround((t.p[0].x - scene.base.x - 4.0) / 0.5)) + 1;
        auto const range = of.equal_range(static_cast<std::uint32_t>(i));
        bool ok = range.first != range.second && patch == MeshClasses::NO_PATCH;
        for (auto r = range.first; r != range.second && ok; ++r)
        {
            MeshClasses::Join const& join = r->second->join;
            MeshClasses::FloorPatch const& lower = st.floorPatches[r->second->lowerPatch];
            MeshClasses::FloorPatch const& upper = st.floorPatches[r->second->upperPatch];
            // the top tread is one patch with the landing (6 sq yd, two faces)
            bool const top = step == 100;
            ok = std::fabs(join.lowerZ0 - 0.4 * (step - 1)) < 1e-3 &&
                 std::fabs(join.lowerZ1 - 0.4 * (step - 1)) < 1e-3 &&
                 std::fabs(join.upperZ0 - 0.4 * step) < 1e-3 && std::fabs(join.upperZ1 - 0.4 * step) < 1e-3 &&
                 std::fabs(join.x0 - t.p[0].x) < 1e-2 && std::fabs(join.x1 - t.p[0].x) < 1e-2 &&
                 std::min(join.y0, join.y1) >= scene.base.y + 3.9 &&
                 std::max(join.y0, join.y1) <= scene.base.y + 6.1 &&
                 r->second->lowerPatch != r->second->upperPatch &&
                 std::fabs(upper.area - (top ? 7.0 : 1.0)) < 1e-3 && upper.faces == (top ? 4u : 2u) && !upper.cut &&
                 upper.held == MeshClasses::HELD && upper.real == top &&
                 (step == 1 ? std::fabs(lower.area - 3376.0) < 0.5
                            : std::fabs(lower.area - 1.0) < 1e-3 && lower.faces == 2 && !lower.real);
        }
        kept.wrongRisers += ok ? 0 : 1;
    }
}

// A tile judged alone: no riser within the guard of a tile that is not loaded has a join, those that have one when
// all is loaded are counted unjudged, and the ground's patch is cut
void CheckRim(Scene const& scene, FaceFile const& file, Joins const& joins, Judged const& alone, Kept& kept)
{
    std::map<Key, int> group;
    for (Tri const& t : scene.tris)
        group[KeyOf(scene, t)] = t.group;
    MeshClasses::Stats const& st = alone.stats;
    std::set<std::uint32_t> joined;
    for (MeshClasses::Join const& j : alone.classes.joins)
        joined.insert(j.riser);
    for (std::size_t i = 0; i < file.Faces(); ++i)
    {
        Key const key = KeyOf(file, i);
        if (group[key] == 0)
        {
            std::uint32_t const patch = i < st.floorPatch.size() ? st.floorPatch[i] : MeshClasses::NO_PATCH;
            kept.wrongRim += patch < st.floorPatches.size() && st.floorPatches[patch].cut &&
                                     st.floorPatches[patch].rim ? 0 : 1;
        }
        double lo[2] = { 1e30, 1e30 };
        double hi[2] = { -1e30, -1e30 };
        for (int v = 0; v < 3; ++v)
            for (int axis = 0; axis < 2; ++axis)
            {
                double const c = file.points[std::size_t(file.tris[i * 3 + std::size_t(v)]) * 3 + std::size_t(axis)];
                lo[axis] = std::min(lo[axis], c);
                hi[axis] = std::max(hi[axis], c);
            }
        // the four tiles meet at (GRID, GRID); the guard is 12 yd
        if (!((lo[0] - 11.5 < GRID && hi[0] + 11.5 > GRID) || (lo[1] - 11.5 < GRID && hi[1] + 11.5 > GRID)))
            continue;
        bool const riser = joins.count(key) != 0;
        kept.rimSteps += riser ? 1 : 0;
        if (joined.count(static_cast<std::uint32_t>(i)) || (riser && !st.unjudged[i]))
            ++kept.wrongRim;
    }
}

// The built cases: what each face becomes when all faces are judged at once
// --write: a tile's marks table (a none mark on its first floor face, a floor mark on its first none face) as
// <stem><MMMXXYY>.mmark and the bytes of the classes file judged with it, so that the hub's readers read the
// generator's bytes of both (defined below, with the marks' cases)
bool WriteMarked(std::string const& stem, FaceFile const& file, std::vector<FaceFile const*> const& around,
                 std::vector<std::uint8_t>& classBytes, std::string& error);

void TestCases(std::string const& writeDir)
{
    Scene const scene = Build(50.0, 30.0);
    std::vector<FaceFile> const files = Cut(scene, nullptr);
    FaceFile const all = Merge(files);
    check(all.Faces() == scene.tris.size(), "cases: every built face is in one of the four tiles' files (" +
                                                std::to_string(all.Faces()) + " of " +
                                                std::to_string(scene.tris.size()) + ")");
    Judged const whole = Classify(all, {}, true);
    check(whole.classes.Faces() == all.Faces(), "cases: a class for every face");
    Verdicts const verdicts = VerdictsOf(all, whole.classes);
    Joins joins;
    int wrongNames = 0;
    JoinsOf(all, whole.classes, { { OwnerOf(all), &all } }, joins, wrongNames);
    check(wrongNames == 0 && !joins.empty(), "cases: every kept join names a riser and two floors of the file (" +
                                                 std::to_string(wrongNames) + " do not, " +
                                                 std::to_string(joins.size()) + " risers)");
    std::map<Key, int> slope;
    for (std::size_t i = 0; i < all.Faces(); ++i)
        slope[KeyOf(all, i)] = int(all.cls[i]);

    std::vector<int> total(scene.groups.size(), 0), right(scene.groups.size(), 0), built(scene.groups.size(), 0);
    for (Tri const& t : scene.tris)
    {
        if (t.tag == T_ANY)
            continue;
        Key const key = KeyOf(scene, t);
        auto const it = verdicts.find(key);
        std::pair<int, int> const got = it == verdicts.end() ? std::pair<int, int> { -1, -1 } : it->second;
        int const by = slope.count(key) ? slope[key] : -1;
        bool const joined = joins.count(key) != 0;
        std::size_t const g = std::size_t(t.group);
        ++total[g];
        bool ok = false;
        bool asBuilt = false;
        switch (t.tag)
        {
            case T_RISER:
                // steep or none by slope; with its kept join the step face is floor by rule 5
                asBuilt = by == MeshFaces::CLASS_NONE || by == MeshFaces::CLASS_STEEP;
                ok = got == std::pair<int, int> { MeshFaces::CLASS_FLOOR, MeshClasses::RULE_STEP } && joined;
                break;
            case T_HILL:
                asBuilt = by == MeshFaces::CLASS_STEEP;
                ok = got == std::pair<int, int> { MeshFaces::CLASS_FLOOR, MeshClasses::RULE_HILLSIDE } && !joined;
                break;
            case T_NOWAY:
                asBuilt = by == MeshFaces::CLASS_FLOOR;
                ok = got == std::pair<int, int> { MeshFaces::CLASS_NONE, MeshClasses::RULE_NO_WAY_UP };
                break;
            default:
            {
                int const want = t.tag == T_NONE ? MeshFaces::CLASS_NONE
                                 : t.tag == T_STEEP ? MeshFaces::CLASS_STEEP : MeshFaces::CLASS_FLOOR;
                asBuilt = by == want;
                ok = got == std::pair<int, int> { want, MeshClasses::RULE_UNCHANGED } && !joined;
                break;
            }
        }
        built[g] += asBuilt ? 1 : 0;
        right[g] += ok ? 1 : 0;
    }
    for (std::size_t g = 0; g < scene.groups.size(); ++g)
    {
        check(built[g] == total[g], "cases, as built: " + scene.groups[g] + " (" + std::to_string(built[g]) +
                                        " of " + std::to_string(total[g]) + " faces have the slope class meant)");
        check(right[g] == total[g], "cases: " + scene.groups[g] + " (" + std::to_string(right[g]) + " of " +
                                        std::to_string(total[g]) + " faces)");
    }

    MeshClasses::Stats const& st = whole.stats;
    check(st.hillside >= 9 && st.ruleFaces[MeshClasses::RULE_HILLSIDE] == st.hillside,
          "cases: the hillside faces are counted (" + std::to_string(st.hillside) + ")");
    check(st.slopeFaces[0] == 0 && st.slopeFaces[1] == st.hillside && st.slopeFaces[2] == 0,
          "cases: by the whole-slope reading none of the hillside faces is freed (within " +
              std::to_string(st.slopeFaces[0]) + ", over " + std::to_string(st.slopeFaces[1]) + ", cut " +
              std::to_string(st.slopeFaces[2]) + ")");
    check(st.steepTerrain[3] >= 9 && st.steepTerrain[1] >= 6,
          "cases: steep terrain by floor edges (0: " + std::to_string(st.steepTerrain[0]) + ", 1: " +
              std::to_string(st.steepTerrain[1]) + ", 2: " + std::to_string(st.steepTerrain[2]) + ", 3: " +
              std::to_string(st.steepTerrain[3]) + ")");
    check(st.stepUnjudged == 0 && st.hillsideUnjudged == 0 && st.rimFaces == 0 && st.patchesRim == 0 &&
              st.joinsRim == 0,
          "cases: nothing is unjudged when all is given");
    std::set<std::uint32_t> stepFaces;
    for (MeshClasses::Join const& j : whole.classes.joins)
        stepFaces.insert(j.riser);
    check(st.stepPair > 0 && !stepFaces.empty() && st.ruleFaces[MeshClasses::RULE_STEP] == stepFaces.size() &&
              st.ruleFaces[MeshClasses::RULE_NO_WAY_UP] > 0 && st.joinsKept == whole.classes.joins.size() &&
              st.joinsKept + st.joinsRefused == st.pairs.size() && st.joinsRefused > 0,
          "cases: rule 5 sets the risers with a kept row, rule 6 sets faces, and the pairing's rows are kept or "
          "refused (" +
              std::to_string(st.ruleFaces[5]) + " faces by rule 5, " +
              std::to_string(st.ruleFaces[MeshClasses::RULE_NO_WAY_UP]) + " by rule 6, " +
              std::to_string(st.joinsKept) + " rows kept, " + std::to_string(st.joinsRefused) + " refused of " +
              std::to_string(st.pairs.size()) + ")");
    // a riser's joins run along it: where its floors share its edges the rows' stretches cover it, they are not
    // points of it where a floor touches the corner of the riser's other triangle. Where a riser stands on a tread
    // without a shared corner, Step's contacts are the riser's corners alone and a row may be a point: counted
    {
        std::map<Key, Tri const*> builtAs;
        for (Tri const& t : scene.tris)
            builtAs[KeyOf(scene, t)] = &t;
        std::map<std::uint32_t, std::vector<MeshClasses::Join const*>> rowsOf;
        for (MeshClasses::Join const& j : whole.classes.joins)
            rowsOf[j.riser].push_back(&j);
        // per group of the scene: its risers 0.5 yd or longer, and those covered to nine tenths
        std::vector<int> risers(scene.groups.size(), 0);
        std::vector<int> along(scene.groups.size(), 0);
        for (auto const& [i, rows] : rowsOf)
        {
            auto const it = builtAs.find(KeyOf(all, i));
            if (it == builtAs.end() || it->second->tag != T_RISER)
                continue;
            // the riser's longest edge in plan view, and the rows' stretches along it
            double extent = 0.0;
            double from[2] = {};
            double way[2] = {};
            for (std::size_t e = 0; e < 3; ++e)
            {
                float const* const a = &all.points[std::size_t(all.tris[std::size_t(i) * 3 + e]) * 3];
                float const* const b = &all.points[std::size_t(all.tris[std::size_t(i) * 3 + (e + 1) % 3]) * 3];
                double const length = std::hypot(double(b[0]) - double(a[0]), double(b[1]) - double(a[1]));
                if (length > extent)
                {
                    extent = length;
                    from[0] = double(a[0]);
                    from[1] = double(a[1]);
                    way[0] = (double(b[0]) - double(a[0])) / length;
                    way[1] = (double(b[1]) - double(a[1])) / length;
                }
            }
            if (extent < 0.5)
                continue;
            std::vector<std::pair<double, double>> spans;
            for (MeshClasses::Join const* j : rows)
            {
                double const s0 = (double(j->x0) - from[0]) * way[0] + (double(j->y0) - from[1]) * way[1];
                double const s1 = (double(j->x1) - from[0]) * way[0] + (double(j->y1) - from[1]) * way[1];
                spans.emplace_back(std::fmin(s0, s1), std::fmax(s0, s1));
            }
            std::sort(spans.begin(), spans.end());
            double covered = 0.0;
            double end = -1e30;
            for (auto const& [s0, s1] : spans)
            {
                covered += std::fmax(0.0, s1 - std::fmax(s0, end));
                end = std::fmax(end, s1);
            }
            ++risers[std::size_t(it->second->group)];
            along[std::size_t(it->second->group)] += covered >= 0.9 * extent ? 1 : 0;
        }
        int shared = 0;
        int sharedAlong = 0;
        std::string rest;
        for (std::size_t g = 0; g < scene.groups.size(); ++g)
        {
            if (scene.groups[g].find("shared corners") != std::string::npos)
            {
                shared += risers[g];
                sharedAlong += along[g];
            }
            else if (along[g] != risers[g])
                rest += "; " + std::to_string(along[g]) + " of " + std::to_string(risers[g]) + ": " + scene.groups[g];
        }
        check(shared > 0 && sharedAlong == shared,
              "cases: the joins of a riser that shares its edges with its floors cover it along its length (" +
                  std::to_string(sharedAlong) + " of " + std::to_string(shared) +
                  " risers 0.5 yd or longer to nine tenths; not covered elsewhere" +
                  (rest.empty() ? ": none" : rest) + ")");
    }
    // the objects' held patches: the three docks and the rock in the lake
    check(st.patchesOwn > 0 && st.patchesReal > 0 && st.patchesNone > 0 && st.objectsHeld == 4 &&
              st.patchesHeld + st.patchesNone == st.patchesOwn,
          "cases: the patches are counted (" + std::to_string(st.patchesOwn) + ", " + std::to_string(st.patchesReal) +
              " real, " + std::to_string(st.patchesHeld) + " held, " + std::to_string(st.patchesNone) + " none; " +
              std::to_string(st.objectsHeld) + " objects' held, " + std::to_string(st.objectsNone) + " none)");
    // the file's patch: a floor's two faces are one, a riser has none, a tread is not the ground's
    {
        std::map<Key, std::uint32_t> patch;
        for (std::size_t i = 0; i < all.Faces(); ++i)
            patch[KeyOf(all, i)] = whole.classes.patch[i];
        Tri const* riser = nullptr;
        Tri const* tread = nullptr;
        for (Tri const& t : scene.tris)
        {
            if (t.group == 1 && t.tag == T_RISER && !riser)
                riser = &t;
            if (t.group == 1 && t.tag == T_FLOOR && !tread)
                tread = &t;
        }
        bool ok = riser != nullptr && tread != nullptr;
        if (ok)
        {
            std::uint32_t const g0 = patch[KeyOf(scene, scene.tris[0])];
            std::uint32_t const g1 = patch[KeyOf(scene, scene.tris[1])];
            std::uint32_t const t0 = patch[KeyOf(scene, tread[0])];
            std::uint32_t const t1 = patch[KeyOf(scene, tread[1])];
            ok = g0 != MeshClasses::NO_PATCH && g0 == g1 && t0 != MeshClasses::NO_PATCH && t0 == t1 && t0 != g0 &&
                 patch[KeyOf(scene, *riser)] == MeshClasses::NO_PATCH;
        }
        check(ok, "cases: a floor's two faces are one patch, a tread is another than the ground, a riser has none");
    }

    // the same faces cut into the four tiles, each judged with the others round it
    Kept kept;
    std::size_t differing = 0;
    std::size_t compared = 0;
    Files byOwner;
    for (FaceFile const& f : files)
        byOwner[OwnerOf(f)] = &f;
    Joins cutJoins;
    int cutWrong = 0;
    for (std::size_t k = 0; k < files.size(); ++k)
    {
        std::vector<FaceFile const*> around;
        for (std::size_t o = 0; o < files.size(); ++o)
            if (o != k)
                around.push_back(&files[o]);
        Judged const j = Classify(files[k], around, false);
        for (auto const& [key, got] : VerdictsOf(files[k], j.classes))
        {
            ++compared;
            differing += verdicts.at(key) == got ? 0 : 1;
        }
        differing += j.stats.stepUnjudged + j.stats.hillsideUnjudged + j.stats.rimFaces;
        JoinsOf(files[k], j.classes, byOwner, cutJoins, cutWrong);
        if (files[k].Faces())
        {
            CheckKept(scene, files[k], j, kept);
            CheckRim(scene, files[k], joins, Classify(files[k], {}, false), kept);
        }
        if (!writeDir.empty() && files[k].Faces())
        {
            std::string error;
            std::string const stem = writeDir + "/";
            bool ok = MeshFaces::writeFile(stem + MeshFaces::fileName(0, files[k].tileX, files[k].tileY), files[k],
                                           error);
            std::vector<std::uint8_t> bytes;
            ok = ok && WriteMarked(stem, files[k], around, bytes, error);
            std::ofstream out(stem + MeshClasses::fileName(0, files[k].tileX, files[k].tileY),
                              std::ios::binary | std::ios::trunc);
            out.write(reinterpret_cast<char const*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
            check(ok && bool(out), "cases: the files of a tile are written (" + error + ")");
        }
    }
    check(compared == all.Faces() && differing == 0,
          "cases: cut into four tiles every face has the same class and rule (" + std::to_string(differing) +
              " of " + std::to_string(compared) + " differ)");
    check(cutWrong == 0 && cutJoins == joins,
          "cases: cut into four tiles the kept joins are the same, riser by riser (" +
              std::to_string(cutJoins.size()) + " risers, " + std::to_string(joins.size()) + " with all at once)");
    check(kept.risers == 200 && kept.wrongRisers == 0,
          "kept: each riser of the first stair joins the tread below it and the tread above it, with their heights "
          "at both ends and their held patches (" + std::to_string(kept.wrongRisers) + " of " +
              std::to_string(kept.risers) + " faces wrong)");
    check(kept.joins > 0 && kept.wrongJoins == 0,
          "kept: every row of the pairing names a riser that kept its class, two patches that are no object's and a "
          "rise within the step, and is kept where its upper patch is held (" + std::to_string(kept.wrongJoins) +
              " of " + std::to_string(kept.joins) + " wrong)");
    check(kept.ground > 0 && kept.wrongGround == 0,
          "kept: the ground is one real floor across the four tiles' rims, 3,376 sq yd with the kerb's floor that "
          "lies the gap's 0.3 yd over it (" +
              std::to_string(kept.wrongGround) + " of " + std::to_string(kept.ground) + " faces wrong)");
    check(kept.rimSteps >= 10 && kept.wrongRim == 0,
          "rim: a tile judged alone keeps no join within the guard of the tiles that are not loaded, counts the "
          "risers there unjudged and cuts the ground's patch (" + std::to_string(kept.wrongRim) + " wrong, " +
              std::to_string(kept.rimSteps) + " risers there)");
}

// The rim (PA.13: every bias keeps floor): small patches at the edge between tile 31 (the cases' x under 10) and
// tile 30, each judged with the other tile loaded and alone
void TestRim()
{
    Scene s;
    s.base = { GRID - 10.0, GRID + 40.0, 0.0 };
    s.tag = T_ANY;
    s.Case("a floor of 2 sq yd across the edge");
    s.NewModel();
    s.Quad({ 9.5, 2.0, 1.0 }, { 10.5, 2.0, 1.0 }, { 10.5, 4.0, 1.0 }, { 9.5, 4.0, 1.0 }, UP);
    s.Case("a tread of 2.1 sq yd whose riser and upper floor lie in the other tile's file");
    s.NewModel();
    s.Quad({ 9.0, 6.0, 0.6 }, { 10.05, 6.0, 0.6 }, { 10.05, 8.0, 0.6 }, { 9.0, 8.0, 0.6 }, UP);
    s.Case("its riser");
    s.Quad({ 10.05, 6.0, 0.6 }, { 10.05, 8.0, 0.6 }, { 10.05, 8.0, 1.0 }, { 10.05, 6.0, 1.0 }, BACK);
    s.Case("its upper floor");
    Floor(s, 10.05, 6.0, 14.05, 10.0, 1.0);
    s.Case("a floor of 2 sq yd half a yard from the edge");
    s.NewModel();
    s.Quad({ 8.5, 12.0, 1.0 }, { 9.5, 12.0, 1.0 }, { 9.5, 14.0, 1.0 }, { 8.5, 14.0, 1.0 }, UP);
    s.Case("a floor of 2 sq yd 29 yd from the edge");
    s.NewModel();
    s.Quad({ -20.0, 2.0, 1.0 }, { -19.0, 2.0, 1.0 }, { -19.0, 4.0, 1.0 }, { -20.0, 4.0, 1.0 }, UP);
    s.Case("a real floor 36 yd from the edge");
    s.NewModel();
    Floor(s, -30.0, 6.0, -26.0, 10.0, 1.0);
    enum { G_ACROSS, G_TREAD, G_RISER, G_UPPER, G_NEAR, G_FAR, G_REAL };

    std::vector<FaceFile> const files = Cut(s, nullptr);
    FaceFile const& east = files[0]; // tile 30: the cases' x over 10
    FaceFile const& west = files[2]; // tile 31
    check(east.tileX == 30 && east.tileY == 30 && west.tileX == 31 && west.tileY == 30 && east.Faces() == 5 &&
              west.Faces() == 9,
          "rim: the faces lie in the two tiles meant (" + std::to_string(east.Faces()) + " and " +
              std::to_string(west.Faces()) + ")");
    std::map<Key, int> group;
    for (Tri const& t : s.tris)
        group[KeyOf(s, t)] = t.group;
    // per face of a case: the class, the rule, whether it is unjudged and how its patch is held (-1: no patch)
    struct Row
    {
        int cls, rule, unjudged, held;
        bool operator==(Row const& o) const
        {
            return cls == o.cls && rule == o.rule && unjudged == o.unjudged && held == o.held;
        }
    };
    auto rows = [&](FaceFile const& f, Judged const& j, int g, Row const& want)
    {
        int found = 0;
        bool ok = true;
        for (std::size_t i = 0; i < f.Faces(); ++i)
        {
            if (group[KeyOf(f, i)] != g)
                continue;
            ++found;
            std::uint32_t const patch = j.stats.floorPatch[i];
            Row const got { int(j.classes.rcls[i]), int(j.classes.rule[i]), int(j.stats.unjudged[i]),
                            patch == MeshClasses::NO_PATCH ? -1 : int(j.stats.floorPatches[patch].held) };
            ok = ok && got == want;
        }
        return ok && found > 0;
    };
    int const NONE = MeshFaces::CLASS_NONE;
    int const FLOOR = MeshFaces::CLASS_FLOOR;
    int const NOWAY = MeshClasses::RULE_NO_WAY_UP;
    std::vector<FaceFile const*> const roundWest { &files[0], &files[1], &files[3] };
    std::vector<FaceFile const*> const roundEast { &files[1], &files[2], &files[3] };
    Judged const westWith = Classify(west, roundWest, false);
    Judged const westAlone = Classify(west, {}, false);
    Judged const eastWith = Classify(east, roundEast, false);
    Judged const eastAlone = Classify(east, {}, false);

    check(rows(west, westWith, G_ACROSS, { NONE, NOWAY, 0, MeshClasses::HELD_NOT }) &&
              rows(east, eastWith, G_ACROSS, { NONE, NOWAY, 0, MeshClasses::HELD_NOT }),
          "rim: a small patch across the edge is no way up in both tiles when both are loaded");
    check(rows(west, westAlone, G_ACROSS, { FLOOR, 0, 1, MeshClasses::HELD_BY_RIM }) &&
              rows(east, eastAlone, G_ACROSS, { FLOOR, 0, 1, MeshClasses::HELD_BY_RIM }),
          "rim: cut by a tile that is not loaded it stays floor, held by the rim and counted unjudged");
    check(rows(west, westWith, G_TREAD, { FLOOR, 0, 0, MeshClasses::HELD }) && westWith.stats.stepAround > 0,
          "rim: a tread is held by a step down whose riser lies in the other tile's file (" +
              std::to_string(westWith.stats.stepAround) + " risers judged round the tile)");
    check(rows(west, westAlone, G_TREAD, { FLOOR, 0, 1, MeshClasses::HELD_BY_RIM }),
          "rim: without that tile the tread stays floor, held by the rim and counted unjudged");
    check(rows(west, westWith, G_NEAR, { NONE, NOWAY, 0, MeshClasses::HELD_NOT }) &&
              rows(west, westAlone, G_NEAR, { FLOOR, 0, 1, MeshClasses::HELD_BY_RIM }),
          "rim: a small patch beside the edge is no way up with the other tile loaded and stays floor without it");
    check(rows(west, westWith, G_FAR, { NONE, NOWAY, 0, MeshClasses::HELD_NOT }) &&
              rows(west, westAlone, G_FAR, { NONE, NOWAY, 0, MeshClasses::HELD_NOT }) &&
              rows(west, westWith, G_REAL, { FLOOR, 0, 0, MeshClasses::HELD }) &&
              rows(west, westAlone, G_REAL, { FLOOR, 0, 0, MeshClasses::HELD }),
          "rim: far from the edge nothing depends on what is loaded");
    // the riser's own tile: the join names the tread in the other tile's file
    {
        bool ok = !eastWith.classes.joins.empty() && eastAlone.classes.joins.empty();
        for (MeshClasses::Join const& j : eastWith.classes.joins)
            ok = ok && j.riser < east.Faces() && group[KeyOf(east, j.riser)] == G_RISER &&
                 j.lowerOwner == OwnerOf(west) && j.lowerFace < west.Faces() &&
                 group[KeyOf(west, j.lowerFace)] == G_TREAD && j.upperOwner == OwnerOf(east) &&
                 j.upperFace < east.Faces() && group[KeyOf(east, j.upperFace)] == G_UPPER &&
                 std::fabs(j.lowerZ0 - 0.6f) < 1e-3f && std::fabs(j.upperZ1 - 1.0f) < 1e-3f;
        // with the tread loaded the riser is the step face (rule 5); alone it keeps its class by slope
        check(ok && rows(east, eastWith, G_RISER, { FLOOR, MeshClasses::RULE_STEP, 0, -1 }) &&
                  rows(east, eastAlone, G_RISER, { NONE, 0, 1, -1 }) &&
                  rows(east, eastWith, G_UPPER, { FLOOR, 0, 0, MeshClasses::HELD }),
              "rim: the riser's tile keeps the join to the tread in the other tile's file, and none without it (" +
                  std::to_string(eastWith.classes.joins.size()) + " joins with, " +
                  std::to_string(eastAlone.classes.joins.size()) + " alone)");
    }
    check(westAlone.stats.patchesRim == 3 && westAlone.stats.rimFaces == 5 && westWith.stats.patchesRim == 0 &&
              westWith.stats.rimFaces == 0,
          "rim: the patches and faces held by the rim are counted (" + std::to_string(westAlone.stats.patchesRim) +
              " patches, " + std::to_string(westAlone.stats.rimFaces) + " faces alone)");
}

struct MarkEntry
{
    std::size_t face;
    std::uint16_t mark;
    std::uint8_t cls;
    std::uint8_t scope;
};

// a marks table's bytes as the hub's lib/face-marks.js writes them (the generator never writes one)
std::vector<std::uint8_t> MarksBytes(FaceFile const& file, std::vector<MarkEntry> entries, std::uint32_t version = 2)
{
    std::sort(entries.begin(), entries.end(), [](MarkEntry const& a, MarkEntry const& b) { return a.face < b.face; });
    std::vector<std::uint8_t> bytes;
    auto put32 = [&](std::uint32_t v)
    {
        for (int k = 0; k < 4; ++k)
            bytes.push_back(static_cast<std::uint8_t>(v >> (8 * k)));
    };
    put32(0x4b524d4du);
    put32(version);
    put32(static_cast<std::uint32_t>(file.Faces()));
    put32(MeshClasses::faceHash(file));
    put32(static_cast<std::uint32_t>(entries.size()));
    char const* const scopes[4] = { "face", "patch", "placed", "model" };
    std::map<std::uint16_t, std::string> marks;
    for (MarkEntry const& e : entries)
    {
        put32(static_cast<std::uint32_t>(e.face));
        bytes.push_back(static_cast<std::uint8_t>(e.mark));
        bytes.push_back(static_cast<std::uint8_t>(e.mark >> 8));
        bytes.push_back(e.cls);
        bytes.push_back(e.scope);
        marks[e.mark] = std::string("{\"id\":\"selftest") + std::to_string(e.mark) + "\",\"scope\":\"" +
                        scopes[e.scope & 3] + "\",\"class\":\"" +
                        (e.cls == MeshFaces::CLASS_FLOOR ? "floor" : "none") + "\"}";
    }
    std::string trailer = "{\"format\":\"mesh-marks\",\"version\":" + std::to_string(version) + ",\"marks\":[";
    for (auto const& [index, text] : marks)
        trailer += (index ? "," : "") + text;
    trailer += "]}";
    put32(static_cast<std::uint32_t>(trailer.size()));
    bytes.insert(bytes.end(), trailer.begin(), trailer.end());
    while (bytes.size() % 4)
        bytes.push_back(0);
    put32(0x444e454du);
    return bytes;
}

bool WriteMarked(std::string const& stem, FaceFile const& file, std::vector<FaceFile const*> const& around,
                 std::vector<std::uint8_t>& classBytes, std::string& error)
{
    std::vector<MarkEntry> entries;
    for (std::uint8_t from : { MeshFaces::CLASS_FLOOR, MeshFaces::CLASS_NONE })
        for (std::size_t i = 0; i < file.Faces(); ++i)
            if (file.cls[i] == from)
            {
                entries.push_back({ i, static_cast<std::uint16_t>(entries.size()),
                                    from == MeshFaces::CLASS_FLOOR ? MeshFaces::CLASS_NONE : MeshFaces::CLASS_FLOOR,
                                    MeshClasses::SCOPE_FACE });
                break;
            }
    std::vector<std::uint8_t> const bytes = MarksBytes(file, entries);
    MeshClasses::MarkTable table;
    if (!MeshClasses::parseMarks(bytes.data(), bytes.size(), table, error) ||
        !MeshClasses::marksMatch(table, file, error))
        return false;
    Judged const j = Classify(file, around, false, &table);
    if (!MeshClasses::serialize(j.classes, classBytes, error))
        return false;
    std::ofstream out(stem + MeshClasses::fileName(0, file.tileX, file.tileY).substr(0, 7) + ".mmark",
                      std::ios::binary | std::ios::trunc);
    out.write(reinterpret_cast<char const*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
    return bool(out);
}

// The marks: a mark sets a face's final class and nothing else; a placed model the user marks floor is a building
void TestMarks()
{
    Scene const scene = Build(50.0, 30.0);
    FaceFile const all = Merge(Cut(scene, nullptr));
    Judged const plain = Classify(all, {}, true);
    std::map<Key, std::size_t> at;
    for (std::size_t i = 0; i < all.Faces(); ++i)
        at[KeyOf(all, i)] = i;
    // the nth face with the tag in the case whose name starts with `name`
    auto faceOf = [&](std::string const& name, int tag, int nth) -> std::size_t
    {
        for (Tri const& t : scene.tris)
            if (scene.groups[std::size_t(t.group)].compare(0, name.size(), name) == 0 && t.tag == tag && nth-- == 0)
                return at.at(KeyOf(scene, t));
        return all.Faces();
    };
    std::size_t const riser = faceOf("stair of 100 steps between", T_RISER, 0);
    std::size_t const ground = faceOf("the ground", T_FLOOR, 0);
    std::size_t const deck = faceOf("deck across a gap of 0.4", T_NOWAY, 0);
    std::size_t const deck2 = faceOf("deck across a gap of 0.4", T_NOWAY, 1);
    std::size_t const crateTop = faceOf("crate of 1 yd", T_NOWAY, 0);
    std::set<std::size_t> crateSides;
    for (int k = 0; k < 8; ++k)
        crateSides.insert(faceOf("crate of 1 yd", T_NONE, k));
    std::size_t const n = all.Faces();
    check(riser < n && ground < n && deck < n && deck2 < n && crateTop < n && crateSides.size() == 8 &&
              *crateSides.rbegin() < n,
          "marks: the marked faces are found");
    if (!(riser < n && ground < n && deck < n && deck2 < n && crateTop < n))
        return;

    std::uint8_t const none = MeshFaces::CLASS_NONE;
    std::uint8_t const floor = MeshFaces::CLASS_FLOOR;
    std::vector<MarkEntry> const entries { { riser, 0, floor, MeshClasses::SCOPE_FACE },
                                           { ground, 1, none, MeshClasses::SCOPE_FACE },
                                           { deck, 2, floor, MeshClasses::SCOPE_MODEL },
                                           { crateTop, 3, floor, MeshClasses::SCOPE_PLACED } };
    std::vector<std::uint8_t> const bytes = MarksBytes(all, entries);
    MeshClasses::MarkTable table;
    std::string error;
    check(MeshClasses::parseMarks(bytes.data(), bytes.size(), table, error) && table.face.size() == 4 &&
              table.faces == n && std::is_sorted(table.face.begin(), table.face.end()) &&
              std::count(table.scope.begin(), table.scope.end(), MeshClasses::SCOPE_MODEL) == 1 &&
              MeshClasses::marksMatch(table, all, error),
          "marks: a table of version 2 is read without its trailer, each entry with its scope (" + error + ")");
    auto refused = [&](std::vector<std::uint8_t> const& b, char const* code)
    {
        MeshClasses::MarkTable t;
        std::string e;
        return !MeshClasses::parseMarks(b.data(), b.size(), t, e) && e.compare(0, std::strlen(code), code) == 0;
    };
    std::vector<std::uint8_t> bad = bytes;
    bad[27] = 4;
    std::vector<std::uint8_t> shortened = bytes;
    shortened.resize(bytes.size() - 4);
    std::vector<std::uint8_t> swapped = bytes;
    std::swap_ranges(swapped.begin() + 20, swapped.begin() + 28, swapped.begin() + 28);
    FaceFile other = all;
    other.cls[0] = other.cls[0] == floor ? none : floor;
    check(refused(MarksBytes(all, entries, 1), "bad-version") && refused(bad, "bad-class") &&
              refused(shortened, "truncated") && refused(swapped, "bad-order") &&
              !MeshClasses::marksMatch(table, other, error) && error.compare(0, 5, "stale") == 0,
          "marks: refused by name (the old version 1, a scope 4, truncated, faces not rising; a table of another "
          "face file is stale)");
    if (table.face.size() != 4)
        return;

    Judged const marked = Classify(all, {}, true, &table);
    Classes const& c = marked.classes;
    MeshClasses::Stats const& st = marked.stats;
    auto joinsAt = [](Classes const& of, std::size_t face)
    {
        std::vector<std::tuple<std::uint32_t, std::uint32_t, float, float>> found;
        for (MeshClasses::Join const& j : of.joins)
            if (j.riser == face)
                found.emplace_back(j.lowerFace, j.upperFace, j.lowerZ0, j.upperZ0);
        return found;
    };
    auto patchOf = [](Judged const& j, std::size_t face) -> MeshClasses::FloorPatch
    {
        std::uint32_t const p = j.stats.floorPatch[face];
        return p < j.stats.floorPatches.size() ? j.stats.floorPatches[p] : MeshClasses::FloorPatch();
    };
    check(c.cls[riser] == floor && all.cls[riser] != floor && c.rcls[riser] == floor &&
              c.rule[riser] == MeshClasses::RULE_STEP && c.mark[riser] == 0 && !joinsAt(c, riser).empty() &&
              joinsAt(c, riser) == joinsAt(plain.classes, riser) && c.joins.size() == plain.classes.joins.size(),
          "marks: a floor mark on a riser leaves it the floor rule 5 makes it, and its joins stay (" +
              std::to_string(joinsAt(c, riser).size()) + ")");
    check(c.cls[ground] == none && c.rcls[ground] == floor && c.rule[ground] == MeshClasses::RULE_UNCHANGED &&
              c.mark[ground] == 1 && patchOf(marked, ground).held == MeshClasses::HELD &&
              patchOf(marked, ground).real,
          "marks: a none mark on a floor face sets its final class; its patch stays a real floor");
    check(plain.classes.rule[deck] == MeshClasses::RULE_NO_WAY_UP && patchOf(plain, deck).object &&
              !patchOf(plain, deck).real && plain.stats.markedFloor == 0,
          "marks: without a mark the deck is an object's and no way up");
    check(c.rcls[deck] == floor && c.rule[deck] == MeshClasses::RULE_UNCHANGED && c.rcls[deck2] == floor &&
              c.rule[deck2] == MeshClasses::RULE_UNCHANGED && c.mark[deck] == 2 && c.cls[deck] == floor &&
              c.mark[deck2] == MeshClasses::NO_MARK && !patchOf(marked, deck).object && patchOf(marked, deck).real &&
              patchOf(marked, deck).held == MeshClasses::HELD && st.markedFloor == 2,
          "marks: a model the user marks floor counts as a building: the deck is a real floor by its size (" +
              std::to_string(st.markedFloor) + " placements marked floor)");
    // the crate marked floor is a building too small for a real floor: its sides pair the ground with its top,
    // and the step leads nowhere
    {
        int refusedRows = 0;
        int plainRows = 0;
        for (MeshClasses::Paired const& p : st.pairs)
            refusedRows += crateSides.count(p.join.riser) && !p.kept ? 1 : 0;
        for (MeshClasses::Paired const& p : plain.stats.pairs)
            plainRows += crateSides.count(p.join.riser) ? 1 : 0;
        check(c.rcls[crateTop] == none && c.rule[crateTop] == MeshClasses::RULE_NO_WAY_UP && c.cls[crateTop] == floor &&
                  c.mark[crateTop] == 3 && !patchOf(marked, crateTop).object && refusedRows > 0 && plainRows == 0,
              "marks: a crate marked floor is a building whose top is too small to be a real floor: the rules "
              "refuse its steps (" + std::to_string(refusedRows) + " rows, " + std::to_string(plainRows) +
                  " without the mark) and the mark alone makes it floor");
    }
    std::size_t differ = 0;
    std::size_t markedFaces = 0;
    for (std::size_t i = 0; i < n; ++i)
    {
        differ += c.rcls[i] != plain.classes.rcls[i] || c.rule[i] != plain.classes.rule[i] ? 1 : 0;
        markedFaces += c.mark[i] != MeshClasses::NO_MARK ? 1 : 0;
        differ += c.mark[i] == MeshClasses::NO_MARK && c.cls[i] != c.rcls[i] ? 1 : 0;
    }
    check(differ == 2 && markedFaces == 4 && st.markedFaces == 4,
          "marks: nothing else changes (" + std::to_string(differ) + " faces differ in the rules' class or rule: the "
          "deck's two; " + std::to_string(markedFaces) + " faces marked)");
}

// Seeded: the cases and random boxes, cut and shuffled
void TestSeed(std::uint64_t seed, int kind)
{
    Rng rng(seed);
    double const cutX = kind == 0 ? -40.0 : rng.Range(5.0, 85.0);
    double const cutY = kind <= 1 ? -40.0 : rng.Range(5.0, 40.0);
    Scene scene = Build(cutX, cutY);
    Boxes(scene, rng, 60);

    std::vector<FaceFile> const plain = Cut(scene, nullptr);
    FaceFile const all = Merge(plain);
    Judged const whole = Classify(all, {}, true);
    Verdicts const verdicts = VerdictsOf(all, whole.classes);
    Joins joins;
    int wrongNames = 0;
    JoinsOf(all, whole.classes, { { OwnerOf(all), &all } }, joins, wrongNames);

    std::vector<FaceFile> const files = Cut(scene, &rng);
    Files byOwner;
    for (FaceFile const& f : files)
        byOwner[OwnerOf(f)] = &f;
    int tiles = 0;
    std::size_t compared = 0;
    std::size_t differing = 0;
    std::size_t joinsDiffering = 0;
    std::size_t unjudgedWithAll = 0;
    std::size_t aloneDiffering = 0;
    std::size_t aloneExcluded = 0;
    for (std::size_t k = 0; k < files.size(); ++k)
    {
        if (!files[k].Faces())
            continue;
        ++tiles;
        std::vector<FaceFile const*> around;
        for (std::size_t o = 0; o < files.size(); ++o)
            if (o != k)
                around.push_back(&files[o]);
        for (std::size_t n = around.size(); n > 1; --n)
            std::swap(around[n - 1], around[std::size_t(rng.Next() * double(n))]);
        Judged const with = Classify(files[k], around, false);
        Judged const alone = Classify(files[k], {}, false);
        Joins withJoins, aloneJoins;
        JoinsOf(files[k], with.classes, byOwner, withJoins, wrongNames);
        JoinsOf(files[k], alone.classes, byOwner, aloneJoins, wrongNames);
        unjudgedWithAll += with.stats.stepUnjudged + with.stats.hillsideUnjudged + with.stats.rimFaces +
                           with.stats.joinsRim;
        for (std::size_t i = 0; i < files[k].Faces(); ++i)
        {
            Key const key = KeyOf(files[k], i);
            std::pair<int, int> const& want = verdicts.at(key);
            Floors const& wantJoins = FloorsOf(joins, key);
            ++compared;
            if (want != std::pair<int, int> { int(with.classes.rcls[i]), int(with.classes.rule[i]) })
                ++differing;
            if (wantJoins != FloorsOf(withJoins, key))
                ++joinsDiffering;
            if (want != std::pair<int, int> { int(alone.classes.rcls[i]), int(alone.classes.rule[i]) } ||
                wantJoins != FloorsOf(aloneJoins, key))
            {
                if (i < alone.stats.unjudged.size() && alone.stats.unjudged[i])
                    ++aloneExcluded;
                else
                    ++aloneDiffering;
            }
        }
    }
    std::cout << "seed " << seed << ": cut at " << cutX << ", " << cutY << "; " << tiles << " tiles, " << compared
              << " faces, " << differing << " differ, " << joins.size() << " risers with joins, " << joinsDiffering
              << " differ; alone: " << aloneDiffering << " differ, " << aloneExcluded << " unjudged by the cut\n";
    std::string const at = "seed " + std::to_string(seed) + ": ";
    check(compared == scene.tris.size() && tiles == (kind == 0 ? 1 : kind == 1 ? 2 : 4),
          at + "the faces lie in the tiles meant (" + std::to_string(tiles) + " tiles, " + std::to_string(compared) +
              " of " + std::to_string(scene.tris.size()) + " faces)");
    check(differing == 0 && unjudgedWithAll == 0,
          at + "no face's class or rule changes with the order or the tile its neighbours are loaded in (" +
              std::to_string(differing) + " differ, " + std::to_string(unjudgedWithAll) + " unjudged)");
    check(joinsDiffering == 0 && wrongNames == 0 && !joins.empty(),
          at + "no riser's kept joins change with the order or the tile its neighbours are loaded in (" +
              std::to_string(joinsDiffering) + " risers differ, " + std::to_string(wrongNames) + " joins misnamed)");
    check(aloneDiffering == 0, at + "a tile judged alone differs only in faces it reports unjudged (" +
                                   std::to_string(aloneDiffering) + " differ)");
    if (kind == 0)
        check(aloneExcluded == 0, at + "without a cut nothing is unjudged (" + std::to_string(aloneExcluded) + ")");
}

bool SameJoin(MeshClasses::Join const& a, MeshClasses::Join const& b)
{
    return a.riser == b.riser && a.lowerOwner == b.lowerOwner && a.lowerFace == b.lowerFace &&
           a.upperOwner == b.upperOwner && a.upperFace == b.upperFace && a.x0 == b.x0 && a.y0 == b.y0 &&
           a.x1 == b.x1 && a.y1 == b.y1 && a.lowerZ0 == b.lowerZ0 && a.upperZ0 == b.upperZ0 &&
           a.lowerZ1 == b.lowerZ1 && a.upperZ1 == b.upperZ1;
}

bool SameJoins(std::vector<MeshClasses::Join> const& a, std::vector<MeshClasses::Join> const& b)
{
    return a.size() == b.size() && std::equal(a.begin(), a.end(), b.begin(), SameJoin);
}

// The file
void TestFile()
{
    Scene const scene = Build(50.0, 30.0);
    std::vector<FaceFile> const files = Cut(scene, nullptr);
    FaceFile const& own = files[3]; // the cases' x under 50, y under 30: stairs, crates, ledges
    std::vector<FaceFile const*> const around { &files[0], &files[1], &files[2] };
    Judged const j = Classify(own, around, false);
    Judged const again = Classify(own, { &files[2], &files[0], &files[1] }, false);
    std::vector<std::uint8_t> bytes, bytes2;
    std::string error;
    check(MeshClasses::serialize(j.classes, bytes, error), "file: written (" + error + ")");
    if (bytes.empty())
        return;
    check(MeshClasses::serialize(again.classes, bytes2, error) && bytes == bytes2 && !bytes.empty() &&
              SameJoins(j.classes.joins, again.classes.joins) && !j.classes.joins.empty(),
          "file: the same tile judged twice, its neighbours in another order, gives the same bytes and the same "
          "joins in the same order");
    {
        bool sorted = true;
        for (std::size_t k = 1; k < j.classes.joins.size(); ++k)
        {
            MeshClasses::Join const& a = j.classes.joins[k - 1];
            MeshClasses::Join const& b = j.classes.joins[k];
            sorted = sorted && std::make_tuple(a.riser, a.lowerOwner, a.lowerFace, a.upperOwner, a.upperFace, a.x0,
                                               a.y0) < std::make_tuple(b.riser, b.lowerOwner, b.lowerFace,
                                                                       b.upperOwner, b.upperFace, b.x0, b.y0);
        }
        check(sorted, "file: the joins are sorted by riser, lower floor, upper floor and place, none twice");
    }
    Classes back;
    check(MeshClasses::parse(bytes.data(), bytes.size(), back, error), "file: read back (" + error + ")");
    check(back.cls == j.classes.cls && back.rcls == j.classes.rcls && back.rule == j.classes.rule &&
              back.mark == j.classes.mark && back.patch == j.classes.patch && back.faceHash == j.classes.faceHash &&
              back.fields == j.classes.fields && back.tileX == own.tileX && back.tileY == own.tileY,
          "file: what was read is what was written");
    // version 2 holds the joins
    check(bytes.size() > 8 && bytes[4] == 2, "file v2: the file is version 2");
    check(SameJoins(back.joins, j.classes.joins), "file v2: the joins are read back (" +
                                                      std::to_string(back.joins.size()) + " of " +
                                                      std::to_string(j.classes.joins.size()) + ")");
    check(MeshClasses::serialize(back, bytes2, error) && bytes == bytes2, "file: written again, the same bytes");
    check(back.Faces() == own.Faces() && back.cls == back.rcls &&
              std::count(back.mark.begin(), back.mark.end(), MeshClasses::NO_MARK) == std::ptrdiff_t(back.Faces()),
          "file: a row per face of the face file, no mark, the final class the rules'");

    // the hash a second way: the bytes of the class, rule and tris tables
    std::uint32_t h = 0x811c9dc5u;
    auto feed = [&](std::uint8_t b) { h = (h ^ b) * 0x01000193u; };
    for (std::uint8_t b : own.cls)
        feed(b);
    for (std::uint8_t b : own.rule)
        feed(b);
    for (std::uint32_t t : own.tris)
        for (int k = 0; k < 4; ++k)
            feed(static_cast<std::uint8_t>(t >> (8 * k)));
    check(MeshClasses::faceHash(own) == h && back.faceHash == h, "file: the face file's hash");
    check(MeshClasses::matches(back, own, error), "file: the classes are their face file's (" + error + ")");
    FaceFile other = own;
    other.cls[0] = other.cls[0] == MeshFaces::CLASS_FLOOR ? MeshFaces::CLASS_NONE : MeshFaces::CLASS_FLOOR;
    check(!MeshClasses::matches(back, other, error) && error.compare(0, 5, "stale") == 0,
          "file: a face file with another class is refused (" + error + ")");
    check(!MeshClasses::matches(back, files[1], error) && error.compare(0, 5, "stale") == 0,
          "file: another tile's face file is refused (" + error + ")");

    auto refused = [&](std::vector<std::uint8_t> const& b, char const* code)
    {
        Classes c;
        std::string e;
        bool const ok = !MeshClasses::parse(b.data(), b.size(), c, e) && e.compare(0, std::strlen(code), code) == 0;
        check(ok, std::string("file: refused as ") + code + " (" + e + ")");
    };
    std::vector<std::uint8_t> b = bytes;
    b.pop_back();
    refused(b, "truncated");
    b = bytes;
    b.insert(b.end(), 4, 0);
    refused(b, "trailing");
    b = bytes;
    b[0] ^= 0xff;
    refused(b, "bad-magic");
    b = bytes;
    b[4] = 9;
    refused(b, "bad-version");
    b = bytes;
    b[b.size() - 1] ^= 0xff;
    refused(b, "bad-end");
    Classes wrong = j.classes;
    wrong.rule[0] = 4;
    check(!MeshClasses::serialize(wrong, bytes2, error) && error.compare(0, 9, "bad-class") == 0,
          "file: a rule the file does not know is refused (" + error + ")");
    wrong = j.classes;
    wrong.rule[0] = 5;
    wrong.rcls[0] = MeshFaces::CLASS_FLOOR;
    wrong.cls[0] = MeshFaces::CLASS_FLOOR;
    check(MeshClasses::serialize(wrong, bytes2, error),
          "file: rule 5, the step face, is written as floor (" + error + ")");
    // the joins section: a row dropped from the bytes, rows out of order, a riser that is no face
    b = bytes;
    if (b.size() > 56)
        b.erase(b.end() - 56, b.end() - 4);
    refused(b, "truncated");
    wrong = j.classes;
    if (wrong.joins.size() > 1)
        std::swap(wrong.joins[0], wrong.joins[1]);
    check(wrong.joins.size() > 1 && !MeshClasses::serialize(wrong, bytes2, error) &&
              error.compare(0, 8, "bad-join") == 0,
          "file v2: joins out of order are refused (" + error + ")");
    wrong = j.classes;
    if (!wrong.joins.empty())
        wrong.joins.back().riser = static_cast<std::uint32_t>(wrong.Faces());
    check(!wrong.joins.empty() && !MeshClasses::serialize(wrong, bytes2, error) &&
              error.compare(0, 8, "bad-join") == 0,
          "file v2: a join at a riser that is no face of the file is refused (" + error + ")");
    {
        // the listing for the report writes no class: a tile judged with nothing round it and whole gives the
        // rows it found, and what would be a step is one of them
        std::uint64_t rows = 0, would = 0;
        for (FaceFile const& f : files)
        {
            Judged const one = Classify(f, {}, true);
            rows += one.stats.objectRows;
            would += one.stats.objectRowsWould;
        }
        check(would <= rows, "listing: the rows that would be steps are among the rows that touch an object (" +
                                 std::to_string(would) + " of " + std::to_string(rows) + ")");
    }
    wrong = j.classes;
    wrong.rule[0] = MeshClasses::RULE_NO_WAY_UP;
    wrong.rcls[0] = MeshFaces::CLASS_FLOOR;
    wrong.cls[0] = MeshFaces::CLASS_FLOOR;
    check(!MeshClasses::serialize(wrong, bytes2, error) && error.compare(0, 9, "bad-class") == 0,
          "file: no way up that is not none is refused (" + error + ")");
    wrong = j.classes;
    wrong.cls[0] = wrong.rcls[0] == MeshFaces::CLASS_FLOOR ? MeshFaces::CLASS_NONE : MeshFaces::CLASS_FLOOR;
    check(!MeshClasses::serialize(wrong, bytes2, error) && error.compare(0, 9, "bad-class") == 0,
          "file: a final class that differs without a mark is refused (" + error + ")");
    wrong.mark[0] = 0;
    check(MeshClasses::serialize(wrong, bytes2, error), "file: a mark sets the final class (" + error + ")");
    // a face the rules set none stays the face file's floor: anything else is stale
    {
        std::size_t noWay = own.Faces();
        for (std::size_t i = 0; i < own.Faces() && noWay == own.Faces(); ++i)
            if (back.rule[i] == MeshClasses::RULE_NO_WAY_UP)
                noWay = i;
        FaceFile steep = own;
        if (noWay < own.Faces())
            steep.cls[noWay] = MeshFaces::CLASS_STEEP;
        Classes same = back;
        same.faceHash = MeshClasses::faceHash(steep);
        check(noWay < own.Faces() && !MeshClasses::matches(same, steep, error) && error.compare(0, 5, "stale") == 0,
              "file: no way up on a face that is no floor of the face file is refused (" + error + ")");
    }
}
}

int main(int argc, char** argv)
{
    std::uint64_t seed = 20261201;
    std::string writeDir;
    for (int i = 1; i < argc; ++i)
    {
        if (std::strcmp(argv[i], "--seed") == 0 && i + 1 < argc)
            seed = std::strtoull(argv[++i], nullptr, 10);
        else if (std::strcmp(argv[i], "--write") == 0 && i + 1 < argc)
            writeDir = argv[++i];
    }
    std::cout << "seeds " << seed << " to " << seed + 19 << "\n";
    TestCases(writeDir);
    TestRim();
    TestMarks();
    for (int k = 0; k < 20; ++k)
        TestSeed(seed + std::uint64_t(k), k % 5 == 0 ? 0 : k % 5 == 1 ? 1 : 2);
    TestFile();
    check(exportedJoins == 0, "the stage exports no joins: a kept riser is the step face (" +
                                  std::to_string(exportedJoins) + ")");
    std::cout << "mesh-classes: " << passed << " passed, " << failed << " failed\n";
    return failed ? 1 : 0;
}
