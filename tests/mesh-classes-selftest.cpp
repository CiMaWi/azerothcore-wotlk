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

// Selftest of the classes stage (MeshClasses.h, pathing PA142a): the rules Step and Hillside on built geometry.
//   1. stairs: 100 steps with shared corners and 100 standing on their treads without a shared edge (every riser a
//      step), risers of 1.2 yd (none), a stair with nosings whose first riser is sunk into the ground (the
//      nosing's underside carries the step and stays none), a spiral whose risers meet at the axis;
//   2. what must not join: a wall of three rows of 1 yd with ground on both sides; a crate of 1.5 yd; and the kerb
//      case, a crate of 1 yd, whose sides are steps;
//   3. what the review of the first rule showed: a wall on a floor sheet that slopes along it, and a wall between
//      the ground and an inner floor 0.5 yd higher whose foot row ends at that floor's height (walls' feet: none);
//      the same wall with a door open above the foot row (the foot row is a step); a barrel whose side is two rows
//      of faces (both rows steps); a stair whose bottom riser reaches 3 yd under the ground (a step); a wall of
//      low rows with a walk behind its top row (that row a step, the rows under the walk none);
//   4. what the stage keeps for the rule that follows: every pair of floors a step joins with the two heights, the
//      floor patches across shared edges and across the tiles' rims; a tile judged alone sets no step within the
//      guard of a tile that is not loaded and counts it unjudged;
//   5. hillsides: a band of 55 degrees rising under a step between two floor strips (steps), one rising 3 yd (stays
//      steep), terrain on its lattice whose triangles alternate between floor and steep (hillside), a slope of 55
//      degrees throughout (stays steep) and a square of 65 degrees (stays none); the whole-slope reading;
//   7. seeded: the geometry above and random boxes, the faces shuffled, cut into one to four tiles and loaded in a
//      random order: every face's class and rule are those of all faces judged at once; a tile judged alone
//      differs only in faces it reports as unjudged;
//   8. the file: bytes read back and written again are the same bytes; what the reader refuses; a face file that
//      is not the classes' own is refused.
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
    T_STEP,  // floor by rule step
    T_HILL,  // floor by rule hillside
    T_NONE,  // none by slope, unchanged
    T_STEEP, // steep by slope, unchanged
    T_FLOOR  // floor by slope, unchanged
};

struct Tri
{
    World p[3];
    Source s;
    int tag;
    int group;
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

// a stair rising along x from (x0, y0, 0), 2 yd wide. gap > 0: the risers stand on the treads and end under them
// without a shared corner, the treads reach 0.1 yd under the next riser. sunk: the first riser starts this far under
// the ground
void Stair(Scene& s, double x0, double y0, int steps, double tread, double riser, double gap, int riserTag,
           double sunk = 0.0)
{
    s.NewModel();
    for (int k = 1; k <= steps; ++k)
    {
        double const xr = x0 + tread * (k - 1);
        double const zl = k == 1 ? -sunk : riser * (k - 1);
        double const zh = riser * k;
        s.tag = riserTag;
        double const inset = gap > 0.0 ? 0.05 : 0.0;
        s.Quad({ xr, y0 + inset, zl + gap }, { xr, y0 + 2.0 - inset, zl + gap }, { xr, y0 + 2.0 - inset, zh - gap },
               { xr, y0 + inset, zh - gap }, BACK);
        s.tag = T_FLOOR;
        double const xe = xr + tread + (gap > 0.0 ? 0.1 : 0.0);
        s.Quad({ xr, y0, zh }, { xe, y0, zh }, { xe, y0 + 2.0, zh }, { xr, y0 + 2.0, zh }, UP);
    }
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
        s.tag = T_STEP;
        s.Quad({ xr, y0, zl }, { xr, y0 + 2.0, zl }, { xr, y0 + 2.0, zn }, { xr, y0, zn }, BACK);
        s.tag = T_NONE;
        s.Quad({ xn, y0, zn }, { xr, y0, zn }, { xr, y0 + 2.0, zn }, { xn, y0 + 2.0, zn }, DOWN);
        s.tag = T_STEP;
        s.Quad({ xn, y0, zn }, { xn, y0 + 2.0, zn }, { xn, y0 + 2.0, zh }, { xn, y0, zh }, BACK);
        s.tag = T_FLOOR;
        s.Quad({ xn, y0, zh }, { xr + 0.5, y0, zh }, { xr + 0.5, y0 + 2.0, zh }, { xn, y0 + 2.0, zh }, UP);
    }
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
        s.tag = T_STEP;
        s.Quad({ cx, cy, zl }, { rimA.x, rimA.y, zl }, { rimA.x, rimA.y, zh }, { cx, cy, zh },
               { std::sin(a), -std::cos(a), 0.0 });
        s.tag = T_FLOOR;
        s.Facing({ cx, cy, zh }, { rimA.x, rimA.y, zh }, { rimB.x, rimB.y, zh }, UP);
    }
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
    s.tag = T_FLOOR;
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
    s.tag = T_FLOOR;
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
    s.tag = T_FLOOR;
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
    s.tag = door ? T_STEP : T_NONE;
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
// strip of floor on its top: the top row is a step between the walk and the strip (a parapet), the rows under the
// walk are a wall
void WallWithWalk(Scene& s, double x0, double y0)
{
    s.NewModel();
    double const y1 = y0 + 4.0;
    s.tag = T_FLOOR;
    s.Quad({ x0, y0 - 1.0, 5.25 }, { x0 + 3.0, y0 - 1.0, 5.25 }, { x0 + 3.0, y1 + 1.0, 5.25 },
           { x0, y1 + 1.0, 5.25 }, UP);
    s.Quad({ x0, y0, 6.0 }, { x0 + 0.3, y0, 6.0 }, { x0 + 0.3, y1, 6.0 }, { x0, y1, 6.0 }, UP);
    for (int row = 0; row < 8; ++row)
    {
        double const zl = 0.75 * row;
        double const zh = zl + 0.75;
        s.tag = row == 7 ? T_STEP : T_NONE;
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
    s.tag = T_STEP;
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
    s.tag = T_STEP;
    for (int row = 0; row < 2; ++row)
    {
        double const zl = 0.5 * row;
        double const zh = zl + 0.5;
        s.Quad({ x0, y0, zl }, { x0, y1, zl }, { x0, y1, zh }, { x0, y0, zh }, { -1.0, 0.0, 0.0 });
        s.Quad({ x1, y0, zl }, { x1, y1, zl }, { x1, y1, zh }, { x1, y0, zh }, { 1.0, 0.0, 0.0 });
        s.Quad({ x0, y0, zl }, { x1, y0, zl }, { x1, y0, zh }, { x0, y0, zh }, { 0.0, -1.0, 0.0 });
        s.Quad({ x0, y1, zl }, { x1, y1, zl }, { x1, y1, zh }, { x0, y1, zh }, { 0.0, 1.0, 0.0 });
    }
    s.tag = T_FLOOR;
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
    s.Case("stair of 100 steps, shared corners: every riser a step");
    Stair(s, 4.0, 4.0, 100, 0.5, 0.4, 0.0, T_STEP);
    s.Case("stair of 100 steps, risers standing on the treads 0.01 yd apart: every riser a step");
    Stair(s, 4.0, 10.0, 100, 0.5, 0.4, 0.01, T_STEP);
    s.Case("stair with risers of 1.2 yd: none");
    Stair(s, 4.0, 16.0, 5, 0.5, 1.2, 0.0, T_NONE);
    s.Case("stair with nosings, the first riser sunk into the ground: riser and front are steps, not the underside");
    NosingStair(s, 4.0, 22.0, 10);
    s.Case("spiral stair, the risers meeting at the axis: every riser a step");
    Spiral(s, 12.0, 32.0, 10);
    s.Case("wall of three rows of 1 yd, ground on both sides: none");
    WallOfRows(s, 30.0, 4.0);
    s.Case("crate of 1 yd (the kerb case): its sides are steps");
    Crate(s, 36.0, 4.0, 1.0, T_STEP);
    s.Case("crate of 1.5 yd: its sides stay none");
    Crate(s, 40.0, 4.0, 1.5, T_NONE);
    s.Case("band of 55 degrees rising 0.8 yd between two floor strips (terrain off the lattice): steps");
    Band(s, 44.0, 28.0, 0.8, 2.0, T_STEP);
    s.Case("slope of 55 degrees rising 3 yd between two floor strips: stays steep");
    Band(s, 44.0, 40.0, 3.0, 8.0, T_STEEP);
    s.Case("terrain on the lattice: alternating quarters are hillside, 55 degrees throughout stays steep, 65 none");
    LatticeTerrain(s, static_cast<long long>(std::ceil((s.base.x + 60.0) / SQUARE)),
                   static_cast<long long>(std::ceil((s.base.y + 2.0) / SQUARE)));
    s.Case("wall on a floor sheet that slopes along it: none");
    WallOnSlope(s, 18.0, 30.0);
    s.Case("wall between the ground and an inner floor 0.5 yd higher, the foot row ending at its height: none");
    WallAtInnerFloor(s, 26.0, 30.0, false);
    s.Case("the same wall with a door open above the foot row: the foot row is a step");
    WallAtInnerFloor(s, 26.0, 38.0, true);
    s.Case("wall sheet of low rows with a walk behind its top row: that row is a step, the rows under it none");
    WallWithWalk(s, 38.0, 44.0);
    s.Case("barrel whose side is two rows of faces: both rows are steps");
    Barrel(s, 34.0, 30.0);
    s.Case("stair whose bottom riser reaches 3 yd under the ground: every riser a step");
    Stair(s, 34.0, 36.0, 5, 0.5, 0.4, 0.0, T_STEP, 3.0);
    s.Case("wall beside a stair's first step, its faces a fan round the kerb's top corner: none, the kerb a step");
    WallBesideKerb(s, 50.0, 52.0);
    s.Case("kerb under a rail on two posts that leaves an opening of 0.3 yd over it: none");
    KerbUnderRail(s, 18.0, 44.0);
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
    std::vector<float> verts;
    std::vector<int> tris;
    std::vector<Source> sources;
    for (int t : order)
    {
        Tri const& tri = scene.tris[std::size_t(t)];
        for (World const& p : tri.p)
        {
            tris.push_back(int(verts.size() / 3));
            verts.insert(verts.end(), { float(p.y), float(p.z), float(p.x) });
        }
        sources.push_back(tri.s);
    }
    MeshFaces::TileInput in;
    in.tileX = xx;
    in.tileY = yy;
    in.solidVerts = verts.data();
    in.solidVertCount = int(verts.size() / 3);
    in.solidTris = tris.data();
    in.solidTriCount = int(tris.size() / 3);
    in.solidSource = sources.data();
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

Judged Classify(FaceFile const& own, std::vector<FaceFile const*> const& around, bool whole)
{
    MeshClasses::Input in;
    in.own = &own;
    in.around = around;
    in.whole = whole;
    Judged j;
    MeshClasses::classify(in, j.classes, j.stats);
    return j;
}

using Verdicts = std::map<Key, std::pair<int, int>>;

Verdicts VerdictsOf(FaceFile const& f, Classes const& c)
{
    Verdicts v;
    for (std::size_t i = 0; i < f.Faces() && i < c.Faces(); ++i)
        v[KeyOf(f, i)] = { int(c.cls[i]), int(c.rule[i]) };
    return v;
}

struct Kept
{
    int risers = 0;      // faces of the first stair's risers
    int wrongRisers = 0; // of them without the joins meant
    int joins = 0;
    int wrongJoins = 0;
    int ground = 0;      // faces of the ground
    int wrongGround = 0; // of them not in the one patch of the whole ground
    int rimSteps = 0;    // steps (all faces judged at once) within the guard of the four tiles' rims
    int wrongRim = 0;    // what a tile judged alone gets wrong there
};

// What the stage keeps of one tile judged with the others round it: the joins of the first stair's risers (the
// tread below and the tread above, with their heights and their patches of two faces), the ground as one patch
void CheckKept(Scene const& scene, FaceFile const& file, Judged const& j, Kept& kept)
{
    MeshClasses::Stats const& st = j.stats;
    std::map<Key, std::size_t> at;
    for (std::size_t i = 0; i < file.Faces(); ++i)
        at[KeyOf(file, i)] = i;
    std::multimap<std::uint32_t, MeshClasses::Join const*> of;
    std::size_t steps = 0;
    for (std::size_t k = 0; k < st.joins.size(); ++k)
    {
        MeshClasses::Join const& join = st.joins[k];
        ++kept.joins;
        bool const ok = join.step < file.Faces() && j.classes.rule[join.step] == MeshClasses::RULE_STEP &&
                        join.upperZ - join.lowerZ >= 0.0199f && join.upperZ - join.lowerZ <= 1.0701f &&
                        join.lowerPatch < st.floorPatches.size() && join.upperPatch < st.floorPatches.size() &&
                        (k == 0 || st.joins[k - 1].step <= join.step);
        kept.wrongJoins += ok ? 0 : 1;
        steps += k == 0 || st.joins[k - 1].step != join.step ? 1 : 0;
        if (ok)
            of.emplace(join.step, &join);
    }
    // every step between two floors has a join
    kept.wrongJoins += steps == st.stepPair ? 0 : 1;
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
                            std::fabs(st.floorPatches[patch].area - 3360.0) < 0.5 && !st.floorPatches[patch].cut;
            kept.wrongGround += ok ? 0 : 1;
            continue;
        }
        if (t.group != 1 || t.tag != T_STEP)
            continue;
        ++kept.risers;
        int const step = int(std::lround((t.p[0].x - scene.base.x - 4.0) / 0.5)) + 1;
        auto const range = of.equal_range(static_cast<std::uint32_t>(i));
        bool ok = range.first != range.second && patch == MeshClasses::NO_PATCH;
        for (auto r = range.first; r != range.second && ok; ++r)
        {
            MeshClasses::Join const& join = *r->second;
            MeshClasses::FloorPatch const& lower = st.floorPatches[join.lowerPatch];
            MeshClasses::FloorPatch const& upper = st.floorPatches[join.upperPatch];
            ok = std::fabs(join.lowerZ - 0.4 * (step - 1)) < 1e-3 && std::fabs(join.upperZ - 0.4 * step) < 1e-3 &&
                 join.lowerPatch != join.upperPatch && std::fabs(upper.area - 1.0) < 1e-3 && upper.faces == 2 &&
                 !upper.cut &&
                 (step == 1 ? std::fabs(lower.area - 3360.0) < 0.5
                            : std::fabs(lower.area - 1.0) < 1e-3 && lower.faces == 2);
        }
        kept.wrongRisers += ok ? 0 : 1;
    }
}

// A tile judged alone: no face within the guard of a tile that is not loaded is a step, those that are steps when
// all is loaded are counted unjudged, and the ground's patch is cut
void CheckRim(Scene const& scene, FaceFile const& file, std::map<Key, std::pair<int, int>> const& verdicts,
              Judged const& alone, Kept& kept)
{
    std::map<Key, int> group;
    for (Tri const& t : scene.tris)
        group[KeyOf(scene, t)] = t.group;
    MeshClasses::Stats const& st = alone.stats;
    for (std::size_t i = 0; i < file.Faces(); ++i)
    {
        Key const key = KeyOf(file, i);
        if (group[key] == 0)
        {
            std::uint32_t const patch = i < st.floorPatch.size() ? st.floorPatch[i] : MeshClasses::NO_PATCH;
            kept.wrongRim += patch < st.floorPatches.size() && st.floorPatches[patch].cut ? 0 : 1;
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
        bool const step = verdicts.at(key).second == MeshClasses::RULE_STEP;
        kept.rimSteps += step ? 1 : 0;
        if (alone.classes.rule[i] == MeshClasses::RULE_STEP || (step && !st.unjudged[i]))
            ++kept.wrongRim;
    }
}

// The built cases: what each face becomes when all faces are judged at once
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
        std::size_t const g = std::size_t(t.group);
        ++total[g];
        bool ok = false;
        bool asBuilt = false;
        switch (t.tag)
        {
            case T_STEP:
                asBuilt = by == MeshFaces::CLASS_NONE || by == MeshFaces::CLASS_STEEP;
                ok = got == std::pair<int, int> { MeshFaces::CLASS_FLOOR, MeshClasses::RULE_STEP };
                break;
            case T_HILL:
                asBuilt = by == MeshFaces::CLASS_STEEP;
                ok = got == std::pair<int, int> { MeshFaces::CLASS_FLOOR, MeshClasses::RULE_HILLSIDE };
                break;
            default:
            {
                int const want = t.tag == T_NONE ? MeshFaces::CLASS_NONE
                                 : t.tag == T_STEEP ? MeshFaces::CLASS_STEEP : MeshFaces::CLASS_FLOOR;
                asBuilt = by == want;
                ok = got == std::pair<int, int> { want, MeshClasses::RULE_UNCHANGED };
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
    check(st.stepUnjudged == 0 && st.hillsideUnjudged == 0, "cases: nothing is unjudged when all is given");
    check(st.stepPair > 0 && st.stepPair + st.stepBump == st.ruleFaces[MeshClasses::RULE_STEP],
          "cases: the steps are counted by clause (" + std::to_string(st.stepPair) + " between two floors, " +
              std::to_string(st.stepBump) + " by the second clause)");
    // the two triangles of a riser are one patch, two risers of the first stair are two
    {
        std::map<Key, std::uint32_t> patch;
        for (std::size_t i = 0; i < all.Faces(); ++i)
            patch[KeyOf(all, i)] = whole.classes.patch[i];
        Tri const* first = nullptr;
        for (Tri const& t : scene.tris)
            if (t.group == 1 && t.tag == T_STEP)
            {
                first = &t;
                break;
            }
        bool ok = first != nullptr;
        if (ok)
        {
            std::uint32_t const p0 = patch[KeyOf(scene, first[0])];
            std::uint32_t const p1 = patch[KeyOf(scene, first[1])];
            std::uint32_t const p4 = patch[KeyOf(scene, first[4])];
            ok = p0 != MeshClasses::NO_PATCH && p0 == p1 && p4 != MeshClasses::NO_PATCH && p4 != p0;
        }
        check(ok, "cases: a riser's two faces are one patch, the next riser's another");
    }

    // the same faces cut into the four tiles, each judged with the others round it
    Kept kept;
    std::size_t differing = 0;
    std::size_t compared = 0;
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
        differing += j.stats.stepUnjudged + j.stats.hillsideUnjudged;
        if (files[k].Faces())
        {
            CheckKept(scene, files[k], j, kept);
            CheckRim(scene, files[k], verdicts, Classify(files[k], {}, false), kept);
        }
        if (!writeDir.empty() && files[k].Faces())
        {
            std::string error;
            std::string const stem = writeDir + "/";
            bool ok = MeshFaces::writeFile(stem + MeshFaces::fileName(0, files[k].tileX, files[k].tileY), files[k],
                                           error);
            std::vector<std::uint8_t> bytes;
            ok = ok && MeshClasses::serialize(j.classes, bytes, error);
            std::ofstream out(stem + MeshClasses::fileName(0, files[k].tileX, files[k].tileY),
                              std::ios::binary | std::ios::trunc);
            out.write(reinterpret_cast<char const*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
            check(ok && bool(out), "cases: the files of a tile are written (" + error + ")");
        }
    }
    check(compared == all.Faces() && differing == 0,
          "cases: cut into four tiles every face has the same class and rule (" + std::to_string(differing) +
              " of " + std::to_string(compared) + " differ)");
    check(kept.risers == 200 && kept.wrongRisers == 0,
          "kept: each riser of the first stair joins the tread below it and the tread above it, with their heights "
          "and their patches (" + std::to_string(kept.wrongRisers) + " of " + std::to_string(kept.risers) +
              " faces wrong)");
    check(kept.joins > 0 && kept.wrongJoins == 0,
          "kept: every join names a step, two floor patches and a rise within the step, and every step between two "
          "floors has one (" + std::to_string(kept.wrongJoins) + " of " + std::to_string(kept.joins) + " wrong)");
    check(kept.ground > 0 && kept.wrongGround == 0,
          "kept: the ground is one floor patch of 3,360 sq yd across the four tiles' rims (" +
              std::to_string(kept.wrongGround) + " of " + std::to_string(kept.ground) + " faces wrong)");
    check(kept.rimSteps >= 10 && kept.wrongRim == 0,
          "rim: a tile judged alone sets no step within the guard of the tiles that are not loaded, counts the "
          "steps there unjudged and cuts the ground's patch (" + std::to_string(kept.wrongRim) + " wrong, " +
              std::to_string(kept.rimSteps) + " steps there)");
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

    std::vector<FaceFile> const files = Cut(scene, &rng);
    int tiles = 0;
    std::size_t compared = 0;
    std::size_t differing = 0;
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
        unjudgedWithAll += with.stats.stepUnjudged + with.stats.hillsideUnjudged;
        for (std::size_t i = 0; i < files[k].Faces(); ++i)
        {
            std::pair<int, int> const& want = verdicts.at(KeyOf(files[k], i));
            ++compared;
            if (want != std::pair<int, int> { int(with.classes.cls[i]), int(with.classes.rule[i]) })
                ++differing;
            if (want != std::pair<int, int> { int(alone.classes.cls[i]), int(alone.classes.rule[i]) })
            {
                if (i < alone.stats.unjudged.size() && alone.stats.unjudged[i])
                    ++aloneExcluded;
                else
                    ++aloneDiffering;
            }
        }
    }
    std::cout << "seed " << seed << ": cut at " << cutX << ", " << cutY << "; " << tiles << " tiles, " << compared
              << " faces, " << differing << " differ; alone: " << aloneDiffering << " differ, " << aloneExcluded
              << " unjudged by the cut\n";
    std::string const at = "seed " + std::to_string(seed) + ": ";
    check(compared == scene.tris.size() && tiles == (kind == 0 ? 1 : kind == 1 ? 2 : 4),
          at + "the faces lie in the tiles meant (" + std::to_string(tiles) + " tiles, " + std::to_string(compared) +
              " of " + std::to_string(scene.tris.size()) + " faces)");
    check(differing == 0 && unjudgedWithAll == 0,
          at + "no face's class or rule changes with the order or the tile its neighbours are loaded in (" +
              std::to_string(differing) + " differ, " + std::to_string(unjudgedWithAll) + " unjudged)");
    check(aloneDiffering == 0, at + "a tile judged alone differs only in faces it reports unjudged (" +
                                   std::to_string(aloneDiffering) + " differ)");
    if (kind == 0)
        check(aloneExcluded == 0, at + "without a cut nothing is unjudged (" + std::to_string(aloneExcluded) + ")");
}

// The file
void TestFile()
{
    Scene const scene = Build(50.0, 30.0);
    std::vector<FaceFile> const files = Cut(scene, nullptr);
    FaceFile const& own = files[0];
    std::vector<FaceFile const*> const around { &files[1], &files[2], &files[3] };
    Judged const j = Classify(own, around, false);
    Judged const again = Classify(own, { &files[3], &files[1], &files[2] }, false);
    std::vector<std::uint8_t> bytes, bytes2;
    std::string error;
    check(MeshClasses::serialize(j.classes, bytes, error), "file: written (" + error + ")");
    if (bytes.empty())
        return;
    check(MeshClasses::serialize(again.classes, bytes2, error) && bytes == bytes2 && !bytes.empty(),
          "file: the same tile judged twice, its neighbours in another order, gives the same bytes");
    Classes back;
    check(MeshClasses::parse(bytes.data(), bytes.size(), back, error), "file: read back (" + error + ")");
    check(back.cls == j.classes.cls && back.rcls == j.classes.rcls && back.rule == j.classes.rule &&
              back.mark == j.classes.mark && back.patch == j.classes.patch && back.faceHash == j.classes.faceHash &&
              back.fields == j.classes.fields && back.tileX == own.tileX && back.tileY == own.tileY,
          "file: what was read is what was written");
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
    wrong.rule[0] = MeshClasses::RULE_STEP;
    wrong.rcls[0] = MeshFaces::CLASS_NONE;
    wrong.cls[0] = MeshFaces::CLASS_NONE;
    check(!MeshClasses::serialize(wrong, bytes2, error) && error.compare(0, 9, "bad-class") == 0,
          "file: a step that is not floor is refused (" + error + ")");
    wrong = j.classes;
    wrong.cls[0] = wrong.rcls[0] == MeshFaces::CLASS_FLOOR ? MeshFaces::CLASS_NONE : MeshFaces::CLASS_FLOOR;
    check(!MeshClasses::serialize(wrong, bytes2, error) && error.compare(0, 9, "bad-class") == 0,
          "file: a final class that differs without a mark is refused (" + error + ")");
    wrong.mark[0] = 0;
    check(MeshClasses::serialize(wrong, bytes2, error), "file: a mark sets the final class (" + error + ")");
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
    for (int k = 0; k < 20; ++k)
        TestSeed(seed + std::uint64_t(k), k % 5 == 0 ? 0 : k % 5 == 1 ? 1 : 2);
    TestFile();
    std::cout << "mesh-classes: " << passed << " passed, " << failed << " failed\n";
    return failed ? 1 : 0;
}
