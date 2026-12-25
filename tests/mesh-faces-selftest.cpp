/*
 * Copyright (C) 2016+     AzerothCore <www.azerothcore.org>, released under GNU GPL v2 license, you may redistribute it
 * and/or modify it under version 2 of the License, or (at your option), any later version.
 */

// Offline selftest of the face file (src/tools/mmaps_generator/MeshFaces.h; pathing PA140, PA.29). Written before the
// code. It builds its own geometry in the loaders' arrays (Recast's frame: world y, z, x; three ints a triangle):
//   1. the class by slope on built faces: a flat, ramps of 49, 51, 59 and 61 degrees, a ceiling, a vertical face,
//      each against the class worked out in double from its normal; faces at exactly 50 and 60 degrees as today's
//      calls (rcClearUnwalkableTriangles, MeshRules::modAlmostUnwalkableTriangles) decide them;
//   2. a model turned and scaled in loadVMap's order (row vector times rotation, times scale, plus position, x and y
//      mirrored), a WMO and an M2 (whose corners the loader reverses): each face's class from its world normal, its
//      identity (model name, group, index) and its winding (counter-clockwise seen from above when it looks up);
//   3. faces in a walkable, a plain and a blocked marked area, and liquid faces (one in a blocked area);
//   4. random faces with random marked areas: the class function against today's calls face for face, and against
//      the slope worked out in double away from the two angles;
//   5. the tile by centroid: two neighbouring tiles from one window, every face in exactly one file with the same
//      identity, neighbours across edges (open, in the file, in the other tile, shared by three);
//   6. the writer and the reader: bytes read back and written again are the same bytes; what the reader refuses.
// Run by the hub's tools/selftests.js (tests/selftests.json).
//
// Arguments: --seed N (of the random faces; printed), --write FILE (also writes the tile of 5 there, for
// `node tools/nav/lib/mesh-face.js info FILE`).

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <set>
#include <string>
#include <tuple>
#include <vector>

#include "MeshFaces.h"
#include "MeshRules.h"
#include "Recast.h"

namespace
{
using namespace MMAP;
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

struct World
{
    double x, y, z;
};

// a list of triangles in the loaders' arrays
struct Scene
{
    std::vector<float> verts;
    std::vector<int> tris;
    std::vector<Source> source;
    std::vector<unsigned char> areas; // liquid lists only

    int Vertex(World const& p)
    {
        verts.push_back(float(p.y));
        verts.push_back(float(p.z));
        verts.push_back(float(p.x));
        return int(verts.size() / 3) - 1;
    }

    void Tri(World const& a, World const& b, World const& c, Source const& s, unsigned char area = 0)
    {
        int const ia = Vertex(a);
        int const ib = Vertex(b);
        int const ic = Vertex(c);
        tris.insert(tris.end(), { ia, ib, ic });
        source.push_back(s);
        areas.push_back(area);
    }

    int Count() const { return int(tris.size() / 3); }
};

// a face rising at `degrees` along world x, looking up (counter-clockwise seen from above): normal (-sin, 0, cos)
void Ramp(Scene& scene, World const& at, double degrees, Source const& s, bool down = false)
{
    double const r = degrees * PI / 180.0;
    World const b { at.x + 4.0 * std::cos(r), at.y, at.z + 4.0 * std::sin(r) };
    World const c { at.x, at.y + 4.0, at.z };
    if (down)
        scene.Tri(at, c, b, s);
    else
        scene.Tri(at, b, c, s);
}

// the slope of a triangle of the list in degrees, in double from its corners (over 90: it looks down)
double SlopeOf(Scene const& scene, int t)
{
    double p[3][3];
    for (int k = 0; k < 3; ++k)
        for (int a = 0; a < 3; ++a)
            p[k][a] = scene.verts[std::size_t(scene.tris[std::size_t(t * 3 + k)]) * 3 + std::size_t(a)];
    // Recast's frame: the normal's y is world up
    double const e0[3] = { p[1][0] - p[0][0], p[1][1] - p[0][1], p[1][2] - p[0][2] };
    double const e1[3] = { p[2][0] - p[0][0], p[2][1] - p[0][1], p[2][2] - p[0][2] };
    double const n[3] = { e0[1] * e1[2] - e0[2] * e1[1], e0[2] * e1[0] - e0[0] * e1[2], e0[0] * e1[1] - e0[1] * e1[0] };
    double const len = std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
    return len > 0.0 ? std::acos(std::fmax(-1.0, std::fmin(1.0, n[1] / len))) * 180.0 / PI : 90.0;
}

std::uint8_t ClassBySlope(double degrees)
{
    return degrees < 50.0 ? MeshFaces::CLASS_FLOOR : degrees < 60.0 ? MeshFaces::CLASS_STEEP : MeshFaces::CLASS_NONE;
}

struct Classes
{
    std::vector<std::uint8_t> cls;
    std::vector<std::uint8_t> rule;
    std::vector<std::uint16_t> mark;
};

Classes Classify(Scene const& s, std::vector<MeshRules::MarkedBox const*> const& marked)
{
    Classes c;
    c.cls.resize(std::size_t(s.Count()));
    c.rule.resize(std::size_t(s.Count()));
    c.mark.resize(std::size_t(s.Count()));
    MeshFaces::classifySolid(s.verts.data(), int(s.verts.size() / 3), s.tris.data(), s.Count(), marked,
                             MeshFaces::Params(), c.cls.data(), c.rule.data(), c.mark.data());
    return c;
}

// the calls of the old generator's stage borders (gone since pathing-2 PB34a), written out here: the
// reference of the class function
std::vector<unsigned char> TodaysCalls(Scene const& s, std::vector<MeshRules::MarkedBox const*> const& marked)
{
    std::vector<MeshRules::MarkedBox const*> walkable;
    for (MeshRules::MarkedBox const* box : marked)
        if (box->kind == MeshRules::MarkedKind::Walkable)
            walkable.push_back(box);
    std::vector<unsigned char> areas(std::size_t(s.Count()), MeshRules::AREA_GROUND);
    rcContext ctx(false);
    rcClearUnwalkableTriangles(&ctx, 60.0f, s.verts.data(), int(s.verts.size() / 3), s.tris.data(), s.Count(),
                               areas.data());
    MeshRules::modAlmostUnwalkableTriangles(50.0f, s.verts.data(), s.tris.data(), s.Count(), areas.data());
    for (int t : MeshRules::walkableTriangles(walkable, s.verts.data(), s.tris.data(), s.Count()))
        areas[std::size_t(t)] = MeshRules::AREA_GROUND;
    return areas;
}

std::uint8_t ClassOfArea(unsigned char area)
{
    return area == MeshRules::AREA_GROUND ? MeshFaces::CLASS_FLOOR
           : area == MeshRules::AREA_STEEP ? MeshFaces::CLASS_STEEP
                                           : MeshFaces::CLASS_NONE;
}

Source Terrain(std::uint32_t index)
{
    Source s;
    s.origin = MeshFaces::ORIGIN_TERRAIN;
    s.owner = MeshFaces::terrainOwner(48, 30);
    s.group = (index / 4) / 1024 * 16 + (index / 4) % 128 / 8;
    s.index = index;
    return s;
}

// 1. the class by slope on built faces
void TestSlopes()
{
    Scene s;
    double const angles[] = { 0.0, 49.0, 51.0, 59.0, 61.0, 90.0 };
    for (double a : angles)
        Ramp(s, { 0.0, 0.0, 0.0 }, a, Terrain(0));
    Ramp(s, { 0.0, 0.0, 5.0 }, 0.0, Terrain(1), true); // a ceiling
    Ramp(s, { 0.0, 0.0, 0.0 }, 50.0, Terrain(2));
    Ramp(s, { 0.0, 0.0, 0.0 }, 60.0, Terrain(3));
    Classes const c = Classify(s, {});
    std::vector<unsigned char> const today = TodaysCalls(s, {});
    std::uint8_t const expect[] = { MeshFaces::CLASS_FLOOR, MeshFaces::CLASS_FLOOR, MeshFaces::CLASS_STEEP,
                                    MeshFaces::CLASS_STEEP, MeshFaces::CLASS_NONE,  MeshFaces::CLASS_NONE,
                                    MeshFaces::CLASS_NONE };
    char const* names[] = { "flat", "49", "51", "59", "61", "vertical", "ceiling" };
    for (int t = 0; t < 7; ++t)
    {
        check(c.cls[std::size_t(t)] == expect[t], std::string("slope: ") + names[t] + " has class " +
                                                       std::to_string(c.cls[std::size_t(t)]));
        check(c.rule[std::size_t(t)] == MeshFaces::RULE_SLOPE && c.mark[std::size_t(t)] == MeshFaces::NO_MARK,
              std::string("slope: ") + names[t] + " is set by the slope rule");
        check(ClassBySlope(SlopeOf(s, t)) == expect[t], std::string("slope: ") + names[t] + " worked out in double");
    }
    for (int t = 7; t < 9; ++t)
    {
        check(c.cls[std::size_t(t)] == ClassOfArea(today[std::size_t(t)]),
              std::string("slope: exactly ") + (t == 7 ? "50" : "60") + " degrees as today's calls decide");
        std::cout << "exactly " << (t == 7 ? 50 : 60) << " degrees (float corners): class "
                  << int(c.cls[std::size_t(t)]) << " (0 none, 1 steep, 2 floor)\n";
    }
    check(MeshFaces::differences(today, c.cls.data(), c.rule.data(), s.Count()) == 0, "slope: no differences");
}

// G3D::Matrix3::fromEulerAnglesXYZ(x, y, z) = Rx(x) * Ry(y) * Rz(z), row-major
void EulerXYZ(double x, double y, double z, double m[3][3])
{
    double const cx = std::cos(x), sx = std::sin(x), cy = std::cos(y), sy = std::sin(y), cz = std::cos(z),
                 sz = std::sin(z);
    double const rx[3][3] = { { 1, 0, 0 }, { 0, cx, -sx }, { 0, sx, cx } };
    double const ry[3][3] = { { cy, 0, sy }, { 0, 1, 0 }, { -sy, 0, cy } };
    double const rz[3][3] = { { cz, -sz, 0 }, { sz, cz, 0 }, { 0, 0, 1 } };
    double yz[3][3];
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            yz[i][j] = ry[i][0] * rz[0][j] + ry[i][1] * rz[1][j] + ry[i][2] * rz[2][j];
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            m[i][j] = rx[i][0] * yz[0][j] + rx[i][1] * yz[1][j] + rx[i][2] * yz[2][j];
}

// a model's vertex placed as TerrainBuilder::transform places it (row vector * rotation * scale + position, x and y
// mirrored), the spawn's position less 32 tiles as loadVMap gives it
World Place(World const& v, MeshFaces::Model const& model, double const spawn[3])
{
    double m[3][3];
    EulerXYZ(PI * model.place[5] / -180.0, PI * model.place[3] / -180.0, PI * model.place[4] / -180.0, m);
    double const r[3] = { v.x * m[0][0] + v.y * m[1][0] + v.z * m[2][0], v.x * m[0][1] + v.y * m[1][1] + v.z * m[2][1],
                          v.x * m[0][2] + v.y * m[1][2] + v.z * m[2][2] };
    double const scale = model.place[6];
    World const w { r[0] * scale + (spawn[0] - 32 * GRID), r[1] * scale + (spawn[1] - 32 * GRID),
                    r[2] * scale + spawn[2] };
    return { -w.x, -w.y, w.z };
}

// the signed area seen from above of face f of a file, in double
double AreaFromAbove(FaceFile const& f, std::size_t face)
{
    float const* a = &f.points[std::size_t(f.tris[face * 3]) * 3];
    float const* b = &f.points[std::size_t(f.tris[face * 3 + 1]) * 3];
    float const* c = &f.points[std::size_t(f.tris[face * 3 + 2]) * 3];
    return (double(b[0]) - a[0]) * (double(c[1]) - a[1]) - (double(b[1]) - a[1]) * (double(c[0]) - a[0]);
}

MeshFaces::TileInput InputOf(Scene const& solid, Scene const& liquid, std::vector<MeshFaces::Model> const& models,
                             int xx, int yy)
{
    MeshFaces::TileInput in;
    in.map = 0;
    in.tileX = xx;
    in.tileY = yy;
    in.solidVerts = solid.verts.data();
    in.solidVertCount = int(solid.verts.size() / 3);
    in.solidTris = solid.tris.data();
    in.solidTriCount = solid.Count();
    in.solidSource = solid.source.data();
    in.liquidVerts = liquid.verts.data();
    in.liquidTris = liquid.tris.data();
    in.liquidAreas = liquid.areas.data();
    in.liquidTriCount = liquid.Count();
    in.liquidSource = liquid.source.data();
    in.models = &models;
    return in;
}

// 2. a model turned and scaled, a WMO and an M2
void TestModels()
{
    std::vector<MeshFaces::Model> models(3);
    models[0].name = "World/wmo/test/unused.wmo";
    models[1].name = "World/wmo/test/house.wmo";
    models[1].id = 7001;
    models[1].place[3] = 3.0f;   // rot x
    models[1].place[4] = 137.0f; // rot y: the heading
    models[1].place[5] = 2.0f;   // rot z
    models[1].place[6] = 1.7f;
    models[1].groupWmo = { 100, 200 };
    models[1].groupMogp = { 0x8, 0x2008 };
    models[2].name = "World/generic/test/crate.m2";
    models[2].id = 7002;
    models[2].m2 = true;
    models[2].place[4] = -63.0f;
    models[2].place[6] = 0.6f;
    models[2].groupWmo = { 0 };
    models[2].groupMogp = { 0 };
    // inside tile (48, 30): world x in [-17, -16) tiles, y in [1, 2)
    double const spawn[3] = { 32 * GRID + 8800.0, 32 * GRID - 800.0, 40.0 };

    Scene solid;
    struct Face
    {
        int model;
        std::uint32_t group;
        World a, b, c; // model space, the order stored in the model file
    };
    // WMO: counter-clockwise from above looks up in model space; M2: stored the other way, which the loader reverses
    std::vector<Face> faces = {
        { 1, 0, { 0, 0, 0 }, { 6, 0, 0 }, { 0, 6, 0 } },                       // a floor
        { 1, 1, { 0, 0, 0 }, { 4 * std::cos(0.96), 0, 4 * std::sin(0.96) }, { 0, 4, 0 } }, // a 55 degree ramp
        { 1, 1, { 0, 0, 3 }, { 0, 6, 3 }, { 6, 0, 3 } },                       // a ceiling
        { 1, 0, { 0, 0, 0 }, { 0, 0, 3 }, { 0, 6, 0 } },                       // a wall
        { 2, 0, { 0, 0, 1 }, { 0, 2, 1 }, { 2, 0, 1 } },                       // the crate's top, stored clockwise
        { 2, 0, { 0, 0, 0 }, { 2, 0, 0 }, { 0, 2, 0 } },                       // its bottom
    };
    std::vector<std::uint32_t> indexInGroup = { 0, 0, 1, 1, 0, 1 };
    for (std::size_t k = 0; k < faces.size(); ++k)
    {
        Face const& f = faces[k];
        MeshFaces::Model const& m = models[std::size_t(f.model)];
        World const a = Place(f.a, m, spawn);
        World const b = Place(f.b, m, spawn);
        World const c = Place(f.c, m, spawn);
        Source s;
        s.origin = m.m2 ? MeshFaces::ORIGIN_M2 : MeshFaces::ORIGIN_WMO;
        s.owner = std::uint32_t(f.model);
        s.group = f.group;
        s.index = indexInGroup[k];
        // copyIndices: an M2's corners reversed
        if (m.m2)
            solid.Tri(c, b, a, s);
        else
            solid.Tri(a, b, c, s);
    }
    Scene liquid;
    MeshFaces::FaceFile out;
    MeshFaces::TileStats stats;
    MeshFaces::buildTile(InputOf(solid, liquid, models, 48, 30), out, stats);
    check(out.Faces() == faces.size(), "models: every face in the tile's file");
    check(out.models.size() == 2 && out.models[0].name == models[1].name && out.models[1].name == models[2].name,
          "models: the file's table holds the two models its faces use, in the order of first use");
    std::uint8_t const expect[] = { MeshFaces::CLASS_FLOOR, MeshFaces::CLASS_STEEP, MeshFaces::CLASS_NONE,
                                    MeshFaces::CLASS_NONE,  MeshFaces::CLASS_FLOOR, MeshFaces::CLASS_NONE };
    for (std::size_t k = 0; k < out.Faces() && k < faces.size(); ++k)
    {
        std::string const what = "models: face " + std::to_string(k);
        check(ClassBySlope(SlopeOf(solid, int(k))) == expect[k], what + " worked out in double from its world normal");
        check(out.cls[k] == expect[k], what + " has class " + std::to_string(out.cls[k]));
        MeshFaces::Model const& m = out.models[out.owner[k]];
        check(m.name == models[std::size_t(faces[k].model)].name && m.id == models[std::size_t(faces[k].model)].id &&
                  out.group[k] == faces[k].group && out.index[k] == indexInGroup[k],
              what + " keeps its identity (model, placement, group, index)");
        check(out.origin[k] == (m.m2 ? MeshFaces::ORIGIN_M2 : MeshFaces::ORIGIN_WMO), what + " names its origin");
        if (expect[k] == MeshFaces::CLASS_FLOOR || expect[k] == MeshFaces::CLASS_STEEP)
            check(AreaFromAbove(out, k) > 0.0, what + " looks up: counter-clockwise seen from above");
        if (k == 2)
            check(AreaFromAbove(out, k) < 0.0, what + " (the ceiling) is clockwise seen from above");
    }
    check(out.models.size() == 2 && out.models[0].groupWmo == models[1].groupWmo &&
              out.models[0].groupMogp == models[1].groupMogp && out.models[0].place[6] == 1.7f,
          "models: the table keeps the placement and the groups");
    check(stats.differences == 0, "models: classes are today's");
}

// 3. marked areas and liquids
void TestMarked()
{
    MeshRules::MarkedBox walkable;
    walkable.kind = MeshRules::MarkedKind::Walkable;
    walkable.minX = -10;
    walkable.maxX = 10;
    walkable.minY = -10;
    walkable.maxY = 10;
    walkable.minZ = -100;
    walkable.maxZ = 100;
    MeshRules::MarkedBox plain = walkable;
    plain.kind = MeshRules::MarkedKind::Plain;
    plain.minX = 90;
    plain.maxX = 110;
    MeshRules::MarkedBox blocked = walkable;
    blocked.kind = MeshRules::MarkedKind::Blocked;
    blocked.minX = 190;
    blocked.maxX = 210;
    std::vector<MeshRules::MarkedBox const*> const marked = { &walkable, &plain, &blocked };

    Scene s;
    Ramp(s, { 0, 0, 0 }, 61.0, Terrain(0));   // walkable: floor
    Ramp(s, { 0, 0, 0 }, 55.0, Terrain(1));   // walkable: floor
    Ramp(s, { 100, 0, 0 }, 55.0, Terrain(2)); // plain: steep becomes floor
    Ramp(s, { 100, 0, 0 }, 61.0, Terrain(3)); // plain: none stays none
    Ramp(s, { 100, 0, 0 }, 10.0, Terrain(4)); // plain: floor by slope
    Ramp(s, { 200, 0, 0 }, 0.0, Terrain(5));  // blocked: none
    Ramp(s, { 300, 0, 0 }, 55.0, Terrain(6)); // outside: steep
    Classes const c = Classify(s, marked);
    struct Expect
    {
        std::uint8_t cls, rule;
        std::uint16_t mark;
    };
    Expect const e[] = { { MeshFaces::CLASS_FLOOR, MeshFaces::RULE_WALKABLE, 0 },
                         { MeshFaces::CLASS_FLOOR, MeshFaces::RULE_WALKABLE, 0 },
                         { MeshFaces::CLASS_FLOOR, MeshFaces::RULE_PLAIN, 1 },
                         { MeshFaces::CLASS_NONE, MeshFaces::RULE_SLOPE, MeshFaces::NO_MARK },
                         { MeshFaces::CLASS_FLOOR, MeshFaces::RULE_SLOPE, MeshFaces::NO_MARK },
                         { MeshFaces::CLASS_NONE, MeshFaces::RULE_BLOCKED, 2 },
                         { MeshFaces::CLASS_STEEP, MeshFaces::RULE_SLOPE, MeshFaces::NO_MARK } };
    for (int t = 0; t < s.Count(); ++t)
        check(c.cls[std::size_t(t)] == e[t].cls && c.rule[std::size_t(t)] == e[t].rule &&
                  c.mark[std::size_t(t)] == e[t].mark,
              "marked: face " + std::to_string(t) + " has class " + std::to_string(c.cls[std::size_t(t)]) + " rule " +
                  std::to_string(c.rule[std::size_t(t)]) + " mark " + std::to_string(c.mark[std::size_t(t)]));
    check(MeshFaces::differences(TodaysCalls(s, marked), c.cls.data(), c.rule.data(), s.Count()) == 0,
          "marked: no differences from today's calls");

    Scene liquid;
    Ramp(liquid, { 50, 0, 0 }, 0.0, Terrain(0), false);
    Ramp(liquid, { 200, 0, 0 }, 0.0, Terrain(1), false);
    std::vector<std::uint8_t> cls(2), rule(2);
    std::vector<std::uint16_t> mark(2);
    MeshFaces::classifyLiquid(liquid.verts.data(), liquid.tris.data(), 2, marked, cls.data(), rule.data(), mark.data());
    check(cls[0] == MeshFaces::CLASS_LIQUID && rule[0] == MeshFaces::RULE_LIQUID && mark[0] == MeshFaces::NO_MARK,
          "marked: a liquid face is liquid");
    check(cls[1] == MeshFaces::CLASS_NONE && rule[1] == MeshFaces::RULE_BLOCKED && mark[1] == 2,
          "marked: a liquid face in a blocked area is none");
}

// 4. random faces against today's calls
void TestRandom(std::uint64_t seed)
{
    Rng rng(seed);
    std::vector<MeshRules::MarkedBox> boxes(6);
    std::vector<MeshRules::MarkedBox const*> marked;
    for (std::size_t k = 0; k < boxes.size(); ++k)
    {
        MeshRules::MarkedBox& b = boxes[k];
        b.kind = MeshRules::MarkedKind(k % 3);
        b.minX = float(rng.Range(-60, 40));
        b.maxX = b.minX + float(rng.Range(5, 30));
        b.minY = float(rng.Range(-60, 40));
        b.maxY = b.minY + float(rng.Range(5, 30));
        b.minZ = -50;
        b.maxZ = 50;
        if (k == 4)
            b.outline = { { b.minX, b.minY }, { b.maxX, b.minY }, { b.minX, b.maxY } };
        marked.push_back(&b);
    }
    Scene s;
    for (int t = 0; t < 20000; ++t)
    {
        World const a { rng.Range(-50, 50), rng.Range(-50, 50), rng.Range(-5, 5) };
        auto jitter = [&](World const& p)
        {
            return World { p.x + rng.Range(-3, 3), p.y + rng.Range(-3, 3), p.z + rng.Range(-6, 6) };
        };
        s.Tri(a, jitter(a), jitter(a), Terrain(std::uint32_t(t % 65536)));
    }
    Classes const c = Classify(s, marked);
    std::vector<unsigned char> const today = TodaysCalls(s, marked);
    std::uint64_t const diff = MeshFaces::differences(today, c.cls.data(), c.rule.data(), s.Count());
    check(diff == 0, "random: " + std::to_string(diff) + " faces differ from today's calls");
    // the same, worked out face by face: rules slope and walkable keep today's class
    int byHand = 0;
    int bySlope = 0;
    int judged = 0;
    for (int t = 0; t < s.Count(); ++t)
    {
        std::uint8_t const r = c.rule[std::size_t(t)];
        if ((r == MeshFaces::RULE_SLOPE || r == MeshFaces::RULE_WALKABLE) &&
            c.cls[std::size_t(t)] != ClassOfArea(today[std::size_t(t)]))
            ++byHand;
        double const slope = SlopeOf(s, t);
        if (r == MeshFaces::RULE_SLOPE && std::fabs(slope - 50.0) > 0.01 && std::fabs(slope - 60.0) > 0.01)
        {
            ++judged;
            if (c.cls[std::size_t(t)] != ClassBySlope(slope))
                ++bySlope;
        }
    }
    check(byHand == 0, "random: " + std::to_string(byHand) + " faces differ from today's calls, face by face");
    check(bySlope == 0, "random: " + std::to_string(bySlope) + " of " + std::to_string(judged) +
                            " faces differ from the slope worked out in double");
    std::set<int> kinds;
    for (int t = 0; t < s.Count(); ++t)
        kinds.insert(c.cls[std::size_t(t)] * 8 + c.rule[std::size_t(t)]);
    check(kinds.size() >= 6, "random: the faces reach every class and rule (" + std::to_string(kinds.size()) + ")");
}

// 5. two tiles from one window; neighbours
FaceFile TestTiles(std::uint64_t seed)
{
    // the edge between XX 47 and 48 lies at world x = -16 tiles; YY 30 spans y in [1, 2) tiles
    double const edge = -16 * GRID;
    double const y0 = 1.5 * GRID;
    Scene solid;
    Rng rng(seed + 1);
    // a strip of squares across the edge, two faces a square, one corner table shared (welded by position)
    int const n = 8;
    std::vector<std::vector<World>> grid(std::size_t(n + 1), std::vector<World>(3));
    for (int i = 0; i <= n; ++i)
        for (int j = 0; j < 3; ++j)
            grid[std::size_t(i)][std::size_t(j)] = { edge + (i - n / 2) * 2.0 + 0.3, y0 + j * 2.0,
                                                     rng.Range(0.0, 0.5) };
    std::uint32_t square = 0;
    for (int i = 0; i < n; ++i)
        for (int j = 0; j < 2; ++j, ++square)
        {
            World const& a = grid[std::size_t(i)][std::size_t(j)];
            World const& b = grid[std::size_t(i + 1)][std::size_t(j)];
            World const& c = grid[std::size_t(i + 1)][std::size_t(j + 1)];
            World const& d = grid[std::size_t(i)][std::size_t(j + 1)];
            solid.Tri(a, b, c, Terrain(square * 4));
            solid.Tri(a, c, d, Terrain(square * 4 + 3));
        }
    int const strip = solid.Count();
    // a fin on one inner edge of the strip: three faces share it
    World const& fa = grid[1][1];
    World const& fb = grid[2][2];
    solid.Tri(fa, fb, { fa.x, fa.y, fa.z + 3.0 }, Terrain(60000));
    Scene liquid;
    Ramp(liquid, { edge - 30.0, y0, -1.0 }, 0.0, Terrain(8), false);
    liquid.areas.back() = MeshRules::AREA_WATER;
    liquid.source.back().surface = MeshRules::AREA_WATER;
    liquid.source.back().index = 9;
    std::vector<MeshFaces::Model> models;

    FaceFile a, b;
    MeshFaces::TileStats sa, sb;
    MeshFaces::buildTile(InputOf(solid, liquid, models, 48, 30), a, sa);
    MeshFaces::buildTile(InputOf(solid, liquid, models, 47, 30), b, sb);
    check(a.Faces() + b.Faces() == std::size_t(solid.Count() + liquid.Count()),
          "tiles: every face in exactly one of the two files (" + std::to_string(a.Faces()) + " + " +
              std::to_string(b.Faces()) + ")");
    std::set<std::tuple<int, int, int, int>> ids;
    for (FaceFile const* f : { &a, &b })
        for (std::size_t k = 0; k < f->Faces(); ++k)
            ids.insert({ f->surface[k], int(f->owner[k]), int(f->group[k]), int(f->index[k]) });
    check(ids.size() == std::size_t(solid.Count() + liquid.Count()), "tiles: the identities are those of the input");
    for (std::size_t k = 0; k < a.Faces(); ++k)
    {
        float const* p[3] = { &a.points[a.tris[k * 3] * 3], &a.points[a.tris[k * 3 + 1] * 3],
                              &a.points[a.tris[k * 3 + 2] * 3] };
        double const cx = (double(p[0][0]) + p[1][0] + p[2][0]) / 3.0;
        check(cx < edge, "tiles: a face of XX 48 has its centroid there");
    }
    check(sa.hidden == 0 && sb.hidden == 0, "tiles: no hidden faces given, none written");
    check(a.cls.size() == a.Faces() && b.surface.size() == b.Faces(), "tiles: every table has a row per face");

    // neighbours: the strip's inner edges join, the fin's edge is shared, the edge across the tiles' edge names
    // the other tile, the strip's rim is open
    int inFile = 0, otherTile = 0, shared = 0, open = 0;
    for (FaceFile const* f : { &a, &b })
        for (std::size_t k = 0; k < f->Faces(); ++k)
            for (int e = 0; e < 3; ++e)
            {
                std::uint32_t const to = f->neighbour[k * 3 + std::size_t(e)];
                if (to == MeshFaces::EDGE_OPEN)
                    ++open;
                else if (to == MeshFaces::EDGE_OTHER_TILE)
                    ++otherTile;
                else if (to == MeshFaces::EDGE_SHARED)
                    ++shared;
                else
                {
                    ++inFile;
                    // the face across names this one back on the same edge, its corners the other way round
                    bool back = false;
                    for (int g = 0; g < 3; ++g)
                        back = back || (f->neighbour[std::size_t(to) * 3 + std::size_t(g)] == k &&
                                        f->tris[std::size_t(to) * 3 + std::size_t(g)] ==
                                            f->tris[k * 3 + std::size_t((e + 1) % 3)] &&
                                        f->tris[std::size_t(to) * 3 + std::size_t((g + 1) % 3)] ==
                                            f->tris[k * 3 + std::size_t(e)]);
                    check(back, "tiles: a neighbour names the face back across the same edge");
                }
            }
    // the strip: 8 x 2 squares, 32 faces; inner edges: diagonals 16, along x 8, across x 7 * 2 = 14 => 38 joined
    // pairs, one of which (the fin's edge) is shared by three: 37 pairs, one of them across the tiles' edge (2 edges
    // of the column at the tile edge: 2 pairs); rim: 2 * 8 + 2 * 2 = 20 open; the fin's other two edges open
    check(shared == 3, "tiles: three faces share the fin's edge (" + std::to_string(shared) + ")");
    check(otherTile == 4, "tiles: the two edges across the tiles' edge name the other tile from both sides (" +
                              std::to_string(otherTile) + ")");
    check(inFile == 2 * (38 - 1 - 2), "tiles: the strip's inner edges join (" + std::to_string(inFile) + ")");
    check(open == 20 + 2 + 3, "tiles: the rim, the fin's two edges and the liquid face are open (" +
                                  std::to_string(open) + ")");
    check(sa.sharedEdges + sb.sharedEdges == 1, "tiles: one shared edge counted");
    check(strip == 32, "tiles: the strip has 32 faces");
    return a;
}

// 5b. the edge weld: faces join across an edge whose ends lie a float step apart, not 0.02 yd apart
void TestWeld()
{
    double const x = -16.5 * GRID;
    double const y = 1.5 * GRID;
    for (double gap : { 0.0, 1.0, 0.02 })
    {
        Scene solid;
        World const a { x, y, 5.0 }, b { x + 2.0, y, 5.0 }, c { x + 2.0, y + 2.0, 5.0 };
        // the second face's copy of the shared corners: the next float, or 0.02 yd off
        auto moved = [&](World const& p)
        {
            float const fx = float(p.x);
            return World { gap == 1.0 ? double(std::nextafter(fx, 0.0f)) : double(fx) + gap, p.y, p.z };
        };
        solid.Tri(a, b, c, Terrain(0));
        solid.Tri(moved(a), moved(c), { x, y + 2.0, 5.0 }, Terrain(3));
        Scene liquid;
        std::vector<MeshFaces::Model> models;
        FaceFile f;
        MeshFaces::TileStats st;
        MeshFaces::buildTile(InputOf(solid, liquid, models, 48, 30), f, st);
        bool const joined = f.Faces() == 2 && f.neighbour[2] == 1 && f.neighbour[3] == 0;
        bool const exact = f.Faces() == 2 && f.points.size() == (gap == 0.0 ? 12u : 18u);
        check(joined == (gap != 0.02), "weld: a seam " + std::to_string(gap) + (gap != 0.02 ? " joins" : " stays open"));
        check(exact, "weld: the points stay exact (" + std::to_string(f.points.size() / 3) + ")");
    }
}

// 6. writer and reader
void TestFile(FaceFile const& tile, std::string const& writePath)
{
    std::vector<std::uint8_t> bytes, again;
    std::string error;
    check(MeshFaces::serialize(tile, bytes, error), "file: the tile is written (" + error + ")");
    FaceFile back;
    check(MeshFaces::parse(bytes.data(), bytes.size(), back, error), "file: it is read back (" + error + ")");
    check(MeshFaces::serialize(back, again, error) && again == bytes, "file: read and written again, the same bytes");
    check(back.Faces() == tile.Faces() && back.points == tile.points && back.neighbour == tile.neighbour &&
              back.fields == tile.fields,
          "file: the tables come back");
    if (!writePath.empty())
        check(MeshFaces::writeFile(writePath, tile, error), "file: written to " + writePath + " (" + error + ")");

    std::uint32_t const H = std::uint32_t(bytes[8]) | std::uint32_t(bytes[9]) << 8 | std::uint32_t(bytes[10]) << 16 |
                            std::uint32_t(bytes[11]) << 24;
    std::size_t const hEnd = (12 + std::size_t(H) + 3) & ~std::size_t(3);
    std::size_t const n = back.points.size() / 3;
    std::size_t const f = back.Faces();
    std::size_t const trisAt = hEnd + 20 + 12 * n;
    std::size_t const classAt = trisAt + 12 * f + 2 * ((f + 3) & ~std::size_t(3));
    auto refused = [&](std::vector<std::uint8_t> const& b, std::string const& code)
    {
        FaceFile x;
        std::string e;
        bool const ok = MeshFaces::parse(b.data(), b.size(), x, e);
        check(!ok && e.compare(0, code.size(), code) == 0, "file: refused as " + code + " (" + e + ")");
    };
    std::vector<std::uint8_t> b = bytes;
    b.resize(b.size() - 4);
    refused(b, "truncated");
    b = bytes;
    b.insert(b.end(), { 0, 0, 0, 0 });
    refused(b, "trailing");
    b = bytes;
    b[0] = 'X';
    refused(b, "bad-magic");
    b = bytes;
    b[4] = 9;
    refused(b, "bad-version");
    b = bytes;
    b[b.size() - 1] = 0;
    refused(b, "bad-end");
    b = bytes;
    b[12] = '[';
    refused(b, "header");
    b = bytes;
    b[std::size_t(12 + H - 1)] = ' ';
    refused(b, "header");
    b = bytes;
    std::memset(&b[trisAt], 0xee, 4);
    refused(b, "bad-index");
    b = bytes;
    b[classAt] = 7;
    refused(b, "bad-class");
    FaceFile wrong = tile;
    wrong.cls[0] = 9;
    check(!MeshFaces::serialize(wrong, again, error) && error.compare(0, 9, "bad-class") == 0,
          "file: the writer refuses what the reader refuses (" + error + ")");
}
}

int main(int argc, char** argv)
{
    std::uint64_t seed = 20261201;
    std::string writePath;
    for (int i = 1; i < argc; ++i)
    {
        if (std::strcmp(argv[i], "--seed") == 0 && i + 1 < argc)
            seed = std::strtoull(argv[++i], nullptr, 10);
        else if (std::strcmp(argv[i], "--write") == 0 && i + 1 < argc)
            writePath = argv[++i];
    }
    std::cout << "seed " << seed << "\n";
    TestSlopes();
    TestModels();
    TestMarked();
    TestRandom(seed);
    FaceFile const tile = TestTiles(seed);
    TestWeld();
    TestFile(tile, writePath);
    std::cout << "mesh-faces: " << passed << " passed, " << failed << " failed\n";
    return failed ? 1 : 0;
}
