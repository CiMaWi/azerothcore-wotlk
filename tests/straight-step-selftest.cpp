/*
 * Copyright (C) 2016+     AzerothCore <www.azerothcore.org>, released under GNU GPL v2 license, you may redistribute it
 * and/or modify it under version 2 of the License, or (at your option), any later version.
 */

// Offline selftest of the straight line on the mesh (src/server/game/Movement/MovementGenerators/StraightStep.h;
// awareness-2 AS.18, AS5a), the ground test PathGenerator::StraightStep makes for a steered bot. Written before the
// call. It holds:
//   1. a builder of small Detour meshes from lists of polygons in whole yards (a trimmed copy of the corner path
//      test's MeshPlan, tests/corner-path-selftest.cpp);
//   2. the cases worked out by hand: open floor (the full length), a wall, a cliff edge from below and from above, the
//      polygons the bots' filter refuses (and the same with the wide filter), floor that rises across polygons (the
//      end's height is the mesh's), a start on no polygon (beside the mesh, over it, in a hole, on refused floor), a
//      length of zero, a line across tile borders (also with a tile a rounding step off its place, as about a quarter
//      of real border vertices are), and lines through a vertex that polygons share, along a shared edge and through
//      a vertex where two polygons touch only; a polygon with two edges in one line (or bent by 1.6 cm) and an opening
//      behind either, and an opening 3 cm beside a wall's corner (pathing-3 PD6a);
//   3. random grid meshes from a logged seed (walls, cliffs, holes, refused and water cells, four tiles, each built a
//      second time with a tile a rounding step off its place) and the invariant on every line: an answered end lies
//      on a polygon the filter passes, the stretch from the start to it crosses no edge the filter or the mesh
//      forbids, and it stops no earlier than the walk back from the first such edge (or runs the whole length). The
//      judge walks the plan's grid, not Detour. The second batch joins cells to polygons of two, whose long sides are
//      two edges in one line; there a line that meets a wall within 5 cm of its corner may pass (PD.9);
//   4. the cost per call (placement and line) for lines of 4 and 20 yd on a field of 2 yd polygons.
// Run by the hub's tools/selftests.js (tests/selftests.json).
//
// Arguments: --seed N (the random meshes' seed; it is printed), --meshes N (how many), --calls N (calls per timed
// length).
//
// Plans are drawn with x to the right and z up, in yards from the plan's origin; h is the height. Detour's x and z are
// the plan's x and z plus the origin.

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <map>
#include <memory>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "CornerPath.h"
#include "DetourAlloc.h"
#include "DetourNavMesh.h"
#include "DetourNavMeshBuilder.h"
#include "DetourNavMeshQuery.h"
#include "StraightStep.h"

namespace
{
using Acore::Straight::Ground;
using Acore::Straight::Step;

int passed = 0;
int failed = 0;

void Check(bool ok, std::string const& what)
{
    if (ok)
        ++passed;
    else
    {
        ++failed;
        std::cout << "FAIL: " << what << "\n";
    }
}

std::string Num(double value)
{
    char text[32];
    std::snprintf(text, sizeof(text), "%.4f", value);
    return text;
}

char const* NameOf(Ground ground)
{
    switch (ground)
    {
        case Ground::FLOOR:
            return "floor";
        case Ground::NO_FLOOR:
            return "no floor";
        default:
            return "unknown";
    }
}

// ---------------------------------------------------------------------------------------------------------------
// The mesh builder (corner-path-selftest.cpp's MeshPlan without off-mesh connections)
// ---------------------------------------------------------------------------------------------------------------

constexpr int CELLS = 4;  // cells per yard: a cell of 0.25 yd and whole origins keep every vertex an exact float
constexpr float CELL = 0.25f;
constexpr int FINE = 64;  // points and cells per yard of a fine plan, exact floats too
constexpr float CLIMB = 1.0f;

// The areas of MapDefines.h; flags == area, as on generated tiles.
constexpr unsigned char GROUND = 0x01;
constexpr unsigned char MAGMA = 0x02;
constexpr unsigned char SLIME = 0x04;
constexpr unsigned char WATER = 0x08;
constexpr unsigned char STEEP = 0x10;

struct P3
{
    int x;
    int z;
    int h;
};

struct BuiltMesh
{
    BuiltMesh() = default;
    BuiltMesh(BuiltMesh const&) = delete;
    BuiltMesh& operator=(BuiltMesh const&) = delete;
    ~BuiltMesh()
    {
        dtFreeNavMeshQuery(query);
        dtFreeNavMesh(nav);
    }

    // A point of the plan in Detour's axes
    void At(double x, double z, double h, float* pos) const
    {
        pos[0] = static_cast<float>(origin[0] + x);
        pos[1] = static_cast<float>(origin[1] + h);
        pos[2] = static_cast<float>(origin[2] + z);
    }

    std::string name;
    dtNavMesh* nav = nullptr;
    dtNavMeshQuery* query = nullptr;
    float origin[3] = {0.0f, 0.0f, 0.0f};
    std::vector<dtPolyRef> polys;  // by the plan's polygon number
};

// A mesh as lists of polygons. Polygons that name the same point (x, z, h, weld) share that vertex; two polygons are
// linked inside a tile when they share both vertices of an edge, as in a tile Recast built. So a wall between two
// polygons that lie side by side is made by another height or another weld number, and two polygons that share one
// vertex only are not linked. An edge on the tile's border becomes a portal, and Detour links it to what it finds in
// the neighbour tile (within the climb, whatever the weld). A polygon goes to the tile its middle lies in.
// Fine() draws in 64ths of a yard (1.6 cm) instead: x and z of the points, not h.
class MeshPlan
{
public:
    MeshPlan(std::string name, int tileYards, float originX, float originY, float originZ)
        : _name(std::move(name)), _tileYards(tileYards), _origin{originX, originY, originZ}
    {
    }

    int Poly(std::vector<P3> points, unsigned char area = GROUND, int weld = 0)
    {
        _polys.push_back({std::move(points), area, weld});
        return static_cast<int>(_polys.size()) - 1;
    }

    int Rect(int x0, int z0, int x1, int z1, int h = 0, unsigned char area = GROUND, int weld = 0)
    {
        return Poly({{x0, z0, h}, {x0, z1, h}, {x1, z1, h}, {x1, z0, h}}, area, weld);
    }

    // Builds one tile so many yards off its place on the map: its vertices no longer meet the next tile's exactly.
    void Nudge(int tileX, int tileZ, float dx, float dz) { _nudges[{tileX, tileZ}] = {dx, dz}; }

    void Fine()
    {
        _pointsPerYard = FINE;
        _cellsPerPoint = 1;
    }

    std::string const& Describe() const { return _name; }

    std::unique_ptr<BuiltMesh> Build() const
    {
        std::map<std::array<int, 2>, std::vector<int>> tiles;
        for (std::size_t i = 0; i < _polys.size(); ++i)
        {
            double x = 0.0;
            double z = 0.0;
            for (P3 const& p : _polys[i].pts)
            {
                x += p.x;
                z += p.z;
            }
            double const count = static_cast<double>(_polys[i].pts.size()) * _pointsPerYard;
            tiles[{TileOf(x / count), TileOf(z / count)}].push_back(static_cast<int>(i));
        }

        auto built = std::make_unique<BuiltMesh>();
        built->name = _name;
        std::copy(_origin.begin(), _origin.end(), built->origin);
        built->polys.assign(_polys.size(), 0);

        dtNavMeshParams params;
        std::memset(&params, 0, sizeof(params));
        std::copy(_origin.begin(), _origin.end(), params.orig);
        params.tileWidth = static_cast<float>(_tileYards);
        params.tileHeight = static_cast<float>(_tileYards);
        params.maxTiles = static_cast<int>(tiles.size());
        params.maxPolys = 1024;
        built->nav = dtAllocNavMesh();
        if (!built->nav || dtStatusFailed(built->nav->init(&params)))
            return nullptr;
        for (auto const& tile : tiles)
            if (!BuildTile(*built, tile.first[0], tile.first[1], tile.second))
                return nullptr;
        built->query = dtAllocNavMeshQuery();
        if (!built->query || dtStatusFailed(built->query->init(built->nav, 2048)))
            return nullptr;
        return built;
    }

private:
    struct PlanPoly
    {
        std::vector<P3> pts;
        unsigned char area;
        int weld;
    };

    int TileOf(double yards) const { return static_cast<int>(std::floor(yards / _tileYards)); }

    // What Detour's builder wants for an edge without a neighbour in its tile: a portal on the border it lies on, or
    // a wall.
    static unsigned int BorderCode(unsigned short const* a, unsigned short const* b, int tileCells)
    {
        if (a[0] == 0 && b[0] == 0)
            return 0x80000000u | 0;  // x-
        if (a[2] == tileCells && b[2] == tileCells)
            return 0x80000000u | 1;  // z+
        if (a[0] == tileCells && b[0] == tileCells)
            return 0x80000000u | 2;  // x+
        if (a[2] == 0 && b[2] == 0)
            return 0x80000000u | 3;  // z-
        return 0xffffffffu;
    }

    bool BuildTile(BuiltMesh& built, int tileX, int tileZ, std::vector<int> const& polys) const
    {
        int const nvp = DT_VERTS_PER_POLYGON;
        int const cellsPerYard = _pointsPerYard * _cellsPerPoint;
        int const tileCells = _tileYards * cellsPerYard;
        std::map<std::array<int, 4>, unsigned int> vertexOf;
        std::vector<unsigned short> verts;
        std::vector<std::vector<unsigned int>> rings;
        std::vector<unsigned short> flags;
        std::vector<unsigned char> areas;
        for (int number : polys)
        {
            PlanPoly const& plan = _polys[static_cast<std::size_t>(number)];
            std::vector<P3> pts = plan.pts;
            if (pts.size() < 3 || pts.size() > static_cast<std::size_t>(nvp))
                return false;
            long long twice = 0;
            for (std::size_t k = 0; k < pts.size(); ++k)
            {
                P3 const& p = pts[k];
                P3 const& q = pts[(k + 1) % pts.size()];
                twice += static_cast<long long>(p.x) * q.z - static_cast<long long>(q.x) * p.z;
            }
            if (twice > 0)  // counter-clockwise with x to the right and z up
                std::reverse(pts.begin(), pts.end());
            std::vector<unsigned int> ring;
            for (P3 const& p : pts)
            {
                std::array<int, 4> const key = {p.x * _cellsPerPoint - tileX * tileCells, p.h * CELLS,
                                                p.z * _cellsPerPoint - tileZ * tileCells, plan.weld};
                if (key[0] < 0 || key[0] > tileCells || key[2] < 0 || key[2] > tileCells || key[1] < 0)
                    return false;
                auto found = vertexOf.find(key);
                if (found == vertexOf.end())
                {
                    found = vertexOf.emplace(key, static_cast<unsigned int>(verts.size() / 3)).first;
                    for (int axis = 0; axis < 3; ++axis)
                        verts.push_back(static_cast<unsigned short>(key[static_cast<std::size_t>(axis)]));
                }
                ring.push_back(found->second);
            }
            rings.push_back(ring);
            flags.push_back(plan.area);
            areas.push_back(plan.area);
        }

        std::map<std::pair<unsigned int, unsigned int>, unsigned int> edgeOwner;
        for (std::size_t r = 0; r < rings.size(); ++r)
            for (std::size_t k = 0; k < rings[r].size(); ++k)
                edgeOwner[{rings[r][k], rings[r][(k + 1) % rings[r].size()]}] = static_cast<unsigned int>(r);
        std::vector<unsigned int> polyData(rings.size() * 2 * static_cast<std::size_t>(nvp), 0xffffffffu);
        for (std::size_t r = 0; r < rings.size(); ++r)
            for (std::size_t k = 0; k < rings[r].size(); ++k)
            {
                unsigned int const a = rings[r][k];
                unsigned int const b = rings[r][(k + 1) % rings[r].size()];
                auto const other = edgeOwner.find({b, a});
                std::size_t const at = r * 2 * static_cast<std::size_t>(nvp) + k;
                polyData[at] = a;
                polyData[at + static_cast<std::size_t>(nvp)] =
                    other != edgeOwner.end() ? other->second : BorderCode(&verts[a * 3u], &verts[b * 3u], tileCells);
            }

        dtNavMeshCreateParams create;
        std::memset(&create, 0, sizeof(create));
        create.verts = verts.data();
        create.vertCount = static_cast<int>(verts.size() / 3);
        create.polys = polyData.data();
        create.polyFlags = flags.data();
        create.polyAreas = areas.data();
        create.polyCount = static_cast<int>(rings.size());
        create.nvp = nvp;
        create.tileX = tileX;
        create.tileY = tileZ;
        auto const nudge = _nudges.find({tileX, tileZ});
        create.bmin[0] = _origin[0] + static_cast<float>(tileX * _tileYards);
        create.bmin[1] = _origin[1];
        create.bmin[2] = _origin[2] + static_cast<float>(tileZ * _tileYards);
        if (nudge != _nudges.end())
        {
            create.bmin[0] += nudge->second[0];
            create.bmin[2] += nudge->second[1];
        }
        create.bmax[0] = create.bmin[0] + static_cast<float>(_tileYards);
        create.bmax[1] = _origin[1] + 64.0f;
        create.bmax[2] = create.bmin[2] + static_cast<float>(_tileYards);
        create.walkableHeight = 2.0f;
        create.walkableRadius = 0.5f;
        create.walkableClimb = CLIMB;
        create.cs = 1.0f / static_cast<float>(cellsPerYard);
        create.ch = CELL;
        create.buildBvTree = true;

        unsigned char* data = nullptr;
        int size = 0;
        if (!dtCreateNavMeshData(&create, &data, &size))
            return false;
        dtTileRef tileRef = 0;
        if (dtStatusFailed(built.nav->addTile(data, size, DT_TILE_FREE_DATA, 0, &tileRef)))
        {
            dtFree(data);
            return false;
        }
        dtMeshTile const* tile = built.nav->getTileByRef(tileRef);
        if (!tile)
            return false;
        dtPolyRef const base = built.nav->getPolyRefBase(tile);
        for (std::size_t k = 0; k < polys.size(); ++k)
            built.polys[static_cast<std::size_t>(polys[k])] = base | static_cast<dtPolyRef>(k);
        return true;
    }

    std::string _name;
    int _tileYards;
    int _pointsPerYard = 1;
    int _cellsPerPoint = CELLS;
    std::array<float, 3> _origin;
    std::vector<PlanPoly> _polys;
    std::map<std::array<int, 2>, std::array<float, 2>> _nudges;
};

dtQueryFilter MakeFilter(unsigned short include, unsigned short exclude)
{
    dtQueryFilter filter;
    filter.setIncludeFlags(include);
    filter.setExcludeFlags(exclude);
    return filter;
}

// The bots' filter (PathGenerator::CreateFilter for a headless player, without the moving floors) and the wide one
dtQueryFilter const BOTS = MakeFilter(GROUND | WATER, MAGMA | SLIME | STEEP);
dtQueryFilter const ALL = MakeFilter(0xffff, 0);

// Real world coordinates reach thousands of yards; the origin keeps the meshes there
constexpr float ORIGIN_X = 1500.0f;
constexpr float ORIGIN_Y = 40.0f;
constexpr float ORIGIN_Z = -3000.0f;

// ---------------------------------------------------------------------------------------------------------------
// The hand cases
// ---------------------------------------------------------------------------------------------------------------

constexpr double PI = 3.14159265358979323846;
// Yards a hand case's answer may lie off the hand-worked one (floats at the origin's size)
constexpr double SLACK = 0.002;

// One line from a plan point (x, z, h) at the plan angle (radians, x axis 0, z axis pi/2)
Step Line(BuiltMesh const& mesh, dtQueryFilter const& filter, double x, double z, double h, double angle,
          double yards)
{
    float point[3];
    mesh.At(x, z, h, point);
    return Acore::Straight::From(*mesh.query, filter, point, static_cast<float>(std::cos(angle)),
                                 static_cast<float>(std::sin(angle)), static_cast<float>(yards));
}

// The answer against the hand-worked one: floor, the yards, the end (x, z, h of the plan), the end's polygon
void Expect(BuiltMesh const& mesh, std::string const& what, Step const& step, double yards, double x, double z,
            double h, int poly)
{
    std::string const told = mesh.name + ", " + what + ": " + NameOf(step.ground) + " " + Num(step.yards) +
                             " yd to (" + Num(step.end[0] - mesh.origin[0]) + ", " +
                             Num(step.end[2] - mesh.origin[2]) + ", h " + Num(step.end[1] - mesh.origin[1]) +
                             "), wanted " + Num(yards) + " yd to (" + Num(x) + ", " + Num(z) + ", h " + Num(h) + ")";
    bool const ok = step.ground == Ground::FLOOR && std::fabs(step.yards - yards) <= SLACK &&
                    std::fabs(step.end[0] - mesh.origin[0] - x) <= SLACK &&
                    std::fabs(step.end[2] - mesh.origin[2] - z) <= SLACK &&
                    std::fabs(step.end[1] - mesh.origin[1] - h) <= SLACK &&
                    (poly < 0 || step.endRef == mesh.polys[static_cast<std::size_t>(poly)]);
    Check(ok, told);
}

void ExpectGround(BuiltMesh const& mesh, std::string const& what, Step const& step, Ground ground)
{
    Check(step.ground == ground, mesh.name + ", " + what + ": " + NameOf(step.ground) + ", wanted " + NameOf(ground));
}

// What a line that meets an edge s yards out answers: the walk back
double Back(double s) { return s * Acore::Straight::WALK_BACK; }

std::unique_ptr<BuiltMesh> MustBuild(MeshPlan const& plan, std::string const& name)
{
    std::unique_ptr<BuiltMesh> mesh = plan.Build();
    Check(mesh != nullptr, name + ": the mesh builds");
    return mesh;
}

void OpenFloor()
{
    MeshPlan plan("open floor", 64, ORIGIN_X, ORIGIN_Y, ORIGIN_Z);
    int const floor = plan.Rect(0, 0, 40, 40);
    auto const mesh = MustBuild(plan, "open floor");
    if (!mesh)
        return;
    Expect(*mesh, "4 yd east", Line(*mesh, BOTS, 10, 20, 0, 0.0, 4.0), 4.0, 14, 20, 0, floor);
    Expect(*mesh, "20 yd east", Line(*mesh, BOTS, 10, 20, 0, 0.0, 20.0), 20.0, 30, 20, 0, floor);
    Expect(*mesh, "20 yd west", Line(*mesh, BOTS, 25, 20, 0, PI, 20.0), 20.0, 5, 20, 0, floor);
    double const d = 20.0 / std::sqrt(2.0);
    Expect(*mesh, "20 yd at 45 degrees", Line(*mesh, BOTS, 10, 10, 0, PI / 4, 20.0), 20.0, 10 + d, 10 + d, 0, floor);
    Expect(*mesh, "20 yd at 250 degrees", Line(*mesh, BOTS, 30, 30, 0, 250.0 * PI / 180.0, 20.0), 20.0,
           30 + 20.0 * std::cos(250.0 * PI / 180.0), 30 + 20.0 * std::sin(250.0 * PI / 180.0), 0, floor);
    // the start stands half a yard over the floor: it is placed on the floor, and the end is at the floor's height
    Expect(*mesh, "start 0.5 yd high", Line(*mesh, BOTS, 10, 20, 0.5, 0.0, 4.0), 4.0, 14, 20, 0, floor);
    // the mesh's own border is an edge like a wall
    Expect(*mesh, "to the mesh's border", Line(*mesh, BOTS, 35, 20, 0, 0.0, 20.0), Back(5.0), 35 + Back(5.0), 20, 0,
           floor);
}

void Wall()
{
    MeshPlan plan("wall", 64, ORIGIN_X, ORIGIN_Y, ORIGIN_Z);
    int const west = plan.Rect(0, 0, 10, 20);
    int const east = plan.Rect(10, 0, 20, 20, 0, GROUND, 1);  // side by side, not linked
    auto const mesh = MustBuild(plan, "wall");
    if (!mesh)
        return;
    Expect(*mesh, "east into the wall", Line(*mesh, BOTS, 5, 10, 0, 0.0, 20.0), Back(5.0), 5 + Back(5.0), 10, 0, west);
    Expect(*mesh, "west into the wall", Line(*mesh, BOTS, 16, 10, 0, PI, 20.0), Back(6.0), 16 - Back(6.0), 10, 0, east);
    Expect(*mesh, "short of the wall", Line(*mesh, BOTS, 5, 10, 0, 0.0, 4.0), 4.0, 9, 10, 0, west);
    Expect(*mesh, "the wide filter stops too", Line(*mesh, ALL, 5, 10, 0, 0.0, 20.0), Back(5.0), 5 + Back(5.0), 10, 0,
           west);
    // slantwise: the wall at x 10 lies 5 / cos 30 yd out
    double const s = 5.0 / std::cos(PI / 6);
    Expect(*mesh, "slantwise into the wall", Line(*mesh, BOTS, 5, 5, 0, PI / 6, 20.0), Back(s),
           5 + Back(s) * std::cos(PI / 6), 5 + Back(s) * std::sin(PI / 6), 0, west);
}

void Cliff()
{
    MeshPlan plan("cliff", 64, ORIGIN_X, ORIGIN_Y, ORIGIN_Z);
    int const low = plan.Rect(0, 0, 10, 20, 0);
    int const high = plan.Rect(10, 0, 20, 20, 3);
    auto const mesh = MustBuild(plan, "cliff");
    if (!mesh)
        return;
    Expect(*mesh, "from below to the cliff's foot", Line(*mesh, BOTS, 5, 10, 0, 0.0, 20.0), Back(5.0), 5 + Back(5.0),
           10, 0, low);
    Expect(*mesh, "from above to the cliff's edge", Line(*mesh, BOTS, 15, 10, 3, PI, 20.0), Back(5.0), 15 - Back(5.0),
           10, 3, high);
    Expect(*mesh, "the wide filter stops at the edge", Line(*mesh, ALL, 15, 10, 3, PI, 20.0), Back(5.0),
           15 - Back(5.0), 10, 3, high);
}

void Refused()
{
    for (unsigned char const area : {STEEP, MAGMA, SLIME})
    {
        std::string const name = area == STEEP ? "steep" : area == MAGMA ? "magma" : "slime";
        MeshPlan plan(name + " beside ground", 64, ORIGIN_X, ORIGIN_Y, ORIGIN_Z);
        int const ground = plan.Rect(0, 0, 10, 20);
        int const refused = plan.Rect(10, 0, 20, 20, 0, area);  // linked: only the filter keeps the line off it
        auto const mesh = MustBuild(plan, name);
        if (!mesh)
            continue;
        Expect(*mesh, "bots stop at its edge", Line(*mesh, BOTS, 5, 10, 0, 0.0, 10.0), Back(5.0), 5 + Back(5.0), 10, 0,
               ground);
        Expect(*mesh, "the wide filter crosses", Line(*mesh, ALL, 5, 10, 0, 0.0, 10.0), 10.0, 15, 10, 0, refused);
        ExpectGround(*mesh, "a bot standing on it", Line(*mesh, BOTS, 16, 10, 0, PI, 4.0), Ground::NO_FLOOR);
    }

    MeshPlan plan("water beside ground", 64, ORIGIN_X, ORIGIN_Y, ORIGIN_Z);
    plan.Rect(0, 0, 10, 20);
    int const water = plan.Rect(10, 0, 20, 20, 0, WATER);
    auto const mesh = MustBuild(plan, "water");
    if (mesh)
        Expect(*mesh, "bots walk into the water", Line(*mesh, BOTS, 5, 10, 0, 0.0, 10.0), 10.0, 15, 10, 0, water);
}

void Rising()
{
    MeshPlan plan("rising floor", 64, ORIGIN_X, ORIGIN_Y, ORIGIN_Z);
    plan.Poly({{0, 0, 0}, {0, 20, 0}, {10, 20, 2}, {10, 0, 2}});
    int const upper = plan.Poly({{10, 0, 2}, {10, 20, 2}, {20, 20, 4}, {20, 0, 4}});
    int const top = plan.Rect(20, 0, 30, 20, 4);
    plan.Rect(30, 0, 40, 20, 6);  // a step up the line cannot take
    auto const mesh = MustBuild(plan, "rising floor");
    if (!mesh)
        return;
    // 15 yd from x 2 (h 0.4) ends at x 17 on the second polygon, h 2 + 0.7 * 2
    Expect(*mesh, "up across two polygons", Line(*mesh, BOTS, 2, 10, 0.4, 0.0, 15.0), 15.0, 17, 10, 3.4, upper);
    Expect(*mesh, "down across two polygons", Line(*mesh, BOTS, 17, 10, 3.4, PI, 12.0), 12.0, 5, 10, 1.0, -1);
    Expect(*mesh, "up onto the top and to its edge", Line(*mesh, BOTS, 5, 10, 1, 0.0, 30.0), Back(25.0),
           5 + Back(25.0), 10, 4, top);
}

void NoFloor()
{
    MeshPlan plan("no floor", 64, ORIGIN_X, ORIGIN_Y, ORIGIN_Z);
    int const floor = plan.Rect(0, 0, 20, 20);
    plan.Rect(30, 0, 40, 20, 0, STEEP);
    // a ring round a hole at 47..57 by 5..15
    plan.Rect(42, 0, 62, 5);
    plan.Rect(42, 15, 62, 20);
    plan.Rect(42, 5, 47, 15);
    plan.Rect(57, 5, 62, 15);
    auto const mesh = MustBuild(plan, "no floor");
    if (!mesh)
        return;
    ExpectGround(*mesh, "5 yd beside the mesh", Line(*mesh, BOTS, 25, 10, 0, PI, 4.0), Ground::NO_FLOOR);
    ExpectGround(*mesh, "1.5 yd beside the mesh", Line(*mesh, BOTS, 21.5, 10, 0, PI, 4.0), Ground::NO_FLOOR);
    // within the placing tolerance: the line starts at the floor's edge
    Expect(*mesh, "0.5 yd beside the mesh", Line(*mesh, BOTS, 20.5, 10, 0, PI, 4.0), 4.0, 16, 10, 0, floor);
    ExpectGround(*mesh, "5 yd over the floor", Line(*mesh, BOTS, 10, 10, 5, 0.0, 4.0), Ground::NO_FLOOR);
    ExpectGround(*mesh, "5 yd under the floor", Line(*mesh, BOTS, 10, 10, -5, 0.0, 4.0), Ground::NO_FLOOR);
    Expect(*mesh, "2 yd over the floor", Line(*mesh, BOTS, 10, 10, 2, 0.0, 4.0), 4.0, 14, 10, 0, floor);
    ExpectGround(*mesh, "in a hole", Line(*mesh, BOTS, 52, 10, 0, 0.0, 4.0), Ground::NO_FLOOR);
    ExpectGround(*mesh, "on floor the filter refuses", Line(*mesh, BOTS, 35, 10, 0, 0.0, 4.0), Ground::NO_FLOOR);
    ExpectGround(*mesh, "the wide filter stands on it", Line(*mesh, ALL, 35, 10, 0, 0.0, 4.0), Ground::FLOOR);
}

void ZeroLength()
{
    MeshPlan plan("zero length", 64, ORIGIN_X, ORIGIN_Y, ORIGIN_Z);
    int const floor = plan.Rect(0, 0, 20, 20);
    auto const mesh = MustBuild(plan, "zero length");
    if (!mesh)
        return;
    Expect(*mesh, "0 yd", Line(*mesh, BOTS, 10, 10, 0.5, 0.0, 0.0), 0.0, 10, 10, 0, floor);
    Expect(*mesh, "-3 yd", Line(*mesh, BOTS, 10, 10, 0, 0.0, -3.0), 0.0, 10, 10, 0, floor);
    Expect(*mesh, "0 yd from beside the mesh", Line(*mesh, BOTS, 20.5, 10, 0, 0.0, 0.0), 0.0, 20, 10, 0, floor);
}

// Four tiles of 16 yd round the corner (16, 16); nudged: the tile (1, 1) a rounding step off its place
void TileBorders(bool nudged)
{
    std::string const name = nudged ? "tile borders, one tile nudged" : "tile borders";
    MeshPlan plan(name, 16, ORIGIN_X, ORIGIN_Y, ORIGIN_Z);
    int const sw = plan.Rect(0, 0, 16, 16);
    int const se = plan.Rect(16, 0, 32, 16);
    plan.Rect(0, 16, 16, 32);
    int const ne = plan.Rect(16, 16, 32, 32);
    if (nudged)
        plan.Nudge(1, 1, 0.0005f, -0.00075f);
    auto const mesh = MustBuild(plan, name);
    if (!mesh)
        return;
    Expect(*mesh, "across one border", Line(*mesh, BOTS, 4, 8, 0, 0.0, 20.0), 20.0, 24, 8, 0, se);
    Expect(*mesh, "across into the nudged tile", Line(*mesh, BOTS, 24, 4, 0, PI / 2, 20.0), 20.0, 24, 24, 0, ne);
    double const d = 20.0 / std::sqrt(2.0);
    Expect(*mesh, "through the four tiles' corner", Line(*mesh, BOTS, 8, 8, 0, PI / 4, 20.0), 20.0, 8 + d, 8 + d, 0,
           ne);
    Expect(*mesh, "back through the corner", Line(*mesh, BOTS, 24, 24, 0, 5 * PI / 4, 20.0), 20.0, 24 - d, 24 - d, 0,
           sw);
    Expect(*mesh, "past the corner by a hair", Line(*mesh, BOTS, 4, 15.999, 0, 0.0, 20.0), 20.0, 24, 15.999, 0, se);
    Expect(*mesh, "along the border", Line(*mesh, BOTS, 4, 16, 0, 0.0, 20.0), 20.0, 24, 16, 0, -1);
}

void SharedVertices()
{
    MeshPlan plan("shared vertices", 64, ORIGIN_X, ORIGIN_Y, ORIGIN_Z);
    plan.Rect(0, 0, 10, 10);
    plan.Rect(10, 0, 20, 10);
    plan.Rect(0, 10, 10, 20);
    int const ne = plan.Rect(10, 10, 20, 20);
    // two polygons that touch in a vertex only (40, 10)
    int const touchSw = plan.Rect(30, 0, 40, 10);
    plan.Rect(40, 10, 50, 20);
    auto const mesh = MustBuild(plan, "shared vertices");
    if (!mesh)
        return;
    double const d = 12.0 / std::sqrt(2.0);
    Expect(*mesh, "through the vertex four polygons share", Line(*mesh, BOTS, 5, 5, 0, PI / 4, 12.0), 12.0, 5 + d,
           5 + d, 0, ne);
    Expect(*mesh, "along an edge two polygons share", Line(*mesh, BOTS, 2, 10, 0, 0.0, 15.0), 15.0, 17, 10, 0, -1);
    double const s = 5.0 * std::sqrt(2.0);
    Expect(*mesh, "through a vertex where two touch only", Line(*mesh, BOTS, 35, 5, 0, PI / 4, 12.0), Back(s),
           35 + Back(s) / std::sqrt(2.0), 5 + Back(s) / std::sqrt(2.0), 0, touchSw);
}

// The line from (x, z) through (px, pz) for so many yards, its answer against "stops at the wall" or "runs full"
void ExpectThrough(BuiltMesh const& mesh, std::string const& what, double x, double z, double px, double pz,
                   double yards, bool full, double slack = SLACK)
{
    double const reach = std::sqrt((px - x) * (px - x) + (pz - z) * (pz - z));
    double const want = full ? yards : Back(reach);
    Step const step = Line(mesh, BOTS, x, z, 0, std::atan2(pz - z, px - x), yards);
    Check(step.ground == Ground::FLOOR && std::fabs(step.yards - want) <= slack,
          mesh.name + ", " + what + ": " + NameOf(step.ground) + " " + Num(step.yards) + " yd, wanted " + Num(want));
}

// The room (0, 0) to (12, 4) whose far side is two edges that meet at x 6, its vertices listed from `first` on: which
// of two edges in one line Detour names depends on their order. The middle vertex lies `bend` points off the line.
std::vector<P3> Room(int bend, std::size_t first)
{
    std::vector<P3> points = {{0, 0, 0},
                              {0, 4 * FINE, 0},
                              {6 * FINE, 4 * FINE + bend, 0},
                              {12 * FINE, 4 * FINE, 0},
                              {12 * FINE, 0, 0}};
    std::rotate(points.begin(), points.begin() + static_cast<std::ptrdiff_t>(first), points.end());
    return points;
}

// Pathing-3 PD6a: the line leaves over the edge it really crosses, not over one that ends yards away
void EdgesInOneLine()
{
    for (int bend : {0, 1, -1})
        for (bool left : {true, false})
            for (std::size_t first = 0; first < 5; ++first)
            {
                std::string const name = std::string("two edges in one line, bend ") + std::to_string(bend) +
                                         ", opening " + (left ? "left" : "right") + ", first vertex " +
                                         std::to_string(first);
                MeshPlan plan(name, 64, ORIGIN_X, ORIGIN_Y, ORIGIN_Z);
                plan.Fine();
                plan.Poly(Room(bend, first));
                int const side = left ? 0 : 12 * FINE;
                plan.Poly({{side, 4 * FINE, 0},
                           {side, 12 * FINE, 0},
                           {6 * FINE, 12 * FINE, 0},
                           {6 * FINE, 4 * FINE + bend, 0}});
                auto const mesh = MustBuild(plan, name);
                if (!mesh)
                    continue;
                for (double px : {1.0, 3.0, 5.0, 7.0, 9.0, 11.0})
                {
                    // a bent side is met up to 3 cm off the straight one, more along a slant line
                    double const slack = bend ? 0.03 * std::hypot(px - 6, 3.5) / 3.5 : SLACK;
                    ExpectThrough(*mesh, "through x " + Num(px), 6, 0.5, px, 4, 7.0, (px < 6) == left, slack);
                }
            }
}

// Pathing-3 PD6a, PD.9: an opening from x 6 on beside a wall that ends there
void BesideACorner()
{
    for (std::size_t first = 0; first < 5; ++first)
    {
        std::string const name = "an opening beside a corner, first vertex " + std::to_string(first);
        MeshPlan plan(name, 64, ORIGIN_X, ORIGIN_Y, ORIGIN_Z);
        plan.Fine();
        plan.Poly(Room(0, first));
        plan.Poly({{6 * FINE, 4 * FINE, 0},
                   {6 * FINE, 8 * FINE, 0},
                   {12 * FINE, 8 * FINE, 0},
                   {12 * FINE, 4 * FINE, 0}});
        plan.Poly({{12 * FINE, 0, 0}, {12 * FINE, 4 * FINE, 0}, {16 * FINE, 4 * FINE, 0}, {16 * FINE, 0, 0}});
        plan.Poly({{12 * FINE, 4 * FINE, 0},
                   {12 * FINE, 8 * FINE, 0},
                   {16 * FINE, 8 * FINE, 0},
                   {16 * FINE, 4 * FINE, 0}});
        auto const mesh = MustBuild(plan, name);
        if (!mesh)
            continue;
        ExpectThrough(*mesh, "3 cm over the corner", 4, 1, 5.97, 4, 6.0, true);
        ExpectThrough(*mesh, "10 cm over the corner", 4, 1, 5.90, 4, 6.0, false);
        ExpectThrough(*mesh, "3 cm over the corner, straight at the wall", 5.97, 1, 5.97, 4, 6.0, false);
        ExpectThrough(*mesh, "3 cm inside the opening", 4, 1, 6.03, 4, 6.0, true);
        // 3 cm before the corner of three polygons: over the far side, not into the polygon to the right
        ExpectThrough(*mesh, "3 cm before a shared corner", 10, 1, 11.97, 4, 6.0, true);
        ExpectThrough(*mesh, "3 cm behind a shared corner", 10, 1, 12.03, 4, 6.0, true);
    }
}

// More polygons on the line than one call lists: unknown, never a guessed end
void TooManyPolygons()
{
    MeshPlan plan("a strip of 300 polygons", 64, ORIGIN_X, ORIGIN_Y, ORIGIN_Z);
    for (int x = 0; x < 300; ++x)
        plan.Rect(x, 0, x + 1, 4);
    auto const mesh = MustBuild(plan, "strip");
    if (!mesh)
        return;
    ExpectGround(*mesh, "299 yd along it", Line(*mesh, BOTS, 0.5, 2, 0, 0.0, 299.0), Ground::UNKNOWN);
    Expect(*mesh, "20 yd along it", Line(*mesh, BOTS, 0.5, 2, 0, 0.0, 20.0), 20.0, 20.5, 2, 0, 20);
}

// ---------------------------------------------------------------------------------------------------------------
// Random grid meshes and the invariant
// ---------------------------------------------------------------------------------------------------------------

constexpr int GRID = 8;       // cells a side
constexpr int CELL_YARDS = 4;  // a cell's side
constexpr int TILE_YARDS = 16;
constexpr int HIGH = 3;  // a raised cell's height: over the climb, so its sides are cliffs

struct Cell
{
    bool exists = false;
    unsigned char area = GROUND;
    int h = 0;
    int weld = 0;
    int poly = -1;
};

struct Grid
{
    std::array<std::array<Cell, GRID>, GRID> cells;  // [column][row]

    Cell const* At(int c, int r) const
    {
        if (c < 0 || r < 0 || c >= GRID || r >= GRID || !cells[c][r].exists)
            return nullptr;
        return &cells[c][r];
    }
};

bool Passes(Cell const& cell, dtQueryFilter const& filter)
{
    return (cell.area & filter.getIncludeFlags()) && !(cell.area & filter.getExcludeFlags());
}

int TileOfCell(int c) { return c * CELL_YARDS / TILE_YARDS; }

// Whether the mesh links two cells side by side: the same height, and the same weld inside one tile (Detour links a
// tile's border portal to the floor beside it within the climb, whatever the weld)
bool Linked(Grid const& grid, int c0, int r0, int c1, int r1)
{
    Cell const* a = grid.At(c0, r0);
    Cell const* b = grid.At(c1, r1);
    if (!a || !b || a->h != b->h)
        return false;
    bool const oneTile = TileOfCell(c0) == TileOfCell(c1) && TileOfCell(r0) == TileOfCell(r1);
    return !oneTile || a->weld == b->weld;
}

// What the judge expects of a line from (x, z) in the cell (c, r): how far it runs before it meets an edge it may not
// cross (or `yards` when it meets none). False when the line comes within `near` of a vertex, or crosses a grid line
// within `near` of its end or of its start, or meets a wall within `corner` of the wall's end (either answer is right
// there).
struct Judged
{
    double edge = 0.0;
    bool full = false;
};

bool Judge(Grid const& grid, dtQueryFilter const& filter, double x, double z, double dx, double dz, double yards,
           double near, double corner, Judged& judged)
{
    int c = static_cast<int>(std::floor(x / CELL_YARDS));
    int r = static_cast<int>(std::floor(z / CELL_YARDS));
    while (true)
    {
        double const nextX = dx > 0 ? (c + 1) * CELL_YARDS : c * CELL_YARDS;
        double const nextZ = dz > 0 ? (r + 1) * CELL_YARDS : r * CELL_YARDS;
        double const sx = std::fabs(dx) > 1e-12 ? (nextX - x) / dx : 1e30;
        double const sz = std::fabs(dz) > 1e-12 ? (nextZ - z) / dz : 1e30;
        double const next = std::min(sx, sz);
        if (next >= yards - near && next <= yards + near)
            return false;
        if (next > yards)
        {
            judged.edge = yards;
            judged.full = true;
            return true;
        }
        if (std::fabs(sx - sz) <= near)
            return false;
        int const c1 = sx < sz ? c + (dx > 0 ? 1 : -1) : c;
        int const r1 = sx < sz ? r : r + (dz > 0 ? 1 : -1);
        Cell const* to = grid.At(c1, r1);
        if (!to || !Passes(*to, filter) || !Linked(grid, c, r, c1, r1))
        {
            double const beside = sx < sz ? z + dz * next : x + dx * next;
            if (next < near || std::fabs(beside - std::round(beside / CELL_YARDS) * CELL_YARDS) < corner)
                return false;

            judged.edge = next;
            judged.full = false;
            return true;
        }
        c = c1;
        r = r1;
    }
}

// The cell a plan point lies in
Cell const* CellAt(Grid const& grid, double x, double z)
{
    return grid.At(static_cast<int>(std::floor(x / CELL_YARDS)), static_cast<int>(std::floor(z / CELL_YARDS)));
}

struct RandomTally
{
    int lines = 0;
    int skipped = 0;
    int full = 0;
    int stopped = 0;
    int reds = 0;
};

// Lays the grid's cells as polygons. With `joined`, about half the pairs of like cells side by side in one tile become
// one polygon of six vertices, so that both its long sides are two edges in one line.
void Lay(MeshPlan& plan, Grid& grid, bool joined, std::uint32_t seed)
{
    std::mt19937 random(seed);
    auto const twin = [&grid](int c, int r, int c1, int r1)
    {
        Cell const* a = grid.At(c, r);
        Cell const* b = grid.At(c1, r1);
        return b && b->poly < 0 && a->area == b->area && a->h == b->h && a->weld == b->weld &&
               TileOfCell(c) == TileOfCell(c1) && TileOfCell(r) == TileOfCell(r1);
    };
    for (int c = 0; c < GRID; ++c)
        for (int r = 0; r < GRID; ++r)
        {
            Cell& cell = grid.cells[c][r];
            if (!cell.exists || cell.poly >= 0)
                continue;

            int const x = c * CELL_YARDS;
            int const z = r * CELL_YARDS;
            int const s = CELL_YARDS;
            int const l = 2 * s;
            int const h = cell.h;
            std::uint32_t const pick = joined ? random() % 4 : 0;
            if (pick == 1 && twin(c, r, c + 1, r))
                grid.cells[c + 1][r].poly = cell.poly = plan.Poly(
                    {{x, z, h}, {x, z + s, h}, {x + s, z + s, h}, {x + l, z + s, h}, {x + l, z, h}, {x + s, z, h}},
                    cell.area, cell.weld);
            else if (pick >= 2 && twin(c, r, c, r + 1))
                grid.cells[c][r + 1].poly = cell.poly = plan.Poly(
                    {{x, z, h}, {x, z + s, h}, {x, z + l, h}, {x + s, z + l, h}, {x + s, z + s, h}, {x + s, z, h}},
                    cell.area, cell.weld);
            else
                cell.poly = plan.Rect(x, z, x + s, z + s, h, cell.area, cell.weld);
        }
}

void RandomMeshes(std::uint32_t seed, int meshes, bool joined)
{
    std::string const batch = joined ? "random joined meshes" : "random meshes";
    std::mt19937 random(seed);
    std::uniform_real_distribution<double> unit(0.0, 1.0);
    RandomTally plain;
    RandomTally moved;
    int toldReds = 0;
    for (int m = 0; m < meshes; ++m)
    {
        Grid grid;
        for (int c = 0; c < GRID; ++c)
            for (int r = 0; r < GRID; ++r)
            {
                Cell& cell = grid.cells[c][r];
                cell.exists = unit(random) >= 0.08;
                double const kind = unit(random);
                cell.area = kind < 0.72   ? GROUND
                            : kind < 0.84 ? WATER
                            : kind < 0.92 ? STEEP
                            : kind < 0.96 ? MAGMA
                                          : SLIME;
                cell.h = unit(random) < 0.15 ? HIGH : 0;
                cell.weld = unit(random) < 0.1 ? 1 : 0;
            }

        for (int copy = 0; copy < 2; ++copy)
        {
            bool const nudged = copy == 1;
            RandomTally& tally = nudged ? moved : plain;
            std::string const name =
                (joined ? "random joined mesh " : "random mesh ") + std::to_string(m) + (nudged ? " nudged" : "");
            MeshPlan plan(name, TILE_YARDS, ORIGIN_X, ORIGIN_Y, ORIGIN_Z);
            Grid built = grid;
            Lay(plan, built, joined, seed + static_cast<std::uint32_t>(m));
            if (nudged)
                plan.Nudge(1, 1, static_cast<float>(0.000125 + unit(random) * 0.000825),
                           static_cast<float>(-0.000125 - unit(random) * 0.000825));
            std::unique_ptr<BuiltMesh> const mesh = plan.Build();
            if (!mesh)
            {
                Check(false, plan.Describe() + " builds");
                continue;
            }

            double const near = nudged ? 0.005 : 0.001;
            // Detour's slack at a wall's corner (PD.9), and the floats beside it
            double const corner = joined ? 0.05 + near : 0.0;
            for (int line = 0; line < 40; ++line)
            {
                dtQueryFilter const& filter = line % 2 ? ALL : BOTS;
                // starts on passable floor at least 0.3 yd from the cell's sides, so that no floor beside it lies
                // within a cell of it (CornerPath::NearestPlace); the placing rules have their hand cases
                int const column = static_cast<int>(unit(random) * GRID) % GRID;
                int const row = static_cast<int>(unit(random) * GRID) % GRID;
                double const x = column * CELL_YARDS + 0.3 + unit(random) * (CELL_YARDS - 0.6);
                double const z = row * CELL_YARDS + 0.3 + unit(random) * (CELL_YARDS - 0.6);
                double const angle = unit(random) * 2 * PI;
                double const pick = unit(random);
                double const yards = pick < 0.3 ? 4.0 : pick < 0.6 ? 20.0 : unit(random) * 30.0;
                Cell const* from = built.At(column, row);
                if (!from || !Passes(*from, filter))
                    continue;
                double const dx = std::cos(angle);
                double const dz = std::sin(angle);
                Judged judged;
                ++tally.lines;
                if (!Judge(built, filter, x, z, dx, dz, yards, near, corner, judged))
                {
                    ++tally.skipped;
                    continue;
                }

                Step const step = Line(*mesh, filter, x, z, from->h, angle, yards);
                double const endX = step.end[0] - mesh->origin[0];
                double const endZ = step.end[2] - mesh->origin[2];
                double const endH = step.end[1] - mesh->origin[1];
                Cell const* endCell = CellAt(built, endX - dx * 1e-3, endZ - dz * 1e-3);
                double const want = judged.full ? judged.edge : Back(judged.edge);
                // a side is off the judge's grid by the floats at the origin's size (0.00025 yd at 3000 yd) and, in
                // the nudged tile, by up to 0.00095 yd; a line at a slant to the side stretches that along its way by
                // 1 / sin of its angle to the side
                double const slant = std::max(std::min(std::fabs(dx), std::fabs(dz)), 0.02);
                double const tolerance = SLACK + (nudged ? 0.0012 : 0.00025) / slant;
                bool const ok =
                    step.ground == Ground::FLOOR && step.yards <= judged.edge + tolerance &&
                    std::fabs(step.yards - want) <= tolerance && std::fabs(endX - (x + dx * step.yards)) <= tolerance &&
                    std::fabs(endZ - (z + dz * step.yards)) <= tolerance && endCell && Passes(*endCell, filter) &&
                    std::fabs(endH - endCell->h) <= SLACK;
                (judged.full ? tally.full : tally.stopped) += 1;
                if (!ok)
                {
                    ++tally.reds;
                    if (toldReds++ < 6)
                        std::cout << "  red: " << mesh->name << ", line from (" << Num(x) << ", " << Num(z)
                                  << ") at " << Num(angle * 180.0 / PI) << " deg, " << Num(yards) << " yd, "
                                  << (&filter == &ALL ? "wide" : "bots") << " filter: " << NameOf(step.ground) << " "
                                  << Num(step.yards) << " yd to (" << Num(endX) << ", " << Num(endZ) << ", h "
                                  << Num(endH) << "), wanted " << Num(want) << " yd ("
                                  << (judged.full ? "full" : "edge at " + Num(judged.edge)) << ")\n";
                }
            }
        }
    }
    std::cout << batch << ": seed " << seed << ", " << meshes << " meshes; plain: " << plain.lines << " lines ("
              << plain.full << " full, " << plain.stopped << " stopped, " << plain.skipped << " on a tie), "
              << plain.reds << " red; nudged: " << moved.lines << " lines (" << moved.full << " full, "
              << moved.stopped << " stopped, " << moved.skipped << " on a tie), " << moved.reds << " red\n";
    Check(plain.reds == 0, batch + ": every line holds the invariant");
    Check(moved.reds == 0, batch + " with a tile nudged: every line holds the invariant");
    Check(plain.full > 0 && plain.stopped > 0, batch + ": lines that run full and lines that stop both occur");
}

// ---------------------------------------------------------------------------------------------------------------
// The cost
// ---------------------------------------------------------------------------------------------------------------

void Cost(int calls)
{
    MeshPlan plan("field of 2 yd polygons", 64, ORIGIN_X, ORIGIN_Y, ORIGIN_Z);
    for (int x = 0; x < 64; x += 2)
        for (int z = 0; z < 64; z += 2)
            plan.Rect(x, z, x + 2, z + 2);
    auto const mesh = MustBuild(plan, "field");
    if (!mesh)
        return;
    for (double const yards : {4.0, 20.0})
    {
        std::mt19937 random(7);
        std::uniform_real_distribution<double> place(22.0, 42.0);  // 20 yd lines stay on the field
        std::uniform_real_distribution<double> turn(0.0, 2 * PI);
        std::vector<std::array<double, 3>> lines(static_cast<std::size_t>(calls));
        for (auto& line : lines)
            line = {place(random), place(random), turn(random)};
        int full = 0;
        auto const begin = std::chrono::steady_clock::now();
        for (auto const& line : lines)
            if (Line(*mesh, BOTS, line[0], line[1], 0, line[2], yards).yards >= yards - SLACK)
                ++full;
        double const micros =
            std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - begin).count() / calls;
        std::printf("cost: %.0f yd, %d calls, %.3f us per call (placement and line, open field of 2 yd polygons)\n",
                    yards, calls, micros);
        Check(full == calls, "cost: every timed " + Num(yards) + " yd line runs its whole length");
    }
}
}  // namespace

int main(int argc, char** argv)
{
    std::uint32_t seed = 20261211;
    int meshes = 500;
    int calls = 200000;
    for (int i = 1; i + 1 < argc; i += 2)
    {
        std::string const arg = argv[i];
        if (arg == "--seed")
            seed = static_cast<std::uint32_t>(std::strtoul(argv[i + 1], nullptr, 10));
        else if (arg == "--meshes")
            meshes = std::atoi(argv[i + 1]);
        else if (arg == "--calls")
            calls = std::atoi(argv[i + 1]);
    }

    OpenFloor();
    Wall();
    Cliff();
    Refused();
    Rising();
    NoFloor();
    ZeroLength();
    TileBorders(false);
    TileBorders(true);
    SharedVertices();
    EdgesInOneLine();
    BesideACorner();
    TooManyPolygons();
    RandomMeshes(seed, meshes, false);
    RandomMeshes(seed, meshes, true);
    Cost(calls);

    std::cout << "straight-step: " << passed << " passed, " << failed << " failed\n";
    return failed ? 1 : 0;
}
