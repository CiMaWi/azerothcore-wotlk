/*
 * Copyright (C) 2016+     AzerothCore <www.azerothcore.org>, released under GNU GPL v2 license, you may redistribute it
 * and/or modify it under version 2 of the License, or (at your option), any later version.
 */

// Offline selftest of the corner path search (src/common/Navigation/CornerPath.h; pathing PA103 and PA104). It holds
// the search's rules as cases, written before the search:
//   1. a builder that makes small Detour meshes from lists of polygons in whole yards (MeshPlan);
//   2. the meshes: a wall, a pond, a river with a bridge, a marsh of ponds, two floors joined by a ramp, three tiles
//      with doorways that cover part of an edge, polygons the filter leaves out, polygons that touch in a vertex
//      only, a ledge with off-mesh connections, two tiles whose shared corner lies a rounding step apart (with a wall
//      on one side of it, and with floor all round it but for a spike of wall);
//   3. the cases: a start, one or several ends, and the answer worked out by hand (its cost, its entries into water,
//      its turns). Three of them are the hand-computed lengths the reference answer must agree with;
//   4. a judge that reads an answer against its case and against Detour's own tables, proven on answers written by
//      hand;
//   5. the reference answer: the cheapest way over the graph of all places that see each other, with the entries
//      into water. It must give every case's cost and the three hand-computed lengths, and it is held against a
//      second, coarse answer that knows nothing of sight;
//   6. random meshes from a logged seed, and the invariant on them: the search's cost is the reference's within
//      0.01 yd, and it finds a way exactly when the reference does. Every mesh of several tiles is built a second
//      time with one tile a rounding step off its place (0.000125 to 0.00095 yd, as about a quarter of the border
//      vertices of real tiles lie from their twin), and the same questions are held against the same reference. With
//      each mesh goes one long wall that is not quite straight (MakeBent), against the reference on that same mesh;
//   7. a fold (a border edge linked to two floors that lie over each other) with the way worked out by hand, and
//      a field of real size (3600 cells, open and with pillars and ponds, as one tile and as 64) with a bound on the
//      nodes the search makes for each question, so that its work cannot grow back unseen;
//   8. walls (Walls, pathing-instances PI4): cases by hand, and on the random meshes the answer round walls held
//      against the plain search on the same mesh with the walled polygons painted as no floor;
//   9. searches of every size in turn on one thread and on four, against the same question on a new thread: the memory
//      a thread keeps between its searches changes no answer;
//  10. a lake that hurts (rule 11, pathing-2 PB57c), as cases by hand and on random meshes whose ponds are made lava:
//      the way leaves by the nearest shore that is joined to the goal, held against FindNearest to every doorway into
//      such floor, sampled, and goes on as the plain answer from there; a start on floor gets the plain answer;
//  11. links that lead one way (Pieces, jump-movement JM4a): cases by hand, and on 20,000 small random meshes of
//      floors, connections and cut links every pair of polygons held against a walk over the links, with ways and
//      regions asked with the pieces and without;
//  12. the questions asked backwards (rule 12, jump-movement JM5a): cases by hand, and on the random meshes of 6, 8 and
//      11 the backwards answer from a place held against FindPath from each of several others to it, and a region's
//      listed points with prices of their own (jump-movement JM5b) in both directions;
//  13. ways with an end under water (WaterWay.h, water-movement WM7b): a lake, a dry room under water and a flooded
//      tunnel between two lakes by hand, and random worlds of land, water, rock and rooms, a mesh with boxes under it,
//      where every way is walked and swum again and every word is held against all the places the water can be left.
// Run by the hub's tools/selftests.js (tests/selftests.json), which asks for 10,000 random meshes.
//
// Arguments: --seed N (the seed of the random meshes; it is printed), --meshes N (how many), --wet N (how many worlds
// with water, else a third as many), --mesh K (only random
// mesh K of that seed, with its plan, its questions and the reference's ways), --sampled N (on how many of the
// meshes the reference is held against the coarse answer), --reds N (how many red random questions are told).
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
#include <functional>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <queue>
#include <span>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include "CornerPath.h"
#include "DetourAlloc.h"
#include "DetourCommon.h"
#include "DetourNavMesh.h"
#include "DetourNavMeshBuilder.h"
#include "DetourNavMeshQuery.h"
#include "FloorGrid.h"
#include "MapHeights.h"
#include "PricedEnds.h"
#include "WaterWay.h"

namespace
{
using namespace Acore::CornerPath;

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

template <class T>
int Size(std::vector<T> const& list)
{
    return static_cast<int>(list.size());
}

// ---------------------------------------------------------------------------------------------------------------
// The mesh builder
// ---------------------------------------------------------------------------------------------------------------

constexpr int CELLS = 4;  // cells per yard: a cell of 0.25 yd and whole origins keep every vertex an exact float
constexpr float CELL = 0.25f;
constexpr float CLIMB = 1.0f;
constexpr double PENALTY = 40.0;
// The judge's slack for what the mesh holds as one place (a point and its polygon, a way and a doorway's end): the
// search's ON_LINE (CornerPath.cpp), its one rule, on every mesh. The search takes a place within ON_LINE of a line as
// on it, so its way may pass a wall's corner or a doorway's end by that much (PA149: random meshes 445, 5702, 9953 pass
// a corner by 0.002 yd at the reference's cost).
constexpr double ON_LINE_SLACK = 0.004;
// The ratchet on the moved copies (a tile a rounding step off its place, straight vertices a float or two off their
// line): the red rows they may have per 10,000 random meshes of the default seed, counted and told, not a gate below
// it. Set at PB48b's count (2026-12-23: 42 rows; PA149 had 49: the search's tolerance rules against sub-millimetre
// coincidences; the plain meshes and the hand cases stay a hard gate). Lower it to the new count whenever a run
// shows fewer (the line "moved copies: N failed of M" names both); it is never raised without a decision.
constexpr int MOVED_REDS_PER_10K = 42;
// The same ratchet for the goals asked backwards on the moved copies (AskBackwards: each about a dozen searches in
// either direction, held against each other). A red one says that one of the two directions fell into such a
// coincidence, about as often the forward one. Set at JM5a's count.
constexpr int MOVED_BACKWARDS_PER_10K = 81;

// The areas of MapDefines.h; flags == area, as on generated tiles.
constexpr unsigned char GROUND = 0x01;
constexpr unsigned char MAGMA = 0x02;
constexpr unsigned char SLIME = 0x04;
constexpr unsigned char WATER = 0x08;
constexpr unsigned char STEEP = 0x10;
constexpr unsigned short JUMP = 0x80;  // a connection's flag only: Detour's area ids end at 63

struct P3
{
    int x;
    int z;
    int h;
};

struct XZ
{
    double x;
    double z;
};

double Dist(XZ a, XZ b) { return std::hypot(a.x - b.x, a.z - b.z); }

double DistToSegment(XZ p, XZ a, XZ b)
{
    double const dx = b.x - a.x;
    double const dz = b.z - a.z;
    double const len2 = dx * dx + dz * dz;
    double t = len2 > 0.0 ? ((p.x - a.x) * dx + (p.z - a.z) * dz) / len2 : 0.0;
    t = std::clamp(t, 0.0, 1.0);
    return Dist(p, {a.x + t * dx, a.z + t * dz});
}

struct BuiltMesh
{
    BuiltMesh() = default;
    BuiltMesh(BuiltMesh const&) = delete;
    BuiltMesh& operator=(BuiltMesh const&) = delete;
    ~BuiltMesh() { dtFreeNavMesh(nav); }

    XZ MapOf(float const* pos) const
    {
        return {static_cast<double>(pos[0]) - origin[0], static_cast<double>(pos[2]) - origin[2]};
    }

    std::string name;
    dtNavMesh* nav = nullptr;
    float origin[3] = {0.0f, 0.0f, 0.0f};
    std::vector<dtPolyRef> polys;  // by the plan's polygon number
    std::vector<dtPolyRef> cons;   // by the plan's connection number
};

// A mesh as lists of polygons. Polygons that name the same point (x, z, h, weld) share that vertex; two polygons are
// linked inside a tile when they share both vertices of an edge, as in a tile Recast built. So a wall between two
// polygons that lie side by side is made by another height or another weld number, and two polygons that share one
// vertex only are not linked. An edge on the tile's border becomes a portal, and Detour links it to what it finds in
// the neighbour tile. A polygon goes to the tile its middle lies in. The points may be given in either direction: the
// builder turns them clockwise (dtTriArea2D > 0), so no plan can hold a fold.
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

    // An off-mesh connection from one point to another; both must lie inside a polygon.
    int Con(P3 from, P3 to, bool bothWays, unsigned short flag = GROUND)
    {
        _cons.push_back({from, to, bothWays, flag});
        return static_cast<int>(_cons.size()) - 1;
    }

    // Columns xs[c] .. xs[c + 1] by rows zs[r] .. zs[r + 1] of rectangles at height 0; returns their numbers as
    // [column][row]. wet lists the {column, row} cells that are water.
    std::vector<std::vector<int>> Grid(std::vector<int> const& xs, std::vector<int> const& zs,
                                       std::vector<std::array<int, 2>> const& wet)
    {
        std::vector<std::vector<int>> cells(xs.size() - 1, std::vector<int>(zs.size() - 1, -1));
        for (std::size_t c = 0; c + 1 < xs.size(); ++c)
            for (std::size_t r = 0; r + 1 < zs.size(); ++r)
            {
                std::array<int, 2> const cell = {static_cast<int>(c), static_cast<int>(r)};
                bool const water = std::find(wet.begin(), wet.end(), cell) != wet.end();
                cells[c][r] = Rect(xs[c], zs[r], xs[c + 1], zs[r + 1], 0, water ? WATER : GROUND);
            }
        return cells;
    }

    std::unique_ptr<BuiltMesh> Build() const
    {
        struct TilePlan
        {
            std::vector<int> polys;
            std::vector<int> cons;
        };
        std::map<std::array<int, 2>, TilePlan> tiles;
        for (std::size_t i = 0; i < _polys.size(); ++i)
        {
            double x = 0.0;
            double z = 0.0;
            for (P3 const& p : _polys[i].pts)
            {
                x += p.x;
                z += p.z;
            }
            double const count = static_cast<double>(_polys[i].pts.size());
            tiles[{TileOf(x / count), TileOf(z / count)}].polys.push_back(static_cast<int>(i));
        }
        for (std::size_t i = 0; i < _cons.size(); ++i)
            tiles[{TileOf(_cons[i].from.x), TileOf(_cons[i].from.z)}].cons.push_back(static_cast<int>(i));

        auto built = std::make_unique<BuiltMesh>();
        built->name = _name;
        std::copy(_origin.begin(), _origin.end(), built->origin);
        built->polys.assign(_polys.size(), 0);
        built->cons.assign(_cons.size(), 0);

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
            if (!BuildTile(*built, tile.first[0], tile.first[1], tile.second.polys, tile.second.cons))
                return nullptr;
        return built;
    }

    // The plan as text, for the replay of a random mesh.
    std::string Describe() const
    {
        auto const point = [](P3 const& p)
        { return "(" + std::to_string(p.x) + ", " + std::to_string(p.z) + ", " + std::to_string(p.h) + ")"; };
        std::string text;
        for (std::size_t i = 0; i < _polys.size(); ++i)
        {
            text += "  polygon " + std::to_string(i) + ", area " + std::to_string(_polys[i].area) + ":";
            for (P3 const& p : _polys[i].pts)
                text += " " + point(p);
            text += "\n";
        }
        for (std::size_t i = 0; i < _cons.size(); ++i)
            text += "  connection " + std::to_string(i) + ": " + point(_cons[i].from) + " -> " + point(_cons[i].to) +
                    (_cons[i].bothWays ? ", both ways\n" : ", one way\n");
        return text;
    }

private:
    struct PlanPoly
    {
        std::vector<P3> pts;
        unsigned char area;
        int weld;
    };

    struct PlanCon
    {
        P3 from;
        P3 to;
        bool bothWays;
        unsigned short flag;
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

    bool BuildTile(BuiltMesh& built, int tileX, int tileZ, std::vector<int> const& polys,
                   std::vector<int> const& cons) const
    {
        int const nvp = DT_VERTS_PER_POLYGON;
        int const tileCells = _tileYards * CELLS;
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
                std::array<int, 4> const key = {(p.x - tileX * _tileYards) * CELLS, p.h * CELLS,
                                                (p.z - tileZ * _tileYards) * CELLS, plan.weld};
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

        std::vector<float> conVerts;
        std::vector<float> conRadius;
        std::vector<unsigned short> conFlags;
        std::vector<unsigned char> conAreas;
        std::vector<unsigned char> conDirs;
        std::vector<unsigned int> conIds;
        for (int number : cons)
        {
            PlanCon const& con = _cons[static_cast<std::size_t>(number)];
            for (P3 const& p : {con.from, con.to})
            {
                conVerts.push_back(_origin[0] + static_cast<float>(p.x));
                conVerts.push_back(_origin[1] + static_cast<float>(p.h));
                conVerts.push_back(_origin[2] + static_cast<float>(p.z));
            }
            conRadius.push_back(0.5f);
            conFlags.push_back(con.flag);
            conAreas.push_back(GROUND);
            conDirs.push_back(con.bothWays ? static_cast<unsigned char>(DT_OFFMESH_CON_BIDIR) : 0);
            conIds.push_back(static_cast<unsigned int>(number));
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
        create.offMeshConVerts = conVerts.data();
        create.offMeshConRad = conRadius.data();
        create.offMeshConFlags = conFlags.data();
        create.offMeshConAreas = conAreas.data();
        create.offMeshConDir = conDirs.data();
        create.offMeshConUserID = conIds.data();
        create.offMeshConCount = static_cast<int>(cons.size());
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
        create.cs = CELL;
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
        if (!tile || tile->header->offMeshConCount != static_cast<int>(cons.size()))
            return false;
        dtPolyRef const base = built.nav->getPolyRefBase(tile);
        for (std::size_t k = 0; k < polys.size(); ++k)
            built.polys[static_cast<std::size_t>(polys[k])] = base | static_cast<dtPolyRef>(k);
        for (std::size_t k = 0; k < cons.size(); ++k)
            built.cons[static_cast<std::size_t>(cons[k])] = base | static_cast<dtPolyRef>(polys.size() + k);
        return true;
    }

    std::string _name;
    int _tileYards;
    std::array<float, 3> _origin;
    std::vector<PlanPoly> _polys;
    std::vector<PlanCon> _cons;
    std::map<std::array<int, 2>, std::array<float, 2>> _nudges;
};

// ---------------------------------------------------------------------------------------------------------------
// Reading Detour's tables
// ---------------------------------------------------------------------------------------------------------------

enum class FilterKind
{
    BOTS,  // what PathGenerator::CreateFilter gives a bot: ground and water; magma, slime and steep ground left out
    ALL    // every polygon
};

dtQueryFilter MakeFilter(unsigned short include, unsigned short exclude)
{
    dtQueryFilter filter;
    filter.setIncludeFlags(include);
    filter.setExcludeFlags(exclude);
    return filter;
}

dtQueryFilter const& FilterOf(FilterKind kind)
{
    static dtQueryFilter const bots = MakeFilter(GROUND | WATER, MAGMA | SLIME | STEEP);
    static dtQueryFilter const all = MakeFilter(0xffff, 0);
    return kind == FilterKind::BOTS ? bots : all;
}

dtPoly const* PolyOf(dtNavMesh const& nav, dtPolyRef ref, dtMeshTile const** tileOut = nullptr)
{
    dtMeshTile const* tile = nullptr;
    dtPoly const* poly = nullptr;
    if (!ref || dtStatusFailed(nav.getTileAndPolyByRef(ref, &tile, &poly)))
        return nullptr;
    if (tileOut)
        *tileOut = tile;
    return poly;
}

dtLink const* LinkTo(dtNavMesh const& nav, dtPolyRef from, dtPolyRef to)
{
    dtMeshTile const* tile = nullptr;
    dtPoly const* poly = PolyOf(nav, from, &tile);
    if (!poly)
        return nullptr;
    for (unsigned int link = poly->firstLink; link != DT_NULL_LINK; link = tile->links[link].next)
        if (tile->links[link].ref == to)
            return &tile->links[link];
    return nullptr;
}

bool Linked(BuiltMesh const& mesh, dtPolyRef from, dtPolyRef to) { return LinkTo(*mesh.nav, from, to) != nullptr; }

bool Passes(BuiltMesh const& mesh, FilterKind kind, dtPolyRef ref)
{
    dtMeshTile const* tile = nullptr;
    dtPoly const* poly = PolyOf(*mesh.nav, ref, &tile);
    return poly && FilterOf(kind).passFilter(ref, tile, poly);
}

bool Wet(BuiltMesh const& mesh, dtPolyRef ref)
{
    dtPoly const* poly = PolyOf(*mesh.nav, ref);
    return poly && (poly->flags & WATER) != 0;
}

bool IsConnection(BuiltMesh const& mesh, dtPolyRef ref)
{
    dtPoly const* poly = PolyOf(*mesh.nav, ref);
    return poly && poly->getType() == DT_POLYTYPE_OFFMESH_CONNECTION;
}

std::vector<XZ> Corners(BuiltMesh const& mesh, dtPolyRef ref)
{
    std::vector<XZ> corners;
    dtMeshTile const* tile = nullptr;
    dtPoly const* poly = PolyOf(*mesh.nav, ref, &tile);
    if (!poly)
        return corners;
    for (int i = 0; i < poly->vertCount; ++i)
        corners.push_back(mesh.MapOf(&tile->verts[poly->verts[i] * 3]));
    return corners;
}

// The index of the polygon's vertex at this place on the map, or -1.
int VertexAt(BuiltMesh const& mesh, dtPolyRef ref, XZ at)
{
    std::vector<XZ> const corners = Corners(mesh, ref);
    for (std::size_t i = 0; i < corners.size(); ++i)
        if (Dist(corners[i], at) <= 1e-3)
            return static_cast<int>(i);
    return -1;
}

// Whether the place lies in or on the polygon on the map. A connection holds its two vertices only.
//
// Detour's polygons are convex, and a place within the slack of every side's line (and of the box round them) is
// taken. A vertex the mesher meant on a straight side may lie a float or two beside its line (the rounded random
// meshes, PA149; Kharanos), which makes the polygon a hair concave: the line of a side, drawn on over the polygon's
// length, then passes a reflex vertex further off than the slack. So a place within the slack of the polygon itself
// (inside it, or that near a side) is taken too. On a convex polygon that adds nothing: the polygon lies within
// every side's line, so a place near the polygon is as near to each line.
bool OnPoly(BuiltMesh const& mesh, dtPolyRef ref, XZ at, double slack)
{
    std::vector<XZ> const corners = Corners(mesh, ref);
    if (corners.size() < 3)
        return VertexAt(mesh, ref, at) >= 0;
    double minX = corners[0].x;
    double maxX = corners[0].x;
    double minZ = corners[0].z;
    double maxZ = corners[0].z;
    bool withinLines = true;
    bool crossed = false;  // a ray from the place towards +x crosses the outline an odd number of times
    bool nearSide = false;
    for (std::size_t i = 0; i < corners.size(); ++i)
    {
        XZ const a = corners[i];
        XZ const b = corners[(i + 1) % corners.size()];
        minX = std::min(minX, a.x);
        maxX = std::max(maxX, a.x);
        minZ = std::min(minZ, a.z);
        maxZ = std::max(maxZ, a.z);
        double const len = Dist(a, b);
        // Detour's sign (dtTriArea2D): inside is where the polygon's own vertices are
        if (len > 0.0 && ((at.x - a.x) * (b.z - a.z) - (b.x - a.x) * (at.z - a.z)) / len < -slack)
            withinLines = false;
        if ((a.z > at.z) != (b.z > at.z) && at.x < a.x + (b.x - a.x) * (at.z - a.z) / (b.z - a.z))
            crossed = !crossed;
        nearSide = nearSide || DistToSegment(at, a, b) <= slack;
    }
    if (withinLines && at.x >= minX - slack && at.x <= maxX + slack && at.z >= minZ - slack && at.z <= maxZ + slack)
        return true;
    return crossed || nearSide;
}

// How many of the mesh's polygons wind the other way (dtTriArea2D summed over the fan < 0).
int WoundBack(BuiltMesh const& mesh)
{
    int count = 0;
    for (dtPolyRef ref : mesh.polys)
    {
        std::vector<XZ> const c = Corners(mesh, ref);
        double twice = 0.0;
        for (std::size_t i = 2; i < c.size(); ++i)
            twice += (c[i].x - c[0].x) * (c[i - 1].z - c[0].z) - (c[i - 1].x - c[0].x) * (c[i].z - c[0].z);
        if (twice < 0.0)
            ++count;
    }
    return count;
}

// The floor by Detour's links, each followed the way it leads: where a walk from one polygon comes to is what Pieces
// must agree with.
struct LinkGraph
{
    LinkGraph(BuiltMesh const& mesh, FilterKind kind)
    {
        dtNavMesh const& nav = *mesh.nav;
        for (int t = 0; t < nav.getMaxTiles(); ++t)
        {
            dtMeshTile const* tile = nav.getTile(t);
            if (!tile || !tile->header)
                continue;
            dtPolyRef const base = nav.getPolyRefBase(tile);
            for (int p = 0; p < tile->header->polyCount; ++p)
            {
                dtPolyRef const ref = base | static_cast<dtPolyRef>(p);
                if (!Passes(mesh, kind, ref))
                    continue;
                index[ref] = Size(polys);
                polys.push_back(ref);
            }
        }
        for (dtPolyRef ref : polys)
        {
            std::vector<int>& leads = next.emplace_back();
            dtMeshTile const* tile = nullptr;
            dtPoly const* poly = PolyOf(nav, ref, &tile);
            for (unsigned int link = poly->firstLink; link != DT_NULL_LINK; link = tile->links[link].next)
            {
                auto const to = index.find(tile->links[link].ref);
                if (to != index.end())
                    leads.push_back(to->second);
            }
        }
    }

    // By polygon: whether a chain of links leads to it from this one. Empty for a polygon that is no floor.
    std::vector<char> From(dtPolyRef ref) const
    {
        auto const start = index.find(ref);
        if (start == index.end())
            return {};
        std::vector<char> reached(polys.size(), 0);
        std::vector<int> open = {start->second};
        reached[start->second] = 1;
        while (!open.empty())
        {
            int const at = open.back();
            open.pop_back();
            for (int to : next[at])
                if (!reached[to])
                {
                    reached[to] = 1;
                    open.push_back(to);
                }
        }
        return reached;
    }

    // Whether a chain of links leads from the one floor polygon to the other.
    bool Leads(dtPolyRef from, dtPolyRef to) const
    {
        std::vector<char> const reached = From(from);
        auto const end = index.find(to);
        return !reached.empty() && end != index.end() && reached[end->second];
    }

    std::vector<dtPolyRef> polys;  // the floor's, connections among them
    std::map<dtPolyRef, int> index;
    std::vector<std::vector<int>> next;
};

// How many pieces the floor has: polygons that all reach each other are one.
int PieceCount(BuiltMesh const& mesh, FilterKind kind)
{
    LinkGraph const graph(mesh, kind);
    std::vector<std::vector<char>> reached;
    for (dtPolyRef ref : graph.polys)
        reached.push_back(graph.From(ref));
    int pieces = 0;
    for (std::size_t i = 0; i < reached.size(); ++i)
    {
        bool first = true;
        for (std::size_t j = 0; j < i; ++j)
            first = first && !(reached[i][j] && reached[j][i]);
        pieces += first ? 1 : 0;
    }
    return pieces;
}

int TileCount(BuiltMesh const& mesh)
{
    int count = 0;
    dtNavMesh const& nav = *mesh.nav;
    for (int t = 0; t < nav.getMaxTiles(); ++t)
        if (nav.getTile(t) && nav.getTile(t)->header)
            ++count;
    return count;
}

Place At(BuiltMesh const& mesh, int poly, float x, float z, float h = 0.0f)
{
    Place place;
    place.ref = mesh.polys[static_cast<std::size_t>(poly)];
    place.pos[0] = mesh.origin[0] + x;
    place.pos[1] = mesh.origin[1] + h;
    place.pos[2] = mesh.origin[2] + z;
    return place;
}

// ---------------------------------------------------------------------------------------------------------------
// Doorways (rules 3 and 5), read from Detour's tables
// ---------------------------------------------------------------------------------------------------------------

// Where a way may pass from one polygon into the next of its row: a stretch of an edge, or the one point of a
// connection's end (a == b).
struct Doorway
{
    XZ a;
    XZ b;
};

// Twice the area of the triangle o, p, q on the map; above 0 when q lies outside an edge o -> p of a polygon (all
// polygons wind as dtTriArea2D > 0 says).
double Cross(XZ o, XZ p, XZ q) { return (p.x - o.x) * (q.z - o.z) - (p.z - o.z) * (q.x - o.x); }

XZ CornerOf(BuiltMesh const& mesh, dtMeshTile const* tile, dtPoly const* poly, int index)
{
    return mesh.MapOf(&tile->verts[poly->verts[index % poly->vertCount] * 3]);
}

bool LeadsBothWays(dtMeshTile const* tile, dtPoly const* connection)
{
    int const index = static_cast<int>(connection - tile->polys) - tile->header->offMeshBase;
    return index >= 0 && index < tile->header->offMeshConCount &&
           (tile->offMeshCons[index].flags & DT_OFFMESH_CON_BIDIR) != 0;
}

// Rule 3 for a link across a tile border: the polygon's edge, cut to the stretch of the border line that the other
// polygon covers with its edges facing this side. False when the two do not meet on the map.
bool BorderDoorway(BuiltMesh const& mesh, dtMeshTile const* tile, dtPoly const* poly, dtLink const& link,
                   Doorway& doorway)
{
    dtMeshTile const* otherTile = nullptr;
    dtPoly const* other = PolyOf(*mesh.nav, link.ref, &otherTile);
    if (!other)
        return false;
    bool const upright = link.side == 0 || link.side == 4;  // the border is a line of one x
    auto const along = [upright](XZ p) { return upright ? p.z : p.x; };
    auto const across = [upright](XZ p) { return upright ? p.x : p.z; };
    XZ a = CornerOf(mesh, tile, poly, link.edge);
    XZ b = CornerOf(mesh, tile, poly, link.edge + 1);
    if (along(a) > along(b))
        std::swap(a, b);
    unsigned int const facing = DT_EXT_LINK | static_cast<unsigned int>((link.side + 4) & 7);
    bool any = false;
    XZ low = a;
    XZ high = a;
    for (int k = 0; k < other->vertCount; ++k)
    {
        if (other->neis[k] != facing)
            continue;
        XZ const ends[2] = {CornerOf(mesh, otherTile, other, k), CornerOf(mesh, otherTile, other, k + 1)};
        if (std::fabs(across(ends[0]) - across(a)) > 0.01)
            continue;
        for (XZ const& end : ends)
        {
            if (!any || along(end) < along(low))
                low = end;
            if (!any || along(end) > along(high))
                high = end;
            any = true;
        }
    }
    if (!any)
        return false;
    if (along(low) > along(a))
        a = low;
    if (along(high) < along(b))
        b = high;
    doorway = {a, b};
    return along(b) > along(a);
}

// Every doorway by which a way may step from one polygon into the other (several links may join the two).
std::vector<Doorway> Doorways(BuiltMesh const& mesh, dtPolyRef from, dtPolyRef to)
{
    std::vector<Doorway> doorways;
    dtMeshTile const* tile = nullptr;
    dtMeshTile const* toTile = nullptr;
    dtPoly const* poly = PolyOf(*mesh.nav, from, &tile);
    dtPoly const* toPoly = PolyOf(*mesh.nav, to, &toTile);
    if (!poly || !toPoly)
        return doorways;
    for (unsigned int l = poly->firstLink; l != DT_NULL_LINK; l = tile->links[l].next)
    {
        dtLink const& link = tile->links[l];
        if (link.ref != to)
            continue;
        if (poly->getType() == DT_POLYTYPE_OFFMESH_CONNECTION)
        {
            // off a connection: at the vertex whose link names the polygon
            if (link.edge < 2)
                doorways.push_back({CornerOf(mesh, tile, poly, link.edge), CornerOf(mesh, tile, poly, link.edge)});
        }
        else if (toPoly->getType() == DT_POLYTYPE_OFFMESH_CONNECTION)
        {
            // onto a connection: at each vertex whose link names this polygon, at vertex 1 only when it leads both
            // ways (rule 5)
            for (unsigned int back = toPoly->firstLink; back != DT_NULL_LINK; back = toTile->links[back].next)
            {
                dtLink const& end = toTile->links[back];
                if (end.ref == from && end.edge < 2 && (end.edge == 0 || LeadsBothWays(toTile, toPoly)))
                    doorways.push_back(
                        {CornerOf(mesh, toTile, toPoly, end.edge), CornerOf(mesh, toTile, toPoly, end.edge)});
            }
        }
        else if (link.edge < poly->vertCount)
        {
            Doorway doorway = {CornerOf(mesh, tile, poly, link.edge), CornerOf(mesh, tile, poly, link.edge + 1)};
            if (link.side == 0xff || BorderDoorway(mesh, tile, poly, link, doorway))
                doorways.push_back(doorway);
        }
    }
    return doorways;
}

// The part of the straight piece from a to b, in yards along it (low .. high), that lies in the doorway; false when
// the piece does not meet it.
bool MeetsDoorway(XZ a, XZ b, Doorway const& doorway, double slack, double& low, double& high)
{
    double const length = Dist(a, b);
    low = 0.0;
    high = 0.0;
    if (length <= slack)
        return DistToSegment(a, doorway.a, doorway.b) <= slack;
    double const ux = (b.x - a.x) / length;
    double const uz = (b.z - a.z) / length;
    auto const off = [&](XZ p) { return ux * (p.z - a.z) - uz * (p.x - a.x); };
    auto const along = [&](XZ p) { return ux * (p.x - a.x) + uz * (p.z - a.z); };
    double const offA = off(doorway.a);
    double const offB = off(doorway.b);
    double const alongA = along(doorway.a);
    double const alongB = along(doorway.b);
    if (std::fabs(offA) <= slack && std::fabs(offB) <= slack)
    {
        low = std::max(0.0, std::min(alongA, alongB));
        high = std::min(length, std::max(alongA, alongB));
        if (low > high + slack)
            return false;
        low = std::min(low, high);
        return true;
    }
    if ((offA > 0.0) == (offB > 0.0) && std::fabs(offA) > slack && std::fabs(offB) > slack)
        return false;
    // where the piece's line cuts the doorway's; and an end of the doorway that the piece passes within the slack is
    // a place where the two meet as well: a corner the way goes straight past (rule 8) lies up to the slack beside
    // the piece, and the line then cuts the two doorways that end there in the other order. So is an end of the
    // piece that lies within the slack of the doorway: where two tiles hold their border a rounding step apart, a
    // place on that border lies up to that step before or behind the doorway, and a piece that leaves it along the
    // border cuts the doorway's line far outside itself
    double const cut = alongA + (alongB - alongA) * offA / (offA - offB);
    double const places[5] = {cut, alongA, alongB, 0.0, length};
    bool const meets[5] = {true, std::fabs(offA) <= slack, std::fabs(offB) <= slack,
                           DistToSegment(a, doorway.a, doorway.b) <= slack,
                           DistToSegment(b, doorway.a, doorway.b) <= slack};
    bool any = false;
    for (int i = 0; i < 5; ++i)
    {
        if (!meets[i] || places[i] < -slack || places[i] > length + slack)
            continue;
        double const here = std::clamp(places[i], 0.0, length);
        low = any ? std::min(low, here) : here;
        high = any ? std::max(high, here) : here;
        any = true;
    }
    return any;
}

// The sight walk of one piece of an answer (rule 2): the straight piece from a to b passes the doorways of
// row[first] .. row[last] one after the other. Then it also stays inside those polygons: each is convex and holds the
// two points where the piece comes in and goes out. Empty when it does; else why not.
std::string PieceThroughRow(BuiltMesh const& mesh, std::vector<dtPolyRef> const& row, std::size_t first,
                            std::size_t last, XZ a, XZ b, double slack)
{
    double at = 0.0;
    for (std::size_t k = first; k < last; ++k)
    {
        double best = -1.0;
        for (Doorway const& doorway : Doorways(mesh, row[k], row[k + 1]))
        {
            double low = 0.0;
            double high = 0.0;
            if (!MeetsDoorway(a, b, doorway, slack, low, high) || high < at - slack)
                continue;
            double const here = std::max(at, low);
            if (best < 0.0 || here < best)
                best = here;
        }
        if (best < 0.0)
            return "does not pass the doorway from polygon " + std::to_string(k) + " of the row to the next";
        at = best;
    }
    return "";
}

// ---------------------------------------------------------------------------------------------------------------
// The cases and their judge
// ---------------------------------------------------------------------------------------------------------------

// The header's rule 6 in the test's own words, for the judge and the reference answer: what the n-th entry into water
// of a way costs (n from 1), the way's end aside.
double EntryPrice(WaterRule rule, std::uint32_t counted, double penalty, std::size_t n)
{
    if (rule == WaterRule::AT_MOST)
        return n <= counted ? penalty : 0.0;
    if (rule == WaterRule::HALVING)
        return n <= HALVING_ENTRIES ? penalty / std::pow(2.0, static_cast<double>(n - 1)) : 0.0;
    return penalty;
}

// What a way pays for its entries: each its price, and under GOAL_FREE one of them back when the way ends in water.
double EntriesCost(WaterRule rule, std::uint32_t counted, double penalty, std::size_t entries, bool endWet)
{
    if (rule == WaterRule::FLAT)
        return penalty * static_cast<double>(entries);
    double cost = 0.0;
    for (std::size_t n = 1; n <= entries; ++n)
        cost += EntryPrice(rule, counted, penalty, n);
    return cost - (rule == WaterRule::GOAL_FREE && endWet && entries ? penalty : 0.0);
}

char const* Name(WaterRule rule)
{
    switch (rule)
    {
        case WaterRule::FLAT:
            return "FLAT";
        case WaterRule::AT_MOST:
            return "AT_MOST";
        case WaterRule::HALVING:
            return "HALVING";
        case WaterRule::GOAL_FREE:
            return "GOAL_FREE";
    }
    return "?";
}

char const* Name(Status status)
{
    switch (status)
    {
        case Status::NOT_ANSWERED:
            return "NOT_ANSWERED";
        case Status::FOUND:
            return "FOUND";
        case Status::NO_CONNECTION:
            return "NO_CONNECTION";
        case Status::BAD_INPUT:
            return "BAD_INPUT";
        case Status::LIMIT:
            return "LIMIT";
        case Status::TOO_LONG:
            return "TOO_LONG";
        case Status::SHORT:
            return "SHORT";
    }
    return "?";
}

struct Case
{
    Case& Costs(double cost, std::size_t entries = 0)
    {
        wantCost = cost;
        wantEntries = entries;
        return *this;
    }

    // The points between start and end, in order, as plan (x, z); none for a straight way.
    Case& Turns(std::vector<XZ> turns)
    {
        wantTurns = std::move(turns);
        judgeTurns = true;
        wantPoints = static_cast<int>(wantTurns.size()) + 2;
        return *this;
    }

    // For ways with equals: only how many points the answer has.
    Case& Points(int count)
    {
        wantPoints = count;
        return *this;
    }

    Case& Wants(Status status)
    {
        wantStatus = status;
        return *this;
    }

    Case& Under(FilterKind kind)
    {
        filter = kind;
        return *this;
    }

    Case& Nearest(int end)
    {
        wantEnd = end;
        return *this;
    }

    Case& WithPieces()
    {
        pieces = true;
        return *this;
    }

    Case& Limit(std::size_t nodes)
    {
        maxNodes = nodes;
        return *this;
    }

    // The start or an end lies in the slack outside its polygon (PLACE_SLACK).
    Case& InSlack()
    {
        slack = PLACE_SLACK;
        return *this;
    }

    // The mesh does not lie on the builder's grid, where alone the reference's tests are exact: the answer by hand
    // stands alone.
    Case& ByHand()
    {
        byHand = true;
        return *this;
    }

    // How the entries into water are priced (the header's rule 6).
    Case& Rule(WaterRule priced, std::uint32_t entriesCounted = 3)
    {
        rule = priced;
        counted = entriesCounted;
        return *this;
    }

    std::string name;
    BuiltMesh const* mesh = nullptr;
    FilterKind filter = FilterKind::BOTS;
    Place start;
    std::vector<Place> ends;
    bool outward = false;  // FindNearest instead of FindPath
    bool pieces = false;   // the mesh's pieces are handed to the search
    std::size_t maxNodes = 0;
    // how the entries into water are priced, and under WaterRule::AT_MOST how many of them are paid for
    WaterRule rule = WaterRule::FLAT;
    std::uint32_t counted = 3;
    double penalty = PENALTY;  // yards per entry into water
    double slack = 0.0;        // how far outside their polygons the case's places may lie
    double apart = ON_LINE_SLACK;  // how far apart the mesh may hold what is one place: a point and its polygon or
                                   // doorway
    bool byHand = false;       // the reference is not asked
    Status wantStatus = Status::FOUND;
    double wantCost = 0.0;
    std::size_t wantEntries = 0;
    int wantPoints = -1;  // -1: not judged
    int wantEnd = 0;
    bool judgeTurns = false;
    std::vector<XZ> wantTurns;
};

Case Way(std::string name, BuiltMesh const& mesh, Place const& start, Place const& goal)
{
    Case c;
    c.name = std::move(name);
    c.mesh = &mesh;
    c.start = start;
    c.ends.push_back(goal);
    return c;
}

Case Outward(std::string name, BuiltMesh const& mesh, Place const& start, std::vector<Place> ends)
{
    Case c;
    c.name = std::move(name);
    c.mesh = &mesh;
    c.start = start;
    c.ends = std::move(ends);
    c.outward = true;
    return c;
}

// The first field in which two answers differ, all but Counters::bytes (the memory held is the thread's own). Empty:
// the same answer to the bit. With `line` (a straight line's answer against the search's) without the counters, and an
// entry's place may lie one float step off: the search meets the part of the doorway its row still sees, the line the
// whole doorway, and the two divisions may round apart.
std::string Difference(Answer const& a, Answer const& b, bool line = false)
{
    if (a.status != b.status)
        return std::string("status ") + Name(a.status) + " and " + Name(b.status);
    if (a.end != b.end || a.cost != b.cost || a.mapLength != b.mapLength || a.endPrice != b.endPrice)
        return "end, cost, length or the end's price";
    if (!line && (a.counters.nodesMade != b.counters.nodesMade || a.counters.polysTouched != b.counters.polysTouched))
        return "nodes " + std::to_string(a.counters.nodesMade) + " and " + std::to_string(b.counters.nodesMade) +
               ", polygons " + std::to_string(a.counters.polysTouched) + " and " +
               std::to_string(b.counters.polysTouched);
    auto const samePos = [](float const* l, float const* r) { return std::equal(l, l + 3, r); };
    auto const stepPos = [](float const* l, float const* r)
    { return std::equal(l, l + 3, r, [](float a, float b) { return a == b || std::nextafter(a, b) == b; }); };
    if (!std::equal(a.points.begin(), a.points.end(), b.points.begin(), b.points.end(),
                    [&](PathPoint const& l, PathPoint const& r)
                    {
                        return samePos(l.pos, r.pos) && l.kind == r.kind && l.vertexPoly == r.vertexPoly &&
                               l.vertexIndex == r.vertexIndex && l.firstPoly == r.firstPoly;
                    }))
        return "points";
    if (a.polys != b.polys)
        return "polygons of the way";
    if (!std::equal(a.waterEntries.begin(), a.waterEntries.end(), b.waterEntries.begin(), b.waterEntries.end(),
                    [&](WaterEntry const& l, WaterEntry const& r)
                    {
                        return (line ? stepPos(l.pos, r.pos) : samePos(l.pos, r.pos)) && l.segment == r.segment &&
                               l.from == r.from && l.into == r.into;
                    }))
        return "entries into water";
    return "";
}

// The ways FindPath answered as a straight line, without a search.
struct LineTally
{
    int asked = 0;
    int answered = 0;
    int entering = 0;  // of the answered: with an entry into water
    int borders = 0;   // of the answered: through more than one tile
    std::vector<std::string> faults;
};

LineTally lines;

// FindPath; and where no search ran, the search's own answer to the question (FindNearest searches always) must be the
// same in every field but the counters.
Answer AskWay(std::string const& name, dtNavMesh const& mesh, Settings const& settings, Place const& start,
              Place const& goal, Pieces const* pieces = nullptr, Rims const* rims = nullptr)
{
    Answer const got = FindPath(mesh, settings, start, goal, pieces, rims);
    ++lines.asked;
    if (got.status != Status::FOUND || got.counters.nodesMade)
        return got;

    ++lines.answered;
    lines.entering += got.waterEntries.empty() ? 0 : 1;
    lines.borders += mesh.decodePolyIdTile(start.ref) != mesh.decodePolyIdTile(goal.ref) ? 1 : 0;
    Settings free = settings;
    free.maxNodes = 2000000;
    std::string const differs = Difference(got, FindNearest(mesh, free, start, {goal}, pieces, rims), true);
    if (!differs.empty())
        lines.faults.push_back(name + ": " + differs);
    return got;
}

// With the mesh's Rims handed in (as a server hands them), or with the search reading each tile itself.
Answer Ask(Case const& c, bool withRims = true)
{
    Settings settings;
    settings.filter = &FilterOf(c.filter);
    settings.waterEntryPenalty = c.penalty;
    settings.waterRule = c.rule;
    settings.waterEntriesCounted = c.counted;
    // no question of this test needs a thousandth of this; a search that runs away answers LIMIT and is red
    settings.maxNodes = c.maxNodes ? c.maxNodes : 2000000;
    Pieces pieces;
    if (c.pieces)
        pieces = BuildPieces(*c.mesh->nav, *settings.filter);
    Pieces const* handed = c.pieces ? &pieces : nullptr;
    Rims const rims = withRims ? BuildRims(*c.mesh->nav) : Rims();
    Rims const* rimsHanded = withRims ? &rims : nullptr;
    if (c.outward)
        return FindNearest(*c.mesh->nav, settings, c.start, c.ends, handed, rimsHanded);
    return AskWay(c.name, *c.mesh->nav, settings, c.start, c.ends.front(), handed, rimsHanded);
}

// Whether the links lead from the case's start to none of its ends: then the pieces hold them apart, and rule 9 wants
// the answer from the pieces.
bool HeldApart(Case const& c)
{
    LinkGraph const graph(*c.mesh, c.filter);
    std::vector<char> const reached = graph.From(c.start.ref);
    if (reached.empty())
        return false;
    for (Place const& end : c.ends)
    {
        auto const to = graph.index.find(end.ref);
        if (to != graph.index.end() && reached[to->second])
            return false;
    }
    return true;
}

// Reads an answer against its case and against Detour's tables. Empty: the case is green. Else: why it is red.
// It judges what the header promises of an answer: the status, the cost and its parts, the points (rule 8), the row
// of polygons (rules 2, 5, 6), that every piece passes the doorways of its part of the row (rules 2 and 3) and the
// entries.
std::string Judge(Case const& c, Answer const& a)
{
    if (a.status != c.wantStatus)
        return std::string("status ") + Name(a.status) + ", wanted " + Name(c.wantStatus);
    if (c.wantStatus != Status::FOUND)
    {
        // "no connection" over links the search does not walk is found by a search, also with the pieces at hand
        if (c.pieces && (a.counters.nodesMade || a.counters.polysTouched) &&
            (c.wantStatus != Status::NO_CONNECTION || HeldApart(c)))
            return "answered by a search, not from the pieces";
        return "";
    }
    BuiltMesh const& mesh = *c.mesh;
    if (a.end != c.wantEnd)
        return "end " + std::to_string(a.end) + ", wanted " + std::to_string(c.wantEnd);
    Place const& goal = c.ends[static_cast<std::size_t>(a.end)];
    if (std::fabs(a.cost - c.wantCost) > 0.01)
        return "cost " + Num(a.cost) + ", wanted " + Num(c.wantCost);
    if (a.waterEntries.size() != c.wantEntries)
        return std::to_string(a.waterEntries.size()) + " entries into water, wanted " + std::to_string(c.wantEntries);
    if (std::fabs(a.mapLength + EntriesCost(c.rule, c.counted, c.penalty, a.waterEntries.size(), Wet(mesh, goal.ref)) -
                  a.cost) > 1e-3)
        return "cost is not the length on the map plus the entries";

    // the points
    std::size_t const count = a.points.size();
    if (count < 2)
        return "fewer than two points";
    if (c.wantPoints >= 0 && count != static_cast<std::size_t>(c.wantPoints))
        return std::to_string(count) + " points, wanted " + std::to_string(c.wantPoints);
    std::vector<XZ> at;
    for (PathPoint const& point : a.points)
        at.push_back(mesh.MapOf(point.pos));
    if (a.points.front().kind != PointKind::START || Dist(at.front(), mesh.MapOf(c.start.pos)) > 1e-3)
        return "the first point is not the start";
    if (a.points.back().kind != PointKind::END || Dist(at.back(), mesh.MapOf(goal.pos)) > 1e-3)
        return "the last point is not the end";
    double walked = 0.0;
    for (std::size_t i = 0; i + 1 < count; ++i)
        walked += Dist(at[i], at[i + 1]);
    if (std::fabs(walked - a.mapLength) > 1e-3)
        return "the points are " + Num(walked) + " yd apart, the answer says " + Num(a.mapLength);
    for (std::size_t i = 1; i + 1 < count; ++i)
    {
        PathPoint const& point = a.points[i];
        if (point.kind == PointKind::START || point.kind == PointKind::END)
            return "a start or an end between the first and the last point";
        if (c.judgeTurns && Dist(at[i], c.wantTurns[i - 1]) > 1e-3)
            return "point " + std::to_string(i) + " at (" + Num(at[i].x) + ", " + Num(at[i].z) + "), wanted (" +
                   Num(c.wantTurns[i - 1].x) + ", " + Num(c.wantTurns[i - 1].z) + ")";
        if (point.kind == PointKind::CORNER && DistToSegment(at[i], at[i - 1], at[i + 1]) <= 1e-3)
            return "point " + std::to_string(i) + " lies where the way goes straight on";
        if (IsConnection(mesh, point.vertexPoly) != (point.kind != PointKind::CORNER))
            return "point " + std::to_string(i) + " names the wrong kind of polygon for its vertex";
        std::vector<XZ> const corners = Corners(mesh, point.vertexPoly);
        if (point.vertexIndex < 0 || static_cast<std::size_t>(point.vertexIndex) >= corners.size() ||
            Dist(corners[static_cast<std::size_t>(point.vertexIndex)], at[i]) > 1e-3)
            return "point " + std::to_string(i) + " is not the vertex it names";
    }

    // the row of polygons
    if (a.polys.empty() || a.polys.front() != c.start.ref || a.polys.back() != goal.ref)
        return "the row of polygons does not lead from the start's polygon to the end's";
    std::size_t entries = 0;
    for (std::size_t i = 0; i < a.polys.size(); ++i)
    {
        if (!Passes(mesh, c.filter, a.polys[i]))
            return "polygon " + std::to_string(i) + " of the row is not floor";
        if (i + 1 == a.polys.size())
            break;
        if (!Linked(mesh, a.polys[i], a.polys[i + 1]))
            return "polygon " + std::to_string(i) + " of the row has no link to the next";
        if (!Wet(mesh, a.polys[i]) && Wet(mesh, a.polys[i + 1]))
            ++entries;
    }
    if (entries != c.wantEntries)
        return "the row steps into water " + std::to_string(entries) + " times, wanted " +
               std::to_string(c.wantEntries);
    for (std::size_t i = 0; i < count; ++i)
    {
        std::uint32_t const first = a.points[i].firstPoly;
        if (first >= a.polys.size() || (i > 0 && first < a.points[i - 1].firstPoly) ||
            (i + 1 == count && first + 1 != a.polys.size()))
            return "point " + std::to_string(i) + " names no polygon of the row, or one out of order";
        // the first and the last point are the question's places, which may lie in the slack outside their polygon
        if (!OnPoly(mesh, a.polys[first], at[i], i == 0 || i + 1 == count ? PLACE_SLACK + c.apart : c.apart))
            return "point " + std::to_string(i) + " does not lie in the polygon it names";
    }
    for (std::size_t i = 0; i + 1 < count; ++i)
    {
        std::string const why =
            PieceThroughRow(mesh, a.polys, a.points[i].firstPoly, a.points[i + 1].firstPoly, at[i], at[i + 1], c.apart);
        if (!why.empty())
            return "the piece from point " + std::to_string(i) + " " + why;
    }

    // the entries into water
    for (WaterEntry const& entry : a.waterEntries)
    {
        if (Wet(mesh, entry.from) || !Wet(mesh, entry.into) || !Linked(mesh, entry.from, entry.into))
            return "an entry that is not a step from dry to water";
        if (entry.segment + 1 >= count ||
            DistToSegment(mesh.MapOf(entry.pos), at[entry.segment], at[entry.segment + 1]) > c.apart)
            return "an entry that does not lie on its piece of the way";
        bool inDoorway = false;
        for (Doorway const& doorway : Doorways(mesh, entry.from, entry.into))
            inDoorway = inDoorway || DistToSegment(mesh.MapOf(entry.pos), doorway.a, doorway.b) <= c.apart;
        if (!inDoorway)
            return "an entry that does not lie in the doorway into the water";
    }
    if (a.counters.nodesMade && !a.counters.polysTouched)
        return "no polygon counted as touched";
    return "";
}

// A point of an answer written by hand: where, its height, and which polygons of the row it names.
struct HandPoint
{
    XZ at;
    float h;
    PointKind kind;
    std::uint32_t firstPoly;  // index into the row
    std::uint32_t owner;      // index into the row of the polygon whose vertex it is
};

struct HandEntry
{
    XZ at;
    std::uint32_t segment;
    std::uint32_t from;  // indices into the row
    std::uint32_t into;
};

// The answer a right search would give for a case, written out: the points between start and end and the row of
// polygons. The judge must take it; that proves the case can be green and the hand-computed length fits the mesh as
// Detour built it.
Answer HandAnswer(Case const& c, std::vector<HandPoint> const& between, std::vector<dtPolyRef> const& row,
                  std::vector<HandEntry> const& entries)
{
    BuiltMesh const& mesh = *c.mesh;
    Answer a;
    a.status = Status::FOUND;
    a.end = 0;
    a.polys = row;
    PathPoint start;
    std::copy(c.start.pos, c.start.pos + 3, start.pos);
    a.points.push_back(start);
    for (HandPoint const& hand : between)
    {
        PathPoint point;
        point.pos[0] = mesh.origin[0] + static_cast<float>(hand.at.x);
        point.pos[1] = mesh.origin[1] + hand.h;
        point.pos[2] = mesh.origin[2] + static_cast<float>(hand.at.z);
        point.kind = hand.kind;
        point.firstPoly = hand.firstPoly;
        point.vertexPoly = row[hand.owner];
        point.vertexIndex = VertexAt(mesh, row[hand.owner], hand.at);
        a.points.push_back(point);
    }
    PathPoint end;
    std::copy(c.ends[0].pos, c.ends[0].pos + 3, end.pos);
    end.kind = PointKind::END;
    end.firstPoly = static_cast<std::uint32_t>(row.size() - 1);
    a.points.push_back(end);
    for (std::size_t i = 0; i + 1 < a.points.size(); ++i)
        a.mapLength += Dist(mesh.MapOf(a.points[i].pos), mesh.MapOf(a.points[i + 1].pos));
    for (HandEntry const& hand : entries)
    {
        WaterEntry entry;
        entry.pos[0] = mesh.origin[0] + static_cast<float>(hand.at.x);
        entry.pos[1] = mesh.origin[1];
        entry.pos[2] = mesh.origin[2] + static_cast<float>(hand.at.z);
        entry.segment = hand.segment;
        entry.from = row[hand.from];
        entry.into = row[hand.into];
        a.waterEntries.push_back(entry);
    }
    a.cost = a.mapLength + PENALTY * static_cast<double>(entries.size());
    a.counters.nodesMade = 1;
    a.counters.polysTouched = row.size();
    return a;
}

// What Pieces must say of pairs of polygons: apart both ways, on one piece, or a way from the first to the second only.
struct PiecesCase
{
    std::string name;
    BuiltMesh const* mesh;
    FilterKind filter;
    std::vector<std::array<int, 2>> apart;
    std::vector<std::array<int, 2>> joined;
    std::vector<std::array<int, 2>> oneWay = {};
};

// What the pieces say of two floor polygons they hold, against whether a way leads there (`there`) and back (`back`).
// Empty: they say so in every form.
std::string JudgePair(Pieces const& pieces, dtPolyRef from, dtPolyRef to, bool there, bool back)
{
    if (pieces.Apart(from, to) == there || pieces.Apart(to, from) == back)
        return there != back ? "are held apart both ways or neither, and a way leads one way only"
               : there       ? "are held apart, and links join them"
                             : "are not held apart, and no way joins them";
    if (pieces.Reaches(from, to) != there || pieces.Reaches(to, from) != back)
        return "are apart where they reach each other, or the other way round";
    if (pieces.Same(from, to) != (there && back) || pieces.Same(to, from) != (there && back))
        return there && back ? "are not held on one piece, and each reaches the other"
                             : "are held on one piece, and not each reaches the other";
    return "";
}

std::string JudgePieces(PiecesCase const& c)
{
    BuiltMesh const& mesh = *c.mesh;
    Pieces const pieces = BuildPieces(*mesh.nav, FilterOf(c.filter));
    struct Kind
    {
        std::vector<std::array<int, 2>> const& pairs;
        bool there;
        bool back;
    };
    for (Kind const& kind : {Kind{c.joined, true, true}, Kind{c.apart, false, false}, Kind{c.oneWay, true, false}})
        for (auto const& pair : kind.pairs)
        {
            std::string const why = JudgePair(pieces, mesh.polys[static_cast<std::size_t>(pair[0])],
                                              mesh.polys[static_cast<std::size_t>(pair[1])], kind.there, kind.back);
            if (!why.empty())
                return "polygons " + std::to_string(pair[0]) + " and " + std::to_string(pair[1]) + " " + why;
        }
    return "";
}

// ---------------------------------------------------------------------------------------------------------------
// The reference answer
// ---------------------------------------------------------------------------------------------------------------

// How near counts as "at" for the reference (yards). The builder's vertices are whole cells from a whole origin, so
// the reference's tests are exact on them; the slack only covers starts and ends at other places.
constexpr double EXACT = 1e-7;

// The answer the search is measured against: the cheapest way over the graph of all places that see each other. It
// shares no geometry with the search, only Detour's tables and the header's rules, and it is plain on purpose.
//
// A node is a point in a polygon. Every polygon holds as nodes its own vertices, the ends of its doorways, the ends
// of the connections that land in it, and every node of a neighbour that lies in a doorway between the two (so a
// vertex that one tile has inside the other tile's edge is a node on both sides, and so is a start on an edge).
// The graph's moves are the header's:
//   - at one point, from a polygon into the next through a doorway that holds the point (rules 3 and 4), or onto
//     and off a connection (rule 5): free, or an entry into water (rule 6);
//   - the hop along a connection;
//   - a straight piece from a node to a point: it is walked from polygon to polygon through the doorways it crosses,
//     and it counts only when it crosses each of them strictly between the doorway's ends and passes no vertex of a
//     polygon it runs in. A piece through such a point is two pieces that meet there, and the moves at that point
//     say which polygons lead on. So nothing slips through a point where two polygons only touch, and floors lying
//     over each other never meet: the walk follows links, not places on the map.
// Under a fixed row of polygons the shortest line is a taut string through the row's doorways, which bends only at
// their ends; all of those are nodes, so Dijkstra's search over the moves finds the lowest cost. A straight piece is
// tested with the signs of cross products against the one line from its first to its last point: no crossing point
// is built on another.
// The reference wants starts and ends in or on their polygon; a place in the slack outside it (PLACE_SLACK) is the
// search's own affair.
class Reference
{
public:
    Reference(BuiltMesh const& mesh, FilterKind kind) : _mesh(mesh)
    {
        dtNavMesh const& nav = *mesh.nav;
        for (int t = 0; t < nav.getMaxTiles(); ++t)
        {
            dtMeshTile const* tile = nav.getTile(t);
            if (!tile || !tile->header)
                continue;
            dtPolyRef const base = nav.getPolyRefBase(tile);
            for (int p = 0; p < tile->header->polyCount; ++p)
            {
                dtPoly const* poly = &tile->polys[p];
                dtPolyRef const ref = base | static_cast<dtPolyRef>(p);
                if (!FilterOf(kind).passFilter(ref, tile, poly))
                    continue;
                Poly made;
                made.ref = ref;
                made.wet = (poly->flags & WATER) != 0;
                made.connection = poly->getType() == DT_POLYTYPE_OFFMESH_CONNECTION;
                for (int i = 0; i < poly->vertCount; ++i)
                    made.v.push_back(CornerOf(mesh, tile, poly, i));
                _index[ref] = Size(_polys);
                _polys.push_back(made);
            }
        }
        int const count = Size(_polys);
        for (int p = 0; p < count; ++p)
            for (int i = 0; i < Size(_polys[p].v); ++i)
            {
                // a connection's two ends are two nodes, also where one lies over the other on the map
                if (!_polys[p].connection)
                    AddNode(p, _polys[p].v[i], _polys[p].ref, i);
                else if (i < 2)
                {
                    _nodes.push_back({p, _polys[p].v[i], _polys[p].ref, i});
                    _polys[p].nodes.push_back(Size(_nodes) - 1);
                    _polys[p].ends[i] = Size(_nodes) - 1;
                }
            }

        // doorways, and where connections land
        for (int p = 0; p < count; ++p)
        {
            dtMeshTile const* tile = nullptr;
            dtPoly const* poly = PolyOf(nav, _polys[p].ref, &tile);
            for (unsigned int l = poly->firstLink; l != DT_NULL_LINK; l = tile->links[l].next)
            {
                dtLink const& link = tile->links[l];
                auto const found = _index.find(link.ref);
                if (found == _index.end())
                    continue;
                int const to = found->second;
                if (_polys[p].connection)
                {
                    if (link.edge > 1 || _polys[to].connection)
                        continue;
                    _polys[p].lands[link.edge] = to;
                    _polys[p].stepsOn[link.edge] =
                        Linked(mesh, link.ref, _polys[p].ref) && (link.edge == 0 || LeadsBothWays(tile, poly));
                    continue;
                }
                if (_polys[to].connection || link.edge >= poly->vertCount)
                    continue;
                Doorway doorway = {_polys[p].v[link.edge], _polys[p].v[(link.edge + 1) % poly->vertCount]};
                if (link.side != 0xff && !BorderDoorway(mesh, tile, poly, link, doorway))
                {
                    _faults.push_back("a link across a tile border whose polygons do not meet on the map");
                    continue;
                }
                bool known = false;
                for (Door const& door : _polys[p].doors)
                    known = known || (door.edge == link.edge && door.to == to);
                if (!known)
                    _polys[p].doors.push_back({link.edge, to, doorway.a, doorway.b});
            }
        }
        for (int p = 0; p < count; ++p)
        {
            for (Door const& door : _polys[p].doors)
            {
                _polys[door.to].from.push_back(p);
                for (XZ const& end : {door.a, door.b})
                {
                    int owner = p;
                    int index = CornerAt(p, end);
                    if (index < 0)
                    {
                        owner = door.to;
                        index = CornerAt(door.to, end);
                    }
                    dtPolyRef const ref = index < 0 ? 0 : _polys[owner].ref;
                    AddNode(p, end, ref, index);
                    AddNode(door.to, end, ref, index);
                }
            }
            for (int k = 0; k < 2 && _polys[p].connection; ++k)
            {
                int const land = _polys[p].lands[k];
                if (land < 0)
                    continue;
                AddNode(land, _polys[p].v[k], _polys[p].ref, k);
                if (_polys[p].stepsOn[k])
                    _polys[land].ons.push_back({p, k});
            }
        }
        for (int i = 0; i < Size(_nodes); ++i)
            Spread(i);
        _base = Size(_nodes);
        for (Poly& poly : _polys)
            poly.base = poly.nodes.size();
        std::map<std::pair<double, double>, int> seen;
        for (Node const& node : _nodes)
            if (seen.emplace(std::make_pair(node.at.x, node.at.z), 0).second)
                _targets.push_back(node.at);
        _moves.resize(static_cast<std::size_t>(_base));
        _known.assign(static_cast<std::size_t>(_base), 0);
    }

    // The way of the lowest cost from the start to the end that is cheapest to reach, as the search is to answer it
    // (the counters aside): its status, cost, points, row of polygons and entries.
    //
    // Under the flat rule one cost per node is all there is to know. Under the other rules an entry's price hangs on
    // how many entries the way has made, so a state is a node and that number: each number keeps its own cost, and
    // nothing is dropped because a way with another number came to the node cheaper. Past `top` entries every rule's
    // price stays what it is, so they are counted no further. Nothing here is shared with the search's layers but
    // the header's rule.
    Answer Solve(Place const& start, std::vector<Place> const& ends, double penalty, WaterRule rule = WaterRule::FLAT,
                 std::uint32_t counted = 3)
    {
        Answer answer;
        int const startPoly = GoodPlace(start);
        std::vector<int> goals(ends.size(), -1);
        bool any = false;
        for (std::size_t i = 0; i < ends.size(); ++i)
        {
            goals[i] = GoodPlace(ends[i]);
            any = any || goals[i] >= 0;
        }
        if (startPoly < 0 || !any)
        {
            answer.status = Status::BAD_INPUT;
            return answer;
        }
        int const all = std::numeric_limits<int>::max();
        int const from = AddNode(startPoly, _mesh.MapOf(start.pos), 0, -1);
        std::vector<XZ> endPlaces;
        for (std::size_t i = 0; i < ends.size(); ++i)
            if (goals[i] >= 0)
            {
                endPlaces.push_back(_mesh.MapOf(ends[i].pos));
                goals[i] = AddNode(goals[i], endPlaces.back(), 0, -1);
            }
        for (int i = _base; i < Size(_nodes); ++i)
            Spread(i);

        int const top =
            rule == WaterRule::FLAT ? 0 : static_cast<int>(std::max<std::uint32_t>(HALVING_ENTRIES, counted)) + 1;
        int const layers = top + 1;
        std::size_t const states = _nodes.size() * static_cast<std::size_t>(layers);
        std::vector<double> cost(states, std::numeric_limits<double>::infinity());
        std::vector<int> before(states, -1);
        std::vector<char> done(states, 0);
        // what leaves a node of the mesh itself is kept for the next question; what has to do with this question's
        // start and ends is worked out once for the question
        std::vector<std::vector<Move>> asked(_nodes.size());
        std::vector<char> askedKnown(_nodes.size(), 0);
        std::priority_queue<std::pair<double, int>, std::vector<std::pair<double, int>>, std::greater<>> open;
        cost[from * layers] = 0.0;
        open.push({0.0, from * layers});
        // GOAL_FREE gives a way that ends in water one entry back at its end. So the first end taken from the list
        // is not yet the answer there: the search goes on until nothing left in the list could end cheaper.
        double const back = rule == WaterRule::GOAL_FREE ? penalty : 0.0;
        double lowest = std::numeric_limits<double>::infinity();
        int reached = -1;
        while (!open.empty() && open.top().first - back < lowest)
        {
            int const state = open.top().second;
            open.pop();
            if (done[state])
                continue;
            done[state] = 1;
            int const node = state / layers;
            int const had = state % layers;
            if (std::find(goals.begin(), goals.end(), node) != goals.end())
            {
                double const whole = cost[state] - (had && _polys[_nodes[node].poly].wet ? back : 0.0);
                if (whole < lowest)
                {
                    lowest = whole;
                    reached = state;
                }
                if (back == 0.0)
                    break;
            }
            std::vector<Move> const* kept = nullptr;
            if (node < _base)
            {
                if (!_known[node])
                {
                    MovesAt(node, _moves[node]);
                    WalksFrom(node, _targets, _base, _moves[node]);
                    _known[node] = 1;
                }
                kept = &_moves[node];
            }
            if (!askedKnown[node])
            {
                if (node >= _base)
                {
                    MovesAt(node, asked[node]);
                    WalksFrom(node, _targets, all, asked[node]);
                }
                WalksFrom(node, endPlaces, all, asked[node]);
                askedKnown[node] = 1;
            }
            for (std::vector<Move> const* moves : {kept, static_cast<std::vector<Move> const*>(&asked[node])})
            {
                if (!moves)
                    continue;
                for (Move const& move : *moves)
                {
                    int count = had;
                    double next = cost[state] + move.length + penalty * move.entries;
                    if (rule != WaterRule::FLAT)
                    {
                        next = cost[state] + move.length;
                        for (int e = 0; e < move.entries; ++e)
                        {
                            next += EntryPrice(rule, counted, penalty, static_cast<std::size_t>(count) + 1);
                            count = std::min(count + 1, top);
                        }
                    }
                    int const to = move.to * layers + count;
                    if (next >= cost[to])
                        continue;
                    cost[to] = next;
                    before[to] = state;
                    open.push({next, to});
                }
            }
        }

        if (reached < 0)
            answer.status = Status::NO_CONNECTION;
        else
        {
            int const last = reached / layers;
            answer.status = Status::FOUND;
            answer.end = static_cast<int>(std::find(goals.begin(), goals.end(), last) - goals.begin());
            bool const endWet = _polys[_nodes[last].poly].wet;
            std::vector<int> chain;
            for (int state = reached; state >= 0; state = before[state])
                chain.push_back(state / layers);
            std::reverse(chain.begin(), chain.end());
            // Written out, the way may be a hair shorter than over the nodes: rule 8 drops a turn that lies within
            // 0.001 yd of the straight line (a start one float step from a corner). The answer's cost is the cost of
            // the way as written.
            if (!Trace(chain, start, ends[static_cast<std::size_t>(answer.end)], penalty, answer))
                _faults.push_back("a way that could not be written out");
            else
            {
                answer.cost =
                    answer.mapLength + EntriesCost(rule, counted, penalty, answer.waterEntries.size(), endWet);
                if (std::fabs(answer.cost - lowest) > 5e-3)
                    _faults.push_back("a way that costs " + std::to_string(answer.cost) + " yd written out and " +
                                      std::to_string(lowest) + " yd over the nodes");
            }
        }
        for (Poly& poly : _polys)
            poly.nodes.resize(poly.base);
        _nodes.resize(static_cast<std::size_t>(_base));
        return answer;
    }

    // What it could not read of the mesh or of its own ways; empty when all is well.
    std::vector<std::string> const& Faults() const { return _faults; }

    // Pairs of doorways on one edge of a polygon that share more than a point: a fold, where the shortest way need
    // not turn at a vertex and this reference is not the lowest cost (the header, "What the rules lean on").
    int Folds() const
    {
        int folds = 0;
        for (Poly const& poly : _polys)
            for (std::size_t i = 0; i < poly.doors.size(); ++i)
                for (std::size_t j = i + 1; j < poly.doors.size(); ++j)
                {
                    Door const& one = poly.doors[i];
                    Door const& two = poly.doors[j];
                    if (one.edge != two.edge)
                        continue;
                    XZ const from = poly.v[one.edge];
                    double const low = std::max(std::min(Dist(from, one.a), Dist(from, one.b)),
                                                std::min(Dist(from, two.a), Dist(from, two.b)));
                    double const high = std::min(std::max(Dist(from, one.a), Dist(from, one.b)),
                                                 std::max(Dist(from, two.a), Dist(from, two.b)));
                    if (high - low > EXACT)
                        ++folds;
                }
        return folds;
    }

    // Doorways that cover part of their edge, doorways with an end that is no vertex of their polygon, and doorways
    // without one back.
    void CountDoorways(int& part, int& strangers, int& oneWay) const
    {
        for (int p = 0; p < Size(_polys); ++p)
            for (Door const& door : _polys[p].doors)
            {
                Poly const& poly = _polys[p];
                if (Dist(door.a, door.b) < Dist(poly.v[door.edge], poly.v[(door.edge + 1) % Size(poly.v)]) - EXACT)
                    ++part;
                if (CornerAt(p, door.a) < 0 || CornerAt(p, door.b) < 0)
                    ++strangers;
                bool back = false;
                for (Door const& other : _polys[door.to].doors)
                    back = back || other.to == p;
                if (!back)
                    ++oneWay;
            }
    }

private:
    struct Door
    {
        int edge;
        int to;
        XZ a;
        XZ b;
    };

    struct Poly
    {
        dtPolyRef ref = 0;
        bool wet = false;
        bool connection = false;
        std::vector<XZ> v;
        std::vector<Door> doors;
        std::vector<int> from;   // the polygons with a doorway into this one
        std::vector<int> nodes;  // the mesh's own first, then those of the question at hand
        std::size_t base = 0;
        // a connection: the polygon its link at vertex k names, and whether a way may step onto it there
        int lands[2] = {-1, -1};
        int ends[2] = {-1, -1};  // a connection: the nodes of its two vertices
        bool stepsOn[2] = {false, false};
        // a floor polygon: the {connection, vertex} a way may step onto from it
        std::vector<std::array<int, 2>> ons;
    };

    struct Node
    {
        int poly;
        XZ at;
        // the vertex of the mesh it is, for the answer's points: a polygon that has it, and its index there
        dtPolyRef vertexPoly;
        int vertexIndex;
    };

    struct Move
    {
        int to;
        double length;
        int entries;
    };

    struct WetStep
    {
        double at;  // yards along the piece
        int into;   // the index in the piece's row of the water polygon
    };

    struct Arrival
    {
        int node;
        int entries;
        std::vector<int> row;
        std::vector<WetStep> wet;
    };

    int NodeAt(int poly, XZ at, int limit) const
    {
        for (int node : _polys[poly].nodes)
            if (node < limit && Dist(_nodes[node].at, at) <= EXACT)
                return node;
        return -1;
    }

    int AddNode(int poly, XZ at, dtPolyRef vertexPoly, int vertexIndex)
    {
        int const known = NodeAt(poly, at, std::numeric_limits<int>::max());
        if (known >= 0)
            return known;
        _nodes.push_back({poly, at, vertexPoly, vertexIndex});
        _polys[poly].nodes.push_back(Size(_nodes) - 1);
        return Size(_nodes) - 1;
    }

    int CornerAt(int poly, XZ at) const
    {
        for (int i = 0; i < Size(_polys[poly].v); ++i)
            if (Dist(_polys[poly].v[i], at) <= EXACT)
                return i;
        return -1;
    }

    // A node that lies in a doorway is a node of the polygon behind it too.
    void Spread(int node)
    {
        Node const here = _nodes[node];
        for (Door const& door : _polys[here.poly].doors)
            if (DistToSegment(here.at, door.a, door.b) <= EXACT)
                AddNode(door.to, here.at, here.vertexPoly, here.vertexIndex);
        for (int other : _polys[here.poly].from)
            for (Door const& door : _polys[other].doors)
                if (door.to == here.poly && DistToSegment(here.at, door.a, door.b) <= EXACT)
                    AddNode(other, here.at, here.vertexPoly, here.vertexIndex);
    }

    int GoodPlace(Place const& place) const
    {
        auto const found = _index.find(place.ref);
        if (found == _index.end() || _polys[found->second].connection ||
            !OnPoly(_mesh, place.ref, _mesh.MapOf(place.pos), PLACE_SLACK))
            return -1;
        return found->second;
    }

    void Switch(Node const& here, int to, std::vector<Move>& moves)
    {
        int const there = NodeAt(to, here.at, std::numeric_limits<int>::max());
        if (there < 0)
            _faults.push_back("a doorway with no node behind it");
        else
            moves.push_back({there, 0.0, !_polys[here.poly].wet && _polys[to].wet ? 1 : 0});
    }

    // The moves at one point: into the next polygon through a doorway that holds the point, onto and off a
    // connection, and the hop along it.
    void MovesAt(int node, std::vector<Move>& moves)
    {
        Node const here = _nodes[node];
        Poly const& poly = _polys[here.poly];
        if (poly.connection)
        {
            int const k = node == poly.ends[0] ? 0 : 1;
            moves.push_back({poly.ends[1 - k], Dist(poly.v[0], poly.v[1]), 0});
            if (poly.lands[k] >= 0)
                Switch(here, poly.lands[k], moves);
            return;
        }
        for (Door const& door : poly.doors)
            if (DistToSegment(here.at, door.a, door.b) <= EXACT)
                Switch(here, door.to, moves);
        for (std::array<int, 2> const& on : poly.ons)
            if (Dist(here.at, _polys[on[0]].v[on[1]]) <= EXACT)
                moves.push_back({_polys[on[0]].ends[on[1]], 0.0, !poly.wet && _polys[on[0]].wet ? 1 : 0});
    }

    void WalksFrom(int node, std::vector<XZ> const& targets, int limit, std::vector<Move>& moves)
    {
        for (XZ const& target : targets)
        {
            Walk(node, target, limit, false);
            for (Arrival const& arrival : _arrivals)
                moves.push_back({arrival.node, _length, arrival.entries});
        }
    }

    // The straight piece from a node to a point: where it arrives (_arrivals), if it does. Only nodes below the
    // limit count as arrived at.
    void Walk(int node, XZ target, int limit, bool keep)
    {
        _arrivals.clear();
        _row.clear();
        _wet.clear();
        _a = _nodes[node].at;
        _b = target;
        _length = Dist(_a, _b);
        _limit = limit;
        _keep = keep;
        if (_length <= EXACT)
            return;
        _ux = (_b.x - _a.x) / _length;
        _uz = (_b.z - _a.z) / _length;
        Step(_nodes[node].poly, 0.0, 0);
    }

    // Yards to one side of the piece's line (above 0 on the one, below on the other), and yards along it.
    double Off(XZ p) const { return _ux * (p.z - _a.z) - _uz * (p.x - _a.x); }
    double Along(XZ p) const { return _ux * (p.x - _a.x) + _uz * (p.z - _a.z); }

    // The piece is in polygon p, which it entered `at` yards from its start.
    void Step(int p, double at, int entries)
    {
        _row.push_back(p);
        int const here = NodeAt(p, _b, _limit);
        if (here >= 0)
        {
            Arrival arrival;
            arrival.node = here;
            arrival.entries = entries;
            if (_keep)
            {
                arrival.row = _row;
                arrival.wet = _wet;
            }
            _arrivals.push_back(arrival);
        }
        else if (_row.size() > _polys.size() + 8)
            _faults.push_back("a straight piece that does not end");  // it never comes back into a polygon
        else if (!_polys[p].connection)
            Leave(p, at, entries);
        _row.pop_back();
    }

    void Leave(int p, double at, int entries)
    {
        Poly const& poly = _polys[p];
        int const n = Size(poly.v);
        double off[DT_VERTS_PER_POLYGON] = {};
        for (int i = 0; i < n; ++i)
        {
            off[i] = Off(poly.v[i]);
            // a vertex ahead on the line: the piece ends there, and that vertex's own moves lead on
            if (std::fabs(off[i]) <= EXACT && Along(poly.v[i]) > at + EXACT)
                return;
        }
        for (int i = 0; i < n; ++i)
        {
            int const j = (i + 1) % n;
            // the line leaves through the edge whose first vertex lies on the one side and whose second on the
            // other: all polygons wind the same way (also those without area, whose edges lie on one line)
            if (off[i] <= EXACT || off[j] >= -EXACT)
                continue;
            XZ const va = poly.v[i];
            XZ const vb = poly.v[j];
            if (Cross(va, vb, _b) <= EXACT * Dist(va, vb))
                continue;  // the piece ends in this polygon, at no node of it
            double const cut = Along(va) + (Along(vb) - Along(va)) * off[i] / (off[i] - off[j]);
            for (Door const& door : poly.doors)
            {
                double const offA = Off(door.a);
                double const offB = Off(door.b);
                // a wall there, or the doorway's end, which is a node of its own
                if (door.edge != i || offA * offB >= 0.0 || std::fabs(offA) <= EXACT || std::fabs(offB) <= EXACT)
                    continue;
                bool const entry = !poly.wet && _polys[door.to].wet;
                if (entry && _keep)
                    _wet.push_back({cut, Size(_row)});
                Step(door.to, cut, entries + (entry ? 1 : 0));
                if (entry && _keep)
                    _wet.pop_back();
            }
        }
    }

    // Writes the chain of nodes out as an answer: the points where it turns (rule 8), the row and the entries.
    bool Trace(std::vector<int> const& chain, Place const& start, Place const& goal, double penalty, Answer& answer)
    {
        struct Raw
        {
            XZ at;
            PointKind kind;
            dtPolyRef vertexPoly;
            int vertexIndex;
            std::uint32_t firstPoly;
        };
        struct Wet
        {
            XZ at;
            std::uint32_t into;  // the index in the row of the water polygon
        };
        std::vector<Raw> raw;
        std::vector<Wet> wets;
        std::vector<dtPolyRef>& row = answer.polys;
        row.push_back(_polys[_nodes[chain.front()].poly].ref);
        raw.push_back({_nodes[chain.front()].at, PointKind::START, 0, -1, 0});
        for (std::size_t k = 0; k + 1 < chain.size(); ++k)
        {
            Node const s = _nodes[chain[k]];
            Node const t = _nodes[chain[k + 1]];
            Poly const& from = _polys[s.poly];
            Poly const& to = _polys[t.poly];
            std::uint32_t const next = static_cast<std::uint32_t>(row.size());  // the index the next polygon gets
            if (s.poly == t.poly && from.connection)
                continue;  // the hop: the steps onto and off the connection list its two ends
            if (Dist(s.at, t.at) <= EXACT)
            {
                // a step of the row at one point
                row.push_back(to.ref);
                if (!from.wet && to.wet)
                    wets.push_back({t.at, next});
                if (to.connection)
                    raw.push_back(
                        {t.at, PointKind::CONNECTION_START, to.ref, chain[k + 1] == to.ends[0] ? 0 : 1, next - 1});
                else if (from.connection)
                    raw.push_back({t.at, PointKind::CONNECTION_END, from.ref, chain[k] == from.ends[0] ? 0 : 1, next});
                else
                    raw.back().firstPoly = next;
                continue;
            }
            Walk(chain[k], t.at, std::numeric_limits<int>::max(), true);
            Arrival const* best = nullptr;
            for (Arrival const& arrival : _arrivals)
                if (arrival.node == chain[k + 1] && (!best || arrival.entries < best->entries))
                    best = &arrival;
            if (!best)
                return false;
            for (WetStep const& step : best->wet)
                wets.push_back(
                    {{_a.x + _ux * step.at, _a.z + _uz * step.at}, next - 1 + static_cast<std::uint32_t>(step.into)});
            for (std::size_t i = 1; i < best->row.size(); ++i)
                row.push_back(_polys[best->row[i]].ref);
            raw.push_back(
                {t.at, PointKind::CORNER, t.vertexPoly, t.vertexIndex, static_cast<std::uint32_t>(row.size() - 1)});
        }
        XZ const end = _mesh.MapOf(goal.pos);
        std::uint32_t const last = static_cast<std::uint32_t>(row.size() - 1);
        if (raw.back().kind == PointKind::CORNER && Dist(raw.back().at, end) <= EXACT)
            raw.back() = {end, PointKind::END, 0, -1, last};
        else
            raw.push_back({end, PointKind::END, 0, -1, last});
        // rule 8: no point where the way goes straight on
        for (std::size_t i = 1; i + 1 < raw.size();)
        {
            if (raw[i].kind == PointKind::CORNER && DistToSegment(raw[i].at, raw[i - 1].at, raw[i + 1].at) <= 1e-3)
            {
                raw.erase(raw.begin() + static_cast<std::ptrdiff_t>(i));
                i = 1;
            }
            else
                ++i;
        }

        for (Raw const& point : raw)
        {
            PathPoint made;
            made.kind = point.kind;
            made.vertexPoly = point.vertexPoly;
            made.vertexIndex = point.vertexIndex;
            made.firstPoly = point.firstPoly;
            float const* pos = point.kind == PointKind::START ? start.pos
                               : point.kind == PointKind::END ? goal.pos
                                                              : nullptr;
            dtMeshTile const* tile = nullptr;
            dtPoly const* poly = pos ? nullptr : PolyOf(*_mesh.nav, point.vertexPoly, &tile);
            if (poly && point.vertexIndex >= 0 && point.vertexIndex < poly->vertCount)
                pos = &tile->verts[poly->verts[point.vertexIndex] * 3];
            if (!pos)
                return false;  // a turn at a point that is no vertex
            std::copy(pos, pos + 3, made.pos);
            answer.points.push_back(made);
        }
        for (std::size_t i = 0; i + 1 < raw.size(); ++i)
            answer.mapLength += Dist(raw[i].at, raw[i + 1].at);
        for (Wet const& wet : wets)
        {
            WaterEntry entry;
            entry.pos[0] = _mesh.origin[0] + static_cast<float>(wet.at.x);
            entry.pos[1] = _mesh.origin[1];
            entry.pos[2] = _mesh.origin[2] + static_cast<float>(wet.at.z);
            while (entry.segment + 2 < raw.size() && raw[entry.segment + 1].firstPoly < wet.into)
                ++entry.segment;
            entry.from = row[wet.into - 1];
            entry.into = row[wet.into];
            answer.waterEntries.push_back(entry);
        }
        answer.cost = answer.mapLength + penalty * static_cast<double>(wets.size());
        answer.counters.nodesMade = chain.size();
        answer.counters.polysTouched = row.size();
        return true;
    }

    BuiltMesh const& _mesh;
    std::vector<Poly> _polys;
    std::unordered_map<dtPolyRef, int> _index;
    std::vector<Node> _nodes;
    int _base = 0;  // how many nodes are the mesh's own
    std::vector<XZ> _targets;
    std::vector<std::vector<Move>> _moves;
    std::vector<char> _known;
    std::vector<std::string> _faults;

    // the piece that is being walked
    XZ _a = {0.0, 0.0};
    XZ _b = {0.0, 0.0};
    double _length = 0.0;
    double _ux = 0.0;
    double _uz = 0.0;
    int _limit = 0;
    bool _keep = false;
    std::vector<int> _row;
    std::vector<WetStep> _wet;
    std::vector<Arrival> _arrivals;
};

// ---------------------------------------------------------------------------------------------------------------
// The meshes
// ---------------------------------------------------------------------------------------------------------------

// A room of 40 x 30 yd with a pillar from the south wall, far from the map's origin:
//
//   z=30 +--------+---+--------+
//        |   wu   |mid|   eu   |
//   z=20 +--------+---+--------+
//        |   wl   |###|   el   |
//   z=0  +--------+###+--------+
//       x=0      18   22       40
struct WallMesh
{
    std::unique_ptr<BuiltMesh> mesh;
    int wl, wu, mid, eu, el;
};

WallMesh MakeWall()
{
    MeshPlan plan("wall", 64, -8960.0f, 30.0f, 4416.0f);
    WallMesh m;
    m.wl = plan.Rect(0, 0, 18, 20);
    m.wu = plan.Rect(0, 20, 18, 30);
    m.mid = plan.Rect(18, 20, 22, 30);
    m.eu = plan.Rect(22, 20, 40, 30);
    m.el = plan.Rect(22, 0, 40, 20);
    m.mesh = plan.Build();
    return m;
}

// A field of 60 x 40 yd with a pond of 20 x 20 yd in two water polygons; cell[column][row]:
//
//   z=40 +------+----+----+------+
//        | 0,2  |1,2 |2,2 | 3,2  |
//   z=30 +------+----+----+------+
//        | 0,1  |~1,1|~2,1| 3,1  |
//   z=10 +------+----+----+------+
//        | 0,0  |1,0 |2,0 | 3,0  |
//   z=0  +------+----+----+------+
//       x=0     20   30   40     60
struct PondMesh
{
    std::unique_ptr<BuiltMesh> mesh;
    std::vector<std::vector<int>> cell;
};

PondMesh MakePond()
{
    MeshPlan plan("pond", 64, 0.0f, 0.0f, 0.0f);
    PondMesh m;
    m.cell = plan.Grid({0, 20, 30, 40, 60}, {0, 10, 30, 40}, {{1, 1}, {2, 1}});
    m.mesh = plan.Build();
    return m;
}

// A river of 20 x 100 yd between two banks, and a bridge of 8 yd over it whose deck rises to 2 yd in the middle. The
// water runs on under the deck (u, between the piers at x = 25 and x = 35): deck and water lie over each other.
//
//   z=100 +------+--+------+--+------+
//         |      |  |      |  |      |
//         |  w3  |n1|  n2  |n3|  e3  |
//   z=34  +------+--+------+--+------+
//         |  w2  [ d1 (u) d2  ]  e2  |      d1 x 20..30, d2 x 30..40, u x 25..35
//   z=26  +------+--+------+--+------+
//         |  w1  |s1|  s2  |s3|  e1  |
//   z=0   +------+--+------+--+------+
//        x=0     20 25     35 40     60
struct RiverMesh
{
    std::unique_ptr<BuiltMesh> mesh;
    int w1, w2, w3, e1, e2, e3, n1, n2, n3, s1, s2, s3, u, d1, d2;
};

RiverMesh MakeRiver()
{
    MeshPlan plan("river", 128, 1024.0f, 10.0f, -2048.0f);
    RiverMesh m;
    m.w1 = plan.Rect(0, 0, 20, 26);
    m.w2 = plan.Rect(0, 26, 20, 34);
    m.w3 = plan.Rect(0, 34, 20, 100);
    m.e1 = plan.Rect(40, 0, 60, 26);
    m.e2 = plan.Rect(40, 26, 60, 34);
    m.e3 = plan.Rect(40, 34, 60, 100);
    m.n1 = plan.Rect(20, 34, 25, 100, 0, WATER);
    m.n2 = plan.Rect(25, 34, 35, 100, 0, WATER);
    m.n3 = plan.Rect(35, 34, 40, 100, 0, WATER);
    m.s1 = plan.Rect(20, 0, 25, 26, 0, WATER);
    m.s2 = plan.Rect(25, 0, 35, 26, 0, WATER);
    m.s3 = plan.Rect(35, 0, 40, 26, 0, WATER);
    m.u = plan.Rect(25, 26, 35, 34, 0, WATER);
    m.d1 = plan.Poly({{20, 26, 0}, {20, 34, 0}, {30, 34, 2}, {30, 26, 2}});
    m.d2 = plan.Poly({{30, 26, 2}, {30, 34, 2}, {40, 34, 0}, {40, 26, 0}});
    m.mesh = plan.Build();
    return m;
}

// A field of 90 x 40 yd with three ponds that reach the south wall, the north wall and the south wall again;
// cell[column][row], columns at x = 0, 20, 30, 40, 50, 60, 70, 90 and rows at z = 0, 15, 25, 40:
//
//   z=40 +----+--+--+~~+--+--+----+
//        |    |  |  |~~|  |  |    |
//   z=25 +    +~~+  +~~+  +~~+    +
//   z=15 +    +~~+  +--+  +~~+    +
//        |    |~~|  |  |  |~~|    |
//   z=0  +----+~~+--+--+--+~~+----+
//       x=0  20 30 40 50 60 70   90
struct MarshMesh
{
    std::unique_ptr<BuiltMesh> mesh;
    std::vector<std::vector<int>> cell;
};

MarshMesh MakeMarsh()
{
    MeshPlan plan("marsh", 128, 0.0f, 0.0f, 0.0f);
    MarshMesh m;
    m.cell =
        plan.Grid({0, 20, 30, 40, 50, 60, 70, 90}, {0, 15, 25, 40}, {{1, 0}, {1, 1}, {3, 1}, {3, 2}, {5, 0}, {5, 1}});
    m.mesh = plan.Build();
    return m;
}

// For the water rules: a field of 90 x 80 yd with four ponds that reach from the south wall up to z = 70, and a dry
// lane north of them; columns every 10 yd, rows at z = 0, 70, 80. Straight across is 4 entries, round the ponds none.
//
//   z=80 +--+--+--+--+--+--+--+--+--+
//   z=70 +--+~~+--+~~+--+~~+--+~~+--+
//        |  |~~|  |~~|  |~~|  |~~|  |
//   z=0  +--+~~+--+~~+--+~~+--+~~+--+
//       x=0 10 20 30 40 50 60 70 80 90
MarshMesh MakeStrips()
{
    MeshPlan plan("strips", 128, 0.0f, 0.0f, 0.0f);
    MarshMesh m;
    m.cell = plan.Grid({0, 10, 20, 30, 40, 50, 60, 70, 80, 90}, {0, 70, 80}, {{1, 0}, {3, 0}, {5, 0}, {7, 0}});
    m.mesh = plan.Build();
    return m;
}

// For the water rules: a pond like a horseshoe, its two arms 10 yd apart with dry land between them, dry land south
// of it and north of it; the land north of it is reached through the water only. Columns at x = 0, 10, 20, 30 and
// rows at z = 0, 30, 40, 50, 60.
//
//   z=60 +--+--+--+
//   z=50 +~~+~~+~~+
//   z=40 +~~+--+~~+
//   z=30 +--+--+--+
//        |  |  |  |
//   z=0  +--+--+--+
//       x=0 10 20 30
MarshMesh MakeHorseshoe()
{
    MeshPlan plan("horseshoe", 128, 0.0f, 0.0f, 0.0f);
    MarshMesh m;
    m.cell = plan.Grid({0, 10, 20, 30}, {0, 30, 40, 50, 60}, {{0, 1}, {0, 2}, {1, 2}, {2, 2}, {2, 1}});
    m.mesh = plan.Build();
    return m;
}

// A pond that runs out to the west in a point at (30, 20), with five dry polygons round the point: a way round it comes
// to the point in one of them and leaves it in another, up to four steps on. With `spit` land and water change over: a
// spit of land in a lake.
//
//   z=40 +-------------------+
//        | \      p3      /  |  p4
//        |   \          / ~~~+ z=30
//        | p2  >  (30,20) ~w~|
//        |   /          \ ~~~+ z=10
//        | /      p1      \  |  p0
//   z=0  +-------------------+
//       x=0                  60
struct TipMesh
{
    std::unique_ptr<BuiltMesh> mesh;
    int p[5];
    int w;
};

TipMesh MakeTip(bool spit)
{
    MeshPlan plan(spit ? "spit" : "tip", 64, 0.0f, 0.0f, 0.0f);
    unsigned char const land = spit ? WATER : GROUND;
    TipMesh m;
    m.p[0] = plan.Poly({{30, 20, 0}, {60, 10, 0}, {60, 0, 0}}, land);
    m.p[1] = plan.Poly({{30, 20, 0}, {60, 0, 0}, {0, 0, 0}}, land);
    m.p[2] = plan.Poly({{30, 20, 0}, {0, 0, 0}, {0, 40, 0}}, land);
    m.p[3] = plan.Poly({{30, 20, 0}, {0, 40, 0}, {60, 40, 0}}, land);
    m.p[4] = plan.Poly({{30, 20, 0}, {60, 40, 0}, {60, 30, 0}}, land);
    m.w = plan.Poly({{30, 20, 0}, {60, 30, 0}, {60, 10, 0}}, spit ? GROUND : WATER);
    m.mesh = plan.Build();
    return m;
}

// Two floors of the wall mesh's plan, one at h = 0 and one at h = 10 right over it, joined at their east side: the
// landing a, the ramp r1 up to the turn t (h = 5), the ramp r2 back up to b, and a2 beside b (both h = 10). a2 lies
// over a. Every corner of the room is there twice on the map.
//
//   z=50          +----------+
//                 |    t     |
//   z=40          +----+-----+
//                 | r1 | r2  |         r1 rises to the north, r2 to the south; a wall between them
//   z=30 +--...---+    |     |
//   z=20 +--...---+----+-----+
//        |  room  |a/a2|  b  |         a at h = 0; a2 and b at h = 10
//   z=0  +--...---+----+-----+
//       x=0       40   50    60
struct FloorsMesh
{
    std::unique_ptr<BuiltMesh> mesh;
    int lwl, lwu, lmid, leu, lel, uwl, uwu, umid, ueu, uel, a, r1, t, r2, b, a2;
    int drop;  // a connection straight down from the upper west room into the lower, at (6, 10)
};

FloorsMesh MakeFloors()
{
    MeshPlan plan("floors", 64, 0.0f, 0.0f, 0.0f);
    FloorsMesh m;
    m.lwl = plan.Rect(0, 0, 18, 20);
    m.lwu = plan.Rect(0, 20, 18, 30);
    m.lmid = plan.Rect(18, 20, 22, 30);
    m.leu = plan.Rect(22, 20, 40, 30);
    m.lel = plan.Rect(22, 0, 40, 20);
    m.uwl = plan.Rect(0, 0, 18, 20, 10);
    m.uwu = plan.Rect(0, 20, 18, 30, 10);
    m.umid = plan.Rect(18, 20, 22, 30, 10);
    m.ueu = plan.Rect(22, 20, 40, 30, 10);
    m.uel = plan.Rect(22, 0, 40, 20, 10);
    m.a = plan.Rect(40, 0, 50, 20);
    m.r1 = plan.Poly({{40, 20, 0}, {40, 40, 5}, {50, 40, 5}, {50, 20, 0}});
    m.t = plan.Poly({{40, 40, 5}, {40, 50, 5}, {60, 50, 5}, {60, 40, 5}, {50, 40, 5}});
    m.r2 = plan.Poly({{50, 20, 10}, {50, 40, 5}, {60, 40, 5}, {60, 20, 10}});
    m.b = plan.Rect(50, 0, 60, 20, 10);
    m.a2 = plan.Rect(40, 0, 50, 20, 10);
    m.drop = plan.Con({6, 10, 10}, {6, 10, 0}, false);
    m.mesh = plan.Build();
    return m;
}

// Three tiles of 64 yd: (0, 0) with a and h, (1, 0) with b and c, (0, 1) with k and k2. On the border x = 64 the edge
// of a (z 0..40) meets b (z 10..30) and c (z 30..50): two doorways that each cover part of an edge. The vertices
// (64, 10) and (64, 30) are tile (1, 0)'s only and lie inside a's edge; (64, 40) is a's only and lies inside c's edge.
// On the border z = 64, h meets k vertex on vertex, and k2 faces nothing.
//
//   z=80        +----+--+
//               | k  |k2|
//   z=64        +----+--+ - - - - - - - -
//               | h  |
//   z=50        |    |      +---------+
//   z=40        +----+------+    c    |
//   z=30        |           +---------+
//               |     a     |    b    |
//   z=10        |           +---------+
//   z=0         +-----------+
//              x=34  50 60  64        94
struct TilesMesh
{
    std::unique_ptr<BuiltMesh> mesh;
    int a, h, b, c, k, k2;
};

TilesMesh MakeTiles()
{
    MeshPlan plan("tiles", 64, 0.0f, 0.0f, 0.0f);
    TilesMesh m;
    m.a = plan.Poly({{34, 0, 0}, {34, 40, 0}, {50, 40, 0}, {64, 40, 0}, {64, 0, 0}});
    m.h = plan.Rect(34, 40, 50, 64);
    m.b = plan.Rect(64, 10, 94, 30);
    m.c = plan.Rect(64, 30, 94, 50);
    m.k = plan.Rect(34, 64, 50, 80);
    m.k2 = plan.Rect(50, 64, 60, 80);
    m.mesh = plan.Build();
    return m;
}

// Two tiles whose shared corner does not lie at one place: the east tile is built a rounding step (dx, dz) off its
// place, as two real tiles may be whose border vertices were worked out apart. Detour links edges that lie up to
// 0.01 yd apart, so a and b are linked; the corner at (32, 16) is two vertices, a's and the one b and b2 share.
//
//   z=32                +-----------+
//                       | b2      / |
//   z=16  +-------------+      /    |
//         |      a      |   /    b  |
//   z=0   +-------------+-----------+
//        x=16           32          48
constexpr float TWIN_STEP = 0.0005f;  // yards

struct TwinsMesh
{
    std::unique_ptr<BuiltMesh> mesh;
    int a, b, b2;
};

TwinsMesh MakeTwins(std::string name, float dx, float dz)
{
    MeshPlan plan(std::move(name), 32, 0.0f, 0.0f, 0.0f);
    TwinsMesh m;
    m.a = plan.Rect(16, 0, 32, 16);
    m.b = plan.Poly({{32, 0, 0}, {32, 16, 0}, {48, 32, 0}, {48, 0, 0}});
    m.b2 = plan.Poly({{32, 16, 0}, {32, 32, 0}, {48, 32, 0}});
    plan.Nudge(1, 0, dx, dz);
    m.mesh = plan.Build();
    return m;
}

// The same corner with floor round it in both tiles, but for a spike of wall inside the east tile between b2 and the
// south: the way from b2 to the south goes round the corner through a2 and a, and its row crosses the border twice
// in place. `split` cuts the south into s1 and s2 by a line from the corner to (40, 0): a doorway inside the east
// tile that ends at the east tile's vertex.
//
//   z=32  +-------------+-----------+
//         |      a2     | b2     /
//   z=16  +-------------+     /
//         |      a      | s1 \  s2 \
//   z=0   +-------------+-----+-----+
//        x=16           32    40    48
struct RingMesh
{
    std::unique_ptr<BuiltMesh> mesh;
    int a, a2, b2, s1, s2;
    bool split;
};

RingMesh MakeRing(std::string name, float dx, float dz, bool split)
{
    MeshPlan plan(std::move(name), 32, 0.0f, 0.0f, 0.0f);
    RingMesh m;
    m.split = split;
    m.a = plan.Rect(16, 0, 32, 16);
    m.a2 = plan.Rect(16, 16, 32, 32);
    m.b2 = plan.Poly({{32, 16, 0}, {32, 32, 0}, {48, 32, 0}});
    if (split)
    {
        m.s1 = plan.Poly({{32, 0, 0}, {32, 16, 0}, {40, 0, 0}});
        m.s2 = plan.Poly({{32, 16, 0}, {48, 0, 0}, {40, 0, 0}});
    }
    else
        m.s1 = m.s2 = plan.Poly({{32, 0, 0}, {32, 16, 0}, {48, 0, 0}});
    plan.Nudge(1, 0, dx, dz);
    m.mesh = plan.Build();
    return m;
}

// A seam that goes on along a border in a straight line (Kharanos, PA149): the end polygon e is reached only through
// the edge (0, 4)-(6, 4) of the thin polygon t, and t's next edge (6, 4)-(10, 4), a wall with nothing beyond it, goes
// on along the same line. The way from s round t's corner (10, 4) follows the line to (6, 4) and turns into e. The
// corner is moved `steps` floats along z after the build (towards the hole for steps > 0), as a mesher's rounding
// leaves a vertex beside the line it was meant on; the origin is Kharanos' size, where a float step is 0.00049 yd.
// `mirrored` draws the plan the other way round in x, so the way turns to the other hand.
//
//   z=10  +------------+                 +----------+
//         |   e    /     (nothing)       |          |
//   z=4   +------+.....................+   s      |
//         |      t         ...........  |          |
//   z=0                               +--+----------+
//        x=0     6                    10            20
struct SeamMesh
{
    std::unique_ptr<BuiltMesh> mesh;
    int s, t, e;
    bool mirrored;
    int steps;
};

SeamMesh MakeSeam(std::string name, bool mirrored, int steps)
{
    MeshPlan plan(std::move(name), 32, -5632.0f, 400.0f, -5632.0f);
    auto const x = [mirrored](int at) { return mirrored ? 20 - at : at; };
    SeamMesh m;
    m.mirrored = mirrored;
    m.steps = steps;
    m.s = plan.Poly({{x(10), 0, 0}, {x(10), 4, 0}, {x(10), 10, 0}, {x(20), 10, 0}, {x(20), 0, 0}});
    m.t = plan.Poly({{x(0), 4, 0}, {x(6), 4, 0}, {x(10), 4, 0}, {x(10), 0, 0}});
    m.e = plan.Poly({{x(0), 4, 0}, {x(6), 4, 0}, {x(0), 10, 0}});
    m.mesh = plan.Build();
    if (!m.mesh)
        return m;
    float const cornerX = m.mesh->origin[0] + static_cast<float>(x(10));
    float const cornerZ = m.mesh->origin[2] + 4.0f;
    dtNavMesh const& nav = *m.mesh->nav;
    for (int i = 0; i < nav.getMaxTiles(); ++i)
    {
        dtMeshTile const* tile = nav.getTile(i);
        if (!tile || !tile->header)
            continue;
        for (int v = 0; v < tile->header->vertCount; ++v)
        {
            float* at = &tile->verts[v * 3];
            if (at[0] != cornerX || at[2] != cornerZ)
                continue;
            for (int k = 0; k < std::abs(steps); ++k)
                at[2] = std::nextafter(at[2], steps > 0 ? 1e9f : -1e9f);
        }
    }
    return m;
}

// A side bent by rounding (PA149, random mesh 9 of seed 20261129): the long polygon p is entered from s over its
// side x=12 and left into e through the doorway (12, 4)-(12, 6) of the same side; between them a hole. The way from s
// turns round p's corner (12, 14), runs down the side to (12, 6) and turns into e. After the build the vertices
// (12, 6) and (12, 14) move `steps` floats in x and (12, 4) as many the other way, as a mesher's rounding leaves
// straight vertices: for steps > 0 the side bends into p by a hair at (12, 6), and the corner (12, 14), 8 yd up the
// side, lies 4 steps x 8 yd / 2 yd = 16 float steps beside the doorway's line, outside it, much further than a float
// or two. The origin is Kharanos' size, where a float step is 0.00049 yd.
//
//   z=19  +-----+--------------+
//         |  s  |              |
//   z=14  +-----+              |
//          hole |      p       |
//   z=6   +-----+              |
//         |  e  |              |
//   z=4   |     +--------------+
//   z=2   +-----+
//        x=8    12             20
struct BendMesh
{
    std::unique_ptr<BuiltMesh> mesh;
    int s, p, e;
    int steps;
};

BendMesh MakeBend(std::string name, int steps)
{
    MeshPlan plan(std::move(name), 32, -5632.0f, 400.0f, -5632.0f);
    BendMesh m;
    m.steps = steps;
    m.e = plan.Poly({{8, 2, 0}, {8, 6, 0}, {12, 6, 0}, {12, 4, 0}, {12, 2, 0}});
    m.s = plan.Poly({{8, 14, 0}, {8, 19, 0}, {12, 19, 0}, {12, 14, 0}});
    m.p = plan.Poly({{12, 4, 0}, {12, 6, 0}, {12, 14, 0}, {12, 19, 0}, {20, 19, 0}, {20, 4, 0}});
    m.mesh = plan.Build();
    if (!m.mesh)
        return m;
    float const sideX = m.mesh->origin[0] + 12.0f;
    dtNavMesh const& nav = *m.mesh->nav;
    for (int i = 0; i < nav.getMaxTiles(); ++i)
    {
        dtMeshTile const* tile = nav.getTile(i);
        if (!tile || !tile->header)
            continue;
        for (int v = 0; v < tile->header->vertCount; ++v)
        {
            float* at = &tile->verts[v * 3];
            float const z = at[2] - m.mesh->origin[2];
            if (at[0] != sideX || (z != 4.0f && z != 6.0f && z != 14.0f))
                continue;
            bool const up = (steps > 0) == (z != 4.0f);
            for (int k = 0; k < std::abs(steps); ++k)
                at[0] = std::nextafter(at[0], up ? 1e9f : -1e9f);
        }
    }
    return m;
}

// A ramp that winds round one vertex (PA.44: the spiral fans of map 571): five triangles round v (10, 10), each a
// quarter turn on from the one before and higher at its outer corners, so p5 lies over p1 and the fan spans 450 deg.
// The way from p1 to p5 goes round v through p2, p3 and p4 and bends there by more than a half turn.
//
//   z=20        N        N: (10, 20), at h 1 in p1 and p2, at h 5 in p5
//             / | \      E: (20, 10), at h 0 in p1, at h 4 in p4 and p5
//   z=10    W---v---E    p1 (v, E, N) north-east, p2 north-west, p3 south-west, p4 south-east,
//             \ | /      p5 (v, E, N) over p1
//   z=0         S
//      x=0     10   20
struct SpiralMesh
{
    std::unique_ptr<BuiltMesh> mesh;
    int p1, p2, p3, p4, p5;
};

SpiralMesh MakeSpiral()
{
    MeshPlan plan("spiral", 32, 0.0f, 0.0f, 0.0f);
    SpiralMesh m;
    m.p1 = plan.Poly({{10, 10, 0}, {20, 10, 0}, {10, 20, 1}});
    m.p2 = plan.Poly({{10, 10, 0}, {10, 20, 1}, {0, 10, 2}});
    m.p3 = plan.Poly({{10, 10, 0}, {0, 10, 2}, {10, 0, 3}});
    m.p4 = plan.Poly({{10, 10, 0}, {10, 0, 3}, {20, 10, 4}});
    m.p5 = plan.Poly({{10, 10, 0}, {20, 10, 4}, {10, 20, 5}});
    m.mesh = plan.Build();
    return m;
}

// A doorway seen edge-on from close by (PA.44: a no-way pair of map 571): the sliver s lies between the wall line
// z = 20 and the doorway (0, 21)-(300, 20), which meets that line at (300, 20) at a slope of 1/300. The way from c
// turns at r (301, 20), a yard on along the line and 0.0033 yd beside the doorway's line, and goes on through b into s.
//
//   z=30   +------------------------------------+------+
//          |                  b                 |      |
//   z=21   +  .   .   .   .   .   .   .   .     |  c   |
//          |        s                       .  .|      |
//   z=20   +---------------------------------+--r      |
//                                                |      |
//   z=10                                         +------+
//         x=0                               300 301    320
struct EdgeOnMesh
{
    std::unique_ptr<BuiltMesh> mesh;
    int s, b, c;
};

EdgeOnMesh MakeEdgeOn()
{
    MeshPlan plan("edge-on", 512, 0.0f, 0.0f, 0.0f);
    EdgeOnMesh m;
    m.s = plan.Poly({{0, 20, 0}, {300, 20, 0}, {0, 21, 0}});
    m.b = plan.Poly({{0, 21, 0}, {300, 20, 0}, {301, 20, 0}, {301, 30, 0}, {0, 30, 0}});
    m.c = plan.Poly({{301, 10, 0}, {301, 20, 0}, {301, 30, 0}, {320, 30, 0}, {320, 10, 0}});
    m.mesh = plan.Build();
    return m;
}

// A wall that bends into the floor by less than ON_LINE (pathing-2 PB48a, a wall beside a dungeon's stairs). It runs
// up from a (0, 10) to its corner c (299, 40), a hair less steeply on past d (309, 41), where it is straight and a
// doorway ends, to its end e (359, 46). The line from a through c passes d by 0.0033 yd, so the search takes the
// doorway at d as seen whole from a, d with it. The line from a through d passes e by 0.0161 yd: from a the wall's end
// is hidden, from c it is not. So the one cheapest way to g turns at c and at e. The other way goes round the hole h.
//
//   z=80  +-----------------------+------+--------------+-----------+--------------+
//         |                       |      |              |           |      t1      |
//   z=60  |                       |      |              |     f     +-----+--------+
//         |          s            |  d1  |      d2      |           |     |        |
//   z=46  |                       |      |              e           |  h  |   t2   |
//   z=41  |                       |      d              |           |     |        |
//   z=40  |                       c      (wall c-d-e)   |           |     |        |
//   z=30  |     (wall a-c)               +              |         . +-----+        |
//   z=20  |                              +--------------+-----------+-----+--------+
//   z=10  a                             320     g          w           u
//        x=0                     299    309            359         390   400      420
struct HiddenEndMesh
{
    std::unique_ptr<BuiltMesh> mesh;
    int s, d1, d2, f, g, t1, t2, u, w;
};

HiddenEndMesh MakeHiddenEnd()
{
    MeshPlan plan("hidden end", 512, 0.0f, 0.0f, 0.0f);
    HiddenEndMesh m;
    m.s = plan.Poly({{0, 10, 0}, {0, 80, 0}, {299, 80, 0}, {299, 40, 0}});
    m.d1 = plan.Poly({{299, 40, 0}, {299, 80, 0}, {309, 80, 0}, {309, 41, 0}});
    m.d2 = plan.Poly({{309, 41, 0}, {309, 80, 0}, {359, 80, 0}, {359, 46, 0}});
    m.f = plan.Poly({{359, 20, 0}, {359, 46, 0}, {359, 80, 0}, {390, 80, 0}, {390, 60, 0}, {390, 30, 0}});
    m.g = plan.Poly({{320, 20, 0}, {320, 30, 0}, {359, 46, 0}, {359, 20, 0}});
    m.t1 = plan.Poly({{390, 60, 0}, {390, 80, 0}, {420, 80, 0}, {420, 60, 0}, {400, 60, 0}});
    m.t2 = plan.Poly({{400, 20, 0}, {400, 30, 0}, {400, 60, 0}, {420, 60, 0}, {420, 20, 0}});
    m.u = plan.Poly({{390, 20, 0}, {390, 30, 0}, {400, 30, 0}, {400, 20, 0}});
    m.w = plan.Poly({{359, 20, 0}, {390, 30, 0}, {390, 20, 0}});
    m.mesh = plan.Build();
    return m;
}

constexpr int BENT_LINE = 24;

// Moves the mesh's vertices on the line z = BENT_LINE off it: those at xs[i] by off[i] yards.
void BendLine(BuiltMesh const& mesh, std::vector<int> const& xs, std::vector<double> const& off)
{
    dtNavMesh const& nav = *mesh.nav;
    for (int t = 0; t < nav.getMaxTiles(); ++t)
    {
        dtMeshTile const* tile = nav.getTile(t);
        if (!tile || !tile->header)
            continue;
        for (int v = 0; v < tile->header->vertCount; ++v)
        {
            float* at = &tile->verts[v * 3];
            if (at[2] != mesh.origin[2] + static_cast<float>(BENT_LINE))
                continue;
            auto const x = std::find(xs.begin(), xs.end(), static_cast<int>(at[0] - mesh.origin[0]));
            if (x != xs.end())
                at[2] = static_cast<float>(at[2] + off[static_cast<std::size_t>(x - xs.begin())]);
        }
    }
}

// Two walls of MakeBent's kind, a few thousandths of a yard off the line z = 24, where the end taken by ON_LINE is a
// corner of its own (pathing-2 PB48b). Below the line lie three cells, above it the second and the third:
//
//   z=40          +------+-------------+
//                 |  u1  |     u2      |     `hand`: xs 8, 9, 13, 118, d2 is water. From a (8, 24) the line to v2
//                 passes
//   z=24  a-------v1-----v2------------b     v1 by 0.0005 yd above it, and v2 lies on the other hand of the wedge: from
//         |  d0   |  d1  |     d2      |     v2 the way to b in u2 bends back to the left.
//   z=8   +-------+------+-------------+     `ring`: xs 13, 37, 40, 89, u2 is water. The way from a to b in u2 bends at
//                                            v2, round which floor goes on; it saves no entry there.
struct BentPairMesh
{
    std::unique_ptr<BuiltMesh> mesh;
    int d0, d1, d2, u1, u2;
};

BentPairMesh MakeBentPair(std::string name, std::vector<int> const& xs, std::vector<double> const& off, bool wetAbove)
{
    MeshPlan plan(std::move(name), 512, 0.0f, 0.0f, 0.0f);
    BentPairMesh m;
    m.d0 = plan.Rect(xs[0], 8, xs[1], BENT_LINE);
    m.d1 = plan.Rect(xs[1], 8, xs[2], BENT_LINE);
    m.d2 = plan.Rect(xs[2], 8, xs[3], BENT_LINE, 0, wetAbove ? GROUND : WATER);
    m.u1 = plan.Rect(xs[1], BENT_LINE, xs[2], 40);
    m.u2 = plan.Rect(xs[2], BENT_LINE, xs[3], 40, 0, wetAbove ? WATER : GROUND);
    m.mesh = plan.Build();
    if (m.mesh)
        BendLine(*m.mesh, xs, off);
    return m;
}

// A field with a block the bots' filter leaves out (magma and steep ground), a strip of slime that parts the field
// from the land j1/j2, and an island:
//
//   z=30 +------+--+--+------+-+----+
//        |  fwu |fa|fb|  feu |S| j2 |
//   z=20 +------+--+--+------+-+----+      +----+
//        |  fwl |MA|ST|  fel |S| j1 |      |isle|  z 0..10
//   z=0  +------+--+--+------+-+----+      +----+
//       x=0     25 30 35     60 64  74     90   100
struct MagmaMesh
{
    std::unique_ptr<BuiltMesh> mesh;
    int fwl, fwu, fa, fb, fel, feu, magma, steep, slime1, slime2, j1, j2, isle;
};

MagmaMesh MakeMagma()
{
    MeshPlan plan("magma", 128, 0.0f, 0.0f, 0.0f);
    MagmaMesh m;
    m.fwl = plan.Rect(0, 0, 25, 20);
    m.fwu = plan.Rect(0, 20, 25, 30);
    m.magma = plan.Rect(25, 0, 30, 20, 0, MAGMA);
    m.steep = plan.Rect(30, 0, 35, 20, 0, STEEP);
    m.fa = plan.Rect(25, 20, 30, 30);
    m.fb = plan.Rect(30, 20, 35, 30);
    m.fel = plan.Rect(35, 0, 60, 20);
    m.feu = plan.Rect(35, 20, 60, 30);
    m.slime1 = plan.Rect(60, 0, 64, 20, 0, SLIME);
    m.slime2 = plan.Rect(60, 20, 64, 30, 0, SLIME);
    m.j1 = plan.Rect(64, 0, 74, 20);
    m.j2 = plan.Rect(64, 20, 74, 30);
    m.isle = plan.Rect(90, 0, 100, 10);
    m.mesh = plan.Build();
    return m;
}

// Polygons that touch in a vertex only. p and q meet at (30, 20) with a wall on either side; the way from one to the
// other leads round through c1 and c2. x and y meet at (70, 10) between two magma polygons and have no other way.
// sa and sb are joined only through sv, a polygon without area on their shared line x = 10 (z 60..70).
//
//   z=50 +--+---------------+
//        |  |      c2       |
//   z=40 |  +-------+-------+
//        |c1        |   q   |              z=20      +----+----+
//   z=20 |  +-------+-------+                        | MA | y  |
//        |  |   p   |                      z=10      +----+----+
//   z=0  +--+-------+                                | x  | MA |
//       x=0 10      30      50             z=0       +----+----+
//                                                   x=60  70   80
struct ContactsMesh
{
    std::unique_ptr<BuiltMesh> mesh;
    int p, q, c1, c2, x, y, mx1, mx2, sa, sv, sb;
};

ContactsMesh MakeContacts()
{
    MeshPlan plan("contacts", 128, 0.0f, 0.0f, 0.0f);
    ContactsMesh m;
    m.p = plan.Rect(10, 0, 30, 20);
    m.q = plan.Rect(30, 20, 50, 40);
    m.c1 = plan.Poly({{0, 0, 0}, {0, 50, 0}, {10, 50, 0}, {10, 40, 0}, {10, 20, 0}, {10, 0, 0}});
    m.c2 = plan.Poly({{10, 40, 0}, {10, 50, 0}, {50, 50, 0}, {50, 40, 0}, {30, 40, 0}});
    m.x = plan.Rect(60, 0, 70, 10);
    m.y = plan.Rect(70, 10, 80, 20);
    m.mx1 = plan.Rect(60, 10, 70, 20, 0, MAGMA);
    m.mx2 = plan.Rect(70, 0, 80, 10, 0, MAGMA);
    m.sa = plan.Rect(0, 60, 10, 70);
    m.sv = plan.Poly({{10, 60, 0}, {10, 70, 0}, {10, 65, 0}});
    m.sb = plan.Poly({{10, 60, 0}, {10, 65, 0}, {10, 70, 0}, {20, 70, 0}, {20, 60, 0}});
    m.mesh = plan.Build();
    return m;
}

// A step between two floors whose riser has a vertex inside it: low (h = 0) south of z = 10, high (h = 2) north of
// it, and the riser between them on the line z = 10 cut into four triangles without area round c = (10, 10, 1). The
// triangles go once round c, each linked to the next, and on the map all four lie on one line through c: a straight
// piece that passes them may come back into one it has crossed (the navmesh's risers and fronts, cut into tile
// polygons, hold such vertices).
//
//   z=20 +---------+---------+
//        |       high        |
//   z=10 +=========c=========+   riser: bottom (0..20, h 0) | right (20) | top (20..0, h 2) | left (0), round c
//        |        low        |
//   z=0  +---------+---------+
//       x=0       10        20
struct RiserMesh
{
    std::unique_ptr<BuiltMesh> mesh;
    int low, high, bottom, right, top, left;
};

RiserMesh MakeRiser()
{
    MeshPlan plan("riser", 64, 0.0f, 0.0f, 0.0f);
    RiserMesh m;
    // Both floors reach on to x = 30, where their edges on z = 10 are a cliff of 2 yd: a way along z = 10 runs
    // along the riser's pieces on the map and on past them.
    m.low = plan.Poly({{0, 0, 0}, {0, 10, 0}, {20, 10, 0}, {30, 10, 0}, {30, 0, 0}});
    m.high = plan.Poly({{0, 10, 2}, {0, 20, 2}, {30, 20, 2}, {30, 10, 2}, {20, 10, 2}});
    // Pieces without area: the builder cannot turn them, so each names its shared edges against its neighbour's.
    m.bottom = plan.Poly({{20, 10, 0}, {0, 10, 0}, {10, 10, 1}});
    m.right = plan.Poly({{20, 10, 0}, {10, 10, 1}, {20, 10, 2}});
    m.top = plan.Poly({{0, 10, 2}, {20, 10, 2}, {10, 10, 1}});
    m.left = plan.Poly({{10, 10, 1}, {0, 10, 0}, {0, 10, 2}});
    m.mesh = plan.Build();
    return m;
}

// A flight of stairs: FLIGHT_STEPS + 1 floors of 20 by 10 yd, each 2 yd above the one before, and between every two
// a riser without area on their shared line, cut into four pieces round a vertex inside it as the riser above. Every
// corner of a riser is a place to turn, in several runs of polygons, and each of them sees the floors above: the
// search once crossed the flight from every one of them (12,786 nodes on the way to the island, which grew with the
// square of the steps). An island apart from it.
constexpr int FLIGHT_STEPS = 16;

struct FlightMesh
{
    std::unique_ptr<BuiltMesh> mesh;
    int low = -1;
    int top = -1;
    int isle = -1;
};

FlightMesh MakeFlight()
{
    MeshPlan plan("flight", 256, 0.0f, 0.0f, 0.0f);
    FlightMesh m;
    for (int i = 0; i <= FLIGHT_STEPS; ++i)
    {
        m.top = plan.Rect(0, 10 * i, 20, 10 * i + 10, 2 * i);
        m.low = i ? m.low : m.top;
    }
    for (int i = 0; i < FLIGHT_STEPS; ++i)
    {
        int const z = 10 * i + 10;
        int const h = 2 * i;
        plan.Poly({{20, z, h}, {0, z, h}, {10, z, h + 1}});
        plan.Poly({{20, z, h}, {10, z, h + 1}, {20, z, h + 2}});
        plan.Poly({{0, z, h + 2}, {20, z, h + 2}, {10, z, h + 1}});
        plan.Poly({{10, z, h + 1}, {0, z, h}, {0, z, h + 2}});
    }
    m.isle = plan.Rect(100, 0, 104, 4);
    m.mesh = plan.Build();
    return m;
}

// A ledge of 6 yd: up (h = 6) on the west, low (h = 0) on the east, a ramp rp between their north ends. The
// connection jump leads one way from up to low, the connection drop one way from low into the pit, which has no way
// out. An island beside it all.
//
//   z=30 +--------+----+--------+
//        |   n1   | rp |   n2   |
//   z=20 +--------+----+--------+
//        |   up   |    |  low   |   +-----+        +-----+
//        |      o-+----+>o    o-+---+>o   |        |isle |      o-->o  jump (19,5)->(31,5), drop (49,5)->(61,5)
//   z=0  +--------+    +--------+   +-----+ z=10   +-----+
//       x=0       20   30       50  60    70       90    100
struct LedgeMesh
{
    std::unique_ptr<BuiltMesh> mesh;
    int up, n1, rp, n2, low, pit, isle, jump, drop;
};

LedgeMesh MakeLedge()
{
    MeshPlan plan("ledge", 128, -512.0f, 100.0f, 256.0f);
    LedgeMesh m;
    m.up = plan.Rect(0, 0, 20, 20, 6);
    m.n1 = plan.Rect(0, 20, 20, 30, 6);
    m.rp = plan.Poly({{20, 20, 6}, {20, 30, 6}, {30, 30, 0}, {30, 20, 0}});
    m.n2 = plan.Rect(30, 20, 50, 30);
    m.low = plan.Rect(30, 0, 50, 20);
    m.pit = plan.Rect(60, 0, 70, 10);
    m.isle = plan.Rect(90, 0, 100, 10);
    m.jump = plan.Con({19, 5, 6}, {31, 5, 0}, false);
    m.drop = plan.Con({49, 5, 0}, {61, 5, 0}, false);
    m.mesh = plan.Build();
    return m;
}

// Three floors 6 yd over each other, a drop from each to the next, and an island. No link leads up:
//     top (0..10, h 12) --(9,5)->(21,5)--> mid (20..30, h 6) --(29,5)->(41,5)--> low (40..50, h 0)     isle (60..70)
struct DropsMesh
{
    std::unique_ptr<BuiltMesh> mesh;
    int top, mid, low, isle;
};

DropsMesh MakeDrops()
{
    MeshPlan plan("drops", 128, -512.0f, 100.0f, 256.0f);
    DropsMesh m;
    m.top = plan.Rect(0, 0, 10, 10, 12);
    m.mid = plan.Rect(20, 0, 30, 10, 6);
    m.low = plan.Rect(40, 0, 50, 10);
    m.isle = plan.Rect(60, 0, 70, 10);
    plan.Con({9, 5, 12}, {21, 5, 6}, false);
    plan.Con({29, 5, 6}, {41, 5, 0}, false);
    m.mesh = plan.Build();
    return m;
}

// Two floors a and b (x 20..30 and 40..50, h 6) that two opposite one-way links join in a circle, one along z = 2 and
// one along z = 8; a third (over, x 0..10, h 12) leads into the circle, and the circle to a fourth (under, x 60..70).
struct CircleMesh
{
    std::unique_ptr<BuiltMesh> mesh;
    int over, a, b, under;
};

CircleMesh MakeCircle()
{
    MeshPlan plan("circle", 128, -512.0f, 100.0f, 256.0f);
    CircleMesh m;
    m.over = plan.Rect(0, 0, 10, 10, 12);
    m.a = plan.Rect(20, 0, 30, 10, 6);
    m.b = plan.Rect(40, 0, 50, 10, 6);
    m.under = plan.Rect(60, 0, 70, 10);
    plan.Con({9, 5, 12}, {21, 5, 6}, false);
    plan.Con({29, 2, 6}, {41, 2, 6}, false);
    plan.Con({41, 8, 6}, {29, 8, 6}, false);
    plan.Con({49, 5, 6}, {61, 5, 0}, false);
    m.mesh = plan.Build();
    return m;
}

// ---------------------------------------------------------------------------------------------------------------
// A second, coarse answer, to hold the reference against
// ---------------------------------------------------------------------------------------------------------------

constexpr double SAMPLE_STEP = 0.5;  // yards

struct Sampled
{
    bool found = false;
    double cost = 0.0;
};

// The cheapest way that passes every doorway at one of a row of points SAMPLE_STEP apart, the doorway's ends among
// them. It knows nothing of sight: any two points of a polygon are joined, since a polygon is convex. Every such way
// is a way by the header's rules, so its cost is never below the lowest cost; and moving each crossing of the
// cheapest way to the nearest of those points makes it at most SAMPLE_STEP longer per doorway. So
//     reference <= sampled <= reference + SAMPLE_STEP * (the doorways the reference's way passes, and its two ends),
// and both find a way for the same questions. The left side fails when the reference misses a way; that its way is
// one, the judge says.
Sampled SampledAnswer(BuiltMesh const& mesh, FilterKind kind, Place const& start, std::vector<Place> const& ends,
                      double penalty)
{
    struct Node
    {
        int poly;
        XZ at;
    };
    struct Step
    {
        int to;
        double cost;
    };
    LinkGraph const graph(mesh, kind);
    std::vector<dtPolyRef> const& refs = graph.polys;
    std::map<dtPolyRef, int> const& index = graph.index;
    std::vector<std::vector<int>> in(refs.size());
    std::vector<Node> nodes;
    std::vector<std::vector<Step>> steps;
    auto const add = [&](int poly, XZ at)
    {
        for (int node : in[poly])
            if (Dist(nodes[node].at, at) <= 1e-9)
                return node;
        nodes.push_back({poly, at});
        steps.emplace_back();
        in[poly].push_back(Size(nodes) - 1);
        return Size(nodes) - 1;
    };
    for (int p = 0; p < Size(refs); ++p)
    {
        dtMeshTile const* tile = nullptr;
        dtPoly const* poly = PolyOf(*mesh.nav, refs[p], &tile);
        std::vector<int> seen;
        for (unsigned int l = poly->firstLink; l != DT_NULL_LINK; l = tile->links[l].next)
        {
            auto const found = index.find(tile->links[l].ref);
            if (found == index.end() || std::find(seen.begin(), seen.end(), found->second) != seen.end())
                continue;
            int const to = found->second;
            seen.push_back(to);
            double const entry = !Wet(mesh, refs[p]) && Wet(mesh, refs[to]) ? penalty : 0.0;
            for (Doorway const& doorway : Doorways(mesh, refs[p], refs[to]))
            {
                int const parts = std::max(1, static_cast<int>(std::ceil(Dist(doorway.a, doorway.b) / SAMPLE_STEP)));
                for (int i = 0; i <= parts; ++i)
                {
                    double const part = static_cast<double>(i) / parts;
                    XZ const at = i == parts ? doorway.b
                                             : XZ{doorway.a.x + part * (doorway.b.x - doorway.a.x),
                                                  doorway.a.z + part * (doorway.b.z - doorway.a.z)};
                    int const here = add(p, at);
                    int const there = add(to, at);
                    steps[here].push_back({there, entry});
                }
            }
        }
    }
    auto const good = [&](Place const& place)
    {
        auto const found = index.find(place.ref);
        if (found == index.end() || IsConnection(mesh, place.ref) ||
            !OnPoly(mesh, place.ref, mesh.MapOf(place.pos), PLACE_SLACK))
            return -1;
        return add(found->second, mesh.MapOf(place.pos));
    };
    Sampled sampled;
    int const from = good(start);
    std::vector<int> goals;
    for (Place const& end : ends)
        goals.push_back(good(end));
    if (from < 0)
        return sampled;
    std::vector<double> cost(nodes.size(), std::numeric_limits<double>::infinity());
    std::vector<char> done(nodes.size(), 0);
    std::priority_queue<std::pair<double, int>, std::vector<std::pair<double, int>>, std::greater<>> open;
    cost[from] = 0.0;
    open.push({0.0, from});
    while (!open.empty())
    {
        int const node = open.top().second;
        open.pop();
        if (done[node])
            continue;
        done[node] = 1;
        if (std::find(goals.begin(), goals.end(), node) != goals.end())
        {
            sampled.found = true;
            sampled.cost = cost[node];
            break;
        }
        auto const relax = [&](int to, double next)
        {
            if (next >= cost[to])
                return;
            cost[to] = next;
            open.push({next, to});
        };
        for (int other : in[nodes[node].poly])
            relax(other, cost[node] + Dist(nodes[node].at, nodes[other].at));
        for (Step const& step : steps[node])
            relax(step.to, cost[node] + step.cost);
    }
    return sampled;
}

// Empty when the reference's answer and the coarse one agree as they must. gap: how far the coarse one lies above.
std::string AgainstSampled(Case const& c, Answer const& reference, double& gap)
{
    Sampled const sampled = SampledAnswer(*c.mesh, c.filter, c.start, c.ends, c.penalty);
    if (sampled.found != (reference.status == Status::FOUND))
        return sampled.found ? "a way of " + Num(sampled.cost) + " yd exists, and the reference finds none"
                             : "the reference finds a way, and none passes the doorways";
    if (!sampled.found)
        return "";
    gap = std::max(gap, sampled.cost - reference.cost);
    if (reference.cost > sampled.cost + 1e-6)
        return "the reference's way costs " + Num(reference.cost) + " yd, and a way of " + Num(sampled.cost) +
               " yd exists";
    if (sampled.cost > reference.cost + SAMPLE_STEP * static_cast<double>(reference.polys.size() + 1))
        return "the reference's way costs " + Num(reference.cost) + " yd, and the cheapest through the doorways' " +
               "points " + Num(sampled.cost) + " yd";
    return "";
}

// ---------------------------------------------------------------------------------------------------------------
// Random meshes and the invariant
// ---------------------------------------------------------------------------------------------------------------

// splitmix64: the same numbers from the same seed with every compiler and library.
struct Rng
{
    explicit Rng(std::uint64_t seed) : state(seed) {}

    std::uint64_t Next()
    {
        state += 0x9e3779b97f4a7c15ull;
        std::uint64_t z = state;
        z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ull;
        z = (z ^ (z >> 27)) * 0x94d049bb133111ebull;
        return z ^ (z >> 31);
    }

    int Below(int count) { return static_cast<int>(Next() % static_cast<std::uint64_t>(count)); }
    bool Chance(int percent) { return Below(100) < percent; }
    double Unit() { return static_cast<double>(Next() >> 11) / 9007199254740992.0; }

    std::uint64_t state;
};

constexpr int RANDOM_TILE = 32;  // yards
constexpr int RANDOM_UP = 8;     // the height of the upper floor

struct RandomMesh
{
    std::unique_ptr<BuiltMesh> mesh;
    std::string plan;  // its polygons as text, when asked for
    int tiles = 0;
    bool floors = false;  // an upper floor, joined by a ramp
    bool flat = false;    // a polygon without area between two cells
    int connections = 0;
    int straight = 0;   // vertices on a polygon's side where it goes straight on
    std::string nudge;  // which tile was built off its place, and how far
    int nudgeTile[2] = {0, 0};
    float nudgeBy[2] = {0.0f, 0.0f};
};

// Lines that cut 0 .. RANDOM_TILE into two to four parts, mostly at every fourth yard: the lines of two tiles or two
// columns sometimes meet and sometimes do not.
std::vector<int> RandomCuts(Rng& rng)
{
    std::vector<int> lines = {0, RANDOM_TILE};
    // now and then up to six parts: an edge that faces more than four polygons of the next tile is linked to four
    // of them only, and the others' links to it lead one way
    int const cuts = 1 + rng.Below(3) + (rng.Chance(8) ? 2 : 0);
    for (int i = 0; i < cuts; ++i)
    {
        int at = 4 * (1 + rng.Below(RANDOM_TILE / 4 - 1));
        if (rng.Chance(20))
            at += rng.Below(5) - 2;
        if (std::find(lines.begin(), lines.end(), at) == lines.end())
            lines.push_back(at);
    }
    std::sort(lines.begin(), lines.end());
    return lines;
}

// 0: nothing there.
unsigned char RandomArea(Rng& rng)
{
    int const roll = rng.Below(100);
    if (roll < 58)
        return GROUND;
    if (roll < 76)
        return WATER;
    if (roll < 88)
        return 0;
    if (roll < 93)
        return MAGMA;
    return roll < 96 ? SLIME : STEEP;
}

// One to four tiles of 32 yd. Each tile is cut into columns and each column into cells of its own, so that cells
// meet along part of a side: inside a tile they are joined by vertices where a side goes straight on (now and then
// one is left out, which makes a wall), and across a tile border by doorways that cover part of an edge and end
// inside the other tile's edge. A cell is ground, water, nothing, or something the bots' filter leaves out; some
// are cut into two triangles of different kinds. Some meshes have an upper floor over the lower one, joined by one
// ramp; some a polygon without area between two cells; some off-mesh connections.
RandomMesh MakeRandom(std::uint64_t seed, bool describe, bool nudged = false)
{
    static constexpr float ORIGINS[5][3] = {{0.0f, 0.0f, 0.0f},
                                            {4096.0f, -64.0f, -8192.0f},
                                            {-12032.0f, 300.0f, 512.0f},
                                            {7168.0f, 0.0f, 15872.0f},
                                            {-1024.0f, 40.0f, -3072.0f}};
    struct Column
    {
        int x0;
        int x1;
        std::vector<int> lines;
        std::vector<unsigned char> area;
    };
    struct Tile
    {
        int tx;
        int tz;
        std::vector<Column> columns;
    };
    struct Spot  // a whole cell, for the ends of connections
    {
        int x0;
        int z0;
        int x1;
        int z1;
        int h;
        bool there;
    };

    Rng rng(seed);
    RandomMesh made;
    float const* origin = ORIGINS[rng.Below(5)];
    MeshPlan plan("random", RANDOM_TILE, origin[0], origin[1], origin[2]);

    std::vector<std::array<int, 2>> where = {{0, 0}};
    int const layout = rng.Below(10);
    if (layout >= 2 && layout <= 4)
        where.push_back({1, 0});
    else if (layout == 5 || layout == 6)
        where.push_back({0, 1});
    else if (layout >= 7)
    {
        where.push_back({1, 0});
        where.push_back({0, 1});
        if (rng.Chance(60))
            where.push_back({1, 1});
    }
    std::vector<Tile> tiles;
    for (std::array<int, 2> const& at : where)
    {
        Tile tile = {at[0], at[1], {}};
        std::vector<int> const xs = RandomCuts(rng);
        for (std::size_t c = 0; c + 1 < xs.size(); ++c)
        {
            Column column = {xs[c], xs[c + 1], RandomCuts(rng), {}};
            for (std::size_t r = 0; r + 1 < column.lines.size(); ++r)
                column.area.push_back(RandomArea(rng));
            tile.columns.push_back(column);
        }
        tiles.push_back(tile);
    }
    made.tiles = Size(tiles);

    // the ramp: a cell of a column with three cells or more, rising north or south from the cell before it to a
    // cell of the upper floor behind it
    int rampTile = -1;
    int rampColumn = -1;
    int rampRow = -1;
    bool rampNorth = true;
    if (rng.Chance(45))
    {
        // Never in a column beside another tile: Detour would link the ramp's side there to a floor at its foot and
        // to one at its head, and the mesh would have a fold (the header, "What the rules lean on").
        auto const tileAt = [&where](int tx, int tz)
        { return std::find(where.begin(), where.end(), std::array<int, 2>{tx, tz}) != where.end(); };
        std::vector<std::array<int, 2>> tall;
        for (int t = 0; t < Size(tiles); ++t)
            for (int c = 0; c < Size(tiles[t].columns); ++c)
            {
                bool const beside = (c == 0 && tileAt(tiles[t].tx - 1, tiles[t].tz)) ||
                                    (c + 1 == Size(tiles[t].columns) && tileAt(tiles[t].tx + 1, tiles[t].tz));
                if (tiles[t].columns[c].area.size() >= 3 && !beside)
                    tall.push_back({t, c});
            }
        if (!tall.empty())
        {
            std::array<int, 2> const pick = tall[rng.Below(Size(tall))];
            rampTile = pick[0];
            rampColumn = pick[1];
            rampRow = 1 + rng.Below(Size(tiles[rampTile].columns[rampColumn].area) - 2);
            rampNorth = rng.Chance(50);
            tiles[rampTile].columns[rampColumn].area[rampNorth ? rampRow - 1 : rampRow + 1] = GROUND;
        }
    }
    // the polygon without area: on the line between two cells of a column, with a vertex on that line that only the
    // upper cell has, so the two cells are joined through it alone
    int flatTile = -1;
    int flatColumn = -1;
    int flatRow = -1;
    int flatAt = 0;
    if (rng.Chance(12))
    {
        int const t = rng.Below(Size(tiles));
        int const c = rng.Below(Size(tiles[t].columns));
        Column& column = tiles[t].columns[c];
        if (column.x1 - column.x0 >= 2 && !(t == rampTile && c == rampColumn))
        {
            flatTile = t;
            flatColumn = c;
            flatRow = rng.Below(Size(column.area) - 1);
            flatAt = column.x0 + 1 + rng.Below(column.x1 - column.x0 - 1);
            for (int r = flatRow; r <= flatRow + 1; ++r)
                if (!column.area[r])
                    column.area[r] = GROUND;
        }
    }
    made.flat = flatTile >= 0;

    // The ring of a cell: its four corners and, on each upright side, the lines of the column beside it that end
    // there (at the tile's border now and then a vertex of its own); below: a vertex on its lower side, or -1.
    auto const ring = [&](Tile const& tile, int c, int r, int h, int below)
    {
        Column const& column = tile.columns[c];
        int const bx = tile.tx * RANDOM_TILE;
        int const bz = tile.tz * RANDOM_TILE;
        int const z0 = column.lines[r];
        int const z1 = column.lines[r + 1];
        std::vector<int> sides[2];
        for (int side = 0; side < 2; ++side)
        {
            int const beside = side == 0 ? c - 1 : c + 1;
            if (beside >= 0 && beside < Size(tile.columns))
            {
                for (int line : tile.columns[beside].lines)
                    if (line > z0 && line < z1)
                        sides[side].push_back(line);
            }
            else if (z1 - z0 >= 2 && rng.Chance(15))
                sides[side].push_back(z0 + 1 + rng.Below(z1 - z0 - 1));
        }
        int const room = DT_VERTS_PER_POLYGON - 4 - (below >= 0 ? 1 : 0);
        // what does not fit into DT_VERTS_PER_POLYGON vertices is left out, and now and then one more: a seam that
        // stays unjoined, a wall inside the tile
        int leftOut = std::max(0, Size(sides[0]) + Size(sides[1]) - room);
        if (rng.Chance(8) && Size(sides[0]) + Size(sides[1]) > leftOut)
            ++leftOut;
        for (; leftOut > 0; --leftOut)
        {
            std::vector<int>& from = sides[1].empty() || (!sides[0].empty() && rng.Chance(50)) ? sides[0] : sides[1];
            from.erase(from.begin() + rng.Below(Size(from)));
        }
        made.straight += Size(sides[0]) + Size(sides[1]);
        std::vector<P3> points;
        points.push_back({bx + column.x0, bz + z0, h});
        for (int z : sides[0])
            points.push_back({bx + column.x0, bz + z, h});
        points.push_back({bx + column.x0, bz + z1, h});
        points.push_back({bx + column.x1, bz + z1, h});
        for (auto z = sides[1].rbegin(); z != sides[1].rend(); ++z)
            points.push_back({bx + column.x1, bz + *z, h});
        points.push_back({bx + column.x1, bz + z0, h});
        if (below >= 0)
            points.push_back({bx + below, bz + z0, h});
        return points;
    };

    std::vector<Spot> spots;
    std::vector<int> held(tiles.size(), 0);
    for (int t = 0; t < Size(tiles); ++t)
    {
        Tile const& tile = tiles[t];
        int const bx = tile.tx * RANDOM_TILE;
        int const bz = tile.tz * RANDOM_TILE;
        for (int c = 0; c < Size(tile.columns); ++c)
        {
            Column const& column = tile.columns[c];
            for (int r = 0; r < Size(column.area); ++r)
            {
                int const z0 = bz + column.lines[r];
                int const z1 = bz + column.lines[r + 1];
                bool const inRampColumn = t == rampTile && c == rampColumn;
                if (inRampColumn && r == rampRow)
                {
                    int const low = rampNorth ? z0 : z1;
                    int const high = rampNorth ? z1 : z0;
                    plan.Poly({{bx + column.x0, low, 0},
                               {bx + column.x1, low, 0},
                               {bx + column.x1, high, RANDOM_UP},
                               {bx + column.x0, high, RANDOM_UP}});
                    ++held[t];
                    continue;
                }
                bool const atFlat = t == flatTile && c == flatColumn && (r == flatRow || r == flatRow + 1);
                bool const whole = atFlat || (inRampColumn && (r == rampRow - 1 || r == rampRow + 1));
                std::vector<P3> const points =
                    ring(tile, c, r, 0, t == flatTile && c == flatColumn && r == flatRow + 1 ? flatAt : -1);
                if (points.size() == 4 && !whole && rng.Chance(18))
                {
                    // two triangles, each of its own kind: walls and shores that run askew
                    bool const rising = rng.Chance(50);
                    unsigned char const one = RandomArea(rng);
                    unsigned char const two = RandomArea(rng);
                    if (one)
                        plan.Poly({points[0], points[1], rising ? points[2] : points[3]}, one);
                    if (two)
                        plan.Poly({rising ? points[0] : points[1], points[2], points[3]}, two);
                    held[t] += (one ? 1 : 0) + (two ? 1 : 0);
                    continue;
                }
                if (column.area[r])
                {
                    plan.Poly(points, column.area[r]);
                    ++held[t];
                }
                spots.push_back({bx + column.x0, z0, bx + column.x1, z1, 0, column.area[r] != 0});
            }
        }
        if (t == flatTile)
        {
            Column const& column = tile.columns[flatColumn];
            int const z = bz + column.lines[flatRow + 1];
            plan.Poly({{bx + column.x1, z, 0}, {bx + column.x0, z, 0}, {bx + flatAt, z, 0}},
                      rng.Chance(80) ? GROUND : WATER);
        }
        if (!held[t])  // Detour builds no tile without a polygon
            plan.Rect(bx + tile.columns[0].x0, bz, bx + tile.columns[0].x1, bz + tile.columns[0].lines[1]);
    }

    // the upper floor: over the tile of the ramp, and now and then over others
    for (int t = 0; t < Size(tiles) && rampTile >= 0; ++t)
    {
        if (t != rampTile && !rng.Chance(30))
            continue;
        Tile const& tile = tiles[t];
        for (int c = 0; c < Size(tile.columns); ++c)
            for (int r = 0; r < Size(tile.columns[c].area); ++r)
            {
                bool const inRampColumn = t == rampTile && c == rampColumn;
                bool const landing = inRampColumn && r == (rampNorth ? rampRow + 1 : rampRow - 1);
                if ((inRampColumn && r == rampRow) || (!landing && !rng.Chance(45)))
                    continue;
                int const roll = rng.Below(100);
                plan.Poly(ring(tile, c, r, RANDOM_UP, -1), landing || roll < 75 ? GROUND : roll < 90 ? WATER : MAGMA);
                Column const& column = tile.columns[c];
                spots.push_back({tile.tx * RANDOM_TILE + column.x0, tile.tz * RANDOM_TILE + column.lines[r],
                                 tile.tx * RANDOM_TILE + column.x1, tile.tz * RANDOM_TILE + column.lines[r + 1],
                                 RANDOM_UP, true});
            }
    }
    made.floors = rampTile >= 0;

    // connections: from a point inside a cell to a point inside another, on either floor, also into nothing
    std::vector<Spot> wide;
    for (Spot const& spot : spots)
        if (spot.x1 - spot.x0 >= 2 && spot.z1 - spot.z0 >= 2)
            wide.push_back(spot);
    int const connections = rng.Chance(50) ? (rng.Chance(30) ? 2 : 1) : 0;
    for (int i = 0; i < connections && wide.size() >= 2; ++i)
    {
        Spot const& from = wide[rng.Below(Size(wide))];
        Spot const& to = wide[rng.Below(Size(wide))];
        if (!from.there || &from == &to)
            continue;
        auto const inside = [&rng](Spot const& spot)
        { return rng.Chance(50) ? P3{spot.x0 + 1, spot.z0 + 1, spot.h} : P3{spot.x1 - 1, spot.z1 - 1, spot.h}; };
        P3 const start = inside(from);
        P3 const end = inside(to);
        bool const bothWays = rng.Chance(40);
        plan.Con(start, end, bothWays);
        ++made.connections;
    }

    if (nudged && made.tiles > 1)
    {
        // one tile a rounding step off its place; the draws are its own, so the plan is the plain mesh's
        static constexpr float STEPS[5] = {0.000125f, 0.00025f, 0.0005f, 0.00075f, 0.00095f};
        static constexpr float WAYS[8][2] = {{1.0f, 0.0f}, {-1.0f, 0.0f}, {0.0f, 1.0f},  {0.0f, -1.0f},
                                             {0.8f, 0.6f}, {-0.6f, 0.8f}, {0.6f, -0.8f}, {-0.8f, -0.6f}};
        Rng step(seed ^ 0x2545f4914f6cdd1dull);
        Tile const& tile = tiles[static_cast<std::size_t>(step.Below(Size(tiles)))];
        float const length = STEPS[step.Below(5)];
        float const* way = WAYS[step.Below(8)];
        plan.Nudge(tile.tx, tile.tz, length * way[0], length * way[1]);
        made.nudgeTile[0] = tile.tx;
        made.nudgeTile[1] = tile.tz;
        made.nudgeBy[0] = length * way[0];
        made.nudgeBy[1] = length * way[1];
        made.nudge = "tile (" + std::to_string(tile.tx) + ", " + std::to_string(tile.tz) + ") by (" +
                     Num(1000.0 * length * way[0]) + ", " + Num(1000.0 * length * way[1]) + ") thousandths of a yard";
    }
    made.mesh = plan.Build();
    if (nudged && made.mesh)
    {
        // every vertex where a side goes straight on inside a tile, one or two floats off the side's line to either
        // hand, as a mesher's rounding leaves it (Kharanos, PA149: a doorway whose edge goes on along a wall, reached
        // from a root a float beside its line). A vertex on a tile's border stays: Detour links borders by equal
        // coordinates.
        Rng round(seed ^ 0x9e3779b97f4a7c15ull);
        int rounded = 0;
        dtNavMesh const& nav = *made.mesh->nav;
        for (int i = 0; i < nav.getMaxTiles(); ++i)
        {
            dtMeshTile const* tile = nav.getTile(i);
            if (!tile || !tile->header)
                continue;
            std::vector<char> state(static_cast<std::size_t>(tile->header->vertCount), 0);  // 1 straight, 2 border
            for (int p = 0; p < tile->header->polyCount; ++p)
            {
                dtPoly const& poly = tile->polys[p];
                if (poly.getType() == DT_POLYTYPE_OFFMESH_CONNECTION)
                    continue;
                int const n = poly.vertCount;
                for (int j = 0; j < n; ++j)
                {
                    unsigned short const v = poly.verts[j];
                    if ((poly.neis[j] & DT_EXT_LINK) || (poly.neis[(j + n - 1) % n] & DT_EXT_LINK))
                    {
                        state[v] = 2;
                        continue;
                    }
                    float const* a = &tile->verts[poly.verts[(j + n - 1) % n] * 3];
                    float const* b = &tile->verts[v * 3];
                    float const* c = &tile->verts[poly.verts[(j + 1) % n] * 3];
                    if (state[v] == 0 && a[0] == b[0] && b[0] == c[0])
                        state[v] = 1;
                }
            }
            for (int v = 0; v < tile->header->vertCount; ++v)
            {
                if (state[static_cast<std::size_t>(v)] != 1)
                    continue;
                float* at = &tile->verts[v * 3];
                float const way = round.Chance(50) ? 1e9f : -1e9f;
                for (int k = 1 + round.Below(2); k > 0; --k)
                    at[0] = std::nextafter(at[0], way);
                ++rounded;
            }
        }
        made.nudge += (made.nudge.empty() ? "" : ", and ") + std::to_string(rounded) +
                      " straight vertices a float or two off their line";
    }
    if (describe)
        made.plan = plan.Describe();
    return made;
}

// A long wall that is not quite straight (pathing-2 PB48a: MakeHiddenEnd's shape, drawn at random). Two rows of cells
// lie along one line, z = 24, above and below it; the cells on one side of a stretch of it are left out, so it is a
// wall there and floor on both sides elsewhere. A column is a yard to 150 yards wide. After the build every vertex on
// the line is moved off it by about the search's ON_LINE, or by a slope of that much from one vertex to the next: so a
// line along the wall passes one vertex within ON_LINE on the wrong side and the next, far on, by more. A moved vertex
// is the corner of all its cells, so the mesh has no gap and the reference is exact on it.
RandomMesh MakeBent(std::uint64_t seed, bool describe)
{
    static constexpr float ORIGINS[3][3] = {{0.0f, 0.0f, 0.0f}, {4096.0f, -64.0f, -8192.0f}, {-1024.0f, 40.0f, 512.0f}};
    static constexpr double MOST[4] = {0.002, 0.0035, 0.006, 0.012};
    Rng rng(seed);
    RandomMesh made;
    made.tiles = 1;
    float const* origin = ORIGINS[rng.Below(3)];
    MeshPlan plan("bent wall", 512, origin[0], origin[1], origin[2]);
    std::vector<int> xs = {0};
    int const columns = 4 + rng.Below(5);
    for (int c = 0; c < columns; ++c)
    {
        int const roll = rng.Below(100);
        int const width = roll < 35 ? 1 + rng.Below(4) : roll < 65 ? 5 + rng.Below(20) : 30 + rng.Below(121);
        if (xs.back() + width >= 510)
            break;
        xs.push_back(xs.back() + width);
    }
    int const above = BENT_LINE + 2 + rng.Below(20);
    int const below = BENT_LINE - 2 - rng.Below(20);
    // the wall: some columns in a row, where the row above or below the line is left out; a column elsewhere now and
    // then too
    int const count = Size(xs) - 1;
    int const first = rng.Below(std::max(1, count / 2));
    int const last = first + 1 + rng.Below(count - first);
    bool const wallUp = rng.Chance(50);
    for (int c = 0; c < count; ++c)
        for (bool const up : {false, true})
        {
            int const roll = rng.Below(100);
            bool const wall = up == wallUp && c >= first && c < last;
            if (up != wallUp || (!wall && roll < 88))
                plan.Rect(xs[c], up ? BENT_LINE : below, xs[c + 1], up ? above : BENT_LINE, 0,
                          roll < 12 ? WATER : GROUND);
        }
    made.mesh = plan.Build();
    if (!made.mesh)
        return made;
    // each vertex by its own draw, or all along two lines that meet in one of them, its corner: the vertex next to it
    // is then a step within ON_LINE beside the line that comes to the corner, and those far on lie by up to a yard more
    std::vector<double> off;
    double const most = MOST[rng.Below(4)];
    int const corner = 1 + rng.Below(std::max(1, count - 1));
    bool const bend = rng.Chance(60);
    double const slope = std::min(most * rng.Unit() / (xs[corner] - xs[corner - 1]), 1.0 / xs.back());
    double const side = rng.Chance(50) ? 1.0 : -1.0;
    double const jitter = !bend ? most : rng.Chance(50) ? 0.0 : 0.0005;
    for (int x : xs)
        off.push_back((bend ? side * slope * std::abs(x - xs[corner]) : 0.0) + (2.0 * rng.Unit() - 1.0) * jitter);
    BendLine(*made.mesh, xs, off);
    if (describe)
    {
        made.plan = plan.Describe() + "  the vertices on z = " + std::to_string(BENT_LINE) + ", yards off it:";
        for (std::size_t i = 0; i < xs.size(); ++i)
            made.plan += " (" + std::to_string(xs[i]) + ") " + std::to_string(off[i]);
        made.plan += "\n";
    }
    return made;
}

// A place in or on the polygon: inside it, on a vertex, or on an edge.
Place RandomPlace(Rng& rng, BuiltMesh const& mesh, dtPolyRef ref)
{
    std::vector<XZ> const corners = Corners(mesh, ref);
    int const n = Size(corners);
    int const i = rng.Below(n);
    XZ const here = corners[i];
    XZ const next = corners[(i + 1) % n];
    XZ at = here;
    int const roll = rng.Below(100);
    if (roll < 55)
    {
        int const k = 1 + rng.Below(n - 2);
        double const w[3] = {0.2 + rng.Unit(), 0.2 + rng.Unit(), 0.2 + rng.Unit()};
        double const sum = w[0] + w[1] + w[2];
        at = {(w[0] * corners[0].x + w[1] * corners[k].x + w[2] * corners[k + 1].x) / sum,
              (w[0] * corners[0].z + w[1] * corners[k].z + w[2] * corners[k + 1].z) / sum};
    }
    else if (roll >= 70)
    {
        double const part = roll < 85 ? 0.5 : 0.25;
        at = {here.x + part * (next.x - here.x), here.z + part * (next.z - here.z)};
    }
    dtMeshTile const* tile = nullptr;
    dtPoly const* poly = PolyOf(*mesh.nav, ref, &tile);
    float const* first = &tile->verts[poly->verts[0] * 3];
    Place place;
    place.ref = ref;
    place.pos[0] = mesh.origin[0] + static_cast<float>(at.x);
    place.pos[1] = first[1];
    place.pos[2] = mesh.origin[2] + static_cast<float>(at.z);
    if (!OnPoly(mesh, ref, mesh.MapOf(place.pos), 0.0))
        std::copy(first, first + 3, place.pos);
    return place;
}

// The invariant: the answer has the reference's status; where the reference finds a way, the answer is a way (as the
// judge reads one) to an end of the question, and its cost is the reference's within 0.01 yd.
std::string JudgeAgainstReference(Case c, Answer const& reference, Answer const& got)
{
    c.wantStatus = reference.status;
    if (reference.status == Status::FOUND && got.status == Status::FOUND)
    {
        if (got.end < 0 || static_cast<std::size_t>(got.end) >= c.ends.size())
            return "the answer names no end of the question";
        c.wantEnd = got.end;
        c.wantCost = reference.cost;
        c.wantEntries = got.waterEntries.size();
    }
    return Judge(c, got);
}

// Pieces against the links, for the start and the ends of a question.
std::string JudgePiecesOf(Case const& c, LinkGraph const& graph)
{
    Pieces const pieces = BuildPieces(*c.mesh->nav, FilterOf(c.filter));
    for (Place const& end : c.ends)
    {
        if (!graph.index.count(c.start.ref) || !graph.index.count(end.ref))
            continue;
        std::string const why = JudgePair(pieces, c.start.ref, end.ref, graph.Leads(c.start.ref, end.ref),
                                          graph.Leads(end.ref, c.start.ref));
        if (!why.empty())
            return "the start and an end " + why;
    }
    return "";
}

void Tell(Case const& c, Answer const& reference, Answer const& got, std::string const& why)
{
    BuiltMesh const& mesh = *c.mesh;
    auto const place = [&mesh](Place const& p)
    {
        auto const found = std::find(mesh.polys.begin(), mesh.polys.end(), p.ref);
        if (!p.ref || found == mesh.polys.end())
            return std::string("no polygon");
        XZ const at = mesh.MapOf(p.pos);
        return "polygon " + std::to_string(found - mesh.polys.begin()) + " (" + Num(at.x) + ", " + Num(at.z) + ")";
    };
    auto const way = [&mesh](Answer const& a)
    {
        std::string text = Name(a.status);
        if (a.status != Status::FOUND)
            return text;
        text += ", end " + std::to_string(a.end) + ", cost " + Num(a.cost) + ", " +
                std::to_string(a.waterEntries.size()) + " entries, by";
        for (PathPoint const& point : a.points)
        {
            XZ const at = mesh.MapOf(point.pos);
            text += " (" + Num(at.x) + ", " + Num(at.z) + ")";
        }
        return text;
    };
    std::cout << c.name << ": " << (c.outward ? "outward" : "to a goal") << ", "
              << (c.filter == FilterKind::BOTS ? "the bots' filter" : "every polygon") << ", " << Num(c.penalty)
              << " yd per entry" << (c.pieces ? ", with the pieces" : "") << "\n  from " << place(c.start) << "\n";
    for (Place const& end : c.ends)
        std::cout << "  to " << place(end) << "\n";
    std::cout << "  reference: " << way(reference) << "\n  search: " << way(got) << "\n";
    if (!why.empty() && !got.polys.empty())
    {
        std::cout << "  its row:";
        for (dtPolyRef ref : got.polys)
        {
            auto const found = std::find(mesh.polys.begin(), mesh.polys.end(), ref);
            std::cout << " "
                      << (found == mesh.polys.end() ? std::string("connection")
                                                    : std::to_string(found - mesh.polys.begin()));
        }
        std::cout << "\n";
        for (WaterEntry const& entry : got.waterEntries)
        {
            XZ const at = mesh.MapOf(entry.pos);
            std::cout << "  an entry on piece " << entry.segment << " at (" << Num(at.x) << ", " << Num(at.z) << ")\n";
        }
    }
    std::cout << "  " << (why.empty() ? "green" : "red: " + why) << "\n";
}

// ---------------------------------------------------------------------------------------------------------------
// Regions (FindRegion, pathing PA.40): the test's own reading of a region, and the reference's best over a dense
// sampling of it
// ---------------------------------------------------------------------------------------------------------------

// Places on the map are the test's (BuiltMesh::MapOf): from the mesh's origin.

// The height of a polygon's ground at a place on the map.
double GroundAt(BuiltMesh const& mesh, dtPolyRef ref, XZ at)
{
    dtMeshTile const* tile = nullptr;
    dtPoly const* poly = PolyOf(*mesh.nav, ref, &tile);
    return poly ? Acore::NavHeights::GroundHeight(tile, poly, mesh.origin[0], mesh.origin[2], at.x, at.z) : 0.0;
}

// The height price of an end whose ground lies at h (Region::heightPrice, pathing PA155).
double HeightPrice(Region const& region, double h)
{
    return region.heightPrice * std::fabs(h - static_cast<double>(region.centre[1]));
}

// Which condition a floor point of the polygon misses in the region (annulus, band, occupants; within `slack`
// yards), with its numbers; empty when it lies in the region (pathing PA197: the judge names the condition)
std::string RegionMiss(BuiltMesh const& mesh, Region const& region, dtPolyRef ref, XZ at, double slack)
{
    double const d = Dist(at, mesh.MapOf(region.centre));
    double const h = GroundAt(mesh, ref, at);
    double const low = region.centre[1] - region.below;
    double const high = region.centre[1] + region.above;
    // the band in height: a float position `slack` yards off moves the ground by the slope's rise over it (PA197:
    // mesh 2307's end on its band's low edge read 0.004 yd under it on a steep triangle); each axis's rise from the
    // nearer of its two sides, so a side off the polygon does not count
    auto const rise = [&](double dx, double dz)
    {
        double const plus = std::fabs(GroundAt(mesh, ref, {at.x + dx, at.z + dz}) - h);
        double const minus = std::fabs(GroundAt(mesh, ref, {at.x - dx, at.z - dz}) - h);
        return std::min(plus, minus) / 0.01;
    };
    double const steep = std::hypot(rise(0.01, 0.0), rise(0.0, 0.01));
    double const heightSlack = slack * (1.0 + steep);
    if (d < region.least - slack)
        return "nearer than the least: " + std::to_string(d) + " < " + std::to_string(region.least);
    if (d > region.greatest + slack)
        return "beyond the greatest: " + std::to_string(d) + " > " + std::to_string(region.greatest);
    if (h < low - heightSlack)
        return "below the band: ground " + std::to_string(h) + " < " + std::to_string(low) + ", rise " +
               std::to_string(steep) + " yd per yd";
    if (h > high + heightSlack)
        return "above the band: ground " + std::to_string(h) + " > " + std::to_string(high) + ", rise " +
               std::to_string(steep) + " yd per yd";
    for (Region::Occupant const& occupant : region.occupants)
    {
        double const apart = Dist(at, mesh.MapOf(occupant.pos));
        if (apart < occupant.apart - slack)
            return "too near an occupant: " + std::to_string(apart) + " < " + std::to_string(occupant.apart);
    }
    return "";
}

// Whether a floor point of the polygon lies in the region: annulus, band, occupants; within `slack` yards.
bool InRegion(BuiltMesh const& mesh, Region const& region, dtPolyRef ref, XZ at, double slack)
{
    return RegionMiss(mesh, region, ref, at, slack).empty();
}

Place PlaceOf(BuiltMesh const& mesh, dtPolyRef ref, XZ at)
{
    Place place;
    place.ref = ref;
    place.pos[0] = static_cast<float>(at.x + mesh.origin[0]);
    place.pos[1] = static_cast<float>(GroundAt(mesh, ref, at));
    place.pos[2] = static_cast<float>(at.z + mesh.origin[2]);
    return place;
}

// The floor points of the region a dense sampling finds: in every floor polygon its corners, its edges every half
// yard, a grid inside it, and every circle of the region (the two radii and the occupants') every 3 degrees.
std::vector<Place> RegionSamples(BuiltMesh const& mesh, FilterKind kind, Region const& region, std::size_t most)
{
    std::vector<Place> samples;
    std::vector<std::pair<XZ, double>> circles = {{mesh.MapOf(region.centre), region.greatest}};
    if (region.least > 0.0)
        circles.push_back({mesh.MapOf(region.centre), region.least});
    for (Region::Occupant const& occupant : region.occupants)
        circles.push_back({mesh.MapOf(occupant.pos), occupant.apart});
    for (dtPolyRef ref : mesh.polys)
    {
        if (!Passes(mesh, kind, ref) || IsConnection(mesh, ref))
            continue;
        std::vector<XZ> const c = Corners(mesh, ref);
        std::vector<XZ> points;
        for (std::size_t i = 0; i < c.size(); ++i)
        {
            XZ const a = c[i];
            XZ const b = c[(i + 1) % c.size()];
            int const steps = std::max(1, static_cast<int>(Dist(a, b) / 0.5));
            for (int s = 0; s < steps; ++s)
                points.push_back({a.x + (b.x - a.x) * s / steps, a.z + (b.z - a.z) * s / steps});
            if (i + 2 < c.size())
                for (int u = 1; u < 12; ++u)
                    for (int v = 1; u + v < 12; ++v)
                    {
                        double const du = u / 12.0;
                        double const dv = v / 12.0;
                        points.push_back({c[0].x + (c[i + 1].x - c[0].x) * du + (c[i + 2].x - c[0].x) * dv,
                                          c[0].z + (c[i + 1].z - c[0].z) * du + (c[i + 2].z - c[0].z) * dv});
                    }
        }
        for (auto const& circle : circles)
            for (int k = 0; k < 120; ++k)
            {
                double const angle = k * 3.141592653589793 / 60.0;
                XZ const p = {circle.first.x + circle.second * std::cos(angle),
                              circle.first.z + circle.second * std::sin(angle)};
                if (OnPoly(mesh, ref, p, 1e-9))
                    points.push_back(p);
            }
        for (XZ const& p : points)
            if (InRegion(mesh, region, ref, p, 0.0))
                samples.push_back(PlaceOf(mesh, ref, p));
    }
    if (samples.size() > most)
    {
        std::vector<Place> fewer;
        for (std::size_t i = 0; i < most; ++i)
            fewer.push_back(samples[i * samples.size() / most]);
        samples.swap(fewer);
    }
    return samples;
}

// The reference's cheapest way to any of the places with its height price: one question per price.
double RegionBest(Reference& reference, Region const& region, Place const& start, std::vector<Place> const& places,
                  double penalty, WaterRule rule, std::uint32_t counted)
{
    std::map<double, std::vector<Place>> byPrice;
    for (Place const& place : places)
        byPrice[HeightPrice(region, place.pos[1])].push_back(place);
    double best = std::numeric_limits<double>::infinity();
    for (auto const& group : byPrice)
    {
        Answer const way = reference.Solve(start, group.second, penalty, rule, counted);
        if (way.status == Status::FOUND)
            best = std::min(best, way.cost + group.first);
    }
    return best;
}

// The reachable floor point nearest the centre on the map, by the reference: the polygons' nearest points in the
// order of their distance, the first the reference reaches. Its distance, or infinity.
double ShortReference(BuiltMesh const& mesh, FilterKind kind, Reference& reference, Region const& region,
                      Place const& start, double penalty)
{
    XZ const centre = mesh.MapOf(region.centre);
    std::vector<std::pair<double, Place>> nearest;
    for (dtPolyRef ref : mesh.polys)
    {
        if (!Passes(mesh, kind, ref) || IsConnection(mesh, ref))
            continue;
        std::vector<XZ> const c = Corners(mesh, ref);
        XZ best = c[0];
        if (OnPoly(mesh, ref, centre, 0.0))
            best = centre;
        else
            for (std::size_t i = 0; i < c.size(); ++i)
            {
                XZ const a = c[i];
                XZ const b = c[(i + 1) % c.size()];
                double const len2 = (b.x - a.x) * (b.x - a.x) + (b.z - a.z) * (b.z - a.z);
                double const t = len2 > 0.0 ? std::clamp(((centre.x - a.x) * (b.x - a.x) + (centre.z - a.z) *
                                                          (b.z - a.z)) / len2, 0.0, 1.0)
                                            : 0.0;
                XZ const p = {a.x + t * (b.x - a.x), a.z + t * (b.z - a.z)};
                if (Dist(p, centre) < Dist(best, centre))
                    best = p;
            }
        nearest.push_back({Dist(best, centre), PlaceOf(mesh, ref, best)});
    }
    std::sort(nearest.begin(), nearest.end(), [](auto const& l, auto const& r) { return l.first < r.first; });
    for (auto const& one : nearest)
        if (reference.Solve(start, {one.second}, penalty).status == Status::FOUND)
            return one.first;
    return std::numeric_limits<double>::infinity();
}

struct RegionQuestion
{
    std::string name;
    BuiltMesh const* mesh = nullptr;
    FilterKind filter = FilterKind::BOTS;
    Place start;
    Region region;
    double penalty = PENALTY;
    WaterRule rule = WaterRule::FLAT;
    std::uint32_t counted = 3;
    bool pieces = false;
};

Answer AskRegion(RegionQuestion const& q)
{
    Settings settings;
    settings.filter = &FilterOf(q.filter);
    settings.waterEntryPenalty = q.penalty;
    settings.waterRule = q.rule;
    settings.waterEntriesCounted = q.counted;
    Pieces const pieces = BuildPieces(*q.mesh->nav, *settings.filter);
    Rims const rims = BuildRims(*q.mesh->nav);
    return FindRegion(*q.mesh->nav, settings, q.start, q.region, q.pieces ? &pieces : nullptr, &rims);
}

// The region invariant: an end that lies in the region at the cost of the reference's way to it, its side price
// included, and no sampled point of the region cheaper; SHORT only when the reference reaches no sampled point, then
// at the reachable point nearest the centre. Empty: green.
std::string JudgeRegion(RegionQuestion const& q, Reference& reference, Answer const& got)
{
    std::vector<Place> samples = RegionSamples(*q.mesh, q.filter, q.region, 400);
    double const sampled = RegionBest(reference, q.region, q.start, samples, q.penalty, q.rule, q.counted);
    std::string const told = std::string(Name(got.status)) + ", cost " + Num(got.cost) + ", the samples' best " +
                             Num(sampled) + " of " + std::to_string(samples.size());
    if (got.status != Status::FOUND && got.status != Status::SHORT)
        return (std::isfinite(sampled) ? "no end, but the reference reaches the region: "
                                       : "no end, where the nearest point the start reaches is the answer: ") +
               told;
    if (got.points.size() < 2 || got.polys.empty())
        return "an answer without points: " + told;
    PathPoint const& last = got.points.back();
    XZ const end = q.mesh->MapOf(last.pos);
    dtPolyRef const endPoly = got.polys.back();
    if (std::fabs(GroundAt(*q.mesh, endPoly, end) - last.pos[1]) > 0.01)
        return "the end does not lie on its polygon's ground: " + told;
    // the reference's way to the end, at the end's own price; positions as floats hold them (0.002 yd)
    double const slack = 2e-3;
    Answer const way = reference.Solve(q.start, {PlaceOf(*q.mesh, endPoly, end)}, q.penalty, q.rule, q.counted);
    double const own = way.status == Status::FOUND ? way.cost + got.endPrice : std::numeric_limits<double>::infinity();
    if (got.status == Status::FOUND)
    {
        std::string const miss = RegionMiss(*q.mesh, q.region, endPoly, end, slack);
        if (!miss.empty())
            return "the end lies outside the region (" + miss + "): " + told;
        // the height's price at the end's ground, as the search worked its height out (within a thousandth of a yard)
        double const height = HeightPrice(q.region, GroundAt(*q.mesh, endPoly, end));
        double const heightSlack = 1e-6 + q.region.heightPrice * 1e-3;
        if (got.endPrice < height - heightSlack || got.endPrice > height + heightSlack)
            return "the end's price is not its height's: " + told;
        if (!(std::fabs(own - got.cost) <= 0.01))
            return "the reference's way to the end costs " + Num(own) + ": " + told;
        if (got.cost > sampled + 0.01)
            return "a sampled point is cheaper: " + told;
        return "";
    }
    if (std::isfinite(sampled))
        return "short, but the reference reaches the region: " + told;
    double const nearest = ShortReference(*q.mesh, q.filter, reference, q.region, q.start, q.penalty);
    double const d = Dist(end, q.mesh->MapOf(q.region.centre));
    if (std::fabs(d - nearest) > 0.01)
        return "short at " + Num(d) + " yd from the centre, the reference's nearest " + Num(nearest) + ": " + told;
    if (!(std::fabs(own - got.cost) <= 0.01) || got.endPrice != 0.0)
        return "short, the reference's way to the end costs " + Num(own) + ": " + told;
    return "";
}

// ---------------------------------------------------------------------------------------------------------------
// Listed ends (Region::points, pathing PA.55) and the floor grid that gives them (FloorGrid.h)
// ---------------------------------------------------------------------------------------------------------------

using Query = std::unique_ptr<dtNavMeshQuery, decltype(&dtFreeNavMeshQuery)>;

Query QueryOf(BuiltMesh const& mesh)
{
    Query query(dtAllocNavMeshQuery(), dtFreeNavMeshQuery);
    if (query && dtStatusFailed(query->init(mesh.nav, 16)))
        query.reset();
    return query;
}

// The floor grid of a region's ring and band
Acore::FloorGrid::Grid GridOf(Region const& region, double step, double offsetX, double offsetZ)
{
    Acore::FloorGrid::Grid grid;
    std::copy(region.centre, region.centre + 3, grid.centre);
    grid.least = region.least;
    grid.greatest = region.greatest;
    grid.below = region.below;
    grid.above = region.above;
    grid.step = step;
    grid.offset[0] = offsetX;
    grid.offset[1] = offsetZ;
    return grid;
}

double Area(std::vector<XZ> const& corners)
{
    double twice = 0.0;
    for (std::size_t i = 0; i < corners.size(); ++i)
    {
        XZ const a = corners[i];
        XZ const b = corners[(i + 1) % corners.size()];
        twice += a.x * b.z - b.x * a.z;
    }
    return twice / 2.0;
}

bool SamePoints(std::vector<Acore::FloorGrid::Point> const& l, std::vector<Acore::FloorGrid::Point> const& r)
{
    if (l.size() != r.size())
        return false;
    for (std::size_t i = 0; i < l.size(); ++i)
        if (l[i].ref != r[i].ref || std::memcmp(l[i].pos, r[i].pos, sizeof(l[i].pos)) != 0)
            return false;
    return true;
}

// The floor grid against the test's own reading of its contract: every point a lattice point in the ring and the band
// (on its stored floats), on a polygon the filter passes that has area, on that polygon's ground; one per cell and
// storey; and every lattice point of the ring that such a polygon holds clearly (a millionth of a yard inside its
// sides, its ground a thousandth inside the band) has a point of its cell at most a storey's gap under that ground.
// Empty: green.
std::string JudgeGrid(BuiltMesh const& mesh, FilterKind kind, Acore::FloorGrid::Grid const& grid,
                      std::vector<Acore::FloorGrid::Point> const& got)
{
    double const cx = grid.centre[0];
    double const cz = grid.centre[2];
    double const low = static_cast<double>(grid.centre[1]) - grid.below;
    double const high = static_cast<double>(grid.centre[1]) + grid.above;
    auto const lattice = [&](long long i, long long j, float& x, float& z)
    {
        x = static_cast<float>(cx + grid.offset[0] + static_cast<double>(i) * grid.step);
        z = static_cast<float>(cz + grid.offset[1] + static_cast<double>(j) * grid.step);
    };
    auto const across = [&](float x, float z)
    {
        double const dx = static_cast<double>(x) - cx;
        double const dz = static_cast<double>(z) - cz;
        return std::sqrt(dx * dx + dz * dz);
    };
    std::map<std::pair<long long, long long>, std::vector<double>> cells;
    for (std::size_t k = 0; k < got.size(); ++k)
    {
        Acore::FloorGrid::Point const& p = got[k];
        XZ const at = mesh.MapOf(p.pos);
        std::string const which = "point " + std::to_string(k) + " (" + Num(at.x) + ", " + Num(at.z) + ", h " +
                                  Num(p.pos[1] - mesh.origin[1]) + ")";
        long long const i = std::llround((p.pos[0] - cx - grid.offset[0]) / grid.step);
        long long const j = std::llround((p.pos[2] - cz - grid.offset[1]) / grid.step);
        float x = 0.0f;
        float z = 0.0f;
        lattice(i, j, x, z);
        if (p.pos[0] != x || p.pos[2] != z)
            return which + " is no lattice point";
        double const d = across(x, z);
        if (d < grid.least || d > grid.greatest)
            return which + " lies off the ring, " + Num(d) + " yd from the centre";
        if (p.pos[1] < low || p.pos[1] > high)
            return which + " lies off the band";
        if (!Passes(mesh, kind, p.ref) || IsConnection(mesh, p.ref))
            return which + " lies on a polygon the filter leaves out";
        std::vector<XZ> const corners = Corners(mesh, p.ref);
        if (corners.size() < 3 || std::fabs(Area(corners)) <= 1e-9 || !OnPoly(mesh, p.ref, at, 1e-6))
            return which + " lies off its polygon";
        if (std::fabs(GroundAt(mesh, p.ref, at) - p.pos[1]) > 1e-3)
            return which + " does not lie on its polygon's ground (" + Num(GroundAt(mesh, p.ref, at)) + ")";
        cells[{i, j}].push_back(p.pos[1]);
    }
    for (auto& cell : cells)
    {
        std::sort(cell.second.begin(), cell.second.end());
        for (std::size_t k = 1; k < cell.second.size(); ++k)
            if (cell.second[k] - cell.second[k - 1] < Acore::FloorGrid::STOREY_APART)
                return "two points of one storey in cell (" + std::to_string(cell.first.first) + ", " +
                       std::to_string(cell.first.second) + ")";
    }
    struct Floor
    {
        dtPolyRef ref;
        std::vector<XZ> corners;
        XZ low;
        XZ high;
    };
    std::vector<Floor> floors;
    for (dtPolyRef ref : mesh.polys)
    {
        if (!Passes(mesh, kind, ref) || IsConnection(mesh, ref))
            continue;
        Floor floor{ref, Corners(mesh, ref), {0.0, 0.0}, {0.0, 0.0}};
        if (floor.corners.size() < 3 || std::fabs(Area(floor.corners)) <= 1e-9)
            continue;
        floor.low = floor.high = floor.corners[0];
        for (XZ const& c : floor.corners)
        {
            floor.low = {std::min(floor.low.x, c.x), std::min(floor.low.z, c.z)};
            floor.high = {std::max(floor.high.x, c.x), std::max(floor.high.z, c.z)};
        }
        floors.push_back(floor);
    }
    long long const n = static_cast<long long>(std::ceil(grid.greatest / grid.step)) + 1;
    for (long long i = -n; i <= n; ++i)
        for (long long j = -n; j <= n; ++j)
        {
            float x = 0.0f;
            float z = 0.0f;
            lattice(i, j, x, z);
            double const d = across(x, z);
            if (d < grid.least || d > grid.greatest)
                continue;
            XZ const at = {static_cast<double>(x) - mesh.origin[0], static_cast<double>(z) - mesh.origin[2]};
            for (Floor const& floor : floors)
            {
                if (at.x < floor.low.x || at.x > floor.high.x || at.z < floor.low.z || at.z > floor.high.z ||
                    !OnPoly(mesh, floor.ref, at, 0.0))
                    continue;
                bool clear = true;
                for (std::size_t c = 0; c < floor.corners.size(); ++c)
                    clear = clear &&
                            DistToSegment(at, floor.corners[c], floor.corners[(c + 1) % floor.corners.size()]) > 1e-6;
                double const h = GroundAt(mesh, floor.ref, at);
                if (!clear || h < low + 1e-3 || h > high - 1e-3)
                    continue;
                auto const found = cells.find({i, j});
                bool covered = false;
                if (found != cells.end())
                    for (double g : found->second)
                        covered = covered || (g <= h + 1e-3 && h - g < Acore::FloorGrid::STOREY_APART + 1e-3);
                if (!covered)
                    return "the lattice point (" + Num(at.x) + ", " + Num(at.z) + ") on a floor at h " +
                           Num(h - mesh.origin[1]) + " has no point";
            }
        }
    return "";
}

// How a listed point lies in the region by the test's reading, on its own height: in (the annulus and the band
// within `slack`, the occupants exactly), and its least distance to an occupant's circle and, with `edges`, to the
// annulus's and the band's edges, so a question keeps no point whose reading a float could turn
bool ListedIn(BuiltMesh const& mesh, Region const& region, Place const& point, double slack, bool edges, double& gap)
{
    double const d = Dist(mesh.MapOf(point.pos), mesh.MapOf(region.centre));
    double const h = point.pos[1];
    double const low = static_cast<double>(region.centre[1]) - region.below;
    double const high = static_cast<double>(region.centre[1]) + region.above;
    bool in = d >= region.least - slack && d <= region.greatest + slack && h >= low - slack && h <= high + slack;
    gap = std::numeric_limits<double>::infinity();
    if (edges)
        gap = std::min({std::fabs(d - region.least), std::fabs(d - region.greatest), std::fabs(h - low),
                        std::fabs(h - high)});
    for (Region::Occupant const& occupant : region.occupants)
    {
        double const apart = Dist(mesh.MapOf(point.pos), mesh.MapOf(occupant.pos));
        in = in && apart >= occupant.apart;
        gap = std::min(gap, std::fabs(apart - occupant.apart));
    }
    return in;
}

// The listed-ends invariant: the end is a listed point that lies in the region, at the cost of the reference's
// cheapest way to any of those, never below the region's own answer `exact` (no height price in these questions);
// SHORT only when the reference reaches none of them, then as the region's own SHORT. Empty: green.
std::string JudgeListed(RegionQuestion const& q, Reference& reference, Answer const& got, Answer const& exact)
{
    std::vector<Place> passing;
    for (Place const& point : q.region.points)
    {
        double gap = 0.0;
        if (ListedIn(*q.mesh, q.region, point, 1e-9, false, gap))
            passing.push_back(point);
    }
    double const best = passing.empty()
                            ? std::numeric_limits<double>::infinity()
                            : RegionBest(reference, q.region, q.start, passing, q.penalty, q.rule, q.counted);
    std::string const told = std::string(Name(got.status)) + ", cost " + Num(got.cost) + ", the listed points' best " +
                             Num(best) + " of " + std::to_string(passing.size()) + " in the region, " +
                             std::to_string(q.region.points.size()) + " listed; the region's own " +
                             Name(exact.status) + ", cost " + Num(exact.cost);
    if (got.status != Status::FOUND && got.status != Status::SHORT)
        return (std::isfinite(best) ? "no end, but the reference reaches a listed point: "
                                    : "no end, where the nearest point the start reaches is the answer: ") +
               told;
    if (got.points.size() < 2 || got.polys.empty())
        return "an answer without points: " + told;
    PathPoint const& last = got.points.back();
    if (got.status == Status::FOUND)
    {
        if (!std::isfinite(best))
            return "found, but the reference reaches no listed point of the region: " + told;
        bool listed = false;
        for (Place const& point : passing)
            listed = listed || (point.ref == got.polys.back() && std::fabs(point.pos[0] - last.pos[0]) <= 1e-4 &&
                                std::fabs(point.pos[1] - last.pos[1]) <= 1e-4 &&
                                std::fabs(point.pos[2] - last.pos[2]) <= 1e-4);
        if (!listed)
            return "the end is no listed point of the region: " + told;
        if (std::fabs(got.cost - best) > 0.01)
            return "not the cheapest listed point: " + told;
        if (exact.status != Status::FOUND || got.cost < exact.cost - 0.01)
            return "cheaper than the region's own answer: " + told;
        return "";
    }
    if (std::isfinite(best))
        return "short, but the reference reaches a listed point: " + told;
    double const nearest = ShortReference(*q.mesh, q.filter, reference, q.region, q.start, q.penalty);
    double const d = Dist(q.mesh->MapOf(last.pos), q.mesh->MapOf(q.region.centre));
    if (std::fabs(d - nearest) > 0.01)
        return "short at " + Num(d) + " yd from the centre, the reference's nearest " + Num(nearest) + ": " + told;
    return "";
}

// One region question as --mesh K tells it: the question, the search's way and the reference's way to its end
void TellRegion(RegionQuestion const& q, Reference& reference, Answer const& got)
{
    BuiltMesh const& mesh = *q.mesh;
    auto const at = [&mesh](float const* pos)
    {
        XZ const p = mesh.MapOf(pos);
        return "(" + Num(p.x) + ", " + Num(p.z) + ", h " + Num(pos[1]) + ")";
    };
    auto const way = [&mesh](Answer const& a)
    {
        std::string text = std::string(Name(a.status)) + ", cost " + Num(a.cost) + ", " +
                           std::to_string(a.waterEntries.size()) + " entries, by";
        for (PathPoint const& point : a.points)
        {
            XZ const p = mesh.MapOf(point.pos);
            text += " (" + Num(p.x) + ", " + Num(p.z) + ")";
        }
        return text;
    };
    Region const& r = q.region;
    std::cout << "  " << (q.filter == FilterKind::BOTS ? "the bots' filter" : "every polygon") << ", rule "
              << static_cast<int>(q.rule) << ", " << Num(q.penalty) << " yd per entry, counted " << q.counted
              << (q.pieces ? ", with the pieces" : "") << "\n  from " << at(q.start.pos) << "\n  centre "
              << at(r.centre) << ", " << Num(r.least) << " to " << Num(r.greatest) << " yd, band " << Num(r.below)
              << " below, " << Num(r.above) << " above\n";
    for (Region::Occupant const& one : r.occupants)
        std::cout << "  occupant " << at(one.pos) << ", apart " << Num(one.apart) << "\n";
    std::cout << "  search: " << way(got) << ", end price " << Num(got.endPrice) << "\n";
    if (!got.points.empty() && !got.polys.empty())
    {
        Place const end = PlaceOf(mesh, got.polys.back(), mesh.MapOf(got.points.back().pos));
        std::cout << "  reference to its end: " << way(reference.Solve(q.start, {end}, q.penalty, q.rule, q.counted))
                  << "\n";
        Settings settings;
        settings.filter = &FilterOf(q.filter);
        settings.waterEntryPenalty = q.penalty;
        settings.waterRule = q.rule;
        settings.waterEntriesCounted = q.counted;
        std::cout << "  FindPath to its end: " << way(FindPath(*mesh.nav, settings, q.start, end)) << "\n";
        auto const index = [&mesh](dtPolyRef ref)
        { return std::find(mesh.polys.begin(), mesh.polys.end(), ref) - mesh.polys.begin(); };
        std::cout << "  start polygon " << index(q.start.ref) << ", end polygon " << index(end.ref) << "\n";
    }
}

struct Options
{
    std::uint64_t seed = 20261129;
    int meshes = 300;
    int wet = -1;      // random worlds with water under the mesh; -1: a third of meshes
    int replay = -1;   // only this mesh, told in full
    int sampled = 50;  // on so many of the meshes the reference is held against the coarse second answer
    int reds = 5;      // so many red random questions are told
    // the water rule each random question is asked under a second time: 1 AT_MOST, 2 HALVING, 3 GOAL_FREE; -1: each
    // mesh one of the three by its number; 0: none
    int rule = -1;
    // the fields under the water rules are asked outward too, with so many times the flat bound as the limit; a
    // measurement (millions of nodes), no part of the test
    int fieldOutward = 0;
};

// The questions asked backwards (AskBackwards).
struct BackwardsTally
{
    int asked = 0;
    int red = 0;
    int pairs = 0;      // a goal and one start
    int apart = 0;      // of those: no way leads from the start to the goal
    int oneWay = 0;     // a way leads there and none back
    int otherCost = 0;  // the way back costs another sum
    int entering = 0;   // the way makes entries into water
    int connected = 0;  // it walks a connection
    int turned = 0;     // goals whose cheapest listed start is another one for the prices, asked backwards
    int turnedOut = 0;  // the same asked forwards
    int regions = 0;    // regions round one of the starts: FOUND
    int regionShort = 0;
    int rules[4] = {0, 0, 0, 0};  // pairs with several entries, by water rule
};

// The questions to a list of places with prices, both ways (AskPriced).
struct PricedTally
{
    int asked = 0;
    int red = 0;
    int places = 0;
    int none = 0;      // directions in which no place is reached
    int aimed = 0;     // questions whose start lies outside the region: the estimate leads there
    int turned = 0;    // directions in which the prices change the cheapest place
    int leftOut = 0;   // with every price left out a dearer place is taken
    int takenOff = 0;  // with the prices taken off instead of added a dearer place is taken
};

struct RandomTally
{
    void Fault(std::string const& what)
    {
        if (++faults <= 20)
            std::cout << "FAIL: " << what << "\n";
    }

    int meshes = 0;
    int questions = 0;
    int ways = 0;
    int noWay = 0;
    int badInput = 0;
    int green = 0;
    int red = 0;
    int faults = 0;
    int sampled = 0;                // questions held against the coarse second answer
    double gap = 0.0;               // the farthest it lay above the reference's, yards
    std::vector<std::string> reds;  // the first few
    int nudgedMeshes = 0;           // meshes built a second time with a tile off its place
    int nudgedGreen = 0;            // the same questions on them, against the plain mesh's reference
    int nudgedRed = 0;
    int bentMeshes = 0;  // long walls that are not quite straight (MakeBent), and their questions
    int bentGreen = 0;
    int bentRed = 0;
    int bentTurning = 0;  // the reference's way turns on the bent line
    // the questions again under AT_MOST, HALVING, GOAL_FREE: against the reference under that rule; and on how many
    // the reference's answer costs less than under the flat rule, and is another way
    int ruleGreen[3] = {0, 0, 0};
    int ruleRed[3] = {0, 0, 0};
    int ruleCheaper[3] = {0, 0, 0};
    int ruleOtherWay[3] = {0, 0, 0};
    int ruleEntries[3] = {0, 0, 0};  // the reference's way makes more than one entry
    // meshes that hold: several tiles, a doorway over part of an edge, a doorway that ends inside an edge, a link
    // that leads one way, a vertex where a side goes straight on, water, polygons the bots' filter leaves out, two
    // floors, a polygon without area, connections
    int severalTiles = 0;
    int partDoorways = 0;
    int strangerEnds = 0;
    int oneWay = 0;
    int straight = 0;
    int wet = 0;
    int leftOut = 0;
    int floors = 0;
    int flat = 0;
    int connections = 0;
    // ways of the reference that: turn, enter water, cross a tile border, walk a connection
    int turning = 0;
    int entering = 0;
    int overBorders = 0;
    int overConnections = 0;
    // FindRegion's questions: green, red, and the search's answers FOUND and SHORT
    int regions = 0;
    int regionGreen = 0;
    int regionRed = 0;
    int regionFound = 0;
    int regionShort = 0;
    // the floor grids of those questions (JudgeGrid), and the questions again with listed ends (JudgeListed): green,
    // red, the answers, the nodes made beside the region's own, and how often more than four times as many
    int grids = 0;
    int gridGreen = 0;
    int gridRed = 0;
    int listed = 0;
    int listedGreen = 0;
    int listedRed = 0;
    int listedFound = 0;
    int listedShort = 0;
    std::uint64_t listedNodes = 0;
    std::uint64_t exactNodes = 0;
    int listedHeavy = 0;
    int listedHeavyShort = 0;   // of those: SHORT where the region's own answer is FOUND
    int listedHeavyDearer = 0;  // FOUND more than a yard dearer than the region's own
    // the questions round walls: green, red, and what the answers were: a way of another cost than without walls, a
    // way that ignored them, a region's SHORT round them, no way
    int wallGreen = 0;
    int wallRed = 0;
    int wallDearer = 0;
    int wallIgnored = 0;
    int wallShort = 0;
    int wallNoWay = 0;
    BackwardsTally backwards;
    BackwardsTally movedBackwards;  // on the copies with a tile off its place
    PricedTally priced;
};

constexpr int RANDOM_QUESTIONS = 8;  // per mesh; the last two outward
constexpr int RANDOM_WALLS = 4;      // per mesh: questions round walls, every second one to a region
constexpr int RANDOM_REGIONS = 2;    // per mesh: FindRegion's questions
constexpr int BACKWARDS_QUESTIONS = 2;  // per mesh and moved copy: a goal and its starts, asked backwards
constexpr int PRICED_QUESTIONS = 2;     // per mesh: a place and 1 to PRICED_PLACES places with prices, both ways
constexpr int PRICED_PLACES = 20;

// The mean of a polygon's vertices: what a wall is asked with (Walls::wall).
std::array<float, 3> CentreOf(BuiltMesh const& mesh, dtPolyRef ref)
{
    dtMeshTile const* tile = nullptr;
    dtPoly const* poly = PolyOf(*mesh.nav, ref, &tile);
    std::array<float, 3> centre = {0.0f, 0.0f, 0.0f};
    for (int i = 0; poly && i < poly->vertCount; ++i)
        for (std::size_t axis = 0; axis < 3; ++axis)
            centre[axis] += tile->verts[poly->verts[i] * 3 + axis] / static_cast<float>(poly->vertCount);
    return centre;
}

// The plain search's answers to a question round walls: with the walled polygons painted as no floor, and without
// walls. What the search round walls answers must be the first where that is a way, else the second.
std::string JudgeWalls(Answer const& got, Answer const& painted, Answer const& plain,
                       std::vector<dtPolyRef> const& walled, Region const* region)
{
    std::string const told = std::string(Name(got.status)) + " " + Num(got.cost) +
                             (got.ignoredWalls ? " ignored" : "") + ", painted " + Name(painted.status) + " " +
                             Num(painted.cost) + ", plain " + Name(plain.status) + " " + Num(plain.cost);
    bool const round =
        painted.status == Status::FOUND || (painted.status == Status::SHORT && plain.status != Status::FOUND);
    Answer const& want = round ? painted : plain;
    bool const way = want.status == Status::FOUND || want.status == Status::SHORT;
    if (got.status != want.status)
        return "another status: " + told;
    if (got.ignoredWalls != (way && !round))
        return "ignoredWalls is wrong: " + told;
    if (round)
        for (dtPolyRef ref : got.polys)
            if (std::find(walled.begin(), walled.end(), ref) != walled.end())
                return "crosses a wall: " + told;
    if (want.status == Status::FOUND && std::fabs(got.cost - want.cost) > 0.01)
        return "another cost: " + told;
    if (want.status == Status::SHORT)
    {
        // several points may lie equally near the centre: the distance is the same
        auto const off = [region](Answer const& a)
        { return std::hypot(a.points.back().pos[0] - region->centre[0], a.points.back().pos[2] - region->centre[2]); };
        if (std::fabs(off(got) - off(want)) > 0.01)
            return "ends " + Num(off(got)) + " yd off the centre, not " + Num(off(want)) + ": " + told;
    }
    return "";
}

// Questions round walls on one random mesh, from numbers of their own: a disc round a polygon's centre is walled.
void AskRandomWalls(Options const& options, std::string const& label, std::uint64_t seed, BuiltMesh const& mesh,
                    RandomTally& tally)
{
    std::vector<dtPolyRef> floor;
    for (dtPolyRef ref : mesh.polys)
        if (Passes(mesh, FilterKind::BOTS, ref))
            floor.push_back(ref);
    if (floor.empty())
        return;
    Rng rng(seed ^ 0x2545f4914f6cdd1dull);
    Settings settings;
    settings.filter = &FilterOf(FilterKind::BOTS);
    settings.waterFlags = WATER;
    Pieces const pieces = BuildPieces(*mesh.nav, *settings.filter);
    Rims const rims = BuildRims(*mesh.nav);
    for (int q = 0; q < RANDOM_WALLS; ++q)
    {
        std::array<float, 3> const middle = CentreOf(mesh, floor[rng.Below(Size(floor))]);
        double const radius = 1.0 + 14.0 * rng.Unit();
        Walls walls;
        walls.wall = [middle, radius](float const* centre)
        { return std::hypot(centre[0] - middle[0], centre[2] - middle[2]) <= radius; };
        std::vector<dtPolyRef> walled;
        for (std::vector<dtPolyRef> const* list : {&mesh.polys, &mesh.cons})
            for (dtPolyRef ref : *list)
                if (walls.wall(CentreOf(mesh, ref).data()))
                    walled.push_back(ref);

        Place const start = RandomPlace(rng, mesh, floor[rng.Below(Size(floor))]);
        Place const goal = RandomPlace(rng, mesh, floor[rng.Below(Size(floor))]);
        Region region;
        std::copy(goal.pos, goal.pos + 3, region.centre);
        region.greatest = 0.5 + 3.0 * rng.Unit();
        region.below = region.above = 2.0;
        bool const toRegion = q % 2 != 0;
        Pieces const* handed = rng.Chance(50) ? &pieces : nullptr;
        // the second ask is the plain search with the pieces handed in; painted polygons have other pieces
        auto const plainly = [&](Pieces const* its)
        {
            return toRegion ? FindRegion(*mesh.nav, settings, start, region, its, &rims)
                            : FindPath(*mesh.nav, settings, start, goal, its, &rims);
        };
        Answer const got = toRegion ? FindRegion(*mesh.nav, settings, walls, start, region, handed, &rims)
                                    : FindPath(*mesh.nav, settings, walls, start, goal, handed, &rims);
        Answer const plain = plainly(handed);
        // the region again backwards: the pieces are those of the floor without walls, whatever is painted
        Settings back = settings;
        back.backwards = true;
        Answer const gotBack = FindRegion(*mesh.nav, back, walls, start, region, &pieces, &rims);
        Answer const plainBack = FindRegion(*mesh.nav, back, start, region, &pieces, &rims);
        std::vector<unsigned short> flags;
        for (dtPolyRef ref : walled)
        {
            flags.push_back(PolyOf(*mesh.nav, ref)->flags);
            mesh.nav->setPolyFlags(ref, 0);
        }
        Answer const painted = plainly(nullptr);
        Pieces const paintedPieces = BuildPieces(*mesh.nav, *settings.filter);
        Answer const paintedBack = FindRegion(*mesh.nav, back, start, region, &paintedPieces, &rims);
        for (std::size_t i = 0; i < walled.size(); ++i)
            mesh.nav->setPolyFlags(walled[i], flags[i]);

        std::string why = JudgeWalls(got, painted, plain, walled, &region);
        if (why.empty() && toRegion && got.status == Status::NO_CONNECTION)
            why = "no end, where the nearest point the start reaches is the answer";
        if (why.empty() && toRegion)
        {
            why = JudgeWalls(gotBack, paintedBack, plainBack, walled, &region);
            if (!why.empty())
                why = "backwards: " + why;
        }
        tally.wallDearer += got.status == Status::FOUND && !got.ignoredWalls && got.cost > plain.cost + 0.01 ? 1 : 0;
        tally.wallIgnored += got.ignoredWalls ? 1 : 0;
        tally.wallShort += got.status == Status::SHORT && !got.ignoredWalls ? 1 : 0;
        tally.wallNoWay += got.points.empty() ? 1 : 0;
        if (why.empty())
            ++tally.wallGreen;
        else if (++tally.wallRed <= options.reds)
            tally.reds.push_back(label + ", walls " + std::to_string(q) + (toRegion ? " (region" : " (goal") +
                                 (handed ? ", with the pieces): " : "): ") + why);
    }
}

// Rule 12 on one mesh: a goal and one to five starts drawn among the polygons, under a drawn water rule. The answers
// backwards from the goal are held against FindPath from each start to it: each start alone (FindNearest), the nearest,
// all in their order (FindNearestEnds), as a region's listed points with a height price or none and prices of their
// own, and a region round one of the starts, whose own end is asked forwards. The priced points are asked forwards from
// the goal too, against FindPath from it to each. Empty: green.
std::string AskBackwards(Rng& rng, BuiltMesh const& mesh, FilterKind kind, Pieces const& pieces,
                         std::vector<dtPolyRef> const& grounds, BackwardsTally& tally)
{
    constexpr double SAME = 0.01;
    constexpr double NONE_LEADS = std::numeric_limits<double>::infinity();
    static constexpr WaterRule RULES[4] = {WaterRule::FLAT, WaterRule::AT_MOST, WaterRule::HALVING,
                                           WaterRule::GOAL_FREE};
    static constexpr double PENALTIES[4] = {3.0, 8.0, 20.0, 40.0};
    dtNavMesh const& nav = *mesh.nav;
    auto const place = [&]()
    {
        Place at = RandomPlace(rng, mesh, grounds[rng.Below(Size(grounds))]);
        at.pos[1] = static_cast<float>(GroundAt(mesh, at.ref, mesh.MapOf(at.pos)));
        return at;
    };
    int const rule = rng.Below(4);
    Settings settings;
    settings.filter = &FilterOf(kind);
    settings.waterFlags = WATER;
    settings.waterRule = RULES[rule];
    settings.waterEntryPenalty = PENALTIES[rng.Below(4)];
    settings.waterEntriesCounted = 1 + static_cast<std::uint32_t>(rng.Below(3));
    Settings back = settings;
    back.backwards = true;
    ++tally.asked;

    Place const goal = place();
    std::vector<Place> starts;
    for (int i = 1 + rng.Below(5); i > 0; --i)
        starts.push_back(place());
    std::string const under = std::string(", under ") + Name(settings.waterRule) + " at " +
                              Num(settings.waterEntryPenalty) + ", " + std::to_string(settings.waterEntriesCounted) +
                              " counted";

    // what an answer backwards says of its own end: a way of its entries, and of the cost FindPath gives from that end
    auto const own = [&](Answer const& got)
    {
        if (got.points.size() < 2 || got.polys.empty() || got.polys.front() != goal.ref)
            return std::string("no way from the goal on");
        if (std::fabs(got.cost - got.endPrice - got.mapLength -
                      EntriesCost(settings.waterRule, settings.waterEntriesCounted, settings.waterEntryPenalty,
                                  got.waterEntries.size(), Wet(mesh, goal.ref))) > 1e-6)
            return std::string("the cost is not its length and entries");
        for (WaterEntry const& entry : got.waterEntries)
            if (Wet(mesh, entry.from) || !Wet(mesh, entry.into))
                return std::string("an entry that is none");
        Place end;
        end.ref = got.polys.back();
        std::copy(got.points.back().pos, got.points.back().pos + 3, end.pos);
        Answer const there = FindPath(nav, settings, end, goal, &pieces);
        if (there.status != Status::FOUND || std::fabs(there.cost - (got.cost - got.endPrice)) > SAME)
            return "its end's way costs " + Num(got.cost - got.endPrice) + ", forwards " + Name(there.status) + " " +
                   Num(there.cost);
        return std::string();
    };

    std::vector<double> costs;
    std::vector<double> costsOut;  // from the goal to each start
    double least = NONE_LEADS;
    std::size_t leading = 0;
    for (std::size_t i = 0; i < starts.size(); ++i)
    {
        Answer const there = FindPath(nav, settings, starts[i], goal, &pieces);
        bool const leads = there.status == Status::FOUND;
        costs.push_back(leads ? there.cost : NONE_LEADS);
        least = std::min(least, costs.back());
        leading += leads ? 1 : 0;
        Answer const returns = FindPath(nav, settings, goal, starts[i], &pieces);
        costsOut.push_back(returns.status == Status::FOUND ? returns.cost : NONE_LEADS);
        ++tally.pairs;
        tally.apart += leads ? 0 : 1;
        tally.oneWay += leads && returns.status == Status::NO_CONNECTION ? 1 : 0;
        tally.otherCost += leads && returns.status == Status::FOUND && std::fabs(returns.cost - there.cost) > SAME;
        tally.entering += there.waterEntries.empty() ? 0 : 1;
        tally.rules[rule] += there.waterEntries.size() > 1 ? 1 : 0;
        for (PathPoint const& point : there.points)
            if (point.kind == PointKind::CONNECTION_START)
            {
                ++tally.connected;
                break;
            }

        Answer const got = FindNearest(nav, back, goal, {starts[i]}, &pieces);
        if (got.status != there.status || (leads && std::fabs(got.cost - there.cost) > SAME))
            return "start " + std::to_string(i) + ": " + Name(got.status) + " " + Num(got.cost) + " backwards, " +
                   Name(there.status) + " " + Num(there.cost) + " forwards" + under;
        std::string const why = leads ? own(got) : "";
        if (!why.empty())
            return "start " + std::to_string(i) + ": " + why + under;
    }

    Answer const nearest = FindNearest(nav, back, goal, starts, &pieces);
    if (nearest.status != (leading ? Status::FOUND : Status::NO_CONNECTION) ||
        (leading && std::fabs(nearest.cost - least) > SAME))
        return std::string("the nearest: ") + Name(nearest.status) + " " + Num(nearest.cost) + ", forwards " +
               Num(least) + under;
    NearestEnds const all = FindNearestEnds(nav, back, goal, starts, starts.size(), 1e9, &pieces);
    if (all.ends.size() != leading)
        return std::to_string(all.ends.size()) + " starts of " + std::to_string(leading) + " that lead there" + under;
    for (ReachedEnd const& end : all.ends)
        if (std::fabs(end.cost - costs[static_cast<std::size_t>(end.end)]) > SAME)
            return "start " + std::to_string(end.end) + " among all: " + Num(end.cost) + ", forwards " +
                   Num(costs[static_cast<std::size_t>(end.end)]) + under;

    // the floor point nearest a region's centre that leads to the goal: as far from it as the answer's end
    LinkGraph const graph(mesh, kind);
    auto const shortOf = [&](Region const& region, Answer const& got)
    {
        XZ const centre = mesh.MapOf(region.centre);
        double nearestLeads = NONE_LEADS;
        for (dtPolyRef ref : grounds)
        {
            if (!graph.Leads(ref, goal.ref))
                continue;
            std::vector<XZ> const c = Corners(mesh, ref);
            double off = OnPoly(mesh, ref, centre, 0.0) ? 0.0 : NONE_LEADS;
            for (std::size_t i = 0; i < c.size(); ++i)
                off = std::min(off, DistToSegment(centre, c[i], c[(i + 1) % c.size()]));
            nearestLeads = std::min(nearestLeads, off);
        }
        double const off = got.points.empty() ? NONE_LEADS : Dist(mesh.MapOf(got.points.back().pos), centre);
        return std::fabs(off - nearestLeads) <= SAME
                   ? std::string()
                   : "short " + Num(off) + " yd off the centre, floor that leads there " + Num(nearestLeads) + " yd";
    };

    Region listed;
    std::copy(starts[0].pos, starts[0].pos + 3, listed.centre);
    listed.greatest = REGION_GREATEST_MOST;
    listed.below = listed.above = 1000.0;
    listed.heightPrice = rng.Chance(50) ? 0.0 : 2.0;
    Rng extra = rng;  // the prices are drawn aside: what is drawn after them stays what it was without them
    for (Place const& start : starts)
        listed.points.emplace_back(start, extra.Chance(25) ? 0.0 : 40.0 * extra.Unit());
    auto const priced = [&](std::vector<double> const& ways, int& turned)
    {
        double cheapest = NONE_LEADS;
        double unpriced = NONE_LEADS;
        double ofUnpriced = NONE_LEADS;  // the whole cost of the start that is cheapest without the points' prices
        for (std::size_t i = 0; i < starts.size(); ++i)
        {
            double const way = ways[i] + HeightPrice(listed, starts[i].pos[1]);
            double const whole = way + listed.points[i].price;
            cheapest = std::min(cheapest, whole);
            if (way < unpriced)
            {
                unpriced = way;
                ofUnpriced = whole;
            }
        }
        turned += ofUnpriced > cheapest + SAME ? 1 : 0;
        return cheapest;
    };
    double const cheapest = priced(costs, tally.turned);
    double const cheapestOut = priced(costsOut, tally.turnedOut);
    Answer const out = FindRegion(nav, settings, goal, listed, &pieces);
    if (out.status != (std::isfinite(cheapestOut) ? Status::FOUND : Status::SHORT) ||
        (out.status == Status::FOUND && std::fabs(out.cost - cheapestOut) > SAME))
        return std::string("the listed starts from the goal: ") + Name(out.status) + " " + Num(out.cost) +
               ", FindPath and the price " + Num(cheapestOut) + under;
    for (bool ring : {false, true})
    {
        Region region = listed;
        if (ring)
        {
            region.points.clear();
            region.greatest = 1.0 + 4.0 * rng.Unit();
            region.least = rng.Chance(50) ? 0.0 : region.greatest * rng.Unit();
            region.below = region.above = 2.0;
        }
        std::string const name = ring ? "a region: " : "the listed starts: ";
        Answer const got = FindRegion(nav, back, goal, region, &pieces);
        std::string const told = name + Name(got.status) + " " + Num(got.cost) + ", ";
        if (got.status != Status::FOUND && got.status != Status::SHORT)
            return told + "no end" + under;
        std::string why = own(got);
        if (why.empty() && got.status == Status::SHORT)
            why = shortOf(region, got);
        if (!why.empty())
            return told + why + under;
        if (!ring &&
            ((got.status == Status::FOUND) != (leading > 0) || (leading && std::fabs(got.cost - cheapest) > SAME)))
            return told + "forwards " + Num(cheapest) + under;
        if (!ring)
            continue;
        tally.regions += got.status == Status::FOUND ? 1 : 0;
        tally.regionShort += got.status == Status::SHORT ? 1 : 0;
        // no start that lies in the region is cheaper
        for (std::size_t i = 0; i < starts.size(); ++i)
        {
            if (!std::isfinite(costs[i]) || !InRegion(mesh, region, starts[i].ref, mesh.MapOf(starts[i].pos), 0.0))
                continue;
            // with a height price a region takes its ends on triangles, and one without area holds none
            if (region.heightPrice > 0.0 && Area(Corners(mesh, starts[i].ref)) < 1e-6)
                continue;
            double const price = HeightPrice(region, starts[i].pos[1]);
            if (got.status == Status::SHORT || got.cost > costs[i] + price + SAME)
                return told + "start " + std::to_string(i) + " lies in it, forwards " + Num(costs[i] + price) + under;
        }
    }
    return "";
}

// A caller's list of 1 to 20 places with prices (PricedEnds.h), as water movement asks it: forwards from a place to the
// cheapest of them, and backwards, from which of them that place is reached at the lowest cost. Each answer is held
// against one FindPath per place and its price: the same place (or one as cheap within SAME), the same cost. The same
// list with its prices left out, and taken off instead of added, must choose wrongly somewhere (the tally). Empty:
// green.
std::string AskPriced(Rng& rng, BuiltMesh const& mesh, FilterKind kind, Pieces const& pieces,
                      std::vector<dtPolyRef> const& grounds, PricedTally& tally)
{
    constexpr double SAME = 0.01;
    constexpr double NONE_LEADS = std::numeric_limits<double>::infinity();
    static constexpr double PENALTIES[3] = {40.0, 15.0, 0.0};
    auto const place = [&]()
    {
        Place at = RandomPlace(rng, mesh, grounds[rng.Below(Size(grounds))]);
        at.pos[1] = static_cast<float>(GroundAt(mesh, at.ref, mesh.MapOf(at.pos)));
        return at;
    };
    Settings settings;
    settings.filter = &FilterOf(kind);
    settings.waterFlags = WATER;
    settings.waterEntryPenalty = PENALTIES[rng.Below(3)];
    ++tally.asked;

    // The places lie all over the mesh, or round the centre and away from the start: the nearest of three drawn
    Place const start = place();
    Place const centre = place();
    XZ const middle = mesh.MapOf(centre.pos);
    bool const close = rng.Chance(60);
    double const dearest = rng.Chance(30) ? 150.0 : 40.0;
    Region region;
    std::copy(centre.pos, centre.pos + 3, region.centre);
    Acore::PricedEnds::Fit fit;
    for (int i = 1 + rng.Below(PRICED_PLACES); i > 0; --i)
    {
        Place at = place();
        for (int more = close ? 2 : 0; more > 0; --more)
        {
            Place const other = place();
            if (Dist(mesh.MapOf(other.pos), middle) < Dist(mesh.MapOf(at.pos), middle))
                at = other;
        }
        if (!fit.Take(double(at.pos[2]) - region.centre[2], double(at.pos[0]) - region.centre[0],
                      double(at.pos[1]) - region.centre[1]))
            return "a place of the mesh is cut off the list";
        region.points.emplace_back(at, rng.Chance(20) ? 0.0 : dearest * rng.Unit());
    }
    region.greatest = fit.Greatest();
    region.below = fit.Below();
    region.above = fit.Above();
    tally.places += Size(region.points);
    tally.aimed += Dist(mesh.MapOf(start.pos), middle) > region.greatest ? 1 : 0;

    for (bool backwards : {false, true})
    {
        std::vector<double> whole;
        double cheapest = NONE_LEADS;
        double shortest = NONE_LEADS;
        double ofShortest = NONE_LEADS;
        for (Region::Point const& point : region.points)
        {
            Answer const way = backwards ? FindPath(*mesh.nav, settings, point, start, &pieces)
                                         : FindPath(*mesh.nav, settings, start, point, &pieces);
            double const cost = way.status == Status::FOUND ? way.cost : NONE_LEADS;
            whole.push_back(cost + point.price);
            cheapest = std::min(cheapest, whole.back());
            if (cost < shortest)
            {
                shortest = cost;
                ofShortest = whole.back();
            }
        }
        bool const leads = std::isfinite(cheapest);
        tally.none += leads ? 0 : 1;
        tally.turned += leads && ofShortest > cheapest + SAME ? 1 : 0;

        Settings asked = settings;
        asked.backwards = backwards;
        Answer const got = FindRegion(*mesh.nav, asked, start, region, &pieces);
        std::optional<std::size_t> const chosen = Acore::PricedEnds::ChosenPoint(got, region);
        std::string const told = std::string(backwards ? "backwards" : "forwards") + ", " +
                                 std::to_string(region.points.size()) + " places: " + Name(got.status) + " " +
                                 Num(got.cost) + (chosen ? " by place " + std::to_string(*chosen) : ", no place");
        if (got.status != (leads ? Status::FOUND : Status::SHORT) || chosen.has_value() != leads)
            return told + "; one search per place " + Num(cheapest);
        if (!leads)
            continue;
        if (std::fabs(got.cost - cheapest) > SAME || std::fabs(whole[*chosen] - cheapest) > SAME)
            return told + " (its own search " + Num(whole[*chosen]) + "); one search per place " + Num(cheapest);
        if (std::fabs(got.endPrice - region.points[*chosen].price) > 1e-9 ||
            std::fabs(got.mapLength + settings.waterEntryPenalty * static_cast<double>(got.waterEntries.size()) +
                      got.endPrice - got.cost) > 1e-6)
            return told + ": the cost is not its way and its price";

        // whether the wrong prices would have shown
        for (bool off : {false, true})
        {
            Region wrong = region;
            for (Region::Point& point : wrong.points)
                point.price = off ? dearest - point.price : 0.0;
            Answer const other = FindRegion(*mesh.nav, asked, start, wrong, &pieces);
            std::optional<std::size_t> const taken = Acore::PricedEnds::ChosenPoint(other, wrong);
            if (!taken)
                return told + "; with other prices no place";
            if (!off && std::fabs(other.cost - shortest) > SAME)
                return told + "; without prices " + Num(other.cost) + ", one search per place " + Num(shortest);
            (off ? tally.takenOff : tally.leftOut) += whole[*taken] > cheapest + SAME ? 1 : 0;
        }
    }
    return "";
}

// One random mesh and its questions: the reference's answers, read by the judge, and the search's against them.
void AskRandom(Options const& options, int index, RandomTally& tally)
{
    bool const tell = options.replay >= 0;
    std::uint64_t const seed = options.seed * 0x9e3779b97f4a7c15ull + static_cast<std::uint64_t>(index);
    RandomMesh const made = MakeRandom(seed, tell);
    std::string const label = "random mesh " + std::to_string(index);
    ++tally.meshes;
    if (!made.mesh)
    {
        tally.Fault(label + ": it could not be built");
        return;
    }
    BuiltMesh const& mesh = *made.mesh;
    RandomMesh const moved = MakeRandom(seed, false, true);
    if (!moved.mesh)
        tally.Fault(label + ": it could not be built with a tile off its place or its straight vertices rounded");
    tally.nudgedMeshes += moved.mesh ? 1 : 0;
    if (tell && moved.mesh)
        std::cout << label << ", built again with " << moved.nudge << "\n";
    if (tell)
        std::cout << label << " of seed " << options.seed << ", origin (" << mesh.origin[0] << ", " << mesh.origin[1]
                  << ", " << mesh.origin[2] << "):\n"
                  << made.plan;

    AskRandomWalls(options, label, seed, mesh, tally);

    Rng rng(seed ^ 0x5851f42d4c957f2dull);
    static constexpr double PENALTIES[5] = {40.0, 40.0, 15.0, 6.0, 0.0};
    double const penalty = PENALTIES[rng.Below(5)];
    FilterKind const kinds[2] = {FilterKind::BOTS, FilterKind::ALL};
    std::unique_ptr<Reference> references[2];
    LinkGraph const graphs[2] = {{mesh, kinds[0]}, {mesh, kinds[1]}};
    std::vector<dtPolyRef> floorPolys[2];
    for (int k = 0; k < 2; ++k)
    {
        references[k] = std::make_unique<Reference>(mesh, kinds[k]);
        for (dtPolyRef ref : mesh.polys)
            if (Passes(mesh, kinds[k], ref))
                floorPolys[k].push_back(ref);
    }
    Query const query = QueryOf(mesh);  // the floor grids'
    int part = 0;
    int strangers = 0;
    int oneWay = 0;
    references[0]->CountDoorways(part, strangers, oneWay);
    bool wet = false;
    for (dtPolyRef ref : mesh.polys)
        wet = wet || Wet(mesh, ref);
    tally.severalTiles += TileCount(mesh) > 1 ? 1 : 0;
    tally.partDoorways += part ? 1 : 0;
    tally.strangerEnds += strangers ? 1 : 0;
    tally.oneWay += oneWay ? 1 : 0;
    tally.straight += made.straight ? 1 : 0;
    tally.wet += wet ? 1 : 0;
    tally.leftOut += floorPolys[0].size() < floorPolys[1].size() ? 1 : 0;
    tally.floors += made.floors ? 1 : 0;
    tally.flat += made.flat ? 1 : 0;
    tally.connections += made.connections ? 1 : 0;

    for (int q = 0; q < RANDOM_QUESTIONS; ++q)
    {
        int const k = rng.Chance(80) ? 0 : 1;
        if (floorPolys[k].empty())
            continue;
        auto const place = [&]()
        { return rng.Chance(3) ? Place() : RandomPlace(rng, mesh, floorPolys[k][rng.Below(Size(floorPolys[k]))]); };
        Case c;
        c.name = label + ", question " + std::to_string(q);
        c.mesh = &mesh;
        c.filter = kinds[k];
        c.penalty = penalty;
        c.pieces = rng.Chance(50);
        c.outward = q + 2 >= RANDOM_QUESTIONS;
        c.start = place();
        int const ends = c.outward ? 1 + rng.Below(4) : 1;
        for (int e = 0; e < ends; ++e)
            c.ends.push_back(place());

        Answer const reference = references[k]->Solve(c.start, c.ends, penalty);
        ++tally.questions;
        tally.ways += reference.status == Status::FOUND ? 1 : 0;
        tally.noWay += reference.status == Status::NO_CONNECTION ? 1 : 0;
        tally.badInput += reference.status == Status::BAD_INPUT ? 1 : 0;
        if (reference.status == Status::FOUND)
        {
            // the reference's own way is a way: the judge walks it through its row of polygons
            std::string const own = JudgeAgainstReference(c, reference, reference);
            if (!own.empty())
                tally.Fault(c.name + ": the reference's own way: " + own);
            bool overBorder = false;
            bool overConnection = false;
            for (std::size_t i = 0; i + 1 < reference.polys.size(); ++i)
                overBorder = overBorder || mesh.nav->decodePolyIdTile(reference.polys[i]) !=
                                               mesh.nav->decodePolyIdTile(reference.polys[i + 1]);
            for (PathPoint const& point : reference.points)
                overConnection = overConnection || point.kind == PointKind::CONNECTION_START;
            tally.turning += reference.points.size() > 2 ? 1 : 0;
            tally.entering += reference.waterEntries.empty() ? 0 : 1;
            tally.overBorders += overBorder ? 1 : 0;
            tally.overConnections += overConnection ? 1 : 0;
        }
        if ((tell || index < options.sampled) && reference.status != Status::BAD_INPUT)
        {
            // and no cheaper way exists: the coarse second answer is never below it
            std::string const coarse = AgainstSampled(c, reference, tally.gap);
            ++tally.sampled;
            if (!coarse.empty())
                tally.Fault(c.name + ": " + coarse);
        }

        Answer const got = Ask(c);
        std::string why = JudgeAgainstReference(c, reference, got);
        if (why.empty() && c.pieces)
            why = JudgePiecesOf(c, graphs[k]);
        if (tell)
            Tell(c, reference, got, why);
        if (why.empty())
            ++tally.green;
        else if (++tally.red <= options.reds)
            tally.reds.push_back(c.name + (c.outward ? " (outward): " : " (to a goal): ") + why);
        if (options.rule != 0)
        {
            // The same question under another water rule: the one asked for, or the mesh's own by its number. The
            // penalty is the mesh's own by its number too, and mostly a small one: on meshes of this size a way makes
            // several entries only where one costs a few yards, and only there do the rules part from the flat one.
            static constexpr WaterRule RULES[3] = {WaterRule::AT_MOST, WaterRule::HALVING, WaterRule::GOAL_FREE};
            static constexpr double RULE_PENALTIES[4] = {3.0, 8.0, 20.0, 40.0};
            int const r = options.rule > 0 ? (options.rule - 1) % 3 : index % 3;
            Case priced = c;
            priced.rule = RULES[r];
            priced.counted = 1 + static_cast<std::uint32_t>(index / 3 % 3);
            priced.penalty = RULE_PENALTIES[index % 4];
            priced.name += std::string(", under ") + Name(priced.rule);
            Answer const flat = references[k]->Solve(priced.start, priced.ends, priced.penalty);
            Answer const second =
                references[k]->Solve(priced.start, priced.ends, priced.penalty, priced.rule, priced.counted);
            if (second.status != reference.status || flat.status != reference.status)
                tally.Fault(priced.name + ": the reference's status is not the flat rule's");
            if (second.status == Status::FOUND && flat.status == Status::FOUND)
            {
                std::string const own = JudgeAgainstReference(priced, second, second);
                if (!own.empty())
                    tally.Fault(priced.name + ": the reference's own way: " + own);
                if (second.cost > flat.cost + 1e-6)
                    tally.Fault(priced.name + ": the reference's way costs more than under the flat rule");
                tally.ruleCheaper[r] += second.cost < flat.cost - 1e-6 ? 1 : 0;
                tally.ruleOtherWay[r] += std::fabs(second.mapLength - flat.mapLength) > 1e-6 ? 1 : 0;
                tally.ruleEntries[r] += second.waterEntries.size() > 1 ? 1 : 0;
            }
            Answer const gotPriced = Ask(priced);
            std::string const whyPriced = JudgeAgainstReference(priced, second, gotPriced);
            if (tell)
                Tell(priced, second, gotPriced, whyPriced);
            if (whyPriced.empty())
                ++tally.ruleGreen[r];
            else if (++tally.ruleRed[r] <= options.reds)
                tally.reds.push_back(priced.name + (c.outward ? " (outward): " : " (to a goal): ") + whyPriced);
        }
        if (moved.mesh)
        {
            // the same question where two tiles hold their shared corners a rounding step apart; a place moves with
            // its tile
            Case there = c;
            there.mesh = moved.mesh.get();
            // the tile's step is up to 0.00095 yd, and up to 0.0011 yd as floats hold it at these coordinates: the
            // two tiles hold a corner, and a doorway's line, that far apart; a rounded straight vertex lies two floats
            // off at most, far less: within the judge's ON_LINE_SLACK, as on every mesh
            auto const carry = [&moved](Place& place)
            {
                dtMeshTile const* tile = nullptr;
                dtPoly const* poly = nullptr;
                if (!place.ref || dtStatusFailed(moved.mesh->nav->getTileAndPolyByRef(place.ref, &tile, &poly)))
                    return;
                if (tile->header->x != moved.nudgeTile[0] || tile->header->y != moved.nudgeTile[1])
                    return;
                place.pos[0] += moved.nudgeBy[0];
                place.pos[2] += moved.nudgeBy[1];
            };
            carry(there.start);
            for (Place& end : there.ends)
                carry(end);
            Answer const gotThere = Ask(there);
            std::string const whyThere = JudgeAgainstReference(there, reference, gotThere);
            if (tell && !whyThere.empty())
            {
                there.name += ", with " + moved.nudge;
                Tell(there, reference, gotThere, whyThere);
            }
            if (whyThere.empty())
                ++tally.nudgedGreen;
            else if (++tally.nudgedRed <= options.reds)
                tally.reds.push_back(c.name + ", with " + moved.nudge + ": " + whyThere);
        }
    }
    // Region questions (FindRegion, PA.40): a centre near a floor place, pushed off it at times, with a ring at
    // times, occupants, the pieces; the second under the mesh's water rule
    for (int q = 0; q < RANDOM_REGIONS; ++q)
    {
        int const k = rng.Chance(80) ? 0 : 1;
        if (floorPolys[k].empty())
            continue;
        RegionQuestion question;
        question.name = label + ", region " + std::to_string(q);
        question.mesh = &mesh;
        question.filter = kinds[k];
        question.penalty = penalty;
        question.pieces = rng.Chance(50);
        if (q == 1 && options.rule != 0)
        {
            static constexpr WaterRule REGION_RULES[3] = {WaterRule::AT_MOST, WaterRule::HALVING,
                                                          WaterRule::GOAL_FREE};
            static constexpr double REGION_PENALTIES[4] = {3.0, 8.0, 20.0, 40.0};
            question.rule = REGION_RULES[options.rule > 0 ? (options.rule - 1) % 3 : index % 3];
            question.counted = 1 + static_cast<std::uint32_t>(index / 3 % 3);
            question.penalty = REGION_PENALTIES[index % 4];
        }
        question.start = RandomPlace(rng, mesh, floorPolys[k][rng.Below(Size(floorPolys[k]))]);
        dtPolyRef const there = floorPolys[k][rng.Below(Size(floorPolys[k]))];
        Place const nearby = RandomPlace(rng, mesh, there);
        Region& region = question.region;
        double const push = rng.Chance(30) ? 8.0 : 0.0;
        region.centre[0] = static_cast<float>(nearby.pos[0] + (rng.Unit() - 0.5) * push);
        region.centre[2] = static_cast<float>(nearby.pos[2] + (rng.Unit() - 0.5) * push);
        region.centre[1] = static_cast<float>(GroundAt(mesh, there, mesh.MapOf(nearby.pos)) + rng.Unit() * 2.0 - 0.5);
        region.least = rng.Chance(40) ? 0.0 : rng.Unit() * 3.0;
        region.greatest = rng.Chance(20) ? region.least : region.least + 0.5 + rng.Unit() * 5.0;
        region.below = 1.0 + rng.Unit() * 3.0;
        region.above = 1.0 + rng.Unit() * 3.0;
        int const occupants = rng.Below(4);
        for (int o = 0; o < occupants; ++o)
        {
            Region::Occupant one;
            double const angle = rng.Unit() * 6.283185307179586;
            double const at = rng.Unit() * (region.greatest + 1.0);
            one.pos[0] = static_cast<float>(region.centre[0] + at * std::cos(angle));
            one.pos[1] = region.centre[1];
            one.pos[2] = static_cast<float>(region.centre[2] + at * std::sin(angle));
            one.apart = 0.5 + rng.Unit() * 1.5;
            region.occupants.push_back(one);
        }
        Answer const got = AskRegion(question);
        std::string const why = JudgeRegion(question, *references[k], got);
        ++tally.regions;
        tally.regionFound += got.status == Status::FOUND ? 1 : 0;
        tally.regionShort += got.status == Status::SHORT ? 1 : 0;
        if (tell)
            std::cout << question.name << ": " << Name(got.status) << ", cost " << Num(got.cost) << ", "
                      << got.counters.nodesMade << " nodes" << (why.empty() ? "" : ": " + why) << "\n";
        if (tell)
            TellRegion(question, *references[k], got);
        if (why.empty())
            ++tally.regionGreen;
        else if (++tally.regionRed <= options.reds)
            tally.reds.push_back(question.name + ": " + why);
        if (!query)
            continue;

        Rng more(rng.state ^ 0x2545f4914f6cdd1dull);  // its own draws: the region questions stay as they were
        // The region's floor grid (FloorGrid.h, pathing PA.55) at a drawn step and offset, held against the test's
        // reading, and asked twice with the same offset
        double const step = 0.5 + more.Unit();
        Acore::FloorGrid::Grid const grid =
            GridOf(region, step, more.Unit() * step * 0.999, more.Unit() * step * 0.999);
        std::vector<Acore::FloorGrid::Point> floor;
        std::vector<Acore::FloorGrid::Point> again;
        std::string whyGrid = "the grid refuses a good question";
        if (Acore::FloorGrid::Points(*query, FilterOf(kinds[k]), grid, floor))
            whyGrid = JudgeGrid(mesh, kinds[k], grid, floor);
        Acore::FloorGrid::Points(*query, FilterOf(kinds[k]), grid, again);
        if (whyGrid.empty() && !SamePoints(floor, again))
            whyGrid = "the same offset gives other points";
        if (whyGrid.empty() && !floor.empty())
        {
            // the region never refuses a grid point: the one nearest an edge of the ring or the band, as the start,
            // is its own end at no length
            std::size_t edge = 0;
            double nearest = std::numeric_limits<double>::infinity();
            RegionQuestion own = question;
            own.region.occupants.clear();
            own.pieces = false;
            for (std::size_t i = 0; i < floor.size(); ++i)
            {
                Place point;
                point.ref = floor[i].ref;
                std::copy(floor[i].pos, floor[i].pos + 3, point.pos);
                own.region.points.push_back(point);
                double gap = 0.0;
                ListedIn(mesh, own.region, point, 0.0, true, gap);
                if (gap < nearest)
                {
                    nearest = gap;
                    edge = i;
                }
            }
            own.start = own.region.points[edge];
            Answer const a = AskRegion(own);
            if (a.status != Status::FOUND || a.mapLength > 1e-6)
                whyGrid = "the grid point " + Num(nearest) + " yd from an edge, as the start, is not its own end: " +
                          Name(a.status) + ", " + Num(a.mapLength) + " yd";
        }
        ++tally.grids;
        if (whyGrid.empty())
            ++tally.gridGreen;
        else if (++tally.gridRed <= options.reds)
            tally.reds.push_back(question.name + ", the floor grid: " + whyGrid);

        // The same question with listed ends (Region::points): about two thirds of the grid and a few places
        // anywhere, none whose reading a float could turn; the same pieces, so the nodes compare
        RegionQuestion listed = question;
        listed.name += ", listed ends";
        for (Acore::FloorGrid::Point const& one : floor)
        {
            Place point;
            point.ref = one.ref;
            std::copy(one.pos, one.pos + 3, point.pos);
            double gap = 0.0;
            ListedIn(mesh, region, point, 0.0, false, gap);
            if (more.Chance(70) && gap > 1e-3)
                listed.region.points.push_back(point);
        }
        for (int s = more.Below(4); s > 0; --s)
        {
            Place point = RandomPlace(more, mesh, floorPolys[k][more.Below(Size(floorPolys[k]))]);
            point.pos[1] = static_cast<float>(GroundAt(mesh, point.ref, mesh.MapOf(point.pos)));
            double gap = 0.0;
            ListedIn(mesh, region, point, 0.0, true, gap);
            if (!IsConnection(mesh, point.ref) && gap > 1e-3)
                listed.region.points.push_back(point);
        }
        if (listed.region.points.empty())
            continue;
        Answer const gotListed = AskRegion(listed);
        std::string const whyListed = JudgeListed(listed, *references[k], gotListed, got);
        ++tally.listed;
        tally.listedFound += gotListed.status == Status::FOUND ? 1 : 0;
        tally.listedShort += gotListed.status == Status::SHORT ? 1 : 0;
        tally.listedNodes += gotListed.counters.nodesMade;
        tally.exactNodes += got.counters.nodesMade;
        if (gotListed.counters.nodesMade > 4 * got.counters.nodesMade + 50)
        {
            // why: no listed point reached where the region's own end is (the search runs dry), a listed end
            // dearer than the region's own (the search opens all that lies as near), or neither
            ++tally.listedHeavy;
            if (gotListed.status == Status::SHORT && got.status == Status::FOUND)
                ++tally.listedHeavyShort;
            else if (gotListed.status == Status::FOUND && got.status == Status::FOUND &&
                     gotListed.cost > got.cost + 1.0)
                ++tally.listedHeavyDearer;
        }
        if (tell)
            std::cout << listed.name << ": " << Name(gotListed.status) << ", cost " << Num(gotListed.cost) << ", "
                      << gotListed.counters.nodesMade << " nodes (the region's own " << got.counters.nodesMade
                      << ")" << (whyListed.empty() ? "" : ": " + whyListed) << "\n";
        if (whyListed.empty())
            ++tally.listedGreen;
        else if (++tally.listedRed <= options.reds)
            tally.reds.push_back(listed.name + ": " + whyListed);
    }
    // The questions backwards, from draws of their own, on this mesh and on the one with a tile off its place
    Rng more(seed ^ 0x6a09e667f3bcc909ull);
    for (BuiltMesh const* one : {&mesh, static_cast<BuiltMesh const*>(moved.mesh.get())})
        for (int q = 0; one && q < BACKWARDS_QUESTIONS; ++q)
        {
            int const k = more.Chance(80) ? 0 : 1;
            std::vector<dtPolyRef> grounds;
            for (dtPolyRef ref : one->polys)
                if (Passes(*one, kinds[k], ref))
                    grounds.push_back(ref);
            if (grounds.empty())
                continue;
            Pieces const pieces = BuildPieces(*one->nav, FilterOf(kinds[k]));
            BackwardsTally& its = one == &mesh ? tally.backwards : tally.movedBackwards;
            std::string const why = AskBackwards(more, *one, kinds[k], pieces, grounds, its);
            if (!why.empty() && ++its.red <= options.reds)
                tally.reds.push_back(label + (one == &mesh ? "" : ", moved") + ", backwards " + std::to_string(q) +
                                     ": " + why);
        }
    // The questions to places with prices, from draws of their own
    Rng prices(seed ^ 0x3c6ef372fe94f82bull);
    for (int q = 0; q < PRICED_QUESTIONS; ++q)
    {
        int const k = prices.Chance(80) ? 0 : 1;
        std::vector<dtPolyRef> grounds;
        for (dtPolyRef ref : mesh.polys)
            if (Passes(mesh, kinds[k], ref))
                grounds.push_back(ref);
        if (grounds.empty())
            continue;
        Pieces const pieces = BuildPieces(*mesh.nav, FilterOf(kinds[k]));
        std::string const why = AskPriced(prices, mesh, kinds[k], pieces, grounds, tally.priced);
        if (!why.empty() && ++tally.priced.red <= options.reds)
            tally.reds.push_back(label + ", prices " + std::to_string(q) + ": " + why);
    }
    for (int k = 0; k < 2; ++k)
        if (!references[k]->Faults().empty())
            tally.Fault(label + ": the reference: " + references[k]->Faults().front());
    if (references[1]->Folds())
        tally.Fault(label + ": two doorways of a polygon share a stretch of an edge, a fold");
}

constexpr int BENT_QUESTIONS = 6;  // per bent wall; the last one outward

// One long wall that is not quite straight and its questions: the search's answers against the reference's, on the same
// mesh. Many places lie on the wall's vertices, where a line along it starts.
void AskBent(Options const& options, int index, RandomTally& tally)
{
    bool const tell = options.replay >= 0;
    std::uint64_t const seed =
        (options.seed * 0x9e3779b97f4a7c15ull + static_cast<std::uint64_t>(index)) ^ 0x6a09e667f3bcc909ull;
    RandomMesh const made = MakeBent(seed, tell);
    std::string const label = "bent wall " + std::to_string(index);
    if (!made.mesh)
    {
        tally.Fault(label + ": it could not be built");
        return;
    }
    ++tally.bentMeshes;
    BuiltMesh const& mesh = *made.mesh;
    if (tell)
        std::cout << label << " of seed " << options.seed << ", origin (" << mesh.origin[0] << ", " << mesh.origin[1]
                  << ", " << mesh.origin[2] << "):\n"
                  << made.plan;
    Rng rng(seed ^ 0x5851f42d4c957f2dull);
    auto const onLine = [](XZ at) { return std::fabs(at.z - BENT_LINE) < 0.1; };
    auto const place = [&]()
    {
        dtPolyRef const ref = mesh.polys[static_cast<std::size_t>(rng.Below(Size(mesh.polys)))];
        std::vector<XZ> corners = Corners(mesh, ref);
        corners.erase(std::remove_if(corners.begin(), corners.end(), [&onLine](XZ at) { return !onLine(at); }),
                      corners.end());
        return !corners.empty() && rng.Chance(40)
                   ? PlaceOf(mesh, ref, corners[static_cast<std::size_t>(rng.Below(Size(corners)))])
                   : RandomPlace(rng, mesh, ref);
    };
    Reference reference(mesh, FilterKind::ALL);
    static constexpr double PENALTIES[3] = {40.0, 6.0, 0.0};
    double const penalty = PENALTIES[rng.Below(3)];
    for (int q = 0; q < BENT_QUESTIONS; ++q)
    {
        Case c;
        c.name = label + ", question " + std::to_string(q);
        c.mesh = &mesh;
        c.filter = FilterKind::ALL;
        c.penalty = penalty;
        c.outward = q + 1 == BENT_QUESTIONS;
        // each vertex a line is taken on turns it by up to ON_LINE, so it may pass those before by that much again
        c.apart = 3.0 * ON_LINE_SLACK;
        c.start = place();
        for (int e = c.outward ? 1 + rng.Below(3) : 1; e > 0; --e)
            c.ends.push_back(place());
        Answer const want = reference.Solve(c.start, c.ends, penalty);
        if (want.status == Status::FOUND)
        {
            std::string const own = JudgeAgainstReference(c, want, want);
            if (!own.empty())
                tally.Fault(c.name + ": the reference's own way: " + own);
            bool turning = false;
            for (std::size_t i = 1; i + 1 < want.points.size(); ++i)
                turning = turning || onLine(mesh.MapOf(want.points[i].pos));
            tally.bentTurning += turning ? 1 : 0;
        }
        Answer const got = Ask(c);
        std::string const why = JudgeAgainstReference(c, want, got);
        if (tell)
            Tell(c, want, got, why);
        if (why.empty())
            ++tally.bentGreen;
        else if (++tally.bentRed <= options.reds)
            tally.reds.push_back(c.name + (c.outward ? " (outward): " : " (to a goal): ") + why);
    }
}

// A field of 60 x 60 cells of 4 yd, as one tile or as tiles of 32 yd, open or with pillars and ponds on about an
// eighth of its cells each, and an island apart from it. The search once made millions of nodes on it (the review of
// PA104, finding B1): every vertex on a wall, a shore or a tile's border was a place to turn.
constexpr int FIELD_CELLS = 60;

struct FieldMesh
{
    std::unique_ptr<BuiltMesh> mesh;
    Place from;
    Place to;
    Place isle;
    std::vector<Place> spots;  // the middles of cells spread over the field, ponds among them (FindNearestEnds)
    int polys = 0;
};

FieldMesh MakeField(int tileYards, int percent)
{
    FieldMesh made;
    struct Spot
    {
        int poly;
        int c;
        int r;
    };
    std::vector<Spot> spots;
    MeshPlan plan("field", tileYards, 0.0f, 0.0f, 0.0f);
    int first = -1;
    int last = -1;
    std::uint64_t state = 12345;
    for (int c = 0; c < FIELD_CELLS; ++c)
        for (int r = 0; r < FIELD_CELLS; ++r)
        {
            state = state * 6364136223846793005ull + 1442695040888963407ull;
            int const roll = static_cast<int>((state >> 33) % 100);
            bool const ends = (c == 0 && r == 0) || (c == FIELD_CELLS - 1 && r == FIELD_CELLS - 1);
            if (!ends && roll < percent)
                continue;
            bool const wet = !ends && roll < 2 * percent;
            last = plan.Rect(c * 4, r * 4, c * 4 + 4, r * 4 + 4, 0, wet ? WATER : GROUND);
            first = first < 0 ? last : first;
            ++made.polys;
            if (c % 17 == 11 && r % 16 == 9)
                spots.push_back({last, c, r});
        }
    int const isle = plan.Rect(300, 300, 304, 304);
    made.mesh = plan.Build();
    if (!made.mesh)
        return made;
    made.from = At(*made.mesh, first, 1, 1);
    made.to = At(*made.mesh, last, FIELD_CELLS * 4 - 1.0f, FIELD_CELLS * 4 - 1.0f);
    made.isle = At(*made.mesh, isle, 302, 302);
    for (Spot const& spot : spots)
        made.spots.push_back(At(*made.mesh, spot.poly, spot.c * 4 + 2.0f, spot.r * 4 + 2.0f));
    return made;
}

// A fold: the west edge of m (tile (1, 0), h = 1) is linked to two floors of tile (0, 0) that lie over each other,
// low (h = 0, z 0..20) and up (h = 2, z south..20). low and up share no vertex and no link.
//
//   z=20 +----------+----+
//        | low / up |  m |
//   z=0  +----------+----+
//       x=12        32   40
struct FoldMesh
{
    std::unique_ptr<BuiltMesh> mesh;
    int low = -1;
    int up = -1;
    int m = -1;
};

FoldMesh MakeFold(int south)
{
    FoldMesh made;
    MeshPlan plan("fold", 32, 0.0f, 0.0f, 0.0f);
    made.low = plan.Rect(12, 0, 32, 20, 0);
    made.up = plan.Rect(12, south, 32, 20, 2);
    made.m = plan.Rect(32, 0, 40, 20, 1);
    made.mesh = plan.Build();
    return made;
}

// A tile of 512 yd whose indices do not fit into 16 bits (PA124b): 260 x 260 squares of 1 yd at x 252..512, z 0..260,
// 68,121 vertices and 67,590 polygons, so a vertex, a polygon and an internal neighbour above 65,535 (and 32,766, where
// the old DT_EXT_LINK bit sat). A wall of one column at x 507..508 runs from z 95 to 105. The east tile holds a column
// of squares at x 512..514 that meet the last column one to one across the border, and two islands. Connection a leads
// from a square above 65,535 to island a, one way; connection b from island b to a square above 65,535, both ways.
// Any vertex, polygon or neighbour index that a 16-bit type cuts somewhere breaks one of its checks.
constexpr int LARGE_COLUMNS = 260;

struct LargeMesh
{
    std::unique_ptr<BuiltMesh> mesh;
    std::vector<std::vector<int>> grid;  // [column][row]: the square's number, -1 in the wall
    std::vector<int> east;               // [row]
    int islandA = -1;
    int islandB = -1;
    int conA = -1;
    int conB = -1;
};

LargeMesh MakeLarge()
{
    LargeMesh made;
    MeshPlan plan("large indices", 512, 0.0f, 0.0f, 0.0f);
    made.grid.assign(LARGE_COLUMNS, std::vector<int>(LARGE_COLUMNS, -1));
    for (int c = 0; c < LARGE_COLUMNS; ++c)
        for (int r = 0; r < LARGE_COLUMNS; ++r)
            if (c != 255 || r < 95 || r >= 105)
                made.grid[c][r] = plan.Rect(252 + c, r, 253 + c, r + 1);
    for (int r = 0; r < LARGE_COLUMNS; ++r)
        made.east.push_back(plan.Rect(512, r, 514, r + 1));
    made.islandA = plan.Rect(600, 100, 604, 104);
    made.islandB = plan.Rect(700, 100, 704, 104);
    made.conA = plan.Con({510, 100, 0}, {602, 102, 0}, false);
    made.conB = plan.Con({702, 102, 0}, {509, 200, 0}, true);
    made.mesh = plan.Build();
    return made;
}

// A long, a short, a cut and a region search and the forms between them, in turn on one thread and on four at once:
// each answers as it does on a thread that has searched nothing before.
void CheckKeptMemory()
{
    FieldMesh const field = MakeField(512, 12);
    Check(field.mesh != nullptr, "kept memory: the field is built");
    if (!field.mesh)
        return;
    dtNavMesh const& mesh = *field.mesh->nav;
    Settings settings;
    settings.filter = &FilterOf(FilterKind::BOTS);
    settings.maxNodes = 100000;
    Settings few = settings;
    few.maxNodes = 5000;
    Settings tooLong = settings;
    tooLong.maxCost = 466.0;  // the way costs 467: cut in the middle of the search
    Settings halving = settings;
    halving.waterRule = WaterRule::HALVING;
    Settings many = settings;
    many.maxNodes = 150000;  // more than a thread keeps the memory of
    many.waterRule = WaterRule::AT_MOST;
    many.waterEntriesCounted = 30;
    Pieces const pieces = BuildPieces(mesh, *settings.filter);
    Rims const rims = BuildRims(mesh);

    auto const around = [](Place const& place, double least, double greatest)
    {
        Region region;
        std::copy(place.pos, place.pos + 3, region.centre);
        region.least = least;
        region.greatest = greatest;
        region.below = 2.0;
        region.above = 2.0;
        return region;
    };
    Region const disc = around(field.to, 0.0, 3.0);
    auto const ring = [&](Place const& place, std::vector<double> const& taken)
    {
        Region region = around(place, 3.0, 3.0);
        for (double degrees : taken)
        {
            Region::Occupant one;
            double const turn = degrees * 3.14159265 / 180;
            one.pos[0] = static_cast<float>(region.centre[0] + 3.0 * std::cos(turn));
            one.pos[1] = region.centre[1];
            one.pos[2] = static_cast<float>(region.centre[2] + 3.0 * std::sin(turn));
            one.apart = 1.5;
            region.occupants.push_back(one);
        }
        region.heightPrice = 5.0;
        return region;
    };
    Region const cut = ring(field.to, {210.0, 225.0, 240.0});
    Region const cutElsewhere = ring(field.spots.back(), {150.0, 180.0, 200.0, 290.0});
    Region listed = disc;
    listed.points = {field.to};
    Region const isle = around(field.isle, 0.0, 1.0);
    Place const nearby = field.spots.front();

    struct Question
    {
        std::string name;
        std::function<Answer()> ask;
        Status want;
    };
    std::vector<Question> const questions = {
        {"long", [&]() { return FindPath(mesh, settings, field.from, field.to, &pieces, &rims); }, Status::FOUND},
        {"short", [&]() { return FindPath(mesh, settings, field.from, nearby, &pieces, &rims); }, Status::FOUND},
        {"cut by the nodes", [&]() { return FindPath(mesh, few, field.from, field.to); }, Status::LIMIT},
        {"region", [&]() { return FindRegion(mesh, settings, field.from, disc, &pieces, &rims); }, Status::FOUND},
        {"cut by the cost", [&]() { return FindPath(mesh, tooLong, field.from, field.to); }, Status::TOO_LONG},
        {"region with occupants", [&]() { return FindRegion(mesh, settings, field.from, cut, &pieces, &rims); },
         Status::FOUND},
        // two searches alive at once: the second goes to the start's piece's point nearest the island
        {"region apart from the start", [&]() { return FindRegion(mesh, settings, field.from, isle, &pieces, &rims); },
         Status::SHORT},
        {"region with occupants elsewhere",
         [&]() { return FindRegion(mesh, settings, field.from, cutElsewhere, &pieces, &rims); }, Status::FOUND},
        {"several prices", [&]() { return FindPath(mesh, halving, field.from, field.to, &pieces, &rims); },
         Status::FOUND},
        {"region with listed ends", [&]() { return FindRegion(mesh, settings, field.from, listed, &pieces, &rims); },
         Status::FOUND},
        {"more nodes than are kept", [&]() { return FindNearest(mesh, many, field.from, {field.isle}); },
         Status::LIMIT},
    };

    std::vector<Answer> fresh(questions.size());
    for (std::size_t i = 0; i < questions.size(); ++i)
    {
        std::thread([&, i]() { fresh[i] = questions[i].ask(); }).join();
        Check(fresh[i].status == questions[i].want, "kept memory: " + questions[i].name + ": " + Name(fresh[i].status) +
                                                        ", " + std::to_string(fresh[i].counters.nodesMade) + " nodes");
    }

    // A thread keeps a long search's memory for the next one, and gives that of a search of too many nodes back
    std::uint64_t kept = 0;
    std::uint64_t givenBack = 0;
    std::thread(
        [&]()
        {
            questions.front().ask();
            kept = questions[1].ask().counters.bytes;
            questions.back().ask();
            givenBack = questions[1].ask().counters.bytes;
        })
        .join();
    Check(kept >= fresh.front().counters.bytes && givenBack == fresh[1].counters.bytes,
          "kept memory: a short search holds " + std::to_string(fresh[1].counters.bytes) + " bytes on a new thread, " +
              std::to_string(kept) + " after a long one (" + std::to_string(fresh.front().counters.bytes) + "), " +
              std::to_string(givenBack) + " after one of " + std::to_string(fresh.back().counters.nodesMade) +
              " nodes");

    // Every question after others: each round takes them in steps of another width (coprime to their number, 11)
    static constexpr std::size_t STEPS[4] = {1, 3, 7, 9};
    auto const inTurn = [&](std::size_t first, std::string& fault)
    {
        std::size_t const count = questions.size();
        for (std::size_t round = 0; round < 4; ++round)
            for (std::size_t i = 0; i < count; ++i)
            {
                std::size_t const which = (first + i * STEPS[(first + round) % 4]) % count;
                std::string const differs = Difference(fresh[which], questions[which].ask());
                if (!differs.empty() && fault.empty())
                    fault = questions[which].name + ", round " + std::to_string(round) + ": " + differs;
            }
    };
    for (std::size_t threads : {1, 4})
    {
        std::vector<std::string> faults(threads);
        std::vector<std::thread> running;
        for (std::size_t t = 0; t < threads; ++t)
            running.emplace_back([&, t]() { inTurn(t, faults[t]); });
        for (std::thread& thread : running)
            thread.join();
        for (std::size_t t = 0; t < threads; ++t)
            Check(faults[t].empty(), "kept memory: thread " + std::to_string(t + 1) + " of " + std::to_string(threads) +
                                         ": " + (faults[t].empty() ? "the same answers" : faults[t]));
    }
}

// What FindPath answers as a straight line and what it leaves to the search, each compared with the search's answer.
void CheckLines()
{
    Settings settings;
    settings.filter = &FilterOf(FilterKind::BOTS);
    auto const ask = [&](std::string const& name, BuiltMesh const& mesh, Place const& start, Place const& goal,
                         bool line, std::size_t points)
    {
        Answer const a = AskWay("line/" + name, *mesh.nav, settings, start, goal);
        Check(a.status == Status::FOUND && (a.counters.nodesMade == 0) == line && a.points.size() == points,
              "line/" + name + ": " + Name(a.status) + ", " + std::to_string(a.counters.nodesMade) + " nodes, " +
                  std::to_string(a.points.size()) + " points; wanted " + (line ? "no search, " : "a search, ") +
                  std::to_string(points) + " points");
    };

    // Four squares that meet in (10, 10): a line past the corner is answered, one too near it is searched
    MeshPlan plan("quarters", 64, 0.0f, 0.0f, 0.0f);
    int const low = plan.Rect(0, 0, 10, 10);
    plan.Rect(10, 0, 20, 10);
    plan.Rect(0, 10, 10, 20);
    int const high = plan.Rect(10, 10, 20, 20);
    std::unique_ptr<BuiltMesh> const quarters = plan.Build();
    Check(quarters != nullptr, "line/quarters: the mesh is built");
    if (quarters)
    {
        ask("within one polygon", *quarters, At(*quarters, low, 2, 2), At(*quarters, low, 8, 5), true, 2);
        // z off by e: the line passes e / sqrt(2) from the corner
        for (float off : {0.02f, -0.02f})
            ask("0.014 yd beside a corner", *quarters, At(*quarters, low, 5, 5 + off),
                At(*quarters, high, 15, 15 + off), true, 2);
        for (float off : {0.007f, 0.0f, -0.007f})
            ask("0.005 yd or less beside a corner", *quarters, At(*quarters, low, 5, 5 + off),
                At(*quarters, high, 15, 15 + off), false, 2);
    }

    // c's border edge (z 30..50) meets a over z 30..40 only, and a is all it is linked to there
    TilesMesh const tiles = MakeTiles();
    ask("through a border doorway", *tiles.mesh, At(*tiles.mesh, tiles.c, 70, 38), At(*tiles.mesh, tiles.a, 58, 34),
        true, 2);
    ask("beside a border doorway", *tiles.mesh, At(*tiles.mesh, tiles.c, 66, 45), At(*tiles.mesh, tiles.a, 60, 38),
        false, 3);

    // m's west edge is linked to two floors that lie over each other
    FoldMesh const fold = MakeFold(0);
    ask("to the lower of two floors", *fold.mesh, At(*fold.mesh, fold.m, 36, 8, 1), At(*fold.mesh, fold.low, 20, 12),
        false, 2);
    ask("to the upper of two floors", *fold.mesh, At(*fold.mesh, fold.m, 36, 8, 1), At(*fold.mesh, fold.up, 20, 12, 2),
        false, 2);

    // A field of 4 yd squares with holes and water: short ways from every spot, under every water rule
    for (int percent : {2, 12})
    {
        FieldMesh const field = MakeField(64, percent);
        Check(field.mesh != nullptr, "line/field: the mesh is built");
        if (!field.mesh)
            continue;
        std::vector<Place> places;
        for (int i = 0; i < field.mesh->nav->getMaxTiles(); ++i)
        {
            dtMeshTile const* tile = static_cast<dtNavMesh const&>(*field.mesh->nav).getTile(i);
            if (!tile || !tile->header)
                continue;
            for (int k = 0; k < tile->header->polyCount; k += 7)
            {
                dtPoly const& poly = tile->polys[k];
                Place place;
                place.ref = field.mesh->nav->getPolyRefBase(tile) | static_cast<dtPolyRef>(k);
                // off the middle, so that the lines miss the corners of the squares
                float const* a = &tile->verts[poly.verts[0] * 3];
                float const* b = &tile->verts[poly.verts[2] * 3];
                for (int axis = 0; axis < 3; ++axis)
                    place.pos[axis] = a[axis] + (b[axis] - a[axis]) * (axis ? 0.37f : 0.59f);
                places.push_back(place);
            }
        }
        for (WaterRule rule : {WaterRule::FLAT, WaterRule::AT_MOST, WaterRule::HALVING, WaterRule::GOAL_FREE})
        {
            settings.waterRule = rule;
            for (std::size_t i = 0; i < places.size(); ++i)
                for (std::size_t next : {i + 1, i + 5, i + 11})
                    if (next < places.size() && std::hypot(places[i].pos[0] - places[next].pos[0],
                                                           places[i].pos[2] - places[next].pos[2]) < 40.0f)
                        AskWay("line/field " + std::to_string(percent) + " " + Name(rule) + " " + std::to_string(i) +
                                   " to " + std::to_string(next),
                               *field.mesh->nav, settings, places[i], places[next]);
        }
    }
}

// ---------------------------------------------------------------------------------------------------------------
// A lake that hurts (rule 11)
// ---------------------------------------------------------------------------------------------------------------

dtQueryFilter const& LakeFlags()
{
    static dtQueryFilter const flags = MakeFilter(MAGMA | SLIME, 0);
    return flags;
}

Settings LakeSettings(bool lake)
{
    Settings settings;
    settings.filter = &FilterOf(FilterKind::BOTS);
    settings.lakeFilter = lake ? &LakeFlags() : nullptr;
    settings.waterFlags = WATER;
    settings.maxNodes = 2000000;
    return settings;
}

// What rule 11 says of any answer from a lake: the liquid's polygons first and never again, every step linked, and
// its lengths. Empty: right.
std::string JudgeLake(BuiltMesh const& mesh, Answer const& got, Answer const& shore, Answer const& rest)
{
    if (got.status != rest.status)
        return std::string(Name(got.status)) + ", from the shore " + Name(rest.status);
    if (rest.points.empty())
        return got.points.empty() ? "" : "points without a way";
    if (std::fabs(got.cost - shore.mapLength - rest.cost) > 0.001 ||
        std::fabs(got.mapLength - shore.mapLength - rest.mapLength) > 0.001)
        return "cost " + Num(got.cost) + ", its parts " + Num(shore.mapLength) + " and " + Num(rest.cost);
    bool out = false;
    for (std::size_t i = 0; i < got.polys.size(); ++i)
    {
        if (i && got.polys[i] != got.polys[i - 1] && !Linked(mesh, got.polys[i - 1], got.polys[i]))
            return "two polygons of the row are not linked";
        bool const floor = Passes(mesh, FilterKind::BOTS, got.polys[i]);
        if (out && !floor)
            return "back in the lake";
        out = out || (floor && !IsConnection(mesh, got.polys[i]));
    }
    double yards = 0.0;
    int shores = 0;
    for (std::size_t i = 0; i < got.points.size(); ++i)
    {
        shores += got.points[i].kind == PointKind::SHORE ? 1 : 0;
        if (got.points[i].firstPoly >= got.polys.size() || (i && got.points[i].firstPoly < got.points[i - 1].firstPoly))
            return "a point names a wrong polygon of the row";
        if (i)
            yards += Dist(mesh.MapOf(got.points[i - 1].pos), mesh.MapOf(got.points[i].pos));
    }
    if (std::fabs(yards - got.mapLength) > 0.01)
        return "mapLength " + Num(got.mapLength) + ", its pieces " + Num(yards);
    if (shores > 1 || got.points.back().kind != PointKind::END || got.points.back().firstPoly + 1 != got.polys.size())
        return "wrong kinds of points";
    for (WaterEntry const& entry : got.waterEntries)
        if (entry.segment + 1 >= got.points.size() ||
            DistToSegment(mesh.MapOf(entry.pos), mesh.MapOf(got.points[entry.segment].pos),
                          mesh.MapOf(got.points[entry.segment + 1].pos)) > 0.02)
            return "an entry into water beside its piece";
    return "";
}

// A field of 100 x 60 yd with a lake of lava in the middle, 60 x 40 yd in six polygons, and land apart:
//
//   z=60 +----+----+----+----+----+
//        |    |    |    |    |    |
//   z=50 +----+~~~~+~~~~+~~~~+----+
//        |    |~~~~|~~~~|~~~~|    |
//   z=30 +----+~~~~+~~~~+~~~~+----+      +----+
//        |    |~~~~|~~~~|~~~~|    |      |isle|
//   z=10 +----+~~~~+~~~~+~~~~+----+      +----+
//        |    |    |    |    |    |
//   z=0  +----+----+----+----+----+
//       x=0  20   40   60   80   100    110  120
void CheckLakeCases()
{
    MeshPlan plan("lake", 256, 0.0f, 0.0f, 0.0f);
    std::vector<int> const xs = {0, 20, 40, 60, 80, 100};
    std::vector<int> const zs = {0, 10, 30, 50, 60};
    std::vector<std::vector<int>> cell(5, std::vector<int>(4, -1));
    for (int c = 0; c < 5; ++c)
        for (int r = 0; r < 4; ++r)
            cell[c][r] = plan.Rect(xs[c], zs[r], xs[c + 1], zs[r + 1], 0,
                                   c > 0 && c < 4 && r > 0 && r < 3 ? MAGMA : GROUND);
    int const isle = plan.Rect(110, 10, 120, 30);
    std::unique_ptr<BuiltMesh> const mesh = plan.Build();
    Pieces const pieces = BuildPieces(*mesh->nav, FilterOf(FilterKind::BOTS));
    Settings const settings = LakeSettings(true);
    auto const check = [&](std::string const& name, Answer const& got, Status status, double cost,
                           std::vector<XZ> const& turns)
    {
        std::string why;
        if (got.status != status || (status == Status::FOUND && std::fabs(got.cost - cost) > 0.01))
            why = std::string(Name(got.status)) + " " + Num(got.cost) + ", wants " + Name(status) + " " + Num(cost);
        else if (status == Status::FOUND && got.points.size() != turns.size() + 2)
            why = std::to_string(got.points.size()) + " points";
        for (std::size_t i = 0; why.empty() && status == Status::FOUND && i < turns.size(); ++i)
            if (Dist(mesh->MapOf(got.points[i + 1].pos), turns[i]) > 0.01)
                why = "point " + std::to_string(i + 1) + " is elsewhere";
        Check(why.empty(), "lake/" + name + ": " + why);
    };
    auto const way = [&](Place const& from, Place const& to)
    { return FindPath(*mesh->nav, settings, from, to, &pieces); };

    Place const middle = At(*mesh, cell[2][1], 48, 22);
    Place const across = At(*mesh, cell[2][3], 48, 55);
    Place const edge = At(*mesh, cell[1][1], 21, 25);
    double const round = 28.0 + 40.0 + std::hypot(28.0, 5.0);  // from (48, 10) round the west end of the lake
    check("from the middle to a goal across it: out by the near shore, then round", way(middle, across), Status::FOUND,
          12.0 + round, {{48, 10}, {20, 10}, {20, 50}});
    check("from the edge", way(edge, At(*mesh, cell[0][1], 10, 25)), Status::FOUND, 11.0, {{20, 25}});
    check("from the edge to a goal at the other side", way(edge, At(*mesh, cell[4][1], 90, 25)), Status::FOUND,
          1.0 + 15.0 + 60.0 + std::hypot(10.0, 15.0), {{20, 25}, {20, 10}, {80, 10}});
    check("to the shore's own place", way(middle, At(*mesh, cell[2][0], 48, 10)), Status::FOUND, 12.0, {});
    check("the way to the shore alone", FindShore(*mesh->nav, settings, middle), Status::FOUND, 12.0, {});
    check("a goal that no way joins", way(middle, At(*mesh, isle, 115, 20)), Status::NO_CONNECTION, 0.0, {});
    check("a goal in the lake", way(At(*mesh, cell[0][0], 5, 5), middle), Status::BAD_INPUT, 0.0, {});
    check("both in the lake", way(edge, middle), Status::BAD_INPUT, 0.0, {});
    check("no rule, no start", FindPath(*mesh->nav, LakeSettings(false), middle, across), Status::BAD_INPUT, 0.0, {});
    check("the shore from a start on floor", FindShore(*mesh->nav, settings, across), Status::BAD_INPUT, 0.0, {});
    {
        // the bound is the way's from the shore on
        Settings bound = settings;
        bound.maxCost = round + 0.1;
        check("a bound that the way from the shore keeps", FindPath(*mesh->nav, bound, middle, across), Status::FOUND,
              12.0 + round, {{48, 10}, {20, 10}, {20, 50}});
        bound.maxCost = round - 0.1;
        check("a bound that it breaks", FindPath(*mesh->nav, bound, middle, across), Status::TOO_LONG, 0.0, {});
    }

    // dry to dry: with the rule and without it the same answer, round the lake
    Place const south = At(*mesh, cell[2][0], 48, 5);
    Answer const dry = way(south, across);
    check("dry to dry goes round", dry, Status::FOUND, 2.0 * std::hypot(28.0, 5.0) + 40.0, {{20, 10}, {20, 50}});
    Check(Difference(dry, FindPath(*mesh->nav, LakeSettings(false), south, across, &pieces), false).empty(),
          "lake/dry to dry is the plain answer");

    // regions: across the lake, round the bot itself (the way out alone), and one that lies in the lake
    Region region;
    region.centre[0] = 48.0f;
    region.centre[2] = 57.0f;
    region.greatest = 5.0;
    region.below = region.above = 2.0;
    Answer const toRegion = FindRegion(*mesh->nav, settings, middle, region, &pieces);
    Place const near = At(*mesh, cell[2][0], 48, 10);
    Answer const fromShore = FindRegion(*mesh->nav, settings, near, region, &pieces);
    Check(toRegion.status == Status::FOUND && fromShore.status == Status::FOUND &&
              std::fabs(toRegion.cost - fromShore.cost - 12.0) <= 0.01 && toRegion.cost < 12.0 + round &&
              JudgeLake(*mesh, toRegion, FindShore(*mesh->nav, settings, middle), fromShore).empty(),
          "lake/a region across it: " + std::string(Name(toRegion.status)) + " " + Num(toRegion.cost));
    region.centre[2] = 22.0f;
    region.greatest = 60.0;
    check("a region round the start: the way out alone", FindRegion(*mesh->nav, settings, middle, region, &pieces),
          Status::FOUND, 12.0, {});
    region.greatest = 5.0;
    Answer const inLake = FindRegion(*mesh->nav, settings, middle, region, &pieces);
    Check(inLake.status == Status::SHORT && Passes(*mesh, FilterKind::BOTS, inLake.polys.back()) &&
              std::fabs(inLake.cost - 12.0) <= 0.01,
          "lake/a region in it: short, on the shore: " + std::string(Name(inLake.status)) + " " + Num(inLake.cost));

    // round walls the rule holds as well: the near shore is walled, so the way leaves by the next one
    Walls walls;
    walls.wall = [&](float const* centre) { return centre[2] < 10.0f; };
    Answer const walled = FindPath(*mesh->nav, settings, walls, At(*mesh, cell[2][1], 50, 22), across, &pieces);
    check("walls on the near shore", walled, Status::FOUND, 28.0 + std::hypot(2.0, 5.0), {{50, 50}});
    // a rock in the lake, 2 yd from the start, that no way joins to the land: a shore for a goal on it only
    {
        MeshPlan rocky("rock", 256, 0.0f, 0.0f, 0.0f);
        std::vector<int> const rows = {0, 10, 30, 40, 50, 60};
        std::vector<std::vector<int>> at(5, std::vector<int>(5, -1));
        for (int c = 0; c < 5; ++c)
            for (int r = 0; r < 5; ++r)
                at[c][r] = rocky.Rect(xs[c], rows[r], xs[c + 1], rows[r + 1], 0,
                                      c > 0 && c < 4 && r > 0 && r < 4 && !(c == 2 && r == 2) ? MAGMA : GROUND);
        std::unique_ptr<BuiltMesh> const rock = rocky.Build();
        Pieces const its = BuildPieces(*rock->nav, FilterOf(FilterKind::BOTS));
        Place const from = At(*rock, at[2][1], 48, 28);
        Place const land = At(*rock, at[2][0], 48, 5);
        Region round;
        round.centre[0] = 48.0f;
        round.centre[2] = 5.0f;
        round.greatest = 3.0;
        round.below = round.above = 2.0;
        auto const yards = [&](std::string const& name, Answer const& got, Status status, double cost)
        {
            Check(got.status == status && (got.points.empty() || std::fabs(got.cost - cost) <= 0.01),
                  "lake/" + name + ": " + Name(got.status) + " " + Num(got.cost) + ", wants " + Name(status) + " " +
                      Num(cost));
        };
        yards("the rock is the nearest floor", FindShore(*rock->nav, settings, from), Status::FOUND, 2.0);
        yards("a goal on the land: not by the rock", FindPath(*rock->nav, settings, from, land, &its), Status::FOUND,
              23.0);
        yards("a goal on the rock", FindPath(*rock->nav, settings, from, At(*rock, at[2][2], 48, 38), &its),
              Status::FOUND, 10.0);
        yards("without pieces the rock is a shore", FindPath(*rock->nav, settings, from, land), Status::NO_CONNECTION,
              0.0);
        yards("a region on the land", FindRegion(*rock->nav, settings, from, round, &its), Status::FOUND, 20.0);
        round.centre[2] = 28.0f;
        yards("a region that takes in the rock alone", FindRegion(*rock->nav, settings, from, round, &its),
              Status::FOUND, 2.0);
        round.centre[2] = 18.0f;
        yards("a region of lava: short, from the nearest shore", FindRegion(*rock->nav, settings, from, round, &its),
              Status::SHORT, 2.0);
    }
    // PlaceFault: the start is a place
    Check(JudgePlace(*mesh->nav, settings, middle, true) == PlaceFault::NONE &&
              JudgePlace(*mesh->nav, settings, middle, false) == PlaceFault::NOT_FLOOR,
          "lake/a start in it is a place, an end is none");
}

// A floor of flags less the polygons that a rule leaves out
class ServingFilter : public dtQueryFilter
{
public:
    ServingFilter(dtQueryFilter const& flags, std::function<bool(dtPolyRef)> serves)
        : dtQueryFilter(flags), _serves(std::move(serves))
    {
    }

    bool passFilter(dtPolyRef const ref, dtMeshTile const* tile, dtPoly const* poly) const override
    {
        return dtQueryFilter::passFilter(ref, tile, poly) && _serves(ref);
    }

private:
    std::function<bool(dtPolyRef)> _serves;
};

struct LakeTally
{
    int starts = 0;
    int found = 0;
    int noShore = 0;
    int turning = 0;  // of the ways out: with a turn in the lake
    int passed = 0;   // of the ways out: past a nearer floor that is not joined to the goal
    int dry = 0;
    double gap = 0.0;  // the most the sampled reference lies over the search
    std::vector<std::string> reds;
};

// One random mesh, its ponds made lava: starts in it, and pairs on floor
void AskLake(std::uint64_t seed, int index, LakeTally& tally)
{
    constexpr double STEP = 0.25;
    RandomMesh const made = MakeRandom(seed, false);
    if (!made.mesh)
        return;
    BuiltMesh const& mesh = *made.mesh;
    Rng rng(seed ^ 0x6a09e667f3bcc909ull);
    std::vector<dtPolyRef> lake;
    std::vector<dtPolyRef> floor;
    for (dtPolyRef ref : mesh.polys)
    {
        if (Wet(mesh, ref) && rng.Chance(80))
            mesh.nav->setPolyFlags(ref, MAGMA);
        dtPoly const* poly = PolyOf(*mesh.nav, ref);
        if (poly && (poly->flags & (MAGMA | SLIME)))
            lake.push_back(ref);
        else if (Passes(mesh, FilterKind::BOTS, ref))
            floor.push_back(ref);
    }
    if (lake.empty() || floor.empty())
        return;

    Settings const settings = LakeSettings(true);
    Settings const plain = LakeSettings(false);
    Pieces const pieces = BuildPieces(*mesh.nav, FilterOf(FilterKind::BOTS));
    LinkGraph const graph(mesh, FilterKind::BOTS);
    Rims const rims = BuildRims(*mesh.nav);
    dtQueryFilter const both = MakeFilter(GROUND | WATER | MAGMA | SLIME, STEEP);
    Settings wide = plain;
    wide.waterFlags = 0;

    // every doorway out of the lake into floor, sampled
    std::vector<Place> doors;
    std::vector<dtPolyRef> from = lake;
    from.insert(from.end(), mesh.cons.begin(), mesh.cons.end());
    for (dtPolyRef out : from)
        for (dtPolyRef into : floor)
            for (Doorway const& door : Doorways(mesh, out, into))
            {
                int const steps = std::max(1, static_cast<int>(std::ceil(Dist(door.a, door.b) / STEP)));
                for (int i = 0; i <= steps; ++i)
                {
                    double const t = static_cast<double>(i) / steps;
                    Place at;
                    at.ref = into;
                    at.pos[0] = static_cast<float>(mesh.origin[0] + door.a.x + (door.b.x - door.a.x) * t);
                    at.pos[1] = mesh.origin[1];
                    at.pos[2] = static_cast<float>(mesh.origin[2] + door.a.z + (door.b.z - door.a.z) * t);
                    doors.push_back(at);
                }
            }

    auto const placeIn = [&](dtPolyRef ref)
    {
        // a point between the middle and one corner
        std::vector<XZ> const corners = Corners(mesh, ref);
        XZ middle = {0.0, 0.0};
        for (XZ corner : corners)
        {
            middle.x += corner.x / Size(corners);
            middle.z += corner.z / Size(corners);
        }
        XZ const corner = corners[static_cast<std::size_t>(rng.Below(Size(corners)))];
        double const t = rng.Unit();
        Place at;
        at.ref = ref;
        at.pos[0] = static_cast<float>(mesh.origin[0] + middle.x + (corner.x - middle.x) * t);
        at.pos[1] = mesh.origin[1];
        at.pos[2] = static_cast<float>(mesh.origin[2] + middle.z + (corner.z - middle.z) * t);
        return at;
    };
    for (int k = 0; k < 4; ++k)
    {
        Place const goal = placeIn(floor[static_cast<std::size_t>(rng.Below(Size(floor)))]);
        std::string why;
        if (k == 3)
        {
            Place const start = placeIn(floor[static_cast<std::size_t>(rng.Below(Size(floor)))]);
            ++tally.dry;
            why = Difference(FindPath(*mesh.nav, settings, start, goal, &pieces, &rims),
                             FindPath(*mesh.nav, plain, start, goal, &pieces, &rims), false);
        }
        else
        {
            Place const start = placeIn(lake[static_cast<std::size_t>(rng.Below(Size(lake)))]);
            ++tally.starts;
            // without the pieces any floor is a shore, with them floor that links lead from to the goal
            Pieces const* const handed = k ? &pieces : nullptr;
            std::vector<char> leads;
            for (dtPolyRef ref : graph.polys)
                leads.push_back(graph.Leads(ref, goal.ref) ? 1 : 0);
            // (a connection is never a shore itself: the floor it leads to is judged, and one out of the lava may lie
            // on no piece of floor)
            auto const serves = [&](dtPolyRef ref)
            {
                auto const known = graph.index.find(ref);
                return !handed || known == graph.index.end() || IsConnection(mesh, ref) || leads[known->second];
            };
            Answer const shore = FindShore(*mesh.nav, settings, start, &rims, serves);
            ServingFilter const serving(both, serves);
            wide.filter = &serving;
            std::vector<Place> ends;
            for (Place const& door : doors)
                if (serves(door.ref))
                    ends.push_back(door);
            Answer const nearest = ends.empty() ? Answer() : FindNearest(*mesh.nav, wide, start, ends);
            Answer const got = FindPath(*mesh.nav, settings, start, goal, handed, &rims);
            Answer const any = FindShore(*mesh.nav, settings, start, &rims);
            tally.passed += shore.status == Status::FOUND && any.mapLength < shore.mapLength - 0.01 ? 1 : 0;
            if (shore.status != Status::FOUND)
            {
                ++tally.noShore;
                if (nearest.status == Status::FOUND || shore.status != Status::NO_CONNECTION ||
                    got.status != shore.status)
                    why = std::string("no way out: ") + Name(shore.status) + ", the doorways " + Name(nearest.status);
            }
            else
            {
                tally.turning += shore.points.size() > 2 ? 1 : 0;
                double const over = nearest.mapLength - shore.mapLength;
                if (nearest.status != Status::FOUND || over < -0.01 || over > STEP / 2 + 0.01)
                    why = "way out " + Num(shore.mapLength) + ", the doorways " + Name(nearest.status) + " " +
                          Num(nearest.mapLength);
                tally.gap = std::max(tally.gap, over);
                Place at;
                at.ref = shore.polys.back();
                std::copy(shore.points.back().pos, shore.points.back().pos + 3, at.pos);
                if (why.empty())
                    why = JudgeLake(mesh, got, shore, FindPath(*mesh.nav, plain, at, goal, &pieces, &rims));
                if (why.empty() && handed && got.status != Status::FOUND)
                    why = std::string("a shore leads to the goal: ") + Name(got.status);
                tally.found += got.status == Status::FOUND ? 1 : 0;
            }
        }
        if (!why.empty())
            tally.reds.push_back("lake: random mesh " + std::to_string(index) + ", question " + std::to_string(k) +
                                 ": " + why);
    }
}

void CheckLake(Options const& options)
{
    CheckLakeCases();
    if (options.replay >= 0)
        return;
    LakeTally tally;
    int const meshes = std::min(options.meshes, 4000);
    for (int i = 0; i < meshes; ++i)
        AskLake(options.seed * 0x9e3779b97f4a7c15ull + static_cast<std::uint64_t>(i), i, tally);
    std::cout << "corner-path: lakes: " << tally.starts << " starts in lava on " << meshes << " random meshes: found "
              << tally.found << ", turning in the lake " << tally.turning
              << ", past a nearer floor apart from the goal " << tally.passed << ", no shore " << tally.noShore
              << ", the doorways' samples at most " << Num(tally.gap) << " yd over; " << tally.dry
              << " questions from floor\n";
    for (std::size_t i = 0; i < tally.reds.size() && i < 10; ++i)
        std::cout << "red: " << tally.reds[i] << "\n";
    Check(tally.reds.empty(), "lake: " + std::to_string(tally.reds.size()) + " random questions are red");
    Check(meshes < 1000 || (tally.found && tally.turning && tally.noShore && tally.passed),
          "lake: the random questions meet no way, no turn, no floor apart or no lake without a shore");
}

// ---------------------------------------------------------------------------------------------------------------
// Links that lead one way only (Pieces)
// ---------------------------------------------------------------------------------------------------------------

// A region whose floor the start does not reach is answered with the way to the nearest point it does reach, and a lake
// is left by a shore that leads to the goal.
void CheckOneWayCases()
{
    DropsMesh const drops = MakeDrops();
    BuiltMesh const& m = *drops.mesh;
    Settings settings;
    settings.filter = &FilterOf(FilterKind::BOTS);
    Pieces const pieces = BuildPieces(*m.nav, *settings.filter);
    struct RegionCase
    {
        char const* name;
        Place start;
        float x;  // the region's centre on the plan, z = 5
        float h;
        Status status;
        double cost;
        double endX;
    };
    Place const top = At(m, drops.top, 5, 5, 12);
    Place const mid = At(m, drops.mid, 25, 5, 6);
    Place const low = At(m, drops.low, 45, 5);
    for (RegionCase const& c :
         {RegionCase{"on the floor above", mid, 5.0f, 12.0f, Status::SHORT, 5.0, 20.0},
          RegionCase{"two floors above", low, 5.0f, 12.0f, Status::SHORT, 5.0, 40.0},
          RegionCase{"two floors below", top, 45.0f, 0.0f, Status::FOUND, 38.0, 43.0},
          RegionCase{"on the island, nearest from below", top, 65.0f, 0.0f, Status::SHORT, 45.0, 50.0}})
        for (Pieces const* handed : {static_cast<Pieces const*>(nullptr), &pieces})
        {
            Region region;
            region.centre[0] = m.origin[0] + c.x;
            region.centre[1] = m.origin[1] + c.h;
            region.centre[2] = m.origin[2] + 5.0f;
            region.greatest = 2.0;
            region.below = region.above = 2.0;
            Answer const got = FindRegion(*m.nav, settings, c.start, region, handed);
            XZ const end = got.points.empty() ? XZ{0.0, 0.0} : m.MapOf(got.points.back().pos);
            Check(got.status == c.status && std::fabs(got.cost - c.cost) <= 0.01 && Dist(end, {c.endX, 5.0}) <= 0.01,
                  std::string("one way/a region ") + c.name + (handed ? ", with the pieces" : "") + ": " +
                      Name(got.status) + " " + Num(got.cost) + ", end (" + Num(end.x) + ", " + Num(end.z) + ")");
        }

    // a lake (x 10..30) between two shores; a link leads from the far one to the near one and none back. A goal on the
    // far shore: the near one, 8 yd from the start, does not lead there, so the way goes out 12 yd to the far one
    for (bool mirrored : {false, true})
    {
        MeshPlan plan("lake, one way", 64, 0.0f, 0.0f, 0.0f);
        auto const x = [mirrored](int at) { return mirrored ? 40 - at : at; };
        auto const rect = [&](int x0, int x1, unsigned char area)
        { return plan.Rect(std::min(x(x0), x(x1)), 0, std::max(x(x0), x(x1)), 10, 0, area); };
        int const near = rect(0, 10, GROUND);
        int const lava = rect(10, 30, MAGMA);
        int const far = rect(30, 40, GROUND);
        plan.Con({x(31), 5, 0}, {x(9), 5, 0}, false);
        std::unique_ptr<BuiltMesh> const lake = plan.Build();
        Pieces const its = BuildPieces(*lake->nav, *settings.filter);
        Place const start = At(*lake, lava, static_cast<float>(x(18)), 5);
        Place const goal = At(*lake, far, static_cast<float>(x(38)), 5);
        Place const nearGoal = At(*lake, near, static_cast<float>(x(2)), 5);
        Region region;
        std::copy(goal.pos, goal.pos + 3, region.centre);
        region.greatest = 2.0;
        region.below = region.above = 2.0;
        auto const yards = [&](std::string const& name, Answer const& got, double cost)
        {
            Check(got.status == Status::FOUND && std::fabs(got.cost - cost) <= 0.01,
                  "one way/a lake, " + name + (mirrored ? ", mirrored: " : ": ") + Name(got.status) + " " +
                      Num(got.cost) + ", wants " + Num(cost));
        };
        yards("a goal on the far shore", FindPath(*lake->nav, LakeSettings(true), start, goal, &its), 20.0);
        yards("a region on the far shore", FindRegion(*lake->nav, LakeSettings(true), start, region, &its), 18.0);
        yards("a goal on the near shore", FindPath(*lake->nav, LakeSettings(true), start, nearGoal, &its), 16.0);
    }

    // two hundred floors, a drop from each to the next: more pieces led to than a word of the table has bits
    {
        constexpr int FLOORS = 200;
        MeshPlan plan("a chain of drops", 1024, 0.0f, 0.0f, 0.0f);
        std::vector<int> floors;
        for (int i = 0; i < FLOORS; ++i)
        {
            floors.push_back(plan.Rect(5 * i, 0, 5 * i + 4, 4));
            if (i)
                plan.Con({5 * i - 2, 2, 0}, {5 * i + 1, 2, 0}, false);
        }
        std::unique_ptr<BuiltMesh> const mesh = plan.Build();
        Pieces const table = BuildPieces(*mesh->nav, *settings.filter);
        std::string why;
        for (int i = 0; i < FLOORS; ++i)
            for (int j = i + 1; j < FLOORS && why.empty(); ++j)
            {
                why = JudgePair(table, mesh->polys[floors[i]], mesh->polys[floors[j]], true, false);
                if (!why.empty())
                    why = "floors " + std::to_string(i) + " and " + std::to_string(j) + " " + why;
            }
        Check(why.empty(), "one way/a chain of drops: " + why);
    }

    // a hundred ledges over one ground, and a pit in it: the table stays as small as what the ledges lead to
    {
        constexpr int LEDGES = 100;
        MeshPlan plan("ledges", 512, 0.0f, 0.0f, 0.0f);
        int const ground = plan.Rect(0, 0, 400, 10);
        int const pit = plan.Rect(410, 0, 420, 10);
        plan.Con({399, 5, 0}, {411, 5, 0}, false);
        std::vector<int> ledges;
        for (int i = 0; i < LEDGES; ++i)
        {
            ledges.push_back(plan.Rect(4 * i, 12, 4 * i + 3, 15, 6));
            plan.Con({4 * i + 1, 13, 6}, {4 * i + 1, 8, 0}, false);
        }
        std::unique_ptr<BuiltMesh> const mesh = plan.Build();
        Pieces const table = BuildPieces(*mesh->nav, *settings.filter);
        std::string why;
        for (int ledge : ledges)
            for (int end : {ground, pit})
                if (why.empty())
                    why = JudgePair(table, mesh->polys[ledge], mesh->polys[end], true, false);
        if (why.empty())
            why = JudgePair(table, mesh->polys[ledges.front()], mesh->polys[ledges.back()], false, false);
        // per polygon one number, per one-way link its two polygons in either order, per piece a row and a
        // column, two rows and the main floor's number
        std::size_t const links = LEDGES + 1;
        std::size_t const most = 3 * sizeof(std::uint32_t) + table.PolygonCount() * sizeof(std::uint32_t) +
                                 2 * links * sizeof(Pieces::OneWayLink) + (LEDGES + 2) * 2 * sizeof(std::uint32_t) +
                                 2 * sizeof(std::uint64_t) + sizeof(std::uint32_t);
        Check(why.empty() && table.OneWayLinks().size() == links && table.Bytes() <= most,
              "one way/a hundred ledges over one ground: " + why + ", " + std::to_string(table.OneWayLinks().size()) +
                  " links, " + std::to_string(table.Bytes()) + " bytes (at most " + std::to_string(most) + ")");
    }
}

// The main floor: the piece of the most polygons, however wide another is, and every piece as big as a land; a ledge
// that only leads down onto it reaches it.
void CheckMainFloor()
{
    MeshPlan plan("a main floor", 64, 0.0f, 0.0f, 0.0f);
    auto const row = [&](int z, int polygons)
    {
        int first = 0;
        for (int i = 0; i < polygons; ++i)
        {
            int const added = plan.Rect(4 * i, z, 4 * i + 4, z + 4);
            first = i ? first : added;
        }
        return first;
    };
    int const main = row(0, 5);
    int const isle = row(10, 3);
    int const wide = plan.Rect(0, 30, 60, 60);
    int const ledge = plan.Rect(40, 0, 44, 4);
    int const isleLedge = plan.Rect(40, 10, 44, 14);
    int const pit = plan.Rect(50, 0, 54, 4);
    plan.Con({41, 2, 0}, {17, 2, 0}, false);
    plan.Con({41, 12, 0}, {9, 12, 0}, false);
    plan.Con({18, 1, 0}, {51, 1, 0}, false);
    std::unique_ptr<BuiltMesh> const mesh = plan.Build();
    dtQueryFilter filter;
    filter.setIncludeFlags(0xffff);
    filter.setExcludeFlags(0);
    struct Case
    {
        char const* name;
        std::size_t land;
        std::vector<int> reach;
        std::vector<int> others;
    };
    for (Case const& c : {Case{"the biggest alone", MAIN_FLOOR_POLYGONS, {main, ledge}, {isle, wide, isleLedge, pit}},
                          Case{"with an isle of its own", 3, {main, ledge, isle, isleLedge}, {wide, pit}}})
    {
        Pieces const table = BuildPieces(*mesh->nav, filter, c.land);
        for (int polygon : c.reach)
            Check(table.ReachesMain(mesh->polys[polygon]),
                  std::string("main floor/") + c.name + ": " + std::to_string(polygon) + " does not reach it");
        for (int polygon : c.others)
            Check(!table.ReachesMain(mesh->polys[polygon]),
                  std::string("main floor/") + c.name + ": " + std::to_string(polygon) + " reaches it");
        Check(!table.ReachesMain(0), std::string("main floor/") + c.name + ": no polygon reaches it");
    }
    Check(!Pieces().ReachesMain(mesh->polys[main]), "main floor/pieces that hold nothing");
}

// Two floors that only a jump link joins: a way for a bot and its pets, along the link's direction, and none for any
// other creature or a real player. The floors are those of MMapMgr.h (PathGenerator.cpp asserts the numbers).
// A bot with its head under lava: PathGenerator::UpdateFilter adds the lava to what its filter includes, and the filter
// still excludes it. No goal of such a bot lies in the lava; the way to the shore is rule 11's.
void CheckLavaIsNoFloor()
{
    constexpr unsigned short BOT = GROUND | WATER | 0x60 | JUMP;
    MeshPlan plan("a lava lake", 64, 0.0f, 0.0f, 0.0f);
    int const shore = plan.Rect(0, 0, 10, 10);
    int const lava = plan.Rect(10, 0, 20, 10, 0, MAGMA);
    std::unique_ptr<BuiltMesh> const mesh = plan.Build();
    Floors const floors(*mesh->nav, 0xff);
    dtQueryFilter filter;
    filter.setIncludeFlags(BOT | MAGMA);
    filter.setExcludeFlags(0xff & ~BOT);
    Settings settings;
    settings.filter = &filter;
    Place const dry = At(*mesh, shore, 5, 5);
    Place const hot = At(*mesh, lava, 15, 5);
    Check(floors.Holds(MAGMA) && !(floors.KindsOf(filter) & MAGMA), "under lava: lava is none of the bot's kinds");
    Check(FindPath(*mesh->nav, settings, dry, hot, nullptr).status != Status::FOUND &&
              FindPath(*mesh->nav, settings, hot, dry, nullptr).status != Status::FOUND,
          "under lava: no way over the lava");
}

void CheckJumpLinkFloors()
{
    constexpr unsigned short MOVING = 0x60;
    constexpr unsigned short WALKER = GROUND | STEEP | MOVING;
    constexpr unsigned short SWIMMER = WALKER | WATER | MAGMA;
    constexpr unsigned short BOT = GROUND | WATER | MOVING | JUMP;
    static_assert(BOT == 0xe9 && WALKER == 0x71 && SWIMMER == 0x7b && (WALKER | JUMP) == 0xf1 &&
                  (SWIMMER | JUMP) == 0xfb);
    struct Walker
    {
        char const* name;
        unsigned short kinds;
        bool jumps;
    };
    for (bool bothWays : {false, true})
    {
        MeshPlan plan("a jump link", 64, 0.0f, 0.0f, 0.0f);
        int const topPoly = plan.Rect(0, 0, 10, 10, 12);
        int const lowPoly = plan.Rect(20, 0, 30, 10);
        plan.Con({9, 5, 12}, {21, 5, 0}, bothWays, JUMP);
        std::unique_ptr<BuiltMesh> const mesh = plan.Build();
        Place const top = At(*mesh, topPoly, 5, 5, 12);
        Place const low = At(*mesh, lowPoly, 25, 5);
        Floors const floors(*mesh->nav, 0xff);
        std::string const link = bothWays ? "jump link/both ways, " : "jump link/down only, ";
        Check(!floors.MixedPolygons() && floors.Holds(JUMP) && floors.Holds(GROUND | MOVING) && !floors.Holds(MOVING),
              link + "the mesh's kinds");
        for (Walker const& walker :
             {Walker{"a bot", BOT, true}, Walker{"a bot's pet", WALKER | JUMP, true},
              Walker{"a bot's pet that swims", SWIMMER | JUMP, true},
              Walker{"a bot while the moving floors are away", BOT & ~MOVING, true},
              Walker{"a creature", WALKER, false}, Walker{"a creature that swims, a real player", SWIMMER, false}})
        {
            dtQueryFilter filter;
            floors.SetFlags(walker.kinds, filter);
            Settings settings;
            settings.filter = &filter;
            Pieces const& pieces = floors.Of(walker.kinds);
            for (bool down : {true, false})
            {
                Place const& from = down ? top : low;
                Place const& to = down ? low : top;
                bool const leads = walker.jumps && (down || bothWays);
                std::string const told = link + walker.name + (down ? ", down" : ", up");
                Check(pieces.Reaches(from.ref, to.ref) == leads && pieces.Apart(from.ref, to.ref) == !leads,
                      told + ": the pieces");
                for (Pieces const* handed : {static_cast<Pieces const*>(nullptr), &pieces})
                {
                    Answer const got = FindPath(*mesh->nav, settings, from, to, handed);
                    Check(leads ? got.status == Status::FOUND && std::fabs(got.cost - 20.0) <= 0.01
                                : got.status == Status::NO_CONNECTION,
                          told + (handed ? ", with the pieces: " : ": ") + Name(got.status) + " " + Num(got.cost));
                }
            }
        }
    }
}

// Takes the link from one polygon to another out of the first's list. False when there is none.
bool CutLink(BuiltMesh const& mesh, dtPolyRef from, dtPolyRef to)
{
    dtMeshTile const* tile = nullptr;
    dtPoly const* poly = PolyOf(*mesh.nav, from, &tile);
    unsigned int* next = &tile->polys[poly - tile->polys].firstLink;
    for (; *next != DT_NULL_LINK; next = &tile->links[*next].next)
        if (tile->links[*next].ref == to)
        {
            *next = tile->links[*next].next;
            return true;
        }
    return false;
}

struct OneWayTally
{
    int cut = 0;  // links cut in one direction
    std::uint64_t pairs = 0;
    std::uint64_t oneWay = 0;   // pairs with a way in one direction only
    std::uint64_t circled = 0;  // pairs on one piece that no links which lead both ways join
    std::size_t links = 0;
    std::size_t most = 0;  // floor polygons of the largest mesh
    int ways = 0;
    int apart = 0;
    int found = 0;
    int cutShort = 0;
    BackwardsTally backwards;
};

// One random mesh of floors of 8 yd, some a kind the bots leave out, which touch or stand alone, with connections
// between them, most of them one way, and at times with links of any kind cut in one direction. Every pair of its floor
// polygons is held against the walk over the links. Then, where no link was cut, ways and regions: the same answer with
// the pieces and without, a way exactly where the links lead, and no node where the pieces hold the two apart. Empty:
// green.
std::string AskOneWay(std::uint64_t seed, bool large, OneWayTally& tally)
{
    constexpr int CELL_YARDS = 8;
    Rng rng(seed);
    MeshPlan plan("one way", 2 * CELL_YARDS, 0.0f, 0.0f, 0.0f);
    int const columns = large ? 14 : 1 + rng.Below(5);
    int const rows = large ? 12 : 1 + rng.Below(4);
    int const touching = rng.Below(101);  // in a hundred: floors as wide as their cell
    std::vector<std::array<int, 2>> cells;
    for (int c = 0; c < columns; ++c)
        for (int r = 0; r < rows; ++r)
        {
            if (rng.Chance(15))
                continue;
            int const yards = rng.Chance(touching) ? CELL_YARDS : CELL_YARDS - 2;
            int const x = c * CELL_YARDS;
            int const z = r * CELL_YARDS;
            plan.Rect(x, z, x + yards, z + yards, 0, rng.Chance(85) ? GROUND : rng.Chance(50) ? WATER : MAGMA);
            cells.push_back({x, z});
        }
    if (cells.empty())
        return "";
    int const connections = rng.Below(2 * Size(cells) + 1);
    int const bothWays = rng.Chance(50) ? 0 : 30;
    for (int i = 0; i < connections; ++i)
    {
        auto const inside = [&]()
        {
            std::array<int, 2> const& cell = cells[rng.Below(Size(cells))];
            return P3{cell[0] + 1 + rng.Below(CELL_YARDS - 3), cell[1] + 1 + rng.Below(CELL_YARDS - 3), 0};
        };
        P3 const from = inside();
        P3 const to = inside();
        plan.Con(from, to, rng.Chance(bothWays));
    }
    std::unique_ptr<BuiltMesh> const made = plan.Build();
    if (!made)
        return "it could not be built";
    BuiltMesh const& mesh = *made;
    FilterKind const kind = rng.Chance(70) ? FilterKind::BOTS : FilterKind::ALL;
    int cut = 0;
    if (rng.Chance(30))
    {
        LinkGraph const whole(mesh, FilterKind::ALL);
        for (int cuts = 1 + rng.Below(Size(cells)); cuts > 0; --cuts)
        {
            int const from = rng.Below(Size(whole.polys));
            std::vector<int> const& leads = whole.next[from];
            if (!leads.empty() && CutLink(mesh, whole.polys[from], whole.polys[leads[rng.Below(Size(leads))]]))
                ++cut;
        }
    }
    tally.cut += cut;

    LinkGraph const graph(mesh, kind);
    LinkGraph both = graph;  // the links alone that lead both ways
    std::vector<std::array<dtPolyRef, 2>> oneWay;
    for (int i = 0; i < Size(graph.polys); ++i)
    {
        both.next[i].clear();
        for (int to : graph.next[i])
            if (std::count(graph.next[to].begin(), graph.next[to].end(), i))
                both.next[i].push_back(to);
            else
                oneWay.push_back({graph.polys[i], graph.polys[to]});
    }
    std::sort(oneWay.begin(), oneWay.end());
    oneWay.erase(std::unique(oneWay.begin(), oneWay.end()), oneWay.end());

    Settings settings;
    settings.filter = &FilterOf(kind);
    settings.waterFlags = WATER;
    Pieces const pieces = BuildPieces(*mesh.nav, *settings.filter);
    tally.links += oneWay.size();
    tally.most = std::max(tally.most, graph.polys.size());
    std::string const told = plan.Describe();
    if (pieces.PolygonCount() != graph.polys.size())
        return "the pieces hold " + std::to_string(pieces.PolygonCount()) + " polygons of " +
               std::to_string(graph.polys.size()) + "\n" + told;
    if (!std::equal(oneWay.begin(), oneWay.end(), pieces.OneWayLinks().begin(), pieces.OneWayLinks().end(),
                    [](std::array<dtPolyRef, 2> const& want, Pieces::OneWayLink const& got)
                    { return want[0] == got.from && want[1] == got.to; }))
        return std::to_string(pieces.OneWayLinks().size()) + " one-way links, not the mesh's " +
               std::to_string(oneWay.size()) + "\n" + told;

    for (dtPolyRef ref : graph.polys)
    {
        std::vector<dtPolyRef> arriving;
        for (std::array<dtPolyRef, 2> const& link : oneWay)
            if (link[1] == ref && IsConnection(mesh, link[0]))
                arriving.push_back(link[0]);
        std::span<Pieces::OneWayLink const> const listed = pieces.Arriving(ref);
        if (!std::equal(arriving.begin(), arriving.end(), listed.begin(), listed.end(),
                        [ref](dtPolyRef want, Pieces::OneWayLink const& got)
                        { return got.from == want && got.to == ref; }))
            return std::to_string(listed.size()) + " connections arrive on a polygon, not the mesh's " +
                   std::to_string(arriving.size()) + "\n" + told;
    }

    std::vector<std::vector<char>> reached;
    for (dtPolyRef ref : graph.polys)
        reached.push_back(graph.From(ref));
    for (int i = 0; i < Size(graph.polys); ++i)
    {
        std::vector<char> const joined = both.From(graph.polys[i]);
        for (int j = 0; j <= i; ++j)
        {
            bool const there = reached[i][j] != 0;
            bool const back = reached[j][i] != 0;
            std::string const why = JudgePair(pieces, graph.polys[i], graph.polys[j], there, back);
            if (!why.empty())
                return "floor polygons " + std::to_string(i) + " and " + std::to_string(j) + " " + why + "\n" + told;
            ++tally.pairs;
            tally.oneWay += there != back ? 1 : 0;
            tally.circled += there && back && !joined[j] ? 1 : 0;
        }
    }

    // A cut link proves the table alone: the search leans on floors that touch being linked both ways (the header), and
    // may miss a way round an edge that is not
    std::vector<dtPolyRef> grounds;
    for (dtPolyRef ref : graph.polys)
        if (!IsConnection(mesh, ref))
            grounds.push_back(ref);
    if (cut || grounds.empty())
        return "";
    auto const place = [&]() { return RandomPlace(rng, mesh, grounds[rng.Below(Size(grounds))]); };
    for (int q = 0; q < 3; ++q)
    {
        Place const from = place();
        Place const to = place();
        bool const leads = graph.Leads(from.ref, to.ref);
        Answer const plain = FindPath(*mesh.nav, settings, from, to);
        Answer const got = FindPath(*mesh.nav, settings, from, to, &pieces);
        ++tally.ways;
        tally.apart += leads ? 0 : 1;
        if (got.status != (leads ? Status::FOUND : Status::NO_CONNECTION) || plain.status != got.status ||
            std::fabs(plain.cost - got.cost) > 1e-9 || (!leads && got.counters.nodesMade))
            return std::string("a way: ") + Name(got.status) + " " + Num(got.cost) + " in " +
                   std::to_string(got.counters.nodesMade) + " nodes with the pieces, " + Name(plain.status) + " " +
                   Num(plain.cost) + " without, and the links " + (leads ? "lead" : "do not lead") + " there\n" + told;
    }
    Place const from = place();
    std::array<float, 3> const centre = CentreOf(mesh, mesh.polys[rng.Below(Size(mesh.polys))]);
    Region region;
    std::copy(centre.begin(), centre.end(), region.centre);
    region.greatest = 1.0 + 4.0 * rng.Unit();
    region.below = region.above = 2.0;
    Answer const plain = FindRegion(*mesh.nav, settings, from, region);
    Answer const got = FindRegion(*mesh.nav, settings, from, region, &pieces);
    // several points may lie equally near the centre: the distance is the same
    auto const off = [&region](Answer const& a)
    {
        return a.points.empty()
                   ? 0.0
                   : std::hypot(a.points.back().pos[0] - region.centre[0], a.points.back().pos[2] - region.centre[2]);
    };
    tally.found += got.status == Status::FOUND ? 1 : 0;
    tally.cutShort += got.status == Status::SHORT ? 1 : 0;
    if (plain.status != got.status || (got.status != Status::FOUND && got.status != Status::SHORT) ||
        (got.status == Status::FOUND ? std::fabs(got.cost - plain.cost) : std::fabs(off(got) - off(plain))) > 0.01)
        return std::string("a region: ") + Name(got.status) + " " + Num(got.cost) + ", " + Num(off(got)) +
               " yd off with the pieces, " + Name(plain.status) + " " + Num(plain.cost) + ", " + Num(off(plain)) +
               " yd without\n" + told;

    std::string const why = AskBackwards(rng, mesh, kind, pieces, grounds, tally.backwards);
    return why.empty() ? "" : "backwards: " + why + "\n" + told;
}

// The questions backwards were of every kind: what they hold against the forward answers is there to be found.
void CheckBackwardsTally(std::string const& name, BackwardsTally const& tally)
{
    std::cout << "corner-path: " << name << ", backwards: " << tally.asked << " goals, " << tally.pairs
              << " starts: " << tally.apart << " do not lead there, " << tally.oneWay << " lead there and not back, "
              << tally.otherCost << " cost another sum back, " << tally.entering
              << " enter water (several times, by rule: " << tally.rules[0] << ", " << tally.rules[1] << ", "
              << tally.rules[2] << ", " << tally.rules[3] << "), " << tally.connected
              << " walk a connection; prices turn the choice " << tally.turned << " times, forwards " << tally.turnedOut
              << "; regions " << tally.regions << " found, " << tally.regionShort << " short; " << tally.red
              << " red\n";
    bool const every = tally.apart && tally.oneWay && tally.otherCost && tally.connected && tally.turned &&
                       tally.turnedOut && tally.regions && tally.regionShort && tally.rules[0] && tally.rules[1] &&
                       tally.rules[2] && tally.rules[3];
    Check(every, name + ": the questions backwards hold every kind");
}

// The questions to places with prices were of every kind, and wrong prices show in them.
void CheckPricedTally(PricedTally const& tally)
{
    std::cout << "corner-path: places with prices: " << tally.asked << " lists of " << tally.places
              << " places, both ways: " << tally.none << " reach none, " << tally.aimed
              << " start outside the region; the prices turn the choice " << tally.turned
              << " times; a dearer place with the prices left out " << tally.leftOut << " times, taken off "
              << tally.takenOff << "; " << tally.red << " red\n";
    Check(tally.none && tally.aimed && tally.turned && tally.leftOut && tally.takenOff,
          "places with prices: the questions hold every kind");
}

// PricedEnds.h by hand: what a region holds, and the choice on the drops, which lead one way.
void CheckPricedCases()
{
    using namespace Acore::PricedEnds;
    Fit fit;
    Check(fit.Take(3.0, 4.0, -10.0) && fit.Take(0.0, 1.0, 2.0) && fit.Greatest() == 5.0 + SLACK &&
              fit.Below() == 10.0 + SLACK && fit.Above() == 2.0 + SLACK,
          "prices/fit: the region reaches its farthest place");
    double const nan = std::numeric_limits<double>::quiet_NaN();
    Check(!fit.Take(FARTHEST, 1.0, 0.0) && !fit.Take(nan, 0.0, 0.0) && !fit.Take(0.0, 0.0, nan) &&
              fit.Greatest() == 5.0 + SLACK && fit.Below() == 10.0 + SLACK,
          "prices/fit: a place too far or not finite is refused and changes nothing");

    DropsMesh const drops = MakeDrops();
    BuiltMesh const& m = *drops.mesh;
    Settings settings;
    settings.filter = &FilterOf(FilterKind::BOTS);
    Pieces const pieces = BuildPieces(*m.nav, *settings.filter);
    Place const top = At(m, drops.top, 5, 5, 12);
    Place const mid = At(m, drops.mid, 25, 5, 6);
    Place const low = At(m, drops.low, 45, 5);
    Place const isle = At(m, drops.isle, 65, 5);
    auto const wants = [&](std::string const& name, bool backwards, Place const& from, std::vector<Region::Point> list,
                           double cost, std::optional<std::size_t> end)
    {
        Settings asked = settings;
        asked.backwards = backwards;
        Region region;
        std::copy(from.pos, from.pos + 3, region.centre);
        // as wide as a list may be
        Fit wide;
        Check(wide.Take(FARTHEST, 0.0, 0.0), "prices/" + name + ": the farthest place is taken");
        region.greatest = static_cast<float>(wide.Greatest());
        region.below = region.above = 100.0;
        region.points = std::move(list);
        Answer const got = FindRegion(*m.nav, asked, from, region, &pieces);
        std::optional<std::size_t> const chosen = ChosenPoint(got, region);
        Check(got.status == (end ? Status::FOUND : Status::SHORT) && chosen == end &&
                  (!end || std::fabs(got.cost - cost) <= 0.01),
              "prices/" + name + ": " + Name(got.status) + " " + Num(got.cost) + ", place " +
                  (chosen ? std::to_string(*chosen) : "none"));
    };
    wants("the way down, the nearer dear", true, low, {{top, 0.0}, {mid, 25.0}}, 40.0, 0);
    wants("the way down, the nearer cheap enough", true, low, {{top, 0.0}, {mid, 15.0}}, 35.0, 1);
    wants("two prices on one spot", true, low, {{mid, 9.0}, {mid, 3.0}, {top, 0.0}}, 23.0, 1);
    wants("from the top", false, top, {{low, 5.0}, {mid, 30.0}}, 45.0, 0);
    wants("nothing leads up", false, low, {{top, 0.0}, {mid, 0.0}}, 0.0, std::nullopt);
    wants("no place leads here", true, top, {{isle, 0.0}, {low, 0.0}}, 0.0, std::nullopt);
}

// ---------------------------------------------------------------------------------------------------------------
// Ways with an end under water (WaterWay.h)
// ---------------------------------------------------------------------------------------------------------------

namespace WB = Acore::WaterBoxes;
namespace WW = Acore::WaterWay;

// Blocks of 8 x 8 yd, 8 yd high, in columns of three below the ground. On top each column is land, a lake's surface
// (the mesh has water there) or nothing; below, each block is open water, a dry room with a floor, or rock.
struct WetWorld
{
    static constexpr int BLOCK = 8;
    static constexpr int DEEP = 3;
    static constexpr int CELLS_PER_YARD = 3;  // 1600 cells to a tile of 1600 / 3 yd
    static constexpr float ORIGIN = 64.0f;
    static constexpr float LOWEST = -32.0f;

    enum class Top { NONE, LAND, LAKE, STEEP, LID };  // LID: floor over a place to breathe
    enum class Block { ROCK, WATER, ROOM };

    WetWorld(int columns, int rows)
        : Columns(columns), Rows(rows), Tops(columns * rows, Top::NONE), Blocks(columns * rows * DEEP, Block::ROCK)
    {
    }

    Top& TopOf(int c, int r) { return Tops[c * Rows + r]; }
    Block& At(int c, int r, int d) { return Blocks[(c * Rows + r) * DEEP + d]; }

    // The middle of a block; Detour's x is the world's y
    WB::Point Middle(int c, int r, int d) const
    {
        return {ORIGIN + (r + 0.5) * BLOCK, ORIGIN + (c + 0.5) * BLOCK, -(d + 0.5) * BLOCK};
    }

    WW::End OnTop(int c, int r) const
    {
        WW::End end;
        end.At = {ORIGIN + (r + 0.5) * BLOCK, ORIGIN + (c + 0.5) * BLOCK, 0.0};
        end.Floor = ::At(*Mesh, TopPolys[c * Rows + r], (c + 0.5f) * BLOCK, (r + 0.5f) * BLOCK, -LOWEST);
        return end;
    }

    WW::End InRoom(int c, int r, int d) const
    {
        WW::End end;
        end.At = Middle(c, r, d);
        end.Floor = ::At(*Mesh, RoomPolys[(c * Rows + r) * DEEP + d], (c + 0.5f) * BLOCK, (r + 0.5f) * BLOCK,
                         -(d + 1) * BLOCK - LOWEST);
        return end;
    }

    WW::End Below(int c, int r, int d) const { return {Middle(c, r, d), true, {}}; }

    void Build(bool doors = true)
    {
        MeshPlan plan("wet", 64, ORIGIN, LOWEST + MeshOver, ORIGIN);
        WB::TileFile file;
        file.TileX = file.TileY = 31;
        file.Cells = 1600;
        file.Height = 1.0f;
        std::vector<std::vector<std::uint32_t>> links;
        std::vector<int> number(Blocks.size(), -1);
        std::vector<WB::Point> rooms;
        TopPolys.assign(Tops.size(), -1);
        RoomPolys.assign(Blocks.size(), -1);
        auto const rect = [&](int c, int r, int h, unsigned char area)
        { return plan.Rect(c * BLOCK, r * BLOCK, (c + 1) * BLOCK, (r + 1) * BLOCK, h, area); };
        for (int c = 0; c < Columns; ++c)
            for (int r = 0; r < Rows; ++r)
            {
                if (TopOf(c, r) != Top::NONE)
                    TopPolys[c * Rows + r] = rect(c, r, int(-LOWEST), TopOf(c, r) == Top::LAKE    ? WATER
                                                                    : TopOf(c, r) == Top::STEEP ? STEEP
                                                                                                : GROUND);

                for (int d = 0; d < DEEP; ++d)
                {
                    int const i = (c * Rows + r) * DEEP + d;
                    if (At(c, r, d) == Block::ROOM)
                        RoomPolys[i] = rect(c, r, int(-LOWEST) - (d + 1) * BLOCK, GROUND);

                    if (At(c, r, d) != Block::WATER)
                        continue;

                    int const side = BLOCK * CELLS_PER_YARD;
                    int const first = int(ORIGIN) * CELLS_PER_YARD;
                    WB::Box box;
                    box.Min = {first + r * side, first + c * side, -(d + 1) * BLOCK};
                    box.Max = {box.Min[0] + side, box.Min[1] + side, -d * BLOCK};
                    if (!d && (TopOf(c, r) == Top::LAKE || TopOf(c, r) == Top::LID))
                    {
                        box.Surface = std::uint16_t(side * side);
                        box.AirX = box.AirY = std::uint8_t(side / 2);
                        box.Air = 3.5f;
                    }
                    number[i] = Size(file.Boxes);
                    file.Boxes.push_back(box);
                    links.emplace_back();
                    auto const join = [&](int other)
                    {
                        if (number[other] < 0)
                            return;
                        links[number[i]].push_back(number[other]);
                        links[number[other]].push_back(number[i]);
                    };
                    if (d)
                        join(i - 1);
                    if (r)
                        join(i - DEEP);
                    if (c)
                        join(i - Rows * DEEP);
                }
            }
        for (int c = 0; doors && c < Columns; ++c)
            for (int r = 0; r < Rows; ++r)
                for (int d = 0; d < DEEP; ++d)
                    for (std::array<int, 2> const by : {std::array{1, 0}, {-1, 0}, {0, 1}, {0, -1}})
                    {
                        int const c2 = c + by[0], r2 = r + by[1];
                        if (At(c, r, d) != Block::ROOM || c2 < 0 || r2 < 0 || c2 >= Columns || r2 >= Rows ||
                            At(c2, r2, d) != Block::WATER)
                            continue;
                        WB::Point room = Middle(c, r, d);
                        double const off = 0.5 * BLOCK - 0.5 / CELLS_PER_YARD;
                        room.X += by[1] * off + (by[1] ? 0.0 : 0.5 / CELLS_PER_YARD);
                        room.Y += by[0] * off + (by[0] ? 0.0 : 0.5 / CELLS_PER_YARD);
                        room.Z -= 0.5 * BLOCK - 0.5;
                        rooms.push_back(room);
                    }
        file.First.push_back(0);
        for (std::vector<std::uint32_t>& list : links)
        {
            std::sort(list.begin(), list.end());
            file.Links.insert(file.Links.end(), list.begin(), list.end());
            file.First.push_back(std::uint32_t(file.Links.size()));
        }
        for (std::array<int, 2> const drop : Drops)
            plan.Con({drop[0] * BLOCK + 4, 4, int(-LOWEST)}, {drop[1] * BLOCK + 4, 4, int(-LOWEST)}, false);
        std::vector<std::string> refusals;
        Mesh = plan.Build();
        Query.reset(dtAllocNavMeshQuery());
        Water = file.Boxes.empty() ? nullptr : WB::Water::Make({file}, refusals, rooms);
        Floor = BuildPieces(*Mesh->nav, FilterOf(FilterKind::BOTS));
        Check(Mesh && dtStatusSucceed(Query->init(Mesh->nav, 512)) && refusals.empty(), "wet: the world is built");
    }

    WW::Question Ask(WW::End const& start, WW::End const& goal, double limit) const
    {
        WW::Question q;
        q.Mesh = Mesh->nav;
        q.Query = Query.get();
        q.Settings.filter = &FilterOf(FilterKind::BOTS);
        q.Settings.waterEntryPenalty = PENALTY;
        q.Pieces = &Floor;
        q.Water = Water.get();
        q.Start = start;
        q.Goal = goal;
        q.StartLimit = q.GoalLimit = limit;
        return q;
    }

    struct FreeQuery
    {
        void operator()(dtNavMeshQuery* query) const { dtFreeNavMeshQuery(query); }
    };

    int Columns;
    int Rows;
    std::vector<Top> Tops;
    std::vector<Block> Blocks;
    std::vector<std::array<int, 2>> Drops;  // from the top of one column of row 0 to another's, one way
    float MeshOver = 0.0f;  // how far the whole mesh lies over the blocks; the place to breathe is 0.5 below them
    std::vector<int> TopPolys;
    std::vector<int> RoomPolys;
    std::unique_ptr<BuiltMesh> Mesh;
    std::unique_ptr<dtNavMeshQuery, FreeQuery> Query;
    std::shared_ptr<WB::Water const> Water;
    Pieces Floor;
};

std::string Name(WW::Word word)
{
    static char const* const names[] = {"NoDive", "Found", "NoWater", "Blocked", "Deep", "TooLong", "Cut"};
    return names[static_cast<int>(word)];
}

double YardsOf(WB::Point const& a, WB::Point const& b)
{
    return std::hypot(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
}

std::string Text(WB::Point const& p) { return "(" + Num(p.X) + ", " + Num(p.Y) + ", " + Num(p.Z) + ")"; }

// Walks and swims an answer again. Empty when it is a way from the start to the goal by the header's rules.
std::string JudgeWet(WetWorld const& world, WW::Question const& q, WW::Answer const& got)
{
    if (got.Is != WW::Word::Found)
        return got.Legs.empty() ? "" : "a word with legs";
    if (got.Legs.empty())
        return "no legs";

    std::vector<WB::Point> points;
    Acore::PathStretches::Stretches stretches;
    WW::Lay(got, points, stretches, [](WB::Point const& p) { return p; },
            [](Answer const& walk, std::vector<WB::Point>& out, Acore::PathStretches::Stretches&)
            {
                for (std::size_t i = 1; i < walk.points.size(); ++i)
                    out.push_back({walk.points[i].pos[2], walk.points[i].pos[0], walk.points[i].pos[1]});
            });
    auto const is = [](WB::Point const& a, WB::Point const& b) { return YardsOf(a, b) < 0.1; };
    auto const place = [](WW::End const& end)
    { return end.Under ? end.At : WB::Point{end.Floor.pos[2], end.Floor.pos[0], end.Floor.pos[1]}; };
    // a place beside the boxes: the way starts there all the same, and ends in the nearest box
    bool const beside = q.Start.Under && world.Water->BoxAt(q.Start.At) == WB::NONE;
    WB::Point goal = place(q.Goal);
    if (q.Goal.Under && world.Water->BoxAt(goal) == WB::NONE)
        goal = world.Water->Near(goal, WW::BOX_REACH).value_or(goal);
    if (!is(points.front(), place(q.Start)) || !is(points.back(), goal))
        return "it does not lead from the start to the goal";

    double cost = 0.0;
    std::size_t dives = 0;
    for (std::size_t i = 0; i < got.Legs.size(); ++i)
    {
        WW::Leg const& leg = got.Legs[i];
        if (i && leg.IsDive() == got.Legs[i - 1].IsDive())
            return "two dives or two walks in turn";
        if (!leg.IsDive())
        {
            PathPoint const& first = leg.Walk.points.front();
            PathPoint const& last = leg.Walk.points.back();
            Place from, to;
            from.ref = leg.Walk.polys.front();
            to.ref = leg.Walk.polys.back();
            std::copy(first.pos, first.pos + 3, from.pos);
            std::copy(last.pos, last.pos + 3, to.pos);
            Answer const walk = FindPath(*q.Mesh, q.Settings, from, to, q.Pieces);
            if (walk.status != Status::FOUND || std::fabs(walk.cost - (leg.Walk.cost - leg.Walk.endPrice)) > 0.01)
                return "a walk of " + Num(leg.Walk.cost) + " yd that costs " + Num(walk.cost);
            cost += walk.cost;
            continue;
        }

        if (stretches.size() <= dives)
            return "a dive without a stretch";
        Acore::PathStretches::Stretch const& stretch = stretches[dives++];
        if (stretch.from >= stretch.to || stretch.to >= points.size() ||
            stretch.kind != Acore::PathStretches::StretchKind::Dive || !is(points[stretch.from], leg.Swim.front()) ||
            !is(points[stretch.to], leg.Swim.back()))
            return "a stretch that is not its dive";
        double yards = 0.0;
        for (std::size_t k = stretch.from; k < stretch.to; ++k)
        {
            yards += YardsOf(points[k], points[k + 1]);
            // a joint with the floor: a point at the water's level, or one on a room's floor behind its door
            bool const joint = (k == stretch.from && i) || (k + 1 == stretch.to && i + 1 < got.Legs.size());
            auto const level = [&](WB::Point p)
            {
                p.Z -= world.Water->BoxAt(p) == WB::NONE ? 0.5 + world.MeshOver : 0.0;
                return p;
            };
            // lines that pass a corner of the rock: a few hundredths of a yard are no wall
            auto const clear = [&](WB::Point from, WB::Point to)
            {
                for (std::array<double, 3> const by : {std::array{0.0, 0.0, 0.0}, {0.05, 0.0, 0.0}, {-0.05, 0.0, 0.0},
                         {0.0, 0.05, 0.0}, {0.0, -0.05, 0.0}, {0.0, 0.0, 0.05}, {0.0, 0.0, -0.05}})
                    if (world.Water->IsClear({from.X + by[0], from.Y + by[1], from.Z + by[2]},
                                             {to.X + by[0], to.Y + by[1], to.Z + by[2]}))
                        return true;
                return false;
            };
            // off a surface, from beside the boxes too
            bool const off = ((q.Start.Afloat && k == stretch.from) || (q.Goal.Afloat && k + 1 == stretch.to)) &&
                YardsOf(points[k], points[k + 1]) <= WW::BOX_REACH;
            if (!(beside && !k) && !off && !clear(level(points[k]), level(points[k + 1])) &&
                !(joint && YardsOf(points[k], points[k + 1]) < 3.0))
                return "a dive that leaves the water from " + Text(points[k]) + " to " + Text(points[k + 1]);
        }
        if (yards > (i ? q.GoalLimit : q.StartLimit) + 0.01 || std::fabs(yards - leg.Yards) > 0.1)
            return "a dive of " + Num(yards) + " yd, told as " + Num(leg.Yards);
        cost += WW::SWIM_PRICE * yards;
    }
    if (dives != stretches.size() || std::fabs(cost - got.Cost) > 0.2)
        return "a cost of " + Num(got.Cost) + " that is " + Num(cost);
    return "";
}

// The same way with points at most so many yards apart in its dives: every turn kept and no yard added,
// so it is the line JudgeWet has judged
std::string JudgeStepped(WW::Answer const& got, double yards)
{
    WW::Answer stepped = got;
    WW::Step(stepped, yards);
    for (std::size_t i = 0; i < stepped.Legs.size(); ++i)
    {
        std::vector<WB::Point> const& places = stepped.Legs[i].Swim;
        std::size_t kept = 0;
        double swum = 0.0;
        for (std::size_t k = 0; k < places.size(); ++k)
        {
            swum += k ? YardsOf(places[k - 1], places[k]) : 0.0;
            if (k && YardsOf(places[k - 1], places[k]) > yards + 1e-6)
                return "a step of " + Num(YardsOf(places[k - 1], places[k])) + " yd";
            if (kept < got.Legs[i].Swim.size() && YardsOf(places[k], got.Legs[i].Swim[kept]) < 1e-9)
                ++kept;
        }
        if (kept != got.Legs[i].Swim.size())
            return "a dive that lost a turn between its steps";
        if (std::fabs(swum - got.Legs[i].Yards) > 1e-6)
            return "steps beside the dive's line";
    }
    return "";
}

// Every place where an end's water can be left, each with the swim there: what the search picks from, without its looks
// and limits. An end on floor is one place at no swim.
struct WetPlace
{
    Place Floor;
    double Yards;
};

std::vector<WetPlace> WetPlaces(WW::Question const& q, WW::End const& end)
{
    if (!end.Under)
        return {{end.Floor, 0.0}};

    std::vector<WetPlace> places;
    for (WB::Exit const& exit : q.Water->AllExits(q.Water->BoxAt(end.At)))
    {
        WB::Way const out = q.Water->Between(end.At, exit.Place, 1e6);
        WB::Way const back = q.Water->Between(exit.Place, end.At, 1e6);
        WB::Point const at = exit.Door == WB::NONE ? exit.Place : q.Water->GetDoors()[exit.Door].Room;
        float const point[3] = {float(at.Y), float(at.Z), float(at.X)};
        float const extents[3] = {1.0f, 1.0f, 1.0f};
        WetPlace place;
        place.Floor.ref = NearestPlace(*q.Query, point, extents, *q.Settings.filter, place.Floor.pos);
        place.Yards = std::min(out.Yards, back.Yards);
        if (place.Floor.ref)
            places.push_back(place);
    }
    return places;
}

struct WetTally
{
    std::array<int, 7> words{};
    int two = 0;    // dives with a walk between them
    int doors = 0;  // ways through a door
    int cheap = 0;  // ways held against the cheapest
    int red = 0;
};

// Random worlds against every place the water can be left, one walk each.
void AskWet(std::uint64_t seed, WetTally& tally, bool tell)
{
    Rng rng(seed);
    WetWorld world(3 + rng.Below(6), 1 + rng.Below(6));
    int const wet = 30 + rng.Below(50);
    for (int c = 0; c < world.Columns; ++c)
        for (int r = 0; r < world.Rows; ++r)
        {
            for (int d = 0; d < WetWorld::DEEP; ++d)
                world.At(c, r, d) = rng.Chance(wet) ? WetWorld::Block::WATER
                    : d && rng.Chance(40) ? WetWorld::Block::ROOM : WetWorld::Block::ROCK;
            bool const water = world.At(c, r, 0) == WetWorld::Block::WATER;
            world.TopOf(c, r) = water && rng.Chance(50) ? WetWorld::Top::LAKE
                : rng.Chance(70) ? WetWorld::Top::LAND : WetWorld::Top::NONE;
        }
    // A mesh needs a polygon
    world.TopOf(0, 0) = WetWorld::Top::LAND;
    world.Build();
    if (!world.Water)
        return;

    auto const any = [&]
    {
        for (;;)
        {
            int const c = rng.Below(world.Columns), r = rng.Below(world.Rows), d = rng.Below(WetWorld::DEEP);
            WetWorld::Block const block = world.At(c, r, d);
            if (rng.Chance(35) && world.TopOf(c, r) != WetWorld::Top::NONE)
                return world.OnTop(c, r);
            if (block == WetWorld::Block::ROOM && rng.Chance(40))
                return world.InRoom(c, r, d);
            if (block == WetWorld::Block::WATER || rng.Chance(5))
                return world.Below(c, r, d);
        }
    };
    for (int ask = 0; ask < 6; ++ask)
    {
        static constexpr double LIMITS[] = {8.0, 20.0, 40.0, 70.0, 400.0};
        WW::Question q = world.Ask(any(), any(), LIMITS[rng.Below(5)]);
        q.GoalLimit = LIMITS[rng.Below(5)];
        WW::Answer const got = WW::Find(q);
        ++tally.words[static_cast<int>(got.Is)];
        std::string why = JudgeWet(world, q, got);
        if (why.empty())
            why = JudgeStepped(got, 4.0);

        bool const under = q.Start.Under || q.Goal.Under;
        auto const boxless = [&](WW::End const& end) { return end.Under && world.Water->BoxAt(end.At) == WB::NONE; };
        if (why.empty() && (!under != (got.Is == WW::Word::NoDive)))
            why = "NoDive is for two dry ends";
        if (why.empty() && got.Is == WW::Word::NoWater && !boxless(q.Start) && !boxless(q.Goal))
            why = "NoWater with both in it";
        if (why.empty() && under && !boxless(q.Start) && !boxless(q.Goal))
        {
            // the least any way costs within the limits, and whether there is one without them. The search leaves a
            // box where the swim comes into it, not in its middle, so a limit is held with some room on either side
            double best = std::numeric_limits<double>::infinity();
            double sure = best;
            bool past = false;  // the sure one's swim is longer than the first look
            bool joined = false;
            auto const offer = [&](double cost, double up, double down)
            {
                joined = true;
                if (0.75 * up - 6.0 <= q.StartLimit && 0.75 * down - 6.0 <= q.GoalLimit)
                    best = std::min(best, cost);
                if (1.25 * up + 6.0 <= q.StartLimit && 1.25 * down + 6.0 <= q.GoalLimit && cost < sure)
                {
                    sure = cost;
                    past = std::max(up, down) + 6.0 > WW::FIRST_LOOKS[0];
                }
            };
            WB::Way through;
            if (q.Start.Under && q.Goal.Under)
                through = world.Water->Between(q.Start.At, q.Goal.At, 1e6);
            if (through.Is == WB::Answer::Found)
                offer(WW::SWIM_PRICE * through.Yards, through.Yards, through.Yards);
            for (WetPlace const& up : WetPlaces(q, q.Start))
                for (WetPlace const& down : WetPlaces(q, q.Goal))
                {
                    Answer const walk = FindPath(*q.Mesh, q.Settings, up.Floor, down.Floor, q.Pieces);
                    if (walk.status == Status::FOUND)
                        offer(walk.cost + WW::SWIM_PRICE * (up.Yards + down.Yards), up.Yards, down.Yards);
                }
            bool const found = got.Is == WW::Word::Found;
            if (!found && std::isfinite(sure))
                why = "a way of " + Num(sure) + " yd is there";
            else if (!found && got.Is != (joined ? WW::Word::Deep : WW::Word::Blocked))
                why = joined ? "a longer way is there" : "nothing joins them";
            else if (found && !joined)
                why = "a way where nothing joins them";
            // both under water: any way will do, the search does not weigh all pairs
            else if (found && std::isfinite(sure) && !(q.Start.Under && q.Goal.Under))
            {
                ++tally.cheap;
                // and past the first look the search takes what is cheap enough
                if (got.Cost > (past ? WW::CHEAP_ENOUGH : 1.15) * sure + 12.0 || got.Cost < best / 1.45 - 20.0)
                    why = "it costs " + Num(got.Cost) + " yd, the cheapest " + Num(sure);
            }
            tally.two += found && Size(got.Legs) == 3;
            tally.doors += found && under && (!q.Start.Under || !q.Goal.Under) &&
                (q.Start.Under ? q.Goal : q.Start).Floor.pos[1] < -1.0f;
        }
        if (!why.empty() && ++tally.red <= 5 && tell)
            std::cout << "red: wet world " << seed << ", ask " << ask << ", " << Text(q.Start.At) << " to "
                      << Text(q.Goal.At) << ", limits " << q.StartLimit << " and " << q.GoalLimit << ": "
                      << Name(got.Is) << ": " << why << "\n";
    }
}

void CheckWetCases(int worlds)
{
    using Top = WetWorld::Top;
    using Block = WetWorld::Block;
    // Seen from the side, columns 0 to 8:
    //
    //        land | lake | lake | rock | rock | lake | land | land | land
    //   0         | ~~~~ | ~~~~ |      |      | ~~~~ |      |      |
    //   1         | ~~~~ | ~~~~ | ~tunnel~~~~ | ~~~~ |      | ~~~~ |        a pocket under land without a way out
    //   2         |      | ~~~~ | room |      |      |      |      |
    //
    // Nothing on the mesh joins the first lake to the second, or the room to anything.
    WetWorld world(9, 1);
    for (int const c : {0, 6, 7, 8})
        world.TopOf(c, 0) = Top::LAND;
    for (int const c : {1, 2, 5})
    {
        world.TopOf(c, 0) = Top::LAKE;
        world.At(c, 0, 0) = world.At(c, 0, 1) = Block::WATER;
    }
    world.At(2, 0, 2) = world.At(3, 0, 1) = world.At(4, 0, 1) = world.At(7, 0, 1) = Block::WATER;
    world.At(3, 0, 2) = Block::ROOM;
    world.Build();
    WW::End const west = world.OnTop(0, 0), east = world.OnTop(6, 0), room = world.InRoom(3, 0, 2);
    WW::End const tunnel = world.Below(3, 0, 1), deep = world.Below(2, 0, 2);
    auto const wants = [&](std::string const& name, WW::End const& start, WW::End const& goal, double limit,
                           WW::Word word, double cost = 0.0)
    {
        WW::Question const q = world.Ask(start, goal, limit);
        WW::Answer const got = WW::Find(q);
        std::string const why = JudgeWet(world, q, got);
        Check(got.Is == word && why.empty() && (!cost || std::fabs(got.Cost - cost) < 1.0),
              "wet/" + name + ": " + Name(got.Is) + ", " + Num(got.Cost) + " yd" + (why.empty() ? "" : ": " + why));
    };
    wants("from land down into a lake", west, deep, 100.0, WW::Word::Found);
    wants("from the lake back to land", deep, west, 100.0, WW::Word::Found);
    wants("into the tunnel", west, tunnel, 40.0, WW::Word::Found);
    wants("out of the tunnel", tunnel, east, 40.0, WW::Word::Found);
    wants("into the tunnel, out of breath", west, tunnel, 9.0, WW::Word::Deep);
    wants("the tunnel is no way from floor to floor", west, east, 400.0, WW::Word::NoDive);
    Check(FindPath(*world.Mesh->nav, world.Ask(west, east, 0.0).Settings, west.Floor, east.Floor).status ==
              Status::NO_CONNECTION, "wet/the mesh does not join the two lakes");
    // a swimmer at the surface: the first lake is closed but for the tunnel
    auto const afloat = [&](int c)
    {
        WW::End end = world.OnTop(c, 0);
        end.Afloat = true;
        return end;
    };
    wants("off a closed lake by the tunnel", afloat(1), east, 60.0, WW::Word::Found);
    wants("onto a closed lake by the tunnel", east, afloat(1), 60.0, WW::Word::Found);
    wants("onto a closed lake, out of breath", east, afloat(1), 20.0, WW::Word::Deep);
    wants("from one lake to the other", afloat(5), afloat(1), 60.0, WW::Word::Found);
    wants("off a closed lake, out of breath", afloat(1), east, 20.0, WW::Word::Deep);
    wants("from a lake to its own shore", afloat(1), west, 60.0, WW::Word::NoDive);
    wants("standing at the closed lake", world.OnTop(1, 0), east, 60.0, WW::Word::NoDive);
    wants("into the room", tunnel, room, 60.0, WW::Word::Found);
    wants("out of the room", room, deep, 60.0, WW::Word::Found);
    wants("into the room, out of breath", tunnel, room, 5.0, WW::Word::Deep);
    wants("the pocket under the land", east, world.Below(7, 0, 1), 400.0, WW::Word::Blocked);
    wants("between the pocket and the tunnel", tunnel, world.Below(7, 0, 1), 400.0, WW::Word::Blocked);
    wants("a place in rock", west, world.Below(6, 0, 2), 400.0, WW::Word::NoWater);
    // straight through: 16 yd
    wants("from water to water", world.Below(2, 0, 1), world.Below(4, 0, 1), 20.0, WW::Word::Found, 24.0);
    world.Build(false);
    wants("a room without a door", tunnel, world.InRoom(3, 0, 2), 400.0, WW::Word::Blocked);
    wants("off a closed lake to a room without a door", afloat(1), world.InRoom(3, 0, 2), 400.0, WW::Word::Blocked);
    // no boxes under the swimmer, those of the next column within reach
    world.At(1, 0, 0) = world.At(1, 0, 1) = Block::ROCK;
    world.Build();
    wants("off a closed lake whose boxes begin beside the swimmer", afloat(1), world.OnTop(6, 0), 60.0,
          WW::Word::Found);
    wants("onto it", world.OnTop(6, 0), afloat(1), 60.0, WW::Word::Found);
    world.At(1, 0, 0) = world.At(1, 0, 1) = Block::WATER;
    world.Build(false);
    WW::Question dear = world.Ask(west, tunnel, 40.0);
    dear.Settings.maxCost = 30.0;
    Check(WW::Find(dear).Is == WW::Word::TooLong, "wet/a cost bound");
    dear.Water = nullptr;
    Check(WW::Find(dear).Is == WW::Word::NoWater, "wet/a map without boxes");

    // Two wells in land, not joined below: up, over the land, down
    WetWorld wells(6, 1);
    for (int c = 0; c < 6; ++c)
        wells.TopOf(c, 0) = c == 1 || c == 4 ? Top::LAKE : Top::LAND;
    for (int const c : {1, 4})
        wells.At(c, 0, 0) = wells.At(c, 0, 1) = Block::WATER;
    wells.Build();
    WW::Question const q = wells.Ask(wells.Below(1, 0, 1), wells.Below(4, 0, 1), 20.0);
    WW::Answer const over = WW::Find(q);
    std::string const why = JudgeWet(wells, q, over);
    Check(over.Is == WW::Word::Found && Size(over.Legs) == 3 && why.empty(), "wet/from well to well over land: " +
          Name(over.Is) + " " + why);

    // A lake with a shore, and a drop from there to a land of its own: a way out of the water, none into it
    WetWorld drop(4, 1);
    drop.TopOf(0, 0) = Top::LAKE;
    drop.TopOf(1, 0) = drop.TopOf(3, 0) = Top::LAND;
    drop.At(0, 0, 0) = drop.At(0, 0, 1) = Block::WATER;
    drop.Drops = {{1, 3}};
    drop.Build();
    WW::Question const out = drop.Ask(drop.Below(0, 0, 1), drop.OnTop(3, 0), 100.0);
    WW::Question const in = drop.Ask(drop.OnTop(3, 0), drop.Below(0, 0, 1), 100.0);
    WW::Answer const down = WW::Find(out);
    Check(down.Is == WW::Word::Found && JudgeWet(drop, out, down).empty() && WW::Find(in).Is == WW::Word::Blocked,
          "wet/a drop on the way leads out of the water and not into it");

    // A lake over the swimmer whose shore leads to the goal by 370 yd of winding land or, without its first piece, not
    // at all; a tunnel of 80 yd to another lake beside the goal. Both need a look past the first, FIRST_LOOKS.
    for (bool const joined : {true, false})
    {
        WetWorld wide(14, 7);
        auto const land = [&](int c0, int r0, int c1, int r1)
        {
            for (int c = c0; c <= c1; ++c)
                for (int r = r0; r <= r1; ++r)
                    wide.TopOf(c, r) = Top::LAND;
        };
        land(0, 1, 0, 2);
        land(0, 2, 11, 2);
        land(11, 3, 11, 4);
        land(0, 4, 11, 4);
        land(0, 5, 0, 6);
        land(0, 6, 13, 6);
        land(13, 0, 13, 6);
        land(11, 0, 13, 0);
        if (!joined)
            wide.TopOf(0, 1) = Top::NONE;
        for (int const c : {0, 10})
        {
            wide.TopOf(c, 0) = Top::LAKE;
            wide.At(c, 0, 0) = Block::WATER;
        }
        for (int c = 0; c <= 10; ++c)
            wide.At(c, 0, 1) = Block::WATER;
        wide.Build();
        for (bool const up : {true, false})
        {
            WW::End const below = wide.Below(0, 0, 1), goal = wide.OnTop(11, 0);
            WW::Question const far = up ? wide.Ask(below, goal, 200.0) : wide.Ask(goal, below, 200.0);
            WW::Answer const way = WW::Find(far);
            std::string const fault = JudgeWet(wide, far, way);
            Check(way.Is == WW::Word::Found && way.SwimYards > 60.0 && way.Cost < 200.0 && fault.empty(),
                  "wet/the far way out, " + std::string(joined ? "dear" : "no") + " way by the near one: " +
                      Name(way.Is) + ", " + Num(way.Cost) + " yd " + fault);
        }
    }

    // A start on steep ground, which is no floor of the pieces: a goal past the first look all the same
    {
        WetWorld slope(14, 1);
        slope.TopOf(0, 0) = Top::STEEP;
        slope.TopOf(1, 0) = Top::LAKE;
        slope.At(1, 0, 0) = Block::WATER;
        for (int c = 1; c < 14; ++c)
            slope.At(c, 0, 1) = Block::WATER;
        slope.Build();
        dtQueryFilter steep = FilterOf(FilterKind::BOTS);
        steep.setIncludeFlags(static_cast<unsigned short>(steep.getIncludeFlags() | STEEP));
        steep.setExcludeFlags(static_cast<unsigned short>(steep.getExcludeFlags() & ~STEEP));
        WW::Question from = slope.Ask(slope.OnTop(0, 0), slope.Below(13, 0, 1), 200.0);
        from.Settings.startFilter = &steep;
        WW::Answer const way = WW::Find(from);
        Check(way.Is == WW::Word::Found && way.SwimYards > 60.0, "wet/from steep ground: " + Name(way.Is));
    }

    // The mesh has a lake's surface up to 1.5 yd over the place to breathe: the level lies a yard over the middle of
    // the top cell and the mesh rounds up. Farther over it is a bridge.
    for (float const over : {0.8f, 1.3f})
    {
        WetWorld pool(2, 1);
        pool.TopOf(0, 0) = Top::LAND;
        pool.TopOf(1, 0) = Top::LAKE;
        pool.At(1, 0, 0) = pool.At(1, 0, 1) = Block::WATER;
        pool.MeshOver = over;
        pool.Build();
        for (bool const up : {true, false})
        {
            WW::End const below = pool.Below(1, 0, 1), shore = pool.OnTop(0, 0);
            WW::Question const ask = up ? pool.Ask(below, shore, 100.0) : pool.Ask(shore, below, 100.0);
            WW::Answer const way = WW::Find(ask);
            std::string const fault = JudgeWet(pool, ask, way);
            Check(way.Is == (over < 1.0f ? WW::Word::Found : WW::Word::Blocked) && fault.empty(),
                  "wet/a surface " + Num(over + 0.5) + " yd over the place to breathe, " + (up ? "up: " : "down: ") +
                      Name(way.Is) + " " + fault);
        }
    }

    // That holds for the surface alone: a lid over the place to breathe and a door's floor lie at most 1 yd over it
    for (auto const& [door, over, open] :
         {std::tuple{false, 0.3f, true}, {false, 0.8f, false}, {true, 1.3f, true}, {true, 1.7f, false}})
    {
        WetWorld closed(3, 1);
        closed.TopOf(0, 0) = Top::LAND;
        closed.TopOf(1, 0) = Top::LID;
        closed.At(1, 0, 0) = closed.At(1, 0, 1) = Block::WATER;
        closed.At(2, 0, 1) = Block::ROOM;
        closed.MeshOver = over;
        closed.Build();
        WW::End const below = closed.Below(1, 0, 1), dry = door ? closed.InRoom(2, 0, 1) : closed.OnTop(0, 0);
        for (bool const up : {true, false})
        {
            WW::Answer const way = WW::Find(up ? closed.Ask(below, dry, 100.0) : closed.Ask(dry, below, 100.0));
            Check(way.Is == (open ? WW::Word::Found : WW::Word::Blocked),
                  std::string("wet/") + (door ? "a door's floor " : "a lid ") + Num(door ? over - 0.5 : over + 0.5) +
                      " yd over the place, " + (up ? "up: " : "down: ") + Name(way.Is));
        }
    }

    WetTally tally;
    for (int i = 0; i < worlds; ++i)
        AskWet(20261228 + std::uint64_t(i), tally, true);
    std::cout << "wet worlds: " << worlds << ";";
    for (std::size_t i = 0; i < tally.words.size(); ++i)
        std::cout << " " << Name(static_cast<WW::Word>(i)) << " " << tally.words[i];
    std::cout << "; two dives " << tally.two << ", a room at one end " << tally.doors << ", held against the cheapest "
              << tally.cheap << "; red " << tally.red << "\n";
    Check(!tally.red, "wet/the random worlds: " + std::to_string(tally.red) + " red");
    Check(worlds < 300 || (tally.two > 10 && tally.doors > 10 && tally.cheap > 100), "wet/the worlds hold every kind");
}

// Rule 12 by hand: the drops, which lead one way, and a pond.
void CheckBackwardsCases()
{
    DropsMesh const drops = MakeDrops();
    BuiltMesh const& m = *drops.mesh;
    Settings back;
    back.filter = &FilterOf(FilterKind::BOTS);
    back.backwards = true;
    Pieces const pieces = BuildPieces(*m.nav, *back.filter);
    Place const top = At(m, drops.top, 5, 5, 12);
    Place const mid = At(m, drops.mid, 25, 5, 6);
    Place const low = At(m, drops.low, 45, 5);
    Place const isle = At(m, drops.isle, 65, 5);
    auto const wants = [](std::string const& name, Answer const& got, Status status, double cost = 0.0, int end = -1)
    {
        Check(got.status == status && std::fabs(got.cost - cost) <= 0.01 && got.end == end,
              "backwards/" + name + ": " + Name(got.status) + " " + Num(got.cost) + ", end " + std::to_string(got.end) +
                  "; wants " + Name(status) + " " + Num(cost) + ", end " + std::to_string(end));
    };
    wants("from two floors above", FindNearest(*m.nav, back, low, {isle, top}, &pieces), Status::FOUND, 40.0, 1);
    wants("the floor between is nearer", FindNearest(*m.nav, back, low, {top, mid}, &pieces), Status::FOUND, 20.0, 1);
    wants("nothing leads up", FindNearest(*m.nav, back, top, {mid, low}, &pieces), Status::NO_CONNECTION);
    // a goal under one-way drops (jump-movement JM6, a route's goal end): of the nodes above and beyond the one above
    // leads to it; asked forwards it reaches neither
    NearestEnds const leading = FindNearestEnds(*m.nav, back, low, {isle, top}, 5, 100.0, &pieces);
    Check(leading.status == Status::FOUND && leading.ends.size() == 1 && leading.ends[0].end == 1 &&
              std::fabs(leading.ends[0].cost - 40.0) <= 0.01,
          "backwards/the ends that lead to a floor below: the upper floor alone");
    Settings forward = back;
    forward.backwards = false;
    NearestEnds const outward = FindNearestEnds(*m.nav, forward, low, {isle, top}, 5, 100.0, &pieces);
    Check(outward.status == Status::NO_CONNECTION && outward.ends.empty(),
          "backwards/the ends that lead to a floor below: forwards none is reached");
    // the pieces list the connections that arrive: without them, or with another floor's, nothing is answered
    wants("without the pieces", FindNearest(*m.nav, back, low, {top}), Status::BAD_INPUT);
    Pieces const others = BuildPieces(*m.nav, FilterOf(FilterKind::ALL));
    wants("with another floor's pieces", FindNearest(*m.nav, back, low, {top}, &others), Status::BAD_INPUT);
    wants("a way between two places", FindPath(*m.nav, back, low, top, &pieces), Status::BAD_INPUT);

    Region region;
    std::copy(top.pos, top.pos + 3, region.centre);
    region.greatest = 2.0;
    region.below = region.above = 2.0;
    wants("a region two floors above", FindRegion(*m.nav, back, low, region, &pieces), Status::FOUND, 38.0, 0);
    wants("a region without the pieces", FindRegion(*m.nav, back, low, region), Status::BAD_INPUT);
    // the listed points' prices: the floor between is 20 yd nearer, and loses once it costs more than that
    region.greatest = 100.0;
    region.below = region.above = 20.0;
    region.points = {{mid, 19.0}, {top, 0.0}};
    wants("a price below the difference", FindRegion(*m.nav, back, low, region, &pieces), Status::FOUND, 39.0, 0);
    region.points = {{mid, 21.0}, {top, 0.0}};
    Answer const dear = FindRegion(*m.nav, back, low, region, &pieces);
    wants("a price above the difference", dear, Status::FOUND, 40.0, 0);
    Check(!dear.polys.empty() && dear.polys.back() == top.ref && dear.endPrice == 0.0,
          "backwards/a price above the difference: the way leads from the upper floor");
    region.points.clear();
    region.greatest = 2.0;
    region.below = region.above = 2.0;
    std::copy(low.pos, low.pos + 3, region.centre);
    // nothing on the lowest floor leads up: the nearest to it that leads to the middle one is that floor's own side
    wants("a region below", FindRegion(*m.nav, back, mid, region, &pieces), Status::SHORT, 5.0, 0);

    // an entry is paid where the walk goes in: from the bank into the water, not from the water onto the bank
    MeshPlan plan("bank and water", 64, 0.0f, 0.0f, 0.0f);
    int const bank = plan.Rect(0, 0, 10, 10, 0, GROUND);
    int const water = plan.Rect(10, 0, 20, 10, 0, WATER);
    int const lava = plan.Rect(20, 0, 30, 10, 0, MAGMA);
    std::unique_ptr<BuiltMesh> const shore = plan.Build();
    Pieces const its = BuildPieces(*shore->nav, *back.filter);
    Place const dry = At(*shore, bank, 5, 5);
    Place const wet = At(*shore, water, 15, 5);
    back.waterFlags = WATER;
    back.waterEntryPenalty = 7.0;
    Answer const into = FindNearest(*shore->nav, back, wet, {dry}, &its);
    wants("into water", into, Status::FOUND, 17.0, 0);
    Check(into.waterEntries.size() == 1 && into.waterEntries[0].from == dry.ref && into.waterEntries[0].into == wet.ref,
          "backwards/the entry leads from the bank into the water");
    wants("out of water", FindNearest(*shore->nav, back, dry, {wet}, &its), Status::FOUND, 10.0, 0);
    back.waterRule = WaterRule::GOAL_FREE;
    wants("into water, the goal's entry free", FindNearest(*shore->nav, back, wet, {dry}, &its), Status::FOUND, 10.0,
          0);
    wants("a straight way between two places", FindPath(*shore->nav, back, wet, dry, &its), Status::BAD_INPUT);
    // a way may begin in a lake that hurts or on a start's own floor; backwards neither is asked
    Place const burning = At(*shore, lava, 25, 5);
    std::copy(dry.pos, dry.pos + 3, region.centre);
    for (bool lake : {false, true})
    {
        back.lakeFilter = lake ? &LakeFlags() : nullptr;
        back.startFilter = lake ? nullptr : &FilterOf(FilterKind::ALL);
        std::string const passed = lake ? ", in a lake" : ", a start's own";
        wants("an end that is no floor" + passed, FindNearest(*shore->nav, back, wet, {burning}, &its),
              Status::BAD_INPUT);
        wants("a start that is no floor" + passed, FindRegion(*shore->nav, back, burning, region, &its),
              Status::BAD_INPUT);
    }
}

void CheckOneWay(Options const& options)
{
    CheckOneWayCases();
    CheckMainFloor();
    CheckJumpLinkFloors();
    CheckLavaIsNoFloor();
    CheckBackwardsCases();
    CheckPricedCases();
    CheckWetCases(options.wet < 0 ? options.meshes / 3 : options.wet);
    if (options.replay >= 0)
        return;
    constexpr int MESHES = 20000;  // small ones: seconds, whatever --meshes asks of the other sections
    constexpr int LARGE_EVERY = 50;
    OneWayTally tally;
    int red = 0;
    for (int i = 0; i < MESHES; ++i)
    {
        std::uint64_t const seed =
            (options.seed * 0x9e3779b97f4a7c15ull + static_cast<std::uint64_t>(i)) ^ 0x14057b7ef767814full;
        std::string const why = AskOneWay(seed, i % LARGE_EVERY == 0, tally);
        if (!why.empty() && ++red <= options.reds)
            std::cout << "red: one way: mesh " << i << ": " << why << "\n";
    }
    std::cout << "corner-path: one way: " << MESHES << " random meshes of up to " << tally.most << " floor polygons, "
              << tally.links << " links that lead one way (" << tally.cut << " links cut), " << tally.pairs
              << " pairs of polygons: " << tally.oneWay << " with a way in one direction only, " << tally.circled
              << " joined by a circle; " << tally.ways << " ways, " << tally.apart << " of them held apart; regions "
              << tally.found << " found, " << tally.cutShort << " short\n";
    Check(red == 0, "one way: " + std::to_string(red) + " random meshes are red");
    bool const every =
        tally.cut && tally.oneWay && tally.circled && tally.apart && tally.found && tally.cutShort && tally.most > 128;
    Check(every, "one way: the random meshes hold every kind of question");
    CheckBackwardsTally("one way", tally.backwards);
}

int Run(Options const& options)
{
    CheckLake(options);
    CheckOneWay(options);
    WallMesh const wall = MakeWall();
    PondMesh const pond = MakePond();
    RiverMesh const river = MakeRiver();
    MarshMesh const marsh = MakeMarsh();
    FloorsMesh const floors = MakeFloors();
    TilesMesh const tiles = MakeTiles();
    MagmaMesh const magma = MakeMagma();
    ContactsMesh const contacts = MakeContacts();
    RiserMesh const riser = MakeRiser();
    FlightMesh const flight = MakeFlight();
    LedgeMesh const ledge = MakeLedge();
    DropsMesh const drops = MakeDrops();
    CircleMesh const circle = MakeCircle();
    MarshMesh const strips = MakeStrips();
    MarshMesh const horseshoe = MakeHorseshoe();
    TipMesh const tip = MakeTip(false);
    TipMesh const spit = MakeTip(true);
    // the east tile a step to the east or west, and half a step to the north or south
    std::vector<TwinsMesh> twinsMeshes;
    twinsMeshes.push_back(MakeTwins("twins east north", TWIN_STEP, 0.5f * TWIN_STEP));
    twinsMeshes.push_back(MakeTwins("twins east south", TWIN_STEP, -0.5f * TWIN_STEP));
    twinsMeshes.push_back(MakeTwins("twins west north", -TWIN_STEP, 0.5f * TWIN_STEP));
    twinsMeshes.push_back(MakeTwins("twins west south", -TWIN_STEP, -0.5f * TWIN_STEP));
    std::vector<RingMesh> ringMeshes;
    for (bool split : {false, true})
    {
        std::string const kind = split ? "ring, split" : "ring";
        ringMeshes.push_back(MakeRing(kind + " east north", TWIN_STEP, 0.5f * TWIN_STEP, split));
        ringMeshes.push_back(MakeRing(kind + " east south", TWIN_STEP, -0.5f * TWIN_STEP, split));
        ringMeshes.push_back(MakeRing(kind + " west north", -TWIN_STEP, 0.5f * TWIN_STEP, split));
        ringMeshes.push_back(MakeRing(kind + " west south", -TWIN_STEP, -0.5f * TWIN_STEP, split));
    }
    // seams: the corner a float step beside the seam's line, towards the hole and away from it, and on the line
    std::vector<SeamMesh> seamMeshes;
    for (bool mirrored : {false, true})
        for (int steps : {1, 0, -1})
        {
            char const* corner = steps > 0 ? ", corner beside the line" : steps < 0 ? ", corner inside" : "";
            seamMeshes.push_back(
                MakeSeam(std::string("seam") + (mirrored ? ", mirrored" : "") + corner, mirrored, steps));
        }
    // bent sides: the side bent into p by a hair (the corner outside the doorway's line), not at all, and the other way
    std::vector<BendMesh> bendMeshes;
    for (int steps : {2, 0, -2})
        bendMeshes.push_back(MakeBend(steps > 0   ? "bent side, corner outside the doorway's line"
                                      : steps < 0 ? "bent side, corner inside the doorway's line"
                                                  : "straight side",
                                      steps));
    std::vector<BuiltMesh const*> meshes = {wall.mesh.get(),   pond.mesh.get(),  river.mesh.get(), marsh.mesh.get(),
                                            floors.mesh.get(), tiles.mesh.get(), magma.mesh.get(), contacts.mesh.get(),
                                            ledge.mesh.get(),  drops.mesh.get(), circle.mesh.get()};
    for (TwinsMesh const& twins : twinsMeshes)
        meshes.push_back(twins.mesh.get());
    for (RingMesh const& ring : ringMeshes)
        meshes.push_back(ring.mesh.get());
    meshes.push_back(flight.mesh.get());
    SpiralMesh const spiral = MakeSpiral();
    EdgeOnMesh const edgeOn = MakeEdgeOn();
    HiddenEndMesh const hiddenEnd = MakeHiddenEnd();
    meshes.push_back(spiral.mesh.get());
    meshes.push_back(edgeOn.mesh.get());
    meshes.push_back(hiddenEnd.mesh.get());
    BentPairMesh const bentHand =
        MakeBentPair("bent, the other hand", {8, 9, 13, 118}, {0.000065, -0.000501, -0.000122, 0.000245}, false);
    BentPairMesh const bentRing =
        MakeBentPair("bent, a ring", {13, 37, 40, 89}, {0.003778, -0.003352, -0.001348, 0.00604}, true);
    meshes.push_back(bentHand.mesh.get());
    meshes.push_back(bentRing.mesh.get());
    for (BuiltMesh const* mesh : meshes)
        if (!mesh)
        {
            std::cout << "corner-path: a mesh could not be built\n";
            return 1;
        }

    // ----- the meshes are what their plans say, by Detour's own tables
    for (BuiltMesh const* mesh : meshes)
        Check(WoundBack(*mesh) == 0, mesh->name + ": no polygon winds the other way");
    for (TwinsMesh const& twins : twinsMeshes)
    {
        BuiltMesh const& m = *twins.mesh;
        auto const r = [&m](int poly) { return m.polys[static_cast<std::size_t>(poly)]; };
        Check(TileCount(m) == 2 && Linked(m, r(twins.a), r(twins.b)) && Linked(m, r(twins.b), r(twins.a)) &&
                  Linked(m, r(twins.b), r(twins.b2)) && !Linked(m, r(twins.a), r(twins.b2)),
              m.name + ": a and b are linked over the border, a and b2 are not");
        double nearest = 1e9;
        for (XZ const& corner : Corners(m, r(twins.b2)))
            nearest = std::min(nearest, Dist(corner, XZ{32.0, 16.0}));
        Check(nearest > 1e-4 && nearest < 1e-3, m.name + ": the corner is two vertices less than 0.001 yd apart");
    }
    for (RingMesh const& ring : ringMeshes)
    {
        BuiltMesh const& m = *ring.mesh;
        auto const r = [&m](int poly) { return m.polys[static_cast<std::size_t>(poly)]; };
        Check(TileCount(m) == 2 && Linked(m, r(ring.b2), r(ring.a2)) && Linked(m, r(ring.a2), r(ring.a)) &&
                  Linked(m, r(ring.a), r(ring.s1)) && Linked(m, r(ring.s1), r(ring.a)) &&
                  (!ring.split || Linked(m, r(ring.s1), r(ring.s2))) && !Linked(m, r(ring.b2), r(ring.s1)) &&
                  !Linked(m, r(ring.b2), r(ring.s2)),
              m.name + ": b2, a2, a and the south in a row round the corner, b2 and the south not linked");
    }
    {
        BuiltMesh const& m = *wall.mesh;
        auto const r = [&m](int poly) { return m.polys[static_cast<std::size_t>(poly)]; };
        Check(PieceCount(m, FilterKind::BOTS) == 1, "wall: one piece");
        Check(Linked(m, r(wall.wl), r(wall.wu)) && Linked(m, r(wall.wu), r(wall.mid)), "wall: wl, wu, mid in a row");
        Check(!Linked(m, r(wall.wl), r(wall.mid)), "wall: wl and mid share a vertex and no link");
    }
    for (TipMesh const* made : {&tip, &spit})
    {
        BuiltMesh const& m = *made->mesh;
        auto const r = [&m](int poly) { return m.polys[static_cast<std::size_t>(poly)]; };
        bool ring = Linked(m, r(made->p[0]), r(made->w)) && Linked(m, r(made->w), r(made->p[4]));
        for (int i = 0; i < 4; ++i)
            ring = ring && Linked(m, r(made->p[i]), r(made->p[i + 1]));
        Check(PieceCount(m, FilterKind::BOTS) == 1 && ring, m.name + ": six polygons in a ring round the point");
        Check(Wet(m, r(made->w)) == (made == &tip) && Wet(m, r(made->p[2])) == (made == &spit),
              m.name + ": the point is water and the land round it dry, or the other way round");
    }
    {
        BuiltMesh const& m = *pond.mesh;
        auto const r = [&m, &pond](int c, int row)
        {
            return m
                .polys[static_cast<std::size_t>(pond.cell[static_cast<std::size_t>(c)][static_cast<std::size_t>(row)])];
        };
        Check(PieceCount(m, FilterKind::BOTS) == 1, "pond: one piece");
        Check(Wet(m, r(1, 1)) && Wet(m, r(2, 1)) && !Wet(m, r(0, 1)) && !Wet(m, r(1, 2)), "pond: two water cells");
        Check(Linked(m, r(1, 1), r(2, 1)) && Linked(m, r(0, 1), r(1, 1)), "pond: water linked to water and to shore");
    }
    {
        BuiltMesh const& m = *river.mesh;
        auto const r = [&m](int poly) { return m.polys[static_cast<std::size_t>(poly)]; };
        Check(PieceCount(m, FilterKind::BOTS) == 1, "river: one piece");
        Check(!Linked(m, r(river.d1), r(river.u)) && !Linked(m, r(river.u), r(river.d1)) &&
                  !Linked(m, r(river.d2), r(river.u)),
              "river: the deck and the water under it are not linked");
        Check(OnPoly(m, r(river.d1), {28.0, 30.0}, 0.0) && OnPoly(m, r(river.u), {28.0, 30.0}, 0.0),
              "river: the deck and the water under it share places on the map");
        Check(Linked(m, r(river.n2), r(river.u)) && Linked(m, r(river.u), r(river.s2)), "river: water runs under");
        Check(Linked(m, r(river.w2), r(river.d1)) && Linked(m, r(river.d1), r(river.d2)) &&
                  Linked(m, r(river.d2), r(river.e2)),
              "river: bank, deck, deck, bank in a row");
        Check(!Linked(m, r(river.n1), r(river.d1)) && !Linked(m, r(river.w2), r(river.u)),
              "river: the deck's sides and the piers are walls");
    }
    {
        BuiltMesh const& m = *marsh.mesh;
        int wet = 0;
        for (dtPolyRef ref : m.polys)
            wet += Wet(m, ref) ? 1 : 0;
        Check(m.polys.size() == 21 && wet == 6, "marsh: 21 cells, 6 of them water");
        Check(PieceCount(m, FilterKind::BOTS) == 1, "marsh: one piece");
    }
    {
        int wet = 0;
        for (dtPolyRef ref : strips.mesh->polys)
            wet += Wet(*strips.mesh, ref) ? 1 : 0;
        Check(strips.mesh->polys.size() == 18 && wet == 4, "strips: 18 cells, 4 of them water");
        wet = 0;
        for (dtPolyRef ref : horseshoe.mesh->polys)
            wet += Wet(*horseshoe.mesh, ref) ? 1 : 0;
        Check(horseshoe.mesh->polys.size() == 12 && wet == 5, "horseshoe: 12 cells, 5 of them water");
    }
    {
        BuiltMesh const& m = *floors.mesh;
        auto const r = [&m](int poly) { return m.polys[static_cast<std::size_t>(poly)]; };
        Check(m.polys.size() == 16 && PieceCount(m, FilterKind::BOTS) == 1, "floors: 16 polygons in one piece");
        dtPolyRef const drop = m.cons[static_cast<std::size_t>(floors.drop)];
        Check(Linked(m, r(floors.uwl), drop) && Linked(m, drop, r(floors.lwl)) && !Linked(m, r(floors.lwl), drop) &&
                  Corners(m, drop).size() == 2 && Dist(Corners(m, drop)[0], Corners(m, drop)[1]) == 0.0,
              "floors: the drop leads from the upper room to the lower, and its two ends are one place on the map");
        Check(Linked(m, r(floors.lel), r(floors.a)) && Linked(m, r(floors.a), r(floors.r1)) &&
                  Linked(m, r(floors.r1), r(floors.t)) && Linked(m, r(floors.t), r(floors.r2)) &&
                  Linked(m, r(floors.r2), r(floors.b)) && Linked(m, r(floors.b), r(floors.a2)) &&
                  Linked(m, r(floors.a2), r(floors.uel)),
              "floors: the way up is a row of links");
        Check(!Linked(m, r(floors.r1), r(floors.r2)) && !Linked(m, r(floors.a), r(floors.b)) &&
                  !Linked(m, r(floors.a), r(floors.a2)) && !Linked(m, r(floors.leu), r(floors.r1)) &&
                  !Linked(m, r(floors.lwl), r(floors.uwl)),
              "floors: the ramps and the two floors are not linked otherwise");
        Check(OnPoly(m, r(floors.lwl), {6.0, 4.0}, 0.0) && OnPoly(m, r(floors.uwl), {6.0, 4.0}, 0.0),
              "floors: the two floors share places on the map");
    }
    {
        BuiltMesh const& m = *tiles.mesh;
        auto const r = [&m](int poly) { return m.polys[static_cast<std::size_t>(poly)]; };
        Check(TileCount(m) == 3 && PieceCount(m, FilterKind::BOTS) == 1, "tiles: three tiles, one piece");
        dtLink const* ab = LinkTo(*m.nav, r(tiles.a), r(tiles.b));
        dtLink const* ac = LinkTo(*m.nav, r(tiles.a), r(tiles.c));
        dtLink const* ba = LinkTo(*m.nav, r(tiles.b), r(tiles.a));
        dtLink const* ca = LinkTo(*m.nav, r(tiles.c), r(tiles.a));
        Check(ab && ac && ab->edge == ac->edge && ab->side == 0, "tiles: one edge of a links to b and to c");
        Check(ab && ab->bmin == 63 && ab->bmax == 191, "tiles: a to b covers part of a's edge (bytes 63..191)");
        Check(ac && ac->bmin == 0 && ac->bmax == 63, "tiles: a to c covers part of a's edge (bytes 0..63)");
        Check(ba && ba->bmin == 0 && ba->bmax == 255, "tiles: b to a covers all of b's edge");
        Check(ca && ca->bmin == 0 && ca->bmax == 127, "tiles: c to a covers half of c's edge");
        Check(VertexAt(m, r(tiles.b), {64.0, 10.0}) >= 0 && VertexAt(m, r(tiles.a), {64.0, 10.0}) < 0 &&
                  VertexAt(m, r(tiles.a), {64.0, 40.0}) >= 0 && VertexAt(m, r(tiles.c), {64.0, 40.0}) < 0,
              "tiles: (64, 10) is a vertex of b only, (64, 40) of a only");
        Check(Linked(m, r(tiles.h), r(tiles.k)) && Linked(m, r(tiles.k), r(tiles.h)) &&
                  !Linked(m, r(tiles.k2), r(tiles.h)) && !Linked(m, r(tiles.h), r(tiles.k2)),
              "tiles: h meets k, and k2 faces nothing");
    }
    {
        BuiltMesh const& m = *magma.mesh;
        Check(PieceCount(m, FilterKind::BOTS) == 3, "magma: field, land and island are three pieces for bots");
        Check(PieceCount(m, FilterKind::ALL) == 2, "magma: two pieces when nothing is left out");
    }
    {
        BuiltMesh const& m = *contacts.mesh;
        auto const r = [&m](int poly) { return m.polys[static_cast<std::size_t>(poly)]; };
        Check(!Linked(m, r(contacts.p), r(contacts.q)) && !Linked(m, r(contacts.q), r(contacts.p)) &&
                  !Linked(m, r(contacts.x), r(contacts.y)),
              "contacts: polygons that share one vertex have no link");
        Check(PieceCount(m, FilterKind::BOTS) == 4 && PieceCount(m, FilterKind::ALL) == 3,
              "contacts: four pieces for bots, three when nothing is left out");
        Check(Linked(m, r(contacts.sa), r(contacts.sv)) && Linked(m, r(contacts.sv), r(contacts.sb)) &&
                  !Linked(m, r(contacts.sa), r(contacts.sb)),
              "contacts: sa and sb are joined through the polygon without area only");
    }
    {
        BuiltMesh const& m = *ledge.mesh;
        auto const r = [&m](int poly) { return m.polys[static_cast<std::size_t>(poly)]; };
        dtPolyRef const jump = m.cons[static_cast<std::size_t>(ledge.jump)];
        dtPolyRef const drop = m.cons[static_cast<std::size_t>(ledge.drop)];
        Check(IsConnection(m, jump) && IsConnection(m, drop) && !IsConnection(m, r(ledge.up)),
              "ledge: two off-mesh connections");
        Check(Linked(m, r(ledge.up), jump) && Linked(m, jump, r(ledge.low)) && !Linked(m, r(ledge.low), jump),
              "ledge: the jump leads from up to low and not back");
        Check(Linked(m, r(ledge.low), drop) && Linked(m, drop, r(ledge.pit)) && !Linked(m, r(ledge.pit), drop),
              "ledge: the drop leads from low into the pit and not back");
        Check(VertexAt(m, jump, {19.0, 5.0}) == 0 && VertexAt(m, jump, {31.0, 5.0}) == 1,
              "ledge: the jump's vertices lie where the plan put them");
        Check(PieceCount(m, FilterKind::BOTS) == 3,
              "ledge: the island, the pit that nothing leads out of, and all the rest are three pieces");
    }

    // ----- the cases
    std::vector<Case> cases;
    auto const add = [&cases](Case const& c) { cases.push_back(c); };
    auto const cellOf = [](std::vector<std::vector<int>> const& cell, int c, int r)
    { return cell[static_cast<std::size_t>(c)][static_cast<std::size_t>(r)]; };

    // wall: turns only at the corners of a wall
    {
        BuiltMesh const& m = *wall.mesh;
        // hand-computed length 1: (6,4) -> (18,20) is 12 by 16 = 20; along the pillar's head 4; (22,20) -> (34,4) = 20
        add(Way("wall/round the pillar", m, At(m, wall.wl, 6, 4), At(m, wall.el, 34, 4))
                .Costs(44.0)
                .Turns({{18, 20}, {22, 20}}));
        // from wu the line to (22, 20) clears (18, 20) at z = 21.5: one turn only
        add(Way("wall/one corner is enough", m, At(m, wall.wu, 6, 26), At(m, wall.el, 34, 4))
                .Costs(std::sqrt(292.0) + 20.0)
                .Turns({{22, 20}}));
        add(Way("wall/straight through three polygons", m, At(m, wall.wu, 1, 29), At(m, wall.eu, 39, 29))
                .Costs(38.0)
                .Turns({}));
        add(Way("wall/start and end in one polygon", m, At(m, wall.wl, 2, 2), At(m, wall.wl, 10, 14))
                .Costs(std::sqrt(208.0))
                .Turns({}));
        add(Way("wall/start is the end", m, At(m, wall.wl, 5, 5), At(m, wall.wl, 5, 5)).Costs(0.0).Turns({}));
        add(Way("wall/start on a corner", m, At(m, wall.wl, 18, 20), At(m, wall.el, 34, 4))
                .Costs(24.0)
                .Turns({{22, 20}}));
        // from (9, 20) along the edge of wl and wu, straight on through the vertex (18, 20): no point there
        add(Way("wall/start on an edge", m, At(m, wall.wu, 9, 20), At(m, wall.el, 34, 4))
                .Costs(33.0)
                .Turns({{22, 20}}));
        // places up to PLACE_SLACK outside their polygon, beyond a wall: the way is walked from the polygon's nearest
        // point, and the answer's first and last point are the places themselves
        add(Way("wall/start and end in the slack outside their polygon", m, At(m, wall.wl, -0.005f, 4),
                At(m, wall.wl, 18.004f, 10))
                .InSlack()
                .Costs(std::sqrt(18.009 * 18.009 + 36.0))
                .Turns({}));
        add(Way("wall/from the slack round the pillar", m, At(m, wall.wl, -0.005f, 4), At(m, wall.el, 34, 4))
                .InSlack()
                .Costs(std::sqrt(18.005 * 18.005 + 256.0) + 24.0)
                .Turns({{18, 20}, {22, 20}}));
    }

    // pond: round it when that is cheaper, turning at the shore's corners; the entry is paid once
    {
        BuiltMesh const& m = *pond.mesh;
        auto const cell = [&pond, &cellOf](int c, int r) { return cellOf(pond.cell, c, r); };
        // hand-computed length 2: (10,22) -> (20,30) is 10 by 8, along the north shore 20, the same down: against 80
        // straight through (40 yd and the entry)
        add(Way("pond/round the pond", m, At(m, cell(0, 1), 10, 22), At(m, cell(3, 1), 50, 22))
                .Costs(20.0 + 2.0 * std::sqrt(164.0))
                .Turns({{20, 30}, {40, 30}}));
        add(Way("pond/goal in the water", m, At(m, cell(0, 1), 10, 20), At(m, cell(1, 1), 25, 20))
                .Costs(15.0 + PENALTY, 1)
                .Turns({}));
        add(Way("pond/out of the water costs nothing", m, At(m, cell(1, 1), 25, 20), At(m, cell(3, 1), 50, 22))
                .Costs(std::sqrt(629.0))
                .Turns({}));
        add(Way("pond/water to water costs nothing", m, At(m, cell(1, 1), 22, 12), At(m, cell(2, 1), 38, 28))
                .Costs(std::sqrt(512.0))
                .Turns({}));
        // the line runs exactly through the shore's corner (20, 30) and stays dry: no entry, no point
        add(Way("pond/straight through a shore corner", m, At(m, cell(0, 1), 10, 20), At(m, cell(1, 2), 28, 38))
                .Costs(std::sqrt(648.0))
                .Turns({}));
        // the line would cut the pond's corner (z = 28.9 at x = 20): it turns at (20, 30) instead
        add(Way("pond/a clipped corner", m, At(m, cell(0, 1), 10, 20), At(m, cell(1, 2), 28, 36))
                .Costs(std::sqrt(200.0) + 10.0)
                .Turns({{20, 30}}));
        add(Way("pond/start on the shore, named wet", m, At(m, cell(1, 1), 20, 20), At(m, cell(1, 1), 25, 20))
                .Costs(5.0)
                .Turns({}));
        add(Way("pond/start on the shore, named dry", m, At(m, cell(0, 1), 20, 20), At(m, cell(1, 1), 25, 20))
                .Costs(5.0 + PENALTY, 1)
                .Turns({}));
        add(Way("pond/end on a shore corner, named dry", m, At(m, cell(0, 2), 15, 35), At(m, cell(1, 2), 20, 30))
                .Costs(std::sqrt(50.0))
                .Turns({}));
        add(Way("pond/end on a shore corner, named wet", m, At(m, cell(0, 2), 15, 35), At(m, cell(1, 1), 20, 30))
                .Costs(std::sqrt(50.0) + PENALTY, 1)
                .Turns({}));
        add(Way("pond/along the shore is dry", m, At(m, cell(0, 2), 20, 30), At(m, cell(3, 2), 40, 30))
                .Costs(20.0)
                .Turns({}));
    }

    // tip: round a pond's point. The way comes to the point in one polygon, goes round it through up to four more and
    // leaves in the last dry one; it may come and go along the shore. spit: the same in the water round a spit of
    // land, where walking over the spit would be an entry on the far side
    {
        BuiltMesh const& m = *tip.mesh;
        // hand-computed length 9: (55,5) -> (30,20) is 25 by 15, and the same on to (55,35): 58.31, against 70
        // straight through the water (30 yd and the entry)
        add(Way("tip/round the point", m, At(m, tip.p[0], 55, 5), At(m, tip.p[4], 55, 35))
                .Costs(2.0 * std::sqrt(850.0))
                .Turns({{30, 20}}));
        add(Way("tip/round the point, the other way", m, At(m, tip.p[4], 55, 35), At(m, tip.p[0], 55, 5))
                .Costs(2.0 * std::sqrt(850.0))
                .Turns({{30, 20}}));
        // into the land north of the point: three polygons on, 51.05 against 34.99 and the entry
        add(Way("tip/round the point into the north", m, At(m, tip.p[0], 58, 8), At(m, tip.p[3], 40, 38))
                .Costs(std::sqrt(928.0) + std::sqrt(424.0))
                .Turns({{30, 20}}));
        // both ends on the shore, named dry: along it to the point and along it back, 31.62 against 10 and the entry
        add(Way("tip/along both shores", m, At(m, tip.p[0], 45, 15), At(m, tip.p[4], 45, 25))
                .Costs(2.0 * std::sqrt(250.0))
                .Turns({{30, 20}}));
        // from the water nothing is saved: straight out of it
        add(Way("tip/out of the water in one line", m, At(m, tip.w, 55, 20), At(m, tip.p[2], 5, 20))
                .Costs(50.0)
                .Turns({}));
        // an end on the point, named in the far land: out of the water nothing is saved on either hand, so no
        // root is made at the point, and the ray's walk round it comes to the far polygon
        add(Way("tip/out of the water to the point, named in the far land", m, At(m, tip.w, 55, 20),
                At(m, tip.p[2], 30, 20))
                .Costs(25.0)
                .Turns({}));
    }
    {
        BuiltMesh const& m = *spit.mesh;
        // in the water all the way: over the spit and in again would be an entry
        add(Way("spit/round the spit", m, At(m, spit.p[0], 55, 5), At(m, spit.p[4], 55, 35))
                .Costs(2.0 * std::sqrt(850.0))
                .Turns({{30, 20}}));
        add(Way("spit/round the spit, the other way", m, At(m, spit.p[4], 55, 35), At(m, spit.p[1], 30, 5))
                .Costs(std::sqrt(850.0) + 15.0)
                .Turns({{30, 20}}));
        // from the spit into the water: one entry wherever, so straight
        add(Way("spit/off the spit in one line", m, At(m, spit.w, 55, 20), At(m, spit.p[2], 5, 20))
                .Costs(50.0 + PENALTY, 1)
                .Turns({}));
    }

    // river: straight through water, and over a bridge in one line
    {
        BuiltMesh const& m = *river.mesh;
        // the user's strange case: nothing to turn at on top of a bridge
        add(Way("river/over the bridge in one line", m, At(m, river.w2, 10, 28), At(m, river.e2, 50, 32))
                .Costs(std::sqrt(1616.0))
                .Turns({}));
        // 57.74 over the bridge against 80 swimming: bank to bank in one line along the deck's north side
        add(Way("river/to the bridge and over", m, At(m, river.w3, 10, 50), At(m, river.e3, 50, 50))
                .Costs(20.0 + 2.0 * std::sqrt(356.0))
                .Turns({{20, 34}, {40, 34}}));
        // 70.41 swimming against 137 over the bridge: one straight line through three water polygons
        add(Way("river/swims straight across", m, At(m, river.w3, 15, 90), At(m, river.e3, 45, 95))
                .Costs(std::sqrt(925.0) + PENALTY, 1)
                .Turns({}));
        add(Way("river/under the bridge", m, At(m, river.n2, 30, 50), At(m, river.s2, 30, 10)).Costs(40.0).Turns({}));
        // the same place on the map, on the deck and in the water under it: off the deck (10.77), into the water at
        // the bridge's head, 5 along the pier's side, 6.40 under the deck. Four equal ways, so only their size.
        add(Way("river/from the deck to the water under it", m, At(m, river.d1, 30, 30, 2), At(m, river.u, 30, 30))
                .Costs(std::sqrt(116.0) + 5.0 + std::sqrt(41.0) + PENALTY, 1)
                .Points(4));
        add(Way("river/out of the river", m, At(m, river.n2, 30, 60), At(m, river.w3, 10, 60)).Costs(20.0).Turns({}));
    }

    // marsh: round three ponds in a row, and into the second
    {
        BuiltMesh const& m = *marsh.mesh;
        auto const cell = [&marsh, &cellOf](int c, int r) { return cellOf(marsh.cell, c, r); };
        add(Way("marsh/round three ponds", m, At(m, cell(0, 0), 10, 10), At(m, cell(6, 0), 80, 10))
                .Costs(30.0 + 2.0 * std::sqrt(325.0) + 2.0 * std::sqrt(200.0))
                .Turns({{20, 25}, {30, 25}, {40, 15}, {50, 15}, {60, 25}, {70, 25}}));
        add(Way("marsh/round the first pond into the second", m, At(m, cell(0, 0), 10, 10), At(m, cell(3, 2), 45, 30))
                .Costs(std::sqrt(325.0) + std::sqrt(650.0) + PENALTY, 1)
                .Turns({{20, 25}}));
    }

    // the water rules (rule 6): each case is red under every other rule (checked below, with the cases)
    {
        BuiltMesh const& m = *strips.mesh;
        auto const cell = [&strips, &cellOf](int c, int r) { return cellOf(strips.cell, c, r); };
        // Across the four ponds: 80 yd straight and 4 entries, or round their north ends, 2 * sqrt(5^2 + 69^2) + 70
        // = 208.36 yd. Flat: 80 + 160 against 208.36, round. At most 3 counted: 80 + 120, straight. Halving:
        // 80 + 40 + 20 + 10 + 5, straight. (Through the first pond only and round the rest: 232.57 flat.)
        add(Way("rules/flat: round four ponds", m, At(m, cell(0, 0), 5, 1), At(m, cell(8, 0), 85, 1))
                .Costs(2.0 * std::sqrt(4786.0) + 70.0)
                .Turns({{10, 70}, {80, 70}}));
        add(Way("rules/at most 3 counted: straight through four ponds", m, At(m, cell(0, 0), 5, 1),
                At(m, cell(8, 0), 85, 1))
                .Costs(80.0 + 3.0 * PENALTY, 4)
                .Turns({})
                .Rule(WaterRule::AT_MOST, 3));
        add(Way("rules/halving: straight through four ponds", m, At(m, cell(0, 0), 5, 1), At(m, cell(8, 0), 85, 1))
                .Costs(80.0 + 75.0, 4)
                .Turns({})
                .Rule(WaterRule::HALVING));
        // Across three ponds: 60 yd straight, or 2 * sqrt(4786) + 50 = 188.36 round. Every rule goes straight, and
        // each at its own price: flat 60 + 120, at most 2 counted 60 + 80, halving 60 + 70.
        add(Way("rules/flat: straight through three ponds", m, At(m, cell(0, 0), 5, 1), At(m, cell(6, 0), 65, 1))
                .Costs(60.0 + 3.0 * PENALTY, 3)
                .Turns({}));
        add(Way("rules/at most 2 counted: the third pond is free", m, At(m, cell(0, 0), 5, 1), At(m, cell(6, 0), 65, 1))
                .Costs(60.0 + 2.0 * PENALTY, 3)
                .Turns({})
                .Rule(WaterRule::AT_MOST, 2));
        add(Way("rules/halving: three ponds for 70", m, At(m, cell(0, 0), 5, 1), At(m, cell(6, 0), 65, 1))
                .Costs(60.0 + 70.0, 3)
                .Turns({})
                .Rule(WaterRule::HALVING));
    }
    {
        BuiltMesh const& m = *horseshoe.mesh;
        auto const cell = [&horseshoe, &cellOf](int c, int r) { return cellOf(horseshoe.cell, c, r); };
        // From one arm of the pond to the other: 20 yd straight over the land between them, out of the water and in
        // again; or round in the water, 2 * sqrt(50) + 10 = 24.14 yd. Flat: 60 against 24.14. Goal in water: the
        // one entry is free, 20.
        add(Way("rules/flat: round in the horseshoe's water", m, At(m, cell(0, 1), 5, 35), At(m, cell(2, 1), 25, 35))
                .Costs(2.0 * std::sqrt(50.0) + 10.0)
                .Turns({{10, 40}, {20, 40}}));
        add(Way("rules/goal in water: over the land between the arms", m, At(m, cell(0, 1), 5, 35),
                At(m, cell(2, 1), 25, 35))
                .Costs(20.0, 1)
                .Turns({})
                .Rule(WaterRule::GOAL_FREE));
        // outward, an end of each kind: the dry one 22 yd south of the start, the one in water as above. Flat: the
        // dry end, 22 against 24.14. Goal in water: the end in water, 20.
        add(Outward("rules/goal in water: the end in water is the nearer", m, At(m, cell(0, 1), 5, 35),
                    {At(m, cell(0, 0), 5, 13), At(m, cell(2, 1), 25, 35)})
                .Costs(20.0, 1)
                .Nearest(1)
                .Turns({})
                .Rule(WaterRule::GOAL_FREE));
        // outward from the land between the arms: a dry end 16 yd north, behind the water, and an end in the water
        // sqrt(13^2 + 14^2) = 19.10 yd off. The dry end pays its entry (56), the end in water does not: the end in
        // water. Flat: 56 against 59.10, the dry end. (A dry end with a free entry would win with 16.)
        add(Outward("rules/goal in water: a dry end pays its entry", m, At(m, cell(1, 1), 15, 35),
                    {At(m, cell(1, 3), 15, 51), At(m, cell(0, 2), 2, 49)})
                .Costs(std::sqrt(365.0), 1)
                .Nearest(1)
                .Turns({})
                .Rule(WaterRule::GOAL_FREE));
    }

    // floors: a corner is known by what it is, not by where it is on the map
    {
        BuiltMesh const& m = *floors.mesh;
        // hand-computed length 3: start and end over each other. 20 to the lower pillar's corner, 22 along z = 20
        // to the landing, sqrt(500) up r1 to the wall's end between the ramps, 20 down r2's side, 32 back along
        // z = 20 on the upper floor, 20 to the end. It turns at (18, 20) on both floors.
        add(Way("floors/start and end over each other", m, At(m, floors.lwl, 6, 4), At(m, floors.uwl, 6, 4, 10))
                .Costs(114.0 + std::sqrt(500.0))
                .Turns({{18, 20}, {40, 20}, {50, 40}, {50, 20}, {18, 20}}));
        add(Way("floors/under the upper floor", m, At(m, floors.lwl, 6, 4), At(m, floors.lel, 34, 4))
                .Costs(44.0)
                .Turns({{18, 20}, {22, 20}}));
        add(Way("floors/on the upper floor", m, At(m, floors.uel, 34, 4, 10), At(m, floors.uwl, 6, 4, 10))
                .Costs(44.0)
                .Turns({{22, 20}, {18, 20}}));
        // the lower corners (22, 20) and (18, 20) are near the start; the upper (18, 20) is the one to turn at
        add(Way("floors/up from the east room", m, At(m, floors.lel, 34, 4), At(m, floors.uwl, 6, 4, 10))
                .Costs(72.0 + std::sqrt(1552.0))
                .Turns({{50, 40}, {50, 20}, {18, 20}}));
        add(Way("floors/a limit is not a missing way", m, At(m, floors.lwl, 6, 4), At(m, floors.uwl, 6, 4, 10))
                .Limit(1)
                .Wants(Status::LIMIT));
        // a connection straight down: its two ends are one place on the map and two points of the answer, 6 yd from
        // the start, and the hop costs nothing
        add(Way("floors/straight down a connection", m, At(m, floors.uwl, 6, 4, 10), At(m, floors.lwl, 10, 16))
                .Costs(6.0 + std::sqrt(52.0))
                .Turns({{6, 10}, {6, 10}}));
    }

    // twins: a border corner that two tiles hold a rounding step apart is passed like one corner, from either side
    for (TwinsMesh const& twins : twinsMeshes)
    {
        BuiltMesh const& m = *twins.mesh;
        add(Way(m.name + "/straight through the doorway", m, At(m, twins.a, 20, 8), At(m, twins.b, 44, 8))
                .Costs(24.0)
                .Points(2)
                .ByHand());
        add(Way(m.name + "/round the corner", m, At(m, twins.a, 20, 14), At(m, twins.b2, 34, 28))
                .Costs(2.0 * std::sqrt(148.0))
                .Points(3)
                .ByHand());
        add(Way(m.name + "/round the corner, back", m, At(m, twins.b2, 34, 28), At(m, twins.a, 20, 14))
                .Costs(2.0 * std::sqrt(148.0))
                .Points(3)
                .ByHand());
    }

    // rings: the row round such a corner crosses the border in place, from the west tile's vertex to the east
    // tile's, and then (split) passes a doorway inside the east tile that ends at the east tile's vertex
    for (RingMesh const& ring : ringMeshes)
    {
        BuiltMesh const& m = *ring.mesh;
        Place const north = At(m, ring.b2, 36, 28);
        Place const south = ring.split ? At(m, ring.s2, 40, 4) : At(m, ring.s1, 36, 4);
        double const cost = std::sqrt(160.0) + (ring.split ? std::sqrt(208.0) : std::sqrt(160.0));
        add(Way(m.name + "/round the corner over the border", m, north, south).Costs(cost).Points(3).ByHand());
        add(Way(m.name + "/round the corner over the border, back", m, south, north).Costs(cost).Points(3).ByHand());
    }

    // seams: round the corner of t, along the line and into e through the seam; and back. The corner may lie a float
    // step beside the line, on either side: the way along the line is the same (PA149)
    for (SeamMesh const& seam : seamMeshes)
    {
        Check(seam.mesh != nullptr, "seam: the mesh is built");
        if (!seam.mesh)
            continue;
        BuiltMesh const& m = *seam.mesh;
        auto const x = [&seam](float at) { return seam.mirrored ? 20.0f - at : at; };
        Place const from = At(m, seam.s, x(15), 8);
        Place const into = At(m, seam.e, x(1), 8);
        double const cost = 2.0 * std::sqrt(41.0) + 4.0;
        add(Way(m.name + "/round the border into the seam", m, from, into).Costs(cost).Points(4).ByHand());
        add(Way(m.name + "/out of the seam round the border", m, into, from).Costs(cost).Points(4).ByHand());
    }

    // bent sides: from s round p's corner, down the side and into e through the doorway; and back. However the
    // rounding bends the side, the way is the same (PA149)
    for (BendMesh const& bend : bendMeshes)
    {
        Check(bend.mesh != nullptr, "bent side: the mesh is built");
        if (!bend.mesh)
            continue;
        BuiltMesh const& m = *bend.mesh;
        Place const from = At(m, bend.s, 10, 17);
        Place const into = At(m, bend.e, 10, 3);
        double const cost = 2.0 * std::sqrt(13.0) + 8.0;
        add(Way(m.name + "/round the corner, down the side into e", m, from, into).Costs(cost).Points(4).ByHand());
        add(Way(m.name + "/out of e, up the side round the corner", m, into, from).Costs(cost).Points(4).ByHand());
    }

    // a spiral fan: the way from p1 round v into p5, over p1, bends at v by more than a half turn (PA.44)
    {
        BuiltMesh const& m = *spiral.mesh;
        Place const low = At(m, spiral.p1, 16, 12, 0.2f);
        Place const high = At(m, spiral.p5, 12, 16, 3.8f);
        add(Way("spiral/up round the vertex onto the floor above", m, low, high)
                .Costs(2.0 * std::sqrt(40.0))
                .Turns({{10, 10}}));
        add(Way("spiral/down round the vertex onto the floor below", m, high, low)
                .Costs(2.0 * std::sqrt(40.0))
                .Turns({{10, 10}}));
    }

    // round the end of a wall that a place on the wall sees only from its corner on (pathing-2 PB48a), and back
    {
        BuiltMesh const& m = *hiddenEnd.mesh;
        Place const onWall = At(m, hiddenEnd.s, 0, 10);
        Place const behind = At(m, hiddenEnd.g, 330, 25);
        double const length = std::sqrt(90301.0) + std::sqrt(3636.0) + std::sqrt(1282.0);
        add(Way("hidden end/along the bent wall and round its end", m, onWall, behind).Costs(length));
        add(Way("hidden end/round the wall's end and back along it", m, behind, onWall).Costs(length));
    }

    // along a wall whose vertices lie a hair off its line, where the end a line is taken to is a corner of its own
    // (pathing-2 PB48b)
    add(Way("bent wall/on past a vertex that lies on the other hand", *bentHand.mesh,
            At(*bentHand.mesh, bentHand.d0, 8.0f, 24.000065f), At(*bentHand.mesh, bentHand.u2, 118.0f, 24.000245f))
            .Costs(110.0));
    add(Way("bent wall/round a vertex with floor all round it, into water", *bentRing.mesh,
            At(*bentRing.mesh, bentRing.d0, 13.0f, 24.003778f), At(*bentRing.mesh, bentRing.u2, 89.0f, 24.00604f))
            .Costs(76.0 + 40.0, 1));

    // a doorway edge-on: from c round r through b into the sliver s, to a place on the wall line and one off it;
    // and back (PA.44)
    {
        BuiltMesh const& m = *edgeOn.mesh;
        Place const from = At(m, edgeOn.c, 310, 15);
        Place const onLine = At(m, edgeOn.s, 200, 20);
        Place const offLine = At(m, edgeOn.s, 100, 20.2f);
        double const toCorner = std::sqrt(106.0);
        add(Way("edge-on/round the corner into the sliver, along the wall", m, from, onLine)
                .Costs(toCorner + 101.0)
                .Turns({{301, 20}}));
        add(Way("edge-on/round the corner into the sliver, beside the wall", m, from, offLine)
                .Costs(toCorner + std::sqrt(40401.04))
                .Turns({{301, 20}}));
        add(Way("edge-on/out of the sliver round the corner, from the wall", m, onLine, from)
                .Costs(toCorner + 101.0)
                .Turns({{301, 20}}));
        add(Way("edge-on/out of the sliver round the corner, from beside the wall", m, offLine, from)
                .Costs(toCorner + std::sqrt(40401.04))
                .Turns({{301, 20}}));
    }

    // tiles: doorways that cover part of an edge, and corners that only one tile has
    {
        BuiltMesh const& m = *tiles.mesh;
        // with the link's bytes the corner would sit at z = 9.88 and the way be 0.02 yd shorter
        add(Way("tiles/round the end of a doorway", m, At(m, tiles.a, 44, 2), At(m, tiles.b, 74, 12))
                .Costs(std::sqrt(464.0) + std::sqrt(104.0))
                .Turns({{64, 10}}));
        add(Way("tiles/round a corner inside the other tile's edge", m, At(m, tiles.a, 60, 38), At(m, tiles.c, 70, 48))
                .Costs(std::sqrt(20.0) + 10.0)
                .Turns({{64, 40}}));
        add(Way("tiles/through the point where two doorways meet", m, At(m, tiles.a, 54, 20), At(m, tiles.c, 74, 40))
                .Costs(std::sqrt(800.0))
                .Turns({}));
        add(Way("tiles/straight through a doorway", m, At(m, tiles.a, 54, 20), At(m, tiles.b, 74, 22))
                .Costs(std::sqrt(404.0))
                .Turns({}));
        add(Way("tiles/round a corner both tiles have", m, At(m, tiles.h, 40, 50), At(m, tiles.k2, 58, 70))
                .Costs(std::sqrt(296.0) + 10.0)
                .Turns({{50, 64}}));
        add(Way("tiles/through all three tiles", m, At(m, tiles.k, 40, 70), At(m, tiles.b, 90, 20))
                .Costs(std::sqrt(1000.0) + std::sqrt(2000.0))
                .Turns({{50, 40}}));
    }

    // magma: what the filter leaves out is a wall
    {
        BuiltMesh const& m = *magma.mesh;
        add(Way("magma/round the block", m, At(m, magma.fwl, 13, 4), At(m, magma.fel, 47, 4))
                .Costs(50.0)
                .Turns({{25, 20}, {35, 20}}));
        add(Way("magma/straight on when nothing is left out", m, At(m, magma.fwl, 13, 4), At(m, magma.fel, 47, 4))
                .Under(FilterKind::ALL)
                .Costs(34.0)
                .Turns({}));
        add(Way("magma/no way over the slime", m, At(m, magma.fel, 47, 4), At(m, magma.j1, 70, 4))
                .Wants(Status::NO_CONNECTION));
        add(Way("magma/over the slime when nothing is left out", m, At(m, magma.fel, 47, 4), At(m, magma.j1, 70, 4))
                .Under(FilterKind::ALL)
                .Costs(23.0)
                .Turns({}));
        add(Way("magma/no way to the island", m, At(m, magma.fwl, 13, 4), At(m, magma.isle, 95, 5))
                .Wants(Status::NO_CONNECTION));
        add(Way("magma/the pieces answer before a search", m, At(m, magma.fel, 47, 4), At(m, magma.j1, 70, 4))
                .WithPieces()
                .Wants(Status::NO_CONNECTION));
        add(Way("magma/start in a polygon that is left out", m, At(m, magma.magma, 27, 4), At(m, magma.fel, 47, 4))
                .Wants(Status::BAD_INPUT));
    }

    // contacts: no way through a point where two polygons only touch
    {
        BuiltMesh const& m = *contacts.mesh;
        // straight through (30, 20) it would be 14.14
        add(Way("contacts/round, not through the point", m, At(m, contacts.p, 25, 15), At(m, contacts.q, 35, 25))
                .Costs(40.0 + 2.0 * std::sqrt(250.0))
                .Turns({{10, 20}, {10, 40}, {30, 40}}));
        add(Way("contacts/no way between magma", m, At(m, contacts.x, 65, 5), At(m, contacts.y, 75, 15))
                .Wants(Status::NO_CONNECTION));
        add(Way("contacts/through the point when magma is floor", m, At(m, contacts.x, 65, 5),
                At(m, contacts.y, 75, 15))
                .Under(FilterKind::ALL)
                .Costs(std::sqrt(200.0))
                .Turns({}));
        add(Way("contacts/one place, two polygons, no way", m, At(m, contacts.x, 70, 10), At(m, contacts.y, 70, 10))
                .Wants(Status::NO_CONNECTION));
        add(Way("contacts/through a polygon without area", m, At(m, contacts.sa, 2, 62), At(m, contacts.sb, 18, 68))
                .Costs(std::sqrt(292.0))
                .Turns({}));
        // the same, but not through one of its vertices: the line crosses it at (10, 64)
        add(Way("contacts/through a polygon without area, between its vertices", m, At(m, contacts.sa, 2, 62),
                At(m, contacts.sb, 18, 66))
                .Costs(std::sqrt(272.0))
                .Turns({}));
    }

    // riser: a straight piece crosses each polygon once, also where polygons without area go round a vertex
    {
        BuiltMesh const& m = *riser.mesh;
        add(Way("riser/up through the riser's inner vertex", m, At(m, riser.low, 5, 5), At(m, riser.high, 15, 15))
                .Costs(std::sqrt(200.0))
                .Turns({})
                .Limit(2000));
        add(Way("riser/up beside the riser's inner vertex", m, At(m, riser.low, 5, 5), At(m, riser.high, 17, 15))
                .Costs(std::sqrt(244.0))
                .Turns({})
                .Limit(2000));
        add(Way("riser/down beside the riser's inner vertex", m, At(m, riser.high, 3, 17), At(m, riser.low, 13, 3))
                .Costs(std::sqrt(296.0))
                .Turns({})
                .Limit(2000));
        add(Way("riser/along the riser's line below", m, At(m, riser.low, 1, 10), At(m, riser.low, 28, 10))
                .Costs(27.0)
                .Turns({})
                .Limit(2000));
        add(Way("riser/along the riser's line above", m, At(m, riser.high, 1, 10), At(m, riser.high, 28, 10))
                .Costs(27.0)
                .Turns({})
                .Limit(2000));
        add(Way("riser/from the inner vertex's place along the line", m, At(m, riser.low, 10, 10),
                At(m, riser.low, 28, 10))
                .Costs(18.0)
                .Turns({})
                .Limit(2000));
        add(Way("riser/up across the line at a shallow angle", m, At(m, riser.low, 1, 9.9), At(m, riser.high, 28, 10.1))
                .Costs(std::sqrt(729.04))
                .Turns({})
                .Limit(2000));
        add(Way("riser/down across the line at a shallow angle, at the inner vertex", m, At(m, riser.high, 1, 10.1),
                At(m, riser.low, 19, 9.9))
                .Costs(std::sqrt(324.04))
                .Turns({})
                .Limit(2000));
    }

    // flight: a window is opened only where it brings something new to its doorway, so the roots at the risers'
    // corners do not each cross the flight
    {
        BuiltMesh const& m = *flight.mesh;
        float const north = 10.0f * FLIGHT_STEPS + 9.0f;
        float const height = 2.0f * FLIGHT_STEPS;
        add(Way("flight/straight up", m, At(m, flight.low, 5, 1), At(m, flight.top, 5, north, height))
                .Costs(north - 1.0)
                .Turns({})
                .Limit(1000));
        add(Way("flight/up across", m, At(m, flight.low, 1, 1), At(m, flight.top, 19, north, height))
                .Costs(std::hypot(18.0, north - 1.0))
                .Turns({})
                .Limit(1000));
        add(Way("flight/to an island: the flight is crossed once", m, At(m, flight.low, 1, 1),
                At(m, flight.isle, 102, 2))
                .Wants(Status::NO_CONNECTION)
                .Limit(4000));
        add(Outward("flight/outward to an island: the flight is crossed once", m, At(m, flight.low, 1, 1),
                    {At(m, flight.isle, 102, 2)})
                .Wants(Status::NO_CONNECTION)
                .Limit(4000));
    }

    // ledge: off-mesh connections are walked, one way where they are
    {
        BuiltMesh const& m = *ledge.mesh;
        add(Way("ledge/down by the jump", m, At(m, ledge.up, 10, 5, 6), At(m, ledge.low, 40, 5))
                .Costs(30.0)
                .Turns({{19, 5}, {31, 5}}));
        add(Way("ledge/up by the ramp", m, At(m, ledge.low, 40, 5), At(m, ledge.up, 10, 5, 6))
                .Costs(10.0 + 2.0 * std::sqrt(325.0))
                .Turns({{30, 20}, {20, 20}}));
        // 43.62 by the jump, 30.40 by the ramp
        add(Way("ledge/the ramp when it is shorter", m, At(m, ledge.up, 10, 18, 6), At(m, ledge.low, 40, 18))
                .Costs(10.0 + 2.0 * std::sqrt(104.0))
                .Turns({{20, 20}, {30, 20}}));
        add(Way("ledge/into the pit", m, At(m, ledge.low, 40, 5), At(m, ledge.pit, 65, 5))
                .Costs(25.0)
                .Turns({{49, 5}, {61, 5}}));
        add(Way("ledge/no way out of the pit", m, At(m, ledge.pit, 65, 5), At(m, ledge.low, 40, 5))
                .Wants(Status::NO_CONNECTION));
        add(Way("ledge/no way out of the pit, from the pieces", m, At(m, ledge.pit, 65, 5), At(m, ledge.low, 40, 5))
                .Wants(Status::NO_CONNECTION)
                .WithPieces());
        Place onTheJump = At(m, ledge.up, 19, 5, 6);
        onTheJump.ref = m.cons[static_cast<std::size_t>(ledge.jump)];
        add(Way("ledge/a connection is no place to start", m, onTheJump, At(m, ledge.low, 40, 5))
                .Wants(Status::BAD_INPUT));
    }

    // drops and circle: links that lead one way only. Down them there is a way; up them the pieces answer (Judge wants
    // no node there)
    {
        BuiltMesh const& m = *drops.mesh;
        Place const top = At(m, drops.top, 5, 5, 12);
        Place const mid = At(m, drops.mid, 25, 5, 6);
        Place const low = At(m, drops.low, 45, 5);
        add(Way("drops/down one", m, top, mid).WithPieces().Costs(20.0).Turns({{9, 5}, {21, 5}}));
        add(Way("drops/down both", m, top, low).WithPieces().Costs(40.0).Turns({{9, 5}, {21, 5}, {29, 5}, {41, 5}}));
        add(Way("drops/up the first", m, mid, top).WithPieces().Wants(Status::NO_CONNECTION));
        add(Way("drops/up the second", m, low, mid).WithPieces().Wants(Status::NO_CONNECTION));
        add(Way("drops/up both", m, low, top).WithPieces().Wants(Status::NO_CONNECTION));
        add(Outward("drops/outward: the end below, not the one above", m, mid, {top, low})
                .WithPieces()
                .Nearest(1)
                .Costs(20.0)
                .Turns({{29, 5}, {41, 5}}));

        BuiltMesh const& c = *circle.mesh;
        add(Way("circle/there by the one link", c, At(c, circle.a, 25, 2, 6), At(c, circle.b, 45, 2, 6))
                .WithPieces()
                .Costs(20.0)
                .Turns({{29, 2}, {41, 2}}));
        add(Way("circle/back by the other", c, At(c, circle.b, 45, 8, 6), At(c, circle.a, 25, 8, 6))
                .WithPieces()
                .Costs(20.0)
                .Turns({{41, 8}, {29, 8}}));
        add(Way("circle/through it", c, At(c, circle.over, 5, 5, 12), At(c, circle.under, 65, 5))
                .WithPieces()
                .Costs(44.0 + 2.0 * std::sqrt(73.0))
                .Turns({{9, 5}, {21, 5}, {29, 2}, {41, 2}, {49, 5}, {61, 5}}));
        add(Way("circle/no way back into it", c, At(c, circle.under, 65, 5), At(c, circle.b, 45, 5, 6))
                .WithPieces()
                .Wants(Status::NO_CONNECTION));
    }

    // outward: the end that is cheapest to reach, not the one that is nearest on the map
    {
        BuiltMesh const& w = *wall.mesh;
        // behind the pillar 18 yd away and 40.12 to walk; the end in wu is 24 away
        add(Outward("outward/not the end behind the wall", w, At(w, wall.wl, 6, 4),
                    {At(w, wall.el, 24, 4), At(w, wall.wu, 6, 28), At(w, wall.eu, 38, 28)})
                .Nearest(1)
                .Costs(24.0)
                .Turns({}));
        add(Outward("outward/several ends in the start's polygon", w, At(w, wall.wl, 6, 4),
                    {At(w, wall.wl, 16, 18), At(w, wall.wl, 9, 8), At(w, wall.wu, 6, 28)})
                .Nearest(1)
                .Costs(5.0)
                .Turns({}));
        add(Outward("outward/a bad end is left out", w, At(w, wall.wl, 6, 4), {Place(), At(w, wall.el, 34, 4)})
                .Nearest(1)
                .Costs(44.0)
                .Turns({{18, 20}, {22, 20}}));
        add(Outward("outward/no ends", w, At(w, wall.wl, 6, 4), {}).Wants(Status::BAD_INPUT));
        add(Way("wall/no polygon named for the start", w, Place(), At(w, wall.el, 34, 4)).Wants(Status::BAD_INPUT));
        add(Way("wall/an end outside its polygon", w, At(w, wall.wl, 6, 4), At(w, wall.el, 6, 4))
                .Wants(Status::BAD_INPUT));

        BuiltMesh const& p = *pond.mesh;
        // the end in the water is 15 yd away and costs 55; the end behind the pond costs 45.61
        add(Outward("outward/the entry counts", p, At(p, cellOf(pond.cell, 0, 1), 10, 22),
                    {At(p, cellOf(pond.cell, 1, 1), 25, 22), At(p, cellOf(pond.cell, 3, 1), 50, 22)})
                .Nearest(1)
                .Costs(20.0 + 2.0 * std::sqrt(164.0))
                .Turns({{20, 30}, {40, 30}}));

        BuiltMesh const& g = *magma.mesh;
        add(Outward("outward/no end can be reached", g, At(g, magma.fwl, 13, 4),
                    {At(g, magma.isle, 95, 5), At(g, magma.j1, 70, 4)})
                .Wants(Status::NO_CONNECTION));

        BuiltMesh const& l = *ledge.mesh;
        // 38.64 by the ramp to the end on n2, 30 by the jump to the end on low
        add(Outward("outward/by a connection", l, At(l, ledge.up, 10, 5, 6),
                    {At(l, ledge.n2, 40, 25), At(l, ledge.low, 40, 5)})
                .Nearest(1)
                .Costs(30.0)
                .Turns({{19, 5}, {31, 5}}));
    }

    // ----- the judge takes answers written by hand, and refuses spoilt ones
    auto const caseNamed = [&cases](std::string const& name) -> Case const&
    { return *std::find_if(cases.begin(), cases.end(), [&name](Case const& c) { return c.name == name; }); };
    std::vector<std::pair<std::string, double>> handLengths;
    {
        BuiltMesh const& m = *wall.mesh;
        auto const r = [&m](int poly) { return m.polys[static_cast<std::size_t>(poly)]; };
        Case const& c = caseNamed("wall/round the pillar");
        std::vector<dtPolyRef> const row = {r(wall.wl), r(wall.wu), r(wall.mid), r(wall.eu), r(wall.el)};
        Answer const hand = HandAnswer(
            c, {{{18, 20}, 0.0f, PointKind::CORNER, 2, 2}, {{22, 20}, 0.0f, PointKind::CORNER, 4, 4}}, row, {});
        Check(Judge(c, hand).empty(), "hand answer, wall: " + Judge(c, hand));
        handLengths.push_back({c.name, hand.cost});

        Answer longer = hand;
        longer.cost += 0.02;
        Check(!Judge(c, longer).empty(), "the judge refuses a cost that is 0.02 yd off");
        Answer cut = hand;
        cut.polys = {r(wall.wl), r(wall.mid), r(wall.eu), r(wall.el)};
        cut.points[1].firstPoly = 1;
        cut.points[2].firstPoly = 3;
        cut.points[3].firstPoly = 3;
        Check(Judge(c, cut).find("no link") != std::string::npos, "the judge refuses a row with a missing link");
        Answer straightOn =
            HandAnswer(caseNamed("wall/start on an edge"),
                       {{{18, 20}, 0.0f, PointKind::CORNER, 1, 1}, {{22, 20}, 0.0f, PointKind::CORNER, 3, 3}},
                       {r(wall.wu), r(wall.mid), r(wall.eu), r(wall.el)}, {});
        Case loose = caseNamed("wall/start on an edge");
        loose.wantPoints = -1;
        loose.judgeTurns = false;
        Check(Judge(loose, straightOn).find("straight on") != std::string::npos,
              "the judge refuses a point where the way goes straight on");
    }
    {
        BuiltMesh const& m = *pond.mesh;
        auto const r = [&m, &pond, &cellOf](int c, int row)
        { return m.polys[static_cast<std::size_t>(cellOf(pond.cell, c, row))]; };
        Case const& c = caseNamed("pond/round the pond");
        Answer const hand =
            HandAnswer(c, {{{20, 30}, 0.0f, PointKind::CORNER, 2, 2}, {{40, 30}, 0.0f, PointKind::CORNER, 5, 5}},
                       {r(0, 1), r(0, 2), r(1, 2), r(2, 2), r(3, 2), r(3, 1)}, {});
        Check(Judge(c, hand).empty(), "hand answer, pond: " + Judge(c, hand));
        handLengths.push_back({c.name, hand.cost});

        Case const& point = caseNamed("tip/round the point");
        BuiltMesh const& t = *tip.mesh;
        std::vector<dtPolyRef> row;
        for (int poly : tip.p)
            row.push_back(t.polys[static_cast<std::size_t>(poly)]);
        Answer const rounded = HandAnswer(point, {{{30, 20}, 0.0f, PointKind::CORNER, 4, 4}}, row, {});
        Check(Judge(point, rounded).empty(), "hand answer, tip: " + Judge(point, rounded));
        handLengths.push_back({point.name, rounded.cost});

        Case const& wet = caseNamed("pond/goal in the water");
        Answer const swum = HandAnswer(wet, {}, {r(0, 1), r(1, 1)}, {{{20, 20}, 0, 0, 1}});
        Check(Judge(wet, swum).empty(), "hand answer, pond, goal in the water: " + Judge(wet, swum));
        Answer unpaid = swum;
        unpaid.waterEntries.clear();
        unpaid.cost = unpaid.mapLength;
        Check(!Judge(wet, unpaid).empty(), "the judge refuses an entry into water that is not paid");
    }
    {
        BuiltMesh const& m = *floors.mesh;
        auto const r = [&m](int poly) { return m.polys[static_cast<std::size_t>(poly)]; };
        Case const& c = caseNamed("floors/start and end over each other");
        Answer const hand = HandAnswer(c,
                                       {{{18, 20}, 0.0f, PointKind::CORNER, 2, 2},
                                        {{40, 20}, 0.0f, PointKind::CORNER, 6, 6},
                                        {{50, 40}, 5.0f, PointKind::CORNER, 8, 8},
                                        {{50, 20}, 10.0f, PointKind::CORNER, 10, 10},
                                        {{18, 20}, 10.0f, PointKind::CORNER, 15, 15}},
                                       {r(floors.lwl), r(floors.lwu), r(floors.lmid), r(floors.leu), r(floors.lel),
                                        r(floors.a), r(floors.r1), r(floors.t), r(floors.r2), r(floors.b), r(floors.a2),
                                        r(floors.uel), r(floors.ueu), r(floors.umid), r(floors.uwu), r(floors.uwl)},
                                       {});
        Check(Judge(c, hand).empty(), "hand answer, floors: " + Judge(c, hand));
        handLengths.push_back({c.name, hand.cost});
    }
    {
        BuiltMesh const& m = *ledge.mesh;
        Case const& c = caseNamed("ledge/down by the jump");
        Answer const hand = HandAnswer(
            c, {{{19, 5}, 6.0f, PointKind::CONNECTION_START, 0, 1}, {{31, 5}, 0.0f, PointKind::CONNECTION_END, 2, 1}},
            {m.polys[static_cast<std::size_t>(ledge.up)], m.cons[static_cast<std::size_t>(ledge.jump)],
             m.polys[static_cast<std::size_t>(ledge.low)]},
            {});
        Check(Judge(c, hand).empty(), "hand answer, ledge: " + Judge(c, hand));
    }
    // every case's start and ends are places of its mesh, unless the case is about a bad one
    for (Case const& c : cases)
    {
        if (c.wantStatus == Status::BAD_INPUT)
            continue;
        bool good = OnPoly(*c.mesh, c.start.ref, c.mesh->MapOf(c.start.pos), c.slack);
        for (Place const& end : c.ends)
            good = good && (!end.ref || OnPoly(*c.mesh, end.ref, c.mesh->MapOf(end.pos), c.slack));
        Check(good, c.name + ": start and ends lie in the polygons named for them");
    }

    // ----- the reference answer gives every case's answer by hand, and the three lengths
    std::map<std::pair<BuiltMesh const*, FilterKind>, std::unique_ptr<Reference>> references;
    std::vector<std::pair<std::string, double>> referenceLengths;
    double caseGap = 0.0;
    for (Case const& c : cases)
    {
        std::unique_ptr<Reference>& reference = references[{c.mesh, c.filter}];
        if (!reference)
            reference = std::make_unique<Reference>(*c.mesh, c.filter);
        Answer const answer = reference->Solve(c.start, c.ends, c.penalty, c.rule, c.counted);
        if (c.wantStatus == Status::LIMIT)
        {
            Check(answer.status == Status::FOUND, "reference, " + c.name + ": it knows no limit and finds the way");
            continue;
        }
        // a place in the slack outside its polygon is the search's own affair: the reference wants it in or on, and
        // the case's answer by hand stands alone
        if (c.slack > 0.0 || c.byHand)
            continue;
        std::string const why = Judge(c, answer);
        Check(why.empty(), "reference, " + c.name + ": " + why);
        // the coarse second answer knows the flat rule only
        if (c.rule == WaterRule::FLAT && (answer.status == Status::FOUND || answer.status == Status::NO_CONNECTION))
        {
            std::string const coarse = AgainstSampled(c, answer, caseGap);
            Check(coarse.empty(), "reference against the coarse second answer, " + c.name + ": " + coarse);
        }
        for (auto const& length : handLengths)
            if (length.first == c.name)
            {
                referenceLengths.push_back({c.name, answer.cost});
                Check(std::fabs(answer.cost - length.second) <= 1e-6,
                      "the reference agrees with the hand-computed length of " + c.name);
            }
    }
    for (auto const& reference : references)
        Check(reference.second->Faults().empty() && reference.second->Folds() == 0,
              reference.first.first->name + ": the reference reads the mesh, and the mesh has no fold");

    // ----- the random meshes: the reference's ways are ways, and the meshes hold what the search must cope with
    RandomTally tally;
    if (options.replay >= 0)
    {
        AskRandom(options, options.replay, tally);
        AskBent(options, options.replay, tally);
    }
    else
        for (int index = 0; index < options.meshes; ++index)
        {
            AskRandom(options, index, tally);
            AskBent(options, index, tally);
        }
    Check(tally.faults == 0, "random meshes: " + std::to_string(tally.faults) +
                                 " faults; every mesh is to be built and read, and the judge takes every way of the "
                                 "reference");
    if (options.replay < 0 && options.meshes >= 100)
    {
        Check(tally.severalTiles && tally.partDoorways && tally.strangerEnds && tally.straight,
              "random meshes: several tiles, doorways over part of an edge and ending inside one, straight vertices");
        Check(tally.wet && tally.leftOut && tally.floors && tally.flat && tally.connections,
              "random meshes: water, polygons left out, two floors, polygons without area, connections");
        Check(tally.bentTurning > tally.bentMeshes / 2, "bent walls: ways that turn on the bent line");
        Check(tally.ways && tally.noWay && tally.badInput,
              "random questions: with a way, without one, and with bad input");
        Check(tally.turning && tally.entering && tally.overBorders && tally.overConnections,
              "the reference's ways turn, enter water, cross tile borders and walk connections");
    }

    int const harnessFailed = failed;
    // ----- the cost bound (rule 10), on every case with a way: a bound at the way's cost leaves the answer; a bound
    // half a yard below it answers TOO_LONG, with no more nodes than the search without a bound made; a bound below
    // the straight distance ends at the first node. And a bad place is told by its fault.
    {
        int bounded = 0;
        int straight = 0;
        for (Case const& c : cases)
        {
            if (c.outward || c.wantStatus != Status::FOUND)
                continue;
            Settings settings;
            settings.filter = &FilterOf(c.filter);
            settings.waterEntryPenalty = c.penalty;
            settings.waterRule = c.rule;
            settings.waterEntriesCounted = c.counted;
            Answer const whole = FindPath(*c.mesh->nav, settings, c.start, c.ends.front());
            if (whole.status != Status::FOUND)
                continue;
            Check(JudgePlace(*c.mesh->nav, settings, c.start, true) == PlaceFault::NONE &&
                      JudgePlace(*c.mesh->nav, settings, c.ends.front(), false) == PlaceFault::NONE,
                  "bound, " + c.name + ": the places of a way have no fault");
            settings.maxCost = whole.cost + 0.01;
            Answer const within = FindPath(*c.mesh->nav, settings, c.start, c.ends.front());
            Check(within.status == Status::FOUND && std::fabs(within.cost - whole.cost) < 1e-6 &&
                      within.points.size() == whole.points.size(),
                  "bound, " + c.name + ": a bound at the way's cost leaves the way");
            if (whole.cost <= 1.0)
                continue;
            settings.maxCost = whole.cost - 0.5;
            Answer const beyond = FindPath(*c.mesh->nav, settings, c.start, c.ends.front());
            Check(beyond.status == Status::TOO_LONG && beyond.points.empty() &&
                      beyond.counters.nodesMade <= std::max<std::uint64_t>(whole.counters.nodesMade, 1),
                  "bound, " + c.name + ": half a yard below the way's cost is TOO_LONG, with no more nodes");
            ++bounded;
            double const line = std::hypot(double(c.start.pos[0]) - c.ends.front().pos[0],
                                           double(c.start.pos[2]) - c.ends.front().pos[2]);
            if (line <= 1.0)
                continue;
            settings.maxCost = line - 0.5;
            Answer const close = FindPath(*c.mesh->nav, settings, c.start, c.ends.front());
            Check(close.status == Status::TOO_LONG && close.counters.nodesMade <= 1,
                  "bound, " + c.name + ": a bound below the straight distance ends at the first node");
            ++straight;
        }
        Check(bounded >= 20 && straight >= 20, "bound: cases with a way of more than a yard");
        if (!cases.empty())
        {
            Case const& c = cases.front();
            Settings settings;
            settings.filter = &FilterOf(c.filter);
            Place off = c.start;
            off.pos[0] += 10000.0f;
            double outside = 0.0;
            Check(JudgePlace(*c.mesh->nav, settings, off, true, &outside) == PlaceFault::OUTSIDE && outside > 1000.0,
                  "a place far outside its polygon: OUTSIDE, and how far");
            off.ref = 0;
            Check(JudgePlace(*c.mesh->nav, settings, off, true) == PlaceFault::NO_POLYGON, "a place without a polygon");
            settings.filter = nullptr;
            Check(JudgePlace(*c.mesh->nav, settings, c.start, true) == PlaceFault::NO_FILTER,
                  "a place without a filter");
        }
    }
    // ----- a fold: from one floor to the other over the edge both are linked to, both ways
    for (int south : {0, 12})
    {
        FoldMesh const fold = MakeFold(south);
        std::string const label = south ? "fold, the upper floor on a part of the edge" : "fold";
        Check(fold.mesh != nullptr, label + ": built");
        if (!fold.mesh)
            continue;
        BuiltMesh const& m = *fold.mesh;
        Check(
            LinkTo(*m.nav, m.polys[static_cast<std::size_t>(fold.m)], m.polys[static_cast<std::size_t>(fold.low)]) &&
                LinkTo(*m.nav, m.polys[static_cast<std::size_t>(fold.m)], m.polys[static_cast<std::size_t>(fold.up)]) &&
                !LinkTo(*m.nav, m.polys[static_cast<std::size_t>(fold.up)],
                        m.polys[static_cast<std::size_t>(fold.low)]),
            label + ": m is linked to both floors, and they are not linked");
        // whole edge: the way touches it at (32, 10), where the straight line to the end's mirror image crosses;
        // part of the edge (z 12..20): that point lies outside the upper floor's doorway, so the way turns at (32, 12)
        Place const high = At(m, fold.up, 14, south ? 14 : 2, 2);
        Place const deep = At(m, fold.low, 14, south ? 2 : 18, 0);
        double const want = south ? std::hypot(18.0, 2.0) + std::hypot(18.0, 10.0) : std::hypot(36.0, 16.0);
        Settings settings;
        settings.filter = &FilterOf(FilterKind::BOTS);
        settings.maxNodes = 100000;
        for (bool down : {true, false})
        {
            Answer const a = FindPath(*m.nav, settings, down ? high : deep, down ? deep : high);
            double walked = 0.0;
            for (std::size_t i = 0; i + 1 < a.points.size(); ++i)
                walked += std::hypot(static_cast<double>(a.points[i + 1].pos[0]) - a.points[i].pos[0],
                                     static_cast<double>(a.points[i + 1].pos[2]) - a.points[i].pos[2]);
            bool const touch = a.points.size() == 3 && std::fabs(a.points[1].pos[0] - 32.0f) <= 1e-3f &&
                               std::fabs(a.points[1].pos[2] - (south ? 12.0f : 10.0f)) <= 1e-3f &&
                               a.points[1].kind == (south ? PointKind::CORNER : PointKind::FOLD);
            Check(a.status == Status::FOUND && std::fabs(a.cost - want) <= 0.01 && std::fabs(walked - a.cost) <= 1e-3 &&
                      touch && a.polys.size() == 3,
                  label + (down ? ", down" : ", up") + ": " + Name(a.status) + ", cost " + Num(a.cost) + ", wanted " +
                      Num(want) + ", " + std::to_string(a.points.size()) + " points, " +
                      std::to_string(a.polys.size()) + " polygons in the row");
        }
    }

    // ----- a fold, with an end nearer to the folded edge than two tiles hold one border apart: a way all the same
    {
        FoldMesh const fold = MakeFold(0);
        if (fold.mesh)
        {
            BuiltMesh const& m = *fold.mesh;
            Settings settings;
            settings.filter = &FilterOf(FilterKind::BOTS);
            settings.maxNodes = 100000;
            Place const beside = At(m, fold.low, 31.995f, 10, 0);
            Place const high = At(m, fold.up, 14, 10, 2);
            for (bool down : {true, false})
            {
                Answer const a = FindPath(*m.nav, settings, down ? high : beside, down ? beside : high);
                Check(a.status == Status::FOUND && std::fabs(a.cost - 18.005) <= 0.01 && a.polys.size() == 3,
                      std::string("fold, an end 0.005 yd from the edge") + (down ? ", down" : ", up") + ": " +
                          Name(a.status) + ", cost " + Num(a.cost) + ", wanted 18.0050");
            }
        }
    }

    // ----- two floors over each other between two borders that both fold (the next tiles' edges are linked to
    // both): a way folds at the nearer border, and a search that finds no way ends instead of going to and fro
    {
        MeshPlan plan("mirrors", 32, 0.0f, 0.0f, 0.0f);
        plan.Rect(24, 0, 32, 20, 1);
        int const low = plan.Rect(32, 0, 64, 20, 0);
        int const up = plan.Rect(32, 0, 64, 20, 2);
        plan.Rect(64, 0, 72, 20, 1);
        int const isle = plan.Rect(80, 40, 88, 48, 0);
        std::unique_ptr<BuiltMesh> const built = plan.Build();
        Check(built != nullptr, "mirrors: built");
        if (built)
        {
            BuiltMesh const& m = *built;
            Settings settings;
            settings.filter = &FilterOf(FilterKind::BOTS);
            settings.maxNodes = 100000;
            double const want = std::hypot(30.0, 14.0);
            for (bool down : {true, false})
            {
                Place const deep = At(m, low, 34, 3, 0);
                Place const high = At(m, up, 60, 17, 2);
                Answer const a = FindPath(*m.nav, settings, down ? high : deep, down ? deep : high);
                Check(a.status == Status::FOUND && std::fabs(a.cost - want) <= 0.01 && a.points.size() == 3 &&
                          a.points[1].kind == PointKind::FOLD,
                      std::string("mirrors") + (down ? ", down" : ", up") + ": " + Name(a.status) + ", cost " +
                          Num(a.cost) + ", wanted " + Num(want));
            }
            Place const from = At(m, low, 48, 10, 0);
            Place const off = At(m, isle, 84, 44, 0);
            for (bool outward : {false, true})
            {
                Answer const a =
                    outward ? FindNearest(*m.nav, settings, from, {off}) : FindPath(*m.nav, settings, from, off);
                Check(a.status == Status::NO_CONNECTION && a.counters.nodesMade <= 1000,
                      std::string("mirrors, to an island") + (outward ? ", outward" : "") + ": " + Name(a.status) +
                          ", " + std::to_string(a.counters.nodesMade) + " nodes, at most 1000 wanted");
            }
        }
    }

    // ----- the search's work on a field of real size: a bound on the nodes of each question
    {
        struct FieldCase
        {
            int tileYards;
            int percent;
            double cost;
            std::uint64_t goal;
            std::uint64_t outward;
            std::uint64_t isle;
        };
        // open ground outward: every corner of a cell cuts the start's sight in two, and behind it the halves are one
        // window again. Never joined they made 97,381 and 97,585 nodes; joined 7,257 and 16,655 (pathing-2 PBL3)
        static constexpr FieldCase FIELDS[4] = {{512, 0, 336.5828, 700, 10000, 25000},
                                                {512, 12, 467.0594, 500000, 2140000, 2680000},
                                                {32, 0, 336.5828, 700, 10000, 25000},
                                                {32, 12, 467.0594, 500000, 2140000, 2680000}};
        for (FieldCase const& f : FIELDS)
        {
            FieldMesh const field = MakeField(f.tileYards, f.percent);
            std::string const label = "field, tiles of " + std::to_string(f.tileYards) + " yd, pillars and ponds on " +
                                      std::to_string(f.percent) + " % of the cells each";
            Check(field.mesh != nullptr, label + ": built");
            if (!field.mesh)
                continue;
            Settings settings;
            settings.filter = &FilterOf(FilterKind::BOTS);
            auto const ask =
                [&](std::string const& what, std::uint64_t most, bool outward, Place const& end, Status want)
            {
                settings.maxNodes = static_cast<std::size_t>(most + most / 2);  // whatever the search does
                auto const t0 = std::chrono::steady_clock::now();
                Answer const a = outward ? FindNearest(*field.mesh->nav, settings, field.from, {end})
                                         : FindPath(*field.mesh->nav, settings, field.from, end);
                double const ms =
                    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
                std::string const told = std::string(Name(a.status)) + ", cost " + Num(a.cost) + ", " +
                                         std::to_string(a.points.size()) + " points, " +
                                         std::to_string(a.counters.nodesMade) + " nodes (at most " +
                                         std::to_string(most) + ")";
                std::cout << "corner-path: " << label << ", " << field.polys << " polygons, " << what << ": " << told
                          << ", " << Num(ms) << " ms, " << (a.counters.bytes / 1024) << " KiB\n";
                Check(a.status == want && (want != Status::FOUND || std::fabs(a.cost - f.cost) <= 0.01) &&
                          a.counters.nodesMade <= most,
                      label + ", " + what + ": " + told);
            };
            ask("to the goal", f.goal, false, field.to, Status::FOUND);
            ask("outward to the same end", f.outward, true, field.to, Status::FOUND);
            ask("to an island, without the pieces", f.isle, false, field.isle, Status::NO_CONNECTION);
            // the joined windows of open ground came through many cells: the row names those the line crosses
            if (!f.percent)
                for (std::size_t i = 0; i < field.spots.size(); ++i)
                {
                    XZ const from = field.mesh->MapOf(field.from.pos);
                    XZ const to = field.mesh->MapOf(field.spots[i].pos);
                    Case const c = Outward(label + ", outward to spot " + std::to_string(i), *field.mesh, field.from,
                                           {field.spots[i]})
                                       .ByHand()
                                       .Costs(Dist(from, to))
                                       .Turns({});
                    std::string const why = Judge(c, Ask(c));
                    Check(why.empty(), c.name + ": " + why);
                }
            // A region round the goal (FindRegion, PA.40): a disc, a ring, and a ring with three occupants on the
            // start's side, each in no more nodes than the way to the goal is allowed
            {
                settings.maxNodes = static_cast<std::size_t>(f.goal + f.goal / 2);
                Region round;
                std::copy(field.to.pos, field.to.pos + 3, round.centre);
                round.greatest = 3.0;
                round.below = 2.0;
                round.above = 2.0;
                for (int form = 0; form < 3; ++form)
                {
                    round.least = form ? 3.0 : 0.0;
                    if (form == 2)
                        for (double degrees : {210.0, 225.0, 240.0})
                        {
                            Region::Occupant one;
                            double const turn = degrees * 3.14159265 / 180;
                            one.pos[0] = static_cast<float>(round.centre[0] + 3.0 * std::cos(turn));
                            one.pos[1] = round.centre[1];
                            one.pos[2] = static_cast<float>(round.centre[2] + 3.0 * std::sin(turn));
                            one.apart = 1.5;
                            round.occupants.push_back(one);
                        }
                    // occupants on the start's side: the end goes round the ring. The estimate aims at the free
                    // part of the ring (RegionNear): on the rim's estimate this opened every place as near to the
                    // start as the end, 9565 nodes on the open field against 473 now
                    std::uint64_t const most = f.goal;
                    auto const t0 = std::chrono::steady_clock::now();
                    Answer const a = FindRegion(*field.mesh->nav, settings, field.from, round);
                    double const ms =
                        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
                    std::string const what = form == 0 ? "a region of 3 yd round the goal"
                                             : form == 1 ? "a ring of 3 yd round the goal"
                                                         : "the ring with three occupants on the start's side";
                    std::string const told = std::string(Name(a.status)) + ", cost " + Num(a.cost) + ", " +
                                             std::to_string(a.counters.nodesMade) + " nodes (at most " +
                                             std::to_string(most) + ")";
                    std::cout << "corner-path: " << label << ", " << what << ": " << told << ", " << Num(ms) << " ms\n";
                    Check(a.status == Status::FOUND && a.cost >= f.cost - 3.0 - 0.01 && a.cost <= f.cost + 3.0 &&
                              a.counters.nodesMade <= most,
                          label + ", " + what + ": " + told);
                }
            }
            // FindNearestEnds (pathing PA115b): on past the first end to the cheapest `most`, in the order of their
            // cost, each at the cost of the way to it alone; the first at any cost, a further end only within the
            // reach; with the pieces the island's end is not waited for (the search does not flood the field)
            {
                settings.maxNodes = static_cast<std::size_t>(f.outward + f.outward / 2);
                Pieces const pieces = BuildPieces(*field.mesh->nav, *settings.filter);
                std::vector<Place> const ends = {field.to, field.isle, field.from, field.to};
                auto const tell = [](NearestEnds const& n)
                {
                    std::string told = std::string(Name(n.status)) + ", ends";
                    for (ReachedEnd const& end : n.ends)
                        told += " " + std::to_string(end.end) + ":" + Num(end.cost);
                    return told + ", " + std::to_string(n.counters.nodesMade) + " nodes";
                };
                auto const atGoal = [&f](ReachedEnd const& end)
                {
                    return (end.end == 0 || end.end == 3) && std::fabs(end.cost - f.cost) <= 0.01 &&
                           end.mapLength <= end.cost + 0.0001;
                };
                NearestEnds const all =
                    FindNearestEnds(*field.mesh->nav, settings, field.from, ends, 4, 1.0e9, &pieces);
                Check(all.status == Status::FOUND && all.ends.size() == 3 && all.ends[0].end == 2 &&
                          all.ends[0].cost <= 0.01 && atGoal(all.ends[1]) && atGoal(all.ends[2]) &&
                          all.ends[1].end != all.ends[2].end,
                      label + ", four ends outward (the start's own, the goal twice, the island): " + tell(all));
                // Ends spread over the field, the nearest some 60 yd off, behind pillars and ponds or in a pond: all
                // of them come in the order of their cost, each at the cost of FindPath to it alone; and the nearest
                // alone is the outward search's end at its cost in fewer nodes, since the search aims at its ends
                // (the review of PA115b: outward, a route's end 170 yd from the nearest of its 20 graph nodes took a
                // million nodes)
                {
                    std::vector<double> alone;
                    bool found = !field.spots.empty();
                    for (Place const& spot : field.spots)
                    {
                        Answer const way = FindPath(*field.mesh->nav, settings, field.from, spot, &pieces);
                        found = found && way.status == Status::FOUND;
                        alone.push_back(way.cost);
                    }
                    NearestEnds const spread = FindNearestEnds(*field.mesh->nav, settings, field.from, field.spots,
                                                               field.spots.size(), 1.0e9, &pieces);
                    bool right = found && spread.status == Status::FOUND && spread.ends.size() == field.spots.size();
                    for (std::size_t k = 0; right && k < spread.ends.size(); ++k)
                    {
                        double const own = alone[static_cast<std::size_t>(spread.ends[k].end)];
                        right = std::fabs(spread.ends[k].cost - own) <= 0.01 &&
                                (!k || spread.ends[k - 1].cost <= spread.ends[k].cost + 0.0001);
                    }
                    Check(right, label + ", " + std::to_string(field.spots.size()) +
                                     " ends over the field, each at the cost of the way to it alone: " + tell(spread));
                    Answer const outward = FindNearest(*field.mesh->nav, settings, field.from, field.spots, &pieces);
                    NearestEnds const first =
                        FindNearestEnds(*field.mesh->nav, settings, field.from, field.spots, 1, 0.0, &pieces);
                    Check(found && outward.status == Status::FOUND && first.status == Status::FOUND &&
                              first.ends.size() == 1 && std::fabs(first.ends[0].cost - outward.cost) <= 0.01 &&
                              std::fabs(outward.cost - *std::min_element(alone.begin(), alone.end())) <= 0.01 &&
                              first.counters.nodesMade < outward.counters.nodesMade,
                          label + ", ends over the field, the nearest alone: " + tell(first) + "; outward cost " +
                              Num(outward.cost) + ", " + std::to_string(outward.counters.nodesMade) + " nodes");
                    std::cout << "corner-path: " << label << ", " << field.spots.size()
                              << " ends over the field, the nearest alone: " << tell(first) << "; outward "
                              << outward.counters.nodesMade << " nodes; all: " << spread.counters.nodesMade
                              << " nodes\n";
                }
                if (f.percent == 0)
                {
                    NearestEnds const one =
                        FindNearestEnds(*field.mesh->nav, settings, field.from, ends, 1, 1.0e9, &pieces);
                    Check(one.status == Status::FOUND && one.ends.size() == 1 && one.ends[0].end == 2 &&
                              one.counters.nodesMade < all.counters.nodesMade,
                          label + ", four ends outward, most 1: " + tell(one));
                    NearestEnds const within =
                        FindNearestEnds(*field.mesh->nav, settings, field.from, ends, 4, 10.0, &pieces);
                    Check(within.status == Status::FOUND && within.ends.size() == 1 && within.ends[0].end == 2 &&
                              within.counters.nodesMade < all.counters.nodesMade,
                          label + ", four ends outward, reach 10 yd: " + tell(within));
                    std::vector<Place> const goalAndIsle = {field.to, field.isle};
                    NearestEnds const two =
                        FindNearestEnds(*field.mesh->nav, settings, field.from, goalAndIsle, 2, 0.0, &pieces);
                    Check(two.status == Status::FOUND && two.ends.size() == 1 && atGoal(two.ends[0]) &&
                              two.ends[0].end == 0,
                          label + ", the goal and the island outward, most 2, reach 0 (the first at any cost): " +
                              tell(two));
                    NearestEnds const isle =
                        FindNearestEnds(*field.mesh->nav, settings, field.from, {field.isle}, 4, 1.0e9, &pieces);
                    Check(isle.status == Status::NO_CONNECTION && isle.ends.empty() && isle.counters.nodesMade == 0,
                          label + ", the island alone outward, with the pieces: " + tell(isle));
                    NearestEnds const none =
                        FindNearestEnds(*field.mesh->nav, settings, field.from, ends, 0, 0.0, &pieces);
                    Check(none.status == Status::BAD_INPUT && none.ends.empty(),
                          label + ", four ends outward, most 0: " + tell(none));
                }
            }
            // The same field under the other water rules, to the goal: what keeping ways apart by their entries costs
            // the search, told beside the flat rule's numbers above and held to one and a half times the flat bound.
            // No rule's way costs more than the flat rule's. Outward the layers cost far more (no goal bounds them):
            // that is measured on request only (--field-outward), and a LIMIT there is an answer.
            for (WaterRule rule : {WaterRule::AT_MOST, WaterRule::HALVING, WaterRule::GOAL_FREE})
                for (bool outward : {false, true})
                {
                    if (outward && options.fieldOutward <= 0)
                        continue;
                    std::uint64_t const most =
                        outward ? f.outward * static_cast<std::uint64_t>(options.fieldOutward) : f.goal + f.goal / 2;
                    settings.waterRule = rule;
                    settings.maxNodes = static_cast<std::size_t>(outward ? most : 2 * most);
                    auto const t0 = std::chrono::steady_clock::now();
                    Answer const a = outward ? FindNearest(*field.mesh->nav, settings, field.from, {field.to})
                                             : FindPath(*field.mesh->nav, settings, field.from, field.to);
                    double const ms =
                        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
                    std::string const what =
                        std::string("under ") + Name(rule) + (outward ? ", outward to the same end" : ", to the goal");
                    std::string const told = std::string(Name(a.status)) + ", cost " + Num(a.cost) + ", " +
                                             std::to_string(a.waterEntries.size()) + " entries, " +
                                             std::to_string(a.counters.nodesMade) + " nodes (at most " +
                                             std::to_string(most) + ")";
                    std::cout << "corner-path: " << label << ", " << what << ": " << told << ", " << Num(ms) << " ms, "
                              << (a.counters.bytes / 1024) << " KiB\n";
                    if (outward)
                        Check(a.status == Status::LIMIT || (a.status == Status::FOUND && a.cost <= f.cost + 0.01),
                              label + ", " + what + ": " + told);
                    else
                        Check(a.status == Status::FOUND && a.cost <= f.cost + 0.01 && a.counters.nodesMade <= most,
                              label + ", " + what + ": " + told);
                }
            settings.waterRule = WaterRule::FLAT;
        }
    }

    // ----- a goal in water (pathing PA115a1): every way to it from dry floor still makes an entry, so a dry place's
    // estimate holds what that entry costs. The answer stays the one the outward search gives, under every water
    // rule, and the search to the goal makes no more nodes than it did with the straight distance alone.
    {
        MeshPlan plan("pond field", 512, 0.0f, 0.0f, 0.0f);
        int dry = -1;
        int wet = -1;
        for (int c = 0; c < 30; ++c)
            for (int r = 0; r < 30; ++r)
            {
                bool const pond = c >= 24 && c < 28 && r >= 24 && r < 28;
                int const poly = plan.Rect(c * 4, r * 4, c * 4 + 4, r * 4 + 4, 0, pond ? WATER : GROUND);
                dry = c == 0 && r == 0 ? poly : dry;
                wet = c == 26 && r == 26 ? poly : wet;
            }
        std::unique_ptr<BuiltMesh> const built = plan.Build();
        Check(built != nullptr, "pond field: built");
        if (built)
        {
            BuiltMesh const& m = *built;
            Place const from = At(m, dry, 1, 1);
            Place const to = At(m, wet, 105, 105);
            Settings settings;
            settings.filter = &FilterOf(FilterKind::BOTS);
            settings.maxNodes = 1000000;
            double const straight = 104.0 * std::sqrt(2.0);
            // the nodes the search made to this goal with the straight distance alone (core 7eeb2c6c2)
            static constexpr std::pair<WaterRule, std::uint64_t> BEFORE[4] = {{WaterRule::FLAT, 11186},
                                                                              {WaterRule::AT_MOST, 11186},
                                                                              {WaterRule::HALVING, 11186},
                                                                              {WaterRule::GOAL_FREE, 238}};
            for (auto const& [rule, before] : BEFORE)
            {
                settings.waterRule = rule;
                Answer const a = FindPath(*m.nav, settings, from, to);
                Answer const b = FindNearest(*m.nav, settings, from, {to});
                double const want = straight + (rule == WaterRule::GOAL_FREE ? 0.0 : PENALTY);
                std::string const told = std::string("pond field, a goal in water, under ") + Name(rule) + ": " +
                                         Name(a.status) + ", cost " + Num(a.cost) + " (outward " + Num(b.cost) +
                                         ", wanted " + Num(want) + "), " + std::to_string(a.counters.nodesMade) +
                                         " nodes (outward " + std::to_string(b.counters.nodesMade) +
                                         ", before the estimate held the entry " + std::to_string(before) + ")";
                std::cout << "corner-path: " << told << "\n";
                Check(a.status == Status::FOUND && b.status == Status::FOUND && std::fabs(a.cost - want) <= 0.01 &&
                          std::fabs(b.cost - want) <= 0.01 && a.waterEntries.size() == 1 &&
                          a.counters.nodesMade <= before,
                      told);
            }
        }
    }

    // ----- the floors of a mesh (pathing PA115d1): a filter's floor is the kinds of polygon it lets pass, and the
    // pieces of that floor answer for every filter of those kinds. On random meshes, for the floors a walking
    // creature, a creature or real player that also swims, a swimmer, a walker that stands in water and a bot have: no
    // polygon is of several kinds; a filter of the floor written another way passes the polygons the floor's own
    // filter passes; the search asked with the floor's filter and pieces answers as the one asked with the written
    // filter and none; and two places the pieces hold apart cost it no node.
    {
        static constexpr unsigned short MASK = GROUND | MAGMA | SLIME | WATER | STEEP;
        static constexpr unsigned short FLOORS[5] = {GROUND | STEEP, GROUND | STEEP | WATER | MAGMA, WATER | MAGMA,
                                                     GROUND | STEEP | WATER, GROUND | WATER};
        int meshes = 0;
        int asked = 0;
        int apart = 0;
        int ways = 0;
        std::size_t bytes = 0;
        std::string fault;
        int const count = std::min(options.meshes, 500);
        for (int index = 0; index < count && fault.empty(); ++index)
        {
            std::uint64_t const seed = options.seed * 0x9e3779b97f4a7c15ull + static_cast<std::uint64_t>(index);
            RandomMesh const made = MakeRandom(seed, false);
            if (!made.mesh)
                continue;
            BuiltMesh const& mesh = *made.mesh;
            std::string const label = "random mesh " + std::to_string(index);
            Rng rng(seed ^ 0x2545f4914f6cdd1dull);
            Floors const floors(*mesh.nav, MASK);
            unsigned short const kinds = FLOORS[index % 5];
            // the same floor written another way: bits it excludes are included too, and one outside the mask
            unsigned short const others = static_cast<unsigned short>(MASK & ~kinds);
            unsigned short const twice = static_cast<unsigned short>(others & rng.Next());
            dtQueryFilter const written = MakeFilter(static_cast<unsigned short>(kinds | twice | 0x100),
                                                     static_cast<unsigned short>(twice | (others & rng.Next())));
            dtQueryFilter own;
            floors.SetFlags(kinds, own);
            if (floors.MixedPolygons())
                fault = label + ": " + std::to_string(floors.MixedPolygons()) + " polygons of several kinds";
            else if (floors.KindsOf(written) != kinds || floors.KindsOf(own) != kinds || floors.Built(kinds))
                fault = label + ": the written filter's floor is not the floor, or it is built before it is asked for";
            std::vector<dtPolyRef> floorPolys;
            for (dtPolyRef ref : mesh.polys)
            {
                dtMeshTile const* tile = nullptr;
                dtPoly const* poly = PolyOf(*mesh.nav, ref, &tile);
                if (!poly)
                    continue;
                bool const passes = own.passFilter(ref, tile, poly);
                if (passes != written.passFilter(ref, tile, poly))
                    fault = label + ": a polygon passes one of the floor's two filters only";
                if (passes)
                    floorPolys.push_back(ref);
            }
            Pieces const& pieces = floors.Of(kinds);
            // the pieces count the floor's off-mesh connections too, which the mesh's own list leaves out
            if (fault.empty() && (floors.Built(kinds) != &pieces || !pieces.BuiltFor(own) || pieces.BuiltFor(written) ||
                                  pieces.PolygonCount() < floorPolys.size()))
                fault = label + ": the floor's pieces are not built for its own filter over its polygons (built " +
                        std::to_string(floors.Built(kinds) == &pieces) + ", for its filter " +
                        std::to_string(pieces.BuiltFor(own)) + ", for the written one " +
                        std::to_string(pieces.BuiltFor(written)) + ", " + std::to_string(pieces.PolygonCount()) +
                        " polygons, " + std::to_string(floorPolys.size()) + " of the mesh's list pass)";
            bytes = std::max(bytes, pieces.Bytes());
            ++meshes;
            for (int q = 0; q < 8 && floorPolys.size() > 1 && fault.empty(); ++q)
            {
                Place const from = RandomPlace(rng, mesh, floorPolys[rng.Below(Size(floorPolys))]);
                Place const to = RandomPlace(rng, mesh, floorPolys[rng.Below(Size(floorPolys))]);
                Settings settings;
                settings.maxNodes = 100000;
                settings.filter = &written;
                Answer const plain = FindPath(*mesh.nav, settings, from, to);
                settings.filter = &own;
                Answer const got = FindPath(*mesh.nav, settings, from, to, &pieces);
                bool const heldApart = pieces.Apart(from.ref, to.ref);
                ++asked;
                apart += heldApart ? 1 : 0;
                ways += got.status == Status::FOUND ? 1 : 0;
                if (plain.status != got.status || std::fabs(plain.cost - got.cost) > 1e-9 ||
                    (heldApart && (plain.status != Status::NO_CONNECTION || got.counters.nodesMade != 0)))
                    fault = label + ", floor " + std::to_string(kinds) + ", question " + std::to_string(q) + ": " +
                            Name(plain.status) + " (cost " + Num(plain.cost) + ") by the written filter, " +
                            Name(got.status) + " (cost " + Num(got.cost) + ", " +
                            std::to_string(got.counters.nodesMade) + " nodes) by the floor's with its pieces" +
                            (heldApart ? ", which hold the two apart" : "");
            }
        }
        std::string const told = "floors: " + std::to_string(asked) + " questions on " + std::to_string(meshes) +
                                 " random meshes, " + std::to_string(ways) + " with a way, " + std::to_string(apart) +
                                 " held apart by the floor's pieces (0 nodes each); the largest pieces table " +
                                 std::to_string(bytes) + " bytes";
        std::cout << "corner-path: " << told << "\n";
        Check(fault.empty() && asked > 0 && apart > 0 && ways > 0, fault.empty() ? told : fault);
    }

    // ----- a floor nobody has built, asked for by four threads at once: one table, the same for all
    {
        MeshPlan plan("floors, threads", 512, 0.0f, 0.0f, 0.0f);
        plan.Rect(0, 0, 10, 10);
        plan.Rect(10, 0, 20, 10, 0, WATER);
        plan.Rect(20, 0, 30, 10, 0, MAGMA);
        std::unique_ptr<BuiltMesh> const built = plan.Build();
        Check(built != nullptr, "floors, threads: built");
        if (built)
        {
            Floors const floors(*built->nav, GROUND | MAGMA | SLIME | WATER | STEEP);
            Pieces const* seen[4] = {nullptr, nullptr, nullptr, nullptr};
            std::vector<std::thread> threads;
            for (int t = 0; t < 4; ++t)
                threads.emplace_back([&floors, &seen, t]() { seen[t] = &floors.Of(GROUND | WATER); });
            for (std::thread& thread : threads)
                thread.join();
            Check(seen[0] && seen[0] == seen[1] && seen[0] == seen[2] && seen[0] == seen[3] &&
                      floors.Built(GROUND | WATER) == seen[0] && seen[0]->PolygonCount() == 2 &&
                      !floors.Built(GROUND) && floors.Of(GROUND).PolygonCount() == 1 && seen[0]->Bytes() > 0,
                  "floors, threads: one table of two polygons for the four, and no other floor built by it");
        }
    }

    // ----- the memory a thread keeps between its searches (pathing-cost PC2)
    CheckKeptMemory();
    CheckLines();

    // ----- the caller's Rims (pathing PA115a1): every case gives the same answer, with the same work, with them as
    // without them
    for (Case const& c : cases)
    {
        Answer const with = Ask(c, true);
        Answer const without = Ask(c, false);
        Check(with.status == without.status && std::fabs(with.cost - without.cost) <= 1e-9 &&
                  with.points.size() == without.points.size() && with.counters.nodesMade == without.counters.nodesMade,
              c.name + ": the same answer with the caller's rims as without them");
    }

    // ----- Pieces and Rims of a mesh that has lost a tile and loaded it again (the tile's salt has changed): neither
    // holds the new tile, the pieces call nothing apart for it, and the answer is the fresh one
    {
        MeshPlan plan("stale tables", 32, 0.0f, 0.0f, 0.0f);
        int const west = plan.Rect(4, 0, 32, 10);
        int const east = plan.Rect(32, 0, 60, 10);
        plan.Rect(32, 10, 40, 20, 0, STEEP);
        plan.Rect(32, 20, 60, 30);
        std::unique_ptr<BuiltMesh> const built = plan.Build();
        Check(built != nullptr, "stale tables: built");
        if (built)
        {
            dtNavMesh& nav = *built->nav;
            Settings settings;
            settings.filter = &FilterOf(FilterKind::BOTS);
            settings.maxNodes = 100000;
            Pieces const pieces = BuildPieces(nav, *settings.filter);
            Rims const rims = BuildRims(nav);
            Place const from = At(*built, east, 56, 5);
            Place goal = At(*built, west, 6, 5);
            Answer const fresh = FindPath(nav, settings, from, goal, &pieces, &rims);
            dtMeshTile const* old = nullptr;
            dtPoly const* oldPoly = nullptr;
            nav.getTileAndPolyByRefUnsafe(goal.ref, &old, &oldPoly);
            int const size = old->dataSize;
            unsigned char* copy = static_cast<unsigned char*>(dtAlloc(static_cast<std::size_t>(size), DT_ALLOC_PERM));
            std::memcpy(copy, old->data, static_cast<std::size_t>(size));
            unsigned int salt = 0;
            unsigned int slot = 0;
            unsigned int poly = 0;
            nav.decodePolyId(goal.ref, salt, slot, poly);
            dtTileRef again = 0;
            bool const reloaded = dtStatusSucceed(nav.removeTile(nav.getTileRef(old), nullptr, nullptr)) &&
                                  dtStatusSucceed(nav.addTile(copy, size, DT_TILE_FREE_DATA, 0, &again));
            Check(reloaded, "stale tables: the west tile is removed and loaded again");
            if (reloaded)
            {
                dtMeshTile const* tile = nav.getTileByRef(again);
                goal.ref = nav.getPolyRefBase(tile) | static_cast<dtPolyRef>(poly);
                Answer const later = FindPath(nav, settings, from, goal, &pieces, &rims);
                Check(tile->salt != salt && !rims.Of(tile) && !pieces.Apart(from.ref, goal.ref) &&
                          !pieces.Same(from.ref, goal.ref) && !pieces.Reaches(from.ref, goal.ref) &&
                          later.status == Status::FOUND && fresh.status == Status::FOUND &&
                          std::fabs(later.cost - fresh.cost) <= 1e-9 && later.points.size() == fresh.points.size(),
                      "stale tables: the reloaded tile is not held, and the way is the fresh one (cost " +
                          Num(later.cost) + ", fresh " + Num(fresh.cost) + ")");
            }
        }
    }

    // ----- a start on steep ground (pathing PA115a1; PA107's start rule): the polygon under the unit fails the bots'
    // filter. Settings::startFilter lets the way start there; it leaves into floor and goes round the second steep
    // polygon beside it. An end must be floor. The pieces stand for such a start by the floor it links to.
    //
    //   z=20 +----+----+----+----+
    //        | T1 | T2 | T3 | T4 |
    //   z=10 +----+----+----+----+         isle at (100..104, 100..104)
    //        | L  | S1 | S2 | R  |   S1, S2 steep
    //   z=0  +----+----+----+----+
    //       x=0   10   20   30   40
    {
        MeshPlan plan("steep start", 512, 0.0f, 0.0f, 0.0f);
        int const left = plan.Rect(0, 0, 10, 10);
        int const s1 = plan.Rect(10, 0, 20, 10, 0, STEEP);
        int const s2 = plan.Rect(20, 0, 30, 10, 0, STEEP);
        int const right = plan.Rect(30, 0, 40, 10);
        for (int x = 0; x < 40; x += 10)
            plan.Rect(x, 10, x + 10, 20);
        int const isle = plan.Rect(100, 100, 104, 104);
        std::unique_ptr<BuiltMesh> const built = plan.Build();
        Check(built != nullptr, "steep start: built");
        if (built)
        {
            BuiltMesh const& m = *built;
            Place const steep = At(m, s1, 15, 5);
            Place const goal = At(m, right, 35, 5);
            Settings settings;
            settings.filter = &FilterOf(FilterKind::BOTS);
            settings.maxNodes = 100000;
            Pieces const pieces = BuildPieces(*m.nav, *settings.filter);
            Pieces const allPieces = BuildPieces(*m.nav, FilterOf(FilterKind::ALL));
            Check(FindPath(*m.nav, settings, steep, goal).status == Status::BAD_INPUT,
                  "steep start, without a start filter: BAD_INPUT");
            settings.startFilter = &FilterOf(FilterKind::ALL);
            double const want = 10.0 + 2.0 * std::sqrt(50.0);
            for (bool outward : {false, true})
            {
                Answer const a = outward ? FindNearest(*m.nav, settings, steep, {goal}, &pieces)
                                         : FindPath(*m.nav, settings, steep, goal, &pieces);
                bool const turns = a.points.size() == 4 && Dist(m.MapOf(a.points[1].pos), {20, 10}) <= 1e-4 &&
                                   Dist(m.MapOf(a.points[2].pos), {30, 10}) <= 1e-4;
                Check(a.status == Status::FOUND && std::fabs(a.cost - want) <= 1e-4 && turns && !a.polys.empty() &&
                          a.polys.front() == m.polys[static_cast<std::size_t>(s1)],
                      std::string("steep start") + (outward ? ", outward" : "") + ": " + Name(a.status) + ", cost " +
                          Num(a.cost) + " (wanted " + Num(want) + "), " + std::to_string(a.points.size()) +
                          " points, turns at (20, 10) and (30, 10) wanted");
            }
            Answer const off = FindPath(*m.nav, settings, steep, At(m, isle, 102, 102), &pieces);
            Check(off.status == Status::NO_CONNECTION && off.counters.nodesMade == 0,
                  "steep start, to an island, with the pieces: NO_CONNECTION before any search (" +
                      std::to_string(off.counters.nodesMade) + " nodes)");
            Check(FindPath(*m.nav, settings, steep, At(m, s2, 25, 5)).status == Status::BAD_INPUT,
                  "steep start, to an end on steep ground: BAD_INPUT");
            settings.startFilter = nullptr;
            // pieces built under another filter are not used: the search runs and finds no way by itself
            Answer const other = FindPath(*m.nav, settings, At(m, left, 5, 5), At(m, isle, 102, 102), &allPieces);
            Answer const own = FindPath(*m.nav, settings, At(m, left, 5, 5), At(m, isle, 102, 102), &pieces);
            Check(other.status == Status::NO_CONNECTION && other.counters.nodesMade > 0 &&
                      own.status == Status::NO_CONNECTION && own.counters.nodesMade == 0 &&
                      !allPieces.BuiltFor(*settings.filter) && pieces.BuiltFor(*settings.filter),
                  "pieces of another filter are not used (" + std::to_string(other.counters.nodesMade) +
                      " nodes searched), the filter's own answer before any search");
        }
    }

    // ----- the ground's heights along a piece (MapHeights.h, pathing PA115a1), on a tile with a detail mesh and on
    // the same tile without one: a ramp from h 0 at x 0 to h 10 at x 20, then flat ground at h 10 to x 30
    {
        MeshPlan plan("heights", 512, 0.0f, 0.0f, 0.0f);
        int const ramp = plan.Poly({{0, 0, 0}, {0, 10, 0}, {20, 10, 10}, {20, 0, 10}});
        int const top = plan.Rect(20, 0, 30, 10, 10);
        std::unique_ptr<BuiltMesh> const built = plan.Build();
        Check(built != nullptr, "heights: built");
        if (built)
        {
            BuiltMesh const& m = *built;
            Place const a = At(m, ramp, 2, 5, 1.0f);
            Place const b = At(m, top, 28, 5, 10.0f);
            dtPolyRef const row[2] = {m.polys[static_cast<std::size_t>(ramp)], m.polys[static_cast<std::size_t>(top)]};
            dtMeshTile const* tile = nullptr;
            dtPoly const* poly = nullptr;
            m.nav->getTileAndPolyByRefUnsafe(row[0], &tile, &poly);
            int const details = tile->header->detailMeshCount;
            double const slope = 18.0 * std::sqrt(1.25) + 8.0;
            for (bool detail : {true, false})
            {
                tile->header->detailMeshCount = detail ? details : 0;
                Acore::NavHeights::PieceHeights const h = Acore::NavHeights::Piece(*m.nav, a.pos, b.pos, row, 2);
                bool atEdge = false;
                for (auto const& cut : h.cuts)
                    atEdge =
                        atEdge || (std::fabs(cut.first - 18.0 / 26.0) <= 1e-6 && std::fabs(cut.second - 10.0) <= 1e-4);
                Check(details > 0 && std::fabs(h.mapYards - 26.0) <= 1e-6 && std::fabs(h.slopeYards - slope) <= 1e-4 &&
                          h.gapYards <= 1e-6 && atEdge && std::fabs(h.cuts.front().second - 1.0) <= 1e-4 &&
                          std::fabs(h.cuts.back().second - 10.0) <= 1e-4,
                      std::string("heights, ") + (detail ? "with" : "without") + " a detail mesh: slope " +
                          Num(h.slopeYards) + " yd (wanted " + Num(slope) + "), " + std::to_string(h.cuts.size()) +
                          " cuts");
            }
            tile->header->detailMeshCount = details;
        }
    }

    // ----- a piece along a polygon's border (pathing PA115d2). A way's turns are the mesh's corners, so a piece
    // between two of them lies on the border of the polygon's outer triangles, or beside it by the floats' error and
    // the search's slack. The border's own vertices are cut points all the same: here a ridge of h 5 in the middle of
    // the edge z = 0, with the piece on the edge, 0.01 yd inside it and 0.01 yd outside it
    //
    //   z=10 +---------+
    //        |         |
    //   z=0  +----^----+     ^ = (10, 0) at h 5; the corners at h 0
    //       x=0   10   20
    {
        MeshPlan plan("heights on a border", 512, 0.0f, 0.0f, 0.0f);
        int const floor = plan.Poly({{20, 10, 0}, {20, 0, 0}, {10, 0, 5}, {0, 0, 0}, {0, 10, 0}});
        std::unique_ptr<BuiltMesh> const built = plan.Build();
        Check(built != nullptr, "heights on a border: built");
        if (built)
        {
            BuiltMesh const& m = *built;
            dtPolyRef const row[1] = {m.polys[static_cast<std::size_t>(floor)]};
            dtMeshTile const* tile = nullptr;
            dtPoly const* poly = nullptr;
            m.nav->getTileAndPolyByRefUnsafe(row[0], &tile, &poly);
            int const details = tile->header->detailMeshCount;
            for (float beside : {0.0f, 0.01f, -0.01f})
            {
                for (bool detail : {true, false})
                {
                    tile->header->detailMeshCount = detail ? details : 0;
                    Place const a = At(m, floor, 2, beside, 1.0f);
                    Place const b = At(m, floor, 18, beside, 1.0f);
                    Acore::NavHeights::PieceHeights const h = Acore::NavHeights::Piece(*m.nav, a.pos, b.pos, row, 1);
                    bool ridge = false;
                    for (auto const& cut : h.cuts)
                        ridge = ridge || (std::fabs(cut.first - 0.5) <= 0.01 && std::fabs(cut.second - 5.0) <= 0.05);
                    Check(details > 0 && ridge && h.gapYards <= 1e-6 && std::fabs(h.maxOff - 4.0) <= 0.05,
                          std::string("heights on a border, ") + Num(beside) + " yd inside it, " +
                              (detail ? "with" : "without") + " a detail mesh: the ridge is " +
                              (ridge ? "a cut point" : "no cut point") + ", the ground at most " + Num(h.maxOff) +
                              " yd off the line (wanted 4), " + std::to_string(h.cuts.size()) + " cuts");
                }
            }
            tile->header->detailMeshCount = details;
        }
    }

    // ----- indices above 16 bits: Detour's tables and the search on a tile of 68,121 vertices and 67,590 polygons
    {
        LargeMesh const large = MakeLarge();
        Check(large.mesh != nullptr, "large indices: built");
        if (large.mesh)
        {
            BuiltMesh const& m = *large.mesh;
            auto const r = [&m](int poly) { return m.polys[static_cast<std::size_t>(poly)]; };
            auto const g = [&large, &r](int c, int row) { return r(large.grid[c][row]); };
            dtMeshTile const* tile = nullptr;
            PolyOf(*m.nav, g(0, 0), &tile);
            dtPolyRef const conA = m.cons[static_cast<std::size_t>(large.conA)];
            dtPolyRef const conB = m.cons[static_cast<std::size_t>(large.conB)];
            std::cout << "corner-path: large indices: " << (tile ? tile->header->vertCount : 0) << " vertices, "
                      << (tile ? tile->header->polyCount : 0) << " polygons in the west tile\n";
            Check(tile && tile->header->vertCount == 261 * 261 + 2 && tile->header->polyCount == 67590 + 1 &&
                      tile->header->offMeshConCount == 1,
                  "large indices: the west tile holds every vertex, polygon and connection");
            Check(Linked(m, g(200, 5), g(200, 6)) && Linked(m, g(200, 6), g(200, 5)) &&
                      Linked(m, g(258, 259), g(259, 259)) && Linked(m, g(259, 259), g(258, 259)),
                  "large indices: polygons above 32,766 and 65,535 are linked inside the tile");
            Check(Linked(m, g(259, 200), r(large.east[200])) && Linked(m, r(large.east[200]), g(259, 200)) &&
                      Linked(m, g(259, 0), r(large.east[0])) && Linked(m, r(large.east[259]), g(259, 259)),
                  "large indices: the last column is linked over the border, both ways");
            bool fromA = false;
            bool toB = false;
            bool backB = false;
            for (int c : {256, 257, 258})
                for (int row : {99, 100, 199, 200})
                {
                    fromA = fromA || Linked(m, g(c, row), conA);
                    toB = toB || Linked(m, conB, g(c, row));
                    backB = backB || Linked(m, g(c, row), conB);
                }
            Check(fromA && Linked(m, conA, r(large.islandA)),
                  "large indices: connection a leads from its square to island a");
            Check(toB && backB && Linked(m, r(large.islandB), conB) && Linked(m, conB, r(large.islandB)),
                  "large indices: connection b joins island b and its square, both ways");

            Settings settings;
            settings.filter = &FilterOf(FilterKind::BOTS);
            auto const ask = [&](std::string const& what, Place const& from, Place const& to, double cost,
                                 std::vector<XZ> const& through, std::uint64_t most)
            {
                // bounded as the fields are: a 16-bit leftover that misroutes a link ends in LIMIT, not in a search of
                // the whole tile's states (gigabytes)
                settings.maxNodes = static_cast<std::size_t>(most + most / 2);
                Answer const a = FindPath(*m.nav, settings, from, to);
                std::string told = std::string(Name(a.status)) + ", cost " + Num(a.cost) + " (" + Num(cost) + "), " +
                                   std::to_string(a.counters.nodesMade) + " nodes (at most " + std::to_string(most) +
                                   "), " + std::to_string(a.points.size()) + " points:";
                for (PathPoint const& p : a.points)
                    told += " (" + Num(p.pos[0]) + ", " + Num(p.pos[2]) + ")";
                bool passes = true;
                for (XZ const& want : through)
                {
                    bool any = false;
                    for (PathPoint const& p : a.points)
                        any = any || Dist(m.MapOf(p.pos), want) < 1e-3;
                    passes = passes && any;
                }
                std::cout << "corner-path: large indices, " << what << ": " << told << "\n";
                Check(a.status == Status::FOUND && std::fabs(a.cost - cost) <= 0.01 && passes &&
                          a.counters.nodesMade <= most,
                      "large indices, " + what + ": " + told);
            };
            ask("round the wall into the east tile", At(m, large.grid[48][100], 300.5f, 100.5f),
                At(m, large.east[100], 513.0f, 100.5f), std::hypot(206.5, 4.5) + 1.0 + std::hypot(5.0, 4.5),
                {{507.0, 105.0}, {508.0, 105.0}}, 300000);
            ask("over connection a", At(m, large.grid[258][100], 510.25f, 100.25f),
                At(m, large.islandA, 602.5f, 102.5f),
                std::hypot(0.25, 0.25) + std::hypot(92.0, 2.0) + std::hypot(0.5, 0.5), {{510.0, 100.0}, {602.0, 102.0}},
                75);
            ask("over connection b, backwards", At(m, large.grid[256][199], 508.5f, 199.5f),
                At(m, large.islandB, 702.5f, 102.5f),
                std::hypot(0.5, 0.5) + std::hypot(193.0, 98.0) + std::hypot(0.5, 0.5), {{509.0, 200.0}, {702.0, 102.0}},
                175);

            // what the pieces' table costs where a map is loaded: the best of several builds
            double best = std::numeric_limits<double>::infinity();
            Pieces pieces;
            for (int i = 0; i < 30; ++i)
            {
                auto const from = std::chrono::steady_clock::now();
                pieces = BuildPieces(*m.nav, *settings.filter);
                std::chrono::duration<double, std::milli> const took = std::chrono::steady_clock::now() - from;
                best = std::min(best, took.count());
            }
            std::cout << "corner-path: large indices: the pieces of " << pieces.PolygonCount() << " floor polygons in "
                      << Num(best) << " ms, " << pieces.Bytes() << " bytes\n";
        }
    }

    std::cout << "corner-path: harness: " << passed << " passed, " << failed
              << " failed (the meshes as Detour built them, the judge on answers written by hand, the reference "
                 "answer)\n";

    // ----- places (NearestPlace, pathing PA155): two floors 1 yd apart, both within the climb of a point between
    // them. Detour ranks the two alike and takes the one it meets first, the same for both points; the place takes
    // the floor nearer in height. The upper floor ends at x = 10 over the lower: a point a twentieth of a yard past
    // its edge (within the cell) is under it as well. A ledge 2 yd over a floor (beyond the climb) begins 2 yd past the
    // floor's end: a point on the floor's height a twentieth of a yard short of the ledge takes the floor 1.95 yd off,
    // not the ledge whose edge only is within the cell (a bot beside a ledge, PA155).
    {
        MeshPlan plan("places", 64, 2000.0f, 0.0f, 3000.0f);
        int const low = plan.Rect(0, 0, 20, 10, 0);
        int const high = plan.Rect(0, 0, 10, 10, 1);
        int const beside = plan.Rect(0, 20, 10, 30, 0);
        plan.Rect(12, 20, 20, 30, 2);
        std::unique_ptr<BuiltMesh> const built = plan.Build();
        std::unique_ptr<dtNavMeshQuery, decltype(&dtFreeNavMeshQuery)> query(dtAllocNavMeshQuery(),
                                                                             dtFreeNavMeshQuery);
        bool const ready = built && query && dtStatusSucceed(query->init(built->nav, 64));
        Check(ready, "places: the mesh is built");
        if (ready)
        {
            dtQueryFilter const& filter = FilterOf(FilterKind::BOTS);
            float const extents[3] = {3.0f, 5.0f, 3.0f};
            dtPolyRef detour[2] = {0, 0};
            int i = 0;
            for (auto const& [h, want] : {std::pair{0.3f, low}, std::pair{0.7f, high}})
            {
                float const point[3] = {built->origin[0] + 5.0f, built->origin[1] + h, built->origin[2] + 5.0f};
                float onPoly[3];
                dtPolyRef const ref = NearestPlace(*query, point, extents, filter, onPoly);
                Check(ref == built->polys[static_cast<std::size_t>(want)] && std::fabs(onPoly[1] - point[1]) < 0.5f,
                      "places: a point " + Num(h) + " yd over the lower floor takes the " +
                          (want == low ? "lower" : "upper") + " one");
                query->findNearestPoly(point, extents, &filter, &detour[i++], onPoly);
            }
            Check(detour[0] == detour[1], "places: Detour takes one floor for both points (the case tells the rules "
                                          "apart)");
            float const edge[3] = {built->origin[0] + 10.05f, built->origin[1] + 0.7f, built->origin[2] + 5.0f};
            float onPoly[3];
            Check(NearestPlace(*query, edge, extents, filter, onPoly) == built->polys[static_cast<std::size_t>(high)],
                  "places: a point 0.05 yd past the upper floor's edge, 0.3 yd under it, takes the upper floor");
            float const ledge[3] = {built->origin[0] + 11.95f, built->origin[1], built->origin[2] + 25.0f};
            Check(NearestPlace(*query, ledge, extents, filter, onPoly) ==
                      built->polys[static_cast<std::size_t>(beside)],
                  "places: a point on the floor's height 0.05 yd short of a ledge 2 yd over it takes the floor");
        }
    }

    // ----- moving floors (FloorAt, pathing PA.42 item 4): a floor of 5 x 4 cells far from the map's origin, in which
    // cells (1, 1) and (1, 3) are the two tops of a pair of kind A and cell (3, 1) a top of kind B, each linked to the
    // floor round it both ways, as the Ring of Valor's pillars at rest. Row 1 (z 10..14) runs from the west cell
    // through top A, ground and top B to the east cell. While every kind rests the way along it is straight; with A
    // away a start on the floor walks round A's tops, and a start on a top of A (8 yd up: raised) walks that top alone.
    {
        constexpr unsigned short TOP_A = 0x20;
        constexpr unsigned short TOP_B = 0x40;
        constexpr unsigned short KINDS = GROUND | TOP_A | TOP_B;
        constexpr float REACH = 50.0f;
        MeshPlan plan("moving floors", 64, 1000.0f, 20.0f, -3000.0f);
        std::vector<int> const xs = {0, 10, 14, 24, 28, 40};
        std::vector<int> const zs = {0, 10, 14, 24, 28};
        std::vector<std::vector<int>> cells(xs.size() - 1, std::vector<int>(zs.size() - 1, -1));
        for (std::size_t c = 0; c + 1 < xs.size(); ++c)
            for (std::size_t r = 0; r + 1 < zs.size(); ++r)
            {
                unsigned char const area = c == 1 && (r == 1 || r == 3) ? TOP_A : c == 3 && r == 1 ? TOP_B : GROUND;
                cells[c][r] = plan.Rect(xs[c], zs[r], xs[c + 1], zs[r + 1], 0, area);
            }
        std::unique_ptr<BuiltMesh> const built = plan.Build();
        std::unique_ptr<dtNavMeshQuery, decltype(&dtFreeNavMeshQuery)> query(dtAllocNavMeshQuery(),
                                                                             dtFreeNavMeshQuery);
        bool const ready = built && query && dtStatusSucceed(query->init(built->nav, 64));
        Check(ready, "moving floors: the mesh is built");
        if (ready)
        {
            dtNavMesh const& nav = *built->nav;
            Floors const floors(nav, GROUND | MAGMA | SLIME | WATER | STEEP | TOP_A | TOP_B);
            auto const poly = [&built, &cells](std::size_t c, std::size_t r)
            { return built->polys[static_cast<std::size_t>(cells[c][r])]; };
            auto const at = [&built](float x, float z, float h)
            {
                return std::array<float, 3>{built->origin[0] + x, built->origin[1] + h, built->origin[2] + z};
            };
            auto const ask = [&nav, &floors](unsigned short kinds, Place const& from, Place const& to)
            {
                dtQueryFilter filter;
                floors.SetFlags(kinds, filter);
                Settings settings;
                settings.filter = &filter;
                settings.maxNodes = 100000;
                return FindPath(nav, settings, from, to, &floors.Of(kinds), nullptr);
            };
            auto const crosses = [](Answer const& answer, dtPolyRef ref)
            { return std::find(answer.polys.begin(), answer.polys.end(), ref) != answer.polys.end(); };
            Place const west = At(*built, cells[0][1], 5, 12);
            Place const east = At(*built, cells[4][1], 35, 12);
            std::array<float, 3> const westPoint = at(5, 12, 0);

            // every kind at rest: one piece, and the way runs straight over both tops
            Answer const rest = ask(KINDS, west, east);
            Check(floors.Of(KINDS).Same(west.ref, east.ref) && floors.Of(KINDS).Same(poly(1, 1), poly(1, 3)) &&
                      rest.status == Status::FOUND && std::fabs(rest.mapLength - 30.0) < 1e-3 &&
                      crosses(rest, poly(1, 1)) && crosses(rest, poly(3, 1)),
                  "moving floors: every kind at rest, the way runs straight across both tops (" +
                      Num(rest.mapLength) + " yd)");

            // A away, a start on the floor: A's tops are walls, the way goes round them and still crosses B
            MovedFloor const off = FloorAt(*query, westPoint.data(), KINDS, TOP_A, REACH);
            Answer const round = ask(off.kinds, west, east);
            Check(off.kinds == (GROUND | TOP_B) && !off.top && floors.Of(off.kinds).Same(west.ref, east.ref) &&
                      !floors.Of(off.kinds).Same(west.ref, poly(1, 1)) && round.status == Status::FOUND &&
                      round.mapLength > 30.01 && !crosses(round, poly(1, 1)) && crosses(round, poly(3, 1)),
                  "moving floors: A away, a start on the floor walks round A's tops (" + Num(round.mapLength) +
                      " yd) and over B");

            // A away, a start on a top of A 8 yd up: it walks that top alone; a goal on the top is reached, the floor
            // has no place for it, and the pair's other top is apart
            std::array<float, 3> const raised = at(12, 12, 8);
            MovedFloor const top = FloorAt(*query, raised.data(), KINDS, TOP_A, REACH);
            Place onTop;
            onTop.ref = top.top;
            std::copy(top.onTop, top.onTop + 3, onTop.pos);
            std::array<float, 3> const sameTop = at(11, 13, 8);
            std::array<float, 3> const otherTop = at(12, 26, 8);
            MovedFloor const goal = FloorAt(*query, sameTop.data(), TOP_A, TOP_A, REACH);
            MovedFloor const floorGoal = FloorAt(*query, westPoint.data(), TOP_A, TOP_A, REACH);
            MovedFloor const otherGoal = FloorAt(*query, otherTop.data(), TOP_A, TOP_A, REACH);
            Place goalPlace;
            goalPlace.ref = goal.top;
            std::copy(goal.onTop, goal.onTop + 3, goalPlace.pos);
            Place otherPlace;
            otherPlace.ref = otherGoal.top;
            std::copy(otherGoal.onTop, otherGoal.onTop + 3, otherPlace.pos);
            Check(top.kinds == TOP_A && top.top == poly(1, 1) && std::fabs(top.onTop[1] - built->origin[1]) < 0.01f,
                  "moving floors: a start 8 yd over a top of A walks A alone, from the top's resting place");
            Answer const onIsland = ask(top.kinds, onTop, goalPlace);
            Answer const across = ask(top.kinds, onTop, otherPlace);
            Check(goal.top == poly(1, 1) && onIsland.status == Status::FOUND, "moving floors: on the top, a goal on "
                                                                              "it is reached");
            Check(!floorGoal.top && otherGoal.top == poly(1, 3) && floors.Of(TOP_A).Apart(poly(1, 1), poly(1, 3)) &&
                      across.status == Status::NO_CONNECTION,
                  "moving floors: on the top, the floor is no goal and the pair's other top has no way");

            // where a point stands: within a cell of a top's edge (on it), half a yard off it on the floor (not), the
            // top at rest height (on it: the pillar has just left), beyond the reach (not); B resting is floor; a kind
            // away that the unit's floor does not hold changes nothing
            Check(FloorAt(*query, at(9.8f, 12, 8).data(), KINDS, TOP_A, REACH).top == poly(1, 1) &&
                      FloorAt(*query, at(9.5f, 12, 0).data(), KINDS, TOP_A, REACH).kinds == (GROUND | TOP_B) &&
                      FloorAt(*query, at(12, 12, 0).data(), KINDS, TOP_A, REACH).top == poly(1, 1) &&
                      !FloorAt(*query, at(12, 12, 60).data(), KINDS, TOP_A, REACH).top,
                  "moving floors: a point within a cell of a top stands on it, half a yard off it or beyond the "
                  "reach does not");
            MovedFloor const onB = FloorAt(*query, at(26, 12, 0).data(), KINDS, TOP_A, REACH);
            MovedFloor const none = FloorAt(*query, at(12, 12, 8).data(), GROUND, TOP_A, REACH);
            Check(onB.kinds == (GROUND | TOP_B) && !onB.top && none.kinds == GROUND && !none.top,
                  "moving floors: a resting top is floor, and a kind the unit does not walk changes nothing");
        }
    }

    // ----- walls (Walls, pathing-instances PI4), on the pond (two ways round it) and the magma field. From (10, 22)
    // to (50, 22) the way over the pond's north side is 45.61 yd, over its south side 51.24, through the water 80.
    {
        BuiltMesh const& field = *pond.mesh;
        auto const cell = [&field, &pond](int c, int r, float x, float z)
        { return At(field, pond.cell[static_cast<std::size_t>(c)][static_cast<std::size_t>(r)], x, z); };
        Place const west = cell(0, 1, 10, 22);
        Place const east = cell(3, 1, 50, 22);
        double const north = 2.0 * std::hypot(10.0, 8.0) + 20.0;
        double const south = 2.0 * std::hypot(10.0, 12.0) + 20.0;
        Settings settings;
        settings.filter = &FilterOf(FilterKind::BOTS);
        // a box on the plan
        auto const box = [](BuiltMesh const& mesh, double x0, double z0, double x1, double z1)
        {
            Walls walls;
            walls.wall = [&mesh, x0, z0, x1, z1](float const* centre)
            {
                XZ const at = mesh.MapOf(centre);
                return at.x > x0 && at.x < x1 && at.z > z0 && at.z < z1;
            };
            return walls;
        };
        auto const judge = [](std::string const& name, Answer const& a, Status want, double cost, bool ignored)
        {
            Check(a.status == want && a.ignoredWalls == ignored && std::fabs(a.cost - cost) <= 0.01,
                  "walls/" + name + ": " + Name(a.status) + " " + Num(a.cost) + (a.ignoredWalls ? ", ignored" : "") +
                      "; wants " + Name(want) + " " + Num(cost) + (ignored ? ", ignored" : ""));
        };
        Region round;
        std::copy(east.pos, east.pos + 3, round.centre);
        round.greatest = 2.0;
        round.below = round.above = 2.0;
        struct WallCase
        {
            char const* name;
            Walls walls;
            double cost;
            bool ignored;
        };
        std::vector<WallCase> const cases = {
            {"none", Walls(), north, false},
            {"the north side, gone round", box(field, 0, 30, 60, 40), south, false},
            {"both sides, through the water", box(field, 20, -1, 40, 10), north, false},
            {"all between, the only way by the second ask", box(field, 20, 0, 40, 40), north, true},
            {"the start inside", box(field, 0, 10, 20, 30), north, true},
            {"the end inside", box(field, 40, 10, 60, 30), north, true},
            {"everything", box(field, 0, 0, 60, 40), north, true},
        };
        Pieces const joined = BuildPieces(*field.nav, *settings.filter);
        for (WallCase const& c : cases)
            for (Pieces const* pieces : {static_cast<Pieces const*>(nullptr), &joined})
            {
                std::string const name = std::string(c.name) + (pieces ? ", with the pieces" : "");
                judge(name, FindPath(*field.nav, settings, c.walls, west, east, pieces), Status::FOUND, c.cost,
                      c.ignored);
                // the region's end is 2 yd before the goal; one in a walled polygon has no end round the walls
                judge(name + ", a region", FindRegion(*field.nav, settings, c.walls, west, round, pieces),
                      Status::FOUND, c.cost - 2.0, c.ignored);
            }
        {
            // a steep start (Settings::startFilter) inside a wall is walled like any other
            BuiltMesh const& m = *magma.mesh;
            dtQueryFilter const steep = MakeFilter(GROUND | WATER | STEEP, MAGMA | SLIME);
            Settings from = settings;
            from.startFilter = &steep;
            Place const start = At(m, magma.steep, 34, 10);
            Place const goal = At(m, magma.fel, 50, 10);
            judge("a steep start", FindPath(*m.nav, from, box(m, 25, 20, 35, 30), start, goal), Status::FOUND, 16.0,
                  false);
            judge("a steep start inside", FindPath(*m.nav, from, box(m, 30, 0, 35, 20), start, goal), Status::FOUND,
                  16.0, true);
        }
        {
            // a search that gives up is not asked again
            Settings few = settings;
            few.maxNodes = 1;
            Answer const a = FindPath(*field.nav, few, box(field, 0, 30, 60, 40), west, east);
            Check(a.status == Status::LIMIT && !a.ignoredWalls && a.counters.nodesMade <= 2,
                  "walls/the node limit: " + std::string(Name(a.status)) + ", " + std::to_string(a.counters.nodesMade) +
                      " nodes");
        }
        {
            // the pieces' answer knows no walls: a walled field stays one piece, and what is apart costs no search
            BuiltMesh const& m = *magma.mesh;
            Pieces const pieces = BuildPieces(*m.nav, *settings.filter);
            Walls const between = box(m, 25, 20, 35, 30);
            Place const start = At(m, magma.fwl, 5, 5);
            Place const land = At(m, magma.j1, 70, 5);
            Answer const over = FindPath(*m.nav, settings, between, start, At(m, magma.fel, 50, 5), &pieces);
            Check(over.status == Status::FOUND && over.ignoredWalls && pieces.Same(start.ref, over.polys.back()),
                  "walls/the field's only way: the pieces hold its two halves joined, and the second ask finds it");
            Answer const apart = FindPath(*m.nav, settings, between, start, land, &pieces);
            Check(apart.status == Status::NO_CONNECTION && !apart.ignoredWalls && !apart.counters.nodesMade &&
                      pieces.Apart(start.ref, land.ref),
                  "walls/land that no way joins: no connection, from the pieces alone");

            // a region apart from the start, whose nearest point lies behind the wall: the nearest point before it
            Region isle;
            std::copy(m.origin, m.origin + 3, isle.centre);
            isle.centre[0] += 95.0f;
            isle.centre[2] += 5.0f;
            isle.greatest = 2.0;
            isle.below = isle.above = 2.0;
            for (Pieces const* handed : {static_cast<Pieces const*>(nullptr), &pieces})
            {
                Answer const a = FindRegion(*m.nav, settings, between, start, isle, handed);
                XZ const end = a.points.empty() ? XZ{0.0, 0.0} : m.MapOf(a.points.back().pos);
                Check(a.status == Status::SHORT && !a.ignoredWalls && Dist(end, {25.0, 5.0}) <= 0.01,
                      std::string("walls/a region apart: short before the wall") + (handed ? ", with the pieces" : "") +
                          ": " + Name(a.status) + ", end (" + Num(end.x) + ", " + Num(end.z) + ")");
            }
        }
    }

    // ----- regions (FindRegion, pathing PA.40): a walk ends anywhere in a region round its target, found by the
    // search. A field of 40 x 40 yd in cells of 10 yd, far from the map's origin: cell (2, 2) is a block (a counter:
    // its middle is off the mesh), (1, 1) a pond, and over (0, 3) lies a deck at h = 6, reached by a ramp in place of
    // (1, 3) that rises from the ground at x = 20 to the deck at x = 10. An island of 4 yd at x = 60 is joined to
    // nothing. Each case is asked with the pieces and without, and held against the reference's best over a dense
    // sampling of the region as well as against its answer by hand.
    {
        MeshPlan plan("region", 64, 1000.0f, 0.0f, 3000.0f);
        int cell[4][4];
        for (int c = 0; c < 4; ++c)
            for (int r = 0; r < 4; ++r)
                cell[c][r] = (c == 2 && r == 2) || (c == 1 && r == 3)
                                 ? -1
                                 : plan.Rect(c * 10, r * 10, c * 10 + 10, r * 10 + 10, 0,
                                             c == 1 && r == 1 ? WATER : GROUND);
        plan.Poly({{10, 30, 6}, {10, 40, 6}, {20, 40, 0}, {20, 30, 0}});
        int const deck = plan.Rect(0, 30, 10, 40, 6);
        int const isle = plan.Rect(60, 0, 64, 4);
        std::unique_ptr<BuiltMesh> const built = plan.Build();
        Check(built != nullptr, "regions: the mesh is built");
        if (built)
        {
            BuiltMesh const& mesh = *built;
            Reference reference(mesh, FilterKind::BOTS);
            auto const around = [&mesh](float x, float z, float h, double least, double greatest)
            {
                Region region;
                region.centre[0] = mesh.origin[0] + x;
                region.centre[1] = mesh.origin[1] + h;
                region.centre[2] = mesh.origin[2] + z;
                region.least = least;
                region.greatest = greatest;
                region.below = 2.0;
                region.above = 2.0;
                return region;
            };
            auto const occupant = [&mesh](float x, float z, double apart)
            {
                Region::Occupant one;
                one.pos[0] = mesh.origin[0] + x;
                one.pos[1] = mesh.origin[1];
                one.pos[2] = mesh.origin[2] + z;
                one.apart = apart;
                return one;
            };
            struct RegionCase
            {
                std::string name;
                Place start;
                Region region;
                Status want;
                double cost;  // by hand; below 0: the reference's alone
                double endX;  // the end by hand (plan x, z); NAN: not judged
                double endZ;
                WaterRule rule = WaterRule::FLAT;
                dtPolyRef endPoly = 0;  // 0: not judged
            };
            double const nan = std::numeric_limits<double>::quiet_NaN();
            Place const sw = At(mesh, cell[0][0], 5, 5);
            Place const west = At(mesh, cell[0][2], 5, 25);
            Place const north = At(mesh, cell[1][2], 15, 25);
            // an occupant at the counter's foot: the end moves to where the occupant's circle meets the rim
            double const meetX = 25.0 - (36.0 - 2.25 + 25.0) / 10.0;
            double const meetZ = std::sqrt(36.0 - (25.0 - meetX) * (25.0 - meetX));
            Region counter = around(25, 25, 1, 0, 6);
            Region pushed = counter;
            pushed.occupants = {occupant(20, 25, 1.5)};
            Region crowded = counter;
            crowded.occupants = {occupant(20, 25, 1.5), occupant(19.125f, 26.25f, 1.0), occupant(19, 23, 1.0)};
            Region band = around(35, 5, 20, 0, 3);
            // one occupant fills the whole region: the reachable point nearest the centre is the centre
            Region taken = around(35, 5, 1, 0, 3);
            taken.occupants = {occupant(35, 5, 4.0)};
            // two floors in the band (pathing PA155): a target on the deck, the floor under it the shorter walk; the
            // height price takes the deck's end, without it the floor under wins
            Region stacked = around(5, 35, 6.0f, 0, 2);
            stacked.below = 7.0;
            Region stackedPriced = stacked;
            stackedPriced.heightPrice = 20.0;
            // a target raised over its only floor (an auctioneer behind a raised counter): the end it has without the
            // price ("open floor"), dearer by the price times the height
            Region raised = around(35, 5, 2.5f, 0, 3);
            raised.below = 3.0;
            raised.heightPrice = 20.0;
            std::vector<RegionCase> regionCases = {
                {"open floor", sw, around(35, 5, 1, 0, 3), Status::FOUND, 27.0, 32.0, 5.0},
                {"a ring", sw, around(35, 14, 1, 4, 4), Status::FOUND, std::sqrt(981.0) - 4.0, nan, nan},
                {"the start inside", sw, around(6, 5, 1, 0, 3), Status::FOUND, 0.0, 5.0, 5.0},
                {"behind a counter", west, counter, Status::FOUND, 14.0, 19.0, 25.0},
                {"an occupant at the counter", west, pushed, Status::FOUND,
                 std::hypot(meetX - 5.0, meetZ), meetX, nan},
                {"three occupants at the counter", west, crowded, Status::FOUND, -1.0, nan, nan},
                {"the floor under the deck", sw, around(5, 35, 0.5f, 0, 2), Status::FOUND, 28.0, 5.0, 33.0,
                 WaterRule::FLAT, mesh.polys[static_cast<std::size_t>(cell[0][3])]},
                {"the deck", sw, around(5, 35, 6.5f, 0, 2), Status::FOUND, -1.0, nan, nan, WaterRule::FLAT,
                 mesh.polys[static_cast<std::size_t>(deck)]},
                {"an island", sw, around(62, 2, 0, 0, 1), Status::SHORT, std::hypot(35.0, 3.0), 40.0, 2.0},
                {"no floor in the band", sw, band, Status::SHORT, 30.0, 35.0, 5.0},
                {"every point taken", sw, taken, Status::SHORT, 30.0, 35.0, 5.0},
                {"two floors in the band", sw, stacked, Status::FOUND, 28.0, 5.0, 33.0, WaterRule::FLAT,
                 mesh.polys[static_cast<std::size_t>(cell[0][3])]},
                {"two floors in the band, priced by height", sw, stackedPriced, Status::FOUND, -1.0, nan, nan,
                 WaterRule::FLAT, mesh.polys[static_cast<std::size_t>(deck)]},
                {"a raised target, priced by height", sw, raised, Status::FOUND, -1.0, 32.0, 5.0},
            };
            for (WaterRule rule : {WaterRule::FLAT, WaterRule::AT_MOST, WaterRule::HALVING, WaterRule::GOAL_FREE})
            {
                std::string const under = std::string(" under ") + Name(rule);
                regionCases.push_back({"water in the way" + under, north, around(15, 5, 0, 0, 3), Status::FOUND,
                                       std::sqrt(50.0) + 10.0 + std::sqrt(50.0) - 3.0, nan, nan, rule});
                regionCases.push_back({"the region in water" + under, north, around(15, 15, 0, 0, 2), Status::FOUND,
                                       rule == WaterRule::GOAL_FREE ? 8.0 : 48.0, 15.0, 17.0, rule});
            }
            for (RegionCase const& c : regionCases)
                for (bool withPieces : {false, true})
                {
                    RegionQuestion q;
                    q.name = "regions/" + c.name + (withPieces ? ", with the pieces" : "");
                    q.mesh = &mesh;
                    q.start = c.start;
                    q.region = c.region;
                    q.rule = c.rule;
                    q.pieces = withPieces;
                    Answer const a = AskRegion(q);
                    std::string why = JudgeRegion(q, reference, a);
                    XZ const end = a.points.empty() ? XZ{0.0, 0.0} : XZ{a.points.back().pos[0], a.points.back().pos[2]};
                    std::string const told = std::string(Name(a.status)) + ", cost " + Num(a.cost) + ", end (" +
                                             Num(end.x - mesh.origin[0]) + ", " + Num(end.z - mesh.origin[2]) + ")";
                    if (why.empty() && a.status != c.want)
                        why = "wants " + std::string(Name(c.want));
                    if (why.empty() && c.cost >= 0.0 && std::fabs(a.cost - c.cost) > 0.01)
                        why = "wants the cost " + Num(c.cost);
                    if (why.empty() && !std::isnan(c.endX) && std::fabs(end.x - mesh.origin[0] - c.endX) > 0.01)
                        why = "wants the end at x " + Num(c.endX);
                    if (why.empty() && !std::isnan(c.endZ) && std::fabs(end.z - mesh.origin[2] - c.endZ) > 0.01)
                        why = "wants the end at z " + Num(c.endZ);
                    if (why.empty() && c.endPoly && a.polys.back() != c.endPoly)
                        why = "ends on another floor";
                    if (why.empty() && c.name == "the start inside" && (a.points.size() != 2 || a.mapLength > 1e-6))
                        why = "wants the start, at no length";
                    Check(why.empty(), q.name + ": " + told + (why.empty() ? "" : ": " + why));
                }
            {
                // with the pieces a region the occupants fill is not searched (Search::RegionApart): the answer is the
                // way to the nearest point alone; without them the search runs dry
                RegionQuestion q;
                q.mesh = &mesh;
                q.start = sw;
                q.region = taken;
                Answer const searched = AskRegion(q);
                q.pieces = true;
                Answer const looked = AskRegion(q);
                Check(looked.status == Status::SHORT && looked.counters.nodesMade < searched.counters.nodesMade,
                      "regions/every point taken: with the pieces " + std::to_string(looked.counters.nodesMade) +
                          " nodes, without " + std::to_string(searched.counters.nodesMade));
            }
            {
                // listed ends (Region::points, pathing PA.55): only the listed points that lie in the region end the
                // way. "open floor" ends at (32, 5) for 27 yd; listed are (33, 5) for 28 yd, (34, 7) for 29.07 yd
                // and (32, 6.5), cheaper but 3.35 yd from the centre, outside the region
                Region listed = around(35, 5, 1, 0, 3);
                listed.points = {At(mesh, cell[3][0], 33, 5), At(mesh, cell[3][0], 34, 7),
                                 At(mesh, cell[3][0], 32, 6.5f)};
                Region outside = listed;
                outside.points = {At(mesh, cell[3][0], 32, 6.5f)};
                RegionQuestion own;
                own.mesh = &mesh;
                own.start = sw;
                own.region = around(35, 5, 1, 0, 3);
                Answer const exact = AskRegion(own);
                auto const told = [&mesh](Answer const& a)
                {
                    XZ const end = a.points.empty() ? XZ{0.0, 0.0} : mesh.MapOf(a.points.back().pos);
                    return std::string(Name(a.status)) + ", cost " + Num(a.cost) + ", end (" + Num(end.x) + ", " +
                           Num(end.z) + "), " + std::to_string(a.counters.nodesMade) + " nodes";
                };
                auto const endsAt = [&mesh](Answer const& a, double x, double z)
                {
                    return !a.points.empty() && Dist(mesh.MapOf(a.points.back().pos), {x, z}) <= 0.01;
                };
                for (bool withPieces : {false, true})
                {
                    std::string const with = withPieces ? ", with the pieces" : "";
                    RegionQuestion q = own;
                    q.pieces = withPieces;
                    q.region = listed;
                    Answer const a = AskRegion(q);
                    std::string const why = JudgeListed(q, reference, a, exact);
                    if (!withPieces)
                        std::cout << "corner-path: regions/listed ends: " << told(a) << "; the region's own "
                                  << told(exact) << "\n";
                    Check(why.empty() && a.status == Status::FOUND && std::fabs(a.cost - 28.0) <= 0.01 &&
                              endsAt(a, 33, 5),
                          "regions/listed ends: the cheapest listed point of the region, (33, 5) for 28 yd" + with +
                              ": " + told(a) + " (the region's own " + told(exact) + ")" +
                              (why.empty() ? "" : ": " + why));
                    // a price of its own on the nearest: (34, 7) for 29.07 yd is cheaper than 28 + 2; with one of
                    // 1 yd the nearest stays, for 29 yd
                    for (double price : {1.0, 2.0})
                    {
                        q.region.points[0].price = price;
                        Answer const c = AskRegion(q);
                        bool const stays = price < 1.05;
                        Check(c.status == Status::FOUND && (stays ? endsAt(c, 33, 5) : endsAt(c, 34, 7)) &&
                                  std::fabs(c.endPrice - (stays ? price : 0.0)) <= 1e-9 &&
                                  std::fabs(c.cost - (stays ? 29.0 : 29.07)) <= 0.01 &&
                                  std::fabs(c.cost - c.mapLength - c.endPrice) <= 1e-9,
                              "regions/listed ends, the nearest " + Num(price) + " yd dearer" + with + ": " + told(c));
                    }
                    q.region = outside;
                    Answer const b = AskRegion(q);
                    Check(b.status == Status::SHORT && endsAt(b, 35, 5) && JudgeListed(q, reference, b, exact).empty(),
                          "regions/listed ends, none in the region: short, at the centre" + with + ": " + told(b));
                }
                // with the pieces a region whose listed points all lie apart from the start is not searched; without
                // them the search runs dry
                RegionQuestion q = own;
                q.region = around(35, 5, 1, 0, 30);
                q.region.points = {At(mesh, isle, 62, 2)};
                Answer const searched = AskRegion(q);
                q.pieces = true;
                Answer const looked = AskRegion(q);
                Check(searched.status == Status::SHORT && looked.status == Status::SHORT && endsAt(searched, 35, 5) &&
                          endsAt(looked, 35, 5) && looked.counters.nodesMade < searched.counters.nodesMade,
                      "regions/listed ends apart from the start: short at the centre, with the pieces " +
                          told(looked) + ", without " + told(searched));
            }
            {
                // the floor grid (FloorGrid.h): a ring round (5, 35), under the deck and on it
                Query const query = QueryOf(mesh);
                Region both = around(5, 35, 3, 0, 3);
                both.below = 4.0;
                both.above = 4.0;
                int lattice = 0;
                for (int i = -4; i <= 4; ++i)
                    for (int j = -4; j <= 4; ++j)
                        lattice += std::hypot(0.5 + i, 0.5 + j) <= 3.0 ? 1 : 0;
                std::vector<Acore::FloorGrid::Point> got;
                std::vector<Acore::FloorGrid::Point> again;
                Acore::FloorGrid::Grid grid = GridOf(both, 1.0, 0.5, 0.5);
                bool const made = query && Acore::FloorGrid::Points(*query, FilterOf(FilterKind::BOTS), grid, got);
                int heights[2] = {0, 0};
                for (Acore::FloorGrid::Point const& p : got)
                    for (int s = 0; s < 2; ++s)
                        heights[s] += std::fabs(p.pos[1] - mesh.origin[1] - 6.0 * s) <= 1e-3 ? 1 : 0;
                std::string why = made ? JudgeGrid(mesh, FilterKind::BOTS, grid, got) : "refused";
                Check(why.empty() && Size(got) == 2 * lattice && heights[0] == lattice && heights[1] == lattice,
                      "regions/the floor grid under and on the deck: one point per cell and storey, " +
                          std::to_string(got.size()) + " points of " + std::to_string(lattice) + " cells (" +
                          std::to_string(heights[0]) + " under, " + std::to_string(heights[1]) + " on)" +
                          (why.empty() ? "" : ": " + why));
                Check(query && Acore::FloorGrid::Points(*query, FilterOf(FilterKind::BOTS), grid, again) &&
                          SamePoints(got, again),
                      "regions/the floor grid: the same offset gives the same points");
                grid.offset[0] = 0.25;
                Check(query && Acore::FloorGrid::Points(*query, FilterOf(FilterKind::BOTS), grid, again) &&
                          !SamePoints(got, again) && JudgeGrid(mesh, FilterKind::BOTS, grid, again).empty(),
                      "regions/the floor grid: another offset, other points");
                // the band round the floor under the deck takes that floor alone
                Acore::FloorGrid::Grid under = GridOf(around(5, 35, 1, 0, 3), 1.0, 0.5, 0.5);
                bool const low = query && Acore::FloorGrid::Points(*query, FilterOf(FilterKind::BOTS), under, got);
                bool level = true;
                for (Acore::FloorGrid::Point const& p : got)
                    level = level && std::fabs(p.pos[1] - mesh.origin[1]) <= 1e-3;
                Check(low && level && Size(got) == lattice && JudgeGrid(mesh, FilterKind::BOTS, under, got).empty(),
                      "regions/the floor grid in the band of the floor under the deck: that floor alone, " +
                          std::to_string(got.size()) + " points");
                // a step of 0, an offset of a whole step, a ring beyond the most: refused, and nothing given
                bool refused = true;
                for (int bad = 0; bad < 3 && query; ++bad)
                {
                    Acore::FloorGrid::Grid wrong = GridOf(both, 1.0, 0.5, 0.5);
                    if (bad == 0)
                        wrong.step = 0.0;
                    else if (bad == 1)
                        wrong.offset[1] = 1.0;
                    else
                        wrong.greatest = REGION_GREATEST_MOST * 1.01;
                    refused = refused && !Acore::FloorGrid::Points(*query, FilterOf(FilterKind::BOTS), wrong, got) &&
                              got.empty();
                }
                Check(query && refused, "regions/the floor grid: a bad step, offset or ring is refused");
            }
            RegionQuestion bad;
            bad.mesh = &mesh;
            bad.start = sw;
            bad.region = around(35, 5, 0, 3, 2);
            Check(AskRegion(bad).status == Status::BAD_INPUT, "regions/greatest below least: BAD_INPUT");
            bad.region = around(35, 5, 0, 0, REGION_GREATEST_MOST * 1.01);
            Check(AskRegion(bad).status == Status::BAD_INPUT, "regions/greatest above the most: BAD_INPUT");
            bad.region = around(35, 5, 0, 0, REGION_GREATEST_MOST);
            Check(AskRegion(bad).status != Status::BAD_INPUT, "regions/greatest at the most: taken");
            bad.region = around(35, 5, 0, 0, 3);
            bad.region.heightPrice = -1.0;
            Check(AskRegion(bad).status == Status::BAD_INPUT, "regions/a height price below 0: BAD_INPUT");
            bad.region.heightPrice = std::numeric_limits<double>::infinity();
            Check(AskRegion(bad).status == Status::BAD_INPUT, "regions/a height price not finite: BAD_INPUT");
            bad.region.heightPrice = 0.0;
            for (double price :
                 {-1.0, std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN()})
            {
                bad.region.points = {{bad.start, price}};
                Check(AskRegion(bad).status == Status::BAD_INPUT,
                      "regions/a listed point's price of " + Num(price) + ": BAD_INPUT");
            }
            bad.region.points = {{bad.start, 3.0}};
            Check(AskRegion(bad).status != Status::BAD_INPUT, "regions/a listed point's price of 3 is no bad input");
        }
    }

    // A sliver of water (random mesh 4382 of seed 20261129): a triangle of no area on the map lies along the start's
    // polygon's edge, between it and the floor below; the start stands on its corner. The cheapest way to the region
    // goes straight on through that corner and pays the one entry at its dry end (GOAL_FREE); the dry way round the
    // sliver's far end is longer. The windows of both ways stand at the start, one seeing every way on, the other
    // only along the sliver: the second must not close the doorway to the first (Search::Reached, Covers). A second
    // occupant takes the rim's part nearest the start (the front's price did before PA205), so the end stays where the
    // way needs that doorway (with StepKey keyed by the polygon alone it costs 35.3239).
    {
        MeshPlan plan("region sliver", RANDOM_TILE, -1024.0f, 40.0f, -3072.0f);
        plan.Poly({{0, 0, 0}, {0, 16, 0}, {12, 16, 0}, {12, 4, 0}, {12, 0, 0}}, WATER);
        plan.Poly({{0, 16, 0}, {0, 28, 0}, {12, 28, 0}}, WATER);
        plan.Poly({{0, 16, 0}, {12, 28, 0}, {12, 16, 0}});
        plan.Poly({{0, 28, 0}, {0, 32, 0}, {12, 28, 0}});
        plan.Poly({{0, 32, 0}, {12, 32, 0}, {12, 28, 0}}, WATER);
        plan.Poly({{12, 0, 0}, {12, 4, 0}, {20, 4, 0}, {20, 0, 0}});
        plan.Poly({{12, 12, 0}, {20, 12, 0}, {20, 4, 8}, {12, 4, 8}});
        plan.Poly({{12, 12, 0}, {12, 16, 0}, {12, 28, 0}, {20, 28, 0}, {20, 12, 0}});
        plan.Poly({{20, 0, 0}, {20, 4, 0}, {20, 12, 0}, {20, 28, 0}, {32, 28, 0}, {32, 0, 0}});
        int const top = plan.Poly({{20, 28, 0}, {20, 32, 0}, {32, 32, 0}, {32, 31, 0}, {32, 28, 0}, {28, 28, 0}});
        plan.Poly({{32, 28, 0}, {20, 28, 0}, {28, 28, 0}}, WATER);
        plan.Poly({{32, 8, 0}, {32, 22, 0}, {40, 22, 0}, {40, 8, 0}});
        plan.Poly({{32, 22, 0}, {32, 32, 0}, {40, 32, 0}, {40, 22, 0}});
        std::unique_ptr<BuiltMesh> const built = plan.Build();
        Check(built != nullptr, "regions/a sliver of water: the mesh is built");
        if (built)
        {
            BuiltMesh const& mesh = *built;
            Reference reference(mesh, FilterKind::BOTS);
            RegionQuestion q;
            q.name = "regions/a sliver of water at the start";
            q.mesh = &mesh;
            q.start = At(mesh, top, 20, 28);
            q.rule = WaterRule::GOAL_FREE;
            q.penalty = 20.0;
            Region& region = q.region;
            region.centre[0] = mesh.origin[0] + 3.4055f;
            region.centre[1] = mesh.origin[1] - 0.0236f;
            region.centre[2] = mesh.origin[2] + 22.3047f;
            region.least = 2.2143;
            region.greatest = 6.2231;
            region.below = 3.7295;
            region.above = 3.6069;
            Region::Occupant one;
            one.pos[0] = mesh.origin[0] + 6.2796f;
            one.pos[1] = region.centre[1];
            one.pos[2] = mesh.origin[2] + 20.0911f;
            one.apart = 0.9225;
            Region::Occupant two = one;
            two.pos[0] = mesh.origin[0] + 9.0f;
            two.pos[2] = mesh.origin[2] + 24.5f;
            two.apart = 3.0;
            region.occupants = {one, two};
            for (bool withPieces : {false, true})
            {
                q.pieces = withPieces;
                Answer const a = AskRegion(q);
                std::string why = JudgeRegion(q, reference, a);
                // straight through the start's corner to the rim: 12.2478 yd, and the entry paid at the dry end
                if (why.empty() && (a.status != Status::FOUND || std::fabs(a.cost - 32.2478) > 0.01))
                    why = "wants FOUND at the cost 32.2478";
                Check(why.empty(), q.name + (withPieces ? ", with the pieces" : "") + ": " + Name(a.status) +
                                       ", cost " + Num(a.cost) + (why.empty() ? "" : ": " + why));
            }
        }
    }

    // ----- the cases against the search
    int green = 0;
    int red = 0;
    for (Case const& c : cases)
    {
        std::string const why = Judge(c, Ask(c));
        if (why.empty())
            ++green;
        else
        {
            ++red;
            std::cout << "red: " << c.name << ": " << why << "\n";
        }
    }
    // a case of a water rule is red under every other rule: the cases tell the rules apart
    for (Case const& c : cases)
    {
        if (c.rule == WaterRule::FLAT)
            continue;
        for (WaterRule other : {WaterRule::FLAT, WaterRule::AT_MOST, WaterRule::HALVING, WaterRule::GOAL_FREE})
        {
            if (other == c.rule)
                continue;
            Case under = c;
            under.rule = other;
            under.counted = 3;
            if (!Judge(under, Ask(under)).empty())
                ++green;
            else
            {
                ++red;
                std::cout << "red: " << c.name << ": green under " << Name(other) << " too\n";
            }
        }
    }
    std::vector<PiecesCase> const piecesCases = {
        {"pieces/magma for bots",
         magma.mesh.get(),
         FilterKind::BOTS,
         {{magma.fel, magma.j1}, {magma.fwl, magma.isle}, {magma.j2, magma.isle}},
         {{magma.fwl, magma.feu}, {magma.j1, magma.j2}}},
        {"pieces/magma when nothing is left out",
         magma.mesh.get(),
         FilterKind::ALL,
         {{magma.fwl, magma.isle}},
         {{magma.fel, magma.j1}, {magma.magma, magma.slime2}}},
        {"pieces/contacts",
         contacts.mesh.get(),
         FilterKind::BOTS,
         {{contacts.x, contacts.y}, {contacts.p, contacts.sa}},
         {{contacts.p, contacts.q}, {contacts.sa, contacts.sb}}},
        // the jump from up to low leads one way and the ramp leads back; nothing leads out of the pit
        {"pieces/ledge, links that lead one way",
         ledge.mesh.get(),
         FilterKind::BOTS,
         {{ledge.up, ledge.isle}, {ledge.pit, ledge.isle}},
         {{ledge.up, ledge.low}},
         {{ledge.low, ledge.pit}, {ledge.up, ledge.pit}}},
        {"pieces/drops, one after the other",
         drops.mesh.get(),
         FilterKind::BOTS,
         {{drops.top, drops.isle}, {drops.low, drops.isle}},
         {},
         {{drops.top, drops.mid}, {drops.mid, drops.low}, {drops.top, drops.low}}},
        {"pieces/a circle of one-way links",
         circle.mesh.get(),
         FilterKind::BOTS,
         {},
         {{circle.a, circle.b}},
         {{circle.over, circle.a},
          {circle.over, circle.b},
          {circle.over, circle.under},
          {circle.a, circle.under},
          {circle.b, circle.under}}},
    };
    for (PiecesCase const& c : piecesCases)
    {
        std::string const why = JudgePieces(c);
        if (why.empty())
            ++green;
        else
        {
            ++red;
            std::cout << "red: " << c.name << ": " << why << "\n";
        }
    }
    for (std::size_t i = 0; i < lines.faults.size() && i < 10; ++i)
        std::cout << "line: " << lines.faults[i] << "\n";
    std::cout << "corner-path: ways: " << lines.asked << ", answered as a straight line " << lines.answered
              << " (with an entry into water " << lines.entering << ", into another tile " << lines.borders << ")\n";
    Check(lines.faults.empty() && lines.answered && lines.entering && lines.borders,
          "line: " + std::to_string(lines.faults.size()) + " of " + std::to_string(lines.answered) +
              " straight lines are not the search's answer");
    for (std::string const& line : tally.reds)
        std::cout << "red: " << line << "\n";
    std::cout << "corner-path: hand-computed lengths (yd):";
    for (auto const& length : handLengths)
        std::cout << " [" << length.first << "] " << Num(length.second);
    std::cout << "\ncorner-path: the reference's lengths (yd):";
    for (auto const& length : referenceLengths)
        std::cout << " [" << length.first << "] " << Num(length.second);
    std::cout << "\n";
    std::cout << "corner-path: cases: " << green << " green, " << red << " red of " << (green + red) << "\n";
    std::cout << "corner-path: random meshes: seed " << options.seed << ", " << tally.meshes << " meshes, "
              << tally.questions << " questions: " << tally.ways << " with a way, " << tally.noWay << " without, "
              << tally.badInput << " with bad input\n";
    std::cout << "corner-path: random meshes that hold: several tiles " << tally.severalTiles
              << ", a doorway over part of an edge " << tally.partDoorways << ", a doorway ending inside an edge "
              << tally.strangerEnds << ", a link one way " << tally.oneWay << ", a straight vertex " << tally.straight
              << ", water " << tally.wet << ", polygons left out " << tally.leftOut << ", two floors " << tally.floors
              << ", a polygon without area " << tally.flat << ", connections " << tally.connections << "\n";
    std::cout << "corner-path: the reference's ways that: turn " << tally.turning << ", enter water " << tally.entering
              << ", cross a tile border " << tally.overBorders << ", walk a connection " << tally.overConnections
              << "\n";
    std::cout << "corner-path: the coarse second answer (doorways passed at points " << Num(SAMPLE_STEP)
              << " yd apart): on the cases at most " << Num(caseGap) << " yd above the reference's, on "
              << tally.sampled << " random questions at most " << Num(tally.gap) << " yd (a cheaper one is a fault)\n";
    std::cout << "corner-path: random questions: " << tally.green << " green, " << tally.red << " red of "
              << (tally.green + tally.red) << " (one mesh again: --seed " << options.seed << " --mesh K)\n";
    std::cout << "corner-path: the same questions on " << tally.nudgedMeshes
              << " of the meshes built again with one tile a rounding step off its place (of two or more) and their"
                 " straight vertices rounded: "
              << tally.nudgedGreen << " green, " << tally.nudgedRed << " red of "
              << (tally.nudgedGreen + tally.nudgedRed) << "\n";
    std::cout << "corner-path: the questions on " << tally.bentMeshes
              << " long walls that are not quite straight: " << tally.bentGreen << " green, " << tally.bentRed
              << " red of " << (tally.bentGreen + tally.bentRed) << " (the reference's way turns on the bent line on "
              << tally.bentTurning << ")\n";
    // the moved copies' ratchet: a replayed mesh tells its reds as failures; a run of many meshes may have
    // MOVED_REDS_PER_10K per 10,000 of them, rounded down
    int const movedCeiling = options.replay >= 0 ? 0 : MOVED_REDS_PER_10K * tally.meshes / 10000;
    bool const movedOver = tally.nudgedRed > movedCeiling;
    std::cout << "corner-path: moved copies: " << tally.nudgedRed << " failed of "
              << (tally.nudgedGreen + tally.nudgedRed) << " (ceiling " << movedCeiling << ", MOVED_REDS_PER_10K "
              << MOVED_REDS_PER_10K << ": " << (movedOver ? "over it, a failure" : "within it, not a failure") << ")\n";

    static constexpr WaterRule RULES[3] = {WaterRule::AT_MOST, WaterRule::HALVING, WaterRule::GOAL_FREE};
    for (int r = 0; r < 3; ++r)
    {
        if (!(tally.ruleGreen[r] + tally.ruleRed[r]))
            continue;
        std::cout << "corner-path: the random questions again under " << Name(RULES[r]) << ": " << tally.ruleGreen[r]
                  << " green, " << tally.ruleRed[r] << " red of " << (tally.ruleGreen[r] + tally.ruleRed[r])
                  << "; the reference's answer costs less than under the flat rule on " << tally.ruleCheaper[r]
                  << ", is another way on " << tally.ruleOtherWay[r] << ", makes more than one entry on "
                  << tally.ruleEntries[r] << "\n";
        passed += tally.ruleGreen[r];
        failed += tally.ruleRed[r];
    }

    std::cout << "corner-path: random region questions: " << tally.regionGreen << " green, " << tally.regionRed
              << " red of " << tally.regions << " (the search answered FOUND " << tally.regionFound << ", SHORT "
              << tally.regionShort << ")\n";
    std::cout << "corner-path: random floor grids: " << tally.gridGreen << " green, " << tally.gridRed << " red of "
              << tally.grids << "\n";
    std::cout << "corner-path: random region questions with listed ends: " << tally.listedGreen << " green, "
              << tally.listedRed << " red of " << tally.listed << " (FOUND " << tally.listedFound << ", SHORT "
              << tally.listedShort << "); nodes " << tally.listedNodes << " against the region's own "
              << tally.exactNodes << ", more than four times as many on " << tally.listedHeavy << " (short where the "
              << "region's end is found " << tally.listedHeavyShort << ", a yard or more dearer "
              << tally.listedHeavyDearer << ", other "
              << (tally.listedHeavy - tally.listedHeavyShort - tally.listedHeavyDearer) << ")\n";
    std::cout << "corner-path: random questions round walls: " << tally.wallGreen << " green, " << tally.wallRed
              << " red of " << (tally.wallGreen + tally.wallRed) << " (a longer way round " << tally.wallDearer
              << ", walls ignored " << tally.wallIgnored << ", short of a region round them " << tally.wallShort
              << ", no way " << tally.wallNoWay << ")\n";
    if (options.replay < 0)
    {
        CheckBackwardsTally("random meshes", tally.backwards);
        CheckBackwardsTally("moved copies", tally.movedBackwards);
        CheckPricedTally(tally.priced);
    }
    int const backwardsCeiling = options.replay >= 0 ? 0 : MOVED_BACKWARDS_PER_10K * tally.meshes / 10000;
    bool const backwardsOver = tally.movedBackwards.red > backwardsCeiling;
    std::cout << "corner-path: moved copies, backwards: " << tally.movedBackwards.red << " failed of "
              << tally.movedBackwards.asked << " (ceiling " << backwardsCeiling << ", MOVED_BACKWARDS_PER_10K "
              << MOVED_BACKWARDS_PER_10K << ": " << (backwardsOver ? "over it, a failure" : "within it, not a failure")
              << ")\n";
    passed += tally.backwards.asked - tally.backwards.red + tally.movedBackwards.asked - tally.movedBackwards.red;
    failed += tally.backwards.red + (backwardsOver ? tally.movedBackwards.red : 0);
    passed += tally.priced.asked - tally.priced.red;
    failed += tally.priced.red;
    passed += green + tally.green + tally.nudgedGreen + tally.bentGreen + tally.regionGreen + tally.gridGreen +
              tally.listedGreen + tally.wallGreen;
    failed += red + tally.red + tally.bentRed + (movedOver ? tally.nudgedRed : 0) + tally.regionRed + tally.gridRed +
              tally.listedRed + tally.wallRed;
    std::cout << "corner-path: " << passed << " passed, " << failed << " failed\n";
    return failed || harnessFailed ? 1 : 0;
}
}  // namespace

int main(int argc, char** argv)
{
    Options options;
    for (int i = 1; i < argc; i += 2)
    {
        std::string const key = argv[i];
        char const* value = i + 1 < argc ? argv[i + 1] : nullptr;
        if (value && key == "--seed")
            options.seed = std::strtoull(value, nullptr, 10);
        else if (value && key == "--meshes")
            options.meshes = std::atoi(value);
        else if (value && key == "--wet")
            options.wet = std::atoi(value);
        else if (value && key == "--mesh")
            options.replay = std::atoi(value);
        else if (value && key == "--sampled")
            options.sampled = std::atoi(value);
        else if (value && key == "--reds")
            options.reds = std::atoi(value);
        else if (value && key == "--rule")
        {
            std::string const rule = value;
            options.rule = rule == "none" ? 0 : rule == "most" ? 1 : rule == "halving" ? 2 : rule == "goal" ? 3 : -1;
        }
        else if (value && key == "--field-outward")
            options.fieldOutward = std::atoi(value);
        else
        {
            std::cout << "usage: corner-path-selftest [--seed N] [--meshes N] [--wet N] [--mesh K] [--sampled N] "
                         "[--reds N] [--rule each|none|most|halving|goal] [--field-outward N]\n";
            return 2;
        }
    }
    return Run(options);
}
