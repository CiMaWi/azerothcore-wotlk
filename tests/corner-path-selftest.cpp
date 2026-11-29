/*
 * Copyright (C) 2016+     AzerothCore <www.azerothcore.org>, released under GNU GPL v2 license, you may redistribute it
 * and/or modify it under version 2 of the License, or (at your option), any later version.
 */

// Offline selftest of the corner path search (src/common/Navigation/CornerPath.h; pathing PA103 and PA104). It holds
// the search's rules as cases, written before the search:
//   1. a builder that makes small Detour meshes from lists of polygons in whole yards (MeshPlan);
//   2. the meshes: a wall, a pond, a river with a bridge, a marsh of ponds, two floors joined by a ramp, three tiles
//      with doorways that cover part of an edge, polygons the filter leaves out, polygons that touch in a vertex
//      only, a ledge with off-mesh connections;
//   3. the cases: a start, one or several ends, and the answer worked out by hand (its cost, its entries into water,
//      its turns). Three of them are the hand-computed lengths the reference answer must agree with;
//   4. a judge that reads an answer against its case and against Detour's own tables, proven on answers written by
//      hand.
// The reference answer and the random meshes are not in here yet: the places where they go are marked "Seam".
// Run by the hub's tools/selftests.js (tests/selftests.json). It is red until the search is written: the stub in
// CornerPath.cpp answers nothing.
//
// Plans are drawn with x to the right and z up, in yards from the plan's origin; h is the height. Detour's x and z are
// the plan's x and z plus the origin.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "CornerPath.h"
#include "DetourAlloc.h"
#include "DetourNavMesh.h"
#include "DetourNavMeshBuilder.h"
#include "DetourNavMeshQuery.h"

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

// ---------------------------------------------------------------------------------------------------------------
// The mesh builder
// ---------------------------------------------------------------------------------------------------------------

constexpr int CELLS = 4;  // cells per yard: a cell of 0.25 yd and whole origins keep every vertex an exact float
constexpr float CELL = 0.25f;
constexpr float CLIMB = 1.0f;
constexpr double PENALTY = 40.0;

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

    // An off-mesh connection from one point to another; both must lie inside a polygon.
    int Con(P3 from, P3 to, bool bothWays)
    {
        _cons.push_back({from, to, bothWays});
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
    };

    int TileOf(double yards) const { return static_cast<int>(std::floor(yards / _tileYards)); }

    // What Detour's builder wants for an edge without a neighbour in its tile: a portal on the border it lies on, or
    // a wall.
    static unsigned short BorderCode(unsigned short const* a, unsigned short const* b, int tileCells)
    {
        if (a[0] == 0 && b[0] == 0)
            return 0x8000 | 0;  // x-
        if (a[2] == tileCells && b[2] == tileCells)
            return 0x8000 | 1;  // z+
        if (a[0] == tileCells && b[0] == tileCells)
            return 0x8000 | 2;  // x+
        if (a[2] == 0 && b[2] == 0)
            return 0x8000 | 3;  // z-
        return 0xffff;
    }

    bool BuildTile(BuiltMesh& built, int tileX, int tileZ, std::vector<int> const& polys,
                   std::vector<int> const& cons) const
    {
        int const nvp = DT_VERTS_PER_POLYGON;
        int const tileCells = _tileYards * CELLS;
        std::map<std::array<int, 4>, unsigned short> vertexOf;
        std::vector<unsigned short> verts;
        std::vector<std::vector<unsigned short>> rings;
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
            std::vector<unsigned short> ring;
            for (P3 const& p : pts)
            {
                std::array<int, 4> const key = {(p.x - tileX * _tileYards) * CELLS, p.h * CELLS,
                                                (p.z - tileZ * _tileYards) * CELLS, plan.weld};
                if (key[0] < 0 || key[0] > tileCells || key[2] < 0 || key[2] > tileCells || key[1] < 0)
                    return false;
                auto found = vertexOf.find(key);
                if (found == vertexOf.end())
                {
                    found = vertexOf.emplace(key, static_cast<unsigned short>(verts.size() / 3)).first;
                    for (int axis = 0; axis < 3; ++axis)
                        verts.push_back(static_cast<unsigned short>(key[static_cast<std::size_t>(axis)]));
                }
                ring.push_back(found->second);
            }
            rings.push_back(ring);
            flags.push_back(plan.area);
            areas.push_back(plan.area);
        }

        std::map<std::pair<unsigned short, unsigned short>, unsigned short> edgeOwner;
        for (std::size_t r = 0; r < rings.size(); ++r)
            for (std::size_t k = 0; k < rings[r].size(); ++k)
                edgeOwner[{rings[r][k], rings[r][(k + 1) % rings[r].size()]}] = static_cast<unsigned short>(r);
        std::vector<unsigned short> polyData(rings.size() * 2 * static_cast<std::size_t>(nvp), 0xffff);
        for (std::size_t r = 0; r < rings.size(); ++r)
            for (std::size_t k = 0; k < rings[r].size(); ++k)
            {
                unsigned short const a = rings[r][k];
                unsigned short const b = rings[r][(k + 1) % rings[r].size()];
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
            conFlags.push_back(GROUND);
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
        create.bmin[0] = _origin[0] + static_cast<float>(tileX * _tileYards);
        create.bmin[1] = _origin[1];
        create.bmin[2] = _origin[2] + static_cast<float>(tileZ * _tileYards);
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
bool OnPoly(BuiltMesh const& mesh, dtPolyRef ref, XZ at, double slack)
{
    std::vector<XZ> const corners = Corners(mesh, ref);
    if (corners.size() < 3)
        return VertexAt(mesh, ref, at) >= 0;
    double minX = corners[0].x;
    double maxX = corners[0].x;
    double minZ = corners[0].z;
    double maxZ = corners[0].z;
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
            return false;
    }
    return at.x >= minX - slack && at.x <= maxX + slack && at.z >= minZ - slack && at.z <= maxZ + slack;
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

// The pieces of the floor by Detour's links, taken both ways: what Pieces must not hold apart.
int PieceCount(BuiltMesh const& mesh, FilterKind kind)
{
    dtNavMesh const& nav = *mesh.nav;
    std::map<dtPolyRef, dtPolyRef> parent;
    for (int t = 0; t < nav.getMaxTiles(); ++t)
    {
        dtMeshTile const* tile = nav.getTile(t);
        if (!tile || !tile->header)
            continue;
        dtPolyRef const base = nav.getPolyRefBase(tile);
        for (int p = 0; p < tile->header->polyCount; ++p)
        {
            dtPolyRef const ref = base | static_cast<dtPolyRef>(p);
            if (Passes(mesh, kind, ref))
                parent[ref] = ref;
        }
    }
    auto const root = [&parent](dtPolyRef ref)
    {
        while (parent[ref] != ref)
            ref = parent[ref];
        return ref;
    };
    for (auto const& entry : parent)
    {
        dtMeshTile const* tile = nullptr;
        dtPoly const* poly = PolyOf(nav, entry.first, &tile);
        for (unsigned int link = poly->firstLink; link != DT_NULL_LINK; link = tile->links[link].next)
            if (parent.count(tile->links[link].ref))
                parent[root(entry.first)] = root(tile->links[link].ref);
    }
    int pieces = 0;
    for (auto const& entry : parent)
        if (entry.first == entry.second)
            ++pieces;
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
// The cases and their judge
// ---------------------------------------------------------------------------------------------------------------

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

    std::string name;
    BuiltMesh const* mesh = nullptr;
    FilterKind filter = FilterKind::BOTS;
    Place start;
    std::vector<Place> ends;
    bool outward = false;  // FindNearest instead of FindPath
    bool pieces = false;   // the mesh's pieces are handed to the search
    std::size_t maxNodes = 0;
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

Answer Ask(Case const& c)
{
    Settings settings;
    settings.filter = &FilterOf(c.filter);
    settings.waterEntryPenalty = PENALTY;
    settings.maxNodes = c.maxNodes;
    Pieces pieces;
    if (c.pieces)
        pieces = BuildPieces(*c.mesh->nav, *settings.filter);
    Pieces const* handed = c.pieces ? &pieces : nullptr;
    if (c.outward)
        return FindNearest(*c.mesh->nav, settings, c.start, c.ends, handed);
    return FindPath(*c.mesh->nav, settings, c.start, c.ends.front(), handed);
}

// Reads an answer against its case and against Detour's tables. Empty: the case is green. Else: why it is red.
// It judges what the header promises of an answer: the status, the cost and its parts, the points (rule 8), the row
// of polygons (rules 2, 5, 6) and the entries. Seam (PA103b): that every piece runs inside the polygons of its part of
// the row, through their doorways (rule 3), is the reference's sight walk and is added here with it.
std::string Judge(Case const& c, Answer const& a)
{
    if (a.status != c.wantStatus)
        return std::string("status ") + Name(a.status) + ", wanted " + Name(c.wantStatus);
    if (c.wantStatus != Status::FOUND)
    {
        if (c.pieces && (a.counters.nodesMade || a.counters.polysTouched))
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
    if (std::fabs(a.mapLength + PENALTY * static_cast<double>(a.waterEntries.size()) - a.cost) > 1e-3)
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
        if (!OnPoly(mesh, a.polys[first], at[i], 1e-3))
            return "point " + std::to_string(i) + " does not lie in the polygon it names";
    }

    // the entries into water
    for (WaterEntry const& entry : a.waterEntries)
    {
        if (Wet(mesh, entry.from) || !Wet(mesh, entry.into) || !Linked(mesh, entry.from, entry.into))
            return "an entry that is not a step from dry to water";
        if (entry.segment + 1 >= count ||
            DistToSegment(mesh.MapOf(entry.pos), at[entry.segment], at[entry.segment + 1]) > 1e-3)
            return "an entry that does not lie on its piece of the way";
    }
    if (!a.counters.polysTouched)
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

// What Pieces must say of pairs of polygons: apart (both ways), or not apart.
struct PiecesCase
{
    std::string name;
    BuiltMesh const* mesh;
    FilterKind filter;
    std::vector<std::array<int, 2>> apart;
    std::vector<std::array<int, 2>> joined;
};

std::string JudgePieces(PiecesCase const& c)
{
    BuiltMesh const& mesh = *c.mesh;
    Pieces const pieces = BuildPieces(*mesh.nav, FilterOf(c.filter));
    auto const ref = [&mesh](int poly) { return mesh.polys[static_cast<std::size_t>(poly)]; };
    for (auto const& pair : c.joined)
        if (pieces.Apart(ref(pair[0]), ref(pair[1])) || pieces.Apart(ref(pair[1]), ref(pair[0])))
            return "polygons " + std::to_string(pair[0]) + " and " + std::to_string(pair[1]) +
                   " are held apart, and a way joins them";
    for (auto const& pair : c.apart)
        if (!pieces.Apart(ref(pair[0]), ref(pair[1])) || !pieces.Apart(ref(pair[1]), ref(pair[0])))
            return "polygons " + std::to_string(pair[0]) + " and " + std::to_string(pair[1]) +
                   " are not held apart, and no link joins them";
    return "";
}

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

int Run()
{
    WallMesh const wall = MakeWall();
    PondMesh const pond = MakePond();
    RiverMesh const river = MakeRiver();
    MarshMesh const marsh = MakeMarsh();
    FloorsMesh const floors = MakeFloors();
    TilesMesh const tiles = MakeTiles();
    MagmaMesh const magma = MakeMagma();
    ContactsMesh const contacts = MakeContacts();
    LedgeMesh const ledge = MakeLedge();
    std::vector<BuiltMesh const*> const meshes = {wall.mesh.get(),  pond.mesh.get(),     river.mesh.get(),
                                                  marsh.mesh.get(), floors.mesh.get(),   tiles.mesh.get(),
                                                  magma.mesh.get(), contacts.mesh.get(), ledge.mesh.get()};
    for (BuiltMesh const* mesh : meshes)
        if (!mesh)
        {
            std::cout << "corner-path: a mesh could not be built\n";
            return 1;
        }

    // ----- the meshes are what their plans say, by Detour's own tables
    for (BuiltMesh const* mesh : meshes)
        Check(WoundBack(*mesh) == 0, mesh->name + ": no polygon winds the other way");
    {
        BuiltMesh const& m = *wall.mesh;
        auto const r = [&m](int poly) { return m.polys[static_cast<std::size_t>(poly)]; };
        Check(PieceCount(m, FilterKind::BOTS) == 1, "wall: one piece");
        Check(Linked(m, r(wall.wl), r(wall.wu)) && Linked(m, r(wall.wu), r(wall.mid)), "wall: wl, wu, mid in a row");
        Check(!Linked(m, r(wall.wl), r(wall.mid)), "wall: wl and mid share a vertex and no link");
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
        BuiltMesh const& m = *floors.mesh;
        auto const r = [&m](int poly) { return m.polys[static_cast<std::size_t>(poly)]; };
        Check(m.polys.size() == 16 && PieceCount(m, FilterKind::BOTS) == 1, "floors: 16 polygons in one piece");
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
        Check(PieceCount(m, FilterKind::BOTS) == 2,
              "ledge: all but the island is one piece when links count both ways");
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
        Place onTheJump = At(m, ledge.up, 19, 5, 6);
        onTheJump.ref = m.cons[static_cast<std::size_t>(ledge.jump)];
        add(Way("ledge/a connection is no place to start", m, onTheJump, At(m, ledge.low, 40, 5))
                .Wants(Status::BAD_INPUT));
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
        bool good = OnPoly(*c.mesh, c.start.ref, c.mesh->MapOf(c.start.pos), 0.0);
        for (Place const& end : c.ends)
            good = good && (!end.ref || OnPoly(*c.mesh, end.ref, c.mesh->MapOf(end.pos), 0.0));
        Check(good, c.name + ": start and ends lie in the polygons named for them");
    }
    int const harnessFailed = failed;
    std::cout << "corner-path: harness: " << passed << " passed, " << failed
              << " failed (the meshes as Detour built them, the judge on answers written by hand)\n";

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
        // a way leads from up to low and into the pit, one way only: neither pair may be held apart
        {"pieces/ledge, links that lead one way",
         ledge.mesh.get(),
         FilterKind::BOTS,
         {{ledge.up, ledge.isle}},
         {{ledge.up, ledge.low}, {ledge.low, ledge.pit}, {ledge.up, ledge.pit}}},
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
    // Seam (PA103b): the reference answer is asked here for every case (its cost and its status must be the case's)
    // and for the random meshes of a logged seed (the search's cost must be the reference's within 0.01 yd, and it
    // must find a way exactly when the reference does). The three lengths below are what it must agree with.
    std::cout << "corner-path: hand-computed lengths (yd):";
    for (auto const& length : handLengths)
        std::cout << " [" << length.first << "] " << Num(length.second);
    std::cout << "\n";
    std::cout << "corner-path: cases: " << green << " green, " << red << " red of " << (green + red) << "\n";

    passed += green;
    failed += red;
    std::cout << "corner-path: " << passed << " passed, " << failed << " failed\n";
    return failed || harnessFailed ? 1 : 0;
}
}  // namespace

int main() { return Run(); }
