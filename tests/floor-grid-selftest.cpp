/*
 * Copyright (C) 2016+     AzerothCore <www.azerothcore.org>, released under GNU GPL v2 license, you may redistribute it
 * and/or modify it under version 2 of the License, or (at your option), any later version.
 */

// Offline selftest of the floor grid's list (src/common/Navigation/FloorGrid.h): bit for bit what the plain reading
// below gives, in the same order (logic-cost-2 LH24). corner-path-selftest.cpp judges the points against their
// contract; this test holds the whole list still. The plain reading is the grid's code from before its points were
// ordered by counting: one sort of every candidate by (i, j, height, polygon).
//   1. drawn meshes: convex polygons that lie over each other, some at the same height, some within a storey's gap,
//      their ground drawn with and without a detail mesh; grids of every size on them, dense ones and wide ones with
//      few cells filled, and grids that must be refused;
//   2. three places on real tiles (--mmaps DIR, a dataset's mmaps): Stormwind, Orgrimmar and a hillside;
//   3. the plain reading broken on purpose (Mutant) must fail the same comparison.
// Arguments: --mmaps DIR, --seed N (it is printed), --meshes N.

#include "DetourNavMeshBuilder.h"
#include "FloorGrid.h"
#include "MapHeights.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <random>
#include <string>
#include <tuple>
#include <vector>

namespace
{
using Acore::FloorGrid::Grid;
using Acore::FloorGrid::Point;

enum class Mutant
{
    None,
    SecondAxisFirst,  // the cells in the order of j, then i
    HighestFirst,     // a cell's floors from the top down
    LastPolygonFirst  // of two floors at one height the later polygon's first
};

int passed = 0;
int failed = 0;

void Check(bool good, std::string const& what)
{
    ++(good ? passed : failed);
    if (!good)
        std::printf("FAIL %s\n", what.c_str());
}

// ---------------------------------------------------------------------------------------------------------------
// The plain reading
// ---------------------------------------------------------------------------------------------------------------

class Collect : public dtPolyQuery
{
public:
    explicit Collect(std::vector<dtPolyRef>& refs) : _refs(refs) {}

    void process(dtMeshTile const* /*tile*/, dtPoly** /*polys*/, dtPolyRef* refs, int count) override
    {
        _refs.insert(_refs.end(), refs, refs + count);
    }

private:
    std::vector<dtPolyRef>& _refs;
};

struct Candidate
{
    long long i = 0;
    long long j = 0;
    float h = 0.0f;
    dtPolyRef ref = 0;
    float x = 0.0f;
    float z = 0.0f;
};

bool PlainPoints(dtNavMeshQuery const& query, dtQueryFilter const& filter, Grid const& grid, std::vector<Point>& out,
                 Mutant mutant = Mutant::None)
{
    out.clear();
    auto const finite = [](double value) { return std::isfinite(value); };
    // the most a region reaches (CornerPath::REGION_GREATEST_MOST) is the caller's to keep: no grid here comes near it
    bool const good = finite(grid.centre[0]) && finite(grid.centre[1]) && finite(grid.centre[2]) &&
                      finite(grid.least) && finite(grid.greatest) && finite(grid.below) && finite(grid.above) &&
                      finite(grid.step) && grid.step > 0.0 && grid.least >= 0.0 && grid.greatest >= grid.least &&
                      grid.below >= 0.0 && grid.above >= 0.0 && grid.offset[0] >= 0.0 && grid.offset[0] < grid.step &&
                      grid.offset[1] >= 0.0 && grid.offset[1] < grid.step;
    dtNavMesh const* mesh = query.getAttachedNavMesh();
    if (!good || !mesh)
        return false;

    double const cx = grid.centre[0];
    double const cz = grid.centre[2];
    double const low = static_cast<double>(grid.centre[1]) - grid.below;
    double const high = static_cast<double>(grid.centre[1]) + grid.above;
    float const middle[3] = {grid.centre[0], static_cast<float>((low + high) / 2.0), grid.centre[2]};
    float const half[3] = {static_cast<float>(grid.greatest + grid.step),
                           static_cast<float>((grid.below + grid.above) / 2.0) + 4.0f,
                           static_cast<float>(grid.greatest + grid.step)};
    std::vector<dtPolyRef> refs;
    Collect collect(refs);
    if (dtStatusFailed(query.queryPolygons(middle, half, &filter, &collect)))
        return false;

    auto const first = [&grid](double from, double offset) { return std::ceil((from - offset) / grid.step); };
    auto const last = [&grid](double to, double offset) { return std::floor((to - offset) / grid.step); };
    double const ringI0 = first(-grid.greatest, grid.offset[0]);
    double const ringI1 = last(grid.greatest, grid.offset[0]);
    double const ringJ0 = first(-grid.greatest, grid.offset[1]);
    double const ringJ1 = last(grid.greatest, grid.offset[1]);

    std::vector<Candidate> found;
    double vx[DT_VERTS_PER_POLYGON];
    double vz[DT_VERTS_PER_POLYGON];
    for (dtPolyRef const ref : refs)
    {
        dtMeshTile const* tile = nullptr;
        dtPoly const* poly = nullptr;
        if (dtStatusFailed(mesh->getTileAndPolyByRef(ref, &tile, &poly)) || !tile || !poly ||
            poly->getType() == DT_POLYTYPE_OFFMESH_CONNECTION || poly->vertCount < 3)
            continue;

        int const n = poly->vertCount;
        double loX = 0.0;
        double hiX = 0.0;
        double loZ = 0.0;
        double hiZ = 0.0;
        double area = 0.0;
        for (int v = 0; v < n; ++v)
        {
            float const* p = &tile->verts[poly->verts[v] * 3];
            vx[v] = p[0] - cx;
            vz[v] = p[2] - cz;
            loX = v ? std::min(loX, vx[v]) : vx[v];
            hiX = v ? std::max(hiX, vx[v]) : vx[v];
            loZ = v ? std::min(loZ, vz[v]) : vz[v];
            hiZ = v ? std::max(hiZ, vz[v]) : vz[v];
        }
        for (int v = 0; v < n; ++v)
            area += vx[v] * vz[(v + 1) % n] - vx[(v + 1) % n] * vz[v];
        if (std::fabs(area) <= 1e-9)
            continue;

        double const i0 = std::max(ringI0, first(loX, grid.offset[0]));
        double const i1 = std::min(ringI1, last(hiX, grid.offset[0]));
        double const j0 = std::max(ringJ0, first(loZ, grid.offset[1]));
        double const j1 = std::min(ringJ1, last(hiZ, grid.offset[1]));
        for (double i = i0; i <= i1; ++i)
            for (double j = j0; j <= j1; ++j)
            {
                float const x = static_cast<float>(cx + grid.offset[0] + i * grid.step);
                float const z = static_cast<float>(cz + grid.offset[1] + j * grid.step);
                double const dx = static_cast<double>(x) - cx;
                double const dz = static_cast<double>(z) - cz;
                double const across = std::sqrt(dx * dx + dz * dz);
                if (across < grid.least || across > grid.greatest)
                    continue;

                bool inside = false;
                for (int v = 0, w = n - 1; v < n; w = v++)
                    if ((vz[v] > dz) != (vz[w] > dz) && dx < (vx[w] - vx[v]) * (dz - vz[v]) / (vz[w] - vz[v]) + vx[v])
                        inside = !inside;
                if (!inside)
                    continue;

                float const h = static_cast<float>(Acore::NavHeights::GroundHeight(tile, poly, cx, cz, dx, dz));
                if (static_cast<double>(h) < low || static_cast<double>(h) > high)
                    continue;

                found.push_back({static_cast<long long>(i), static_cast<long long>(j), h, ref, x, z});
            }
    }

    std::sort(found.begin(), found.end(),
              [mutant](Candidate const& l, Candidate const& r)
              {
                  switch (mutant)
                  {
                      case Mutant::SecondAxisFirst:
                          return std::tie(l.j, l.i, l.h, l.ref) < std::tie(r.j, r.i, r.h, r.ref);
                      case Mutant::HighestFirst:
                          return std::tie(l.i, l.j, r.h, l.ref) < std::tie(r.i, r.j, l.h, r.ref);
                      case Mutant::LastPolygonFirst:
                          return std::tie(l.i, l.j, l.h, r.ref) < std::tie(r.i, r.j, r.h, l.ref);
                      default:
                          return std::tie(l.i, l.j, l.h, l.ref) < std::tie(r.i, r.j, r.h, r.ref);
                  }
              });
    Candidate const* kept = nullptr;
    for (Candidate const& one : found)
    {
        if (kept && kept->i == one.i && kept->j == one.j &&
            std::fabs(static_cast<double>(one.h) - static_cast<double>(kept->h)) < Acore::FloorGrid::STOREY_APART)
            continue;

        kept = &one;
        out.push_back({one.ref, {one.x, one.h, one.z}});
    }
    return true;
}

bool SameList(std::vector<Point> const& l, std::vector<Point> const& r)
{
    if (l.size() != r.size())
        return false;

    for (std::size_t i = 0; i < l.size(); ++i)
        if (l[i].ref != r[i].ref || std::memcmp(l[i].pos, r[i].pos, sizeof(l[i].pos)) != 0)
            return false;

    return true;
}

// ---------------------------------------------------------------------------------------------------------------
// Meshes
// ---------------------------------------------------------------------------------------------------------------

struct Mesh
{
    std::unique_ptr<dtNavMesh, decltype(&dtFreeNavMesh)> nav{dtAllocNavMesh(), dtFreeNavMesh};
    std::unique_ptr<dtNavMeshQuery, decltype(&dtFreeNavMeshQuery)> query{dtAllocNavMeshQuery(), dtFreeNavMeshQuery};
    dtQueryFilter filter;
};

using Random = std::mt19937_64;

double Between(Random& random, double from, double to)
{
    return from + (to - from) * (static_cast<double>(random() >> 11) / 9007199254740992.0);
}

int Below(Random& random, int count) { return static_cast<int>(random() % static_cast<std::uint64_t>(count)); }

constexpr double DRAWN_YARDS = 100.0;    // a drawn mesh's side on the map
constexpr double DRAWN_MIDDLE = 40.0;    // where its polygons lie in height, over its origin
constexpr unsigned short LEFT_OUT = 16;  // the flag the filter leaves out

// A mesh of `count` polygons in one tile, from its lowest corner `origin`
bool Draw(Random& random, int count, float const (&origin)[3], Mesh& mesh)
{
    constexpr int NVP = DT_VERTS_PER_POLYGON;
    constexpr double CELL = 0.25;  // a vertex's lattice on the map: a quarter of them on whole yards
    constexpr double CLIMB = 0.05;
    std::vector<unsigned short> verts;
    std::vector<unsigned int> polys;
    std::vector<unsigned short> flags;
    std::vector<unsigned char> areas;
    std::vector<unsigned int> details;
    std::vector<float> detailVerts;
    std::vector<unsigned char> detailTris;
    for (int p = 0; p < count; ++p)
    {
        if (p && Below(random, 8) == 0)
        {
            // the polygon before once more: every point of it at the same height on two polygons
            std::size_t const at = polys.size() - 2 * NVP;
            for (int k = 0; k < 2 * NVP; ++k)
                polys.push_back(polys[at + k]);
            flags.push_back(1);
            areas.push_back(1);
            for (int k = 0; k < 4; ++k)
                details.push_back(details[details.size() - 4]);
            continue;
        }

        double const reach = Between(random, 1.0, Below(random, 4) ? 12.0 : 45.0);
        double const x = Between(random, reach, DRAWN_YARDS - reach);
        double const z = Between(random, reach, DRAWN_YARDS - reach);
        double const h = DRAWN_MIDDLE + Between(random, -1.0, 1.0) * (Below(random, 3) ? 1.0 : 20.0);
        double const slopeX = Below(random, 3) ? Between(random, -0.4, 0.4) : 0.0;
        double const slopeZ = Below(random, 3) ? Between(random, -0.4, 0.4) : 0.0;
        int const n = 3 + Below(random, NVP - 2);
        unsigned int const vertBase = static_cast<unsigned int>(detailVerts.size() / 3);
        unsigned int const triBase = static_cast<unsigned int>(detailTris.size() / 4);
        double const turn = Between(random, 0.0, 6.283185307179586);
        unsigned int const first = static_cast<unsigned int>(verts.size() / 3);
        double middle[3] = {};
        for (int v = 0; v < n; ++v)
        {
            double const angle = turn - 6.283185307179586 * v / n;
            double const ax = std::clamp(x + reach * std::cos(angle), 0.0, DRAWN_YARDS);
            double const az = std::clamp(z + reach * std::sin(angle), 0.0, DRAWN_YARDS);
            double const ah = std::clamp(h + slopeX * (ax - x) + slopeZ * (az - z), 0.0, 2.0 * DRAWN_MIDDLE);
            unsigned short const at[3] = {static_cast<unsigned short>(std::lround(ax / CELL)),
                                          static_cast<unsigned short>(std::lround(ah / CLIMB)),
                                          static_cast<unsigned short>(std::lround(az / CELL))};
            verts.insert(verts.end(), at, at + 3);
            float const real[3] = {static_cast<float>(origin[0] + at[0] * CELL),
                                   static_cast<float>(origin[1] + at[1] * CLIMB),
                                   static_cast<float>(origin[2] + at[2] * CELL)};
            detailVerts.insert(detailVerts.end(), real, real + 3);
            for (int k = 0; k < 3; ++k)
                middle[k] += static_cast<double>(real[k]) / n;
            polys.push_back(first + v);
        }
        polys.resize(polys.size() + (NVP - n) + NVP, 0xffffffff);
        flags.push_back(Below(random, 10) ? 1 : LEFT_OUT);
        areas.push_back(1);

        // its ground: a fan round a point in the middle, off the polygon's plane
        float const top[3] = {static_cast<float>(middle[0]), static_cast<float>(middle[1] + Between(random, -0.6, 0.6)),
                              static_cast<float>(middle[2])};
        detailVerts.insert(detailVerts.end(), top, top + 3);
        for (int v = 0; v < n; ++v)
        {
            unsigned char const tri[4] = {static_cast<unsigned char>(v), static_cast<unsigned char>((v + 1) % n),
                                          static_cast<unsigned char>(n), 0};
            detailTris.insert(detailTris.end(), tri, tri + 4);
        }
        unsigned int const detail[4] = {vertBase, static_cast<unsigned int>(n + 1), triBase,
                                        static_cast<unsigned int>(n)};
        details.insert(details.end(), detail, detail + 4);
    }

    dtNavMeshCreateParams params = {};
    params.verts = verts.data();
    params.vertCount = static_cast<int>(verts.size() / 3);
    params.polys = polys.data();
    params.polyFlags = flags.data();
    params.polyAreas = areas.data();
    params.polyCount = count;
    params.nvp = NVP;
    if (Below(random, 4))
    {
        params.detailMeshes = details.data();
        params.detailVerts = detailVerts.data();
        params.detailVertsCount = static_cast<int>(detailVerts.size() / 3);
        params.detailTris = detailTris.data();
        params.detailTriCount = static_cast<int>(detailTris.size() / 4);
    }
    std::copy(origin, origin + 3, params.bmin);
    params.bmax[0] = origin[0] + static_cast<float>(DRAWN_YARDS);
    params.bmax[1] = origin[1] + static_cast<float>(2.0 * DRAWN_MIDDLE);
    params.bmax[2] = origin[2] + static_cast<float>(DRAWN_YARDS);
    params.walkableHeight = 2.0f;
    params.walkableRadius = 0.5f;
    params.walkableClimb = 1.0f;
    params.cs = static_cast<float>(CELL);
    params.ch = static_cast<float>(CLIMB);
    params.buildBvTree = true;
    unsigned char* data = nullptr;
    int size = 0;
    if (!dtCreateNavMeshData(&params, &data, &size))
        return false;

    if (dtStatusFailed(mesh.nav->init(data, size, DT_TILE_FREE_DATA)))
    {
        dtFree(data);
        return false;
    }
    mesh.filter.setIncludeFlags(1);
    mesh.filter.setExcludeFlags(LEFT_OUT);
    return dtStatusSucceed(mesh.query->init(mesh.nav.get(), 16));
}

struct Place
{
    char const* name;
    int map;
    float x;  // the world's axes
    float y;
    float z;
};

constexpr Place PLACES[] = {{"Stormwind", 0, -8925.9f, 608.6f, 101.6f},
                            {"Orgrimmar", 1, 1666.0f, -4454.7f, 19.2f},
                            {"Dun Morogh hills", 0, -5640.0f, -480.0f, 397.0f}};

// The dataset's tiles round the place: its own and the eight beside it
bool Load(std::string const& mmaps, Place const& place, Mesh& mesh)
{
    char name[64];
    std::snprintf(name, sizeof(name), "/%03d.mmap", place.map);
    std::FILE* file = std::fopen((mmaps + name).c_str(), "rb");
    if (!file)
        return false;

    dtNavMeshParams params;
    bool const read = std::fread(&params, sizeof(params), 1, file) == 1;
    std::fclose(file);
    if (!read || dtStatusFailed(mesh.nav->init(&params)))
        return false;

    constexpr float TILE_YARDS = 533.33333f;
    constexpr std::size_t HEAD = 56;  // MmapTileHeader, the data's size at its 13th byte
    int const row = static_cast<int>(32.0f - place.x / TILE_YARDS);
    int const column = static_cast<int>(32.0f - place.y / TILE_YARDS);
    bool own = false;
    for (int r = row - 1; r <= row + 1; ++r)
        for (int c = column - 1; c <= column + 1; ++c)
        {
            std::snprintf(name, sizeof(name), "/%03d%02d%02d.mmtile", place.map, r, c);
            std::FILE* tile = std::fopen((mmaps + name).c_str(), "rb");
            if (!tile)
                continue;

            unsigned char head[HEAD];
            std::uint32_t size = 0;
            unsigned char* data = nullptr;
            if (std::fread(head, HEAD, 1, tile) == 1)
            {
                std::memcpy(&size, head + 12, sizeof(size));
                data = static_cast<unsigned char*>(dtAlloc(size, DT_ALLOC_PERM));
            }
            bool const whole = data && std::fread(data, size, 1, tile) == 1;
            std::fclose(tile);
            if (!whole ||
                dtStatusFailed(mesh.nav->addTile(data, static_cast<int>(size), DT_TILE_FREE_DATA, 0, nullptr)))
            {
                dtFree(data);
                return false;
            }
            own = own || (r == row && c == column);
        }

    // MMAP::CORNER_FLOOR_INCLUDE and CORNER_FLOOR_EXCLUDE (MMapMgr.h)
    mesh.filter.setIncludeFlags(0x01 | 0x08 | 0x20 | 0x40 | 0x80);
    mesh.filter.setExcludeFlags(0x02 | 0x04 | 0x10);
    return own && dtStatusSucceed(mesh.query->init(mesh.nav.get(), 16));
}

// The walk's grid (mod-playerbots WalkWay.cpp, ReadFloor): 75 yd round the bot, its points on whole multiples of 4 yd
Grid WalkGrid(Place const& place)
{
    Grid grid;
    grid.centre[0] = place.y;
    grid.centre[1] = place.z;
    grid.centre[2] = place.x;
    grid.greatest = 75.0;
    grid.below = 90.0;
    grid.above = 90.0;
    grid.step = 4.0;
    grid.offset[0] = static_cast<float>(std::ceil(place.y / grid.step) * grid.step - place.y);
    grid.offset[1] = static_cast<float>(std::ceil(place.x / grid.step) * grid.step - place.x);
    return grid;
}

// ---------------------------------------------------------------------------------------------------------------
// The comparison
// ---------------------------------------------------------------------------------------------------------------

struct Tally
{
    long long grids = 0;
    long long points = 0;
    long long storeys = 0;  // points over another of their cell
    long long differ = 0;
    long long caught[4] = {};  // the grids whose list each mutant changes
};

void Compare(Mesh const& mesh, Grid const& grid, Tally& tally)
{
    // what an earlier call left in the list must not stay
    std::vector<Point> now(3);
    std::vector<Point> plain;
    bool const good = Acore::FloorGrid::Points(*mesh.query, mesh.filter, grid, now);
    bool const plainGood = PlainPoints(*mesh.query, mesh.filter, grid, plain);
    ++tally.grids;
    tally.points += static_cast<long long>(plain.size());
    for (std::size_t k = 1; k < plain.size(); ++k)
        tally.storeys += plain[k].pos[0] == plain[k - 1].pos[0] && plain[k].pos[2] == plain[k - 1].pos[2];
    if (good != plainGood || !SameList(now, plain))
    {
        if (!tally.differ++)
            std::printf("  first difference: centre %.9g %.9g %.9g ring %.9g..%.9g step %.9g: %zu points, plain %zu\n",
                        grid.centre[0], grid.centre[1], grid.centre[2], grid.least, grid.greatest, grid.step,
                        now.size(), plain.size());
    }
    for (Mutant const mutant : {Mutant::SecondAxisFirst, Mutant::HighestFirst, Mutant::LastPolygonFirst})
    {
        std::vector<Point> broken;
        PlainPoints(*mesh.query, mesh.filter, grid, broken, mutant);
        tally.caught[static_cast<int>(mutant)] += !SameList(now, broken);
    }
}

Grid DrawGrid(Random& random, float const (&origin)[3])
{
    static constexpr double STEPS[] = {0.5, 1.0, 2.0, 4.0};
    Grid grid;
    bool const whole = Below(random, 3) == 0;  // the lattice on the polygons' own corners and sides
    bool const wide = Below(random, 10) == 0;  // a square of cells far larger than the floor
    for (int k = 0; k < 3; k += 2)
    {
        double const at = origin[k] + Between(random, wide ? -300.0 : 10.0, DRAWN_YARDS - 10.0);
        grid.centre[k] = static_cast<float>(whole ? std::floor(at) : at);
    }
    grid.centre[1] = origin[1] + static_cast<float>(DRAWN_MIDDLE + Between(random, -5.0, 5.0));
    grid.step = Below(random, 3) ? STEPS[Below(random, 4)] : Between(random, 0.4, 7.0);
    grid.greatest = wide ? Between(random, 200.0, 450.0) : Between(random, 0.0, grid.step < 1.0 ? 25.0 : 80.0);
    grid.least = Below(random, 3) ? 0.0 : Between(random, 0.0, grid.greatest);
    grid.below = Between(random, 0.0, 30.0);
    grid.above = Between(random, 0.0, 30.0);
    if (!whole)
        for (double& offset : grid.offset)
            offset = Between(random, 0.0, 0.999) * grid.step;
    return grid;
}

void Refused(Mesh const& mesh, Grid const& good)
{
    std::vector<Grid> bad(7, good);
    bad[0].step = 0.0;
    bad[1].least = good.greatest + 1.0;
    bad[2].below = -1.0;
    bad[3].offset[0] = good.step;
    bad[4].offset[1] = -0.1;
    bad[5].centre[1] = std::nanf("");
    bad[6].greatest = 1e9;
    for (std::size_t k = 0; k < bad.size(); ++k)
    {
        std::vector<Point> out(2);
        Check(!Acore::FloorGrid::Points(*mesh.query, mesh.filter, bad[k], out) && out.empty(),
              "bad grid " + std::to_string(k) + " is not refused with an empty list");
    }
}

void Report(std::string const& name, Tally const& tally)
{
    std::printf("%s: %lld grids, %lld points, %lld of them over another; %lld differ\n", name.c_str(), tally.grids,
                tally.points, tally.storeys, tally.differ);
    Check(tally.points > 0, name + ": nothing compared");
    Check(tally.differ == 0, name + ": the list is not the plain reading's");
}
}  // namespace

int main(int argc, char** argv)
{
    std::uint64_t seed = 24;
    int meshes = 1500;
    std::string mmaps;
    for (int k = 1; k + 1 < argc; k += 2)
    {
        std::string const key = argv[k];
        if (key == "--seed")
            seed = std::strtoull(argv[k + 1], nullptr, 10);
        else if (key == "--meshes")
            meshes = std::atoi(argv[k + 1]);
        else if (key == "--mmaps")
            mmaps = argv[k + 1];
    }
    std::printf("seed %llu, %d meshes, mmaps %s\n", static_cast<unsigned long long>(seed), meshes, mmaps.c_str());

    Random random(seed);
    Tally drawn;
    for (int m = 0; m < meshes; ++m)
    {
        float const origin[3] = {static_cast<float>(Below(random, 20000) - 10000),
                                 static_cast<float>(Below(random, 1000) - 200),
                                 static_cast<float>(Below(random, 20000) - 10000)};
        Mesh mesh;
        if (!Draw(random, 1 + Below(random, 60), origin, mesh))
        {
            Check(false, "drawn mesh " + std::to_string(m) + " is not built");
            break;
        }
        for (int k = 0; k < 4; ++k)
        {
            Grid const grid = DrawGrid(random, origin);
            Compare(mesh, grid, drawn);
        }
        if (!m)
            Refused(mesh, WalkGrid(PLACES[0]));
    }
    Report("drawn", drawn);
    Check(drawn.storeys > 0, "drawn: no cell with two storeys");
    static constexpr char const* NAMES[] = {"none", "the second axis first", "the highest floor first",
                                            "the last polygon first"};
    for (int k = 1; k < 4; ++k)
    {
        std::printf("mutant, %s: %lld of %lld grids differ\n", NAMES[k], drawn.caught[k], drawn.grids);
        Check(drawn.caught[k] > 0, std::string("mutant, ") + NAMES[k] + ": the comparison does not see it");
    }

    for (Place const& place : PLACES)
    {
        Mesh mesh;
        if (!Load(mmaps, place, mesh))
        {
            Check(false, std::string(place.name) + ": no tile under --mmaps '" + mmaps + "'");
            continue;
        }

        Tally real;
        Grid const walk = WalkGrid(place);
        Compare(mesh, walk, real);
        for (int k = 0; k < 40; ++k)
        {
            Grid grid = walk;
            grid.centre[0] += static_cast<float>(Between(random, -200.0, 200.0));
            grid.centre[2] += static_cast<float>(Between(random, -200.0, 200.0));
            grid.step = k % 2 ? 4.0 : Between(random, 0.5, 4.0);
            grid.greatest = Between(random, 5.0, 75.0);
            grid.least = k % 3 ? 0.0 : Between(random, 0.0, grid.greatest);
            grid.offset[0] = Between(random, 0.0, 0.999) * grid.step;
            grid.offset[1] = Between(random, 0.0, 0.999) * grid.step;
            Compare(mesh, grid, real);
        }
        Report(place.name, real);
    }
    std::printf("floor-grid: %d passed, %d failed\n", passed, failed);
    return failed ? 1 : 0;
}
