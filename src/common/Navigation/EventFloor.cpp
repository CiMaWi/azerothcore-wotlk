/*
 * Copyright (C) 2016+     AzerothCore <www.azerothcore.org>, released under GNU
 * GPL v2 license, you may redistribute it and/or modify it under version 2 of
 * the License, or (at your option), any later version.
 */

#include "EventFloor.h"

#include <algorithm>
#include <atomic>
#include <cfloat>
#include <cmath>
#include <functional>
#include <numeric>
#include <queue>
#include <sstream>
#include <unordered_map>
#include <unordered_set>
#include <utility>

#include "DetourCommon.h"

namespace Acore::EventFloor
{
namespace
{
std::array<std::atomic<std::uint64_t>, MAX_EVENTS / 64> runningEvents{};

// The game's grids: 64 x 64 of them, the world's origin in the middle; a tile's file is named by its grid
constexpr float GRID_YARDS = 533.3333f;

// The tile of the file <map><XX><YY>.mmtile: grid XX lies along the game's x (Detour's z), YY along its y
dtMeshTile const* TileOfGrid(dtNavMesh const& mesh, unsigned int xx, unsigned int yy)
{
    float const middle[3] = {(31.5f - static_cast<float>(yy)) * GRID_YARDS, 0.0f,
                             (31.5f - static_cast<float>(xx)) * GRID_YARDS};
    int x = 0;
    int y = 0;
    mesh.calcTileLoc(middle, &x, &y);
    dtMeshTile const* tile = mesh.getTileAt(x, y, 0);
    return tile && tile->header ? tile : nullptr;
}
}  // namespace

void SetRunning(unsigned int event, bool running)
{
    if (event >= MAX_EVENTS)
        return;
    std::uint64_t const bit = std::uint64_t(1) << (event % 64);
    if (running)
        runningEvents[event / 64].fetch_or(bit, std::memory_order_relaxed);
    else
        runningEvents[event / 64].fetch_and(~bit, std::memory_order_relaxed);
}

EventSet Running()
{
    EventSet set;
    for (std::size_t i = 0; i < set.bits.size(); ++i)
        set.bits[i] = runningEvents[i].load(std::memory_order_relaxed);
    return set;
}

bool Table::Load(std::istream& in, dtNavMesh const& mesh, unsigned int mapId, std::string& fault)
{
    *this = Table(_floor);
    auto const refuse = [this, &fault](std::string const& why)
    {
        *this = Table(_floor);
        fault = why;
        return false;
    };

    std::string word;
    std::string hash;
    unsigned int version = 0;
    unsigned int map = 0;
    std::size_t tiles = 0;
    std::size_t polygons = 0;
    if (!(in >> word >> version >> map >> hash >> tiles >> polygons) || word != "events" || version != 1)
        return refuse("no head line of version 1");
    if (map != mapId)
        return refuse("it is map " + std::to_string(map) + "'s");

    for (std::size_t t = 0; t < tiles; ++t)
    {
        std::string name;
        int ground = 0;
        std::size_t rows = 0;
        if (!(in >> word >> name >> ground >> rows) || word != "tile" || name.size() != 4 ||
            name.find_first_not_of("0123456789") != std::string::npos)
            return refuse("tile " + std::to_string(t) + " has no line of its own");
        unsigned int const grid = static_cast<unsigned int>(std::stoul(name));
        dtMeshTile const* tile = TileOfGrid(mesh, grid / 100, grid % 100);
        if (!tile)
            return refuse("the mesh holds no tile " + name);
        if (tile->header->offMeshBase != ground)
            return refuse("tile " + name + " has " + std::to_string(tile->header->offMeshBase) +
                          " ground polygons, not " + std::to_string(ground));
        dtPolyRef const base = mesh.getPolyRefBase(tile);
        for (std::size_t row = 0; row < rows; ++row)
        {
            int polygon = -1;
            std::string list;
            if (!(in >> polygon >> list) || polygon < 0 || polygon >= ground)
                return refuse("tile " + name + ", row " + std::to_string(row) + ": no polygon of the tile");
            EventSet events;
            std::istringstream ids(list);
            for (std::string id; std::getline(ids, id, ',');)
            {
                unsigned int event = 0;
                if (!(std::istringstream(id) >> event) || event >= MAX_EVENTS)
                    return refuse("tile " + name + ", polygon " + std::to_string(polygon) + ": no event " + id);
                events.Set(event);
            }
            if (!Add(mesh, base | static_cast<dtPolyRef>(polygon), events))
                return refuse("tile " + name + ", polygon " + std::to_string(polygon) + " is no event floor");
        }
    }
    if (_rows.size() != polygons)
        return refuse(std::to_string(_rows.size()) + " polygons, not " + std::to_string(polygons));
    return true;
}

bool Table::Add(dtNavMesh const& mesh, dtPolyRef ref, EventSet const& events)
{
    dtMeshTile const* tile = nullptr;
    dtPoly const* poly = nullptr;
    if (dtStatusFailed(mesh.getTileAndPolyByRef(ref, &tile, &poly)) || !(poly->flags & FLAG) ||
        poly->getType() == DT_POLYTYPE_OFFMESH_CONNECTION)
        return false;
    _mesh = &mesh;
    _rows.emplace_back(ref, events);
    for (std::size_t i = 0; i < _all.bits.size(); ++i)
        _all.bits[i] |= events.bits[i];
    _made = std::make_shared<Made>();
    return true;
}

std::shared_ptr<Closure const> Table::ClosureOf(EventSet const& running) const
{
    EventSet const events = _all.Common(running);
    if (events == EventSet())
        return nullptr;

    std::lock_guard<std::mutex> const guard(_made->lock);
    if (!_made->closure || _made->events != events)
    {
        std::vector<dtPolyRef> closed;
        for (auto const& [ref, its] : _rows)
            if (its.Meets(events))
                closed.push_back(ref);
        _made->closure = std::make_shared<Closure const>(*_mesh, _floor, closed);
        _made->events = events;
    }
    return _made->closure;
}

Closure::Closure(dtNavMesh const& mesh, dtQueryFilter const& floor, std::vector<dtPolyRef> const& underObjects)
    : _firstTile(mesh.getTile(0)), _tiles(static_cast<std::size_t>(mesh.getMaxTiles()))
{
    for (dtPolyRef ref : underObjects)
        Hold(mesh, ref);

    // The floors round the closed ground. Two that turn out joined are one (a link may lead one way): each names the
    // one it went into, the last of the chain holds what is known of them all.
    struct Region
    {
        std::size_t into;
        double area = 0.0;  // twice, on the map
        bool large = false;
        std::vector<dtPolyRef> polys;
    };
    std::vector<Region> regions;
    std::unordered_map<dtPolyRef, std::size_t> regionOf;
    auto const last = [&regions](std::size_t region)
    {
        while (regions[region].into != region)
            region = regions[region].into;
        return region;
    };
    auto const join = [&regions, &last](std::size_t one, std::size_t other)
    {
        one = last(one);
        other = last(other);
        if (one == other)
            return;
        regions[other].into = one;
        regions[one].area += regions[other].area;
        regions[one].large |= regions[other].large;
        regions[one].polys.insert(regions[one].polys.end(), regions[other].polys.begin(), regions[other].polys.end());
        regions[other].polys.clear();
    };
    // Calls fn(next, its tile, itself) for every polygon a link leads to
    auto const links = [&mesh](dtPolyRef ref, auto const& fn)
    {
        dtMeshTile const* tile = nullptr;
        dtPoly const* poly = nullptr;
        mesh.getTileAndPolyByRefUnsafe(ref, &tile, &poly);
        for (unsigned int link = poly->firstLink; link != DT_NULL_LINK; link = tile->links[link].next)
        {
            dtMeshTile const* nextTile = nullptr;
            dtPoly const* next = nullptr;
            if (dtStatusSucceed(mesh.getTileAndPolyByRef(tile->links[link].ref, &nextTile, &next)))
                fn(tile->links[link].ref, nextTile, next);
        }
    };
    auto const areaOf = [](dtMeshTile const* tile, dtPoly const* poly)
    {
        double twice = 0.0;
        for (int i = 2; i < poly->vertCount; ++i)
            twice += dtTriArea2D(&tile->verts[poly->verts[0] * 3], &tile->verts[poly->verts[i - 1] * 3],
                                 &tile->verts[poly->verts[i] * 3]);
        return std::abs(twice);
    };
    auto const flood = [&](dtPolyRef from, dtMeshTile const* fromTile, dtPoly const* fromPoly)
    {
        std::size_t const region = regions.size();
        regions.push_back({region, areaOf(fromTile, fromPoly), false, {from}});
        regionOf[from] = region;
        std::vector<dtPolyRef> open = {from};
        for (std::size_t i = 0; i < open.size(); ++i)
        {
            if (open.size() >= LARGE_FLOOR)
            {
                regions[region].large = true;
                break;
            }
            links(open[i],
                  [&](dtPolyRef next, dtMeshTile const* tile, dtPoly const* poly)
                  {
                      if (!floor.passFilter(next, tile, poly) || Holds(tile, poly))
                          return;
                      auto const [known, added] = regionOf.emplace(next, region);
                      if (!added)
                      {
                          join(region, known->second);
                          return;
                      }
                      open.push_back(next);
                      Region& all = regions[last(region)];
                      all.area += areaOf(tile, poly);
                      all.polys.push_back(next);
                  });
            // joined to a large floor: it is one
            if (regions[last(region)].large)
                break;
        }
        std::size_t const all = last(region);
        regions[all].large |= regions[region].large;
    };

    // Each patch of closed ground, and the floors that meet it
    std::vector<std::vector<std::size_t>> beside;
    std::unordered_set<dtPolyRef> seen;
    for (dtPolyRef ref : underObjects)
    {
        if (!seen.insert(ref).second)
            continue;
        std::vector<dtPolyRef> patch = {ref};
        std::vector<std::size_t> meets;
        for (std::size_t i = 0; i < patch.size(); ++i)
            links(patch[i],
                  [&](dtPolyRef next, dtMeshTile const* tile, dtPoly const* poly)
                  {
                      if (!floor.passFilter(next, tile, poly))
                          return;
                      if (Holds(tile, poly))
                      {
                          if (seen.insert(next).second)
                              patch.push_back(next);
                          return;
                      }
                      if (!regionOf.count(next))
                          flood(next, tile, poly);
                      meets.push_back(regionOf.at(next));
                  });
        beside.push_back(std::move(meets));
    }

    // The floors that patches part, each such group together
    std::vector<std::size_t> group(regions.size());
    std::iota(group.begin(), group.end(), std::size_t(0));
    auto const groupOf = [&group](std::size_t region)
    {
        while (group[region] != region)
            region = group[region] = group[group[region]];
        return region;
    };
    for (std::vector<std::size_t> const& meets : beside)
        for (std::size_t region : meets)
            group[groupOf(last(region))] = groupOf(last(meets.front()));

    struct Rank
    {
        bool large = false;
        std::size_t largest = 0;
        double area = -1.0;
    };
    std::unordered_map<std::size_t, Rank> ranks;
    for (std::size_t region = 0; region < regions.size(); ++region)
    {
        if (last(region) != region)
            continue;
        Rank& rank = ranks[groupOf(region)];
        rank.large |= regions[region].large;
        if (regions[region].area > rank.area)
        {
            rank.largest = region;
            rank.area = regions[region].area;
        }
    }
    for (std::size_t region = 0; region < regions.size(); ++region)
    {
        if (last(region) != region || regions[region].large)
            continue;
        Rank const& rank = ranks[groupOf(region)];
        if (!rank.large && rank.largest == region)
            continue;
        for (dtPolyRef ref : regions[region].polys)
            Hold(mesh, ref);
        _pocketPolygons += regions[region].polys.size();
    }
}

void Closure::Hold(dtNavMesh const& mesh, dtPolyRef ref)
{
    dtMeshTile const* tile = nullptr;
    dtPoly const* poly = nullptr;
    mesh.getTileAndPolyByRefUnsafe(ref, &tile, &poly);
    std::vector<std::uint8_t>& polys = _tiles[static_cast<std::size_t>(tile - _firstTile)];
    polys.resize(static_cast<std::size_t>(tile->header->polyCount));
    polys[static_cast<std::size_t>(poly - tile->polys)] = 1;
}

bool Filter::Closes(dtNavMesh const& mesh, dtPolyRef ref) const
{
    dtMeshTile const* tile = nullptr;
    dtPoly const* poly = nullptr;
    return _closure && dtStatusSucceed(mesh.getTileAndPolyByRef(ref, &tile, &poly)) && Closes(tile, poly);
}

bool Filter::LeaveClosed(dtNavMesh const& mesh, dtNavMeshQuery const& query, float const* point, dtPolyRef& ref,
                         float* onPoly) const
{
    if (!Closes(mesh, ref))
        return true;

    // Outward over the closed polygons joined to the place's, the nearest first, until none left is nearer than the
    // open floor found. Floor that only a farther closed polygon leads to, though nearer in a straight line, lies
    // behind a wall or a gap: it is not looked for. The distance is in space: closed ground may lead up a stair.
    using Next = std::pair<float, dtPolyRef>;
    std::priority_queue<Next, std::vector<Next>, std::greater<Next>> open;
    std::unordered_set<dtPolyRef> seen{ref};
    open.push({0.0f, ref});
    float best = FLT_MAX;
    dtPolyRef found = 0;
    std::size_t visited = 0;
    while (!open.empty() && open.top().first < best && visited++ < MOST_CLOSED)
    {
        dtPolyRef const here = open.top().second;
        open.pop();
        dtMeshTile const* tile = nullptr;
        dtPoly const* poly = nullptr;
        mesh.getTileAndPolyByRefUnsafe(here, &tile, &poly);
        for (unsigned int link = poly->firstLink; link != DT_NULL_LINK; link = tile->links[link].next)
        {
            dtPolyRef const next = tile->links[link].ref;
            dtMeshTile const* nextTile = nullptr;
            dtPoly const* nextPoly = nullptr;
            if (!next || !seen.insert(next).second ||
                dtStatusFailed(mesh.getTileAndPolyByRef(next, &nextTile, &nextPoly)) ||
                nextPoly->getType() == DT_POLYTYPE_OFFMESH_CONNECTION ||
                !dtQueryFilter::passFilter(next, nextTile, nextPoly))
                continue;
            float at[3];
            if (dtStatusFailed(query.closestPointOnPoly(next, point, at, nullptr)))
                continue;
            float const off = dtVdist(at, point);
            if (Closes(nextTile, nextPoly))
                open.push({off, next});
            else if (off < best)
            {
                best = off;
                found = next;
                dtVcopy(onPoly, at);
            }
        }
    }

    ref = found;
    return found != 0;
}
}  // namespace Acore::EventFloor
