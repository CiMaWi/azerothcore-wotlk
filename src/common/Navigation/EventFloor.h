/*
 * Copyright (C) 2016+     AzerothCore <www.azerothcore.org>, released under GNU
 * GPL v2 license, you may redistribute it and/or modify it under version 2 of
 * the License, or (at your option), any later version.
 */

#ifndef _ACORE_EVENT_FLOOR_H
#define _ACORE_EVENT_FLOOR_H

// Floor under the objects of game events (pathing-2 PB36): a tent, a stall, a bonfire that stands only while its event
// runs. The mesh holds the floor under them cut out along their outlines, as polygons of a kind of their own (FLAG),
// joined to the floor round them. They are floor like any other for whoever's filter includes the kind, until an event
// that sets an object there runs: then Filter refuses them, and a way goes round the object.
//
// - Table: which events close which polygon, from the file mmaps/<map>.events beside the tiles. Read once with the
//   mesh, never changed afterwards, so any thread reads it.
// - SetRunning / Running: the events that run now. The world thread writes them (GameEventMgr); any thread reads.
// - Closure: the polygons that are no floor while a set of events runs: the floor under their objects, and the pockets,
//   floor that the objects cut off from the rest (the middle of a ring of stalls). A pocket counts as ground under the
//   objects: else a unit in it could go nowhere, and a search for a goal in it would try the whole map before it gives
//   up. Of the floors that closed ground parts, the large ones stay floor, or the largest when none is large.
// - Filter: a search's floor. It takes the running events once, when it is made, so that one search sees one world.
//
// The pieces of a floor (CornerPath::Pieces) are built with the event floor open: where objects part two large floors,
// they promise a way that the search does not find.
//
// Needs Detour alone (the hub's corner.exe builds it beside CornerPath).

#include <array>
#include <cstddef>
#include <cstdint>
#include <istream>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "DetourNavMesh.h"
#include "DetourNavMeshQuery.h"

namespace Acore::EventFloor
{
// The polygons' kind: NavTerrain's NAV_EVENT_FLOOR
constexpr unsigned short FLAG = 0x80;

// Event ids are game_event.eventEntry, a tinyint
constexpr unsigned int MAX_EVENTS = 256;

struct EventSet
{
    std::array<std::uint64_t, MAX_EVENTS / 64> bits{};

    void Set(unsigned int event) { bits[event / 64] |= std::uint64_t(1) << (event % 64); }
    EventSet Common(EventSet const& other) const
    {
        EventSet common;
        for (std::size_t i = 0; i < bits.size(); ++i)
            common.bits[i] = bits[i] & other.bits[i];
        return common;
    }
    bool Meets(EventSet const& other) const { return Common(other) != EventSet(); }
    bool operator==(EventSet const& other) const = default;
};

// Written on the world thread where an event's objects are spawned and removed. An id out of range is left out.
void SetRunning(unsigned int event, bool running);
EventSet Running();

// What is no floor of a mesh while a set of events runs. Made once per set, then only read.
class Closure
{
public:
    // floor: the floor whose pockets are looked for
    Closure(dtNavMesh const& mesh, dtQueryFilter const& floor, std::vector<dtPolyRef> const& underObjects);

    bool Holds(dtMeshTile const* tile, dtPoly const* poly) const
    {
        std::vector<std::uint8_t> const& polys = _tiles[static_cast<std::size_t>(tile - _firstTile)];
        return !polys.empty() && polys[static_cast<std::size_t>(poly - tile->polys)];
    }
    std::size_t PocketPolygons() const { return _pocketPolygons; }

    // A floor of this many polygons is large: never a pocket
    static constexpr std::size_t LARGE_FLOOR = 2048;

private:
    void Hold(dtNavMesh const& mesh, dtPolyRef ref);

    dtMeshTile const* _firstTile;
    std::vector<std::vector<std::uint8_t>> _tiles;  // by tile slot, then by polygon; empty for a tile without any
    std::size_t _pocketPolygons = 0;
};

// The events of a mesh's event floor. It refers to the mesh, so its owner keeps the two together.
class Table
{
public:
    // floor: the floor whose pockets the closures find (Closure): the bots'
    explicit Table(dtQueryFilter const& floor) : _floor(floor) {}

    // Reads the file of the map (tools/nav/event-floor.js writes it) for a mesh that holds all its tiles. False, with
    // the fault and an empty table, when the file does not fit the mesh: another map, a tile the mesh does not hold or
    // with another number of ground polygons, a polygon that is no event floor.
    bool Load(std::istream& in, dtNavMesh const& mesh, unsigned int mapId, std::string& fault);
    // One polygon closed while any of the events runs. False when it is no event floor of the mesh.
    bool Add(dtNavMesh const& mesh, dtPolyRef ref, EventSet const& events);

    std::size_t PolygonCount() const { return _rows.size(); }
    // What is closed while these events run; nullptr for nothing. Any thread: the first search after an event began or
    // ended makes it (one pass over the map's event floor), the others take it.
    std::shared_ptr<Closure const> ClosureOf(EventSet const& running) const;

private:
    struct Made
    {
        std::mutex lock;
        EventSet events;
        std::shared_ptr<Closure const> closure;
    };

    dtQueryFilter _floor;
    dtNavMesh const* _mesh = nullptr;
    std::vector<std::pair<dtPolyRef, EventSet>> _rows;
    EventSet _all;
    std::shared_ptr<Made> _made = std::make_shared<Made>();
};

// The floor of the flags given, less what the running events close. A copy keeps both.
class Filter : public dtQueryFilter
{
public:
    // table: the mesh's, or nullptr for one without
    Filter(dtQueryFilter const& flags, Table const* table) : Filter(flags, table, Running()) {}
    Filter(dtQueryFilter const& flags, Table const* table, EventSet const& running)
        : dtQueryFilter(flags), _closure(table ? table->ClosureOf(running) : nullptr)
    {
    }

    bool passFilter(dtPolyRef const ref, dtMeshTile const* tile, dtPoly const* poly) const override
    {
        return dtQueryFilter::passFilter(ref, tile, poly) && !Closes(tile, poly);
    }

    // Whether any floor of the mesh is closed now; false makes it the plain filter of its flags
    bool Closing() const { return _closure != nullptr; }
    bool Closes(dtMeshTile const* tile, dtPoly const* poly) const { return _closure && _closure->Holds(tile, poly); }
    bool Closes(dtNavMesh const& mesh, dtPolyRef ref) const;
    // The same flags with nothing closed
    dtQueryFilter Open() const { return *this; }

    // A place under an object: the polygon a point stands on, found with Open(), becomes the nearest place on open
    // floor, and onPoly the point there. The open floor is the floor that meets the closed ground round the place,
    // never another storey's. True and nothing changed for a place that is not closed; false when no floor meets the
    // closed ground, or none within MOST_CLOSED polygons of it.
    bool LeaveClosed(dtNavMesh const& mesh, dtNavMeshQuery const& query, float const* point, dtPolyRef& ref,
                     float* onPoly) const;
    static constexpr std::size_t MOST_CLOSED = 4096;

private:
    std::shared_ptr<Closure const> _closure;
};
}  // namespace Acore::EventFloor

#endif  // _ACORE_EVENT_FLOOR_H
