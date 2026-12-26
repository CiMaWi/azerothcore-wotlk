/*
 * This file is part of the AzerothCore Project. See AUTHORS file for Copyright information
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT
 * ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
 * FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for
 * more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with this program. If not, see <http://www.gnu.org/licenses/>.
 */

#ifndef _MMAP_MANAGER_H
#define _MMAP_MANAGER_H

#include "Common.h"
#include "CornerPath.h"
#include "DetourAlloc.h"
#include "DetourExtended.h"
#include "DetourNavMesh.h"
#include "EventFloor.h"
#include "MapDefines.h"
#include <bitset>
#include <memory>
#include <string>
#include <vector>

//  memory management
inline void* dtCustomAlloc(std::size_t size, dtAllocHint /*hint*/)
{
    return (void*)new unsigned char[size];
}

inline void dtCustomFree(void* ptr)
{
    delete [] (unsigned char*)ptr;
}

//  move map related classes
namespace MMAP
{
    enum MMAP_LOAD_RESULT
    {
        MMAP_LOAD_RESULT_ERROR,
        MMAP_LOAD_RESULT_OK,
        MMAP_LOAD_RESULT_IGNORED,
    };

    // which game events close which polygons of the map's event floor (EventFloor.h); a map without any has no file
    static char const* const EVENTS_FILE_NAME_FORMAT = "{}/mmaps/{:03}.events";
    static char const* const MAP_FILE_NAME_FORMAT = "{}/mmaps/{:03}.mmap";
    static char const* const TILE_FILE_NAME_FORMAT = "{}/mmaps/{:03}{:02}{:02}.mmtile";
    // a vessel's tile: one navmesh per collision model (display id), written by the hub's tools/nav/vessel-navmesh.js
    static char const* const VESSEL_TILE_FILE_NAME_FORMAT = "{}/mmaps/vessels/{:05}.mmtile";
    // The node pool of a query (MMapMgr::CreateNavMeshQuery). No search runs on Detour's pools since the corner
    // search took every unit (pathing PA115d3); of the surface calls only Detour's floods take nodes from it
    // (findRandomPointAroundCircle for a random deck point), one per polygon they enter.
    constexpr uint16 SURFACE_QUERY_NODES = 1024;

    struct NavMeshDeleter
    {
        void operator()(dtNavMesh* navMesh) noexcept { dtFreeNavMesh(navMesh); }
    };

    struct NavMeshQueryDeleter
    {
        void operator()(dtNavMeshQuery* query) noexcept { dtFreeNavMeshQuery(query); }
    };

    using ManagedNavMeshQuery = std::unique_ptr<dtNavMeshQuery, NavMeshQueryDeleter>;

    // The moving floors (NAV_MOVING_FLOOR_*) are ground wherever ground is walked. While one is away from its rest,
    // the path search leaves it out for every unit but one standing on it (PathGenerator, pathing PA.42 item 4).
    constexpr uint16 NAV_MOVING_FLOORS = NAV_MOVING_FLOOR_1 | NAV_MOVING_FLOOR_2;
    static_assert(Acore::EventFloor::FLAG == NAV_EVENT_FLOOR, "the event floor's flag is NavTerrain's");
    // The floor of the units that walk by the corner search (CornerPath.h; today the bots, whose filter
    // PathGenerator::CreateFilter makes): ground, the moving floors, the event floor and water; magma, slime and steep
    // ground are walls.
    constexpr uint16 CORNER_FLOOR_INCLUDE = NAV_GROUND | NAV_WATER | NAV_MOVING_FLOORS | NAV_EVENT_FLOOR;
    constexpr uint16 CORNER_FLOOR_EXCLUDE = NAV_MAGMA | NAV_SLIME | NAV_GROUND_STEEP;
    // The kinds of polygon a mesh holds: each polygon carries one of these bits (its NavTerrain). A unit's floor is
    // the set of kinds its filter lets pass (Acore::CornerPath::Floors; pathing PA115d1).
    constexpr uint16 NAV_KINDS =
        NAV_GROUND | NAV_MAGMA | NAV_SLIME | NAV_WATER | NAV_GROUND_STEEP | NAV_MOVING_FLOORS | NAV_EVENT_FLOOR;
    // The floors every map has at once: a creature that walks, and one that also enters water (a real player's too)
    constexpr uint16 WALKER_FLOOR = NAV_GROUND | NAV_GROUND_STEEP | NAV_MOVING_FLOORS | NAV_EVENT_FLOOR;
    constexpr uint16 WALKER_SWIMMER_FLOOR = WALKER_FLOOR | NAV_WATER | NAV_MAGMA;
    static_assert(CORNER_FLOOR_EXCLUDE == (NAV_KINDS & ~CORNER_FLOOR_INCLUDE),
                  "the bots' filter must be their floor's own (Acore::CornerPath::Floors::SetFlags)");

    // What a map's mesh has besides its tiles once all of them are loaded (MMapMgr::LoadWholeMesh, pathing PA115a),
    // for the corner search: which tile files it took, the tiles' border vertices (the same for every filter), the
    // pieces of its floors, and which game events close which of its polygons. Made once the mesh holds its tiles,
    // before any reader sees it; the mesh never changes afterwards, and of the tables only the floors grow: the bots'
    // floor and the two above are built at once, any other when a unit first searches on it (one flood of the mesh on
    // that unit's thread, logged). Any thread may read it. It refers to the mesh, so its owner keeps the two together.
    struct MeshTables
    {
        MeshTables(dtNavMesh const& mesh, uint32 mapId);

        uint32 const mapId;
        std::bitset<64 * 64> tiles;  // by file name MMMXXYY.mmtile: bit XX * 64 + YY
        uint32 tileCount = 0;
        Acore::CornerPath::Rims const rims;
        Acore::CornerPath::Floors const floors;
        Acore::CornerPath::Pieces const& cornerFloor;  // the bots' floor: floors' CORNER_FLOOR_INCLUDE
        Acore::EventFloor::Table events;                // empty on a map without event floor

        [[nodiscard]] bool HasTile(uint32 x, uint32 y) const { return x < 64 && y < 64 && tiles.test(x * 64 + y); }
        // The pieces of the floor of these kinds (Acore::CornerPath::Floors::KindsOf)
        [[nodiscard]] Acore::CornerPath::Pieces const& Floor(uint16 kinds) const
        {
            Acore::CornerPath::Pieces const* built = floors.Built(kinds);
            return built ? *built : BuildFloor(kinds);
        }

    private:
        Acore::CornerPath::Pieces const& BuildFloor(uint16 kinds) const;
    };

    class MMapMgr
    {
    public:
        MMapMgr() = default;
        ~MMapMgr() = default;

        static std::shared_ptr<dtNavMesh> LoadNavMesh(uint32 mapId);
        // The game events that run at this start decide which version each tile is read in (EventTileSets.h): the
        // folders mmaps/events/<set> whose events all run, before mmaps/. Called once, by
        // GameEventMgr::StartSystem, before the map threads run; they read the answer freely. A later
        // .event start or stop changes spawns, never a mesh: the next start does.
        static void SetRunningEvents(std::vector<uint32> const& events);
        // The tile file MMMXXYY.mmtile of this folder, added to the mesh
        static bool LoadTile(dtNavMesh* navMesh, uint32 mapId, int32 x, int32 y, std::string const& folder);
        // Every tile file of the map loaded into its mesh, then the tables over them. For a map's creation only: it
        // reads the disk (map 0: 515 tiles, 0.9 GB) and walks every polygon twice. The mesh must hold no tile yet
        // and have no reader; afterwards nothing changes it, so a search on it needs no lock and "no way" is true
        // for the whole map, not for the tiles some grid happened to load.
        // Null, and nothing read, before SetRunningEvents: a map that a loading step creates earlier waits for its mesh
        // (MapCollisionData::LoadMesh).
        static std::shared_ptr<MeshTables const> LoadWholeMesh(dtNavMesh* navMesh, uint32 mapId);
        // A query on navMesh for the surface (nearest polygon, heights, ray, a random point), with a node pool of
        // SURFACE_QUERY_NODES
        static ManagedNavMeshQuery CreateNavMeshQuery(dtNavMesh const* navMesh);

        // The deck's navmesh of a vessel (a transport's collision model), in the model's own coordinates: for a
        // transport of size 1 a mesh point is a passenger offset. One mesh per display id for the whole server,
        // read from its file on the first request and never changed afterwards, so every map's thread may read it.
        // Empty for a model without a usable file; that answer is remembered, the disk is asked once per model.
        // Takes a lock and may read the disk: for the creation of a transport, not for a path request.
        static std::shared_ptr<dtNavMesh const> GetVesselNavMesh(uint32 displayId);

    private:
        static uint32 packTileID(int32 x, int32 y);
    };
}

#endif
