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

#include "MMapMgr.h"
#include "Config.h"
#include "Errors.h"
#include "EventTileSets.h"
#include "Log.h"
#include "MapDefines.h"
#include "Timer.h"
#include <algorithm>
#include <atomic>
#include <bitset>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <system_error>
#include <unordered_map>

namespace
{
    // The folders of event tiles the running events choose, largest set first (MMapMgr::SetRunningEvents). Written
    // once before the first map, read by the threads that create maps.
    std::vector<std::string> eventTileFolders;
    std::atomic<bool> wholeMeshRead = false;

    // The vessel meshes by display id. An entry without a mesh is a model that was asked for and has no usable file.
    std::mutex vesselNavMeshLock;
    std::unordered_map<uint32, std::shared_ptr<dtNavMesh const>> vesselNavMeshes;

    struct ConstNavMeshDeleter
    {
        void operator()(dtNavMesh const* navMesh) noexcept { dtFreeNavMesh(const_cast<dtNavMesh*>(navMesh)); }
    };

    // There is no .mmap for a vessel: its one tile carries the mesh's parameters and is loaded as a single-tile mesh.
    std::shared_ptr<dtNavMesh const> LoadVesselNavMesh(uint32 displayId)
    {
        std::string const fileName = Acore::StringFormat(MMAP::VESSEL_TILE_FILE_NAME_FORMAT, sConfigMgr->GetOption<std::string>("DataDir", "."), displayId);
        FILE* file = fopen(fileName.c_str(), "rb");
        if (!file)
        {
            // no file or no folder: the model has no mesh, its transports path as before
            LOG_DEBUG("maps", "MMAP:loadVessel: no vessel mesh file '{}'", fileName);
            return nullptr;
        }

        MmapTileHeader fileHeader;
        if (fread(&fileHeader, sizeof(MmapTileHeader), 1, file) != 1 || fileHeader.mmapMagic != MMAP_MAGIC ||
            fileHeader.dtVersion != uint32(DT_NAVMESH_VERSION) || fileHeader.mmapVersion != MMAP_VERSION || !fileHeader.size)
        {
            LOG_ERROR("maps", "MMAP:loadVessel: '{}' is refused: bad header, or built for Detour v{} by generator v{} (expected v{} and v{}). Transports of model {} path without a deck mesh",
                fileName, fileHeader.dtVersion, fileHeader.mmapVersion, uint32(DT_NAVMESH_VERSION), MMAP_VERSION, displayId);
            fclose(file);
            return nullptr;
        }

        unsigned char* data = (unsigned char*)dtAlloc(fileHeader.size, DT_ALLOC_PERM);
        ASSERT(data);

        std::size_t const result = fread(data, fileHeader.size, 1, file);
        fclose(file);
        if (!result)
        {
            LOG_ERROR("maps", "MMAP:loadVessel: '{}' is refused: its data is shorter than its header says. Transports of model {} path without a deck mesh", fileName, displayId);
            dtFree(data);
            return nullptr;
        }

        dtNavMesh* mesh = dtAllocNavMesh();
        ASSERT(mesh);

        // on success the mesh owns the data and frees it with itself; a refused tile was never taken over
        if (dtStatusFailed(mesh->init(data, int(fileHeader.size), DT_TILE_FREE_DATA)))
        {
            LOG_ERROR("maps", "MMAP:loadVessel: '{}' is refused: it does not load as a single-tile navmesh. Transports of model {} path without a deck mesh", fileName, displayId);
            dtFreeNavMesh(mesh);
            dtFree(data);
            return nullptr;
        }

        // Detour clips every polygon query to the tile's bounds. The generator writes the model's height range there,
        // and Recast rounds a walkable span up by up to a cell, so a deck polygon can lie above the tile's top (2454,
        // 7452, 7648) and a query for a point on it misses it. The top is raised to the tile's highest vertex. Only
        // the top: the bounding volume tree is quantised from the bottom, which stays.
        if (dtMeshTile const* tile = static_cast<dtNavMesh const*>(mesh)->getTile(0); tile && tile->header)
        {
            dtMeshHeader* header = tile->header;
            for (int i = 0; i < header->vertCount; ++i)
                header->bmax[1] = std::max(header->bmax[1], tile->verts[i * 3 + 1]);

            for (int i = 0; i < header->detailVertCount; ++i)
                header->bmax[1] = std::max(header->bmax[1], tile->detailVerts[i * 3 + 1]);
        }

        LOG_DEBUG("maps", "MMAP:loadVessel: Loaded vessel mesh {:05}.mmtile", displayId);
        return std::shared_ptr<dtNavMesh const>(mesh, ConstNavMeshDeleter());
    }
}

namespace MMAP
{
    // ######################## MMapMgr ########################
    std::shared_ptr<dtNavMesh> MMapMgr::LoadNavMesh(uint32 mapId)
    {
        // load and init dtNavMesh - read parameters from file
        std::string fileName = Acore::StringFormat(MAP_FILE_NAME_FORMAT, sConfigMgr->GetOption<std::string>("DataDir", "."), mapId);

        FILE* file = fopen(fileName.c_str(), "rb");
        if (!file)
        {
            LOG_DEBUG("maps", "MMAP:loadMapData: Error: Could not open mmap file '{}'", fileName);
            return nullptr;
        }

        dtNavMeshParams params;
        uint32 count = uint32(fread(&params, sizeof(dtNavMeshParams), 1, file));
        fclose(file);
        if (count != 1)
        {
            LOG_DEBUG("maps", "MMAP:loadMapData: Error: Could not read params from file '{}'", fileName);
            return nullptr;
        }

        dtNavMesh* mesh = dtAllocNavMesh();
        ASSERT(mesh);
        if (DT_SUCCESS != mesh->init(&params))
        {
            dtFreeNavMesh(mesh);
            LOG_ERROR("maps", "MMAP:loadMapData: Failed to initialize dtNavMesh for mmap {:03} from file {}", mapId, fileName);
            return nullptr;
        }

        LOG_DEBUG("maps", "MMAP:loadMapData: Loaded {:03}.mmap", mapId);

        std::shared_ptr<dtNavMesh> navMesh = std::shared_ptr<dtNavMesh>(mesh, NavMeshDeleter());
        return navMesh;
    }

    uint32 MMapMgr::packTileID(int32 x, int32 y)
    {
        return uint32(x << 16 | y);
    }

    void MMapMgr::SetRunningEvents(std::vector<uint32> const& events)
    {
        if (wholeMeshRead)
            LOG_ERROR("server.loading", "MMAP: a map's mesh was read before the running events were known: it holds "
                      "the normal tiles whatever runs");

        std::string const folder =
            Acore::StringFormat("{}/mmaps/events", sConfigMgr->GetOption<std::string>("DataDir", "."));
        std::vector<std::string> names;
        std::error_code error;
        for (std::filesystem::directory_iterator it(folder, error), end; !error && it != end; it.increment(error))
            if (it->is_directory(error))
                names.push_back(it->path().filename().string());

        eventTileFolders.clear();
        if (names.empty())
        {
            LOG_DEBUG("maps", "MMAP: the dataset has no event tiles");
            return;
        }

        std::string list;
        for (std::string const& set : Acore::EventTiles::RunningSets(names, events))
        {
            eventTileFolders.push_back(Acore::StringFormat("{}/{}", folder, set));
            list += (list.empty() ? "" : ", ") + set;
        }

        LOG_INFO("server.loading", "MMAP: event tile sets for the running events: {}", list.empty() ? "none" : list);
    }

    bool MMapMgr::LoadTile(dtNavMesh* navMesh, uint32 mapId, int32 x, int32 y, std::string const& folder)
    {
        std::string const fileName = Acore::StringFormat("{}/{:03}{:02}{:02}.mmtile", folder, mapId, x, y);
        FILE* file = fopen(fileName.c_str(), "rb");
        if (!file)
        {
            LOG_DEBUG("maps", "MMAP:loadMap: Could not open mmtile file '{}'", fileName);
            return false;
        }

        // read header
        MmapTileHeader fileHeader;
        if (fread(&fileHeader, sizeof(MmapTileHeader), 1, file) != 1 || fileHeader.mmapMagic != MMAP_MAGIC)
        {
            LOG_ERROR("maps", "MMAP:loadMap: Bad header in mmap {:03}{:02}{:02}.mmtile", mapId, x, y);
            fclose(file);
            return false;
        }

        if (fileHeader.mmapVersion != MMAP_VERSION)
        {
            LOG_ERROR("maps", "MMAP:loadMap: {:03}{:02}{:02}.mmtile was built with generator v{}, expected v{}",
                           mapId, x, y, fileHeader.mmapVersion, MMAP_VERSION);
            fclose(file);
            return false;
        }

        unsigned char* data = (unsigned char*)dtAlloc(fileHeader.size, DT_ALLOC_PERM);
        ASSERT(data);

        std::size_t result = fread(data, fileHeader.size, 1, file);
        if (!result)
        {
            LOG_ERROR("maps", "MMAP:loadMap: Bad header or data in mmap {:03}{:02}{:02}.mmtile", mapId, x, y);
            fclose(file);
            return false;
        }

        fclose(file);

        dtTileRef tileRef = 0;

        // Detour reads a polygon's detail mesh without asking whether the tile has one (findNearestPoly,
        // getPolyHeight). A tile that dtCreateNavMeshData wrote has one per polygon that is no off-mesh connection, a
        // fan where the generator gave none; a tile written any other way without them is not loaded (pathing
        // PA115d2).
        dtMeshHeader const* written = (dtMeshHeader const*)data;
        if (written->detailMeshCount + written->offMeshConCount != written->polyCount)
        {
            LOG_ERROR("maps",
                      "MMAP:loadMap: {:03}{:02}{:02}.mmtile has {} detail meshes for {} polygons, {} of them off-mesh "
                      "connections: not loaded",
                      mapId, x, y, written->detailMeshCount, written->polyCount, written->offMeshConCount);
            dtFree(data);
            return false;
        }

        // memory allocated for data is now managed by detour, and will be deallocated when the tile is removed
        if (dtStatusSucceed(navMesh->addTile(data, fileHeader.size, DT_TILE_FREE_DATA, 0, &tileRef)))
        {
            dtMeshHeader* header = (dtMeshHeader*)data;
            LOG_DEBUG("maps", "MMAP:loadMap: Loaded mmtile {:03}[{:02},{:02}] into {:03}[{:02},{:02}]", mapId, x, y, mapId, header->x, header->y);
            return true;
        }

        LOG_ERROR("maps", "MMAP:loadMap: Could not load {:03}{:02}{:02}.mmtile into navmesh", mapId, x, y);
        dtFree(data);
        return false;
    }

    static dtQueryFilter CornerFloorFilter()
    {
        dtQueryFilter filter;
        filter.setIncludeFlags(CORNER_FLOOR_INCLUDE);
        filter.setExcludeFlags(CORNER_FLOOR_EXCLUDE);
        return filter;
    }

    MeshTables::MeshTables(dtNavMesh const& mesh, uint32 mapId)
        : mapId(mapId),
          rims(Acore::CornerPath::BuildRims(mesh)),
          floors(mesh, NAV_KINDS),
          cornerFloor(floors.Of(CORNER_FLOOR_INCLUDE)),
          events(CornerFloorFilter())
    {
    }

    Acore::CornerPath::Pieces const& MeshTables::BuildFloor(uint16 kinds) const
    {
        // Two threads that ask for a new floor together both come here: one floods the mesh, the other waits for it
        uint32 const startMs = getMSTime();
        Acore::CornerPath::Pieces const& pieces = floors.Of(kinds);
        LOG_INFO("maps", "MMAP: map {:03} floor {:#04x}: pieces over {} polygons, {} KiB ({} ms)", mapId, kinds,
                 pieces.PolygonCount(), pieces.Bytes() / 1024, GetMSTimeDiffToNow(startMs));
        return pieces;
    }

    std::shared_ptr<MeshTables const> MMapMgr::LoadWholeMesh(dtNavMesh* navMesh, uint32 mapId)
    {
        uint32 const startMs = getMSTime();
        std::bitset<64 * 64> tiles;
        uint32 tileCount = 0;
        uint32 versionCount = 0;
        wholeMeshRead = true;

        // the folder is listed once: a map's tiles are the files MMMXXYY.mmtile of its id
        std::string const folder = Acore::StringFormat("{}/mmaps", sConfigMgr->GetOption<std::string>("DataDir", "."));
        std::string const prefix = Acore::StringFormat("{:03}", mapId);
        std::error_code error;
        for (std::filesystem::directory_iterator it(folder, error), end; !error && it != end; it.increment(error))
        {
            std::string const name = it->path().filename().string();
            if (name.size() != 14 || prefix.size() != 3 || name.compare(0, 3, prefix) != 0 ||
                name.compare(7, 7, ".mmtile") != 0 ||
                !std::all_of(name.begin() + 3, name.begin() + 7, [](unsigned char c) { return std::isdigit(c) != 0; }))
                continue;

            uint32 const x = uint32(name[3] - '0') * 10 + uint32(name[4] - '0');
            uint32 const y = uint32(name[5] - '0') * 10 + uint32(name[6] - '0');
            if (x >= 64 || y >= 64)
                continue;

            // the first chosen event folder that holds the tile, else the normal one
            auto const version = std::find_if(eventTileFolders.begin(), eventTileFolders.end(),
                [&name](std::string const& set) { std::error_code none; return std::filesystem::exists(set + "/" + name, none); });
            bool const isVersion = version != eventTileFolders.end();
            if (!LoadTile(navMesh, mapId, int32(x), int32(y), isVersion ? *version : folder))
                continue;

            if (isVersion)
                ++versionCount;

            tiles.set(x * 64 + y);
            ++tileCount;
        }

        // the tables after the tiles: they describe the mesh as it stays
        uint32 const loadMs = GetMSTimeDiffToNow(startMs);
        std::shared_ptr<MeshTables> tables = std::make_shared<MeshTables>(*navMesh, mapId);
        tables->tiles = tiles;
        tables->tileCount = tileCount;
        if (!tileCount)
            return tables;

        if (versionCount)
            LOG_INFO("server.loading", "MMAP: map {:03}: {} version tiles for the running events", mapId, versionCount);

        std::ifstream events(
            Acore::StringFormat(EVENTS_FILE_NAME_FORMAT, sConfigMgr->GetOption<std::string>("DataDir", "."), mapId));
        std::string fault;
        if (!events)
            LOG_DEBUG("maps", "MMAP: map {:03} has no event floor", mapId);
        else if (tables->events.Load(events, *navMesh, mapId, fault))
            LOG_INFO("maps", "MMAP: map {:03}: game events close {} floor polygons", mapId,
                     tables->events.PolygonCount());
        else
            LOG_ERROR("maps", "MMAP: map {:03}: its events file is refused, ways lead through event objects: {}", mapId,
                      fault);

        LOG_INFO("maps",
                 "MMAP: map {:03} holds all its {} tiles ({} ms); corner tables over {} floor polygons, {} KiB "
                 "({} ms)",
                 mapId, tileCount, loadMs, tables->cornerFloor.PolygonCount(), tables->cornerFloor.Bytes() / 1024,
                 GetMSTimeDiffToNow(startMs) - loadMs);
        // built here, where the map's creation waits anyway: the first search on them finds them made
        (void)tables->Floor(WALKER_FLOOR);
        (void)tables->Floor(WALKER_SWIMMER_FLOOR);
        if (std::size_t const mixed = tables->floors.MixedPolygons())
            LOG_ERROR("maps",
                      "MMAP: map {:03} has {} polygons of several kinds or of a kind that is not NavTerrain's: on "
                      "them a unit's floor is not its filter's",
                      mapId, mixed);

        return tables;
    }

    ManagedNavMeshQuery MMapMgr::CreateNavMeshQuery(dtNavMesh const* navMesh)
    {
        // allocate mesh query
        dtNavMeshQuery* query = dtAllocNavMeshQuery();
        ASSERT(query);

        if (dtStatusFailed(query->init(navMesh, SURFACE_QUERY_NODES)))
        {
            dtFreeNavMeshQuery(query);
            return nullptr;
        }

        ManagedNavMeshQuery navMeshQuery = ManagedNavMeshQuery(query);
        return navMeshQuery;
    }

    std::shared_ptr<dtNavMesh const> MMapMgr::GetVesselNavMesh(uint32 displayId)
    {
        //! Critical section, thread safe access: transports are created at startup and on any map's grid load
        std::lock_guard<std::mutex> lock(vesselNavMeshLock);

        auto itr = vesselNavMeshes.find(displayId);
        if (itr == vesselNavMeshes.end())
            itr = vesselNavMeshes.emplace(displayId, LoadVesselNavMesh(displayId)).first;

        return itr->second;
    }
}
