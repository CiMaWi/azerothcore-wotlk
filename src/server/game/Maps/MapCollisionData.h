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

#ifndef MAP_COLLISION_DATA_H
#define MAP_COLLISION_DATA_H

#include "DynamicTree.h"
#include "MapTree.h"
#include "MMapMgr.h"
#include "IVMapMgr.h"
#include <unordered_map>

class Map;

namespace Acore::WaterBoxes
{
    class Water;
}

namespace VMAP
{
    enum class ModelIgnoreFlags : uint32;
}

// Simple wrappers for vmap static & dynamic trees to enable clear separation of use for increased readability
class StaticVMapCollisionData
{
    friend class MapCollisionData;

public:
    StaticVMapCollisionData(uint32 mapId) : _mapId(mapId) {}

    bool isInLineOfSight(float x1, float y1, float z1, float x2, float y2, float z2, VMAP::ModelIgnoreFlags ignoreFlags) const;
    bool GetObjectHitPos(float x1, float y1, float z1, float x2, float y2, float z2, float& rx, float& ry, float& rz, float modifyDist) const;
    float getHeight(float x, float y, float z, float maxSearchDist) const;
    bool GetAreaAndLiquidData(float x, float y, float z, Optional<uint8> reqLiquidType, VMAP::AreaAndLiquidData& data) const;
protected:
    // _staticTree is a shared_ptr as it will point to a parent maps static tree (if exists) to save on memory
    std::shared_ptr<VMAP::StaticMapTree> _staticTree;
    uint32 _mapId;
};

class DynamicVMapCollisionData : public DynamicMapTree
{
public:
    bool GetObjectHitPos(uint32 phasemask, float x1, float y1, float z1, float x2, float y2, float z2, float& rx, float& ry, float& rz, float modifyDist) const;
};

class MMapData
{
    friend class MapCollisionData;

public:
    dtNavMesh const* GetNavMesh() const { return _navMesh.get(); }
    // The mesh's tables for the corner search (MMAP::MeshTables); null on a map without a mesh or with path finding
    // off, and on a map made while the server loads, until StartSystem names the running events and loads its mesh.
    // A loaded mesh holds every tile of the map and is never changed (pathing PA115a).
    MMAP::MeshTables const* GetMeshTables() const { return _meshTables.get(); }
    dtNavMeshQuery const* GetNavMeshQuery();
    // The query on a vessel's mesh (MMapMgr::GetVesselNavMesh) for this map, made on the first request. A vessel
    // sails from map to map, so the query is taken from the map the asking unit is on, at each request.
    dtNavMeshQuery const* GetVesselNavMeshQuery(uint32 displayId, std::shared_ptr<dtNavMesh const> const& navMesh);

protected:
    struct VesselNavMeshQuery
    {
        // keeps the mesh the query reads alive for as long as the query
        std::shared_ptr<dtNavMesh const> NavMesh;
        MMAP::ManagedNavMeshQuery Query;
    };

    // _navMesh is a shared_ptr as it will point to a parent maps nav mesh (if exists) to save on memory
    std::shared_ptr<dtNavMesh> _navMesh;
    // shared with the parent map like the mesh they describe
    std::shared_ptr<MMAP::MeshTables const> _meshTables;
    // navMeshQuery is not thread safe and needs its own instance per map
    MMAP::ManagedNavMeshQuery _navMeshQuery;
    // the same holds on a vessel's mesh: one query per map and vessel model (display id)
    std::unordered_map<uint32, VesselNavMeshQuery> _vesselNavMeshQueries;
};

// Map collision data holders (dynamic&static vmap, mmaps)
class MapCollisionData
{
public:
    MapCollisionData(Map const& map, Map const* parentMap);
    ~MapCollisionData() = default;

    // The base map's whole mesh, unless it has it already. The map's creation asks for it; for a map created before
    // the start's events are known GameEventMgr::StartSystem asks again (MMAP::MMapMgr::LoadWholeMesh).
    void LoadMesh();
    int LoadVMapTile(uint32 tileX, uint32 tileY);
    int LoadMMapTile(uint32 tileX, uint32 tileY);

    DynamicVMapCollisionData& GetDynamicTree() { return _dynamicVMapData; }
    DynamicVMapCollisionData const& GetDynamicTree() const { return _dynamicVMapData; }
    StaticVMapCollisionData& GetStaticTree() { return _staticVMapData; }
    StaticVMapCollisionData const& GetStaticTree() const { return _staticVMapData; }
    MMapData& GetMMapData() { return _mmapData; }
    MMapData const& GetMMapData() const { return _mmapData; }
    // The map's water boxes; null where the data folder holds none for it. Never changed: any map thread may ask it.
    Acore::WaterBoxes::Water const* GetWater() const { return _water.get(); }

    std::shared_ptr<VMAP::StaticMapTree> const GetStaticTreeSharedPtr() const { return _staticVMapData._staticTree; }
    std::shared_ptr<dtNavMesh> const GetMMapNavMeshSharedPtr() const { return _mmapData._navMesh; }
    std::shared_ptr<MMAP::MeshTables const> const GetMMapMeshTablesSharedPtr() const { return _mmapData._meshTables; }
    std::shared_ptr<Acore::WaterBoxes::Water const> GetWaterSharedPtr() const { return _water; }

private:
    Map const& _map;

    DynamicVMapCollisionData _dynamicVMapData;
    StaticVMapCollisionData _staticVMapData;
    MMapData _mmapData;
    // shared with the parent map like the mesh
    std::shared_ptr<Acore::WaterBoxes::Water const> _water;
};

#endif
