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

#include "MapBuilder.h"
#include <DetourCommon.h>
#include <DetourNavMesh.h>
#include <DetourNavMeshBuilder.h>
#include <DetourNavMeshQuery.h>
#include <RecastAlloc.h>
#include "IntermediateValues.h"
#include "MapDefines.h"
#include "MapTree.h"
#include "MeshBorders.h"
#include "MeshFaces.h"
#include "MeshRules.h"
#include "MeshTiles.h"
#include "MMapMgr.h"
#include "ModelInstance.h"
#include "PathCommon.h"
#include "StringFormat.h"
#include "VMapDefinitions.h"
#include "VMapMgr2.h"
#include "WorldModel.h"
#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <unordered_map>

namespace MMAP
{
    // the rules of what is floor and of which kind are MeshRules.h's, shared with the staged build
    static_assert(MeshRules::AREA_GROUND == NAV_GROUND && MeshRules::AREA_MAGMA == NAV_MAGMA &&
                  MeshRules::AREA_SLIME == NAV_SLIME && MeshRules::AREA_WATER == NAV_WATER &&
                  MeshRules::AREA_STEEP == NAV_GROUND_STEEP, "MeshRules' area ids are NavTerrain's");

    TileBuilder::TileBuilder(MapBuilder* mapBuilder, bool skipLiquid) :
            m_mapBuilder(mapBuilder),
            m_terrainBuilder(nullptr),
            m_rcContext(nullptr)
    {
        m_terrainBuilder = new TerrainBuilder(m_mapBuilder->getConfig().DataDirPath(), skipLiquid);
        m_rcContext = new rcContext(false);
    }

    TileBuilder::~TileBuilder()
    {
        delete m_terrainBuilder;
        delete m_rcContext;
    }

    MapBuilder::MapBuilder(Config* config) :
        m_skipLiquid(config->ShouldSkipLiquid()),
        m_config(config)
    {
        m_terrainBuilder = new TerrainBuilder(config->DataDirPath(), config->ShouldSkipLiquid());
    }

    /**************************************************************************/
    MapBuilder::~MapBuilder()
    {
        delete m_terrainBuilder;
    }

    /**************************************************************************/
    // A vessel (a transport's collision model) gets a navmesh of its own: the model's triangles, untransformed, all as
    // ground, with the global meshSettings. Recast's (rx, ry, rz) is the model's (y, z, x), so a mesh point read as
    // (rz, rx, ry) is a point in the model's frame: for a transport of size 1, a passenger offset.
    void MapBuilder::buildVessels(char const* listFile)
    {
        // the list's first column is the display id; its header and '#' lines start with no digit
        std::vector<uint32> displayIds;
        std::ifstream list(listFile);
        if (!list)
            printf("Cannot read the vessel list %s\n", listFile);

        std::string line;
        while (std::getline(list, line))
            if (!line.empty() && std::isdigit(static_cast<unsigned char>(line[0])))
                displayIds.push_back(static_cast<uint32>(std::stoul(line)));

        // the server's model for a display id (LoadGameObjectModelList): the name and the WMO flag
        struct VesselModel
        {
            std::string name;
            bool isWmo;
        };

        std::unordered_map<uint32, VesselModel> models;
        std::filesystem::path const vmapsPath(m_config->VMapsPath());
        std::string const modelListPath = (vmapsPath / VMAP::GAMEOBJECT_MODELS).string();
        if (FILE* modelList = fopen(modelListPath.c_str(), "rb"))
        {
            char magic[8];
            if (fread(magic, 1, 8, modelList) == 8 && !memcmp(magic, VMAP::VMAP_MAGIC, 8))
            {
                uint32 displayId, nameLength;
                uint8 isWmo;
                char name[500];
                G3D::Vector3 bounds[2];
                while (fread(&displayId, sizeof(uint32), 1, modelList) == 1
                       && fread(&isWmo, sizeof(uint8), 1, modelList) == 1
                       && fread(&nameLength, sizeof(uint32), 1, modelList) == 1 && nameLength < sizeof(name)
                       && fread(name, sizeof(char), nameLength, modelList) == nameLength
                       && fread(bounds, sizeof(G3D::Vector3), 2, modelList) == 2)
                    models.emplace(displayId, VesselModel{std::string(name, nameLength), isWmo != 0});
            }

            fclose(modelList);
        }

        printf("Building %u vessel meshes, %u models in %s\n", uint32(displayIds.size()), uint32(models.size()),
               modelListPath.c_str());
        std::filesystem::create_directories(std::filesystem::path(m_config->MMapsPath()) / "vessels");

        TileBuilder tileBuilder(this, true);
        uint32 built = 0;
        for (uint32 displayId : displayIds)
        {
            auto const it = models.find(displayId);
            if (it == models.end())
            {
                printf("[Vessel %05u]: no row in %s\n", displayId, VMAP::GAMEOBJECT_MODELS);
                continue;
            }

            VesselModel const& model = it->second;
            std::string const modelPath = (vmapsPath / (model.name + ".vmo")).string();
            WorldModel worldModel;
            if (!worldModel.readFile(modelPath))
            {
                printf("[Vessel %05u]: cannot read %s\n", displayId, modelPath.c_str());
                continue;
            }

            // the server loads the model as WMO or M2 by the list's flag (GameObjectModel::initialize); M2 triangles
            // are reversed as the map build does
            bool const nameIsM2 = model.name.find(".m2") != std::string::npos
                                  || model.name.find(".M2") != std::string::npos;
            if (nameIsM2 == model.isWmo)
                printf("[Vessel %05u]: %s is flagged %s in %s\n", displayId, model.name.c_str(),
                       model.isWmo ? "WMO" : "M2", VMAP::GAMEOBJECT_MODELS);

            MeshData meshData;
            std::vector<GroupModel> groupModels;
            worldModel.GetGroupModels(groupModels);
            for (GroupModel& groupModel : groupModels)
            {
                std::vector<G3D::Vector3> vertices;
                std::vector<MeshTriangle> triangles;
                WmoLiquid* liquid = nullptr;
                groupModel.GetMeshData(vertices, triangles, liquid);

                int const offset = meshData.solidVerts.size() / 3;
                TerrainBuilder::copyVertices(vertices, meshData.solidVerts);
                TerrainBuilder::copyIndices(triangles, meshData.solidTris, offset, !model.isWmo);
            }

            if (!meshData.solidTris.size())
            {
                printf("[Vessel %05u]: %s has no triangles\n", displayId, model.name.c_str());
                continue;
            }

            TerrainBuilder::cleanVertices(meshData.solidVerts, meshData.solidTris);
            float bmin[3], bmax[3];
            rcCalcBounds(meshData.solidVerts.getCArray(), meshData.solidVerts.size() / 3, bmin, bmax);
            printf("[Vessel %05u]: %s, %s, %d triangles, bounds (%.2f %.2f %.2f) (%.2f %.2f %.2f)\n", displayId,
                   model.name.c_str(), model.isWmo ? "WMO" : "M2", int(meshData.solidTris.size() / 3), bmin[2], bmin[0],
                   bmin[1], bmax[2], bmax[0], bmax[1]);

            // the vessel's own navmesh: one tile at its model's bounds, as Detour's single-tile init makes it
            dtNavMeshParams navMeshParams;
            memset(&navMeshParams, 0, sizeof(dtNavMeshParams));
            rcVcopy(navMeshParams.orig, bmin);
            navMeshParams.tileWidth = bmax[0] - bmin[0];
            navMeshParams.tileHeight = bmax[2] - bmin[2];
            navMeshParams.maxTiles = 1;
            navMeshParams.maxPolys = 1 << DT_POLY_BITS;

            dtNavMesh* navMesh = dtAllocNavMesh();
            if (!navMesh || dtStatusFailed(navMesh->init(&navMeshParams)))
            {
                printf("[Vessel %05u]: failed creating navmesh\n", displayId);
                dtFreeNavMesh(navMesh);
                continue;
            }

            tileBuilder.buildVesselTile(displayId, meshData, bmin, bmax, navMesh);
            dtFreeNavMesh(navMesh);

            if (checkVesselTile(displayId, bmin, bmax))
                ++built;
        }

        printf("Built %u of %u vessel meshes\n", built, uint32(displayIds.size()));
    }

    /**************************************************************************/
    // Reads a vessel's file back and loads it as the server would: one tile through Detour's single-tile init.
    bool MapBuilder::checkVesselTile(uint32 displayId, float const* bmin, float const* bmax) const
    {
        std::string const fileName = Acore::StringFormat(VESSEL_TILE_FILE_NAME_FORMAT, m_config->DataDirPath(),
                                                         displayId);
        FILE* file = fopen(fileName.c_str(), "rb");
        if (!file)
        {
            printf("[Vessel %05u]: no tile written\n", displayId);
            return false;
        }

        MmapTileHeader header;
        unsigned char* data = nullptr;
        bool const read = fread(&header, sizeof(MmapTileHeader), 1, file) == 1 && header.mmapMagic == MMAP_MAGIC
                          && header.dtVersion == uint32(DT_NAVMESH_VERSION) && header.mmapVersion == MMAP_VERSION
                          && (data = static_cast<unsigned char*>(dtAlloc(header.size, DT_ALLOC_PERM)))
                          && fread(data, header.size, 1, file) == 1;
        fclose(file);
        if (!read)
        {
            printf("[Vessel %05u]: %s has no valid header or data\n", displayId, fileName.c_str());
            dtFree(data);
            return false;
        }

        dtNavMesh* navMesh = dtAllocNavMesh();
        if (!navMesh || dtStatusFailed(navMesh->init(data, int(header.size), DT_TILE_FREE_DATA)))
        {
            printf("[Vessel %05u]: the tile does not load as a single-tile navmesh\n", displayId);
            if (navMesh)
                dtFreeNavMesh(navMesh);
            else
                dtFree(data);
            return false;
        }

        dtMeshTile const* tile = static_cast<dtNavMesh const*>(navMesh)->getTile(0);
        int const polygons = tile && tile->header ? tile->header->polyCount : 0;

        // the polygon nearest the bounds' centre, searched across the whole model
        float center[3], extents[3];
        for (int i = 0; i < 3; ++i)
        {
            center[i] = (bmin[i] + bmax[i]) / 2;
            extents[i] = (bmax[i] - bmin[i]) / 2 + 1.0f;
        }

        dtPolyRef polyRef = 0;
        float nearest[3] = {};
        dtNavMeshQuery* query = dtAllocNavMeshQuery();
        dtQueryFilter filter;
        bool const found = query && dtStatusSucceed(query->init(navMesh, 64))
                           && dtStatusSucceed(query->findNearestPoly(center, extents, &filter, &polyRef, nearest))
                           && polyRef;
        dtFreeNavMeshQuery(query);
        dtFreeNavMesh(navMesh);

        if (found)
            printf("[Vessel %05u]: loads as one tile, %d polygons, %u bytes; nearest to the centre (%.2f %.2f %.2f)\n",
                   displayId, polygons, header.size, nearest[2], nearest[0], nearest[1]);
        else
            printf("[Vessel %05u]: loads as one tile, %d polygons, %u bytes; no polygon near the centre\n", displayId,
                   polygons, header.size);

        return polygons > 0;
    }

    bool MapBuilder::buildBorders(uint32 mapID, std::vector<std::pair<uint32, uint32>> const& tiles,
                                  std::string const& outRoot, double (*peakMegabytes)(), std::string const& trace)
    {
        bool ok = true;
        TileBuilder tileBuilder(this, m_skipLiquid);
        for (auto const& [tileX, tileY] : tiles)
            ok = tileBuilder.buildBordersTile(mapID, tileX, tileY, outRoot + "/borders", peakMegabytes, trace) && ok;
        return ok;
    }

    namespace
    {
        // stage 1's floor parameters of a map tile (the generator's tile x, y): the table one cell beyond the tile on
        // every side, cell k of the map's grid beginning at k * GRID_SIZE / cells
        MeshBorders::FloorParams stageFloorParams(ResolvedMeshConfig const& cfg, uint32 tileX, uint32 tileY)
        {
            int const cells = cfg.vertexPerMapEdge;
            MeshBorders::FloorParams fp;
            fp.cells = cells + 2;
            fp.cellSize = double(GRID_SIZE) / double(cells);
            fp.cellHeight = double(cfg.cellSizeVertical);
            fp.cellX0 = std::int64_t(31 - int(tileX)) * cells - 1;
            fp.cellZ0 = std::int64_t(31 - int(tileY)) * cells - 1;
            fp.walkableHeight = cfg.walkableHeight;
            fp.walkableClimb = cfg.walkableClimb;
            fp.walkableRadius = cfg.walkableRadius;
            fp.ledgeReach = cfg.ledgeReach;
            fp.walkableSlopeAngle = cfg.walkableSlopeAngle;
            return fp;
        }

        // The triangles that reach [lowX, highX] x [lowZ, highZ] (Recast's x and z), their vertices renumbered; kept:
        // their places in the list
        void keepWindow(G3D::Array<float> const& verts, G3D::Array<int> const& tris, double lowX, double highX,
                        double lowZ, double highZ, std::vector<float>& outVerts, std::vector<int>& outTris,
                        std::vector<int>& kept)
        {
            std::vector<int> renumber(std::size_t(verts.size() / 3), -1);
            for (int t = 0; t < tris.size() / 3; ++t)
            {
                float const* v[3] = { &verts[tris[t * 3] * 3], &verts[tris[t * 3 + 1] * 3],
                                      &verts[tris[t * 3 + 2] * 3] };
                if (std::max({ v[0][0], v[1][0], v[2][0] }) < lowX || std::min({ v[0][0], v[1][0], v[2][0] }) > highX ||
                    std::max({ v[0][2], v[1][2], v[2][2] }) < lowZ || std::min({ v[0][2], v[1][2], v[2][2] }) > highZ)
                    continue;
                kept.push_back(t);
                for (int k = 0; k < 3; ++k)
                {
                    int& to = renumber[std::size_t(tris[t * 3 + k])];
                    if (to < 0)
                    {
                        to = int(outVerts.size() / 3);
                        outVerts.insert(outVerts.end(), v[k], v[k] + 3);
                    }
                    outTris.push_back(to);
                }
            }
        }
    }

    // Stage 1 of the staged build (pathing PA121): a map tile's borders at fine cells by MeshBorders.h's rules. The
    // table holds one cell more than the tile on every side (the apron), so a point on the tile's edge is made from
    // the floors on both sides; cell k of the map's grid begins at k * GRID_SIZE / cells, so two neighbouring tiles
    // place their shared corners on the same floats.
    bool TileBuilder::buildBordersTile(uint32 mapID, uint32 tileX, uint32 tileY, std::string const& outDir,
                                       double (*peakMegabytes)(), std::string const& trace)
    {
        using Clock = std::chrono::steady_clock;
        auto since = [](Clock::time_point from) { return std::chrono::duration<double>(Clock::now() - from).count(); };
        Clock::time_point const start = Clock::now();
        // the stage's names: XX along world x (the generator's tile y), YY along world y (its tile x)
        int const xx = int(tileY);
        int const yy = int(tileX);
        std::string const name = MeshStage::fileName(int(mapID), xx, yy);
        Config const& config = m_mapBuilder->getConfig();
        ResolvedMeshConfig const cfg = config.GetConfigForTile(mapID, tileX, tileY);

        int const cells = cfg.vertexPerMapEdge;
        MeshBorders::FloorParams fp = stageFloorParams(cfg, tileX, tileY);
        if (std::fabs(double(cfg.cellSizeHorizontal) - fp.cellSize) > 1e-4)
        {
            printf("borders %s: REFUSED the map sets its cell in yards (%.4f), the stage takes the map's grid\n",
                   name.c_str(), cfg.cellSizeHorizontal);
            return false;
        }

        // The triangles that reach the table or the windows' margin beyond it, their vertices renumbered: the floor
        // counts its heights from the lowest vertex it is given, so the far end of a large model would make the tile
        // higher than it is.
        int const margin = MeshBorders::floorMargin(fp);
        if (MeshBorders::inputSquares(fp) > 1)
        {
            printf("borders %s: REFUSED the margin (%d cells) reaches beyond the one terrain square of each "
                   "neighbouring tile that is loaded\n",
                   name.c_str(), margin);
            return false;
        }
        double const lowX = double(fp.cellX0 - margin) * fp.cellSize;
        double const highX = double(fp.cellX0 + fp.cells + margin) * fp.cellSize;
        double const lowZ = double(fp.cellZ0 - margin) * fp.cellSize;
        double const highZ = double(fp.cellZ0 + fp.cells + margin) * fp.cellSize;
        auto keep = [&](G3D::Array<float> const& verts, G3D::Array<int> const& tris, std::vector<float>& outVerts,
                        std::vector<int>& outTris, std::vector<int>& kept)
        {
            keepWindow(verts, tris, lowX, highX, lowZ, highZ, outVerts, outTris, kept);
        };

        std::vector<float> solidVerts;
        std::vector<float> liquidVerts;
        std::vector<int> solidTris;
        std::vector<int> liquidTris;
        std::vector<unsigned char> liquidAreas;
        std::vector<MeshBorders::LinkInput> links;
        int loadedSolid = 0;
        int loadedLiquid = 0;
        {
            MeshData meshData;
            // what the table and the margin reach of the eight tiles around, corners too (MeshBorders::takesSquare)
            m_terrainBuilder->loadMapAround(mapID, tileX, tileY, meshData);
            m_terrainBuilder->loadVMap(mapID, tileY, tileX, meshData, 1);
            TerrainBuilder::cleanVertices(meshData.solidVerts, meshData.solidTris);
            TerrainBuilder::cleanVertices(meshData.liquidVerts, meshData.liquidTris);
            m_terrainBuilder->loadOffMeshConnections(mapID, tileX, tileY, meshData, config.OffMeshConnections());
            loadedSolid = meshData.solidTris.size() / 3;
            loadedLiquid = meshData.liquidTris.size() / 3;
            std::vector<int> solidKept;
            std::vector<int> liquidKept;
            keep(meshData.solidVerts, meshData.solidTris, solidVerts, solidTris, solidKept);
            keep(meshData.liquidVerts, meshData.liquidTris, liquidVerts, liquidTris, liquidKept);
            for (int t : liquidKept)
                liquidAreas.push_back(meshData.liquidType[t]);
            // a link is (world y, z, x) twice in the mesh data, (world x, y, z) in the stage
            for (int i = 0; i + 6 <= meshData.offMeshConnections.size(); i += 6)
            {
                float const* v = &meshData.offMeshConnections[i];
                links.push_back({ { v[2], v[0], v[1] }, { v[5], v[3], v[4] } });
            }
        }
        std::vector<MeshRules::MarkedBox> marked;
        for (Config::MarkedArea const& area : config.MarkedAreas())
            if (area.mapId == mapID && area.maxX >= lowZ && area.minX <= highZ && area.maxY >= lowX &&
                area.minY <= highX)
                marked.push_back(area);
        double const loadSeconds = since(start);
        if (solidTris.empty() && liquidTris.empty())
        {
            printf("borders %s: no triangles\n", name.c_str());
            return true;
        }

        MeshBorders::FloorInput in;
        in.solidVerts = solidVerts.data();
        in.solidVertCount = int(solidVerts.size() / 3);
        in.solidTris = solidTris.data();
        in.solidTriCount = int(solidTris.size() / 3);
        in.liquidVerts = liquidVerts.data();
        in.liquidVertCount = int(liquidVerts.size() / 3);
        in.liquidTris = liquidTris.data();
        in.liquidAreas = liquidAreas.data();
        in.liquidTriCount = int(liquidTris.size() / 3);
        in.marked = &marked;

        // the traced column: the table's cell of world (x, y), Recast x along world y
        std::string traceText;
        double traceWorld[2] = { 0.0, 0.0 };
        if (!trace.empty() && std::sscanf(trace.c_str(), "%lf,%lf", &traceWorld[0], &traceWorld[1]) == 2)
        {
            std::int64_t const tx = std::int64_t(std::floor(traceWorld[1] / fp.cellSize)) - fp.cellX0;
            std::int64_t const tz = std::int64_t(std::floor(traceWorld[0] / fp.cellSize)) - fp.cellZ0;
            if (tx >= 0 && tz >= 0 && tx < fp.cells && tz < fp.cells)
            {
                fp.traceX = int(tx);
                fp.traceZ = int(tz);
                fp.trace = &traceText;
            }
        }

        std::string error;
        MeshBorders::TileFloor floor;
        MeshBorders::FloorStats fs;
        Clock::time_point mark = Clock::now();
        if (!MeshBorders::buildTileFloor(in, fp, floor, fs, error))
        {
            printf("borders %s: REFUSED %s\n", name.c_str(), error.c_str());
            return false;
        }
        double const floorSeconds = since(mark);
        if (fp.trace)
            printf("borders %s: trace of world (%.2f, %.2f), table cell (%d, %d), heights in world yd, Detour's area "
                   "ids:\n%s",
                   name.c_str(), traceWorld[0], traceWorld[1], fp.traceX, fp.traceZ, traceText.c_str());

        MeshBorders::BorderParams bp;
        bp.map = int(mapID);
        bp.tileX = xx;
        bp.tileY = yy;
        bp.apron = 1;
        bp.walkableClimb = fp.walkableClimb;
        bp.selfReach = fp.walkableRadius + fp.ledgeReach + 1;
        // No island is dropped (PA.14: stage 1 drops no floor today's mesh keeps); those smaller than today's
        // smallest region are counted.
        int const regionSide = ScaleCells(60, cfg.cellScaleHorizontal);
        bp.smallIslandCells = uint32(regionSide * regionSide);
        bp.links = &links;
        MeshBorders::Borders borders;
        MeshStage::FloorHeights heights;
        MeshStage::FloorHeights removed;
        mark = Clock::now();
        if (!MeshBorders::buildBorders(floor, bp, borders, error) ||
            !MeshBorders::floorHeights(floor, bp, borders, heights, error) ||
            !MeshBorders::removedCells(floor, bp, removed, error))
        {
            printf("borders %s: REFUSED %s\n", name.c_str(), error.c_str());
            return false;
        }
        double const bordersSeconds = since(mark);
        mark = Clock::now();
        MeshBorders::BorderCheck const check = MeshBorders::checkBorders(floor, bp, borders, heights);
        double const checkSeconds = since(mark);
        double const peak = peakMegabytes ? peakMegabytes() : 0.0;

        MeshStage::Stage& stage = borders.stage;
        stage.params.push_back({ "walkableHeight", double(fp.walkableHeight) });
        stage.params.push_back({ "walkableClimb", double(fp.walkableClimb) });
        stage.params.push_back({ "walkableRadius", double(fp.walkableRadius) });
        stage.params.push_back({ "ledgeReach", double(fp.ledgeReach) });
        auto count = [](char const* key, std::uint64_t value)
        {
            return std::string(",\"") + key + "\":" + std::to_string(value);
        };
        stage.fields.push_back(
            { "check", "{\"ok\":" + std::string(check.Ok() ? "true" : "false") + count("openLoops", check.openLoops) +
                           count("crossings", check.crossings) + count("doubledPoints", check.doubledPoints) +
                           count("misplacedPoints", check.misplacedPoints) +
                           count("floorMismatch", check.floorMismatch) +
                           count("unsharedBorders", check.unsharedBorders) + count("unpieced", check.unpieced) +
                           count("sharedSteps", check.sharedSteps) + "}" });
        char run[512];
        std::snprintf(run, sizeof(run),
                      "{\"triangles\":{\"solid\":%d,\"liquid\":%d,\"solidLoaded\":%d,\"liquidLoaded\":%d},"
                      "\"marked\":%u,\"windows\":%d,\"margin\":%d,\"peakWindowSpans\":%u,"
                      "\"maxFloorsInColumn\":%d,\"seconds\":{\"load\":%.2f,\"floor\":%.2f,\"borders\":%.2f,"
                      "\"check\":%.2f},\"peakMB\":%.0f,\"removed\":{\"ledge\":%llu,\"lowCeiling\":%llu,"
                      "\"blocked\":%llu,\"radius\":%llu},\"liquid\":{\"underFloor\":%llu,\"underRemoved\":%llu},"
                      "\"steep\":{\"stepFaces\":%llu,\"kept\":%llu}}",
                      in.solidTriCount, in.liquidTriCount, loadedSolid, loadedLiquid, unsigned(marked.size()),
                      fs.windows, fs.margin, fs.peakWindowSpans, fs.maxFloorsInColumn, loadSeconds, floorSeconds,
                      bordersSeconds, checkSeconds, peak,
                      static_cast<unsigned long long>(fs.removed[MeshBorders::CUT_LEDGE]),
                      static_cast<unsigned long long>(fs.removed[MeshBorders::CUT_LOW_CEILING]),
                      static_cast<unsigned long long>(fs.removed[MeshBorders::CUT_BLOCKED]),
                      static_cast<unsigned long long>(fs.removed[MeshBorders::CUT_RADIUS]),
                      static_cast<unsigned long long>(fs.liquidUnderFloor),
                      static_cast<unsigned long long>(fs.liquidUnderRemoved),
                      static_cast<unsigned long long>(fs.stepFacesFreed),
                      static_cast<unsigned long long>(fs.steepKept));
        stage.fields.push_back({ "run", run });

        std::error_code made;
        std::filesystem::create_directories(outDir, made);
        // the cut file: the removed spans by cause in the heights file's format (MeshBorders::removedCells)
        if (!MeshStage::writeFile(outDir + "/" + name, stage, error) ||
            !MeshStage::writeFloorFile(outDir + "/" + MeshStage::floorFileName(int(mapID), xx, yy), heights, error) ||
            !MeshStage::writeFloorFile(outDir + "/" + name.substr(0, 7) + ".mcut", removed, error))
        {
            printf("borders %s: FAILED writing: %s\n", name.c_str(), error.c_str());
            return false;
        }

        MeshBorders::BorderStats const& s = borders.stats;
        std::string edges;
        for (MeshBorders::EdgeDigest const& e : s.edges)
        {
            char digest[40];
            std::snprintf(digest, sizeof(digest), " %u:%016llx", e.points, static_cast<unsigned long long>(e.hash));
            edges += digest;
        }
        printf("borders %s: %d cells of %.4f yd, %.1f s (load %.1f, floor %.1f, borders %.1f, check %.1f), peak %.0f "
               "MB; steep floors %llu made ground as step faces, %llu kept; %u pieces, %u loops, %u points, %u cuts, "
               "%u small islands (%llu cells), %llu one-way links, %u stacked corners, %u link ends; edges%s; check "
               "%s%s\n",
               name.c_str(), cells, fp.cellSize, since(start), loadSeconds, floorSeconds, bordersSeconds,
               checkSeconds, peak, static_cast<unsigned long long>(fs.stepFacesFreed),
               static_cast<unsigned long long>(fs.steepKept), s.pieces, s.loops, s.points, s.cuts, s.smallIslands,
               static_cast<unsigned long long>(s.smallIslandCells), static_cast<unsigned long long>(s.oneWayLinks),
               s.stackedCorners, s.linkEnds, edges.c_str(), check.Ok() ? "ok" : "FAULT ", check.first.c_str());
        return check.Ok();
    }

    bool MapBuilder::buildFaces(uint32 mapID, std::vector<std::pair<uint32, uint32>> const& tiles,
                                std::string const& outRoot, double (*peakMegabytes)())
    {
        bool ok = true;
        TileBuilder tileBuilder(this, m_skipLiquid);
        for (auto const& [tileX, tileY] : tiles)
            ok = tileBuilder.buildFacesTile(mapID, tileX, tileY, outRoot + "/faces", peakMegabytes) && ok;
        return ok;
    }

    // The face stage (pathing PA140, PA.29): every source triangle of the map tile with its origin, identity,
    // neighbours and class by slope (MeshFaces.h). Stage 1's load and window, so the window's solid and liquid counts
    // are stage 1's run.triangles; the faces whose centroid lies in the tile are written.
    bool TileBuilder::buildFacesTile(uint32 mapID, uint32 tileX, uint32 tileY, std::string const& outDir,
                                     double (*peakMegabytes)())
    {
        using Clock = std::chrono::steady_clock;
        auto since = [](Clock::time_point from) { return std::chrono::duration<double>(Clock::now() - from).count(); };
        Clock::time_point const start = Clock::now();
        int const xx = int(tileY);
        int const yy = int(tileX);
        std::string const name = MeshFaces::fileName(int(mapID), xx, yy);
        Config const& config = m_mapBuilder->getConfig();
        ResolvedMeshConfig const cfg = config.GetConfigForTile(mapID, tileX, tileY);
        MeshBorders::FloorParams const fp = stageFloorParams(cfg, tileX, tileY);
        int const margin = MeshBorders::floorMargin(fp);
        if (MeshBorders::inputSquares(fp) > 1)
        {
            printf("faces %s: REFUSED the margin (%d cells) reaches beyond the one terrain square of each "
                   "neighbouring tile that is loaded\n",
                   name.c_str(), margin);
            return false;
        }
        double const lowX = double(fp.cellX0 - margin) * fp.cellSize;
        double const highX = double(fp.cellX0 + fp.cells + margin) * fp.cellSize;
        double const lowZ = double(fp.cellZ0 - margin) * fp.cellSize;
        double const highZ = double(fp.cellZ0 + fp.cells + margin) * fp.cellSize;

        std::vector<float> solidVerts, hiddenVerts, liquidVerts;
        std::vector<int> solidTris, hiddenTris, liquidTris;
        std::vector<unsigned char> liquidAreas;
        std::vector<MeshFaces::Source> solidSource, hiddenSource, liquidSource;
        std::vector<MeshFaces::Model> models;
        MeshFaces::Drops drops;
        int loadedSolid = 0;
        int loadedLiquid = 0;
        {
            MeshData meshData;
            meshData.trackSources = true;
            m_terrainBuilder->loadMapAround(mapID, tileX, tileY, meshData);
            m_terrainBuilder->loadVMap(mapID, tileY, tileX, meshData, 1);
            // no cleanVertices: it renumbers the vertices only, as keepWindow does, and hiddenTris index solidVerts
            loadedSolid = meshData.solidTris.size() / 3;
            loadedLiquid = meshData.liquidTris.size() / 3;
            if (meshData.solidSource.size() != std::size_t(loadedSolid) ||
                meshData.liquidSource.size() != std::size_t(loadedLiquid) ||
                meshData.hiddenSource.size() != std::size_t(meshData.hiddenTris.size() / 3))
            {
                printf("faces %s: REFUSED a loader appended triangles without their sources (solid %d of %zu, "
                       "liquid %d of %zu)\n",
                       name.c_str(), loadedSolid, meshData.solidSource.size(), loadedLiquid,
                       meshData.liquidSource.size());
                return false;
            }
            std::vector<int> solidKept, hiddenKept, liquidKept;
            keepWindow(meshData.solidVerts, meshData.solidTris, lowX, highX, lowZ, highZ, solidVerts, solidTris,
                       solidKept);
            keepWindow(meshData.solidVerts, meshData.hiddenTris, lowX, highX, lowZ, highZ, hiddenVerts, hiddenTris,
                       hiddenKept);
            keepWindow(meshData.liquidVerts, meshData.liquidTris, lowX, highX, lowZ, highZ, liquidVerts, liquidTris,
                       liquidKept);
            for (int t : solidKept)
                solidSource.push_back(meshData.solidSource[std::size_t(t)]);
            for (int t : hiddenKept)
                hiddenSource.push_back(meshData.hiddenSource[std::size_t(t)]);
            for (int t : liquidKept)
            {
                liquidSource.push_back(meshData.liquidSource[std::size_t(t)]);
                liquidAreas.push_back(meshData.liquidType[t]);
            }
            models = std::move(meshData.models);
            drops = meshData.drops;
        }
        MeshFaces::TileInput in;
        for (Config::MarkedArea const& area : config.MarkedAreas())
            if (area.mapId == mapID && area.maxX >= lowZ && area.minX <= highZ && area.maxY >= lowX &&
                area.minY <= highX)
            {
                in.marked.push_back(&area);
                in.markedPlace.push_back(area.place);
            }
        double const loadSeconds = since(start);
        if (solidTris.empty() && liquidTris.empty() && hiddenTris.empty())
        {
            printf("faces %s: no triangles\n", name.c_str());
            return true;
        }

        in.map = int(mapID);
        in.tileX = xx;
        in.tileY = yy;
        in.solidVerts = solidVerts.data();
        in.solidVertCount = int(solidVerts.size() / 3);
        in.solidTris = solidTris.data();
        in.solidTriCount = int(solidTris.size() / 3);
        in.solidSource = solidSource.data();
        in.hiddenVerts = hiddenVerts.data();
        in.hiddenVertCount = int(hiddenVerts.size() / 3);
        in.hiddenTris = hiddenTris.data();
        in.hiddenTriCount = int(hiddenTris.size() / 3);
        in.hiddenSource = hiddenSource.data();
        in.liquidVerts = liquidVerts.data();
        in.liquidTris = liquidTris.data();
        in.liquidAreas = liquidAreas.data();
        in.liquidTriCount = int(liquidTris.size() / 3);
        in.liquidSource = liquidSource.data();
        in.models = &models;
        in.params.steepAngle = fp.steepSlopeAngle;
        in.params.noneAngle = fp.walkableSlopeAngle;
        auto count = [](std::uint64_t v) { return static_cast<unsigned long long>(v); };
        char run[384];
        std::snprintf(run, sizeof(run),
                      ",\"loaded\":{\"solid\":%d,\"liquid\":%d},\"cellsPerTile\":%d,\"margin\":%d,"
                      "\"dropped\":{\"holes\":%llu,\"darkWater\":%llu,\"underLiquid\":%llu,"
                      "\"liquidNoHeight\":%llu,\"liquidUnderTerrain\":%llu}",
                      loadedSolid, loadedLiquid, cfg.vertexPerMapEdge, margin, count(drops.holes),
                      count(drops.darkWater), count(drops.underLiquid), count(drops.liquidNoHeight),
                      count(drops.liquidUnderTerrain));
        in.runExtra = run;

        Clock::time_point mark = Clock::now();
        MeshFaces::FaceFile file;
        MeshFaces::TileStats stats;
        MeshFaces::buildTile(in, file, stats);
        double const facesSeconds = since(mark);

        mark = Clock::now();
        std::vector<std::uint8_t> bytes;
        std::string error;
        std::error_code made;
        std::filesystem::create_directories(outDir, made);
        if (!MeshFaces::serialize(file, bytes, error))
        {
            printf("faces %s: REFUSED %s\n", name.c_str(), error.c_str());
            return false;
        }
        std::ofstream out(outDir + "/" + name, std::ios::binary | std::ios::trunc);
        out.write(reinterpret_cast<char const*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
        out.close();
        if (!out)
        {
            printf("faces %s: FAILED writing %s/%s\n", name.c_str(), outDir.c_str(), name.c_str());
            return false;
        }
        double const writeSeconds = since(mark);
        double const peak = peakMegabytes ? peakMegabytes() : 0.0;
        auto row = [&](int origin)
        {
            return std::to_string(stats.faces[origin][0]) + "/" + std::to_string(stats.faces[origin][1]) + "/" +
                   std::to_string(stats.faces[origin][2]) + "/" + std::to_string(stats.faces[origin][3]);
        };
        std::size_t const faces = file.Faces();
        printf("faces %s: window solid %d liquid %d hidden %d (loaded solid %d liquid %d; %d cells, margin %d); "
               "faces %zu by none/steep/floor/liquid: terrain %s, wmo %s, m2 %s; hidden %llu; dropped holes %llu, "
               "dark water %llu, under liquid %llu, liquid without height %llu, liquid under terrain %llu; points "
               "%llu, shared edges %llu, %zu models; check %llu differences from today's classes; %.2f s (load %.2f, "
               "faces %.2f, write %.2f), %zu bytes (%.1f a face), peak %.0f MB\n",
               name.c_str(), in.solidTriCount, in.liquidTriCount, in.hiddenTriCount, loadedSolid, loadedLiquid,
               cfg.vertexPerMapEdge, margin, faces, row(MeshFaces::ORIGIN_TERRAIN).c_str(),
               row(MeshFaces::ORIGIN_WMO).c_str(), row(MeshFaces::ORIGIN_M2).c_str(), count(stats.hidden),
               count(drops.holes), count(drops.darkWater), count(drops.underLiquid), count(drops.liquidNoHeight),
               count(drops.liquidUnderTerrain), count(stats.points), count(stats.sharedEdges), file.models.size(),
               count(stats.differences), since(start), loadSeconds, facesSeconds, writeSeconds, bytes.size(),
               faces ? double(bytes.size()) / double(faces) : 0.0, peak);
        return stats.differences == 0;
    }

    // Stage 5 of the staged build (pathing PA124b): each listed tile's polygons stage written as the dataset's Detour
    // tile, the map navmesh's origin taken from the dataset's <map>.mmap. Every tile is built twice and compared byte
    // for byte; then all written tiles are read back together (MeshTiles::checkTiles).
    bool MapBuilder::buildTiles(uint32 mapID, std::vector<std::pair<uint32, uint32>> const& tiles,
                                std::string const& setRoot, std::string const& dataset, double (*peakMegabytes)())
    {
        using Clock = std::chrono::steady_clock;
        auto since = [](Clock::time_point from) { return std::chrono::duration<double>(Clock::now() - from).count(); };

        MeshTiles::TileParams base;
        std::string const mapFileName = Acore::StringFormat(MAP_FILE_NAME_FORMAT, dataset, mapID);
        {
            dtNavMeshParams navParams;
            FILE* file = fopen(mapFileName.c_str(), "rb");
            bool const read = file && fread(&navParams, sizeof(dtNavMeshParams), 1, file) == 1;
            if (file)
                fclose(file);
            if (!read || std::fabs(navParams.tileWidth - GRID_SIZE) > 0.001f ||
                std::fabs(navParams.tileHeight - GRID_SIZE) > 0.001f)
            {
                printf("tiles: REFUSED %s is missing or not a map navmesh of %.4f yd tiles\n", mapFileName.c_str(),
                       GRID_SIZE);
                return false;
            }
            rcVcopy(base.orig, navParams.orig);
            base.tileSize = GRID_SIZE;
        }

        // the stages and their data stay for the check over all tiles
        std::vector<std::unique_ptr<MeshStage::Stage>> stages;
        std::vector<std::unique_ptr<std::vector<std::uint8_t>>> datas;
        bool ok = true;
        for (auto const& [tileX, tileY] : tiles)
        {
            Clock::time_point const start = Clock::now();
            // the stage's names: XX along world x (the generator's tile y), YY along world y (its tile x)
            int const xx = int(tileY);
            int const yy = int(tileX);
            std::string const name = MeshStage::fileName(int(mapID), xx, yy);
            auto stage = std::make_unique<MeshStage::Stage>();
            std::string error;
            if (!MeshStage::readFile(setRoot + "/polygons/" + name, *stage, error) || stage->stage != "polygons")
            {
                printf("tiles %s: REFUSED %s\n", name.c_str(), error.empty() ? "not a polygons stage" : error.c_str());
                ok = false;
                continue;
            }

            // the configuration's bot (height, climb and radius, in yards) must be the one the stage was built with;
            // the lattice (cell, cell height) is the stage's own, finer than the configuration's for a pieces stage
            ResolvedMeshConfig const cfg = m_config->GetConfigForTile(mapID, tileX, tileY);
            double const cell = MeshStage::param(*stage, "cell", 0.0);
            double const configCell = double(cfg.cellSizeHorizontal);
            auto const botDiffers = [&](char const* name, int cells)
            { return std::fabs(MeshStage::param(*stage, name, -1.0) * cell - double(cells) * configCell) > 1e-3; };
            if (!(cell > 0.0) || botDiffers("walkableHeight", cfg.walkableHeight) ||
                botDiffers("walkableClimb", cfg.walkableClimb) || botDiffers("walkableRadius", cfg.walkableRadius))
            {
                printf("tiles %s: REFUSED the configuration's height, climb and radius (%.4f, %.4f, %.4f yd) are not "
                       "the stage's\n",
                       name.c_str(), cfg.walkableHeight * configCell, cfg.walkableClimb * configCell,
                       cfg.walkableRadius * configCell);
                ok = false;
                continue;
            }

            // the links: radius and direction from the configuration, which must name the stage's ends
            MeshTiles::TileParams params = base;
            {
                MeshData meshData;
                m_terrainBuilder->loadOffMeshConnections(mapID, tileX, tileY, meshData, m_config->OffMeshConnections());
                for (int i = 0; i + 6 <= meshData.offMeshConnections.size(); i += 6)
                {
                    // (world y, z, x) twice in the mesh data
                    float const* v = &meshData.offMeshConnections[i];
                    MeshTiles::TileLink link;
                    link.from[0] = v[2];
                    link.from[1] = v[0];
                    link.from[2] = v[1];
                    link.to[0] = v[5];
                    link.to[1] = v[3];
                    link.to[2] = v[4];
                    link.radius = meshData.offMeshConnectionRads[i / 6];
                    link.bothWays = meshData.offMeshConnectionDirs[i / 6] != 0;
                    link.area = meshData.offMeshConnectionsAreas[i / 6];
                    link.flags = meshData.offMeshConnectionsFlags[i / 6];
                    params.links.push_back(link);
                }
            }
            std::vector<double> stageEnds; // the stage's links field: [[x, y, z, x, y, z], ...]
            if (std::string const* text = MeshStage::field(*stage, "links"))
            {
                char const* at = text->c_str();
                while (*at)
                {
                    if (*at == '-' || (*at >= '0' && *at <= '9'))
                    {
                        char* end = nullptr;
                        stageEnds.push_back(std::strtod(at, &end));
                        at = end;
                    }
                    else
                        ++at;
                }
            }
            bool sameLinks = stageEnds.size() == params.links.size() * 6;
            std::vector<bool> taken(params.links.size(), false);
            for (std::size_t s = 0; sameLinks && s < stageEnds.size(); s += 6)
            {
                bool found = false;
                for (std::size_t l = 0; !found && l < params.links.size(); ++l)
                {
                    MeshTiles::TileLink const& link = params.links[l];
                    float const ends[6] = { link.from[0], link.from[1], link.from[2],
                                            link.to[0],   link.to[1],   link.to[2] };
                    found = !taken[l];
                    for (int k = 0; found && k < 6; ++k)
                        found = std::fabs(stageEnds[s + std::size_t(k)] - double(ends[k])) <= 0.01;
                    if (found)
                        taken[l] = true;
                }
                sameLinks = found;
            }
            if (!sameLinks)
            {
                printf("tiles %s: REFUSED the configuration's %u link(s) are not the stage's %u\n", name.c_str(),
                       uint32(params.links.size()), uint32(stageEnds.size() / 6));
                ok = false;
                continue;
            }

            auto data = std::make_unique<std::vector<std::uint8_t>>();
            std::vector<std::uint8_t> again;
            MeshTiles::TileReport report;
            MeshTiles::TileReport second;
            if (!MeshTiles::buildTile(*stage, params, *data, report, error) ||
                !MeshTiles::buildTile(*stage, params, again, second, error))
            {
                printf("tiles %s: REFUSED %s\n", name.c_str(), error.c_str());
                ok = false;
                continue;
            }
            if (again != *data)
            {
                printf("tiles %s: FAULT two builds of the tile differ\n", name.c_str());
                ok = false;
                continue;
            }

            std::string const fileName = Acore::StringFormat(TILE_FILE_NAME_FORMAT, dataset, mapID, tileY, tileX);
            FILE* file = fopen(fileName.c_str(), "wb");
            MmapTileHeader header;
            header.usesLiquids = m_terrainBuilder->usesLiquids();
            header.size = uint32(data->size());
            header.recastConfig = cfg.toMMAPTileRecastConfig();
            bool const written = file && fwrite(&header, sizeof(MmapTileHeader), 1, file) == 1 &&
                                 fwrite(data->data(), 1, data->size(), file) == data->size();
            if (file)
                fclose(file);
            if (!written)
            {
                printf("tiles %s: FAULT cannot write %s\n", name.c_str(), fileName.c_str());
                ok = false;
                continue;
            }
            printf("tiles %s: %s seconds %.2f peakMB %.0f\n", name.c_str(), report.Json().c_str(), since(start),
                   peakMegabytes());
            stages.push_back(std::move(stage));
            datas.push_back(std::move(data));
        }

        std::vector<MeshTiles::TileInput> inputs;
        for (std::size_t i = 0; i < stages.size(); ++i)
            inputs.push_back({ stages[i].get(), datas[i].get() });
        MeshTiles::TilesCheck const check = MeshTiles::checkTiles(inputs, base);
        printf("tiles check: %s %s%s\n", check.Json().c_str(), check.Ok() ? "ok" : "FAULT ", check.first.c_str());
        for (std::string const& row : check.rows)
            printf("tiles check fault: %s\n", row.c_str());
        return ok && check.Ok();
    }

    /**************************************************************************/
    // A vessel's tile by Recast (until PA126 builds vessels by stages): the model's triangles in sub-tiles of the
    // global meshSettings, merged as they are, with the detail mesh.
    void TileBuilder::buildVesselTile(uint32 displayId, MeshData& meshData, float bmin[3], float bmax[3],
                                      dtNavMesh* navMesh)
    {
        // console output
        char tileString[20];
        sprintf(tileString, "[Vessel %05u]: ", displayId);
        printf("%s Building movemap tiles...\n", tileString);

        IntermediateValues iv;

        float* tVerts = meshData.solidVerts.getCArray();
        int tVertCount = meshData.solidVerts.size() / 3;
        int* tTris = meshData.solidTris.getCArray();
        int tTriCount = meshData.solidTris.size() / 3;

        // a vessel's model takes the global meshSettings: no map or tile override applies to it
        ResolvedMeshConfig const cfg = m_mapBuilder->getConfig().GetGlobalConfig();
        float baseUnitDim = cfg.baseUnitDim;

        rcConfig config = m_mapBuilder->getRecastConfig(cfg, bmin, bmax);

        // a vessel's deck or lift floor is a lone island smaller than the map's minimum region; keep every island
        config.minRegionArea = 0;

        // this sets the dimensions of the heightfield - should maybe happen before border padding
        rcCalcGridSize(config.bmin, config.bmax, config.cs, &config.width, &config.height);

        // a vessel is built in as many sub-tiles as its model spans
        float const subTileSize = config.tileSize * config.cs;
        int const subTilesX = std::max(1, int(std::ceil((bmax[0] - bmin[0]) / subTileSize)));
        int const subTilesY = std::max(1, int(std::ceil((bmax[2] - bmin[2]) / subTileSize)));

        // a vessel has no marked areas
        std::vector<MeshRules::MarkedBox const*> const noMarkedAreas;

        // allocate subregions : tiles
        Tile* tiles = new Tile[subTilesX * subTilesY];

        // Initialize per tile config.
        rcConfig tileCfg = config;
        tileCfg.width = config.tileSize + config.borderSize * 2;
        tileCfg.height = config.tileSize + config.borderSize * 2;

        // merge per tile poly and detail meshes
        rcPolyMesh** pmmerge = new rcPolyMesh*[subTilesX * subTilesY];
        rcPolyMeshDetail** dmmerge = new rcPolyMeshDetail*[subTilesX * subTilesY];
        int nmerge = 0;

        // build all tiles
        for (int y = 0; y < subTilesY; ++y)
        {
            for (int x = 0; x < subTilesX; ++x)
            {
                Tile& tile = tiles[x + y * subTilesX];

                // Calculate the per tile bounding box.
                tileCfg.bmin[0] = config.bmin[0] + x * float(config.tileSize * config.cs);
                tileCfg.bmin[2] = config.bmin[2] + y * float(config.tileSize * config.cs);
                tileCfg.bmax[0] = config.bmin[0] + (x + 1) * float(config.tileSize * config.cs);
                tileCfg.bmax[2] = config.bmin[2] + (y + 1) * float(config.tileSize * config.cs);

                tileCfg.bmin[0] -= tileCfg.borderSize * tileCfg.cs;
                tileCfg.bmin[2] -= tileCfg.borderSize * tileCfg.cs;
                tileCfg.bmax[0] += tileCfg.borderSize * tileCfg.cs;
                tileCfg.bmax[2] += tileCfg.borderSize * tileCfg.cs;

                // build heightfield
                tile.solid = rcAllocHeightfield();
                if (!tile.solid || !rcCreateHeightfield(m_rcContext, *tile.solid, tileCfg.width, tileCfg.height, tileCfg.bmin, tileCfg.bmax, tileCfg.cs, tileCfg.ch))
                {
                    printf("%s Failed building heightfield!            \n", tileString);
                    continue;
                }

                // mark all walkable tiles
                unsigned char* triFlags = new unsigned char[tTriCount];
                memset(triFlags, NAV_GROUND, tTriCount * sizeof(unsigned char));
                rcClearUnwalkableTriangles(m_rcContext, tileCfg.walkableSlopeAngle, tVerts, tVertCount, tTris, tTriCount, triFlags);
                // mod_playerbots (bots should not attempt to use paths that includes slopes beyound 50 degrees)
                // A steep face that rises no more than one step is a step: rasterArea puts the tag below plain
                // ground, so the cell where the face meets plain ground stays plain ground.
                MeshRules::modAlmostUnwalkableTriangles(50.0f, tVerts, tTris, tTriCount, triFlags);
                for (int i = 0; i < tTriCount; ++i)
                    triFlags[i] = MeshRules::rasterArea(triFlags[i]);
                rcRasterizeTriangles(m_rcContext, tVerts, tVertCount, tTris, triFlags, tTriCount, *tile.solid, config.walkableClimb);
                delete[] triFlags;

                rcFilterLowHangingWalkableObstacles(m_rcContext, config.walkableClimb, *tile.solid);
                MeshRules::filterLedgeSpans(
                    m_rcContext, noMarkedAreas,
                    MeshRules::CellFrame::Of(tile.solid->bmin, tile.solid->cs, tile.solid->ch),
                    tileCfg.walkableHeight, tileCfg.walkableClimb, cfg.ledgeReach, *tile.solid);
                rcFilterWalkableLowHeightSpans(m_rcContext, tileCfg.walkableHeight, *tile.solid);

                // compact heightfield spans
                tile.chf = rcAllocCompactHeightfield();
                if (!tile.chf || !rcBuildCompactHeightfield(m_rcContext, tileCfg.walkableHeight, tileCfg.walkableClimb, *tile.solid, *tile.chf))
                {
                    printf("%s Failed compacting heightfield!            \n", tileString);
                    continue;
                }

                // build polymesh intermediates
                if (!rcErodeWalkableArea(m_rcContext, config.walkableRadius, *tile.chf))
                {
                    printf("%s Failed eroding area!                    \n", tileString);
                    continue;
                }

                if (!rcBuildDistanceField(m_rcContext, *tile.chf))
                {
                    printf("%s Failed building distance field!         \n", tileString);
                    continue;
                }

                if (!rcBuildRegions(m_rcContext, *tile.chf, tileCfg.borderSize, tileCfg.minRegionArea, tileCfg.mergeRegionArea))
                {
                    printf("%s Failed building regions!                \n", tileString);
                    continue;
                }

                tile.cset = rcAllocContourSet();
                if (!tile.cset || !rcBuildContours(m_rcContext, *tile.chf, tileCfg.maxSimplificationError, tileCfg.maxEdgeLen, *tile.cset))
                {
                    printf("%s Failed building contours!               \n", tileString);
                    continue;
                }

                // build polymesh
                tile.pmesh = rcAllocPolyMesh();
                if (!tile.pmesh || !rcBuildPolyMesh(m_rcContext, *tile.cset, tileCfg.maxVertsPerPoly, *tile.pmesh))
                {
                    printf("%s Failed building polymesh!               \n", tileString);
                    continue;
                }

                tile.dmesh = rcAllocPolyMeshDetail();
                if (!tile.dmesh || !rcBuildPolyMeshDetail(m_rcContext, *tile.pmesh, *tile.chf, tileCfg.detailSampleDist, tileCfg.detailSampleMaxError, *tile.dmesh))
                {
                    printf("%s Failed building polymesh detail!        \n", tileString);
                    continue;
                }

                // free those up
                rcFreeHeightField(tile.solid);
                tile.solid = nullptr;
                rcFreeCompactHeightfield(tile.chf);
                tile.chf = nullptr;
                rcFreeContourSet(tile.cset);
                tile.cset = nullptr;

                pmmerge[nmerge] = tile.pmesh;
                dmmerge[nmerge] = tile.dmesh;
                nmerge++;
            }
        }

        iv.polyMesh = rcAllocPolyMesh();
        iv.polyMeshDetail = rcAllocPolyMeshDetail();
        if (!iv.polyMesh || !iv.polyMeshDetail)
        {
            printf("%s alloc iv.polyMesh or iv.polyMeshDetail FAILED!\n", tileString);
            delete[] pmmerge;
            delete[] dmmerge;
            delete[] tiles;
            return;
        }
        rcMergePolyMeshes(m_rcContext, pmmerge, nmerge, *iv.polyMesh);
        rcMergePolyMeshDetails(m_rcContext, dmmerge, nmerge, *iv.polyMeshDetail);

        // free things up
        delete[] pmmerge;
        delete[] dmmerge;
        delete[] tiles;

        // Recast's polygons name a neighbour in 15 bits (0x8000 marks a portal): a mesh over that many polygons
        // would be linked wrongly
        if (iv.polyMesh->npolys > 0x7fff - 1)
        {
            printf("%s REFUSED %d polygons, over Recast's link limit; no tile written\n", tileString,
                   iv.polyMesh->npolys);
            return;
        }

        // set polygons as walkable
        for (int i = 0; i < iv.polyMesh->npolys; ++i)
        {
            iv.polyMesh->areas[i] = MeshRules::navArea(iv.polyMesh->areas[i]);
            if (iv.polyMesh->areas[i] & RC_WALKABLE_AREA)
                iv.polyMesh->flags[i] = iv.polyMesh->areas[i];
        }

        // setup mesh parameters
        dtNavMeshCreateParams params;
        memset(&params, 0, sizeof(params));
        params.verts = iv.polyMesh->verts;
        params.vertCount = iv.polyMesh->nverts;
        // Detour's tiles hold 32-bit indices: Recast's 16-bit polygons widened, its null index and portal bit mapped
        int const polyWords = iv.polyMesh->npolys * 2 * iv.polyMesh->nvp;
        std::vector<unsigned int> polys32(static_cast<std::size_t>(polyWords));
        for (int i = 0; i < polyWords; ++i)
        {
            unsigned short const v = iv.polyMesh->polys[i];
            bool const neighbour = i % (2 * iv.polyMesh->nvp) >= iv.polyMesh->nvp;
            polys32[static_cast<std::size_t>(i)] = v == RC_MESH_NULL_IDX       ? 0xffffffffu
                                                   : neighbour && (v & 0x8000) ? 0x80000000u | (v & 0x7fffu)
                                                                               : v;
        }
        params.polys = polys32.data();
        params.polyAreas = iv.polyMesh->areas;
        params.polyFlags = iv.polyMesh->flags;
        params.polyCount = iv.polyMesh->npolys;
        params.nvp = iv.polyMesh->nvp;
        params.detailMeshes = iv.polyMeshDetail->meshes;
        params.detailVerts = iv.polyMeshDetail->verts;
        params.detailVertsCount = iv.polyMeshDetail->nverts;
        params.detailTris = iv.polyMeshDetail->tris;
        params.detailTriCount = iv.polyMeshDetail->ntris;

        params.offMeshConVerts = meshData.offMeshConnections.getCArray();
        params.offMeshConCount = meshData.offMeshConnections.size() / 6;
        params.offMeshConRad = meshData.offMeshConnectionRads.getCArray();
        params.offMeshConDir = meshData.offMeshConnectionDirs.getCArray();
        params.offMeshConAreas = meshData.offMeshConnectionsAreas.getCArray();
        params.offMeshConFlags = meshData.offMeshConnectionsFlags.getCArray();

        params.walkableHeight = baseUnitDim * config.walkableHeight;  // agent height
        params.walkableRadius = baseUnitDim * config.walkableRadius;  // agent radius
        params.walkableClimb = baseUnitDim * config.walkableClimb;    // keep less that walkableHeight (aka agent height)!
        // a vessel's mesh is one tile at the origin of its own navmesh
        params.tileX = 0;
        params.tileY = 0;
        rcVcopy(params.bmin, bmin);
        rcVcopy(params.bmax, bmax);
        params.cs = config.cs;
        params.ch = config.ch;
        params.tileLayer = 0;
        params.buildBvTree = true;

        // will hold final navmesh
        unsigned char* navData = nullptr;
        int navDataSize = 0;

        do
        {
            // these values are checked within dtCreateNavMeshData - handle them here
            // so we have a clear error message
            if (params.nvp > DT_VERTS_PER_POLYGON)
            {
                printf("%s Invalid verts-per-polygon value!        \n", tileString);
                break;
            }
            if (params.vertCount >= 0xffff)
            {
                printf("%s Too many vertices! %d out of %d!        \n", tileString, params.vertCount, 0xffff);
                break;
            }
            if (!params.vertCount || !params.verts)
            {
                printf("%sNo vertices to build tile!              \n", tileString);
                break;
            }
            if (!params.polyCount || !params.polys)
            {
                printf("%s No polygons to build on tile!              \n", tileString);
                break;
            }
            if (!params.detailMeshes || !params.detailVerts || !params.detailTris)
            {
                printf("%s No detail mesh to build tile!           \n", tileString);
                break;
            }

            printf("%s Building navmesh tile...\n", tileString);
            if (!dtCreateNavMeshData(&params, &navData, &navDataSize))
            {
                printf("%s Failed building navmesh tile!           \n", tileString);
                break;
            }

            dtTileRef tileRef = 0;
            printf("%s Adding tile to navmesh...\n", tileString);
            // DT_TILE_FREE_DATA tells detour to unallocate memory when the tile
            // is removed via removeTile()
            dtStatus dtResult = navMesh->addTile(navData, navDataSize, DT_TILE_FREE_DATA, 0, &tileRef);
            if (!tileRef || dtResult != DT_SUCCESS)
            {
                printf("%s Failed adding tile to navmesh!           \n", tileString);
                break;
            }

            // file output
            std::string const fileName = Acore::StringFormat(VESSEL_TILE_FILE_NAME_FORMAT,
                                                             m_mapBuilder->getConfig().DataDirPath(), displayId);
            FILE* file = fopen(fileName.c_str(), "wb");
            if (!file)
            {
                char message[1024];
                sprintf(message, "%s Failed to open %s for writing!\n", tileString, fileName.c_str());
                perror(message);
                navMesh->removeTile(tileRef, nullptr, nullptr);
                break;
            }

            printf("%s Writing to file...\n", tileString);

            // write header
            MmapTileHeader header;
            header.usesLiquids = false;
            header.size = uint32(navDataSize);
            header.recastConfig = cfg.toMMAPTileRecastConfig();
            fwrite(&header, sizeof(MmapTileHeader), 1, file);

            // write data
            fwrite(navData, sizeof(unsigned char), navDataSize, file);
            fclose(file);

            // now that tile is written to disk, we can unload it
            navMesh->removeTile(tileRef, nullptr, nullptr);
        } while (false);
    }

    rcConfig MapBuilder::getRecastConfig(ResolvedMeshConfig const& cfg, float bmin[3], float bmax[3]) const
    {
        rcConfig config;
        memset(&config, 0, sizeof(rcConfig));

        rcVcopy(config.bmin, bmin);
        rcVcopy(config.bmax, bmax);

        config.maxVertsPerPoly = DT_VERTS_PER_POLYGON;
        config.cs = cfg.cellSizeHorizontal;
        config.ch = cfg.cellSizeVertical;
        config.walkableSlopeAngle = cfg.walkableSlopeAngle;
        config.tileSize = cfg.vertexPerTileEdge;
        // cfg's walkable values are in cells of this grid already; the constants below are reference cells, scaled
        // so that each keeps its size in yards on a finer grid (maxSimplificationError is not: cells of this grid)
        float const scaleH = cfg.cellScaleHorizontal;
        float const scaleV = cfg.cellScaleVertical;
        config.walkableRadius = cfg.walkableRadius;
        config.borderSize = cfg.walkableRadius + ScaleCells(3, scaleH);
        config.maxEdgeLen = cfg.vertexPerTileEdge + 1;              // anything bigger than tileSize
        config.walkableHeight = cfg.walkableHeight;
        config.walkableClimb = cfg.walkableClimb;
        config.minRegionArea = rcSqr(ScaleCells(60, scaleH));
        config.mergeRegionArea = rcSqr(ScaleCells(50, scaleH));
        config.maxSimplificationError = cfg.maxSimplificationError; // eliminates most jagged edges (tiny polygons)
        config.detailSampleDist = config.cs * 16 * scaleH;
        config.detailSampleMaxError = config.ch * 1 * scaleV;
        return config;
    }

}
