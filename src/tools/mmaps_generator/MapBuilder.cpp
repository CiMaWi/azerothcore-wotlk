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
#include "MapDefines.h"
#include "MeshFaces.h"
#include "MeshRules.h"
#include "PathCommon.h"
#include "StringFormat.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>

namespace MMAP
{
    // the rules of what is floor and of which kind are MeshRules.h's
    static_assert(MeshRules::AREA_GROUND == NAV_GROUND && MeshRules::AREA_MAGMA == NAV_MAGMA &&
                  MeshRules::AREA_SLIME == NAV_SLIME && MeshRules::AREA_WATER == NAV_WATER &&
                  MeshRules::AREA_STEEP == NAV_GROUND_STEEP, "MeshRules' area ids are NavTerrain's");

    TileBuilder::TileBuilder(MapBuilder* mapBuilder, bool skipLiquid) :
            m_mapBuilder(mapBuilder),
            m_terrainBuilder(nullptr)
    {
        m_terrainBuilder = new TerrainBuilder(m_mapBuilder->getConfig().DataDirPath(), skipLiquid);
    }

    TileBuilder::~TileBuilder()
    {
        delete m_terrainBuilder;
    }

    MapBuilder::MapBuilder(Config* config) :
        m_skipLiquid(config->ShouldSkipLiquid()),
        m_config(config)
    {
    }

    namespace
    {
        // the steep angle of the face stage's classes, degrees (MeshFaces::Params::steepAngle)
        constexpr float STEEP_SLOPE_ANGLE = 50.0f;

        // The window of a map tile (the generator's tile x, y): the table one cell beyond the tile on every side, cell k
        // of the map's grid beginning at k * GRID_SIZE / cells
        struct FaceWindow
        {
            int cells = 0;
            double cellSize = 0.0;
            std::int64_t cellX0 = 0; // the tile's first cell along Recast x (world y)
            std::int64_t cellZ0 = 0; // and along Recast z (world x)
            int margin = 0;          // the cells built beyond the window
        };

        FaceWindow faceWindow(ResolvedMeshConfig const& cfg, uint32 tileX, uint32 tileY)
        {
            int const cells = cfg.vertexPerMapEdge;
            FaceWindow w;
            w.cells = cells + 2;
            w.cellSize = double(GRID_SIZE) / double(cells);
            w.cellX0 = std::int64_t(31 - int(tileX)) * cells - 1;
            w.cellZ0 = std::int64_t(31 - int(tileY)) * cells - 1;
            int const faces = MeshRules::stepFaceReach(cfg.walkableClimb, w.cellSize, double(cfg.cellSizeVertical),
                                                       STEEP_SLOPE_ANGLE) + 1;
            w.margin = std::max(cfg.walkableRadius, faces) + cfg.ledgeReach + 1;
            return w;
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
    // neighbours and class by slope (MeshFaces.h). The faces whose centroid lies in the tile are written.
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
        FaceWindow const window = faceWindow(cfg, tileX, tileY);
        int const margin = window.margin;
        // the terrain squares of a neighbouring tile that the margin reaches
        if (std::ceil((margin + 1) * window.cellSize / (533.3333 / 128.0) - 1e-9) > 1)
        {
            printf("faces %s: REFUSED the margin (%d cells) reaches beyond the one terrain square of each "
                   "neighbouring tile that is loaded\n",
                   name.c_str(), margin);
            return false;
        }
        double const lowX = double(window.cellX0 - margin) * window.cellSize;
        double const highX = double(window.cellX0 + window.cells + margin) * window.cellSize;
        double const lowZ = double(window.cellZ0 - margin) * window.cellSize;
        double const highZ = double(window.cellZ0 + window.cells + margin) * window.cellSize;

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
        in.params.steepAngle = STEEP_SLOPE_ANGLE;
        in.params.noneAngle = cfg.walkableSlopeAngle;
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
}
