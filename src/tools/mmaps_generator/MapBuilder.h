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

#ifndef _MAP_BUILDER_H
#define _MAP_BUILDER_H

#include <string>
#include <utility>
#include <vector>

#include "Config.h"
#include "TerrainBuilder.h"

#include "DetourNavMesh.h"
#include "Recast.h"

using namespace VMAP;

namespace MMAP
{
    struct Tile
    {
        Tile()  {}
        ~Tile()
        {
            rcFreeCompactHeightfield(chf);
            rcFreeContourSet(cset);
            rcFreeHeightField(solid);
            rcFreePolyMesh(pmesh);
            rcFreePolyMeshDetail(dmesh);
        }
        rcCompactHeightfield* chf{nullptr};
        rcHeightfield* solid{nullptr};
        rcContourSet* cset{nullptr};
        rcPolyMesh* pmesh{nullptr};
        rcPolyMeshDetail* dmesh{nullptr};
    };

    /// @todo: move this to its own file. For now it will stay here to keep the changes to a minimum, especially in the cpp file
    class MapBuilder;
    class TileBuilder
    {
    public:
        TileBuilder(MapBuilder* mapBuilder, bool skipLiquid);

        TileBuilder(TileBuilder&&) = default;
        ~TileBuilder();

        // stage 1 of the staged build (pathing PA121): the tile's borders into <outDir>/<MMMXXYY>.mstage, .mfloor
        // and .mcut; `trace` "x,y" (world yd) prints the front half's spans of that column when it is the tile's
        bool buildBordersTile(uint32 mapID, uint32 tileX, uint32 tileY, std::string const& outDir,
                              double (*peakMegabytes)(), std::string const& trace);
        // the face stage (pathing PA140): the tile's faces into <outDir>/<MMMXXYY>.mface; false when a face's class
        // differs from today's calls or the file is not written
        bool buildFacesTile(uint32 mapID, uint32 tileX, uint32 tileY, std::string const& outDir,
                            double (*peakMegabytes)());
        // a vessel's tile by Recast, in its model's coordinates (until PA126 builds vessels by stages)
        void buildVesselTile(uint32 displayId, MeshData& meshData, float bmin[3], float bmax[3], dtNavMesh* navMesh);

    private:
        MapBuilder* m_mapBuilder;
        TerrainBuilder* m_terrainBuilder;
        // build performance - not really used for now
        rcContext* m_rcContext;
    };

    // The map-tile build by Recast is gone (pathing PA124b): a map's tiles are built by stages (--stage borders,
    // points, triangles, polygons, tiles); vessels still by Recast.
    class MapBuilder
    {
        friend class TileBuilder;
    public:
        explicit MapBuilder(Config* config);

        ~MapBuilder();

        // builds one navmesh tile per collision model of the display ids in the list, in the model's coordinates
        void buildVessels(char const* listFile);

        // stage 1 of the staged build (pathing PA121): the borders of the listed tiles (the generator's tile x, y)
        // into <outRoot>/borders, one line per tile; false when a tile fails
        bool buildBorders(uint32 mapID, std::vector<std::pair<uint32, uint32>> const& tiles,
                          std::string const& outRoot, double (*peakMegabytes)(), std::string const& trace);

        // the face stage (pathing PA140): the listed tiles' faces into <outRoot>/faces, one line per tile
        bool buildFaces(uint32 mapID, std::vector<std::pair<uint32, uint32>> const& tiles, std::string const& outRoot,
                        double (*peakMegabytes)());

        // stage 5 of the staged build (pathing PA124b): the listed tiles' polygons in <setRoot>/polygons written as
        // <dataset>/mmaps/<MMMXXYY>.mmtile at the origin of <dataset>/mmaps/<MMM>.mmap, then all read back
        // together; one line per tile and one for the check; false when a tile or the check fails
        bool buildTiles(uint32 mapID, std::vector<std::pair<uint32, uint32>> const& tiles, std::string const& setRoot,
                        std::string const& dataset, double (*peakMegabytes)());

        Config const& getConfig() const { return *m_config; }
    private:
        // loads a vessel's written tile as one Detour tile and prints its polygons; false when it has none
        bool checkVesselTile(uint32 displayId, float const* bmin, float const* bmax) const;

        rcConfig getRecastConfig(ResolvedMeshConfig const& cfg, float bmin[3], float bmax[3]) const;

        TerrainBuilder* m_terrainBuilder{nullptr};

        bool m_skipLiquid;

        Config* m_config;
    };
}

#endif
