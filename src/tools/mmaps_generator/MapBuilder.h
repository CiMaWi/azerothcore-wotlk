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

using namespace VMAP;

namespace MMAP
{
    /// @todo: move this to its own file. For now it will stay here to keep the changes to a minimum, especially in the cpp file
    class MapBuilder;
    class TileBuilder
    {
    public:
        TileBuilder(MapBuilder* mapBuilder, bool skipLiquid);

        TileBuilder(TileBuilder&&) = default;
        ~TileBuilder();

        // the face stage (pathing PA140): the tile's faces into <outDir>/<MMMXXYY>.mface; false when a face's class
        // differs from today's calls or the file is not written
        bool buildFacesTile(uint32 mapID, uint32 tileX, uint32 tileY, std::string const& outDir,
                            double (*peakMegabytes)());

    private:
        MapBuilder* m_mapBuilder;
        TerrainBuilder* m_terrainBuilder;
    };

    // The generator writes the face files (--stage faces); the classes of the faces are MeshClasses.h's.
    class MapBuilder
    {
        friend class TileBuilder;
    public:
        explicit MapBuilder(Config* config);

        // the face stage (pathing PA140): the listed tiles' faces into <outRoot>/faces, one line per tile
        bool buildFaces(uint32 mapID, std::vector<std::pair<uint32, uint32>> const& tiles, std::string const& outRoot,
                        double (*peakMegabytes)());

        Config const& getConfig() const { return *m_config; }
    private:
        bool m_skipLiquid;

        Config* m_config;
    };
}

#endif
