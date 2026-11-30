/*
 * This file is part of the AzerothCore Project. See AUTHORS file for Copyright information
 *
 * This program is free software; you can redistribute it and/or modify it
 * under the terms of the GNU General Public License as published by the
 * Free Software Foundation; either version 2 of the License, or (at your
 * option) any later version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT
 * ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
 * FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for
 * more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with this program. If not, see <http://www.gnu.org/licenses/>.
 */

#ifndef _MESH_BORDERS_H
#define _MESH_BORDERS_H

#include <cstdint>
#include <string>
#include <vector>
#include "MeshRules.h"

// Stage 1 of the staged mesh build (pathing PA121, PA.25): a map tile's borders at fine cells. No game types; its
// selftest is tests/mesh-borders-selftest.cpp (the hub's tools/selftests.js).
//
// The floor (this part): Recast's front half (voxels, walkable spans, the generator's rules of MeshRules.h, the bot's
// radius kept off every edge) over one whole map tile. Recast's own structures do not hold a tile at fine cells (a
// compact heightfield indexes 16.7 million spans, a tile has 16 million columns at 0.13 yd and 64 million at
// 0.067 yd), so the front half runs in memory windows and its result goes into the tile's own table, TileFloor.
// The windows leave no trace: every step up to the erosion is local, each window is built with a margin as wide as
// the steps reach, and every cell is placed on the map's grid instead of the window's (cell k begins at
// k * cellSize, floor k at k * cellHeight, in double). So a cell's floors are the same from every window size and
// from every map tile that holds the cell, and two neighbouring tiles agree along their shared edge when they are
// given the same triangles there.
namespace MMAP::MeshBorders
{
    inline constexpr std::uint8_t LINK_NONE = 0xff;     // no floor to step onto on that side
    inline constexpr std::uint8_t LINK_OFF_TILE = 0xfe; // the floor goes on beyond the tile's edge
    inline constexpr std::uint32_t NO_FLOOR = 0xffffffffu;

    // The walkable floor of one map tile. A column is cell (x, z) of the tile, x along Recast x (world y) and z
    // along Recast z (world x); its floors are first[x + z * size] to first[x + z * size + 1] - 1, lowest first.
    struct TileFloor
    {
        int size = 0;               // cells along the tile's edge
        double cellSize = 0.0;      // yd
        double cellHeight = 0.0;    // yd
        std::int64_t cellX0 = 0;    // the tile's first cell on the map's grid, along Recast x
        std::int64_t cellZ0 = 0;    // and along Recast z
        std::int64_t cellY0 = 0;    // the grid height of floor height 0

        std::vector<std::uint32_t> first;  // size * size + 1
        std::vector<std::uint16_t> height; // per floor: cells above cellY0 (world z = (cellY0 + height) * cellHeight)
        std::vector<std::uint8_t> area;    // per floor: Detour's area id (MeshRules::AREA_*)
        // per floor and direction (Recast's: 0 = x - 1, 1 = z + 1, 2 = x + 1, 3 = z - 1): which floor of the
        // neighbouring column a walker steps onto (its place in that column, lowest = 0), LINK_NONE or LINK_OFF_TILE
        std::vector<std::uint8_t> link;

        std::uint32_t Floors() const { return static_cast<std::uint32_t>(height.size()); }
        // the floor reached from floor `floor` of column (x, z) in direction `dir`, or NO_FLOOR
        std::uint32_t Neighbour(std::uint32_t floor, int x, int z, int dir) const;
    };

    struct FloorParams
    {
        int cells = 0;            // cells along the tile's edge
        double cellSize = 0.0;    // yd; cell k of the map's grid begins at k * cellSize
        double cellHeight = 0.0;  // yd
        std::int64_t cellX0 = 0;  // the tile's first cell on the map's grid, along Recast x (world y)
        std::int64_t cellZ0 = 0;  // and along Recast z (world x)
        int walkableHeight = 0;   // cells, as rcConfig's
        int walkableClimb = 0;
        int walkableRadius = 0;
        int ledgeReach = 1;       // cells between the floors the ledge filter's slope check compares
        float walkableSlopeAngle = 60.0f; // degrees: steeper triangles are no floor
        float steepSlopeAngle = 50.0f;    // degrees: steeper floor carries the steep tag
        int window = 1000;        // cells along a memory window's edge; the floor is the same for every value

        // Tests only. margin: the cells a window is built beyond its own (-1: what the steps reach, the radius, the
        // ledge reach and one). maxWindowSpans: what one window's compact heightfield may hold.
        int margin = -1;
        std::uint32_t maxWindowSpans = 0xffffffu;
    };

    // Triangles in Recast's frame (world y, world z, world x), as the generator's MeshData holds them: every
    // triangle that reaches the tile or the windows' margin beyond its edge.
    struct FloorInput
    {
        float const* solidVerts = nullptr;
        int solidVertCount = 0;
        int const* solidTris = nullptr;
        int solidTriCount = 0;
        float const* liquidVerts = nullptr;
        int liquidVertCount = 0;
        int const* liquidTris = nullptr;
        unsigned char const* liquidAreas = nullptr; // per liquid triangle: Detour's area id
        int liquidTriCount = 0;
        std::vector<MeshRules::MarkedBox> const* marked = nullptr; // the map's marked areas, or none
    };

    struct FloorStats
    {
        int windows = 0;
        int margin = 0;                    // cells
        std::uint32_t peakWindowSpans = 0; // the most walkable spans one window's compact heightfield held
        int maxFloorsInColumn = 0;
        double rasterSeconds = 0.0;
        double filterSeconds = 0.0;
        double compactSeconds = 0.0;       // compact heightfield, marked cells, erosion
        double tableSeconds = 0.0;         // into the tile's table
    };

    // The tile's floor. False with `error` set when a limit of Recast's structures would be passed (a window's
    // spans, the floors of one column, the tile's height in cells): nothing is cut short silently.
    bool buildTileFloor(FloorInput const& input, FloorParams const& params, TileFloor& floor, FloorStats& stats,
                        std::string& error);
}

#endif
