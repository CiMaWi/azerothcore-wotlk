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

#ifndef MESH_TILES_H
#define MESH_TILES_H

#include "MeshStage.h"
#include <cstdint>
#include <string>
#include <vector>

// Stage 5 of the staged mesh build (pathing PA124b): a map tile's polygons stage written as one Detour tile. No
// detail mesh: Detour fans each polygon from its corner 0, so a polygon's corners hold its heights (PA.25, item 4).
// Detour's frame is world (y, z, x); its vertices are u16 on a grid of half a stage cell across and one cell height
// up, which the stage's points lie on (inner points at half cells). Polygons meet by shared point indices only,
// never welded by position; a lone edge with both ends on one side of the tile is a portal, every other a border.
// No game types: the caller gives the map navmesh's origin and the tile's links.
namespace MMAP::MeshTiles
{
    // yd: the most a point or a read-back corner may lie off its place on each axis, plus one float step of the
    // coordinate (beyond world 8192 a float's step is 0.00098 yd, and decoding in floats may land one step off)
    inline constexpr double GRID_TOLERANCE = 0.001;

    struct TileLink
    {
        float from[3] = {}; // world x, y, z
        float to[3] = {};
        float radius = 0.0f;
        bool bothWays = true;
        std::uint8_t area = 1;
        std::uint16_t flags = 1;
    };

    struct TileParams
    {
        float orig[3] = {};          // the map navmesh's origin in Detour's frame (its <map>.mmap)
        float tileSize = 0.0f;       // a map tile's edge in yd
        std::vector<TileLink> links; // the tile's links; Detour stores those that start in the tile
    };

    struct TileReport
    {
        std::uint64_t vertices = 0;
        std::uint64_t polygons = 0;
        std::uint64_t corners = 0;
        std::uint64_t inner = 0;         // polygon edges with a partner in the tile
        std::uint64_t portals = 0;       // lone edges on a side of the tile
        std::uint64_t borders = 0;       // other lone edges
        std::uint64_t sideUnflagged = 0; // of the borders: both ends on one side, not both flagged on the tile's edge
        std::uint64_t links = 0;         // links given
        std::uint64_t bytes = 0;
        double gridError = 0.0;          // the largest distance of a point from its vertex (yd)

        std::string Json() const;
    };

    // The tile's Detour data (what follows the 56-byte file header); false with `error` set (a code first:
    // header, bad-index, cap, area, edge-twice, off-grid, range, detour) when the stage is not one a tile holds
    bool buildTile(MeshStage::Stage const& polygons, TileParams const& params, std::vector<std::uint8_t>& data,
                   TileReport& report, std::string& error);

    struct TileInput
    {
        MeshStage::Stage const* polygons = nullptr;
        std::vector<std::uint8_t> const* data = nullptr;
    };

    struct TilesCheck
    {
        std::uint64_t tiles = 0;       // loaded
        std::uint64_t notLoaded = 0;   // a tile Detour refuses
        std::uint64_t corners = 0;     // a polygon whose corners are not the stage's, in order from corner 0
        std::uint64_t inner = 0;       // an inner edge not linked both ways
        std::uint64_t lost = 0;        // a portal edge where floor continues across within the climb, not linked there
        std::uint64_t split = 0;       // any other portal edge: a link off the line's edges (the tiles cut it apart)
        std::uint64_t links = 0;       // a link not joined at an end whose tile is loaded
        std::uint64_t joined = 0;      // portal edges whose links all lie within the climb (no fault)
        std::uint64_t walls = 0;       // portal edges with no floor across within the climb, and no link (no fault)
        std::uint64_t stacked = 0;     // a portal edge also linked to floor beyond the climb: a move the mesh does
                                       // not carry (our Detour links tile edges within one climb, PA124b review)
        std::uint64_t fourLinks = 0;   // a portal edge with floor across in more than four polygons: Detour links
                                       // four (its limit, no fault; the rest of the floor across is not linked)
        std::uint64_t open = 0;        // portal edges toward a tile not loaded (no fault)
        std::uint64_t polygons = 0;    // (no fault)
        std::uint64_t linksJoined = 0; // (no fault)
        double lostYards = 0.0;        // the length not linked
        double splitYards = 0.0;       // the edges' lengths (along the tile's side), as the next three
        double wallYards = 0.0;
        double stackedYards = 0.0;
        double fourLinksYards = 0.0;   // the length not linked at those edges
        double gridError = 0.0;        // the largest distance of a read-back corner from the stage's point
        std::string first;             // the first fault in words
        std::string fourLinksFirst;    // the first edge at Detour's four links, in words (a name and numbers)
        std::vector<std::string> rows; // the first faults in words, up to MAX_ROWS

        static constexpr std::size_t MAX_ROWS = 20;

        bool Ok() const { return !notLoaded && !corners && !inner && !lost && !split && !stacked && !links; }

        std::string Json() const;
    };

    // The tiles read back as a server reads them, one navmesh at the origin of `params` (its links unused): every
    // polygon has the stage's corners in order within GRID_TOLERANCE, every inner edge is linked both ways, every
    // link is joined at its ends. A portal edge toward a loaded tile is judged against the neighbour's polygon edges
    // on the shared side: wherever one overlaps it at a height within the walkable climb (floor continues), Detour's
    // links must cover that overlap (else `lost`); an edge with no floor across and no link is a `wall`; one also
    // linked to floor beyond the climb `stacked` (a fault); one whose links all go to the line's edges within the
    // climb `joined`: one partner of its ends, or several where seams overlap (PA.14); the rest `split`.
    TilesCheck checkTiles(std::vector<TileInput> const& tiles, TileParams const& params);
}

#endif
