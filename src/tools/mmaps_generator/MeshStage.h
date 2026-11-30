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

#ifndef _MESH_STAGE_H
#define _MESH_STAGE_H

#include <cstdint>
#include <string>
#include <utility>
#include <vector>

// The stage file of the staged mesh build (pathing PA120, PA121): one file per stage and map tile, written here and
// read by the hub's tools. The format's description is the header comment of the hub's tools/nav/lib/mesh-stage.js;
// this writer is built from it and refuses what that reader refuses by structure (the reader's codes head each
// error). No game types.
namespace MMAP::MeshStage
{
    inline constexpr std::uint8_t POINT_JUNCTION = 1;  // three or more pieces meet
    inline constexpr std::uint8_t POINT_TILE_EDGE = 2; // on the map tile's edge
    inline constexpr std::uint8_t POINT_LINK_END = 4;  // a link's end

    struct Piece
    {
        std::uint32_t area = 0; // Detour's area id: ground 1, magma 2, slime 4, water 8, steep 16
        std::vector<std::vector<std::uint32_t>> loops; // point indices; the first loop is the outer one, the rest holes
    };

    struct Poly
    {
        std::uint32_t piece = 0;
        std::vector<std::uint32_t> corners;
    };

    struct Stage
    {
        int map = 0;
        int tileX = 0; // XX = floor(32 - world x / 533.33)
        int tileY = 0; // YY = floor(32 - world y / 533.33)
        std::string stage; // borders, points, triangles or polygons
        std::vector<std::pair<std::string, double>> params;      // the stage's run parameters (cell, ...)
        std::vector<std::pair<std::string, std::string>> fields; // free header fields: a name and its JSON text

        std::vector<float> points;        // world x, y, z per point
        std::vector<std::uint8_t> flags;  // per point: POINT_*
        std::vector<Piece> pieces;
        std::vector<std::uint32_t> tris;     // three point indices per triangle
        std::vector<std::uint32_t> triPiece; // per triangle
        std::vector<Poly> polys;
    };

    // <MMMXXYY>.mstage
    std::string fileName(int map, int tileX, int tileY);

    // The stage as the file's bytes; false with `error` set when the stage is not one the format holds
    bool serialize(Stage const& stage, std::vector<std::uint8_t>& bytes, std::string& error);

    bool writeFile(std::string const& path, Stage const& stage, std::string& error);
}

#endif
