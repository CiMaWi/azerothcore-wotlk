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

    // The turn a -> b -> c seen from above: +1 counter-clockwise, -1 clockwise, 0 on one line. Exact for every finite
    // float32 (x at [0], y at [1]). A stage's three-point cycles (triangles) are judged by it; longer cycles by their
    // area in doubles.
    int orient2d(float const* a, float const* b, float const* c);

    // whether p lies strictly inside the segment a-b on the half-cell lattice of step `half` (a stage point is k * half
    // rounded, so k = round(coordinate / half) is its place there): its integer turn zero, between the ends. Stage 2
    // keeps no segment through a loop point of its piece, which would close the floor to a point there (PA125)
    bool latticeInside(double const* a, double const* b, double const* p, double half);

    // <MMMXXYY>.mstage
    std::string fileName(int map, int tileX, int tileY);

    // The stage as the file's bytes; false with `error` set when the stage is not one the format holds
    bool serialize(Stage const& stage, std::vector<std::uint8_t>& bytes, std::string& error);

    bool writeFile(std::string const& path, Stage const& stage, std::string& error);

    // The stage file's bytes read back, as the hub's reader (tools/nav/lib/mesh-stage.js) reads them: false with
    // `error` set, which begins with the reader's code (truncated, trailing, bad-magic, bad-version, bad-end, header,
    // the writer's refusals, not-convex). The header's params come back as numbers and its other fields (except
    // format, version, frame and winding) as their JSON text, in the file's order, so the bytes written again are
    // the bytes read.
    bool parse(std::uint8_t const* data, std::size_t size, Stage& stage, std::string& error);

    bool readFile(std::string const& path, Stage& stage, std::string& error);

    // A header parameter of the stage, or `fallback` where it has none
    double param(Stage const& stage, std::string const& name, double fallback);

    // A free header field's JSON text, or null where the stage has none
    std::string const* field(Stage const& stage, std::string const& name);

    // The borders stage's sidecar, <MMMXXYY>.mfloor beside the stage file: the floor's heights inside every piece,
    // which the later stages and the score read (a borders file holds loop points only). Its format is described
    // with the stage file's, in the hub's tools/nav/lib/mesh-stage.js. Piece i is the stage file's piece i; its cells
    // are runs along a row, in the order of row and column; row r and column c are the cell from world x
    // (x0 + r) * cellSize and world y (y0 + c) * cellSize, and a height h is world z (z0 + h) * cellHeight.
    struct FloorHeights
    {
        int map = 0;
        int tileX = 0;
        int tileY = 0;
        int cells = 0;           // along the tile's edge
        double cellSize = 0.0;   // yd
        double cellHeight = 0.0; // yd
        std::int64_t x0 = 0;     // the tile's first row on the map's grid (along world x)
        std::int64_t y0 = 0;     // its first column (along world y)
        std::int64_t z0 = 0;     // the grid height of height 0
        std::vector<std::uint32_t> pieceRuns; // pieces + 1: piece i's runs are pieceRuns[i] .. pieceRuns[i + 1] - 1
        std::vector<std::uint16_t> runRow;
        std::vector<std::uint16_t> runCol;
        std::vector<std::uint16_t> runLen;
        std::vector<std::uint16_t> heights;   // per cell, run after run
    };

    // <MMMXXYY>.mfloor
    std::string floorFileName(int map, int tileX, int tileY);

    bool serializeFloor(FloorHeights const& floor, std::vector<std::uint8_t>& bytes, std::string& error);

    bool writeFloorFile(std::string const& path, FloorHeights const& floor, std::string& error);

    // The heights file read back (readFloor's codes: truncated, trailing, bad-magic, bad-version, bad-end, header,
    // bad-index, bad-run)
    bool parseFloor(std::uint8_t const* data, std::size_t size, FloorHeights& floor, std::string& error);

    bool readFloorFile(std::string const& path, FloorHeights& floor, std::string& error);
}

#endif
