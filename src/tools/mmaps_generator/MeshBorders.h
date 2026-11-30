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
#include "MeshStage.h"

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

    // Why the rules took a walkable span of the tile's cells (PA.14): the score names these causes for a floor
    // today's mesh has and stage 1 has not. The order is the cut file's (MeshBorders::removedCells).
    enum RemovedCause : std::uint8_t
    {
        CUT_LEDGE = 0,       // the ledge filter (MeshRules::filterLedgeSpans)
        CUT_LOW_CEILING = 1, // less than the bot's height above it (rcFilterWalkableLowHeightSpans)
        CUT_BLOCKED = 2,     // a blocked marked area (MeshRules::markCells)
        CUT_RADIUS = 3,      // within the bot's radius of an edge (rcErodeWalkableArea)
        CUT_CAUSES = 4
    };

    struct RemovedSpan
    {
        std::uint32_t column = 0; // x + z * size in the tile's table
        std::uint16_t height = 0; // as TileFloor's heights
        std::uint8_t cause = 0;   // RemovedCause
    };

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
        // the walkable spans the rules took, by column, height and cause (a span a liquid's merge made floor again
        // is none)
        std::vector<RemovedSpan> removed;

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

        // Tests only. margin: the cells a window is built beyond its own (-1: floorMargin). maxWindowSpans: what one
        // window's compact heightfield may hold. stepFaces: false leaves out PA.1's step faces (MeshRules::StepFaces),
        // so a test sees what the rule changes.
        int margin = -1;
        std::uint32_t maxWindowSpans = 0xffffffu;
        bool stepFaces = true;

        // Diagnosis: the spans of one column of the table (x, z) after each step of the front half, as lines of text
        int traceX = -1;
        int traceZ = -1;
        std::string* trace = nullptr;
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
        std::uint64_t removed[CUT_CAUSES] = {}; // walkable spans of the tile's cells the rules took, by cause
        // liquid spans added to the tile's cells (one a triangle and cell) under a floor above the surface: one that
        // keeps its kind, one whose top was no floor and becomes ground (Recast's merge gave both the liquid's id)
        std::uint64_t liquidUnderFloor = 0;
        std::uint64_t liquidUnderRemoved = 0;
        // steep floors of the tile's cells that PA.1's step faces made ground, and those that keep the steep tag
        std::uint64_t stepFacesFreed = 0;
        std::uint64_t steepKept = 0;
    };

    // The cells a window is built beyond its own so that its own cells' floors are whole: what the steps after the
    // ledge filter reach (the erosion's radius, or the step faces' reach and the floor beyond it), the ledge
    // filter's reach and a link
    int floorMargin(FloorParams const& params);

    // The terrain squares (128 along a map tile's edge) of each neighbouring map tile that a tile's table and the
    // windows' margin beyond it reach (the generator loads one; more is refused)
    int inputSquares(FloorParams const& params);

    // Whether a tile's input holds the square (sx, sz) (0 to 127 from the low cell side) of the map tile (dx, dz)
    // from it (each -1, 0 or 1), `squares` from inputSquares: the tile itself whole, a strip of each tile beside it
    // and a corner of each tile at its corners, so that two neighbours see the same geometry in the cells they share
    // (pathing PA121d: without the corners one of them has no floor beside the corner they share). The vmap tiles
    // of all nine are loaded for the same reason.
    bool takesSquare(int dx, int dz, int sx, int sz, int squares);

    // The tile's floor. False with `error` set when a limit of Recast's structures would be passed (a window's
    // spans, the floors of one column, the tile's height in cells): nothing is cut short silently.
    bool buildTileFloor(FloorInput const& input, FloorParams const& params, TileFloor& floor, FloorStats& stats,
                        std::string& error);

    // The pieces and their loops (the stage's back half). Rules:
    //   - Two floors are joined where each links the other (a link one way only is a border; they are counted).
    //   - A piece is floor of one kind joined so, with one floor in a column at most. It is cut only where it would
    //     lie over itself: a floor is left for another piece when its column already holds one of the piece, or when
    //     the floor, followed straight on along its links for up to selfReach columns, comes over or under one
    //     (the floor the bot's radius took off an edge counts, so a cut runs where the real floors meet and no strip
    //     of one storey is left on the storey below). Pieces grow breadth first from the lowest column index and
    //     floor, so the cut is the same in every run.
    //   - A point is a cell corner and the floors that meet there: those joined round the corner and, where a floor
    //     has none beside it at the corner, the one diagonally across it within the climb (the nearest, both ways).
    //     Its height is the lowest of them (each cell's height is its highest place, so the lowest cell is the
    //     nearest to the ground at the corner). All pieces that meet there use this one point; floors above each
    //     other meet at points of their own.
    //   - A loop keeps its piece on the right in the table's plan (x right, z up), which is counter-clockwise for an
    //     outer loop in world x, y; every cell corner on the way is a point (nothing is simplified) and a loop has
    //     no length limit. Where a piece touches itself at a point its loop passes the point twice, never through
    //     itself (the walk turns towards its piece, so what lies beyond the corner stays on the same loop: a hole
    //     that reaches another loop at a corner is walked as part of it). So within one piece a place has one
    //     point, two loops share no point, no cell side is used twice and no loop crosses.
    //   - Flags: a junction where the sides round the point (a piece, floor beyond the tile's edge by its kind, or
    //     nothing) change three times or more; the tile's edge on the tile's edge lines. The tile's edge is a
    //     border. A link's end is flagged where it lies on a loop's point.
    //   - With an apron (the table holds one cell more on every side than the tile), a point on the tile's edge is
    //     made from the floors on both sides, so two neighbouring tiles write the same point there.
    inline constexpr std::uint32_t NO_PIECE = 0xffffffffu;      // a floor of no piece: on the apron
    inline constexpr std::uint32_t DROPPED_PIECE = 0xfffffffeu; // a floor of an island the run drops

    struct LinkInput // a link of the mapped inputs, in world yards (x, y, z)
    {
        float from[3];
        float to[3];
    };

    struct BorderParams
    {
        int map = 0;
        int tileX = 0;           // XX = floor(32 - world x / 533.33)
        int tileY = 0;           // YY = floor(32 - world y / 533.33)
        int apron = 0;           // cells of the table beyond the tile's edge on every side: 1 for a map tile
        int walkableClimb = 0;   // cells, as the floor's
        int selfReach = 1;       // columns a floor is followed to see whether the piece would lie over itself there
        // An island is floor joined by links of any kind that does not reach the tile's edge. Islands of fewer
        // cells are dropped (0 keeps every floor) or only counted (smallIslandCells).
        std::uint32_t minIslandCells = 0;
        std::uint32_t smallIslandCells = 0;
        std::vector<LinkInput> const* links = nullptr; // written into the header; an end on a loop's point is flagged
        double linkHeight = 1.0; // yd a link's end may lie off the point's height
    };

    struct EdgeDigest // the points two neighbouring tiles share along one edge
    {
        std::uint32_t points = 0;
        std::uint64_t hash = 0; // of the points' x, y, z bits, whatever their order
    };

    struct BorderStats
    {
        std::uint64_t cells = 0;         // the tile's floors in pieces
        std::uint64_t cellsByArea[17] = {};
        std::uint64_t steps = 0;         // cell sides on a border
        std::uint32_t pieces = 0;
        std::uint32_t loops = 0;
        std::uint32_t points = 0;
        std::uint32_t junctions = 0;
        std::uint32_t edgePoints = 0;
        std::uint32_t linkEnds = 0;      // link ends that lie on a loop's point
        std::uint32_t cuts = 0;          // pieces beyond one per floor of one kind joined by links
        std::uint32_t islands = 0;       // floors joined by links of any kind
        std::uint32_t smallIslands = 0;  // those below smallIslandCells that do not reach the tile's edge
        std::uint64_t smallIslandCells = 0;
        std::uint32_t droppedIslands = 0;
        std::uint64_t droppedCells = 0;
        std::uint64_t oneWayLinks = 0;
        std::uint32_t stackedCorners = 0; // points whose floors wind over themselves round the corner
        EdgeDigest edges[4];              // by direction: 0 lower world y, 1 higher world x, 2 higher y, 3 lower x
        double pieceSeconds = 0.0;
        double loopSeconds = 0.0;
    };

    struct Borders
    {
        MeshStage::Stage stage;                 // the stage file's content: points, flags, pieces, header fields
        std::vector<std::uint32_t> pieceOf;     // per floor of the table: its piece, NO_PIECE or DROPPED_PIECE
        std::vector<std::uint32_t> pointCorner; // per point: its corner px + pz * (size + 1) in the table's cells
        BorderStats stats;
    };

    // The pieces, loops and points of a tile's floor. False with `error` set when a count passes what the tables
    // hold or a piece's loops are not one outer loop and its holes.
    bool buildBorders(TileFloor const& floor, BorderParams const& params, Borders& borders, std::string& error);

    // The heights inside the pieces, for the stage's sidecar file (MeshStage::FloorHeights)
    bool floorHeights(TileFloor const& floor, BorderParams const& params, Borders const& borders,
                      MeshStage::FloorHeights& heights, std::string& error);

    // The removed spans of the tile's cells (the apron's left out) in the heights file's form, for the cut file
    // <MMMXXYY>.mcut beside the stage file: piece p holds the spans of cause p % CUT_CAUSES, the (p / CUT_CAUSES)-th
    // of that cause in their column counted from the lowest, so a piece has one span a cell at most.
    bool removedCells(TileFloor const& floor, BorderParams const& params, MeshStage::FloorHeights& out,
                      std::string& error);

    // The stage's own check of a whole tile, made from the loops' points alone and compared with the floor.
    struct BorderCheck
    {
        std::uint64_t openLoops = 0;       // loops that are no closed walk of single cell sides
        std::uint64_t crossings = 0;       // pieces whose loops cross, lie outside their outer loop, inside another
                                           // hole or the wrong way round, use a cell side twice or share a point,
                                           // or whose first loop is not the outer one
        std::uint64_t doubledPoints = 0;   // places where one piece has two points
        std::uint64_t misplacedPoints = 0; // loops with a point that is not at its corner and at the height of the
                                           // floors that meet the piece's cell there (another storey's point)
        std::uint64_t floorMismatch = 0;   // pieces whose loops do not enclose their cells, row for row
        std::uint64_t unsharedBorders = 0; // cell sides between two pieces that are not the same two points on both
        std::uint64_t unpieced = 0;        // floors of the tile in no piece
        std::uint64_t sharedSteps = 0;     // cell sides between two pieces (no fault)
        std::string first;                 // the first fault in words

        bool Ok() const
        {
            return !openLoops && !crossings && !doubledPoints && !misplacedPoints && !floorMismatch &&
                   !unsharedBorders && !unpieced;
        }
    };

    BorderCheck checkBorders(TileFloor const& floor, BorderParams const& params, Borders const& borders,
                             MeshStage::FloorHeights const& heights);
}

#endif
