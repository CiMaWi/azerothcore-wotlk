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

#ifndef MESH_POLYGONS_H
#define MESH_POLYGONS_H

#include "MeshFaceHeights.h"
#include "MeshStage.h"
#include "MeshTriangles.h"
#include <cstdint>
#include <string>
#include <vector>

// Stage 4 of the staged mesh build (pathing PA124a, PA.25 item 4): the triangles of stage 3 merged into the fewest
// convex polygons the method finds whose surface stays within the height tolerance of the floor. A wide stair
// becomes one sloped polygon; uneven ground keeps its triangles. No detail mesh follows: a polygon's corners hold
// its heights. No game types; the selftest is tests/mesh-polygons-selftest.cpp (the hub's tools/selftests.js).
//
// The surface of a polygon is Detour's: without a detail mesh Detour cuts a polygon into the fan of triangles from
// its first corner (corner 0, then corners j - 1 and j for j = 2 .. n - 1). So corner 0 is part of the result.
//
// The rules (checkPolygons and checkPolygonFloor assert them from the triangles stage, the polygons stage and the
// heights file alone, with the rule's own definitions orient2d, surfaceAt, fileTakes and checkFloor):
//   - The triangles stage's points before its inner points, its pieces and loops are kept as they are; of its inner
//     points those some polygon uses follow, in their order, without a flag. No point is moved or added.
//   - Every polygon of a piece is simple (no point twice), turns left or straight at every corner (exactly; a
//     straight corner may not fold back) and runs once round counter-clockwise; it has at most cornerCap corners.
//   - Every triangle of its fan has an area, exactly and in a stage file's arithmetic (fileTakes); the stage file
//     takes the polygon (its area and the reader's turns, both in doubles).
//   - A piece's polygons cover it exactly once: their directed edges cancel in opposite pairs except the loops'
//     segments, each left over once in the loop's direction; their areas sum to the loops'.
//   - The floor rule of stage 3 (MeshTriangles.h) holds on the fans: every judged cell centre lies within the
//     tolerance of its fan triangle.
//
// The merge, piece by piece: every triangle starts as a polygon. Two polygons across a shared edge that is no loop
// segment are joined, the longest shared edge first (as Recast's rcBuildPolyMesh does), when the joined polygon
// keeps the rules above for some corner 0: first the corner 0 of the polygon it grows from, then that of the other,
// then every other corner in turn. A fan triangle's verdict is kept for the piece, so a polygon's old triangles are
// not judged again. A join refused stays refused until one of the two changes. Why it ends: every join takes one
// polygon away.
namespace MMAP::MeshPolygons
{
    inline constexpr int MAX_CORNERS = 255; // Detour's polygon holds its corner count in a byte

    struct PolygonsParams
    {
        double heightTolerance = 0.0; // yd; 0: the triangles stage's (a smaller one is refused: its triangles could
                                      // not meet it)
        int cornerCap = 0;            // the most corners of a polygon, 3 .. 255; 0: no cap but the format's 255
    };

    struct MergeCounts
    {
        std::uint64_t tries = 0;     // joins weighed
        std::uint64_t merges = 0;    // joins made
        std::uint64_t cap = 0;       // refused: more corners than the cap
        std::uint64_t twice = 0;     // a point twice (two polygons round a point of two corners only)
        std::uint64_t turn = 0;      // a corner that turns right or folds back
        std::uint64_t turnHair = 0;  // of them: the corner less than 0.002 yd off its neighbours' line
        std::uint64_t tileLine = 0;  // a straight corner of three tile-edge points: two edges on one tile side
        std::uint64_t file = 0;      // the stage file's arithmetic refuses it (area, the reader's turn)
        std::uint64_t noStart = 0;   // no corner 0 whose fan triangles all have an area
        std::uint64_t floor = 0;     // no corner 0 whose fan lies within the tolerance of the floor
        std::uint64_t keptStart = 0; // made: the growing polygon's corner 0 kept
        std::uint64_t otherStart = 0; // the other polygon's corner 0
        std::uint64_t newStart = 0;  // another corner
        std::uint64_t fans = 0;      // fan triangles judged (each once per piece)
        std::uint64_t scanned = 0;   // cell centres weighed: the work
    };

    struct PolygonsReport
    {
        std::uint64_t pieces = 0;
        std::uint64_t triangles = 0;      // of the triangles stage
        std::uint64_t innerPoints = 0;    // of the triangles stage
        std::uint64_t innerKept = 0;      // inner points some polygon uses
        std::uint64_t points = 0;         // of the stage: Detour's vertices
        std::uint64_t polygons = 0;
        std::uint64_t corners = 0;        // summed over the polygons
        std::uint64_t maxCorners = 0;
        std::uint64_t straight = 0;       // corners on a line with their neighbours
        std::uint64_t atInner = 0;        // polygons with an inner point for a corner
        std::uint64_t byCorners[14] = {}; // polygons by corners: 3 .. 15, the last 16 and more (index corners - 3)
        MergeCounts merge;

        std::string Json() const;
    };

    struct PolygonsCheck
    {
        std::uint64_t structure = 0;       // points, pieces or loops of the triangles stage that are not kept
        std::uint64_t polygonFaults = 0;   // a bad index or piece, fewer than 3 corners, a point twice
        std::uint64_t turns = 0;           // a corner that turns right or folds back
        std::uint64_t winding = 0;         // a polygon that does not run once round counter-clockwise
        std::uint64_t fan = 0;             // a fan triangle from corner 0 without an area (exactly or in the file)
        std::uint64_t cap = 0;             // more corners than the stage's cornerCap
        std::uint64_t overlaps = 0;        // edges two polygons of a piece run along in the same direction
        std::uint64_t cover = 0;           // edges whose polygons do not cancel as the loops say
        std::uint64_t missingSegments = 0; // loop segments that are no polygon's edge
        std::uint64_t areaFaults = 0;      // pieces whose polygons' areas do not sum to the loops' area
        std::uint64_t unusedPoints = 0;
        std::uint64_t writer = 0;          // 1: the writer or the reader refuses the stage
        std::uint64_t polygons = 0;        // (no fault)
        std::uint64_t corners = 0;         // (no fault)
        std::uint64_t segments = 0;        // loop segments (no fault)
        std::string first;                 // the first fault in words
        std::vector<std::uint32_t> blame;  // points near a fault

        bool Ok() const
        {
            return !structure && !polygonFaults && !turns && !winding && !fan && !cap && !overlaps && !cover &&
                   !missingSegments && !areaFaults && !unusedPoints && !writer;
        }

        std::string Json() const;
    };

    struct PolygonsResult
    {
        MeshStage::Stage stage; // the polygons stage, header fields included
        PolygonsReport report;
        PolygonsCheck check;
        MeshTriangles::FloorCheck floor; // the floor rule on the fans
    };

    // What is wrong with one polygon's corners as a convex polygon wound once counter-clockwise, exactly: 0 nothing;
    // 1 fewer than 3 corners or a point twice; 2 a corner folds back (straight, the way it came); 3 a corner turns
    // right; 4 it runs round more than once; 5 a fan triangle from corner 0 has no area, exactly or in a stage
    // file's arithmetic (fileTakes). `at`: the corner. The points are x, y, z per point; the indices are valid.
    int polygonFault(std::vector<float> const& points, std::vector<std::uint32_t> const& corners, std::size_t& at);

    // The polygons stage of a tile from its triangles stage and the borders stage's heights file: the points as the
    // rules above say, the pieces and loops as they are, every piece's polygons (piece ascending, the same bytes for
    // the same input), the header's params (heightTolerance and cornerCap set) and its fields edges and links
    // copied, report, check and floor (checkPolygonFloor's verdict) added. False with `error` set where the input
    // is not a triangles stage this reads, the tolerance is below the triangles stage's, or the cap is out of range.
    bool mergePolygons(MeshStage::Stage const& triangles, MeshStage::FloorHeights const& floor,
                       PolygonsParams const& params, PolygonsResult& result, std::string& error);

    // As above, from the triangles stage of pieces and the faces of its tile (MeshFaceHeights::load): the merge judges
    // a fan against the places of the piece's own faces (FaceIndex), and the floor field (checkPolygonFloor on faces
    // with an index made again from the polygons' fans) and a faces field (the counts, as stage 3's) are added.
    bool mergePolygons(MeshStage::Stage const& triangles, std::vector<MeshFaceHeights::Tile> const& faces,
                       PolygonsParams const& params, PolygonsResult& result, std::string& error);

    // The rules above, checked from the triangles stage and the polygons stage alone (the cap from the polygons
    // stage's cornerCap): of the merge nothing is used but orient2d and fileTakes
    PolygonsCheck checkPolygons(MeshStage::Stage const& triangles, MeshStage::Stage const& polygons);

    // The fan of every polygon from its corner 0 as a triangles stage: Detour's surface
    MeshStage::Stage fanOf(MeshStage::Stage const& polygons);

    // The floor rule on the fans: checkFloor of fanOf
    MeshTriangles::FloorCheck checkPolygonFloor(MeshStage::Stage const& polygons,
                                                MeshStage::FloorHeights const& floor, double tolerance);

    // The floor rule on the fans against faces: the index of the polygons' own pieces and fans (prepareFaces), then
    // MeshFaceHeights::checkFaces. False with `error` set where the faces are not the stage's tile.
    bool checkPolygonFloor(MeshStage::Stage const& polygons, std::vector<MeshFaceHeights::Tile> const& faces,
                           double tolerance, MeshTriangles::FloorCheck& floor, MeshFaceHeights::Cover& cover,
                           std::string& error);

    // A face index for the pieces of a triangles-like stage (every piece prepared from its triangles)
    bool prepareFaces(MeshStage::Stage const& triangles, std::vector<MeshFaceHeights::Tile> const& faces,
                      MeshFaceHeights::FaceIndex& index, std::string& error);

    // The corner caps every run counts (0: none), beside the one it writes: PLAN PA124a's choice of
    // DT_VERTS_PER_POLYGON is read from these counts
    inline constexpr int COUNTED_CAPS[] = { 6, 8, 12, 0 };

    // --stage polygons: per tile of the list (stage file names' x, y), <set>/triangles/<name>.mstage and the heights
    // (the faces of <set>/faces and classes/ when the triangles stage names them; else the file
    // <set>/borders/<name>.mfloor) become <set>/polygons/<name>.mstage at params.cornerCap. The merge runs at
    // each of COUNTED_CAPS too; the header's field caps holds each run's seconds and report, specks the pieces of
    // the size classes one cell (an area up to 1.5 cells), up to 0.25 and up to 1 square yard (each class holds the
    // smaller ones) and per cap the polygons they hold, run the seconds and the peak MB. One printed line per tile;
    // false where a tile is refused or a check of any cap fails.
    bool runStage(std::string const& set, int map, std::vector<std::pair<int, int>> const& tiles,
                  PolygonsParams const& params, double (*peakMegabytes)());
}

#endif
