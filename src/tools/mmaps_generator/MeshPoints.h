/*
 * This file is part of the AzerothCore Project. See AUTHORS file for Copyright
 * information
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

#ifndef MESH_POINTS_H
#define MESH_POINTS_H

#include "MeshStage.h"
#include <cstdint>
#include <string>
#include <vector>

// Stage 2 of the staged mesh build (pathing PA122): stage 1's borders with far
// fewer points. It reads a tile's borders stage, its heights file and the
// borders stages of the tiles beside it, and writes the points stage: the same
// pieces and loops, in the same order and winding, each loop a subsequence of
// its borders loop. Points are only dropped, never moved or added, so a border
// between two pieces, which uses the same points on both sides, is cut once for
// both, and two tiles keep the same points on their shared edge.
//
// The rules (the checker, checkPoints, asserts each of them from the two stages
// alone):
//   - A border line runs between fixed points, which stay: a junction (flag 1),
//   a link's end (flag 4), a point
//     whose border graph has not two neighbours (a piece touching itself passes
//     its point twice), a tile corner and the ends of a tile edge's runs
//     (below). A loop with no fixed point, or a line that ends where it starts,
//     gets its anchors from its own points (the lowest x, y, z; the farthest
//     from it; the farthest from both).
//   - Along a tile's edge a run lies between points that in either tile are not
//   plain (plain: only the edge flag,
//     two border neighbours, both on that edge line, the same in both tiles);
//     it is cut by height alone from the shared points in ascending coordinate,
//     so both tiles cut it alike. Without the neighbour's file the tile's own
//     view decides (the header's run names the neighbours read; the tile is
//     rerun when they exist).
//   - Every removed point lies within borderDistance of its new segment seen
//   from above and within
//     heightTolerance of the segment's height there; the floor cells of the
//     pieces on both sides under an inner segment lie within heightTolerance of
//     it, or no further off than the old border's points at that cell.
//   - No two segments of one level (heights within walkableHeight) or of one
//   piece cross or touch but at a shared
//     point, or where their old runs did (two floors' segments on one line
//     touch along the part of the stretch they share where their gap, linear
//     along it, is under walkableHeight; there both old runs lay on the line);
//     no point of the level lies between an old run and its new segment or on
//     it (on the half-cell lattice the points lie on: a segment through a loop
//     point of its piece closes the floor there to a point, PA125);
//     every loop keeps three points or more, its winding and an area; every
//     hole stays inside its outer loop and outside the other holes.
//   - A passage: where a ray from the middle of a border segment, across its
//   piece's floor, meets another border of
//     the level (one that shares no point with the segment, not the tile's
//     edge) within `passage`, the width along the same line through the ray's
//     middle stays at least max(old - one cell, old / 2).
// A cut that would break one gets its points back; an edge run, once chosen, is
// never changed by this repair.
namespace MMAP::MeshPoints
{
    struct PointsParams
    {
        double borderDistance = 0.21; // yd: how far a removed point may lie from its
                                      // new segment, seen from above
        double heightTolerance = 0.5; // yd: and from the segment's height
        bool repair = true;           // tests only: false keeps a cut the check refuses, to
                                      // show what it refuses
    };

    // The tile as the stage sees it: from the borders stage's header and the
    // heights file
    struct TileFrame
    {
        double cell = 0.0;       // yd
        double cellHeight = 0.0; // yd
        double level = 0.0;      // yd: two places closer in height than the bot's height
                                 // are on one level
        double passage = 0.0;    // yd of floor: a passage narrower than this keeps its
                                 // width (3 yd less the radius twice)
        double lines[4] = {};    // the tile's edge lines by side: 0 lower world y, 1
                                 // higher x, 2 higher y, 3 lower x

        // the sides whose edge line the place lies on, as bits
        int OnEdge(double x, double y) const;
    };

    bool tileFrame(MeshStage::Stage const& borders, MeshStage::FloorHeights const& floor, TileFrame& frame,
                   std::string& error);

    struct Histogram
    {
        double bin = 0.01;                 // yd
        std::vector<std::uint64_t> counts; // per bin; the last one also holds everything beyond it
        std::uint64_t n = 0;
        double max = 0.0;

        void Add(double v);
        double Quantile(double q) const; // the upper edge of the bin that holds it
        std::string Json() const;
    };

    struct PointsReport
    {
        std::uint64_t pointsBefore = 0;
        std::uint64_t pointsAfter = 0;
        std::uint64_t loops = 0;
        std::uint64_t loopsBySize[6] = {}; // 3, 4, 5-8, 9-16, 17-64, 65 and more points
        std::uint64_t chains = 0;          // border lines between fixed points that had points to drop
        std::uint64_t anchoredLoops = 0;   // lines that got anchors of their own
        std::uint64_t edgeRuns = 0;
        std::uint64_t edgeRemoved = 0; // points the edge runs dropped
        std::uint64_t passageRays = 0; // rays that found a passage narrower than the frame's
        std::uint32_t repairedChains = 0;
        std::uint32_t repairRounds = 0;
        Histogram plan;         // removed points: distance to the new segment, seen from above
        Histogram height;       // and off its height
        double lost[17] = {};   // yd2 of floor by area id: the borders' cells outside the new loops
        double gained[17] = {}; // and cells inside the new loops that were not the piece's

        std::string Json() const;
    };

    struct PointsCheck
    {
        std::uint64_t structure = 0;      // pieces, loops or points that are not the borders' (a moved or new
                                          // point, a loop that is not its borders loop's kept points in order)
        std::uint64_t fixedRemoved = 0;   // fixed points dropped
        std::uint64_t loopFaults = 0;     // loops under three points, with a point twice
                                          // in a row, no area or the other winding
        std::uint64_t holes = 0;          // holes outside their outer loop or inside another hole
        std::uint64_t crossings = 0;      // changed segments that cross or touch another of their level or piece
        std::uint64_t regions = 0;        // points of the level between an old run and its new segment
        std::uint64_t planFaults = 0;     // removed points beyond borderDistance
        std::uint64_t heightFaults = 0;   // removed points beyond heightTolerance
        std::uint64_t floorFaults = 0;    // floor cells under a changed segment beyond the tolerance
        std::uint64_t passages = 0;       // passages narrower than allowed
        std::uint64_t segments = 0;       // the points stage's segments (no fault)
        std::uint64_t changed = 0;        // of them with dropped points (no fault)
        std::uint64_t rays = 0;           // passage rays checked (no fault)
        std::uint64_t inputCrossings = 0; // segments that meet by the level rule as the old runs did (no fault)
        std::string first;                // the first fault in words
        std::vector<std::uint32_t> blame; // borders points near a fault, for the repair

        bool Ok() const
        {
            return !structure && !fixedRemoved && !loopFaults && !holes && !crossings && !regions && !planFaults &&
                   !heightFaults && !floorFaults && !passages;
        }

        std::string Json() const;
    };

    struct PointsResult
    {
        MeshStage::Stage stage;              // the points stage, header fields included
        std::vector<std::uint32_t> oldIndex; // per point of it: its index in the borders stage
        PointsReport report;
        PointsCheck check;
        int neighboursRead = 0; // bits by side
    };

    // The points stage of a tile. `neighbours`: the borders stages of the tiles
    // beside it by side (see TileFrame's lines), null where there is none. False
    // with `error` set where the input is not a borders stage this reads.
    bool cutPoints(MeshStage::Stage const& borders, MeshStage::FloorHeights const& floor,
                   MeshStage::Stage const* const neighbours[4], PointsParams const& params, PointsResult& result,
                   std::string& error);

    // The stage of a chosen set of the borders' points: every loop keeps its kept
    // points in order, starting at its first kept one; the point table keeps their
    // order. Header: the borders' map and tile, stage "points".
    void keepPoints(MeshStage::Stage const& borders, std::vector<std::uint8_t> const& keep, MeshStage::Stage& out,
                    std::vector<std::uint32_t>& oldIndex);

    // The floor the stage's loops enclose against the borders' cells (the heights
    // file), yd2 by area id
    void floorChange(MeshStage::Stage const& stage, MeshStage::FloorHeights const& floor, double lost[17],
                     double gained[17]);

    // Every rule above, checked from the borders stage, its heights, its neighbours
    // and the points stage (whose params borderDistance and heightTolerance it
    // reads) alone: no part of the cut is used.
    PointsCheck checkPoints(MeshStage::Stage const& borders, MeshStage::FloorHeights const& floor,
                            MeshStage::Stage const* const neighbours[4], MeshStage::Stage const& points);

    // Where segments a-b and c-d (x, y, z) lie on one line seen from above and
    // share a stretch of it: the stretch as parameters lo < hi along a-b and the
    // gap (a-b's height minus c-d's) at both ends, linear between them. The
    // check's measure of such a touch; false where they share no stretch.
    struct Overlap
    {
        double lo = 0.0;
        double hi = 0.0;
        double g0 = 0.0;
        double g1 = 0.0;
    };
    bool overlapOf(double const* a, double const* b, double const* c, double const* d, Overlap& o);

    // The stage's run (mmaps_generator --stage points): each tile of the list (the stage files' tile x and y)
    // from <set>/borders, its heights file and the borders stages beside it that exist into <set>/points, with
    // the run's seconds and peak MB in the header's run field and one printed line per tile. False where a file
    // is missing or refused or a tile's check fails (that tile's stage is written all the same).
    bool runStage(std::string const& set, int map, std::vector<std::pair<int, int>> const& tiles,
                  PointsParams const& params, double (*peakMegabytes)());
} // namespace MMAP::MeshPoints

#endif
