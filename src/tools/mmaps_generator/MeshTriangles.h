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

#ifndef MESH_TRIANGLES_H
#define MESH_TRIANGLES_H

#include "MeshStage.h"
#include <cstddef>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

// Stage 3 of the staged mesh build (pathing PA123, PA.25 item 3): every floor piece of the points stage as triangles.
// This part (PA123a) is the constrained triangulation and its cover check; the floor fit (inner points where the
// floor's height needs them) works on the same mesh. No game types; the selftest is
// tests/mesh-triangles-selftest.cpp (the hub's tools/selftests.js).
//
// What it reads: a stage's pieces and loops (the points stage's in the run; the borders stage's are the same thing
// with more points). Outer loops run counter-clockwise and holes clockwise seen from above, so the piece lies left of
// every segment. A loop may pass a point several times (a piece that touches itself there); two loops of a piece
// share no point, a place holds one point of a piece, and no two segments of a piece meet but at a shared point.
// Pieces are triangulated one by one from their own points alone: two pieces over each other may cross in plan.
//
// The rules (checkCover asserts them from the two stages alone):
//   - Every loop segment is a triangle's edge; no point is added on one, so two pieces and two tiles still meet
//     point for point.
//   - A piece's triangles cover it exactly once and nothing else: every triangle is wound counter-clockwise with an
//     area, and the directed edges of a piece's triangles cancel in opposite pairs except the loops' segments, each
//     of which is left over once, in the loop's direction.
//   - Nothing is dropped (PA.13): an input that breaks the rules above (two points at one place, a point on a
//     segment, crossing segments, a loop wound the wrong way) fails the tile by name, with the piece and the place.
//   - The triangulation is Delaunay within the borders where that is clear: all turns are judged exactly on the
//     stored float32 values (no epsilon), and an edge is flipped for the circle rule only when the rounding error
//     cannot have made the answer. So four points on one circle (the corners of a cell grid) end the flips, and a
//     thin triangle is no fault.
namespace MMAP::MeshTriangles
{
    inline constexpr std::uint32_t NO_TRIANGLE = 0xffffffffu;
    inline constexpr std::uint32_t FRAME_POINT = 0xffffffffu; // a corner of the mesh's frame: no point of the stage

    // The turn a -> b -> c seen from above: +1 counter-clockwise, -1 clockwise, 0 on one line. Exact for every finite
    // float32 (x at [0], y at [1]).
    int orient2d(float const* a, float const* b, float const* c);

    // Twice the area of the triangle of three points of a point table as the stage file's writer and reader judge it
    // (MeshStage's area2: doubles on absolute coordinates); they refuse a triangle where this is not positive
    double storedArea2(std::vector<float> const& points, std::uint32_t a, std::uint32_t b, std::uint32_t c);

    enum class Place : std::uint8_t
    {
        Inside,  // strictly inside a triangle
        OnEdge,  // on a triangle's edge, between its ends
        OnPoint, // at a point of the mesh
        Outside  // beyond the mesh's frame
    };

    struct MeshCounts
    {
        std::uint64_t segments = 0;         // loop segments
        std::uint64_t recovered = 0;        // of them not an edge of the triangulation of the points alone
        std::uint64_t corridorTriangles = 0; // triangles those crossed
        std::uint64_t longestCorridor = 0;
        std::uint64_t flips = 0;            // edges flipped for the circle rule
        std::uint64_t spikes = 0;           // segments a loop runs both ways (floor on both sides)
    };

    // One piece's triangles with their neighbours. The mesh fills a frame far around the piece (three corners that
    // are no points of the stage), so every triangle has three neighbours but at the frame's own edges; Inside()
    // tells the piece's triangles from the rest. An edge of triangle t is e = 0..2, from corner e to corner
    // (e + 1) % 3, counter-clockwise; Neighbour(t, e) lies across it. Triangle numbers stay valid: a change
    // rewrites triangles in place and appends new ones (Changed() lists both).
    class PieceMesh
    {
    public:
        // The piece's constrained triangulation. False with `error` set (it names the piece and the place) where
        // the piece's loops are not what this reads. The object is reused from piece to piece.
        bool Build(MeshStage::Stage const& stage, std::uint32_t piece, std::string& error);

        std::uint32_t Triangles() const { return static_cast<std::uint32_t>(in_.size()); }
        bool Inside(std::uint32_t t) const { return in_[t] == 1; }
        // the stage's point index of a corner, FRAME_POINT for a corner of the frame
        std::uint32_t Point(std::uint32_t t, int corner) const { return point_[v_[t * 3u + corner]]; }
        float const* At(std::uint32_t t, int corner) const { return &xy_[v_[t * 3u + corner] * 2u]; } // x, y
        std::uint32_t Neighbour(std::uint32_t t, int e) const { return n_[t * 3u + e]; }
        bool Border(std::uint32_t t, int e) const; // the edge is a loop segment: it never changes

        // Where a place lies. `t` is where the walk starts and becomes the triangle found; `e` its edge (OnEdge) or
        // its corner (OnPoint). Exact; the same calls give the same walk.
        Place Locate(float x, float y, std::uint32_t& t, int& e);

        // A new point of the stage (index `point`, at x, y) put into the piece's triangles: strictly inside one of
        // them (it becomes three) or on a free edge between two (they become four). `hint`: a triangle near it.
        // False with `where` and `error` set, and nothing changed, for a place on a border segment, at a point of
        // the mesh or outside the piece. No edge is flipped: see Delaunay.
        bool Insert(std::uint32_t point, float x, float y, std::uint32_t hint, Place& where, std::string& error);

        // Whether the edge may be flipped: free (no loop segment), and the two triangles' four corners a strictly
        // convex quad, so both new triangles have an area
        bool CanFlip(std::uint32_t t, int e) const;
        // The two triangles across the edge joined the other way; false (nothing changed) where CanFlip is
        bool Flip(std::uint32_t t, int e);

        // The circle rule restored round the given triangles (free edges only, flips that are clear only)
        void Delaunay(std::vector<std::uint32_t> const& triangles);

        // The triangles changed or added since the list was last cleared (a triangle may be listed twice)
        std::vector<std::uint32_t>& Changed() { return changed_; }

        // The piece's triangles as stage point indices, three per triangle, appended to `tris`
        void Emit(std::vector<std::uint32_t>& tris) const;

        MeshCounts counts; // of the last Build

    private:
        struct Rim
        {
            std::uint64_t key;       // from << 32 | to, as the removed triangle ran
            std::uint32_t neighbour; // across it
            std::uint8_t own;
        };

        struct Job
        {
            std::uint32_t p;
            std::uint32_t q;
            std::size_t lo;
            std::size_t hi;
        };

        float const* XY(std::uint32_t vertex) const { return &xy_[vertex * 2u]; }
        std::uint32_t AddVertex(std::uint32_t point, float x, float y);
        int EdgeTo(std::uint32_t t, std::uint32_t neighbour) const;
        void Relink(std::uint32_t t, std::uint32_t from, std::uint32_t to);
        void Split3(std::uint32_t t, std::uint32_t vertex);
        void Split4(std::uint32_t t, int e, std::uint32_t vertex);
        void DoFlip(std::uint32_t t, int e, std::uint32_t u, int f);
        void Legalize();
        bool BuildPoints(MeshStage::Stage const& stage, MeshStage::Piece const& piece, std::string& error);
        bool Segment(std::uint32_t a, std::uint32_t b, std::string& error);
        bool Fill(std::uint32_t p, std::uint32_t q, std::vector<std::uint32_t> const& chain, std::size_t& used);
        bool Classify(std::string& error);
        std::string Where(std::uint32_t vertex) const;

        std::vector<float> xy_;            // per vertex: x, y; vertices 0..2 are the frame
        std::vector<std::uint32_t> point_; // per vertex: the stage's point
        std::vector<std::uint32_t> vt_;    // per vertex: one triangle at it
        std::vector<std::uint32_t> v_;     // per triangle: three vertices, counter-clockwise
        std::vector<std::uint32_t> n_;     // per triangle and edge: the triangle across
        std::vector<std::uint8_t> own_;    // per triangle and edge: loop segments running along it in its direction
        std::vector<std::uint8_t> in_;     // per triangle: 1 inside the piece, 0 outside
        std::vector<std::uint32_t> local_; // per stage point: its vertex while a piece is built
        std::vector<std::uint32_t> ids_;
        std::vector<std::uint32_t> stack_;
        std::vector<std::uint32_t> changed_;
        std::vector<std::uint32_t> corridor_;
        std::vector<std::uint32_t> upper_;
        std::vector<std::uint32_t> lower_;
        std::vector<Rim> rim_;
        std::vector<std::pair<std::uint64_t, std::uint32_t>> edges_;
        std::vector<std::pair<std::uint32_t, std::uint32_t>> order_;
        std::vector<Job> work_;
        std::uint64_t rng_ = 0;
        std::uint32_t last_ = 0;
    };

    struct TrianglesReport
    {
        std::uint64_t pieces = 0;
        std::uint64_t points = 0;      // of the points stage
        std::uint64_t innerPoints = 0; // added by the floor fit
        std::uint64_t triangles = 0;
        MeshCounts mesh;               // summed over the pieces (longestCorridor: the longest)

        std::string Json() const;
    };

    struct TrianglesCheck
    {
        std::uint64_t structure = 0;       // pieces, loops or points of the points stage that are not kept
        std::uint64_t triangleFaults = 0;  // a bad index or piece, a point twice, no area or wound clockwise
        std::uint64_t overlaps = 0;        // edges two triangles of a piece run along in the same direction
        std::uint64_t cover = 0;           // edges whose triangles do not cancel as the loops say (a gap, a
                                           // triangle beyond a border)
        std::uint64_t missingSegments = 0; // loop segments that are no triangle's edge
        std::uint64_t areaFaults = 0;      // pieces whose triangles' areas do not sum to the loops' area
        std::uint64_t unusedPoints = 0;
        std::uint64_t writer = 0;          // 1: the stage is not a file the writer takes
        std::uint64_t triangles = 0;       // (no fault)
        std::uint64_t innerPoints = 0;     // points on no loop (no fault)
        std::uint64_t segments = 0;        // loop segments (no fault)
        std::string first;                 // the first fault in words
        std::vector<std::uint32_t> blame;  // points near a fault

        bool Ok() const
        {
            return !structure && !triangleFaults && !overlaps && !cover && !missingSegments && !areaFaults &&
                   !unusedPoints && !writer;
        }

        std::string Json() const;
    };

    struct TrianglesResult
    {
        MeshStage::Stage stage; // the triangles stage, header fields included
        TrianglesReport report;
        TrianglesCheck check;
    };

    // The triangles stage of a tile: the stage's points, flags, pieces and loops as they are, every piece's
    // triangles (triPiece ascending, the same bytes for the same input), the header's params and its fields edges
    // and links copied, report and check added. False with `error` set where a piece cannot be triangulated (the
    // tile fails; no piece is skipped). The check's verdict is in result.check.
    bool triangulate(MeshStage::Stage const& points, TrianglesResult& result, std::string& error);

    // The rules above, checked from the points stage and the triangles stage alone: no part of the triangulation
    // is used but orient2d
    TrianglesCheck checkCover(MeshStage::Stage const& points, MeshStage::Stage const& triangles);
}

#endif
