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

#include "MeshPoints.h"
#include "MeshStage.h"
#include <cstddef>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

// Stage 3 of the staged mesh build (pathing PA123, PA.25 item 3): every floor piece of the points stage as triangles.
// First the constrained triangulation (PA123a), then the floor fit on the same mesh (PA123b, below the mesh): inner
// points where the floor's height needs them, and of two ways to join the same points the one nearer the floor.
// Each has a check of its own. No game types; the selftest is tests/mesh-triangles-selftest.cpp (the hub's
// tools/selftests.js).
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
//
// On pieces (PA145) the fit measures a piece against its own faces (MeshFaceHeights.h) instead of stage 1's cells.
namespace MMAP::MeshFaceHeights
{
    class FaceIndex;
}

namespace MMAP::MeshTriangles
{
    inline constexpr std::uint32_t NO_TRIANGLE = 0xffffffffu;
    inline constexpr std::uint32_t FRAME_POINT = 0xffffffffu; // a corner of the mesh's frame: no point of the stage

    // The exact turn a -> b -> c seen from above (MeshStage's, which the stage file judges its triangles by)
    using MeshStage::orient2d;

    // Twice the area of the triangle of three points of a point table in doubles on absolute coordinates, as the
    // stage file judged a triangle before PA124b2; stage 3 still asks it to be positive (fileTakes)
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
    // rewrites triangles in place and appends new ones (Changed() lists both); the two numbers Remove sets free
    // stay behind as no triangle (not Inside, no neighbours).
    class PieceMesh
    {
    public:
        // The piece's constrained triangulation. False with `error` set (it names the piece and the place) where
        // the piece's loops are not what this reads. The object is reused from piece to piece.
        bool Build(MeshStage::Stage const& stage, std::uint32_t piece, std::string& error);

        std::uint32_t Triangles() const { return static_cast<std::uint32_t>(in_.size()); }
        // points of the mesh, the frame's three included; the one Insert just took is Vertices() - 1
        std::uint32_t Vertices() const { return static_cast<std::uint32_t>(point_.size()); }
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

        // The triangles round a vertex Insert put in, counter-clockwise, each as triangle * 3 + the vertex's
        // corner. The corner after it is a point of the ring round the vertex, the edge from there the ring's.
        bool Round(std::uint32_t vertex, std::vector<std::uint32_t>& round) const;

        // That vertex taken out again: the triangles of `round` give way to `fill`, two fewer, three places on
        // the ring each (0 is the ring point of round[0]), counter-clockwise and with an area: the caller's part.
        // The new triangles take the first numbers of `round`.
        void Remove(std::vector<std::uint32_t> const& round, std::vector<std::uint8_t> const& fill);

        // Whether the edge may be flipped: free (no loop segment), and the two triangles' four corners a strictly
        // convex quad, so both new triangles have an area
        bool CanFlip(std::uint32_t t, int e) const;
        // The two triangles across the edge joined the other way; false (nothing changed) where CanFlip is
        bool Flip(std::uint32_t t, int e);

        // Whether the circle rule clearly asks for the edge's flip (a free edge; the quad's shape is CanFlip's)
        bool Circle(std::uint32_t t, int e) const;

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
        std::vector<std::uint8_t> in_;     // per triangle: 1 inside the piece, 0 outside, 2 given up by Remove
        std::vector<std::uint32_t> local_; // per stage point: its vertex while a piece is built
        std::vector<std::uint32_t> ids_;
        std::vector<std::uint32_t> stack_;
        std::vector<std::uint32_t> changed_;
        std::vector<std::uint32_t> corridor_;
        std::vector<std::uint32_t> upper_;
        std::vector<std::uint32_t> lower_;
        std::vector<std::uint32_t> ring_;
        std::vector<std::uint32_t> beyond_;
        std::vector<Rim> rim_;
        std::vector<std::pair<std::uint64_t, std::uint32_t>> edges_;
        std::vector<std::pair<std::uint32_t, std::uint32_t>> order_;
        std::vector<Job> work_;
        std::uint64_t rng_ = 0;
        std::uint32_t last_ = 0;
    };

    // -----------------------------------------------------------------------------------------------------------
    // The floor fit (PA123b, PA.25 item 3): a piece's triangles within heightTolerance of its floor, from the
    // border points and as few inner points as the method finds.
    //
    // The floor is the borders stage's heights file: the height of every cell of every piece. The place judged is
    // a cell's centre as a stage file can hold it: float32 of (x0 + row + 0.5) * cell and (y0 + col + 0.5) * cell.
    // The rule (checkFloor asserts it from the stage and the heights alone; the later stages are held to it):
    //   - A triangle is judged at the centres of its own piece's cells that lie on it, by exact turns: strictly
    //     inside, on an edge or at a corner. The surface's height there is surfaceAt, the error its distance from
    //     the cell's height. Two pieces over each other each read their own cells.
    //   - Exempt, counted with its largest error and never a fault: a centre on a border segment or at a loop
    //     point, and a centre so near a border segment of its triangle that the triangle between them has no area
    //     in a stage file's arithmetic (fileTakes). No point can go there: a border keeps its points, so two pieces
    //     and two tiles still meet.
    //   - Counted, not judged: a cell of the piece that none of its triangles covers, and a centre under them
    //     that is no cell of the piece (stage 2 moved the border there).
    //   - Every other centre lies within heightTolerance of its triangle.
    //
    // The fit, piece by piece on the constrained triangulation:
    //   1. Flips. An edge between two triangles is flipped when the other pair is nearer the floor: the smaller
    //      worst error of the two triangles, then the smaller worst error of the better one, then the smaller sum
    //      of squared errors (errors in steps of 1/1024 yd, so these are whole numbers). Where both pairs are equal
    //      the circle rule decides. A flip never makes a triangle a stage file refuses.
    //   2. While a judged place is further off than the tolerance, the worst one of the piece is dealt with: first
    //      two flips together are tried round its triangle (lookAhead; a stair's foot and top are often out of a
    //      single flip's reach), and where none brings the three triangles nearer the floor the place becomes a
    //      point with its cell's height, followed by the flips of 1 round it.
    //   3. Every inner point is then tried once more, the last first: it is taken out where the ring of points
    //      round it can be joined without it and every judged place stays within the tolerance (of all ways to
    //      join the ring, up to 16 points, the one with the smallest worst error). A point whose neighbour went is
    //      tried again. What is left is what the method needs: the points of 2 follow the worst places, which lie
    //      along a stair's foot and top, and once enough of them stand on such a line most can go.
    // Why it ends: in 2 a point stays, and a cell that is a point is exact, so there are at most as many points as
    // cells; in 3 every try either takes a point out or ends, and a new try comes only from a point taken out.
    // Between two points the triangulations of the same points are finitely many, and every flip lowers, in
    // this order, the list of all triangles' worst errors sorted from the largest, the sum of all squared errors,
    // and for an equal floor the circle rule's own measure (Lawson); a triangle's numbers do not depend on how it
    // is held, so no triangulation comes back. A place where the file's arithmetic lets no point go is set aside
    // until its triangle changes; one left over fails the floor check.
    inline constexpr std::uint32_t NO_CELL = 0xffffffffu;

    // The height of triangle a, b, c (x, y, z each) at a place (x, y) on it: the corners' heights weighed by the
    // areas the place makes with the opposite sides, so it stays between the lowest and the highest corner however
    // thin the triangle is. The same number whichever corner the triangle starts from.
    double surfaceAt(float const* a, float const* b, float const* c, float const* place);

    // Whether the triangle has an area above 0 in doubles on absolute coordinates (storedArea2) whichever corner it
    // starts from: what the stage file asked before PA124b2, which stage 3 keeps asking until it is built again
    bool fileTakes(float const* a, float const* b, float const* c);

    // yd2: a place that makes a larger triangle with a border edge is far beyond what the file's arithmetic can turn
    // over (its rounding stays below 1e-6 yd2 anywhere on a map), so it is not asked
    inline constexpr double THIN_AREA = 1e-4;

    struct JudgedCell
    {
        std::uint32_t slot; // the cell: its index in the heights file's heights (faces: the place's index)
        std::int32_t row;
        std::int32_t col;
        std::uint8_t where;  // 0 strictly inside, 1 on an edge between its ends, 2 at a corner
        std::uint8_t index;  // the edge (from corner index) or the corner
        std::uint8_t exempt; // 1: on a border edge, or too near one for a point (the rule); corners: the caller's
        double error;        // yd, from the surface to the cell's height
        double height;       // yd: that height (faces: the place's height nearest the surface), a point's there
    };

    // What the fit is measured against: the places of a piece, each judged on a triangle that holds it
    class HeightIndex
    {
    public:
        virtual ~HeightIndex() = default;

        virtual bool Rows(std::uint32_t piece) const = 0; // the piece has places
        // The judged places of triangle a, b, c (x, y, z each; counter-clockwise) of a piece. `border`: edge e (from
        // corner e) is a loop segment.
        virtual void Judge(std::uint32_t piece, float const* a, float const* b, float const* c, bool const border[3],
                           std::vector<JudgedCell>& out) const = 0;
        // x and y of a judged place as a point would hold them
        virtual void PlaceXY(std::uint32_t slot, std::int32_t row, std::int32_t col, float out[2]) const = 0;
    };

    // The heights file by piece and row
    class FloorIndex : public HeightIndex
    {
    public:
        // False with `error` set where the heights file is not this stage's (pieces, cell size, run order)
        bool Build(MeshStage::FloorHeights const& floor, MeshStage::Stage const& stage, std::string& error);

        bool Rows(std::uint32_t piece) const override { return rowOff_[piece + 1] > rowOff_[piece]; } // it has cells
        void PlaceXY(std::uint32_t, std::int32_t row, std::int32_t col, float out[2]) const override
        {
            out[0] = CentreX(row);
            out[1] = CentreY(col);
        }
        float CentreX(std::int64_t row) const
        {
            return static_cast<float>((static_cast<double>(floor_->x0 + row) + 0.5) * floor_->cellSize);
        }
        float CentreY(std::int64_t col) const
        {
            return static_cast<float>((static_cast<double>(floor_->y0 + col) + 0.5) * floor_->cellSize);
        }
        double Height(std::uint32_t slot) const // world z of a cell
        {
            return static_cast<double>(floor_->z0 + floor_->heights[slot]) * floor_->cellHeight;
        }

        // The judged places of triangle a, b, c (x, y, z each; counter-clockwise) of a piece, in the order of row
        // and column. `border`: edge e (from corner e) is a loop segment.
        void Judge(std::uint32_t piece, float const* a, float const* b, float const* c, bool const border[3],
                   std::vector<JudgedCell>& out) const override;

    private:
        MeshStage::FloorHeights const* floor_ = nullptr;
        std::vector<std::uint32_t> cellStart_; // per run: the slot of its first cell
        std::vector<std::int64_t> row0_;       // per piece: its first row
        std::vector<std::uint32_t> rowOff_;    // per piece: where its rows start in rowRun_ (pieces + 1)
        std::vector<std::uint32_t> rowRun_;    // per piece and row of its span, and one more: the row's first run
    };

    struct TrianglesParams
    {
        double heightTolerance = 0.0; // yd: how far a judged place may lie from its triangle; 0: the points
                                      // stage's own (a smaller one is refused: its borders could not meet it)
        int lookAhead = 2;            // flips tried together before a place becomes a point: 1 or 2
        std::string in = "points";    // the stage read: points (with stage 1's heights) or pieces (PA143, alone)
    };

    struct FitCounts
    {
        std::uint64_t inside = 0;      // inner points put inside a triangle
        std::uint64_t onEdge = 0;      // and on an edge between two
        std::uint64_t besideEdge = 0;  // of the first: the edge beside it was split, as the file's arithmetic asks
        std::uint64_t floorFlips = 0;  // edges flipped for the floor
        std::uint64_t circleFlips = 0; // edges flipped for the circle rule, the floor being equal
        std::uint64_t pairs = 0;       // two flips taken together
        std::uint64_t pairTries = 0;   // first flips of a pair tried
        std::uint64_t removed = 0;     // inner points taken out again (innerPoints counts what is left)
        std::uint64_t removeTries = 0;
        std::uint64_t blocked = 0;     // places over the tolerance where no point could go (the check counts them)
        std::uint64_t scanned = 0;     // cell centres weighed: the work
    };

    struct TrianglesReport
    {
        std::uint64_t pieces = 0;
        std::uint64_t points = 0;      // of the points stage
        std::uint64_t innerPoints = 0; // added by the floor fit
        std::uint64_t triangles = 0;
        MeshCounts mesh;               // summed over the pieces (longestCorridor: the longest)
        FitCounts fit;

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

    // What the floor check counts for the pieces of one area id
    struct FloorArea
    {
        std::uint64_t loopPoints = 0; // corners of the pieces' loops
        std::uint64_t innerPoints = 0;
        std::uint64_t triangles = 0;
        std::uint64_t judged = 0;
        std::uint64_t over = 0;
        std::uint64_t exempt = 0;
        std::uint64_t uncovered = 0;
        std::uint64_t gained = 0;
        double max = 0.0;       // yd: the largest error of a judged place
        double exemptMax = 0.0; // and of an exempt one
    };

    struct FloorCheck
    {
        double tolerance = 0.0;
        std::uint64_t structure = 0;  // the heights file is not this stage's, a triangle of no piece
        std::uint64_t misplaced = 0;  // inner points not at the centre of a cell of their piece with its height
        std::uint64_t over = 0;       // judged places further from their triangle than the tolerance
        std::uint64_t judged = 0;     // (no fault, as all below)
        std::uint64_t exempt = 0;     // places no point can go: on a border segment, at a loop point, exemptThin
        std::uint64_t exemptOver = 0; // of them further off than the tolerance
        std::uint64_t exemptThin = 0; // of them beside a border segment, within the file's arithmetic
        double exemptMax = 0.0;       // yd
        std::uint64_t uncovered = 0;  // cells of a piece under none of its triangles
        std::uint64_t gained = 0;     // centres under a piece's triangles that are no cell of it
        std::uint64_t innerPoints = 0;
        // inner points within one cell (seen from above) of a border segment of their piece whose height at the
        // place nearest the point is further than the tolerance from the point's: what the strict rule costs
        // beside borders that are themselves off the floor
        std::uint64_t nearBadBorder = 0;
        MeshPoints::Histogram error;      // of the judged places, yd
        FloorArea byArea[17];             // by the piece's area id (ids above 16 with 16)
        std::string first;                // the first fault in words
        std::vector<std::uint32_t> blame; // points near a fault

        bool Ok() const { return !structure && !misplaced && !over; }

        std::string Json() const;
    };

    struct TrianglesResult
    {
        MeshStage::Stage stage; // the triangles stage, header fields included
        TrianglesReport report;
        TrianglesCheck check;
        FloorCheck floor; // with a heights file only
    };

    // The triangles stage of a tile: the stage's points, flags, pieces and loops as they are, every piece's
    // triangles (triPiece ascending, the same bytes for the same input), the header's params and its fields edges
    // and links copied, report and check added. With the heights file the floor fit runs: inner points are
    // appended (flags 0, at a cell's centre with its height), the header's heightTolerance and lookAhead are the
    // fit's, and the field floor holds checkFloor's verdict (result.floor). False with `error` set where a piece
    // cannot be triangulated (the tile fails; no piece is skipped) or the tolerance or the heights file is not
    // this stage's. The checks' verdicts are in result.check and result.floor.
    bool triangulate(MeshStage::Stage const& points, MeshStage::FloorHeights const* floor,
                     TrianglesParams const& params, TrianglesResult& result, std::string& error);

    // The same on a pieces stage, the fit measured against the pieces' faces (PA145): `faces` built for the stage's
    // tile (MeshFaceHeights::FaceIndex::Build), each piece prepared here before its fit; the tolerance is the given
    // one, else the stage's heightTolerance, else MeshFaceHeights::TOLERANCE. The field floor holds checkFaces'
    // verdict (result.floor), the field faces the index's counts and the triangles off the faces.
    bool triangulate(MeshStage::Stage const& pieces, MeshFaceHeights::FaceIndex& faces, TrianglesParams const& params,
                     TrianglesResult& result, std::string& error);

    // The triangulation alone, without a floor
    bool triangulate(MeshStage::Stage const& points, TrianglesResult& result, std::string& error);

    // The rules above, checked from the points stage and the triangles stage alone: no part of the triangulation
    // is used but orient2d
    TrianglesCheck checkCover(MeshStage::Stage const& points, MeshStage::Stage const& triangles);

    // The floor rule, checked from the triangles stage and the heights file alone. Of the fit it uses nothing; of
    // the stage's code the rule's own definitions: orient2d, surfaceAt and fileTakes.
    FloorCheck checkFloor(MeshStage::Stage const& triangles, MeshStage::FloorHeights const& floor, double tolerance);

    // --stage triangles: per tile of the list (stage file names' x, y), <set>/points/<name>.mstage and the heights
    // file <set>/borders/<name>.mfloor become <set>/triangles/<name>.mstage, its header's field run the seconds and
    // the peak MB. One printed line per tile; false where a tile is refused or a check fails. With params.in pieces
    // the stage reads <set>/pieces and, for the fit, the face and classes files of the tile and those round it
    // (MeshFaceHeights::load) instead of a heights file.
    bool runStage(std::string const& set, int map, std::vector<std::pair<int, int>> const& tiles,
                  TrianglesParams const& params, double (*peakMegabytes)());
}

#endif
