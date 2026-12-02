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

#ifndef MESH_FACE_HEIGHTS_H
#define MESH_FACE_HEIGHTS_H

#include "MeshClasses.h"
#include "MeshFaces.h"
#include "MeshStage.h"
#include "MeshTriangles.h"
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

// Stage 3's heights on pieces (pathing PA145 part b; PLAN: stage 3 measures a triangle against the piece's faces, not
// against sampled cells). The pieces stage gives a piece heights on its border only; inside, its triangles are
// measured against the faces it stands on, read again from the set's faces/ and classes/ (no file of its own).
//
// A piece's own faces (the rule of the hub's tools/nav/lib/mesh-drape.js, PA143c): of the faces of the tile's file and
// the files round it that look up, lie under no liquid and are of the piece's class (floor for a ground piece, steep
// for a steep one; other pieces have none), those under its triangles in plan view that are reached from the faces its
// border points lie on (within `hold` in plan view and `seed` in height), from face to touching face (a corner within
// the classes' gap + 0.02 yd of the other face in plan view and its step + 0.1 yd in height) and along the classes'
// joins. So a floor over or under the piece that it does not touch inside its outline gives it no height.
// Bound, counted: a piece no border point of which lies on a face of its class (unseeded) takes every face under it.
//
// The places: the corners of the piece's own faces, one place where several lie within `hold` of each other in plan
// view (the first in the order x, y, z). A place's heights are those of its own faces within `hold` of it: a riser's
// foot and top, or a floor its faces pass over, are each one height of the place. A triangle is judged at the places
// it holds by the fit's rule (MeshTriangles.h, with places for cells): the error of a place is the distance from the
// triangle to the nearest of its heights, and a place that becomes a point takes that height, so it is exact. Between
// its corners a face is flat: a triangle within the tolerance at the corners it holds is so over the faces under it
// whole; where a face's edge crosses a triangle's edge the two may part by more between corners (not judged).
// Bound, counted (Cover): a triangle whose centroid has no own face within `reach` in plan view (a gap the pieces
// stage bridged) keeps its corners' heights.
namespace MMAP::MeshFaceHeights
{
    inline constexpr double TOLERANCE = 0.5; // yd: stage 3's height tolerance on pieces where none is given (PA125)

    struct Params
    {
        double hold = 0.05; // yd in plan view: a border point on a face, a corner at a place
        double seed = 0.5;  // yd in height between a border point and its face
        double reach = 0.6; // yd in plan view: a triangle's centroid this near an own face lies on the faces
        double bin = 2.0;   // yd: the grids' cell
    };

    // A face file and its classes
    struct Tile
    {
        std::shared_ptr<MeshFaces::FaceFile> faces;
        std::shared_ptr<MeshClasses::Classes> classes;
    };

    // <set>/faces and <set>/classes of the tile (first; false with `error` set where either is missing, refused or
    // stale), then of the eight tiles round it where the set holds both and they match
    bool load(std::string const& set, int map, int tileX, int tileY, std::vector<Tile>& tiles, std::string& error);

    struct Counts
    {
        std::uint64_t pieces = 0;   // pieces judged against their faces (ground and steep)
        std::uint64_t noClass = 0;  // pieces of another area (liquid): their borders' heights stay
        std::uint64_t unseeded = 0; // pieces that take every face under them
        double unseededArea = 0.0;  // sq yd in plan view
        std::string unseededFirst;  // a border point of the first
        std::uint64_t ownFaces = 0;
        std::uint64_t neighbourFaces = 0; // of them from the files round the tile
        std::uint64_t places = 0;
        std::uint64_t welded = 0;  // corners within hold of a place kept before them
        std::uint64_t layered = 0; // places with two heights or more
        std::uint32_t files = 0;   // face files read
    };

    // The check's count of triangles off the faces
    struct Cover
    {
        std::uint64_t noFace = 0;
        double noFaceArea = 0.0; // sq yd in plan view
        std::string noFaceFirst; // the first one's centroid
    };

    class FaceIndex : public MeshTriangles::HeightIndex
    {
      public:
        // The faces of `tiles` (the tile's own first) near the stage's points. False with `error` set where the
        // first is not the stage's tile.
        bool Build(std::vector<Tile> const& tiles, MeshStage::Stage const& stage, std::string& error,
                   Params const& params = Params());

        // A piece's own faces and places, from its triangles (point triples of `stage`, the piece's outline)
        void Prepare(std::uint32_t piece, MeshStage::Stage const& stage, std::vector<std::uint32_t> const& tris);

        bool Rows(std::uint32_t piece) const override;
        void Judge(std::uint32_t piece, float const* a, float const* b, float const* c, bool const border[3],
                   std::vector<MeshTriangles::JudgedCell>& out) const override;
        void PlaceXY(std::uint32_t slot, std::int32_t row, std::int32_t col, float out[2]) const override;

        // Whether the piece has a class with faces (ground, steep)
        bool Judged(std::uint32_t piece) const { return piece < pieces_.size() && pieces_[piece].kind >= 0; }

        // Whether an own face of the piece lies within reach of (x, y) in plan view
        bool Near(std::uint32_t piece, double x, double y) const;

        std::size_t Places() const { return placeXY_.size() / 2; }

        std::string Json(Cover const& cover) const;

        Counts counts;

      private:
        struct Face
        {
            float v[9];   // x, y, z of its three corners, counter-clockwise seen from above
            float box[4]; // x0, y0, x1, y1
            std::uint32_t file;
        };

        struct Grid
        {
            double x0 = 0.0;
            double y0 = 0.0;
            double bin = 2.0;
            std::int64_t nx = 0;
            std::int64_t ny = 0;
            std::vector<std::uint32_t> start; // per cell (x * ny + y), and one more
            std::vector<std::uint32_t> items;

            std::int64_t CellX(double x) const;
            std::int64_t CellY(double y) const;
            // items whose boxes (x0, y0, x1, y1 per item) meet a cell, in the order of the items
            void Fill(std::vector<float> const& boxes, double minX, double minY, double maxX, double maxY, double cell);
        };

        struct PieceData
        {
            int kind = -1; // 0 floor, 1 steep, -1 none
            std::uint32_t placeFirst = 0;
            std::uint32_t placeCount = 0;
            std::uint32_t ownFirst = 0; // in own_, sorted
            std::uint32_t ownCount = 0;
            Grid grid; // its places
        };

        Params params_;
        double gap_ = 0.32;
        double step_ = 1.17;
        std::vector<Face> faces_;
        Grid byKind_[2];                       // the faces of each kind: floor, steep
        std::vector<std::uint32_t> joinStart_; // per face, and one more
        std::vector<std::uint32_t> joinTo_;
        std::vector<std::uint8_t> state_; // per face, while a piece is prepared: 0, 1 under it, 2 its own
        std::vector<std::uint32_t> touched_;
        std::vector<PieceData> pieces_;
        std::vector<std::uint32_t> own_;
        std::vector<float> placeXY_;             // x, y per place
        std::vector<std::uint32_t> heightStart_; // per place, and one more
        std::vector<float> heights_;
    };

    // The fit's rule checked on the triangles stage against the index: every triangle judged at its places
    // (FloorCheck: over is a fault; exempt by the rule; misplaced, a fault: an inner point of a judged piece at no
    // place of it with one of its heights), and the triangles off the faces counted in `cover`
    MeshTriangles::FloorCheck checkFaces(MeshStage::Stage const& tri, FaceIndex const& index, double tolerance,
                                         Cover& cover);
} // namespace MMAP::MeshFaceHeights

#endif
