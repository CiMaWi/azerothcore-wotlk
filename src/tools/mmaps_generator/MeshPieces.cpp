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

#include "MeshPieces.h"
#include "clipper2/clipper.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <limits>
#include <map>
#include <memory>
#include <numeric>
#include <set>
#include <tuple>
#include <unordered_map>

namespace MMAP::MeshPieces
{
    namespace
    {
        using MeshClasses::Classes;
        using MeshFaces::FaceFile;
        using MeshStage::Stage;
        namespace C2 = Clipper2Lib;

        constexpr double GRID = 1600.0 / 3.0;
        constexpr double PI = 3.14159265358979323846;
        constexpr std::uint32_t NONE = 0xffffffffu;

        enum Kind : std::uint8_t
        {
            K_GROUND,
            K_STEEP,
            K_HIDDEN,
            K_CONNECTOR,
            K_LIQUID, // water
            K_OBSTACLE,
            K_MAGMA,
            K_SLIME
        };

        // a liquid's surface: water, magma or slime, each its own kind of piece (PA144 part c)
        bool Liquid(std::uint8_t kind) { return kind == K_LIQUID || kind == K_MAGMA || kind == K_SLIME; }

        // neighbours join within a family: ground and hidden, steep, or a liquid's surface
        int Family(std::uint8_t kind)
        {
            return kind == K_GROUND || kind == K_HIDDEN ? 0 : kind == K_STEEP ? 1 : Liquid(kind) ? 2 : -1;
        }

        // Detour's area id of a piece of the kind: ground 1, magma 2, slime 4, water 8, steep 16
        std::uint8_t AreaOf(std::uint8_t kind)
        {
            return kind == K_STEEP ? 16 : kind == K_LIQUID ? 8 : kind == K_MAGMA ? 2 : kind == K_SLIME ? 4 : 1;
        }

        // the kinds of the water cuts' places (Stats::WaterPlace)
        char const* WaterKind(int kind)
        {
            return kind == 0 ? "floor under a surface" : kind == 1 ? "liquid under terrain" : "kept, a layer between";
        }

        struct UnionFind
        {
            std::vector<std::uint32_t> up;

            explicit UnionFind(std::size_t n = 0) : up(n) { std::iota(up.begin(), up.end(), 0u); }

            std::uint32_t Find(std::uint32_t x)
            {
                while (up[x] != x)
                {
                    up[x] = up[up[x]];
                    x = up[x];
                }
                return x;
            }

            // the smaller root stays, so the result does not hang on the order of the
            // unions
            bool Unite(std::uint32_t a, std::uint32_t b)
            {
                a = Find(a);
                b = Find(b);
                if (a == b)
                    return false;
                if (a < b)
                    up[b] = a;
                else
                    up[a] = b;
                return true;
            }
        };

        // a place on the lattice: x, y in half cells, z in cell heights
        struct Place
        {
            std::int64_t x = 0;
            std::int64_t y = 0;
            std::int64_t z = 0;

            bool operator<(Place const& o) const { return std::tie(x, y, z) < std::tie(o.x, o.y, o.z); }
            bool operator==(Place const& o) const { return x == o.x && y == o.y && z == o.z; }
        };

        // ids per cell seen from above over the window
        struct Grid
        {
            double x0 = 0.0;
            double y0 = 0.0;
            double size = 1.0;
            int nx = 1;
            int ny = 1;
            std::vector<std::vector<std::uint32_t>> cells;

            void Init(double minX, double minY, double maxX, double maxY, double cell)
            {
                x0 = minX;
                y0 = minY;
                size = cell;
                nx = std::max(1, int(std::ceil((maxX - minX) / cell)));
                ny = std::max(1, int(std::ceil((maxY - minY) / cell)));
                cells.assign(std::size_t(nx) * std::size_t(ny), {});
            }

            int Cx(double x) const { return std::clamp(int(std::floor((x - x0) / size)), 0, nx - 1); }
            int Cy(double y) const { return std::clamp(int(std::floor((y - y0) / size)), 0, ny - 1); }

            void Add(double const* box, std::uint32_t id)
            {
                for (int i = Cx(box[0]); i <= Cx(box[2]); ++i)
                    for (int j = Cy(box[1]); j <= Cy(box[3]); ++j)
                        cells[std::size_t(i) * std::size_t(ny) + std::size_t(j)].push_back(id);
            }

            // the ids in the cells round the box, each once, rising
            void Query(double const* box, double pad, std::vector<std::uint32_t>& out) const
            {
                out.clear();
                for (int i = Cx(box[0] - pad); i <= Cx(box[2] + pad); ++i)
                    for (int j = Cy(box[1] - pad); j <= Cy(box[3] + pad); ++j)
                    {
                        auto const& c = cells[std::size_t(i) * std::size_t(ny) + std::size_t(j)];
                        out.insert(out.end(), c.begin(), c.end());
                    }
                std::sort(out.begin(), out.end());
                out.erase(std::unique(out.begin(), out.end()), out.end());
            }
        };

        struct Face
        {
            std::uint32_t file = 0;
            std::uint32_t at = 0;
            std::uint8_t kind = K_OBSTACLE;
            bool hill = false;
            bool noWayUp = false;   // class none by rule 6
            bool steepLeft = false; // steep left out (--steep none)
            bool connector = false; // a connector (a marked riser, or a marked steep face
                                    // that is ground too)
            bool dropped = false;
            bool small = false;          // dropped as a small group (PA.31)
            bool inBox = false;          // reaches into the tile's box
            bool inside = false;         // lies inside it without touching it
            std::uint32_t keeper = NONE; // a dropped duplicate's kept face
            std::uint32_t p[3] = { 0, 0, 0 };
            double box[4] = { 0.0, 0.0, 0.0, 0.0 };
            double zmin = 0.0;
            double zmax = 0.0;
            double area = 0.0; // sq yd seen from above
        };

        // a piece of edge with one face of its family: from and to in the face's turn
        struct Open
        {
            std::uint32_t face = 0;
            std::uint32_t from = 0;
            std::uint32_t to = 0;
            double box[4] = { 0.0, 0.0, 0.0, 0.0 };
        };

        // an open edge before another, facing it: `lower` moves onto `upper`'s line
        struct Facing
        {
            std::uint32_t lower = 0; // Open
            std::uint32_t upper = 0;
            std::uint32_t levelA = 0; // the two level roots, smaller first
            std::uint32_t levelB = 0;
            double off[2] = { 0.0, 0.0 }; // lower's ends from upper's line, + outward of
                                          // upper (a gap), - under it
            double dz = 0.0;              // upper's height over lower's
            bool gap = false;             // crossed as a gap
        };

        struct Site
        {
            std::uint32_t levelA = 0;
            std::uint32_t levelB = 0;
            double box[4] = { 0.0, 0.0, 0.0, 0.0 };
        };

        // the overlap of two triangles seen from above along their six edge normals:
        // the smallest, negative where they lie apart
        double OverlapDepth(double const (*a)[2], double const (*b)[2])
        {
            double depth = 1e300;
            for (int t = 0; t < 2; ++t)
            {
                double const(*s)[2] = t ? b : a;
                for (int i = 0; i < 3; ++i)
                {
                    double nx = s[(i + 1) % 3][1] - s[i][1];
                    double ny = s[i][0] - s[(i + 1) % 3][0];
                    double const len = std::sqrt(nx * nx + ny * ny);
                    if (len <= 0.0)
                        continue;
                    nx /= len;
                    ny /= len;
                    double amin = 1e300;
                    double amax = -1e300;
                    double bmin = 1e300;
                    double bmax = -1e300;
                    for (int k = 0; k < 3; ++k)
                    {
                        double const pa = a[k][0] * nx + a[k][1] * ny;
                        double const pb = b[k][0] * nx + b[k][1] * ny;
                        amin = std::min(amin, pa);
                        amax = std::max(amax, pa);
                        bmin = std::min(bmin, pb);
                        bmax = std::max(bmax, pb);
                    }
                    depth = std::min(depth, std::min(amax, bmax) - std::max(amin, bmin));
                }
            }
            return depth;
        }

        // whether a convex polygon and a triangle seen from above meet (touching
        // counts)
        bool Meets(std::vector<std::array<double, 2>> const& poly, double const (*tri)[2])
        {
            auto axes = [&](double const(*pts)[2], std::size_t n, double nxy[2], std::size_t i)
            {
                double const* a = pts[i];
                double const* b = pts[(i + 1) % n];
                nxy[0] = b[1] - a[1];
                nxy[1] = a[0] - b[0];
            };
            std::vector<double> flat;
            for (auto const& p : poly)
            {
                flat.push_back(p[0]);
                flat.push_back(p[1]);
            }
            double const(*pp)[2] = reinterpret_cast<double const(*)[2]>(flat.data());
            std::size_t const n = poly.size();
            for (int t = 0; t < 2; ++t)
            {
                std::size_t const m = t ? 3 : n;
                for (std::size_t i = 0; i < m; ++i)
                {
                    double ax[2];
                    axes(t ? tri : pp, m, ax, i);
                    if (ax[0] == 0.0 && ax[1] == 0.0)
                        continue;
                    double amin = 1e300;
                    double amax = -1e300;
                    for (std::size_t k = 0; k < n; ++k)
                    {
                        double const v = pp[k][0] * ax[0] + pp[k][1] * ax[1];
                        amin = std::min(amin, v);
                        amax = std::max(amax, v);
                    }
                    double bmin = 1e300;
                    double bmax = -1e300;
                    for (int k = 0; k < 3; ++k)
                    {
                        double const v = tri[k][0] * ax[0] + tri[k][1] * ax[1];
                        bmin = std::min(bmin, v);
                        bmax = std::max(bmax, v);
                    }
                    double const scale = std::sqrt(ax[0] * ax[0] + ax[1] * ax[1]);
                    if (std::min(amax, bmax) - std::max(amin, bmin) < -1e-9 * scale)
                        return false;
                }
            }
            return true;
        }

        double PointSegment3(double const* p, double const* a, double const* b, double* tOut)
        {
            double const d[3] = { b[0] - a[0], b[1] - a[1], b[2] - a[2] };
            double const len2 = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
            double t = len2 > 0.0 ? ((p[0] - a[0]) * d[0] + (p[1] - a[1]) * d[1] + (p[2] - a[2]) * d[2]) / len2 : 0.0;
            if (tOut)
                *tOut = t;
            t = std::clamp(t, 0.0, 1.0);
            double const e[3] = { a[0] + t * d[0] - p[0], a[1] + t * d[1] - p[1], a[2] + t * d[2] - p[2] };
            return std::sqrt(e[0] * e[0] + e[1] * e[1] + e[2] * e[2]);
        }

        // the distance in space from a point to a triangle
        double PointTriangle3(double const* p, double const (*t)[3])
        {
            double const u[3] = { t[1][0] - t[0][0], t[1][1] - t[0][1], t[1][2] - t[0][2] };
            double const v[3] = { t[2][0] - t[0][0], t[2][1] - t[0][1], t[2][2] - t[0][2] };
            double n[3] = { u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0] };
            double const nl = std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
            double best = std::min({ PointSegment3(p, t[0], t[1], nullptr), PointSegment3(p, t[1], t[2], nullptr),
                                     PointSegment3(p, t[2], t[0], nullptr) });
            if (nl <= 0.0)
                return best;
            for (double& c : n)
                c /= nl;
            double const w[3] = { p[0] - t[0][0], p[1] - t[0][1], p[2] - t[0][2] };
            double const dist = w[0] * n[0] + w[1] * n[1] + w[2] * n[2];
            double const q[3] = { p[0] - dist * n[0], p[1] - dist * n[1], p[2] - dist * n[2] };
            bool inside = true;
            for (int i = 0; i < 3 && inside; ++i)
            {
                double const* a = t[i];
                double const* b = t[(i + 1) % 3];
                double const e[3] = { b[0] - a[0], b[1] - a[1], b[2] - a[2] };
                double const r[3] = { q[0] - a[0], q[1] - a[1], q[2] - a[2] };
                double const c[3] = { e[1] * r[2] - e[2] * r[1], e[2] * r[0] - e[0] * r[2], e[0] * r[1] - e[1] * r[0] };
                inside = c[0] * n[0] + c[1] * n[1] + c[2] * n[2] >= 0.0;
            }
            return inside ? std::min(best, std::abs(dist)) : best;
        }

        // a loop's point while it is traced: its place and whether it lies on the
        // tile's box
        struct LoopPoint
        {
            Place at;
            bool onBox = false;
        };

        struct Loop
        {
            std::uint32_t region = 0;
            std::uint8_t kind = K_GROUND;
            std::vector<LoopPoint> pts;
            std::int64_t area2 = 0; // twice the area in square half cells, relative to the box's corner
            int outer = -1;         // a hole's outer loop
        };

        // crossing number of a point (twice its coordinates) in a loop
        bool InLoop(std::vector<LoopPoint> const& pts, std::int64_t px2, std::int64_t py2)
        {
            bool in = false;
            std::size_t const n = pts.size();
            for (std::size_t i = 0, j = n - 1; i < n; j = i++)
            {
                std::int64_t const xi = pts[i].at.x * 2;
                std::int64_t const yi = pts[i].at.y * 2;
                std::int64_t const xj = pts[j].at.x * 2;
                std::int64_t const yj = pts[j].at.y * 2;
                if ((yi > py2) != (yj > py2))
                {
                    // px2 < xi + (py2 - yi) * (xj - xi) / (yj - yi), exactly
                    double const lhs = double(px2 - xi) * double(yj - yi);
                    double const rhs = double(py2 - yi) * double(xj - xi);
                    if ((yj - yi > 0) ? lhs < rhs : lhs > rhs)
                        in = !in;
                }
            }
            return in;
        }

        // two pieces x < y that share a point `at` and another point q, and both lie on the left of at to q:
        // stage 5 would hold that edge twice where both triangulations take it (checkLoops, the bound after 10)
        struct Overlap
        {
            std::uint32_t at, x, y, q;
        };

        // the way to q lies in the wedges of both at the point, exact on the stored float32 points. A wedge runs
        // counter-clockwise from the edge out of the point (included) to the edge into it (not): the piece's
        // side. One whose two edges run the same way is not judged; two wedges that do not overlap (neighbours)
        // are not searched; pieces that overlap by a sliver, sharing no such q, pass. One per two wedges
        std::vector<Overlap> overlapsOf(Stage const& stage)
        {
            std::vector<Overlap> found;
            if (stage.pieces.size() < 2)
                return found;
            struct Wedge
            {
                std::uint32_t at, piece, out, in;
            };
            std::vector<Wedge> wedges;
            for (std::uint32_t pi = 0; pi < stage.pieces.size(); ++pi)
                for (auto const& loop : stage.pieces[pi].loops)
                    for (std::size_t k = 0; k < loop.size(); ++k)
                        wedges.push_back(
                            { loop[k], pi, loop[(k + 1) % loop.size()], loop[(k + loop.size() - 1) % loop.size()] });
            auto const order = [](Wedge const& x, Wedge const& y)
            { return x.at != y.at ? x.at < y.at : x.piece < y.piece; };
            std::sort(wedges.begin(), wedges.end(), order);
            std::vector<std::vector<std::uint32_t>> pointsOf(stage.pieces.size());
            for (Wedge const& w : wedges)
                if (pointsOf[w.piece].empty() || pointsOf[w.piece].back() != w.at)
                    pointsOf[w.piece].push_back(w.at);
            auto P = [&](std::uint32_t p) { return &stage.points[std::size_t(p) * 3]; };
            auto turn = [&](std::uint32_t a, std::uint32_t b, std::uint32_t c)
            { return MeshStage::orient2d(P(a), P(b), P(c)); };
            // b and c on one ray from a (differences of floats are exact in doubles; the two products alike)
            auto ahead = [&](std::uint32_t a, std::uint32_t b, std::uint32_t c)
            {
                return (double(P(b)[0]) - double(P(a)[0])) * (double(P(c)[0]) - double(P(a)[0])) +
                           (double(P(b)[1]) - double(P(a)[1])) * (double(P(c)[1]) - double(P(a)[1])) >
                       0.0;
            };
            auto empty = [&](Wedge const& w) { return turn(w.at, w.out, w.in) == 0 && ahead(w.at, w.out, w.in); };
            // the way from the wedge's point to d lies in the wedge
            auto within = [&](Wedge const& w, std::uint32_t d)
            {
                int const fromOut = turn(w.at, w.out, d);
                if (fromOut == 0 && ahead(w.at, w.out, d))
                    return true;
                int const fromIn = turn(w.at, w.in, d);
                int const wide = turn(w.at, w.out, w.in);
                if (wide > 0)
                    return fromOut > 0 && fromIn < 0;
                if (wide < 0)
                    return !(fromIn == 0 && ahead(w.at, w.in, d)) && !(fromIn > 0 && fromOut < 0);
                return fromOut > 0;
            };
            for (std::size_t i = 0; i < wedges.size();)
            {
                std::size_t j = i;
                while (j < wedges.size() && wedges[j].at == wedges[i].at)
                    ++j;
                for (std::size_t a = i; a < j; ++a)
                    for (std::size_t b = a + 1; b < j; ++b)
                    {
                        Wedge const& x = wedges[a];
                        Wedge const& y = wedges[b];
                        if (x.piece == y.piece || empty(x) || empty(y) || !(within(x, y.out) || within(y, x.out)))
                            continue;
                        // the points both hold (sorted: the wedges are in point order)
                        std::vector<std::uint32_t> both;
                        std::set_intersection(pointsOf[x.piece].begin(), pointsOf[x.piece].end(),
                                              pointsOf[y.piece].begin(), pointsOf[y.piece].end(),
                                              std::back_inserter(both));
                        for (std::uint32_t q : both)
                        {
                            if (q == x.at || !within(x, q) || !within(y, q))
                                continue;
                            found.push_back({ x.at, x.piece, y.piece, q });
                            break;
                        }
                    }
                i = j;
            }
            return found;
        }
    } // namespace

    std::string Stats::Json() const
    {
        std::string s = "{";
        auto u = [&s](char const* name, std::uint64_t v)
        { s += (s.size() > 1 ? ",\"" : "\"") + std::string(name) + "\":" + std::to_string(v); };
        auto d = [&s](char const* name, double v)
        {
            char text[64];
            std::snprintf(text, sizeof(text), "%.3f", v);
            s += (s.size() > 1 ? ",\"" : "\"") + std::string(name) + "\":" + text;
        };
        u("faces", faces);
        u("facesGround", facesGround);
        u("facesSteep", facesSteep);
        u("facesHidden", facesHidden);
        u("facesLiquid", facesLiquid);
        u("facesConnector", facesConnector);
        u("facesSteepLeft", facesSteepLeft);
        d("areaHidden", areaHidden);
        d("areaLiquid", areaLiquid);
        u("droppedDegenerate", droppedDegenerate);
        u("droppedDuplicate", droppedDuplicate);
        u("droppedStacked", droppedStacked);
        d("areaDropped", areaDropped);
        u("welded", welded);
        u("splits", splits);
        u("rows", rows);
        u("rowsRead", rowsRead);
        u("rowsJoining", rowsJoining);
        u("rowsOnePiece", rowsOnePiece);
        u("rowsCut", rowsCut);
        u("rowsTwoPieces", rowsTwoPieces);
        u("rowsSharedNear", rowsSharedNear);
        u("rowsSharedFar", rowsSharedFar);
        u("rowsApartTouch", rowsApartTouch);
        u("rowsApartOverlap", rowsApartOverlap);
        u("rowsApartGap", rowsApartGap);
        u("rowsNoPiece", rowsNoPiece);
        u("rowsCovered", rowsCovered);
        u("rowsOtherTile", rowsOtherTile);
        u("rowsFloorSmall", rowsFloorSmall);
        u("rowsFloorLiquid", rowsFloorLiquid);
        u("rowsFloorOther", rowsFloorOther);
        u("clusters", clusters);
        u("clustersAlone", clustersAlone);
        u("hillsidePairs", hillsidePairs);
        u("gapPairs", gapPairs);
        u("gapBlocked", gapBlocked);
        u("moves", moves);
        u("trims", trims);
        u("coverCuts", coverCuts);
        d("coverArea", coverArea);
        u("borderWelds", borderWelds);
        u("borderCuts", borderCuts);
        u("coverParts", coverParts);
        u("coverDropped", coverDropped);
        d("coverDroppedArea", coverDroppedArea);
        u("coverSlivers", coverSlivers);
        d("coverSliverArea", coverSliverArea);
        d("coverSliverMax", coverSliverMax);
        u("coverSliverPairs", coverSliverPairs);
        u("pinchCutParts", pinchCutParts);
        d("pinchCutArea", pinchCutArea);
        u("movesRefused", movesRefused);
        u("stepNoJoin", stepNoJoin);
        u("smallGroups", smallGroups);
        u("smallFaces", smallFaces);
        d("smallArea", smallArea);
        u("regions", regions);
        u("overlapRefusals", overlapRefusals);
        u("pieces", pieces);
        u("piecesGround", piecesGround);
        u("piecesSteep", piecesSteep);
        u("piecesWater", piecesWater);
        u("loops", loops);
        u("slits", slits);
        d("slitArea", slitArea);
        u("orphanHoles", orphanHoles);
        d("orphanHoleArea", orphanHoleArea);
        u("pinchSplits", pinchSplits);
        u("pinches", pinches);
        u("pinchesOneWedge", pinchesOneWedge);
        u("pinchRoundsOut", pinchRoundsOut);
        u("unionSplits", unionSplits);
        u("unionInside", unionInside);
        u("unionLeft", unionLeft);
        u("borderUnbalanced", borderUnbalanced);
        u("tracedCrossings", tracedCrossings);
        u("tracedOnSegment", tracedOnSegment);
        u("tracedShared", tracedShared);
        u("tracedDouble", tracedDouble);
        u("loopsFolded", loopsFolded);
        d("areaFolded", areaFolded);
        u("pointsTraced", pointsTraced);
        auto arr = [&s](char const* name, std::uint64_t const* v, int n)
        {
            s += ",\"" + std::string(name) + "\":[";
            for (int i = 0; i < n; ++i)
                s += (i ? "," : "") + std::to_string(v[i]);
            s += "]";
        };
        arr("risersBy", risersBy, 5);
        arr("risersWideBy", risersWideBy, 5);
        arr("pairsBy", pairsBy, 5);
        arr("pairsWideBy", pairsWideBy, 5);
        arr("pairsWideCutBins", pairsWideCutBins, 6);
        u("points", points);
        d("areaGround", areaGround);
        d("areaSteep", areaSteep);
        d("areaWater", areaWater);
        d("areaRule6", areaRule6);
        d("areaSteepLeft", areaSteepLeft);
        u("piecesBefore", piecesBefore);
        u("pointsBefore", pointsBefore);
        u("straightChains", straightChains);
        u("straightKept", straightKept);
        d("straightLost", straightLost);
        d("straightGained", straightGained);
        u("marginPieces", marginPieces);
        u("marginParts", marginParts);
        d("marginArea", marginArea);
        d("marginKeptArea", marginKeptArea);
        u("marginRefused", marginRefused);
        u("marginRefusedEmpty", marginRefusedBy[0]);
        u("marginRefusedShared", marginRefusedBy[1]);
        u("marginRefusedDouble", marginRefusedBy[2]);
        u("marginRefusedCrossing", marginRefusedBy[3]);
        u("marginRefusedOnSegment", marginRefusedBy[4]);
        u("marginRefusedNested", marginRefusedBy[5]);
        d("marginRefusedArea", marginRefusedArea);
        u("narrowPieces", narrowPieces);
        d("narrowArea", narrowArea);
        u("joinsBefore", joinsBefore);
        u("joinsAfter", joinsAfter);
        u("joinsGone", joinsGone);
        u("joinsSplit", joinsSplit);
        u("marginWider", marginWider);
        u("marginSpared", marginSpared);
        u("marginSparedPlaces", marginSparedPlaces);
        d("marginSparedArea", marginSparedArea);
        u("obstacleFaces", obstacleFaces);
        u("obstacleFloors", obstacleFloors);
        u("obstacleGone", obstacleGone);
        d("obstacleArea", obstacleArea);
        u("passedFaces", passedFaces);
        u("headFaces", headFaces);
        u("headFloors", headFloors);
        u("headGone", headGone);
        u("headCrossCuts", headCrossCuts);
        d("headArea", headArea);
        d("headTerrainArea", headTerrainArea);
        u("overlapPoints", overlapPoints);
        d("overlapArea", overlapArea);
        d("overlapUnlinked", overlapUnlinked);
        u("overlapLinksLost", overlapLinksLost);
        d("overlapX", overlapX);
        d("overlapY", overlapY);
        d("overlapZ", overlapZ);
        u("ceilingEdges", ceilingEdges);
        u("waterFloorFaces", waterFloorFaces);
        u("waterCutFaces", waterCutFaces);
        u("waterGone", waterGone);
        d("waterFloorArea", waterFloorArea);
        d("waterTerrainArea", waterTerrainArea);
        d("waterKeptArea", waterKeptArea);
        u("steepPoints", steepPoints);
        u("steepPlainEdges", steepPlainEdges);
        d("steepPlainLength", steepPlainLength);
        d("gapArea", gapArea);
        d("joinArea", joinArea);
        u("edgePoints", edgePoints);
        u("edgeAcross", edgeAcross);
        s += ",\"clusterList\":[";
        for (std::size_t i = 0; i < clusterList.size(); ++i)
        {
            Cluster const& c = clusterList[i];
            s += (i ? ",[" : "[") + std::to_string(c.tileX) + "," + std::to_string(c.tileY) + "," +
                 std::to_string(c.face) + "," + std::to_string(c.faces) + "," + std::to_string(c.floors) + "," +
                 std::to_string(c.sheets) + "," + std::to_string(c.pieces) + "]";
        }
        s += "]}";
        return s;
    }

    bool setParam(Params& params, std::string const& name, std::string const& value, std::string& error)
    {
        if (name == "steep")
        {
            if (value == "keep")
                params.steep = STEEP_KEEP;
            else if (value == "floor")
                params.steep = STEEP_FLOOR;
            else if (value == "none")
                params.steep = STEEP_NONE;
            else
            {
                error = "--steep takes keep, floor or none";
                return false;
            }
            return true;
        }
        std::pair<char const*, double*> const fields[] = { { "snap", &params.snap },
                                                           { "gap", &params.gap },
                                                           { "step", &params.step },
                                                           { "margin", &params.margin },
                                                           { "real-area", &params.realArea },
                                                           { "straighten", &params.straighten },
                                                           { "straighten-steep", &params.straightenSteep } };
        for (auto const& [n, field] : fields)
        {
            if (name != n)
                continue;
            char* end = nullptr;
            double const v = std::strtod(value.c_str(), &end);
            if (!end || *end || !(v > 0.0) || !std::isfinite(v))
            {
                error = "--" + name + " takes yards (square yards) above 0";
                return false;
            }
            *field = v;
            return true;
        }
        error = "unknown pieces parameter --" + name;
        return false;
    }

    void build(Input const& in, Result& out)
    {
        out = Result();
        Params const& params = in.params;
        Stats& stats = out.stats;
        Stage& st = out.stage;
        FaceFile const& ownFaces = *in.own.faces;
        st.map = ownFaces.map;
        st.tileX = ownFaces.tileX;
        st.tileY = ownFaces.tileY;
        st.stage = "pieces";

        double const h = params.cell * 0.5;
        double const ch = params.cellHeight;
        double const snap = params.snap;
        // the tile's box in half cells and in yards
        std::int64_t const boxL[4] = { std::llround((31 - st.tileX) * GRID / h),
                                       std::llround((31 - st.tileY) * GRID / h),
                                       std::llround((32 - st.tileX) * GRID / h),
                                       std::llround((32 - st.tileY) * GRID / h) };
        double const boxY[4] = { double(boxL[0]) * h, double(boxL[1]) * h, double(boxL[2]) * h, double(boxL[3]) * h };
        double const guard = params.guard;

        // the files, by tile
        std::vector<Tile> files;
        files.push_back(in.own);
        for (Tile const& t : in.around)
            if (t.faces && t.classes)
                files.push_back(t);
        std::sort(files.begin(), files.end(), [](Tile const& a, Tile const& b)
                  { return std::tie(a.faces->tileX, a.faces->tileY) < std::tie(b.faces->tileX, b.faces->tileY); });
        files.erase(std::unique(files.begin(), files.end(), [](Tile const& a, Tile const& b)
                                { return a.faces->tileX == b.faces->tileX && a.faces->tileY == b.faces->tileY; }),
                    files.end());
        std::uint32_t ownFile = 0;
        for (std::uint32_t i = 0; i < files.size(); ++i)
            if (files[i].faces == in.own.faces)
                ownFile = i;

        // 1. the faces within the guard, and their corners on the lattice
        std::vector<Face> faces;
        std::vector<std::vector<std::uint32_t>> faceAt(files.size()); // per file and face: our face or NONE
        std::vector<Place> raw;
        for (std::uint32_t fi = 0; fi < files.size(); ++fi)
        {
            FaceFile const& ff = *files[fi].faces;
            Classes const& cc = *files[fi].classes;
            faceAt[fi].assign(ff.Faces(), NONE);
            for (std::uint32_t k = 0; k < ff.Faces(); ++k)
            {
                double b[4] = { 1e300, 1e300, -1e300, -1e300 };
                for (int c = 0; c < 3; ++c)
                {
                    float const* p = &ff.points[std::size_t(ff.tris[k * 3 + c]) * 3];
                    b[0] = std::min(b[0], double(p[0]));
                    b[1] = std::min(b[1], double(p[1]));
                    b[2] = std::max(b[2], double(p[0]));
                    b[3] = std::max(b[3], double(p[1]));
                }
                if (b[2] < boxY[0] - guard || b[0] > boxY[2] + guard || b[3] < boxY[1] - guard ||
                    b[1] > boxY[3] + guard)
                    continue;
                Face f;
                f.file = fi;
                f.at = k;
                std::uint8_t const cls = cc.cls[k];
                std::uint8_t const slope = ff.cls[k];
                bool const marked = cc.mark[k] != MeshClasses::NO_MARK;
                if (cls == MeshFaces::CLASS_LIQUID)
                    f.kind = ff.surface[k] == 2 ? K_MAGMA : ff.surface[k] == 4 ? K_SLIME : K_LIQUID;
                else if (cls == MeshFaces::CLASS_FLOOR)
                {
                    if (marked && cc.rcls[k] != MeshFaces::CLASS_FLOOR && slope == MeshFaces::CLASS_NONE)
                        f.kind = K_CONNECTOR;
                    else
                    {
                        f.kind = (ff.flags[k] & MeshFaces::FLAG_UNDER_LIQUID) ? K_HIDDEN : K_GROUND;
                        f.connector = marked && cc.rcls[k] != MeshFaces::CLASS_FLOOR && slope == MeshFaces::CLASS_STEEP;
                    }
                    f.hill = cc.rule[k] == MeshClasses::RULE_HILLSIDE;
                }
                else if (cls == MeshFaces::CLASS_STEEP)
                    f.kind = params.steep == STEEP_KEEP ? K_STEEP : params.steep == STEEP_FLOOR ? K_GROUND : K_OBSTACLE;
                else
                    f.kind = K_OBSTACLE;
                f.noWayUp = cls == MeshFaces::CLASS_NONE && cc.rule[k] == MeshClasses::RULE_NO_WAY_UP;
                f.steepLeft = cls == MeshFaces::CLASS_STEEP && params.steep == STEEP_NONE;
                if (f.kind == K_CONNECTOR)
                    f.connector = true;
                for (int c = 0; c < 3; ++c)
                {
                    float const* p = &ff.points[std::size_t(ff.tris[k * 3 + c]) * 3];
                    raw.push_back({ std::llround(double(p[0]) / h), std::llround(double(p[1]) / h),
                                    std::llround(double(p[2]) / ch) });
                }
                faceAt[fi][k] = std::uint32_t(faces.size());
                faces.push_back(f);
                ++stats.faces;
                if (cls == MeshFaces::CLASS_STEEP && params.steep == STEEP_NONE)
                    ++stats.facesSteepLeft;
            }
        }

        // 2. points: one id per place, rising, then welded within the snap to the
        // smallest place
        std::vector<Place> pt(raw);
        std::sort(pt.begin(), pt.end());
        pt.erase(std::unique(pt.begin(), pt.end()), pt.end());
        for (std::size_t i = 0; i < faces.size(); ++i)
            for (int c = 0; c < 3; ++c)
                faces[i].p[c] = std::uint32_t(std::lower_bound(pt.begin(), pt.end(), raw[i * 3 + c]) - pt.begin());
        raw.clear();
        raw.shrink_to_fit();
        std::uint32_t const pointCount = std::uint32_t(pt.size());
        auto X = [&](std::uint32_t p) { return double(pt[p].x) * h; };
        auto Y = [&](std::uint32_t p) { return double(pt[p].y) * h; };
        auto Z = [&](std::uint32_t p) { return double(pt[p].z) * ch; };
        auto P3 = [&](std::uint32_t p, double* o)
        {
            o[0] = X(p);
            o[1] = Y(p);
            o[2] = Z(p);
        };
        {
            UnionFind weld(pointCount);
            std::unordered_map<std::uint64_t, std::vector<std::uint32_t>> cells;
            auto key = [&](std::int64_t ix, std::int64_t iy, std::int64_t iz)
            {
                return (std::uint64_t(ix + (1 << 20)) << 42) | (std::uint64_t(iy + (1 << 20)) << 21) |
                       std::uint64_t(iz + (1 << 20));
            };
            double const ox = boxY[0] - guard;
            double const oy = boxY[1] - guard;
            auto cellOf = [&](std::uint32_t p, std::int64_t* c)
            {
                c[0] = std::int64_t(std::floor((X(p) - ox) / snap));
                c[1] = std::int64_t(std::floor((Y(p) - oy) / snap));
                c[2] = std::int64_t(std::floor(Z(p) / snap));
            };
            for (std::uint32_t p = 0; p < pointCount; ++p)
            {
                std::int64_t c[3];
                cellOf(p, c);
                cells[key(c[0], c[1], c[2])].push_back(p);
            }
            for (std::uint32_t p = 0; p < pointCount; ++p)
            {
                std::int64_t c[3];
                cellOf(p, c);
                double a[3];
                P3(p, a);
                for (int dx = -1; dx <= 1; ++dx)
                    for (int dy = -1; dy <= 1; ++dy)
                        for (int dz = -1; dz <= 1; ++dz)
                        {
                            auto const it = cells.find(key(c[0] + dx, c[1] + dy, c[2] + dz));
                            if (it == cells.end())
                                continue;
                            for (std::uint32_t q : it->second)
                            {
                                if (q <= p)
                                    continue;
                                double b[3];
                                P3(q, b);
                                double const d2 = (a[0] - b[0]) * (a[0] - b[0]) + (a[1] - b[1]) * (a[1] - b[1]) +
                                                  (a[2] - b[2]) * (a[2] - b[2]);
                                if (d2 <= snap * snap)
                                    weld.Unite(p, q);
                            }
                        }
            }
            for (std::uint32_t p = 0; p < pointCount; ++p)
                stats.welded += weld.Find(p) != p ? 1 : 0;
            for (Face& f : faces)
                for (std::uint32_t& c : f.p)
                    c = weld.Find(c);
        }

        auto cross = [&](std::uint32_t a, std::uint32_t b, std::uint32_t c)
        { return (pt[b].x - pt[a].x) * (pt[c].y - pt[a].y) - (pt[b].y - pt[a].y) * (pt[c].x - pt[a].x); };
        auto inBoxArea = [&](Face const& f) { return f.inside ? f.area : 0.0; };
        auto refresh = [&](Face& f)
        {
            f.box[0] = std::min({ X(f.p[0]), X(f.p[1]), X(f.p[2]) });
            f.box[1] = std::min({ Y(f.p[0]), Y(f.p[1]), Y(f.p[2]) });
            f.box[2] = std::max({ X(f.p[0]), X(f.p[1]), X(f.p[2]) });
            f.box[3] = std::max({ Y(f.p[0]), Y(f.p[1]), Y(f.p[2]) });
            f.zmin = std::min({ Z(f.p[0]), Z(f.p[1]), Z(f.p[2]) });
            f.zmax = std::max({ Z(f.p[0]), Z(f.p[1]), Z(f.p[2]) });
            f.area = std::abs(double(cross(f.p[0], f.p[1], f.p[2]))) * h * h * 0.5;
            f.inBox = f.box[2] > boxY[0] && f.box[0] < boxY[2] && f.box[3] > boxY[1] && f.box[1] < boxY[3];
            f.inside = f.box[0] > boxY[0] && f.box[2] < boxY[2] && f.box[1] > boxY[1] && f.box[3] < boxY[3];
        };
        auto surface = [](Face const& f) { return !f.dropped && Family(f.kind) >= 0; };

        // the faces' turn: counter-clockwise seen from above; none: dropped
        for (Face& f : faces)
        {
            refresh(f);
            if (Family(f.kind) < 0)
                continue;
            std::int64_t const c = cross(f.p[0], f.p[1], f.p[2]);
            if (c == 0 || f.p[0] == f.p[1] || f.p[1] == f.p[2] || f.p[0] == f.p[2])
            {
                f.dropped = true;
                ++stats.droppedDegenerate;
                continue;
            }
            if (c < 0)
                std::swap(f.p[1], f.p[2]);
        }
        // the same corners as an earlier face of the family
        {
            std::vector<std::pair<std::tuple<int, std::uint32_t, std::uint32_t, std::uint32_t>, std::uint32_t>> keys;
            for (std::uint32_t i = 0; i < faces.size(); ++i)
            {
                Face const& f = faces[i];
                if (!surface(f))
                    continue;
                std::uint32_t s[3] = { f.p[0], f.p[1], f.p[2] };
                std::sort(s, s + 3);
                keys.push_back({ { Family(f.kind), s[0], s[1], s[2] }, i });
            }
            std::sort(keys.begin(), keys.end());
            for (std::size_t i = 1; i < keys.size(); ++i)
                if (keys[i].first == keys[i - 1].first)
                {
                    Face& f = faces[keys[i].second];
                    f.dropped = true;
                    f.keeper = faces[keys[i - 1].second].keeper != NONE ? faces[keys[i - 1].second].keeper
                                                                        : keys[i - 1].second;
                    ++stats.droppedDuplicate;
                    stats.areaDropped += inBoxArea(f);
                }
        }

        // a grid of every face for the searches seen from above
        Grid grid;
        grid.Init(boxY[0] - guard, boxY[1] - guard, boxY[2] + guard, boxY[3] + guard, 4.0);
        for (std::uint32_t i = 0; i < faces.size(); ++i)
            if (!faces[i].dropped)
                grid.Add(faces[i].box, i);
        std::vector<std::uint32_t> hits;

        auto planTri = [&](Face const& f, double(*t)[2])
        {
            for (int c = 0; c < 3; ++c)
            {
                t[c][0] = X(f.p[c]);
                t[c][1] = Y(f.p[c]);
            }
        };
        // the height of a face's plane at a place seen from above
        auto heightAt = [&](Face const& f, double x, double y)
        {
            double a[3];
            double b[3];
            double c[3];
            P3(f.p[0], a);
            P3(f.p[1], b);
            P3(f.p[2], c);
            double const det = (b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1]);
            if (det == 0.0)
                return a[2];
            double const u = ((x - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (y - a[1])) / det;
            double const v = ((b[0] - a[0]) * (y - a[1]) - (x - a[0]) * (b[1] - a[1])) / det;
            return a[2] + u * (b[2] - a[2]) + v * (c[2] - a[2]);
        };
        // stacked: the centre in an earlier face of the family at the same height
        for (std::uint32_t i = 0; i < faces.size(); ++i)
        {
            Face& f = faces[i];
            if (!surface(f))
                continue;
            std::int64_t const cx3 = pt[f.p[0]].x + pt[f.p[1]].x + pt[f.p[2]].x;
            std::int64_t const cy3 = pt[f.p[0]].y + pt[f.p[1]].y + pt[f.p[2]].y;
            double const cz = (Z(f.p[0]) + Z(f.p[1]) + Z(f.p[2])) / 3.0;
            double const cb[4] = { double(cx3) * h / 3.0, double(cy3) * h / 3.0, double(cx3) * h / 3.0,
                                   double(cy3) * h / 3.0 };
            grid.Query(cb, 0.0, hits);
            for (std::uint32_t g : hits)
            {
                if (g >= i)
                    break;
                Face const& o = faces[g];
                if (!surface(o) || Family(o.kind) != Family(f.kind))
                    continue;
                bool inside = true;
                for (int c = 0; c < 3 && inside; ++c)
                {
                    Place const& a = pt[o.p[c]];
                    Place const& b = pt[o.p[(c + 1) % 3]];
                    inside = (b.x - a.x) * (cy3 - 3 * a.y) - (b.y - a.y) * (cx3 - 3 * a.x) > 0;
                }
                if (inside && std::abs(heightAt(o, cb[0], cb[1]) - cz) <= snap)
                {
                    f.dropped = true;
                    f.keeper = o.keeper != NONE ? o.keeper : g;
                    ++stats.droppedStacked;
                    stats.areaDropped += inBoxArea(f);
                    break;
                }
            }
        }
        for (Face const& f : faces)
        {
            if (f.dropped || !f.inBox)
                continue;
            stats.facesGround += f.kind == K_GROUND ? 1 : 0;
            stats.facesSteep += f.kind == K_STEEP ? 1 : 0;
            stats.facesConnector += f.connector ? 1 : 0;
            if (f.kind == K_HIDDEN)
            {
                ++stats.facesHidden;
                stats.areaHidden += f.area;
            }
            if (Liquid(f.kind))
            {
                ++stats.facesLiquid;
                stats.areaLiquid += f.area;
            }
            stats.areaRule6 += f.noWayUp ? f.area : 0.0;
            stats.areaSteepLeft += f.steepLeft ? f.area : 0.0;
        }
        auto kept = [&](std::uint32_t i) { return faces[i].dropped && faces[i].keeper != NONE ? faces[i].keeper : i; };

        // 3. edges cut at the corners within the snap of them; neighbours across a
        // piece of edge in common
        std::vector<std::vector<std::uint32_t>> pointFaces(pointCount);
        Grid pointGrid;
        pointGrid.Init(boxY[0] - guard, boxY[1] - guard, boxY[2] + guard, boxY[3] + guard, 2.0);
        {
            std::vector<std::uint8_t> added(pointCount, 0);
            for (std::uint32_t i = 0; i < faces.size(); ++i)
            {
                if (!surface(faces[i]))
                    continue;
                for (std::uint32_t p : faces[i].p)
                {
                    pointFaces[p].push_back(i);
                    if (added[p])
                        continue;
                    added[p] = 1;
                    double const b[4] = { X(p), Y(p), X(p), Y(p) };
                    pointGrid.Add(b, p);
                }
            }
        }
        struct Seg
        {
            std::uint32_t lo = 0;
            std::uint32_t hi = 0;
            std::uint32_t face = 0;
            bool forward = true; // the face runs lo to hi
        };
        std::vector<Seg> segs;
        {
            std::vector<std::pair<double, std::uint32_t>> cuts;
            for (std::uint32_t i = 0; i < faces.size(); ++i)
            {
                Face const& f = faces[i];
                if (!surface(f))
                    continue;
                for (int e = 0; e < 3; ++e)
                {
                    std::uint32_t const a = f.p[e];
                    std::uint32_t const b = f.p[(e + 1) % 3];
                    double A[3];
                    double B[3];
                    P3(a, A);
                    P3(b, B);
                    double const eb[4] = { std::min(A[0], B[0]), std::min(A[1], B[1]), std::max(A[0], B[0]),
                                           std::max(A[1], B[1]) };
                    pointGrid.Query(eb, snap, hits);
                    cuts.clear();
                    for (std::uint32_t q : hits)
                    {
                        if (q == a || q == b)
                            continue;
                        double Q[3];
                        P3(q, Q);
                        double t = 0.0;
                        if (PointSegment3(Q, A, B, &t) <= snap && t > 0.0 && t < 1.0)
                            cuts.push_back({ t, q });
                    }
                    std::sort(cuts.begin(), cuts.end());
                    stats.splits += cuts.size();
                    std::uint32_t from = a;
                    for (std::size_t k = 0; k <= cuts.size(); ++k)
                    {
                        std::uint32_t const to = k < cuts.size() ? cuts[k].second : b;
                        if (to != from)
                            segs.push_back({ std::min(from, to), std::max(from, to), i, from < to });
                        from = to;
                    }
                }
            }
        }
        std::sort(segs.begin(), segs.end(), [](Seg const& a, Seg const& b)
                  { return std::tie(a.lo, a.hi, a.face) < std::tie(b.lo, b.hi, b.face); });

        UnionFind level(faces.size());                              // neighbours of a family
        UnionFind joined(faces.size());                             // and the connections
        UnionFind group(faces.size());                              // and neighbours of two families
        std::vector<std::pair<std::uint32_t, std::uint32_t>> links; // for the regions: neighbours and connections
        std::vector<Open> opens;
        for (std::size_t s = 0; s < segs.size();)
        {
            std::size_t e = s;
            while (e < segs.size() && segs[e].lo == segs[s].lo && segs[e].hi == segs[s].hi)
                ++e;
            // a liquid's open edges face nothing: no gap or passage is made at them (4, 5)
            for (int fam = 0; fam < 3; ++fam)
            {
                std::vector<std::uint32_t> of;
                for (std::size_t k = s; k < e; ++k)
                    if (Family(faces[segs[k].face].kind) == fam && (of.empty() || of.back() != segs[k].face))
                        of.push_back(segs[k].face);
                if (of.size() == 1 && fam < 2)
                {
                    for (std::size_t k = s; k < e; ++k)
                        if (segs[k].face == of[0])
                        {
                            Open o;
                            o.face = of[0];
                            o.from = segs[k].forward ? segs[k].lo : segs[k].hi;
                            o.to = segs[k].forward ? segs[k].hi : segs[k].lo;
                            o.box[0] = std::min(X(o.from), X(o.to));
                            o.box[1] = std::min(Y(o.from), Y(o.to));
                            o.box[2] = std::max(X(o.from), X(o.to));
                            o.box[3] = std::max(Y(o.from), Y(o.to));
                            opens.push_back(o);
                            break;
                        }
                }
                for (std::size_t a = 0; a < of.size(); ++a)
                    for (std::size_t b = a + 1; b < of.size() && (of.size() <= 4 || a == 0); ++b)
                    {
                        level.Unite(of[a], of[b]);
                        joined.Unite(of[a], of[b]);
                        group.Unite(of[a], of[b]);
                        links.push_back({ of[a], of[b] });
                    }
            }
            for (std::size_t k = s + 1; k < e; ++k)
                group.Unite(segs[s].face, segs[k].face);
            s = e;
        }
        segs.clear();
        segs.shrink_to_fit();
        std::vector<std::uint32_t> levelOf(faces.size());
        for (std::uint32_t i = 0; i < faces.size(); ++i)
            levelOf[i] = level.Find(i);

        // 4. connections
        std::vector<Site> sites;
        auto addSite = [&](std::uint32_t a, std::uint32_t b, double const* box)
        {
            Site s;
            s.levelA = std::min(levelOf[a], levelOf[b]);
            s.levelB = std::max(levelOf[a], levelOf[b]);
            // floors of one level too: they may meet elsewhere and still lie apart at the join
            std::copy(box, box + 4, s.box);
            sites.push_back(s);
        };
        auto connect = [&](std::uint32_t a, std::uint32_t b)
        {
            joined.Unite(a, b);
            links.push_back({ std::min(a, b), std::max(a, b) });
            return group.Unite(a, b);
        };
        // join rows
        {
            std::map<std::uint32_t, std::uint32_t> fileOf;
            for (std::uint32_t fi = 0; fi < files.size(); ++fi)
                fileOf[MeshFaces::terrainOwner(files[fi].faces->tileX, files[fi].faces->tileY)] = fi;
            auto faceOf = [&](std::uint32_t owner, std::uint32_t at)
            {
                auto const it = fileOf.find(owner);
                if (it == fileOf.end() || at >= faceAt[it->second].size())
                    return NONE;
                std::uint32_t const f = faceAt[it->second][at];
                return f == NONE ? NONE : kept(f);
            };
            for (std::uint32_t fi = 0; fi < files.size(); ++fi)
            {
                FaceFile const& ff = *files[fi].faces;
                for (MeshClasses::Join const& j : files[fi].classes->joins)
                {
                    stats.rows += fi == ownFile ? 1 : 0;
                    std::uint32_t const lo = faceOf(j.lowerOwner, j.lowerFace);
                    std::uint32_t const up = faceOf(j.upperOwner, j.upperFace);
                    if (lo == NONE || up == NONE || faces[lo].dropped || faces[up].dropped ||
                        Family(faces[lo].kind) != 0 || Family(faces[up].kind) != 0)
                        continue;
                    bool const joining = connect(lo, up);
                    if (fi == ownFile)
                    {
                        ++stats.rowsRead;
                        stats.rowsJoining += joining ? 1 : 0;
                    }
                    double b[4] = { 1e300, 1e300, -1e300, -1e300 };
                    if (j.riser < ff.Faces())
                        for (int c = 0; c < 3; ++c)
                        {
                            float const* p = &ff.points[std::size_t(ff.tris[j.riser * 3 + c]) * 3];
                            b[0] = std::min(b[0], double(p[0]));
                            b[1] = std::min(b[1], double(p[1]));
                            b[2] = std::max(b[2], double(p[0]));
                            b[3] = std::max(b[3], double(p[1]));
                        }
                    addSite(lo, up, b);
                }
            }
        }
        // clusters of connectors and the floors they touch
        std::vector<std::pair<std::uint32_t, std::vector<std::uint32_t>>> clusterFloors; // first face, floors
        {
            std::vector<std::uint32_t> conn;
            for (std::uint32_t i = 0; i < faces.size(); ++i)
                if (faces[i].connector && !(faces[i].dropped && faces[i].kind != K_CONNECTOR))
                    conn.push_back(i);
            UnionFind cl(faces.size());
            std::map<std::uint32_t, std::vector<std::uint32_t>> byPoint;
            for (std::uint32_t i : conn)
                for (std::uint32_t p : faces[i].p)
                    byPoint[p].push_back(i);
            for (auto const& [p, list] : byPoint)
                for (std::size_t k = 1; k < list.size(); ++k)
                    cl.Unite(list[0], list[k]);
            std::map<std::uint32_t, std::vector<std::uint32_t>> members;
            for (std::uint32_t i : conn)
                members[cl.Find(i)].push_back(i);
            for (auto const& [root, list] : members)
            {
                std::vector<std::uint32_t> floors;
                double cb[4] = { 1e300, 1e300, -1e300, -1e300 };
                for (std::uint32_t i : list)
                {
                    Face const& c = faces[i];
                    cb[0] = std::min(cb[0], c.box[0]);
                    cb[1] = std::min(cb[1], c.box[1]);
                    cb[2] = std::max(cb[2], c.box[2]);
                    cb[3] = std::max(cb[3], c.box[3]);
                    double ct[3][3];
                    for (int k = 0; k < 3; ++k)
                        P3(c.p[k], ct[k]);
                    grid.Query(c.box, snap, hits);
                    for (std::uint32_t g : hits)
                    {
                        Face const& o = faces[g];
                        if (g == i || !surface(o) || Family(o.kind) != 0 || (o.connector && cl.Find(g) == root))
                            continue;
                        if (o.zmin > c.zmax + snap || o.zmax < c.zmin - snap)
                            continue;
                        double ot[3][3];
                        for (int k = 0; k < 3; ++k)
                            P3(o.p[k], ot[k]);
                        double best = 1e300;
                        for (int k = 0; k < 3; ++k)
                            best = std::min({ best, PointTriangle3(ct[k], ot), PointTriangle3(ot[k], ct) });
                        if (best <= snap)
                            floors.push_back(g);
                    }
                    if (c.kind == K_GROUND)
                        floors.push_back(i);
                }
                std::sort(floors.begin(), floors.end());
                floors.erase(std::unique(floors.begin(), floors.end()), floors.end());
                std::vector<std::uint32_t> sheets;
                for (std::uint32_t g : floors)
                    sheets.push_back(levelOf[g]);
                std::sort(sheets.begin(), sheets.end());
                sheets.erase(std::unique(sheets.begin(), sheets.end()), sheets.end());
                for (std::size_t k = 1; k < floors.size(); ++k)
                    connect(floors[0], floors[k]);
                for (std::size_t a = 0; a < floors.size(); ++a)
                    for (std::size_t b = a + 1; b < floors.size(); ++b)
                        if (levelOf[floors[a]] != levelOf[floors[b]])
                            addSite(floors[a], floors[b], cb);
                Face const& first = faces[list[0]];
                if (first.file == ownFile)
                {
                    ++stats.clusters;
                    stats.clustersAlone += sheets.size() < 2 ? 1 : 0;
                    Cluster c;
                    c.tileX = files[first.file].faces->tileX;
                    c.tileY = files[first.file].faces->tileY;
                    c.face = first.at;
                    c.faces = std::uint32_t(list.size());
                    c.floors = std::uint32_t(floors.size());
                    c.sheets = std::uint32_t(sheets.size());
                    stats.clusterList.push_back(c);
                    clusterFloors.push_back({ list[0], floors });
                }
            }
        }
        // a face of class none a connection passes: no obstacle (8)
        std::vector<std::uint8_t> passed(faces.size(), 0);
        // a hillside face and a plain floor that touch one face that is no floor, a
        // step apart at most
        for (std::uint32_t r = 0; r < faces.size(); ++r)
        {
            Face const& rf = faces[r];
            if (rf.dropped || (rf.kind != K_OBSTACLE && rf.kind != K_STEEP))
                continue;
            std::uint32_t hill = NONE;
            std::uint32_t plain = NONE;
            for (std::uint32_t p : rf.p)
                for (std::uint32_t g : pointFaces[p])
                {
                    Face const& o = faces[g];
                    if (o.kind != K_GROUND)
                        continue;
                    std::uint32_t& slot = o.hill ? hill : plain;
                    if (slot == NONE)
                        slot = g;
                }
            if (hill == NONE || plain == NONE)
                continue;
            double const dz =
                std::abs((faces[hill].zmin + faces[hill].zmax) - (faces[plain].zmin + faces[plain].zmax)) * 0.5;
            if (dz > params.step)
                continue;
            passed[r] = rf.zmax - rf.zmin <= params.step + snap ? 1 : 0;
            if (joined.Find(hill) == joined.Find(plain))
                continue;
            connect(hill, plain);
            ++stats.hillsidePairs;
            addSite(hill, plain, rf.box);
        }

        // facing open edges; gaps
        std::vector<Facing> facings;
        {
            Grid openGrid;
            openGrid.Init(boxY[0] - guard, boxY[1] - guard, boxY[2] + guard, boxY[3] + guard, 2.0);
            for (std::uint32_t k = 0; k < opens.size(); ++k)
                openGrid.Add(opens[k].box, k);
            double const reachOut = std::max(params.gap, params.margin) + snap;
            std::vector<std::uint32_t> cand;
            for (std::uint32_t a = 0; a < opens.size(); ++a)
            {
                Open const& oa = opens[a];
                Face const& fa = faces[oa.face];
                if (fa.kind == K_HIDDEN)
                    continue;
                openGrid.Query(oa.box, reachOut, cand);
                for (std::uint32_t b : cand)
                {
                    if (b <= a)
                        continue;
                    Open const& ob = opens[b];
                    Face const& fb = faces[ob.face];
                    if (fb.kind != fa.kind || ob.face == oa.face)
                        continue;
                    double const ax = X(oa.to) - X(oa.from);
                    double const ay = Y(oa.to) - Y(oa.from);
                    double const bx = X(ob.to) - X(ob.from);
                    double const by = Y(ob.to) - Y(ob.from);
                    double const la = std::sqrt(ax * ax + ay * ay);
                    double const lb = std::sqrt(bx * bx + by * by);
                    if (la <= 0.0 || lb <= 0.0 || (ax * bx + ay * by) / (la * lb) > -0.9)
                        continue;
                    double const za = (Z(oa.from) + Z(oa.to)) * 0.5;
                    double const zb = (Z(ob.from) + Z(ob.to)) * 0.5;
                    if (std::abs(za - zb) > params.step)
                        continue;
                    bool aLower = za < zb - snap;
                    if (std::abs(za - zb) <= snap)
                        aLower = std::min(oa.from, oa.to) > std::min(ob.from, ob.to);
                    Open const& lo = aLower ? oa : ob;
                    Open const& up = aLower ? ob : oa;
                    double const ux = X(up.to) - X(up.from);
                    double const uy = Y(up.to) - Y(up.from);
                    double const lu = std::sqrt(ux * ux + uy * uy);
                    // the upper edge's outward normal: right of its run
                    double const nx = uy / lu;
                    double const ny = -ux / lu;
                    double off[2];
                    double along[2];
                    std::uint32_t const le[2] = { lo.from, lo.to };
                    for (int k = 0; k < 2; ++k)
                    {
                        off[k] = (X(le[k]) - X(up.from)) * nx + (Y(le[k]) - Y(up.from)) * ny;
                        along[k] = ((X(le[k]) - X(up.from)) * ux + (Y(le[k]) - Y(up.from)) * uy) / lu;
                    }
                    double const overlap =
                        std::min(std::max(along[0], along[1]), lu) - std::max(std::min(along[0], along[1]), 0.0);
                    if (overlap <= snap)
                        continue;
                    if (off[0] < -params.margin || off[1] < -params.margin || off[0] > params.gap ||
                        off[1] > params.gap)
                        continue;
                    Facing fc;
                    fc.lower = aLower ? a : b;
                    fc.upper = aLower ? b : a;
                    fc.levelA = std::min(levelOf[lo.face], levelOf[up.face]);
                    fc.levelB = std::max(levelOf[lo.face], levelOf[up.face]);
                    fc.off[0] = off[0];
                    fc.off[1] = off[1];
                    fc.dz = std::abs(za - zb);
                    // a gap: the lower edge before the upper one, nothing between them up
                    // to the bot's height
                    if (off[0] >= -snap && off[1] >= -snap && fc.levelA != fc.levelB)
                    {
                        std::vector<std::array<double, 2>> quad = { { X(lo.from), Y(lo.from) },
                                                                    { X(lo.to), Y(lo.to) },
                                                                    { X(up.from), Y(up.from) },
                                                                    { X(up.to), Y(up.to) } };
                        double const zLow = std::min({ Z(lo.from), Z(lo.to), Z(up.from), Z(up.to) });
                        double const zHigh = std::max({ Z(lo.from), Z(lo.to), Z(up.from), Z(up.to) });
                        double qb[4] = { 1e300, 1e300, -1e300, -1e300 };
                        for (auto const& q : quad)
                        {
                            qb[0] = std::min(qb[0], q[0]);
                            qb[1] = std::min(qb[1], q[1]);
                            qb[2] = std::max(qb[2], q[0]);
                            qb[3] = std::max(qb[3], q[1]);
                        }
                        bool blocked = false;
                        grid.Query(qb, 0.0, hits);
                        for (std::uint32_t g : hits)
                        {
                            Face const& o = faces[g];
                            if (g == lo.face || g == up.face || Liquid(o.kind) || o.kind == K_HIDDEN)
                                continue;
                            if (o.zmax <= zLow + 2.0 * snap || o.zmin >= zHigh + params.height)
                                continue;
                            double t[3][2];
                            planTri(o, t);
                            if (Meets(quad, t))
                            {
                                blocked = true;
                                break;
                            }
                        }
                        if (blocked)
                            ++stats.gapBlocked;
                        else
                        {
                            fc.gap = true;
                            ++stats.gapPairs;
                            // the strip between the two edges, counted where its centre lies in the box
                            double sum2 = 0.0;
                            double cx = 0.0;
                            double cy = 0.0;
                            for (std::size_t q = 0; q < 4; ++q)
                            {
                                std::array<double, 2> const& u = quad[q];
                                std::array<double, 2> const& w = quad[(q + 1) & 3];
                                sum2 += u[0] * w[1] - w[0] * u[1];
                                cx += u[0] * 0.25;
                                cy += u[1] * 0.25;
                            }
                            if (cx >= boxY[0] && cx < boxY[2] && cy >= boxY[1] && cy < boxY[3])
                                stats.gapArea += std::abs(sum2) * 0.5;
                            connect(lo.face, up.face);
                        }
                    }
                    facings.push_back(fc);
                }
            }
        }

        // 5. passages: at a site, or across a gap, the lower edge's corners onto the
        // upper edge's line
        std::map<std::uint32_t, std::pair<std::int64_t, std::int64_t>> moveTo;
        std::map<std::uint32_t, bool> moveTrim;
        auto propose = [&](Facing const& fc)
        {
            Open const& lo = opens[fc.lower];
            Open const& up = opens[fc.upper];
            double const ux = X(up.to) - X(up.from);
            double const uy = Y(up.to) - Y(up.from);
            double const lu = std::sqrt(ux * ux + uy * uy);
            double const nx = uy / lu;
            double const ny = -ux / lu;
            std::uint32_t const le[2] = { lo.from, lo.to };
            for (int k = 0; k < 2; ++k)
            {
                if (std::abs(fc.off[k]) <= snap * 0.5 || moveTo.count(le[k]))
                    continue;
                double const x = X(le[k]) - fc.off[k] * nx;
                double const y = Y(le[k]) - fc.off[k] * ny;
                moveTo[le[k]] = { std::llround(x / h), std::llround(y / h) };
                moveTrim[le[k]] = fc.off[k] < 0.0;
            }
        };
        {
            std::vector<std::uint32_t> order(facings.size());
            std::iota(order.begin(), order.end(), 0u);
            std::sort(order.begin(), order.end(),
                      [&](std::uint32_t a, std::uint32_t b)
                      {
                          return std::tie(facings[a].levelA, facings[a].levelB, a) <
                                 std::tie(facings[b].levelA, facings[b].levelB, b);
                      });
            std::vector<std::uint8_t> taken(facings.size(), 0);
            for (std::uint32_t k = 0; k < facings.size(); ++k)
                if (facings[k].gap)
                {
                    taken[k] = 1;
                    propose(facings[k]);
                }
            for (Site const& s : sites)
            {
                auto it = std::lower_bound(
                    order.begin(), order.end(), s, [&](std::uint32_t k, Site const& v)
                    { return std::tie(facings[k].levelA, facings[k].levelB) < std::tie(v.levelA, v.levelB); });
                for (; it != order.end() && facings[*it].levelA == s.levelA && facings[*it].levelB == s.levelB; ++it)
                {
                    Facing const& fc = facings[*it];
                    if (taken[*it])
                        continue;
                    bool nearSite = true;
                    for (std::uint32_t o : { fc.lower, fc.upper })
                    {
                        double const* b = opens[o].box;
                        nearSite = nearSite && b[2] >= s.box[0] - params.reach && b[0] <= s.box[2] + params.reach &&
                                   b[3] >= s.box[1] - params.reach && b[1] <= s.box[3] + params.reach;
                    }
                    if (!nearSite)
                        continue;
                    taken[*it] = 1;
                    propose(fc);
                }
            }
            // open edges of two floors a step apart, facing each other, that no
            // connection joins
            std::vector<std::uint32_t> counted;
            for (std::uint32_t k = 0; k < facings.size(); ++k)
            {
                Facing const& fc = facings[k];
                if (taken[k] || fc.dz <= snap || joined.Find(opens[fc.lower].face) == joined.Find(opens[fc.upper].face))
                    continue;
                counted.push_back(fc.lower);
            }
            std::sort(counted.begin(), counted.end());
            stats.stepNoJoin = std::uint64_t(std::unique(counted.begin(), counted.end()) - counted.begin());
        }
        for (auto const& [p, to] : moveTo)
        {
            Place const was = pt[p];
            pt[p].x = to.first;
            pt[p].y = to.second;
            bool ok = true;
            for (std::uint32_t g : pointFaces[p])
            {
                Face const& f = faces[g];
                if (f.dropped)
                    continue;
                if (cross(f.p[0], f.p[1], f.p[2]) <= 0)
                {
                    ok = false;
                    break;
                }
            }
            if (!ok)
            {
                pt[p] = was;
                ++stats.movesRefused;
                continue;
            }
            ++stats.moves;
            stats.trims += moveTrim[p] ? 1 : 0;
        }
        if (!moveTo.empty())
        {
            for (Face& f : faces)
                refresh(f);
            // the searches from here on see the faces where they are now
            grid.Init(boxY[0] - guard, boxY[1] - guard, boxY[2] + guard, boxY[3] + guard, 4.0);
            for (std::uint32_t i = 0; i < faces.size(); ++i)
                if (!faces[i].dropped)
                    grid.Add(faces[i].box, i);
        }

        // 6. small groups that reach nothing (PA.31)
        {
            std::map<std::uint32_t, std::pair<bool, double>> groups; // root: inside, area
            for (std::uint32_t i = 0; i < faces.size(); ++i)
            {
                Face const& f = faces[i];
                if (!surface(f))
                    continue;
                auto& g = groups.try_emplace(group.Find(i), true, 0.0).first->second;
                g.first = g.first && f.inside;
                g.second += f.area;
            }
            for (auto const& [root, g] : groups)
                if (g.first && g.second < params.realArea)
                {
                    ++stats.smallGroups;
                    stats.smallArea += g.second;
                }
            for (std::uint32_t i = 0; i < faces.size(); ++i)
            {
                Face& f = faces[i];
                if (!surface(f))
                    continue;
                auto const& g = groups[group.Find(i)];
                if (g.first && g.second < params.realArea)
                {
                    f.dropped = true;
                    f.small = true;
                    ++stats.smallFaces;
                }
            }
        }

        // 7. regions: grown over neighbours and connections, refusing a face that
        // would lie over the region
        std::vector<std::uint32_t> regionOf(faces.size(), NONE);
        std::vector<std::uint8_t> regionKind;
        {
            auto candidate = [&](std::uint32_t i)
            {
                Face const& f = faces[i];
                return !f.dropped && f.inBox && (f.kind == K_GROUND || f.kind == K_STEEP || Liquid(f.kind));
            };
            std::vector<std::pair<std::uint32_t, std::uint32_t>> adj;
            for (auto const& [a, b] : links)
                if (candidate(a) && candidate(b) && faces[a].kind == faces[b].kind)
                {
                    adj.push_back({ a, b });
                    adj.push_back({ b, a });
                }
            std::sort(adj.begin(), adj.end());
            adj.erase(std::unique(adj.begin(), adj.end()), adj.end());
            std::vector<std::uint32_t> start(faces.size() + 1, 0);
            for (auto const& [a, b] : adj)
                ++start[a + 1];
            for (std::size_t i = 1; i < start.size(); ++i)
                start[i] += start[i - 1];
            double const deep = params.overlap;
            auto conflicts = [&](std::uint32_t g, std::uint32_t region)
            {
                Face const& f = faces[g];
                double ft[3][2];
                planTri(f, ft);
                grid.Query(f.box, params.margin + snap, hits);
                for (std::uint32_t o : hits)
                {
                    if (regionOf[o] != region)
                        continue;
                    Face const& of = faces[o];
                    if (of.box[0] > f.box[2] + snap || of.box[2] < f.box[0] - snap || of.box[1] > f.box[3] + snap ||
                        of.box[3] < f.box[1] - snap)
                        continue;
                    double ot[3][2];
                    planTri(of, ot);
                    double const depth = OverlapDepth(ft, ot);
                    if (depth > deep)
                        return true;
                    if (depth < -snap)
                        continue;
                    // touching seen from above: not at heights more than a step apart
                    for (int t = 0; t < 2; ++t)
                    {
                        Face const& a = t ? of : f;
                        Face const& b = t ? f : of;
                        for (std::uint32_t p : a.p)
                        {
                            double const px = X(p);
                            double const py = Y(p);
                            bool in = true;
                            for (int c = 0; c < 3 && in; ++c)
                            {
                                double const ax = X(b.p[c]);
                                double const ay = Y(b.p[c]);
                                double const bx = X(b.p[(c + 1) % 3]);
                                double const by = Y(b.p[(c + 1) % 3]);
                                double const len = std::sqrt((bx - ax) * (bx - ax) + (by - ay) * (by - ay));
                                in = len > 0.0 && ((bx - ax) * (py - ay) - (by - ay) * (px - ax)) / len >= -snap;
                            }
                            if (in && std::abs(heightAt(b, px, py) - Z(p)) > params.step)
                                return true;
                        }
                    }
                }
                return false;
            };
            std::vector<std::uint32_t> queue;
            std::uint32_t regions = 0;
            for (std::uint32_t i = 0; i < faces.size(); ++i)
            {
                if (!candidate(i) || regionOf[i] != NONE)
                    continue;
                std::uint32_t const r = regions++;
                regionKind.push_back(faces[i].kind);
                regionOf[i] = r;
                queue.assign(1, i);
                for (std::size_t q = 0; q < queue.size(); ++q)
                {
                    std::uint32_t const g = queue[q];
                    for (std::uint32_t k = start[g]; k < start[g + 1]; ++k)
                    {
                        std::uint32_t const n = adj[k].second;
                        if (regionOf[n] != NONE)
                            continue;
                        if (conflicts(n, r))
                        {
                            ++stats.overlapRefusals;
                            continue;
                        }
                        regionOf[n] = r;
                        queue.push_back(n);
                    }
                }
            }
        }

        // the lines of the obstacle faces cut as strips (8): along them the margin (10) counts from the line
        struct StripLine
        {
            Place a;
            Place b;
            std::int64_t zlo = 0;
            std::int64_t zhi = 0;
        };
        std::vector<StripLine> stripLines;
        std::vector<std::uint8_t> stripSeen(faces.size(), 0);
        Grid stripGrid;
        stripGrid.Init(boxY[0] - params.guard, boxY[1] - params.guard, boxY[2] + params.guard, boxY[3] + params.guard,
                       4.0);
        // the ceilings that cut a floor (8, head room): along them no margin (10)
        Grid ceilingGrid;
        ceilingGrid.Init(boxY[0] - params.guard, boxY[1] - params.guard, boxY[2] + params.guard, boxY[3] + params.guard,
                         4.0);
        // and the obstacles that cut one (8): along them the margin stays, under a ceiling too (10)
        Grid obstacleCutGrid;
        obstacleCutGrid.Init(boxY[0] - params.guard, boxY[1] - params.guard, boxY[2] + params.guard,
                             boxY[3] + params.guard, 4.0);
        // 8. loops per region
        std::vector<Loop> loops;
        std::int64_t const ox = boxL[0];
        std::int64_t const oy = boxL[1];
        // a face's place for the counts at the end: the centre of its largest kept part (twice, as pieceOfFace
        // takes it; an uncut face's part is the face clipped at the box) and that part's region; a cut face with no
        // part kept was covered whole
        std::vector<std::uint8_t> faceCut(faces.size(), 0);
        std::vector<std::uint32_t> probeRegion(faces.size(), NONE);
        std::vector<std::pair<std::int64_t, std::int64_t>> probeAt(faces.size());
        {
            std::vector<std::vector<std::uint32_t>> members(regionKind.size());
            for (std::uint32_t i = 0; i < faces.size(); ++i)
                if (regionOf[i] != NONE)
                    members[regionOf[i]].push_back(i);
            // a region is made of parts: a face's polygons after the cover cut below (a face's first part has the
            // face's id; what the cut leaves of it that shares no stretch of edge with the rest is a part with a new
            // id); members hold parts from here on
            std::vector<std::vector<std::vector<Place>>> partPolys(faces.size());
            std::vector<std::uint32_t> partFace(faces.size());
            std::iota(partFace.begin(), partFace.end(), 0u);
            std::vector<std::uint32_t> partRegion(regionOf);
            std::vector<std::uint8_t> partCut(faces.size(), 0);
            std::unordered_map<std::uint32_t, std::vector<std::uint32_t>> moreParts;
            auto onBox = [&](Place const& p)
            { return p.x == boxL[0] || p.x == boxL[2] || p.y == boxL[1] || p.y == boxL[3]; };
            double const snapL = snap / h;
            // two polygons share a stretch of edge: edges the other way round on one line (within `off` cells seen
            // from above) that overlap by more than the snap, heights at most dz yd apart there
            auto shareStretch = [&](std::vector<Place> const& pa, std::vector<Place> const& pb, double dz, double off)
            {
                for (std::size_t i = 0; i < pa.size(); ++i)
                {
                    Place const& a = pa[i];
                    Place const& b = pa[(i + 1) % pa.size()];
                    double const dx = double(b.x - a.x);
                    double const dy = double(b.y - a.y);
                    double const len = std::sqrt(dx * dx + dy * dy);
                    if (len <= snapL)
                        continue;
                    for (std::size_t k = 0; k < pb.size(); ++k)
                    {
                        Place const& c = pb[k];
                        Place const& d = pb[(k + 1) % pb.size()];
                        double const cx = double(c.x - a.x);
                        double const cy = double(c.y - a.y);
                        double const ex = double(d.x - a.x);
                        double const ey = double(d.y - a.y);
                        if (std::abs(dx * cy - dy * cx) > off * len || std::abs(dx * ey - dy * ex) > off * len)
                            continue;
                        double const tc = (dx * cx + dy * cy) / len;
                        double const td = (dx * ex + dy * ey) / len;
                        double const lo = std::max(0.0, td);
                        double const hi = std::min(len, tc);
                        if (td >= tc || hi - lo <= snapL)
                            continue;
                        double const mid = 0.5 * (lo + hi);
                        double const za = double(a.z) + double(b.z - a.z) * mid / len;
                        double const zb = double(d.z) + double(c.z - d.z) * (mid - td) / (tc - td);
                        if (std::abs(za - zb) * ch <= dz)
                            return true;
                    }
                }
                return false;
            };
            // a place within the snap of one of the convex polygons
            auto nearPolys = [&](std::vector<std::vector<Place>> const& list, std::int64_t vx, std::int64_t vy)
            {
                for (auto const& poly : list)
                {
                    bool in = true;
                    for (std::size_t c = 0; c < poly.size() && in; ++c)
                    {
                        Place const& a = poly[c];
                        Place const& b = poly[(c + 1) % poly.size()];
                        double const ex = double(b.x - a.x);
                        double const ey = double(b.y - a.y);
                        double const len = std::sqrt(ex * ex + ey * ey);
                        in = len <= 0.0 || (ex * double(vy - a.y) - ey * double(vx - a.x)) / len >= -snapL;
                    }
                    if (in)
                        return true;
                }
                return false;
            };
            auto polysArea = [&](std::vector<std::vector<Place>> const& list)
            {
                double area2 = 0.0;
                for (auto const& poly : list)
                    for (std::size_t k = 0; k < poly.size(); ++k)
                    {
                        Place const& a = poly[k];
                        Place const& b = poly[(k + 1) % poly.size()];
                        area2 += double(a.x - poly[0].x) * double(b.y - poly[0].y) -
                                 double(b.x - poly[0].x) * double(a.y - poly[0].y);
                    }
                return area2 * 0.5 * h * h;
            };
            auto assignHoles = [&](std::size_t from)
            {
                for (std::size_t k = from; k < loops.size(); ++k)
                {
                    Loop& hole = loops[k];
                    if (hole.area2 > 0)
                        continue;
                    hole.outer = -1;
                    std::int64_t const mx = hole.pts[0].at.x + hole.pts[1].at.x;
                    std::int64_t const my = hole.pts[0].at.y + hole.pts[1].at.y;
                    std::int64_t best = 0;
                    for (std::size_t o = from; o < loops.size(); ++o)
                    {
                        Loop const& outer = loops[o];
                        if (outer.area2 <= 0 || (best && outer.area2 >= best))
                            continue;
                        if (InLoop(outer.pts, mx, my))
                        {
                            best = outer.area2;
                            hole.outer = int(o);
                        }
                    }
                }
            };
            // a place two loops of a piece pass, or one loop twice: the smaller fan of the region's faces round it
            // (faces joined by an edge) becomes a region of its own
            std::uint64_t oneWedge = 0;
            std::vector<std::string> oneWedgeAt;
            auto keepTrace = [&](std::string const& text)
            {
                if (stats.traceList.size() < 40)
                    stats.traceList.push_back(text);
            };
            auto splitPinches = [&](std::uint32_t r, std::size_t from, bool apply)
            {
                oneWedge = 0;
                oneWedgeAt.clear();
                std::vector<std::pair<std::int64_t, std::int64_t>> pinchAt;
                for (std::size_t o = from; o < loops.size(); ++o)
                {
                    if (loops[o].area2 <= 0)
                        continue;
                    std::vector<std::pair<std::int64_t, std::int64_t>> at;
                    for (std::size_t k = from; k < loops.size(); ++k)
                        if (k == o || (loops[k].area2 < 0 && loops[k].outer == int(o)))
                            for (LoopPoint const& p : loops[k].pts)
                                at.push_back({ p.at.x, p.at.y });
                    std::sort(at.begin(), at.end());
                    for (std::size_t k = 1; k < at.size(); ++k)
                        if (at[k] == at[k - 1])
                            pinchAt.push_back(at[k]);
                }
                std::sort(pinchAt.begin(), pinchAt.end());
                pinchAt.erase(std::unique(pinchAt.begin(), pinchAt.end()), pinchAt.end());
                bool any = false;
                for (auto const& [vx, vy] : pinchAt)
                {
                    double const px = double(vx) * h;
                    double const py = double(vy) * h;
                    double const pb[4] = { px, py, px, py };
                    grid.Query(pb, snap, hits);
                    std::vector<std::uint32_t> fan; // parts
                    for (std::uint32_t g : hits)
                    {
                        std::vector<std::uint32_t> partsOf(1, g);
                        auto const more = moreParts.find(g);
                        if (more != moreParts.end())
                            partsOf.insert(partsOf.end(), more->second.begin(), more->second.end());
                        for (std::uint32_t k : partsOf)
                        {
                            if (partRegion[k] != r || partPolys[k].empty())
                                continue;
                            // a part the cover cut made is round the place if one of its polygons is
                            if (partCut[k])
                            {
                                if (nearPolys(partPolys[k], vx, vy))
                                    fan.push_back(k);
                                continue;
                            }
                            // a whole face by its polygon as clipped at the box and welded above, which the loops
                            // are traced from: the weld can move a corner farther than the snap, along places each
                            // within the snap of the next (0005029 at -9808.38 1595.78, PA145d2)
                            std::vector<Place> const& poly = partPolys[k][0];
                            std::size_t const n = poly.size();
                            auto PX = [&](std::size_t c) { return double(poly[c % n].x) * h; };
                            auto PY = [&](std::size_t c) { return double(poly[c % n].y) * h; };
                            double area2 = 0.0;
                            for (std::size_t c = 1; c + 1 < n; ++c)
                                area2 += (PX(c) - PX(0)) * (PY(c + 1) - PY(0)) - (PX(c + 1) - PX(0)) * (PY(c) - PY(0));
                            bool in = area2 > 0.0;
                            for (std::size_t c = 0; c < n && in; ++c)
                            {
                                double const ax = PX(c);
                                double const ay = PY(c);
                                double const bx = PX(c + 1);
                                double const by = PY(c + 1);
                                double const len = std::sqrt((bx - ax) * (bx - ax) + (by - ay) * (by - ay));
                                in = len <= 0.0 || ((bx - ax) * (py - ay) - (by - ay) * (px - ax)) / len >= -snap;
                            }
                            // a face with a corner within the snap of an edge it does not end has no width once that
                            // edge is cut there (a corner moved at a passage): it joins no two sides of the fan
                            for (std::size_t c = 0; c < n && in; ++c)
                                for (std::size_t e = c + 1; e + 1 < c + n && in; ++e)
                                {
                                    double const ax = PX(e);
                                    double const ay = PY(e);
                                    double const dx = PX(e + 1) - ax;
                                    double const dy = PY(e + 1) - ay;
                                    double const qx = PX(c) - ax;
                                    double const qy = PY(c) - ay;
                                    double const len2 = dx * dx + dy * dy;
                                    double const t = len2 > 0.0 ? (qx * dx + qy * dy) / len2 : 0.0;
                                    in = !(t > 0.0 && t < 1.0 && std::abs(qx * dy - qy * dx) <= snap * std::sqrt(len2));
                                }
                            if (in)
                                fan.push_back(k);
                        }
                    }
                    // two faces of the fan are one wedge if they share an edge; a part the cover cut made, if it
                    // shares a stretch up to the cut's rounding (a cell): a gap thinner than the snap between two
                    // cut lines that cross at the place is a hole there and parts the fan
                    UnionFind wedge(fan.size());
                    for (std::uint32_t a = 0; a < fan.size(); ++a)
                        for (std::uint32_t b = a + 1; b < fan.size(); ++b)
                        {
                            bool join = false;
                            if (!partCut[fan[a]] && !partCut[fan[b]])
                            {
                                int common = 0;
                                for (std::uint32_t p : faces[fan[a]].p)
                                    for (std::uint32_t q : faces[fan[b]].p)
                                        common += p == q ? 1 : 0;
                                join = common >= 2;
                            }
                            else
                                for (auto const& pa : partPolys[fan[a]])
                                    for (auto const& pb : partPolys[fan[b]])
                                        join = join || shareStretch(pa, pb, params.step, 1.0);
                            if (join)
                                wedge.Unite(a, b);
                        }
                    std::map<std::uint32_t, std::vector<std::uint32_t>> wedges;
                    for (std::uint32_t a = 0; a < fan.size(); ++a)
                        wedges[wedge.Find(a)].push_back(fan[a]);
                    if (wedges.size() < 2)
                    {
                        // a hole that passes the place twice with the fan round it in one wedge (a face thinner than
                        // the snap folded at a corner the cut made, PA143): the smallest cut part at the place goes
                        // with the cover, and the region is traced again without it (rounds take the next one)
                        std::uint32_t drop = NONE;
                        double dropArea = 0.0;
                        for (std::uint32_t k : fan)
                        {
                            if (!apply || !partCut[k] || partRegion[k] != r)
                                continue;
                            double const area = std::max(0.0, polysArea(partPolys[k]));
                            if (drop == NONE || area < dropArea || (area == dropArea && k < drop))
                            {
                                drop = k;
                                dropArea = area;
                            }
                        }
                        if (drop != NONE)
                        {
                            ++stats.pinchCutParts;
                            stats.pinchCutArea += dropArea;
                            partPolys[drop].clear();
                            partRegion[drop] = NONE;
                            any = true;
                            continue;
                        }
                        ++oneWedge;
                        char part[160];
                        std::snprintf(part, sizeof(part), "one-fan pinch at %.3f %.3f:", px, py);
                        std::string text = part;
                        for (std::uint32_t k : fan)
                        {
                            Face const& f = faces[partFace[k]];
                            std::snprintf(part, sizeof(part), " face %u/%u z %.2f..%.2f", f.file, f.at, f.zmin, f.zmax);
                            text += part;
                        }
                        for (std::size_t k = from; k < loops.size(); ++k)
                            for (LoopPoint const& p : loops[k].pts)
                                if (p.at.x == vx && p.at.y == vy)
                                {
                                    std::snprintf(part, sizeof(part), "; loop %zu (%s)", k - from,
                                                  loops[k].area2 > 0 ? "outer" : "hole");
                                    text += part;
                                }
                        oneWedgeAt.push_back(text);
                        continue;
                    }
                    if (!apply)
                    {
                        any = true;
                        continue;
                    }
                    std::vector<std::uint32_t> const* smallest = nullptr;
                    for (auto const& [root, list] : wedges)
                        if (!smallest || list.size() < smallest->size() ||
                            (list.size() == smallest->size() && list[0] > (*smallest)[0]))
                            smallest = &list;
                    std::uint32_t const id = std::uint32_t(members.size());
                    regionKind.push_back(regionKind[r]);
                    for (std::uint32_t k : *smallest)
                    {
                        partRegion[k] = id;
                        if (k < faces.size())
                            regionOf[k] = id;
                    }
                    members.push_back(*smallest);
                    ++stats.pinchSplits;
                    any = true;
                }
                std::vector<std::uint32_t>& own = members[r];
                own.erase(std::remove_if(own.begin(), own.end(), [&](std::uint32_t k) { return partRegion[k] != r; }),
                          own.end());
                return any;
            };
            // a face clipped at the box: a convex polygon of places, empty where nothing is left
            auto clipAtBox = [&](std::uint32_t g) -> std::vector<Place>
            {
                Face const& f = faces[g];
                std::vector<Place> poly;
                if (f.box[0] >= boxY[0] && f.box[2] <= boxY[2] && f.box[1] >= boxY[1] && f.box[3] <= boxY[3])
                {
                    for (std::uint32_t p : f.p)
                        poly.push_back(pt[p]);
                    return poly;
                }
                auto inside = [&](Place const& p)
                { return p.x >= boxL[0] && p.x <= boxL[2] && p.y >= boxL[1] && p.y <= boxL[3]; };
                for (int c = 0; c < 3; ++c)
                {
                    Place const& a0 = pt[f.p[c]];
                    if (inside(a0))
                        poly.push_back(a0);
                    Place s = a0;
                    Place t = pt[f.p[(c + 1) % 3]];
                    if (t < s)
                        std::swap(s, t);
                    for (int line = 0; line < 4; ++line)
                    {
                        bool const alongX = line == 0 || line == 2; // the line x = const
                        std::int64_t const v = boxL[line];
                        std::int64_t const sv = alongX ? s.x : s.y;
                        std::int64_t const tv = alongX ? t.x : t.y;
                        if (!((sv < v && tv > v) || (sv > v && tv < v)))
                            continue;
                        double const k = double(v - sv) / double(tv - sv);
                        Place q;
                        if (alongX)
                        {
                            q.x = v;
                            q.y = std::llround(double(s.y) + k * double(t.y - s.y));
                            q.y = std::clamp(q.y, boxL[1], boxL[3]);
                            if (double(s.y) + k * double(t.y - s.y) < double(boxL[1]) - 0.5 ||
                                double(s.y) + k * double(t.y - s.y) > double(boxL[3]) + 0.5)
                                continue;
                        }
                        else
                        {
                            q.y = v;
                            q.x = std::llround(double(s.x) + k * double(t.x - s.x));
                            q.x = std::clamp(q.x, boxL[0], boxL[2]);
                            if (double(s.x) + k * double(t.x - s.x) < double(boxL[0]) - 0.5 ||
                                double(s.x) + k * double(t.x - s.x) > double(boxL[2]) + 0.5)
                                continue;
                        }
                        q.z = std::llround(double(s.z) + k * double(t.z - s.z));
                        poly.push_back(q);
                    }
                }
                for (int c = 0; c < 4; ++c)
                {
                    Place q;
                    q.x = boxL[c == 0 || c == 3 ? 0 : 2];
                    q.y = boxL[c < 2 ? 1 : 3];
                    bool in = true;
                    for (int e = 0; e < 3 && in; ++e)
                    {
                        Place const& a = pt[f.p[e]];
                        Place const& b = pt[f.p[(e + 1) % 3]];
                        in = (b.x - a.x) * (q.y - a.y) - (b.y - a.y) * (q.x - a.x) > 0;
                    }
                    if (!in)
                        continue;
                    q.z = std::llround(heightAt(f, double(q.x) * h, double(q.y) * h) / ch);
                    poly.push_back(q);
                }
                if (poly.size() < 3)
                    return std::vector<Place>();
                double cx = 0.0;
                double cy = 0.0;
                for (Place const& q : poly)
                {
                    cx += double(q.x);
                    cy += double(q.y);
                }
                cx /= double(poly.size());
                cy /= double(poly.size());
                std::sort(poly.begin(), poly.end(),
                          [&](Place const& a, Place const& b)
                          {
                              double const aa = std::atan2(double(a.y) - cy, double(a.x) - cx);
                              double const ab = std::atan2(double(b.y) - cy, double(b.x) - cx);
                              return aa != ab ? aa < ab : a < b;
                          });
                std::vector<Place> clean;
                for (Place const& q : poly)
                    if (clean.empty() || !(q.x == clean.back().x && q.y == clean.back().y))
                        clean.push_back(q);
                while (clean.size() > 1 && clean.front().x == clean.back().x && clean.front().y == clean.back().y)
                    clean.pop_back();
                if (clean.size() < 3)
                    clean.clear();
                return clean;
            };
            auto tidy = [](std::vector<Place>& poly)
            {
                std::vector<Place> clean;
                for (Place const& q : poly)
                    if (clean.empty() || !(q.x == clean.back().x && q.y == clean.back().y))
                        clean.push_back(q);
                while (clean.size() > 1 && clean.front().x == clean.back().x && clean.front().y == clean.back().y)
                    clean.pop_back();
                poly.swap(clean);
                if (poly.size() < 3)
                    return false;
                std::int64_t area2 = 0;
                for (std::size_t k = 0; k < poly.size(); ++k)
                    area2 += poly[k].x * poly[(k + 1) % poly.size()].y - poly[(k + 1) % poly.size()].x * poly[k].y;
                return area2 > 0;
            };
            // the part of a polygon where f >= 0 into `in`, the rest into `out`; a crossing is computed from the
            // edge's ends in their order, so the faces either side of an edge get the same point
            auto splitBy = [](std::vector<Place> const& poly, std::vector<double> const& fv, std::vector<Place>& in,
                              std::vector<Place>& out)
            {
                in.clear();
                out.clear();
                std::size_t const n = poly.size();
                for (std::size_t k = 0; k < n; ++k)
                {
                    std::size_t const j = (k + 1) % n;
                    (fv[k] >= 0.0 ? in : out).push_back(poly[k]);
                    if ((fv[k] >= 0.0) == (fv[j] >= 0.0))
                        continue;
                    bool const turn = poly[j] < poly[k];
                    Place const& a = turn ? poly[j] : poly[k];
                    Place const& b = turn ? poly[k] : poly[j];
                    double const fa = turn ? fv[j] : fv[k];
                    double const fb = turn ? fv[k] : fv[j];
                    double const t = fa / (fa - fb);
                    Place q;
                    q.x = std::llround(double(a.x) + t * double(b.x - a.x));
                    q.y = std::llround(double(a.y) + t * double(b.y - a.y));
                    q.z = std::llround(double(a.z) + t * double(b.z - a.z));
                    in.push_back(q);
                    out.push_back(q);
                }
            };
            // each face's convex polygons: clipped at the box, then cut at a join where a floor of the other level
            // lies over it within the step: the lower of the two gives way there (the ground under a ramp, a stair
            // foot or a threshold; a ramp's buried end), so the two meet where they cross (PA.29). At a join only:
            // the covering face comes within `reach` of a site of the two levels, the neighbourhood whose open edges
            // make a site's passage (5); a floor over a floor elsewhere is PA144's head room
            auto gdiv = [](std::int64_t a, std::int64_t b) { return a >= 0 ? a / b : -((-a + b - 1) / b); };
            auto gkey = [](std::int64_t ix, std::int64_t iy)
            { return (std::uint64_t(ix + (1ll << 31)) << 32) | std::uint64_t(iy + (1ll << 31)); };
            double const siteCell = 8.0; // yd: the cells the sites are found by
            auto scell = [&](double v) { return std::int64_t(std::floor(v / siteCell)); };
            std::unordered_map<std::uint64_t, std::vector<std::uint32_t>> siteCells;
            for (std::uint32_t s = 0; s < sites.size(); ++s)
            {
                Site const& site = sites[s];
                if (site.levelA == site.levelB || site.box[0] > site.box[2] || site.box[1] > site.box[3])
                    continue;
                for (std::int64_t ix = scell(site.box[0] - params.reach); ix <= scell(site.box[2] + params.reach); ++ix)
                    for (std::int64_t iy = scell(site.box[1] - params.reach); iy <= scell(site.box[3] + params.reach);
                         ++iy)
                        siteCells[gkey(ix, iy)].push_back(s);
            }
            auto nearJoin = [&](std::uint32_t g, std::uint32_t o)
            {
                std::uint32_t const la = std::min(levelOf[g], levelOf[o]);
                std::uint32_t const lb = std::max(levelOf[g], levelOf[o]);
                double const* b = faces[o].box;
                for (std::int64_t ix = scell(b[0]); ix <= scell(b[2]); ++ix)
                    for (std::int64_t iy = scell(b[1]); iy <= scell(b[3]); ++iy)
                    {
                        auto const it = siteCells.find(gkey(ix, iy));
                        if (it == siteCells.end())
                            continue;
                        for (std::uint32_t s : it->second)
                        {
                            Site const& site = sites[s];
                            if (site.levelA == la && site.levelB == lb && b[2] >= site.box[0] - params.reach &&
                                b[0] <= site.box[2] + params.reach && b[3] >= site.box[1] - params.reach &&
                                b[1] <= site.box[3] + params.reach)
                                return true;
                        }
                    }
                return false;
            };
            // the obstacles (PA144 part a): the faces of class none (a wall, an object, its top; rule 6 and a mark
            // none too) but a connector and what a connection passes (PA.31): the face a hillside pair touches (4),
            // the riser of a join row of any file read and the faces of class none joined to it by edges between
            // the row's floors that reach within the gap of the riser's line seen from above (the middle treads
            // and nosings of a step of several faces, and the riser's other triangle where it is longer than the
            // row's stretch)
            Grid obstacleGrid;
            obstacleGrid.Init(boxY[0] - guard, boxY[1] - guard, boxY[2] + guard, boxY[3] + guard, 4.0);
            {
                Grid noneGrid;
                noneGrid.Init(boxY[0] - guard, boxY[1] - guard, boxY[2] + guard, boxY[3] + guard, 4.0);
                for (std::uint32_t g = 0; g < faces.size(); ++g)
                    if (faces[g].kind == K_OBSTACLE)
                        noneGrid.Add(faces[g].box, g);
                std::vector<std::uint32_t> around;
                for (std::uint32_t fi = 0; fi < files.size(); ++fi)
                    for (MeshClasses::Join const& j : files[fi].classes->joins)
                    {
                        if (j.riser >= faceAt[fi].size() || faceAt[fi][j.riser] == NONE)
                            continue;
                        std::uint32_t const first = faceAt[fi][j.riser];
                        if (faces[first].kind != K_OBSTACLE)
                            continue;
                        passed[first] = 1;
                        double const pad = params.gap + snap;
                        double const zone[4] = { std::min(j.x0, j.x1) - pad, std::min(j.y0, j.y1) - pad,
                                                 std::max(j.x0, j.x1) + pad, std::max(j.y0, j.y1) + pad };
                        double const zlo = std::min({ j.lowerZ0, j.lowerZ1, float(faces[first].zmin) }) - snap;
                        double const zhi = std::max({ j.upperZ0, j.upperZ1, float(faces[first].zmax) }) + snap;
                        std::vector<std::uint32_t> todo = { first };
                        while (!todo.empty())
                        {
                            Face const& f = faces[todo.back()];
                            todo.pop_back();
                            noneGrid.Query(f.box, snap, around);
                            for (std::uint32_t k : around)
                            {
                                Face const& o = faces[k];
                                if (passed[k] || o.zmin < zlo || o.zmax > zhi || o.box[2] < zone[0] ||
                                    o.box[3] < zone[1] || o.box[0] > zone[2] || o.box[1] > zone[3])
                                    continue;
                                int shared = 0;
                                for (std::uint32_t corner : o.p)
                                    shared += (corner == f.p[0] || corner == f.p[1] || corner == f.p[2]) ? 1 : 0;
                                if (shared < 2)
                                    continue;
                                passed[k] = 1;
                                todo.push_back(k);
                            }
                        }
                    }
                for (std::uint32_t g = 0; g < faces.size(); ++g)
                {
                    Face const& f = faces[g];
                    if (f.kind != K_OBSTACLE || f.steepLeft || f.connector)
                        continue;
                    if (passed[g])
                        ++stats.passedFaces;
                    else
                        obstacleGrid.Add(f.box, g);
                }
            }
            std::vector<std::uint8_t> obstacleUsed(faces.size(), 0);
            // head room (PA144 part b): the floor, hidden and steep faces, each a ceiling over the floor faces of
            // other levels it shares no corner with
            Grid overGrid;
            overGrid.Init(boxY[0] - guard, boxY[1] - guard, boxY[2] + guard, boxY[3] + guard, 4.0);
            for (std::uint32_t g = 0; g < faces.size(); ++g)
                if (!faces[g].dropped && !faces[g].small && Family(faces[g].kind) >= 0)
                    overGrid.Add(faces[g].box, g);
            std::vector<std::uint8_t> ceilingUsed(faces.size(), 0);
            // the span of face b's height over face a where the two overlap seen from above; false where they do not
            auto pairSpan = [&](Face const& a, Face const& b, double& lo, double& hi)
            {
                double ta[3][2];
                double tb[3][2];
                planTri(a, ta);
                planTri(b, tb);
                double const turn =
                    (tb[1][0] - tb[0][0]) * (tb[2][1] - tb[0][1]) - (tb[1][1] - tb[0][1]) * (tb[2][0] - tb[0][0]) > 0.0
                        ? 1.0
                        : -1.0;
                std::array<std::array<double, 2>, 9> poly;
                std::array<std::array<double, 2>, 9> next;
                std::size_t n = 3;
                for (int k = 0; k < 3; ++k)
                    poly[k] = { ta[k][0], ta[k][1] };
                for (int e = 0; e < 3 && n >= 3; ++e)
                {
                    double const* u = tb[e];
                    double const* v = tb[(e + 1) % 3];
                    auto side = [&](std::array<double, 2> const& q)
                    { return turn * ((v[0] - u[0]) * (q[1] - u[1]) - (v[1] - u[1]) * (q[0] - u[0])); };
                    std::size_t m = 0;
                    for (std::size_t k = 0; k < n; ++k)
                    {
                        std::array<double, 2> const& q = poly[k];
                        std::array<double, 2> const& r = poly[(k + 1) % n];
                        double const sq = side(q);
                        double const sr = side(r);
                        if (sq >= 0.0)
                            next[m++] = q;
                        if ((sq >= 0.0) != (sr >= 0.0))
                        {
                            double const t = sq / (sq - sr);
                            next[m++] = { q[0] + t * (r[0] - q[0]), q[1] + t * (r[1] - q[1]) };
                        }
                    }
                    poly = next;
                    n = m;
                }
                if (n < 3)
                    return false;
                lo = 1e300;
                hi = -1e300;
                for (std::size_t k = 0; k < n; ++k)
                {
                    double const d = heightAt(b, poly[k][0], poly[k][1]) - heightAt(a, poly[k][0], poly[k][1]);
                    lo = std::min(lo, d);
                    hi = std::max(hi, d);
                }
                return true;
            };
            // an upright face has no area seen from above: it is cut as a strip this wide either side of its line
            // (twice the snap, so that the weld joins neither the strip's two sides nor a side and the line)
            double const stripL = 2.0 * snapL;
            std::int64_t const stepL = std::llround(params.step / ch);
            {
                std::vector<double> fv;
                std::vector<Place> in;
                std::vector<Place> out;
                std::vector<std::uint32_t> near;
                // what of the polygons lies inside every side (fn(side, place) >= 0) goes (into `taken` where
                // given); each convex polygon is split side by side as at the cover, so a crossing is computed from
                // the edge's ends in their order and the faces either side of an edge, and the tiles either side of
                // the box, get the same point
                auto carve = [&](std::vector<std::vector<Place>>& list, int sides, auto const& fn,
                                 std::vector<std::vector<Place>>* taken = nullptr)
                {
                    double gone = 0.0;
                    std::vector<std::vector<Place>> next;
                    for (std::vector<Place> const& piece : list)
                    {
                        std::vector<std::vector<Place>> kept;
                        std::vector<Place> cur = piece;
                        bool some = true;
                        for (int side = 0; side < sides && some; ++side)
                        {
                            fv.resize(cur.size());
                            for (std::size_t k = 0; k < cur.size(); ++k)
                                fv[k] = fn(side, cur[k]);
                            splitBy(cur, fv, in, out);
                            if (tidy(out))
                                kept.push_back(out);
                            cur.swap(in);
                            some = tidy(cur);
                        }
                        if (!some)
                        {
                            next.push_back(piece);
                            continue;
                        }
                        double area2 = 0.0;
                        for (std::size_t k = 0; k < cur.size(); ++k)
                        {
                            Place const& a = cur[k];
                            Place const& b = cur[(k + 1) % cur.size()];
                            area2 += double(a.x) * double(b.y) - double(b.x) * double(a.y);
                        }
                        gone += area2 * 0.5 * h * h;
                        if (taken)
                            taken->push_back(cur);
                        next.insert(next.end(), kept.begin(), kept.end());
                    }
                    list.swap(next);
                    return gone;
                };
                // the faces of other levels that lie between face a and face b over it, by more than the snap from
                // each, somewhere seen from above where the two overlap (a cave's ceiling, a lake's bed over the
                // cave); in the order of their places, so that both tiles of a face on the box take them alike
                std::vector<std::uint32_t> layers;
                auto layersBetween = [&](std::uint32_t ga, std::uint32_t gb, std::vector<std::uint32_t>& out)
                {
                    out.clear();
                    Face const& a = faces[ga];
                    Face const& b = faces[gb];
                    double const box[4] = { std::max(a.box[0], b.box[0]), std::max(a.box[1], b.box[1]),
                                            std::min(a.box[2], b.box[2]), std::min(a.box[3], b.box[3]) };
                    double ta[3][2];
                    double tb[3][2];
                    planTri(a, ta);
                    planTri(b, tb);
                    std::vector<std::pair<std::array<Place, 3>, std::uint32_t>> found;
                    grid.Query(box, 0.0, layers);
                    for (std::uint32_t o : layers)
                    {
                        Face const& c = faces[o];
                        if (o == ga || o == gb || c.dropped || levelOf[o] == levelOf[ga] || levelOf[o] == levelOf[gb] ||
                            c.zmax <= a.zmin + snap || c.zmin >= b.zmax - snap || c.box[0] >= box[2] ||
                            c.box[2] <= box[0] || c.box[1] >= box[3] || c.box[3] <= box[1])
                            continue;
                        // c's triangle within both, where c lies over a and under b
                        std::array<std::array<double, 2>, 16> poly;
                        std::array<std::array<double, 2>, 16> next;
                        double tc[3][2];
                        planTri(c, tc);
                        std::size_t n = 3;
                        for (int k = 0; k < 3; ++k)
                            poly[k] = { tc[k][0], tc[k][1] };
                        auto clip = [&](auto const& side)
                        {
                            std::size_t m = 0;
                            for (std::size_t k = 0; k < n; ++k)
                            {
                                std::array<double, 2> const& q = poly[k];
                                std::array<double, 2> const& r = poly[(k + 1) % n];
                                double const sq = side(q);
                                double const sr = side(r);
                                if (sq >= 0.0 && m < next.size())
                                    next[m++] = q;
                                if ((sq >= 0.0) != (sr >= 0.0) && m < next.size())
                                {
                                    double const t = sq / (sq - sr);
                                    next[m++] = { q[0] + t * (r[0] - q[0]), q[1] + t * (r[1] - q[1]) };
                                }
                            }
                            poly = next;
                            n = m;
                        };
                        auto clipTri = [&](double const(*t)[2])
                        {
                            double const turn =
                                (t[1][0] - t[0][0]) * (t[2][1] - t[0][1]) - (t[1][1] - t[0][1]) * (t[2][0] - t[0][0]) >
                                        0.0
                                    ? 1.0
                                    : -1.0;
                            for (int e = 0; e < 3 && n >= 3; ++e)
                            {
                                double const* u = t[e];
                                double const* v = t[(e + 1) % 3];
                                clip(
                                    [&](std::array<double, 2> const& q)
                                    { return turn * ((v[0] - u[0]) * (q[1] - u[1]) - (v[1] - u[1]) * (q[0] - u[0])); });
                            }
                        };
                        clipTri(ta);
                        clipTri(tb);
                        if (n >= 3)
                            clip([&](std::array<double, 2> const& q)
                                 { return heightAt(c, q[0], q[1]) - heightAt(a, q[0], q[1]) - snap; });
                        if (n >= 3)
                            clip([&](std::array<double, 2> const& q)
                                 { return heightAt(b, q[0], q[1]) - heightAt(c, q[0], q[1]) - snap; });
                        double area2 = 0.0;
                        for (std::size_t k = 0; n >= 3 && k < n; ++k)
                            area2 += poly[k][0] * poly[(k + 1) % n][1] - poly[(k + 1) % n][0] * poly[k][1];
                        if (std::abs(area2) * 0.5 <= snap * snap)
                            continue;
                        std::array<Place, 3> key = { pt[c.p[0]], pt[c.p[1]], pt[c.p[2]] };
                        std::sort(key.begin(), key.end());
                        found.push_back({ key, o });
                    }
                    std::sort(found.begin(), found.end());
                    for (auto const& [key, o] : found)
                        out.push_back(o);
                };
                // the water cuts' places for the report, by kind and square of 32 yd
                std::map<std::tuple<int, int, int>, Stats::WaterPlace> waterCells;
                auto notePlace = [&](int kind, Face const& at, double area, double rise)
                {
                    double const x = double(pt[at.p[0]].x + pt[at.p[1]].x + pt[at.p[2]].x) * h / 3.0;
                    double const y = double(pt[at.p[0]].y + pt[at.p[1]].y + pt[at.p[2]].y) * h / 3.0;
                    Stats::WaterPlace& w = waterCells[{ kind, int(std::floor(x / 32.0)), int(std::floor(y / 32.0)) }];
                    w.kind = kind;
                    w.area += area;
                    w.x += x * area;
                    w.y += y * area;
                    w.z += heightAt(at, x, y) * area;
                    w.rise = std::max(w.rise, rise);
                };
                // the obstacle faces over a face, in an order both tiles of a face on the box take
                struct Cutter
                {
                    std::array<Place, 3> key;
                    std::uint32_t face = 0;
                    bool ceiling = false; // a floor or steep face over the floor (head room), else an obstacle
                    bool cross = false;   // a ceiling that crosses the floor: cut from the line where they cross
                    int water = 0;        // 1 a liquid's surface over a floor, 2 terrain over a liquid's surface
                    double reach = 0.0;   // how far over the face it cuts
                    double rise = 0.0;    // the most it lies over the face
                    std::vector<std::uint32_t> between; // a water cut's layers between (it reaches none's place)
                };
                std::vector<std::uint32_t> terrainOver;
                std::vector<Cutter> cutters;
                std::vector<std::uint32_t> over;
                for (std::uint32_t g = 0; g < faces.size(); ++g)
                {
                    if (regionOf[g] == NONE)
                        continue;
                    std::vector<std::vector<Place>> pieces(1, clipAtBox(g));
                    if (pieces[0].empty())
                        continue;
                    Face const& f = faces[g];
                    bool cut = false;
                    if (f.kind == K_GROUND)
                        grid.Query(f.box, 0.0, near);
                    else
                        near.clear();
                    for (std::uint32_t o : near)
                    {
                        Face const& of = faces[o];
                        if (o == g || of.dropped || of.kind != K_GROUND || levelOf[o] == levelOf[g] ||
                            of.zmax <= f.zmin || of.zmin > f.zmax + params.step || of.box[0] >= f.box[2] - snap ||
                            of.box[2] <= f.box[0] + snap || of.box[1] >= f.box[3] - snap ||
                            of.box[3] <= f.box[1] + snap || !nearJoin(g, o))
                            continue;
                        std::vector<std::vector<Place>> next;
                        for (std::vector<Place> const& piece : pieces)
                        {
                            // inside the other face, over this one, by the step at most: five sides
                            std::vector<std::vector<Place>> kept;
                            std::vector<Place> cur = piece;
                            bool some = true;
                            for (int side = 0; side < 5 && some; ++side)
                            {
                                fv.resize(cur.size());
                                for (std::size_t k = 0; k < cur.size(); ++k)
                                {
                                    Place const& v = cur[k];
                                    if (side < 3)
                                    {
                                        Place const& a = pt[of.p[side]];
                                        Place const& b = pt[of.p[(side + 1) % 3]];
                                        fv[k] = double(b.x - a.x) * double(v.y - a.y) -
                                                double(b.y - a.y) * double(v.x - a.x);
                                        continue;
                                    }
                                    double const d = heightAt(of, double(v.x) * h, double(v.y) * h) - double(v.z) * ch;
                                    fv[k] = side == 3 ? d : params.step - d;
                                }
                                splitBy(cur, fv, in, out);
                                if (tidy(out))
                                    kept.push_back(out);
                                cur.swap(in);
                                some = tidy(cur);
                            }
                            // `cur` is the part given way; a strip thinner than the snap stays (the weld and the
                            // cuts below join such borders)
                            double area2 = 0.0;
                            double around = 0.0;
                            for (std::size_t k = 0; some && k < cur.size(); ++k)
                            {
                                Place const& a = cur[k];
                                Place const& b = cur[(k + 1) % cur.size()];
                                area2 += double(a.x) * double(b.y) - double(b.x) * double(a.y);
                                around += std::sqrt(double(b.x - a.x) * double(b.x - a.x) +
                                                    double(b.y - a.y) * double(b.y - a.y));
                            }
                            if (!some || around <= 0.0 || area2 / around < snapL)
                            {
                                next.push_back(piece);
                                continue;
                            }
                            next.insert(next.end(), kept.begin(), kept.end());
                            stats.coverArea += area2 * 0.5 * h * h;
                            cut = true;
                        }
                        pieces.swap(next);
                    }
                    // 10. obstacles (PA144 part a): where an obstacle face lies over the face by more than the snap
                    // and at most a bot's height, the face's polygons end, however low the obstacle is (PA.31: a top
                    // that leads to no floor is no floor). Seen from above that is the obstacle face's triangle,
                    // or, of a face that is upright or runs less than the strip within that height, the strip
                    // round its longest edge and past its ends (so the strips of two walls at a corner make one
                    // outline), in two halves at the third corner so that the face's lowest and highest points along
                    // the edge are straight lines. The floor then ends there as at any open border, and the margin (9)
                    // takes its width from it
                    double gone = 0.0;
                    obstacleGrid.Query(f.box, snap, over);
                    cutters.clear();
                    for (std::uint32_t o : over)
                    {
                        Face const& of = faces[o];
                        if (of.zmax <= f.zmin + snap || of.zmin > f.zmax + params.height ||
                            of.box[0] > f.box[2] + 2.0 * snap || of.box[2] < f.box[0] - 2.0 * snap ||
                            of.box[1] > f.box[3] + 2.0 * snap || of.box[3] < f.box[1] - 2.0 * snap)
                            continue;
                        Cutter cutter;
                        cutter.key = { pt[of.p[0]], pt[of.p[1]], pt[of.p[2]] };
                        std::sort(cutter.key.begin(), cutter.key.end());
                        cutter.face = o;
                        cutters.push_back(cutter);
                    }
                    // head room (PA144 part b): a floor, hidden or steep face of another level that shares no corner
                    // with the face and lies over it by at most a bot's height cuts it where it does, a ceiling seen
                    // from above: its triangle, not grown (no margin along the cut, 10). The two faces' heights are
                    // compared on their planes, so that where they cross (a ramp rising out of the terrain) both are
                    // cut at the same line, where the heights are equal, and the weld joins them there: they are one
                    // surface. Two faces within the snap of each other wherever they overlap are one surface too, and
                    // cut nothing
                    // Water (PA144 part c): a liquid's surface is a ceiling of any height over the floor under it
                    // (a floor under the surface makes no piece), and terrain of any class over a liquid's surface
                    // is one of any height over the liquid; from the line where they cross, so a shore is one line
                    // both pieces share. Both reach only where no face of another level lies between the two (a
                    // cave under a lake, a cave's pool under terrain: the layer between is their ceiling), except
                    // terrain over terrain's liquid (in the ground wherever it is). A floor over the surface is
                    // ground (PA118) and cuts the liquid within a bot's height like any ceiling; so do obstacles
                    std::array<Place, 3> fKey = { pt[f.p[0]], pt[f.p[1]], pt[f.p[2]] };
                    std::sort(fKey.begin(), fKey.end());
                    bool const wet = Liquid(f.kind);
                    auto terrain = [&](Face const& x)
                    { return files[x.file].faces->origin[x.at] == MeshFaces::ORIGIN_TERRAIN; };
                    overGrid.Query(f.box, 0.0, over);
                    if (wet)
                    {
                        grid.Query(f.box, 0.0, terrainOver);
                        for (std::uint32_t o : terrainOver)
                            if (faces[o].kind == K_OBSTACLE && !faces[o].dropped && terrain(faces[o]))
                                over.push_back(o);
                    }
                    for (std::uint32_t o : over)
                    {
                        Face const& of = faces[o];
                        bool const ofWet = Liquid(of.kind);
                        int const water = ofWet && !wet ? 1 : wet && !ofWet && terrain(of) ? 2 : 0;
                        double const reach = water ? 1e9 : params.height;
                        if (o == g || levelOf[o] == levelOf[g] || of.zmax <= f.zmin || of.zmin > f.zmax + reach ||
                            of.box[0] >= f.box[2] || of.box[2] <= f.box[0] || of.box[1] >= f.box[3] ||
                            of.box[3] <= f.box[1])
                            continue;
                        bool touch = false;
                        for (std::uint32_t corner : of.p)
                            touch = touch || corner == f.p[0] || corner == f.p[1] || corner == f.p[2];
                        if (touch && !wet && !ofWet)
                            continue;
                        Cutter cutter;
                        cutter.key = { pt[of.p[0]], pt[of.p[1]], pt[of.p[2]] };
                        std::sort(cutter.key.begin(), cutter.key.end());
                        // the span from either face alike: in the order of their places
                        bool const ofFirst = cutter.key < fKey;
                        double lo = 0.0;
                        double hi = 0.0;
                        if (!pairSpan(ofFirst ? of : f, ofFirst ? f : of, lo, hi))
                            continue;
                        if (ofFirst)
                        {
                            std::swap(lo, hi);
                            lo = -lo;
                            hi = -hi;
                        }
                        if (hi <= 0.0 || (hi <= snap && lo >= -snap))
                            continue;
                        cutter.face = o;
                        cutter.ceiling = true;
                        cutter.cross = lo < 0.0;
                        cutter.water = water;
                        cutter.reach = reach;
                        cutter.rise = hi;
                        if (water && !(water == 2 && terrain(f)))
                            layersBetween(g, o, cutter.between);
                        cutters.push_back(cutter);
                    }
                    std::sort(cutters.begin(), cutters.end(),
                              [](Cutter const& x, Cutter const& y)
                              {
                                  return x.key != y.key     ? x.key < y.key
                                         : x.face != y.face ? x.face < y.face
                                                            : x.ceiling < y.ceiling;
                              });
                    double head = 0.0;
                    double wetCut = 0.0;
                    for (Cutter const& cutter : cutters)
                    {
                        if (pieces.empty())
                            break;
                        Face const& of = faces[cutter.face];
                        Place const q[3] = { pt[of.p[0]], pt[of.p[1]], pt[of.p[2]] };
                        std::int64_t const area2 =
                            (q[1].x - q[0].x) * (q[2].y - q[0].y) - (q[1].y - q[0].y) * (q[2].x - q[0].x);
                        if (cutter.ceiling)
                        {
                            if (area2 == 0)
                                continue;
                            double const turn = area2 > 0 ? 1.0 : -1.0;
                            auto under = [&](int side, Place const& v)
                            {
                                if (side < 3)
                                {
                                    Place const& a = q[side];
                                    Place const& b = q[(side + 1) % 3];
                                    return turn * double((b.x - a.x) * (v.y - a.y) - (b.y - a.y) * (v.x - a.x));
                                }
                                double const x = double(v.x) * h;
                                double const y = double(v.y) * h;
                                double const d = heightAt(of, x, y) - heightAt(f, x, y);
                                return side == 3 ? d : cutter.reach - d;
                            };
                            // what lies under a layer between is set aside and back after the cut; where the cut
                            // takes nothing, the face stays as it was
                            std::vector<std::vector<Place>> whole;
                            std::vector<std::vector<Place>> spared;
                            if (!cutter.between.empty())
                                whole = pieces;
                            for (std::uint32_t o : cutter.between)
                            {
                                Face const& c = faces[o];
                                Place const r[3] = { pt[c.p[0]], pt[c.p[1]], pt[c.p[2]] };
                                std::int64_t const rArea2 =
                                    (r[1].x - r[0].x) * (r[2].y - r[0].y) - (r[1].y - r[0].y) * (r[2].x - r[0].x);
                                if (rArea2 == 0)
                                    continue;
                                double const rTurn = rArea2 > 0 ? 1.0 : -1.0;
                                carve(
                                    pieces, 5,
                                    [&](int side, Place const& v)
                                    {
                                        if (side < 3)
                                        {
                                            Place const& a = r[side];
                                            Place const& b = r[(side + 1) % 3];
                                            return rTurn *
                                                   double((b.x - a.x) * (v.y - a.y) - (b.y - a.y) * (v.x - a.x));
                                        }
                                        double const x = double(v.x) * h;
                                        double const y = double(v.y) * h;
                                        double const zc = heightAt(c, x, y);
                                        return side == 3 ? zc - heightAt(f, x, y) - snap
                                                         : heightAt(of, x, y) - zc - snap;
                                    },
                                    &spared);
                            }
                            double const took = carve(pieces, 5, under);
                            if (!whole.empty())
                            {
                                std::vector<std::vector<Place>> kept = spared;
                                double const keptArea = carve(kept, 5, under);
                                if (keptArea > 0.0)
                                {
                                    stats.waterKeptArea += keptArea;
                                    notePlace(2, f, keptArea, cutter.rise);
                                }
                                if (took <= 0.0)
                                    pieces.swap(whole);
                                else
                                    pieces.insert(pieces.end(), spared.begin(), spared.end());
                            }
                            if (took <= 0.0)
                                continue;
                            ceilingUsed[cutter.face] = 1;
                            if (cutter.water)
                            {
                                wetCut += took;
                                (cutter.water == 1 ? stats.waterFloorArea : stats.waterTerrainArea) += took;
                                notePlace(cutter.water - 1, f, took, cutter.rise);
                                continue;
                            }
                            head += took;
                            stats.headCrossCuts += cutter.cross ? 1 : 0;
                            if (files[f.file].faces->origin[f.at] != MeshFaces::ORIGIN_TERRAIN &&
                                files[of.file].faces->origin[of.at] == MeshFaces::ORIGIN_TERRAIN)
                                stats.headTerrainArea += took;
                            continue;
                        }
                        int e = 0;
                        std::int64_t len2 = 0;
                        for (int k = 0; k < 3; ++k)
                        {
                            std::int64_t const ex = q[(k + 1) % 3].x - q[k].x;
                            std::int64_t const ey = q[(k + 1) % 3].y - q[k].y;
                            if (ex * ex + ey * ey > len2)
                            {
                                len2 = ex * ex + ey * ey;
                                e = k;
                            }
                        }
                        double w0[3];
                        double w1[3];
                        double w2[3];
                        P3(of.p[0], w0);
                        P3(of.p[1], w1);
                        P3(of.p[2], w2);
                        double const nx = (w1[1] - w0[1]) * (w2[2] - w0[2]) - (w1[2] - w0[2]) * (w2[1] - w0[1]);
                        double const ny = (w1[2] - w0[2]) * (w2[0] - w0[0]) - (w1[0] - w0[0]) * (w2[2] - w0[2]);
                        double const nz = (w1[0] - w0[0]) * (w2[1] - w0[1]) - (w1[1] - w0[1]) * (w2[0] - w0[0]);
                        double const flat = std::hypot(nx, ny);
                        if (len2 == 0 || (flat == 0.0 && nz == 0.0))
                            continue;
                        double const len = std::sqrt(double(len2));
                        double const across = std::abs(double(area2)) / len;
                        double const run = flat > 0.0 ? (params.height - snap) * std::abs(nz) / flat / h : 1e300;
                        double took = 0.0;
                        if (std::min(across, run) >= stripL)
                        {
                            double const turn = area2 > 0 ? 1.0 : -1.0;
                            took = carve(
                                pieces, 5,
                                [&](int side, Place const& v)
                                {
                                    if (side < 3)
                                    {
                                        Place const& a = q[side];
                                        Place const& b = q[(side + 1) % 3];
                                        return turn * double((b.x - a.x) * (v.y - a.y) - (b.y - a.y) * (v.x - a.x));
                                    }
                                    double const d = heightAt(of, double(v.x) * h, double(v.y) * h) - double(v.z) * ch;
                                    return side == 3 ? d - snap : params.height - d;
                                });
                        }
                        else
                        {
                            Place const& a = q[e];
                            Place const& b = q[(e + 1) % 3];
                            Place const& c = q[(e + 2) % 3];
                            std::int64_t const dx = b.x - a.x;
                            std::int64_t const dy = b.y - a.y;
                            std::int64_t const dotC =
                                std::clamp<std::int64_t>(dx * (c.x - a.x) + dy * (c.y - a.y), 0, len2);
                            double const wide = stripL * len;
                            if (!stripSeen[cutter.face])
                            {
                                stripSeen[cutter.face] = 1;
                                stripGrid.Add(of.box, std::uint32_t(stripLines.size()));
                                stripLines.push_back(
                                    { a, b, std::min({ a.z, b.z, c.z }), std::max({ a.z, b.z, c.z }) });
                            }
                            for (int half = 0; half < 2; ++half)
                            {
                                // the half along the edge; past the edge's end the heights are the end's
                                double const lo = half ? double(dotC) : 0.0;
                                double const hi = half ? double(len2) : double(dotC);
                                took += carve(pieces, 6,
                                              [&](int side, Place const& v)
                                              {
                                                  double const cr = double(dx * (v.y - a.y) - dy * (v.x - a.x));
                                                  double const dt = double(dx * (v.x - a.x) + dy * (v.y - a.y));
                                                  if (side == 0)
                                                      return wide - cr;
                                                  if (side == 1)
                                                      return wide + cr;
                                                  if (side == 2)
                                                      return dt - (half ? lo : lo - wide);
                                                  if (side == 3)
                                                      return (half ? hi + wide : hi) - dt;
                                                  double const t = std::clamp(dt, lo, hi);
                                                  double const zab = double(a.z) + double(b.z - a.z) * t / double(len2);
                                                  double const zc =
                                                      lo == hi ? double(c.z)
                                                      : half   ? double(c.z) + double(b.z - c.z) * (t - double(dotC)) /
                                                                                 double(len2 - dotC)
                                                             : double(a.z) + double(c.z - a.z) * t / double(dotC);
                                                  if (side == 4)
                                                      return (std::max(zab, zc) - double(v.z)) * ch - snap;
                                                  return params.height - (std::min(zab, zc) - double(v.z)) * ch;
                                              });
                            }
                        }
                        if (took > 0.0)
                            obstacleUsed[cutter.face] = 1;
                        gone += took;
                    }
                    if (gone > 0.0)
                    {
                        ++stats.obstacleFloors;
                        stats.obstacleGone += pieces.empty() ? 1 : 0;
                        stats.obstacleArea += gone;
                    }
                    if (head > 0.0)
                    {
                        ++stats.headFloors;
                        stats.headGone += pieces.empty() ? 1 : 0;
                        stats.headArea += head;
                    }
                    if (wetCut > 0.0)
                    {
                        ++(wet ? stats.waterCutFaces : stats.waterFloorFaces);
                        stats.waterGone += pieces.empty() ? 1 : 0;
                    }
                    stats.coverCuts += cut ? 1 : 0;
                    partCut[g] = std::uint8_t((cut ? 1 : 0) | (gone > 0.0 || head > 0.0 || wetCut > 0.0 ? 2 : 0));
                    partPolys[g] = std::move(pieces);
                }
                for (int kind = 0; kind < 3; ++kind)
                {
                    std::vector<Stats::WaterPlace> list;
                    for (auto const& [key, w] : waterCells)
                        if (std::get<0>(key) == kind)
                            list.push_back(w);
                    std::stable_sort(list.begin(), list.end(),
                                     [](Stats::WaterPlace const& x, Stats::WaterPlace const& y)
                                     { return x.area > y.area; });
                    for (std::size_t k = 0; k < list.size() && k < 3; ++k)
                    {
                        Stats::WaterPlace w = list[k];
                        w.x /= w.area;
                        w.y /= w.area;
                        w.z /= w.area;
                        stats.waterPlaces.push_back(w);
                    }
                }
            }
            for (std::uint32_t g = 0; g < faces.size(); ++g)
                if (obstacleUsed[g])
                {
                    ++stats.obstacleFaces;
                    obstacleCutGrid.Add(faces[g].box, g);
                }
            for (std::uint32_t g = 0; g < faces.size(); ++g)
                if (ceilingUsed[g])
                {
                    ++stats.headFaces;
                    ceilingGrid.Add(faces[g].box, g);
                }
            // what the cut leaves of a face: a part per convex polygon, the first keeping the face's id (a pinch is
            // then parted between polygons, and a polygon left alone is judged on its own)
            for (std::uint32_t g = 0; g < faces.size(); ++g)
            {
                if (!partCut[g] || partPolys[g].size() < 2)
                    continue;
                std::uint32_t const reg = partRegion[g];
                std::vector<std::vector<Place>> list;
                list.swap(partPolys[g]);
                partPolys[g].push_back(list[0]);
                for (std::size_t i = 1; i < list.size(); ++i)
                {
                    std::uint32_t const id = std::uint32_t(partPolys.size());
                    partPolys.emplace_back(1, list[i]);
                    partFace.push_back(g);
                    partRegion.push_back(reg);
                    partCut.push_back(partCut[g]);
                    moreParts[g].push_back(id);
                    members[reg].push_back(id);
                }
            }
            // a region's parts that touch the rest of it at points only now (or not at all): what the cut left alone
            // under params.realArea inside the tile's box goes (PA.31), the rest is a region of its own. Parts are
            // joined as the region was grown (connections) where no cut is involved, else by a shared stretch of
            // edge within the step. Before that, a polygon the cut left thinner than the snap goes with the cover: one
            // narrower than the snap (the weld below folds it), or one with a place of its region within the snap of
            // two of its edges away from its corners (the region's own cut at that place would cut both edges there:
            // a bowtie) and smaller than params.realArea (a larger one is a floor: up to 123 sq yd went by the place
            // test alone on Stormwind and Elwynn). The cut is judged by what it took: one of the two edges borders
            // the cut, an edge inside the face with no polygon of the face across it at the place. A corner the face
            // had and a line the cut split the face along are no such border (an uncut face with the same tip was
            // never judged; an obstacle's side lines run across the whole face: thin wedges of up to 3 sq yd went
            // where nothing stood, PA144a). Of two parts that go for each other's corners (cut points of two lines a
            // few cells apart) only the smaller goes: the holes of both would meet at a corner of a part kept
            // between them, a pinch (PA144a, -9898.02 809.12)
            {
                std::vector<std::uint32_t> touched;
                std::vector<Place> own;
                // the edge a-b of part k borders the cut within the snap of the foot t (0..1) of a place: a stretch
                // of it there has neither its face's edge (`own`: the face's polygon) nor another polygon of the face
                // along it
                std::vector<std::pair<double, double>> spans;
                auto cutBorder = [&](std::uint32_t k, Place const& a, Place const& b, double t)
                {
                    double const dx = double(b.x - a.x);
                    double const dy = double(b.y - a.y);
                    double const len = std::sqrt(dx * dx + dy * dy);
                    double const px = double(a.x) + t * dx;
                    double const py = double(a.y) + t * dy;
                    spans.clear();
                    // an edge c-d along it (within about a degree; the other way round when `turn`) that passes the
                    // foot within two cells covers its stretch of the edge
                    auto along = [&](Place const& c, Place const& d, bool turn)
                    {
                        double const lx = double(d.x - c.x);
                        double const ly = double(d.y - c.y);
                        double const l = std::sqrt(lx * lx + ly * ly);
                        double const dot = dx * lx + dy * ly;
                        if (l <= 0.0 || (turn ? -dot : dot) <= 0.0 || std::abs(dx * ly - dy * lx) > 0.02 * len * l ||
                            std::abs((px - double(c.x)) * ly - (py - double(c.y)) * lx) > 2.0 * l)
                            return;
                        double const sc = (double(c.x - a.x) * dx + double(c.y - a.y) * dy) / len;
                        double const sd = (double(d.x - a.x) * dx + double(d.y - a.y) * dy) / len;
                        spans.push_back({ std::min(sc, sd), std::max(sc, sd) });
                    };
                    for (std::size_t c = 0; c < own.size(); ++c)
                    {
                        along(own[c], own[(c + 1) % own.size()], false);
                        along(own[c], own[(c + 1) % own.size()], true);
                    }
                    std::uint32_t const g = partFace[k];
                    auto across = [&](std::uint32_t q)
                    {
                        if (q != k)
                            for (auto const& poly : partPolys[q])
                                for (std::size_t c = 0; c < poly.size(); ++c)
                                    along(poly[c], poly[(c + 1) % poly.size()], true);
                    };
                    across(g);
                    auto const more = moreParts.find(g);
                    if (more != moreParts.end())
                        for (std::uint32_t q : more->second)
                            across(q);
                    std::sort(spans.begin(), spans.end());
                    double reach = std::max(0.0, t * len - snapL);
                    double const end = std::min(len, t * len + snapL);
                    for (auto const& [s0, s1] : spans)
                        if (s0 <= reach + 1.0)
                            reach = std::max(reach, s1);
                    return reach < end - 1.0;
                };
                auto thinAt = [&](std::uint32_t k, Place const& v)
                {
                    std::vector<Place> const& poly = partPolys[k][0];
                    int edges = 0;
                    bool cut = false;
                    for (std::size_t c = 0; c < poly.size(); ++c)
                    {
                        Place const& a = poly[c];
                        Place const& b = poly[(c + 1) % poly.size()];
                        double const dx = double(b.x - a.x);
                        double const dy = double(b.y - a.y);
                        double const qx = double(v.x - a.x);
                        double const qy = double(v.y - a.y);
                        if (qx * qx + qy * qy <= snapL * snapL)
                            return false;
                        double const len2 = dx * dx + dy * dy;
                        double const t = len2 > 0.0 ? (qx * dx + qy * dy) / len2 : 0.0;
                        if (t <= 0.0 || t >= 1.0 || std::abs(qx * dy - qy * dx) > snapL * std::sqrt(len2))
                            continue;
                        ++edges;
                        cut = cut || cutBorder(k, a, b, t);
                    }
                    return edges >= 2 && cut;
                };
                // the parts gone by the place test: the place, the polygon, the area
                struct Gone
                {
                    std::uint32_t part;
                    std::uint32_t region;
                    Place at;
                    std::vector<Place> poly;
                    double area;
                };
                std::vector<Gone> gonePlaces;
                auto corner = [](std::vector<Place> const& poly, Place const& v)
                {
                    return std::any_of(poly.begin(), poly.end(),
                                       [&](Place const& p) { return p.x == v.x && p.y == v.y; });
                };
                for (std::uint32_t k = 0; k < partPolys.size(); ++k)
                {
                    if (!partCut[k] || partRegion[k] == NONE || partPolys[k].size() != 1)
                        continue;
                    // narrower than the snap across one of its edges
                    bool thin = false;
                    {
                        std::vector<Place> const& poly = partPolys[k][0];
                        for (std::size_t c = 0; c < poly.size() && !thin; ++c)
                        {
                            Place const& a = poly[c];
                            Place const& b = poly[(c + 1) % poly.size()];
                            double const dx = double(b.x - a.x);
                            double const dy = double(b.y - a.y);
                            double const len = std::sqrt(dx * dx + dy * dy);
                            double across = 0.0;
                            for (Place const& v : poly)
                                across = std::max(across, std::abs(dx * double(v.y - a.y) - dy * double(v.x - a.x)));
                            thin = len > 0.0 && across < snapL * len;
                        }
                    }
                    grid.Query(faces[partFace[k]].box, snap, hits);
                    if (thin || polysArea(partPolys[k]) >= params.realArea)
                        hits.clear();
                    own = hits.empty() ? std::vector<Place>() : clipAtBox(partFace[k]);
                    bool byPlace = false;
                    Place at{};
                    for (std::uint32_t o : hits)
                    {
                        std::vector<std::uint32_t> other(1, o);
                        auto const more = moreParts.find(o);
                        if (more != moreParts.end())
                            other.insert(other.end(), more->second.begin(), more->second.end());
                        for (std::uint32_t q : other)
                            if (q != k && partRegion[q] == partRegion[k])
                                for (auto const& poly : partPolys[q])
                                    for (Place const& v : poly)
                                        if (!thin && thinAt(k, v))
                                        {
                                            thin = byPlace = true;
                                            at = v;
                                        }
                    }
                    if (!thin)
                        continue;
                    double const area = std::max(0.0, polysArea(partPolys[k]));
                    if (byPlace)
                    {
                        std::vector<Place> const& poly = partPolys[k][0];
                        auto const pair = std::find_if(
                            gonePlaces.begin(), gonePlaces.end(), [&](Gone const& d)
                            { return d.region == partRegion[k] && corner(poly, d.at) && corner(d.poly, at); });
                        if (pair != gonePlaces.end())
                        {
                            ++stats.coverSliverPairs;
                            if (area > pair->area)
                                continue;
                            --stats.coverSlivers;
                            stats.coverSliverArea -= pair->area;
                            partPolys[pair->part].assign(1, pair->poly);
                            partRegion[pair->part] = pair->region;
                            gonePlaces.erase(pair);
                        }
                        gonePlaces.push_back({ k, partRegion[k], at, poly, area });
                    }
                    touched.push_back(partRegion[k]);
                    ++stats.coverSlivers;
                    stats.coverSliverArea += area;
                    stats.coverSliverMax = std::max(stats.coverSliverMax, area);
                    partPolys[k].clear();
                    partRegion[k] = NONE;
                }
                UnionFind pr(partPolys.size());
                for (auto const& [la, lb] : links)
                    if (!partCut[la] && !partCut[lb] && partRegion[la] != NONE && partRegion[la] == partRegion[lb])
                        pr.Unite(la, lb);
                for (std::uint32_t k = 0; k < partPolys.size(); ++k)
                {
                    if (!partCut[k] || partRegion[k] == NONE || partPolys[k].empty())
                        continue;
                    touched.push_back(partRegion[k]);
                    grid.Query(faces[partFace[k]].box, snap, hits);
                    for (std::uint32_t o : hits)
                    {
                        std::vector<std::uint32_t> other(1, o);
                        auto const more = moreParts.find(o);
                        if (more != moreParts.end())
                            other.insert(other.end(), more->second.begin(), more->second.end());
                        for (std::uint32_t q : other)
                        {
                            if (q == k || partRegion[q] != partRegion[k] || pr.Find(q) == pr.Find(k))
                                continue;
                            bool join = false;
                            for (auto const& pa : partPolys[k])
                                for (auto const& pb : partPolys[q])
                                    join = join || shareStretch(pa, pb, params.step, snapL);
                            if (join)
                                pr.Unite(k, q);
                        }
                    }
                }
                std::sort(touched.begin(), touched.end());
                touched.erase(std::unique(touched.begin(), touched.end()), touched.end());
                for (std::uint32_t r : touched)
                {
                    std::map<std::uint32_t, std::vector<std::uint32_t>> comps;
                    for (std::uint32_t k : members[r])
                        if (!partPolys[k].empty())
                            comps[pr.Find(k)].push_back(k);
                    if (comps.size() < 2)
                        continue;
                    std::map<std::uint32_t, double> areaOf;
                    std::uint32_t mainRoot = NONE;
                    for (auto const& [root, list] : comps)
                    {
                        double& area = areaOf[root];
                        for (std::uint32_t k : list)
                            area += polysArea(partPolys[k]);
                        if (mainRoot == NONE || area > areaOf[mainRoot])
                            mainRoot = root;
                    }
                    for (auto const& [root, list] : comps)
                    {
                        if (root == mainRoot)
                            continue;
                        bool cutOnly = true;
                        bool atBox = false;
                        for (std::uint32_t k : list)
                        {
                            cutOnly = cutOnly && partCut[k];
                            for (auto const& poly : partPolys[k])
                                for (Place const& q : poly)
                                    atBox = atBox || onBox(q);
                        }
                        if (cutOnly && !atBox && areaOf[root] < params.realArea)
                        {
                            for (std::uint32_t k : list)
                            {
                                partPolys[k].clear();
                                partRegion[k] = NONE;
                            }
                            ++stats.coverDropped;
                            stats.coverDroppedArea += areaOf[root];
                            continue;
                        }
                        std::uint32_t const id = std::uint32_t(members.size());
                        regionKind.push_back(regionKind[r]);
                        for (std::uint32_t k : list)
                        {
                            partRegion[k] = id;
                            if (k < faces.size())
                                regionOf[k] = id;
                        }
                        members.push_back(list);
                        ++stats.coverParts;
                    }
                    std::vector<std::uint32_t>& own = members[r];
                    own.erase(
                        std::remove_if(own.begin(), own.end(), [&](std::uint32_t k) { return partRegion[k] != r; }),
                        own.end());
                }
            }
            // places of the faces within the snap seen from above and heights within the step are one place,
            // whatever region they are in (the smallest, one on the box first, at the lowest height; a place on the
            // box stays and gives its height), so borders two regions share have the same points: stage 5 joins
            // polygons by shared points only
            {
                std::vector<Place> all;
                for (auto const& list : partPolys)
                    for (auto const& poly : list)
                        all.insert(all.end(), poly.begin(), poly.end());
                std::sort(all.begin(), all.end());
                all.erase(std::unique(all.begin(), all.end()), all.end());
                UnionFind gw(all.size());
                std::unordered_map<std::uint64_t, std::vector<std::uint32_t>> cells;
                std::int64_t const cs = std::max<std::int64_t>(1, std::int64_t(std::ceil(snapL)));
                for (std::uint32_t k = 0; k < all.size(); ++k)
                    cells[gkey(gdiv(all[k].x, cs), gdiv(all[k].y, cs))].push_back(k);
                for (std::uint32_t k = 0; k < all.size(); ++k)
                    for (int dx = -1; dx <= 1; ++dx)
                        for (int dy = -1; dy <= 1; ++dy)
                        {
                            auto const it = cells.find(gkey(gdiv(all[k].x, cs) + dx, gdiv(all[k].y, cs) + dy));
                            if (it == cells.end())
                                continue;
                            for (std::uint32_t q : it->second)
                            {
                                if (q <= k || std::abs(all[q].z - all[k].z) > stepL)
                                    continue;
                                double const ddx = double(all[q].x - all[k].x);
                                double const ddy = double(all[q].y - all[k].y);
                                if (ddx * ddx + ddy * ddy <= snapL * snapL)
                                    gw.Unite(k, q);
                            }
                        }
                std::vector<std::uint32_t> best(all.size(), NONE);
                std::vector<std::int64_t> low(all.size(), std::numeric_limits<std::int64_t>::max());
                // places on the box of one group at one place seen from above (two regions crossing the box
                // there): one, at the lowest height, which both tiles see alike
                std::map<std::tuple<std::uint32_t, std::int64_t, std::int64_t>, std::int64_t> boxLow;
                for (std::uint32_t k = 0; k < all.size(); ++k)
                {
                    std::uint32_t const root = gw.Find(k);
                    std::uint32_t& b = best[root];
                    if (b == NONE || (onBox(all[k]) && !onBox(all[b])))
                        b = k;
                    low[root] = std::min(low[root], all[k].z);
                    if (onBox(all[k]))
                    {
                        auto const [it, made] = boxLow.try_emplace({ root, all[k].x, all[k].y }, all[k].z);
                        it->second = made ? it->second : std::min(it->second, all[k].z);
                    }
                }
                for (auto& list : partPolys)
                    for (auto& poly : list)
                        for (Place& q : poly)
                        {
                            if (onBox(q))
                            {
                                std::uint32_t const k =
                                    std::uint32_t(std::lower_bound(all.begin(), all.end(), q) - all.begin());
                                std::int64_t const z = boxLow[{ gw.Find(k), q.x, q.y }];
                                if (z != q.z)
                                {
                                    q.z = z;
                                    ++stats.borderWelds;
                                }
                                continue;
                            }
                            std::uint32_t const k =
                                std::uint32_t(std::lower_bound(all.begin(), all.end(), q) - all.begin());
                            Place const& w = all[best[gw.Find(k)]];
                            std::int64_t const z = onBox(w) ? w.z : low[gw.Find(k)];
                            if (w.x == q.x && w.y == q.y && z == q.z)
                                continue;
                            q.x = w.x;
                            q.y = w.y;
                            q.z = z;
                            ++stats.borderWelds;
                        }
            }
            // and by place, for the regions' edges to be cut at other regions' places
            struct ForeignPlace
            {
                Place at;
                std::uint32_t part = 0;
            };
            std::vector<ForeignPlace> foreign;
            for (std::uint32_t g = 0; g < partPolys.size(); ++g)
                for (auto const& poly : partPolys[g])
                    for (Place const& q : poly)
                        foreign.push_back({ q, g });
            std::sort(foreign.begin(), foreign.end(), [](ForeignPlace const& a, ForeignPlace const& b)
                      { return std::tie(a.at, a.part) < std::tie(b.at, b.part); });
            foreign.erase(std::unique(foreign.begin(), foreign.end(), [](ForeignPlace const& a, ForeignPlace const& b)
                                      { return a.at == b.at && a.part == b.part; }),
                          foreign.end());
            std::unordered_map<std::uint64_t, std::vector<std::uint32_t>> foreignCells;
            for (std::uint32_t k = 0; k < foreign.size(); ++k)
                foreignCells[gkey(gdiv(foreign[k].at.x, 60), gdiv(foreign[k].at.y, 60))].push_back(k);
            for (std::uint32_t r = 0; r < members.size(); ++r)
                for (int round = 0; round < 9; ++round)
                {
                    std::size_t const firstLoop = loops.size();
                    std::uint64_t const slitsBefore = stats.slits;
                    double const slitAreaBefore = stats.slitArea;
                    std::uint64_t const tracedBefore = stats.pointsTraced;
                    std::uint64_t const unionBefore[4] = { stats.unionSplits, stats.unionInside, stats.unionLeft,
                                                           stats.borderUnbalanced };
                    std::size_t const traceBefore = stats.traceList.size();
                    // the faces' polygons, as made before the regions
                    std::vector<std::vector<Place>> polys;
                    for (std::uint32_t k : members[r])
                        polys.insert(polys.end(), partPolys[k].begin(), partPolys[k].end());
                    std::map<std::pair<std::int64_t, std::int64_t>, std::uint32_t> foreignId;

                    // the region's places, welded within the snap seen from above at the
                    // lowest height
                    std::vector<Place> places;
                    for (auto const& poly : polys)
                        places.insert(places.end(), poly.begin(), poly.end());
                    std::sort(places.begin(), places.end());
                    places.erase(std::unique(places.begin(), places.end()), places.end());
                    std::uint32_t const np = std::uint32_t(places.size());
                    UnionFind pw(np);
                    {
                        std::unordered_map<std::uint64_t, std::vector<std::uint32_t>> cells;
                        auto key = [](std::int64_t ix, std::int64_t iy)
                        { return (std::uint64_t(ix + (1ll << 31)) << 32) | std::uint64_t(iy + (1ll << 31)); };
                        std::int64_t const cs = std::max<std::int64_t>(1, std::int64_t(std::ceil(snapL)));
                        for (std::uint32_t k = 0; k < np; ++k)
                            cells[key(places[k].x / cs, places[k].y / cs)].push_back(k);
                        for (std::uint32_t k = 0; k < np; ++k)
                            for (int dx = -1; dx <= 1; ++dx)
                                for (int dy = -1; dy <= 1; ++dy)
                                {
                                    auto const it = cells.find(key(places[k].x / cs + dx, places[k].y / cs + dy));
                                    if (it == cells.end())
                                        continue;
                                    for (std::uint32_t q : it->second)
                                    {
                                        if (q <= k)
                                            continue;
                                        double const ddx = double(places[q].x - places[k].x);
                                        double const ddy = double(places[q].y - places[k].y);
                                        if (ddx * ddx + ddy * ddy <= snapL * snapL)
                                            pw.Unite(k, q);
                                    }
                                }
                    }
                    // a cluster's place: on the box first, then the smallest; its height the
                    // lowest, but a place on the box keeps its own (the weld above gave it, alike
                    // in both tiles and in every region that has the place)
                    std::vector<std::uint32_t> rep(np);
                    std::vector<Place> wp;
                    {
                        std::map<std::uint32_t, std::vector<std::uint32_t>> clusters;
                        for (std::uint32_t k = 0; k < np; ++k)
                            clusters[pw.Find(k)].push_back(k);
                        for (auto const& [root, list] : clusters)
                        {
                            std::uint32_t best = list[0];
                            std::int64_t zlow = places[list[0]].z;
                            for (std::uint32_t k : list)
                            {
                                zlow = std::min(zlow, places[k].z);
                                if (onBox(places[k]) && !onBox(places[best]))
                                    best = k;
                            }
                            Place w = places[best];
                            w.z = onBox(w) ? w.z : zlow;
                            for (std::uint32_t k : list)
                                rep[k] = std::uint32_t(wp.size());
                            wp.push_back(w);
                        }
                    }
                    auto placeId = [&](Place const& q)
                    { return rep[std::uint32_t(std::lower_bound(places.begin(), places.end(), q) - places.begin())]; };
                    // edges cut at the places within the snap of them
                    std::uint32_t const nw = std::uint32_t(wp.size());
                    std::unordered_map<std::uint64_t, std::vector<std::uint32_t>> wcells;
                    std::int64_t const wcs = 60;
                    auto wkey = [](std::int64_t ix, std::int64_t iy)
                    { return (std::uint64_t(ix + (1ll << 31)) << 32) | std::uint64_t(iy + (1ll << 31)); };
                    auto fdiv = [](std::int64_t a, std::int64_t b) { return a >= 0 ? a / b : -((-a + b - 1) / b); };
                    for (std::uint32_t k = 0; k < nw; ++k)
                        wcells[wkey(fdiv(wp[k].x, wcs), fdiv(wp[k].y, wcs))].push_back(k);
                    std::vector<std::pair<std::uint32_t, std::uint32_t>> directed;
                    std::vector<std::pair<double, std::uint32_t>> cuts;
                    std::vector<std::pair<double, std::uint32_t>> fcuts;
                    // an edge along the tile's box is cut at places on the box only: a place within the snap inside
                    // would take it off the line in this tile alone (the neighbour's box clips that place away), and
                    // the floor there would end at an open border, with the margin, where the neighbour's goes on
                    auto offBoxLine = [&](Place const& A, Place const& B, Place const& Q)
                    {
                        for (int line = 0; line < 4; ++line)
                        {
                            bool const alongX = line == 0 || line == 2; // the line x = const
                            std::int64_t const v = boxL[line];
                            if ((alongX ? A.x : A.y) == v && (alongX ? B.x : B.y) == v)
                                return (alongX ? Q.x : Q.y) != v;
                        }
                        return false;
                    };
                    // places of other regions on a piece of edge the region's own places leave, heights within the
                    // step: the piece is cut there too, so a border two regions share has the same points on both
                    // sides; judged on the piece, so the two faces of an inner edge cut it alike (judged on each
                    // face's whole edge, a height at the step's limit cut one side only)
                    auto foreignCut = [&](std::uint32_t a, std::uint32_t b)
                    {
                        Place const A = wp[a];
                        Place const B = wp[b];
                        double const dx = double(B.x - A.x);
                        double const dy = double(B.y - A.y);
                        double const len2 = dx * dx + dy * dy;
                        std::int64_t const cx0 = fdiv(std::min(A.x, B.x) - std::int64_t(snapL) - 1, wcs);
                        std::int64_t const cx1 = fdiv(std::max(A.x, B.x) + std::int64_t(snapL) + 1, wcs);
                        std::int64_t const cy0 = fdiv(std::min(A.y, B.y) - std::int64_t(snapL) - 1, wcs);
                        std::int64_t const cy1 = fdiv(std::max(A.y, B.y) + std::int64_t(snapL) + 1, wcs);
                        fcuts.clear();
                        for (std::int64_t ix = cx0; ix <= cx1; ++ix)
                            for (std::int64_t iy = cy0; iy <= cy1; ++iy)
                            {
                                auto const it = foreignCells.find(wkey(ix, iy));
                                if (it == foreignCells.end())
                                    continue;
                                for (std::uint32_t q : it->second)
                                {
                                    ForeignPlace const& c = foreign[q];
                                    std::uint32_t const cr = partRegion[c.part];
                                    if (cr == r || cr == NONE)
                                        continue;
                                    double const qx = double(c.at.x - A.x);
                                    double const qy = double(c.at.y - A.y);
                                    double const t = (qx * dx + qy * dy) / len2;
                                    if (t <= 0.0 || t >= 1.0 || std::abs(qx * dy - qy * dx) / std::sqrt(len2) > snapL ||
                                        std::abs(double(c.at.z) - (double(A.z) + t * double(B.z - A.z))) >
                                            double(stepL) ||
                                        offBoxLine(A, B, c.at))
                                        continue;
                                    // not where the region has a place
                                    bool own = false;
                                    for (int ddx = -1; ddx <= 1 && !own; ++ddx)
                                        for (int ddy = -1; ddy <= 1 && !own; ++ddy)
                                        {
                                            auto const wt =
                                                wcells.find(wkey(fdiv(c.at.x, wcs) + ddx, fdiv(c.at.y, wcs) + ddy));
                                            if (wt == wcells.end())
                                                continue;
                                            for (std::uint32_t k : wt->second)
                                            {
                                                double const ex = double(wp[k].x - c.at.x);
                                                double const ey = double(wp[k].y - c.at.y);
                                                own = own || ex * ex + ey * ey <= snapL * snapL;
                                            }
                                        }
                                    if (own)
                                        continue;
                                    auto const [ft, made] =
                                        foreignId.try_emplace({ c.at.x, c.at.y }, std::uint32_t(wp.size()));
                                    if (made)
                                    {
                                        // the other region's place itself, height and all: one point on both
                                        // sides
                                        wp.push_back(c.at);
                                        ++stats.borderCuts;
                                    }
                                    fcuts.push_back({ t, ft->second });
                                }
                            }
                        std::sort(fcuts.begin(), fcuts.end());
                        std::uint32_t from = a;
                        for (std::size_t c = 0; c <= fcuts.size(); ++c)
                        {
                            std::uint32_t const to = c < fcuts.size() ? fcuts[c].second : b;
                            if (to != from)
                                directed.push_back({ from, to });
                            from = to;
                        }
                    };
                    for (auto const& poly : polys)
                    {
                        std::vector<std::uint32_t> ids;
                        for (Place const& q : poly)
                        {
                            std::uint32_t const w = placeId(q);
                            if (ids.empty() || ids.back() != w)
                                ids.push_back(w);
                        }
                        while (ids.size() > 1 && ids.front() == ids.back())
                            ids.pop_back();
                        if (ids.size() < 3)
                            continue;
                        for (std::size_t k = 0; k < ids.size(); ++k)
                        {
                            std::uint32_t const a = ids[k];
                            std::uint32_t const b = ids[(k + 1) % ids.size()];
                            Place const A = wp[a];
                            Place const B = wp[b];
                            double const dx = double(B.x - A.x);
                            double const dy = double(B.y - A.y);
                            double const len2 = dx * dx + dy * dy;
                            cuts.clear();
                            std::int64_t const cx0 = fdiv(std::min(A.x, B.x) - std::int64_t(snapL) - 1, wcs);
                            std::int64_t const cx1 = fdiv(std::max(A.x, B.x) + std::int64_t(snapL) + 1, wcs);
                            std::int64_t const cy0 = fdiv(std::min(A.y, B.y) - std::int64_t(snapL) - 1, wcs);
                            std::int64_t const cy1 = fdiv(std::max(A.y, B.y) + std::int64_t(snapL) + 1, wcs);
                            for (std::int64_t ix = cx0; ix <= cx1; ++ix)
                                for (std::int64_t iy = cy0; iy <= cy1; ++iy)
                                {
                                    auto const it = wcells.find(wkey(ix, iy));
                                    if (it == wcells.end())
                                        continue;
                                    for (std::uint32_t q : it->second)
                                    {
                                        if (q == a || q == b)
                                            continue;
                                        double const qx = double(wp[q].x - A.x);
                                        double const qy = double(wp[q].y - A.y);
                                        double const t = (qx * dx + qy * dy) / len2;
                                        if (t <= 0.0 || t >= 1.0)
                                            continue;
                                        double const dist = std::abs(qx * dy - qy * dx) / std::sqrt(len2);
                                        if (dist <= snapL && !offBoxLine(A, B, wp[q]))
                                            cuts.push_back({ t, q });
                                    }
                                }
                            std::sort(cuts.begin(), cuts.end());
                            std::uint32_t from = a;
                            for (std::size_t c = 0; c <= cuts.size(); ++c)
                            {
                                std::uint32_t const to = c < cuts.size() ? cuts[c].second : b;
                                if (to != from)
                                    foreignCut(from, to);
                                from = to;
                            }
                        }
                    }
                    // edges in opposite directions cancel
                    std::sort(directed.begin(), directed.end());
                    std::vector<std::pair<std::uint32_t, std::uint32_t>> cand;
                    std::vector<std::int64_t> candNet;
                    for (std::size_t s = 0; s < directed.size();)
                    {
                        std::size_t e = s;
                        while (e < directed.size() && directed[e] == directed[s])
                            ++e;
                        std::pair<std::uint32_t, std::uint32_t> const rev = { directed[s].second, directed[s].first };
                        auto const range = std::equal_range(directed.begin(), directed.end(), rev);
                        std::int64_t const net = std::int64_t(e - s) - std::int64_t(range.second - range.first);
                        if (net > 0)
                        {
                            cand.push_back(directed[s]);
                            candNet.push_back(net);
                        }
                        s = e;
                    }
                    // faces of a region may lie over each other a little seen from above (an overlap under
                    // `overlap`, faces touching within the step, corners moved at a passage): the edges left are
                    // cut where two cross or a place of one lies on the other, and a piece of edge is a border only
                    // where the region's faces leave its right side empty
                    std::vector<std::pair<std::uint32_t, std::uint32_t>> border;
                    {
                        auto orient = [&](std::uint32_t a, std::uint32_t b, std::uint32_t c)
                        {
                            std::int64_t const v =
                                (wp[b].x - wp[a].x) * (wp[c].y - wp[a].y) - (wp[b].y - wp[a].y) * (wp[c].x - wp[a].x);
                            return v > 0 ? 1 : v < 0 ? -1 : 0;
                        };
                        // the place c lies on the edge a-b between its ends
                        auto inside = [&](std::uint32_t c, std::uint32_t a, std::uint32_t b)
                        {
                            if (c == a || c == b || orient(a, b, c) != 0)
                                return false;
                            std::int64_t const dx = wp[b].x - wp[a].x;
                            std::int64_t const dy = wp[b].y - wp[a].y;
                            std::int64_t const dot = (wp[c].x - wp[a].x) * dx + (wp[c].y - wp[a].y) * dy;
                            return dot > 0 && dot < dx * dx + dy * dy;
                        };
                        std::unordered_map<std::uint64_t, std::uint32_t> placeAt;
                        for (std::uint32_t k = 0; k < wp.size(); ++k)
                            placeAt.emplace(wkey(wp[k].x, wp[k].y), k);
                        std::vector<std::array<std::int64_t, 5>> found; // x, y, z, the two edges
                        for (int pass = 0; pass < 5; ++pass)
                        {
                            std::unordered_map<std::uint64_t, std::vector<std::uint32_t>> segCells;
                            for (std::uint32_t s = 0; s < cand.size(); ++s)
                            {
                                Place const& A = wp[cand[s].first];
                                Place const& B = wp[cand[s].second];
                                for (std::int64_t ix = fdiv(std::min(A.x, B.x), wcs);
                                     ix <= fdiv(std::max(A.x, B.x), wcs); ++ix)
                                    for (std::int64_t iy = fdiv(std::min(A.y, B.y), wcs);
                                         iy <= fdiv(std::max(A.y, B.y), wcs); ++iy)
                                        segCells[wkey(ix, iy)].push_back(s);
                            }
                            found.clear();
                            for (auto const& [cell, list] : segCells)
                                for (std::size_t i = 0; i < list.size(); ++i)
                                    for (std::size_t k = i + 1; k < list.size(); ++k)
                                    {
                                        std::uint32_t const s = std::min(list[i], list[k]);
                                        std::uint32_t const t = std::max(list[i], list[k]);
                                        std::uint32_t const a = cand[s].first;
                                        std::uint32_t const b = cand[s].second;
                                        std::uint32_t const c = cand[t].first;
                                        std::uint32_t const d = cand[t].second;
                                        // a place of one edge on the other (a touch, or two edges along each
                                        // other): the other is cut there. A crossing rounded to the lattice can
                                        // land on a third edge; left whole, the edge's two stretches beside the
                                        // place were judged as one, and the border had more edges into a place
                                        // than out of it: the walk could not close the region's loop (PA144a,
                                        // 0004831 at -8662.22 393.87: a street region lost)
                                        for (std::uint32_t const p : { a, b, c, d })
                                            if (inside(p, a, b) || inside(p, c, d))
                                                found.push_back(
                                                    { wp[p].x, wp[p].y, wp[p].z, std::int64_t(s), std::int64_t(t) });
                                        if (a == c || a == d || b == c || b == d)
                                            continue;
                                        if (orient(a, b, c) * orient(a, b, d) >= 0 ||
                                            orient(c, d, a) * orient(c, d, b) >= 0)
                                            continue;
                                        double const d1x = double(wp[b].x - wp[a].x);
                                        double const d1y = double(wp[b].y - wp[a].y);
                                        double const d2x = double(wp[d].x - wp[c].x);
                                        double const d2y = double(wp[d].y - wp[c].y);
                                        double const den = d1x * d2y - d1y * d2x;
                                        double const ex = double(wp[c].x - wp[a].x);
                                        double const ey = double(wp[c].y - wp[a].y);
                                        double const u = (ex * d2y - ey * d2x) / den;
                                        double const v = (ex * d1y - ey * d1x) / den;
                                        double const za = double(wp[a].z) + u * double(wp[b].z - wp[a].z);
                                        double const zc = double(wp[c].z) + v * double(wp[d].z - wp[c].z);
                                        found.push_back({ std::llround(double(wp[a].x) + u * d1x),
                                                          std::llround(double(wp[a].y) + u * d1y),
                                                          std::llround(std::min(za, zc)), std::int64_t(s),
                                                          std::int64_t(t) });
                                    }
                            std::sort(found.begin(), found.end());
                            found.erase(std::unique(found.begin(), found.end()), found.end());
                            if (found.empty())
                                break;
                            if (pass >= 4)
                            {
                                stats.unionLeft += found.size();
                                break;
                            }
                            // sorted: a new place takes the lowest height found there
                            std::vector<std::vector<std::pair<double, std::uint32_t>>> segCuts(cand.size());
                            for (auto const& f : found)
                            {
                                auto const [it, made] = placeAt.try_emplace(wkey(f[0], f[1]), std::uint32_t(wp.size()));
                                if (made)
                                {
                                    Place q;
                                    q.x = f[0];
                                    q.y = f[1];
                                    q.z = f[2];
                                    wp.push_back(q);
                                    ++stats.unionSplits;
                                }
                                std::uint32_t const q = it->second;
                                for (std::int64_t w : { f[3], f[4] })
                                {
                                    std::uint32_t const a = cand[std::size_t(w)].first;
                                    std::uint32_t const b = cand[std::size_t(w)].second;
                                    if (q == a || q == b)
                                        continue;
                                    double const dx = double(wp[b].x - wp[a].x);
                                    double const dy = double(wp[b].y - wp[a].y);
                                    double const t = (double(wp[q].x - wp[a].x) * dx + double(wp[q].y - wp[a].y) * dy) /
                                                     (dx * dx + dy * dy);
                                    segCuts[std::size_t(w)].push_back({ t, q });
                                }
                            }
                            std::vector<std::pair<std::uint32_t, std::uint32_t>> next;
                            std::vector<std::int64_t> nextNet;
                            for (std::size_t s = 0; s < cand.size(); ++s)
                            {
                                auto& cs = segCuts[s];
                                std::sort(cs.begin(), cs.end());
                                cs.erase(std::unique(cs.begin(), cs.end()), cs.end());
                                std::uint32_t from = cand[s].first;
                                for (std::size_t c = 0; c <= cs.size(); ++c)
                                {
                                    std::uint32_t const to = c < cs.size() ? cs[c].second : cand[s].second;
                                    if (to != from)
                                    {
                                        next.push_back({ from, to });
                                        nextNet.push_back(candNet[s]);
                                    }
                                    from = to;
                                }
                            }
                            cand.swap(next);
                            candNet.swap(nextNet);
                        }
                        // pieces of edge made twice, or both ways, by the cuts
                        {
                            std::map<std::pair<std::uint32_t, std::uint32_t>, std::int64_t> nets;
                            for (std::size_t s = 0; s < cand.size(); ++s)
                                nets[cand[s]] += candNet[s];
                            cand.clear();
                            candNet.clear();
                            for (auto const& [edge, n] : nets)
                            {
                                auto const rev = nets.find({ edge.second, edge.first });
                                std::int64_t const net = n - (rev == nets.end() ? 0 : rev->second);
                                if (net > 0)
                                {
                                    cand.push_back(edge);
                                    candNet.push_back(net);
                                }
                            }
                        }
                        // the winding number of the edges left (the faces' sum, cut as the edges are cut) by a ray to
                        // +x from each edge's middle, exact in doubled half cells and half open in y: it is the number
                        // just right of an edge that runs up or towards -x, else just left of it
                        std::int64_t const rowSize = 2 * wcs;
                        std::unordered_map<std::int64_t, std::vector<std::uint32_t>> rows;
                        for (std::uint32_t s = 0; s < cand.size(); ++s)
                        {
                            std::int64_t const y0 = 2 * std::min(wp[cand[s].first].y, wp[cand[s].second].y);
                            std::int64_t const y1 = 2 * std::max(wp[cand[s].first].y, wp[cand[s].second].y);
                            for (std::int64_t iy = fdiv(y0, rowSize); iy <= fdiv(y1, rowSize); ++iy)
                                rows[iy].push_back(s);
                        }
                        for (std::size_t s = 0; s < cand.size(); ++s)
                        {
                            Place const& A = wp[cand[s].first];
                            Place const& B = wp[cand[s].second];
                            std::int64_t const mx = A.x + B.x;
                            std::int64_t const my = A.y + B.y;
                            std::int64_t count = 0;
                            for (std::uint32_t t : rows.at(fdiv(my, rowSize)))
                            {
                                std::int64_t const ax = 2 * wp[cand[t].first].x;
                                std::int64_t const ay = 2 * wp[cand[t].first].y;
                                std::int64_t const bx = 2 * wp[cand[t].second].x;
                                std::int64_t const by = 2 * wp[cand[t].second].y;
                                std::int64_t const left = (bx - ax) * (my - ay) - (by - ay) * (mx - ax);
                                if (ay <= my && by > my && left > 0)
                                    count += candNet[t];
                                else if (by <= my && ay > my && left < 0)
                                    count -= candNet[t];
                            }
                            bool const countsRight = B.y > A.y || (B.y == A.y && B.x < A.x);
                            std::int64_t const right = countsRight ? count : count - candNet[s];
                            if (right <= 0 && right + candNet[s] >= 1)
                                border.push_back(cand[s]);
                            else
                                ++stats.unionInside;
                        }
                        std::sort(border.begin(), border.end());
                        // the border kept: as many edges into each place as out of it
                        std::map<std::uint32_t, std::int64_t> degree;
                        for (auto const& [a, b] : border)
                        {
                            ++degree[a];
                            --degree[b];
                        }
                        std::uint64_t unbalanced = 0;
                        std::uint32_t firstAt = 0;
                        for (auto const& [k, d] : degree)
                            if (d != 0)
                                firstAt = unbalanced++ == 0 ? k : firstAt;
                        if (unbalanced)
                        {
                            stats.borderUnbalanced += unbalanced;
                            char text[160];
                            std::snprintf(text, sizeof(text), "unbalanced border: %llu places, the first at %.3f %.3f",
                                          (unsigned long long)unbalanced, double(wp[firstAt].x) * h,
                                          double(wp[firstAt].y) * h);
                            keepTrace(text);
                        }
                    }
                    // traced with the region on the left, the next edge the first clockwise
                    std::vector<std::uint32_t> outStart(wp.size() + 1, 0);
                    for (auto const& [a, b] : border)
                        ++outStart[a + 1];
                    for (std::size_t k = 1; k < outStart.size(); ++k)
                        outStart[k] += outStart[k - 1];
                    std::vector<std::uint8_t> used(border.size(), 0);
                    for (std::size_t s0 = 0; s0 < border.size(); ++s0)
                    {
                        if (used[s0])
                            continue;
                        used[s0] = 1;
                        Loop loop;
                        loop.region = r;
                        loop.kind = regionKind[r];
                        std::uint32_t const first = border[s0].first;
                        std::uint32_t prev = first;
                        std::uint32_t v = border[s0].second;
                        loop.pts.push_back({ wp[first], onBox(wp[first]) });
                        bool closed = true;
                        while (v != first)
                        {
                            loop.pts.push_back({ wp[v], onBox(wp[v]) });
                            double const ain = std::atan2(double(wp[prev].y - wp[v].y), double(wp[prev].x - wp[v].x));
                            std::size_t best = border.size();
                            double bestTurn = 1e300;
                            for (std::uint32_t k = outStart[v]; k < outStart[v + 1]; ++k)
                            {
                                if (used[k])
                                    continue;
                                std::uint32_t const w = border[k].second;
                                double turn = ain - std::atan2(double(wp[w].y - wp[v].y), double(wp[w].x - wp[v].x));
                                while (turn <= 0.0)
                                    turn += 2.0 * PI;
                                while (turn > 2.0 * PI)
                                    turn -= 2.0 * PI;
                                if (turn < bestTurn)
                                {
                                    bestTurn = turn;
                                    best = k;
                                }
                            }
                            if (best == border.size())
                            {
                                closed = false;
                                break;
                            }
                            used[best] = 1;
                            prev = v;
                            v = border[best].second;
                        }
                        if (!closed)
                        {
                            // a border the walk cannot close: counted with the area it would hold
                            std::int64_t open2 = 0;
                            for (std::size_t k = 0; k < loop.pts.size(); ++k)
                            {
                                Place const& a = loop.pts[k].at;
                                Place const& b = loop.pts[(k + 1) % loop.pts.size()].at;
                                open2 += (a.x - ox) * (b.y - oy) - (b.x - ox) * (a.y - oy);
                            }
                            ++stats.slits;
                            stats.slitArea += double(std::abs(open2)) * 0.5 * h * h;
                            continue;
                        }
                        std::int64_t a2 = 0;
                        for (std::size_t k = 0; k < loop.pts.size(); ++k)
                        {
                            Place const& a = loop.pts[k].at;
                            Place const& b = loop.pts[(k + 1) % loop.pts.size()].at;
                            a2 += (a.x - ox) * (b.y - oy) - (b.x - ox) * (a.y - oy);
                        }
                        if (a2 == 0 || loop.pts.size() < 3)
                        {
                            ++stats.slits;
                            continue;
                        }
                        loop.area2 = a2;
                        stats.pointsTraced += loop.pts.size();
                        loops.push_back(std::move(loop));
                    }
                    // holes into the smallest outer loop of the region round them; pinches parted
                    assignHoles(firstLoop);
                    if (round >= 8)
                    {
                        stats.pinchRoundsOut += splitPinches(r, firstLoop, false) ? 1 : 0;
                        stats.pinchesOneWedge += oneWedge;
                        for (std::string const& text : oneWedgeAt)
                            keepTrace(text);
                        break;
                    }
                    if (!splitPinches(r, firstLoop, true))
                    {
                        stats.pinchesOneWedge += oneWedge;
                        for (std::string const& text : oneWedgeAt)
                            keepTrace(text);
                        break;
                    }
                    loops.resize(firstLoop);
                    stats.slits = slitsBefore;
                    stats.slitArea = slitAreaBefore;
                    stats.pointsTraced = tracedBefore;
                    stats.unionSplits = unionBefore[0];
                    stats.unionInside = unionBefore[1];
                    stats.unionLeft = unionBefore[2];
                    stats.borderUnbalanced = unionBefore[3];
                    stats.traceList.resize(traceBefore);
                }
            stats.regions = members.size();
            std::vector<double> probeArea(faces.size(), -1.0);
            for (std::uint32_t k = 0; k < partPolys.size(); ++k)
            {
                std::uint32_t const g = partFace[k];
                faceCut[g] = partCut[g] ? 1 : 0;
                if (partRegion[k] == NONE)
                    continue;
                std::vector<std::vector<Place>> whole;
                if (!partCut[g])
                    whole.push_back(clipAtBox(g));
                std::vector<std::vector<Place>> const& polys = partCut[g] ? partPolys[k] : whole;
                if (polys.empty() || polys[0].empty())
                    continue;
                double const area = std::abs(polysArea(polys));
                if (area <= probeArea[g])
                    continue;
                probeArea[g] = area;
                std::vector<Place> const& poly = polys[0];
                double sx = 0.0;
                double sy = 0.0;
                for (Place const& v : poly)
                {
                    sx += double(v.x);
                    sy += double(v.y);
                }
                probeAt[g] = { std::llround(sx * 2.0 / double(poly.size())),
                               std::llround(sy * 2.0 / double(poly.size())) };
                probeRegion[g] = partRegion[k];
            }
        }
        for (Loop const& l : loops)
            if (l.area2 < 0 && l.outer < 0)
            {
                ++stats.orphanHoles;
                stats.orphanHoleArea += double(-l.area2) * 0.5 * h * h;
            }
        // the traced loops checked as stage 3 would, before straight lines go
        {
            Stage raw;
            std::map<Place, std::uint32_t> rawId;
            auto rid = [&](Place const& p)
            {
                auto const [it, made] = rawId.try_emplace(p, std::uint32_t(raw.points.size() / 3));
                if (made)
                {
                    raw.points.push_back(float(double(p.x) * h));
                    raw.points.push_back(float(double(p.y) * h));
                    raw.points.push_back(float(double(p.z) * ch));
                }
                return it->second;
            };
            std::vector<std::vector<std::size_t>> holesOf(loops.size());
            for (std::size_t k = 0; k < loops.size(); ++k)
                if (loops[k].area2 < 0 && loops[k].outer >= 0)
                    holesOf[std::size_t(loops[k].outer)].push_back(k);
            for (std::size_t li = 0; li < loops.size(); ++li)
            {
                if (loops[li].area2 <= 0)
                    continue;
                MeshStage::Piece piece;
                std::vector<std::size_t> own = { li };
                own.insert(own.end(), holesOf[li].begin(), holesOf[li].end());
                for (std::size_t k : own)
                {
                    std::vector<std::uint32_t> ids;
                    for (LoopPoint const& p : loops[k].pts)
                        ids.push_back(rid(p.at));
                    piece.loops.push_back(ids);
                }
                raw.pieces.push_back(piece);
            }
            Check const traced = checkLoops(raw, h);
            stats.tracedCrossings = traced.crossings;
            stats.tracedOnSegment = traced.onSegment;
            stats.tracedShared = traced.sharedPoints;
            stats.tracedDouble = traced.doublePlaces;
        }

        // what lies across each loop edge
        struct EdgeKey
        {
            std::int64_t ax, ay, bx, by, az, bz;
            std::uint32_t region;
            std::uint32_t loop;
        };
        std::vector<EdgeKey> registry;
        for (std::uint32_t li = 0; li < loops.size(); ++li)
        {
            Loop const& loop = loops[li];
            for (std::size_t k = 0; k < loop.pts.size(); ++k)
            {
                Place const& a = loop.pts[k].at;
                Place const& b = loop.pts[(k + 1) % loop.pts.size()].at;
                registry.push_back({ a.x, a.y, b.x, b.y, a.z, b.z, loop.region, li });
            }
        }
        auto ekey = [](EdgeKey const& e) { return std::tie(e.ax, e.ay, e.bx, e.by); };
        std::sort(registry.begin(), registry.end(), [&](EdgeKey const& a, EdgeKey const& b)
                  { return std::tie(a.ax, a.ay, a.bx, a.by, a.region) < std::tie(b.ax, b.ay, b.bx, b.by, b.region); });
        std::int64_t const stepZ = std::llround(params.step / ch);
        auto across = [&](Loop const& loop, std::size_t k, std::uint32_t& other) -> std::uint8_t
        {
            Place const& a = loop.pts[k].at;
            Place const& b = loop.pts[(k + 1) % loop.pts.size()].at;
            other = NONE;
            if ((a.x == b.x && (a.x == boxL[0] || a.x == boxL[2])) ||
                (a.y == b.y && (a.y == boxL[1] || a.y == boxL[3])))
                return SIDE_TILE;
            EdgeKey const probe = { b.x, b.y, a.x, a.y, 0, 0, 0, 0 };
            auto it = std::lower_bound(registry.begin(), registry.end(), probe,
                                       [&](EdgeKey const& x, EdgeKey const& y) { return ekey(x) < ekey(y); });
            for (; it != registry.end() && ekey(*it) == ekey(probe); ++it)
                if (it->region != loop.region && std::abs(it->az - b.z) <= stepZ && std::abs(it->bz - a.z) <= stepZ)
                {
                    other = it->region;
                    return SIDE_PIECE;
                }
            return SIDE_OPEN;
        };
        // places where three regions meet
        std::map<std::pair<std::int64_t, std::int64_t>, std::vector<std::uint32_t>> regionsAt;
        for (Loop const& loop : loops)
            for (LoopPoint const& p : loop.pts)
            {
                auto& v = regionsAt[{ p.at.x, p.at.y }];
                if (std::find(v.begin(), v.end(), loop.region) == v.end())
                    v.push_back(loop.region);
            }

        // a point on a straight line goes, the same way from either side; along an open border (floorSide 1: the
        // floor left of the chain, -1: right of it) only where the floor does not grow by more than the snap, so
        // that an obstacle's outline is simplified outward (its notches go) and a thin hole never folds
        double const lineHeight = params.lineHeight;
        auto simplify = [&](std::vector<LoopPoint> const& chain, std::vector<std::uint8_t>& keep, double tol,
                            int floorSide, double growTol)
        {
            std::size_t const n = chain.size();
            keep.assign(n, 0);
            keep[0] = 1;
            keep[n - 1] = 1;
            std::vector<std::pair<std::size_t, std::size_t>> stack = { { 0, n - 1 } };
            while (!stack.empty())
            {
                auto const [i, j] = stack.back();
                stack.pop_back();
                if (j <= i + 1)
                    continue;
                Place const& a = chain[i].at;
                Place const& b = chain[j].at;
                double const dx = double(b.x - a.x) * h;
                double const dy = double(b.y - a.y) * h;
                double const len2 = dx * dx + dy * dy;
                double worst = 1.0;
                std::size_t at = 0;
                for (std::size_t k = i + 1; k < j; ++k)
                {
                    Place const& p = chain[k].at;
                    double const px = double(p.x - a.x) * h;
                    double const py = double(p.y - a.y) * h;
                    double t = len2 > 0.0 ? (px * dx + py * dy) / len2 : 0.0;
                    t = std::clamp(t, 0.0, 1.0);
                    double const ex = px - t * dx;
                    double const ey = py - t * dy;
                    double const plan = std::sqrt(ex * ex + ey * ey);
                    double const zline = double(a.z) * ch + t * double(b.z - a.z) * ch;
                    double score = std::max(plan / tol, std::abs(double(p.z) * ch - zline) / lineHeight);
                    if (floorSide != 0 && len2 > 0.0)
                    {
                        double const grow = double(floorSide) * (dx * py - dy * px) / std::sqrt(len2);
                        score = std::max(score, grow / growTol);
                    }
                    if (score > worst)
                    {
                        worst = score;
                        at = k;
                    }
                }
                if (at)
                {
                    keep[at] = 1;
                    stack.push_back({ i, at });
                    stack.push_back({ at, j });
                }
            }
        };
        // a chain is straightened within params.straighten, or params.straightenSteep where it parts steep from
        // plain terrain (part b; part a: within the snap); a piece whose straightened loops fail the check (a hole
        // carried into another hole or out of its outer loop included), or one of whose loops folds, keeps its
        // chains within the snap, a round at a time (a chain is shared, so its neighbour changes alike)
        using ChainKey = std::array<Place, 3>; // first, second and last point, from the smaller end
        std::set<ChainKey> plainChains;
        std::vector<std::vector<LoopPoint>> finalPts(loops.size());
        std::vector<std::vector<std::uint8_t>> finalSides(loops.size());
        std::vector<std::vector<ChainKey>> loopChains(loops.size());
        std::vector<std::int64_t> finalArea2(loops.size(), 0);
        auto straightenLoop = [&](std::size_t li)
        {
            Loop const& loop = loops[li];
            std::size_t const n = loop.pts.size();
            std::vector<std::uint8_t> side(n);
            std::vector<std::uint32_t> other(n);
            for (std::size_t k = 0; k < n; ++k)
                side[k] = across(loop, k, other[k]);
            std::vector<std::uint8_t> fixed(n, 0);
            for (std::size_t k = 0; k < n; ++k)
            {
                std::size_t const pk = (k + n - 1) % n;
                Place const& p = loop.pts[k].at;
                bool const corner = (p.x == boxL[0] || p.x == boxL[2]) && (p.y == boxL[1] || p.y == boxL[3]);
                if (side[k] != side[pk] || other[k] != other[pk] || corner || regionsAt[{ p.x, p.y }].size() >= 3)
                    fixed[k] = 1;
            }
            if (std::find(fixed.begin(), fixed.end(), 1) == fixed.end())
            {
                std::size_t lo = 0;
                for (std::size_t k = 1; k < n; ++k)
                    if (loop.pts[k].at < loop.pts[lo].at)
                        lo = k;
                fixed[lo] = 1;
                double farthest = -1.0;
                std::size_t fk = lo;
                for (std::size_t k = 0; k < n; ++k)
                {
                    double const dx = double(loop.pts[k].at.x - loop.pts[lo].at.x);
                    double const dy = double(loop.pts[k].at.y - loop.pts[lo].at.y);
                    double const dz = double(loop.pts[k].at.z - loop.pts[lo].at.z) * 1e-9;
                    if (dx * dx + dy * dy + dz > farthest)
                    {
                        farthest = dx * dx + dy * dy + dz;
                        fk = k;
                    }
                }
                fixed[fk] = 1;
            }
            std::vector<std::uint8_t> keep(n, 0);
            std::size_t first = 0;
            while (!fixed[first])
                ++first;
            std::vector<LoopPoint> chain;
            std::vector<std::uint8_t> ck;
            loopChains[li].clear();
            for (std::size_t s = 0; s < n;)
            {
                std::size_t const a = (first + s) % n;
                std::size_t len = 1;
                while (!fixed[(a + len) % n])
                    ++len;
                chain.clear();
                for (std::size_t k = 0; k <= len; ++k)
                    chain.push_back(loop.pts[(a + k) % n]);
                bool const flip = chain.back().at < chain.front().at;
                if (flip)
                    std::reverse(chain.begin(), chain.end());
                ChainKey const key = { chain.front().at, chain[1].at, chain.back().at };
                loopChains[li].push_back(key);
                double tol = snap;
                int floorSide = 0;
                if (params.finish && !plainChains.count(key))
                {
                    bool const steepBorder = side[a] == SIDE_PIECE && regionKind[other[a]] != loop.kind &&
                                             (loop.kind == K_STEEP || regionKind[other[a]] == K_STEEP);
                    tol = std::max(snap, steepBorder ? params.straightenSteep : params.straighten);
                    floorSide = side[a] == SIDE_OPEN ? (flip ? -1 : 1) : 0;
                }
                simplify(chain, ck, tol, floorSide, snap);
                if (flip)
                    std::reverse(ck.begin(), ck.end());
                for (std::size_t k = 0; k <= len; ++k)
                    keep[(a + k) % n] = keep[(a + k) % n] || ck[k];
                s += len;
            }
            finalPts[li].clear();
            finalSides[li].clear();
            for (std::size_t k = 0; k < n; ++k)
                if (keep[k])
                {
                    finalPts[li].push_back(loop.pts[k]);
                    finalSides[li].push_back(side[k]);
                }
            // the side of a kept edge is the side of the first original edge it stands
            // for
            if (finalPts[li].size() >= 3)
            {
                std::int64_t a2 = 0;
                auto const& fp = finalPts[li];
                for (std::size_t k = 0; k < fp.size(); ++k)
                {
                    Place const& a = fp[k].at;
                    Place const& b = fp[(k + 1) % fp.size()].at;
                    a2 += (a.x - ox) * (b.y - oy) - (b.x - ox) * (a.y - oy);
                }
                finalArea2[li] = a2;
                if ((a2 > 0) != (loop.area2 > 0) || a2 == 0)
                    finalPts[li].clear();
            }
            else
                finalPts[li].clear();
        };
        for (std::size_t li = 0; li < loops.size(); ++li)
            straightenLoop(li);
        if (params.finish)
        {
            std::vector<std::vector<std::size_t>> ownLoops(loops.size());
            for (std::size_t k = 0; k < loops.size(); ++k)
            {
                if (loops[k].area2 > 0)
                    ownLoops[k].insert(ownLoops[k].begin(), k);
                else if (loops[k].outer >= 0)
                    ownLoops[std::size_t(loops[k].outer)].push_back(k);
            }
            for (int round = 0; round < 32; ++round)
            {
                bool changed = false;
                for (std::size_t li = 0; li < loops.size(); ++li)
                {
                    if (loops[li].area2 <= 0)
                        continue;
                    bool fault = false;
                    Stage one;
                    MeshStage::Piece piece;
                    std::map<Place, std::uint32_t> ids;
                    for (std::size_t k : ownLoops[li])
                    {
                        if (finalPts[k].empty())
                        {
                            fault = true;
                            break;
                        }
                        std::vector<std::uint32_t> loopIds;
                        for (LoopPoint const& p : finalPts[k])
                        {
                            auto const [it, made] = ids.try_emplace(p.at, std::uint32_t(one.points.size() / 3));
                            if (made)
                            {
                                one.points.push_back(float(double(p.at.x) * h));
                                one.points.push_back(float(double(p.at.y) * h));
                                one.points.push_back(float(double(p.at.z) * ch));
                            }
                            loopIds.push_back(it->second);
                        }
                        piece.loops.push_back(loopIds);
                    }
                    if (!fault)
                    {
                        one.pieces.push_back(piece);
                        fault = !checkLoops(one, h).Ok();
                    }
                    if (!fault)
                        continue;
                    for (std::size_t k : ownLoops[li])
                        for (ChainKey const& key : loopChains[k])
                            changed = plainChains.insert(key).second || changed;
                }
                if (!changed)
                    break;
                for (std::size_t li = 0; li < loops.size(); ++li)
                    straightenLoop(li);
            }
            std::set<ChainKey> allChains;
            for (auto const& v : loopChains)
                allChains.insert(v.begin(), v.end());
            for (ChainKey const& key : allChains)
                ++(plainChains.count(key) ? stats.straightKept : stats.straightChains);
        }
        for (std::size_t li = 0; li < loops.size(); ++li)
        {
            if (finalPts[li].empty())
            {
                ++stats.loopsFolded;
                stats.areaFolded += double(std::abs(loops[li].area2)) * 0.5 * h * h;
                continue;
            }
            double const d = double(loops[li].area2 - finalArea2[li]) * 0.5 * h * h;
            (d > 0.0 ? stats.straightLost : stats.straightGained) += std::abs(d);
        }

        // 9. the stage: pieces of an outer loop and its holes; points shared by place
        std::map<Place, std::uint32_t> pointId;
        std::vector<std::uint32_t> pieceUse;
        auto idOf = [&](LoopPoint const& p)
        {
            auto const [it, made] = pointId.try_emplace(p.at, std::uint32_t(st.flags.size()));
            if (made)
            {
                st.points.push_back(float(double(p.at.x) * h));
                st.points.push_back(float(double(p.at.y) * h));
                st.points.push_back(float(double(p.at.z) * ch));
                st.flags.push_back(p.onBox ? MeshStage::POINT_TILE_EDGE : 0);
                pieceUse.push_back(0);
            }
            return it->second;
        };
        std::vector<int> pieceOfLoop(loops.size(), -1);
        for (std::size_t li = 0; li < loops.size(); ++li)
        {
            Loop const& loop = loops[li];
            if (loop.area2 <= 0)
                continue;
            if (finalPts[li].empty())
                continue;
            MeshStage::Piece piece;
            piece.area = AreaOf(loop.kind);
            std::vector<std::vector<std::uint8_t>> sides;
            auto put = [&](std::size_t k)
            {
                // start at the smallest place, so that the order does not hang on the
                // trace
                auto const& fp = finalPts[k];
                std::size_t lo = 0;
                for (std::size_t q = 1; q < fp.size(); ++q)
                    if (fp[q].at < fp[lo].at)
                        lo = q;
                std::vector<std::uint32_t> ids;
                std::vector<std::uint8_t> sd;
                for (std::size_t q = 0; q < fp.size(); ++q)
                {
                    ids.push_back(idOf(fp[(lo + q) % fp.size()]));
                    sd.push_back(finalSides[k][(lo + q) % fp.size()]);
                }
                piece.loops.push_back(ids);
                sides.push_back(sd);
                ++stats.loops;
            };
            put(li);
            for (std::size_t k = 0; k < loops.size(); ++k)
                if (loops[k].area2 < 0 && loops[k].outer == int(li))
                {
                    if (finalPts[k].empty())
                        continue;
                    put(k);
                }
            // two loops of the piece through one point
            std::vector<std::uint32_t> all;
            for (auto const& l : piece.loops)
                all.insert(all.end(), l.begin(), l.end());
            std::sort(all.begin(), all.end());
            for (std::size_t k = 1; k < all.size(); ++k)
                stats.pinches += all[k] == all[k - 1] ? 1 : 0;
            all.erase(std::unique(all.begin(), all.end()), all.end());
            for (std::uint32_t p : all)
                ++pieceUse[p];
            pieceOfLoop[li] = int(st.pieces.size());
            double const area = double(loop.area2) * 0.5 * h * h;
            double holes = 0.0;
            for (std::size_t k = 0; k < loops.size(); ++k)
                if (loops[k].area2 < 0 && loops[k].outer == int(li))
                    holes += double(-loops[k].area2) * 0.5 * h * h;
            (Liquid(loop.kind)      ? stats.areaWater
             : loop.kind == K_STEEP ? stats.areaSteep
                                    : stats.areaGround) += area - holes;
            (Liquid(loop.kind)      ? stats.piecesWater
             : loop.kind == K_STEEP ? stats.piecesSteep
                                    : stats.piecesGround) += 1;
            st.pieces.push_back(piece);
            out.sides.push_back(sides);
        }
        for (std::size_t p = 0; p < pieceUse.size(); ++p)
            if (pieceUse[p] >= 3)
                st.flags[p] |= MeshStage::POINT_JUNCTION;
        stats.pieces = st.pieces.size();
        stats.points = st.flags.size();

        // the join rows whose floors were one piece or shared a border before the margin: the pieces and the
        // floors' probes
        struct JoinRow
        {
            int a;
            int b;
            std::pair<std::int64_t, std::int64_t> pa;
            std::pair<std::int64_t, std::int64_t> pb;
            std::uint32_t fa; // the floors
            std::uint32_t fb;
            double x0; // the riser
            double y0;
            double z0;
            double x1;
            double y1;
        };
        std::vector<JoinRow> joinRows;
        // the piece a face of the box ends in: the outer loop of its part's region round the centre of its
        // largest kept part
        auto pieceOfFace = [&](std::uint32_t g) -> int
        {
            if (g == NONE || probeRegion[g] == NONE)
                return -1;
            for (std::size_t li = 0; li < loops.size(); ++li)
                if (loops[li].area2 > 0 && loops[li].region == probeRegion[g] && pieceOfLoop[li] >= 0 &&
                    InLoop(loops[li].pts, probeAt[g].first, probeAt[g].second))
                    return pieceOfLoop[li];
            return -1;
        };
        {
            std::map<std::uint32_t, std::uint32_t> fileOf;
            for (std::uint32_t fi = 0; fi < files.size(); ++fi)
                fileOf[MeshFaces::terrainOwner(files[fi].faces->tileX, files[fi].faces->tileY)] = fi;
            auto faceOf = [&](std::uint32_t owner, std::uint32_t at)
            {
                auto const it = fileOf.find(owner);
                if (it == fileOf.end() || at >= faceAt[it->second].size() || faceAt[it->second][at] == NONE)
                    return NONE;
                return kept(faceAt[it->second][at]);
            };
            // the piece each loop edge shares a border with (point for point, heights within the step), and the
            // loop edges by place
            auto pieceAt = [&](std::uint32_t li) -> int
            {
                int const o = loops[li].area2 > 0 ? int(li) : loops[li].outer;
                return o >= 0 ? pieceOfLoop[std::size_t(o)] : -1;
            };
            std::vector<int> sharedWith(registry.size(), -1);
            std::set<std::pair<int, int>> sharedPairs;
            Grid edgeGrid;
            edgeGrid.Init(boxY[0] - 1.0, boxY[1] - 1.0, boxY[2] + 1.0, boxY[3] + 1.0, 2.0);
            for (std::uint32_t e = 0; e < registry.size(); ++e)
            {
                EdgeKey const& k = registry[e];
                double const eb[4] = { double(std::min(k.ax, k.bx)) * h, double(std::min(k.ay, k.by)) * h,
                                       double(std::max(k.ax, k.bx)) * h, double(std::max(k.ay, k.by)) * h };
                edgeGrid.Add(eb, e);
                int const p = pieceAt(k.loop);
                if (p < 0)
                    continue;
                EdgeKey const probe = { k.bx, k.by, k.ax, k.ay, 0, 0, 0, 0 };
                auto it = std::lower_bound(registry.begin(), registry.end(), probe,
                                           [&](EdgeKey const& x, EdgeKey const& y) { return ekey(x) < ekey(y); });
                for (; it != registry.end() && ekey(*it) == ekey(probe); ++it)
                {
                    int const q = pieceAt(it->loop);
                    if (it->region != k.region && q >= 0 && q != p && std::abs(it->az - k.bz) <= stepZ &&
                        std::abs(it->bz - k.az) <= stepZ)
                    {
                        sharedWith[e] = q;
                        sharedPairs.insert({ std::min(p, q), std::max(p, q) });
                        break;
                    }
                }
            }
            auto segPoint = [](double ax, double ay, double bx, double by, double px, double py)
            {
                double const dx = bx - ax;
                double const dy = by - ay;
                double const len2 = dx * dx + dy * dy;
                double const t = len2 > 0.0 ? std::clamp(((px - ax) * dx + (py - ay) * dy) / len2, 0.0, 1.0) : 0.0;
                return std::sqrt((px - ax - t * dx) * (px - ax - t * dx) + (py - ay - t * dy) * (py - ay - t * dy));
            };
            double const snapL = snap / h;
            std::vector<std::uint32_t> nearRow;
            std::vector<std::uint32_t> edgesA;
            std::vector<std::uint32_t> edgesB;
            // per row whose two floors end in pieces: riser, pieces, verdict (0 one piece, 1 a border shared at the
            // row, 2 elsewhere, 3 touch, 4 overlap, 5 gap), the floors' overlap seen from above (negative: apart)
            struct RowSeen
            {
                std::uint32_t riser;
                int a;
                int b;
                int verdict;
                double depth;
                double x;
                double y;
                double z;
                std::pair<std::int64_t, std::int64_t> pa = { 0, 0 }; // the probes of the floors in a and b
                std::pair<std::int64_t, std::int64_t> pb = { 0, 0 };
                std::uint32_t fa = 0; // the floors in a and b
                std::uint32_t fb = 0;
                double x1 = 0.0; // the riser's other end
                double y1 = 0.0;
            };
            std::vector<RowSeen> seen;
            for (MeshClasses::Join const& j : files[ownFile].classes->joins)
            {
                std::uint32_t const lo = faceOf(j.lowerOwner, j.lowerFace);
                std::uint32_t const up = faceOf(j.upperOwner, j.upperFace);
                if (lo == NONE || up == NONE)
                {
                    ++stats.rowsFloorOther;
                    continue;
                }
                // 1 small, 2 liquid, 3 dropped or no floor, 4 outside the box
                int fault = 0;
                for (std::uint32_t g : { lo, up })
                {
                    Face const& f = faces[g];
                    int k = 0;
                    if (f.small)
                        k = 1;
                    else if (f.kind == K_HIDDEN || Liquid(f.kind))
                        k = 2;
                    else if (f.dropped || (f.kind != K_GROUND && f.kind != K_STEEP))
                        k = 3;
                    else if (!f.inBox)
                        k = 4;
                    if (k && (!fault || k < fault))
                        fault = k;
                }
                if (fault)
                {
                    std::uint64_t* const counts[4] = { &stats.rowsFloorSmall, &stats.rowsFloorLiquid,
                                                       &stats.rowsFloorOther, &stats.rowsOtherTile };
                    ++*counts[fault - 1];
                    continue;
                }
                int const a = pieceOfFace(lo);
                int const b = pieceOfFace(up);
                if (regionOf[lo] != regionOf[up])
                    ++stats.rowsCut;
                else if (a >= 0 && a == b)
                    ++stats.rowsOnePiece;
                else
                    ++stats.rowsTwoPieces;
                if (a < 0 || b < 0)
                {
                    bool const covered =
                        (faceCut[lo] && probeRegion[lo] == NONE) || (faceCut[up] && probeRegion[up] == NONE);
                    ++(covered ? stats.rowsCovered : stats.rowsNoPiece);
                    continue;
                }
                RowSeen row = { j.riser, std::min(a, b), std::max(a, b), 0,
                                0.0,     double(j.x0),   double(j.y0),   double(j.lowerZ0) };
                row.pa = probeAt[a <= b ? lo : up];
                row.pb = probeAt[a <= b ? up : lo];
                row.fa = a <= b ? lo : up;
                row.fb = a <= b ? up : lo;
                row.x1 = double(j.x1);
                row.y1 = double(j.y1);
                stats.joinArea += std::hypot(double(j.x1 - j.x0), double(j.y1 - j.y0)) * 0.5 *
                                  (std::abs(double(j.upperZ0 - j.lowerZ0)) + std::abs(double(j.upperZ1 - j.lowerZ1)));
                if (a == b)
                {
                    seen.push_back(row);
                    continue;
                }
                // the loop edges of the two pieces within reach of the row
                double const qb[4] = { double(std::min(j.x0, j.x1)), double(std::min(j.y0, j.y1)),
                                       double(std::max(j.x0, j.x1)), double(std::max(j.y0, j.y1)) };
                edgeGrid.Query(qb, params.reach, nearRow);
                edgesA.clear();
                edgesB.clear();
                bool shared = false;
                for (std::uint32_t e : nearRow)
                {
                    EdgeKey const& k = registry[e];
                    int const p = pieceAt(k.loop);
                    if (p != a && p != b)
                        continue;
                    double const ax = double(k.ax) * h;
                    double const ay = double(k.ay) * h;
                    double const bx = double(k.bx) * h;
                    double const by = double(k.by) * h;
                    double const d = std::min(
                        { segPoint(ax, ay, bx, by, j.x0, j.y0), segPoint(ax, ay, bx, by, j.x1, j.y1),
                          segPoint(j.x0, j.y0, j.x1, j.y1, ax, ay), segPoint(j.x0, j.y0, j.x1, j.y1, bx, by) });
                    if (d > params.reach)
                        continue;
                    shared = shared || sharedWith[e] == (p == a ? b : a);
                    (p == a ? edgesA : edgesB).push_back(e);
                }
                if (shared)
                {
                    ++stats.rowsSharedNear;
                    row.verdict = 1;
                    seen.push_back(row);
                    continue;
                }
                if (sharedPairs.count({ std::min(a, b), std::max(a, b) }))
                {
                    ++stats.rowsSharedFar;
                    row.verdict = 2;
                    seen.push_back(row);
                    continue;
                }
                // why not: their edges meet the other way round seen from above, not point for point; or the two
                // floor faces lie over each other; or neither
                bool touch = false;
                for (std::uint32_t e : edgesA)
                    for (std::uint32_t f : edgesB)
                    {
                        EdgeKey const& p = registry[e];
                        EdgeKey const& q = registry[f];
                        double const dx = double(p.bx - p.ax);
                        double const dy = double(p.by - p.ay);
                        double const len = std::sqrt(dx * dx + dy * dy);
                        if (touch || len <= 0.0)
                            continue;
                        double const d0 = std::abs(dx * double(q.ay - p.ay) - dy * double(q.ax - p.ax)) / len;
                        double const d1 = std::abs(dx * double(q.by - p.ay) - dy * double(q.bx - p.ax)) / len;
                        double const t0 = (dx * double(q.ax - p.ax) + dy * double(q.ay - p.ay)) / len;
                        double const t1 = (dx * double(q.bx - p.ax) + dy * double(q.by - p.ay)) / len;
                        double const over = std::min(len, std::max(t0, t1)) - std::max(0.0, std::min(t0, t1));
                        bool const against = dx * double(q.bx - q.ax) + dy * double(q.by - q.ay) < 0.0;
                        touch = d0 <= snapL && d1 <= snapL && against && over > snapL &&
                                std::abs((q.az + q.bz) - (p.az + p.bz)) <= 2 * stepZ;
                    }
                double lt[3][2];
                double ut[3][2];
                planTri(faces[lo], lt);
                planTri(faces[up], ut);
                row.depth = OverlapDepth(lt, ut);
                if (touch)
                    ++stats.rowsApartTouch;
                else if (row.depth > snap)
                    ++stats.rowsApartOverlap;
                else
                    ++stats.rowsApartGap;
                row.verdict = touch ? 3 : row.depth > snap ? 4 : 5;
                seen.push_back(row);
            }
            // per riser and per pair of floors (pieces): a way between the two over shared borders at the riser
            // (here), over other pieces of the tile (elsewhere), or none (cut, by the cause of its rows: touch
            // before overlap before gap)
            {
                UnionFind way(st.pieces.size());
                for (auto const& [p, q] : sharedPairs)
                    way.Unite(std::uint32_t(p), std::uint32_t(q));
                FaceFile const& rf = *files[ownFile].faces;
                auto riserBox = [&](std::uint32_t r, double* b)
                {
                    if (r >= rf.Faces())
                        return;
                    for (int c = 0; c < 3; ++c)
                    {
                        float const* q = &rf.points[std::size_t(rf.tris[r * 3 + c]) * 3];
                        b[0] = std::min(b[0], double(q[0]));
                        b[1] = std::min(b[1], double(q[1]));
                        b[2] = std::max(b[2], double(q[0]));
                        b[3] = std::max(b[3], double(q[1]));
                    }
                };
                auto rank = [&](RowSeen const& r)
                {
                    // 0 here, 1 elsewhere, 3 touch, 4 overlap, 5 gap
                    if (r.verdict <= 1)
                        return 0;
                    if (r.verdict == 2 || way.Find(std::uint32_t(r.a)) == way.Find(std::uint32_t(r.b)))
                        return 1;
                    return r.verdict;
                };
                struct Seen
                {
                    int best = 9;
                    int cause = 9;
                    double box[4] = { 1e300, 1e300, -1e300, -1e300 };
                    double depth = -1e300;            // overlap: the deepest; gap: the nearest
                    double at[3] = { 0.0, 0.0, 0.0 }; // the row that set them
                };
                for (RowSeen const& r : seen)
                    if (r.verdict <= 2)
                        joinRows.push_back({ r.a, r.b, r.pa, r.pb, r.fa, r.fb, r.x, r.y, r.z, r.x1, r.y1 });
                std::map<std::uint32_t, Seen> risers;
                std::map<std::pair<int, int>, Seen> pairs;
                for (RowSeen const& r : seen)
                {
                    int const k = rank(r);
                    Seen& rs = risers[r.riser];
                    riserBox(r.riser, rs.box);
                    rs.best = std::min(rs.best, k <= 1 ? k : 2);
                    if (k >= 3)
                        rs.cause = std::min(rs.cause, k);
                    if (r.a == r.b)
                        continue;
                    Seen& ps = pairs[{ r.a, r.b }];
                    riserBox(r.riser, ps.box);
                    ps.best = std::min(ps.best, k <= 1 ? k : 2);
                    if (k >= 3 && k <= ps.cause)
                    {
                        ps.depth = k < ps.cause ? r.depth : std::max(ps.depth, r.depth);
                        ps.cause = k;
                        ps.at[0] = r.x;
                        ps.at[1] = r.y;
                        ps.at[2] = r.z;
                    }
                }
                auto width = [](Seen const& v)
                {
                    double const dx = v.box[2] - v.box[0];
                    double const dy = v.box[3] - v.box[1];
                    return dx < 0.0 ? 0.0 : std::sqrt(dx * dx + dy * dy);
                };
                auto slot = [](Seen const& v) { return v.best < 2 ? v.best : v.cause - 1; }; // 0 to 4
                std::vector<std::pair<std::pair<int, double>, std::string>> listed;
                for (auto const& [r, v] : risers)
                {
                    int const sl = slot(v);
                    ++stats.risersBy[sl];
                    if (width(v) >= 0.5)
                        ++stats.risersWideBy[sl];
                }
                for (auto const& [ab, v] : pairs)
                {
                    int const sl = slot(v);
                    ++stats.pairsBy[sl];
                    double const w = width(v);
                    if (w < 2.0 * params.margin)
                        continue;
                    ++stats.pairsWideBy[sl];
                    if (sl < 2)
                        continue;
                    // overlap: up to the margin, more; gap: up to params.gap, up to the margin, more; touch
                    double const d = v.cause == 4 ? v.depth : -v.depth;
                    int const bin = v.cause == 3   ? 5
                                    : v.cause == 4 ? (d <= params.margin ? 0 : 1)
                                                   : (d <= params.gap      ? 2
                                                      : d <= params.margin ? 3
                                                                           : 4);
                    ++stats.pairsWideCutBins[bin];
                    char text[200];
                    char const* causes[3] = { "touch", "overlap", "gap" };
                    std::snprintf(text, sizeof(text), "cut %s %.2f yd wide at %.2f %.2f %.2f (pieces %d %d, %s %.2f)",
                                  causes[v.cause - 3], w, v.at[0], v.at[1], v.at[2], ab.first, ab.second,
                                  v.cause == 4 ? "deep" : "apart", d);
                    listed.push_back({ { bin, -w }, text });
                }
                // the widest three of each bin
                std::sort(listed.begin(), listed.end());
                for (std::size_t k = 0; k < listed.size(); ++k)
                    if (k < 3 || listed[k - 3].first.first != listed[k].first.first)
                        stats.cutList.push_back(listed[k].second);
            }
            for (std::size_t c = 0; c < clusterFloors.size(); ++c)
            {
                std::vector<int> ps;
                for (std::uint32_t g : clusterFloors[c].second)
                {
                    int const p = pieceOfFace(g);
                    if (p >= 0)
                        ps.push_back(p);
                }
                std::sort(ps.begin(), ps.end());
                stats.clusterList[c].pieces = std::uint32_t(std::unique(ps.begin(), ps.end()) - ps.begin());
            }
        }

        // 10. the margin (part b): what lies within params.margin of an open border seen from above goes, but not
        // within params.margin of a border with another piece or the tile's box, where both sides keep their
        // points; a part narrower than twice the margin goes whole. New corners lie on the lattice, their height
        // from the faces of the piece's region. A piece whose cut fails the check stays as it was (counted).
        stats.piecesBefore = stats.pieces;
        stats.pointsBefore = stats.points;
        if (params.finish && params.margin > 0.0)
        {
            std::vector<Place> placeOf(st.flags.size());
            for (auto const& [place, id] : pointId)
                placeOf[id] = place;
            std::vector<std::uint32_t> regionOfPiece(st.pieces.size(), NONE);
            for (std::size_t li = 0; li < loops.size(); ++li)
                if (pieceOfLoop[li] >= 0)
                    regionOfPiece[std::size_t(pieceOfLoop[li])] = loops[li].region;
            Grid faceGrid;
            faceGrid.Init(boxY[0] - params.guard, boxY[1] - params.guard, boxY[2] + params.guard,
                          boxY[3] + params.guard, 4.0);
            for (std::uint32_t g = 0; g < faces.size(); ++g)
                if (regionOf[g] != NONE)
                    faceGrid.Add(faces[g].box, g);
            std::vector<std::uint32_t> cand;
            // the height at a place from the faces of a region: the face it lies in, else the one it lies
            // least outside of
            auto zAt = [&](std::uint32_t region, std::int64_t x, std::int64_t y, std::int64_t& z)
            {
                double const q[4] = { double(x) * h, double(y) * h, double(x) * h, double(y) * h };
                faceGrid.Query(q, snap, cand);
                double best = -1e300;
                double found = 0.0;
                for (std::uint32_t g : cand)
                {
                    if (regionOf[g] != region)
                        continue;
                    Place const& a = pt[faces[g].p[0]];
                    Place const& b = pt[faces[g].p[1]];
                    Place const& c = pt[faces[g].p[2]];
                    double const d = double(b.x - a.x) * double(c.y - a.y) - double(c.x - a.x) * double(b.y - a.y);
                    if (d == 0.0)
                        continue;
                    double const l1 = (double(x - a.x) * double(c.y - a.y) - double(c.x - a.x) * double(y - a.y)) / d;
                    double const l2 = (double(b.x - a.x) * double(y - a.y) - double(x - a.x) * double(b.y - a.y)) / d;
                    double const l0 = 1.0 - l1 - l2;
                    double const in = std::min({ l0, l1, l2 });
                    if (in > best)
                    {
                        best = in;
                        found = l0 * double(a.z) + l1 * double(b.z) + l2 * double(c.z);
                    }
                }
                if (best <= -1e300)
                    return false;
                z = std::llround(found);
                return true;
            };
            double const delta = params.margin / h;
            double const arc = snap / h;
            auto areaOf = [&](C2::Paths64 const& paths) { return C2::Area(paths) * h * h; };
            // square corners: everything within the margin of the runs, one or two points where a run turns;
            // butt ends for the open runs (they end where a kept run begins), square ends for the kept runs and
            // the risers of joins
            auto offset = [&](C2::Paths64 const& runs, C2::Paths64 const& rings, C2::Paths64 const& risers, double d)
            {
                C2::ClipperOffset co(2.0, arc);
                co.AddPaths(runs, C2::JoinType::Miter, C2::EndType::Butt);
                co.AddPaths(rings, C2::JoinType::Miter, C2::EndType::Joined);
                co.AddPaths(risers, C2::JoinType::Square, C2::EndType::Square);
                C2::Paths64 res;
                co.Execute(d, res);
                return res;
            };
            struct NewLoop
            {
                std::vector<Place> pts;
                std::vector<std::uint8_t> sides;
            };
            struct NewPiece
            {
                std::uint32_t area = 1;
                std::size_t from = 0; // the piece before the margin
                std::vector<NewLoop> loops;
            };
            struct CutCount
            {
                std::uint64_t cut = 0;
                std::uint64_t narrow = 0;
                std::uint64_t wider = 0;
                std::uint64_t spared = 0;
                std::uint64_t refusedBy[6] = { 0, 0, 0, 0, 0, 0 };
                double kept = 0.0;
                double sparedArea = 0.0;
                double refusedArea = 0.0;
                double narrowArea = 0.0;
                double marginArea = 0.0;
                std::uint64_t ceilingEdges = 0;
            };
            std::size_t const piecesBefore = st.pieces.size();
            std::vector<CutCount> cutCount(piecesBefore);
            std::vector<std::vector<NewPiece>> partsBy(piecesBefore);
            // the risers of the join rows: a join is no place where the floor ends, so no margin round them, as
            // round a shared border
            std::vector<C2::Paths64> risersOf(piecesBefore);
            for (JoinRow const& jr : joinRows)
            {
                C2::Path64 const riser = { C2::Point64(std::llround(jr.x0 / h), std::llround(jr.y0 / h)),
                                           C2::Point64(std::llround(jr.x1 / h), std::llround(jr.y1 / h)) };
                risersOf[std::size_t(jr.a)].push_back(riser);
                if (jr.b != jr.a)
                    risersOf[std::size_t(jr.b)].push_back(riser);
            }
            // an open edge along an obstacle's strip (8): within the strip's width of the obstacle's line, and as
            // far again as a chain is straightened and welded (9)
            double const stripW = 2.0 * snap / h;
            double const stripReach = stripW + (params.straighten + snap) / h;
            std::vector<std::uint32_t> stripCand;
            auto atStrip = [&](Place const& u, Place const& v)
            {
                double const mx = double(u.x + v.x) * 0.5;
                double const my = double(u.y + v.y) * 0.5;
                double const mz = double(u.z + v.z) * 0.5 * ch;
                double const q[4] = { mx * h, my * h, mx * h, my * h };
                stripGrid.Query(q, stripReach * h, stripCand);
                for (std::uint32_t i : stripCand)
                {
                    StripLine const& sl = stripLines[i];
                    if (double(sl.zhi) * ch < mz || double(sl.zlo) * ch > mz + params.height)
                        continue;
                    double const dx = double(sl.b.x - sl.a.x);
                    double const dy = double(sl.b.y - sl.a.y);
                    double const len = std::hypot(dx, dy);
                    if (len == 0.0)
                        continue;
                    double const off = (dx * (my - double(sl.a.y)) - dy * (mx - double(sl.a.x))) / len;
                    double const along = (dx * (mx - double(sl.a.x)) + dy * (my - double(sl.a.y))) / len;
                    if (std::abs(off) <= stripReach && along >= -stripReach && along <= len + stripReach)
                        return true;
                }
                return false;
            };
            // a place on a cut (8) of a face that cut a floor: seen from above within the snap of an edge of the
            // face's triangle, the face over the place by at most a bot's height, or inside the triangle, the face a
            // bot's height over it (the cut's line there); a ceiling lies above the place (not on its own surface),
            // an obstacle from the snap over it (and inside its triangle there too: where it rises out of the
            // floor); heights within two cells and what the snap makes of the floor's and the face's slopes
            std::vector<std::uint32_t> cutCand;
            auto onCut = [&](Grid& grid, Place const& p, bool obstacle)
            {
                double const x = double(p.x) * h;
                double const y = double(p.y) * h;
                double const z = double(p.z) * ch;
                double const q[4] = { x, y, x, y };
                grid.Query(q, snap, cutCand);
                for (std::uint32_t o : cutCand)
                {
                    Face const& of = faces[o];
                    double t[3][2];
                    planTri(of, t);
                    double const area2 =
                        (t[1][0] - t[0][0]) * (t[2][1] - t[0][1]) - (t[1][1] - t[0][1]) * (t[2][0] - t[0][0]);
                    if (area2 == 0.0)
                        continue;
                    double const at = heightAt(of, x, y);
                    double const slope = std::hypot(heightAt(of, x + 1.0, y) - at, heightAt(of, x, y + 1.0) - at);
                    double const tol = 2.0 * ch + snap * (1.0 + slope);
                    double const dz = at - z;
                    if (dz < (obstacle ? snap - tol : tol) || dz > params.height + tol)
                        continue;
                    double const turn = area2 > 0.0 ? 1.0 : -1.0;
                    bool inside = true;
                    double nearest = 1e300;
                    for (int e = 0; e < 3; ++e)
                    {
                        double const* a = t[e];
                        double const* b = t[(e + 1) % 3];
                        double const ex = b[0] - a[0];
                        double const ey = b[1] - a[1];
                        double const len2 = ex * ex + ey * ey;
                        inside = inside && turn * (ex * (y - a[1]) - ey * (x - a[0])) >= 0.0;
                        double const k =
                            len2 > 0.0 ? std::clamp(((x - a[0]) * ex + (y - a[1]) * ey) / len2, 0.0, 1.0) : 0.0;
                        nearest = std::min(nearest, std::hypot(x - a[0] - k * ex, y - a[1] - k * ey));
                    }
                    if (nearest <= snap ||
                        (inside && (std::abs(dz - params.height) <= tol || (obstacle && dz <= snap + tol))))
                        return true;
                }
                return false;
            };
            // an open edge along a ceiling's cut (8, head room): both its ends on the cut of a ceiling that cut a
            // floor, and not both on an obstacle's (an object under a ceiling keeps its margin)
            auto atCeiling = [&](Place const& u, Place const& v)
            {
                return onCut(ceilingGrid, u, false) && onCut(ceilingGrid, v, false) &&
                       !(onCut(obstacleCutGrid, u, true) && onCut(obstacleCutGrid, v, true));
            };
            int tracedRefused = 0;
            // the piece p cut by a margin d into partsBy[p], but not inside spare; false if the cut failed the
            // check: faults then holds the places, and the piece stays as it was, counted, if this try was the last
            auto tryCut = [&](std::size_t p, double const d, C2::Paths64 const& spare, bool last,
                              std::vector<C2::Point64>& faults)
            {
                faults.clear();
                CutCount& cc = cutCount[p];
                cc = CutCount();
                std::vector<NewPiece>& res = partsBy[p];
                res.clear();
                MeshStage::Piece const& piece = st.pieces[p];
                NewPiece before;
                before.area = piece.area;
                before.from = p;
                C2::Paths64 subject;
                C2::Paths64 openRuns;
                C2::Paths64 openRings;
                C2::Paths64 fixedRuns;
                C2::Paths64 fixedRings;
                C2::Paths64 plainRuns;
                C2::Paths64 plainRings;
                C2::Paths64 restRuns;
                C2::Paths64 restRings;
                bool strips = false;
                std::map<std::pair<Place, Place>, std::uint8_t> sideOf;
                std::map<std::pair<std::int64_t, std::int64_t>, std::int64_t> zOf;
                for (std::size_t l = 0; l < piece.loops.size(); ++l)
                {
                    auto const& ids = piece.loops[l];
                    auto const& sd = out.sides[p][l];
                    std::size_t const n = ids.size();
                    NewLoop nl;
                    C2::Path64 path;
                    for (std::size_t k = 0; k < n; ++k)
                    {
                        Place const& a = placeOf[ids[k]];
                        nl.pts.push_back(a);
                        nl.sides.push_back(sd[k]);
                        path.push_back(C2::Point64(a.x, a.y));
                        sideOf[{ a, placeOf[ids[(k + 1) % n]] }] = sd[k];
                        zOf[{ a.x, a.y }] = a.z;
                    }
                    before.loops.push_back(nl);
                    subject.push_back(path);
                    // the runs of the edges of a class and of the others, as open paths
                    auto split = [&](auto const& is, C2::Paths64& runs, C2::Paths64& rings, C2::Paths64& otherRuns,
                                     C2::Paths64& otherRings)
                    {
                        std::size_t start = n;
                        for (std::size_t k = 0; k < n && start == n; ++k)
                            if (is(k) != is(k + n - 1))
                                start = k;
                        if (start == n)
                        {
                            (is(0) ? rings : otherRings).push_back(path);
                            return;
                        }
                        C2::Path64 run;
                        for (std::size_t s = 0; s <= n; ++s)
                        {
                            std::size_t const k = (start + s) % n;
                            if (!run.empty() && (s == n || is(k) != is(k + n - 1)))
                            {
                                (is(k + n - 1) ? runs : otherRuns).push_back(run);
                                run.clear();
                            }
                            if (s == n)
                                break;
                            if (run.empty())
                                run.push_back(path[k]);
                            run.push_back(path[(k + 1) % n]);
                        }
                    };
                    // the open edges, and of them those along no obstacle's strip; an open edge along a ceiling's
                    // cut and no strip gets no margin (head room: a ceiling is not grown)
                    std::vector<std::uint8_t> plain(n, 0);
                    std::vector<std::uint8_t> ceiling(n, 0);
                    for (std::size_t k = 0; k < n; ++k)
                        if (sd[k] == SIDE_OPEN)
                        {
                            plain[k] = atStrip(nl.pts[k], nl.pts[(k + 1) % n]) ? 0 : 1;
                            strips = strips || !plain[k];
                            ceiling[k] = plain[k] && atCeiling(nl.pts[k], nl.pts[(k + 1) % n]) ? 1 : 0;
                            plain[k] = ceiling[k] ? 0 : plain[k];
                            cc.ceilingEdges += ceiling[k];
                        }
                    C2::Paths64 noRuns;
                    C2::Paths64 noRings;
                    split([&](std::size_t k) { return sd[k % n] == SIDE_OPEN && !ceiling[k % n]; }, openRuns, openRings,
                          noRuns, noRings);
                    split([&](std::size_t k) { return sd[k % n] != SIDE_OPEN; }, fixedRuns, fixedRings, noRuns,
                          noRings);
                    split([&](std::size_t k) { return plain[k % n] != 0; }, plainRuns, plainRings, restRuns, restRings);
                }
                if (openRuns.empty() && openRings.empty())
                {
                    res.push_back(before);
                    return true;
                }
                // along a strip the margin counts from the obstacle's line: the strip's width less
                C2::Paths64 zone = offset(openRuns, openRings, {}, strips ? d - stripW : d);
                if (strips && (!plainRuns.empty() || !plainRings.empty()))
                    zone = C2::Union(zone, offset(plainRuns, plainRings, {}, d), C2::FillRule::NonZero);
                // the runs kept from the margin end square: their ends lie well inside, so no cut comes near
                // a point of a shared border
                C2::Paths64 keepRuns = fixedRuns;
                keepRuns.insert(keepRuns.end(), risersOf[p].begin(), risersOf[p].end());
                C2::Paths64 const keepZone = offset({}, fixedRings, keepRuns, d);
                C2::Paths64 const allZone =
                    keepZone.empty() ? zone : C2::Difference(zone, keepZone, C2::FillRule::NonZero);
                C2::Paths64 const cutZone =
                    spare.empty() ? allZone : C2::Difference(allZone, spare, C2::FillRule::NonZero);
                double const area0 = areaOf(subject);
                double const zoneArea = areaOf(C2::Intersect(subject, zone, C2::FillRule::NonZero));
                double const cutArea = areaOf(C2::Intersect(subject, cutZone, C2::FillRule::NonZero));
                double const allArea =
                    spare.empty() ? cutArea : areaOf(C2::Intersect(subject, allZone, C2::FillRule::NonZero));
                cc.kept = std::max(0.0, zoneArea - allArea);
                cc.sparedArea = std::max(0.0, allArea - cutArea);
                if (cutArea <= 0.0)
                {
                    res.push_back(before);
                    return true;
                }
                C2::Clipper64 clip;
                clip.PreserveCollinear(true);
                clip.AddSubject(subject);
                clip.AddClip(cutZone);
                C2::PolyTree64 tree;
                clip.Execute(C2::ClipType::Difference, C2::FillRule::NonZero, tree);
                std::uint32_t const region = regionOfPiece[p];
                bool fault = false;
                int kind = 0;
                std::string first;
                auto makeLoop = [&](C2::Path64 const& path, bool outer)
                {
                    NewLoop nl;
                    std::int64_t a2 = 0;
                    for (std::size_t k = 0; k < path.size(); ++k)
                    {
                        C2::Point64 const& a = path[k];
                        C2::Point64 const& b = path[(k + 1) % path.size()];
                        a2 += (a.x - ox) * (b.y - oy) - (b.x - ox) * (a.y - oy);
                    }
                    if (a2 == 0 || path.size() < 3)
                    {
                        fault = true;
                        if (!path.empty())
                            faults.push_back(path[0]);
                    }
                    for (C2::Point64 const& v : path)
                    {
                        Place q = { v.x, v.y, 0 };
                        auto const it = zOf.find({ v.x, v.y });
                        if (it != zOf.end())
                            q.z = it->second;
                        else if (!zAt(region, v.x, v.y, q.z))
                        {
                            // no face of the region near: the nearest point of the piece
                            double bestD = 1e300;
                            for (NewLoop const& ol : before.loops)
                                for (Place const& o : ol.pts)
                                {
                                    double const dx = double(o.x - v.x);
                                    double const dy = double(o.y - v.y);
                                    if (dx * dx + dy * dy < bestD)
                                    {
                                        bestD = dx * dx + dy * dy;
                                        q.z = o.z;
                                    }
                                }
                        }
                        nl.pts.push_back(q);
                    }
                    // a new point on a straight line goes
                    for (bool again = true; again && nl.pts.size() > 3;)
                    {
                        again = false;
                        for (std::size_t k = 0; k < nl.pts.size() && nl.pts.size() > 3; ++k)
                        {
                            Place const& a = nl.pts[(k + nl.pts.size() - 1) % nl.pts.size()];
                            Place const& q = nl.pts[k];
                            Place const& b = nl.pts[(k + 1) % nl.pts.size()];
                            if (!zOf.count({ q.x, q.y }) && (q.x - a.x) * (b.y - a.y) == (q.y - a.y) * (b.x - a.x))
                            {
                                nl.pts.erase(nl.pts.begin() + std::ptrdiff_t(k));
                                again = true;
                            }
                        }
                    }
                    if ((a2 > 0) != outer)
                        std::reverse(nl.pts.begin(), nl.pts.end());
                    // the cut's new points simplified outward within the snap (the floor left of the loop shrinks
                    // and grows by the snap at most): the outline of grown obstacles loses the notches the lattice
                    // leaves (a fence of poles is one rectangle)
                    if (nl.pts.size() > 3)
                    {
                        std::size_t const n = nl.pts.size();
                        std::vector<std::uint8_t> anchor(n, 0);
                        for (std::size_t k = 0; k < n; ++k)
                            anchor[k] = zOf.count({ nl.pts[k].x, nl.pts[k].y }) ? 1 : 0;
                        if (std::find(anchor.begin(), anchor.end(), 1) == anchor.end())
                        {
                            std::size_t const lo =
                                std::size_t(std::min_element(nl.pts.begin(), nl.pts.end()) - nl.pts.begin());
                            std::size_t distant = lo;
                            double farthest = -1.0;
                            for (std::size_t k = 0; k < n; ++k)
                            {
                                double const dx = double(nl.pts[k].x - nl.pts[lo].x);
                                double const dy = double(nl.pts[k].y - nl.pts[lo].y);
                                if (dx * dx + dy * dy > farthest)
                                {
                                    farthest = dx * dx + dy * dy;
                                    distant = k;
                                }
                            }
                            anchor[lo] = 1;
                            anchor[distant] = 1;
                        }
                        std::vector<std::uint8_t> keepPt(anchor);
                        std::vector<LoopPoint> chain;
                        std::vector<std::uint8_t> ck;
                        std::size_t first = 0;
                        while (!anchor[first])
                            ++first;
                        for (std::size_t done = 0; done < n;)
                        {
                            std::size_t const a = (first + done) % n;
                            std::size_t len = 1;
                            while (!anchor[(a + len) % n])
                                ++len;
                            if (len > 1)
                            {
                                chain.clear();
                                for (std::size_t k = 0; k <= len; ++k)
                                    chain.push_back({ nl.pts[(a + k) % n], false });
                                simplify(chain, ck, snap, 1, snap);
                                for (std::size_t k = 0; k <= len; ++k)
                                    keepPt[(a + k) % n] = keepPt[(a + k) % n] || ck[k];
                            }
                            done += len;
                        }
                        std::vector<Place> kept;
                        for (std::size_t k = 0; k < n; ++k)
                            if (keepPt[k])
                                kept.push_back(nl.pts[k]);
                        // kept only where the loop keeps its turn (a small loop may fold)
                        std::int64_t k2 = 0;
                        for (std::size_t k = 0; k < kept.size(); ++k)
                        {
                            Place const& u = kept[k];
                            Place const& v = kept[(k + 1) % kept.size()];
                            k2 += (u.x - ox) * (v.y - oy) - (v.x - ox) * (u.y - oy);
                        }
                        if (kept.size() >= 3 && k2 != 0 && (k2 > 0) == outer)
                            nl.pts.swap(kept);
                    }
                    // start at the smallest place, so that the order does not hang on the clip
                    if (!nl.pts.empty())
                        std::rotate(nl.pts.begin(), std::min_element(nl.pts.begin(), nl.pts.end()), nl.pts.end());
                    for (std::size_t k = 0; k < nl.pts.size(); ++k)
                    {
                        auto const s = sideOf.find({ nl.pts[k], nl.pts[(k + 1) % nl.pts.size()] });
                        nl.sides.push_back(s != sideOf.end() ? s->second : SIDE_OPEN);
                    }
                    return nl;
                };
                std::vector<NewPiece> parts;
                std::vector<C2::PolyPath64 const*> stack = { &tree };
                while (!stack.empty())
                {
                    C2::PolyPath64 const* node = stack.back();
                    stack.pop_back();
                    for (std::size_t i = 0; i < node->Count(); ++i)
                    {
                        C2::PolyPath64 const* outer = node->Child(i);
                        NewPiece part;
                        part.area = piece.area;
                        part.from = p;
                        part.loops.push_back(makeLoop(outer->Polygon(), true));
                        for (std::size_t j = 0; j < outer->Count(); ++j)
                        {
                            part.loops.push_back(makeLoop(outer->Child(j)->Polygon(), false));
                            stack.push_back(outer->Child(j));
                        }
                        parts.push_back(part);
                    }
                }
                double area1 = 0.0;
                C2::Paths64 keptPaths;
                if (!fault)
                {
                    Stage one;
                    std::map<Place, std::uint32_t> ids;
                    for (NewPiece const& part : parts)
                    {
                        MeshStage::Piece mp;
                        for (NewLoop const& nl : part.loops)
                        {
                            std::vector<std::uint32_t> loopIds;
                            C2::Path64 path;
                            for (Place const& q : nl.pts)
                            {
                                auto const [it, fresh] = ids.try_emplace(q, std::uint32_t(one.points.size() / 3));
                                if (fresh)
                                {
                                    one.points.push_back(float(double(q.x) * h));
                                    one.points.push_back(float(double(q.y) * h));
                                    one.points.push_back(float(double(q.z) * ch));
                                }
                                loopIds.push_back(it->second);
                                path.push_back(C2::Point64(q.x, q.y));
                            }
                            mp.loops.push_back(loopIds);
                            keptPaths.push_back(path);
                        }
                        one.pieces.push_back(mp);
                    }
                    Check const check = checkLoops(one, h);
                    if (!check.Ok())
                    {
                        fault = true;
                        kind = check.sharedPoints   ? 1
                               : check.doublePlaces ? 2
                               : check.crossings    ? 3
                               : check.onSegment    ? 4
                                                    : 5;
                        first = check.first;
                        for (std::array<double, 2> const& at : check.places)
                            faults.push_back(C2::Point64(std::llround(at[0] / h), std::llround(at[1] / h)));
                    }
                    area1 = areaOf(keptPaths);
                }
                if (fault)
                {
                    if (!last)
                        return false;
                    ++cc.refusedBy[kind];
                    cc.refusedArea = cutArea;
                    if (tracedRefused < 2)
                    {
                        ++tracedRefused;
                        Place const& at = before.loops[0].pts[0];
                        char const* kinds[6] = { "a loop of no area", "shared point", "double place",
                                                 "crossing",          "on segment",   "nested hole" };
                        char text[300];
                        std::snprintf(text, sizeof(text), "margin refused (%s: %s) at %.2f %.2f %.2f, %.1f sq yd",
                                      kinds[kind], first.c_str(), double(at.x) * h, double(at.y) * h, double(at.z) * ch,
                                      cutArea);
                        stats.traceList.push_back(text);
                    }
                    res.push_back(before);
                    return false;
                }
                // narrow: what lies farther than the margin from every part that stays
                double narrow = area0;
                if (!parts.empty())
                {
                    C2::Paths64 const grown =
                        C2::InflatePaths(keptPaths, d + 1.0, C2::JoinType::Round, C2::EndType::Polygon, 2.0, arc);
                    narrow = std::max(0.0, areaOf(C2::Difference(subject, grown, C2::FillRule::NonZero)));
                }
                cc.narrow = parts.empty() ? 1 : 0;
                cc.narrowArea = narrow;
                cc.marginArea = std::max(0.0, area0 - area1 - narrow);
                cc.cut = 1;
                res = parts;
                return true;
            };
            // a cut whose loops fail the check (Clipper's output touches itself, or a new point falls on a
            // segment) is tried once more with the margin a lattice step wider. If that fails too, the floor
            // within the margin of each fault of the first cut is left as it was and the rest is cut (one bad place
            // must not cost a piece its whole margin), a round at a time for the faults a round leaves; a piece that
            // still fails keeps its floor. All counted
            int tracedSpared = 0;
            auto cutPiece = [&](std::size_t p)
            {
                std::vector<C2::Point64> faults;
                std::vector<C2::Point64> other;
                if (tryCut(p, delta, {}, false, faults))
                    return;
                if (tryCut(p, delta + 1.0, {}, false, other))
                {
                    cutCount[p].wider = 1;
                    return;
                }
                std::int64_t const s = std::llround(delta);
                auto byPlace = [](C2::Point64 const& a, C2::Point64 const& b)
                { return a.x != b.x ? a.x < b.x : a.y < b.y; };
                C2::Paths64 spare;
                C2::Point64 firstFault(0, 0);
                for (int round = 0; round < 4 && !faults.empty(); ++round)
                {
                    std::sort(faults.begin(), faults.end(), byPlace);
                    faults.erase(std::unique(faults.begin(), faults.end()), faults.end());
                    if (spare.empty())
                        firstFault = faults[0];
                    for (C2::Point64 const& f : faults)
                        spare.push_back({ C2::Point64(f.x - s, f.y - s), C2::Point64(f.x + s, f.y - s),
                                          C2::Point64(f.x + s, f.y + s), C2::Point64(f.x - s, f.y + s) });
                    if (!tryCut(p, delta, spare, round == 3, faults))
                        continue;
                    cutCount[p].spared = spare.size();
                    if (tracedSpared < 3)
                    {
                        ++tracedSpared;
                        char text[200];
                        std::snprintf(text, sizeof(text),
                                      "margin left round %zu faults of a piece, the first at %.2f %.2f", spare.size(),
                                      double(firstFault.x) * h, double(firstFault.y) * h);
                        stats.traceList.push_back(text);
                    }
                    return;
                }
                if (partsBy[p].empty())
                    tryCut(p, delta, spare, true, faults);
            };
            for (std::size_t p = 0; p < piecesBefore; ++p)
                cutPiece(p);

            // per join row: 0 joined, 1 a floor gone (its face holds nothing that stays), 2 parted (no part that
            // holds one floor is joined by shared borders to a part that holds the other)
            auto inLoop = [](std::vector<Place> const& pts, std::int64_t px2, std::int64_t py2)
            {
                bool in = false;
                for (std::size_t i = 0, j = pts.size() - 1; i < pts.size(); j = i++)
                {
                    double const xi = double(pts[i].x * 2);
                    double const yi = double(pts[i].y * 2);
                    double const xj = double(pts[j].x * 2);
                    double const yj = double(pts[j].y * 2);
                    if ((yi > double(py2)) != (yj > double(py2)) &&
                        double(px2) < (xj - xi) * (double(py2) - yi) / (yj - yi) + xi)
                        in = !in;
                }
                return in;
            };
            auto judge = [&]()
            {
                std::vector<NewPiece const*> flat;
                std::vector<std::vector<std::uint32_t>> partsOf(piecesBefore);
                for (std::size_t p = 0; p < piecesBefore; ++p)
                    for (NewPiece const& np : partsBy[p])
                    {
                        partsOf[p].push_back(std::uint32_t(flat.size()));
                        flat.push_back(&np);
                    }
                UnionFind joined(flat.size());
                std::map<std::pair<Place, Place>, std::uint32_t> owner;
                for (std::uint32_t q = 0; q < flat.size(); ++q)
                    for (NewLoop const& nl : flat[q]->loops)
                        for (std::size_t k = 0; k < nl.pts.size(); ++k)
                            owner[{ nl.pts[k], nl.pts[(k + 1) % nl.pts.size()] }] = q;
                for (auto const& [edge, q] : owner)
                {
                    auto const it = owner.find({ edge.second, edge.first });
                    if (it != owner.end() && it->second != q)
                        joined.Unite(q, it->second);
                }
                // the part holding a floor's probe, else -1
                auto inside = [&](int before, std::pair<std::int64_t, std::int64_t> const& probe) -> int
                {
                    for (std::uint32_t q : partsOf[std::size_t(before)])
                    {
                        auto const& ls = flat[q]->loops;
                        bool in = inLoop(ls[0].pts, probe.first, probe.second);
                        for (std::size_t l = 1; l < ls.size() && in; ++l)
                            in = !inLoop(ls[l].pts, probe.first, probe.second);
                        if (in)
                            return int(q);
                    }
                    return -1;
                };
                // the parts that hold some of a floor's face
                auto holding = [&](int before, std::uint32_t g)
                {
                    std::vector<std::uint32_t> hold;
                    Face const& f = faces[g];
                    C2::Paths64 const tri = { { C2::Point64(pt[f.p[0]].x, pt[f.p[0]].y),
                                                C2::Point64(pt[f.p[1]].x, pt[f.p[1]].y),
                                                C2::Point64(pt[f.p[2]].x, pt[f.p[2]].y) } };
                    for (std::uint32_t q : partsOf[std::size_t(before)])
                    {
                        C2::Paths64 paths;
                        for (NewLoop const& nl : flat[q]->loops)
                        {
                            C2::Path64 path;
                            for (Place const& o : nl.pts)
                                path.push_back(C2::Point64(o.x, o.y));
                            paths.push_back(path);
                        }
                        if (C2::Area(C2::Intersect(tri, paths, C2::FillRule::NonZero)) != 0.0)
                            hold.push_back(q);
                    }
                    return hold;
                };
                std::vector<std::uint8_t> verdict(joinRows.size(), 0);
                for (std::size_t r = 0; r < joinRows.size(); ++r)
                {
                    JoinRow const& jr = joinRows[r];
                    int const ia = inside(jr.a, jr.pa);
                    int const ib = inside(jr.b, jr.pb);
                    if (ia >= 0 && ib >= 0 && joined.Find(std::uint32_t(ia)) == joined.Find(std::uint32_t(ib)))
                        continue;
                    std::vector<std::uint32_t> const ha = holding(jr.a, jr.fa);
                    std::vector<std::uint32_t> const hb = holding(jr.b, jr.fb);
                    verdict[r] = (ha.empty() || hb.empty()) ? 1 : 2;
                    for (std::uint32_t x : ha)
                        for (std::uint32_t y : hb)
                            if (joined.Find(x) == joined.Find(y))
                                verdict[r] = 0;
                }
                return verdict;
            };
            std::vector<std::uint8_t> const verdict = judge();
            int tracedParted = 0;
            for (std::size_t r = 0; r < joinRows.size(); ++r)
            {
                ++stats.joinsBefore;
                ++(verdict[r] == 0 ? stats.joinsAfter : verdict[r] == 1 ? stats.joinsGone : stats.joinsSplit);
                if (verdict[r] == 2 && tracedParted < 3)
                {
                    ++tracedParted;
                    JoinRow const& jr = joinRows[r];
                    char text[200];
                    std::snprintf(text, sizeof(text), "join parted by the margin at %.2f %.2f %.2f (pieces %d %d)",
                                  jr.x0, jr.y0, jr.z0, jr.a, jr.b);
                    stats.traceList.push_back(text);
                }
            }
            std::vector<NewPiece> made;
            for (std::size_t p = 0; p < piecesBefore; ++p)
            {
                CutCount const& cc = cutCount[p];
                stats.marginKeptArea += cc.kept;
                stats.ceilingEdges += cc.ceilingEdges;
                for (int k = 0; k < 6; ++k)
                {
                    stats.marginRefusedBy[k] += cc.refusedBy[k];
                    stats.marginRefused += cc.refusedBy[k];
                }
                stats.marginRefusedArea += cc.refusedArea;
                stats.marginWider += cc.wider;
                stats.marginSpared += cc.spared ? 1 : 0;
                stats.marginSparedPlaces += cc.spared;
                stats.marginSparedArea += cc.spared ? cc.sparedArea : 0.0;
                stats.narrowPieces += cc.narrow;
                stats.narrowArea += cc.narrowArea;
                stats.marginArea += cc.marginArea;
                stats.marginPieces += cc.cut;
                stats.marginParts += cc.cut ? partsBy[p].size() : 0;
                made.insert(made.end(), partsBy[p].begin(), partsBy[p].end());
            }

            // the stage again from what was made; a place on the tile's box is flagged as in 9 (a margin cut's new
            // place there too), junctions counted again
            st.points.clear();
            st.flags.clear();
            st.pieces.clear();
            out.sides.clear();
            pointId.clear();
            std::vector<std::uint32_t> use;
            stats.piecesGround = 0;
            stats.piecesSteep = 0;
            stats.piecesWater = 0;
            stats.loops = 0;
            stats.areaGround = 0.0;
            stats.areaSteep = 0.0;
            stats.areaWater = 0.0;
            for (NewPiece const& np : made)
            {
                MeshStage::Piece piece;
                piece.area = np.area;
                std::vector<std::vector<std::uint8_t>> sides;
                std::int64_t a2 = 0;
                std::vector<std::uint32_t> all;
                for (NewLoop const& nl : np.loops)
                {
                    std::vector<std::uint32_t> ids;
                    for (std::size_t k = 0; k < nl.pts.size(); ++k)
                    {
                        Place const& q = nl.pts[k];
                        Place const& r = nl.pts[(k + 1) % nl.pts.size()];
                        a2 += (q.x - ox) * (r.y - oy) - (r.x - ox) * (q.y - oy);
                        auto const [it, fresh] = pointId.try_emplace(q, std::uint32_t(st.flags.size()));
                        if (fresh)
                        {
                            st.points.push_back(float(double(q.x) * h));
                            st.points.push_back(float(double(q.y) * h));
                            st.points.push_back(float(double(q.z) * ch));
                            bool const onBox = q.x == boxL[0] || q.x == boxL[2] || q.y == boxL[1] || q.y == boxL[3];
                            st.flags.push_back(onBox ? MeshStage::POINT_TILE_EDGE : 0);
                            use.push_back(0);
                        }
                        ids.push_back(it->second);
                    }
                    all.insert(all.end(), ids.begin(), ids.end());
                    piece.loops.push_back(ids);
                    sides.push_back(nl.sides);
                    ++stats.loops;
                }
                std::sort(all.begin(), all.end());
                all.erase(std::unique(all.begin(), all.end()), all.end());
                for (std::uint32_t q : all)
                    ++use[q];
                bool const steep = np.area == 16;
                bool const wet = np.area == 2 || np.area == 4 || np.area == 8;
                (wet ? stats.areaWater : steep ? stats.areaSteep : stats.areaGround) += double(a2) * 0.5 * h * h;
                ++(wet ? stats.piecesWater : steep ? stats.piecesSteep : stats.piecesGround);
                st.pieces.push_back(piece);
                out.sides.push_back(sides);
            }
            for (std::size_t q = 0; q < use.size(); ++q)
                if (use[q] >= 3)
                    st.flags[q] |= MeshStage::POINT_JUNCTION;
            stats.pieces = st.pieces.size();
            stats.points = st.flags.size();

            // steep pieces' points and their borders with ground
            std::map<std::pair<std::uint32_t, std::uint32_t>, std::uint32_t> edgeOwner;
            for (std::uint32_t q = 0; q < st.pieces.size(); ++q)
                for (auto const& ids : st.pieces[q].loops)
                    for (std::size_t k = 0; k < ids.size(); ++k)
                        edgeOwner[{ ids[k], ids[(k + 1) % ids.size()] }] = q;
            for (auto const& [edge, q] : edgeOwner)
            {
                auto const it = edgeOwner.find({ edge.second, edge.first });
                if (it == edgeOwner.end() || it->second == q)
                    continue;
                if (st.pieces[q].area == 16 && st.pieces[it->second].area != 16)
                {
                    ++stats.steepPlainEdges;
                    double const dx = double(st.points[edge.first * 3] - st.points[edge.second * 3]);
                    double const dy = double(st.points[edge.first * 3 + 1] - st.points[edge.second * 3 + 1]);
                    stats.steepPlainLength += std::sqrt(dx * dx + dy * dy);
                }
            }
            for (auto const& piece : st.pieces)
                if (piece.area == 16)
                    for (auto const& ids : piece.loops)
                        stats.steepPoints += ids.size();
        }

        // the bound of 9's sharing by place (PA145): two pieces that both lie on the left of an edge from a point
        // they share (a level folded over itself, two pieces overlapping by a sliver at a corner) do not share
        // that point, or stage 5 holds the edge twice (separateOverlaps). The floor stays; counted
        separateOverlaps(st, stats);

        // 11. the header's edge digest, in stage 1's format (MeshBorders.cpp): per side, the stage's points on the
        // tile's edge across which the neighbour tile holds floor, judged from the neighbour's own faces (those that
        // cross or touch the line, floor or liquid of a piece's kind, within a step in height), and their hash
        {
            auto mixed = [](std::uint64_t v)
            {
                v += 0x9e3779b97f4a7c15ull;
                v = (v ^ (v >> 30)) * 0xbf58476d1ce4e5b9ull;
                v = (v ^ (v >> 27)) * 0x94d049bb133111ebull;
                return v ^ (v >> 31);
            };
            auto bitsOf = [](float v)
            {
                std::uint32_t bits = 0;
                std::memcpy(&bits, &v, sizeof(bits));
                return std::uint64_t(bits);
            };
            int const toX[4] = { 0, -1, 0, 1 };
            int const toY[4] = { 1, 0, -1, 0 };
            // sides 0 and 2 lie on lines of y, 1 and 3 on lines of x
            double const lineAt[4] = { boxY[1], boxY[2], boxY[3], boxY[0] };
            double const onLine = 0.01;
            struct Run
            {
                double lo;
                double hi;
                double zLo;
                double zHi;
            };
            std::vector<Run> runs[4];
            for (int s = 0; s < 4; ++s)
            {
                Tile const* neighbour = nullptr;
                for (Tile const& t : files)
                    if (t.faces->tileX == st.tileX + toX[s] && t.faces->tileY == st.tileY + toY[s])
                        neighbour = &t;
                if (!neighbour)
                    continue;
                int const across = (s & 1) ? 0 : 1;
                int const along = 1 - across;
                FaceFile const& nf = *neighbour->faces;
                Classes const& nc = *neighbour->classes;
                for (std::uint32_t k = 0; k < nf.Faces(); ++k)
                {
                    std::uint8_t const cls = nc.cls[k];
                    bool const floorLike =
                        (cls == MeshFaces::CLASS_FLOOR && !(nf.flags[k] & MeshFaces::FLAG_UNDER_LIQUID)) ||
                        cls == MeshFaces::CLASS_LIQUID || (cls == MeshFaces::CLASS_STEEP && params.steep != STEEP_NONE);
                    if (!floorLike)
                        continue;
                    float const* v[3];
                    double d[3];
                    for (int c = 0; c < 3; ++c)
                    {
                        v[c] = &nf.points[std::size_t(nf.tris[k * 3 + c]) * 3];
                        d[c] = double(v[c][across]) - lineAt[s];
                    }
                    if ((d[0] > onLine && d[1] > onLine && d[2] > onLine) ||
                        (d[0] < -onLine && d[1] < -onLine && d[2] < -onLine))
                        continue;
                    std::array<std::array<double, 2>, 6> at;
                    int n = 0;
                    for (int c = 0; c < 3; ++c)
                    {
                        int const e = (c + 1) % 3;
                        if (std::abs(d[c]) <= onLine)
                            at[std::size_t(n++)] = { double(v[c][along]), double(v[c][2]) };
                        else if (std::abs(d[e]) > onLine && (d[c] < 0.0) != (d[e] < 0.0))
                        {
                            double const t = d[c] / (d[c] - d[e]);
                            at[std::size_t(n++)] = { double(v[c][along]) + t * double(v[e][along] - v[c][along]),
                                                     double(v[c][2]) + t * double(v[e][2] - v[c][2]) };
                        }
                    }
                    if (n < 2)
                        continue;
                    auto const* lo = &at[0];
                    auto const* hi = &at[0];
                    for (int c = 1; c < n; ++c)
                    {
                        lo = at[std::size_t(c)][0] < (*lo)[0] ? &at[std::size_t(c)] : lo;
                        hi = at[std::size_t(c)][0] > (*hi)[0] ? &at[std::size_t(c)] : hi;
                    }
                    if ((*hi)[0] > (*lo)[0])
                        runs[s].push_back({ (*lo)[0], (*hi)[0], (*lo)[1], (*hi)[1] });
                }
            }
            std::uint64_t points[4] = { 0, 0, 0, 0 };
            std::uint64_t hash[4] = { 0, 0, 0, 0 };
            std::set<std::array<std::uint64_t, 3>> seen; // a place once (the bound above may hold it twice)
            for (std::uint32_t i = 0; i < st.flags.size(); ++i)
            {
                if (!(st.flags[i] & MeshStage::POINT_TILE_EDGE))
                    continue;
                float const* p = &st.points[std::size_t(i) * 3];
                if (!seen.insert({ bitsOf(p[0]), bitsOf(p[1]), bitsOf(p[2]) }).second)
                    continue;
                ++stats.edgePoints;
                for (int s = 0; s < 4; ++s)
                {
                    int const across = (s & 1) ? 0 : 1;
                    if (std::abs(double(p[across]) - lineAt[s]) > onLine)
                        continue;
                    double const a = double(p[1 - across]);
                    bool hit = false;
                    for (Run const& r : runs[s])
                    {
                        if (a < r.lo - snap || a > r.hi + snap)
                            continue;
                        double const t = std::clamp((a - r.lo) / (r.hi - r.lo), 0.0, 1.0);
                        hit = std::abs(r.zLo + t * (r.zHi - r.zLo) - double(p[2])) <= params.step;
                        if (hit)
                            break;
                    }
                    if (!hit)
                        continue;
                    ++points[s];
                    ++stats.edgeAcross;
                    hash[s] += mixed(mixed(mixed(bitsOf(p[0])) ^ bitsOf(p[1])) ^ bitsOf(p[2]));
                }
            }
            std::string edges = "[";
            for (int s = 0; s < 4; ++s)
            {
                char text[24];
                std::snprintf(text, sizeof(text), "%016llx", static_cast<unsigned long long>(hash[s]));
                edges += std::string(s ? "," : "") + "{\"to\":[" + std::to_string(st.tileX + toX[s]) + "," +
                         std::to_string(st.tileY + toY[s]) + "],\"points\":" + std::to_string(points[s]) +
                         ",\"hash\":\"" + text + "\"}";
            }
            st.fields.push_back({ "edges", edges + "]" });
            char faceText[24];
            std::snprintf(faceText, sizeof(faceText), "\"%08x\"", MeshClasses::faceHash(ownFaces));
            st.fields.push_back({ "faceHash", faceText });
        }

        // the header
        st.params = { { "cell", params.cell },
                      { "cellHeight", params.cellHeight },
                      { "walkableHeight", double(std::llround(params.height / params.cell)) },
                      { "walkableClimb", double(std::llround(params.step / params.cell)) },
                      { "walkableRadius", double(std::llround(params.margin / params.cell)) },
                      { "snap", params.snap },
                      { "gap", params.gap },
                      { "step", params.step },
                      { "margin", params.margin },
                      { "realArea", params.realArea },
                      { "straighten", params.straighten },
                      { "straightenSteep", params.straightenSteep },
                      { "lineHeight", params.lineHeight },
                      { "overlap", params.overlap },
                      { "guard", params.guard },
                      { "steep", double(params.steep) } };
        st.fields.push_back({ "report", stats.Json() });
    }

    Check checkLoops(Stage const& stage, double half)
    {
        Check check;
        auto K = [&](std::uint32_t p, int c)
        { return std::llround(double(stage.points[std::size_t(p) * 3 + c]) / half); };
        auto note = [&](std::string const& what)
        {
            if (check.first.empty())
                check.first = what;
        };
        auto place = [&](std::uint32_t p)
        {
            check.places.push_back(
                { double(stage.points[std::size_t(p) * 3]), double(stage.points[std::size_t(p) * 3 + 1]) });
        };
        for (std::size_t pi = 0; pi < stage.pieces.size(); ++pi)
        {
            MeshStage::Piece const& piece = stage.pieces[pi];
            std::map<std::uint32_t, int> uses;
            std::map<std::pair<std::int64_t, std::int64_t>, std::uint32_t> places;
            struct S
            {
                std::uint32_t a, b;
            };
            std::vector<S> segs;
            for (auto const& loop : piece.loops)
            {
                for (std::size_t k = 0; k < loop.size(); ++k)
                {
                    segs.push_back({ loop[k], loop[(k + 1) % loop.size()] });
                    if (++uses[loop[k]] == 2)
                    {
                        ++check.sharedPoints;
                        note("piece " + std::to_string(pi) + " passes point " + std::to_string(loop[k]) + " twice");
                        place(loop[k]);
                    }
                    auto const [it, made] = places.try_emplace({ K(loop[k], 0), K(loop[k], 1) }, loop[k]);
                    if (!made && it->second != loop[k])
                    {
                        ++check.doublePlaces;
                        note("piece " + std::to_string(pi) + " holds points " + std::to_string(it->second) + " and " +
                             std::to_string(loop[k]) + " at one place");
                        place(loop[k]);
                    }
                }
            }
            // segments by cell of 64 half cells
            std::unordered_map<std::uint64_t, std::vector<std::uint32_t>> cells;
            auto key = [](std::int64_t ix, std::int64_t iy)
            { return (std::uint64_t(ix + (1ll << 31)) << 32) | std::uint64_t(iy + (1ll << 31)); };
            auto fdiv = [](std::int64_t a) { return a >= 0 ? a / 64 : -((-a + 63) / 64); };
            for (std::uint32_t s = 0; s < segs.size(); ++s)
            {
                std::int64_t const x0 = fdiv(std::min(K(segs[s].a, 0), K(segs[s].b, 0)));
                std::int64_t const x1 = fdiv(std::max(K(segs[s].a, 0), K(segs[s].b, 0)));
                std::int64_t const y0 = fdiv(std::min(K(segs[s].a, 1), K(segs[s].b, 1)));
                std::int64_t const y1 = fdiv(std::max(K(segs[s].a, 1), K(segs[s].b, 1)));
                for (std::int64_t ix = x0; ix <= x1; ++ix)
                    for (std::int64_t iy = y0; iy <= y1; ++iy)
                        cells[key(ix, iy)].push_back(s);
            }
            auto orient = [&](std::uint32_t a, std::uint32_t b, std::uint32_t c)
            {
                std::int64_t const v =
                    (K(b, 0) - K(a, 0)) * (K(c, 1) - K(a, 1)) - (K(b, 1) - K(a, 1)) * (K(c, 0) - K(a, 0));
                return v > 0 ? 1 : v < 0 ? -1 : 0;
            };
            auto F = [&](std::uint32_t p) { return &stage.points[std::size_t(p) * 3]; };
            auto orientF = [&](std::uint32_t a, std::uint32_t b, std::uint32_t c)
            { return MeshStage::orient2d(F(a), F(b), F(c)); };
            auto cross = [](auto const& turn, S const& s, S const& t)
            { return turn(s.a, s.b, t.a) * turn(s.a, s.b, t.b) < 0 && turn(t.a, t.b, s.a) * turn(t.a, t.b, s.b) < 0; };
            // p on one line with seg's float32 ends and strictly between them (differences of floats are exact in
            // doubles)
            auto insideF = [&](S const& seg, std::uint32_t p)
            {
                if (orientF(seg.a, seg.b, p) != 0)
                    return false;
                float const* a = F(seg.a);
                float const* b = F(seg.b);
                float const* c = F(p);
                double const bx = double(b[0]) - double(a[0]);
                double const by = double(b[1]) - double(a[1]);
                double const along = (double(c[0]) - double(a[0])) * bx + (double(c[1]) - double(a[1])) * by;
                return along > 0.0 && along < bx * bx + by * by;
            };
            std::set<std::pair<std::uint32_t, std::uint32_t>> tested;
            for (auto const& [cell, list] : cells)
                for (std::size_t i = 0; i < list.size(); ++i)
                    for (std::size_t j = i + 1; j < list.size(); ++j)
                    {
                        S const& s = segs[list[i]];
                        S const& t = segs[list[j]];
                        if (!tested.insert({ std::min(list[i], list[j]), std::max(list[i], list[j]) }).second)
                            continue;
                        bool const share = s.a == t.a || s.a == t.b || s.b == t.a || s.b == t.b;
                        if (!share && (cross(orient, s, t) || cross(orientF, s, t)))
                        {
                            ++check.crossings;
                            note("piece " + std::to_string(pi) + ": segments " + std::to_string(s.a) + "-" +
                                 std::to_string(s.b) + " and " + std::to_string(t.a) + "-" + std::to_string(t.b) +
                                 " cross");
                            // where the two lines meet
                            float const* a = F(s.a);
                            float const* b = F(s.b);
                            float const* e = F(t.a);
                            float const* g = F(t.b);
                            double const rx = double(b[0]) - double(a[0]);
                            double const ry = double(b[1]) - double(a[1]);
                            double const qx = double(g[0]) - double(e[0]);
                            double const qy = double(g[1]) - double(e[1]);
                            double const den = rx * qy - ry * qx;
                            double const along =
                                den != 0.0
                                    ? ((double(e[0]) - double(a[0])) * qy - (double(e[1]) - double(a[1])) * qx) / den
                                    : 0.0;
                            check.places.push_back({ double(a[0]) + along * rx, double(a[1]) + along * ry });
                        }
                        for (int w = 0; w < 2; ++w)
                        {
                            S const& seg = w ? t : s;
                            S const& o = w ? s : t;
                            for (std::uint32_t p : { o.a, o.b })
                            {
                                if (p == seg.a || p == seg.b)
                                    continue;
                                double const A[2] = { stage.points[seg.a * std::size_t(3)],
                                                      stage.points[seg.a * std::size_t(3) + 1] };
                                double const B[2] = { stage.points[seg.b * std::size_t(3)],
                                                      stage.points[seg.b * std::size_t(3) + 1] };
                                double const Pp[2] = { stage.points[p * std::size_t(3)],
                                                       stage.points[p * std::size_t(3) + 1] };
                                if (MeshStage::latticeInside(A, B, Pp, half) || insideF(seg, p))
                                {
                                    ++check.onSegment;
                                    note("piece " + std::to_string(pi) + ": point " + std::to_string(p) +
                                         " lies on segment " + std::to_string(seg.a) + "-" + std::to_string(seg.b));
                                    place(p);
                                }
                            }
                        }
                    }
            // a hole lies inside the outer loop and outside every other hole: where no two loops cross or touch
            // (the tests above), one point of the hole tells, by its winding number with the exact orient2d
            auto winding = [&](std::vector<std::uint32_t> const& loop, std::uint32_t p)
            {
                float const py = F(p)[1];
                int w = 0;
                for (std::size_t k = 0; k < loop.size(); ++k)
                {
                    std::uint32_t const a = loop[k];
                    std::uint32_t const b = loop[(k + 1) % loop.size()];
                    if (F(a)[1] <= py && F(b)[1] > py && orientF(a, b, p) > 0)
                        ++w;
                    else if (F(b)[1] <= py && F(a)[1] > py && orientF(a, b, p) < 0)
                        --w;
                }
                return w;
            };
            std::vector<std::array<float, 4>> box(piece.loops.size());
            for (std::size_t l = 0; l < piece.loops.size(); ++l)
            {
                float const* first = F(piece.loops[l][0]);
                box[l] = { first[0], first[1], first[0], first[1] };
                for (std::uint32_t q : piece.loops[l])
                {
                    box[l][0] = std::min(box[l][0], F(q)[0]);
                    box[l][1] = std::min(box[l][1], F(q)[1]);
                    box[l][2] = std::max(box[l][2], F(q)[0]);
                    box[l][3] = std::max(box[l][3], F(q)[1]);
                }
            }
            for (std::size_t l = 1; l < piece.loops.size(); ++l)
            {
                std::uint32_t const p = piece.loops[l][0];
                float const px = F(p)[0];
                float const py = F(p)[1];
                for (std::size_t o = 0; o < piece.loops.size(); ++o)
                {
                    if (o == l)
                        continue;
                    bool const in = px >= box[o][0] && px <= box[o][2] && py >= box[o][1] && py <= box[o][3] &&
                                    winding(piece.loops[o], p) != 0;
                    if (in == (o == 0))
                        continue;
                    ++check.nested;
                    note("piece " + std::to_string(pi) + ": hole " + std::to_string(l) +
                         (o ? " lies inside hole " + std::to_string(o) : std::string(" lies outside the outer loop")));
                    place(p);
                }
            }
        }
        // two pieces that share a point p and a point q next to p in a loop of either do not both lie on the left
        // of p to q, or stage 5 holds that edge twice (overlapsOf; the bound after step 10 leaves none)
        for (Overlap const& o : overlapsOf(stage))
        {
            ++check.overlapping;
            note("pieces " + std::to_string(o.x) + " and " + std::to_string(o.y) + " both hold the edge from point " +
                 std::to_string(o.at) + " to " + std::to_string(o.q));
            place(o.at);
        }
        return check;
    }

    // at a fault (two pieces at a point p and a point q), one side takes a copy of p or of q: of the four, the
    // move that unlinks the shorter borders (p before q, then the later side if equal); one move per point and
    // round, eight rounds at most. Counted: points, the pieces' overlap seen from above (once per pair, whole
    // pieces: an upper bound), the first point, and at the end the links lost by place as stage-check counts
    // them (an edge's sides paired off; a pair of other points is lost: where two pieces lie on one side of a
    // third's border, only one of them keeps the link)
    void separateOverlaps(Stage& st, Stats& stats)
    {
        std::set<std::pair<std::uint32_t, std::uint32_t>> pairs;
        for (int round = 0; round < 8; ++round)
        {
            std::vector<Overlap> const found = overlapsOf(st);
            if (found.empty())
                break;
            std::map<std::pair<std::uint32_t, std::uint32_t>, std::uint32_t> owner; // directed edge: its piece
            for (std::uint32_t q = 0; q < st.pieces.size(); ++q)
                for (auto const& ids : st.pieces[q].loops)
                    for (std::size_t k = 0; k < ids.size(); ++k)
                        owner[{ ids[k], ids[(k + 1) % ids.size()] }] = q;
            auto length = [&](std::uint32_t a, std::uint32_t b)
            {
                double const dx = double(st.points[a * 3]) - double(st.points[b * 3]);
                double const dy = double(st.points[a * 3 + 1]) - double(st.points[b * 3 + 1]);
                return std::sqrt(dx * dx + dy * dy);
            };
            // the pieces linked to `from` at the point by a border held both ways, through any but `never`
            auto groupOf = [&](std::uint32_t from, std::uint32_t never, std::uint32_t at)
            {
                std::vector<std::uint32_t> group = { from };
                for (std::size_t g = 0; g < group.size(); ++g)
                    for (auto const& ids : st.pieces[group[g]].loops)
                        for (std::size_t k = 0; k < ids.size(); ++k)
                        {
                            std::uint32_t const a = ids[k];
                            std::uint32_t const b = ids[(k + 1) % ids.size()];
                            if (a != at && b != at)
                                continue;
                            auto const it = owner.find({ b, a });
                            if (it != owner.end() && it->second != never &&
                                std::find(group.begin(), group.end(), it->second) == group.end())
                                group.push_back(it->second);
                        }
                return group;
            };
            // the group's borders at the point with pieces outside it (yd): what moving it unlinks
            auto unlinks = [&](std::vector<std::uint32_t> const& group, std::uint32_t at)
            {
                double yards = 0.0;
                for (std::uint32_t piece : group)
                    for (auto const& ids : st.pieces[piece].loops)
                        for (std::size_t k = 0; k < ids.size(); ++k)
                        {
                            std::uint32_t const a = ids[k];
                            std::uint32_t const b = ids[(k + 1) % ids.size()];
                            if (a != at && b != at)
                                continue;
                            auto const it = owner.find({ b, a });
                            if (it != owner.end() && std::find(group.begin(), group.end(), it->second) == group.end())
                                yards += length(a, b);
                        }
                return yards;
            };
            auto holds = [&](std::uint32_t piece, std::uint32_t id)
            {
                for (auto const& ids : st.pieces[piece].loops)
                    if (std::find(ids.begin(), ids.end(), id) != ids.end())
                        return true;
                return false;
            };
            auto paths = [&](std::uint32_t piece)
            {
                C2::PathsD out;
                for (auto const& ids : st.pieces[piece].loops)
                {
                    C2::PathD path;
                    for (std::uint32_t id : ids)
                        path.push_back(C2::PointD(double(st.points[id * 3]), double(st.points[id * 3 + 1])));
                    out.push_back(path);
                }
                return out;
            };
            std::set<std::uint32_t> movedAt;
            for (Overlap const& o : found)
            {
                if (movedAt.count(o.at))
                    continue; // judged again in the next round
                // a move at another point may have parted the two already
                if (!holds(o.x, o.at) || !holds(o.y, o.at) || !holds(o.x, o.q) || !holds(o.y, o.q))
                    continue;
                // per point the side that unlinks less (the later if equal); q only if it has not moved
                std::uint32_t at = o.at;
                std::vector<std::uint32_t> moving;
                double cut = 0.0;
                for (std::uint32_t const pt : { o.at, o.q })
                {
                    if (pt == o.q && movedAt.count(o.q))
                        continue;
                    std::vector<std::uint32_t> ofX = groupOf(o.x, o.y, pt);
                    std::vector<std::uint32_t> ofY = groupOf(o.y, o.x, pt);
                    double const cutX = unlinks(ofX, pt);
                    double const cutY = unlinks(ofY, pt);
                    if (pt == o.at || std::min(cutX, cutY) < cut)
                    {
                        at = pt;
                        cut = std::min(cutX, cutY);
                        moving = cutX < cutY ? std::move(ofX) : std::move(ofY);
                    }
                }
                movedAt.insert(at);
                std::uint32_t const own = std::uint32_t(st.flags.size());
                for (int c = 0; c < 3; ++c)
                    st.points.push_back(st.points[std::size_t(at) * 3 + std::size_t(c)]);
                st.flags.push_back(st.flags[at]);
                // the moved pieces' edges at the point keep their owners under the new point
                for (std::uint32_t piece : moving)
                    for (auto& ids : st.pieces[piece].loops)
                    {
                        for (std::size_t k = 0; k < ids.size(); ++k)
                        {
                            std::uint32_t const a = ids[k];
                            std::uint32_t const b = ids[(k + 1) % ids.size()];
                            if (a != at && b != at)
                                continue;
                            auto const it = owner.find({ a, b });
                            if (it != owner.end() && it->second == piece)
                                owner.erase(it);
                            owner[{ a == at ? own : a, b == at ? own : b }] = piece;
                        }
                        std::replace(ids.begin(), ids.end(), at, own);
                    }
                if (!stats.overlapPoints)
                {
                    stats.overlapX = double(st.points[std::size_t(own) * 3]);
                    stats.overlapY = double(st.points[std::size_t(own) * 3 + 1]);
                    stats.overlapZ = double(st.points[std::size_t(own) * 3 + 2]);
                }
                ++stats.overlapPoints;
                if (pairs.insert({ o.x, o.y }).second)
                    stats.overlapArea += C2::Area(C2::Intersect(paths(o.x), paths(o.y), C2::FillRule::NonZero, 4));
            }
        }
        if (!pairs.empty())
        {
            std::vector<std::set<std::uint32_t>> piecesAt(st.flags.size());
            for (std::uint32_t q = 0; q < st.pieces.size(); ++q)
                for (auto const& ids : st.pieces[q].loops)
                    for (std::uint32_t id : ids)
                        piecesAt[id].insert(q);
            for (std::size_t id = 0; id < st.flags.size(); ++id)
                st.flags[id] = std::uint8_t((st.flags[id] & ~MeshStage::POINT_JUNCTION) |
                                            (piecesAt[id].size() >= 3 ? MeshStage::POINT_JUNCTION : 0));
            stats.points = st.flags.size();
            // the links lost: per edge of two places (the float32 bits) its holders by way round; the ways pair
            // off as far as they can, a pair of the same two points is linked, the other pairs are lost
            using Place = std::array<std::uint32_t, 3>;
            auto placeOf = [&](std::uint32_t id)
            {
                Place b;
                std::memcpy(b.data(), &st.points[std::size_t(id) * 3], sizeof(b));
                return b;
            };
            struct Holder
            {
                bool forward;
                std::pair<std::uint32_t, std::uint32_t> ids;
            };
            std::map<std::pair<Place, Place>, std::vector<Holder>> holders;
            for (auto const& piece : st.pieces)
                for (auto const& ids : piece.loops)
                    for (std::size_t k = 0; k < ids.size(); ++k)
                    {
                        std::uint32_t const a = ids[k];
                        std::uint32_t const b = ids[(k + 1) % ids.size()];
                        Place const pa = placeOf(a);
                        Place const pb = placeOf(b);
                        bool const forward = pa < pb;
                        holders[forward ? std::make_pair(pa, pb) : std::make_pair(pb, pa)].push_back(
                            { forward, { std::min(a, b), std::max(a, b) } });
                    }
            for (auto const& [edge, hs] : holders)
            {
                if (hs.size() < 2)
                    continue;
                std::vector<std::pair<std::uint32_t, std::uint32_t>> back;
                std::size_t ahead = 0;
                for (Holder const& h : hs)
                    if (h.forward)
                        ++ahead;
                    else
                        back.push_back(h.ids);
                std::size_t linked = 0;
                for (Holder const& h : hs)
                {
                    if (!h.forward)
                        continue;
                    auto const it = std::find(back.begin(), back.end(), h.ids);
                    if (it == back.end())
                        continue;
                    back.erase(it);
                    ++linked;
                }
                std::size_t const lost = std::min(ahead, hs.size() - ahead) - linked;
                if (!lost)
                    continue;
                float x0 = 0.0f;
                float y0 = 0.0f;
                float x1 = 0.0f;
                float y1 = 0.0f;
                std::memcpy(&x0, &edge.first[0], sizeof(x0));
                std::memcpy(&y0, &edge.first[1], sizeof(y0));
                std::memcpy(&x1, &edge.second[0], sizeof(x1));
                std::memcpy(&y1, &edge.second[1], sizeof(y1));
                stats.overlapLinksLost += lost;
                stats.overlapUnlinked += double(lost) * std::hypot(double(x1) - double(x0), double(y1) - double(y0));
            }
        }
    }

    bool runStage(std::string const& set, int map, std::vector<std::pair<int, int>> const& tiles, Params const& params,
                  double (*peakMegabytes)())
    {
        using Clock = std::chrono::steady_clock;
        auto since = [](Clock::time_point from) { return std::chrono::duration<double>(Clock::now() - from).count(); };
        struct Loaded
        {
            std::shared_ptr<FaceFile> faces;
            std::shared_ptr<Classes> classes;
            std::string error; // a file that is there but refused
        };
        std::map<std::pair<int, int>, Loaded> cache;
        auto bytesOf = [](std::string const& path, std::vector<char>& bytes)
        {
            std::ifstream file(path, std::ios::binary);
            if (!file)
                return false;
            bytes.assign((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
            return true;
        };
        auto load = [&](int xx, int yy) -> Loaded const&
        {
            auto const it = cache.find({ xx, yy });
            if (it != cache.end())
                return it->second;
            Loaded& loaded = cache[{ xx, yy }];
            std::string const name = MeshFaces::fileName(map, xx, yy);
            std::string const path = set + "/faces/" + name;
            std::vector<char> bytes;
            if (!bytesOf(path, bytes))
                return loaded;
            auto faces = std::make_shared<FaceFile>();
            std::string error;
            if (!MeshFaces::parse(reinterpret_cast<std::uint8_t const*>(bytes.data()), bytes.size(), *faces, error))
            {
                loaded.error = path + ": " + error;
                return loaded;
            }
            std::string const cpath = set + "/classes/" + MeshClasses::fileName(map, xx, yy);
            if (!bytesOf(cpath, bytes))
            {
                loaded.error = cpath + ": missing";
                return loaded;
            }
            auto classes = std::make_shared<Classes>();
            if (!MeshClasses::parse(reinterpret_cast<std::uint8_t const*>(bytes.data()), bytes.size(), *classes,
                                    error) ||
                !MeshClasses::matches(*classes, *faces, error))
            {
                loaded.error = cpath + ": " + error;
                return loaded;
            }
            loaded.faces = faces;
            loaded.classes = classes;
            return loaded;
        };

        bool ok = true;
        std::string report;
        Stats sum;
        std::vector<Stats::WaterPlace> waterPlaces;
        double seconds = 0.0;
        std::uint64_t failedChecks = 0;
        std::string const outDir = set + "/pieces";
        for (auto const& [xx, yy] : tiles)
        {
            Clock::time_point const start = Clock::now();
            std::string const name = MeshStage::fileName(map, xx, yy).substr(0, 7);
            if (cache.size() > 18)
                for (auto it = cache.begin(); it != cache.end();)
                {
                    bool const keep = std::abs(it->first.first - xx) <= 1 && std::abs(it->first.second - yy) <= 1;
                    it = keep ? std::next(it) : cache.erase(it);
                }
            Loaded const own = load(xx, yy);
            if (!own.faces)
            {
                std::printf("pieces %s: REFUSED %s\n", name.c_str(),
                            own.error.empty() ? "no face file" : own.error.c_str());
                ok = false;
                continue;
            }
            Input in;
            in.own = { own.faces.get(), own.classes.get() };
            in.params = params;
            std::string refused;
            std::vector<Loaded> around;
            for (int dx = -1; dx <= 1; ++dx)
                for (int dy = -1; dy <= 1; ++dy)
                {
                    if (!dx && !dy)
                        continue;
                    Loaded const l = load(xx + dx, yy + dy);
                    if (!l.error.empty() && refused.empty())
                        refused = l.error;
                    if (l.faces)
                    {
                        around.push_back(l);
                        in.around.push_back({ l.faces.get(), l.classes.get() });
                    }
                }
            if (!refused.empty())
            {
                std::printf("pieces %s: REFUSED %s\n", name.c_str(), refused.c_str());
                ok = false;
                continue;
            }
            double const loadSeconds = since(start);
            Clock::time_point const buildStart = Clock::now();
            Result result;
            build(in, result);
            double const buildSeconds = since(buildStart);
            Check const check = checkLoops(result.stage, params.cell * 0.5);
            std::error_code made;
            std::filesystem::create_directories(outDir, made);
            std::string error;
            bool const written =
                MeshStage::writeFile(outDir + "/" + MeshStage::fileName(map, xx, yy), result.stage, error);
            Stats const& s = result.stats;
            double const total = since(start);
            seconds += total;
            std::printf(
                "pieces %s: %llu pieces (%llu ground, %llu steep, %llu liquid), %llu points, %llu "
                "faces read; rows %llu: %llu "
                "one piece, %llu cut, %llu two pieces; moves %llu (%llu refused), gaps "
                "%llu, small %llu; "
                "check %s; %.1f s (load %.1f, build %.1f), peak %.0f MB%s%s\n",
                name.c_str(), (unsigned long long)s.pieces, (unsigned long long)s.piecesGround,
                (unsigned long long)s.piecesSteep, (unsigned long long)s.piecesWater, (unsigned long long)s.points,
                (unsigned long long)s.faces, (unsigned long long)s.rows, (unsigned long long)s.rowsOnePiece,
                (unsigned long long)s.rowsCut, (unsigned long long)s.rowsTwoPieces, (unsigned long long)s.moves,
                (unsigned long long)s.movesRefused, (unsigned long long)s.gapPairs, (unsigned long long)s.smallGroups,
                check.Ok() ? "ok" : ("FAILED: " + check.first).c_str(), total, loadSeconds, buildSeconds,
                peakMegabytes ? peakMegabytes() : 0.0, written ? "" : "; NOT WRITTEN: ", written ? "" : error.c_str());
            std::printf("pieces %s: joined floors: %llu share a border at the row, %llu elsewhere; apart %llu touch, "
                        "%llu overlap, %llu gap; no piece %llu; other tile %llu; floor small %llu, liquid %llu, "
                        "other %llu; check: crossings %llu, on segment %llu, shared points %llu, double places %llu, "
                        "overlapping %llu; "
                        "traced: %llu, %llu, %llu, %llu; union: %llu splits, %llu inside, %llu left, %llu unbalanced; "
                        "pinches %llu (one fan %llu, rounds out %llu); folded loops %llu (%.1f sq yd); slits %llu "
                        "(%.1f sq yd), orphan holes %llu (%.1f sq yd)\n",
                        name.c_str(), (unsigned long long)s.rowsSharedNear, (unsigned long long)s.rowsSharedFar,
                        (unsigned long long)s.rowsApartTouch, (unsigned long long)s.rowsApartOverlap,
                        (unsigned long long)s.rowsApartGap, (unsigned long long)s.rowsNoPiece,
                        (unsigned long long)s.rowsOtherTile, (unsigned long long)s.rowsFloorSmall,
                        (unsigned long long)s.rowsFloorLiquid, (unsigned long long)s.rowsFloorOther,
                        (unsigned long long)check.crossings, (unsigned long long)check.onSegment,
                        (unsigned long long)check.sharedPoints, (unsigned long long)check.doublePlaces,
                        (unsigned long long)check.overlapping, (unsigned long long)s.tracedCrossings,
                        (unsigned long long)s.tracedOnSegment, (unsigned long long)s.tracedShared,
                        (unsigned long long)s.tracedDouble, (unsigned long long)s.unionSplits,
                        (unsigned long long)s.unionInside, (unsigned long long)s.unionLeft,
                        (unsigned long long)s.borderUnbalanced, (unsigned long long)s.pinches,
                        (unsigned long long)s.pinchesOneWedge, (unsigned long long)s.pinchRoundsOut,
                        (unsigned long long)s.loopsFolded, s.areaFolded, (unsigned long long)s.slits, s.slitArea,
                        (unsigned long long)s.orphanHoles, s.orphanHoleArea);
            std::printf(
                "pieces %s: risers %llu here, %llu elsewhere, cut %llu touch, %llu overlap, %llu gap (0.5 yd and "
                "wider: %llu, %llu, cut %llu, %llu, %llu); floor pairs %llu here, %llu elsewhere, cut %llu "
                "touch, %llu overlap, %llu gap (1.06 yd and wider: %llu, %llu, cut %llu, %llu, %llu; overlap "
                "to the margin %llu, deeper %llu; gap to %.2f %llu, to the margin %llu, wider %llu)\n",
                name.c_str(), (unsigned long long)s.risersBy[0], (unsigned long long)s.risersBy[1],
                (unsigned long long)s.risersBy[2], (unsigned long long)s.risersBy[3], (unsigned long long)s.risersBy[4],
                (unsigned long long)s.risersWideBy[0], (unsigned long long)s.risersWideBy[1],
                (unsigned long long)s.risersWideBy[2], (unsigned long long)s.risersWideBy[3],
                (unsigned long long)s.risersWideBy[4], (unsigned long long)s.pairsBy[0],
                (unsigned long long)s.pairsBy[1], (unsigned long long)s.pairsBy[2], (unsigned long long)s.pairsBy[3],
                (unsigned long long)s.pairsBy[4], (unsigned long long)s.pairsWideBy[0],
                (unsigned long long)s.pairsWideBy[1], (unsigned long long)s.pairsWideBy[2],
                (unsigned long long)s.pairsWideBy[3], (unsigned long long)s.pairsWideBy[4],
                (unsigned long long)s.pairsWideCutBins[0], (unsigned long long)s.pairsWideCutBins[1], params.gap,
                (unsigned long long)s.pairsWideCutBins[2], (unsigned long long)s.pairsWideCutBins[3],
                (unsigned long long)s.pairsWideCutBins[4]);
            for (std::string const& text : s.traceList)
                std::printf("pieces %s: trace: %s\n", name.c_str(), text.c_str());
            for (std::string const& text : s.cutList)
                std::printf("pieces %s: %s\n", name.c_str(), text.c_str());
            for (Stats::WaterPlace const& w : s.waterPlaces)
            {
                std::printf("pieces %s: water %s %.1f sq yd at %.1f %.1f %.1f, rising to %.1f yd\n", name.c_str(),
                            WaterKind(w.kind), w.area, w.x, w.y, w.z, w.rise);
                waterPlaces.push_back(w);
            }
            for (int k = 0; k < 6; ++k)
            {
                if (k < 5)
                {
                    sum.risersBy[k] += s.risersBy[k];
                    sum.risersWideBy[k] += s.risersWideBy[k];
                    sum.pairsBy[k] += s.pairsBy[k];
                    sum.pairsWideBy[k] += s.pairsWideBy[k];
                }
                sum.pairsWideCutBins[k] += s.pairsWideCutBins[k];
            }
            sum.rowsSharedNear += s.rowsSharedNear;
            sum.rowsSharedFar += s.rowsSharedFar;
            sum.rowsApartTouch += s.rowsApartTouch;
            sum.rowsApartOverlap += s.rowsApartOverlap;
            sum.rowsApartGap += s.rowsApartGap;
            sum.rowsNoPiece += s.rowsNoPiece;
            sum.rowsCovered += s.rowsCovered;
            sum.coverSliverMax = std::max(sum.coverSliverMax, s.coverSliverMax);
            sum.coverSliverPairs += s.coverSliverPairs;
            sum.rowsOtherTile += s.rowsOtherTile;
            sum.rowsFloorSmall += s.rowsFloorSmall;
            sum.rowsFloorLiquid += s.rowsFloorLiquid;
            sum.rowsFloorOther += s.rowsFloorOther;
            sum.unionSplits += s.unionSplits;
            sum.unionInside += s.unionInside;
            sum.unionLeft += s.unionLeft;
            sum.borderUnbalanced += s.borderUnbalanced;
            sum.tracedCrossings += s.tracedCrossings + s.tracedOnSegment + s.tracedShared + s.tracedDouble;
            sum.pinches += s.pinches;
            sum.loopsFolded += s.loopsFolded;
            sum.slits += s.slits;
            sum.slitArea += s.slitArea;
            sum.orphanHoles += s.orphanHoles;
            sum.orphanHoleArea += s.orphanHoleArea;
            sum.areaFolded += s.areaFolded;
            if (!check.Ok() || !written)
            {
                ok = false;
                ++failedChecks;
            }
            report += name + " " + s.Json() + "\n";
            sum.pieces += s.pieces;
            sum.points += s.points;
            sum.rows += s.rows;
            sum.rowsOnePiece += s.rowsOnePiece;
            sum.rowsCut += s.rowsCut;
            sum.rowsTwoPieces += s.rowsTwoPieces;
            sum.moves += s.moves;
            sum.movesRefused += s.movesRefused;
            sum.smallGroups += s.smallGroups;
            sum.stepNoJoin += s.stepNoJoin;
            sum.clustersAlone += s.clustersAlone;
            sum.piecesBefore += s.piecesBefore;
            sum.pointsBefore += s.pointsBefore;
            sum.straightChains += s.straightChains;
            sum.straightKept += s.straightKept;
            sum.straightLost += s.straightLost;
            sum.straightGained += s.straightGained;
            sum.marginPieces += s.marginPieces;
            sum.marginParts += s.marginParts;
            sum.marginArea += s.marginArea;
            sum.marginKeptArea += s.marginKeptArea;
            sum.marginRefused += s.marginRefused;
            for (int k = 0; k < 6; ++k)
                sum.marginRefusedBy[k] += s.marginRefusedBy[k];
            sum.marginWider += s.marginWider;
            sum.marginSpared += s.marginSpared;
            sum.marginSparedPlaces += s.marginSparedPlaces;
            sum.marginSparedArea += s.marginSparedArea;
            sum.obstacleFaces += s.obstacleFaces;
            sum.obstacleFloors += s.obstacleFloors;
            sum.obstacleGone += s.obstacleGone;
            sum.obstacleArea += s.obstacleArea;
            sum.passedFaces += s.passedFaces;
            sum.headFaces += s.headFaces;
            sum.headFloors += s.headFloors;
            sum.headGone += s.headGone;
            sum.headCrossCuts += s.headCrossCuts;
            sum.headArea += s.headArea;
            sum.headTerrainArea += s.headTerrainArea;
            if (!sum.overlapPoints && s.overlapPoints)
            {
                sum.overlapX = s.overlapX;
                sum.overlapY = s.overlapY;
                sum.overlapZ = s.overlapZ;
            }
            sum.overlapPoints += s.overlapPoints;
            sum.overlapArea += s.overlapArea;
            sum.overlapUnlinked += s.overlapUnlinked;
            sum.overlapLinksLost += s.overlapLinksLost;
            sum.ceilingEdges += s.ceilingEdges;
            sum.marginRefusedArea += s.marginRefusedArea;
            sum.narrowPieces += s.narrowPieces;
            sum.narrowArea += s.narrowArea;
            sum.joinsBefore += s.joinsBefore;
            sum.joinsAfter += s.joinsAfter;
            sum.joinsGone += s.joinsGone;
            sum.joinsSplit += s.joinsSplit;
            sum.steepPoints += s.steepPoints;
            sum.steepPlainEdges += s.steepPlainEdges;
            sum.steepPlainLength += s.steepPlainLength;
            sum.gapArea += s.gapArea;
            sum.joinArea += s.joinArea;
            sum.edgePoints += s.edgePoints;
            sum.edgeAcross += s.edgeAcross;
            sum.piecesSteep += s.piecesSteep;
            sum.areaGround += s.areaGround;
            sum.areaSteep += s.areaSteep;
            sum.piecesWater += s.piecesWater;
            sum.areaWater += s.areaWater;
            sum.waterFloorFaces += s.waterFloorFaces;
            sum.waterCutFaces += s.waterCutFaces;
            sum.waterGone += s.waterGone;
            sum.waterKeptArea += s.waterKeptArea;
            sum.waterFloorArea += s.waterFloorArea;
            sum.waterTerrainArea += s.waterTerrainArea;
            sum.smallArea += s.smallArea;
            sum.areaDropped += s.areaDropped;
            sum.coverArea += s.coverArea + s.coverDroppedArea + s.coverSliverArea + s.pinchCutArea;
            sum.areaHidden += s.areaHidden;
            sum.areaLiquid += s.areaLiquid;
            sum.areaSteepLeft += s.areaSteepLeft;
            sum.areaRule6 += s.areaRule6;
        }
        char line[2048];
        std::snprintf(
            line, sizeof(line),
            "sum: %zu tiles, %llu pieces, %llu points; rows %llu: %llu one piece, "
            "%llu cut, %llu two pieces; "
            "moves %llu (%llu refused); small groups %llu; step edges without a join "
            "%llu; lone clusters "
            "%llu; joined floors: %llu share a border at the row, %llu elsewhere; apart %llu touch, %llu "
            "overlap, %llu gap; no piece %llu, covered %llu; largest sliver %.2f sq yd, sliver pairs %llu; other tile "
            "%llu; floor small "
            "%llu, liquid %llu, other %llu; "
            "union %llu splits, %llu inside, %llu left, %llu unbalanced; traced faults %llu; pinches %llu; "
            "folded loops %llu (%.1f sq yd); slits %llu (%.1f sq yd), orphan holes %llu (%.1f sq yd); checks "
            "failed %llu; risers %llu here, %llu elsewhere, cut "
            "%llu touch, %llu overlap, %llu gap (0.5 yd and wider: %llu, %llu, cut %llu, %llu, %llu); "
            "floor pairs %llu here, %llu elsewhere, cut %llu touch, %llu overlap, %llu gap (1.06 yd and "
            "wider: %llu, %llu, cut %llu, %llu, %llu; overlap to the margin %llu, deeper %llu; gap to the "
            "gap %llu, to the margin %llu, wider %llu)",
            tiles.size(), (unsigned long long)sum.pieces, (unsigned long long)sum.points, (unsigned long long)sum.rows,
            (unsigned long long)sum.rowsOnePiece, (unsigned long long)sum.rowsCut,
            (unsigned long long)sum.rowsTwoPieces, (unsigned long long)sum.moves, (unsigned long long)sum.movesRefused,
            (unsigned long long)sum.smallGroups, (unsigned long long)sum.stepNoJoin,
            (unsigned long long)sum.clustersAlone, (unsigned long long)sum.rowsSharedNear,
            (unsigned long long)sum.rowsSharedFar, (unsigned long long)sum.rowsApartTouch,
            (unsigned long long)sum.rowsApartOverlap, (unsigned long long)sum.rowsApartGap,
            (unsigned long long)sum.rowsNoPiece, (unsigned long long)sum.rowsCovered, sum.coverSliverMax,
            (unsigned long long)sum.coverSliverPairs, (unsigned long long)sum.rowsOtherTile,
            (unsigned long long)sum.rowsFloorSmall, (unsigned long long)sum.rowsFloorLiquid,
            (unsigned long long)sum.rowsFloorOther, (unsigned long long)sum.unionSplits,
            (unsigned long long)sum.unionInside, (unsigned long long)sum.unionLeft,
            (unsigned long long)sum.borderUnbalanced, (unsigned long long)sum.tracedCrossings,
            (unsigned long long)sum.pinches, (unsigned long long)sum.loopsFolded, sum.areaFolded,
            (unsigned long long)sum.slits, sum.slitArea, (unsigned long long)sum.orphanHoles, sum.orphanHoleArea,
            (unsigned long long)failedChecks, (unsigned long long)sum.risersBy[0], (unsigned long long)sum.risersBy[1],
            (unsigned long long)sum.risersBy[2], (unsigned long long)sum.risersBy[3],
            (unsigned long long)sum.risersBy[4], (unsigned long long)sum.risersWideBy[0],
            (unsigned long long)sum.risersWideBy[1], (unsigned long long)sum.risersWideBy[2],
            (unsigned long long)sum.risersWideBy[3], (unsigned long long)sum.risersWideBy[4],
            (unsigned long long)sum.pairsBy[0], (unsigned long long)sum.pairsBy[1], (unsigned long long)sum.pairsBy[2],
            (unsigned long long)sum.pairsBy[3], (unsigned long long)sum.pairsBy[4],
            (unsigned long long)sum.pairsWideBy[0], (unsigned long long)sum.pairsWideBy[1],
            (unsigned long long)sum.pairsWideBy[2], (unsigned long long)sum.pairsWideBy[3],
            (unsigned long long)sum.pairsWideBy[4], (unsigned long long)sum.pairsWideCutBins[0],
            (unsigned long long)sum.pairsWideCutBins[1], (unsigned long long)sum.pairsWideCutBins[2],
            (unsigned long long)sum.pairsWideCutBins[3], (unsigned long long)sum.pairsWideCutBins[4]);
        // the seconds only in the printed line: two runs write the same report
        std::printf("pieces %s; %.1f s\n", line, seconds);
        char lineB[2048];
        std::snprintf(
            lineB, sizeof(lineB),
            "sum b: pieces %llu before the margin, %llu after; points %llu, %llu; chains straightened %llu, kept "
            "within the snap %llu; straightening took %.1f sq yd, gave %.1f; margin: %llu pieces cut into %llu, "
            "%.1f sq yd gone, %.1f kept beside a piece or the box; narrow: %llu pieces gone, %.1f sq yd; cut a "
            "lattice step wider %llu; left round a fault %llu pieces (%llu places, %.1f sq yd); "
            "refused %llu (%.1f sq yd; a loop of no area %llu, shared point %llu, double "
            "place %llu, crossing %llu, on "
            "segment %llu, nested hole %llu); joins before %llu, after %llu, a floor gone %llu, parted "
            "%llu; steep %llu pieces, "
            "%llu points, %.1f sq yd, steep/plain edges %llu, %.1f yd; ground %.1f sq yd; lost: small groups %.1f, "
            "dropped faces %.1f, cover cut %.1f, folded %.1f; faces: under liquid %.1f, liquid %.1f; steep left "
            "%.1f; rule 6 %.1f",
            (unsigned long long)sum.piecesBefore, (unsigned long long)sum.pieces, (unsigned long long)sum.pointsBefore,
            (unsigned long long)sum.points, (unsigned long long)sum.straightChains,
            (unsigned long long)sum.straightKept, sum.straightLost, sum.straightGained,
            (unsigned long long)sum.marginPieces, (unsigned long long)sum.marginParts, sum.marginArea,
            sum.marginKeptArea, (unsigned long long)sum.narrowPieces, sum.narrowArea,
            (unsigned long long)sum.marginWider, (unsigned long long)sum.marginSpared,
            (unsigned long long)sum.marginSparedPlaces, sum.marginSparedArea, (unsigned long long)sum.marginRefused,
            sum.marginRefusedArea, (unsigned long long)sum.marginRefusedBy[0],
            (unsigned long long)sum.marginRefusedBy[1], (unsigned long long)sum.marginRefusedBy[2],
            (unsigned long long)sum.marginRefusedBy[3], (unsigned long long)sum.marginRefusedBy[4],
            (unsigned long long)sum.marginRefusedBy[5], (unsigned long long)sum.joinsBefore,
            (unsigned long long)sum.joinsAfter, (unsigned long long)sum.joinsGone, (unsigned long long)sum.joinsSplit,
            (unsigned long long)sum.piecesSteep, (unsigned long long)sum.steepPoints, sum.areaSteep,
            (unsigned long long)sum.steepPlainEdges, sum.steepPlainLength, sum.areaGround, sum.smallArea,
            sum.areaDropped, sum.coverArea, sum.areaFolded, sum.areaHidden, sum.areaLiquid, sum.areaSteepLeft,
            sum.areaRule6);
        std::printf("pieces %s\n", lineB);
        char lineC[1300];
        std::snprintf(
            lineC, sizeof(lineC),
            "sum obstacles: %llu faces of class none cut %llu floor faces (%llu whole), %.1f sq yd; "
            "%llu faces a connection passes; head room: %llu ceilings cut %llu floor faces (%llu whole), "
            "%.1f sq yd (%.1f of a model's floor under terrain), %llu cuts where two cross, %llu open edges "
            "along a ceiling; pieces overlapping at a shared point: %llu points of their own, %.1f sq yd kept, "
            "%llu links lost (%.1f yd), the first at %.1f %.1f %.1f; liquid: %llu pieces, %.1f sq yd; a liquid's "
            "surface cut %llu floor faces under it, %.1f sq yd; %llu liquid faces cut (%llu faces whole, both), %.1f "
            "sq yd under "
            "terrain; %.1f sq yd kept where a layer lies between",
            (unsigned long long)sum.obstacleFaces, (unsigned long long)sum.obstacleFloors,
            (unsigned long long)sum.obstacleGone, sum.obstacleArea, (unsigned long long)sum.passedFaces,
            (unsigned long long)sum.headFaces, (unsigned long long)sum.headFloors, (unsigned long long)sum.headGone,
            sum.headArea, sum.headTerrainArea, (unsigned long long)sum.headCrossCuts,
            (unsigned long long)sum.ceilingEdges, (unsigned long long)sum.overlapPoints, sum.overlapArea,
            (unsigned long long)sum.overlapLinksLost, sum.overlapUnlinked, sum.overlapX, sum.overlapY, sum.overlapZ,
            (unsigned long long)sum.piecesWater, sum.areaWater, (unsigned long long)sum.waterFloorFaces,
            sum.waterFloorArea, (unsigned long long)sum.waterCutFaces, (unsigned long long)sum.waterGone,
            sum.waterTerrainArea, sum.waterKeptArea);
        std::printf("pieces %s\n", lineC);
        char lineD[400];
        std::snprintf(lineD, sizeof(lineD),
                      "sum edges: %llu points on the tiles' edges, %llu of them across floor of a neighbour; bridged "
                      "gaps %llu, %.1f sq yd; join rows' risers %.1f sq yd",
                      (unsigned long long)sum.edgePoints, (unsigned long long)sum.edgeAcross,
                      (unsigned long long)sum.gapPairs, sum.gapArea, sum.joinArea);
        std::printf("pieces %s\n", lineD);
        // the run's largest places of the water cuts, five of each kind
        std::string lineE;
        std::stable_sort(waterPlaces.begin(), waterPlaces.end(),
                         [](Stats::WaterPlace const& x, Stats::WaterPlace const& y) { return x.area > y.area; });
        for (int kind = 0; kind < 3; ++kind)
        {
            int listed = 0;
            for (Stats::WaterPlace const& w : waterPlaces)
            {
                if (w.kind != kind || listed == 5)
                    continue;
                ++listed;
                char text[200];
                std::snprintf(text, sizeof(text), "sum water: %s %.1f sq yd at %.1f %.1f %.1f, rising to %.1f yd",
                              WaterKind(kind), w.area, w.x, w.y, w.z, w.rise);
                std::printf("pieces %s\n", text);
                lineE += std::string(text) + "\n";
            }
        }
        std::ofstream file(set + "/pieces-report.txt", std::ios::binary);
        file << report << line << "\n" << lineB << "\n" << lineC << "\n" << lineD << "\n" << lineE;
        return ok;
    }
} // namespace MMAP::MeshPieces
