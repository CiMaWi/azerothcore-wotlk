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

// The stage `pieces` (MeshPieces.h, pathing PA143): built faces and classes cut
// into tiles, merged into pieces.
//   1. a room of two triangles (4 points); a stair of 100 steps (one piece, 2
//   points a side); treads 0.01 yd apart
//      with no shared corner and length-0 rows; treads standing 0.1 yd off
//      their risers and nosings 0.1 yd over the tread below (moved, trimmed); a
//      stair across a tile's edge (both tiles write the same points on it);
//   2. a bridge over a road (two pieces); a ramp that winds over itself (cut);
//   planks 0.2 yd apart (one piece), a
//      wall 0.2 yd thick between two rooms (two), planks 0.35 yd apart (two),
//      heights 1.2 yd apart (two); squares touching at a corner (two pieces);
//      ground beside steep (two pieces sharing their border point for point);
//      ground beside steep with corners the other side lacks (shared point for
//      point); a ramp sunk 0.2 yd into the ground it rises from (the ground
//      gives way, one border); a seam 0.05 yd between floors of one level at a
//      row (moved);
//   3. marked risers: an overhanging one joined at its top by touch only, a
//   two-face cluster with no rows, a lone
//      one (counted); a hillside face a step over a floor with no row (joined,
//      counted);
//   4. small pieces: a floor of 1 sq yd that reaches nothing goes, one of 9 sq
//   yd and one at the tile's edge stay;
//   5. seeded: terrain of random heights and classes with platforms and walls
//   round a corner of four tiles: every
//      loop closed and crossing none, neighbours sharing their border point for
//      point, the same bytes whatever order the tiles round are given in and
//      over two runs.
// Run by the hub's tools/selftests.js (tests/selftests.json). Arguments: --seed
// N (the first of the 20 seeds).

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <map>
#include <set>
#include <string>
#include <tuple>
#include <vector>

#include "MeshClasses.h"
#include "MeshFaces.h"
#include "MeshPieces.h"
#include "MeshStage.h"

namespace
{
    using namespace MMAP;
    using MeshClasses::Classes;
    using MeshFaces::FaceFile;

    int passed = 0;
    int failed = 0;

    void check(bool ok, std::string const& what)
    {
        if (ok)
        {
            ++passed;
            return;
        }
        ++failed;
        std::cout << "FAIL " << what << "\n";
    }

    struct Rng
    {
        std::uint64_t state;

        explicit Rng(std::uint64_t seed) : state(seed * 6364136223846793005ull + 1442695040888963407ull) { }

        double Next()
        {
            state = state * 6364136223846793005ull + 1442695040888963407ull;
            return double(state >> 11) / double(1ull << 53);
        }

        double Range(double lo, double hi) { return lo + (hi - lo) * Next(); }
    };

    constexpr double GRID = 1600.0 / 3.0;
    constexpr std::uint8_t NONE = MeshFaces::CLASS_NONE;
    constexpr std::uint8_t STEEP = MeshFaces::CLASS_STEEP;
    constexpr std::uint8_t FLOOR = MeshFaces::CLASS_FLOOR;

    struct W
    {
        double x, y, z;
    };

    struct Ref
    {
        int tx = 0;
        int ty = 0;
        std::uint32_t at = 0;
    };

    // the faces of a case, each in the file of the tile that holds its centre
    struct Scene
    {
        std::map<std::pair<int, int>, std::pair<FaceFile, Classes>> tiles;

        std::pair<FaceFile, Classes>& TileAt(int tx, int ty)
        {
            auto& t = tiles[{ tx, ty }];
            t.first.map = 0;
            t.first.tileX = tx;
            t.first.tileY = ty;
            t.second.map = 0;
            t.second.tileX = tx;
            t.second.tileY = ty;
            return t;
        }

        Ref Add(W a, W b, W c, std::uint8_t slope, std::uint8_t final, std::uint8_t rule = 0,
                std::uint16_t mark = MeshClasses::NO_MARK, std::uint8_t flags = 0)
        {
            double const cx = (a.x + b.x + c.x) / 3.0;
            double const cy = (a.y + b.y + c.y) / 3.0;
            int const tx = int(std::floor(32.0 - cx / GRID));
            int const ty = int(std::floor(32.0 - cy / GRID));
            auto& [file, cls] = TileAt(tx, ty);
            std::uint32_t const at = std::uint32_t(file.origin.size());
            for (W const& w : { a, b, c })
            {
                file.tris.push_back(std::uint32_t(file.points.size() / 3));
                file.points.push_back(float(w.x));
                file.points.push_back(float(w.y));
                file.points.push_back(float(w.z));
            }
            file.origin.push_back(MeshFaces::ORIGIN_WMO);
            file.surface.push_back(0);
            file.cls.push_back(slope);
            file.rule.push_back(0);
            file.flags.push_back(flags);
            file.mark.push_back(MeshFaces::NO_MARK);
            file.owner.push_back(0);
            file.group.push_back(0);
            file.index.push_back(at);
            for (int e = 0; e < 3; ++e)
                file.neighbour.push_back(MeshFaces::EDGE_OPEN);
            cls.cls.push_back(final);
            cls.rcls.push_back(mark != MeshClasses::NO_MARK ? slope : final);
            cls.rule.push_back(rule);
            cls.mark.push_back(mark);
            cls.patch.push_back(MeshClasses::NO_PATCH);
            return { tx, ty, at };
        }

        // a level quad x0..x1, y0..y1 at z: two faces, the first returned
        Ref Quad(double x0, double y0, double x1, double y1, double z, std::uint8_t cls = FLOOR, std::uint8_t rule = 0,
                 std::uint8_t slope = 0xff)
        {
            std::uint8_t const s = slope == 0xff ? cls : slope;
            Ref const r = Add({ x0, y0, z }, { x1, y0, z }, { x1, y1, z }, s, cls, rule);
            Add({ x0, y0, z }, { x1, y1, z }, { x0, y1, z }, s, cls, rule);
            return r;
        }

        // a quad from the edge a-b at height z0 up to the edge c-d (above a and b at
        // z1)
        Ref Upright(W a, W b, W c, W d, std::uint8_t final = NONE, std::uint16_t mark = MeshClasses::NO_MARK)
        {
            Ref const r = Add(a, b, c, NONE, final, 0, mark);
            Add(a, c, d, NONE, final, 0, mark);
            return r;
        }

        void Row(Ref riser, Ref lower, Ref upper, double x0, double y0, double x1, double y1)
        {
            MeshClasses::Join j;
            j.riser = riser.at;
            j.lowerOwner = MeshFaces::terrainOwner(lower.tx, lower.ty);
            j.lowerFace = lower.at;
            j.upperOwner = MeshFaces::terrainOwner(upper.tx, upper.ty);
            j.upperFace = upper.at;
            j.x0 = float(x0);
            j.y0 = float(y0);
            j.x1 = float(x1);
            j.y1 = float(y1);
            TileAt(riser.tx, riser.ty).second.joins.push_back(j);
        }

        // part a's cases build without part b (straightening within the snap, no margin)
        static MeshPieces::Params PartA()
        {
            MeshPieces::Params params;
            params.finish = false;
            return params;
        }

        MeshPieces::Result Build(int tx, int ty, MeshPieces::Params const& params = PartA(), bool reverse = false)
        {
            MeshPieces::Input in;
            auto& own = TileAt(tx, ty);
            in.own = { &own.first, &own.second };
            for (auto& [key, t] : tiles)
                if (key != std::make_pair(tx, ty))
                    in.around.push_back({ &t.first, &t.second });
            if (reverse)
                std::reverse(in.around.begin(), in.around.end());
            in.params = params;
            MeshPieces::Result r;
            MeshPieces::build(in, r);
            return r;
        }
    };

    // the tile (32, 32) holds world x and y from -533.33 to 0; its middle is about
    // -266
    constexpr double MX = -266.0;
    constexpr double MY = -266.0;

    bool Valid(MeshPieces::Result const& r, std::string const& what)
    {
        MeshPieces::Check const c = MeshPieces::checkLoops(r.stage, 1.0 / 60.0);
        std::vector<std::uint8_t> bytes;
        std::string error;
        bool const ok = MeshStage::serialize(r.stage, bytes, error);
        check(c.Ok(), what + ": loops (" + c.first + ")");
        check(ok, what + ": the stage file (" + error + ")");
        return c.Ok() && ok;
    }

    std::size_t OuterPoints(MeshPieces::Result const& r)
    {
        std::size_t n = 0;
        for (auto const& p : r.stage.pieces)
            n += p.loops[0].size();
        return n;
    }

    // every edge with a piece across has its reverse in another piece
    bool Reciprocal(MeshPieces::Result const& r, std::string* where = nullptr)
    {
        std::set<std::tuple<std::uint32_t, std::uint32_t, std::size_t>> edges;
        for (std::size_t p = 0; p < r.stage.pieces.size(); ++p)
            for (auto const& loop : r.stage.pieces[p].loops)
                for (std::size_t k = 0; k < loop.size(); ++k)
                    edges.insert({ loop[k], loop[(k + 1) % loop.size()], p });
        for (std::size_t p = 0; p < r.stage.pieces.size(); ++p)
            for (std::size_t l = 0; l < r.stage.pieces[p].loops.size(); ++l)
            {
                auto const& loop = r.stage.pieces[p].loops[l];
                for (std::size_t k = 0; k < loop.size(); ++k)
                {
                    if (r.sides[p][l][k] != MeshPieces::SIDE_PIECE)
                        continue;
                    bool found = false;
                    for (std::size_t q = 0; q < r.stage.pieces.size() && !found; ++q)
                        found = q != p && edges.count({ loop[(k + 1) % loop.size()], loop[k], q });
                    if (!found)
                    {
                        if (where)
                        {
                            auto const& pts = r.stage.points;
                            std::size_t const u = loop[k] * std::size_t(3);
                            std::size_t const v = loop[(k + 1) % loop.size()] * std::size_t(3);
                            char text[200];
                            std::snprintf(text, sizeof(text), "piece %zu: %.3f %.3f to %.3f %.3f", p, pts[u],
                                          pts[u + 1], pts[v], pts[v + 1]);
                            *where = text;
                        }
                        return false;
                    }
                }
            }
        return true;
    }

    // walls round x0..x1, y0..y1 from zlo to zhi, and a top of class none
    void Box(Scene& s, double x0, double y0, double x1, double y1, double zlo, double zhi)
    {
        s.Upright({ x1, y0, zlo }, { x0, y0, zlo }, { x0, y0, zhi }, { x1, y0, zhi });
        s.Upright({ x1, y1, zlo }, { x1, y0, zlo }, { x1, y0, zhi }, { x1, y1, zhi });
        s.Upright({ x0, y1, zlo }, { x1, y1, zlo }, { x1, y1, zhi }, { x0, y1, zhi });
        s.Upright({ x0, y0, zlo }, { x0, y1, zlo }, { x0, y1, zhi }, { x0, y0, zhi });
        s.Quad(x0, y0, x1, y1, zhi, NONE);
    }

    std::size_t Holes(MeshPieces::Result const& r)
    {
        std::size_t n = 0;
        for (auto const& p : r.stage.pieces)
            n += p.loops.size() - 1;
        return n;
    }

    // part a of PA144: obstacles, with the margin (a stair with its risers under a
    // bot's height stays joined: "stair 100 with the margin")
    void CasesObstacles()
    {
        MeshPieces::Params const full;
        {
            Scene s;
            s.Quad(MX, MY, MX + 10, MY + 10, 0.0);
            Box(s, MX + 4.5, MY + 4.5, MX + 5.5, MY + 5.5, 0.0, 3.0);
            auto const r = s.Build(32, 32, full);
            Valid(r, "pillar in a room");
            check(r.stage.pieces.size() == 1 && Holes(r) == 1 && r.stage.pieces[0].loops[1].size() == 4,
                  "pillar in a room: one hole of 4 points (" + std::to_string(Holes(r)) + " holes, " +
                      std::to_string(Holes(r) ? r.stage.pieces[0].loops[1].size() : 0) + " points)");
        }
        {
            Scene s;
            s.Quad(MX, MY, MX + 15, MY + 10, 0.0);
            for (int i = 0; i < 10; ++i)
                Box(s, MX + 2 + i, MY + 5, MX + 2.2 + i, MY + 5.2, 0.0, 1.2);
            auto const r = s.Build(32, 32, full);
            Valid(r, "fence");
            std::size_t const pts = Holes(r) ? r.stage.pieces[0].loops[1].size() : 0;
            // one rectangle of 4 points is part b's (straightening); here: cut as one hole
            check(r.stage.pieces.size() == 1 && Holes(r) == 1 && r.stats.obstacleArea > 0.0,
                  "fence of 10 poles: cut, one hole (" + std::to_string(Holes(r)) + " holes, " + std::to_string(pts) +
                      " points)");
        }
        {
            Scene s;
            auto z = [](double x) { return 0.2 * (x - MX); };
            s.Add({ MX, MY, z(MX) }, { MX + 12, MY, z(MX + 12) }, { MX + 12, MY + 12, z(MX + 12) }, FLOOR, FLOOR);
            s.Add({ MX, MY, z(MX) }, { MX + 12, MY + 12, z(MX + 12) }, { MX, MY + 12, z(MX) }, FLOOR, FLOOR);
            double const cx = MX + 6;
            double const cy = MY + 6;
            double const zb = z(cx) - 2.0;
            double const zt = z(cx) + 2.0;
            W const b0 = { cx - 2, cy - 2, zb };
            W const b1 = { cx + 2, cy - 2, zb };
            W const b2 = { cx + 2, cy + 2, zb };
            W const b3 = { cx - 2, cy + 2, zb };
            W const t0 = { cx - 1, cy - 1, zt };
            W const t1 = { cx + 1, cy - 1, zt };
            W const t2 = { cx + 1, cy + 1, zt };
            W const t3 = { cx - 1, cy + 1, zt };
            s.Upright(b1, b0, t0, t1);
            s.Upright(b2, b1, t1, t2);
            s.Upright(b3, b2, t2, t3);
            s.Upright(b0, b3, t3, t0);
            auto const r = s.Build(32, 32, full);
            Valid(r, "rock in a slope");
            double x0 = 1e9;
            double x1 = -1e9;
            if (Holes(r) == 1)
                for (std::uint32_t id : r.stage.pieces[0].loops[1])
                {
                    x0 = std::min(x0, double(r.stage.points[id * std::size_t(3)]));
                    x1 = std::max(x1, double(r.stage.points[id * std::size_t(3)]));
                }
            // the cut line is about 3 yd wide, the buried foot 4: the hole is the cut line and the margin
            check(Holes(r) == 1 && x1 - x0 > 3.5 && x1 - x0 < 4.6,
                  "rock sunk in a slope: cut from the cut line (" + std::to_string(x1 - x0) + " yd wide)");
        }
        {
            Scene s;
            s.Quad(MX, MY, MX + 10, MY + 10, 0.0);
            Box(s, MX + 3, MY + 4, MX + 4, MY + 5, 0.0, 3.0);
            Box(s, MX + 5.2, MY + 4, MX + 6.2, MY + 5, 0.0, 3.0);
            auto const r = s.Build(32, 32, full);
            Valid(r, "two obstacles");
            check(r.stage.pieces.size() == 1 && Holes(r) == 2,
                  "two obstacles 1.2 yd apart: the passage stays (" + std::to_string(Holes(r)) + " holes)");
        }
        {
            Scene s;
            s.Quad(MX, MY, MX + 10, MY + 10, 0.0);
            Box(s, MX + 4.5, MY + 4.5, MX + 5.5, MY + 5.5, 0.0, 0.5);
            auto const r = s.Build(32, 32, full);
            Valid(r, "crate");
            check(Holes(r) == 1 && r.stats.obstacleArea > 0.0, "a crate under the step: cut (PA.31)");
        }
        {
            Scene s;
            s.Quad(MX, MY, MX + 6, MY + 10, 0.0);
            s.Quad(MX + 6, MY, MX + 12, MY + 10, 0.0, STEEP);
            Box(s, MX + 5.5, MY + 4, MX + 6.5, MY + 5, 0.0, 3.0);
            auto const r = s.Build(32, 32, full);
            Valid(r, "obstacle across ground and steep");
            std::string where;
            bool const reciprocal = Reciprocal(r, &where);
            check(r.stage.pieces.size() == 2 && reciprocal && r.stats.obstacleArea > 0.0,
                  "an obstacle across a ground/steep border: cut, the border point for point (" + where + ")");
        }
        {
            Scene s;
            s.Quad(-6.0, MY, 0.0, MY + 10, 0.0);
            s.Quad(0.0, MY, 6.0, MY + 10, 0.0);
            Box(s, -0.5, MY + 4, 0.5, MY + 5, 0.0, 3.0);
            auto edge = [](MeshPieces::Result const& r)
            {
                std::set<long long> ys;
                for (std::size_t i = 0; i + 2 < r.stage.points.size(); i += 3)
                    if (std::abs(r.stage.points[i]) < 1e-3)
                        ys.insert(std::llround(double(r.stage.points[i + 1]) * 60.0));
                return ys;
            };
            auto const a = s.Build(32, 32, full);
            auto const b = s.Build(31, 32, full);
            Valid(a, "obstacle across a tile edge, west");
            Valid(b, "obstacle across a tile edge, east");
            check(edge(a) == edge(b) && edge(a).size() >= 4 && a.stats.obstacleArea > 0.0,
                  "an obstacle across a tile edge: the same points on it (" + std::to_string(edge(a).size()) + ", " +
                      std::to_string(edge(b).size()) + ")");
        }
        {
            // a wall ending on a long floor face, 1.5 degrees off its long edge: the strip's side line splits the
            // face into thin wedges, and a neighbour's corner lies 0.06 yd past the upper wedge's tip on the face's
            // edge. The tip is no border of the cut (the face's edge, the split line): the wedge stays (PA144a: the
            // kerb at -8720.59 735.39, where 3 sq yd went though nothing stood)
            Scene s;
            double const slant = std::tan(1.5 * 3.14159265358979 / 180.0);
            W const c = { MX, MY, 0.0 };
            W const q = { MX + 8, MY + 2, 0.0 };
            W const r0 = { MX, MY + 4, 0.0 };
            W const v = { MX + 3.941, MY + 3.941 / 4.0, 0.0 };
            s.Add(c, { MX + 8, MY, 0.0 }, q, FLOOR, FLOOR);
            s.Add(c, v, r0, FLOOR, FLOOR);
            s.Add(v, q, r0, FLOOR, FLOOR);
            W const w0 = { MX + 5, MY + 0.9, 0.0 };
            W const w1 = { MX + 11, MY + 0.9 + 6 * slant, 0.0 };
            s.Upright(w1, w0, { w0.x, w0.y, 3.0 }, { w1.x, w1.y, 3.0 });
            auto const r = s.Build(32, 32);
            Valid(r, "a wall ending on a face");
            check(r.stats.obstacleArea > 0.0 && r.stats.coverSlivers == 0 && r.stats.coverDropped == 0,
                  "a wall nearly parallel to a face's edge: the wedges stay (" + std::to_string(r.stats.coverSlivers) +
                      " slivers, " + std::to_string(r.stats.coverSliverArea) + " sq yd, " +
                      std::to_string(r.stats.coverDropped) + " dropped)");
        }
        {
            // a stone on terrain, its faces as built (0005030 at -9898.0 809.1, reduced from 378 faces to 14): two
            // obstacle lines cross a terrain face with their cut points 0.07 yd apart, and the thin part on either
            // side would go for the other's corner; both gone, their holes meet at a point (a pinch, the check
            // fails). Of the two only the smaller goes (PA144a)
            // the stone's sides (class none), its top (a floor slope that is not held: class none) and the terrain
            double const pts[14][9] = {
                { -9898.50195, 808.691345, 22.7857533, -9899.13184, 808.110535, 22.7857533, -9899.4668, 808.474304,
                  22.7857533 },
                { -9898.63672, 808.661133, 23.7703762, -9898.50195, 808.691345, 23.4422874, -9898.87793, 808.923523,
                  23.7703762 },
                { -9898.64941, 808.219055, 23.4422874, -9898.64941, 808.219055, 22.7857533, -9898.50195, 808.691345,
                  23.4422874 },
                { -9898.83691, 809.055115, 22.7857533, -9898.83691, 809.055115, 23.4422874, -9898.50195, 808.691345,
                  22.7857533 },
                { -9898.83691, 809.055115, 23.4422874, -9898.83691, 809.055115, 22.7857533, -9899.31934, 808.946594,
                  23.4422874 },
                { -9898.87793, 808.923523, 23.7703762, -9898.83691, 809.055115, 23.4422874, -9899.22656, 808.845276,
                  23.7703762 },
                { -9899.4668, 808.474304, 22.7857533, -9898.83691, 809.055115, 22.7857533, -9898.50195, 808.691345,
                  22.7857533 },
                { -9899.4668, 808.474304, 22.7857533, -9899.31934, 808.946594, 22.7857533, -9898.83691, 809.055115,
                  22.7857533 },
                { -9899.4668, 808.474304, 22.7857533, -9899.4668, 808.474304, 23.4422874, -9899.31934, 808.946594,
                  22.7857533 },
                { -9898.87793, 808.923523, 23.7703762, -9899.22656, 808.845276, 23.7703762, -9898.74219, 808.320435,
                  23.7703762 },
                { -9899.33301, 808.504517, 23.7703762, -9899.09082, 808.242126, 23.7703762, -9898.74219, 808.320435,
                  23.7703762 },
                { -9895.19336, 812.88678, 22.5503654, -9902.38965, 810.46875, 22.6183949, -9894.4834, 805.711914,
                  22.6205711 },
                { -9897.91602, 810.416687, 22.4120216, -9895.83301, 808.333313, 21.6532707, -9895.83301, 812.5,
                  22.4652672 },
                { -9897.91602, 810.416687, 22.4120216, -9900.0, 808.333313, 22.3623257, -9895.83301, 808.333313,
                  21.6532707 },
            };
            int const kind[14] = { 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 2, 2, 2 };
            Scene s;
            for (int i = 0; i < 14; ++i)
            {
                W const a = { pts[i][0], pts[i][1], pts[i][2] };
                W const b = { pts[i][3], pts[i][4], pts[i][5] };
                W const c = { pts[i][6], pts[i][7], pts[i][8] };
                std::uint16_t const stone = 20; // a mark of the class file
                Ref const at = kind[i] == 2 ? s.Add(a, b, c, FLOOR, FLOOR)
                                            : s.Add(a, b, c, kind[i] ? FLOOR : NONE, NONE,
                                                    std::uint8_t(kind[i] ? MeshClasses::RULE_NO_WAY_UP : 0), stone);
                s.TileAt(at.tx, at.ty).second.rcls[at.at] = kind[i] == 2 ? FLOOR : NONE;
            }
            auto const r = s.Build(50, 30, full);
            Valid(r, "a stone on terrain");
            check(r.stats.pinchesOneWedge == 0 && r.stats.coverSliverPairs >= 1,
                  "two obstacle lines crossing a face, cut points 0.07 yd apart: the larger part stays (" +
                      std::to_string(r.stats.coverSliverPairs) + " pairs, " + std::to_string(r.stats.pinchesOneWedge) +
                      " one-fan pinches)");
        }
        {
            // the tip of a fan of floor faces up a ramp where a rail's face (class none) ends, as built (0004831 at
            // -8662.2 393.9, reduced from 737 faces to 9): two crossings of the cut lines, rounded to the lattice,
            // land on one row, so a stretch of edge runs through a place of another. Left whole, the border had more
            // edges into a place than out of it and the walk dropped the region's outer loop (a street region,
            // 11,200 sq yd, PA144a)
            double const pts[9][9] = {
                { -8662.21289, 393.859985, 110.647049, -8657.85352, 393.584595, 108.519844, -8658.0293, 393.78894,
                  108.73629 },
                { -8658.0293, 393.78894, 108.73629, -8657.58398, 394.148956, 108.736412, -8662.21289, 393.859985,
                  110.647049 },
                { -8657.58398, 394.148956, 108.736412, -8657.77637, 394.382721, 108.954147, -8662.21289, 393.859985,
                  110.647049 },
                { -8662.21289, 393.859985, 110.647049, -8657.18359, 387.733337, 104.691483, -8657.85352, 393.584595,
                  108.519844 },
                { -8662.4541, 394.122253, 112.019218, -8657.03125, 387.641449, 105.830849, -8662.21289, 393.859985,
                  110.647049 },
                { -8662.5918, 394.281677, 110.647049, -8659.625, 396.642212, 110.647049, -8663.06641, 394.92215,
                  110.647049 },
                { -8663.06641, 394.92215, 110.647049, -8659.625, 396.642212, 110.647049, -8661.75977, 399.327148,
                  110.647049 },
                { -8659.25781, 396.181519, 110.647049, -8659.625, 396.642212, 110.647049, -8662.21289, 393.859985,
                  110.647049 },
                { -8662.5918, 394.281677, 110.647049, -8662.21289, 393.859985, 110.647049, -8659.625, 396.642212,
                  110.647049 },
            };
            Scene s;
            for (int i = 0; i < 9; ++i)
            {
                std::uint8_t const cls = i == 4 ? NONE : FLOOR;
                s.Add({ pts[i][0], pts[i][1], pts[i][2] }, { pts[i][3], pts[i][4], pts[i][5] },
                      { pts[i][6], pts[i][7], pts[i][8] }, cls, cls);
            }
            auto const r = s.Build(48, 31, full);
            Valid(r, "a rail ending at a ramp's fan");
            check(r.stats.borderUnbalanced == 0 && r.stats.slits == 0 && r.stats.orphanHoles == 0,
                  "a crossing rounded onto another edge: the border stays balanced, no loop dropped (" +
                      std::to_string(r.stats.borderUnbalanced) + " unbalanced, " + std::to_string(r.stats.slits) +
                      " slits, " + std::to_string(r.stats.slitArea) + " sq yd)");
        }
    }

    // a stair along y: n treads `depth` deep from y0, `rise` apart; the upper tread
    // starts `off` behind the riser (a negative off: a nosing over the tread below)
    void Stair(Scene& s, double x0, double x1, double y0, int n, double depth, double rise, double off, bool rows,
               bool zeroRows = false)
    {
        std::vector<Ref> treads;
        for (int i = 0; i < n; ++i)
        {
            double const front = y0 + i * depth + (i ? off : 0.0);
            double const back = y0 + (i + 1) * depth;
            treads.push_back(s.Quad(x0, front, x1, back, i * rise));
        }
        for (int i = 0; i + 1 < n; ++i)
        {
            double const y = y0 + (i + 1) * depth;
            Ref const riser = s.Upright({ x1, y, i * rise }, { x0, y, i * rise }, { x0, y, (i + 1) * rise },
                                        { x1, y, (i + 1) * rise });
            if (rows)
                s.Row(riser, treads[i], treads[i + 1], x0, y, zeroRows ? x0 : x1, y);
        }
    }

    // part b: the margin, narrow parts, straightening
    void CasesB()
    {
        MeshPieces::Params const finish;
        {
            Scene s;
            s.Quad(MX, MY, MX + 10, MY + 10, 0.0);
            auto const r = s.Build(32, 32, finish);
            Valid(r, "ledge");
            double const area = r.stats.areaGround;
            check(r.stage.pieces.size() == 1 && OuterPoints(r) == 4 && std::abs(area - 8.94 * 8.94) < 0.6,
                  "ledge: the room 0.53 in on every side, 4 points (" + std::to_string(OuterPoints(r)) + ", " +
                      std::to_string(area) + " sq yd)");
        }
        {
            Scene s;
            s.Quad(MX, MY, MX + 5, MY + 5, 0.0);
            s.Quad(MX + 5, MY, MX + 10, MY + 5, 0.0, STEEP);
            auto const r = s.Build(32, 32, finish);
            Valid(r, "ledge beside steep");
            check(r.stage.pieces.size() == 2 && Reciprocal(r) && r.stats.marginKeptArea > 0.0,
                  "ledge beside steep: two pieces, the border between them point for point");
        }
        auto corridor = [&](double width, std::size_t expect, std::string const& what)
        {
            Scene s;
            s.Quad(MX, MY, MX + width, MY + 10, 0.0);
            auto const r = s.Build(32, 32, finish);
            Valid(r, what);
            check(r.stage.pieces.size() == expect && r.stats.narrowPieces == (expect ? 0u : 1u),
                  what + ": " + std::to_string(expect) + " piece(s), " + std::to_string(r.stage.pieces.size()));
        };
        corridor(1.0, 0, "corridor 1.0 wide");
        corridor(1.2, 1, "corridor 1.2 wide");
        {
            Scene s;
            Stair(s, MX, MX + 3, MY, 100, 0.4, 0.3, 0.0, true);
            auto const r = s.Build(32, 32, finish);
            Valid(r, "stair 100 with the margin");
            check(r.stage.pieces.size() == 1 && OuterPoints(r) == 4,
                  "stair 100 with the margin: one piece, 2 points a side (" + std::to_string(OuterPoints(r)) + ")");
            // a join is no place where the floor ends: no margin round a riser, so every row stays joined
            check(r.stats.joinsBefore == 99 && r.stats.joinsAfter == 99 && r.stats.joinsGone == 0,
                  "stair 100 with the margin: every row joined");
        }
        MeshPieces::Params straight;
        straight.margin = 0.0;
        MeshPieces::Params snapOnly = straight;
        snapOnly.finish = false;
        {
            Scene s;
            s.Quad(MX, MY, MX + 10, MY + 4, 0.0);
            for (int i = 0; i < 10; ++i)
                s.Add({ MX + i, MY + 4, 0 }, { MX + i + 1, MY + 4, 0 }, { MX + i + 0.5, MY + 4.15, 0 }, FLOOR, FLOOR);
            auto const r = s.Build(32, 32, straight);
            auto const r0 = s.Build(32, 32, snapOnly);
            Valid(r, "teeth 0.15 on an open border");
            check(r.stage.pieces.size() == 1 && OuterPoints(r) == 4 && OuterPoints(r0) >= 14,
                  "teeth 0.15 on an open border: 4 points straightened (" + std::to_string(OuterPoints(r)) + "), " +
                      std::to_string(OuterPoints(r0)) + " within the snap");
        }
        {
            Scene s;
            auto edgeY = [](int i) { return MY + 4 + (i % 2 ? 0.6 : 0.0); };
            for (int i = 0; i < 20; ++i)
            {
                double const xa = MX + i;
                double const xb = MX + i + 1;
                double const ya = edgeY(i);
                double const yb = edgeY(i + 1);
                s.Add({ xa, MY, 0 }, { xb, MY, 0 }, { xb, yb, 0 }, FLOOR, FLOOR);
                s.Add({ xa, MY, 0 }, { xb, yb, 0 }, { xa, ya, 0 }, FLOOR, FLOOR);
                s.Add({ xa, ya, 0 }, { xb, yb, 0 }, { xb, MY + 8, 0 }, STEEP, STEEP);
                s.Add({ xa, ya, 0 }, { xb, MY + 8, 0 }, { xa, MY + 8, 0 }, STEEP, STEEP);
            }
            auto const r = s.Build(32, 32, straight);
            Valid(r, "teeth 0.6 between steep and plain");
            check(r.stage.pieces.size() == 2 && OuterPoints(r) == 8 && Reciprocal(r),
                  "teeth 0.6 between steep and plain: straightened within 1 yd, 4 points a piece (" +
                      std::to_string(OuterPoints(r)) + "), point for point");
        }
    }

    void Cases()
    {
        {
            Scene s;
            s.Quad(MX, MY, MX + 10, MY + 10, 0.0);
            auto const r = s.Build(32, 32);
            Valid(r, "room");
            check(r.stage.pieces.size() == 1 && OuterPoints(r) == 4, "room: one piece of 4 points");
        }
        {
            Scene s;
            Stair(s, MX, MX + 2, MY, 100, 0.4, 0.3, 0.0, true);
            auto const r = s.Build(32, 32);
            Valid(r, "stair 100");
            check(r.stage.pieces.size() == 1, "stair 100: one piece (" + std::to_string(r.stage.pieces.size()) + ")");
            check(OuterPoints(r) == 4, "stair 100: 2 points a side (" + std::to_string(OuterPoints(r)) + " points)");
            check(r.stats.rowsOnePiece == 99, "stair 100: every row in one piece");
        }
        {
            Scene s;
            Stair(s, MX, MX + 2, MY, 20, 0.4, 0.3, 0.01, true, true);
            auto const r = s.Build(32, 32);
            Valid(r, "stair 0.01 apart");
            check(r.stage.pieces.size() == 1, "stair 0.01 apart, length-0 rows: one piece");
        }
        {
            Scene s;
            Stair(s, MX, MX + 2, MY, 20, 0.4, 0.3, 0.1, true);
            auto const r = s.Build(32, 32);
            Valid(r, "stair 0.1 off");
            check(r.stage.pieces.size() == 1 && r.stats.moves > 0,
                  "stair with treads 0.1 off their risers: one piece, moved");
        }
        {
            Scene s;
            Stair(s, MX, MX + 2, MY, 20, 0.4, 0.3, -0.1, true);
            auto const r = s.Build(32, 32);
            Valid(r, "nosings");
            check(r.stage.pieces.size() == 1 && r.stats.trims > 0, "stair with nosings 0.1 over: one piece, trimmed");
        }
        {
            Scene s;
            Stair(s, MX, MX + 12, MY, 20, 0.4, 0.3, 0.0, false); // each tread 4.8 sq yd: no small piece
            auto const r = s.Build(32, 32);
            Valid(r, "stair without rows");
            check(r.stage.pieces.size() == 20 && r.stats.stepNoJoin > 0,
                  "stair without rows: 20 pieces (" + std::to_string(r.stage.pieces.size()) + "), counted (" +
                      std::to_string(r.stats.stepNoJoin) + ", gaps " + std::to_string(r.stats.gapPairs) + ")");
        }
        {
            // along x across the edge x = 0 between tiles (32, 32) and (31, 32)
            Scene s;
            std::vector<Ref> treads;
            for (int i = 0; i < 30; ++i)
                treads.push_back(s.Quad(-6.2 + i * 0.4, MY, -6.2 + (i + 1) * 0.4, MY + 2, i * 0.3));
            for (int i = 0; i + 1 < 30; ++i)
            {
                double const x = -6.2 + (i + 1) * 0.4;
                Ref const riser = s.Upright({ x, MY, i * 0.3 }, { x, MY + 2, i * 0.3 }, { x, MY + 2, (i + 1) * 0.3 },
                                            { x, MY, (i + 1) * 0.3 });
                s.Row(riser, treads[i], treads[i + 1], x, MY, x, MY + 2);
            }
            auto const a = s.Build(32, 32);
            auto const b = s.Build(31, 32);
            Valid(a, "stair across a tile edge, west");
            Valid(b, "stair across a tile edge, east");
            check(a.stage.pieces.size() == 1 && b.stage.pieces.size() == 1, "stair across a tile edge: one piece each");
            auto seam = [](MeshPieces::Result const& r)
            {
                std::set<std::tuple<float, float, float>> pts;
                for (std::size_t k = 0; k < r.stage.flags.size(); ++k)
                    if (r.stage.points[k * 3] == 0.0f)
                        pts.insert({ r.stage.points[k * 3], r.stage.points[k * 3 + 1], r.stage.points[k * 3 + 2] });
                return pts;
            };
            check(!seam(a).empty() && seam(a) == seam(b), "stair across a tile edge: the same points on the edge");
        }
        {
            Scene s;
            s.Quad(MX - 15, MY, MX + 15, MY + 4, 0.0);
            s.Quad(MX - 2, MY - 8, MX + 2, MY + 12, 5.0);
            auto const r = s.Build(32, 32);
            Valid(r, "bridge");
            check(r.stage.pieces.size() == 2, "bridge over a road: two pieces");
        }
        {
            Scene s;
            constexpr double PI = 3.14159265358979323846;
            for (int k = 0; k < 72; ++k)
            {
                double const a0 = k * PI / 18.0;
                double const a1 = (k + 1) * PI / 18.0;
                double const z0 = k * 0.1;
                double const z1 = (k + 1) * 0.1;
                W const i0 = { MX + 3 * std::cos(a0), MY + 3 * std::sin(a0), z0 };
                W const o0 = { MX + 5 * std::cos(a0), MY + 5 * std::sin(a0), z0 };
                W const i1 = { MX + 3 * std::cos(a1), MY + 3 * std::sin(a1), z1 };
                W const o1 = { MX + 5 * std::cos(a1), MY + 5 * std::sin(a1), z1 };
                s.Add(i0, o0, o1, FLOOR, FLOOR);
                s.Add(i0, o1, i1, FLOOR, FLOOR);
            }
            auto const r = s.Build(32, 32);
            Valid(r, "winding ramp");
            check(r.stage.pieces.size() >= 2 && r.stats.overlapRefusals > 0, "a ramp winding over itself: cut");
        }
        auto gapCase = [](double apart, double dz, bool wall, std::size_t expect, std::string const& what)
        {
            Scene s;
            s.Quad(MX - 5, MY, MX, MY + 5, 0.0);
            s.Quad(MX + apart, MY, MX + apart + 5, MY + 5, dz);
            if (wall)
            {
                s.Upright({ MX, MY, 0 }, { MX, MY + 5, 0 }, { MX, MY + 5, 3 }, { MX, MY, 3 });
                s.Upright({ MX + apart, MY + 5, 0 }, { MX + apart, MY, 0 }, { MX + apart, MY, 3 },
                          { MX + apart, MY + 5, 3 });
                s.Quad(MX, MY, MX + apart, MY + 5, 3.0, NONE);
            }
            auto const r = s.Build(32, 32);
            Valid(r, what);
            check(r.stage.pieces.size() == expect,
                  what + ": " + std::to_string(expect) + " piece(s), " + std::to_string(r.stage.pieces.size()));
        };
        gapCase(0.2, 0.0, false, 1, "planks 0.2 apart");
        gapCase(0.2, 0.0, true, 2, "a wall 0.2 thick");
        gapCase(0.35, 0.0, false, 2, "planks 0.35 apart");
        gapCase(0.2, 1.2, false, 2, "heights 1.2 apart");
        {
            // a thin face folded back over its neighbour by 0.08 yd (under `overlap`) and a face lying 0.08 yd over
            // the room's other edge: one region whose faces overlap seen from above; its border is their outline
            Scene s;
            s.Quad(MX - 5, MY, MX, MY + 5, 0.0);
            s.Add({ MX, MY, 0 }, { MX, MY + 5, 0 }, { MX - 0.08, MY + 2.5, 0.3 }, FLOOR, FLOOR);
            s.Add({ MX - 5, MY + 5, 0 }, { MX - 5, MY, 0 }, { MX - 4.92, MY + 2.5, 0.2 }, FLOOR, FLOOR);
            auto const r = s.Build(32, 32);
            Valid(r, "fold");
            check(r.stage.pieces.size() == 1 && r.stage.pieces[0].loops.size() == 1 &&
                      r.stage.pieces[0].loops[0].size() == 4,
                  "faces overlapping a little in one region: one piece of 4 points, " +
                      std::to_string(r.stage.pieces.size()) + " pieces");
            check(r.stats.unionInside > 0 && r.stats.tracedCrossings == 0 && r.stats.tracedShared == 0,
                  "fold: the edges under the room dropped, " + std::to_string(r.stats.unionInside) +
                      ", traced crossings " + std::to_string(r.stats.tracedCrossings));
        }
        {
            // a room as a fan round a corner 0.03 yd inside its edge: the edge is cut there (within the snap), the
            // sliver between collapses, and the border is judged by the edges as cut
            Scene s;
            W const v = { MX - 0.03, MY + 2.5, 0 };
            s.Add({ MX - 5, MY, 0 }, { MX, MY, 0 }, v, FLOOR, FLOOR);
            s.Add({ MX, MY, 0 }, { MX, MY + 5, 0 }, v, FLOOR, FLOOR);
            s.Add({ MX, MY + 5, 0 }, { MX - 5, MY + 5, 0 }, v, FLOOR, FLOOR);
            s.Add({ MX - 5, MY + 5, 0 }, { MX - 5, MY, 0 }, v, FLOOR, FLOOR);
            auto const r = s.Build(32, 32);
            Valid(r, "sliver");
            check(r.stage.pieces.size() == 1 && r.stage.pieces[0].loops.size() == 1 &&
                      r.stage.pieces[0].loops[0].size() == 4 && r.stats.slits == 0 && r.stats.borderUnbalanced == 0,
                  "a corner within the snap of the room's edge: one piece of 4 points, " +
                      std::to_string(r.stage.pieces.size()) + " pieces, slits " + std::to_string(r.stats.slits) +
                      ", unbalanced " + std::to_string(r.stats.borderUnbalanced));
        }
        {
            // a needle between two faces, its corner 0.02 yd off its long edge: valid pieces. (The same shape left by a
            // corner moved at a passage, where the fan test must not join the two faces through the needle, is not
            // made here: no move in this scene; PA143a part 4 checked it on tile 0004729.)
            Scene s;
            double const u = 1.0 / 60.0;
            W const p1 = { MX - 10 * u, MY + 240 * u, 0 };
            W const p2 = { MX, MY, 0 };
            W const p3 = { MX + 600 * u, MY - 60 * u, 0 };
            W const p4 = { MX + 100 * u, MY - 2780 * u, 0 };
            W const p5 = { MX + 600 * u, MY - 2780 * u, 0 };
            s.Add(p1, p2, p3, FLOOR, FLOOR);
            s.Add(p2, p1, p4, FLOOR, FLOOR);
            s.Add(p4, p5, p2, FLOOR, FLOOR);
            auto const r = s.Build(32, 32);
            Valid(r, "needle");
            check(r.stage.pieces.size() == 2 && r.stats.pinchesOneWedge == 0,
                  "a needle between two faces: " + std::to_string(r.stage.pieces.size()) + " pieces, one-fan pinches " +
                      std::to_string(r.stats.pinchesOneWedge));
        }
        {
            Scene s;
            s.Quad(MX, MY, MX + 2, MY + 2, 0.0);
            s.Quad(MX + 2, MY + 2, MX + 4, MY + 4, 0.0);
            auto const r = s.Build(32, 32);
            Valid(r, "corner");
            check(r.stage.pieces.size() == 2, "squares touching at a corner: two pieces");
        }
        {
            Scene s;
            s.Quad(MX, MY, MX + 5, MY + 5, 0.0);
            s.Quad(MX + 5, MY, MX + 10, MY + 5, 0.0, STEEP);
            s.Quad(MX + 5, MY + 5, MX + 10, MY + 10, 0.0, FLOOR);
            auto const r = s.Build(32, 32);
            Valid(r, "ground beside steep");
            bool areas = r.stage.pieces.size() == 3;
            std::set<std::uint32_t> kinds;
            for (auto const& p : r.stage.pieces)
                kinds.insert(p.area);
            check(areas && kinds == std::set<std::uint32_t>{ 1, 16 },
                  "ground beside steep: three pieces, areas 1 and 16");
            check(Reciprocal(r), "ground beside steep: the border point for point");
            MeshPieces::Params floorParams;
            floorParams.steep = MeshPieces::STEEP_FLOOR;
            check(s.Build(32, 32, floorParams).stage.pieces.size() == 1, "--steep floor: one piece");
            MeshPieces::Params noneParams;
            noneParams.steep = MeshPieces::STEEP_NONE;
            check(s.Build(32, 32, noneParams).stage.pieces.size() == 2, "--steep none: two pieces");
        }
        {
            // ground beside steep whose corners on the border differ: the ground's edge has a corner the steep one
            // lacks, and its end lies 0.03 yd beside the steep one's, 0.1 yd higher
            Scene s;
            s.Add({ MX, MY, -3.0 }, { MX + 10, MY, -3.0 }, { MX + 10, MY + 5, 0.0 }, STEEP, STEEP);
            s.Add({ MX, MY, -3.0 }, { MX + 10, MY + 5, 0.0 }, { MX, MY + 5, 0.0 }, STEEP, STEEP);
            s.Quad(MX + 0.03, MY + 5, MX + 4, MY + 10, 0.1);
            s.Quad(MX + 4, MY + 5, MX + 10, MY + 10, 0.1);
            auto const r = s.Build(32, 32);
            Valid(r, "steep border, other corners");
            std::size_t onLine = 0;
            std::size_t shared = 0;
            for (std::size_t p = 0; p < r.stage.pieces.size(); ++p)
                for (std::size_t l = 0; l < r.stage.pieces[p].loops.size(); ++l)
                {
                    auto const& loop = r.stage.pieces[p].loops[l];
                    for (std::size_t k = 0; k < loop.size(); ++k)
                    {
                        double const ya = r.stage.points[loop[k] * 3 + 1];
                        double const yb = r.stage.points[loop[(k + 1) % loop.size()] * 3 + 1];
                        if (std::abs(ya - (MY + 5)) > 0.01 || std::abs(yb - (MY + 5)) > 0.01)
                            continue;
                        ++onLine;
                        shared += r.sides[p][l][k] == MeshPieces::SIDE_PIECE ? 1 : 0;
                    }
                }
            check(onLine > 0 && shared == onLine, "steep border, other corners: every edge on it shared (" +
                                                      std::to_string(shared) + " of " + std::to_string(onLine) + ")");
            check(Reciprocal(r), "steep border, other corners: point for point");
        }
        {
            // a ramp whose foot lies 0.2 yd under the ground it rises from, joined by a row: the ground under it
            // within the step gives way and the buried foot goes, so the two share their border
            Scene s;
            Ref const ground = s.Quad(MX, MY, MX + 10, MY + 12, 0.0);
            Ref const ramp =
                s.Add({ MX + 3, MY + 3, -0.2 }, { MX + 7, MY + 3, -0.2 }, { MX + 7, MY + 9, 1.0 }, FLOOR, FLOOR);
            s.Add({ MX + 3, MY + 3, -0.2 }, { MX + 7, MY + 9, 1.0 }, { MX + 3, MY + 9, 1.0 }, FLOOR, FLOOR);
            Ref const riser = s.Upright({ MX + 7, MY + 4, 0.0 }, { MX + 3, MY + 4, 0.0 }, { MX + 3, MY + 4, 0.01 },
                                        { MX + 7, MY + 4, 0.01 });
            s.Row(riser, ground, ramp, MX + 3, MY + 4, MX + 7, MY + 4);
            auto const r = s.Build(32, 32);
            Valid(r, "sunk ramp");
            check(r.stats.coverCuts > 0 && r.stats.pairsBy[0] == 1,
                  "a ramp sunk into the ground: the ground gives way, one border at the row (pairs here " +
                      std::to_string(r.stats.pairsBy[0]) + ", overlap " + std::to_string(r.stats.pairsBy[3]) + ")");
            check(Reciprocal(r), "a ramp sunk into the ground: point for point");
        }
        {
            // a plinth of four tiles round a pillar's foot, 0.4 yd over the ground and joined to it by rows: the
            // ground under the tiles gives way, and under the foot it is left touching the rest at the tiles'
            // corners only: a part of its own, under params.realArea, so it goes (part 7: one loop passed the
            // corners twice)
            Scene s;
            Ref const ground = s.Quad(MX, MY, MX + 10, MY + 10, 0.0);
            Ref const tiles[4] = { s.Quad(MX + 5, MY + 4, MX + 6, MY + 5, 0.4),
                                   s.Quad(MX + 4, MY + 5, MX + 5, MY + 6, 0.4),
                                   s.Quad(MX + 6, MY + 5, MX + 7, MY + 6, 0.4),
                                   s.Quad(MX + 5, MY + 6, MX + 6, MY + 7, 0.4) };
            W const outer[4][2] = { { { MX + 6, MY + 4, 0.0 }, { MX + 5, MY + 4, 0.0 } },
                                    { { MX + 4, MY + 5, 0.0 }, { MX + 4, MY + 6, 0.0 } },
                                    { { MX + 7, MY + 6, 0.0 }, { MX + 7, MY + 5, 0.0 } },
                                    { { MX + 5, MY + 7, 0.0 }, { MX + 6, MY + 7, 0.0 } } };
            for (int k = 0; k < 4; ++k)
            {
                W const& a = outer[k][0];
                W const& b = outer[k][1];
                Ref const riser = s.Upright(a, b, { b.x, b.y, 0.4 }, { a.x, a.y, 0.4 });
                s.Row(riser, ground, tiles[k], a.x, a.y, b.x, b.y);
            }
            W const foot[4] = {
                { MX + 5, MY + 5, 0.4 }, { MX + 6, MY + 5, 0.4 }, { MX + 6, MY + 6, 0.4 }, { MX + 5, MY + 6, 0.4 }
            };
            for (int k = 0; k < 4; ++k)
            {
                W const& a = foot[k];
                W const& b = foot[(k + 1) % 4];
                s.Upright(a, b, { b.x, b.y, 3.0 }, { a.x, a.y, 3.0 });
            }
            auto const r = s.Build(32, 32);
            Valid(r, "plinth round a pillar");
            // (the pillar's walls take a strip of the ground under the foot first: 0.8 yd square is left to go)
            check(r.stats.coverDropped >= 1 && r.stats.coverDroppedArea > 0.6 && r.stats.coverDroppedArea < 1.1,
                  "plinth round a pillar: the ground under the foot goes (" + std::to_string(r.stats.coverDropped) +
                      " parts, " + std::to_string(r.stats.coverDroppedArea) + " sq yd)");
        }
        {
            // a plinth 20 yd long, 0.4 yd over the ground, joined to it by a row at one end: the ground gives way
            // round the join only (its first tile, within `reach` of the riser); further on a floor lies over a
            // floor (part 7: the cut acted on every joined pair of levels)
            Scene s;
            Ref const ground = s.Quad(MX, MY, MX + 25, MY + 10, 0.0);
            Ref const first = s.Quad(MX + 2, MY + 4, MX + 4, MY + 6, 0.4);
            for (int k = 1; k < 10; ++k)
                s.Quad(MX + 2 + 2 * k, MY + 4, MX + 4 + 2 * k, MY + 6, 0.4);
            Ref const riser = s.Upright({ MX + 2, MY + 6, 0.0 }, { MX + 2, MY + 4, 0.0 }, { MX + 2, MY + 4, 0.4 },
                                        { MX + 2, MY + 6, 0.4 });
            s.Row(riser, ground, first, MX + 2, MY + 6, MX + 2, MY + 4);
            auto const r = s.Build(32, 32);
            Valid(r, "long plinth");
            check(r.stats.coverArea > 3.0 && r.stats.coverArea < 13.0,
                  "long plinth: the ground gives way round the join only (" + std::to_string(r.stats.coverArea) +
                      " sq yd)");
        }
        {
            // another region's corner on an inner edge whose two faces' edges differ (one runs on past the other's
            // corner, half a cell height under it there), exactly the step (32 cell heights) under that corner:
            // judged on each face's whole edge one side was cut there and the other not, and the border was
            // unbalanced (part 7, cause B); judged on the piece both share, both are
            Scene s;
            double const y0 = MY + 5;
            double const z1 = 1.0 / 30.0;
            s.Add({ MX + 4, y0, z1 }, { MX + 8, y0, z1 }, { MX + 4, y0 + 4, z1 }, FLOOR, FLOOR);
            s.Add({ MX, y0, 0.0 }, { MX + 4, y0, z1 }, { MX + 4, y0 + 4, z1 }, FLOOR, FLOOR);
            s.Add({ MX, y0, 0.0 }, { MX + 4, y0 - 4, 0.0 }, { MX + 8, y0, z1 }, FLOOR, FLOOR);
            double const zf = 33.0 / 30.0;
            s.Add({ MX + 6, y0, zf }, { MX + 8, y0 + 3, zf }, { MX + 4, y0 + 3, zf }, FLOOR, FLOOR);
            auto const r = s.Build(32, 32);
            Valid(r, "a foreign corner on an inner edge");
            check(r.stats.borderUnbalanced == 0 && r.stats.borderCuts > 0,
                  "a foreign corner on an inner edge: both faces cut there (unbalanced " +
                      std::to_string(r.stats.borderUnbalanced) + ", cuts " + std::to_string(r.stats.borderCuts) + ")");
        }
        {
            // a floor 0.4 yd over the ground, joined to it by a row, whose edge leaves the ground face's corner at a
            // slant of 1 in 30 along the face's edge: the cut leaves a sliver 0.13 yd wide at its end, and the
            // floor's next corner lies 0.03 yd over the face's edge, a corner of the ground's next cut part: the
            // region's own cut there took both edges of the sliver and made a bowtie of it (part 8), so the sliver
            // goes with the cover
            Scene s;
            double const slant = 0.0325;
            W const a = { MX, MY, 0.0 };
            W const b = { MX + 4, MY, 0.0 };
            W const c = { MX, MY + 4, 0.0 };
            Ref const ground = s.Add(a, b, c, FLOOR, FLOOR);
            s.Add({ MX, MY - 4, 0.0 }, b, a, FLOOR, FLOOR);
            s.Add(b, { MX + 4, MY + 4, 0.0 }, c, FLOOR, FLOOR);
            W const r0 = { MX + 0.5, MY + 2, 0.0 };
            Ref const floor = s.Add({ MX, MY, 0.4 }, { MX + 1, MY + slant, 0.4 }, { r0.x, r0.y, 0.4 }, FLOOR, FLOOR);
            Ref const riser = s.Upright(a, r0, { r0.x, r0.y, 0.4 }, { a.x, a.y, 0.4 });
            s.Row(riser, ground, floor, a.x, a.y, r0.x, r0.y);
            auto const r = s.Build(32, 32);
            Valid(r, "a sliver at a corner");
            check(r.stats.coverCuts > 0 && r.stats.coverSlivers >= 1 && r.stats.pinchesOneWedge == 0,
                  "a sliver at a corner: it goes with the cover (" + std::to_string(r.stats.coverSlivers) +
                      " slivers, " + std::to_string(r.stats.coverSliverArea) + " sq yd)");
        }
        {
            // a seam 0.05 yd wide between floors 0.24 yd apart that are one level (a ramp joins them at the end),
            // with a row at the riser: the passage is made there too
            Scene s;
            Ref const low = s.Quad(MX, MY, MX + 20, MY + 5, 0.0);
            Ref const up = s.Quad(MX, MY + 5.05, MX + 20, MY + 10, 0.24);
            W const p0 = { MX + 20, MY, 0.0 };
            W const p1 = { MX + 20, MY + 5, 0.0 };
            W const p2 = { MX + 20, MY + 5.05, 0.24 };
            W const p3 = { MX + 20, MY + 10, 0.24 };
            W const q0 = { MX + 25, MY, 0.0 };
            W const q1 = { MX + 25, MY + 10, 0.24 };
            s.Add(p0, q0, p1, FLOOR, FLOOR);
            s.Add(p1, q0, q1, FLOOR, FLOOR);
            s.Add(p1, q1, p2, FLOOR, FLOOR);
            s.Add(p2, q1, p3, FLOOR, FLOOR);
            Ref const riser = s.Upright({ MX + 15, MY + 5, 0.0 }, { MX, MY + 5, 0.0 }, { MX, MY + 5, 0.24 },
                                        { MX + 15, MY + 5, 0.24 });
            s.Row(riser, low, up, MX, MY + 5, MX + 15, MY + 5);
            auto const r = s.Build(32, 32);
            Valid(r, "seam of one level");
            check(r.stats.moves >= 1,
                  "a seam between floors of one level at a row: moved (" + std::to_string(r.stats.moves) + " moves)");
        }
        {
            // an overhanging marked riser: the upper floor reaches over the lower and
            // touches the riser's top only
            Scene s;
            s.Quad(MX, MY, MX + 2, MY + 5, 0.0);
            s.Upright({ MX + 2, MY + 5, 0 }, { MX, MY + 5, 0 }, { MX, MY + 4.9, 0.5 }, { MX + 2, MY + 4.9, 0.5 }, FLOOR,
                      0);
            s.Quad(MX - 1, MY + 4.9, MX + 3, MY + 10, 0.5);
            auto const r = s.Build(32, 32);
            Valid(r, "overhang");
            check(r.stage.pieces.size() == 1, "an overhanging marked riser touched at its top: one piece");
            check(r.stats.clusters == 1 && r.stats.clustersAlone == 0 && r.stats.clusterList.size() == 1 &&
                      r.stats.clusterList[0].pieces == 1,
                  "an overhanging marked riser: one cluster, its floors in one piece");
        }
        {
            Scene s;
            s.Quad(MX, MY, MX + 2, MY + 5, 0.0);
            s.Upright({ MX + 2, MY + 5, 0 }, { MX, MY + 5, 0 }, { MX, MY + 5, 0.4 }, { MX + 2, MY + 5, 0.4 }, FLOOR, 0);
            s.Quad(MX, MY + 5, MX + 2, MY + 10, 0.4);
            auto const r = s.Build(32, 32);
            Valid(r, "two-face cluster");
            check(r.stage.pieces.size() == 1 && r.stats.clusters == 1, "a two-face cluster with no rows: one piece");
        }
        {
            Scene s;
            s.Quad(MX, MY, MX + 2, MY + 5, 0.0);
            s.Upright({ MX + 2, MY + 5, 0 }, { MX, MY + 5, 0 }, { MX, MY + 5, 0.4 }, { MX + 2, MY + 5, 0.4 }, FLOOR, 0);
            auto const r = s.Build(32, 32);
            check(r.stats.clustersAlone == 1, "a marked riser with one floor: counted alone");
        }
        {
            Scene s;
            s.Quad(MX, MY, MX + 2, MY + 5, 0.0);
            s.Upright({ MX + 2, MY + 5, 0 }, { MX, MY + 5, 0 }, { MX, MY + 5, 0.4 }, { MX + 2, MY + 5, 0.4 });
            s.Quad(MX, MY + 5, MX + 2, MY + 10, 0.4, FLOOR, MeshClasses::RULE_HILLSIDE, STEEP);
            auto const r = s.Build(32, 32);
            Valid(r, "hillside");
            check(r.stage.pieces.size() == 1 && r.stats.hillsidePairs == 1,
                  "a hillside face a step over a floor: joined");
        }
        {
            Scene s;
            s.Quad(MX, MY, MX + 1, MY + 1, 0.0);
            s.Quad(MX + 10, MY, MX + 13, MY + 3, 0.0);
            s.Quad(-1.0, MY, 0.0, MY + 1, 0.0);
            auto const r = s.Build(32, 32);
            Valid(r, "small");
            check(r.stage.pieces.size() == 2 && r.stats.smallGroups == 1,
                  "a floor of 1 sq yd goes; 9 sq yd and the edge stay");
        }
    }

    void Seeded(std::uint64_t seed)
    {
        Rng rng(seed);
        Scene s;
        std::string const tag = "seed " + std::to_string(seed);
        // terrain round the corner x = 0, y = 0 of four tiles
        int const n = 24;
        std::vector<double> hgt((n + 1) * (n + 1));
        for (double& v : hgt)
            v = rng.Range(0.0, 1.5);
        auto at = [&](int i, int j)
        { return W{ -12.0 + i, -12.0 + j, hgt[std::size_t(j) * (n + 1) + std::size_t(i)] }; };
        for (int j = 0; j < n; ++j)
            for (int i = 0; i < n; ++i)
                for (int t = 0; t < 2; ++t)
                {
                    double const roll = rng.Next();
                    std::uint8_t const cls = roll < 0.65 ? FLOOR : roll < 0.85 ? STEEP : NONE;
                    if (t == 0)
                        s.Add(at(i, j), at(i + 1, j), at(i + 1, j + 1), cls, cls);
                    else
                        s.Add(at(i, j), at(i + 1, j + 1), at(i, j + 1), cls, cls);
                }
        for (int k = 0; k < 4; ++k)
        {
            double const x = rng.Range(-11.0, 7.0);
            double const y = rng.Range(-11.0, 7.0);
            double const w = rng.Range(1.0, 4.0);
            double const d = rng.Range(1.0, 4.0);
            double const z = rng.Range(0.5, 4.0);
            s.Quad(x, y, x + w, y + d, z);
            if (rng.Next() < 0.5)
                s.Upright({ x, y, z - 2 }, { x + w, y, z - 2 }, { x + w, y, z }, { x, y, z });
        }
        // walls standing in the terrain (class none), some across a tile's edge
        for (int k = 0; k < 3; ++k)
        {
            double const x = rng.Range(-11.0, 9.0);
            double const y = rng.Range(-11.0, 9.0);
            double const a = rng.Range(0.0, 3.14159265358979);
            double const l = rng.Range(0.5, 5.0);
            W const p0 = { x, y, -1.0 };
            W const p1 = { x + l * std::cos(a), y + l * std::sin(a), -1.0 };
            s.Upright(p0, p1, { p1.x, p1.y, 3.5 }, { p0.x, p0.y, 3.5 });
        }
        std::vector<std::pair<int, int>> const tiles = { { 32, 32 }, { 31, 32 }, { 32, 31 }, { 31, 31 } };
        for (auto const& [tx, ty] : tiles)
            s.TileAt(tx, ty);
        for (auto const& [tx, ty] : tiles)
        {
            std::string const what = tag + " tile " + std::to_string(tx) + "," + std::to_string(ty);
            auto const a = s.Build(tx, ty, MeshPieces::Params());
            auto const b = s.Build(tx, ty, MeshPieces::Params(), true);
            Valid(a, what);
            check(a.stats.borderUnbalanced == 0 && a.stats.slits == 0 && a.stats.orphanHoles == 0,
                  what + ": the border balanced, no loop dropped (" + std::to_string(a.stats.borderUnbalanced) +
                      " unbalanced, " + std::to_string(a.stats.slits) + " slits)");
            std::string where;
            bool const reciprocal = Reciprocal(a, &where);
            check(reciprocal, what + ": neighbours share their border point for point (" + where + ")");
            std::vector<std::uint8_t> ba;
            std::vector<std::uint8_t> bb;
            std::string error;
            MeshStage::serialize(a.stage, ba, error);
            MeshStage::serialize(b.stage, bb, error);
            check(ba == bb, what + ": the same bytes from either order of the tiles round");
        }
    }
    // stage 3 takes a hole inside another hole, or outside its outer loop, for floor: the check refuses both, so a
    // straightening that carries a border chain across a small hole beside it is undone (0004830, PA144a)
    void CasesNested()
    {
        auto stage = [](double hx0, double hx1)
        {
            MeshStage::Stage s;
            auto loop = [&](double x0, double y0, double x1, double y1)
            {
                std::vector<std::uint32_t> ids;
                for (W const& w : { W{ x0, y0, 0.0 }, W{ x1, y0, 0.0 }, W{ x1, y1, 0.0 }, W{ x0, y1, 0.0 } })
                {
                    ids.push_back(std::uint32_t(s.points.size() / 3));
                    s.points.push_back(float(MX + w.x));
                    s.points.push_back(float(MY + w.y));
                    s.points.push_back(0.0f);
                }
                return ids;
            };
            MeshStage::Piece p;
            p.area = 1;
            p.loops.push_back(loop(0.0, 0.0, 10.0, 10.0));
            p.loops.push_back(loop(2.0, 2.0, 8.0, 8.0));
            p.loops.push_back(loop(hx0, 4.0, hx1, 5.0));
            s.pieces.push_back(p);
            return s;
        };
        MeshPieces::Check const beside = MeshPieces::checkLoops(stage(8.1, 8.4), 1.0 / 60.0);
        check(beside.Ok(), "a hole 0.1 yd beside another: ok (" + beside.first + ")");
        MeshPieces::Check const inside = MeshPieces::checkLoops(stage(7.5, 7.8), 1.0 / 60.0);
        check(inside.nested == 1 && !inside.Ok() && inside.places.size() == 1,
              "a hole inside another: nested (" + std::to_string(inside.nested) + ", " + inside.first + ")");
        MeshPieces::Check const outside = MeshPieces::checkLoops(stage(10.5, 11.0), 1.0 / 60.0);
        check(outside.nested == 1 && !outside.Ok(),
              "a hole outside the outer loop: nested (" + std::to_string(outside.nested) + ", " + outside.first + ")");
    }
} // namespace

int main(int argc, char** argv)
{
    std::uint64_t seed = 1;
    for (int i = 1; i + 1 < argc; ++i)
        if (std::strcmp(argv[i], "--seed") == 0)
            seed = std::strtoull(argv[i + 1], nullptr, 10);
    std::cout << "seeds from " << seed << "\n";
    Cases();
    CasesB();
    CasesObstacles();
    CasesNested();
    for (std::uint64_t k = 0; k < 20; ++k)
        Seeded(seed + k);
    std::cout << "mesh-pieces: " << passed << " passed, " << failed << " failed\n";
    return failed ? 1 : 0;
}
