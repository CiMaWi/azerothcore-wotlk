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
#include <array>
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

        // a level liquid's surface x0..x1, y0..y1 at z of Detour's id (water 8, magma 2, slime 4): two faces
        void Pool(double x0, double y0, double x1, double y1, double z, std::uint8_t surface = 8,
                  std::uint8_t origin = MeshFaces::ORIGIN_TERRAIN)
        {
            for (Ref const r :
                 { Add({ x0, y0, z }, { x1, y0, z }, { x1, y1, z }, MeshFaces::CLASS_LIQUID, MeshFaces::CLASS_LIQUID),
                   Add({ x0, y0, z }, { x1, y1, z }, { x0, y1, z }, MeshFaces::CLASS_LIQUID, MeshFaces::CLASS_LIQUID) })
            {
                FaceFile& file = TileAt(r.tx, r.ty).first;
                file.surface[r.at] = surface;
                file.origin[r.at] = origin;
            }
        }

        // terrain sloping along y from z0 at y0 to z1 at y1, in squares of 2 yd
        void Slope(double x0, double x1, double y0, double y1, double z0, double z1)
        {
            auto z = [&](double y) { return z0 + (z1 - z0) * (y - y0) / (y1 - y0); };
            for (double x = x0; x < x1 - 1e-9; x += 2.0)
                for (double y = y0; y < y1 - 1e-9; y += 2.0)
                {
                    W const a = { x, y, z(y) };
                    W const b = { x + 2.0, y, z(y) };
                    W const c = { x + 2.0, y + 2.0, z(y + 2.0) };
                    W const d = { x, y + 2.0, z(y + 2.0) };
                    for (Ref const r : { Add(a, b, c, MeshFaces::CLASS_FLOOR, MeshFaces::CLASS_FLOOR),
                                         Add(a, c, d, MeshFaces::CLASS_FLOOR, MeshFaces::CLASS_FLOOR) })
                        TileAt(r.tx, r.ty).first.origin[r.at] = MeshFaces::ORIGIN_TERRAIN;
                }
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

    // a loop's points seen from above, as text
    std::string LoopText(MeshPieces::Result const& r, std::size_t piece, std::size_t loop)
    {
        std::string text;
        if (piece >= r.stage.pieces.size() || loop >= r.stage.pieces[piece].loops.size())
            return text;
        for (std::uint32_t id : r.stage.pieces[piece].loops[loop])
        {
            char one[64];
            std::snprintf(one, sizeof(one), " %.3f %.3f", r.stage.points[id * std::size_t(3)],
                          r.stage.points[id * std::size_t(3) + 1]);
            text += one;
        }
        return text;
    }

    // the pieces whose area seen from above holds the place: inside the outer loop, in no hole
    std::vector<std::size_t> PiecesHolding(MeshPieces::Result const& r, double x, double y)
    {
        auto const& pts = r.stage.points;
        auto inLoop = [&](std::vector<std::uint32_t> const& loop)
        {
            bool in = false;
            for (std::size_t k = 0, j = loop.size() - 1; k < loop.size(); j = k++)
            {
                double const xi = pts[loop[k] * std::size_t(3)];
                double const yi = pts[loop[k] * std::size_t(3) + 1];
                double const xj = pts[loop[j] * std::size_t(3)];
                double const yj = pts[loop[j] * std::size_t(3) + 1];
                if ((yi > y) != (yj > y) && x < (xj - xi) * (y - yi) / (yj - yi) + xi)
                    in = !in;
            }
            return in;
        };
        std::vector<std::size_t> held;
        for (std::size_t p = 0; p < r.stage.pieces.size(); ++p)
        {
            auto const& piece = r.stage.pieces[p];
            bool in = inLoop(piece.loops[0]);
            for (std::size_t l = 1; l < piece.loops.size() && in; ++l)
                in = !inLoop(piece.loops[l]);
            if (in)
                held.push_back(p);
        }
        return held;
    }

    std::size_t PiecesAt(MeshPieces::Result const& r, double x, double y) { return PiecesHolding(r, x, y).size(); }

    // whether a piece holding the place a and one holding the place b share an edge (an edge and its reverse) whose
    // middle lies within reach of the place c seen from above
    bool JoinedAt(MeshPieces::Result const& r, double const (&ab)[4], double cx, double cy, double reach)
    {
        auto const& pts = r.stage.points;
        std::set<std::pair<std::uint32_t, std::uint32_t>> edges;
        for (std::size_t p : PiecesHolding(r, ab[0], ab[1]))
            for (auto const& loop : r.stage.pieces[p].loops)
                for (std::size_t k = 0; k < loop.size(); ++k)
                    edges.insert({ loop[k], loop[(k + 1) % loop.size()] });
        for (std::size_t p : PiecesHolding(r, ab[2], ab[3]))
            for (auto const& loop : r.stage.pieces[p].loops)
                for (std::size_t k = 0; k < loop.size(); ++k)
                {
                    std::uint32_t const u = loop[k];
                    std::uint32_t const v = loop[(k + 1) % loop.size()];
                    double const mx = (pts[u * std::size_t(3)] + pts[v * std::size_t(3)]) * 0.5;
                    double const my = (pts[u * std::size_t(3) + 1] + pts[v * std::size_t(3) + 1]) * 0.5;
                    if (edges.count({ v, u }) && std::hypot(mx - cx, my - cy) <= reach)
                        return true;
                }
        return false;
    }

    // a sloping model floor that rises out of the terrain crosses it: one walkable surface, joined along the line
    // where their heights are equal (PA144 part b). The faces as built near the crossing (10 yd, 6 yd without two
    // hanging lanterns 24 yd up):
    // Sentinel Hill's guard tower ramp (0005130 at -10512.57 1062.04, Guardtower.wmo g0) and Stormwind's harbor
    // (0004729 at -8483.2 1191.2, Sw_Harbor_Lowmain.wmo g0); kinds T terrain, F a model's floor, S its steep, N its
    // none faces.
    // Where the model lies under the terrain within a bot's height only the terrain is left (a), where it lies over
    // it only the model (b); before, the two cut lines lay up to 0.3 yd apart with no shared point
    void CasesCrossing()
    {
        MeshPieces::Params const full;
        static double const tower[114][9] = {
            { -10502.083, 1064.58325, 55.8866577, -10504.166, 1062.5, 55.8406677, -10500, 1062.5, 56.3691597 },
            { -10504.166, 1066.66663, 55.4852715, -10502.083, 1064.58325, 55.8866577, -10500, 1066.66663, 55.8908386 },
            { -10504.166, 1066.66663, 55.4852715, -10504.166, 1062.5, 55.8406677, -10502.083, 1064.58325, 55.8866577 },
            { -10502.083, 1060.41663, 56.4945946, -10504.166, 1058.33325, 56.2604523, -10500, 1058.33325, 56.380867 },
            { -10504.166, 1062.5, 55.8406677, -10502.083, 1060.41663, 56.4945946, -10500, 1062.5, 56.3691597 },
            { -10504.166, 1062.5, 55.8406677, -10504.166, 1058.33325, 56.2604523, -10502.083, 1060.41663, 56.4945946 },
            { -10502.083, 1056.24988, 56.2311821, -10504.166, 1054.16663, 56.0605927, -10500, 1054.16663, 56.3934097 },
            { -10504.166, 1058.33325, 56.2604523, -10502.083, 1056.24988, 56.2311821, -10500, 1058.33325, 56.380867 },
            { -10504.166, 1058.33325, 56.2604523, -10504.166, 1054.16663, 56.0605927, -10502.083, 1056.24988,
              56.2311821 },
            { -10502.083, 1052.08325, 56.2838669, -10504.166, 1050, 56.1065865, -10500, 1050, 56.4109726 },
            { -10504.166, 1054.16663, 56.0605927, -10502.083, 1052.08325, 56.2838669, -10500, 1054.16663, 56.3934097 },
            { -10504.166, 1054.16663, 56.0605927, -10504.166, 1050, 56.1065865, -10502.083, 1052.08325, 56.2838669 },
            { -10506.249, 1064.58325, 55.3899422, -10504.166, 1062.5, 55.8406677, -10504.166, 1066.66663, 55.4852715 },
            { -10506.249, 1064.58325, 55.3899422, -10508.333, 1062.5, 55.6508446, -10504.166, 1062.5, 55.8406677 },
            { -10508.333, 1066.66663, 55.0504341, -10506.249, 1064.58325, 55.3899422, -10504.166, 1066.66663,
              55.4852715 },
            { -10508.333, 1066.66663, 55.0504341, -10508.333, 1062.5, 55.6508446, -10506.249, 1064.58325, 55.3899422 },
            { -10506.249, 1060.41663, 55.9569016, -10504.166, 1058.33325, 56.2604523, -10504.166, 1062.5, 55.8406677 },
            { -10506.249, 1060.41663, 55.9569016, -10508.333, 1058.33325, 55.9309807, -10504.166, 1058.33325,
              56.2604523 },
            { -10508.333, 1062.5, 55.6508446, -10506.249, 1060.41663, 55.9569016, -10504.166, 1062.5, 55.8406677 },
            { -10508.333, 1062.5, 55.6508446, -10508.333, 1058.33325, 55.9309807, -10506.249, 1060.41663, 55.9569016 },
            { -10506.249, 1056.24988, 55.8231049, -10504.166, 1054.16663, 56.0605927, -10504.166, 1058.33325,
              56.2604523 },
            { -10506.249, 1056.24988, 55.8231049, -10508.333, 1054.16663, 55.7244301, -10504.166, 1054.16663,
              56.0605927 },
            { -10508.333, 1058.33325, 55.9309807, -10506.249, 1056.24988, 55.8231049, -10504.166, 1058.33325,
              56.2604523 },
            { -10508.333, 1058.33325, 55.9309807, -10508.333, 1054.16663, 55.7244301, -10506.249, 1056.24988,
              55.8231049 },
            { -10506.249, 1052.08325, 55.8958588, -10504.166, 1050, 56.1065865, -10504.166, 1054.16663, 56.0605927 },
            { -10506.249, 1052.08325, 55.8958588, -10508.333, 1050, 55.6893082, -10504.166, 1050, 56.1065865 },
            { -10508.333, 1054.16663, 55.7244301, -10506.249, 1052.08325, 55.8958588, -10504.166, 1054.16663,
              56.0605927 },
            { -10508.333, 1054.16663, 55.7244301, -10508.333, 1050, 55.6893082, -10506.249, 1052.08325, 55.8958588 },
            { -10510.416, 1064.58325, 55.2335663, -10508.333, 1062.5, 55.6508446, -10508.333, 1066.66663, 55.0504341 },
            { -10510.416, 1064.58325, 55.2335663, -10512.5, 1062.5, 55.6943283, -10508.333, 1062.5, 55.6508446 },
            { -10512.5, 1066.66663, 54.9643021, -10510.416, 1064.58325, 55.2335663, -10508.333, 1066.66663,
              55.0504341 },
            { -10512.5, 1066.66663, 54.9643021, -10512.5, 1062.5, 55.6943283, -10510.416, 1064.58325, 55.2335663 },
            { -10510.416, 1060.41663, 55.814743, -10508.333, 1058.33325, 55.9309807, -10508.333, 1062.5, 55.6508446 },
            { -10510.416, 1060.41663, 55.814743, -10512.5, 1058.33325, 55.8364868, -10508.333, 1058.33325, 55.9309807 },
            { -10512.5, 1062.5, 55.6943283, -10510.416, 1060.41663, 55.814743, -10508.333, 1062.5, 55.6508446 },
            { -10512.5, 1062.5, 55.6943283, -10512.5, 1058.33325, 55.8364868, -10510.416, 1060.41663, 55.814743 },
            { -10510.416, 1056.24988, 55.6182327, -10508.333, 1054.16663, 55.7244301, -10508.333, 1058.33325,
              55.9309807 },
            { -10510.416, 1056.24988, 55.6182327, -10512.5, 1054.16663, 55.5822716, -10508.333, 1054.16663,
              55.7244301 },
            { -10512.5, 1058.33325, 55.8364868, -10510.416, 1056.24988, 55.6182327, -10508.333, 1058.33325,
              55.9309807 },
            { -10512.5, 1058.33325, 55.8364868, -10512.5, 1054.16663, 55.5822716, -10510.416, 1056.24988, 55.6182327 },
            { -10510.416, 1052.08325, 55.6265945, -10508.333, 1050, 55.6893082, -10508.333, 1054.16663, 55.7244301 },
            { -10510.416, 1052.08325, 55.6265945, -10512.5, 1050, 55.4927979, -10508.333, 1050, 55.6893082 },
            { -10512.5, 1054.16663, 55.5822716, -10510.416, 1052.08325, 55.6265945, -10508.333, 1054.16663,
              55.7244301 },
            { -10512.5, 1054.16663, 55.5822716, -10512.5, 1050, 55.4927979, -10510.416, 1052.08325, 55.6265945 },
            { -10514.583, 1064.58325, 55.3514748, -10512.5, 1062.5, 55.6943283, -10512.5, 1066.66663, 54.9643021 },
            { -10514.583, 1064.58325, 55.3514748, -10516.666, 1062.5, 55.7637329, -10512.5, 1062.5, 55.6943283 },
            { -10516.666, 1066.66663, 55.030365, -10514.583, 1064.58325, 55.3514748, -10512.5, 1066.66663, 54.9643021 },
            { -10516.666, 1066.66663, 55.030365, -10516.666, 1062.5, 55.7637329, -10514.583, 1064.58325, 55.3514748 },
            { -10514.583, 1060.41663, 55.9635925, -10512.5, 1058.33325, 55.8364868, -10512.5, 1062.5, 55.6943283 },
            { -10514.583, 1060.41663, 55.9635925, -10516.666, 1058.33325, 55.8364868, -10512.5, 1058.33325,
              55.8364868 },
            { -10516.666, 1062.5, 55.7637329, -10514.583, 1060.41663, 55.9635925, -10512.5, 1062.5, 55.6943283 },
            { -10516.666, 1062.5, 55.7637329, -10516.666, 1058.33325, 55.8364868, -10514.583, 1060.41663, 55.9635925 },
            { -10514.583, 1056.24988, 55.4743996, -10512.5, 1054.16663, 55.5822716, -10512.5, 1058.33325, 55.8364868 },
            { -10514.583, 1056.24988, 55.4743996, -10516.666, 1054.16663, 55.6500092, -10512.5, 1054.16663,
              55.5822716 },
            { -10516.666, 1058.33325, 55.8364868, -10514.583, 1056.24988, 55.4743996, -10512.5, 1058.33325,
              55.8364868 },
            { -10516.666, 1058.33325, 55.8364868, -10516.666, 1054.16663, 55.6500092, -10514.583, 1056.24988,
              55.4743996 },
            { -10514.583, 1052.08325, 55.6123772, -10512.5, 1050, 55.4927979, -10512.5, 1054.16663, 55.5822716 },
            { -10514.583, 1052.08325, 55.6123772, -10516.666, 1050, 55.9828262, -10512.5, 1050, 55.4927979 },
            { -10516.666, 1054.16663, 55.6500092, -10514.583, 1052.08325, 55.6123772, -10512.5, 1054.16663,
              55.5822716 },
            { -10516.666, 1054.16663, 55.6500092, -10516.666, 1050, 55.9828262, -10514.583, 1052.08325, 55.6123772 },
            { -10518.749, 1064.58325, 55.0161514, -10516.666, 1062.5, 55.7637329, -10516.666, 1066.66663, 55.030365 },
            { -10518.749, 1064.58325, 55.0161514, -10520.833, 1062.5, 55.2636719, -10516.666, 1062.5, 55.7637329 },
            { -10520.833, 1066.66663, 54.7326698, -10518.749, 1064.58325, 55.0161514, -10516.666, 1066.66663,
              55.030365 },
            { -10520.833, 1066.66663, 54.7326698, -10520.833, 1062.5, 55.2636719, -10518.749, 1064.58325, 55.0161514 },
            { -10518.749, 1060.41663, 55.7913284, -10516.666, 1058.33325, 55.8364868, -10516.666, 1062.5, 55.7637329 },
            { -10518.749, 1060.41663, 55.7913284, -10520.833, 1058.33325, 55.766243, -10516.666, 1058.33325,
              55.8364868 },
            { -10520.833, 1062.5, 55.2636719, -10518.749, 1060.41663, 55.7913284, -10516.666, 1062.5, 55.7637329 },
            { -10520.833, 1062.5, 55.2636719, -10520.833, 1058.33325, 55.766243, -10518.749, 1060.41663, 55.7913284 },
            { -10518.749, 1056.24988, 55.772934, -10516.666, 1054.16663, 55.6500092, -10516.666, 1058.33325,
              55.8364868 },
            { -10518.749, 1056.24988, 55.772934, -10520.833, 1054.16663, 56.0229645, -10516.666, 1054.16663,
              55.6500092 },
            { -10520.833, 1058.33325, 55.766243, -10518.749, 1056.24988, 55.772934, -10516.666, 1058.33325,
              55.8364868 },
            { -10520.833, 1058.33325, 55.766243, -10520.833, 1054.16663, 56.0229645, -10518.749, 1056.24988,
              55.772934 },
            { -10518.749, 1052.08325, 56.0146027, -10516.666, 1050, 55.9828262, -10516.666, 1054.16663, 55.6500092 },
            { -10518.749, 1052.08325, 56.0146027, -10520.833, 1050, 56.4920845, -10516.666, 1050, 55.9828262 },
            { -10520.833, 1054.16663, 56.0229645, -10518.749, 1052.08325, 56.0146027, -10516.666, 1054.16663,
              55.6500092 },
            { -10520.833, 1054.16663, 56.0229645, -10520.833, 1050, 56.4920845, -10518.749, 1052.08325, 56.0146027 },
            { -10522.916, 1064.58325, 54.5988731, -10520.833, 1062.5, 55.2636719, -10520.833, 1066.66663, 54.7326698 },
            { -10522.916, 1064.58325, 54.5988731, -10525, 1062.5, 55.0220032, -10520.833, 1062.5, 55.2636719 },
            { -10525, 1066.66663, 54.3070335, -10522.916, 1064.58325, 54.5988731, -10520.833, 1066.66663, 54.7326698 },
            { -10522.916, 1060.41663, 55.5831108, -10520.833, 1058.33325, 55.766243, -10520.833, 1062.5, 55.2636719 },
            { -10522.916, 1060.41663, 55.5831108, -10525, 1058.33325, 55.9443588, -10520.833, 1058.33325, 55.766243 },
            { -10525, 1062.5, 55.0220032, -10522.916, 1060.41663, 55.5831108, -10520.833, 1062.5, 55.2636719 },
            { -10522.916, 1056.24988, 56.2688141, -10520.833, 1054.16663, 56.0229645, -10520.833, 1058.33325,
              55.766243 },
            { -10522.916, 1056.24988, 56.2688141, -10525, 1054.16663, 56.1592674, -10520.833, 1054.16663, 56.0229645 },
            { -10525, 1058.33325, 55.9443588, -10522.916, 1056.24988, 56.2688141, -10520.833, 1058.33325, 55.766243 },
            { -10522.916, 1052.08325, 56.2328568, -10520.833, 1050, 56.4920845, -10520.833, 1054.16663, 56.0229645 },
            { -10522.916, 1052.08325, 56.2328568, -10525, 1050, 56.949501, -10520.833, 1050, 56.4920845 },
            { -10525, 1054.16663, 56.1592674, -10522.916, 1052.08325, 56.2328568, -10520.833, 1054.16663, 56.0229645 },
            { -10504.1865, 1068.75439, 54.4349251, -10516.0898, 1064.0802, 54.483345, -10510.377, 1049.57935,
              60.5179787 },
            { -10510.377, 1049.57935, 60.5179787, -10503.0342, 1052.47217, 60.5179787, -10504.1865, 1068.75439,
              54.4349251 },
            { -10516.0898, 1064.0802, 54.483345, -10527.9131, 1059.42273, 54.483345, -10510.377, 1049.57935,
              60.5179787 },
            { -10517.7207, 1046.68665, 60.5179787, -10510.377, 1049.57935, 60.5179787, -10527.9131, 1059.42273,
              54.483345 },
            { -10502.7324, 1048.81067, 60.5179825, -10503.0342, 1052.47217, 60.5179787, -10510.377, 1049.57935,
              60.5179787 },
            { -10503.0078, 1052.48242, 65.9281158, -10502.7324, 1048.81067, 60.5179825, -10502.7324, 1048.81067,
              65.9264832 },
            { -10502.7324, 1048.81067, 60.5179825, -10503.0078, 1052.48242, 65.9281158, -10503.0342, 1052.47217,
              60.5179787 },
            { -10500.376, 1052.97839, 65.9281158, -10503.126, 1053.79602, 61.3030281, -10503.0078, 1052.48242,
              65.9281158 },
            { -10503.126, 1053.79602, 61.3030281, -10500.376, 1052.97839, 65.9281158, -10500.3525, 1054.29761,
              61.3030281 },
            { -10503.0342, 1052.47217, 60.5179787, -10503.0078, 1052.48242, 65.9281158, -10503.126, 1053.79602,
              61.3030281 },
            { -10503.0078, 1052.48242, 67.7626114, -10502.7324, 1048.81067, 65.9264832, -10502.7324, 1048.81067,
              67.7609787 },
            { -10502.7324, 1048.81067, 65.9264832, -10503.0078, 1052.48242, 67.7626114, -10503.0078, 1052.48242,
              65.9281158 },
            { -10500.376, 1052.97839, 65.9281158, -10503.0078, 1052.48242, 65.9281158, -10503.0078, 1052.48242,
              67.7626114 },
            { -10503.0078, 1052.48242, 67.7626114, -10500.376, 1052.97839, 67.7626114, -10500.376, 1052.97839,
              65.9281158 },
            { -10500.376, 1052.97839, 67.7626114, -10502.7324, 1048.81067, 67.7609787, -10500.4482, 1049.22375,
              67.7609787 },
            { -10502.7324, 1048.81067, 67.7609787, -10500.376, 1052.97839, 67.7626114, -10503.0078, 1052.48242,
              67.7626114 },
            { -10503.0342, 1052.47217, 60.5179787, -10503.126, 1053.79602, 61.3030281, -10504.1865, 1068.75439,
              56.0106544 },
            { -10527.9131, 1059.42273, 54.483345, -10527.9131, 1059.42273, 56.0590744, -10518.5566, 1047.7179,
              61.3030281 },
            { -10518.5566, 1047.7179, 61.3030281, -10517.7207, 1046.68665, 60.5179787, -10527.9131, 1059.42273,
              54.483345 },
            { -10527.9131, 1059.42273, 56.0590744, -10530.7959, 1057.69128, 56.0590744, -10520.9268, 1046.19324,
              61.3030281 },
            { -10520.9268, 1046.19324, 61.3030281, -10518.5566, 1047.7179, 61.3030281, -10527.9131, 1059.42273,
              56.0590744 },
            { -10530.7959, 1057.69128, 56.0590744, -10530.7959, 1057.69128, 54.483345, -10520.9268, 1046.19324,
              54.483345 },
            { -10520.9268, 1046.19324, 54.483345, -10520.9268, 1046.19324, 61.3030281, -10530.7959, 1057.69128,
              56.0590744 },
            { -10500.8975, 1069.45435, 56.0106544, -10504.1865, 1068.75439, 56.0106544, -10503.126, 1053.79602,
              61.3030281 },
            { -10503.126, 1053.79602, 61.3030281, -10500.3525, 1054.29761, 61.3030281, -10500.8975, 1069.45435,
              56.0106544 },
            { -10504.1865, 1068.75439, 56.0106544, -10504.1865, 1068.75439, 54.4349251, -10503.0342, 1052.47217,
              60.5179787 },
        };
        static double const harbor[124][9] = {
            { -8477.08203, 1197.91663, 5.59640503, -8479.16602, 1195.83337, 5.6618042, -8474.99902, 1195.83337,
              5.77630615 },
            { -8479.16602, 1200, 5.49008179, -8479.16602, 1195.83337, 5.6618042, -8477.08203, 1197.91663, 5.59640503 },
            { -8477.08203, 1193.75, 5.53915405, -8479.16602, 1191.66675, 5.91531372, -8474.99902, 1191.66675,
              5.62094116 },
            { -8479.16602, 1195.83337, 5.6618042, -8477.08203, 1193.75, 5.53915405, -8474.99902, 1195.83337,
              5.77630615 },
            { -8479.16602, 1195.83337, 5.6618042, -8479.16602, 1191.66675, 5.91531372, -8477.08203, 1193.75,
              5.53915405 },
            { -8477.08203, 1189.58337, 6.37329102, -8479.16602, 1187.5, 6.16882324, -8474.99902, 1187.5, 6.90481567 },
            { -8479.16602, 1191.66675, 5.91531372, -8477.08203, 1189.58337, 6.37329102, -8474.99902, 1191.66675,
              5.62094116 },
            { -8479.16602, 1191.66675, 5.91531372, -8479.16602, 1187.5, 6.16882324, -8477.08203, 1189.58337,
              6.37329102 },
            { -8477.08203, 1185.41663, 6.83123779, -8479.16602, 1183.33337, 6.3651123, -8474.99902, 1183.33337,
              7.63265991 },
            { -8479.16602, 1187.5, 6.16882324, -8477.08203, 1185.41663, 6.83123779, -8474.99902, 1187.5, 6.90481567 },
            { -8479.16602, 1187.5, 6.16882324, -8479.16602, 1183.33337, 6.3651123, -8477.08203, 1185.41663,
              6.83123779 },
            { -8481.24902, 1197.91663, 5.53097534, -8479.16602, 1195.83337, 5.6618042, -8479.16602, 1200, 5.49008179 },
            { -8481.24902, 1197.91663, 5.53097534, -8483.33301, 1195.83337, 5.58004761, -8479.16602, 1195.83337,
              5.6618042 },
            { -8483.33301, 1200, 5.47372437, -8483.33301, 1195.83337, 5.58004761, -8481.24902, 1197.91663, 5.53097534 },
            { -8481.24902, 1193.75, 5.66998291, -8479.16602, 1191.66675, 5.91531372, -8479.16602, 1195.83337,
              5.6618042 },
            { -8481.24902, 1193.75, 5.66998291, -8483.33301, 1191.66675, 5.64544678, -8479.16602, 1191.66675,
              5.91531372 },
            { -8483.33301, 1195.83337, 5.58004761, -8481.24902, 1193.75, 5.66998291, -8479.16602, 1195.83337,
              5.6618042 },
            { -8483.33301, 1195.83337, 5.58004761, -8483.33301, 1191.66675, 5.64544678, -8481.24902, 1193.75,
              5.66998291 },
            { -8481.24902, 1189.58337, 5.82537842, -8479.16602, 1187.5, 6.16882324, -8479.16602, 1191.66675,
              5.91531372 },
            { -8481.24902, 1189.58337, 5.82537842, -8483.33301, 1187.5, 5.68634033, -8479.16602, 1187.5, 6.16882324 },
            { -8483.33301, 1191.66675, 5.64544678, -8481.24902, 1189.58337, 5.82537842, -8479.16602, 1191.66675,
              5.91531372 },
            { -8483.33301, 1191.66675, 5.64544678, -8483.33301, 1187.5, 5.68634033, -8481.24902, 1189.58337,
              5.82537842 },
            { -8481.24902, 1185.41663, 5.83355713, -8479.16602, 1183.33337, 6.3651123, -8479.16602, 1187.5,
              6.16882324 },
            { -8481.24902, 1185.41663, 5.83355713, -8483.33301, 1183.33337, 5.67816162, -8479.16602, 1183.33337,
              6.3651123 },
            { -8483.33301, 1187.5, 5.68634033, -8481.24902, 1185.41663, 5.83355713, -8479.16602, 1187.5, 6.16882324 },
            { -8483.33301, 1187.5, 5.68634033, -8483.33301, 1183.33337, 5.67816162, -8481.24902, 1185.41663,
              5.83355713 },
            { -8485.41602, 1197.91663, 5.52279663, -8483.33301, 1195.83337, 5.58004761, -8483.33301, 1200, 5.47372437 },
            { -8485.41602, 1197.91663, 5.52279663, -8487.49902, 1195.83337, 5.58004761, -8483.33301, 1195.83337,
              5.58004761 },
            { -8487.49902, 1200, 5.46554565, -8487.49902, 1195.83337, 5.58004761, -8485.41602, 1197.91663, 5.52279663 },
            { -8485.41602, 1193.75, 5.60458374, -8483.33301, 1191.66675, 5.64544678, -8483.33301, 1195.83337,
              5.58004761 },
            { -8485.41602, 1193.75, 5.60458374, -8487.49902, 1191.66675, 5.62911987, -8483.33301, 1191.66675,
              5.64544678 },
            { -8487.49902, 1195.83337, 5.58004761, -8485.41602, 1193.75, 5.60458374, -8483.33301, 1195.83337,
              5.58004761 },
            { -8487.49902, 1195.83337, 5.58004761, -8487.49902, 1191.66675, 5.62911987, -8485.41602, 1193.75,
              5.60458374 },
            { -8485.41602, 1189.58337, 5.63726807, -8483.33301, 1187.5, 5.68634033, -8483.33301, 1191.66675,
              5.64544678 },
            { -8485.41602, 1189.58337, 5.63726807, -8487.49902, 1187.5, 5.67816162, -8483.33301, 1187.5, 5.68634033 },
            { -8487.49902, 1191.66675, 5.62911987, -8485.41602, 1189.58337, 5.63726807, -8483.33301, 1191.66675,
              5.64544678 },
            { -8487.49902, 1191.66675, 5.62911987, -8487.49902, 1187.5, 5.67816162, -8485.41602, 1189.58337,
              5.63726807 },
            { -8485.41602, 1185.41663, 5.71087646, -8483.33301, 1183.33337, 5.67816162, -8483.33301, 1187.5,
              5.68634033 },
            { -8485.41602, 1185.41663, 5.71087646, -8487.49902, 1183.33337, 6.53683472, -8483.33301, 1183.33337,
              5.67816162 },
            { -8487.49902, 1187.5, 5.67816162, -8485.41602, 1185.41663, 5.71087646, -8483.33301, 1187.5, 5.68634033 },
            { -8487.49902, 1187.5, 5.67816162, -8487.49902, 1183.33337, 6.53683472, -8485.41602, 1185.41663,
              5.71087646 },
            { -8489.58203, 1197.91663, 5.53097534, -8487.49902, 1195.83337, 5.58004761, -8487.49902, 1200, 5.46554565 },
            { -8489.58203, 1197.91663, 5.53097534, -8491.66602, 1195.83337, 5.58822632, -8487.49902, 1195.83337,
              5.58004761 },
            { -8489.58203, 1193.75, 5.61276245, -8487.49902, 1191.66675, 5.62911987, -8487.49902, 1195.83337,
              5.58004761 },
            { -8489.58203, 1193.75, 5.61276245, -8491.66602, 1191.66675, 5.65362549, -8487.49902, 1191.66675,
              5.62911987 },
            { -8491.66602, 1195.83337, 5.58822632, -8489.58203, 1193.75, 5.61276245, -8487.49902, 1195.83337,
              5.58004761 },
            { -8489.58203, 1189.58337, 5.64544678, -8487.49902, 1187.5, 5.67816162, -8487.49902, 1191.66675,
              5.62911987 },
            { -8489.58203, 1189.58337, 5.64544678, -8491.66602, 1187.5, 5.84173584, -8487.49902, 1187.5, 5.67816162 },
            { -8491.66602, 1191.66675, 5.65362549, -8489.58203, 1189.58337, 5.64544678, -8487.49902, 1191.66675,
              5.62911987 },
            { -8489.58203, 1185.41663, 6.30786133, -8487.49902, 1183.33337, 6.53683472, -8487.49902, 1187.5,
              5.67816162 },
            { -8489.58203, 1185.41663, 6.30786133, -8491.66602, 1183.33337, 8.00064087, -8487.49902, 1183.33337,
              6.53683472 },
            { -8491.66602, 1187.5, 5.84173584, -8489.58203, 1185.41663, 6.30786133, -8487.49902, 1187.5, 5.67816162 },
            { -8487.73242, 1178.90222, 7.37463665, -8487.73242, 1178.67358, 12.2618675, -8487.73242, 1191.25415,
              6.88514471 },
            { -8487.73242, 1178.67358, 12.2618675, -8487.73242, 1178.55933, 16.2797661, -8487.73242, 1191.25415,
              6.88514471 },
            { -8487.73242, 1191.25415, 6.88514471, -8487.73242, 1178.55933, 16.2797661, -8487.73242, 1189.83496,
              11.1418991 },
            { -8485.71484, 1178.59619, 15.5466318, -8485.71484, 1178.59619, 6.93405437, -8485.71484, 1189.8894,
              10.99403 },
            { -8485.71484, 1191.27771, 6.82997179, -8485.71484, 1189.8894, 10.99403, -8485.71484, 1178.59619,
              6.93405437 },
            { -8487.80078, 1193.93591, 37.1464195, -8487.80078, 1193.94946, 34.5459442, -8490.58301, 1193.93591,
              37.1464195 },
            { -8490.58301, 1193.94946, 34.5459442, -8490.58301, 1193.93591, 37.1464195, -8487.80078, 1193.94946,
              34.5459442 },
            { -8485.54883, 1193.8252, 11.1486969, -8485.54883, 1194.73547, 8.88078594, -8487.89844, 1193.8252,
              11.1486959 },
            { -8487.89844, 1194.73547, 8.88078308, -8487.89844, 1193.8252, 11.1486959, -8485.54883, 1194.73547,
              8.88078594 },
            { -8485.71484, 1182.54236, 4.20663357, -8485.71484, 1194.68201, 6.14552689, -8485.71484, 1178.59619,
              4.20663023 },
            { -8485.71484, 1191.45093, 4.206635, -8485.71484, 1194.68201, 6.14552689, -8485.71484, 1182.54236,
              4.20663357 },
            { -8485.71484, 1186.65845, 4.20663404, -8485.71484, 1191.45093, 4.206635, -8485.71484, 1182.54236,
              4.20663357 },
            { -8485.71484, 1194.97461, 4.2066288, -8485.71484, 1194.68201, 6.14552689, -8485.71484, 1191.45093,
              4.206635 },
            { -8485.71484, 1178.59619, 6.35984802, -8485.71484, 1193.66431, 6.81038475, -8485.71484, 1191.27771,
              6.82997179 },
            { -8485.71484, 1178.59619, 6.93405437, -8485.71484, 1178.59619, 6.35984802, -8485.71484, 1191.27771,
              6.82997179 },
            { -8485.71484, 1194.68201, 6.14552689, -8485.71484, 1193.66431, 6.81038475, -8485.71484, 1178.59619,
              6.35984802 },
            { -8485.71484, 1194.68201, 6.14552689, -8485.71484, 1194.97461, 4.2066288, -8488.23926, 1194.69519,
              6.11933041 },
            { -8488.23926, 1194.97461, 4.20662975, -8488.23926, 1194.69519, 6.11933041, -8485.71484, 1194.97461,
              4.2066288 },
            { -8485.71484, 1194.97461, 3.5382247, -8488.23926, 1194.97461, 3.53822303, -8485.71484, 1194.97461,
              4.2066288 },
            { -8488.23926, 1194.97461, 4.20662975, -8485.71484, 1194.97461, 4.2066288, -8488.23926, 1194.97461,
              3.53822303 },
            { -8487.73242, 1193.67493, 6.78921509, -8488.23926, 1179.53467, 6.57846212, -8487.73242, 1191.25415,
              6.88514471 },
            { -8488.23926, 1179.53467, 6.57846212, -8487.73242, 1178.90222, 7.37463665, -8487.73242, 1191.25415,
              6.88514471 },
            { -8488.23926, 1194.97461, 4.20662975, -8488.23926, 1194.97461, 3.53822303, -8488.23926, 1194.69519,
              6.11933041 },
            { -8488.23926, 1194.97461, 3.53822303, -8488.23926, 1179.3595, 4.17923307, -8488.23926, 1194.69519,
              6.11933041 },
            { -8488.23926, 1179.3595, 4.17923307, -8488.23926, 1179.53467, 6.57846212, -8488.23926, 1194.69519,
              6.11933041 },
            { -8488.23926, 1194.69519, 6.11933041, -8488.23926, 1179.53467, 6.57846212, -8487.73242, 1193.67493,
              6.78921509 },
            { -8487.73242, 1193.67493, 6.78921509, -8485.71484, 1193.66431, 6.81038475, -8488.23926, 1194.69519,
              6.11933041 },
            { -8485.71484, 1194.68201, 6.14552689, -8488.23926, 1194.69519, 6.11933041, -8485.71484, 1193.66431,
              6.81038475 },
            { -8485.71484, 1178.59619, 4.20663023, -8485.71484, 1194.68201, 6.14552689, -8485.71484, 1178.59619,
              6.35984802 },
            { -8485.71484, 1191.45093, 11.9969606, -8487.73242, 1191.45093, 11.9969587, -8485.71484, 1178.59619,
              17.7973633 },
            { -8487.73242, 1178.59619, 17.7973824, -8485.71484, 1178.59619, 17.7973633, -8487.73242, 1191.45093,
              11.9969587 },
            { -8485.71484, 1192.23267, 10.0493765, -8485.71484, 1191.45093, 11.9969606, -8485.71484, 1189.8894,
              10.99403 },
            { -8485.71484, 1189.8894, 10.99403, -8485.71484, 1191.45093, 11.9969606, -8485.71484, 1178.59619,
              15.5466318 },
            { -8485.71484, 1191.45093, 11.9969606, -8485.71484, 1178.59619, 17.7973633, -8485.71484, 1178.59619,
              15.5466318 },
            { -8487.73242, 1193.67493, 6.78921509, -8487.73242, 1193.0144, 8.10179329, -8485.71484, 1193.66431,
              6.81038475 },
            { -8485.71484, 1193.0144, 8.1017952, -8485.71484, 1193.66431, 6.81038475, -8487.73242, 1193.0144,
              8.10179329 },
            { -8485.71484, 1193.0144, 8.1017952, -8487.73242, 1193.0144, 8.10179329, -8485.71484, 1192.23267,
              10.0493765 },
            { -8487.73242, 1192.23267, 10.0493746, -8485.71484, 1192.23267, 10.0493765, -8487.73242, 1193.0144,
              8.10179329 },
            { -8487.73242, 1191.45093, 11.9969587, -8485.71484, 1191.45093, 11.9969606, -8487.89844, 1193.8252,
              11.1486959 },
            { -8485.54883, 1193.8252, 11.1486969, -8487.89844, 1193.8252, 11.1486959, -8485.71484, 1191.45093,
              11.9969606 },
            { -8487.73242, 1192.23267, 10.0493746, -8487.73242, 1191.45093, 11.9969587, -8487.89844, 1194.73547,
              8.88078308 },
            { -8487.89844, 1193.8252, 11.1486959, -8487.89844, 1194.73547, 8.88078308, -8487.73242, 1191.45093,
              11.9969587 },
            { -8485.71484, 1192.23267, 10.0493765, -8487.73242, 1192.23267, 10.0493746, -8485.54883, 1194.73547,
              8.88078594 },
            { -8487.89844, 1194.73547, 8.88078308, -8485.54883, 1194.73547, 8.88078594, -8487.73242, 1192.23267,
              10.0493746 },
            { -8485.71484, 1191.45093, 11.9969606, -8485.71484, 1192.23267, 10.0493765, -8485.54883, 1193.8252,
              11.1486969 },
            { -8485.54883, 1194.73547, 8.88078594, -8485.54883, 1193.8252, 11.1486969, -8485.71484, 1192.23267,
              10.0493765 },
            { -8487.73242, 1178.59619, 17.7973824, -8487.73242, 1191.45093, 11.9969587, -8487.73242, 1178.55933,
              16.2797661 },
            { -8487.73242, 1178.55933, 16.2797661, -8487.73242, 1191.45093, 11.9969587, -8487.73242, 1189.83496,
              11.1418991 },
            { -8487.73242, 1191.45093, 11.9969587, -8487.73242, 1192.23267, 10.0493746, -8487.73242, 1189.83496,
              11.1418991 },
            { -8485.71484, 1193.66431, 6.81038475, -8485.71484, 1193.0144, 8.1017952, -8485.71484, 1191.27771,
              6.82997179 },
            { -8485.71484, 1193.0144, 8.1017952, -8485.71484, 1192.23267, 10.0493765, -8485.71484, 1191.27771,
              6.82997179 },
            { -8485.71484, 1191.27771, 6.82997179, -8485.71484, 1192.23267, 10.0493765, -8485.71484, 1189.8894,
              10.99403 },
            { -8490.04688, 1187.93604, 36.2284355, -8490.02539, 1183.11633, 32.9449692, -8488.33594, 1187.93604,
              36.2284355 },
            { -8488.35742, 1183.11633, 32.9449692, -8488.33594, 1187.93604, 36.2284355, -8490.02539, 1183.11633,
              32.9449692 },
            { -8488.33594, 1187.93604, 36.2284355, -8488.35742, 1183.11633, 32.9449692, -8488.33594, 1188.83215,
              34.9032707 },
            { -8488.35742, 1183.98987, 31.6531067, -8488.33594, 1188.83215, 34.9032707, -8488.35742, 1183.11633,
              32.9449692 },
            { -8488.33594, 1188.83215, 34.9032707, -8488.35742, 1183.98987, 31.6531067, -8490.04688, 1188.83215,
              34.9032707 },
            { -8490.02539, 1183.98987, 31.6531067, -8490.04688, 1188.83215, 34.9032707, -8488.35742, 1183.98987,
              31.6531067 },
            { -8490.58301, 1193.93591, 37.1464195, -8490.29199, 1183.20374, 36.8346481, -8487.80078, 1193.93591,
              37.1464195 },
            { -8488.0918, 1183.20374, 36.8346481, -8487.80078, 1193.93591, 37.1464195, -8490.29199, 1183.20374,
              36.8346481 },
            { -8487.80078, 1193.93591, 37.1464195, -8488.0918, 1183.20374, 36.8346481, -8487.80078, 1193.94946,
              34.5459442 },
            { -8488.0918, 1183.21448, 34.777256, -8487.80078, 1193.94946, 34.5459442, -8488.0918, 1183.20374,
              36.8346481 },
            { -8487.80078, 1193.94946, 34.5459442, -8488.0918, 1183.21448, 34.777256, -8490.58301, 1193.94946,
              34.5459442 },
            { -8490.29199, 1183.21448, 34.777256, -8490.58301, 1193.94946, 34.5459442, -8488.0918, 1183.21448,
              34.777256 },
            { -8487.73242, 1193.67493, 6.78921509, -8487.73242, 1191.25415, 6.88514471, -8487.73242, 1193.0144,
              8.10179329 },
            { -8487.73242, 1193.0144, 8.10179329, -8487.73242, 1191.25415, 6.88514471, -8487.73242, 1192.23267,
              10.0493746 },
            { -8487.73242, 1192.23267, 10.0493746, -8487.73242, 1191.25415, 6.88514471, -8487.73242, 1189.83496,
              11.1418991 },
            { -8485.9707, 1196.51282, 3.39889479, -8474.45605, 1196.51282, 3.39889479, -8474.45605, 1177.57605,
              3.39889503 },
            { -8474.45605, 1177.57605, 3.39889503, -8485.9707, 1177.57605, 3.39889503, -8485.9707, 1196.51282,
              3.39889479 },
            { -8485.9707, 1196.51282, 3.39889479, -8485.9707, 1177.79712, 18.4111633, -8474.45605, 1177.79712,
              18.4111633 },
            { -8474.45605, 1177.79712, 18.4111633, -8474.45605, 1196.51282, 3.39889479, -8485.9707, 1196.51282,
              3.39889479 },
            { -8485.9707, 1177.57605, 3.39889503, -8485.9707, 1177.79712, 18.4111633, -8485.9707, 1196.51282,
              3.39889479 },
        };
        struct Case
        {
            char const* name;
            double const (*pts)[9];
            std::size_t n;
            char const* kind;
            int tx;
            int ty;
            double ab[4];  // a place where only the terrain is left, one where only the model is
            double cx, cy; // the crossing
        };
        Case const cases[2] = {
            { "the guard tower's ramp",
              tower,
              114,
              "TTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTFFFFFNNNNNNNNNFF"
              "NNNFFNNFFN",
              51,
              30,
              { -10512.57, 1065.0, -10512.57, 1059.0 },
              -10512.57,
              1062.04 },
            { "the harbor's slope",
              harbor,
              124,
              "TTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTTNNNNNNNNNNNNNNNNNNNNSSNNNSNNNFFNNNNNNNFFNNNNNNNNNNNN"
              "FFNNNNFFNNNNNNNNNFFN",
              47,
              29,
              { -8480.0, 1195.5, -8480.0, 1192.5 },
              -8478.0,
              1193.7 },
        };
        for (Case const& c : cases)
        {
            Scene s;
            for (std::size_t i = 0; i < c.n; ++i)
            {
                W const a = { c.pts[i][0], c.pts[i][1], c.pts[i][2] };
                W const b = { c.pts[i][3], c.pts[i][4], c.pts[i][5] };
                W const d = { c.pts[i][6], c.pts[i][7], c.pts[i][8] };
                std::uint8_t const cls = c.kind[i] == 'N' ? NONE : c.kind[i] == 'S' ? STEEP : FLOOR;
                Ref const at = s.Add(a, b, d, cls, cls);
                if (c.kind[i] == 'T')
                    s.TileAt(at.tx, at.ty).first.origin[at.at] = MeshFaces::ORIGIN_TERRAIN;
            }
            auto const r = s.Build(c.tx, c.ty, full);
            Valid(r, c.name);
            std::size_t const na = PiecesAt(r, c.ab[0], c.ab[1]);
            std::size_t const nb = PiecesAt(r, c.ab[2], c.ab[3]);
            check(na == 1 && nb == 1 && JoinedAt(r, c.ab, c.cx, c.cy, 1.0),
                  std::string(c.name) +
                      ": the terrain and the model's floor crossing it are joined where they cross (" +
                      std::to_string(na) + ", " + std::to_string(nb) + " pieces either side)");
        }
    }

    // part b of PA144: head room (a floor or steep face within a bot's height over a floor cuts it, not grown)
    void CasesHeadRoom()
    {
        MeshPieces::Params const full;
        {
            Scene s;
            s.Quad(MX - 15, MY, MX + 15, MY + 4, 0.0);
            s.Quad(MX - 8, MY - 6, MX - 4, MY + 10, 3.0);
            Box(s, MX - 6.5, MY + 1.5, MX - 5.5, MY + 2.5, 0.0, 3.0);
            s.Quad(MX + 4, MY - 6, MX + 8, MY + 10, 1.2);
            auto const r = s.Build(32, 32, full);
            Valid(r, "road under bridges");
            check(PiecesAt(r, MX - 7.2, MY + 2) == 2 && PiecesAt(r, MX - 6, MY + 2) == 1,
                  "road under a high bridge: it stays, the pier is cut");
            check(PiecesAt(r, MX + 6, MY + 2) == 1 && PiecesAt(r, MX + 4.2, MY + 2) == 0 && r.stats.headArea > 15.0,
                  "road under a low bridge: it goes (" + std::to_string(r.stats.headArea) + " sq yd)");
            check(PiecesAt(r, MX + 3.85, MY + 2) == 1 && PiecesAt(r, MX + 8.15, MY + 2) == 1,
                  "road under a low bridge: no margin along the ceiling");
        }
        {
            Scene s;
            s.Quad(MX, MY, MX + 20, MY + 20, 0.0);
            s.Quad(MX + 5, MY + 5, MX + 12, MY + 12, 0.4);
            Box(s, MX + 5, MY + 5, MX + 12, MY + 12, 0.0, 3.0);
            auto const r = s.Build(32, 32, full);
            Valid(r, "house on terrain");
            check(PiecesAt(r, MX + 8.5, MY + 8.5) == 1 && PiecesAt(r, MX + 6, MY + 6) == 1 &&
                      PiecesAt(r, MX + 2, MY + 2) == 1,
                  "house on terrain: no ground inside its floor");
        }
        {
            Scene s;
            s.Quad(MX, MY, MX + 12, MY + 4, 0.0);
            // a ramp over the floor from 0.5 to 3.5 yd: the floor goes where the ramp is within 1.6 over it, to
            // MX + 5.2
            s.Add({ MX + 3, MY + 1, 0.5 }, { MX + 9, MY + 1, 3.5 }, { MX + 9, MY + 3, 3.5 }, FLOOR, FLOOR);
            s.Add({ MX + 3, MY + 1, 0.5 }, { MX + 9, MY + 3, 3.5 }, { MX + 3, MY + 3, 0.5 }, FLOOR, FLOOR);
            auto const r = s.Build(32, 32, full);
            Valid(r, "ramp over a floor");
            check(PiecesAt(r, MX + 4.5, MY + 2) == 1 && PiecesAt(r, MX + 5.0, MY + 2) == 1 &&
                      PiecesAt(r, MX + 5.5, MY + 2) == 2 && PiecesAt(r, MX + 1, MY + 2) == 1,
                  "ramp over a floor: the floor under it goes where it is under 1.6, without a margin");
        }
        {
            Scene s;
            s.Quad(MX, MY, MX + 12, MY + 4, 0.0);
            // a crate 0.6 yd high under a ceiling that slopes from 1.0 at MX + 2 to 2.0 at MX + 10 (1.6 over the
            // floor at MX + 6.8, 1.7 to 1.9 over it round the crate): the floor goes under the ceiling to its cut,
            // without a margin there, and keeps its margin round the crate (its ceiling's margin ends at MX + 9.47)
            s.Quad(MX + 8, MY + 1.5, MX + 9, MY + 2.5, 0.6, NONE);
            s.Add({ MX + 2, MY, 1.0 }, { MX + 10, MY, 2.0 }, { MX + 10, MY + 4, 2.0 }, FLOOR, FLOOR);
            s.Add({ MX + 2, MY, 1.0 }, { MX + 10, MY + 4, 2.0 }, { MX + 2, MY + 4, 1.0 }, FLOOR, FLOOR);
            auto const r = s.Build(32, 32, full);
            Valid(r, "crate under a ceiling");
            check(PiecesAt(r, MX + 6.6, MY + 2) == 1 && PiecesAt(r, MX + 6.95, MY + 2) == 2,
                  "crate under a ceiling: no margin along the ceiling's cut");
            check(PiecesAt(r, MX + 9.2, MY + 2) == 1 && PiecesAt(r, MX + 9.4, MY + 2) == 1 &&
                      PiecesAt(r, MX + 7.7, MY + 2) == 1 && PiecesAt(r, MX + 9.7, MY + 2) == 1,
                  "crate under a ceiling: the floor keeps its margin round the crate");
        }
        {
            Scene s;
            s.Quad(MX, MY, MX + 10, MY + 10, 0.0);
            // terrain through the model's floor: a mound from 0.4 yd under it to 1.4 yd over it
            W const top = { MX + 5, MY + 5, 1.4 };
            W const c[4] = {
                { MX + 2, MY + 2, -0.4 }, { MX + 8, MY + 2, -0.4 }, { MX + 8, MY + 8, -0.4 }, { MX + 2, MY + 8, -0.4 }
            };
            for (int k = 0; k < 4; ++k)
            {
                Ref const m = s.Add(c[k], c[(k + 1) % 4], top, FLOOR, FLOOR);
                s.TileAt(m.tx, m.ty).first.origin[m.at] = MeshFaces::ORIGIN_TERRAIN;
            }
            auto const r = s.Build(32, 32, full);
            Valid(r, "terrain through a floor");
            check(r.stats.headTerrainArea > 1.0 && PiecesAt(r, MX + 5, MY + 5) == 1,
                  "terrain over a model's floor: the upper wins, counted (" + std::to_string(r.stats.headTerrainArea) +
                      " sq yd)");
        }
        {
            Scene s;
            // a tread that folds back over the floor it rises from, one level (the two share an edge): from the
            // floor's edge at MX + 4 back to MX + 2.5, 0.4 yd over it (a stair model's treads, PA145). The fold is a
            // region of its own (7) and both floors stay, the stage valid
            s.Quad(MX, MY, MX + 4, MY + 4, 0.0);
            s.Add({ MX + 4, MY, 0.0 }, { MX + 4, MY + 4, 0.0 }, { MX + 2.5, MY + 4, 0.4 }, FLOOR, FLOOR);
            s.Add({ MX + 4, MY, 0.0 }, { MX + 2.5, MY + 4, 0.4 }, { MX + 2.5, MY, 0.4 }, FLOOR, FLOOR);
            auto const r = s.Build(32, 32, full);
            Valid(r, "floor under its own fold");
            check(PiecesAt(r, MX + 1, MY + 2) == 1 && PiecesAt(r, MX + 3.2, MY + 2) == 2,
                  "floor under its own fold: both floors kept (" + std::to_string(PiecesAt(r, MX + 3.2, MY + 2)) +
                      " at MX + 3.2)");
        }
        {
            // the check: two pieces on one side of an edge from a shared point to another (a square and a triangle
            // on its first edge) fail; two either side of a shared edge (two squares), or sharing a point with a
            // sliver between their borders (a triangle under the square's corner), pass
            MeshStage::Stage st;
            st.points = { 0, 0, 0, 2, 0, 0, 2, 2, 0, 0, 2, 0, 1, 0.5f, 0, 1, 0.05f, 0, 4, 0, 0, 4, 2, 0, -1, -1, 0 };
            st.pieces.push_back({ 1, { { 0, 1, 2, 3 } } });
            st.pieces.push_back({ 1, { { 1, 6, 7, 2 } } });
            st.pieces.push_back({ 1, { { 0, 8, 5 } } });
            MeshPieces::Check const apart = MeshPieces::checkLoops(st, 1.0 / 60.0);
            st.pieces.push_back({ 1, { { 0, 1, 4 } } });
            MeshPieces::Check const over = MeshPieces::checkLoops(st, 1.0 / 60.0);
            check(apart.Ok() && over.overlapping == 1 && !over.Ok(),
                  "the check: two pieces on one side of an edge (" + apart.first + "; " + over.first + ")");
            // a kite over a square from its corner to the opposite one: the two share both corners, next to each
            // other in neither loop, and both lie on the left of the diagonal
            MeshStage::Stage kite;
            kite.points = { 0, 0, 0, 2, 0, 0, 2, 2, 0, 0, 2, 0, 1.5f, 0.2f, 0, 0.2f, 1.5f, 0 };
            kite.pieces.push_back({ 1, { { 0, 1, 2, 3 } } });
            kite.pieces.push_back({ 1, { { 0, 4, 2, 5 } } });
            MeshPieces::Check const diagonal = MeshPieces::checkLoops(kite, 1.0 / 60.0);
            check(diagonal.overlapping == 2, "the check: a kite over a square's diagonal (" + diagonal.first + ")");
            // the bound: the kite and the square with a piece across each one's border at corner 0 (the square's
            // is the longer). The kite takes a point of its own at 0 together with its neighbour there, so no
            // border is unlinked (moving the kite alone unlinks 1.5 yd); one point moves, corner 2's fault with it
            kite.points.insert(kite.points.end(), { -1, 1, 0, 1, -1, 0 });
            kite.flags.assign(8, 0);
            kite.pieces.push_back({ 1, { { 0, 5, 6 } } });
            kite.pieces.push_back({ 1, { { 1, 0, 7 } } });
            MeshPieces::Stats bound;
            MeshPieces::separateOverlaps(kite, bound);
            MeshPieces::Check const apartNow = MeshPieces::checkLoops(kite, 1.0 / 60.0);
            check(apartNow.Ok() && bound.overlapPoints == 1 && bound.overlapUnlinked == 0.0 &&
                      kite.pieces[1].loops[0][0] == 8 && kite.pieces[2].loops[0][0] == 8 &&
                      kite.pieces[0].loops[0][0] == 0 && kite.pieces[3].loops[0][1] == 0,
                  "the bound: a kite moves off a square with its neighbour (" + std::to_string(bound.overlapPoints) +
                      " points, " + std::to_string(bound.overlapUnlinked) + " yd unlinked; " + apartNow.first + ")");
            // two pieces linked by a border from p (0) to r (1), folded over each other at p toward a point q (3)
            // both hold on no border of theirs: copying p unlinks the 2 yd border, copying q nothing; q moves
            MeshStage::Stage fold;
            fold.points = { 0, 0, 0, 0, 2, 0, -2, 0, 0, 0.68f, -1.88f, 0, 1, -1.73f, 0, 0.35f, -1.97f, 0, 3, 0, 0 };
            fold.flags.assign(7, 0);
            fold.pieces.push_back({ 1, { { 0, 1, 2, 3, 4 } } });
            fold.pieces.push_back({ 1, { { 1, 0, 5, 3, 6 } } });
            MeshPieces::Check const folded = MeshPieces::checkLoops(fold, 1.0 / 60.0);
            MeshPieces::Stats atQ;
            MeshPieces::separateOverlaps(fold, atQ);
            MeshPieces::Check const unfolded = MeshPieces::checkLoops(fold, 1.0 / 60.0);
            check(folded.overlapping > 0 && unfolded.overlapping == 0 && atQ.overlapPoints == 1 &&
                      atQ.overlapLinksLost == 0 && atQ.overlapUnlinked == 0.0 && fold.pieces[1].loops[0][3] == 7 &&
                      fold.pieces[0].loops[0][3] == 3 && fold.pieces[1].loops[0][1] == 0,
                  "the bound: a fold at a linked border's end copies the other point (" +
                      std::to_string(atQ.overlapPoints) + " points, " + std::to_string(atQ.overlapLinksLost) +
                      " links lost, " + std::to_string(atQ.overlapUnlinked) + " yd; " + unfolded.first + ")");
            // a link the bound cannot keep is counted as stage-check counts it: three pieces on one border, the
            // third on the second's side with other points, and the first's copy of its points
            MeshStage::Stage three;
            three.points = { 0, 0, 0, 0, 2, 0, -2, 1, 0, 2, 1, 0, 0, 0, 0, 0, 2, 0, 1, 1, 0 };
            three.flags.assign(7, 0);
            three.pieces.push_back({ 1, { { 0, 1, 2 } } });
            three.pieces.push_back({ 1, { { 1, 0, 3 } } });
            three.pieces.push_back({ 1, { { 5, 4, 6 } } });
            three.pieces.push_back({ 1, { { 0, 1, 2 } } }); // the first twice: one fault for the bound to move
            MeshPieces::Stats counted;
            MeshPieces::separateOverlaps(three, counted);
            check(counted.overlapPoints >= 1 && counted.overlapLinksLost == 1 &&
                      std::abs(counted.overlapUnlinked - 2.0) < 1e-9,
                  "the bound: links lost counted by place (" + std::to_string(counted.overlapLinksLost) + ", " +
                      std::to_string(counted.overlapUnlinked) + " yd)");
        }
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
            // the outline simplified outward (PA144 part b): one rectangle
            check(r.stage.pieces.size() == 1 && Holes(r) == 1 && pts == 4 && r.stats.obstacleArea > 0.0,
                  "fence of 10 poles: one hole of 4 points (" + std::to_string(Holes(r)) + " holes, " +
                      std::to_string(pts) + " points:" + LoopText(r, 0, 1) + ")");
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
            // the header: the digest each tile holds for the other is the same (points and hash), a tile with no
            // neighbour across a line holds none, and faceHash is the tile's own file's
            auto field = [](MeshPieces::Result const& r, std::string const& name)
            {
                for (auto const& [key, text] : r.stage.fields)
                    if (key == name)
                        return text;
                return std::string();
            };
            auto entry = [&](MeshPieces::Result const& r, int side)
            {
                std::string const text = field(r, "edges");
                std::size_t at = text.find("{\"to\"");
                for (int k = 0; k < side; ++k)
                    at = text.find("{\"to\"", at + 1);
                std::size_t const end = text.find('}', at);
                return text.substr(text.find("\"points\"", at), end - text.find("\"points\"", at));
            };
            std::string const toWest = entry(a, 1);
            std::string const toEast = entry(b, 3);
            char hashText[24];
            std::snprintf(hashText, sizeof(hashText), "\"%08x\"", MeshClasses::faceHash(s.tiles[{ 32, 32 }].first));
            check(toWest == toEast && toWest.find("\"points\":0,") == std::string::npos &&
                      entry(a, 3).find("\"points\":0,") == 0 && field(a, "faceHash") == hashText &&
                      a.stats.edgeAcross == b.stats.edgeAcross,
                  "the header's edges: the same digest both ways (" + toWest + " / " + toEast +
                      "), none where no "
                      "tile lies; faceHash of the tile's face file");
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
            check(r.stats.pinchesOneWedge == 0, "a stone on terrain: no one-fan pinch");
            // face 11 is a floor 0.1 to 0.9 yd over the terrain faces: head room (PA144 part b) takes the terrain
            // under it, and with it the thin parts; without it the case is the one the pair rule was made for
            Scene t;
            for (int i = 0; i < 14; ++i)
            {
                if (i == 11)
                    continue;
                W const a = { pts[i][0], pts[i][1], pts[i][2] };
                W const b = { pts[i][3], pts[i][4], pts[i][5] };
                W const c = { pts[i][6], pts[i][7], pts[i][8] };
                Ref const at = kind[i] == 2 ? t.Add(a, b, c, FLOOR, FLOOR)
                                            : t.Add(a, b, c, kind[i] ? FLOOR : NONE, NONE,
                                                    std::uint8_t(kind[i] ? MeshClasses::RULE_NO_WAY_UP : 0), 20);
                t.TileAt(at.tx, at.ty).second.rcls[at.at] = kind[i] == 2 ? FLOOR : NONE;
            }
            auto const rt = t.Build(50, 30, full);
            Valid(rt, "a stone on terrain, without the floor over it");
            check(rt.stats.pinchesOneWedge == 0 && rt.stats.coverSliverPairs >= 1,
                  "two obstacle lines crossing a face, cut points 0.07 yd apart: the larger part stays (" +
                      std::to_string(rt.stats.coverSliverPairs) + " pairs, " +
                      std::to_string(rt.stats.pinchesOneWedge) + " one-fan pinches)");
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
        std::vector<std::array<double, 5>> quads; // x0, y0, x1, y1, z
        for (int k = 0; k < 4; ++k)
        {
            double const x = rng.Range(-11.0, 7.0);
            double const y = rng.Range(-11.0, 7.0);
            double const w = rng.Range(1.0, 4.0);
            double const d = rng.Range(1.0, 4.0);
            double const z = rng.Range(0.5, 4.0);
            s.Quad(x, y, x + w, y + d, z);
            quads.push_back({ x, y, x + w, y + d, z });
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
        // a liquid's surface over part of the terrain, across tile edges
        double const wx = rng.Range(-11.0, 3.0);
        double const wy = rng.Range(-11.0, 3.0);
        double const ww = rng.Range(4.0, 8.0);
        double const wd = rng.Range(4.0, 8.0);
        double const wz = rng.Range(0.3, 1.2);
        s.Pool(wx, wy, wx + ww, wy + wd, wz);
        auto terrainAt = [&](double x, double y)
        {
            int const i = int(std::floor(x + 12.0));
            int const j = int(std::floor(y + 12.0));
            double const u = x + 12.0 - i;
            double const v = y + 12.0 - j;
            auto hz = [&](int di, int dj) { return hgt[std::size_t(j + dj) * (n + 1) + std::size_t(i + di)]; };
            return u >= v ? hz(0, 0) + u * (hz(1, 0) - hz(0, 0)) + v * (hz(1, 1) - hz(1, 0))
                          : hz(0, 0) + v * (hz(0, 1) - hz(0, 0)) + u * (hz(1, 1) - hz(0, 1));
        };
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
            // head room: where one quad alone lies over the terrain within a bot's height, no piece but the quad's
            double const bx0 = (31 - tx) * GRID + 0.1;
            double const by0 = (31 - ty) * GRID + 0.1;
            double const bx1 = (32 - tx) * GRID - 0.1;
            double const by1 = (32 - ty) * GRID - 0.1;
            std::string under;
            for (auto const& q : quads)
                for (double x = q[0] + 0.4; x <= q[2] - 0.4; x += 0.5)
                    for (double y = q[1] + 0.4; y <= q[3] - 0.4; y += 0.5)
                    {
                        if (x < bx0 || x > bx1 || y < by0 || y > by1)
                            continue;
                        int others = 0;
                        for (auto const& o : quads)
                            others += x > o[0] - 0.6 && x < o[2] + 0.6 && y > o[1] - 0.6 && y < o[3] + 0.6 ? 1 : 0;
                        double const t = terrainAt(x, y);
                        if (others != 1 || q[4] - t < 0.15 || q[4] - t > 1.45 || PiecesAt(a, x, y) <= 1)
                            continue;
                        if (under.empty())
                            under = std::to_string(x) + " " + std::to_string(y);
                    }
            check(under.empty(), what + ": no floor under another within a bot's height (" + under + ")");
            // water: where the surface lies over the terrain and no quad is near, no ground or steep piece
            std::string wet;
            for (double x = wx + 0.6; x <= wx + ww - 0.6; x += 0.5)
                for (double y = wy + 0.6; y <= wy + wd - 0.6; y += 0.5)
                {
                    if (x < bx0 || x > bx1 || y < by0 || y > by1 || terrainAt(x, y) > wz - 0.15)
                        continue;
                    bool nearQuad = false;
                    for (auto const& o : quads)
                        nearQuad = nearQuad || (x > o[0] - 0.6 && x < o[2] + 0.6 && y > o[1] - 0.6 && y < o[3] + 0.6);
                    if (nearQuad)
                        continue;
                    for (std::size_t p : PiecesHolding(a, x, y))
                        if (wet.empty() && (a.stage.pieces[p].area == 1 || a.stage.pieces[p].area == 16))
                            wet = std::to_string(x) + " " + std::to_string(y);
                }
            check(wet.empty(), what + ": no ground or steep piece under a liquid's surface (" + wet + ")");
        }
    }
    // the area of the one piece that holds x, y: 0 none, 255 more than one
    std::uint32_t AreaAt(MeshPieces::Result const& r, double x, double y)
    {
        std::vector<std::size_t> const at = PiecesHolding(r, x, y);
        return at.empty() ? 0 : at.size() > 1 ? 255 : r.stage.pieces[at[0]].area;
    }

    // a piece of area a and one of area b share an edge (it and its reverse); piece: only that piece of area a
    bool Shares(MeshPieces::Result const& r, std::uint32_t a, std::uint32_t b, std::size_t piece = SIZE_MAX)
    {
        std::set<std::pair<std::uint32_t, std::uint32_t>> ofB;
        for (auto const& p : r.stage.pieces)
            if (p.area == b)
                for (auto const& loop : p.loops)
                    for (std::size_t k = 0; k < loop.size(); ++k)
                        ofB.insert({ loop[k], loop[(k + 1) % loop.size()] });
        for (std::size_t q = 0; q < r.stage.pieces.size(); ++q)
            if (r.stage.pieces[q].area == a && (piece == SIZE_MAX || piece == q))
                for (auto const& loop : r.stage.pieces[q].loops)
                    for (std::size_t k = 0; k < loop.size(); ++k)
                        if (ofB.count({ loop[(k + 1) % loop.size()], loop[k] }))
                            return true;
        return false;
    }

    // the loop points of a stage on the line x = 0 (a tile's edge), on the stage's lattice
    std::set<std::tuple<long, long, long>> OnEdge(MeshPieces::Result const& r)
    {
        std::set<std::tuple<long, long, long>> on;
        for (auto const& p : r.stage.pieces)
            for (auto const& loop : p.loops)
                for (std::uint32_t id : loop)
                {
                    float const* q = &r.stage.points[std::size_t(id) * 3];
                    if (std::abs(q[0]) < 1e-3)
                        on.insert({ std::lround(q[0] * 60.0), std::lround(q[1] * 60.0), std::lround(q[2] * 60.0) });
                }
        return on;
    }

    // part c of PA144: water
    void CasesWater()
    {
        MeshPieces::Params const full;
        {
            Scene s;
            s.Slope(MX, MX + 10, MY, MY + 20, -2.0, 2.0);
            s.Pool(MX, MY, MX + 10, MY + 12, 0.0);
            auto const r = s.Build(32, 32, full);
            Valid(r, "shore on a slope");
            check(AreaAt(r, MX + 5, MY + 5) == 8 && AreaAt(r, MX + 5, MY + 9.5) == 8,
                  "shore on a slope: the water is a piece, the floor under it none");
            check(AreaAt(r, MX + 5, MY + 10.5) == 1 && AreaAt(r, MX + 5, MY + 15) == 1,
                  "shore on a slope: the bank is ground, the water under it gone");
            check(Shares(r, 8, 1) && Reciprocal(r), "shore on a slope: one line the water and the bank share");
            check(r.stats.waterFloorArea > 50.0 && r.stats.waterTerrainArea > 5.0,
                  "shore on a slope: counted (" + std::to_string(r.stats.waterFloorArea) + " floor, " +
                      std::to_string(r.stats.waterTerrainArea) + " water sq yd)");
        }
        {
            Scene s;
            s.Slope(-6.0, 6.0, MY, MY + 20, -2.0, 2.0);
            s.Pool(-6.0, MY, 6.0, MY + 12, 0.0);
            auto const a = s.Build(32, 32, full);
            auto const b = s.Build(31, 32, full);
            Valid(a, "shore across a tile edge (west)");
            Valid(b, "shore across a tile edge (east)");
            auto const ea = OnEdge(a);
            auto const eb = OnEdge(b);
            bool shore = false;
            for (auto const& [x, y, z] : ea)
                shore = shore || (std::abs(double(y) / 60.0 - (MY + 10)) < 0.1 && std::abs(double(z) / 60.0) < 0.1);
            check(!ea.empty() && ea == eb && shore,
                  "shore across a tile edge: the same points on both sides, the shore's among them (" +
                      std::to_string(ea.size()) + " / " + std::to_string(eb.size()) + ")");
            check(Shares(a, 8, 1) && Shares(b, 8, 1), "shore across a tile edge: water and bank share a line");
        }
        {
            Scene s;
            // treads at 0, 0.5, ... 2.5, the surface at 1.2: three under it, the first dry one 0.3 over it
            Stair(s, MX, MX + 4, MY, 6, 1.0, 0.5, 0.0, true);
            s.Pool(MX - 6, MY - 6, MX + 4, MY + 6, 1.2);
            auto const r = s.Build(32, 32, full);
            Valid(r, "stair into water");
            check(AreaAt(r, MX + 2, MY + 0.5) == 8 && AreaAt(r, MX + 2, MY + 1.5) == 8 &&
                      AreaAt(r, MX + 2, MY + 2.5) == 8,
                  "stair into water: the treads under the surface make no piece (a step under water joins nothing)");
            std::vector<std::size_t> const dry = PiecesHolding(r, MX + 2, MY + 3.5);
            check(dry.size() == 1 && r.stage.pieces[dry[0]].area == 1 && Shares(r, 1, 8, dry[0]),
                  "stair into water: the water joins the first dry tread");
        }
        {
            Scene s;
            s.Pool(MX, MY, MX + 20, MY + 10, 0.0);
            s.Quad(MX + 3, MY + 3, MX + 6, MY + 6, 1.3);
            s.Quad(MX + 12, MY + 3, MX + 15, MY + 6, 2.5);
            auto const r = s.Build(32, 32, full);
            Valid(r, "piers over water");
            check(AreaAt(r, MX + 4.5, MY + 4.5) == 1 && PiecesAt(r, MX + 13.5, MY + 4.5) == 2 &&
                      AreaAt(r, MX + 9, MY + 4.5) == 8,
                  "piers over water: a low pier takes the water under it, a high one leaves it; both are ground");
            check(!Shares(r, 8, 1), "piers over water: no pier joins the water");
        }
        {
            Scene s;
            s.Pool(MX, MY, MX + 8, MY + 8, 0.0, 2);
            s.Pool(MX + 8, MY, MX + 16, MY + 8, 0.0, 8);
            auto const r = s.Build(32, 32, full);
            Valid(r, "magma beside water");
            check(AreaAt(r, MX + 4, MY + 4) == 2 && AreaAt(r, MX + 12, MY + 4) == 8, "magma beside water: two kinds");
        }
        {
            // a dry cave under a lake: its ceiling and the lake's bed lie between its floor and the surface
            Scene s;
            s.Quad(MX, MY, MX + 12, MY + 12, -10.0);
            s.Quad(MX, MY, MX + 12, MY + 12, -6.0, NONE);
            s.Slope(MX - 4, MX + 16, MY - 4, MY + 16, 0.0, 0.0);
            s.Pool(MX - 4, MY - 4, MX + 16, MY + 16, 5.0);
            auto const r = s.Build(32, 32, full);
            Valid(r, "a cave under a lake");
            std::vector<std::uint32_t> areas;
            for (std::size_t p : PiecesHolding(r, MX + 6, MY + 6))
                areas.push_back(r.stage.pieces[p].area);
            std::sort(areas.begin(), areas.end());
            check(areas == std::vector<std::uint32_t>{ 1, 8 },
                  "a cave under a lake: the cave's floor and the water both stay (" + std::to_string(areas.size()) +
                      " pieces)");
            check(AreaAt(r, MX + 14, MY + 6) == 8, "a cave under a lake: the lake's bed beside the cave is cut");
            check(r.stats.waterKeptArea > 100.0,
                  "a cave under a lake: counted (" + std::to_string(r.stats.waterKeptArea) + " sq yd)");
        }
        {
            // a cave's pool (a model's liquid) under the cave's ceiling, terrain far over both; where the ceiling
            // ends the terrain lies over the pool with nothing between and cuts it
            Scene s;
            s.Pool(MX, MY, MX + 12, MY + 12, 0.0, 8, MeshFaces::ORIGIN_WMO);
            s.Quad(MX, MY, MX + 8, MY + 12, 4.0, NONE);
            s.Slope(MX - 4, MX + 16, MY - 4, MY + 16, 20.0, 20.0);
            auto const r = s.Build(32, 32, full);
            Valid(r, "a cave's pool under terrain");
            std::vector<std::uint32_t> areas;
            for (std::size_t p : PiecesHolding(r, MX + 4, MY + 6))
                areas.push_back(r.stage.pieces[p].area);
            std::sort(areas.begin(), areas.end());
            check(areas == std::vector<std::uint32_t>{ 1, 8 },
                  "a cave's pool under terrain: the pool under the ceiling stays, the terrain over it (" +
                      std::to_string(areas.size()) + " pieces)");
            check(AreaAt(r, MX + 10, MY + 6) == 1, "a cave's pool under terrain: nothing between, the terrain cuts it");
        }
    }

    // PA145 part a: floor across a tile line whose faces meet at a corner the snap inside the line (0004730 at
    // -8330.05 533.38, 0004831 at -9066.62 141.72). An edge along the box was cut at that corner and left the line
    // in that tile only, so its side was open there and the margin cut a gap the other tile did not
    void CasesSeam()
    {
        MeshPieces::Params const full;
        Scene s;
        // west tile (32, 32): a fan round a corner 0.05 inside the line; the east tile (31, 32): one further on
        W const c{ -0.05, MY + 5.0, 0.0 };
        W const sq[4] = { { 0.0, MY, 0.0 }, { 0.0, MY + 10.0, 0.0 }, { -10.0, MY + 10.0, 0.0 }, { -10.0, MY, 0.0 } };
        for (int k = 0; k < 4; ++k)
            s.Add(c, sq[k], sq[(k + 1) % 4], FLOOR, FLOOR);
        W const e{ 0.05, MY + 15.0, 0.0 };
        W const se[4] = {
            { 0.0, MY + 10.0, 0.0 }, { 10.0, MY + 10.0, 0.0 }, { 10.0, MY + 20.0, 0.0 }, { 0.0, MY + 20.0, 0.0 }
        };
        for (int k = 0; k < 4; ++k)
            s.Add(e, se[k], se[(k + 1) % 4], FLOOR, FLOOR);
        s.Quad(-10.0, MY + 10.0, 0.0, MY + 20.0, 0.0);
        s.Quad(0.0, MY, 10.0, MY + 10.0, 0.0);
        auto const a = s.Build(32, 32, full);
        auto const b = s.Build(31, 32, full);
        Valid(a, "seam (west)");
        Valid(b, "seam (east)");
        check(AreaAt(a, -0.3, MY + 5.0) == 1 && AreaAt(a, -0.3, MY + 15.0) == 1,
              "seam: the west tile keeps its floor to the line beside the corner inside");
        check(AreaAt(b, 0.3, MY + 5.0) == 1 && AreaAt(b, 0.3, MY + 15.0) == 1,
              "seam: the east tile keeps its floor to the line beside the corner inside");
        auto const ea = OnEdge(a);
        auto const eb = OnEdge(b);
        check(!ea.empty() && ea == eb, "seam: the same points on the line on both sides (" + std::to_string(ea.size()) +
                                           " / " + std::to_string(eb.size()) + ")");
    }

    // PA145d2: terrain round a corner beside a fence's posts, as built (0005029 at -9808.38 1595.78, reduced from 629
    // faces to 14). The weld of places within the snap moves the terrain's corner 0.07 yd, along cut points each
    // within the snap of the next, onto a cut point where another region's parts meet; a whole face beside it was
    // judged round the place by its corners as loaded, missed the fan, and the pinch was left (one fan: the check
    // failed). The fan is judged by the welded polygons the loops are traced from
    void CasesWeldedFan()
    {
        MeshPieces::Params const full;
        double const pts[14][9] = {
            { -9808.33301, 1600, 39.5729637, -9808.33301, 1595.83337, 39.8322029, -9806.25, 1597.91663, 39.7171555 },
            { -9808.33301, 1595.83337, 39.8322029, -9806.25, 1593.75, 39.9625893, -9804.16699, 1595.83337, 39.8812904 },
            { -9808.33301, 1595.83337, 39.8322029, -9808.33301, 1591.66663, 40.0009384, -9806.25, 1593.75, 39.9625893 },
            { -9810.41602, 1597.91663, 39.5346146, -9808.33301, 1595.83337, 39.8322029, -9808.33301, 1600, 39.5729637 },
            { -9810.41602, 1597.91663, 39.5346146, -9812.5, 1595.83337, 39.3167877, -9808.33301, 1595.83337,
              39.8322029 },
            { -9812.5, 1600, 39.2308884, -9810.41602, 1597.91663, 39.5346146, -9808.33301, 1600, 39.5729637 },
            { -9812.5, 1600, 39.2308884, -9812.5, 1595.83337, 39.3167877, -9810.41602, 1597.91663, 39.5346146 },
            { -9810.41602, 1593.75, 39.7861824, -9808.33301, 1591.66663, 40.0009384, -9808.33301, 1595.83337,
              39.8322029 },
            { -9810.41602, 1593.75, 39.7861824, -9812.5, 1591.66663, 39.6281853, -9808.33301, 1591.66663, 40.0009384 },
            { -9812.5, 1595.83337, 39.3167877, -9810.41602, 1593.75, 39.7861824, -9808.33301, 1595.83337, 39.8322029 },
            { -9812.5, 1595.83337, 39.3167877, -9812.5, 1591.66663, 39.6281853, -9810.41602, 1593.75, 39.7861824 },
            { -9809.76367, 1595.96997, 38.4252396, -9810.08691, 1595.8916, 39.9294701, -9810.20898, 1592.745,
              38.4595795 },
            { -9810.08691, 1595.8916, 39.9294701, -9810.65625, 1592.98181, 39.8699837, -9810.20898, 1592.745,
              38.4595795 },
            { -9811.90137, 1594.61987, 40.8858986, -9812.23828, 1594.6394, 42.093277, -9805.98438, 1596.58325,
              41.877018 },
        };
        Scene s;
        for (int i = 0; i < 14; ++i)
        {
            std::uint8_t const cls = i < 11 ? FLOOR : NONE; // terrain, then the posts' sides
            s.Add({ pts[i][0], pts[i][1], pts[i][2] }, { pts[i][3], pts[i][4], pts[i][5] },
                  { pts[i][6], pts[i][7], pts[i][8] }, cls, cls);
        }
        auto const r = s.Build(50, 29, full);
        Valid(r, "a welded corner in a fan");
        check(r.stats.pinchesOneWedge == 0 && r.stats.pinchSplits > 0,
              "a welded corner in a fan: the pinch is parted (" + std::to_string(r.stats.pinchSplits) + " splits, " +
                  std::to_string(r.stats.pinchesOneWedge) + " one-fan pinches)");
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
    CasesHeadRoom();
    CasesCrossing();
    CasesNested();
    CasesWater();
    CasesSeam();
    CasesWeldedFan();
    for (std::uint64_t k = 0; k < 20; ++k)
        Seeded(seed + k);
    std::cout << "mesh-pieces: " << passed << " passed, " << failed << " failed\n";
    return failed ? 1 : 0;
}
