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

// Stage 3's constrained triangulation (MeshTriangles.h). How a piece is built:
//   1. Its points go one by one into a triangulation of a frame far around it (in the order of a Hilbert curve, so
//      the walk to each point is short), each followed by the circle rule's flips.
//   2. Every loop segment that is no edge yet is put in: the triangles it crosses are taken out and the two sides
//      of the segment filled again. A side is filled from its base: the triangle on a base is the base and a point
//      of the side's chain whose triangle holds no other point of the chain, and the two parts of the chain left
//      and right of it are filled the same way. Every point of the chain sees the base along an edge that crossed
//      the segment, and those edges do not cross each other, so such a triangle lies in the side, and both parts
//      keep the property. Only exact turns are needed, no circle.
//   3. Triangles are told inside from outside by the segments crossed from the frame, and each segment's direction
//      is checked against it.
// The error bounds of the two rounded predicates and the exact sum's method are those of J. R. Shewchuk, "Adaptive
// Precision Floating-Point Arithmetic and Fast Robust Geometric Predicates" (1997; his predicates are in the public
// domain); the code is written for float32 input, whose products are exact in a double.

#include "MeshTriangles.h"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace MMAP::MeshTriangles
{
    using MeshStage::Stage;

    namespace
    {
        constexpr std::uint32_t NO = 0xffffffffu;
        // The frame's corners are (-FRAME, -FRAME / 2), (FRAME, -FRAME / 2) and (0, FRAME): float32 values, and
        // every place nearer the origin than LIMIT on both axes lies strictly inside
        constexpr float FRAME = 4194304.0f;
        constexpr float LIMIT = 1048576.0f;

        inline int next3(int e)
        {
            return e == 2 ? 0 : e + 1;
        }

        inline int prev3(int e)
        {
            return e == 0 ? 2 : e - 1;
        }

        inline std::uint64_t key(std::uint32_t from, std::uint32_t to)
        {
            return (static_cast<std::uint64_t>(from) << 32) | to;
        }

        // a + b as the rounded sum and its rounding error: exact for any two doubles
        inline void twoSum(double a, double b, double& sum, double& error)
        {
            sum = a + b;
            double const bv = sum - a;
            double const av = sum - bv;
            error = (a - av) + (b - bv);
        }

        // The exact sign of the sum of up to eight doubles: each term is added to a list of parts that do not
        // overlap, kept in rising size, so the largest part that is not zero has the sum's sign
        int signOfSum(double const* terms, int n)
        {
            double parts[8];
            int m = 0;
            for (int i = 0; i < n; ++i)
            {
                double q = terms[i];
                int kept = 0;
                for (int j = 0; j < m; ++j)
                {
                    double sum;
                    double error;
                    twoSum(q, parts[j], sum, error);
                    if (error != 0.0)
                        parts[kept++] = error;
                    q = sum;
                }
                parts[kept++] = q;
                m = kept;
            }
            for (int j = m - 1; j >= 0; --j)
                if (parts[j] != 0.0)
                    return parts[j] > 0.0 ? 1 : -1;
            return 0;
        }

        // Whether d lies inside the circle through a, b, c (counter-clockwise) beyond what rounding can have made:
        // true only where the exact answer is inside
        bool inCircle(float const* a, float const* b, float const* c, float const* d)
        {
            double const adx = static_cast<double>(a[0]) - d[0];
            double const ady = static_cast<double>(a[1]) - d[1];
            double const bdx = static_cast<double>(b[0]) - d[0];
            double const bdy = static_cast<double>(b[1]) - d[1];
            double const cdx = static_cast<double>(c[0]) - d[0];
            double const cdy = static_cast<double>(c[1]) - d[1];
            double const bdxcdy = bdx * cdy;
            double const cdxbdy = cdx * bdy;
            double const alift = adx * adx + ady * ady;
            double const cdxady = cdx * ady;
            double const adxcdy = adx * cdy;
            double const blift = bdx * bdx + bdy * bdy;
            double const adxbdy = adx * bdy;
            double const bdxady = bdx * ady;
            double const clift = cdx * cdx + cdy * cdy;
            double const det = alift * (bdxcdy - cdxbdy) + blift * (cdxady - adxcdy) + clift * (adxbdy - bdxady);
            double const permanent = (std::fabs(bdxcdy) + std::fabs(cdxbdy)) * alift +
                                     (std::fabs(cdxady) + std::fabs(adxcdy)) * blift +
                                     (std::fabs(adxbdy) + std::fabs(bdxady)) * clift;
            return det > 1.1102230246251577e-15 * permanent; // (10 + 96 e) e, e = 2^-53
        }

        // a place's index along a Hilbert curve over a 65536 x 65536 grid
        std::uint32_t hilbert(std::uint32_t x, std::uint32_t y)
        {
            std::uint32_t d = 0;
            for (std::uint32_t s = 32768; s > 0; s >>= 1)
            {
                std::uint32_t const rx = (x & s) ? 1 : 0;
                std::uint32_t const ry = (y & s) ? 1 : 0;
                d += s * s * ((3 * rx) ^ ry);
                if (!ry)
                {
                    if (rx)
                    {
                        x = 65535 - x;
                        y = 65535 - y;
                    }
                    std::swap(x, y);
                }
            }
            return d;
        }

        std::string placeText(float const* p)
        {
            char text[80];
            std::snprintf(text, sizeof(text), "(%.3f, %.3f)", static_cast<double>(p[0]), static_cast<double>(p[1]));
            return text;
        }

        // x on the closed triangle p, q, c (counter-clockwise)
        bool inTriangle(float const* p, float const* q, float const* c, float const* x)
        {
            return orient2d(p, q, x) >= 0 && orient2d(q, c, x) >= 0 && orient2d(c, p, x) >= 0;
        }

        std::string quote(std::string const& text)
        {
            std::string out = "\"";
            for (char const ch : text)
            {
                if (ch == '"' || ch == '\\')
                    out += '\\';
                out += static_cast<unsigned char>(ch) < 0x20 ? ' ' : ch;
            }
            return out + "\"";
        }
    }

    int orient2d(float const* a, float const* b, float const* c)
    {
        double const ax = a[0];
        double const ay = a[1];
        double const bx = b[0];
        double const by = b[1];
        double const cx = c[0];
        double const cy = c[1];
        double const left = (ax - cx) * (by - cy);
        double const right = (ay - cy) * (bx - cx);
        double const det = left - right;
        double const bound = 3.3306690738754716e-16 * (std::fabs(left) + std::fabs(right)); // (3 + 16 e) e
        if (det > bound)
            return 1;
        if (-det > bound)
            return -1;
        // the six products of float32 values are exact in a double; their sum's sign is worked out exactly
        double const terms[6] = { ax * by, -(bx * ay), bx * cy, -(cx * by), cx * ay, -(ax * cy) };
        return signOfSum(terms, 6);
    }

    double storedArea2(std::vector<float> const& points, std::uint32_t a, std::uint32_t b, std::uint32_t c)
    {
        std::uint32_t const idx[3] = { a, b, c };
        double sum = 0.0;
        for (int k = 0; k < 3; ++k)
        {
            std::size_t const i = idx[k] * std::size_t(3);
            std::size_t const j = idx[(k + 1) % 3] * std::size_t(3);
            sum += double(points[i]) * double(points[j + 1]) - double(points[j]) * double(points[i + 1]);
        }
        return sum;
    }

    std::uint32_t PieceMesh::AddVertex(std::uint32_t point, float x, float y)
    {
        xy_.push_back(x);
        xy_.push_back(y);
        point_.push_back(point);
        vt_.push_back(NO);
        return static_cast<std::uint32_t>(point_.size() - 1);
    }

    int PieceMesh::EdgeTo(std::uint32_t t, std::uint32_t neighbour) const
    {
        for (int k = 0; k < 3; ++k)
            if (n_[t * 3u + k] == neighbour)
                return k;
        return 0;
    }

    void PieceMesh::Relink(std::uint32_t t, std::uint32_t from, std::uint32_t to)
    {
        if (t == NO)
            return;
        for (int k = 0; k < 3; ++k)
        {
            if (n_[t * 3u + k] == from)
            {
                n_[t * 3u + k] = to;
                return;
            }
        }
    }

    bool PieceMesh::Border(std::uint32_t t, int e) const
    {
        if (own_[t * 3u + e])
            return true;
        std::uint32_t const u = n_[t * 3u + e];
        return u != NO && own_[u * 3u + EdgeTo(u, t)];
    }

    // Triangle t = (a, b, c) with the vertex strictly inside becomes (a, b, p), (b, c, p), (c, a, p)
    void PieceMesh::Split3(std::uint32_t t, std::uint32_t vertex)
    {
        std::uint32_t const a = v_[t * 3u];
        std::uint32_t const b = v_[t * 3u + 1];
        std::uint32_t const c = v_[t * 3u + 2];
        std::uint32_t const nbc = n_[t * 3u + 1];
        std::uint32_t const nca = n_[t * 3u + 2];
        std::uint8_t const obc = own_[t * 3u + 1];
        std::uint8_t const oca = own_[t * 3u + 2];
        std::uint32_t const t1 = Triangles();
        std::uint32_t const t2 = t1 + 1;
        v_[t * 3u + 2] = vertex;
        n_[t * 3u + 1] = t1;
        n_[t * 3u + 2] = t2;
        own_[t * 3u + 1] = 0;
        own_[t * 3u + 2] = 0;
        v_.insert(v_.end(), { b, c, vertex, c, a, vertex });
        n_.insert(n_.end(), { nbc, t2, t, nca, t, t1 });
        own_.insert(own_.end(), { obc, std::uint8_t(0), std::uint8_t(0), oca, std::uint8_t(0), std::uint8_t(0) });
        in_.push_back(in_[t]);
        in_.push_back(in_[t]);
        Relink(nbc, t, t1);
        Relink(nca, t, t2);
        vt_[a] = t;
        vt_[b] = t;
        vt_[c] = t1;
        vt_[vertex] = t;
        changed_.insert(changed_.end(), { t, t1, t2 });
        stack_.insert(stack_.end(), { t * 3u, t1 * 3u, t2 * 3u });
    }

    // The vertex on edge e (a -> b) of t = (a, b, c), whose neighbour is u = (b, a, d): they become (a, p, c),
    // (p, b, c), (b, p, d), (p, a, d)
    void PieceMesh::Split4(std::uint32_t t, int e, std::uint32_t vertex)
    {
        std::uint32_t const u = n_[t * 3u + e];
        int const f = EdgeTo(u, t);
        std::uint32_t const a = v_[t * 3u + e];
        std::uint32_t const b = v_[t * 3u + next3(e)];
        std::uint32_t const c = v_[t * 3u + prev3(e)];
        std::uint32_t const d = v_[u * 3u + prev3(f)];
        std::uint32_t const nbc = n_[t * 3u + next3(e)];
        std::uint32_t const nca = n_[t * 3u + prev3(e)];
        std::uint32_t const nad = n_[u * 3u + next3(f)];
        std::uint32_t const ndb = n_[u * 3u + prev3(f)];
        std::uint8_t const obc = own_[t * 3u + next3(e)];
        std::uint8_t const oca = own_[t * 3u + prev3(e)];
        std::uint8_t const oad = own_[u * 3u + next3(f)];
        std::uint8_t const odb = own_[u * 3u + prev3(f)];
        std::uint32_t const t1 = Triangles();
        std::uint32_t const u1 = t1 + 1;
        std::uint32_t const tv[3] = { a, vertex, c };
        std::uint32_t const tn[3] = { u1, t1, nca };
        std::uint8_t const to[3] = { 0, 0, oca };
        std::uint32_t const uv[3] = { b, vertex, d };
        std::uint32_t const un[3] = { t1, u1, ndb };
        std::uint8_t const uo[3] = { 0, 0, odb };
        for (int k = 0; k < 3; ++k)
        {
            v_[t * 3u + k] = tv[k];
            n_[t * 3u + k] = tn[k];
            own_[t * 3u + k] = to[k];
            v_[u * 3u + k] = uv[k];
            n_[u * 3u + k] = un[k];
            own_[u * 3u + k] = uo[k];
        }
        v_.insert(v_.end(), { vertex, b, c, vertex, a, d });
        n_.insert(n_.end(), { u, nbc, t, t, nad, u });
        own_.insert(own_.end(), { std::uint8_t(0), obc, std::uint8_t(0), std::uint8_t(0), oad, std::uint8_t(0) });
        in_.push_back(in_[t]);
        in_.push_back(in_[u]);
        Relink(nbc, t, t1);
        Relink(nad, u, u1);
        vt_[a] = t;
        vt_[b] = t1;
        vt_[c] = t;
        vt_[d] = u;
        vt_[vertex] = t;
        changed_.insert(changed_.end(), { t, t1, u, u1 });
        stack_.insert(stack_.end(), { t * 3u + 2, t1 * 3u + 1, u * 3u + 2, u1 * 3u + 1 });
    }

    // t = (a, b, c) from its edge e (a -> b) and u = (b, a, d) from its edge f become (c, a, d) and (d, b, c)
    void PieceMesh::DoFlip(std::uint32_t t, int e, std::uint32_t u, int f)
    {
        std::uint32_t const a = v_[t * 3u + e];
        std::uint32_t const b = v_[t * 3u + next3(e)];
        std::uint32_t const c = v_[t * 3u + prev3(e)];
        std::uint32_t const d = v_[u * 3u + prev3(f)];
        std::uint32_t const nbc = n_[t * 3u + next3(e)];
        std::uint32_t const nca = n_[t * 3u + prev3(e)];
        std::uint32_t const nad = n_[u * 3u + next3(f)];
        std::uint32_t const ndb = n_[u * 3u + prev3(f)];
        std::uint8_t const obc = own_[t * 3u + next3(e)];
        std::uint8_t const oca = own_[t * 3u + prev3(e)];
        std::uint8_t const oad = own_[u * 3u + next3(f)];
        std::uint8_t const odb = own_[u * 3u + prev3(f)];
        std::uint32_t const tv[3] = { c, a, d };
        std::uint32_t const tn[3] = { nca, nad, u };
        std::uint8_t const to[3] = { oca, oad, 0 };
        std::uint32_t const uv[3] = { d, b, c };
        std::uint32_t const un[3] = { ndb, nbc, t };
        std::uint8_t const uo[3] = { odb, obc, 0 };
        for (int k = 0; k < 3; ++k)
        {
            v_[t * 3u + k] = tv[k];
            n_[t * 3u + k] = tn[k];
            own_[t * 3u + k] = to[k];
            v_[u * 3u + k] = uv[k];
            n_[u * 3u + k] = un[k];
            own_[u * 3u + k] = uo[k];
        }
        Relink(nad, u, t);
        Relink(nbc, t, u);
        vt_[a] = t;
        vt_[b] = u;
        vt_[c] = t;
        vt_[d] = t;
        changed_.insert(changed_.end(), { t, u });
    }

    bool PieceMesh::CanFlip(std::uint32_t t, int e) const
    {
        std::uint32_t const u = n_[t * 3u + e];
        if (u == NO || own_[t * 3u + e])
            return false;
        int const f = EdgeTo(u, t);
        if (own_[u * 3u + f])
            return false;
        float const* const a = XY(v_[t * 3u + e]);
        float const* const b = XY(v_[t * 3u + next3(e)]);
        float const* const c = XY(v_[t * 3u + prev3(e)]);
        float const* const d = XY(v_[u * 3u + prev3(f)]);
        return orient2d(c, a, d) > 0 && orient2d(d, b, c) > 0;
    }

    bool PieceMesh::Flip(std::uint32_t t, int e)
    {
        if (!CanFlip(t, e))
            return false;
        std::uint32_t const u = n_[t * 3u + e];
        DoFlip(t, e, u, EdgeTo(u, t));
        return true;
    }

    // The edges on the stack, and those a flip makes doubtful, flipped while the circle rule clearly asks for it.
    // Each flip is one the exact rule asks for too, so the flips end (Lawson).
    void PieceMesh::Legalize()
    {
        while (!stack_.empty())
        {
            std::uint32_t const slot = stack_.back();
            stack_.pop_back();
            std::uint32_t const t = slot / 3u;
            int const e = static_cast<int>(slot % 3u);
            std::uint32_t const u = n_[slot];
            if (u == NO || own_[slot])
                continue;
            int const f = EdgeTo(u, t);
            if (own_[u * 3u + f])
                continue;
            float const* const a = XY(v_[t * 3u + e]);
            float const* const b = XY(v_[t * 3u + next3(e)]);
            float const* const c = XY(v_[t * 3u + prev3(e)]);
            float const* const d = XY(v_[u * 3u + prev3(f)]);
            if (!inCircle(a, b, c, d) || orient2d(c, a, d) <= 0 || orient2d(d, b, c) <= 0)
                continue;
            DoFlip(t, e, u, f);
            ++counts.flips;
            stack_.insert(stack_.end(), { t * 3u, t * 3u + 1, u * 3u, u * 3u + 1 });
        }
    }

    void PieceMesh::Delaunay(std::vector<std::uint32_t> const& triangles)
    {
        stack_.clear();
        for (std::uint32_t const t : triangles)
            if (t < Triangles())
                stack_.insert(stack_.end(), { t * 3u, t * 3u + 1, t * 3u + 2 });
        Legalize();
    }

    Place PieceMesh::Locate(float x, float y, std::uint32_t& t, int& e)
    {
        float const p[2] = { x, y };
        std::uint32_t const total = Triangles();
        if (t >= total)
            t = 0;
        auto classify = [&](std::uint32_t tri, Place& where)
        {
            int side[3];
            for (int k = 0; k < 3; ++k)
            {
                side[k] = orient2d(XY(v_[tri * 3u + k]), XY(v_[tri * 3u + next3(k)]), p);
                if (side[k] < 0)
                    return false;
            }
            int const zeros = (side[0] == 0) + (side[1] == 0) + (side[2] == 0);
            if (zeros == 0)
                where = Place::Inside;
            else if (zeros == 1)
            {
                where = Place::OnEdge;
                e = side[0] == 0 ? 0 : side[1] == 0 ? 1 : 2;
            }
            else
            {
                where = Place::OnPoint;
                e = side[0] == 0 && side[1] == 0 ? 1 : side[1] == 0 && side[2] == 0 ? 2 : 0;
            }
            return true;
        };
        // a walk towards the place across an edge it lies beyond, the edge tried first chosen by a fixed
        // sequence: such a walk ends in every triangulation, Delaunay or not
        std::uint64_t const cap = static_cast<std::uint64_t>(total) * 4u + 64u;
        for (std::uint64_t step = 0; step < cap; ++step)
        {
            rng_ = rng_ * 6364136223846793005ull + 1442695040888963407ull;
            int const first = static_cast<int>((rng_ >> 33) % 3u);
            bool moved = false;
            for (int k = 0; k < 3 && !moved; ++k)
            {
                int const i = (first + k) % 3;
                if (orient2d(XY(v_[t * 3u + i]), XY(v_[t * 3u + next3(i)]), p) >= 0)
                    continue;
                if (n_[t * 3u + i] == NO)
                {
                    e = i;
                    return Place::Outside;
                }
                t = n_[t * 3u + i];
                moved = true;
            }
            if (moved)
                continue;
            Place where = Place::Inside;
            classify(t, where);
            return where;
        }
        for (std::uint32_t tri = 0; tri < total; ++tri)
        {
            Place where = Place::Inside;
            if (classify(tri, where))
            {
                t = tri;
                return where;
            }
        }
        e = 0;
        return Place::Outside;
    }

    bool PieceMesh::Insert(std::uint32_t point, float x, float y, std::uint32_t hint, Place& where,
                           std::string& error)
    {
        std::uint32_t t = hint < Triangles() ? hint : last_;
        int e = 0;
        where = Locate(x, y, t, e);
        if (where == Place::OnPoint)
        {
            error = "at a point of the mesh";
            return false;
        }
        if (where == Place::OnEdge && Border(t, e))
        {
            error = "on a border segment";
            return false;
        }
        if (where == Place::Outside || !in_[t])
        {
            where = Place::Outside;
            error = "outside the piece";
            return false;
        }
        std::uint32_t const vertex = AddVertex(point, x, y);
        if (where == Place::Inside)
            Split3(t, vertex);
        else
            Split4(t, e, vertex);
        stack_.clear();
        last_ = t;
        return true;
    }

    std::string PieceMesh::Where(std::uint32_t vertex) const
    {
        return placeText(XY(vertex));
    }

    bool PieceMesh::BuildPoints(Stage const& stage, MeshStage::Piece const& piece, std::string& error)
    {
        std::size_t const total = stage.points.size() / 3;
        if (local_.size() != total)
            local_.assign(total, NO);
        if (piece.loops.empty())
        {
            error = "no loop";
            return false;
        }
        for (auto const& loop : piece.loops)
        {
            if (loop.size() < 3)
            {
                error = "a loop of " + std::to_string(loop.size()) + " point(s)";
                return false;
            }
            for (std::uint32_t const i : loop)
            {
                if (i >= total)
                {
                    error = "a loop names point " + std::to_string(i) + ", the table has " + std::to_string(total);
                    return false;
                }
                if (local_[i] == NO)
                {
                    local_[i] = 0;
                    ids_.push_back(i);
                }
            }
        }
        float lo[2] = { stage.points[ids_[0] * 3ull], stage.points[ids_[0] * 3ull + 1] };
        float hi[2] = { lo[0], lo[1] };
        for (std::uint32_t const i : ids_)
        {
            float const* const p = &stage.points[i * 3ull];
            if (!(std::fabs(p[0]) < LIMIT) || !(std::fabs(p[1]) < LIMIT))
            {
                error = "point " + std::to_string(i) + " lies beyond every map, at " + placeText(p);
                return false;
            }
            for (int k = 0; k < 2; ++k)
            {
                lo[k] = std::min(lo[k], p[k]);
                hi[k] = std::max(hi[k], p[k]);
            }
        }
        double const scale[2] = { hi[0] > lo[0] ? 65535.0 / (static_cast<double>(hi[0]) - lo[0]) : 0.0,
                                  hi[1] > lo[1] ? 65535.0 / (static_cast<double>(hi[1]) - lo[1]) : 0.0 };
        order_.clear();
        for (std::uint32_t const i : ids_)
        {
            float const* const p = &stage.points[i * 3ull];
            order_.push_back({ hilbert(static_cast<std::uint32_t>((static_cast<double>(p[0]) - lo[0]) * scale[0]),
                                       static_cast<std::uint32_t>((static_cast<double>(p[1]) - lo[1]) * scale[1])),
                               i });
        }
        std::sort(order_.begin(), order_.end());

        AddVertex(FRAME_POINT, -FRAME, -FRAME / 2);
        AddVertex(FRAME_POINT, FRAME, -FRAME / 2);
        AddVertex(FRAME_POINT, 0.0f, FRAME);
        v_.insert(v_.end(), { 0u, 1u, 2u });
        n_.insert(n_.end(), { NO, NO, NO });
        own_.insert(own_.end(), 3, std::uint8_t(0));
        in_.push_back(0);
        vt_[0] = vt_[1] = vt_[2] = 0;
        for (auto const& entry : order_)
        {
            std::uint32_t const i = entry.second;
            float const* const p = &stage.points[i * 3ull];
            std::uint32_t t = last_;
            int e = 0;
            Place const where = Locate(p[0], p[1], t, e);
            if (where == Place::OnPoint)
            {
                error = "two points at one place " + placeText(p) + ": points " +
                        std::to_string(point_[v_[t * 3u + e]]) + " and " + std::to_string(i);
                return false;
            }
            if (where == Place::Outside || (where == Place::OnEdge && n_[t * 3u + e] == NO))
            {
                error = "point " + std::to_string(i) + " at " + placeText(p) + " is not in the mesh's frame";
                return false;
            }
            std::uint32_t const vertex = AddVertex(i, p[0], p[1]);
            local_[i] = vertex;
            if (where == Place::Inside)
                Split3(t, vertex);
            else
                Split4(t, e, vertex);
            Legalize();
            last_ = vt_[vertex];
        }
        return true;
    }

    // One side of a segment filled again (see the file's head). `chain`: the side's points from p to q, all left
    // of p -> q; the triangles go into the corridor's places from `used` on.
    bool PieceMesh::Fill(std::uint32_t p, std::uint32_t q, std::vector<std::uint32_t> const& chain, std::size_t& used)
    {
        work_.clear();
        work_.push_back({ p, q, 0, chain.size() });
        while (!work_.empty())
        {
            Job const job = work_.back();
            work_.pop_back();
            if (job.lo == job.hi)
                continue;
            std::size_t c = job.lo;
            for (std::size_t k = job.lo + 1; k < job.hi; ++k)
                if (inTriangle(XY(job.p), XY(job.q), XY(chain[c]), XY(chain[k])))
                    c = k;
            if (used == corridor_.size() || orient2d(XY(job.p), XY(job.q), XY(chain[c])) <= 0)
                return false;
            std::uint32_t const t = corridor_[used++];
            v_[t * 3u] = job.p;
            v_[t * 3u + 1] = job.q;
            v_[t * 3u + 2] = chain[c];
            work_.push_back({ job.p, chain[c], job.lo, c });
            work_.push_back({ chain[c], job.q, c + 1, job.hi });
        }
        return true;
    }

    // The loop segment a -> b made an edge and counted on its left side
    bool PieceMesh::Segment(std::uint32_t a, std::uint32_t b, std::string& error)
    {
        ++counts.segments;
        float const* const pa = XY(a);
        float const* const pb = XY(b);
        std::string const name = "the border segment " + Where(a) + " - " + Where(b);
        auto bump = [&](std::uint32_t slot)
        {
            if (own_[slot] == 255)
            {
                error = name + " is used more than 255 times";
                return false;
            }
            ++own_[slot];
            return true;
        };
        // round a, counter-clockwise: the edge itself, or the triangle the segment leaves a through
        std::uint32_t t = vt_[a];
        std::uint32_t const t0 = t;
        std::uint32_t start = NO;
        int e = 0;
        for (std::uint32_t guard = 0; guard <= Triangles(); ++guard)
        {
            int const i = v_[t * 3u] == a ? 0 : v_[t * 3u + 1] == a ? 1 : 2;
            std::uint32_t const p = v_[t * 3u + next3(i)];
            std::uint32_t const q = v_[t * 3u + prev3(i)];
            if (p == b)
                return bump(t * 3u + i);
            int const side = orient2d(pa, pb, XY(p));
            if (side == 0)
            {
                float const* const pp = XY(p);
                int const axis = pa[0] != pb[0] ? 0 : 1;
                if ((pp[axis] > pa[axis]) == (pb[axis] > pa[axis]))
                {
                    error = "point " + std::to_string(point_[p]) + " at " + Where(p) + " lies on " + name;
                    return false;
                }
            }
            else if (side < 0 && orient2d(pa, pb, XY(q)) > 0)
            {
                start = t;
                e = next3(i);
                break;
            }
            t = n_[t * 3u + prev3(i)];
            if (t == NO || t == t0)
                break;
        }
        if (start == NO)
        {
            error = name + " leaves its first point through no triangle";
            return false;
        }

        // the triangles the segment crosses, the points left (upper) and right (lower) of it in its direction, and
        // what lies across the corridor's rim
        corridor_.clear();
        upper_.clear();
        lower_.clear();
        rim_.clear();
        auto rim = [&](std::uint32_t tri, int edge)
        {
            rim_.push_back({ key(v_[tri * 3u + edge], v_[tri * 3u + next3(edge)]), n_[tri * 3u + edge],
                             own_[tri * 3u + edge] });
        };
        t = start;
        corridor_.push_back(t);
        lower_.push_back(v_[t * 3u + e]);
        upper_.push_back(v_[t * 3u + next3(e)]);
        rim(t, next3(e));
        rim(t, prev3(e));
        for (;;)
        {
            std::uint32_t const u = n_[t * 3u + e];
            int const f = u == NO ? 0 : EdgeTo(u, t);
            if (u == NO || own_[t * 3u + e] || own_[u * 3u + f])
            {
                error = name + " and the border segment " + Where(v_[t * 3u + e]) + " - " +
                        Where(v_[t * 3u + next3(e)]) + " cross";
                return false;
            }
            if (corridor_.size() > Triangles())
            {
                error = name + " crosses the mesh without an end";
                return false;
            }
            corridor_.push_back(u);
            std::uint32_t const w = v_[u * 3u + prev3(f)];
            if (w == b)
            {
                rim(u, next3(f));
                rim(u, prev3(f));
                break;
            }
            int const side = orient2d(pa, pb, XY(w));
            if (side == 0)
            {
                error = "point " + std::to_string(point_[w]) + " at " + Where(w) + " lies on " + name;
                return false;
            }
            t = u;
            if (side > 0)
            {
                upper_.push_back(w);
                rim(u, prev3(f));
                e = next3(f);
            }
            else
            {
                lower_.push_back(w);
                rim(u, next3(f));
                e = prev3(f);
            }
        }

        std::size_t used = 0;
        std::reverse(lower_.begin(), lower_.end());
        if (!Fill(a, b, upper_, used) || !Fill(b, a, lower_, used) || used != corridor_.size())
        {
            error = name + ": the triangles it crosses cannot be filled again";
            return false;
        }
        std::sort(rim_.begin(), rim_.end(), [](Rim const& x, Rim const& y) { return x.key < y.key; });
        edges_.clear();
        for (std::uint32_t const tri : corridor_)
            for (int k = 0; k < 3; ++k)
                edges_.push_back({ key(v_[tri * 3u + k], v_[tri * 3u + next3(k)]), tri * 3u + k });
        std::sort(edges_.begin(), edges_.end());
        for (auto const& [edge, slot] : edges_)
        {
            std::uint32_t const from = static_cast<std::uint32_t>(edge >> 32);
            std::uint32_t const to = static_cast<std::uint32_t>(edge);
            auto const old = std::lower_bound(rim_.begin(), rim_.end(), edge,
                                              [](Rim const& x, std::uint64_t k) { return x.key < k; });
            bool const onRim = old != rim_.end() && old->key == edge;
            auto const twin = std::lower_bound(edges_.begin(), edges_.end(),
                                               std::pair<std::uint64_t, std::uint32_t>(key(to, from), 0u));
            own_[slot] = onRim ? old->own : std::uint8_t(0);
            if (twin != edges_.end() && twin->first == key(to, from))
                n_[slot] = twin->second / 3u;
            else if (onRim)
            {
                n_[slot] = old->neighbour;
                if (old->neighbour != NO)
                {
                    std::uint32_t const o = old->neighbour;
                    int const k = v_[o * 3u] == to ? 0 : v_[o * 3u + 1] == to ? 1 : 2;
                    n_[o * 3u + k] = slot / 3u;
                }
            }
            else
            {
                error = name + ": the triangles filled in do not meet";
                return false;
            }
            vt_[from] = slot / 3u;
        }
        for (std::uint32_t const tri : corridor_)
        {
            in_[tri] = 0;
            changed_.push_back(tri);
            stack_.insert(stack_.end(), { tri * 3u, tri * 3u + 1, tri * 3u + 2 });
        }
        auto const base = std::lower_bound(edges_.begin(), edges_.end(),
                                           std::pair<std::uint64_t, std::uint32_t>(key(a, b), 0u));
        if (base == edges_.end() || base->first != key(a, b) || !bump(base->second))
        {
            if (error.empty())
                error = name + " is no edge after it was put in";
            return false;
        }
        ++counts.recovered;
        counts.corridorTriangles += corridor_.size();
        counts.longestCorridor = std::max<std::uint64_t>(counts.longestCorridor, corridor_.size());
        Legalize();
        return true;
    }

    // Inside and outside by the segments crossed from the frame, and every segment's direction against it
    bool PieceMesh::Classify(std::string& error)
    {
        std::uint32_t const total = Triangles();
        in_.assign(total, 2);
        stack_.clear();
        in_[vt_[0]] = 0;
        stack_.push_back(vt_[0]);
        while (!stack_.empty())
        {
            std::uint32_t const t = stack_.back();
            stack_.pop_back();
            for (int e = 0; e < 3; ++e)
            {
                std::uint32_t const u = n_[t * 3u + e];
                if (u == NO)
                    continue;
                int const f = EdgeTo(u, t);
                int const mine = own_[t * 3u + e];
                int const theirs = own_[u * 3u + f];
                std::uint8_t const want = static_cast<std::uint8_t>(in_[t] ^ ((mine + theirs) & 1));
                if (in_[u] == 2)
                {
                    in_[u] = want;
                    stack_.push_back(u);
                }
                auto name = [&]()
                {
                    return "the border segment " + Where(v_[t * 3u + e]) + " - " + Where(v_[t * 3u + next3(e)]);
                };
                if (in_[u] != want)
                {
                    error = "the loops close no area at " + name();
                    return false;
                }
                if (mine + theirs == 0 || t > u)
                    continue;
                if (mine - theirs > 1 || theirs - mine > 1)
                {
                    error = name() + " is used twice in one direction";
                    return false;
                }
                if (mine == theirs)
                {
                    if (!in_[t])
                    {
                        error = name() + " is a spike outside the piece";
                        return false;
                    }
                    ++counts.spikes;
                }
                else if (in_[mine > theirs ? t : u] != 1)
                {
                    error = "a loop is wound the wrong way round at " + name();
                    return false;
                }
            }
        }
        for (std::uint32_t t = 0; t < total; ++t)
        {
            if (in_[t] == 2)
            {
                error = "a triangle the frame does not reach";
                return false;
            }
        }
        return true;
    }

    bool PieceMesh::Build(Stage const& stage, std::uint32_t piece, std::string& error)
    {
        counts = MeshCounts();
        xy_.clear();
        point_.clear();
        vt_.clear();
        v_.clear();
        n_.clear();
        own_.clear();
        in_.clear();
        stack_.clear();
        changed_.clear();
        ids_.clear();
        rng_ = 0x9e3779b97f4a7c15ull;
        last_ = 0;
        std::string why;
        bool ok = piece < stage.pieces.size();
        if (!ok)
            why = "the stage has " + std::to_string(stage.pieces.size()) + " pieces";
        ok = ok && BuildPoints(stage, stage.pieces[piece], why);
        if (ok)
        {
            for (auto const& loop : stage.pieces[piece].loops)
                for (std::size_t k = 0; ok && k < loop.size(); ++k)
                    ok = Segment(local_[loop[k]], local_[loop[(k + 1) % loop.size()]], why);
        }
        ok = ok && Classify(why);
        for (std::uint32_t const i : ids_)
            local_[i] = NO;
        changed_.clear();
        stack_.clear();
        if (!ok)
            error = "piece " + std::to_string(piece) + ": " + why;
        return ok;
    }

    void PieceMesh::Emit(std::vector<std::uint32_t>& tris) const
    {
        for (std::uint32_t t = 0; t < Triangles(); ++t)
            if (in_[t] == 1)
                tris.insert(tris.end(), { point_[v_[t * 3u]], point_[v_[t * 3u + 1]], point_[v_[t * 3u + 2]] });
    }

    std::string TrianglesReport::Json() const
    {
        return "{\"pieces\":" + std::to_string(pieces) + ",\"points\":" + std::to_string(points) +
               ",\"innerPoints\":" + std::to_string(innerPoints) + ",\"triangles\":" + std::to_string(triangles) +
               ",\"segments\":" + std::to_string(mesh.segments) + ",\"recovered\":" + std::to_string(mesh.recovered) +
               ",\"corridorTriangles\":" + std::to_string(mesh.corridorTriangles) +
               ",\"longestCorridor\":" + std::to_string(mesh.longestCorridor) + ",\"flips\":" +
               std::to_string(mesh.flips) + ",\"spikes\":" + std::to_string(mesh.spikes) + "}";
    }

    std::string TrianglesCheck::Json() const
    {
        std::string out = std::string("{\"ok\":") + (Ok() ? "true" : "false");
        std::pair<char const*, std::uint64_t> const counts[] = {
            { "structure", structure },   { "triangleFaults", triangleFaults }, { "overlaps", overlaps },
            { "cover", cover },           { "missingSegments", missingSegments }, { "areaFaults", areaFaults },
            { "unusedPoints", unusedPoints }, { "writer", writer },             { "triangles", triangles },
            { "innerPoints", innerPoints }, { "segments", segments }
        };
        for (auto const& [name, value] : counts)
            out += std::string(",\"") + name + "\":" + std::to_string(value);
        if (!first.empty())
            out += ",\"first\":" + quote(first);
        return out + "}";
    }

    bool triangulate(Stage const& points, TrianglesResult& result, std::string& error)
    {
        result = TrianglesResult();
        Stage& out = result.stage;
        out.map = points.map;
        out.tileX = points.tileX;
        out.tileY = points.tileY;
        out.stage = "triangles";
        out.params = points.params;
        out.points = points.points;
        out.flags = points.flags;
        out.pieces = points.pieces;
        TrianglesReport& rep = result.report;
        rep.pieces = points.pieces.size();
        rep.points = points.flags.size();
        PieceMesh mesh;
        for (std::uint32_t p = 0; p < points.pieces.size(); ++p)
        {
            if (!mesh.Build(out, p, error))
                return false;
            std::size_t const first = out.tris.size();
            mesh.Emit(out.tris);
            out.triPiece.resize(out.tris.size() / 3, p);
            // the stage file judges a triangle's area in doubles on absolute coordinates: one that is too thin
            // for that is named here instead of refused by the writer
            for (std::size_t k = first; k < out.tris.size(); k += 3)
            {
                if (storedArea2(out.points, out.tris[k], out.tris[k + 1], out.tris[k + 2]) > 0.0)
                    continue;
                error = "piece " + std::to_string(p) + ": the triangle at " +
                        placeText(&out.points[out.tris[k] * 3ull]) +
                        " has an area, but none in the stage file's arithmetic";
                return false;
            }
            rep.mesh.segments += mesh.counts.segments;
            rep.mesh.recovered += mesh.counts.recovered;
            rep.mesh.corridorTriangles += mesh.counts.corridorTriangles;
            rep.mesh.longestCorridor = std::max(rep.mesh.longestCorridor, mesh.counts.longestCorridor);
            rep.mesh.flips += mesh.counts.flips;
            rep.mesh.spikes += mesh.counts.spikes;
        }
        rep.triangles = out.triPiece.size();
        rep.innerPoints = out.flags.size() - points.flags.size();
        result.check = checkCover(points, out);
        for (char const* const name : { "edges", "links" })
            if (std::string const* text = MeshStage::field(points, name))
                out.fields.push_back({ name, *text });
        out.fields.push_back({ "report", rep.Json() });
        out.fields.push_back({ "check", result.check.Json() });
        return true;
    }
}
