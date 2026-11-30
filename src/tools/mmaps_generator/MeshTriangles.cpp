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
//
// The floor fit follows the mesh (the rule, the method and why it ends: MeshTriangles.h). It keeps one score per
// triangle (its worst judged place, the sum of the squared errors) and a heap of the triangles that hold a place
// over the tolerance; a changed triangle is weighed again over its own cells only, never the piece.

#include "MeshTriangles.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <functional>
#include <queue>
#include <set>

namespace MMAP::MeshTriangles
{
    using MeshStage::FloorHeights;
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

        // twice the area of a, b, c as the stage file's writer and reader work it out (MeshStage's area2)
        double fileArea2(float const* a, float const* b, float const* c)
        {
            float const* const p[3] = { a, b, c };
            double sum = 0.0;
            for (int k = 0; k < 3; ++k)
            {
                float const* const i = p[k];
                float const* const j = p[(k + 1) % 3];
                sum += double(i[0]) * double(j[1]) - double(j[0]) * double(i[1]);
            }
            return sum;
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
        return fileArea2(&points[a * std::size_t(3)], &points[b * std::size_t(3)], &points[c * std::size_t(3)]);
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

    bool PieceMesh::Circle(std::uint32_t t, int e) const
    {
        std::uint32_t const u = n_[t * 3u + e];
        if (u == NO || own_[t * 3u + e])
            return false;
        int const f = EdgeTo(u, t);
        if (own_[u * 3u + f])
            return false;
        return inCircle(XY(v_[t * 3u + e]), XY(v_[t * 3u + next3(e)]), XY(v_[t * 3u + prev3(e)]),
                        XY(v_[u * 3u + prev3(f)]));
    }

    bool PieceMesh::Round(std::uint32_t vertex, std::vector<std::uint32_t>& round) const
    {
        round.clear();
        std::uint32_t const start = vt_[vertex];
        std::uint32_t t = start;
        do
        {
            int const c = v_[t * 3u] == vertex ? 0 : v_[t * 3u + 1] == vertex ? 1 : v_[t * 3u + 2] == vertex ? 2 : -1;
            if (c < 0 || in_[t] != 1 || round.size() > in_.size())
                return false;
            round.push_back(t * 3u + static_cast<std::uint32_t>(c));
            t = n_[t * 3u + prev3(c)]; // across the edge that runs back to the vertex
        } while (t != NO && t != start);
        return t == start && round.size() >= 3;
    }

    void PieceMesh::Remove(std::vector<std::uint32_t> const& round, std::vector<std::uint8_t> const& fill)
    {
        std::size_t const k = round.size();
        std::size_t const made = fill.size() / 3;
        // the ring's points, and per ring edge the triangle beyond it and the loop segments along it
        ring_.resize(k);
        beyond_.resize(k * 2);
        for (std::size_t i = 0; i < k; ++i)
        {
            std::uint32_t const slot = round[i] / 3u * 3u + next3(static_cast<int>(round[i] % 3u));
            ring_[i] = v_[slot];
            beyond_[i * 2] = n_[slot];
            beyond_[i * 2 + 1] = own_[slot];
        }
        for (std::size_t f = 0; f < made; ++f)
        {
            std::uint32_t const t = round[f] / 3u;
            for (int e = 0; e < 3; ++e)
            {
                std::size_t const x = fill[f * 3 + e];
                std::size_t const y = fill[f * 3 + next3(e)];
                v_[t * 3u + e] = ring_[x];
                vt_[ring_[x]] = t;
                n_[t * 3u + e] = NO;
                own_[t * 3u + e] = 0;
                if (y == (x + 1) % k)
                {
                    n_[t * 3u + e] = beyond_[x * 2];
                    own_[t * 3u + e] = static_cast<std::uint8_t>(beyond_[x * 2 + 1]);
                    continue;
                }
                for (std::size_t g = 0; g < made; ++g)
                    for (int h = 0; h < 3; ++h)
                        if (g != f && fill[g * 3 + h] == y && fill[g * 3 + next3(h)] == x)
                            n_[t * 3u + e] = round[g] / 3u;
            }
            changed_.push_back(t);
        }
        // the triangles beyond the ring point back at the new ones; each is found by its edge, since a new
        // triangle may bear the number of the old one beside another edge
        for (std::size_t f = 0; f < made; ++f)
        {
            for (int e = 0; e < 3; ++e)
            {
                std::size_t const x = fill[f * 3 + e];
                std::size_t const y = fill[f * 3 + next3(e)];
                std::uint32_t const u = y == (x + 1) % k ? beyond_[x * 2] : NO;
                for (int h = 0; u != NO && h < 3; ++h)
                    if (v_[u * 3u + h] == ring_[y] && v_[u * 3u + next3(h)] == ring_[x])
                        n_[u * 3u + h] = round[f] / 3u;
            }
        }
        for (std::size_t f = made; f < k; ++f)
        {
            std::uint32_t const t = round[f] / 3u;
            in_[t] = 2;
            for (int e = 0; e < 3; ++e)
            {
                n_[t * 3u + e] = NO;
                own_[t * 3u + e] = 0;
            }
            changed_.push_back(t);
        }
        last_ = round[0] / 3u;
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
        if (in_[t] == 2)
            t = last_;
        auto classify = [&](std::uint32_t tri, Place& where)
        {
            if (in_[tri] == 2)
                return false;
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
               std::to_string(mesh.flips) + ",\"spikes\":" + std::to_string(mesh.spikes) + ",\"fit\":{\"inside\":" +
               std::to_string(fit.inside) + ",\"onEdge\":" + std::to_string(fit.onEdge) + ",\"besideEdge\":" +
               std::to_string(fit.besideEdge) + ",\"floorFlips\":" + std::to_string(fit.floorFlips) +
               ",\"circleFlips\":" + std::to_string(fit.circleFlips) + ",\"pairs\":" + std::to_string(fit.pairs) +
               ",\"pairTries\":" + std::to_string(fit.pairTries) + ",\"removed\":" + std::to_string(fit.removed) +
               ",\"removeTries\":" + std::to_string(fit.removeTries) + ",\"blocked\":" + std::to_string(fit.blocked) +
               ",\"scanned\":" + std::to_string(fit.scanned) + "}}";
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

    // ---------------------------------------------------------------------------------------------------------
    // The floor: the rule's own arithmetic and the heights file by piece and row

    namespace
    {
        // yd2: a place that makes a larger triangle with a border edge is far beyond what the file's arithmetic
        // can turn over (its rounding stays below 1e-6 yd2 anywhere on a map), so it is not asked
        constexpr double THIN_AREA = 1e-4;
    }

    double surfaceAt(float const* a, float const* b, float const* c, float const* place)
    {
        // from the corner lowest in x, then y: the same sums whichever corner the triangle starts from
        float const* const q[3] = { a, b, c };
        int first = 0;
        for (int k = 1; k < 3; ++k)
            if (q[k][0] < q[first][0] || (q[k][0] == q[first][0] && q[k][1] < q[first][1]))
                first = k;
        float const* const p0 = q[first];
        float const* const p1 = q[(first + 1) % 3];
        float const* const p2 = q[(first + 2) % 3];
        double const x = place[0];
        double const y = place[1];
        double const x0 = p0[0] - x;
        double const y0 = p0[1] - y;
        double const x1 = p1[0] - x;
        double const y1 = p1[1] - y;
        double const x2 = p2[0] - x;
        double const y2 = p2[1] - y;
        double const w0 = std::max(0.0, x1 * y2 - x2 * y1);
        double const w1 = std::max(0.0, x2 * y0 - x0 * y2);
        double const w2 = std::max(0.0, x0 * y1 - x1 * y0);
        double const sum = w0 + w1 + w2;
        if (!(sum > 0.0))
            return (static_cast<double>(p0[2]) + p1[2] + p2[2]) / 3.0;
        return (w0 * p0[2] + w1 * p1[2] + w2 * p2[2]) / sum;
    }

    bool fileTakes(float const* a, float const* b, float const* c)
    {
        return fileArea2(a, b, c) > 0.0 && fileArea2(b, c, a) > 0.0 && fileArea2(c, a, b) > 0.0;
    }

    bool FloorIndex::Build(FloorHeights const& floor, Stage const& stage, std::string& error)
    {
        floor_ = &floor;
        std::size_t const pieces = stage.pieces.size();
        std::size_t const runs = floor.runRow.size();
        if (floor.pieceRuns.size() != pieces + 1 || floor.runCol.size() != runs || floor.runLen.size() != runs ||
            floor.pieceRuns[pieces] != runs)
        {
            error = "the heights file is not this stage's: it holds " +
                    std::to_string(floor.pieceRuns.empty() ? 0 : floor.pieceRuns.size() - 1) +
                    " pieces, the stage " + std::to_string(pieces);
            return false;
        }
        double const cell = MeshStage::param(stage, "cell", floor.cellSize);
        if (!(floor.cellSize > 0.0) || !(floor.cellHeight > 0.0) || std::fabs(cell - floor.cellSize) > 1e-9)
        {
            error = "the heights file is not this stage's: its cells are " + std::to_string(floor.cellSize) +
                    " yd, the stage's " + std::to_string(cell);
            return false;
        }
        cellStart_.assign(runs + 1, 0);
        for (std::size_t r = 0; r < runs; ++r)
            cellStart_[r + 1] = cellStart_[r] + floor.runLen[r];
        row0_.assign(pieces, 0);
        rowOff_.assign(pieces + 1, 0);
        rowRun_.clear();
        bool ok = cellStart_[runs] == floor.heights.size();
        for (std::size_t p = 0; ok && p < pieces; ++p)
        {
            std::uint32_t const first = floor.pieceRuns[p];
            std::uint32_t const last = floor.pieceRuns[p + 1];
            rowOff_[p] = static_cast<std::uint32_t>(rowRun_.size());
            ok = first <= last && last <= runs;
            if (!ok || first == last)
                continue;
            for (std::uint32_t r = first + 1; r < last; ++r)
                ok = ok && floor.runRow[r] >= floor.runRow[r - 1];
            row0_[p] = floor.runRow[first];
            std::uint32_t run = first;
            for (std::int64_t row = floor.runRow[first]; row <= static_cast<std::int64_t>(floor.runRow[last - 1]) + 1;
                 ++row)
            {
                while (run < last && floor.runRow[run] < row)
                    ++run;
                rowRun_.push_back(run);
            }
        }
        rowOff_[pieces] = static_cast<std::uint32_t>(rowRun_.size());
        if (!ok)
            error = "the heights file is not this stage's: its runs are not in the order of piece and row";
        return ok;
    }

    void FloorIndex::Judge(std::uint32_t piece, float const* a, float const* b, float const* c, bool const border[3],
                           std::vector<JudgedCell>& out) const
    {
        out.clear();
        std::uint32_t const base = rowOff_[piece];
        std::int64_t const span = static_cast<std::int64_t>(rowOff_[piece + 1] - base) - 1; // rows of the piece
        if (span < 1)
            return;
        FloorHeights const& fl = *floor_;
        float const* const corner[3] = { a, b, c };
        double const cell = fl.cellSize;
        double const minX = std::min({ a[0], b[0], c[0] });
        double const maxX = std::max({ a[0], b[0], c[0] });
        // one row and one column more on each side than the centres can reach: every candidate is weighed exactly
        std::int64_t const r0 =
            std::max(static_cast<std::int64_t>(std::floor(minX / cell)) - fl.x0 - 1, row0_[piece]);
        std::int64_t const r1 =
            std::min(static_cast<std::int64_t>(std::floor(maxX / cell)) - fl.x0 + 1, row0_[piece] + span - 1);
        for (std::int64_t row = r0; row <= r1; ++row)
        {
            float place[2] = { CentreX(row), 0.0f };
            double const x = place[0];
            if (x < minX || x > maxX)
                continue;
            // the triangle's reach along this row's line
            double lo = 1e300;
            double hi = -1e300;
            for (int k = 0; k < 3; ++k)
            {
                float const* const p = corner[k];
                float const* const q = corner[(k + 1) % 3];
                double const px = p[0];
                double const qx = q[0];
                if (x < std::min(px, qx) || x > std::max(px, qx))
                    continue;
                if (px == qx)
                {
                    lo = std::min(lo, static_cast<double>(std::min(p[1], q[1])));
                    hi = std::max(hi, static_cast<double>(std::max(p[1], q[1])));
                    continue;
                }
                double const y = p[1] + (x - px) / (qx - px) * (static_cast<double>(q[1]) - p[1]);
                lo = std::min(lo, y);
                hi = std::max(hi, y);
            }
            if (lo > hi)
                continue;
            std::int64_t const c0 = static_cast<std::int64_t>(std::floor(lo / cell)) - fl.y0 - 1;
            std::int64_t const c1 = static_cast<std::int64_t>(std::floor(hi / cell)) - fl.y0 + 1;
            std::uint32_t first = rowRun_[base + (row - row0_[piece])];
            std::uint32_t const last = rowRun_[base + (row - row0_[piece]) + 1];
            // the row's first run that ends beyond c0 (its runs are in the order of column and do not touch)
            for (std::uint32_t count = last - first; count > 0;)
            {
                std::uint32_t const half = count / 2;
                std::uint32_t const mid = first + half;
                if (static_cast<std::int64_t>(fl.runCol[mid]) + fl.runLen[mid] <= c0)
                {
                    first = mid + 1;
                    count -= half + 1;
                }
                else
                    count = half;
            }
            for (std::uint32_t run = first; run < last && fl.runCol[run] <= c1; ++run)
            {
                std::int64_t const from = std::max<std::int64_t>(c0, fl.runCol[run]);
                std::int64_t const to = std::min<std::int64_t>(c1, fl.runCol[run] + fl.runLen[run] - 1);
                for (std::int64_t col = from; col <= to; ++col)
                {
                    place[1] = CentreY(col);
                    int side[3];
                    side[0] = orient2d(a, b, place);
                    if (side[0] < 0)
                        continue;
                    side[1] = orient2d(b, c, place);
                    if (side[1] < 0)
                        continue;
                    side[2] = orient2d(c, a, place);
                    if (side[2] < 0)
                        continue;
                    JudgedCell j;
                    j.slot = cellStart_[run] + static_cast<std::uint32_t>(col - fl.runCol[run]);
                    j.row = static_cast<std::int32_t>(row);
                    j.col = static_cast<std::int32_t>(col);
                    j.exempt = 0;
                    int const zeros = (side[0] == 0) + (side[1] == 0) + (side[2] == 0);
                    if (zeros >= 2)
                    {
                        j.where = 2; // corner k lies between edge k - 1 and edge k
                        j.index = side[0] == 0 && side[2] == 0 ? 0 : side[0] == 0 ? 1 : 2;
                    }
                    else if (zeros == 1)
                    {
                        j.where = 1;
                        j.index = side[0] == 0 ? 0 : side[1] == 0 ? 1 : 2;
                        j.exempt = border[j.index] ? 1 : 0;
                    }
                    else
                    {
                        j.where = 0;
                        j.index = 0;
                        for (int e = 0; e < 3 && !j.exempt; ++e)
                        {
                            if (!border[e])
                                continue;
                            float const* const p = corner[e];
                            float const* const q = corner[(e + 1) % 3];
                            double const y = place[1];
                            double const area = (p[0] - x) * (q[1] - y) - (q[0] - x) * (p[1] - y);
                            if (area < THIN_AREA && !fileTakes(p, q, place))
                            {
                                j.exempt = 1;
                                j.index = static_cast<std::uint8_t>(e);
                            }
                        }
                    }
                    j.error = std::fabs(surfaceAt(a, b, c, place) - Height(j.slot));
                    out.push_back(j);
                }
            }
        }
    }

    // ---------------------------------------------------------------------------------------------------------
    // The fit

    namespace
    {
        constexpr double ERROR_STEP = 1.0 / 1024.0;       // yd: two pairs of triangles are compared in these steps
        constexpr std::int64_t ERROR_CAP = 1ll << 20;     // steps
        // yd: the fit works to the tolerance less this, so a reader whose arithmetic rounds otherwise still finds
        // every place within the tolerance
        constexpr double FIT_MARGIN = 1e-6;

        // A triangle against its floor. The first two are whole numbers that depend on the triangle alone.
        struct Score
        {
            std::int64_t max = 0;           // the largest error of a judged place, in steps
            std::uint64_t sum = 0;          // the squared errors, summed
            double worst = 0.0;             // yd: the largest error over the tolerance where a point may go
            std::uint32_t slot = NO_CELL;   // its cell
            std::int32_t row = 0;
            std::int32_t col = 0;
            std::uint8_t where = 0;         // as JudgedCell's, on the triangle as it was weighed
            std::uint8_t index = 0;
        };

        // Which of two sets of n triangles (up to 3) is nearer the floor: -1 the first, 1 the second, 0 neither.
        // The worst errors from the largest down, then the squares.
        int nearer(Score const* a, Score const* b, int n)
        {
            std::int64_t ma[3] = {};
            std::int64_t mb[3] = {};
            std::uint64_t sa = 0;
            std::uint64_t sb = 0;
            for (int k = 0; k < n; ++k)
            {
                ma[k] = a[k].max;
                mb[k] = b[k].max;
                sa += a[k].sum;
                sb += b[k].sum;
            }
            std::sort(ma, ma + n, std::greater<std::int64_t>());
            std::sort(mb, mb + n, std::greater<std::int64_t>());
            for (int k = 0; k < n; ++k)
                if (ma[k] != mb[k])
                    return ma[k] < mb[k] ? -1 : 1;
            return sa < sb ? -1 : sa > sb ? 1 : 0;
        }

        struct Worst
        {
            double error;
            std::uint32_t t;
            std::uint32_t version;

            bool operator<(Worst const& o) const { return error != o.error ? error < o.error : t > o.t; }
        };

        // Triangle t = (a, b, c) from its free edge a -> b and its neighbour u = (b, a, d) across it
        struct Quad
        {
            std::uint32_t u;
            int f; // u's edge b -> a
            std::uint32_t a;
            std::uint32_t b;
            std::uint32_t c;
            std::uint32_t d;
            bool bca; // the four outer edges: loop segments or not
            bool bbc;
            bool bad;
            bool bdb;
        };

        class Fit
        {
        public:
            Fit(Stage& out, FloorIndex const& floor, PieceMesh& mesh, TrianglesParams const& params, double tolerance,
                FitCounts& counts)
                : out_(out), floor_(floor), mesh_(mesh), counts_(counts), limit_(tolerance - FIT_MARGIN),
                  pairs_(params.lookAhead > 1)
            {
            }

            // The piece the mesh was just built for
            void Piece(std::uint32_t piece)
            {
                piece_ = piece;
                score_.clear();
                version_.clear();
                edges_.clear();
                blocked_.clear();
                heap_ = std::priority_queue<Worst>();
                inner_.clear();
                base_ = static_cast<std::uint32_t>(out_.flags.size());
                if (!floor_.Rows(piece))
                    return;
                std::uint32_t const n = mesh_.Triangles();
                score_.resize(n);
                version_.assign(n, 0);
                for (std::uint32_t t = 0; t < n; ++t)
                {
                    if (!mesh_.Inside(t))
                        continue;
                    Evaluate(t);
                    edges_.insert(edges_.end(), { t * 3u, t * 3u + 1, t * 3u + 2 });
                }
                Improve();
                while (!heap_.empty())
                {
                    Worst const top = heap_.top();
                    heap_.pop();
                    if (top.version != version_[top.t])
                        continue;
                    if ((pairs_ && Pair(top.t)) || Insert(top.t))
                        Improve();
                }
                Thin();
                // (nothing is left on the heap: a point is taken out only where every place stays within)
                while (!heap_.empty())
                {
                    Worst const top = heap_.top();
                    heap_.pop();
                    if (top.version == version_[top.t] && Insert(top.t))
                        Improve();
                }
                counts_.blocked += blocked_.size();
            }

            // After the piece's triangles are in the stage (from `firstTri` on): the points taken out again leave
            // the point table, and the piece's inner points close up
            void Compact(std::size_t firstTri)
            {
                std::vector<std::uint32_t> map(inner_.size());
                std::uint32_t kept = 0;
                for (std::size_t i = 0; i < inner_.size(); ++i)
                {
                    map[i] = base_ + kept;
                    kept += inner_[i].alive;
                }
                if (kept == inner_.size())
                    return;
                for (std::size_t k = firstTri; k < out_.tris.size(); ++k)
                    if (out_.tris[k] >= base_)
                        out_.tris[k] = map[out_.tris[k] - base_];
                for (std::size_t i = 0; i < inner_.size(); ++i)
                    if (inner_[i].alive)
                        std::copy_n(out_.points.begin() + (base_ + i) * std::size_t(3), 3,
                                    out_.points.begin() + map[i] * std::size_t(3));
                out_.points.resize((base_ + kept) * std::size_t(3));
                out_.flags.resize(base_ + kept);
                inner_.clear();
            }

        private:
            static constexpr int MAX_RING = 16;

            struct Inner
            {
                std::uint32_t vertex; // in the mesh
                std::uint8_t alive;
                std::uint8_t queued;
            };

            struct Way // the best way to join a part of a ring
            {
                bool ok;
                std::int64_t max;
                std::uint64_t sum;
                int split;
            };

            // Every inner point tried once more, the last first; a point whose neighbour went is tried again
            void Thin()
            {
                if (!blocked_.empty())
                    return;
                queue_.clear();
                for (std::uint32_t i = 0; i < inner_.size(); ++i)
                {
                    queue_.push_back(i);
                    inner_[i].queued = 1;
                }
                while (!queue_.empty())
                {
                    std::uint32_t const i = queue_.back();
                    queue_.pop_back();
                    inner_[i].queued = 0;
                    if (inner_[i].alive && TakeOut(i))
                        Improve();
                }
            }

            // The point taken out where the ring round it can be joined without it within the tolerance: of all
            // ways to join the ring, the one whose worst error is smallest (then the squares)
            bool TakeOut(std::uint32_t i)
            {
                if (!mesh_.Round(inner_[i].vertex, round_) || round_.size() > MAX_RING)
                    return false;
                ++counts_.removeTries;
                int const k = static_cast<int>(round_.size());
                std::uint32_t ring[MAX_RING];
                bool border[MAX_RING];
                for (int j = 0; j < k; ++j)
                {
                    std::uint32_t const t = round_[j] / 3u;
                    int const e = next3(static_cast<int>(round_[j] % 3u));
                    ring[j] = mesh_.Point(t, e);
                    border[j] = mesh_.Border(t, e);
                }
                // best[a][b]: the ring's points a .. b closed by the line from b back to a
                Way best[MAX_RING][MAX_RING];
                for (int span = 1; span < k; ++span)
                {
                    for (int a = 0; a + span < k; ++a)
                    {
                        int const b = a + span;
                        Way& way = best[a][b];
                        way = { span == 1, 0, 0, -1 };
                        for (int m = a + 1; m < b; ++m)
                        {
                            if (!best[a][m].ok || !best[m][b].ok ||
                                orient2d(At(ring[a]), At(ring[m]), At(ring[b])) <= 0 ||
                                !fileTakes(At(ring[a]), At(ring[m]), At(ring[b])))
                                continue;
                            Score const s = Eval(ring[a], ring[m], ring[b], m == a + 1 && border[a],
                                                 b == m + 1 && border[m], a == 0 && b == k - 1 && border[k - 1], false);
                            if (s.slot != NO_CELL)
                                continue; // a place over the tolerance
                            std::int64_t const max = std::max({ s.max, best[a][m].max, best[m][b].max });
                            std::uint64_t const sum = s.sum + best[a][m].sum + best[m][b].sum;
                            if (!way.ok || max < way.max || (max == way.max && sum < way.sum))
                                way = { true, max, sum, m };
                        }
                    }
                }
                if (!best[0][k - 1].ok)
                    return false;
                fill_.clear();
                int todo[MAX_RING * 2][2] = { { 0, k - 1 } };
                for (int n = 1; n > 0;)
                {
                    int const a = todo[--n][0];
                    int const b = todo[n][1];
                    if (b - a < 2)
                        continue;
                    int const m = best[a][b].split;
                    fill_.insert(fill_.end(), { static_cast<std::uint8_t>(a), static_cast<std::uint8_t>(m),
                                                static_cast<std::uint8_t>(b) });
                    todo[n][0] = a;
                    todo[n++][1] = m;
                    todo[n][0] = m;
                    todo[n++][1] = b;
                }
                mesh_.Remove(round_, fill_);
                inner_[i].alive = 0;
                ++counts_.removed;
                for (int j = 0; j < k; ++j)
                {
                    if (ring[j] < base_)
                        continue;
                    Inner& beside = inner_[ring[j] - base_];
                    if (!beside.alive || beside.queued)
                        continue;
                    beside.queued = 1;
                    queue_.push_back(ring[j] - base_);
                }
                for (std::uint32_t const slot : round_)
                {
                    Evaluate(slot / 3u);
                    edges_.insert(edges_.end(), { slot / 3u * 3u, slot / 3u * 3u + 1, slot / 3u * 3u + 2 });
                }
                return true;
            }

            float const* At(std::uint32_t point) const { return &out_.points[point * std::size_t(3)]; }

            // The score of the triangle of three points. `fresh`: it is in the mesh now, so the places set aside
            // in it are tried again; otherwise they are passed over.
            Score Eval(std::uint32_t i0, std::uint32_t i1, std::uint32_t i2, bool b0, bool b1, bool b2, bool fresh)
            {
                bool const border[3] = { b0, b1, b2 };
                floor_.Judge(piece_, At(i0), At(i1), At(i2), border, cells_);
                counts_.scanned += cells_.size();
                Score s;
                for (JudgedCell const& c : cells_)
                {
                    if (c.where == 2 || c.exempt)
                        continue;
                    std::int64_t const steps =
                        std::min(ERROR_CAP, static_cast<std::int64_t>(c.error / ERROR_STEP + 0.5));
                    s.max = std::max(s.max, steps);
                    s.sum += static_cast<std::uint64_t>(steps * steps);
                    if (!(c.error > limit_))
                        continue;
                    if (!blocked_.empty())
                    {
                        if (fresh)
                            blocked_.erase(c.slot);
                        else if (blocked_.count(c.slot))
                            continue;
                    }
                    if (s.slot != NO_CELL && (c.error < s.worst || (c.error == s.worst && c.slot > s.slot)))
                        continue;
                    s.worst = c.error;
                    s.slot = c.slot;
                    s.row = c.row;
                    s.col = c.col;
                    s.where = c.where;
                    s.index = c.index;
                }
                return s;
            }

            void Set(std::uint32_t t, Score const& score)
            {
                score_[t] = score;
                ++version_[t];
                if (score.slot != NO_CELL)
                    heap_.push({ score.worst, t, version_[t] });
            }

            void Evaluate(std::uint32_t t, bool fresh = true)
            {
                if (score_.size() < mesh_.Triangles())
                {
                    score_.resize(mesh_.Triangles());
                    version_.resize(mesh_.Triangles(), 0);
                }
                if (!mesh_.Inside(t))
                {
                    Set(t, Score());
                    return;
                }
                Set(t, Eval(mesh_.Point(t, 0), mesh_.Point(t, 1), mesh_.Point(t, 2), mesh_.Border(t, 0),
                            mesh_.Border(t, 1), mesh_.Border(t, 2), fresh));
            }

            bool QuadOf(std::uint32_t t, int e, Quad& q) const
            {
                if (!mesh_.Inside(t) || mesh_.Border(t, e))
                    return false;
                q.u = mesh_.Neighbour(t, e);
                if (q.u == NO_TRIANGLE || !mesh_.Inside(q.u))
                    return false;
                q.a = mesh_.Point(t, e);
                q.b = mesh_.Point(t, next3(e));
                q.c = mesh_.Point(t, prev3(e));
                q.f = -1;
                for (int k = 0; k < 3; ++k)
                    if (mesh_.Neighbour(q.u, k) == t && mesh_.Point(q.u, k) == q.b)
                        q.f = k;
                if (q.f < 0)
                    return false;
                q.d = mesh_.Point(q.u, prev3(q.f));
                q.bca = mesh_.Border(t, prev3(e));
                q.bbc = mesh_.Border(t, next3(e));
                q.bad = mesh_.Border(q.u, next3(q.f));
                q.bdb = mesh_.Border(q.u, prev3(q.f));
                return true;
            }

            // the quad's other two triangles, (c, a, d) and (d, b, c), have an area
            bool Convex(Quad const& q) const
            {
                return orient2d(At(q.c), At(q.a), At(q.d)) > 0 && orient2d(At(q.d), At(q.b), At(q.c)) > 0;
            }

            // The edges on the list, and those a flip makes doubtful: flipped where the other pair of triangles is
            // nearer the floor, or as near and the circle rule clearly asks for it
            void Improve()
            {
                while (!edges_.empty())
                {
                    std::uint32_t const slot = edges_.back();
                    edges_.pop_back();
                    std::uint32_t const t = slot / 3u;
                    int const e = static_cast<int>(slot % 3u);
                    Quad q;
                    if (t >= score_.size() || !QuadOf(t, e, q))
                        continue;
                    Score const now[2] = { score_[t], score_[q.u] };
                    bool const circle = mesh_.Circle(t, e);
                    // on its floor exactly and no call from the circle rule: nothing to gain
                    if (!circle && !now[0].max && !now[1].max)
                        continue;
                    if (!Convex(q) || !fileTakes(At(q.c), At(q.a), At(q.d)) || !fileTakes(At(q.d), At(q.b), At(q.c)))
                        continue;
                    Score const then[2] = { Eval(q.c, q.a, q.d, q.bca, q.bad, false, false),
                                            Eval(q.d, q.b, q.c, q.bdb, q.bbc, false, false) };
                    int const better = nearer(then, now, 2);
                    if (better > 0 || (better == 0 && !circle) || !mesh_.Flip(t, e))
                        continue;
                    ++(better < 0 ? counts_.floorFlips : counts_.circleFlips);
                    // the flip leaves t = (c, a, d) and u = (d, b, c)
                    if (blocked_.empty())
                    {
                        Set(t, then[0]);
                        Set(q.u, then[1]);
                    }
                    else
                    {
                        Evaluate(t);
                        Evaluate(q.u);
                    }
                    edges_.insert(edges_.end(), { t * 3u, t * 3u + 1, q.u * 3u, q.u * 3u + 1 });
                }
            }

            // Two flips together: an edge of t, then an outer edge of the two triangles that makes. Taken where
            // the three triangles they leave are nearer the floor than the three they replace.
            bool Pair(std::uint32_t t)
            {
                for (int e = 0; e < 3; ++e)
                {
                    Quad q;
                    if (!QuadOf(t, e, q) || !Convex(q))
                        continue;
                    ++counts_.pairTries;
                    // after the first flip: x[0] = (c, a, d) in t and x[1] = (d, b, c) in u
                    Score const first[2] = { Eval(q.c, q.a, q.d, q.bca, q.bad, false, false),
                                             Eval(q.d, q.b, q.c, q.bdb, q.bbc, false, false) };
                    bool const takes[2] = { fileTakes(At(q.c), At(q.a), At(q.d)),
                                            fileTakes(At(q.d), At(q.b), At(q.c)) };
                    struct Outer
                    {
                        int x;              // the triangle of the two it belongs to
                        std::uint32_t from; // the edge from -> to, the triangle's third corner
                        std::uint32_t to;
                        std::uint32_t apex;
                        std::uint32_t tri; // where the edge is in the mesh now
                        int edge;
                        bool borderIn;  // the triangle's edge apex -> from
                        bool borderOut; // and to -> apex
                    };
                    Outer const outer[4] = { { 0, q.c, q.a, q.d, t, prev3(e), false, q.bad },
                                             { 0, q.a, q.d, q.c, q.u, next3(q.f), q.bca, false },
                                             { 1, q.d, q.b, q.c, q.u, prev3(q.f), false, q.bbc },
                                             { 1, q.b, q.c, q.d, t, next3(e), q.bdb, false } };
                    for (int k = 0; k < 4; ++k)
                    {
                        Outer const& o = outer[k];
                        Quad w; // w.u lies across the outer edge, w.d is its third corner
                        if (!takes[1 - o.x] || !QuadOf(o.tri, o.edge, w))
                            continue;
                        if (orient2d(At(o.apex), At(o.from), At(w.d)) <= 0 ||
                            orient2d(At(w.d), At(o.to), At(o.apex)) <= 0 ||
                            !fileTakes(At(o.apex), At(o.from), At(w.d)) || !fileTakes(At(w.d), At(o.to), At(o.apex)))
                            continue;
                        Score const before[3] = { score_[t], score_[q.u], score_[w.u] };
                        Score const after[3] = { first[1 - o.x],
                                                 Eval(o.apex, o.from, w.d, o.borderIn, w.bad, false, false),
                                                 Eval(w.d, o.to, o.apex, w.bdb, o.borderOut, false, false) };
                        if (nearer(after, before, 3) >= 0)
                            continue;
                        // the first flip leaves t's edges 0 and 1 as c -> a and a -> d, u's as d -> b and b -> c
                        mesh_.Flip(t, e);
                        mesh_.Flip(o.x ? q.u : t, k % 2);
                        ++counts_.pairs;
                        for (std::uint32_t const tri : { t, q.u, w.u })
                        {
                            Evaluate(tri);
                            edges_.insert(edges_.end(), { tri * 3u, tri * 3u + 1, tri * 3u + 2 });
                        }
                        return true;
                    }
                }
                return false;
            }

            // The worst place of t becomes a point. Where the file's arithmetic lets none go there, the place is
            // set aside and t weighed again without it.
            bool Insert(std::uint32_t t)
            {
                Score const sc = score_[t];
                float const place[3] = { floor_.CentreX(sc.row), floor_.CentreY(sc.col),
                                         static_cast<float>(floor_.Height(sc.slot)) };
                int beside = -1; // the edge of t whose triangle with the place the file would not take
                bool ok = true;
                Quad q;
                if (sc.where == 0)
                {
                    int thin = 0;
                    for (int k = 0; k < 3; ++k)
                    {
                        if (fileTakes(At(mesh_.Point(t, k)), At(mesh_.Point(t, next3(k))), place))
                            continue;
                        ++thin;
                        beside = k;
                    }
                    // one thin triangle: the edge beside the place is split instead, as if the place lay on it
                    ok = thin == 0 || (thin == 1 && QuadOf(t, beside, q) && orient2d(place, At(q.a), At(q.d)) > 0 &&
                                       orient2d(At(q.d), At(q.b), place) > 0 && fileTakes(place, At(q.a), At(q.d)) &&
                                       fileTakes(At(q.d), At(q.b), place));
                }
                else
                    ok = QuadOf(t, sc.index, q) && fileTakes(At(q.a), place, At(q.c)) &&
                         fileTakes(place, At(q.b), At(q.c)) && fileTakes(At(q.b), place, At(q.d)) &&
                         fileTakes(place, At(q.a), At(q.d));
                std::uint32_t const before = mesh_.Triangles();
                Place where = Place::Inside;
                std::string why;
                mesh_.Changed().clear();
                std::uint32_t const point = static_cast<std::uint32_t>(out_.flags.size());
                if (!ok || !mesh_.Insert(point, place[0], place[1], t, where, why))
                {
                    blocked_.insert(sc.slot);
                    Evaluate(t, false);
                    return false;
                }
                out_.points.insert(out_.points.end(), { place[0], place[1], place[2] });
                out_.flags.push_back(0);
                inner_.push_back({ mesh_.Vertices() - 1, 1, 0 });
                // the three triangles of a place inside t keep t's edges as their edge 0: t, then the two new ones
                if (where == Place::Inside && beside >= 0)
                    mesh_.Flip(beside == 0 ? t : before + static_cast<std::uint32_t>(beside) - 1u, 0);
                ++(where == Place::Inside ? counts_.inside : counts_.onEdge);
                counts_.besideEdge += where == Place::Inside && beside >= 0 ? 1 : 0;
                changed_.assign(mesh_.Changed().begin(), mesh_.Changed().end());
                std::sort(changed_.begin(), changed_.end());
                changed_.erase(std::unique(changed_.begin(), changed_.end()), changed_.end());
                for (std::uint32_t const tri : changed_)
                {
                    Evaluate(tri);
                    edges_.insert(edges_.end(), { tri * 3u, tri * 3u + 1, tri * 3u + 2 });
                }
                return true;
            }

            Stage& out_;
            FloorIndex const& floor_;
            PieceMesh& mesh_;
            FitCounts& counts_;
            double limit_;
            bool pairs_;
            std::uint32_t piece_ = 0;
            std::vector<Score> score_;           // per triangle of the mesh
            std::vector<std::uint32_t> version_; // per triangle: a heap entry of an older one is void
            std::priority_queue<Worst> heap_;    // the triangles with a place over the tolerance
            std::vector<std::uint32_t> edges_;   // triangle * 3 + edge: to be looked at
            std::vector<std::uint32_t> changed_;
            std::vector<JudgedCell> cells_;
            std::set<std::uint32_t> blocked_; // cells over the tolerance where no point can go as the mesh is
            std::uint32_t base_ = 0;          // the stage's points before the piece's inner ones
            std::vector<Inner> inner_;        // the piece's inner points, in the stage's order from base_
            std::vector<std::uint32_t> queue_;
            std::vector<std::uint32_t> round_;
            std::vector<std::uint8_t> fill_;
        };
    }

    bool triangulate(Stage const& points, FloorHeights const* floor, TrianglesParams const& params,
                     TrianglesResult& result, std::string& error)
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
        double tolerance = 0.0;
        FloorIndex index;
        if (floor)
        {
            double const before = MeshStage::param(points, "heightTolerance", 0.0);
            tolerance = params.heightTolerance > 0.0 ? params.heightTolerance : before;
            if (!(tolerance > 0.0))
            {
                error = "no height tolerance: the points stage names none and none is given";
                return false;
            }
            if (tolerance < before - 1e-9)
            {
                error = "the height tolerance " + std::to_string(tolerance) +
                        " yd is smaller than the points stage's " + std::to_string(before) +
                        ": its borders cannot meet it";
                return false;
            }
            if (!index.Build(*floor, points, error))
                return false;
        }
        PieceMesh mesh;
        Fit fit(out, index, mesh, params, tolerance, rep.fit);
        for (std::uint32_t p = 0; p < points.pieces.size(); ++p)
        {
            if (!mesh.Build(out, p, error))
                return false;
            if (floor)
                fit.Piece(p);
            std::size_t const first = out.tris.size();
            mesh.Emit(out.tris);
            if (floor)
                fit.Compact(first);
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
        if (floor)
        {
            bool named = false;
            for (auto& [name, value] : out.params)
            {
                if (name != "heightTolerance")
                    continue;
                value = tolerance;
                named = true;
            }
            if (!named)
                out.params.push_back({ "heightTolerance", tolerance });
            out.params.push_back({ "lookAhead", params.lookAhead > 1 ? 2.0 : 1.0 });
        }
        result.check = checkCover(points, out);
        for (char const* const name : { "edges", "links" })
            if (std::string const* text = MeshStage::field(points, name))
                out.fields.push_back({ name, *text });
        out.fields.push_back({ "report", rep.Json() });
        out.fields.push_back({ "check", result.check.Json() });
        if (floor)
        {
            result.floor = checkFloor(out, *floor, tolerance);
            out.fields.push_back({ "floor", result.floor.Json() });
        }
        return true;
    }

    bool triangulate(Stage const& points, TrianglesResult& result, std::string& error)
    {
        return triangulate(points, nullptr, TrianglesParams(), result, error);
    }

    bool runStage(std::string const& set, int map, std::vector<std::pair<int, int>> const& tiles,
                  TrianglesParams const& params, double (*peakMegabytes)())
    {
        using Clock = std::chrono::steady_clock;
        auto const since = [](Clock::time_point t)
        { return std::chrono::duration<double>(Clock::now() - t).count(); };
        auto const text = [](double v)
        {
            char buffer[32];
            std::snprintf(buffer, sizeof(buffer), "%.3f", v);
            return std::string(buffer);
        };
        std::string const in = set + "/points";
        std::string const heights = set + "/borders";
        std::string const outDir = set + "/triangles";
        bool ok = true;
        for (auto const& [tileX, tileY] : tiles)
        {
            auto const start = Clock::now();
            std::string const name = MeshStage::fileName(map, tileX, tileY);
            Stage points;
            FloorHeights floor;
            std::string error;
            bool read = MeshStage::readFile(in + "/" + name, points, error) &&
                        MeshStage::readFloorFile(heights + "/" + MeshStage::floorFileName(map, tileX, tileY), floor,
                                                 error);
            if (read && points.stage != "points")
            {
                error = in + "/" + name + " is a " + points.stage + " stage, not a points stage";
                read = false;
            }
            double const readSeconds = since(start);
            auto const fitStart = Clock::now();
            TrianglesResult result;
            if (!read || !triangulate(points, &floor, params, result, error))
            {
                std::printf("triangles %s: REFUSED %s\n", name.c_str(), error.c_str());
                ok = false;
                continue;
            }
            double const fitSeconds = since(fitStart);
            double const peak = peakMegabytes ? peakMegabytes() : 0.0;
            result.stage.fields.push_back({ "run", "{\"seconds\":{\"read\":" + text(readSeconds) + ",\"fit\":" +
                                                       text(fitSeconds) + "},\"peakMB\":" + text(peak) + "}" });

            std::error_code made;
            std::filesystem::create_directories(outDir, made);
            if (!MeshStage::writeFile(outDir + "/" + name, result.stage, error))
            {
                std::printf("triangles %s: FAILED writing: %s\n", name.c_str(), error.c_str());
                ok = false;
                continue;
            }

            TrianglesReport const& r = result.report;
            FloorCheck const& f = result.floor;
            bool const good = result.check.Ok() && f.Ok();
            std::printf("triangles %s: %llu points and %llu inner points, %llu triangles, %.1f s (read %.1f, fit "
                        "%.1f), peak %.0f MB; height tolerance %.2f yd, error p99 %.3f max %.3f yd over %llu judged "
                        "places; exempt %llu (%llu over the tolerance, max %.3f yd); near a bad border %llu; check "
                        "%s%s%s\n",
                        name.c_str(), static_cast<unsigned long long>(r.points),
                        static_cast<unsigned long long>(r.innerPoints), static_cast<unsigned long long>(r.triangles),
                        since(start), readSeconds, fitSeconds, peak, f.tolerance, f.error.Quantile(0.99), f.error.max,
                        static_cast<unsigned long long>(f.judged), static_cast<unsigned long long>(f.exempt),
                        static_cast<unsigned long long>(f.exemptOver), f.exemptMax,
                        static_cast<unsigned long long>(f.nearBadBorder), good ? "ok" : "FAULT ",
                        result.check.Ok() ? "" : result.check.first.c_str(), f.Ok() ? "" : f.first.c_str());
            ok = good && ok;
        }
        return ok;
    }
}
