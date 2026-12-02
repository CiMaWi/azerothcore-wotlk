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

// The triangles stage's cover check (MeshTriangles.h, checkCover): worked out from the points stage and the
// triangles stage alone. It shares nothing with the triangulation but the exact turn (orient2d).
//
// Why edges are enough: every triangle is wound counter-clockwise with an area, so it counts +1 over its own floor.
// Where the directed edges of a piece's triangles cancel in opposite pairs, the count does not change across an
// edge; where one is left over, it changes by one. So if what is left over is exactly the loops' segments, each
// once and in the loop's direction (the piece on its left), the count is 1 all over the piece and 0 everywhere
// else: the triangles cover the piece once, none lies beyond a border and none crosses one. The areas are summed
// besides, as the step's exit words it.

#include "MeshTriangles.h"
#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace MMAP::MeshTriangles
{
    using MeshStage::Stage;

    namespace
    {
        struct Edge
        {
            std::uint32_t piece;
            std::uint32_t lo;   // the lower point index
            std::uint32_t hi;
            std::uint32_t kind; // 0 a triangle's edge lo -> hi, 1 hi -> lo, 2 a loop's segment lo -> hi, 3 hi -> lo
        };

        std::string placeOf(Stage const& st, std::uint32_t i)
        {
            char text[80];
            std::snprintf(text, sizeof(text), "(%.3f, %.3f)", static_cast<double>(st.points[i * 3ull]),
                          static_cast<double>(st.points[i * 3ull + 1]));
            return text;
        }
    }

    TrianglesCheck checkCover(Stage const& points, Stage const& tri)
    {
        TrianglesCheck c;
        auto fault = [&c](std::uint64_t& counter, std::string const& what)
        {
            ++counter;
            if (c.first.empty())
                c.first = what;
        };
        auto blame = [&c](std::uint32_t i)
        {
            if (c.blame.size() < 100000)
                c.blame.push_back(i);
        };
        std::size_t const nOld = points.flags.size();
        std::size_t const n = tri.flags.size();
        std::size_t const pieces = points.pieces.size();

        // the points stage's points, pieces and loops as they were; new points carry no flag
        bool const kept = n >= nOld && tri.points.size() == n * 3 && points.points.size() == nOld * 3 &&
                          (nOld == 0 ||
                           (std::memcmp(points.points.data(), tri.points.data(), nOld * 3 * sizeof(float)) == 0 &&
                            std::memcmp(points.flags.data(), tri.flags.data(), nOld) == 0));
        if (!kept)
            fault(c.structure, "the points stage's points are not the stage's first points, as they were");
        for (std::size_t k = nOld; k < n; ++k)
            if (tri.flags[k])
                fault(c.structure, "the new point " + std::to_string(k) + " carries a flag");
        if (tri.pieces.size() != pieces)
            fault(c.structure, "the stage has " + std::to_string(tri.pieces.size()) + " pieces, the points stage " +
                                   std::to_string(pieces));
        else
            for (std::size_t p = 0; p < pieces; ++p)
                if (tri.pieces[p].area != points.pieces[p].area || tri.pieces[p].loops != points.pieces[p].loops)
                    fault(c.structure, "piece " + std::to_string(p) + " is not the points stage's");
        c.innerPoints = n > nOld ? n - nOld : 0;
        if (tri.points.size() != n * 3 || tri.tris.size() % 3 || tri.triPiece.size() != tri.tris.size() / 3)
        {
            fault(c.triangleFaults, "the stage's tables do not fit each other");
            return c;
        }
        c.triangles = tri.triPiece.size();

        auto X = [&tri](std::uint32_t i) { return static_cast<double>(tri.points[i * 3ull]); };
        auto Y = [&tri](std::uint32_t i) { return static_cast<double>(tri.points[i * 3ull + 1]); };
        std::vector<std::uint8_t> used(n, 0);
        std::vector<Edge> edges;
        edges.reserve(tri.tris.size() + n);
        std::vector<double> triArea(pieces, 0.0);
        std::vector<double> triAbs(pieces, 0.0);
        std::vector<double> loopArea(pieces, 0.0);
        std::vector<double> loopAbs(pieces, 0.0);
        auto addEdge = [&edges](std::uint32_t piece, std::uint32_t from, std::uint32_t to, std::uint32_t loop)
        {
            edges.push_back({ piece, std::min(from, to), std::max(from, to), loop * 2u + (from < to ? 0u : 1u) });
        };

        // every triangle: its points, its piece, its winding (exactly, and as the stage file judges it)
        for (std::size_t k = 0; k < tri.triPiece.size(); ++k)
        {
            std::uint32_t const a = tri.tris[k * 3];
            std::uint32_t const b = tri.tris[k * 3 + 1];
            std::uint32_t const d = tri.tris[k * 3 + 2];
            std::uint32_t const p = tri.triPiece[k];
            if (a >= n || b >= n || d >= n || p >= pieces || a == b || b == d || a == d)
            {
                fault(c.triangleFaults, "triangle " + std::to_string(k) +
                                            " names a point or a piece that is none, or a point twice");
                continue;
            }
            used[a] = used[b] = used[d] = 1;
            if (orient2d(&tri.points[a * 3ull], &tri.points[b * 3ull], &tri.points[d * 3ull]) <= 0 ||
                storedArea2(tri.points, a, b, d) <= 0.0)
            {
                fault(c.triangleFaults, "triangle " + std::to_string(k) + " of piece " + std::to_string(p) + " at " +
                                            placeOf(tri, a) + " has no area or is wound clockwise");
                blame(a);
                blame(b);
                blame(d);
            }
            addEdge(p, a, b, 0);
            addEdge(p, b, d, 0);
            addEdge(p, d, a, 0);
            double const area = (X(b) - X(a)) * (Y(d) - Y(a)) - (Y(b) - Y(a)) * (X(d) - X(a));
            triArea[p] += area;
            triAbs[p] += std::fabs(area);
        }

        // every loop segment of the points stage
        for (std::size_t p = 0; p < pieces; ++p)
        {
            bool origin = false;
            double ox = 0.0;
            double oy = 0.0;
            for (auto const& loop : points.pieces[p].loops)
            {
                for (std::size_t k = 0; k < loop.size(); ++k)
                {
                    std::uint32_t const i = loop[k];
                    std::uint32_t const j = loop[(k + 1) % loop.size()];
                    if (i >= n || j >= n || i == j)
                    {
                        fault(c.structure, "piece " + std::to_string(p) + " has a loop that is none");
                        continue;
                    }
                    if (!origin)
                    {
                        origin = true;
                        ox = X(i);
                        oy = Y(i);
                    }
                    used[i] = 1;
                    ++c.segments;
                    addEdge(static_cast<std::uint32_t>(p), i, j, 1);
                    double const left = (X(i) - ox) * (Y(j) - oy);
                    double const right = (X(j) - ox) * (Y(i) - oy);
                    loopArea[p] += left - right;
                    loopAbs[p] += std::fabs(left) + std::fabs(right);
                }
            }
        }

        std::sort(edges.begin(), edges.end(),
                  [](Edge const& x, Edge const& y)
                  {
                      if (x.piece != y.piece)
                          return x.piece < y.piece;
                      if (x.lo != y.lo)
                          return x.lo < y.lo;
                      return x.hi < y.hi;
                  });
        for (std::size_t first = 0; first < edges.size();)
        {
            std::size_t last = first;
            int count[4] = { 0, 0, 0, 0 };
            while (last < edges.size() && edges[last].piece == edges[first].piece &&
                   edges[last].lo == edges[first].lo && edges[last].hi == edges[first].hi)
                ++count[edges[last++].kind];
            Edge const& e = edges[first];
            std::string const name = "piece " + std::to_string(e.piece) + ", " + placeOf(tri, e.lo) + " - " +
                                     placeOf(tri, e.hi) + " (points " + std::to_string(e.lo) + ", " +
                                     std::to_string(e.hi) + "): ";
            bool bad = true;
            if (count[0] > 1 || count[1] > 1)
                fault(c.overlaps, name + "two triangles run along this edge in one direction");
            else if (count[0] - count[1] != count[2] - count[3])
                fault(c.cover, name + (count[2] + count[3] ? "this border segment is not left over once, on its " +
                                                                 std::string("piece's side")
                                                           : "this edge has a triangle on one side only"));
            else if (count[2] + count[3] > 0 && count[0] + count[1] == 0)
                fault(c.missingSegments, name + "this border segment is no triangle's edge");
            else
                bad = false;
            if (bad)
            {
                blame(e.lo);
                blame(e.hi);
            }
            first = last;
        }

        // the areas: both sums in doubles on places relative to the piece, within what their rounding can be
        for (std::size_t p = 0; p < pieces; ++p)
        {
            double const tolerance = 1e-9 * (triAbs[p] + std::fabs(loopArea[p])) + 1e-14 * loopAbs[p];
            if (std::fabs(triArea[p] - loopArea[p]) > tolerance)
                fault(c.areaFaults, "piece " + std::to_string(p) + ": its triangles' areas sum to " +
                                        std::to_string(triArea[p] / 2) + " yd2, its loops enclose " +
                                        std::to_string(loopArea[p] / 2));
        }
        for (std::size_t k = 0; k < n; ++k)
        {
            if (!used[k])
            {
                fault(c.unusedPoints, "point " + std::to_string(k) + " is used by no loop and no triangle");
                blame(static_cast<std::uint32_t>(k));
            }
        }
        std::vector<std::uint8_t> bytes;
        std::string refusal;
        if (!MeshStage::serialize(tri, bytes, refusal))
            fault(c.writer, "the writer refuses the stage: " + refusal);
        return c;
    }

    // ---------------------------------------------------------------------------------------------------------
    // The floor check's report (the fit's check against the faces is MeshFaceHeights::checkFaces)

    namespace
    {
        std::string number(double v)
        {
            char text[40];
            std::snprintf(text, sizeof(text), "%.6g", v);
            return text;
        }
    } // namespace

    void Histogram::Add(double v)
    {
        std::size_t const k = std::min<std::size_t>(static_cast<std::size_t>(std::max(0.0, v) / bin), 999);
        if (counts.size() <= k)
            counts.resize(k + 1, 0);
        ++counts[k];
        ++n;
        max = std::max(max, v);
    }

    double Histogram::Quantile(double q) const
    {
        if (!n)
            return 0.0;
        std::uint64_t const want = static_cast<std::uint64_t>(std::ceil(q * static_cast<double>(n)));
        std::uint64_t sum = 0;
        for (std::size_t k = 0; k < counts.size(); ++k)
        {
            sum += counts[k];
            if (sum >= want)
                return std::min(max, static_cast<double>(k + 1) * bin);
        }
        return max;
    }

    std::string Histogram::Json() const
    {
        auto const num = [](double v)
        {
            char buf[32];
            auto const [end, ec] = std::to_chars(buf, buf + sizeof(buf), v, std::chars_format::general, 6);
            return ec == std::errc() ? std::string(buf, end) : std::string("0");
        };
        std::string out = "{\"bin\":" + num(bin) + ",\"n\":" + std::to_string(n) + ",\"p99\":" + num(Quantile(0.99)) +
                          ",\"max\":" + num(max) + ",\"counts\":[";
        for (std::size_t k = 0; k < counts.size(); ++k)
            out += (k ? "," : "") + std::to_string(counts[k]);
        return out + "]}";
    }

    std::string FloorCheck::Json() const
    {
        std::string out = std::string("{\"ok\":") + (Ok() ? "true" : "false") + ",\"tolerance\":" + number(tolerance);
        std::pair<char const*, std::uint64_t> const counts[] = {
            { "structure", structure },   { "misplaced", misplaced },   { "over", over },
            { "judged", judged },         { "exempt", exempt },         { "exemptOver", exemptOver },
            { "exemptThin", exemptThin }, { "uncovered", uncovered },   { "gained", gained },
            { "innerPoints", innerPoints }, { "nearBadBorder", nearBadBorder }
        };
        for (auto const& [name, value] : counts)
            out += std::string(",\"") + name + "\":" + std::to_string(value);
        out += ",\"exemptMax\":" + number(exemptMax) + ",\"error\":" + error.Json() + ",\"byArea\":{";
        bool any = false;
        for (int a = 0; a < 17; ++a)
        {
            FloorArea const& f = byArea[a];
            if (!f.loopPoints && !f.triangles)
                continue;
            out += std::string(any ? "," : "") + "\"" + std::to_string(a) + "\":{\"loopPoints\":" +
                   std::to_string(f.loopPoints) + ",\"innerPoints\":" + std::to_string(f.innerPoints) +
                   ",\"triangles\":" + std::to_string(f.triangles) + ",\"judged\":" + std::to_string(f.judged) +
                   ",\"over\":" + std::to_string(f.over) + ",\"exempt\":" + std::to_string(f.exempt) +
                   ",\"uncovered\":" + std::to_string(f.uncovered) + ",\"gained\":" + std::to_string(f.gained) +
                   ",\"max\":" + number(f.max) + ",\"exemptMax\":" + number(f.exemptMax) + "}";
            any = true;
        }
        out += "}";
        if (!first.empty())
        {
            out += ",\"first\":\"";
            for (char const ch : first)
            {
                if (ch == '"' || ch == '\\')
                    out += '\\';
                out += static_cast<unsigned char>(ch) < 0x20 ? ' ' : ch;
            }
            out += "\"";
        }
        return out + "}";
    }
}
