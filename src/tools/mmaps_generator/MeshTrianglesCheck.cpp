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
//
// The floor check (checkFloor) follows it: every triangle's own cells from the heights file, each centre placed by
// exact turns and weighed by the rule's own arithmetic (surfaceAt, fileTakes), counted once. It walks the cells and
// finds a piece's rows in its own way and knows nothing of the fit's scores, heap or flips.

#include "MeshTriangles.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace MMAP::MeshTriangles
{
    using MeshStage::FloorHeights;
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
    // The floor check

    namespace
    {
        constexpr std::uint32_t NONE = 0xffffffffu;
        constexpr double THIN = 1e-4; // yd2: beyond this the file's arithmetic takes every triangle (the rule's bound)
        constexpr int BUCKET = 8;     // cells: the grid the border segments are found in

        std::string number(double v)
        {
            char text[40];
            std::snprintf(text, sizeof(text), "%.6g", v);
            return text;
        }

        struct Segment // a loop segment of a piece, from its lower point index
        {
            std::uint32_t piece;
            std::uint32_t lo;
            std::uint32_t hi;

            bool operator<(Segment const& o) const
            {
                return piece != o.piece ? piece < o.piece : lo != o.lo ? lo < o.lo : hi < o.hi;
            }
        };

        struct Near // a segment in a bucket of its piece
        {
            std::uint64_t key;
            std::uint32_t a;
            std::uint32_t b;

            bool operator<(Near const& o) const { return key != o.key ? key < o.key : a != o.a ? a < o.a : b < o.b; }
            bool operator==(Near const& o) const { return key == o.key && a == o.a && b == o.b; }
        };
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

    FloorCheck checkFloor(Stage const& tri, FloorHeights const& fl, double tolerance)
    {
        FloorCheck c;
        c.tolerance = tolerance;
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
        std::size_t const n = tri.flags.size();
        std::size_t const pieces = tri.pieces.size();
        std::size_t const runs = fl.runRow.size();
        if (fl.pieceRuns.size() != pieces + 1 || fl.runCol.size() != runs || fl.runLen.size() != runs ||
            fl.pieceRuns[pieces] != runs || !(fl.cellSize > 0.0) || !(fl.cellHeight > 0.0) ||
            std::fabs(MeshStage::param(tri, "cell", fl.cellSize) - fl.cellSize) > 1e-9)
        {
            fault(c.structure, "the heights file is not this stage's (pieces or cell size)");
            return c;
        }
        std::vector<std::uint32_t> firstCell(runs + 1, 0);
        for (std::size_t r = 0; r < runs; ++r)
            firstCell[r + 1] = firstCell[r] + fl.runLen[r];
        if (firstCell[runs] != fl.heights.size())
        {
            fault(c.structure, "the heights file's runs do not hold its heights");
            return c;
        }
        double const cell = fl.cellSize;
        auto centre = [cell](std::int64_t origin, std::int64_t k)
        {
            return static_cast<float>((static_cast<double>(origin + k) + 0.5) * cell);
        };
        auto height = [&fl](std::uint32_t slot)
        {
            return static_cast<double>(fl.z0 + fl.heights[slot]) * fl.cellHeight;
        };
        auto areaOf = [&tri](std::uint32_t piece) { return std::min<std::uint32_t>(tri.pieces[piece].area, 16); };

        // the loops: which points lie on one, and every segment by piece
        std::vector<std::uint8_t> onLoop(n, 0);
        std::vector<Segment> segments;
        for (std::size_t p = 0; p < pieces; ++p)
        {
            for (auto const& loop : tri.pieces[p].loops)
            {
                c.byArea[areaOf(static_cast<std::uint32_t>(p))].loopPoints += loop.size();
                for (std::size_t k = 0; k < loop.size(); ++k)
                {
                    std::uint32_t const i = loop[k];
                    std::uint32_t const j = loop[(k + 1) % loop.size()];
                    if (i >= n || j >= n)
                    {
                        fault(c.structure, "piece " + std::to_string(p) + ": a loop names a point the stage has not");
                        return c;
                    }
                    onLoop[i] = 1;
                    segments.push_back({ static_cast<std::uint32_t>(p), std::min(i, j), std::max(i, j) });
                }
            }
        }
        std::sort(segments.begin(), segments.end());
        auto isBorder = [&segments](std::uint32_t piece, std::uint32_t i, std::uint32_t j)
        {
            Segment const wanted = { piece, std::min(i, j), std::max(i, j) };
            return std::binary_search(segments.begin(), segments.end(), wanted);
        };
        // the piece's cell at a row and column
        auto cellOf = [&](std::uint32_t piece, std::int64_t row, std::int64_t col)
        {
            if (row < 0 || row > 65535)
                return NONE;
            auto const begin = fl.runRow.begin() + fl.pieceRuns[piece];
            auto const end = fl.runRow.begin() + fl.pieceRuns[piece + 1];
            for (auto it = std::lower_bound(begin, end, static_cast<std::uint16_t>(row)); it != end && *it == row; ++it)
            {
                std::size_t const r = static_cast<std::size_t>(it - fl.runRow.begin());
                if (col >= fl.runCol[r] && col < static_cast<std::int64_t>(fl.runCol[r]) + fl.runLen[r])
                    return firstCell[r] + static_cast<std::uint32_t>(col - fl.runCol[r]);
            }
            return NONE;
        };

        std::vector<std::uint8_t> seen(fl.heights.size(), 0);
        std::vector<std::uint32_t> pointPiece(n, NONE); // an inner point's piece
        for (std::size_t k = 0; k < tri.triPiece.size(); ++k)
        {
            std::uint32_t const p = tri.triPiece[k];
            std::uint32_t const idx[3] = { tri.tris[k * 3], tri.tris[k * 3 + 1], tri.tris[k * 3 + 2] };
            if (p >= pieces || idx[0] >= n || idx[1] >= n || idx[2] >= n)
            {
                fault(c.structure, "triangle " + std::to_string(k) + " names a piece or a point the stage has not");
                continue;
            }
            FloorArea& area = c.byArea[areaOf(p)];
            ++area.triangles;
            float const* const q[3] = { &tri.points[idx[0] * 3ull], &tri.points[idx[1] * 3ull],
                                        &tri.points[idx[2] * 3ull] };
            bool border[3];
            for (int e = 0; e < 3; ++e)
            {
                border[e] = isBorder(p, idx[e], idx[(e + 1) % 3]);
                if (!onLoop[idx[e]] && pointPiece[idx[e]] == NONE)
                    pointPiece[idx[e]] = p;
            }
            double const minX = std::min({ q[0][0], q[1][0], q[2][0] });
            double const maxX = std::max({ q[0][0], q[1][0], q[2][0] });
            std::int64_t const rowLo =
                std::max<std::int64_t>(0, static_cast<std::int64_t>(std::floor(minX / cell)) - fl.x0 - 1);
            std::int64_t const rowHi =
                std::min<std::int64_t>(65535, static_cast<std::int64_t>(std::floor(maxX / cell)) - fl.x0 + 1);
            auto const rowsBegin = fl.runRow.begin() + fl.pieceRuns[p];
            auto const rowsEnd = fl.runRow.begin() + fl.pieceRuns[p + 1];
            for (std::int64_t row = rowLo; row <= rowHi; ++row)
            {
                float place[2] = { centre(fl.x0, row), 0.0f };
                double const x = place[0];
                if (x < minX || x > maxX)
                    continue;
                // where the row's line enters and leaves the triangle
                double lo = 1e300;
                double hi = -1e300;
                for (int e = 0; e < 3; ++e)
                {
                    double const ex0 = q[e][0];
                    double const ex1 = q[(e + 1) % 3][0];
                    double const ey0 = q[e][1];
                    double const ey1 = q[(e + 1) % 3][1];
                    if ((ex0 < x && ex1 < x) || (ex0 > x && ex1 > x))
                        continue;
                    if (ex0 == ex1)
                    {
                        lo = std::min({ lo, ey0, ey1 });
                        hi = std::max({ hi, ey0, ey1 });
                        continue;
                    }
                    double const y = (ey0 * (ex1 - x) + ey1 * (x - ex0)) / (ex1 - ex0);
                    lo = std::min(lo, y);
                    hi = std::max(hi, y);
                }
                if (lo > hi)
                    continue;
                std::int64_t const colLo = static_cast<std::int64_t>(std::floor(lo / cell)) - fl.y0 - 1;
                std::int64_t const colHi = static_cast<std::int64_t>(std::floor(hi / cell)) - fl.y0 + 1;
                std::size_t run = static_cast<std::size_t>(
                    std::lower_bound(rowsBegin, rowsEnd, static_cast<std::uint16_t>(row)) - fl.runRow.begin());
                std::size_t const runEnd = fl.pieceRuns[p + 1];
                for (std::int64_t col = colLo; col <= colHi; ++col)
                {
                    place[1] = centre(fl.y0, col);
                    int zeros = 0;
                    int edge = -1; // an edge the centre lies on
                    int off = -1;  // an edge it does not lie on
                    bool outside = false;
                    for (int e = 0; e < 3 && !outside; ++e)
                    {
                        int const turn = orient2d(q[e], q[(e + 1) % 3], place);
                        outside = turn < 0;
                        if (turn == 0)
                        {
                            ++zeros;
                            edge = e;
                        }
                        else
                            off = e;
                    }
                    if (outside)
                        continue;
                    while (run < runEnd && fl.runRow[run] == row &&
                           static_cast<std::int64_t>(fl.runCol[run]) + fl.runLen[run] <= col)
                        ++run;
                    if (run >= runEnd || fl.runRow[run] != row || fl.runCol[run] > col)
                    {
                        // no cell of the piece; on an edge between two triangles it is counted from the edge's
                        // lower point, on a border and at a corner not at all
                        if (zeros == 0 || (zeros == 1 && !border[edge] && idx[edge] < idx[(edge + 1) % 3]))
                        {
                            ++c.gained;
                            ++area.gained;
                        }
                        continue;
                    }
                    std::uint32_t const slot = firstCell[run] + static_cast<std::uint32_t>(col - fl.runCol[run]);
                    if (seen[slot])
                        continue;
                    seen[slot] = 1;
                    double const error = std::fabs(surfaceAt(q[0], q[1], q[2], place) - height(slot));
                    bool exempt = false;
                    if (zeros >= 2) // at the corner that the edge it does not lie on does not touch
                        exempt = onLoop[idx[(off + 2) % 3]] != 0;
                    else if (zeros == 1)
                        exempt = border[edge];
                    else
                    {
                        for (int e = 0; e < 3 && !exempt; ++e)
                        {
                            if (!border[e])
                                continue;
                            float const* const from = q[e];
                            float const* const to = q[(e + 1) % 3];
                            double const y = place[1];
                            double const twice = (from[0] - x) * (to[1] - y) - (to[0] - x) * (from[1] - y);
                            exempt = twice < THIN && !fileTakes(from, to, place);
                        }
                        c.exemptThin += exempt ? 1 : 0;
                    }
                    if (exempt)
                    {
                        ++c.exempt;
                        ++area.exempt;
                        c.exemptOver += error > tolerance ? 1 : 0;
                        c.exemptMax = std::max(c.exemptMax, error);
                        area.exemptMax = std::max(area.exemptMax, error);
                        continue;
                    }
                    ++c.judged;
                    ++area.judged;
                    c.error.Add(error);
                    area.max = std::max(area.max, error);
                    if (error > tolerance)
                    {
                        char text[160];
                        std::snprintf(text, sizeof(text), ": the floor at (%.3f, %.3f) is %.3f yd from its triangle",
                                      static_cast<double>(place[0]), static_cast<double>(place[1]), error);
                        fault(c.over, "piece " + std::to_string(p) + text);
                        ++area.over;
                        for (std::uint32_t const i : idx)
                            blame(i);
                    }
                }
            }
        }

        // cells of a piece under none of its triangles
        std::vector<std::uint8_t> hasInner(pieces, 0);
        for (std::size_t p = 0; p < pieces; ++p)
        {
            std::uint64_t bare = 0;
            for (std::uint32_t slot = firstCell[fl.pieceRuns[p]]; slot < firstCell[fl.pieceRuns[p + 1]]; ++slot)
                bare += seen[slot] ? 0 : 1;
            c.uncovered += bare;
            c.byArea[areaOf(static_cast<std::uint32_t>(p))].uncovered += bare;
        }

        // the inner points: each at the centre of a cell of its piece, with the cell's height
        for (std::size_t i = 0; i < n; ++i)
        {
            if (onLoop[i])
                continue;
            ++c.innerPoints;
            std::uint32_t const p = pointPiece[i];
            if (p == NONE)
                continue; // in no triangle: the cover check's fault
            ++c.byArea[areaOf(p)].innerPoints;
            hasInner[p] = 1;
            float const* const at = &tri.points[i * 3];
            std::int64_t const row = static_cast<std::int64_t>(std::floor(at[0] / cell)) - fl.x0;
            std::int64_t const col = static_cast<std::int64_t>(std::floor(at[1] / cell)) - fl.y0;
            std::uint32_t const slot = cellOf(p, row, col);
            if (slot != NONE && centre(fl.x0, row) == at[0] && centre(fl.y0, col) == at[1] &&
                static_cast<float>(height(slot)) == at[2])
                continue;
            fault(c.misplaced, "piece " + std::to_string(p) + ": the inner point at " +
                                   placeOf(tri, static_cast<std::uint32_t>(i)) +
                                   " is not the centre of a cell of the piece with its height");
            blame(static_cast<std::uint32_t>(i));
        }

        // the inner points beside a border that is itself off the floor: the segments of the pieces that hold
        // inner points by bucket, each segment in every bucket a part of it reaches
        auto bucket = [&](float v, std::int64_t origin)
        {
            double const k = (v / cell - static_cast<double>(origin) + 64.0) / BUCKET;
            return static_cast<std::uint64_t>(std::min(std::max(k, 0.0), 1048575.0));
        };
        std::vector<Near> near;
        for (std::size_t s = 0; s < segments.size(); ++s)
        {
            Segment const& g = segments[s];
            if (!hasInner[g.piece] || (s > 0 && !(segments[s - 1] < g)))
                continue;
            float const* const a = &tri.points[g.lo * 3ull];
            float const* const b = &tri.points[g.hi * 3ull];
            double const dx = static_cast<double>(b[0]) - a[0];
            double const dy = static_cast<double>(b[1]) - a[1];
            double const length = std::sqrt(dx * dx + dy * dy);
            int const steps = std::max(1, static_cast<int>(std::ceil(length / (cell * BUCKET / 2))));
            for (int k = 0; k < steps; ++k)
            {
                float const x0 = static_cast<float>(a[0] + dx * k / steps);
                float const y0 = static_cast<float>(a[1] + dy * k / steps);
                float const x1 = static_cast<float>(a[0] + dx * (k + 1) / steps);
                float const y1 = static_cast<float>(a[1] + dy * (k + 1) / steps);
                std::uint64_t const piece = static_cast<std::uint64_t>(g.piece) << 40;
                for (std::uint64_t bx = bucket(std::min(x0, x1), fl.x0); bx <= bucket(std::max(x0, x1), fl.x0); ++bx)
                    for (std::uint64_t by = bucket(std::min(y0, y1), fl.y0); by <= bucket(std::max(y0, y1), fl.y0);
                         ++by)
                        near.push_back({ piece | (bx << 20) | by, g.lo, g.hi });
            }
        }
        std::sort(near.begin(), near.end());
        near.erase(std::unique(near.begin(), near.end()), near.end());
        float const reach = static_cast<float>(cell * 1.001);
        for (std::size_t i = 0; i < n; ++i)
        {
            std::uint32_t const p = onLoop[i] ? NONE : pointPiece[i];
            if (p == NONE)
                continue;
            float const* const at = &tri.points[i * 3];
            bool bad = false;
            for (std::uint64_t bx = bucket(at[0] - reach, fl.x0); !bad && bx <= bucket(at[0] + reach, fl.x0); ++bx)
            {
                for (std::uint64_t by = bucket(at[1] - reach, fl.y0); !bad && by <= bucket(at[1] + reach, fl.y0); ++by)
                {
                    std::uint64_t const key = (static_cast<std::uint64_t>(p) << 40) | (bx << 20) | by;
                    for (auto it = std::lower_bound(near.begin(), near.end(), Near{ key, 0, 0 });
                         !bad && it != near.end() && it->key == key; ++it)
                    {
                        float const* const a = &tri.points[it->a * 3ull];
                        float const* const b = &tri.points[it->b * 3ull];
                        double const dx = static_cast<double>(b[0]) - a[0];
                        double const dy = static_cast<double>(b[1]) - a[1];
                        double const px = static_cast<double>(at[0]) - a[0];
                        double const py = static_cast<double>(at[1]) - a[1];
                        double const along = std::min(1.0, std::max(0.0, (px * dx + py * dy) / (dx * dx + dy * dy)));
                        double const ox = px - along * dx;
                        double const oy = py - along * dy;
                        if (ox * ox + oy * oy > cell * cell)
                            continue;
                        bad = std::fabs(a[2] + along * (static_cast<double>(b[2]) - a[2]) - at[2]) > tolerance;
                    }
                }
            }
            c.nearBadBorder += bad ? 1 : 0;
        }
        return c;
    }
}
