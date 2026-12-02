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

// The polygons stage's check (MeshPolygons.h, checkPolygons and checkPolygonFloor): worked out from the triangles
// stage, the polygons stage and the heights file alone. Of the merge it knows nothing; it uses the exact turn
// (orient2d), the file's arithmetic (fileTakes, the writer and the reader) and stage 3's floor check.
//
// One polygon: no point twice; at every corner a left turn or a straight one that goes on the same way; and once
// round. With every turn left or straight and none back, the edges' direction only ever turns one way, so the
// polygon runs round a whole number of times; that number is how often the direction passes from pointing down
// (y falling, or level with x falling) to pointing up, which happens at exactly the corners that come lower (y,
// then x) than both their neighbours. One such corner: once round, convex and simple.
//
// The cover: as stage 3's (MeshTrianglesCheck.cpp), with polygons for triangles. Every polygon is wound
// counter-clockwise with an area, so it counts +1 over its floor; directed edges that cancel except the loops'
// segments, each left once on its piece's side, cover the piece once and nothing else.

#include "MeshPolygons.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace MMAP::MeshPolygons
{
    using MeshStage::FloorHeights;
    using MeshStage::Stage;

    namespace
    {
        struct Edge
        {
            std::uint32_t piece;
            std::uint32_t lo;
            std::uint32_t hi;
            std::uint32_t kind; // 0 a polygon's edge lo -> hi, 1 hi -> lo, 2 a loop's segment lo -> hi, 3 hi -> lo
        };

        std::string placeOf(Stage const& st, std::uint32_t i)
        {
            char text[80];
            std::snprintf(text, sizeof(text), "(%.3f, %.3f)", static_cast<double>(st.points[i * 3ull]),
                          static_cast<double>(st.points[i * 3ull + 1]));
            return text;
        }

        // (y, x) of point i below that of point j
        bool lower(float const* i, float const* j)
        {
            return i[1] < j[1] || (i[1] == j[1] && i[0] < j[0]);
        }

        int sign(float from, float to)
        {
            return (to > from) - (to < from);
        }
    }

    int polygonFault(std::vector<float> const& points, std::vector<std::uint32_t> const& corners, std::size_t& at)
    {
        std::size_t const n = corners.size();
        at = 0;
        if (n < 3)
            return 1;
        for (std::size_t k = 0; k < n; ++k)
        {
            for (std::size_t m = k + 1; m < n; ++m)
            {
                if (corners[k] == corners[m])
                {
                    at = m;
                    return 1;
                }
            }
        }
        auto P = [&](std::size_t k) { return &points[corners[k % n] * 3ull]; };
        std::size_t lowest = 0;
        for (std::size_t k = 0; k < n; ++k)
        {
            at = k;
            float const* const a = P(k + n - 1);
            float const* const b = P(k);
            float const* const c = P(k + 1);
            int const turn = MeshTriangles::orient2d(a, b, c);
            if (turn == 0 && (sign(a[0], b[0]) * sign(b[0], c[0]) < 0 || sign(a[1], b[1]) * sign(b[1], c[1]) < 0))
                return 2;
            if (turn < 0)
                return 3;
            lowest += lower(b, a) && lower(b, c) ? 1 : 0;
        }
        if (lowest != 1)
            return 4;
        for (std::size_t j = 2; j < n; ++j)
        {
            at = j;
            if (MeshTriangles::orient2d(P(0), P(j - 1), P(j)) <= 0 || !MeshTriangles::fileTakes(P(0), P(j - 1), P(j)))
                return 5;
        }
        return 0;
    }

    std::string PolygonsCheck::Json() const
    {
        std::string out = std::string("{\"ok\":") + (Ok() ? "true" : "false");
        std::pair<char const*, std::uint64_t> const counts[] = {
            { "structure", structure },   { "polygonFaults", polygonFaults },   { "turns", turns },
            { "winding", winding },       { "fan", fan },                       { "cap", cap },
            { "overlaps", overlaps },     { "cover", cover },                   { "missingSegments", missingSegments },
            { "areaFaults", areaFaults }, { "unusedPoints", unusedPoints },     { "writer", writer },
            { "polygons", polygons },     { "corners", corners },               { "segments", segments }
        };
        for (auto const& [name, value] : counts)
            out += std::string(",\"") + name + "\":" + std::to_string(value);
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

    PolygonsCheck checkPolygons(Stage const& tri, Stage const& out)
    {
        PolygonsCheck c;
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
        std::size_t const pieces = tri.pieces.size();
        std::size_t const nTri = tri.flags.size();
        std::size_t const n = out.flags.size();
        if (out.points.size() != n * 3 || tri.points.size() != nTri * 3)
        {
            fault(c.structure, "the stage's points and flags do not fit each other");
            return c;
        }

        // the pieces and loops as they were; the points before the inner points as they were; the inner points
        // the triangles stage's, in their order, without a flag
        std::size_t base = 0;
        for (MeshStage::Piece const& pc : tri.pieces)
            for (auto const& loop : pc.loops)
                for (std::uint32_t const i : loop)
                    base = std::max<std::size_t>(base, i + 1ull);
        if (out.pieces.size() != pieces)
            fault(c.structure, "the stage has " + std::to_string(out.pieces.size()) + " pieces, the triangles stage " +
                                   std::to_string(pieces));
        else
            for (std::size_t p = 0; p < pieces; ++p)
                if (out.pieces[p].area != tri.pieces[p].area || out.pieces[p].loops != tri.pieces[p].loops)
                    fault(c.structure, "piece " + std::to_string(p) + " is not the triangles stage's");
        if (base > nTri || n < base ||
            (base && (std::memcmp(tri.points.data(), out.points.data(), base * 3 * sizeof(float)) != 0 ||
                      std::memcmp(tri.flags.data(), out.flags.data(), base) != 0)))
        {
            fault(c.structure, "the points before the inner points are not the triangles stage's, as they were");
            return c;
        }
        std::size_t from = base;
        for (std::size_t k = base; k < n; ++k)
        {
            while (from < nTri && std::memcmp(&tri.points[from * 3], &out.points[k * 3], 3 * sizeof(float)) != 0)
                ++from;
            if (from == nTri || out.flags[k])
            {
                fault(c.structure, "the inner point " + std::to_string(k) + " at " +
                                       placeOf(out, static_cast<std::uint32_t>(k)) +
                                       " is no inner point of the triangles stage (in its order), or carries a flag");
                blame(static_cast<std::uint32_t>(k));
                break;
            }
            ++from;
        }
        double const capParam = MeshStage::param(out, "cornerCap", -1.0);
        if (capParam != 0.0 && (capParam < 3.0 || capParam > MAX_CORNERS))
            fault(c.structure, "the stage names no corner cap (0 or 3 to 255)");
        std::size_t const cap = capParam >= 3.0 ? static_cast<std::size_t>(capParam) : MAX_CORNERS;
        if (!out.tris.empty() || !out.triPiece.empty())
            fault(c.structure, "the polygons stage holds triangles");

        auto X = [&out](std::uint32_t i) { return static_cast<double>(out.points[i * 3ull]); };
        auto Y = [&out](std::uint32_t i) { return static_cast<double>(out.points[i * 3ull + 1]); };
        std::vector<std::uint8_t> used(n, 0);
        std::vector<Edge> edges;
        std::vector<double> polyArea(pieces, 0.0);
        std::vector<double> polyAbs(pieces, 0.0);
        std::vector<double> loopArea(pieces, 0.0);
        std::vector<double> loopAbs(pieces, 0.0);
        auto addEdge = [&edges](std::uint32_t piece, std::uint32_t from, std::uint32_t to, std::uint32_t loop)
        {
            edges.push_back({ piece, std::min(from, to), std::max(from, to), loop * 2u + (from < to ? 0u : 1u) });
        };

        // every polygon: its points, its piece, its shape, its fan, its cap
        c.polygons = out.polys.size();
        for (std::size_t k = 0; k < out.polys.size(); ++k)
        {
            MeshStage::Poly const& poly = out.polys[k];
            std::vector<std::uint32_t> const& q = poly.corners;
            std::string const name = "polygon " + std::to_string(k) + " of piece " + std::to_string(poly.piece);
            c.corners += q.size();
            bool valid = poly.piece < pieces;
            for (std::uint32_t const i : q)
                valid = valid && i < n;
            if (!valid)
            {
                fault(c.polygonFaults, name + " names a point or a piece that is none");
                continue;
            }
            for (std::uint32_t const i : q)
                used[i] = 1;
            if (q.size() > cap)
                fault(c.cap, name + " has " + std::to_string(q.size()) + " corners, the cap is " + std::to_string(cap));
            std::size_t at = 0;
            int const bad = polygonFault(out.points, q, at);
            if (bad)
            {
                std::string const where = at < q.size() ? " at " + placeOf(out, q[at]) : std::string();
                char const* const words[] = { "", " has fewer than 3 corners or a point twice", " folds back",
                                              " turns right", " does not run once round counter-clockwise",
                                              " has a fan triangle from corner 0 without an area" };
                std::uint64_t* const counter[] = { nullptr, &c.polygonFaults, &c.turns, &c.turns, &c.winding, &c.fan };
                fault(*counter[bad], name + words[bad] + where);
                for (std::uint32_t const i : q)
                    blame(i);
                if (bad == 1)
                    continue;
            }
            for (std::size_t e = 0; e < q.size(); ++e)
                addEdge(poly.piece, q[e], q[(e + 1) % q.size()], 0);
            for (std::size_t j = 2; j < q.size(); ++j)
            {
                double const area =
                    (X(q[j - 1]) - X(q[0])) * (Y(q[j]) - Y(q[0])) - (Y(q[j - 1]) - Y(q[0])) * (X(q[j]) - X(q[0]));
                polyArea[poly.piece] += area;
                polyAbs[poly.piece] += std::fabs(area);
            }
        }

        // every loop segment
        for (std::size_t p = 0; p < pieces; ++p)
        {
            bool origin = false;
            double ox = 0.0;
            double oy = 0.0;
            for (auto const& loop : tri.pieces[p].loops)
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
            std::string const name = "piece " + std::to_string(e.piece) + ", " + placeOf(out, e.lo) + " - " +
                                     placeOf(out, e.hi) + " (points " + std::to_string(e.lo) + ", " +
                                     std::to_string(e.hi) + "): ";
            bool bad = true;
            if (count[0] > 1 || count[1] > 1)
                fault(c.overlaps, name + "two polygons run along this edge in one direction");
            else if (count[0] - count[1] != count[2] - count[3])
                fault(c.cover, name + (count[2] + count[3] ? "this border segment is not left over once, on its " +
                                                                 std::string("piece's side")
                                                           : "this edge has a polygon on one side only"));
            else if (count[2] + count[3] > 0 && count[0] + count[1] == 0)
                fault(c.missingSegments, name + "this border segment is no polygon's edge");
            else
                bad = false;
            if (bad)
            {
                blame(e.lo);
                blame(e.hi);
            }
            first = last;
        }

        for (std::size_t p = 0; p < pieces; ++p)
        {
            double const tolerance = 1e-9 * (polyAbs[p] + std::fabs(loopArea[p])) + 1e-14 * loopAbs[p];
            if (std::fabs(polyArea[p] - loopArea[p]) > tolerance)
                fault(c.areaFaults, "piece " + std::to_string(p) + ": its polygons' areas sum to " +
                                        std::to_string(polyArea[p] / 2) + " yd2, its loops enclose " +
                                        std::to_string(loopArea[p] / 2));
        }
        for (std::size_t k = 0; k < n; ++k)
        {
            if (!used[k])
            {
                fault(c.unusedPoints, "point " + std::to_string(k) + " is used by no loop and no polygon");
                blame(static_cast<std::uint32_t>(k));
            }
        }
        std::vector<std::uint8_t> bytes;
        std::string refusal;
        Stage back;
        if (!MeshStage::serialize(out, bytes, refusal) || !MeshStage::parse(bytes.data(), bytes.size(), back, refusal))
            fault(c.writer, "the writer or the reader refuses the stage: " + refusal);
        return c;
    }

    Stage fanOf(Stage const& polygons)
    {
        Stage fan;
        fan.map = polygons.map;
        fan.tileX = polygons.tileX;
        fan.tileY = polygons.tileY;
        fan.stage = "triangles";
        fan.params = polygons.params;
        fan.points = polygons.points;
        fan.flags = polygons.flags;
        fan.pieces = polygons.pieces;
        for (MeshStage::Poly const& poly : polygons.polys)
        {
            for (std::size_t j = 2; j < poly.corners.size(); ++j)
            {
                fan.tris.insert(fan.tris.end(), { poly.corners[0], poly.corners[j - 1], poly.corners[j] });
                fan.triPiece.push_back(poly.piece);
            }
        }
        return fan;
    }

    MeshTriangles::FloorCheck checkPolygonFloor(Stage const& polygons, FloorHeights const& floor, double tolerance)
    {
        return MeshTriangles::checkFloor(fanOf(polygons), floor, tolerance);
    }

    bool prepareFaces(Stage const& triangles, std::vector<MeshFaceHeights::Tile> const& faces,
                      MeshFaceHeights::FaceIndex& index, std::string& error)
    {
        if (!index.Build(faces, triangles, error))
            return false;
        std::vector<std::vector<std::uint32_t>> byPiece(triangles.pieces.size());
        for (std::size_t t = 0; t < triangles.triPiece.size(); ++t)
        {
            std::uint32_t const p = triangles.triPiece[t];
            if (p >= byPiece.size() || t * 3 + 2 >= triangles.tris.size())
            {
                error = "triangle " + std::to_string(t) + " names a piece the stage has not";
                return false;
            }
            byPiece[p].insert(byPiece[p].end(), triangles.tris.begin() + t * 3, triangles.tris.begin() + t * 3 + 3);
        }
        for (std::uint32_t p = 0; p < byPiece.size(); ++p)
            index.Prepare(p, triangles, byPiece[p]);
        return true;
    }

    bool checkPolygonFloor(Stage const& polygons, std::vector<MeshFaceHeights::Tile> const& faces, double tolerance,
                           MeshTriangles::FloorCheck& floor, MeshFaceHeights::Cover& cover, std::string& error)
    {
        Stage const fan = fanOf(polygons);
        MeshFaceHeights::FaceIndex index;
        if (!prepareFaces(fan, faces, index, error))
            return false;
        floor = MeshFaceHeights::checkFaces(fan, index, tolerance, cover);
        return true;
    }
}
