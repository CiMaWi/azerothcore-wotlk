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

#include "MeshStage.h"
#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <fstream>

namespace MMAP::MeshStage
{
    namespace
    {
        constexpr std::uint32_t MAGIC = 0x4754534du; // 'MSTG'
        constexpr std::uint32_t END = 0x444e454du;   // 'MEND'
        constexpr std::uint32_t VERSION = 1;
        constexpr double GRID = 1600.0 / 3.0;        // yd, a map tile's side
        constexpr double EDGE_TOL = 0.1;             // yd a point may lie beyond its map tile's edge
        char const* const FRAME = "world yards: x north, y west, z up; float32";
        char const* const WINDING =
            "counter-clockwise seen from above: outer loops, triangles, polygons; holes clockwise";
        char const* const STAGES[5] = { "borders", "points", "triangles", "polygons", "pieces" };

        std::string number(double v)
        {
            char buf[40];
            auto const [end, ec] = std::to_chars(buf, buf + sizeof(buf), v);
            return ec == std::errc() ? std::string(buf, end) : std::string("0");
        }

        std::string quoted(std::string const& text)
        {
            std::string out = "\"";
            for (char c : text)
            {
                if (c == '"' || c == '\\')
                    out += '\\';
                out += c;
            }
            return out + "\"";
        }

        bool plain(std::string const& text)
        {
            return std::all_of(text.begin(), text.end(), [](char c) { return static_cast<unsigned char>(c) >= 0x20; });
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

        // twice the signed area of a cycle of point indices, seen from above (x, y)
        double area2(std::vector<float> const& points, std::vector<std::uint32_t> const& idx)
        {
            double sum = 0.0;
            std::size_t const n = idx.size();
            for (std::size_t k = 0; k < n; ++k)
            {
                std::size_t const a = idx[k] * std::size_t(3);
                std::size_t const b = idx[(k + 1) % n] * std::size_t(3);
                sum += double(points[a]) * double(points[b + 1]) - double(points[b]) * double(points[a + 1]);
            }
            return sum;
        }

        // What a cycle of point indices must be. `turn`: +1 counter-clockwise, -1 clockwise, 0 any
        bool checkCycle(Stage const& st, std::vector<std::uint32_t> const& idx, std::string const& what, int turn,
                        std::vector<std::uint8_t>& used, std::string& error)
        {
            std::size_t const n = st.points.size() / 3;
            for (std::uint32_t i : idx)
            {
                if (i >= n)
                {
                    error = "bad-index: " + what + " names point " + std::to_string(i) + ", the table has " +
                            std::to_string(n);
                    return false;
                }
                used[i] = 1;
            }
            if (idx.size() < 3)
            {
                error = "open-loop: " + what + " has " + std::to_string(idx.size()) +
                        " point(s), a closed loop three or more";
                return false;
            }
            if (idx.front() == idx.back())
            {
                error = "open-loop: " + what + " repeats its first point at the end (the closing edge is implied)";
                return false;
            }
            for (std::size_t k = 1; k < idx.size(); ++k)
            {
                if (idx[k] == idx[k - 1])
                {
                    error = "repeated-point: " + what + " has point " + std::to_string(idx[k]) + " twice in a row";
                    return false;
                }
            }
            if (!turn)
                return true;
            // a triangle by its exact turn: doubles on absolute coordinates refuse a thin one beside a world axis
            double const a2 = idx.size() == 3 ? double(orient2d(&st.points[idx[0] * std::size_t(3)],
                                                                &st.points[idx[1] * std::size_t(3)],
                                                                &st.points[idx[2] * std::size_t(3)]))
                                              : area2(st.points, idx);
            if (a2 == 0.0)
            {
                error = "degenerate: " + what + " has no area seen from above";
                return false;
            }
            if ((a2 > 0.0) != (turn > 0))
            {
                error = "winding: " + what + " is wound " + (turn > 0 ? "clockwise" : "counter-clockwise") +
                        " seen from above";
                return false;
            }
            return true;
        }

        bool validate(Stage const& st, std::string& error)
        {
            if (st.map < 0 || st.map > 999)
            {
                error = "header: map " + std::to_string(st.map) + " is not a map id";
                return false;
            }
            if (st.tileX < 0 || st.tileX > 63 || st.tileY < 0 || st.tileY > 63)
            {
                error = "header: tile " + std::to_string(st.tileX) + ", " + std::to_string(st.tileY) +
                        " is not XX, YY, each 0 to 63";
                return false;
            }
            if (std::none_of(std::begin(STAGES), std::end(STAGES), [&st](char const* s) { return st.stage == s; }))
            {
                error = "header: stage " + st.stage + " is not borders, points, triangles, polygons or pieces";
                return false;
            }
            for (auto const& [name, value] : st.params)
            {
                if (!plain(name) || !std::isfinite(value))
                {
                    error = "header: parameter " + name + " is not a number";
                    return false;
                }
            }
            for (auto const& [name, json] : st.fields)
            {
                if (!plain(name) || json.empty())
                {
                    error = "header: field " + name + " has no JSON text";
                    return false;
                }
            }
            if (st.points.size() % 3)
            {
                error = "bad-point: the point table holds " + std::to_string(st.points.size()) +
                        " numbers, not three per point";
                return false;
            }
            std::size_t const n = st.points.size() / 3;
            if (st.flags.size() != n)
            {
                error = "bad-flag: " + std::to_string(st.flags.size()) + " flags for " + std::to_string(n) + " points";
                return false;
            }
            double const x0 = (31 - st.tileX) * GRID - EDGE_TOL;
            double const x1 = (32 - st.tileX) * GRID + EDGE_TOL;
            double const y0 = (31 - st.tileY) * GRID - EDGE_TOL;
            double const y1 = (32 - st.tileY) * GRID + EDGE_TOL;
            for (std::size_t k = 0; k < n; ++k)
            {
                double const x = st.points[k * 3];
                double const y = st.points[k * 3 + 1];
                if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(st.points[k * 3 + 2]))
                {
                    error = "bad-point: point " + std::to_string(k) + " is not a number";
                    return false;
                }
                if (x < x0 || x > x1 || y < y0 || y > y1)
                {
                    error = "outside-tile: point " + std::to_string(k) + " (" + number(x) + ", " + number(y) +
                            ") lies off map tile " + fileName(st.map, st.tileX, st.tileY).substr(0, 7);
                    return false;
                }
                if (st.flags[k] & ~(POINT_JUNCTION | POINT_TILE_EDGE | POINT_LINK_END))
                {
                    error = "bad-flag: point " + std::to_string(k) + " has flags " + std::to_string(st.flags[k]) +
                            ", known are 1, 2 and 4";
                    return false;
                }
            }

            std::vector<std::uint8_t> used(n, 0);
            for (std::size_t i = 0; i < st.pieces.size(); ++i)
            {
                Piece const& piece = st.pieces[i];
                std::uint32_t const a = piece.area;
                if (a != 1 && a != 2 && a != 4 && a != 8 && a != 16)
                {
                    error = "unknown-kind: piece " + std::to_string(i) + " has area " + std::to_string(a) +
                            ", known are 1 ground, 2 magma, 4 slime, 8 water, 16 steep";
                    return false;
                }
                if (piece.loops.empty() || piece.loops[0].empty())
                {
                    error = "hole-without-outer: piece " + std::to_string(i) + " has no outer loop";
                    return false;
                }
                double box[4] = { 0.0, 0.0, 0.0, 0.0 };
                for (std::size_t j = 0; j < piece.loops.size(); ++j)
                {
                    std::string const what = j ? "hole " + std::to_string(j) + " of piece " + std::to_string(i)
                                               : "the outer loop of piece " + std::to_string(i);
                    if (!checkCycle(st, piece.loops[j], what, j ? -1 : 1, used, error))
                        return false;
                    double b[4] = { 1e300, 1e300, -1e300, -1e300 };
                    for (std::uint32_t p : piece.loops[j])
                    {
                        b[0] = std::min(b[0], double(st.points[p * std::size_t(3)]));
                        b[1] = std::min(b[1], double(st.points[p * std::size_t(3) + 1]));
                        b[2] = std::max(b[2], double(st.points[p * std::size_t(3)]));
                        b[3] = std::max(b[3], double(st.points[p * std::size_t(3) + 1]));
                    }
                    if (!j)
                        std::copy(b, b + 4, box);
                    else if (b[0] < box[0] || b[1] < box[1] || b[2] > box[2] || b[3] > box[3])
                    {
                        error = "hole-outside: " + what + " reaches beyond its outer loop";
                        return false;
                    }
                }
            }

            if (st.tris.size() % 3 || st.triPiece.size() != st.tris.size() / 3)
            {
                error = "bad-piece: " + std::to_string(st.tris.size()) + " triangle corners and " +
                        std::to_string(st.triPiece.size()) + " triangle pieces";
                return false;
            }
            for (std::size_t k = 0; k < st.triPiece.size(); ++k)
            {
                std::string const what = "triangle " + std::to_string(k);
                if (st.triPiece[k] >= st.pieces.size())
                {
                    error = "bad-piece: " + what + " names piece " + std::to_string(st.triPiece[k]) +
                            ", the stage has " + std::to_string(st.pieces.size());
                    return false;
                }
                std::vector<std::uint32_t> const tri(st.tris.begin() + static_cast<std::ptrdiff_t>(k * 3),
                                                     st.tris.begin() + static_cast<std::ptrdiff_t>(k * 3 + 3));
                if (!checkCycle(st, tri, what, 1, used, error))
                    return false;
            }
            // a polygon's convexity is the reader's check (PA124a's stage makes them)
            for (std::size_t k = 0; k < st.polys.size(); ++k)
            {
                std::string const what = "polygon " + std::to_string(k);
                if (st.polys[k].piece >= st.pieces.size())
                {
                    error = "bad-piece: " + what + " names piece " + std::to_string(st.polys[k].piece) +
                            ", the stage has " + std::to_string(st.pieces.size());
                    return false;
                }
                if (!checkCycle(st, st.polys[k].corners, what, 1, used, error))
                    return false;
            }
            for (std::size_t k = 0; k < n; ++k)
            {
                if (!used[k])
                {
                    error = "unused-point: point " + std::to_string(k) + " is used by no loop, triangle or polygon";
                    return false;
                }
            }
            return true;
        }

        void put32(std::vector<std::uint8_t>& bytes, std::uint32_t v)
        {
            for (int k = 0; k < 4; ++k)
                bytes.push_back(static_cast<std::uint8_t>(v >> (8 * k)));
        }

        void pad4(std::vector<std::uint8_t>& bytes)
        {
            while (bytes.size() % 4)
                bytes.push_back(0);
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

    bool latticeInside(double const* a, double const* b, double const* p, double half)
    {
        if (!(half > 0.0))
            return false;
        auto at = [half](double v) { return std::llround(v / half); };
        std::int64_t const ex = at(b[0]) - at(a[0]);
        std::int64_t const ey = at(b[1]) - at(a[1]);
        std::int64_t const px = at(p[0]) - at(a[0]);
        std::int64_t const py = at(p[1]) - at(a[1]);
        if (ex * py - ey * px != 0)
            return false;
        std::int64_t const along = ex * px + ey * py;
        return along > 0 && along < ex * ex + ey * ey;
    }

    std::string fileName(int map, int tileX, int tileY)
    {
        auto digits = [](int v, std::size_t width)
        {
            std::string s = std::to_string(v);
            return s.size() < width ? std::string(width - s.size(), '0') + s : s;
        };
        return digits(map, 3) + digits(tileX, 2) + digits(tileY, 2) + ".mstage";
    }

    bool serialize(Stage const& st, std::vector<std::uint8_t>& bytes, std::string& error)
    {
        bytes.clear();
        if (!validate(st, error))
            return false;

        std::string header = "{\"format\":\"mesh-stage\",\"version\":" + std::to_string(VERSION) +
                             ",\"frame\":" + quoted(FRAME) + ",\"winding\":" + quoted(WINDING) +
                             ",\"map\":" + std::to_string(st.map) + ",\"tile\":[" + std::to_string(st.tileX) + "," +
                             std::to_string(st.tileY) + "],\"stage\":" + quoted(st.stage) + ",\"params\":{";
        for (std::size_t k = 0; k < st.params.size(); ++k)
            header += (k ? "," : "") + quoted(st.params[k].first) + ":" + number(st.params[k].second);
        header += "}";
        for (auto const& [name, json] : st.fields)
            header += "," + quoted(name) + ":" + json;
        header += "}";

        std::size_t loops = 0;
        std::size_t loopIdx = 0;
        std::size_t polyIdx = 0;
        for (Piece const& piece : st.pieces)
        {
            loops += piece.loops.size();
            for (auto const& loop : piece.loops)
                loopIdx += loop.size();
        }
        for (Poly const& poly : st.polys)
            polyIdx += poly.corners.size();
        std::size_t const n = st.points.size() / 3;
        if (n > 0xfffffffeu || loopIdx > 0xfffffffeu || polyIdx > 0xfffffffeu || header.size() > 0xfffffffeu)
        {
            error = "bad-index: more points or corners than the format's 32-bit counts hold";
            return false;
        }

        put32(bytes, MAGIC);
        put32(bytes, VERSION);
        put32(bytes, static_cast<std::uint32_t>(header.size()));
        bytes.insert(bytes.end(), header.begin(), header.end());
        pad4(bytes);
        for (std::size_t count : { n, st.pieces.size(), loops, loopIdx, st.triPiece.size(), st.polys.size(), polyIdx })
            put32(bytes, static_cast<std::uint32_t>(count));
        for (float v : st.points)
        {
            std::uint32_t bits;
            std::memcpy(&bits, &v, 4);
            put32(bytes, bits);
        }
        bytes.insert(bytes.end(), st.flags.begin(), st.flags.end());
        pad4(bytes);
        for (Piece const& piece : st.pieces)
            put32(bytes, piece.area);
        std::uint32_t at = 0;
        put32(bytes, at);
        for (Piece const& piece : st.pieces)
            put32(bytes, at += static_cast<std::uint32_t>(piece.loops.size()));
        at = 0;
        put32(bytes, at);
        for (Piece const& piece : st.pieces)
            for (auto const& loop : piece.loops)
                put32(bytes, at += static_cast<std::uint32_t>(loop.size()));
        for (Piece const& piece : st.pieces)
            for (auto const& loop : piece.loops)
                for (std::uint32_t i : loop)
                    put32(bytes, i);
        for (std::uint32_t i : st.tris)
            put32(bytes, i);
        for (std::uint32_t i : st.triPiece)
            put32(bytes, i);
        at = 0;
        put32(bytes, at);
        for (Poly const& poly : st.polys)
            put32(bytes, at += static_cast<std::uint32_t>(poly.corners.size()));
        for (Poly const& poly : st.polys)
            put32(bytes, poly.piece);
        for (Poly const& poly : st.polys)
            for (std::uint32_t i : poly.corners)
                put32(bytes, i);
        put32(bytes, END);
        return true;
    }

    bool writeFile(std::string const& path, Stage const& stage, std::string& error)
    {
        std::vector<std::uint8_t> bytes;
        if (!serialize(stage, bytes, error))
            return false;
        std::ofstream out(path, std::ios::binary | std::ios::trunc);
        out.write(reinterpret_cast<char const*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
        out.close();
        if (!out)
        {
            error = "the stage file " + path + " could not be written";
            return false;
        }
        return true;
    }

    std::string floorFileName(int map, int tileX, int tileY)
    {
        std::string name = fileName(map, tileX, tileY);
        return name.substr(0, name.size() - 7) + ".mfloor";
    }

    namespace
    {
        constexpr std::uint32_t FLOOR_MAGIC = 0x524c464du; // 'MFLR'

        bool validateFloor(FloorHeights const& fl, std::string& error)
        {
            if (fl.map < 0 || fl.map > 999 || fl.tileX < 0 || fl.tileX > 63 || fl.tileY < 0 || fl.tileY > 63 ||
                fl.cells <= 0 || fl.cells > 0xffff || !(fl.cellSize > 0.0) || !(fl.cellHeight > 0.0))
            {
                error = "header: the floor's map, tile or cells are none";
                return false;
            }
            std::size_t const runs = fl.runRow.size();
            if (fl.pieceRuns.empty() || fl.pieceRuns.front() != 0 || fl.pieceRuns.back() != runs ||
                fl.runCol.size() != runs || fl.runLen.size() != runs || runs > 0xfffffffeu ||
                fl.heights.size() > 0xfffffffeu)
            {
                error = "bad-index: the floor's run tables do not fit each other";
                return false;
            }
            std::size_t cells = 0;
            for (std::size_t p = 0; p + 1 < fl.pieceRuns.size(); ++p)
            {
                if (fl.pieceRuns[p + 1] < fl.pieceRuns[p])
                {
                    error = "bad-index: the floor's piece table falls";
                    return false;
                }
                for (std::size_t r = fl.pieceRuns[p]; r < fl.pieceRuns[p + 1]; ++r)
                {
                    bool const first = r == fl.pieceRuns[p];
                    if (!fl.runLen[r] || fl.runRow[r] >= fl.cells || fl.runCol[r] + fl.runLen[r] > fl.cells ||
                        (!first && (fl.runRow[r] < fl.runRow[r - 1] ||
                                    (fl.runRow[r] == fl.runRow[r - 1] &&
                                     fl.runCol[r] <= fl.runCol[r - 1] + fl.runLen[r - 1]))))
                    {
                        error = "bad-run: run " + std::to_string(r) + " of piece " + std::to_string(p) +
                                " is empty, off the tile, out of order or touches the run before it";
                        return false;
                    }
                    cells += fl.runLen[r];
                }
            }
            if (cells != fl.heights.size())
            {
                error = "bad-run: the runs hold " + std::to_string(cells) + " cells, the heights " +
                        std::to_string(fl.heights.size());
                return false;
            }
            return true;
        }
    }

    bool serializeFloor(FloorHeights const& fl, std::vector<std::uint8_t>& bytes, std::string& error)
    {
        bytes.clear();
        if (!validateFloor(fl, error))
            return false;
        std::size_t const runs = fl.runRow.size();

        std::string const header =
            "{\"format\":\"mesh-floor\",\"version\":" + std::to_string(VERSION) + ",\"map\":" +
            std::to_string(fl.map) + ",\"tile\":[" + std::to_string(fl.tileX) + "," + std::to_string(fl.tileY) +
            "],\"cells\":" + std::to_string(fl.cells) + ",\"cell\":" + number(fl.cellSize) + ",\"cellHeight\":" +
            number(fl.cellHeight) + ",\"x0\":" + std::to_string(fl.x0) + ",\"y0\":" + std::to_string(fl.y0) +
            ",\"z0\":" + std::to_string(fl.z0) + "}";
        bytes.reserve(64 + header.size() + fl.pieceRuns.size() * 4 + runs * 6 + fl.heights.size() * 2);
        put32(bytes, FLOOR_MAGIC);
        put32(bytes, VERSION);
        put32(bytes, static_cast<std::uint32_t>(header.size()));
        bytes.insert(bytes.end(), header.begin(), header.end());
        pad4(bytes);
        put32(bytes, static_cast<std::uint32_t>(fl.pieceRuns.size() - 1));
        put32(bytes, static_cast<std::uint32_t>(runs));
        put32(bytes, static_cast<std::uint32_t>(fl.heights.size()));
        for (std::uint32_t v : fl.pieceRuns)
            put32(bytes, v);
        for (std::vector<std::uint16_t> const* table : { &fl.runRow, &fl.runCol, &fl.runLen, &fl.heights })
        {
            for (std::uint16_t v : *table)
            {
                bytes.push_back(static_cast<std::uint8_t>(v & 0xff));
                bytes.push_back(static_cast<std::uint8_t>(v >> 8));
            }
            pad4(bytes);
        }
        put32(bytes, END);
        return true;
    }

    bool writeFloorFile(std::string const& path, FloorHeights const& floor, std::string& error)
    {
        std::vector<std::uint8_t> bytes;
        if (!serializeFloor(floor, bytes, error))
            return false;
        std::ofstream out(path, std::ios::binary | std::ios::trunc);
        out.write(reinterpret_cast<char const*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
        out.close();
        if (!out)
        {
            error = "the floor file " + path + " could not be written";
            return false;
        }
        return true;
    }

    namespace
    {
        // A JSON text read as far as the headers need: objects, arrays, strings,
        // numbers and literals
        struct Json
        {
            char const* p;
            char const* end;

            void Space()
            {
                while (p < end && (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r'))
                    ++p;
            }

            bool Eat(char c)
            {
                Space();
                if (p >= end || *p != c)
                    return false;
                ++p;
                return true;
            }

            bool String(std::string& out)
            {
                if (!Eat('"'))
                    return false;
                out.clear();
                while (p < end && *p != '"')
                {
                    if (*p == '\\' && ++p >= end)
                        return false;
                    out += *p++;
                }
                return Eat('"');
            }

            bool Number(double& v)
            {
                Space();
                auto const [next, ec] = std::from_chars(p, end, v);
                if (ec != std::errc())
                    return false;
                p = next;
                return true;
            }

            bool Literal(char const* word)
            {
                std::size_t const n = std::strlen(word);
                if (static_cast<std::size_t>(end - p) < n || std::memcmp(p, word, n))
                    return false;
                p += n;
                return true;
            }

            bool Skip(int depth)
            {
                Space();
                if (p >= end || depth > 64)
                    return false;
                if (*p == '"')
                {
                    std::string ignored;
                    return String(ignored);
                }
                if (*p == '{' || *p == '[')
                {
                    bool const object = *p == '{';
                    char const close = object ? '}' : ']';
                    ++p;
                    if (Eat(close))
                        return true;
                    do
                    {
                        std::string key;
                        if (object && (!String(key) || !Eat(':')))
                            return false;
                        if (!Skip(depth + 1))
                            return false;
                    } while (Eat(','));
                    return Eat(close);
                }
                if (Literal("true") || Literal("false") || Literal("null"))
                    return true;
                double ignored;
                return Number(ignored);
            }

            bool Done()
            {
                Space();
                return p == end;
            }
        };

        bool whole(double v, double lo, double hi) { return v == std::floor(v) && v >= lo && v <= hi; }

        // The keys of a header object, each handed to `key` with the text at its value;
        // false at the first fault
        template <class F>
        bool headerKeys(std::string const& text, std::string const& format, std::string& error, F&& key)
        {
            Json j{ text.data(), text.data() + text.size() };
            bool formatSeen = false;
            if (!j.Eat('{'))
            {
                error = "header: the header is no JSON object";
                return false;
            }
            if (!j.Eat('}'))
            {
                do
                {
                    std::string name;
                    if (!j.String(name) || !j.Eat(':'))
                    {
                        error = "header: a key is no string";
                        return false;
                    }
                    if (name == "format")
                    {
                        std::string value;
                        if (!j.String(value) || value != format)
                        {
                            error = "header: the format is not " + format;
                            return false;
                        }
                        formatSeen = true;
                    }
                    else if (name == "version")
                    {
                        double value;
                        if (!j.Number(value) || value != VERSION)
                        {
                            error = "header: the header's version is not " + std::to_string(VERSION);
                            return false;
                        }
                    }
                    else if (!key(name, j))
                    {
                        if (error.empty())
                            error = "header: " + name + " is not what the format holds";
                        return false;
                    }
                } while (j.Eat(','));
                if (!j.Eat('}'))
                {
                    error = "header: the object is not closed";
                    return false;
                }
            }
            if (!j.Done() || !formatSeen)
            {
                error = "header: text after the object, or no format";
                return false;
            }
            return true;
        }

        struct Reader
        {
            std::uint8_t const* data;
            std::size_t size;
            std::size_t at = 0;

            bool Has(std::uint64_t bytes) const { return bytes <= size - at; }

            std::uint32_t U32()
            {
                std::uint32_t const v = std::uint32_t(data[at]) | std::uint32_t(data[at + 1]) << 8 |
                                        std::uint32_t(data[at + 2]) << 16 | std::uint32_t(data[at + 3]) << 24;
                at += 4;
                return v;
            }

            std::vector<std::uint32_t> Table(std::uint64_t n)
            {
                std::vector<std::uint32_t> t(static_cast<std::size_t>(n));
                for (std::uint32_t& v : t)
                    v = U32();
                return t;
            }

            std::vector<std::uint16_t> Table16(std::uint64_t n)
            {
                std::vector<std::uint16_t> t(static_cast<std::size_t>(n));
                for (std::uint16_t& v : t)
                {
                    v = static_cast<std::uint16_t>(data[at] | data[at + 1] << 8);
                    at += 2;
                }
                at = (at + 3) & ~std::size_t(3);
                return t;
            }
        };

        std::uint64_t padded(std::uint64_t bytes) { return (bytes + 3) & ~std::uint64_t(3); }

        // magic, version and header; false with `error` set
        bool readFront(Reader& r, std::uint32_t magic, std::string& header, std::string& error)
        {
            if (!r.Has(12))
            {
                error = "truncated: " + std::to_string(r.size) + " bytes hold no front";
                return false;
            }
            if (r.U32() != magic)
            {
                error = "bad-magic: the file does not begin with its format's mark";
                return false;
            }
            std::uint32_t const version = r.U32();
            if (version != VERSION)
            {
                error = "bad-version: version " + std::to_string(version) + ", this reader knows " +
                        std::to_string(VERSION);
                return false;
            }
            std::uint32_t const length = r.U32();
            if (!r.Has(length) || padded(r.at + length) > r.size)
            {
                error = "truncated: the header runs past the end";
                return false;
            }
            header.assign(reinterpret_cast<char const*>(r.data + r.at), length);
            r.at = static_cast<std::size_t>(padded(r.at + length));
            return true;
        }

        bool readBack(Reader& r, std::string& error)
        {
            if (r.U32() != END)
            {
                error = "bad-end: no end mark where the counts end";
                return false;
            }
            if (r.at != r.size)
            {
                error = "trailing: " + std::to_string(r.size - r.at) + " bytes after the end mark";
                return false;
            }
            return true;
        }

        bool prefix(std::vector<std::uint32_t> const& table, std::uint64_t length)
        {
            if (table.front() != 0 || table.back() != length)
                return false;
            for (std::size_t k = 1; k < table.size(); ++k)
                if (table[k] < table[k - 1])
                    return false;
            return true;
        }

        bool readAll(std::string const& path, std::vector<std::uint8_t>& bytes, std::string& error)
        {
            std::ifstream in(path, std::ios::binary | std::ios::ate);
            if (!in)
            {
                error = "the file " + path + " could not be opened";
                return false;
            }
            std::streamoff const size = in.tellg();
            bytes.resize(static_cast<std::size_t>(size));
            in.seekg(0);
            in.read(reinterpret_cast<char*>(bytes.data()), size);
            if (!in)
            {
                error = "the file " + path + " could not be read";
                return false;
            }
            return true;
        }
    } // namespace

    bool parse(std::uint8_t const* data, std::size_t size, Stage& st, std::string& error)
    {
        st = Stage();
        Reader r{ data, size };
        std::string header;
        if (!readFront(r, MAGIC, header, error))
            return false;
        bool map = false;
        bool tile = false;
        bool stage = false;
        bool const keys = headerKeys(header, "mesh-stage", error,
                                     [&](std::string const& name, Json& j)
                                     {
                                         double a;
                                         double b;
                                         if (name == "map")
                                         {
                                             if (!j.Number(a) || !whole(a, -1e6, 1e6))
                                                 return false;
                                             st.map = static_cast<int>(a);
                                             return map = true;
                                         }
                                         if (name == "tile")
                                         {
                                             if (!j.Eat('[') || !j.Number(a) || !j.Eat(',') || !j.Number(b) ||
                                                 !j.Eat(']') || !whole(a, -1e6, 1e6) || !whole(b, -1e6, 1e6))
                                                 return false;
                                             st.tileX = static_cast<int>(a);
                                             st.tileY = static_cast<int>(b);
                                             return tile = true;
                                         }
                                         if (name == "stage")
                                             return stage = j.String(st.stage);
                                         if (name == "params")
                                         {
                                             if (!j.Eat('{'))
                                                 return false;
                                             if (j.Eat('}'))
                                                 return true;
                                             do
                                             {
                                                 std::string param;
                                                 if (!j.String(param) || !j.Eat(':') || !j.Number(a))
                                                     return false;
                                                 st.params.push_back({ param, a });
                                             } while (j.Eat(','));
                                             return j.Eat('}');
                                         }
                                         if (name == "frame" || name == "winding")
                                             return j.Skip(0);
                                         j.Space();
                                         char const* const from = j.p;
                                         if (!j.Skip(0))
                                             return false;
                                         st.fields.push_back({ name, std::string(from, j.p) });
                                         return true;
                                     });
        if (!keys)
            return false;
        if (!map || !tile || !stage)
        {
            error = "header: map, tile or stage missing";
            return false;
        }
        if (!r.Has(28))
        {
            error = "truncated: no counts";
            return false;
        }
        std::uint64_t c[7];
        for (std::uint64_t& v : c)
            v = r.U32();
        std::uint64_t const need = 12 * c[0] + padded(c[0]) + 4 * c[1] + 4 * (c[1] + 1) + 4 * (c[2] + 1) + 4 * c[3] +
                                   16 * c[4] + 4 * (c[5] + 1) + 4 * c[5] + 4 * c[6] + 4;
        if (!r.Has(need))
        {
            error = "truncated: the counts need " + std::to_string(need) + " bytes, the file holds " +
                    std::to_string(r.size - r.at);
            return false;
        }
        st.points.resize(static_cast<std::size_t>(3 * c[0]));
        for (float& v : st.points)
        {
            std::uint32_t const bits = r.U32();
            std::memcpy(&v, &bits, 4);
        }
        st.flags.assign(data + r.at, data + r.at + c[0]);
        r.at += static_cast<std::size_t>(padded(c[0]));
        std::vector<std::uint32_t> const area = r.Table(c[1]);
        std::vector<std::uint32_t> const pieceLoops = r.Table(c[1] + 1);
        std::vector<std::uint32_t> const loopStart = r.Table(c[2] + 1);
        std::vector<std::uint32_t> const loopIdx = r.Table(c[3]);
        st.tris = r.Table(3 * c[4]);
        st.triPiece = r.Table(c[4]);
        std::vector<std::uint32_t> const polyStart = r.Table(c[5] + 1);
        std::vector<std::uint32_t> const polyPiece = r.Table(c[5]);
        std::vector<std::uint32_t> const polyIdx = r.Table(c[6]);
        if (!readBack(r, error))
            return false;
        if (!prefix(pieceLoops, c[2]) || !prefix(loopStart, c[3]) || !prefix(polyStart, c[6]))
        {
            error = "bad-index: a prefix table does not start at 0, falls or does not "
                    "end at its list's length";
            return false;
        }
        st.pieces.resize(area.size());
        for (std::size_t i = 0; i < area.size(); ++i)
        {
            st.pieces[i].area = area[i];
            for (std::uint32_t l = pieceLoops[i]; l < pieceLoops[i + 1]; ++l)
                st.pieces[i].loops.emplace_back(loopIdx.begin() + loopStart[l], loopIdx.begin() + loopStart[l + 1]);
        }
        st.polys.resize(polyPiece.size());
        for (std::size_t k = 0; k < polyPiece.size(); ++k)
        {
            st.polys[k].piece = polyPiece[k];
            st.polys[k].corners.assign(polyIdx.begin() + polyStart[k], polyIdx.begin() + polyStart[k + 1]);
        }
        if (!validate(st, error))
            return false;
        for (std::size_t k = 0; k < st.polys.size(); ++k)
        {
            std::vector<std::uint32_t> const& p = st.polys[k].corners;
            std::size_t const n = p.size();
            for (std::size_t i = 0; i < n; ++i)
            {
                float const* a = &st.points[p[i] * std::size_t(3)];
                float const* b = &st.points[p[(i + 1) % n] * std::size_t(3)];
                float const* d = &st.points[p[(i + 2) % n] * std::size_t(3)];
                double const turn =
                    (double(b[0]) - a[0]) * (double(d[1]) - b[1]) - (double(b[1]) - a[1]) * (double(d[0]) - b[0]);
                if (turn < 0.0)
                {
                    error = "not-convex: polygon " + std::to_string(k) + " turns right at corner " +
                            std::to_string((i + 1) % n);
                    return false;
                }
            }
        }
        return true;
    }

    bool readFile(std::string const& path, Stage& stage, std::string& error)
    {
        std::vector<std::uint8_t> bytes;
        return readAll(path, bytes, error) && parse(bytes.data(), bytes.size(), stage, error);
    }

    double param(Stage const& stage, std::string const& name, double fallback)
    {
        for (auto const& [key, value] : stage.params)
            if (key == name)
                return value;
        return fallback;
    }

    std::string const* field(Stage const& stage, std::string const& name)
    {
        for (auto const& [key, json] : stage.fields)
            if (key == name)
                return &json;
        return nullptr;
    }

    bool parseFloor(std::uint8_t const* data, std::size_t size, FloorHeights& fl, std::string& error)
    {
        fl = FloorHeights();
        Reader r{ data, size };
        std::string header;
        if (!readFront(r, FLOOR_MAGIC, header, error))
            return false;
        int seen = 0;
        bool const keys =
            headerKeys(header, "mesh-floor", error,
                       [&](std::string const& name, Json& j)
                       {
                           double a;
                           double b;
                           if (name == "tile")
                           {
                               if (!j.Eat('[') || !j.Number(a) || !j.Eat(',') || !j.Number(b) || !j.Eat(']') ||
                                   !whole(a, -1e6, 1e6) || !whole(b, -1e6, 1e6))
                                   return false;
                               fl.tileX = static_cast<int>(a);
                               fl.tileY = static_cast<int>(b);
                               seen |= 1;
                               return true;
                           }
                           char const* const names[] = { "map", "cells", "cell", "cellHeight", "x0", "y0", "z0" };
                           for (int k = 0; k < 7; ++k)
                           {
                               if (name != names[k])
                                   continue;
                               if (!j.Number(a) || (k != 2 && k != 3 && !whole(a, -9e15, 9e15)))
                                   return false;
                               seen |= 2 << k;
                               if (k == 0)
                                   fl.map = whole(a, -1e6, 1e6) ? static_cast<int>(a) : -1;
                               else if (k == 1)
                                   fl.cells = whole(a, 0, 1e6) ? static_cast<int>(a) : 0;
                               else if (k == 2)
                                   fl.cellSize = a;
                               else if (k == 3)
                                   fl.cellHeight = a;
                               else
                                   (k == 4 ? fl.x0 : k == 5 ? fl.y0 : fl.z0) = static_cast<std::int64_t>(a);
                               return true;
                           }
                           return j.Skip(0);
                       });
        if (!keys)
            return false;
        if (seen != 0xff)
        {
            error = "header: the floor's map, tile, cells, cell, cellHeight, x0, y0 or "
                    "z0 missing";
            return false;
        }
        if (!r.Has(12))
        {
            error = "truncated: no counts";
            return false;
        }
        std::uint64_t const pieces = r.U32();
        std::uint64_t const runs = r.U32();
        std::uint64_t const cells = r.U32();
        std::uint64_t const need = 4 * (pieces + 1) + 3 * padded(2 * runs) + padded(2 * cells) + 4;
        if (!r.Has(need))
        {
            error = "truncated: the counts need " + std::to_string(need) + " bytes, the file holds " +
                    std::to_string(r.size - r.at);
            return false;
        }
        fl.pieceRuns = r.Table(pieces + 1);
        fl.runRow = r.Table16(runs);
        fl.runCol = r.Table16(runs);
        fl.runLen = r.Table16(runs);
        fl.heights = r.Table16(cells);
        return readBack(r, error) && validateFloor(fl, error);
    }

    bool readFloorFile(std::string const& path, FloorHeights& floor, std::string& error)
    {
        std::vector<std::uint8_t> bytes;
        return readAll(path, bytes, error) && parseFloor(bytes.data(), bytes.size(), floor, error);
    }
} // namespace MMAP::MeshStage
