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
        char const* const STAGES[4] = { "borders", "points", "triangles", "polygons" };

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
            double const a2 = area2(st.points, idx);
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
                error = "header: stage " + st.stage + " is not borders, points, triangles or polygons";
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

    bool serializeFloor(FloorHeights const& fl, std::vector<std::uint8_t>& bytes, std::string& error)
    {
        constexpr std::uint32_t FLOOR_MAGIC = 0x524c464du; // 'MFLR'
        bytes.clear();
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
}
