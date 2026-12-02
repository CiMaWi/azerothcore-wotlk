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

#include "MeshFaceHeights.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iterator>
#include <unordered_map>

namespace MMAP::MeshFaceHeights
{
    using MeshStage::Stage;
    using MeshTriangles::FloorCheck;
    using MeshTriangles::JudgedCell;

    namespace
    {
        constexpr std::uint8_t AREA_GROUND = 1;
        constexpr std::uint8_t AREA_STEEP = 16;

        bool bytesOf(std::string const& path, std::vector<std::uint8_t>& bytes)
        {
            std::ifstream in(path, std::ios::binary);
            if (!in)
                return false;
            bytes.assign(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
            return true;
        }

        // a number of the classes header's params, else `fallback`
        double paramOf(std::string const& fields, char const* name, double fallback)
        {
            std::size_t const params = fields.find("\"params\":{");
            if (params == std::string::npos)
                return fallback;
            std::size_t const end = fields.find('}', params);
            std::string const key = std::string("\"") + name + "\":";
            std::size_t const at = fields.find(key, params);
            if (at == std::string::npos || at > end)
                return fallback;
            return std::strtod(fields.c_str() + at + key.size(), nullptr);
        }

        std::string placeText(double x, double y, double z)
        {
            char text[64];
            std::snprintf(text, sizeof(text), "%.2f %.2f %.2f", x, y, z);
            return text;
        }

        // The nearest place of a face to (x, y) in plan view: its distance and the face's height there
        void nearestOn(float const* v, double x, double y, double& distance, double& height)
        {
            double const ax = v[0];
            double const ay = v[1];
            double const bx = v[3];
            double const by = v[4];
            double const cx = v[6];
            double const cy = v[7];
            double const den = (by - cy) * (ax - cx) + (cx - bx) * (ay - cy);
            double const u = ((by - cy) * (x - cx) + (cx - bx) * (y - cy)) / den;
            double const w = ((cy - ay) * (x - cx) + (ax - cx) * (y - cy)) / den;
            if (u >= -1e-6 && w >= -1e-6 && u + w <= 1.0 + 1e-6)
            {
                distance = 0.0;
                height = u * v[2] + w * v[5] + (1.0 - u - w) * v[8];
                return;
            }
            distance = 1e300;
            height = 0.0;
            for (int e = 0; e < 3; ++e)
            {
                float const* const p = v + e * 3;
                float const* const q = v + (e + 1) % 3 * 3;
                double const dx = double(q[0]) - p[0];
                double const dy = double(q[1]) - p[1];
                double const len = dx * dx + dy * dy;
                double const t = std::clamp(len > 0.0 ? ((x - p[0]) * dx + (y - p[1]) * dy) / len : 0.0, 0.0, 1.0);
                double const d = std::hypot(x - p[0] - t * dx, y - p[1] - t * dy);
                if (d < distance)
                {
                    distance = d;
                    height = p[2] + t * (double(q[2]) - p[2]);
                }
            }
        }

        // Whether two triangles overlap in plan view (separating axes, touching counts): corners x, y at a stride
        bool overlap(float const* const a[3], float const* v)
        {
            double pa[3][2];
            double pb[3][2];
            for (int k = 0; k < 3; ++k)
            {
                pa[k][0] = a[k][0];
                pa[k][1] = a[k][1];
                pb[k][0] = v[k * 3];
                pb[k][1] = v[k * 3 + 1];
            }
            for (int s = 0; s < 2; ++s)
            {
                double const(*t)[2] = s ? pb : pa;
                for (int e = 0; e < 3; ++e)
                {
                    double const nx = t[(e + 1) % 3][1] - t[e][1];
                    double const ny = t[e][0] - t[(e + 1) % 3][0];
                    double a0 = 1e300;
                    double a1 = -1e300;
                    double b0 = 1e300;
                    double b1 = -1e300;
                    for (int k = 0; k < 3; ++k)
                    {
                        double const p = pa[k][0] * nx + pa[k][1] * ny;
                        double const q = pb[k][0] * nx + pb[k][1] * ny;
                        a0 = std::min(a0, p);
                        a1 = std::max(a1, p);
                        b0 = std::min(b0, q);
                        b1 = std::max(b1, q);
                    }
                    if (a1 < b0 - 1e-6 || b1 < a0 - 1e-6)
                        return false;
                }
            }
            return true;
        }

        // Whether two faces touch: a corner of one within `gap` of the other in plan view and `step` in height
        bool touches(float const* g, float const* h, double gap, double step)
        {
            for (int s = 0; s < 2; ++s)
            {
                float const* const p = s ? h : g;
                float const* const q = s ? g : h;
                for (int k = 0; k < 3; ++k)
                {
                    double d = 0.0;
                    double z = 0.0;
                    nearestOn(q, p[k * 3], p[k * 3 + 1], d, z);
                    if (d <= gap && std::fabs(z - p[k * 3 + 2]) <= step)
                        return true;
                }
            }
            return false;
        }

        // The cells of a grid a triangle's plan meets, column by column: each(cell)
        template <class Each>
        void cellsOf(std::int64_t nx, std::int64_t ny, double x0, double y0, double bin, float const* const t[3],
                     Each each)
        {
            double const eps = 1e-6;
            double const minX = std::min({ t[0][0], t[1][0], t[2][0] }) - eps;
            double const maxX = std::max({ t[0][0], t[1][0], t[2][0] }) + eps;
            auto const cell = [bin](double v, double origin, std::int64_t n)
            { return std::clamp<std::int64_t>(static_cast<std::int64_t>(std::floor((v - origin) / bin)), 0, n - 1); };
            for (std::int64_t ix = cell(minX, x0, nx); ix <= cell(maxX, x0, nx); ++ix)
            {
                double const sx0 = std::max(minX, x0 + double(ix) * bin);
                double const sx1 = std::min(maxX, x0 + double(ix + 1) * bin);
                double lo = 1e300;
                double hi = -1e300;
                for (int e = 0; e < 3; ++e)
                {
                    float const* const p = t[e];
                    float const* const q = t[(e + 1) % 3];
                    double const ex0 = std::min(p[0], q[0]);
                    double const ex1 = std::max(p[0], q[0]);
                    if (ex1 < sx0 - eps || ex0 > sx1 + eps)
                        continue;
                    if (ex1 - ex0 < 1e-9)
                    {
                        lo = std::min(lo, double(std::min(p[1], q[1])));
                        hi = std::max(hi, double(std::max(p[1], q[1])));
                        continue;
                    }
                    for (double const xs : { std::max(sx0, ex0), std::min(sx1, ex1) })
                    {
                        double const y = p[1] + (xs - p[0]) / (double(q[0]) - p[0]) * (double(q[1]) - p[1]);
                        lo = std::min(lo, y);
                        hi = std::max(hi, y);
                    }
                }
                if (lo > hi)
                    continue;
                for (std::int64_t iy = cell(lo - eps, y0, ny); iy <= cell(hi + eps, y0, ny); ++iy)
                    each(ix * ny + iy);
            }
        }
    } // namespace

    bool load(std::string const& set, int map, int tileX, int tileY, std::vector<Tile>& tiles, std::string& error)
    {
        tiles.clear();
        std::vector<std::uint8_t> bytes;
        for (int k = 0; k < 9; ++k)
        {
            // the tile first, then those round it
            int const xx = tileX + (k == 0 ? 0 : (k - 1 + (k > 4 ? 1 : 0)) / 3 - 1);
            int const yy = tileY + (k == 0 ? 0 : (k - 1 + (k > 4 ? 1 : 0)) % 3 - 1);
            std::string const path = set + "/faces/" + MeshFaces::fileName(map, xx, yy);
            std::string const cpath = set + "/classes/" + MeshClasses::fileName(map, xx, yy);
            Tile tile;
            tile.faces = std::make_shared<MeshFaces::FaceFile>();
            tile.classes = std::make_shared<MeshClasses::Classes>();
            std::string why;
            bool ok = bytesOf(path, bytes);
            if (!ok)
                why = path + ": missing";
            else if (!MeshFaces::parse(bytes.data(), bytes.size(), *tile.faces, why))
            {
                why = path + ": " + why;
                ok = false;
            }
            else if (!bytesOf(cpath, bytes))
            {
                why = cpath + ": missing";
                ok = false;
            }
            else if (!MeshClasses::parse(bytes.data(), bytes.size(), *tile.classes, why) ||
                     !MeshClasses::matches(*tile.classes, *tile.faces, why))
            {
                why = cpath + ": " + why;
                ok = false;
            }
            if (!ok && k == 0)
            {
                error = why;
                return false;
            }
            if (ok)
                tiles.push_back(std::move(tile));
        }
        return true;
    }

    std::int64_t FaceIndex::Grid::CellX(double x) const
    {
        return std::clamp<std::int64_t>(static_cast<std::int64_t>(std::floor((x - x0) / bin)), 0, nx - 1);
    }

    std::int64_t FaceIndex::Grid::CellY(double y) const
    {
        return std::clamp<std::int64_t>(static_cast<std::int64_t>(std::floor((y - y0) / bin)), 0, ny - 1);
    }

    void FaceIndex::Grid::Fill(std::vector<float> const& boxes, double minX, double minY, double maxX, double maxY,
                               double cell)
    {
        bin = cell;
        x0 = std::floor(minX / cell) * cell;
        y0 = std::floor(minY / cell) * cell;
        nx = std::max<std::int64_t>(1, static_cast<std::int64_t>(std::floor((maxX - x0) / cell)) + 1);
        ny = std::max<std::int64_t>(1, static_cast<std::int64_t>(std::floor((maxY - y0) / cell)) + 1);
        start.assign(static_cast<std::size_t>(nx * ny + 1), 0);
        std::size_t const n = boxes.size() / 4;
        for (int pass = 0; pass < 2; ++pass)
        {
            for (std::size_t i = 0; i < n; ++i)
            {
                float const* const b = &boxes[i * 4];
                if (b[2] < minX || b[0] > maxX || b[3] < minY || b[1] > maxY)
                    continue;
                for (std::int64_t ix = CellX(b[0]); ix <= CellX(b[2]); ++ix)
                {
                    for (std::int64_t iy = CellY(b[1]); iy <= CellY(b[3]); ++iy)
                    {
                        std::size_t const c = static_cast<std::size_t>(ix * ny + iy);
                        if (pass == 0)
                            ++start[c + 1];
                        else
                            items[start[c]++] = static_cast<std::uint32_t>(i);
                    }
                }
            }
            if (pass == 0)
            {
                for (std::size_t c = 1; c < start.size(); ++c)
                    start[c] += start[c - 1];
                items.assign(start.back(), 0);
            }
            else
            {
                // each cell's start was moved to its end: back one cell
                for (std::size_t c = start.size() - 1; c > 0; --c)
                    start[c] = start[c - 1];
                start[0] = 0;
            }
        }
    }

    bool FaceIndex::Build(std::vector<Tile> const& tiles, Stage const& stage, std::string& error, Params const& params)
    {
        params_ = params;
        if (tiles.empty() || tiles[0].faces->map != stage.map || tiles[0].faces->tileX != stage.tileX ||
            tiles[0].faces->tileY != stage.tileY)
        {
            error = "the face file is not the stage's tile";
            return false;
        }
        std::string const& fields = tiles[0].classes->fields;
        gap_ = paramOf(fields, "gap", 0.3) + 0.02;
        step_ = paramOf(fields, "step", 0.5) + 0.1;
        counts = Counts();
        counts.files = static_cast<std::uint32_t>(tiles.size());
        double minX = 1e300;
        double minY = 1e300;
        double maxX = -1e300;
        double maxY = -1e300;
        for (std::size_t i = 0; i + 2 < stage.points.size(); i += 3)
        {
            minX = std::min(minX, double(stage.points[i]));
            maxX = std::max(maxX, double(stage.points[i]));
            minY = std::min(minY, double(stage.points[i + 1]));
            maxY = std::max(maxY, double(stage.points[i + 1]));
        }
        double const pad = params_.reach + gap_ + params_.bin;
        minX -= pad;
        minY -= pad;
        maxX += pad;
        maxY += pad;

        faces_.clear();
        std::vector<std::vector<std::uint32_t>> globalOf(tiles.size());
        std::vector<float> boxes[2];
        std::vector<std::uint32_t> ids[2];
        for (std::size_t f = 0; f < tiles.size(); ++f)
        {
            MeshFaces::FaceFile const& ff = *tiles[f].faces;
            MeshClasses::Classes const& cc = *tiles[f].classes;
            globalOf[f].assign(ff.Faces(), MeshTriangles::NO_CELL);
            for (std::size_t i = 0; i < ff.Faces(); ++i)
            {
                std::uint8_t const cls = cc.cls[i];
                int const kind = cls == MeshFaces::CLASS_FLOOR ? 0 : cls == MeshFaces::CLASS_STEEP ? 1 : -1;
                if (kind < 0 || (ff.flags[i] & MeshFaces::FLAG_UNDER_LIQUID))
                    continue;
                Face face;
                for (int k = 0; k < 3; ++k)
                    for (int d = 0; d < 3; ++d)
                        face.v[k * 3 + d] = ff.points[ff.tris[i * 3 + k] * 3ull + d];
                double const cross = (double(face.v[3]) - face.v[0]) * (double(face.v[7]) - face.v[1]) -
                                     (double(face.v[4]) - face.v[1]) * (double(face.v[6]) - face.v[0]);
                if (cross <= 1e-9)
                    continue; // it does not look up
                face.box[0] = std::min({ face.v[0], face.v[3], face.v[6] });
                face.box[1] = std::min({ face.v[1], face.v[4], face.v[7] });
                face.box[2] = std::max({ face.v[0], face.v[3], face.v[6] });
                face.box[3] = std::max({ face.v[1], face.v[4], face.v[7] });
                if (face.box[2] < minX || face.box[0] > maxX || face.box[3] < minY || face.box[1] > maxY)
                    continue;
                face.file = static_cast<std::uint32_t>(f);
                globalOf[f][i] = static_cast<std::uint32_t>(faces_.size());
                boxes[kind].insert(boxes[kind].end(), std::begin(face.box), std::end(face.box));
                ids[kind].push_back(static_cast<std::uint32_t>(faces_.size()));
                faces_.push_back(face);
            }
        }
        for (int kind = 0; kind < 2; ++kind)
        {
            byKind_[kind].Fill(boxes[kind], minX, minY, maxX, maxY, params_.bin);
            for (std::uint32_t& item : byKind_[kind].items)
                item = ids[kind][item];
        }

        // the joins of every file read between two faces read
        std::vector<std::pair<std::uint32_t, std::uint32_t>> pairs;
        auto globalFace = [&](std::uint32_t owner, std::uint32_t face)
        {
            for (std::size_t f = 0; f < tiles.size(); ++f)
            {
                MeshFaces::FaceFile const& ff = *tiles[f].faces;
                if (MeshFaces::terrainOwner(ff.tileX, ff.tileY) == owner)
                    return face < globalOf[f].size() ? globalOf[f][face] : MeshTriangles::NO_CELL;
            }
            return MeshTriangles::NO_CELL;
        };
        for (Tile const& tile : tiles)
        {
            for (MeshClasses::Join const& j : tile.classes->joins)
            {
                std::uint32_t const lower = globalFace(j.lowerOwner, j.lowerFace);
                std::uint32_t const upper = globalFace(j.upperOwner, j.upperFace);
                if (lower == MeshTriangles::NO_CELL || upper == MeshTriangles::NO_CELL)
                    continue;
                pairs.push_back({ lower, upper });
                pairs.push_back({ upper, lower });
            }
        }
        std::sort(pairs.begin(), pairs.end());
        pairs.erase(std::unique(pairs.begin(), pairs.end()), pairs.end());
        joinStart_.assign(faces_.size() + 1, 0);
        joinTo_.clear();
        for (auto const& [from, to] : pairs)
        {
            ++joinStart_[from + 1];
            joinTo_.push_back(to);
        }
        for (std::size_t i = 1; i < joinStart_.size(); ++i)
            joinStart_[i] += joinStart_[i - 1];

        state_.assign(faces_.size(), 0);
        pieces_.assign(stage.pieces.size(), PieceData());
        own_.clear();
        placeXY_.clear();
        heights_.clear();
        heightStart_.assign(1, 0);
        return true;
    }

    void FaceIndex::Prepare(std::uint32_t piece, Stage const& stage, std::vector<std::uint32_t> const& tris)
    {
        // a place that becomes a point lies on the stage's lattice (x, y in half cells, z in cell heights) as the
        // tiles stage needs it; none where the stage names no cell
        double const half = MeshStage::param(stage, "cell", 0.0) * 0.5;
        double const cellHeight = MeshStage::param(stage, "cellHeight", 0.0);
        auto const snap = [](double v, double step) -> float
        { return static_cast<float>(step > 0.0 ? std::llround(v / step) * step : v); };
        if (piece >= pieces_.size())
            pieces_.resize(piece + 1);
        PieceData& pd = pieces_[piece];
        pd = PieceData();
        pd.placeFirst = static_cast<std::uint32_t>(Places());
        pd.ownFirst = static_cast<std::uint32_t>(own_.size());
        std::uint32_t const area = piece < stage.pieces.size() ? stage.pieces[piece].area : 0;
        int const kind = area == AREA_GROUND ? 0 : area == AREA_STEEP ? 1 : -1;
        if (kind < 0)
        {
            ++counts.noClass;
            return;
        }
        pd.kind = kind;
        ++counts.pieces;
        Grid const& grid = byKind_[kind];
        auto at = [&stage](std::uint32_t i) { return &stage.points[i * std::size_t(3)]; };

        // the faces under the piece's triangles
        touched_.clear();
        for (std::size_t k = 0; k + 2 < tris.size(); k += 3)
        {
            float const* const t[3] = { at(tris[k]), at(tris[k + 1]), at(tris[k + 2]) };
            cellsOf(grid.nx, grid.ny, grid.x0, grid.y0, grid.bin, t,
                    [&](std::int64_t c)
                    {
                        for (std::uint32_t s = grid.start[c]; s < grid.start[c + 1]; ++s)
                        {
                            std::uint32_t const f = grid.items[s];
                            if (state_[f] || !overlap(t, faces_[f].v))
                                continue;
                            state_[f] = 1;
                            touched_.push_back(f);
                        }
                    });
        }

        // own: from the faces the border points lie on, face to touching or joined face
        std::vector<std::uint32_t> queue;
        auto take = [&](std::uint32_t f)
        {
            state_[f] = 2;
            queue.push_back(f);
        };
        double const hold = params_.hold;
        for (auto const& loop : stage.pieces[piece].loops)
        {
            for (std::uint32_t const i : loop)
            {
                float const* const p = at(i);
                for (std::int64_t ix = grid.CellX(p[0] - hold); ix <= grid.CellX(p[0] + hold); ++ix)
                {
                    for (std::int64_t iy = grid.CellY(p[1] - hold); iy <= grid.CellY(p[1] + hold); ++iy)
                    {
                        std::int64_t const c = ix * grid.ny + iy;
                        for (std::uint32_t s = grid.start[c]; s < grid.start[c + 1]; ++s)
                        {
                            std::uint32_t const f = grid.items[s];
                            if (state_[f] != 1)
                                continue;
                            double d = 0.0;
                            double h = 0.0;
                            nearestOn(faces_[f].v, p[0], p[1], d, h);
                            if (d <= hold && std::fabs(h - p[2]) <= params_.seed)
                                take(f);
                        }
                    }
                }
            }
        }
        while (!queue.empty())
        {
            std::uint32_t const h = queue.back();
            queue.pop_back();
            for (std::uint32_t s = joinStart_[h]; s < joinStart_[h + 1]; ++s)
                if (state_[joinTo_[s]] == 1)
                    take(joinTo_[s]);
            Face const& fh = faces_[h];
            for (std::int64_t ix = grid.CellX(fh.box[0] - gap_); ix <= grid.CellX(fh.box[2] + gap_); ++ix)
            {
                for (std::int64_t iy = grid.CellY(fh.box[1] - gap_); iy <= grid.CellY(fh.box[3] + gap_); ++iy)
                {
                    std::int64_t const c = ix * grid.ny + iy;
                    for (std::uint32_t s = grid.start[c]; s < grid.start[c + 1]; ++s)
                    {
                        std::uint32_t const g = grid.items[s];
                        if (state_[g] == 1 && touches(faces_[g].v, fh.v, gap_, step_))
                            take(g);
                    }
                }
            }
        }
        std::vector<std::uint32_t> own;
        for (std::uint32_t const f : touched_)
            if (state_[f] == 2)
                own.push_back(f);
        if (own.empty() && !touched_.empty())
        {
            // no border point on a face of its class (straightened off it): every face under it, the fit choosing
            ++counts.unseeded;
            double area2 = 0.0;
            for (std::size_t k = 0; k + 2 < tris.size(); k += 3)
            {
                float const* const a = at(tris[k]);
                float const* const b = at(tris[k + 1]);
                float const* const c = at(tris[k + 2]);
                area2 += std::fabs((double(b[0]) - a[0]) * (double(c[1]) - a[1]) -
                                   (double(b[1]) - a[1]) * (double(c[0]) - a[0]));
            }
            counts.unseededArea += area2 * 0.5;
            if (counts.unseededFirst.empty() && !stage.pieces[piece].loops.empty())
            {
                float const* const p = at(stage.pieces[piece].loops[0][0]);
                counts.unseededFirst = placeText(p[0], p[1], p[2]);
            }
            for (std::uint32_t const f : touched_)
                state_[f] = 2;
            own = touched_;
        }
        std::sort(own.begin(), own.end());
        own_.insert(own_.end(), own.begin(), own.end());
        pd.ownCount = static_cast<std::uint32_t>(own.size());
        counts.ownFaces += own.size();
        for (std::uint32_t const f : own)
            counts.neighbourFaces += faces_[f].file != 0 ? 1 : 0;

        // the places: the own faces' corners, welded within hold, each with the heights of its own faces there
        struct Corner
        {
            float x;
            float y;
            float z;
            bool operator<(Corner const& o) const { return x != o.x ? x < o.x : y != o.y ? y < o.y : z < o.z; }
            bool operator==(Corner const& o) const { return x == o.x && y == o.y && z == o.z; }
        };
        std::vector<Corner> corners;
        corners.reserve(own.size() * 3);
        for (std::uint32_t const f : own)
            for (int k = 0; k < 3; ++k)
                corners.push_back({ faces_[f].v[k * 3], faces_[f].v[k * 3 + 1], faces_[f].v[k * 3 + 2] });
        std::sort(corners.begin(), corners.end());
        corners.erase(std::unique(corners.begin(), corners.end()), corners.end());
        std::unordered_map<std::int64_t, std::vector<std::uint32_t>> kept; // places by cells of `hold`
        auto key = [](std::int64_t ix, std::int64_t iy) { return ix * 4194304 + iy; };
        double minX = 1e300;
        double minY = 1e300;
        double maxX = -1e300;
        double maxY = -1e300;
        std::vector<float> found;
        for (Corner const& corner : corners)
        {
            std::int64_t const cx = static_cast<std::int64_t>(std::floor(corner.x / hold));
            std::int64_t const cy = static_cast<std::int64_t>(std::floor(corner.y / hold));
            bool close = false;
            for (std::int64_t ix = cx - 1; ix <= cx + 1 && !close; ++ix)
            {
                for (std::int64_t iy = cy - 1; iy <= cy + 1 && !close; ++iy)
                {
                    auto const it = kept.find(key(ix, iy));
                    if (it == kept.end())
                        continue;
                    for (std::uint32_t const q : it->second)
                        close = close || std::hypot(double(placeXY_[q * 2ull]) - corner.x,
                                                    double(placeXY_[q * 2ull + 1]) - corner.y) <= hold;
                }
            }
            if (close)
            {
                ++counts.welded;
                continue;
            }
            std::uint32_t const place = static_cast<std::uint32_t>(Places());
            kept[key(cx, cy)].push_back(place);
            placeXY_.insert(placeXY_.end(), { snap(corner.x, half), snap(corner.y, half) });
            found.assign(1, corner.z);
            for (std::int64_t ix = grid.CellX(corner.x - hold); ix <= grid.CellX(corner.x + hold); ++ix)
            {
                for (std::int64_t iy = grid.CellY(corner.y - hold); iy <= grid.CellY(corner.y + hold); ++iy)
                {
                    std::int64_t const c = ix * grid.ny + iy;
                    for (std::uint32_t s = grid.start[c]; s < grid.start[c + 1]; ++s)
                    {
                        std::uint32_t const f = grid.items[s];
                        if (state_[f] != 2)
                            continue;
                        double d = 0.0;
                        double h = 0.0;
                        nearestOn(faces_[f].v, corner.x, corner.y, d, h);
                        if (d > hold)
                            continue;
                        bool known = false;
                        for (float const z : found)
                            known = known || std::fabs(z - h) <= 1e-3;
                        if (!known)
                            found.push_back(static_cast<float>(h));
                    }
                }
            }
            std::sort(found.begin() + 1, found.end());
            counts.layered += found.size() > 1 ? 1 : 0;
            for (float& z : found)
                z = snap(z, cellHeight);
            heights_.insert(heights_.end(), found.begin(), found.end());
            heightStart_.push_back(static_cast<std::uint32_t>(heights_.size()));
            minX = std::min(minX, double(corner.x));
            minY = std::min(minY, double(corner.y));
            maxX = std::max(maxX, double(corner.x));
            maxY = std::max(maxY, double(corner.y));
        }
        pd.placeCount = static_cast<std::uint32_t>(Places()) - pd.placeFirst;
        counts.places += pd.placeCount;
        if (pd.placeCount)
        {
            std::vector<float> boxes;
            boxes.reserve(pd.placeCount * 4ull);
            for (std::uint32_t q = pd.placeFirst; q < pd.placeFirst + pd.placeCount; ++q)
                boxes.insert(boxes.end(), { placeXY_[q * 2ull], placeXY_[q * 2ull + 1], placeXY_[q * 2ull],
                                            placeXY_[q * 2ull + 1] });
            pd.grid.Fill(boxes, minX, minY, maxX, maxY, params_.bin);
            for (std::uint32_t& item : pd.grid.items)
                item += pd.placeFirst;
        }
        for (std::uint32_t const f : touched_)
            state_[f] = 0;
    }

    bool FaceIndex::Rows(std::uint32_t piece) const { return piece < pieces_.size() && pieces_[piece].placeCount > 0; }

    void FaceIndex::Judge(std::uint32_t piece, float const* a, float const* b, float const* c, bool const border[3],
                          std::vector<JudgedCell>& out) const
    {
        out.clear();
        if (!Rows(piece))
            return;
        Grid const& grid = pieces_[piece].grid;
        float const* const corner[3] = { a, b, c };
        double const minX = std::min({ a[0], b[0], c[0] });
        double const maxX = std::max({ a[0], b[0], c[0] });
        double const minY = std::min({ a[1], b[1], c[1] });
        double const maxY = std::max({ a[1], b[1], c[1] });
        for (std::int64_t ix = grid.CellX(minX); ix <= grid.CellX(maxX); ++ix)
        {
            for (std::int64_t iy = grid.CellY(minY); iy <= grid.CellY(maxY); ++iy)
            {
                std::int64_t const cell = ix * grid.ny + iy;
                for (std::uint32_t s = grid.start[cell]; s < grid.start[cell + 1]; ++s)
                {
                    std::uint32_t const q = grid.items[s];
                    float const place[2] = { placeXY_[q * 2ull], placeXY_[q * 2ull + 1] };
                    if (place[0] < minX || place[0] > maxX || place[1] < minY || place[1] > maxY)
                        continue;
                    int side[3];
                    side[0] = MeshStage::orient2d(a, b, place);
                    if (side[0] < 0)
                        continue;
                    side[1] = MeshStage::orient2d(b, c, place);
                    if (side[1] < 0)
                        continue;
                    side[2] = MeshStage::orient2d(c, a, place);
                    if (side[2] < 0)
                        continue;
                    JudgedCell j;
                    j.slot = q;
                    j.row = 0;
                    j.col = 0;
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
                            float const* const r = corner[(e + 1) % 3];
                            double const x = place[0];
                            double const y = place[1];
                            double const area = (p[0] - x) * (r[1] - y) - (r[0] - x) * (p[1] - y);
                            if (area < MeshTriangles::THIN_AREA && !MeshTriangles::fileTakes(p, r, place))
                            {
                                j.exempt = 1;
                                j.index = static_cast<std::uint8_t>(e);
                            }
                        }
                    }
                    double const surface = MeshTriangles::surfaceAt(a, b, c, place);
                    j.error = 1e300;
                    for (std::uint32_t h = heightStart_[q]; h < heightStart_[q + 1]; ++h)
                    {
                        double const error = std::fabs(surface - heights_[h]);
                        if (error < j.error)
                        {
                            j.error = error;
                            j.height = heights_[h];
                        }
                    }
                    out.push_back(j);
                }
            }
        }
    }

    void FaceIndex::PlaceXY(std::uint32_t slot, std::int32_t, std::int32_t, float out[2]) const
    {
        out[0] = placeXY_[slot * 2ull];
        out[1] = placeXY_[slot * 2ull + 1];
    }

    bool FaceIndex::Near(std::uint32_t piece, double x, double y) const
    {
        if (piece >= pieces_.size() || pieces_[piece].kind < 0)
            return false;
        PieceData const& pd = pieces_[piece];
        Grid const& grid = byKind_[pd.kind];
        auto const first = own_.begin() + pd.ownFirst;
        auto const last = first + pd.ownCount;
        double const reach = params_.reach;
        for (std::int64_t ix = grid.CellX(x - reach); ix <= grid.CellX(x + reach); ++ix)
        {
            for (std::int64_t iy = grid.CellY(y - reach); iy <= grid.CellY(y + reach); ++iy)
            {
                std::int64_t const c = ix * grid.ny + iy;
                for (std::uint32_t s = grid.start[c]; s < grid.start[c + 1]; ++s)
                {
                    std::uint32_t const f = grid.items[s];
                    if (!std::binary_search(first, last, f))
                        continue;
                    double d = 0.0;
                    double h = 0.0;
                    nearestOn(faces_[f].v, x, y, d, h);
                    if (d <= reach)
                        return true;
                }
            }
        }
        return false;
    }

    std::string FaceIndex::Json(Cover const& cover) const
    {
        auto number = [](double v)
        {
            char text[32];
            std::snprintf(text, sizeof(text), "%.3f", v);
            return std::string(text);
        };
        return "{\"pieces\":" + std::to_string(counts.pieces) + ",\"noClass\":" + std::to_string(counts.noClass) +
               ",\"unseeded\":" + std::to_string(counts.unseeded) + ",\"unseededArea\":" + number(counts.unseededArea) +
               ",\"unseededFirst\":\"" + counts.unseededFirst + "\",\"ownFaces\":" + std::to_string(counts.ownFaces) +
               ",\"neighbourFaces\":" + std::to_string(counts.neighbourFaces) +
               ",\"places\":" + std::to_string(counts.places) + ",\"welded\":" + std::to_string(counts.welded) +
               ",\"layered\":" + std::to_string(counts.layered) + ",\"files\":" + std::to_string(counts.files) +
               ",\"noFace\":" + std::to_string(cover.noFace) + ",\"noFaceArea\":" + number(cover.noFaceArea) +
               ",\"noFaceFirst\":\"" + cover.noFaceFirst + "\",\"params\":{\"hold\":" + number(params_.hold) +
               ",\"seed\":" + number(params_.seed) + ",\"reach\":" + number(params_.reach) +
               ",\"gap\":" + number(gap_) + ",\"step\":" + number(step_) + "}}";
    }

    FloorCheck checkFaces(Stage const& tri, FaceIndex const& index, double tolerance, Cover& cover)
    {
        FloorCheck c;
        c.tolerance = tolerance;
        cover = Cover();
        auto fault = [&c](std::uint64_t& counter, std::string const& what)
        {
            ++counter;
            if (c.first.empty())
                c.first = what;
        };
        std::size_t const n = tri.flags.size();
        std::size_t const pieces = tri.pieces.size();
        auto areaOf = [&tri](std::uint32_t piece) { return std::min<std::uint32_t>(tri.pieces[piece].area, 16); };
        std::vector<std::uint8_t> onLoop(n, 0);
        std::vector<std::pair<std::uint32_t, std::uint64_t>> segments; // piece, the two ends
        auto pairOf = [](std::uint32_t i, std::uint32_t j)
        { return (std::uint64_t(std::min(i, j)) << 32) | std::max(i, j); };
        for (std::uint32_t p = 0; p < pieces; ++p)
        {
            for (auto const& loop : tri.pieces[p].loops)
            {
                c.byArea[areaOf(p)].loopPoints += loop.size();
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
                    segments.push_back({ p, pairOf(i, j) });
                }
            }
        }
        std::sort(segments.begin(), segments.end());
        std::vector<std::uint8_t> seen(index.Places(), 0);
        std::vector<std::uint8_t> placed(n, 0);
        std::vector<std::uint32_t> innerOf(n, MeshTriangles::NO_CELL); // an inner point's piece
        std::vector<JudgedCell> judged;
        for (std::size_t k = 0; k < tri.triPiece.size(); ++k)
        {
            std::uint32_t const p = tri.triPiece[k];
            std::uint32_t const idx[3] = { tri.tris[k * 3], tri.tris[k * 3 + 1], tri.tris[k * 3 + 2] };
            if (p >= pieces || idx[0] >= n || idx[1] >= n || idx[2] >= n)
            {
                fault(c.structure, "triangle " + std::to_string(k) + " names a piece or a point the stage has not");
                continue;
            }
            MeshTriangles::FloorArea& area = c.byArea[areaOf(p)];
            ++area.triangles;
            if (!index.Judged(p))
                continue;
            float const* const q[3] = { &tri.points[idx[0] * 3ull], &tri.points[idx[1] * 3ull],
                                        &tri.points[idx[2] * 3ull] };
            bool border[3];
            for (int e = 0; e < 3; ++e)
            {
                border[e] = std::binary_search(segments.begin(), segments.end(),
                                               std::make_pair(p, pairOf(idx[e], idx[(e + 1) % 3])));
                if (!onLoop[idx[e]])
                    innerOf[idx[e]] = p;
            }
            double const cx = (double(q[0][0]) + q[1][0] + q[2][0]) / 3.0;
            double const cy = (double(q[0][1]) + q[1][1] + q[2][1]) / 3.0;
            if (!index.Near(p, cx, cy))
            {
                ++cover.noFace;
                cover.noFaceArea += 0.5 * std::fabs((double(q[1][0]) - q[0][0]) * (double(q[2][1]) - q[0][1]) -
                                                    (double(q[1][1]) - q[0][1]) * (double(q[2][0]) - q[0][0]));
                if (cover.noFaceFirst.empty())
                    cover.noFaceFirst = placeText(cx, cy, (double(q[0][2]) + q[1][2] + q[2][2]) / 3.0);
            }
            index.Judge(p, q[0], q[1], q[2], border, judged);
            for (JudgedCell const& j : judged)
            {
                bool const atLoop = j.where == 2 && onLoop[idx[j.index]];
                if (j.where == 2 && !atLoop && j.error <= 1e-6)
                    placed[idx[j.index]] = 1;
                bool const exempt = j.exempt || atLoop;
                bool const first = !seen[j.slot];
                seen[j.slot] = 1;
                if (exempt)
                {
                    if (first)
                    {
                        ++c.exempt;
                        ++area.exempt;
                        c.exemptThin += j.where == 0 ? 1 : 0;
                    }
                    if (j.error > tolerance && first)
                        ++c.exemptOver;
                    c.exemptMax = std::max(c.exemptMax, j.error);
                    area.exemptMax = std::max(area.exemptMax, j.error);
                    continue;
                }
                if (first)
                {
                    ++c.judged;
                    ++area.judged;
                    c.error.Add(j.error);
                }
                area.max = std::max(area.max, j.error);
                if (j.error > tolerance)
                {
                    float xy[2];
                    index.PlaceXY(j.slot, 0, 0, xy);
                    ++area.over;
                    fault(c.over, "piece " + std::to_string(p) + ": the place " + placeText(xy[0], xy[1], j.height) +
                                      " lies " + std::to_string(j.error) + " yd from its triangle");
                    for (std::uint32_t const i : idx)
                        if (c.blame.size() < 100000)
                            c.blame.push_back(i);
                }
            }
        }
        for (std::uint32_t i = 0; i < n; ++i)
        {
            if (innerOf[i] == MeshTriangles::NO_CELL)
                continue;
            ++c.innerPoints;
            ++c.byArea[areaOf(innerOf[i])].innerPoints;
            if (!placed[i])
                fault(c.misplaced,
                      "the inner point " +
                          placeText(tri.points[i * 3ull], tri.points[i * 3ull + 1], tri.points[i * 3ull + 2]) +
                          " is at no place of its piece with one of its heights");
        }
        return c;
    }
} // namespace MMAP::MeshFaceHeights
