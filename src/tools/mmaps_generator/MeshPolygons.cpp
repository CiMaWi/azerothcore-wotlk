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

// The merge of stage 4 (MeshPolygons.h). The join of two convex polygons across a shared edge is convex when both
// corners at the edge's ends still turn left or go straight on (Recast's rcBuildPolyMesh weighs its joins the same
// way, longest shared edge first); the other corners keep their turns. The polygons' own check, which assumes
// nothing of this, is MeshPolygonsCheck.cpp.

#include "MeshPolygons.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <iterator>
#include <queue>
#include <unordered_map>
#include <unordered_set>

namespace MMAP::MeshPolygons
{
    using MeshStage::FloorHeights;
    using MeshStage::Stage;
    using MeshTriangles::FloorIndex;
    using MeshTriangles::HeightIndex;
    using MeshTriangles::JudgedCell;

    namespace
    {
        constexpr std::uint32_t NONE = 0xffffffffu;
        constexpr double HAIR = 0.002; // yd: a right turn this close to its neighbours' line is float32's jitter

        std::uint64_t edgeKey(std::uint32_t from, std::uint32_t to)
        {
            return (static_cast<std::uint64_t>(from) << 32) | to;
        }

        // twice the area of a cycle as the stage file's writer judges it (MeshStage.cpp, area2)
        double fileArea2(std::vector<float> const& points, std::vector<std::uint32_t> const& idx)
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

        // a corner's turn as the stage file's reader judges it (MeshStage.cpp, parse): it refuses one below 0
        double readerTurn(float const* a, float const* b, float const* d)
        {
            return (double(b[0]) - a[0]) * (double(d[1]) - b[1]) - (double(b[1]) - a[1]) * (double(d[0]) - b[0]);
        }

        int sign(float from, float to)
        {
            return (to > from) - (to < from);
        }

        // a -> b -> c on one line: whether c lies back the way it came
        bool backwards(float const* a, float const* b, float const* c)
        {
            return sign(a[0], b[0]) * sign(b[0], c[0]) < 0 || sign(a[1], b[1]) * sign(b[1], c[1]) < 0;
        }

        struct FanKey
        {
            std::uint32_t a;
            std::uint32_t b;
            std::uint32_t c;

            bool operator==(FanKey const& o) const { return a == o.a && b == o.b && c == o.c; }
        };

        struct FanHash
        {
            std::size_t operator()(FanKey const& k) const
            {
                std::uint64_t h = k.a * 0x9e3779b97f4a7c15ull;
                h = (h ^ (h >> 29) ^ k.b) * 0xbf58476d1ce4e5b9ull;
                h = (h ^ (h >> 31) ^ k.c) * 0x94d049bb133111ebull;
                return static_cast<std::size_t>(h ^ (h >> 32));
            }
        };

        struct Polygon
        {
            std::vector<std::uint32_t> corners; // corners[0] is corner 0
            bool alive = true;
        };

        struct Candidate
        {
            double length2;  // the shared edge's length, squared
            std::uint32_t lo; // its points
            std::uint32_t hi;
            std::uint32_t p; // the two polygons
            std::uint32_t q;
        };

        // the heap's order: the longest edge first, then by points and polygons (the same input, the same joins)
        struct Later
        {
            bool operator()(Candidate const& x, Candidate const& y) const
            {
                if (x.length2 != y.length2)
                    return x.length2 < y.length2;
                if (x.lo != y.lo)
                    return x.lo > y.lo;
                if (x.hi != y.hi)
                    return x.hi > y.hi;
                return x.p != y.p ? x.p > y.p : x.q > y.q;
            }
        };

        class Merger
        {
        public:
            Merger(Stage const& st, HeightIndex const& index, std::vector<std::uint8_t> const& onLoop, double tolerance,
                   std::size_t cap, MergeCounts& counts)
                : st_(st), index_(index), onLoop_(onLoop), tolerance_(tolerance), cap_(cap), counts_(counts),
                  stamp_(st.flags.size(), 0)
            {
            }

            // a piece's triangles (indices into the stage's tris) merged; its polygons appended to `out`
            void Piece(std::uint32_t piece, std::vector<std::uint32_t> const& triangles,
                       std::vector<MeshStage::Poly>& out)
            {
                piece_ = piece;
                polys_.clear();
                owner_.clear();
                segments_.clear();
                cache_.clear();
                heap_ = {};
                for (auto const& loop : st_.pieces[piece].loops)
                    for (std::size_t k = 0; k < loop.size(); ++k)
                        segments_.insert(undirected(loop[k], loop[(k + 1) % loop.size()]));
                for (std::uint32_t const t : triangles)
                {
                    Polygon poly;
                    poly.corners.assign(st_.tris.begin() + t * 3ull, st_.tris.begin() + t * 3ull + 3);
                    std::uint32_t const id = static_cast<std::uint32_t>(polys_.size());
                    for (int e = 0; e < 3; ++e)
                        owner_[edgeKey(poly.corners[e], poly.corners[(e + 1) % 3])] = id;
                    polys_.push_back(std::move(poly));
                }
                for (std::uint32_t id = 0; id < polys_.size(); ++id)
                    Offer(id, true);
                while (!heap_.empty())
                {
                    Candidate const c = heap_.top();
                    heap_.pop();
                    if (polys_[c.p].alive && polys_[c.q].alive)
                        Join(c);
                }
                for (Polygon const& poly : polys_)
                    if (poly.alive)
                        out.push_back({ piece, poly.corners });
            }

        private:
            float const* At(std::uint32_t i) const { return &st_.points[i * 3ull]; }
            static std::uint64_t undirected(std::uint32_t i, std::uint32_t j)
            {
                return edgeKey(std::min(i, j), std::max(i, j));
            }
            bool Border(std::uint32_t i, std::uint32_t j) const { return segments_.count(undirected(i, j)) != 0; }

            // Whether the triangle's surface lies within the tolerance of its judged cells (a verdict is kept for
            // the piece)
            bool Verdict(std::uint32_t a, std::uint32_t b, std::uint32_t c)
            {
                FanKey key = { a, b, c };
                if (b < key.a && b < c)
                    key = { b, c, a };
                else if (c < key.a && c < b)
                    key = { c, a, b };
                auto const it = cache_.find(key);
                if (it != cache_.end())
                    return it->second != 0;
                bool const border[3] = { Border(a, b), Border(b, c), Border(c, a) };
                std::uint32_t const q[3] = { a, b, c };
                index_.Judge(piece_, At(a), At(b), At(c), border, cells_);
                ++counts_.fans;
                counts_.scanned += cells_.size();
                bool fits = true;
                for (JudgedCell const& cell : cells_)
                {
                    if (cell.where == 2 ? onLoop_[q[cell.index]] != 0 : cell.exempt != 0)
                        continue;
                    fits = fits && cell.error <= tolerance_;
                }
                cache_[key] = fits ? 1 : 0;
                return fits;
            }

            // the polygons across the edges of polygon `id` that are no loop segment
            void Offer(std::uint32_t id, bool first)
            {
                std::vector<std::uint32_t> const& c = polys_[id].corners;
                for (std::size_t k = 0; k < c.size(); ++k)
                {
                    std::uint32_t const x = c[k];
                    std::uint32_t const y = c[(k + 1) % c.size()];
                    if (Border(x, y))
                        continue;
                    auto const it = owner_.find(edgeKey(y, x));
                    if (it == owner_.end() || !polys_[it->second].alive || (first && it->second < id))
                        continue;
                    double const dx = static_cast<double>(At(y)[0]) - At(x)[0];
                    double const dy = static_cast<double>(At(y)[1]) - At(x)[1];
                    heap_.push({ dx * dx + dy * dy, std::min(x, y), std::max(x, y), id, it->second });
                }
            }

            // every fan triangle from corner s has an area, exactly and in the file's arithmetic
            bool Areas(std::vector<std::uint32_t> const& c, std::size_t s) const
            {
                std::size_t const n = c.size();
                for (std::size_t j = 2; j < n; ++j)
                {
                    float const* const a = At(c[s]);
                    float const* const b = At(c[(s + j - 1) % n]);
                    float const* const d = At(c[(s + j) % n]);
                    if (MeshTriangles::orient2d(a, b, d) <= 0 || !MeshTriangles::fileTakes(a, b, d))
                        return false;
                }
                return true;
            }

            bool Fits(std::vector<std::uint32_t> const& c, std::size_t s)
            {
                std::size_t const n = c.size();
                for (std::size_t j = 2; j < n; ++j)
                    if (!Verdict(c[s], c[(s + j - 1) % n], c[(s + j) % n]))
                        return false;
                return true;
            }

            // the corner at `at` of the joined polygon: false (counted) where it turns right or folds back
            bool Turns(std::size_t at)
            {
                std::size_t const n = merged_.size();
                float const* const a = At(merged_[(at + n - 1) % n]);
                float const* const b = At(merged_[at]);
                float const* const d = At(merged_[(at + 1) % n]);
                int const turn = MeshTriangles::orient2d(a, b, d);
                if (turn > 0 || (turn == 0 && !backwards(a, b, d)))
                    return true;
                ++counts_.turn;
                double const dx = static_cast<double>(d[0]) - a[0];
                double const dy = static_cast<double>(d[1]) - a[1];
                double const length = std::sqrt(dx * dx + dy * dy);
                double const off = std::fabs(dx * (static_cast<double>(b[1]) - a[1]) -
                                             dy * (static_cast<double>(b[0]) - a[0]));
                if (turn < 0 && length > 0.0 && off / length < HAIR)
                    ++counts_.turnHair;
                return false;
            }

            // the corner at `at` is straight between three points of the tile's edge: the polygon would hold two
            // edges on one tile side, and Detour links one edge per polygon there (findConnectingPolys)
            bool TileLine(std::size_t at) const
            {
                std::size_t const n = merged_.size();
                std::uint32_t const a = merged_[(at + n - 1) % n];
                std::uint32_t const b = merged_[at];
                std::uint32_t const d = merged_[(at + 1) % n];
                auto const edge = [this](std::uint32_t i) { return (st_.flags[i] & MeshStage::POINT_TILE_EDGE) != 0; };
                return edge(a) && edge(b) && edge(d) && MeshTriangles::orient2d(At(a), At(b), At(d)) == 0;
            }

            void Join(Candidate const& cand)
            {
                // P grows: the one of more corners (the older on a tie)
                std::uint32_t pid = cand.p;
                std::uint32_t qid = cand.q;
                if (polys_[qid].corners.size() > polys_[pid].corners.size() ||
                    (polys_[qid].corners.size() == polys_[pid].corners.size() && qid < pid))
                    std::swap(pid, qid);
                std::vector<std::uint32_t> const& P = polys_[pid].corners;
                std::vector<std::uint32_t> const& Q = polys_[qid].corners;
                std::size_t const np = P.size();
                std::size_t const nq = Q.size();
                std::size_t i = 0; // P runs a -> b at i
                while (i < np && !((P[i] == cand.lo || P[i] == cand.hi) &&
                                   (P[(i + 1) % np] == cand.lo || P[(i + 1) % np] == cand.hi)))
                    ++i;
                std::size_t j = 0; // Q runs b -> a at j
                while (j < nq && !(Q[j] == P[(i + 1) % np] && Q[(j + 1) % nq] == P[i]))
                    ++j;
                if (i == np || j == nq)
                    return; // not neighbours (cannot happen: the owners say they are)
                ++counts_.tries;
                // b, round P to a, then Q's corners after a up to b
                merged_.clear();
                for (std::size_t k = 1; k <= np; ++k)
                    merged_.push_back(P[(i + k) % np]);
                for (std::size_t k = 2; k < nq; ++k)
                    merged_.push_back(Q[(j + k) % nq]);
                std::size_t const n = merged_.size();
                if (n > cap_)
                {
                    ++counts_.cap;
                    return;
                }
                ++epoch_;
                for (std::uint32_t const v : merged_)
                {
                    if (stamp_[v] == epoch_)
                    {
                        ++counts_.twice;
                        return;
                    }
                    stamp_[v] = epoch_;
                }
                if (!Turns(0) || !Turns(np - 1))
                    return;
                if (TileLine(0) || TileLine(np - 1))
                {
                    ++counts_.tileLine;
                    return;
                }
                bool file = fileArea2(st_.points, merged_) > 0.0;
                for (std::size_t k = 0; k < n && file; ++k)
                    file = readerTurn(At(merged_[(k + n - 1) % n]), At(merged_[k]), At(merged_[(k + 1) % n])) >= 0.0;
                if (!file)
                {
                    ++counts_.file;
                    return;
                }
                std::size_t const fromP = static_cast<std::size_t>(
                    std::find(merged_.begin(), merged_.end(), P[0]) - merged_.begin());
                std::size_t const fromQ = static_cast<std::size_t>(
                    std::find(merged_.begin(), merged_.end(), Q[0]) - merged_.begin());
                bool areas = false;
                std::size_t start = NONE;
                for (std::size_t t = 0; t < n + 2 && start == NONE; ++t)
                {
                    std::size_t const s = t == 0 ? fromP : t == 1 ? fromQ : t - 2;
                    if ((t >= 2 && (s == fromP || s == fromQ)) || (t == 1 && s == fromP) || !Areas(merged_, s))
                        continue;
                    areas = true;
                    if (Fits(merged_, s))
                        start = s;
                }
                if (start == NONE)
                {
                    ++(areas ? counts_.floor : counts_.noStart);
                    return;
                }
                ++counts_.merges;
                ++(start == fromP ? counts_.keptStart : start == fromQ ? counts_.otherStart : counts_.newStart);
                Polygon joined;
                joined.corners.assign(merged_.begin() + start, merged_.end());
                joined.corners.insert(joined.corners.end(), merged_.begin(), merged_.begin() + start);
                owner_.erase(edgeKey(P[i], P[(i + 1) % np]));
                owner_.erase(edgeKey(Q[j], Q[(j + 1) % nq]));
                polys_[pid].alive = false;
                polys_[qid].alive = false;
                std::uint32_t const id = static_cast<std::uint32_t>(polys_.size());
                for (std::size_t k = 0; k < n; ++k)
                    owner_[edgeKey(joined.corners[k], joined.corners[(k + 1) % n])] = id;
                polys_.push_back(std::move(joined));
                Offer(id, false);
            }

            Stage const& st_;
            HeightIndex const& index_;
            std::vector<std::uint8_t> const& onLoop_;
            double tolerance_;
            std::size_t cap_;
            MergeCounts& counts_;
            std::uint32_t piece_ = 0;
            std::vector<Polygon> polys_;
            std::unordered_map<std::uint64_t, std::uint32_t> owner_; // directed edge: the polygon on its left
            std::unordered_set<std::uint64_t> segments_;              // the piece's loop segments, undirected
            std::unordered_map<FanKey, std::uint8_t, FanHash> cache_;
            std::priority_queue<Candidate, std::vector<Candidate>, Later> heap_;
            std::vector<std::uint32_t> stamp_;
            std::uint32_t epoch_ = 0;
            std::vector<JudgedCell> cells_;
            std::vector<std::uint32_t> merged_;
        };

        void setParam(Stage& st, std::string const& name, double value)
        {
            for (auto& [key, v] : st.params)
            {
                if (key != name)
                    continue;
                v = value;
                return;
            }
            st.params.push_back({ name, value });
        }
    }

    std::string PolygonsReport::Json() const
    {
        std::string by;
        for (std::uint64_t const n : byCorners)
            by += (by.empty() ? "" : ",") + std::to_string(n);
        std::pair<char const*, std::uint64_t> const counts[] = {
            { "tries", merge.tries },           { "merges", merge.merges },       { "cap", merge.cap },
            { "twice", merge.twice },           { "turn", merge.turn },           { "turnHair", merge.turnHair },
            { "tileLine", merge.tileLine },     { "file", merge.file },           { "noStart", merge.noStart },
            { "floor", merge.floor },           { "keptStart", merge.keptStart }, { "otherStart", merge.otherStart },
            { "newStart", merge.newStart },     { "fans", merge.fans },           { "scanned", merge.scanned }
        };
        std::string m;
        for (auto const& [name, value] : counts)
            m += std::string(m.empty() ? "" : ",") + "\"" + name + "\":" + std::to_string(value);
        return "{\"pieces\":" + std::to_string(pieces) + ",\"triangles\":" + std::to_string(triangles) +
               ",\"innerPoints\":" + std::to_string(innerPoints) + ",\"innerKept\":" + std::to_string(innerKept) +
               ",\"points\":" + std::to_string(points) + ",\"polygons\":" + std::to_string(polygons) +
               ",\"corners\":" + std::to_string(corners) + ",\"maxCorners\":" + std::to_string(maxCorners) +
               ",\"straight\":" + std::to_string(straight) + ",\"atInner\":" + std::to_string(atInner) +
               ",\"byCorners\":[" + by + "],\"merge\":{" + m + "}}";
    }

    namespace
    {
        // The merge over a judge of the places (the floor's cells or the faces' places): everything of mergePolygons
        // but the floor check and its fields
        bool mergeOn(Stage const& tri, HeightIndex const& index, PolygonsParams const& params, PolygonsResult& result,
                     std::string& error)
        {
            result = PolygonsResult();
            if (tri.stage != "triangles" || tri.tris.size() != tri.triPiece.size() * 3 ||
                tri.points.size() != tri.flags.size() * 3)
            {
                error = "the input is a " + tri.stage + " stage, not a triangles stage this reads";
                return false;
            }
            double const before = MeshStage::param(tri, "heightTolerance", 0.0);
            double const tolerance = params.heightTolerance > 0.0 ? params.heightTolerance : before;
            if (!(tolerance > 0.0))
            {
                error = "no height tolerance: the triangles stage names none and none is given";
                return false;
            }
            if (tolerance < before - 1e-9)
            {
                error = "the height tolerance " + std::to_string(tolerance) +
                        " yd is smaller than the triangles stage's " + std::to_string(before) +
                        ": its triangles cannot meet it";
                return false;
            }
            if (params.cornerCap != 0 && (params.cornerCap < 3 || params.cornerCap > MAX_CORNERS))
            {
                error = "the corner cap " + std::to_string(params.cornerCap) + " is not 0 (none) or 3 to " +
                        std::to_string(MAX_CORNERS);
                return false;
            }
            std::size_t const n = tri.flags.size();
            std::size_t const pieces = tri.pieces.size();
            std::vector<std::uint8_t> onLoop(n, 0);
            std::size_t base = 0; // the points stage's points: every loop point lies before it
            for (MeshStage::Piece const& pc : tri.pieces)
            {
                for (auto const& loop : pc.loops)
                {
                    for (std::uint32_t const i : loop)
                    {
                        if (i >= n)
                        {
                            error = "a loop names point " + std::to_string(i) + ", the stage has " + std::to_string(n);
                            return false;
                        }
                        onLoop[i] = 1;
                        base = std::max<std::size_t>(base, i + 1ull);
                    }
                }
            }
            std::vector<std::vector<std::uint32_t>> byPiece(pieces);
            for (std::size_t t = 0; t < tri.triPiece.size(); ++t)
            {
                std::uint32_t const p = tri.triPiece[t];
                if (p >= pieces || tri.tris[t * 3] >= n || tri.tris[t * 3 + 1] >= n || tri.tris[t * 3 + 2] >= n)
                {
                    error = "triangle " + std::to_string(t) + " names a piece or a point the stage has not";
                    return false;
                }
                byPiece[p].push_back(static_cast<std::uint32_t>(t));
            }

            PolygonsReport& rep = result.report;
            std::size_t const cap = params.cornerCap ? static_cast<std::size_t>(params.cornerCap) : MAX_CORNERS;
            std::vector<MeshStage::Poly> polys;
            Merger merger(tri, index, onLoop, tolerance, cap, rep.merge);
            for (std::uint32_t p = 0; p < pieces; ++p)
                merger.Piece(p, byPiece[p], polys);

            // the points: the points stage's as they are, then the inner points some polygon uses
            Stage& out = result.stage;
            out.map = tri.map;
            out.tileX = tri.tileX;
            out.tileY = tri.tileY;
            out.stage = "polygons";
            out.params = tri.params;
            setParam(out, "heightTolerance", tolerance);
            setParam(out, "cornerCap", static_cast<double>(params.cornerCap));
            out.pieces = tri.pieces;
            std::vector<std::uint32_t> renumber(n, NONE);
            for (std::size_t i = 0; i < base; ++i)
                renumber[i] = static_cast<std::uint32_t>(i);
            for (MeshStage::Poly const& poly : polys)
                for (std::uint32_t const v : poly.corners)
                    if (v >= base)
                        renumber[v] = 0;
            out.points.assign(tri.points.begin(), tri.points.begin() + base * 3);
            out.flags.assign(tri.flags.begin(), tri.flags.begin() + base);
            for (std::size_t i = base; i < n; ++i)
            {
                if (renumber[i] == NONE)
                    continue;
                renumber[i] = static_cast<std::uint32_t>(out.flags.size());
                out.points.insert(out.points.end(), tri.points.begin() + i * 3, tri.points.begin() + i * 3 + 3);
                out.flags.push_back(tri.flags[i]);
            }
            out.polys = std::move(polys);
            for (MeshStage::Poly& poly : out.polys)
            {
                for (std::uint32_t& v : poly.corners)
                    v = renumber[v];
                std::size_t const k = poly.corners.size();
                bool inner = false;
                for (std::size_t c = 0; c < k; ++c)
                {
                    inner = inner || poly.corners[c] >= base;
                    rep.straight += MeshTriangles::orient2d(&out.points[poly.corners[(c + k - 1) % k] * 3ull],
                                                            &out.points[poly.corners[c] * 3ull],
                                                            &out.points[poly.corners[(c + 1) % k] * 3ull]) == 0
                                        ? 1
                                        : 0;
                }
                rep.atInner += inner ? 1 : 0;
                rep.corners += k;
                rep.maxCorners = std::max<std::uint64_t>(rep.maxCorners, k);
                ++rep.byCorners[std::min<std::size_t>(k, 16) - 3];
            }
            rep.pieces = pieces;
            rep.triangles = tri.triPiece.size();
            rep.innerPoints = n - base;
            rep.innerKept = out.flags.size() - base;
            rep.points = out.flags.size();
            rep.polygons = out.polys.size();

            result.check = checkPolygons(tri, out);
            for (char const* const name : { "edges", "faceHash", "links" })
                if (std::string const* text = MeshStage::field(tri, name))
                    out.fields.push_back({ name, *text });
            out.fields.push_back({ "report", rep.Json() });
            out.fields.push_back({ "check", result.check.Json() });
            return true;
        }
    } // namespace

    bool mergePolygons(Stage const& tri, FloorHeights const& floor, PolygonsParams const& params,
                       PolygonsResult& result, std::string& error)
    {
        FloorIndex index;
        if (!index.Build(floor, tri, error) || !mergeOn(tri, index, params, result, error))
            return false;
        result.floor = checkPolygonFloor(result.stage, floor, MeshStage::param(result.stage, "heightTolerance", 0.0));
        result.stage.fields.push_back({ "floor", result.floor.Json() });
        return true;
    }

    bool mergePolygons(Stage const& tri, std::vector<MeshFaceHeights::Tile> const& faces, PolygonsParams const& params,
                       PolygonsResult& result, std::string& error)
    {
        MeshFaceHeights::FaceIndex index;
        MeshFaceHeights::Cover cover;
        if (!prepareFaces(tri, faces, index, error) || !mergeOn(tri, index, params, result, error))
            return false;
        // judged again by an index made from the polygons' own fans, as a check of the file alone would
        if (!checkPolygonFloor(result.stage, faces, MeshStage::param(result.stage, "heightTolerance", 0.0),
                               result.floor, cover, error))
            return false;
        result.stage.fields.push_back({ "floor", result.floor.Json() });
        result.stage.fields.push_back({ "faces", index.Json(cover) });
        return true;
    }

    bool runStage(std::string const& set, int map, std::vector<std::pair<int, int>> const& tiles,
                  PolygonsParams const& params, double (*peakMegabytes)())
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
        std::string const in = set + "/triangles";
        std::string const heights = set + "/borders";
        std::string const outDir = set + "/polygons";
        std::vector<int> caps(std::begin(COUNTED_CAPS), std::end(COUNTED_CAPS));
        if (std::find(caps.begin(), caps.end(), params.cornerCap) == caps.end())
            caps.push_back(params.cornerCap);
        constexpr std::size_t CLASSES = 3; // one cell, up to 0.25 yd2, up to 1 yd2
        bool ok = true;
        for (auto const& [tileX, tileY] : tiles)
        {
            auto const start = Clock::now();
            std::string const name = MeshStage::fileName(map, tileX, tileY);
            Stage tri;
            FloorHeights floor;
            std::vector<MeshFaceHeights::Tile> faceFiles;
            std::string error;
            // triangles made on pieces name their faces (a faces field): the polygons are judged against them, with
            // no heights file; the sampled route's triangles (no such field) against its heights file
            bool read = MeshStage::readFile(in + "/" + name, tri, error);
            bool const onFaces = read && MeshStage::field(tri, "faces") != nullptr;
            read = read && (onFaces ? MeshFaceHeights::load(set, map, tileX, tileY, faceFiles, error)
                                    : MeshStage::readFloorFile(
                                          heights + "/" + MeshStage::floorFileName(map, tileX, tileY), floor, error));
            double const readSeconds = since(start);
            if (!read)
            {
                std::printf("polygons %s: REFUSED %s\n", name.c_str(), error.c_str());
                ok = false;
                continue;
            }

            // the pieces' size classes: the smallest class that holds the piece's area (outer loop less its holes)
            double const cell = MeshStage::param(tri, "cell", onFaces ? 0.0 : floor.cellSize);
            double const limits[CLASSES] = { 1.5 * cell * cell, 0.25, 1.0 };
            std::vector<std::uint8_t> sizeClass(tri.pieces.size(), CLASSES);
            std::uint64_t classPieces[CLASSES] = {};
            for (std::size_t p = 0; p < tri.pieces.size(); ++p)
            {
                double area2 = 0.0;
                for (auto const& loop : tri.pieces[p].loops)
                    area2 += fileArea2(tri.points, loop);
                for (std::size_t c = CLASSES; c-- > 0;)
                    if (area2 / 2.0 <= limits[c])
                        sizeClass[p] = static_cast<std::uint8_t>(c);
                for (std::size_t c = sizeClass[p]; c < CLASSES; ++c)
                    ++classPieces[c];
            }

            PolygonsResult kept;
            std::string capsJson;
            double mergeSeconds = 0.0;
            bool good = true;
            std::string fault;
            std::string counts;
            for (int const cap : caps)
            {
                auto const capStart = Clock::now();
                PolygonsParams capParams = params;
                capParams.cornerCap = cap;
                PolygonsResult r;
                if (!(onFaces ? mergePolygons(tri, faceFiles, capParams, r, error)
                              : mergePolygons(tri, floor, capParams, r, error)))
                {
                    good = false;
                    fault = error;
                    break;
                }
                double const seconds = since(capStart);
                std::uint64_t classPolys[CLASSES] = {};
                for (MeshStage::Poly const& poly : r.stage.polys)
                    for (std::size_t c = sizeClass[poly.piece]; c < CLASSES; ++c)
                        ++classPolys[c];
                capsJson += std::string(capsJson.empty() ? "" : ",") + "{\"cap\":" + std::to_string(cap) +
                            ",\"seconds\":" + text(seconds) + ",\"ok\":" +
                            (r.check.Ok() && r.floor.Ok() ? "true" : "false") + ",\"specks\":[" +
                            std::to_string(classPolys[0]) + "," + std::to_string(classPolys[1]) + "," +
                            std::to_string(classPolys[2]) + "],\"report\":" + r.report.Json() + "}";
                counts += (counts.empty() ? "" : ", ") + (cap ? std::to_string(cap) : std::string("none")) + ": " +
                          std::to_string(r.report.polygons);
                if (!r.check.Ok() || !r.floor.Ok())
                {
                    good = false;
                    if (fault.empty())
                        fault = "cap " + std::to_string(cap) + ": " + (r.check.Ok() ? r.floor.first : r.check.first);
                }
                if (cap == params.cornerCap)
                {
                    kept = std::move(r);
                    mergeSeconds = seconds;
                }
            }
            if (kept.stage.stage != "polygons")
            {
                std::printf("polygons %s: REFUSED %s\n", name.c_str(), fault.c_str());
                ok = false;
                continue;
            }
            double const peak = peakMegabytes ? peakMegabytes() : 0.0;
            kept.stage.fields.push_back({ "caps", "[" + capsJson + "]" });
            kept.stage.fields.push_back(
                { "specks", "{\"classes\":[\"one cell (up to 1.5 cells)\",\"up to 0.25 yd2\",\"up to 1 yd2\"],"
                            "\"cellArea\":" +
                                text(cell * cell) + ",\"pieces\":[" + std::to_string(classPieces[0]) + "," +
                                std::to_string(classPieces[1]) + "," + std::to_string(classPieces[2]) + "]}" });
            kept.stage.fields.push_back({ "run", "{\"seconds\":{\"read\":" + text(readSeconds) + ",\"merge\":" +
                                                     text(mergeSeconds) + ",\"all\":" + text(since(start)) +
                                                     "},\"peakMB\":" + text(peak) + "}" });

            std::error_code made;
            std::filesystem::create_directories(outDir, made);
            if (!MeshStage::writeFile(outDir + "/" + name, kept.stage, error))
            {
                std::printf("polygons %s: FAILED writing: %s\n", name.c_str(), error.c_str());
                ok = false;
                continue;
            }

            PolygonsReport const& r = kept.report;
            MeshTriangles::FloorCheck const& f = kept.floor;
            std::printf("polygons %s: %llu triangles, %llu pieces (%llu one cell, %llu up to 0.25 yd2, %llu up to 1 "
                        "yd2); polygons at cap %s; written at cap %d: %llu polygons, %llu points (inner %llu of "
                        "%llu), corners mean %.2f max %llu; %.1f s (read %.1f, merge %.1f), peak %.0f MB; height "
                        "tolerance %.2f yd, error p99 %.3f max %.3f yd over %llu judged places; check %s%s\n",
                        name.c_str(), static_cast<unsigned long long>(r.triangles),
                        static_cast<unsigned long long>(r.pieces), static_cast<unsigned long long>(classPieces[0]),
                        static_cast<unsigned long long>(classPieces[1]),
                        static_cast<unsigned long long>(classPieces[2]), counts.c_str(), params.cornerCap,
                        static_cast<unsigned long long>(r.polygons), static_cast<unsigned long long>(r.points),
                        static_cast<unsigned long long>(r.innerKept), static_cast<unsigned long long>(r.innerPoints),
                        r.polygons ? double(r.corners) / double(r.polygons) : 0.0,
                        static_cast<unsigned long long>(r.maxCorners), since(start), readSeconds, mergeSeconds, peak,
                        f.tolerance, f.error.Quantile(0.99), f.error.max, static_cast<unsigned long long>(f.judged),
                        good ? "ok" : "FAULT ", good ? "" : fault.c_str());
            ok = good && ok;
        }
        return ok;
    }
}
