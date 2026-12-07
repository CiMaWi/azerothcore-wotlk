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

// The points stage's check (MeshPoints.h, checkPoints): every rule worked out
// again from the borders stage, its heights, its neighbours and the points
// stage alone. It shares no code with the cut but the tile's frame.

#include "MeshPoints.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <unordered_map>

namespace MMAP::MeshPoints
{
    using MeshStage::FloorHeights;
    using MeshStage::Stage;

    namespace
    {
        constexpr std::uint32_t NO = 0xffffffffu;
        constexpr std::uint32_t SEVERAL = 0xfffffffeu;
        constexpr double SLACK = 1e-6;       // yd a distance or height may pass its bound (rounding)
        constexpr double WIDTH_SLACK = 2e-4; // yd a passage may fall short of its width
                                             // (the cut's allowance and more)

        double turn(double const* a, double const* b, double const* c)
        {
            return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
        }

        struct Foot
        {
            double t;
            double d;
        };

        Foot footOn(double const* a, double const* b, double x, double y)
        {
            double const ex = b[0] - a[0];
            double const ey = b[1] - a[1];
            double const e2 = ex * ex + ey * ey;
            double const t = e2 > 0.0 ? std::clamp(((x - a[0]) * ex + (y - a[1]) * ey) / e2, 0.0, 1.0) : 0.0;
            return { t, std::hypot(a[0] + t * ex - x, a[1] + t * ey - y) };
        }

        bool inBox(double const* a, double const* b, double const* p)
        {
            return p[0] >= std::min(a[0], b[0]) && p[0] <= std::max(a[0], b[0]) && p[1] >= std::min(a[1], b[1]) &&
                   p[1] <= std::max(a[1], b[1]);
        }

        int sign(double v) { return (v > 0.0) - (v < 0.0); }

        // Two segments meet other than at one shared point index (where they meet along
        // a line from it, they meet)
        bool touching(double const* a, double const* b, std::uint32_t ia, std::uint32_t ib, double const* c,
                      double const* d, std::uint32_t ic, std::uint32_t id, double& x, double& y)
        {
            int const s1 = sign(turn(a, b, c));
            int const s2 = sign(turn(a, b, d));
            int const s3 = sign(turn(c, d, a));
            int const s4 = sign(turn(c, d, b));
            int shared = (ia == ic || ia == id ? 1 : 0) + (ib == ic || ib == id ? 2 : 0);
            if (shared == 3)
            {
                x = a[0];
                y = a[1];
                return true;
            }
            if (shared)
            {
                double const* p = shared == 1 ? a : b;
                double const* q = shared == 1 ? b : a;
                double const* r = (shared == 1 ? ia : ib) == ic ? d : c;
                bool const along =
                    s1 == 0 && s2 == 0 && (q[0] - p[0]) * (r[0] - p[0]) + (q[1] - p[1]) * (r[1] - p[1]) > 0.0;
                x = p[0];
                y = p[1];
                return along;
            }
            if (s1 * s2 < 0 && s3 * s4 < 0)
            {
                double const u = turn(c, d, a) / (turn(c, d, a) - turn(c, d, b));
                x = a[0] + u * (b[0] - a[0]);
                y = a[1] + u * (b[1] - a[1]);
                return true;
            }
            double const* on = nullptr;
            if (s1 == 0 && inBox(a, b, c))
                on = c;
            else if (s2 == 0 && inBox(a, b, d))
                on = d;
            else if (s3 == 0 && inBox(c, d, a))
                on = a;
            else if (s4 == 0 && inBox(c, d, b))
                on = b;
            if (!on)
                return false;
            x = on[0];
            y = on[1];
            return true;
        }

        // cells of 1 yd over the tile; rows along y
        struct Lattice
        {
            double x0 = 0.0;
            double y0 = 0.0;
            int nx = 1;
            int ny = 1;

            explicit Lattice(TileFrame const& fr)
            {
                x0 = fr.lines[3] - 1.0;
                y0 = fr.lines[0] - 1.0;
                nx = std::max(1, static_cast<int>(std::ceil(fr.lines[1] + 1.0 - x0)));
                ny = std::max(1, static_cast<int>(std::ceil(fr.lines[2] + 1.0 - y0)));
            }

            int X(double x) const { return std::clamp(static_cast<int>(std::floor(x - x0)), 0, nx - 1); }
            int Y(double y) const { return std::clamp(static_cast<int>(std::floor(y - y0)), 0, ny - 1); }
            std::size_t Size() const { return static_cast<std::size_t>(nx) * static_cast<std::size_t>(ny); }
            std::size_t At(double x, double y) const { return static_cast<std::size_t>(Y(y)) * nx + X(x); }

            // the cells of the box round a-b grown by `grow`, those the segment cannot
            // reach left out row by row
            template <class F> void Near(double const* a, double const* b, double grow, F&& f) const
            {
                for (int r = Y(std::min(a[1], b[1]) - grow); r <= Y(std::max(a[1], b[1]) + grow); ++r)
                {
                    double const lo = y0 + r - grow;
                    double const hi = y0 + r + 1 + grow;
                    double xs[2] = { std::min(a[0], b[0]), std::max(a[0], b[0]) };
                    if (a[1] != b[1])
                    {
                        double u0 = std::clamp((lo - a[1]) / (b[1] - a[1]), 0.0, 1.0);
                        double u1 = std::clamp((hi - a[1]) / (b[1] - a[1]), 0.0, 1.0);
                        if (u0 > u1)
                            std::swap(u0, u1);
                        double const ya = a[1] + u0 * (b[1] - a[1]);
                        double const yb = a[1] + u1 * (b[1] - a[1]);
                        if (std::max(ya, yb) < lo || std::min(ya, yb) > hi)
                            continue;
                        xs[0] = std::min(a[0] + u0 * (b[0] - a[0]), a[0] + u1 * (b[0] - a[0]));
                        xs[1] = std::max(a[0] + u0 * (b[0] - a[0]), a[0] + u1 * (b[0] - a[0]));
                    }
                    for (int k = X(xs[0] - grow); k <= X(xs[1] + grow); ++k)
                        f(static_cast<std::size_t>(r) * nx + k);
                }
            }
        };

        std::uint64_t keyOnLine(float const* p, int side)
        {
            std::uint32_t along;
            std::uint32_t z;
            std::memcpy(&along, &p[side == 0 || side == 2 ? 0 : 1], 4);
            std::memcpy(&z, &p[2], 4);
            return static_cast<std::uint64_t>(along) << 32 | z;
        }

        // border neighbours of every point of a stage (two at most; deg 3 for more)
        void neighboursOf(Stage const& st, std::vector<std::uint32_t>& nb, std::vector<std::uint8_t>& deg)
        {
            nb.assign(st.flags.size() * 2, NO);
            deg.assign(st.flags.size(), 0);
            for (auto const& piece : st.pieces)
            {
                for (auto const& loop : piece.loops)
                {
                    for (std::size_t k = 0; k < loop.size(); ++k)
                    {
                        std::uint32_t const ends[2] = { loop[k], loop[(k + 1) % loop.size()] };
                        for (int e = 0; e < 2; ++e)
                        {
                            std::uint32_t const p = ends[e];
                            std::uint32_t const q = ends[1 - e];
                            if (deg[p] >= 3 || nb[p * 2] == q || nb[p * 2 + 1] == q)
                                continue;
                            if (deg[p] < 2)
                                nb[p * 2 + deg[p]] = q;
                            ++deg[p];
                        }
                    }
                }
            }
        }

        struct Run
        {
            std::uint32_t a;
            std::uint32_t b;
            std::uint32_t pa = NO;
            std::uint32_t pb = NO;
            std::uint32_t loop = NO; // the borders loop it was walked on first, its run
                                     // from..to (to may pass the end)
            std::size_t from = 0;
            std::size_t to = 0;
            bool changed = false;
            bool edge = false;
        };

        bool together(std::uint32_t a1, std::uint32_t a2, std::uint32_t b1, std::uint32_t b2)
        {
            if (a1 == SEVERAL || a2 == SEVERAL || b1 == SEVERAL || b2 == SEVERAL)
                return true;
            return (a1 != NO && (a1 == b1 || a1 == b2)) || (a2 != NO && (a2 == b1 || a2 == b2));
        }

        // The part [u0, u1] of an overlap where its gap is under the level; false where there is none
        bool underLevel(Overlap const& o, double level, double& u0, double& u1)
        {
            if (o.g1 == o.g0)
            {
                u0 = o.lo;
                u1 = o.hi;
                return std::fabs(o.g0) < level;
            }
            double const k = (o.g1 - o.g0) / (o.hi - o.lo);
            double const p = o.lo + (-level - o.g0) / k;
            double const q = o.lo + (level - o.g0) / k;
            u0 = std::max(o.lo, std::min(p, q));
            u1 = std::min(o.hi, std::max(p, q));
            return u1 > u0;
        }
    } // namespace

    bool overlapOf(double const* a, double const* b, double const* c, double const* d, Overlap& o)
    {
        double const ex = b[0] - a[0];
        double const ey = b[1] - a[1];
        double const e2 = ex * ex + ey * ey;
        if (!(e2 > 0.0) || (c[0] == d[0] && c[1] == d[1]) || sign(turn(a, b, c)) || sign(turn(a, b, d)))
            return false;
        double const tc = ((c[0] - a[0]) * ex + (c[1] - a[1]) * ey) / e2;
        double const td = ((d[0] - a[0]) * ex + (d[1] - a[1]) * ey) / e2;
        o.lo = std::max(0.0, std::min(tc, td));
        o.hi = std::min(1.0, std::max(tc, td));
        if (!(o.hi > o.lo))
            return false;
        auto gap = [&](double t) { return a[2] + t * (b[2] - a[2]) - (c[2] + (t - tc) / (td - tc) * (d[2] - c[2])); };
        o.g0 = gap(o.lo);
        o.g1 = gap(o.hi);
        return true;
    }

    PointsCheck checkPoints(Stage const& old, FloorHeights const& fl, Stage const* const neighbours[4],
                            Stage const& neu)
    {
        PointsCheck c;
        auto fault = [&c](std::uint64_t& count, std::string const& what)
        {
            ++count;
            if (c.first.empty())
                c.first = what;
        };
        TileFrame fr;
        std::string error;
        if (!tileFrame(old, fl, fr, error))
        {
            fault(c.structure, error);
            return c;
        }
        double const bd = MeshStage::param(neu, "borderDistance", -1.0);
        double const tol = MeshStage::param(neu, "heightTolerance", -1.0);
        if (!(bd > 0.0) || !(tol > 0.0))
        {
            fault(c.structure, "the points stage names no borderDistance or heightTolerance");
            return c;
        }
        std::size_t const n = old.flags.size();
        std::size_t const m = neu.flags.size();
        std::vector<double> const pt(old.points.begin(), old.points.end());
        auto P = [&pt](std::uint32_t i) { return &pt[i * std::size_t(3)]; };
        auto blame = [&c](std::uint32_t i)
        {
            if (c.blame.size() < 4000000)
                c.blame.push_back(i);
        };

        // the points: the borders' own, in their order
        std::vector<std::uint32_t> map(m, NO);
        std::vector<std::uint8_t> kept(n, 0);
        std::size_t j = 0;
        for (std::size_t k = 0; k < m; ++k)
        {
            while (j < n && (std::memcmp(&old.points[j * 3], &neu.points[k * 3], 12) || old.flags[j] != neu.flags[k]))
                ++j;
            if (j == n)
            {
                fault(c.structure, "point " + std::to_string(k) + " is no borders point in the borders' order");
                return c;
            }
            map[k] = static_cast<std::uint32_t>(j);
            kept[j] = 1;
            ++j;
        }

        // the pieces and loops: each loop its borders loop's kept points, in order
        std::vector<std::vector<std::uint32_t> const*> loops;
        std::vector<std::uint32_t> loopPiece;
        if (neu.pieces.size() != old.pieces.size())
        {
            fault(c.structure, "the pieces are not the borders' pieces");
            return c;
        }
        for (std::uint32_t p = 0; p < old.pieces.size(); ++p)
        {
            auto const& ol = old.pieces[p].loops;
            auto const& nl = neu.pieces[p].loops;
            if (old.pieces[p].area != neu.pieces[p].area || ol.size() != nl.size())
            {
                fault(c.structure, "piece " + std::to_string(p) + " has another kind or other loops");
                return c;
            }
            for (std::size_t l = 0; l < ol.size(); ++l)
            {
                loops.push_back(&ol[l]);
                loopPiece.push_back(p);
                std::vector<std::uint32_t> filtered;
                for (std::uint32_t i : ol[l])
                    if (kept[i])
                        filtered.push_back(i);
                std::vector<std::uint32_t> mapped;
                for (std::uint32_t i : nl[l])
                    mapped.push_back(i < m ? map[i] : NO);
                if (filtered != mapped)
                {
                    fault(c.structure, "loop " + std::to_string(l) + " of piece " + std::to_string(p) +
                                           " is not its borders loop's kept points in order");
                    for (std::uint32_t i : ol[l])
                        if (!kept[i])
                            blame(i);
                }
            }
        }
        if (c.structure)
            return c;

        auto area2 = [&P](std::vector<std::uint32_t> const& idx, std::vector<std::uint8_t> const* only)
        {
            double sum = 0.0;
            std::uint32_t first = NO;
            std::uint32_t prev = NO;
            for (std::uint32_t i : idx)
            {
                if (only && !(*only)[i])
                    continue;
                if (prev != NO)
                    sum += P(prev)[0] * P(i)[1] - P(i)[0] * P(prev)[1];
                else
                    first = i;
                prev = i;
            }
            if (prev != NO)
                sum += P(prev)[0] * P(first)[1] - P(first)[0] * P(prev)[1];
            return sum;
        };
        for (std::size_t l = 0; l < loops.size(); ++l)
        {
            std::vector<std::uint32_t> now;
            for (std::uint32_t i : *loops[l])
                if (kept[i])
                    now.push_back(i);
            bool bad = now.size() < 3;
            for (std::size_t k = 0; !bad && k < now.size(); ++k)
                bad = now[k] == now[(k + 1) % now.size()];
            double const before = area2(*loops[l], nullptr);
            double const after = area2(*loops[l], &kept);
            if (!bad && (after == 0.0 || (after > 0.0) != (before > 0.0)))
                bad = true;
            if (bad)
            {
                fault(c.loopFaults, "loop " + std::to_string(l) +
                                        " has under three points, a point twice in a row, "
                                        "no area or the other winding");
                for (std::uint32_t i : *loops[l])
                    if (!kept[i])
                        blame(i);
            }
        }

        // the fixed points
        std::vector<std::uint32_t> nb;
        std::vector<std::uint8_t> deg;
        neighboursOf(old, nb, deg);
        std::vector<std::uint32_t> pa(n, NO);
        std::vector<std::uint32_t> pb(n, NO);
        for (std::size_t l = 0; l < loops.size(); ++l)
        {
            for (std::uint32_t i : *loops[l])
            {
                std::uint32_t const p = loopPiece[l];
                if (pa[i] == NO || pa[i] == p)
                    pa[i] = p;
                else if (pb[i] == NO || pb[i] == p)
                    pb[i] = p;
                else
                    pb[i] = SEVERAL;
            }
        }
        struct Side
        {
            std::unordered_map<std::uint64_t, std::uint32_t> at;
            std::vector<std::uint32_t> nb;
            std::vector<std::uint8_t> deg;
        };
        Side side[4];
        for (int s = 0; s < 4; ++s)
        {
            if (!neighbours[s])
                continue;
            Stage const& st = *neighbours[s];
            for (std::uint32_t i = 0; i < st.flags.size(); ++i)
                if ((fr.OnEdge(st.points[i * 3ull], st.points[i * 3ull + 1]) >> s) & 1)
                    side[s].at[keyOnLine(&st.points[i * 3ull], s)] = i;
            neighboursOf(st, side[s].nb, side[s].deg);
        }
        auto plainHere = [&](Stage const& st, std::vector<std::uint32_t> const& snb,
                             std::vector<std::uint8_t> const& sdeg, std::uint32_t i, int s, std::uint64_t(&keys)[2])
        {
            if (st.flags[i] != MeshStage::POINT_TILE_EDGE || sdeg[i] != 2)
                return false;
            for (int e = 0; e < 2; ++e)
            {
                float const* q = &st.points[snb[i * 2 + e] * 3ull];
                if (!((fr.OnEdge(q[0], q[1]) >> s) & 1))
                    return false;
                keys[e] = keyOnLine(q, s);
            }
            if (keys[0] > keys[1])
                std::swap(keys[0], keys[1]);
            return true;
        };
        for (std::uint32_t i = 0; i < n; ++i)
        {
            if (kept[i])
                continue;
            std::uint8_t const f = old.flags[i];
            bool fixed = (f & (MeshStage::POINT_JUNCTION | MeshStage::POINT_LINK_END)) || deg[i] != 2;
            if (!fixed && f)
            {
                int const on = fr.OnEdge(pt[i * 3], pt[i * 3 + 1]);
                int const s = on == 1 ? 0 : on == 2 ? 1 : on == 4 ? 2 : on == 8 ? 3 : -1;
                std::uint64_t mine[2];
                fixed = s < 0 || !plainHere(old, nb, deg, i, s, mine);
                if (!fixed && neighbours[s])
                {
                    auto const at = side[s].at.find(keyOnLine(&old.points[i * 3ull], s));
                    std::uint64_t theirs[2];
                    fixed = at == side[s].at.end() ||
                            !plainHere(*neighbours[s], side[s].nb, side[s].deg, at->second, s, theirs) ||
                            theirs[0] != mine[0] || theirs[1] != mine[1];
                }
            }
            if (fixed)
            {
                fault(c.fixedRemoved, "fixed point " + std::to_string(i) + " was dropped");
                blame(i);
            }
        }

        // the new segments, each with the run of borders points it replaced
        std::vector<Run> runs;
        std::unordered_map<std::uint64_t, std::uint32_t> runOf; // the first run between two end points
        std::vector<std::uint32_t> nextRun;                     // per run: the next one between its end points
        // whether loop l walks run r's borders points from..to, either way round: the same run seen from the
        // piece on its other side (two different runs between the same end points are checked each on its own)
        auto sameRun = [&](Run const& r, std::uint32_t l, std::size_t from, std::size_t to)
        {
            if (to - from != r.to - r.from)
                return false;
            auto const& L = *loops[l];
            auto const& R = *loops[r.loop];
            bool const forward = L[from % L.size()] == R[r.from % R.size()];
            for (std::size_t k = 1; k < to - from; ++k)
                if (L[(from + k) % L.size()] != R[(forward ? r.from + k : r.to - k) % R.size()])
                    return false;
            return true;
        };
        for (std::uint32_t l = 0; l < loops.size(); ++l)
        {
            auto const& L = *loops[l];
            std::size_t const size = L.size();
            std::vector<std::size_t> at;
            for (std::size_t k = 0; k < size; ++k)
                if (kept[L[k]])
                    at.push_back(k);
            for (std::size_t e = 0; e < at.size(); ++e)
            {
                std::size_t const from = at[e];
                std::size_t const to = e + 1 < at.size() ? at[e + 1] : at[0] + size;
                std::uint32_t const a = L[from];
                std::uint32_t const b = L[to % size];
                std::uint64_t const key = static_cast<std::uint64_t>(std::min(a, b)) << 32 | std::max(a, b);
                auto const found = runOf.try_emplace(key, static_cast<std::uint32_t>(runs.size()));
                if (!found.second)
                {
                    std::uint32_t k = found.first->second;
                    while (!sameRun(runs[k], l, from, to) && nextRun[k] != NO)
                        k = nextRun[k];
                    if (sameRun(runs[k], l, from, to))
                    {
                        Run& r = runs[k];
                        if (r.pa != loopPiece[l])
                            r.pb = loopPiece[l];
                        continue;
                    }
                    nextRun[k] = static_cast<std::uint32_t>(runs.size());
                }
                Run r;
                r.a = a;
                r.b = b;
                r.pa = loopPiece[l];
                r.loop = l;
                r.from = from;
                r.to = to;
                r.changed = to - from > 1;
                int common = fr.OnEdge(P(a)[0], P(a)[1]) & fr.OnEdge(P(b)[0], P(b)[1]);
                for (std::size_t k = from + 1; k < to; ++k)
                    common &= fr.OnEdge(P(L[k % size])[0], P(L[k % size])[1]);
                r.edge = common != 0;
                runs.push_back(r);
                nextRun.push_back(NO);
            }
        }
        c.segments = runs.size();
        auto blameRun = [&](Run const& r)
        {
            for (std::size_t k = r.from + 1; k < r.to; ++k)
                blame((*loops[r.loop])[k % loops[r.loop]->size()]);
        };

        Lattice const lat(fr);
        std::vector<std::uint32_t> pointStart(lat.Size() + 1, 0);
        for (std::uint32_t i = 0; i < n; ++i)
            if (kept[i])
                ++pointStart[lat.At(pt[i * 3], pt[i * 3 + 1]) + 1];
        for (std::size_t k = 0; k < lat.Size(); ++k)
            pointStart[k + 1] += pointStart[k];
        std::vector<std::uint32_t> points(pointStart.back());
        {
            std::vector<std::uint32_t> fill(pointStart.begin(), pointStart.end() - 1);
            for (std::uint32_t i = 0; i < n; ++i)
                if (kept[i])
                    points[fill[lat.At(pt[i * 3], pt[i * 3 + 1])]++] = i;
        }
        std::vector<std::uint32_t> runRowStart(fl.runLen.size() + 1, 0);
        for (std::size_t r = 0; r < fl.runLen.size(); ++r)
            runRowStart[r + 1] = runRowStart[r] + fl.runLen[r];
        auto floorZ = [&](std::uint32_t piece, std::int64_t row, std::int64_t col, double& z)
        {
            auto const begin = fl.runRow.begin() + fl.pieceRuns[piece];
            auto const end = fl.runRow.begin() + fl.pieceRuns[piece + 1];
            auto const firstOfRow = std::lower_bound(begin, end, row);
            for (auto it = firstOfRow; it != end && *it == row; ++it)
            {
                std::size_t const r = static_cast<std::size_t>(it - fl.runRow.begin());
                if (col >= fl.runCol[r] && col < fl.runCol[r] + fl.runLen[r])
                {
                    z = static_cast<double>(fl.z0 + fl.heights[runRowStart[r] + (col - fl.runCol[r])]) * fl.cellHeight;
                    return true;
                }
            }
            return false;
        };

        for (Run const& r : runs)
        {
            if (!r.changed)
                continue;
            ++c.changed;
            auto const& L = *loops[r.loop];
            std::size_t const size = L.size();
            double const* A = P(r.a);
            double const* B = P(r.b);
            double farthest = 0.0;
            double box[4] = { std::min(A[0], B[0]), std::min(A[1], B[1]), std::max(A[0], B[0]), std::max(A[1], B[1]) };
            for (std::size_t k = r.from + 1; k < r.to; ++k)
            {
                std::uint32_t const q = L[k % size];
                double const* p = P(q);
                Foot const f = footOn(A, B, p[0], p[1]);
                farthest = std::max(farthest, f.d);
                box[0] = std::min(box[0], p[0]);
                box[1] = std::min(box[1], p[1]);
                box[2] = std::max(box[2], p[0]);
                box[3] = std::max(box[3], p[1]);
                if (f.d > bd + SLACK)
                {
                    fault(c.planFaults,
                          "point " + std::to_string(q) + " lies " + std::to_string(f.d) + " yd from its segment");
                    blame(q);
                }
                if (std::fabs(p[2] - (A[2] + f.t * (B[2] - A[2]))) > tol + SLACK)
                {
                    fault(c.heightFaults, "point " + std::to_string(q) + " lies off its segment's height");
                    blame(q);
                }
            }
            if (!r.edge)
            {
                // the floor under the segment, sampled every half cell
                double const cell = fl.cellSize;
                double const len = std::hypot(B[0] - A[0], B[1] - A[1]);
                int const samples = std::max(1, static_cast<int>(std::ceil(len / (cell / 2.0))));
                bool under = false;
                for (int s = 0; s < samples && !under; ++s)
                {
                    double const u = (s + 0.5) / samples;
                    double const x = A[0] + u * (B[0] - A[0]);
                    double const y = A[1] + u * (B[1] - A[1]);
                    double const z = A[2] + u * (B[2] - A[2]);
                    std::int64_t const row = static_cast<std::int64_t>(std::floor(x / cell)) - fl.x0;
                    std::int64_t const col = static_cast<std::int64_t>(std::floor(y / cell)) - fl.y0;
                    if (row < 0 || col < 0 || row >= fl.cells || col >= fl.cells)
                        continue;
                    for (std::uint32_t piece : { r.pa, r.pb })
                    {
                        double zc;
                        if (piece >= old.pieces.size() || !floorZ(piece, row, col, zc))
                            continue;
                        double allowed = tol;
                        double const cx = static_cast<double>(fl.x0 + row) * cell;
                        double const cy = static_cast<double>(fl.y0 + col) * cell;
                        for (std::size_t k = r.from; k <= r.to; ++k)
                        {
                            double const* p = P(L[k % size]);
                            bool const corner =
                                (std::fabs(p[0] - cx) < cell * 0.01 || std::fabs(p[0] - cx - cell) < cell * 0.01) &&
                                (std::fabs(p[1] - cy) < cell * 0.01 || std::fabs(p[1] - cy - cell) < cell * 0.01);
                            if (corner)
                                allowed = std::max(allowed, std::fabs(p[2] - zc));
                        }
                        under = under || std::fabs(z - zc) > allowed + SLACK;
                    }
                }
                if (under)
                {
                    fault(c.floorFaults, "a segment lies off the floor under it");
                    blameRun(r);
                }
            }

            // no point of the level between the old run and the new segment
            auto inside = [&](double x, double y)
            {
                bool in = false;
                for (std::size_t k = r.from; k <= r.to; ++k)
                {
                    double const* a = P(L[k % size]);
                    double const* b = P(L[k == r.to ? r.from % size : (k + 1) % size]);
                    if ((a[1] > y) != (b[1] > y) && x < a[0] + (y - a[1]) * (b[0] - a[0]) / (b[1] - a[1]))
                        in = !in;
                }
                return in;
            };
            bool between = false;
            auto look = [&](std::size_t cellAt)
            {
                for (std::uint32_t at = pointStart[cellAt]; !between && at < pointStart[cellAt + 1]; ++at)
                {
                    std::uint32_t const q = points[at];
                    double const* p = P(q);
                    // a point at the place of an end keeps its relation to the run there: the end stays
                    if (q == r.a || q == r.b || (p[0] == A[0] && p[1] == A[1]) || (p[0] == B[0] && p[1] == B[1]))
                        continue;
                    Foot const f = footOn(A, B, p[0], p[1]);
                    if (!together(r.pa, r.pb, pa[q], pb[q]) &&
                        std::fabs(p[2] - (A[2] + f.t * (B[2] - A[2]))) >= fr.level)
                        continue;
                    // on the segment on the half-cell lattice the points lie on: between
                    between = f.d == 0.0 || MeshStage::latticeInside(A, B, p, fr.cell / 2) || inside(p[0], p[1]);
                }
            };
            if (farthest <= bd + SLACK)
                lat.Near(A, B, bd + SLACK, look);
            else
                for (int y = lat.Y(box[1]); y <= lat.Y(box[3]); ++y)
                    for (int x = lat.X(box[0]); x <= lat.X(box[2]); ++x)
                        look(static_cast<std::size_t>(y) * lat.nx + x);
            if (between)
            {
                fault(c.regions, "a point lies between an old run and its new segment");
                blameRun(r);
            }
        }

        // crossings of the new segments
        std::vector<std::vector<std::uint32_t>> cells(lat.Size());
        for (std::uint32_t k = 0; k < runs.size(); ++k)
            lat.Near(P(runs[k].a), P(runs[k].b), 1e-6, [&](std::size_t at) { cells[at].push_back(k); });
        std::vector<std::uint32_t> seen(runs.size(), NO);
        // whether run r's old points lie along line A-B over the parameters [u0, u1] along it
        auto alongOld = [&](Run const& r, double const* A, double const* B, double u0, double u1)
        {
            auto const& L = *loops[r.loop];
            std::size_t const size = L.size();
            double const ex = B[0] - A[0];
            double const ey = B[1] - A[1];
            double const e2 = ex * ex + ey * ey;
            double const eps = SLACK / std::sqrt(e2);
            std::vector<std::pair<double, double>> parts;
            for (std::size_t k = r.from; k < r.to; ++k)
            {
                double const* p = P(L[k % size]);
                double const* q = P(L[(k + 1) % size]);
                if (sign(turn(A, B, p)) || sign(turn(A, B, q)))
                    continue;
                double const tp = ((p[0] - A[0]) * ex + (p[1] - A[1]) * ey) / e2;
                double const tq = ((q[0] - A[0]) * ex + (q[1] - A[1]) * ey) / e2;
                parts.emplace_back(std::min(tp, tq), std::max(tp, tq));
            }
            std::sort(parts.begin(), parts.end());
            double reach = u0;
            for (auto const& s : parts)
                if (s.first <= reach + eps)
                    reach = std::max(reach, s.second);
            return reach >= u1 - eps;
        };
        for (std::uint32_t e = 0; e < runs.size(); ++e)
        {
            Run const& re = runs[e];
            double const* A = P(re.a);
            double const* B = P(re.b);
            lat.Near(A, B, 1e-6,
                     [&](std::size_t at)
                     {
                         for (std::uint32_t f : cells[at])
                         {
                             if (f <= e || seen[f] == e)
                                 continue;
                             seen[f] = e;
                             Run const& rf = runs[f];
                             double x;
                             double y;
                             double const* C = P(rf.a);
                             double const* D = P(rf.b);
                             if (!touching(A, B, re.a, re.b, C, D, rf.a, rf.b, x, y))
                                 continue;
                             bool const apart = !together(re.pa, re.pb, rf.pa, rf.pb);
                             // two floors along a stretch of one line: the gap is linear along it, so the part
                             // under the level is exact. There their old runs lay along each other, or the
                             // segments meet.
                             Overlap o;
                             if (apart && overlapOf(A, B, C, D, o))
                             {
                                 double u0;
                                 double u1;
                                 if (!underLevel(o, fr.level, u0, u1))
                                     continue;
                                 if ((!re.changed && !rf.changed) ||
                                     (alongOld(re, A, B, u0, u1) && alongOld(rf, A, B, u0, u1)))
                                 {
                                     ++c.inputCrossings;
                                     continue;
                                 }
                                 fault(c.crossings, "segments " + std::to_string(re.a) + "-" + std::to_string(re.b) +
                                                        " and " + std::to_string(rf.a) + "-" + std::to_string(rf.b) +
                                                        " meet along a stretch");
                                 blameRun(re);
                                 blameRun(rf);
                                 continue;
                             }
                             double const ze = A[2] + footOn(A, B, x, y).t * (B[2] - A[2]);
                             double const zf = C[2] + footOn(C, D, x, y).t * (D[2] - C[2]);
                             if (apart && std::fabs(ze - zf) >= fr.level)
                                 continue;
                             // two floors that touch at the place of an end of each changed segment touched
                             // there in the old runs too: an end stays
                             auto atEnd = [x, y](double const* p, double const* q)
                             { return (p[0] == x && p[1] == y) || (q[0] == x && q[1] == y); };
                             if ((!re.changed && !rf.changed) ||
                                 (apart && (!re.changed || atEnd(A, B)) && (!rf.changed || atEnd(C, D))))
                             {
                                 ++c.inputCrossings;
                                 continue;
                             }
                             fault(c.crossings, "segments " + std::to_string(re.a) + "-" + std::to_string(re.b) +
                                                    " and " + std::to_string(rf.a) + "-" + std::to_string(rf.b) +
                                                    " meet");
                             blameRun(re);
                             blameRun(rf);
                         }
                     });
        }

        // holes inside their outer loop and in no other hole
        std::size_t first = 0;
        for (std::uint32_t p = 0; p < old.pieces.size(); ++p)
        {
            std::size_t const count = old.pieces[p].loops.size();
            std::vector<std::vector<std::uint32_t>> now(count);
            std::vector<std::array<double, 4>> boxes(count);
            for (std::size_t l = 0; l < count && count > 1; ++l)
            {
                boxes[l] = { 1e300, 1e300, -1e300, -1e300 };
                for (std::uint32_t i : *loops[first + l])
                {
                    if (!kept[i])
                        continue;
                    now[l].push_back(i);
                    boxes[l] = { std::min(boxes[l][0], P(i)[0]), std::min(boxes[l][1], P(i)[1]),
                                 std::max(boxes[l][2], P(i)[0]), std::max(boxes[l][3], P(i)[1]) };
                }
            }
            auto in = [&](std::size_t l, double const* q)
            {
                auto const& b = boxes[l];
                if (q[0] < b[0] || q[0] > b[2] || q[1] < b[1] || q[1] > b[3] || now[l].empty())
                    return false;
                bool inside = false;
                for (std::size_t k = 0; k < now[l].size(); ++k)
                {
                    double const* a = P(now[l][k]);
                    double const* e = P(now[l][(k + 1) % now[l].size()]);
                    if ((a[1] > q[1]) != (e[1] > q[1]) && q[0] < a[0] + (q[1] - a[1]) * (e[0] - a[0]) / (e[1] - a[1]))
                        inside = !inside;
                }
                return inside;
            };
            for (std::size_t h = 1; h < count; ++h)
            {
                if (now[h].empty())
                    continue;
                double const* q = P(now[h][0]);
                bool bad = !in(0, q);
                for (std::size_t g = 1; g < count && !bad; ++g)
                    bad = g != h && in(g, q);
                if (bad)
                {
                    fault(c.holes, "hole " + std::to_string(h) + " of piece " + std::to_string(p) +
                                       " lies outside its outer loop or in another hole");
                    for (std::size_t l : { std::size_t(0), h })
                        for (std::uint32_t i : *loops[first + l])
                            if (!kept[i])
                                blame(i);
                }
            }
            first += count;
        }

        // passages: rays across the borders' floor, the width after along the same
        // line
        std::unordered_map<std::uint64_t, std::uint32_t> oldIndex;
        std::vector<std::pair<std::uint32_t, std::uint32_t>> oldSegs;
        for (auto const* L : loops)
        {
            for (std::size_t k = 0; k < L->size(); ++k)
            {
                std::uint32_t const a = (*L)[k];
                std::uint32_t const b = (*L)[(k + 1) % L->size()];
                std::uint64_t const key = static_cast<std::uint64_t>(std::min(a, b)) << 32 | std::max(a, b);
                if (oldIndex.try_emplace(key, static_cast<std::uint32_t>(oldSegs.size())).second)
                    oldSegs.push_back({ a, b });
            }
        }
        std::vector<std::vector<std::uint32_t>> oldCells(lat.Size());
        for (std::uint32_t k = 0; k < oldSegs.size(); ++k)
            lat.Near(P(oldSegs[k].first), P(oldSegs[k].second), 1e-6,
                     [&](std::size_t at) { oldCells[at].push_back(k); });
        auto sameLine = [&](std::uint32_t a, std::uint32_t b)
        { return (fr.OnEdge(P(a)[0], P(a)[1]) & fr.OnEdge(P(b)[0], P(b)[1])) != 0; };
        std::vector<std::uint32_t> mark(std::max(oldSegs.size(), runs.size()), NO);
        std::uint32_t markNow = 0;
        // the first segment of `list` the ray o + t d (0 < t < reach) meets on the
        // level of z, but `skip`
        auto cast = [&](double const* o, double const* d, double z, double reach,
                        std::vector<std::vector<std::uint32_t>> const& grid, auto&& endsOf, auto&& skip,
                        std::uint32_t& hit)
        {
            double const end[2] = { o[0] + d[0] * reach, o[1] + d[1] * reach };
            double best = reach;
            hit = NO;
            ++markNow;
            lat.Near(o, end, 1e-6,
                     [&](std::size_t at)
                     {
                         for (std::uint32_t s : grid[at])
                         {
                             if (mark[s] == markNow || skip(s))
                                 continue;
                             mark[s] = markNow;
                             auto const [a, b] = endsOf(s);
                             double const* C = P(a);
                             double const* D = P(b);
                             double const ex = D[0] - C[0];
                             double const ey = D[1] - C[1];
                             double const den = d[0] * ey - d[1] * ex;
                             if (den == 0.0)
                                 continue;
                             double const t = ((C[0] - o[0]) * ey - (C[1] - o[1]) * ex) / den;
                             double const u = ((C[0] - o[0]) * d[1] - (C[1] - o[1]) * d[0]) / den;
                             if (t <= 1e-9 || t >= best || u < -1e-12 || u > 1.0 + 1e-12)
                                 continue;
                             if (std::fabs(C[2] + std::clamp(u, 0.0, 1.0) * (D[2] - C[2]) - z) >= fr.level)
                                 continue;
                             best = t;
                             hit = s;
                         }
                     });
            return best;
        };
        auto oldEnds = [&](std::uint32_t s) { return oldSegs[s]; };
        auto newEnds = [&](std::uint32_t s) { return std::make_pair(runs[s].a, runs[s].b); };
        for (auto const* L : loops)
        {
            for (std::size_t k = 0; k < L->size(); ++k)
            {
                std::uint32_t const a = (*L)[k];
                std::uint32_t const b = (*L)[(k + 1) % L->size()];
                if (sameLine(a, b))
                    continue;
                double const* A = P(a);
                double const* B = P(b);
                double const len = std::hypot(B[0] - A[0], B[1] - A[1]);
                if (len <= 0.0)
                    continue;
                double const o[2] = { (A[0] + B[0]) / 2.0, (A[1] + B[1]) / 2.0 };
                double const d[2] = { -(B[1] - A[1]) / len, (B[0] - A[0]) / len };
                double const z = (A[2] + B[2]) / 2.0;
                std::uint32_t hit;
                double const w = cast(
                    o, d, z, fr.passage, oldCells, oldEnds,
                    [&](std::uint32_t s)
                    {
                        return oldSegs[s].first == a || oldSegs[s].first == b || oldSegs[s].second == a ||
                               oldSegs[s].second == b;
                    },
                    hit);
                if (hit == NO || sameLine(oldSegs[hit].first, oldSegs[hit].second))
                    continue;
                ++c.rays;
                double const mid[2] = { o[0] + d[0] * w / 2.0, o[1] + d[1] * w / 2.0 };
                double const back[2] = { -d[0], -d[1] };
                std::uint32_t ahead;
                std::uint32_t behind;
                auto none = [](std::uint32_t) { return false; };
                double const t1 = cast(mid, d, z, 2.0 * fr.passage, cells, newEnds, none, ahead);
                double const t2 = cast(mid, back, z, 2.0 * fr.passage, cells, newEnds, none, behind);
                if (ahead == NO || behind == NO)
                    continue;
                if (t1 + t2 < std::max(w - fr.cell, w / 2.0) - WIDTH_SLACK)
                {
                    fault(c.passages,
                          "a passage " + std::to_string(w) + " yd wide narrows to " + std::to_string(t1 + t2) + " yd");
                    blameRun(runs[ahead]);
                    blameRun(runs[behind]);
                }
            }
        }
        return c;
    }
} // namespace MMAP::MeshPoints
