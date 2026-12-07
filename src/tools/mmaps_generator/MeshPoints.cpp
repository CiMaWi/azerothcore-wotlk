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

#include "MeshPoints.h"
#include <algorithm>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <tuple>
#include <unordered_map>
#include <utility>

namespace MMAP::MeshPoints
{
    using MeshStage::FloorHeights;
    using MeshStage::Stage;

    namespace
    {
        constexpr std::uint32_t NONE = 0xffffffffu;
        constexpr std::uint32_t MANY = 0xfffffffeu;
        constexpr double PASSAGE_SLACK = 1e-4; // yd a passage may fall short of its width (rounding)

        std::string num(double v)
        {
            char buf[32];
            auto const [end, ec] = std::to_chars(buf, buf + sizeof(buf), v, std::chars_format::general, 6);
            return ec == std::errc() ? std::string(buf, end) : std::string("0");
        }

        std::string quote(std::string const& text)
        {
            std::string out = "\"";
            for (char c : text)
            {
                if (c == '"' || c == '\\')
                    out += '\\';
                out += static_cast<unsigned char>(c) < 0x20 ? ' ' : c;
            }
            return out + "\"";
        }

        // stage 1's edge digest (MeshBorders.cpp): the same hash of a point's bits
        std::uint64_t mixed(std::uint64_t v)
        {
            v += 0x9e3779b97f4a7c15ull;
            v = (v ^ (v >> 30)) * 0xbf58476d1ce4e5b9ull;
            v = (v ^ (v >> 27)) * 0x94d049bb133111ebull;
            return v ^ (v >> 31);
        }

        std::uint64_t bitsOf(float v)
        {
            std::uint32_t bits = 0;
            std::memcpy(&bits, &v, sizeof(bits));
            return bits;
        }

        // a point on an edge line by the coordinate along the line and its height
        std::uint64_t lineKey(float const* p, int side)
        {
            return bitsOf(p[side == 0 || side == 2 ? 0 : 1]) << 32 | bitsOf(p[2]);
        }

        struct Near
        {
            double t; // along the segment, 0 to 1
            double d; // yd from it, seen from above
        };

        Near nearest(double const* a, double const* b, double px, double py)
        {
            double const dx = b[0] - a[0];
            double const dy = b[1] - a[1];
            double const len2 = dx * dx + dy * dy;
            double t = len2 > 0.0 ? ((px - a[0]) * dx + (py - a[1]) * dy) / len2 : 0.0;
            t = std::clamp(t, 0.0, 1.0);
            double const qx = a[0] + t * dx - px;
            double const qy = a[1] + t * dy - py;
            return { t, std::sqrt(qx * qx + qy * qy) };
        }

        double orient(double const* a, double const* b, double const* c)
        {
            return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
        }

        bool within(double const* a, double const* b, double const* p)
        {
            return std::min(a[0], b[0]) <= p[0] && p[0] <= std::max(a[0], b[0]) && std::min(a[1], b[1]) <= p[1] &&
                   p[1] <= std::max(a[1], b[1]);
        }

        bool opposite(double u, double v) { return (u > 0.0 && v < 0.0) || (u < 0.0 && v > 0.0); }

        // Whether segments a-b and c-d (points ia, ib, ic, id) meet anywhere but at one
        // shared point, and where. The coordinates are float values, so the
        // orientations are exact in double.
        bool meet(double const* a, double const* b, double const* c, double const* d, std::uint32_t ia,
                  std::uint32_t ib, std::uint32_t ic, std::uint32_t id, double& x, double& y)
        {
            if (std::max(a[0], b[0]) < std::min(c[0], d[0]) || std::max(c[0], d[0]) < std::min(a[0], b[0]) ||
                std::max(a[1], b[1]) < std::min(c[1], d[1]) || std::max(c[1], d[1]) < std::min(a[1], b[1]))
                return false;
            double const o1 = orient(a, b, c);
            double const o2 = orient(a, b, d);
            double const o3 = orient(c, d, a);
            double const o4 = orient(c, d, b);
            bool const sa = ia == ic || ia == id;
            bool const sb = ib == ic || ib == id;
            if (sa && sb)
            {
                x = (a[0] + b[0]) / 2.0;
                y = (a[1] + b[1]) / 2.0;
                return true;
            }
            if (sa || sb)
            {
                double const* p = sa ? a : b;
                double const* u = sa ? b : a;
                double const* v = (sa ? ia : ib) == ic ? d : c;
                if (o1 == 0.0 && o2 == 0.0 && (u[0] - p[0]) * (v[0] - p[0]) + (u[1] - p[1]) * (v[1] - p[1]) > 0.0)
                {
                    x = p[0];
                    y = p[1];
                    return true;
                }
                return false;
            }
            if (opposite(o1, o2) && opposite(o3, o4))
            {
                double const t = o3 / (o3 - o4);
                x = a[0] + t * (b[0] - a[0]);
                y = a[1] + t * (b[1] - a[1]);
                return true;
            }
            double const* touch = o1 == 0.0 && within(a, b, c)   ? c
                                  : o2 == 0.0 && within(a, b, d) ? d
                                  : o3 == 0.0 && within(c, d, a) ? a
                                  : o4 == 0.0 && within(c, d, b) ? b
                                                                 : nullptr;
            if (!touch)
                return false;
            x = touch[0];
            y = touch[1];
            return true;
        }

        double heightAt(double const* a, double const* b, double x, double y)
        {
            return a[2] + nearest(a, b, x, y).t * (b[2] - a[2]);
        }

        bool sharePiece(std::uint32_t a1, std::uint32_t a2, std::uint32_t b1, std::uint32_t b2)
        {
            if (a1 == MANY || a2 == MANY || b1 == MANY || b2 == MANY)
                return true;
            return (a1 != NONE && (a1 == b1 || a1 == b2)) || (a2 != NONE && (a2 == b1 || a2 == b2));
        }

        // where the line o + t * d meets the line through a and b: false where they run
        // alike
        bool lineAt(double const* a, double const* b, double ox, double oy, double dx, double dy, double& t)
        {
            double const ex = b[0] - a[0];
            double const ey = b[1] - a[1];
            double const denom = dx * ey - dy * ex;
            if (std::fabs(denom) < 1e-12 * (std::fabs(ex) + std::fabs(ey)))
                return false;
            t = ((a[0] - ox) * ey - (a[1] - oy) * ex) / denom;
            return true;
        }

        // A uniform grid over the tile (cells of `size` yd): rows along y, columns
        // along x
        struct Grid
        {
            double x0 = 0.0;
            double y0 = 0.0;
            double size = 1.0;
            int nx = 1;
            int ny = 1;

            void Frame(TileFrame const& fr, double cellSize)
            {
                size = cellSize;
                x0 = fr.lines[3] - 1.0;
                y0 = fr.lines[0] - 1.0;
                nx = std::max(1, static_cast<int>(std::ceil((fr.lines[1] + 1.0 - x0) / size)));
                ny = std::max(1, static_cast<int>(std::ceil((fr.lines[2] + 1.0 - y0) / size)));
            }

            int Col(double x) const { return std::clamp(static_cast<int>(std::floor((x - x0) / size)), 0, nx - 1); }
            int Row(double y) const { return std::clamp(static_cast<int>(std::floor((y - y0) / size)), 0, ny - 1); }
            std::size_t Cells() const { return static_cast<std::size_t>(nx) * static_cast<std::size_t>(ny); }

            // every cell within `margin` of the segment a-b, once
            template <class F> void Along(double ax, double ay, double bx, double by, double margin, F&& f) const
            {
                int const r0 = Row(std::min(ay, by) - margin);
                int const r1 = Row(std::max(ay, by) + margin);
                for (int r = r0; r <= r1; ++r)
                {
                    double const b0 = y0 + r * size - margin;
                    double const b1 = y0 + (r + 1) * size + margin;
                    double xa;
                    double xb;
                    if (by == ay)
                    {
                        xa = std::min(ax, bx);
                        xb = std::max(ax, bx);
                    }
                    else
                    {
                        double t0 = (b0 - ay) / (by - ay);
                        double t1 = (b1 - ay) / (by - ay);
                        if (t0 > t1)
                            std::swap(t0, t1);
                        t0 = std::max(t0, 0.0);
                        t1 = std::min(t1, 1.0);
                        if (t0 > t1)
                            continue;
                        xa = ax + t0 * (bx - ax);
                        xb = ax + t1 * (bx - ax);
                        if (xa > xb)
                            std::swap(xa, xb);
                    }
                    int const c1 = Col(xb + margin);
                    for (int c = Col(xa - margin); c <= c1; ++c)
                        f(static_cast<std::size_t>(r) * static_cast<std::size_t>(nx) + static_cast<std::size_t>(c));
                }
            }
        };

        struct Chain
        {
            std::vector<std::uint32_t> pts;  // from fixed point to fixed point
            std::vector<std::uint32_t> segs; // the old segment of each step
            std::uint32_t pa = NONE;         // the pieces on its sides
            std::uint32_t pb = NONE;
            bool edge = false; // a run along the tile's edge
        };

        struct Seg
        {
            std::uint32_t a;
            std::uint32_t b;
            std::uint32_t chain; // NONE between two fixed points
            std::uint32_t pos;   // its step in the chain; NONE for a new segment
            std::uint32_t pa;
            std::uint32_t pb;
            bool alive;
            bool edge; // on the tile's edge line
        };

        // A passage of the borders as they are: a ray across a piece's floor from the middle of a border segment
        // to another border of the level, w yd; its width is measured along the same line through its middle
        struct Ray
        {
            double m[2]; // the passage's middle
            double d[2]; // across it
            double z;    // its level
            double need; // yd the width may not fall below: max(w - one cell, w / 2)
        };

        // A neighbour's view of the shared edge line: its points there and their border
        // neighbours
        struct View
        {
            Stage const* st = nullptr;
            std::unordered_map<std::uint64_t, std::uint32_t> at; // lineKey -> the neighbour's point
            std::unordered_map<std::uint32_t, std::uint32_t> slot;
            std::vector<std::uint32_t> nb; // two per slot
            std::vector<std::uint8_t> deg;
        };

        // An edge line as both tiles hold it: its points and the segments along it, from
        // this tile's loops and the neighbour's, each once; t is the place along the line
        struct LinePoint
        {
            double t;
            double z;
            std::uint64_t key; // lineKey
        };

        struct LineSeg
        {
            double t0; // t0 < t1
            double z0;
            double t1;
            double z1;
            std::uint64_t k0;
            std::uint64_t k1;
        };

        struct EdgeLine
        {
            std::vector<LinePoint> pts; // by t
            std::vector<LineSeg> segs;  // by t0
            double longest = 0.0;       // the longest segment's t1 - t0
        };

        void addNeighbour(std::uint32_t* nb, std::uint8_t& deg, std::uint32_t b)
        {
            if (deg >= 3 || (deg >= 1 && nb[0] == b) || (deg >= 2 && nb[1] == b))
                return;
            if (deg < 2)
                nb[deg] = b;
            ++deg;
        }

        class Cutter
        {
          public:
            Cutter(Stage const& borders, FloorHeights const& floor, TileFrame const& frame, PointsParams const& params)
                : in(borders), fl(floor), fr(frame), prm(params)
            {
            }

            Stage const& in;
            FloorHeights const& fl;
            TileFrame fr;
            PointsParams prm;
            std::size_t n = 0;
            std::vector<double> pt;
            std::vector<std::uint8_t> cls; // 0 free, 1 an edge run's, 2 fixed
            std::vector<std::uint8_t> keep;
            std::vector<std::uint8_t> alive;
            std::vector<std::uint32_t> pieceA;
            std::vector<std::uint32_t> pieceB;
            std::vector<std::uint32_t> nb;
            std::vector<std::uint8_t> deg;
            std::vector<Chain> chains;
            std::vector<std::uint32_t> chainOf;
            std::vector<std::uint32_t> posOf;
            std::vector<Seg> segs;
            std::vector<std::uint32_t> stamp;
            std::uint32_t stampNow = 0;
            Grid grid;
            std::vector<std::vector<std::uint32_t>> segCells;
            std::vector<std::uint32_t> pointStart;
            std::vector<std::uint32_t> pointItems;
            std::vector<Ray> rays;
            std::vector<std::vector<std::uint32_t>> rayCells; // rays by the cells their line passes
            std::vector<std::uint32_t> rayStamp;
            std::uint32_t rayStampNow = 0;
            std::vector<std::uint32_t> runStart;
            View views[4];
            EdgeLine edgeLines[4];
            PointsReport report;

            double const* P(std::uint32_t i) const { return &pt[i * std::size_t(3)]; }

            void Prepare(Stage const* const* neighbours)
            {
                n = in.flags.size();
                pt.assign(in.points.begin(), in.points.end());
                keep.assign(n, 1);
                alive.assign(n, 1);
                pieceA.assign(n, NONE);
                pieceB.assign(n, NONE);
                nb.assign(2 * n, NONE);
                deg.assign(n, 0);
                for (std::uint32_t p = 0; p < in.pieces.size(); ++p)
                {
                    for (auto const& loop : in.pieces[p].loops)
                    {
                        std::size_t const m = loop.size();
                        for (std::size_t k = 0; k < m; ++k)
                        {
                            std::uint32_t const a = loop[k];
                            std::uint32_t const b = loop[(k + 1) % m];
                            addNeighbour(&nb[a * std::size_t(2)], deg[a], b);
                            addNeighbour(&nb[b * std::size_t(2)], deg[b], a);
                            if (pieceA[a] == NONE)
                                pieceA[a] = p;
                            else if (pieceA[a] != p && pieceB[a] == NONE)
                                pieceB[a] = p;
                            else if (pieceA[a] != p && pieceB[a] != p)
                                pieceB[a] = MANY;
                        }
                    }
                }
                runStart.assign(fl.runLen.size() + 1, 0);
                for (std::size_t r = 0; r < fl.runLen.size(); ++r)
                    runStart[r + 1] = runStart[r] + fl.runLen[r];
                for (int s = 0; s < 4; ++s)
                {
                    if (neighbours[s])
                        ReadView(s, *neighbours[s]);
                    ReadLine(s);
                }
                Classify();
            }

            // The points and segments on the edge line of side s, this tile's and the
            // neighbour's, so that both tiles see the same line
            void ReadLine(int s)
            {
                EdgeLine& ln = edgeLines[s];
                int const axis = s == 0 || s == 2 ? 0 : 1;
                auto onLine = [&](float const* p) { return (fr.OnEdge(p[0], p[1]) >> s) & 1; };
                auto take = [&](Stage const& st)
                {
                    for (std::size_t i = 0; i < st.flags.size(); ++i)
                    {
                        float const* p = &st.points[i * 3];
                        if (onLine(p))
                            ln.pts.push_back({ p[axis], p[2], lineKey(p, s) });
                    }
                    for (auto const& piece : st.pieces)
                    {
                        for (auto const& loop : piece.loops)
                        {
                            std::size_t const m = loop.size();
                            for (std::size_t k = 0; k < m; ++k)
                            {
                                float const* p = &st.points[loop[k] * std::size_t(3)];
                                float const* q = &st.points[loop[(k + 1) % m] * std::size_t(3)];
                                if (!onLine(p) || !onLine(q) || p[axis] == q[axis])
                                    continue;
                                if (p[axis] > q[axis])
                                    std::swap(p, q);
                                ln.segs.push_back({ p[axis], p[2], q[axis], q[2], lineKey(p, s), lineKey(q, s) });
                            }
                        }
                    }
                };
                take(in);
                if (views[s].st)
                    take(*views[s].st);
                std::sort(ln.pts.begin(), ln.pts.end(), [](LinePoint const& a, LinePoint const& b)
                          { return std::tie(a.t, a.z, a.key) < std::tie(b.t, b.z, b.key); });
                ln.pts.erase(std::unique(ln.pts.begin(), ln.pts.end(),
                                         [](LinePoint const& a, LinePoint const& b) { return a.key == b.key; }),
                             ln.pts.end());
                std::sort(ln.segs.begin(), ln.segs.end(), [](LineSeg const& a, LineSeg const& b)
                          { return std::tie(a.t0, a.t1, a.k0, a.k1) < std::tie(b.t0, b.t1, b.k0, b.k1); });
                ln.segs.erase(std::unique(ln.segs.begin(), ln.segs.end(), [](LineSeg const& a, LineSeg const& b)
                                          { return a.k0 == b.k0 && a.k1 == b.k1; }),
                              ln.segs.end());
                for (LineSeg const& g : ln.segs)
                    ln.longest = std::max(ln.longest, g.t1 - g.t0);
            }

            void ReadView(int s, Stage const& st)
            {
                View& v = views[s];
                v.st = &st;
                std::size_t const m = st.flags.size();
                auto onLine = [&](std::uint32_t i)
                {
                    float const* p = &st.points[i * std::size_t(3)];
                    return (fr.OnEdge(p[0], p[1]) >> s) & 1;
                };
                for (std::uint32_t i = 0; i < m; ++i)
                {
                    if (!onLine(i))
                        continue;
                    v.at[lineKey(&st.points[i * std::size_t(3)], s)] = i;
                    v.slot[i] = static_cast<std::uint32_t>(v.deg.size());
                    v.deg.push_back(0);
                    v.nb.push_back(NONE);
                    v.nb.push_back(NONE);
                }
                for (auto const& piece : st.pieces)
                {
                    for (auto const& loop : piece.loops)
                    {
                        std::size_t const len = loop.size();
                        for (std::size_t k = 0; k < len; ++k)
                        {
                            std::uint32_t const a = loop[k];
                            std::uint32_t const b = loop[(k + 1) % len];
                            for (int e = 0; e < 2; ++e)
                            {
                                auto const at = v.slot.find(e ? b : a);
                                if (at != v.slot.end())
                                    addNeighbour(&v.nb[at->second * std::size_t(2)], v.deg[at->second], e ? a : b);
                            }
                        }
                    }
                }
            }

            // plain: only the edge flag, two border neighbours, both on the edge line of
            // side s
            bool Plain(std::uint32_t i, int s, std::uint64_t (&keys)[2]) const
            {
                if (in.flags[i] != MeshStage::POINT_TILE_EDGE || deg[i] != 2)
                    return false;
                for (int e = 0; e < 2; ++e)
                {
                    double const* q = P(nb[i * 2 + e]);
                    if (!((fr.OnEdge(q[0], q[1]) >> s) & 1))
                        return false;
                    keys[e] = lineKey(&in.points[nb[i * 2 + e] * std::size_t(3)], s);
                }
                return true;
            }

            bool PlainThere(std::uint32_t i, int s, std::uint64_t const (&keys)[2]) const
            {
                View const& v = views[s];
                if (!v.st)
                    return true;
                auto const at = v.at.find(lineKey(&in.points[i * std::size_t(3)], s));
                if (at == v.at.end())
                    return false;
                std::uint32_t const j = at->second;
                std::uint32_t const slot = v.slot.at(j);
                if (v.st->flags[j] != MeshStage::POINT_TILE_EDGE || v.deg[slot] != 2)
                    return false;
                std::uint64_t there[2];
                for (int e = 0; e < 2; ++e)
                {
                    std::uint32_t const q = v.nb[slot * 2 + e];
                    float const* p = &v.st->points[q * std::size_t(3)];
                    if (!((fr.OnEdge(p[0], p[1]) >> s) & 1))
                        return false;
                    there[e] = lineKey(p, s);
                }
                return (there[0] == keys[0] && there[1] == keys[1]) || (there[0] == keys[1] && there[1] == keys[0]);
            }

            void Classify()
            {
                cls.assign(n, 2);
                for (std::uint32_t i = 0; i < n; ++i)
                {
                    std::uint8_t const f = in.flags[i];
                    if (deg[i] != 2 || (f & (MeshStage::POINT_JUNCTION | MeshStage::POINT_LINK_END)))
                        continue;
                    if (!f)
                    {
                        cls[i] = 0;
                        continue;
                    }
                    int const sides = fr.OnEdge(pt[i * 3], pt[i * 3 + 1]);
                    if (sides != 1 && sides != 2 && sides != 4 && sides != 8)
                        continue;
                    int const s = sides == 1 ? 0 : sides == 2 ? 1 : sides == 4 ? 2 : 3;
                    std::uint64_t keys[2];
                    if (Plain(i, s, keys) && PlainThere(i, s, keys))
                        cls[i] = 1;
                }
            }

            // Lines that end where they start get anchors of their own: a loop with no
            // fixed point its lowest x, y, z, and every such line the point farthest from
            // its end and the one farthest from both
            void Anchor()
            {
                std::vector<std::size_t> fixedAt;
                for (auto const& piece : in.pieces)
                {
                    for (auto const& loop : piece.loops)
                    {
                        std::size_t const m = loop.size();
                        fixedAt.clear();
                        for (std::size_t k = 0; k < m; ++k)
                            if (cls[loop[k]] == 2)
                                fixedAt.push_back(k);
                        if (fixedAt.empty())
                        {
                            std::size_t low = 0;
                            for (std::size_t k = 1; k < m; ++k)
                            {
                                double const* p = P(loop[k]);
                                double const* q = P(loop[low]);
                                if (std::tie(p[0], p[1], p[2]) < std::tie(q[0], q[1], q[2]))
                                    low = k;
                            }
                            cls[loop[low]] = 2;
                            fixedAt.push_back(low);
                            ++report.anchoredLoops;
                        }
                        for (std::size_t f = 0; f < fixedAt.size(); ++f)
                        {
                            std::size_t const from = fixedAt[f];
                            std::size_t const to = f + 1 < fixedAt.size() ? fixedAt[f + 1] : fixedAt[0] + m;
                            if (loop[from] != loop[to % m] || to - from < 3)
                                continue;
                            double const* a = P(loop[from]);
                            std::size_t far = from + 1;
                            double farD = -1.0;
                            for (std::size_t k = from + 1; k < to; ++k)
                            {
                                double const* p = P(loop[k % m]);
                                double const d = std::hypot(p[0] - a[0], p[1] - a[1]);
                                if (d > farD)
                                {
                                    farD = d;
                                    far = k;
                                }
                            }
                            double const* b = P(loop[far % m]);
                            std::size_t third = far == from + 1 ? to - 1 : from + 1;
                            double thirdD = -1.0;
                            for (std::size_t k = from + 1; k < to; ++k)
                            {
                                if (k == far)
                                    continue;
                                double const* p = P(loop[k % m]);
                                double const d = std::fabs(orient(a, b, p));
                                if (d > thirdD)
                                {
                                    thirdD = d;
                                    third = k;
                                }
                            }
                            cls[loop[far % m]] = 2;
                            cls[loop[third % m]] = 2;
                            ++report.anchoredLoops;
                        }
                    }
                }
            }

            std::uint32_t AddSeg(Seg const& s)
            {
                std::uint32_t const id = static_cast<std::uint32_t>(segs.size());
                segs.push_back(s);
                stamp.push_back(0);
                double const* a = P(s.a);
                double const* b = P(s.b);
                grid.Along(a[0], a[1], b[0], b[1], 1e-6, [&](std::size_t c) { segCells[c].push_back(id); });
                return id;
            }

            bool OnSameLine(std::uint32_t a, std::uint32_t b) const
            {
                return (fr.OnEdge(pt[a * 3], pt[a * 3 + 1]) & fr.OnEdge(pt[b * 3], pt[b * 3 + 1])) != 0;
            }

            void Walk()
            {
                chainOf.assign(n, NONE);
                posOf.assign(n, NONE);
                std::unordered_map<std::uint64_t, std::uint32_t> direct;
                std::vector<std::uint32_t> cur;
                for (std::uint32_t p = 0; p < in.pieces.size(); ++p)
                {
                    for (auto const& loop : in.pieces[p].loops)
                    {
                        std::size_t const m = loop.size();
                        std::size_t start = 0;
                        while (cls[loop[start]] != 2)
                            ++start;
                        cur.assign(1, loop[start]);
                        for (std::size_t step = 1; step <= m; ++step)
                        {
                            std::uint32_t const q = loop[(start + step) % m];
                            cur.push_back(q);
                            if (cls[q] != 2)
                                continue;
                            if (cur.size() == 2)
                            {
                                std::uint64_t const key = static_cast<std::uint64_t>(std::min(cur[0], cur[1])) << 32 |
                                                          std::max(cur[0], cur[1]);
                                auto const found = direct.try_emplace(key, static_cast<std::uint32_t>(segs.size()));
                                if (found.second)
                                    segs.push_back(
                                        { cur[0], cur[1], NONE, NONE, p, NONE, true, OnSameLine(cur[0], cur[1]) });
                                else if (segs[found.first->second].pa != p)
                                    segs[found.first->second].pb = p;
                            }
                            else if (chainOf[cur[1]] != NONE)
                            {
                                Chain& ch = chains[chainOf[cur[1]]];
                                if (ch.pa != p)
                                    ch.pb = p;
                            }
                            else
                            {
                                std::uint32_t const id = static_cast<std::uint32_t>(chains.size());
                                Chain ch;
                                ch.pts = cur;
                                ch.pa = p;
                                ch.edge = cls[cur[1]] == 1;
                                for (std::size_t k = 1; k + 1 < cur.size(); ++k)
                                {
                                    chainOf[cur[k]] = id;
                                    posOf[cur[k]] = static_cast<std::uint32_t>(k);
                                }
                                chains.push_back(std::move(ch));
                            }
                            cur.assign(1, q);
                        }
                    }
                }
                stamp.assign(segs.size(), 0);
                for (std::uint32_t c = 0; c < chains.size(); ++c)
                {
                    Chain& ch = chains[c];
                    for (std::size_t k = 0; k + 1 < ch.pts.size(); ++k)
                    {
                        ch.segs.push_back(static_cast<std::uint32_t>(segs.size()));
                        segs.push_back({ ch.pts[k], ch.pts[k + 1], c, static_cast<std::uint32_t>(k), ch.pa, ch.pb, true,
                                         ch.edge });
                        stamp.push_back(0);
                    }
                }
                grid.Frame(fr, 1.0);
                segCells.assign(grid.Cells(), {});
                for (std::uint32_t id = 0; id < segs.size(); ++id)
                {
                    double const* a = P(segs[id].a);
                    double const* b = P(segs[id].b);
                    grid.Along(a[0], a[1], b[0], b[1], 1e-6, [&](std::size_t c) { segCells[c].push_back(id); });
                }
                pointStart.assign(grid.Cells() + 1, 0);
                for (std::uint32_t i = 0; i < n; ++i)
                    ++pointStart[CellOf(i) + 1];
                for (std::size_t c = 0; c < grid.Cells(); ++c)
                    pointStart[c + 1] += pointStart[c];
                pointItems.assign(n, 0);
                std::vector<std::uint32_t> fill(pointStart.begin(), pointStart.end() - 1);
                for (std::uint32_t i = 0; i < n; ++i)
                    pointItems[fill[CellOf(i)]++] = i;
            }

            std::size_t CellOf(std::uint32_t i) const
            {
                return static_cast<std::size_t>(grid.Row(pt[i * 3 + 1])) * static_cast<std::size_t>(grid.nx) +
                       static_cast<std::size_t>(grid.Col(pt[i * 3]));
            }

            std::uint32_t SegOf(std::uint32_t a, std::uint32_t b,
                                std::unordered_map<std::uint64_t, std::uint32_t> const& direct) const
            {
                for (std::uint32_t q : { a, b })
                {
                    if (chainOf[q] == NONE)
                        continue;
                    Chain const& ch = chains[chainOf[q]];
                    std::uint32_t const k = posOf[q];
                    std::uint32_t const other = q == a ? b : a;
                    return ch.pts[k + 1] == other ? ch.segs[k] : ch.segs[k - 1];
                }
                auto const at = direct.find(static_cast<std::uint64_t>(std::min(a, b)) << 32 | std::max(a, b));
                return at == direct.end() ? NONE : at->second;
            }

            // The passages of the borders as they are: from the middle of every segment
            // but the tile's edge, across its piece, to the first other border of the
            // level within the frame's passage width
            void Rays()
            {
                std::unordered_map<std::uint64_t, std::uint32_t> direct;
                for (std::uint32_t id = 0; id < segs.size(); ++id)
                    if (segs[id].chain == NONE)
                        direct[static_cast<std::uint64_t>(std::min(segs[id].a, segs[id].b)) << 32 |
                               std::max(segs[id].a, segs[id].b)] = id;
                double const reach = fr.passage;
                rayCells.assign(grid.Cells(), {});
                for (auto const& piece : in.pieces)
                {
                    for (auto const& loop : piece.loops)
                    {
                        std::size_t const m = loop.size();
                        for (std::size_t k = 0; k < m; ++k)
                        {
                            std::uint32_t const a = loop[k];
                            std::uint32_t const b = loop[(k + 1) % m];
                            std::uint32_t const id = SegOf(a, b, direct);
                            if (id == NONE || segs[id].edge)
                                continue;
                            double const* A = P(a);
                            double const* B = P(b);
                            double const len = std::hypot(B[0] - A[0], B[1] - A[1]);
                            if (len <= 0.0)
                                continue;
                            double const o[2] = { (A[0] + B[0]) / 2.0, (A[1] + B[1]) / 2.0 };
                            double const d[2] = { -(B[1] - A[1]) / len, (B[0] - A[0]) / len };
                            double const oz = (A[2] + B[2]) / 2.0;
                            double best = reach;
                            std::uint32_t hit = NONE;
                            ++stampNow;
                            grid.Along(o[0], o[1], o[0] + d[0] * reach, o[1] + d[1] * reach, 1e-6,
                                       [&](std::size_t c)
                                       {
                                           for (std::uint32_t s : segCells[c])
                                           {
                                               if (stamp[s] == stampNow)
                                                   continue;
                                               stamp[s] = stampNow;
                                               Seg const& sg = segs[s];
                                               if (s == id || sg.a == a || sg.a == b || sg.b == a || sg.b == b)
                                                   continue;
                                               double t;
                                               double const* C = P(sg.a);
                                               double const* D = P(sg.b);
                                               if (!lineAt(C, D, o[0], o[1], d[0], d[1], t) || t <= 1e-9 || t >= best)
                                                   continue;
                                               double const x = o[0] + t * d[0];
                                               double const y = o[1] + t * d[1];
                                               Near const nr = nearest(C, D, x, y);
                                               if (nr.d > 1e-9)
                                                   continue;
                                               if (std::fabs(C[2] + nr.t * (D[2] - C[2]) - oz) >= fr.level)
                                                   continue;
                                               best = t;
                                               hit = s;
                                           }
                                       });
                            if (hit == NONE || segs[hit].edge)
                                continue;
                            double const mx = o[0] + d[0] * best / 2.0;
                            double const my = o[1] + d[1] * best / 2.0;
                            double const span = 2.0 * fr.passage;
                            std::uint32_t const r = static_cast<std::uint32_t>(rays.size());
                            rays.push_back({ { mx, my }, { d[0], d[1] }, oz, std::max(best - fr.cell, best / 2.0) });
                            grid.Along(mx - d[0] * span, my - d[1] * span, mx + d[0] * span, my + d[1] * span, 1e-6,
                                       [&](std::size_t c) { rayCells[c].push_back(r); });
                        }
                    }
                }
                report.passageRays = rays.size();
                rayStamp.assign(rays.size(), 0);
            }

            bool FloorAt(std::uint32_t piece, double x, double y, double& z, std::int64_t& row, std::int64_t& col) const
            {
                row = static_cast<std::int64_t>(std::floor(x / fl.cellSize)) - fl.x0;
                col = static_cast<std::int64_t>(std::floor(y / fl.cellSize)) - fl.y0;
                if (row < 0 || col < 0 || row >= fl.cells || col >= fl.cells)
                    return false;
                std::uint32_t const r0 = fl.pieceRuns[piece];
                std::uint32_t const r1 = fl.pieceRuns[piece + 1];
                std::uint32_t lo = r0;
                std::uint32_t hi = r1;
                while (lo < hi)
                {
                    std::uint32_t const mid = lo + (hi - lo) / 2;
                    if (fl.runRow[mid] < row || (fl.runRow[mid] == row && fl.runCol[mid] <= col))
                        lo = mid + 1;
                    else
                        hi = mid;
                }
                if (lo == r0)
                    return false;
                std::uint32_t const r = lo - 1;
                if (fl.runRow[r] != row || col >= fl.runCol[r] + fl.runLen[r])
                    return false;
                z = static_cast<double>(fl.z0 + fl.heights[runStart[r] + (col - fl.runCol[r])]) * fl.cellHeight;
                return true;
            }

            bool FloorFits(Chain const& ch, std::uint32_t i, std::uint32_t j) const
            {
                double const* A = P(ch.pts[i]);
                double const* B = P(ch.pts[j]);
                double const len = std::hypot(B[0] - A[0], B[1] - A[1]);
                int const samples = std::max(1, static_cast<int>(std::ceil(len / (fl.cellSize / 2.0))));
                double const c = fl.cellSize;
                for (int s = 0; s < samples; ++s)
                {
                    double const u = (s + 0.5) / samples;
                    double const x = A[0] + u * (B[0] - A[0]);
                    double const y = A[1] + u * (B[1] - A[1]);
                    double const z = A[2] + u * (B[2] - A[2]);
                    for (std::uint32_t piece : { ch.pa, ch.pb })
                    {
                        double zc;
                        std::int64_t row;
                        std::int64_t col;
                        if (piece >= in.pieces.size() || !FloorAt(piece, x, y, zc, row, col))
                            continue;
                        double const dev = std::fabs(z - zc);
                        if (dev <= prm.heightTolerance)
                            continue;
                        double base = 0.0;
                        double const cx = static_cast<double>(fl.x0 + row) * c;
                        double const cy = static_cast<double>(fl.y0 + col) * c;
                        for (std::uint32_t k = i; k <= j; ++k)
                        {
                            double const* p = P(ch.pts[k]);
                            if ((std::fabs(p[0] - cx) < c * 0.01 || std::fabs(p[0] - cx - c) < c * 0.01) &&
                                (std::fabs(p[1] - cy) < c * 0.01 || std::fabs(p[1] - cy - c) < c * 0.01))
                                base = std::max(base, std::fabs(p[2] - zc));
                        }
                        if (dev > base)
                            return false;
                    }
                }
                return true;
            }

            // The first border a ray from o along d meets on level z within reach, with the chain's run i..j
            // replaced by the segment A-B: its distance, or -1 where it meets none
            double Cast(double const* o, double const* d, double z, double reach, std::uint32_t chId, std::uint32_t i,
                        std::uint32_t j, double const* A, double const* B)
            {
                double best = reach;
                bool found = false;
                auto consider = [&](double const* C, double const* D)
                {
                    double const ex = D[0] - C[0];
                    double const ey = D[1] - C[1];
                    double const den = d[0] * ey - d[1] * ex;
                    if (den == 0.0)
                        return;
                    double const t = ((C[0] - o[0]) * ey - (C[1] - o[1]) * ex) / den;
                    double const u = ((C[0] - o[0]) * d[1] - (C[1] - o[1]) * d[0]) / den;
                    if (t <= 1e-9 || t >= best || u < -1e-12 || u > 1.0 + 1e-12)
                        return;
                    if (std::fabs(C[2] + std::clamp(u, 0.0, 1.0) * (D[2] - C[2]) - z) >= fr.level)
                        return;
                    best = t;
                    found = true;
                };
                consider(A, B);
                ++stampNow;
                grid.Along(o[0], o[1], o[0] + d[0] * reach, o[1] + d[1] * reach, 1e-6,
                           [&](std::size_t c)
                           {
                               for (std::uint32_t s : segCells[c])
                               {
                                   if (stamp[s] == stampNow)
                                       continue;
                                   stamp[s] = stampNow;
                                   Seg const& sg = segs[s];
                                   if (!sg.alive || (sg.chain == chId && sg.pos != NONE && sg.pos >= i && sg.pos < j))
                                       continue;
                                   consider(P(sg.a), P(sg.b));
                               }
                           });
                return found ? best : -1.0;
            }

            // Every passage whose line the segment A-B crosses keeps its width with it in place of the run i..j
            bool PassageFits(std::uint32_t chId, std::uint32_t i, std::uint32_t j)
            {
                Chain const& ch = chains[chId];
                double const* A = P(ch.pts[i]);
                double const* B = P(ch.pts[j]);
                double const span = 2.0 * fr.passage;
                std::vector<std::uint32_t> near;
                ++rayStampNow;
                grid.Along(A[0], A[1], B[0], B[1], 1e-6,
                           [&](std::size_t c)
                           {
                               for (std::uint32_t r : rayCells[c])
                               {
                                   if (rayStamp[r] == rayStampNow)
                                       continue;
                                   rayStamp[r] = rayStampNow;
                                   near.push_back(r);
                               }
                           });
                for (std::uint32_t r : near)
                {
                    Ray const& ray = rays[r];
                    double t;
                    if (!lineAt(A, B, ray.m[0], ray.m[1], ray.d[0], ray.d[1], t) || std::fabs(t) > span ||
                        nearest(A, B, ray.m[0] + t * ray.d[0], ray.m[1] + t * ray.d[1]).d > 1e-9)
                        continue;
                    double const back[2] = { -ray.d[0], -ray.d[1] };
                    double const ahead = Cast(ray.m, ray.d, ray.z, span, chId, i, j, A, B);
                    double const behind = Cast(ray.m, back, ray.z, span, chId, i, j, A, B);
                    if (ahead >= 0.0 && behind >= 0.0 && ahead + behind < ray.need - PASSAGE_SLACK)
                        return false;
                }
                return true;
            }

            bool Clear(std::uint32_t chId, std::uint32_t i, std::uint32_t j)
            {
                Chain const& ch = chains[chId];
                std::uint32_t const ia = ch.pts[i];
                std::uint32_t const ib = ch.pts[j];
                double const* A = P(ia);
                double const* B = P(ib);
                bool ok = true;
                ++stampNow;
                grid.Along(A[0], A[1], B[0], B[1], 1e-6,
                           [&](std::size_t c)
                           {
                               for (std::uint32_t s : segCells[c])
                               {
                                   if (!ok || stamp[s] == stampNow)
                                       continue;
                                   stamp[s] = stampNow;
                                   Seg const& sg = segs[s];
                                   if (!sg.alive || (sg.chain == chId && sg.pos != NONE && sg.pos >= i && sg.pos < j))
                                       continue;
                                   double x;
                                   double y;
                                   double const* C = P(sg.a);
                                   double const* D = P(sg.b);
                                   if (!meet(A, B, C, D, ia, ib, sg.a, sg.b, x, y))
                                       continue;
                                   if (sharePiece(ch.pa, ch.pb, sg.pa, sg.pb) ||
                                       std::fabs(heightAt(A, B, x, y) - heightAt(C, D, x, y)) < fr.level)
                                       ok = false;
                               }
                           });
                return ok;
            }

            bool Inside(Chain const& ch, std::uint32_t i, std::uint32_t j, double px, double py) const
            {
                bool in = false;
                for (std::uint32_t k = i; k <= j; ++k)
                {
                    double const* a = P(ch.pts[k]);
                    double const* b = P(ch.pts[k == j ? i : k + 1]);
                    if ((a[1] > py) != (b[1] > py) && px < a[0] + (py - a[1]) * (b[0] - a[0]) / (b[1] - a[1]))
                        in = !in;
                }
                return in;
            }

            bool Empty(std::uint32_t chId, std::uint32_t i, std::uint32_t j) const
            {
                Chain const& ch = chains[chId];
                std::uint32_t const ia = ch.pts[i];
                std::uint32_t const ib = ch.pts[j];
                double const* A = P(ia);
                double const* B = P(ib);
                double const reach = prm.borderDistance + 1e-6;
                bool ok = true;
                grid.Along(A[0], A[1], B[0], B[1], reach,
                           [&](std::size_t c)
                           {
                               for (std::uint32_t at = pointStart[c]; ok && at < pointStart[c + 1]; ++at)
                               {
                                   std::uint32_t const q = pointItems[at];
                                   if (!alive[q] || q == ia || q == ib ||
                                       (chainOf[q] == chId && posOf[q] > i && posOf[q] < j))
                                       continue;
                                   double const* p = P(q);
                                   Near const nr = nearest(A, B, p[0], p[1]);
                                   if (nr.d > reach)
                                       continue;
                                   if (!sharePiece(ch.pa, ch.pb, pieceA[q], pieceB[q]) &&
                                       std::fabs(p[2] - (A[2] + nr.t * (B[2] - A[2]))) >= fr.level)
                                       continue;
                                   if (nr.d == 0.0 || MeshStage::latticeInside(A, B, p, fr.cell / 2) ||
                                       Inside(ch, i, j, p[0], p[1]))
                                       ok = false;
                               }
                           });
                return ok;
            }

            bool Try(std::uint32_t chId, std::uint32_t i, std::uint32_t j, std::uint32_t& split)
            {
                Chain const& ch = chains[chId];
                double const* A = P(ch.pts[i]);
                double const* B = P(ch.pts[j]);
                double worst = 0.0;
                split = (i + j) / 2;
                bool fits = true;
                for (std::uint32_t k = i + 1; k < j; ++k)
                {
                    double const* p = P(ch.pts[k]);
                    Near const nr = nearest(A, B, p[0], p[1]);
                    double const dz = std::fabs(p[2] - (A[2] + nr.t * (B[2] - A[2])));
                    double const r = std::max(nr.d / prm.borderDistance, dz / prm.heightTolerance);
                    if (r > worst)
                    {
                        worst = r;
                        split = k;
                    }
                    if (nr.d > prm.borderDistance || dz > prm.heightTolerance)
                        fits = false;
                }
                return fits && FloorFits(ch, i, j) && PassageFits(chId, i, j) && Clear(chId, i, j) && Empty(chId, i, j);
            }

            void Replace(std::uint32_t chId, std::uint32_t i, std::uint32_t j)
            {
                Chain const& ch = chains[chId];
                Seg s = { ch.pts[i], ch.pts[j], chId, NONE, ch.pa, ch.pb, true, ch.edge };
                AddSeg(s);
                Chain const& same = chains[chId];
                for (std::uint32_t k = i + 1; k < j; ++k)
                {
                    keep[same.pts[k]] = 0;
                    alive[same.pts[k]] = 0;
                }
                for (std::uint32_t k = i; k < j; ++k)
                {
                    segs[same.segs[k]].alive = false;
                }
            }

            // The places strictly inside an edge run (its points in ascending t) where
            // another floor of the line lies, with its height from the run there, by t: the
            // line's other points, and the run's own points over the line's other segments
            std::vector<std::pair<double, double>> Marks(int s, std::vector<std::uint32_t> const& pts) const
            {
                int const axis = s == 0 || s == 2 ? 0 : 1;
                EdgeLine const& ln = edgeLines[s];
                std::size_t const m = pts.size();
                std::vector<double> t(m);
                std::vector<std::uint64_t> own(m);
                for (std::size_t k = 0; k < m; ++k)
                {
                    t[k] = P(pts[k])[axis];
                    own[k] = lineKey(&in.points[pts[k] * std::size_t(3)], s);
                }
                std::sort(own.begin(), own.end());
                std::vector<std::pair<double, double>> marks;
                auto runZ = [&](double x)
                {
                    std::size_t const k = static_cast<std::size_t>(std::upper_bound(t.begin(), t.end(), x) - t.begin());
                    double const* a = P(pts[k - 1]);
                    double const* b = P(pts[k]);
                    return a[2] + (x - t[k - 1]) / (t[k] - t[k - 1]) * (b[2] - a[2]);
                };
                auto pt0 = std::partition_point(ln.pts.begin(), ln.pts.end(),
                                                [&](LinePoint const& q) { return q.t <= t[0]; });
                for (auto q = pt0; q != ln.pts.end() && q->t < t[m - 1]; ++q)
                    if (!std::binary_search(own.begin(), own.end(), q->key))
                        marks.push_back({ q->t, std::fabs(q->z - runZ(q->t)) });
                auto sg0 = std::partition_point(ln.segs.begin(), ln.segs.end(),
                                                [&](LineSeg const& g) { return g.t0 < t[0] - ln.longest; });
                for (auto g = sg0; g != ln.segs.end() && g->t0 < t[m - 1]; ++g)
                {
                    if (g->t1 <= t[0] ||
                        (std::binary_search(own.begin(), own.end(), g->k0) &&
                         std::binary_search(own.begin(), own.end(), g->k1)))
                        continue;
                    auto k = std::lower_bound(t.begin() + 1, t.end() - 1, g->t0);
                    for (; k != t.end() - 1 && *k <= g->t1; ++k)
                    {
                        double const zg = g->z0 + (*k - g->t0) / (g->t1 - g->t0) * (g->z1 - g->z0);
                        marks.push_back({ *k, std::fabs(P(pts[k - t.begin()])[2] - zg) });
                    }
                }
                std::sort(marks.begin(), marks.end());
                return marks;
            }

            // An edge run by height alone, from its points in ascending coordinate along
            // the edge, kept apart from the line's other floors: a span is not cut over a
            // mark nearer than the level plus the span's change and the most another run's
            // cut may change (so neither a point nor a new segment of another floor comes
            // within the level of it). Both tiles hold the same line, so both cut alike
            void CutEdge(std::uint32_t chId)
            {
                Chain const& ch = chains[chId];
                std::size_t const m = ch.pts.size() - 1;
                double const* first = P(ch.pts[1]);
                int const sides = fr.OnEdge(first[0], first[1]);
                int const axis = sides & 5 ? 0 : 1; // the coordinate that runs along the line
                int const side = sides & 1 ? 0 : sides & 2 ? 1 : sides & 4 ? 2 : 3;
                std::vector<std::uint32_t> pts = ch.pts;
                if (P(pts.front())[axis] > P(pts.back())[axis])
                    std::reverse(pts.begin(), pts.end());
                std::vector<std::pair<double, double>> const marks = Marks(side, pts);
                std::vector<std::pair<std::size_t, std::size_t>> stack = { { 0, m } };
                std::vector<std::uint8_t> drop(m + 1, 0);
                while (!stack.empty())
                {
                    auto const [i, j] = stack.back();
                    stack.pop_back();
                    if (j - i < 2)
                        continue;
                    double const* a = P(pts[i]);
                    double const* b = P(pts[j]);
                    double worst = -1.0;
                    std::size_t at = i + 1;
                    for (std::size_t k = i + 1; k < j; ++k)
                    {
                        double const* p = P(pts[k]);
                        double const z = a[2] + (p[axis] - a[axis]) / (b[axis] - a[axis]) * (b[2] - a[2]);
                        double const dev = std::fabs(p[2] - z);
                        if (dev > worst)
                        {
                            worst = dev;
                            at = k;
                        }
                    }
                    if (worst <= prm.heightTolerance)
                    {
                        double const need = fr.level + worst + prm.heightTolerance;
                        auto mk = std::partition_point(marks.begin(), marks.end(),
                                                       [&](std::pair<double, double> const& e)
                                                       { return e.first <= a[axis]; });
                        while (mk != marks.end() && mk->first < b[axis] && mk->second >= need)
                            ++mk;
                        if (mk == marks.end() || mk->first >= b[axis])
                        {
                            for (std::size_t k = i + 1; k < j; ++k)
                                drop[k] = 1;
                            continue;
                        }
                        // split at the run's point nearest the mark
                        at = i + 1;
                        for (std::size_t k = i + 2; k < j; ++k)
                            if (std::fabs(P(pts[k])[axis] - mk->first) < std::fabs(P(pts[at])[axis] - mk->first))
                                at = k;
                    }
                    stack.push_back({ at, j });
                    stack.push_back({ i, at });
                }
                bool const reversed = pts.front() != ch.pts.front();
                std::vector<std::uint32_t> kept;
                for (std::size_t k = 0; k <= m; ++k)
                    if (!drop[reversed ? m - k : k])
                        kept.push_back(static_cast<std::uint32_t>(k));
                for (std::size_t e = 0; e + 1 < kept.size(); ++e)
                    if (kept[e + 1] - kept[e] > 1)
                        Replace(chId, kept[e], kept[e + 1]);
                ++report.edgeRuns;
                report.edgeRemoved += m + 1 - kept.size();
            }

            void CutChain(std::uint32_t chId)
            {
                std::vector<std::pair<std::uint32_t, std::uint32_t>> stack = {
                    { 0, static_cast<std::uint32_t>(chains[chId].pts.size() - 1) }
                };
                while (!stack.empty())
                {
                    auto const [i, j] = stack.back();
                    stack.pop_back();
                    if (j - i < 2)
                        continue;
                    std::uint32_t split;
                    if (Try(chId, i, j, split))
                    {
                        Replace(chId, i, j);
                        continue;
                    }
                    stack.push_back({ split, j });
                    stack.push_back({ i, split });
                }
            }

            void Run()
            {
                Anchor();
                Walk();
                Rays();
                for (std::uint32_t c = 0; c < chains.size(); ++c)
                    if (chains[c].edge)
                        CutEdge(c);
                for (std::uint32_t c = 0; c < chains.size(); ++c)
                    if (!chains[c].edge)
                        CutChain(c);
                report.chains = chains.size();
            }

            void Deviations()
            {
                for (Chain const& ch : chains)
                {
                    std::size_t last = 0;
                    for (std::size_t k = 1; k < ch.pts.size(); ++k)
                    {
                        if (!keep[ch.pts[k]])
                            continue;
                        double const* A = P(ch.pts[last]);
                        double const* B = P(ch.pts[k]);
                        for (std::size_t r = last + 1; r < k; ++r)
                        {
                            double const* p = P(ch.pts[r]);
                            Near const nr = nearest(A, B, p[0], p[1]);
                            report.plan.Add(nr.d);
                            report.height.Add(std::fabs(p[2] - (A[2] + nr.t * (B[2] - A[2]))));
                        }
                        last = k;
                    }
                }
            }

            std::string Edges(int& read) const
            {
                int const toX[4] = { 0, -1, 0, 1 };
                int const toY[4] = { 1, 0, -1, 0 };
                std::string edges = "[";
                read = 0;
                for (int s = 0; s < 4; ++s)
                {
                    read |= views[s].st ? 1 << s : 0;
                    std::uint32_t points = 0;
                    std::uint64_t hash = 0;
                    for (std::uint32_t i = 0; i < n; ++i)
                    {
                        if (!keep[i] || !(in.flags[i] & MeshStage::POINT_TILE_EDGE) ||
                            !((fr.OnEdge(pt[i * 3], pt[i * 3 + 1]) >> s) & 1))
                            continue;
                        float const* p = &in.points[i * std::size_t(3)];
                        if (views[s].st && !views[s].at.count(lineKey(p, s)))
                            continue;
                        ++points;
                        hash += mixed(mixed(mixed(bitsOf(p[0])) ^ bitsOf(p[1])) ^ bitsOf(p[2]));
                    }
                    char text[24];
                    std::snprintf(text, sizeof(text), "%016llx", static_cast<unsigned long long>(hash));
                    edges += std::string(s ? "," : "") + "{\"to\":[" + std::to_string(in.tileX + toX[s]) + "," +
                             std::to_string(in.tileY + toY[s]) + "],\"points\":" + std::to_string(points) +
                             ",\"hash\":\"" + text + "\"}";
                }
                return edges + "]";
            }
        };
    } // namespace

    int TileFrame::OnEdge(double x, double y) const
    {
        double const tol = cell / 4.0;
        return (std::fabs(y - lines[0]) < tol ? 1 : 0) | (std::fabs(x - lines[1]) < tol ? 2 : 0) |
               (std::fabs(y - lines[2]) < tol ? 4 : 0) | (std::fabs(x - lines[3]) < tol ? 8 : 0);
    }

    bool tileFrame(Stage const& borders, FloorHeights const& floor, TileFrame& frame, std::string& error)
    {
        double const walkableHeight = MeshStage::param(borders, "walkableHeight", -1.0);
        double const walkableRadius = MeshStage::param(borders, "walkableRadius", -1.0);
        if (!(floor.cellSize > 0.0) || !(floor.cellHeight > 0.0) || floor.cells <= 0 || walkableHeight < 0.0 ||
            walkableRadius < 0.0)
        {
            error = "header: the borders stage needs params walkableHeight and "
                    "walkableRadius, its heights file a cell";
            return false;
        }
        if (floor.map != borders.map || floor.tileX != borders.tileX || floor.tileY != borders.tileY ||
            floor.pieceRuns.size() != borders.pieces.size() + 1)
        {
            error = "bad-piece: the heights file is not the borders stage's (map, tile "
                    "or pieces)";
            return false;
        }
        double const c = floor.cellSize;
        frame.cell = c;
        frame.cellHeight = floor.cellHeight;
        frame.level = walkableHeight * floor.cellHeight;
        frame.passage = 3.0 - 2.0 * walkableRadius * c;
        frame.lines[0] = static_cast<double>(floor.y0) * c;
        frame.lines[1] = static_cast<double>(floor.x0 + floor.cells) * c;
        frame.lines[2] = static_cast<double>(floor.y0 + floor.cells) * c;
        frame.lines[3] = static_cast<double>(floor.x0) * c;
        return true;
    }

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
        std::string out = "{\"bin\":" + num(bin) + ",\"n\":" + std::to_string(n) + ",\"p99\":" + num(Quantile(0.99)) +
                          ",\"max\":" + num(max) + ",\"counts\":[";
        for (std::size_t k = 0; k < counts.size(); ++k)
            out += (k ? "," : "") + std::to_string(counts[k]);
        return out + "]}";
    }

    std::string PointsReport::Json() const
    {
        char const* const sizes[6] = { "3", "4", "5-8", "9-16", "17-64", "65+" };
        std::string bySize;
        for (int k = 0; k < 6; ++k)
            bySize += std::string(k ? "," : "") + "\"" + sizes[k] + "\":" + std::to_string(loopsBySize[k]);
        std::string floor[2];
        for (int w = 0; w < 2; ++w)
            for (int a = 0; a < 17; ++a)
                if ((w ? gained : lost)[a] > 0.0)
                    floor[w] += std::string(floor[w].empty() ? "" : ",") + "\"" + std::to_string(a) +
                                "\":" + num((w ? gained : lost)[a]);
        return "{\"pointsBefore\":" + std::to_string(pointsBefore) + ",\"pointsAfter\":" + std::to_string(pointsAfter) +
               ",\"loops\":" + std::to_string(loops) + ",\"loopsBySize\":{" + bySize +
               "},\"chains\":" + std::to_string(chains) + ",\"anchoredLoops\":" + std::to_string(anchoredLoops) +
               ",\"edgeRuns\":" + std::to_string(edgeRuns) + ",\"edgeRemoved\":" + std::to_string(edgeRemoved) +
               ",\"passageRays\":" + std::to_string(passageRays) +
               ",\"repairedChains\":" + std::to_string(repairedChains) +
               ",\"repairRounds\":" + std::to_string(repairRounds) + ",\"deviation\":{\"plan\":" + plan.Json() +
               ",\"height\":" + height.Json() + "},\"floor\":{\"lost\":{" + floor[0] + "},\"gained\":{" + floor[1] +
               "}}}";
    }

    std::string PointsCheck::Json() const
    {
        std::string out = std::string("{\"ok\":") + (Ok() ? "true" : "false");
        std::pair<char const*, std::uint64_t> const counts[] = { { "structure", structure },
                                                                 { "fixedRemoved", fixedRemoved },
                                                                 { "loopFaults", loopFaults },
                                                                 { "holes", holes },
                                                                 { "crossings", crossings },
                                                                 { "regions", regions },
                                                                 { "planFaults", planFaults },
                                                                 { "heightFaults", heightFaults },
                                                                 { "floorFaults", floorFaults },
                                                                 { "passages", passages },
                                                                 { "segments", segments },
                                                                 { "changed", changed },
                                                                 { "rays", rays },
                                                                 { "inputCrossings", inputCrossings } };
        for (auto const& [name, value] : counts)
            out += std::string(",\"") + name + "\":" + std::to_string(value);
        if (!first.empty())
            out += ",\"first\":" + quote(first);
        return out + "}";
    }

    void keepPoints(Stage const& borders, std::vector<std::uint8_t> const& keep, Stage& out,
                    std::vector<std::uint32_t>& oldIndex)
    {
        out = Stage();
        out.map = borders.map;
        out.tileX = borders.tileX;
        out.tileY = borders.tileY;
        out.stage = "points";
        std::size_t const n = borders.flags.size();
        std::vector<std::uint8_t> used(n, 0);
        for (auto const& piece : borders.pieces)
            for (auto const& loop : piece.loops)
                for (std::uint32_t i : loop)
                    used[i] = keep[i];
        std::vector<std::uint32_t> neu(n, NONE);
        oldIndex.clear();
        for (std::uint32_t i = 0; i < n; ++i)
        {
            if (!used[i])
                continue;
            neu[i] = static_cast<std::uint32_t>(oldIndex.size());
            oldIndex.push_back(i);
            out.points.insert(out.points.end(), &borders.points[i * std::size_t(3)],
                              &borders.points[i * std::size_t(3)] + 3);
            out.flags.push_back(borders.flags[i]);
        }
        out.pieces.resize(borders.pieces.size());
        for (std::size_t p = 0; p < borders.pieces.size(); ++p)
        {
            out.pieces[p].area = borders.pieces[p].area;
            for (auto const& loop : borders.pieces[p].loops)
            {
                std::vector<std::uint32_t> kept;
                for (std::uint32_t i : loop)
                    if (keep[i])
                        kept.push_back(neu[i]);
                out.pieces[p].loops.push_back(std::move(kept));
            }
        }
    }

    void floorChange(Stage const& st, FloorHeights const& fl, double lost[17], double gained[17])
    {
        std::fill(lost, lost + 17, 0.0);
        std::fill(gained, gained + 17, 0.0);
        if (fl.pieceRuns.size() != st.pieces.size() + 1 || !(fl.cellSize > 0.0))
            return;
        double const c = fl.cellSize;
        std::vector<std::pair<std::int64_t, double>> hits;
        std::vector<std::pair<std::int64_t, std::int64_t>> inside;
        for (std::size_t p = 0; p < st.pieces.size(); ++p)
        {
            std::uint32_t const area = st.pieces[p].area;
            if (area > 16)
                continue;
            hits.clear();
            for (auto const& loop : st.pieces[p].loops)
            {
                std::size_t const m = loop.size();
                for (std::size_t k = 0; k < m; ++k)
                {
                    float const* a = &st.points[loop[k] * std::size_t(3)];
                    float const* b = &st.points[loop[(k + 1) % m] * std::size_t(3)];
                    double const ax = a[0] / c - static_cast<double>(fl.x0);
                    double const bx = b[0] / c - static_cast<double>(fl.x0);
                    if (ax == bx)
                        continue;
                    double const ay = a[1] / c - static_cast<double>(fl.y0);
                    double const by = b[1] / c - static_cast<double>(fl.y0);
                    std::int64_t r0 = static_cast<std::int64_t>(std::ceil(std::min(ax, bx) - 0.5));
                    std::int64_t r1 = static_cast<std::int64_t>(std::ceil(std::max(ax, bx) - 0.5));
                    r0 = std::max<std::int64_t>(r0, 0);
                    r1 = std::min<std::int64_t>(r1, fl.cells);
                    for (std::int64_t r = r0; r < r1; ++r)
                        hits.push_back({ r, ay + (static_cast<double>(r) + 0.5 - ax) / (bx - ax) * (by - ay) });
                }
            }
            std::sort(hits.begin(), hits.end());
            std::uint32_t run = fl.pieceRuns[p];
            std::uint32_t const runEnd = fl.pieceRuns[p + 1];
            std::size_t h = 0;
            std::uint64_t lostCells = 0;
            std::uint64_t gainedCells = 0;
            while (h < hits.size() || run < runEnd)
            {
                std::int64_t const row = std::min(h < hits.size() ? hits[h].first : INT64_MAX,
                                                  run < runEnd ? static_cast<std::int64_t>(fl.runRow[run]) : INT64_MAX);
                inside.clear();
                std::size_t const h0 = h;
                while (h < hits.size() && hits[h].first == row)
                    ++h;
                for (std::size_t k = h0; k + 1 < h; k += 2)
                {
                    std::int64_t const a =
                        std::max<std::int64_t>(0, static_cast<std::int64_t>(std::ceil(hits[k].second - 0.5)));
                    std::int64_t const b = std::min<std::int64_t>(
                        fl.cells, static_cast<std::int64_t>(std::ceil(hits[k + 1].second - 0.5)));
                    if (a < b)
                        inside.push_back({ a, b });
                }
                std::uint64_t in = 0;
                for (auto const& [a, b] : inside)
                    in += static_cast<std::uint64_t>(b - a);
                std::uint64_t own = 0;
                std::uint64_t both = 0;
                std::size_t at = 0;
                while (run < runEnd && fl.runRow[run] == row)
                {
                    std::int64_t const a = fl.runCol[run];
                    std::int64_t const b = a + fl.runLen[run];
                    own += static_cast<std::uint64_t>(b - a);
                    while (at < inside.size() && inside[at].second <= a)
                        ++at;
                    for (std::size_t k = at; k < inside.size() && inside[k].first < b; ++k)
                        both +=
                            static_cast<std::uint64_t>(std::min(b, inside[k].second) - std::max(a, inside[k].first));
                    ++run;
                }
                lostCells += own - both;
                gainedCells += in - both;
            }
            lost[area] += static_cast<double>(lostCells) * c * c;
            gained[area] += static_cast<double>(gainedCells) * c * c;
        }
    }

    bool cutPoints(Stage const& borders, FloorHeights const& floor, Stage const* const neighbours[4],
                   PointsParams const& params, PointsResult& result, std::string& error)
    {
        result = PointsResult();
        TileFrame frame;
        if (borders.stage != "borders")
        {
            error = "header: stage " + borders.stage + " is not borders";
            return false;
        }
        if (!(params.borderDistance > 0.0) || !(params.heightTolerance > 0.0))
        {
            error = "params: borderDistance and heightTolerance must be above 0";
            return false;
        }
        if (!tileFrame(borders, floor, frame, error))
            return false;
        Stage const* none[4] = {};
        Stage const* const* const views = neighbours ? neighbours : none;
        Cutter cut(borders, floor, frame, params);
        cut.Prepare(views);
        cut.Run();

        auto build = [&]()
        {
            keepPoints(borders, cut.keep, result.stage, result.oldIndex);
            result.stage.params = { { "cell", floor.cellSize }, { "cellHeight", floor.cellHeight } };
            for (char const* name : { "walkableHeight", "walkableClimb", "walkableRadius" })
                result.stage.params.push_back({ name, MeshStage::param(borders, name, 0.0) });
            result.stage.params.push_back({ "borderDistance", params.borderDistance });
            result.stage.params.push_back({ "heightTolerance", params.heightTolerance });
            result.stage.params.push_back({ "passageWidth", frame.passage });
            result.check = checkPoints(borders, floor, views, result.stage);
        };
        build();
        std::vector<std::uint8_t> restored(cut.chains.size(), 0);
        while (!result.check.Ok() && params.repair && cut.report.repairRounds < 64)
        {
            std::uint32_t now = 0;
            for (std::uint32_t p : result.check.blame)
            {
                std::uint32_t const c = p < cut.n ? cut.chainOf[p] : NONE;
                if (c == NONE || cut.chains[c].edge || restored[c])
                    continue;
                restored[c] = 1;
                for (std::uint32_t q : cut.chains[c].pts)
                    cut.keep[q] = 1;
                ++now;
            }
            if (!now)
                break;
            cut.report.repairedChains += now;
            ++cut.report.repairRounds;
            build();
        }

        PointsReport& rep = cut.report;
        rep.pointsBefore = borders.flags.size();
        rep.pointsAfter = result.stage.flags.size();
        for (auto const& piece : result.stage.pieces)
        {
            for (auto const& loop : piece.loops)
            {
                std::size_t const m = loop.size();
                ++rep.loops;
                ++rep.loopsBySize[m <= 3 ? 0 : m == 4 ? 1 : m <= 8 ? 2 : m <= 16 ? 3 : m <= 64 ? 4 : 5];
            }
        }
        rep.plan.bin = 0.005;
        rep.height.bin = 0.01;
        cut.Deviations();
        floorChange(result.stage, floor, rep.lost, rep.gained);
        result.report = rep;
        result.stage.fields.push_back({ "edges", cut.Edges(result.neighboursRead) });
        if (std::string const* links = MeshStage::field(borders, "links"))
            result.stage.fields.push_back({ "links", *links });
        result.stage.fields.push_back({ "report", rep.Json() });
        result.stage.fields.push_back({ "check", result.check.Json() });
        int const toX[4] = { 0, -1, 0, 1 };
        int const toY[4] = { 1, 0, -1, 0 };
        std::string read;
        for (int s = 0; s < 4; ++s)
            if (result.neighboursRead & (1 << s))
                read += std::string(read.empty() ? "" : ",") + "[" + std::to_string(borders.tileX + toX[s]) + "," +
                        std::to_string(borders.tileY + toY[s]) + "]";
        result.stage.fields.push_back({ "run", "{\"neighbours\":[" + read + "]}" });
        return true;
    }

    bool runStage(std::string const& set, int map, std::vector<std::pair<int, int>> const& tiles,
                  PointsParams const& params, double (*peakMegabytes)())
    {
        using Clock = std::chrono::steady_clock;
        auto const since = [](Clock::time_point t)
        { return std::chrono::duration<double>(Clock::now() - t).count(); };
        std::string const in = set + "/borders";
        std::string const outDir = set + "/points";
        int const toX[4] = { 0, -1, 0, 1 };
        int const toY[4] = { 1, 0, -1, 0 };
        bool ok = true;
        for (auto const& [tileX, tileY] : tiles)
        {
            auto const start = Clock::now();
            std::string const name = MeshStage::fileName(map, tileX, tileY);
            Stage borders;
            FloorHeights floor;
            Stage beside[4];
            Stage const* neighbours[4] = {};
            std::string error;
            bool read = MeshStage::readFile(in + "/" + name, borders, error) &&
                        MeshStage::readFloorFile(in + "/" + MeshStage::floorFileName(map, tileX, tileY), floor, error);
            for (int s = 0; s < 4 && read; ++s)
            {
                std::string const path = in + "/" + MeshStage::fileName(map, tileX + toX[s], tileY + toY[s]);
                if (!std::filesystem::exists(path))
                    continue;
                read = MeshStage::readFile(path, beside[s], error);
                neighbours[s] = &beside[s];
            }
            double const readSeconds = since(start);
            auto const cutStart = Clock::now();
            PointsResult result;
            if (!read || !cutPoints(borders, floor, neighbours, params, result, error))
            {
                std::printf("points %s: REFUSED %s\n", name.c_str(), error.c_str());
                ok = false;
                continue;
            }
            double const cutSeconds = since(cutStart);
            double const peak = peakMegabytes ? peakMegabytes() : 0.0;
            for (auto& [field, text] : result.stage.fields)
                if (field == "run" && !text.empty() && text.back() == '}')
                    text = text.substr(0, text.size() - 1) + ",\"seconds\":{\"read\":" + num(readSeconds) +
                           ",\"cut\":" + num(cutSeconds) + "},\"peakMB\":" + num(peak) + "}";

            std::error_code made;
            std::filesystem::create_directories(outDir, made);
            if (!MeshStage::writeFile(outDir + "/" + name, result.stage, error))
            {
                std::printf("points %s: FAILED writing: %s\n", name.c_str(), error.c_str());
                ok = false;
                continue;
            }

            PointsReport const& r = result.report;
            double lost = 0.0;
            double gained = 0.0;
            for (int a = 0; a < 17; ++a)
            {
                lost += r.lost[a];
                gained += r.gained[a];
            }
            int sides = 0;
            for (int s = 0; s < 4; ++s)
                sides += (result.neighboursRead >> s) & 1;
            std::printf("points %s: %llu points become %llu, %.1f s (read %.1f, cut %.1f), peak %.0f MB; %llu loops "
                        "(%llu of 3 points, %llu of 4); deviation p99 %.3f max %.3f yd, height p99 %.2f max %.2f yd; "
                        "floor lost %.1f gained %.1f yd2; %u chains repaired in %u rounds; %d neighbours read; "
                        "check %s%s\n",
                        name.c_str(), static_cast<unsigned long long>(r.pointsBefore),
                        static_cast<unsigned long long>(r.pointsAfter), since(start), readSeconds, cutSeconds, peak,
                        static_cast<unsigned long long>(r.loops), static_cast<unsigned long long>(r.loopsBySize[0]),
                        static_cast<unsigned long long>(r.loopsBySize[1]), r.plan.Quantile(0.99), r.plan.max,
                        r.height.Quantile(0.99), r.height.max, lost, gained, r.repairedChains, r.repairRounds, sides,
                        result.check.Ok() ? "ok" : "FAULT ", result.check.first.c_str());
            ok = result.check.Ok() && ok;
        }
        return ok;
    }
} // namespace MMAP::MeshPoints
