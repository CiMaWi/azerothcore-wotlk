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

#include "MeshClasses.h"
#include <algorithm>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>
#include <memory>
#include <unordered_map>

namespace MMAP::MeshClasses
{
    namespace
    {
        using MeshFaces::FaceFile;

        constexpr std::uint32_t MAGIC = 0x534c434du; // 'MCLS'
        constexpr std::uint32_t END = 0x444e454du;   // 'MEND'
        constexpr std::uint32_t VERSION = 1;
        constexpr double GRID = 1600.0 / 3.0;    // yd, a map tile's side
        constexpr double LATTICE = GRID / 256.0; // yd: the terrain's corners and square centres lie on this lattice
        constexpr double LATTICE_OFF = 0.02;     // yd: a terrain corner further from the lattice is off it
        constexpr double CELL = 2.0;             // yd: the lookup grid's cell
        constexpr double RISE = 0.02;            // yd: the two floors of a step lie at least this far apart in height
        constexpr double SAMPLE = 0.25;          // yd: how far apart along a step the rule looks at what stands on it
        constexpr double SAME_WAY = 0.5;         // two faces look the same way in plan view: within 60 degrees
        constexpr double STAND = 0.1;            // yd, across a face: a face standing on it starts this near its top
        constexpr double EDGE = 1e-3;            // yd: a place this near a face's end along it lies at that end
        constexpr double UNDERSIDE = -0.7071067811865476; // a unit normal's z below this: an underside (135 degrees)
        // a unit normal's z at 100, 110 and 120 degrees from straight up: the counts by lean
        constexpr double LEAN[3] = { -0.17364817766693033, -0.3420201433256687, -0.5 };
        constexpr double RIM = 0.5;              // yd: a terrain face this near a tile not loaded may miss a neighbour
        constexpr std::uint32_t NONE = 0xffffffffu;
        constexpr std::uint8_t KIND_FLOOR = 1; // a floor by the face file
        constexpr std::uint8_t KIND_STEP = 2;  // a face Step judges
        char const* const ORIGINS[3] = { "terrain", "wmo", "m2" };

        struct Vec
        {
            double x = 0.0;
            double y = 0.0;
            double z = 0.0;
        };

        Vec operator-(Vec const& a, Vec const& b) { return { a.x - b.x, a.y - b.y, a.z - b.z }; }
        Vec operator+(Vec const& a, Vec const& b) { return { a.x + b.x, a.y + b.y, a.z + b.z }; }
        Vec operator*(Vec const& a, double s) { return { a.x * s, a.y * s, a.z * s }; }
        double dot(Vec const& a, Vec const& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

        Vec cross(Vec const& a, Vec const& b)
        {
            return { a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x };
        }

        double clamp01(double v) { return v < 0.0 ? 0.0 : v > 1.0 ? 1.0 : v; }

        struct Tri
        {
            Vec v[3];
        };

        // the point of triangle t nearest to p (Ericson, Real-Time Collision Detection 5.1.5)
        Vec closestOnTriangle(Vec const& p, Tri const& t)
        {
            Vec const& a = t.v[0];
            Vec const& b = t.v[1];
            Vec const& c = t.v[2];
            Vec const ab = b - a;
            Vec const ac = c - a;
            Vec const ap = p - a;
            double const d1 = dot(ab, ap);
            double const d2 = dot(ac, ap);
            if (d1 <= 0.0 && d2 <= 0.0)
                return a;
            Vec const bp = p - b;
            double const d3 = dot(ab, bp);
            double const d4 = dot(ac, bp);
            if (d3 >= 0.0 && d4 <= d3)
                return b;
            double const vc = d1 * d4 - d3 * d2;
            if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0)
                return a + ab * (d1 / (d1 - d3));
            Vec const cp = p - c;
            double const d5 = dot(ab, cp);
            double const d6 = dot(ac, cp);
            if (d6 >= 0.0 && d5 <= d6)
                return c;
            double const vb = d5 * d2 - d1 * d6;
            if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0)
                return a + ac * (d2 / (d2 - d6));
            double const va = d3 * d6 - d5 * d4;
            if (va <= 0.0 && d4 - d3 >= 0.0 && d5 - d6 >= 0.0)
                return b + (c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6)));
            double const sum = va + vb + vc;
            return a + ab * (vb / sum) + ac * (vc / sum);
        }

        // where the segment p to q crosses triangle t (not where it lies in its plane)
        bool segmentCrosses(Vec const& p, Vec const& q, Tri const& t, Vec& at)
        {
            Vec const d = q - p;
            Vec const e1 = t.v[1] - t.v[0];
            Vec const e2 = t.v[2] - t.v[0];
            Vec const h = cross(d, e2);
            double const det = dot(e1, h);
            if (det * det <= 1e-20 * dot(e1, e1) * dot(e2, e2) * dot(d, d))
                return false;
            Vec const s = p - t.v[0];
            double const u = dot(s, h) / det;
            if (u < 0.0 || u > 1.0)
                return false;
            Vec const k = cross(s, e1);
            double const v = dot(d, k) / det;
            if (v < 0.0 || u + v > 1.0)
                return false;
            double const along = dot(e2, k) / det;
            if (along < 0.0 || along > 1.0)
                return false;
            at = p + d * along;
            return true;
        }

        // the nearest points of two segments (Ericson 5.1.9)
        void closestOfSegments(Vec const& p1, Vec const& q1, Vec const& p2, Vec const& q2, Vec& c1, Vec& c2)
        {
            Vec const d1 = q1 - p1;
            Vec const d2 = q2 - p2;
            Vec const r = p1 - p2;
            double const a = dot(d1, d1);
            double const e = dot(d2, d2);
            double const f = dot(d2, r);
            double s = 0.0;
            double t = 0.0;
            if (a > 1e-18 && e > 1e-18)
            {
                double const b = dot(d1, d2);
                double const c = dot(d1, r);
                double const denom = a * e - b * b;
                s = denom > 1e-12 * a * e ? clamp01((b * f - c * e) / denom) : 0.0;
                t = (b * s + f) / e;
                if (t < 0.0)
                {
                    t = 0.0;
                    s = clamp01(-c / a);
                }
                else if (t > 1.0)
                {
                    t = 1.0;
                    s = clamp01((b - c) / a);
                }
            }
            else if (a > 1e-18)
                s = clamp01(-dot(d1, r) / a);
            else if (e > 1e-18)
                t = clamp01(f / e);
            c1 = p1 + d1 * s;
            c2 = p2 + d2 * t;
        }

        // Whether two triangles touch: they come within `reach` of each other or cross. points: where, on b (the
        // corners of each near the other and the crossings; the nearest points of their edges only without those)
        bool touching(Tri const& a, Tri const& b, double reach, std::vector<Vec>* points)
        {
            double const reach2 = reach * reach;
            bool any = false;
            auto add = [&](Vec const& p)
            {
                any = true;
                if (!points)
                    return;
                for (Vec const& q : *points)
                    if (std::fabs(q.x - p.x) < 1e-3 && std::fabs(q.y - p.y) < 1e-3 && std::fabs(q.z - p.z) < 1e-3)
                        return;
                points->push_back(p);
            };
            auto within = [&](Vec const& p, Vec const& q)
            {
                Vec const d = p - q;
                return dot(d, d) <= reach2;
            };
            for (int k = 0; k < 3; ++k)
            {
                Vec const q = closestOnTriangle(a.v[k], b);
                if (within(a.v[k], q))
                    add(q);
                if (within(b.v[k], closestOnTriangle(b.v[k], a)))
                    add(b.v[k]);
                if (any && !points)
                    return true;
            }
            Vec at;
            for (int k = 0; k < 3; ++k)
            {
                if (segmentCrosses(a.v[k], a.v[(k + 1) % 3], b, at))
                    add(at);
                if (segmentCrosses(b.v[k], b.v[(k + 1) % 3], a, at))
                    add(at);
                if (any && !points)
                    return true;
            }
            if (any)
                return true;
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j)
                {
                    Vec c1, c2;
                    closestOfSegments(a.v[i], a.v[(i + 1) % 3], b.v[j], b.v[(j + 1) % 3], c1, c2);
                    if (within(c1, c2))
                        add(c2);
                }
            return any;
        }

        // plan view
        double planCross(Vec const& a, Vec const& b, Vec const& c)
        {
            return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
        }

        double planToSegment(Vec const& p, Vec const& a, Vec const& b)
        {
            double const dx = b.x - a.x;
            double const dy = b.y - a.y;
            double const len2 = dx * dx + dy * dy;
            double const t = len2 > 0.0 ? clamp01(((p.x - a.x) * dx + (p.y - a.y) * dy) / len2) : 0.0;
            double const ex = p.x - (a.x + dx * t);
            double const ey = p.y - (a.y + dy * t);
            return std::sqrt(ex * ex + ey * ey);
        }

        bool planInside(Vec const& p, Tri const& t)
        {
            double const c0 = planCross(t.v[0], t.v[1], p);
            double const c1 = planCross(t.v[1], t.v[2], p);
            double const c2 = planCross(t.v[2], t.v[0], p);
            if (c0 == 0.0 && c1 == 0.0 && c2 == 0.0)
                return false; // a face on edge in plan view: its edges decide
            return (c0 >= 0.0 && c1 >= 0.0 && c2 >= 0.0) || (c0 <= 0.0 && c1 <= 0.0 && c2 <= 0.0);
        }

        double planToTriangle(Vec const& p, Tri const& t)
        {
            if (planInside(p, t))
                return 0.0;
            return std::min({ planToSegment(p, t.v[0], t.v[1]), planToSegment(p, t.v[1], t.v[2]),
                              planToSegment(p, t.v[2], t.v[0]) });
        }

        double planOfSegments(Vec const& a0, Vec const& a1, Vec const& b0, Vec const& b1)
        {
            double const o1 = planCross(a0, a1, b0);
            double const o2 = planCross(a0, a1, b1);
            double const o3 = planCross(b0, b1, a0);
            double const o4 = planCross(b0, b1, a1);
            bool const aCrosses = (o1 < 0.0 && o2 > 0.0) || (o1 > 0.0 && o2 < 0.0);
            bool const bCrosses = (o3 < 0.0 && o4 > 0.0) || (o3 > 0.0 && o4 < 0.0);
            if (aCrosses && bCrosses)
                return 0.0;
            return std::min({ planToSegment(a0, b0, b1), planToSegment(a1, b0, b1), planToSegment(b0, a0, a1),
                              planToSegment(b1, a0, a1) });
        }

        double planOfTriangles(Tri const& a, Tri const& b)
        {
            for (int k = 0; k < 3; ++k)
                if (planInside(a.v[k], b) || planInside(b.v[k], a))
                    return 0.0;
            double best = 1e30;
            for (int i = 0; i < 3 && best > 0.0; ++i)
                for (int j = 0; j < 3; ++j)
                    best = std::min(best, planOfSegments(a.v[i], a.v[(i + 1) % 3], b.v[j], b.v[(j + 1) % 3]));
            return best;
        }

        // How far a face rises along its fall line: the longest way straight up its slope, as height (n: its unit
        // normal). A wall's face: its height where it is highest; a kerb's side that climbs along a street: the kerb's
        // height, not the street's rise.
        double fallRise(Tri const& t, Vec const& n)
        {
            double const s2 = 1.0 - n.z * n.z;
            if (s2 < 1e-12)
                return 0.0;
            double const s = std::sqrt(s2);
            Vec const up { -n.z * n.x / s, -n.z * n.y / s, s };
            Vec const level = cross(n, up);
            double w[3], h[3];
            int order[3] = { 0, 1, 2 };
            for (int k = 0; k < 3; ++k)
            {
                Vec const r = t.v[k] - t.v[0];
                w[k] = dot(r, level);
                h[k] = dot(r, up);
            }
            std::sort(order, order + 3, [&](int a, int b) { return w[a] < w[b]; });
            double const span = w[order[2]] - w[order[0]];
            double chord;
            if (span < 1e-9)
                chord = std::max({ h[0], h[1], h[2] }) - std::min({ h[0], h[1], h[2] });
            else
                chord = std::fabs(h[order[1]] - (h[order[0]] + (h[order[2]] - h[order[0]]) *
                                                                   (w[order[1]] - w[order[0]]) / span));
            return chord * s;
        }

        int tileOf(double v)
        {
            double const t = std::floor(32.0 - v / GRID);
            return t < -1000.0 ? -1000 : t > 1000.0 ? 1000 : int(t);
        }

        // what is loaded: the tile and those of the eight round it whose files were given
        struct Region
        {
            bool whole = false;
            int tileX = 0;
            int tileY = 0;
            bool loaded[3][3] = {};

            // whether a box in plan view, grown by `by`, reaches a tile that is not loaded
            bool Unloaded(double xLo, double xHi, double yLo, double yHi, double by) const
            {
                if (whole)
                    return false;
                for (int tx = tileOf(xHi + by); tx <= tileOf(xLo - by); ++tx)
                    for (int ty = tileOf(yHi + by); ty <= tileOf(yLo - by); ++ty)
                    {
                        int const dx = tx - tileX;
                        int const dy = ty - tileY;
                        if (dx < -1 || dx > 1 || dy < -1 || dy > 1 || !loaded[dx + 1][dy + 1])
                            return true;
                    }
                return false;
            }
        };

        // the loaded faces the rules look at: the floors and the faces Step judges
        struct Soup
        {
            std::vector<float> xyz;  // nine a face: its corners
            std::vector<float> unit; // three a face: its unit normal
            std::vector<std::uint8_t> kind;
            std::vector<std::uint8_t> steep; // a face Step judges: steep by its slope (else none)
            std::vector<std::uint8_t> low;   // it rises no more than the step along its fall line: it carries a run
            std::vector<std::uint16_t> file; // its file's place among the loaded ones (0: the tile's own)
            std::vector<std::uint32_t> at;   // its place in that file

            std::size_t Count() const { return kind.size(); }

            Vec Corner(std::size_t f, int k) const
            {
                float const* p = &xyz[f * 9 + std::size_t(k) * 3];
                return { double(p[0]), double(p[1]), double(p[2]) };
            }

            // the face's corners from `origin`
            Tri At(std::size_t f, Vec const& origin) const
            {
                return { { Corner(f, 0) - origin, Corner(f, 1) - origin, Corner(f, 2) - origin } };
            }

            void Box(std::size_t f, double lo[3], double hi[3]) const
            {
                float const* p = &xyz[f * 9];
                for (int a = 0; a < 3; ++a)
                {
                    lo[a] = std::min({ p[a], p[3 + a], p[6 + a] });
                    hi[a] = std::max({ p[a], p[3 + a], p[6 + a] });
                }
            }

            // whether face g looks the way (ux, uy) in plan view and is no underside
            bool SameWay(std::size_t g, double ux, double uy) const
            {
                float const* n = &unit[g * 3];
                double const level = std::sqrt(double(n[0]) * n[0] + double(n[1]) * n[1]);
                return double(n[2]) >= UNDERSIDE && level > 1e-9 &&
                       (double(n[0]) * ux + double(n[1]) * uy) / level >= SAME_WAY;
            }
        };

        // the faces by the cells of a grid in plan view their boxes cover
        struct Lookup
        {
            double x0 = 0.0;
            double y0 = 0.0;
            int nx = 1;
            int ny = 1;
            std::vector<std::uint32_t> start;
            std::vector<std::uint32_t> item;

            int CellX(double x) const
            {
                double const c = std::floor((x - x0) / CELL);
                return c < 0.0 ? 0 : c > double(nx - 1) ? nx - 1 : int(c);
            }

            int CellY(double y) const
            {
                double const c = std::floor((y - y0) / CELL);
                return c < 0.0 ? 0 : c > double(ny - 1) ? ny - 1 : int(c);
            }

            void Build(Soup const& soup, double xLo, double xHi, double yLo, double yHi)
            {
                x0 = xLo;
                y0 = yLo;
                nx = std::max(1, int(std::ceil((xHi - xLo) / CELL)));
                ny = std::max(1, int(std::ceil((yHi - yLo) / CELL)));
                start.assign(std::size_t(nx) * std::size_t(ny) + 1, 0u);
                for (int pass = 0; pass < 2; ++pass)
                {
                    for (std::size_t f = 0; f < soup.Count(); ++f)
                    {
                        double lo[3], hi[3];
                        soup.Box(f, lo, hi);
                        for (int cy = CellY(lo[1]); cy <= CellY(hi[1]); ++cy)
                            for (int cx = CellX(lo[0]); cx <= CellX(hi[0]); ++cx)
                            {
                                std::size_t const cell = std::size_t(cy) * std::size_t(nx) + std::size_t(cx);
                                if (pass == 0)
                                    ++start[cell + 1];
                                else
                                    item[start[cell]++] = static_cast<std::uint32_t>(f);
                            }
                    }
                    if (pass == 0)
                    {
                        for (std::size_t c = 1; c < start.size(); ++c)
                            start[c] += start[c - 1];
                        item.resize(start.back());
                    }
                }
                // the fill moved each cell's start to its end: move them back
                for (std::size_t c = start.size() - 1; c > 0; --c)
                    start[c] = start[c - 1];
                start[0] = 0;
            }
        };

        // Step, face by face
        struct Steps
        {
            enum Verdict
            {
                NOT,
                PAIR, // a step between two floors
                BUMP  // a steep face by the second clause
            };

            // where a floor touches a face Step judges
            struct Contact
            {
                std::uint32_t floor;
                float x, y, z;
            };

            struct Memo
            {
                std::uint32_t linkAt = 0;
                std::uint32_t links = 0;
                std::uint32_t contactAt = 0;
                std::uint32_t contacts = 0;
                bool done = false;
            };

            // where a floor meets the judged face: from s0 to s1 along the face's level direction, at the heights z0
            // and z1 there
            struct Stretch
            {
                std::uint32_t floor;
                double s0, z0, s1, z1;

                // the floor's height at s; a stretch shorter than `flat` has one height
                double At(double s, double flat) const
                {
                    double const length = s1 - s0;
                    return length < flat ? 0.5 * (z0 + z1) : z0 + (z1 - z0) * (s - s0) / length;
                }
            };

            // two floors a step joins, and their heights at one place where nothing higher than a step stands
            struct Found
            {
                std::uint32_t lower;
                std::uint32_t upper;
                float lowerZ;
                float upperZ;
            };

            // a face in the judged face's frame: its corners along the face (level), across it and up
            struct Member
            {
                double s[3];
                double d[3];
                double z[3];
                double sLo = 0.0;
                double sHi = 0.0;
            };

            Params params;
            Soup soup;
            Lookup lookup;
            std::vector<Memo> memo;
            std::vector<std::uint32_t> linkPool;
            std::vector<Contact> contactPool;
            std::vector<std::uint32_t> seen;
            std::vector<std::uint32_t> visited;
            std::vector<std::uint32_t> stood;
            std::uint32_t stamp = 0;
            std::uint32_t visit = 0;
            std::uint32_t standing = 0;
            std::vector<std::uint32_t> queue;
            std::vector<std::uint32_t> climb;
            std::vector<Vec> points;
            std::vector<Stretch> stretches;
            std::vector<Member> members;
            Member self;
            // the place of the first pair found, else the last place something stood, else the last place the
            // face did not lie between two floors: for the trace
            struct Place
            {
                double s = 0.0;
                double lower = 0.0;
                double upper = 0.0;
            };
            Place place;
            // a face stands on the surface under it where it starts no more than this above it: the step (an
            // opening lower than a step is no way through)
            double rift = 0.0;
            bool surfaced = false;
            bool apart = false;  // two floors meet the face a step apart at one place
            bool passed = false; // and the face lies between them there
            bool tracing = false;
            StepTrace trace;

            void Prepare()
            {
                memo.assign(soup.Count(), Memo());
                seen.assign(soup.Count(), 0u);
                visited.assign(soup.Count(), 0u);
                stood.assign(soup.Count(), 0u);
            }

            // the faces Step judges that touch face m, and where the floors touch it
            void Touches(std::uint32_t m)
            {
                Memo& me = memo[m];
                if (me.done)
                    return;
                me.done = true;
                me.linkAt = static_cast<std::uint32_t>(linkPool.size());
                me.contactAt = static_cast<std::uint32_t>(contactPool.size());
                Vec const origin = soup.Corner(m, 0);
                Tri const face = soup.At(m, origin);
                double const touch = double(params.touch);
                double lo[3], hi[3];
                soup.Box(m, lo, hi);
                seen[m] = ++stamp;
                for (int cy = lookup.CellY(lo[1] - touch); cy <= lookup.CellY(hi[1] + touch); ++cy)
                    for (int cx = lookup.CellX(lo[0] - touch); cx <= lookup.CellX(hi[0] + touch); ++cx)
                    {
                        std::size_t const cell = std::size_t(cy) * std::size_t(lookup.nx) + std::size_t(cx);
                        for (std::uint32_t k = lookup.start[cell]; k < lookup.start[cell + 1]; ++k)
                        {
                            std::uint32_t const g = lookup.item[k];
                            if (seen[g] == stamp)
                                continue;
                            seen[g] = stamp;
                            double gLo[3], gHi[3];
                            soup.Box(g, gLo, gHi);
                            if (gLo[0] > hi[0] + touch || gHi[0] < lo[0] - touch || gLo[1] > hi[1] + touch ||
                                gHi[1] < lo[1] - touch || gLo[2] > hi[2] + touch || gHi[2] < lo[2] - touch)
                                continue;
                            Tri const other = soup.At(g, origin);
                            if (soup.kind[g] == KIND_STEP)
                            {
                                if (touching(face, other, touch, nullptr))
                                    linkPool.push_back(g);
                                continue;
                            }
                            points.clear();
                            if (!touching(face, other, touch, &points))
                                continue;
                            for (Vec const& p : points)
                                contactPool.push_back({ g, float(p.x + origin.x), float(p.y + origin.y),
                                                        float(p.z + origin.z) });
                        }
                    }
                me.links = static_cast<std::uint32_t>(linkPool.size()) - me.linkAt;
                me.contacts = static_cast<std::uint32_t>(contactPool.size()) - me.contactAt;
            }

            // a face (its corners from the judged face's first corner) in the frame of the judged face, which looks
            // along (ux, uy) in plan view; z0: the first corner's height
            static Member InFrame(Tri const& t, double ux, double uy, double z0)
            {
                Member m;
                for (int k = 0; k < 3; ++k)
                {
                    m.s[k] = t.v[k].y * ux - t.v[k].x * uy;
                    m.d[k] = t.v[k].x * ux + t.v[k].y * uy;
                    m.z[k] = t.v[k].z + z0;
                }
                m.sLo = std::min({ m.s[0], m.s[1], m.s[2] });
                m.sHi = std::max({ m.s[0], m.s[1], m.s[2] });
                return m;
            }

            // a face's cut at the place s along the judged face (at its own end where s lies past it): its lowest
            // and its highest point there, each across the judged face (d) and up (z)
            static void Section(Member const& m, double s, double& dLo, double& zLo, double& dHi, double& zHi)
            {
                s = s < m.sLo ? m.sLo : s > m.sHi ? m.sHi : s;
                zLo = 1e30;
                zHi = -1e30;
                dLo = 0.0;
                dHi = 0.0;
                auto take = [&](double d, double z)
                {
                    if (z < zLo)
                    {
                        zLo = z;
                        dLo = d;
                    }
                    if (z > zHi)
                    {
                        zHi = z;
                        dHi = d;
                    }
                };
                for (int k = 0; k < 3; ++k)
                {
                    int const j = (k + 1) % 3;
                    double const a = m.s[k] - s;
                    double const b = m.s[j] - s;
                    if ((a > 0.0 && b > 0.0) || (a < 0.0 && b < 0.0))
                        continue;
                    if (a == b)
                    {
                        take(m.d[k], m.z[k]);
                        take(m.d[j], m.z[j]);
                        continue;
                    }
                    double const t = a / (a - b);
                    take(m.d[k] + (m.d[j] - m.d[k]) * t, m.z[k] + (m.z[j] - m.z[k]) * t);
                }
            }

            // The faces of the surface the judged face f belongs to: those that look the same way and touch it one
            // after another, as far as they lie beside the face along it and start no higher than `cap`
            void Surface(std::uint32_t f, Vec const& origin, double ux, double uy, double cap)
            {
                members.clear();
                climb.clear();
                climb.push_back(f);
                stood[f] = ++standing;
                double const touch = double(params.touch);
                for (std::size_t head = 0; head < climb.size(); ++head)
                {
                    Touches(climb[head]);
                    Memo const me = memo[climb[head]];
                    for (std::uint32_t k = 0; k < me.links; ++k)
                    {
                        std::uint32_t const l = linkPool[me.linkAt + k];
                        if (stood[l] == standing)
                            continue;
                        stood[l] = standing;
                        double lo[3], hi[3];
                        soup.Box(l, lo, hi);
                        if (lo[2] > cap || !soup.SameWay(l, ux, uy))
                            continue;
                        Member const m = InFrame(soup.At(l, origin), ux, uy, origin.z);
                        if (m.sHi < self.sLo - touch || m.sLo > self.sHi + touch)
                            continue;
                        members.push_back(m);
                        climb.push_back(l);
                    }
                }
            }

            // The height at which the surface ends at the place s along the judged face: from the face's own top
            // there upwards, over the faces that stand one on another (each starts no more than `rift` above the
            // top reached so far and, across the face, within `stand` of it). The climb stops above `limit`
            double Ends(double s, double limit, double rift, double stand) const
            {
                // a place past the face's end along it (two floors meet just beyond it) is judged at that end
                s = s < self.sLo ? self.sLo : s > self.sHi ? self.sHi : s;
                double dLo, zLo, dTop, top;
                Section(self, s, dLo, zLo, dTop, top);
                for (;;)
                {
                    if (top > limit)
                        return top;
                    bool grown = false;
                    double best = top;
                    double bestD = 0.0;
                    for (Member const& m : members)
                    {
                        if (s < m.sLo - EDGE || s > m.sHi + EDGE)
                            continue;
                        double dHi, zHi;
                        Section(m, s, dLo, zLo, dHi, zHi);
                        if (zHi <= top + 1e-6 || zLo > top + rift)
                            continue;
                        double const part = zHi - zLo > 1e-9 ? clamp01((top - zLo) / (zHi - zLo)) : 0.0;
                        if (std::fabs(dLo + (dHi - dLo) * part - dTop) > stand)
                            continue;
                        if (!grown || zHi > best || (zHi == best && dHi < bestD))
                        {
                            grown = true;
                            best = zHi;
                            bestD = dHi;
                        }
                    }
                    if (!grown)
                        return top;
                    top = best;
                    dTop = bestD;
                }
            }

            // whether the surface ends at or below `limit` at the place s along the judged face
            bool Free(double s, double limit) const { return Ends(s, limit, rift, STAND) <= limit; }

            // whether the judged face, at the place s along it, has a part at or above `from` and a part at or below
            // `to`
            bool Between(double s, double from, double to) const
            {
                double dLo, zLo, dHi, zHi;
                Section(self, s, dLo, zLo, dHi, zHi);
                return zHi >= from && zLo <= to;
            }

            // the faces standing on the judged face, once a face
            void Stood(std::uint32_t f, Vec const& origin, double ux, double uy)
            {
                if (surfaced)
                    return;
                double cap = -1e30;
                for (Stretch const& st : stretches)
                    cap = std::max(cap, std::max(st.z0, st.z1));
                Surface(f, origin, ux, uy, cap + 2.0 * double(params.step) + 2.0 * double(params.touch));
                surfaced = true;
            }

            // The pairs of floors the judged face joins, from its stretches: two floors, the one above the other
            // at the same place along the face. foot: two floors meet the face as a step's do, but something
            // higher than a step stands on it wherever they do
            void Pairs(std::uint32_t f, Vec const& origin, double ux, double uy, std::vector<Found>& found,
                       bool& foot)
            {
                double const step = double(params.step);
                double const touch = double(params.touch);
                for (Stretch const& a : stretches)
                    for (Stretch const& b : stretches)
                    {
                        if (a.floor == b.floor)
                            continue;
                        // where both meet the face: their stretches overlap, or two ends lie within the touch
                        double o0 = std::max(a.s0, b.s0);
                        double o1 = std::min(a.s1, b.s1);
                        if (o0 > o1 + touch)
                            continue;
                        if (o0 > o1)
                        {
                            o0 = 0.5 * (o0 + o1);
                            o1 = o0;
                        }
                        // the part of it where b lies above a by a step's rise
                        double const r0 = b.At(o0, touch) - a.At(o0, touch);
                        double const r1 = b.At(o1, touch) - a.At(o1, touch);
                        if (std::max(r0, r1) < RISE || std::min(r0, r1) > step)
                            continue;
                        apart = true;
                        double t0 = 0.0;
                        double t1 = 1.0;
                        if (r0 != r1)
                        {
                            double const tr = (RISE - r0) / (r1 - r0);
                            double const ts = (step - r0) / (r1 - r0);
                            t0 = std::max(0.0, std::min(tr, ts));
                            t1 = std::min(1.0, std::max(tr, ts));
                        }
                        double const v0 = o0 + (o1 - o0) * t0;
                        double const v1 = o0 + (o1 - o0) * t1;
                        bool known = false;
                        for (Found const& j : found)
                            known = known || (j.lower == a.floor && j.upper == b.floor);
                        if (known)
                            continue;
                        int const parts = int(std::ceil((v1 - v0) / SAMPLE));
                        bool joined = false;
                        bool walled = false;
                        for (int i = 0; i <= parts && !joined; ++i)
                        {
                            double const s = parts ? v0 + (v1 - v0) * double(i) / double(parts) : v0;
                            double const zl = a.At(s, touch);
                            double const zu = b.At(s, touch);
                            // the face itself lies between the two floors there: a part of it above the
                            // lower one and a part below the upper one (a wall's row far under a walk is
                            // no step of the walk's parapet, though its run reaches up to it)
                            if (!Between(s, zl + RISE, zu - RISE))
                            {
                                if (!passed)
                                    place = { s, zl, zu };
                                continue;
                            }
                            // what stands on the face there
                            Stood(f, origin, ux, uy);
                            if (found.empty())
                                place = { s, zl, zu };
                            passed = true;
                            if (!Free(s, zl + step + touch))
                            {
                                walled = true;
                                continue;
                            }
                            found.push_back({ a.floor, b.floor, float(zl), float(zu) });
                            joined = true;
                        }
                        foot = foot || (walled && !joined);
                    }
            }

            // found: every pair of floors the face joins. foot: two floors meet the face as a step's do, but
            // something higher than a step stands on it wherever they do (a wall's foot)
            Verdict Judge(std::uint32_t f, std::vector<Found>& found, bool& foot)
            {
                found.clear();
                foot = false;
                Vec const origin = soup.Corner(f, 0);
                Tri const face = soup.At(f, origin);
                // the way the face looks in plan view (a face judged here is never level)
                float const* n = &soup.unit[std::size_t(f) * 3];
                double const level = std::sqrt(double(n[0]) * n[0] + double(n[1]) * n[1]);
                double const ux = double(n[0]) / level;
                double const uy = double(n[1]) / level;
                double const step = double(params.step);
                double const reach = double(params.reach);
                double const touch = double(params.touch);
                double box[2][3];
                soup.Box(f, box[0], box[1]);
                self = InFrame(face, ux, uy, origin.z);
                double lowest = box[0][2];
                double highest = box[1][2];
                stretches.clear();
                queue.clear();
                queue.push_back(f);
                visited[f] = ++visit;
                for (std::size_t head = 0; head < queue.size(); ++head)
                {
                    std::uint32_t const m = queue[head];
                    Touches(m);
                    Memo const me = memo[m];
                    double mLo[3], mHi[3];
                    soup.Box(m, mLo, mHi);
                    lowest = std::min(lowest, mLo[2]);
                    highest = std::max(highest, mHi[2]);
                    // a run face's floors count where it looks the same way as the judged face
                    bool const counts = m == f || soup.SameWay(m, ux, uy);
                    for (std::uint32_t k = 0; k < me.contacts;)
                    {
                        // one floor's contacts: its stretch along the judged face
                        Stretch st { contactPool[me.contactAt + k].floor, 1e30, 0.0, -1e30, 0.0 };
                        for (; k < me.contacts && contactPool[me.contactAt + k].floor == st.floor; ++k)
                        {
                            Contact const c = contactPool[me.contactAt + k];
                            Vec const at { double(c.x) - origin.x, double(c.y) - origin.y, double(c.z) - origin.z };
                            if (m != f && planToTriangle(at, face) > reach)
                                continue;
                            double const z = double(c.z);
                            lowest = std::min(lowest, z);
                            highest = std::max(highest, z);
                            double const s = at.y * ux - at.x * uy;
                            if (s < st.s0)
                            {
                                st.s0 = s;
                                st.z0 = z;
                            }
                            if (s > st.s1)
                            {
                                st.s1 = s;
                                st.z1 = z;
                            }
                        }
                        // it counts where it meets the face itself along it
                        if (!counts || st.s1 < st.s0 || st.s1 < self.sLo - touch || st.s0 > self.sHi + touch)
                            continue;
                        double const from = std::max(st.s0, self.sLo - touch);
                        double const to = std::min(st.s1, self.sHi + touch);
                        double const zFrom = st.At(from, touch);
                        double const zTo = st.At(to, touch);
                        stretches.push_back({ st.floor, from, zFrom, to, zTo });
                    }
                    for (std::uint32_t k = 0; k < me.links; ++k)
                    {
                        std::uint32_t const l = linkPool[me.linkAt + k];
                        if (visited[l] == visit)
                            continue;
                        visited[l] = visit;
                        if (soup.low[l] && planOfTriangles(face, soup.At(l, origin)) <= reach)
                            queue.push_back(l);
                    }
                }

                surfaced = false;
                apart = false;
                passed = false;
                place = Place();
                Pairs(f, origin, ux, uy, found, foot);
                if (tracing)
                {
                    trace = StepTrace();
                    trace.why = static_cast<std::uint8_t>(foot ? 2 : apart ? 1 : 0);
                    trace.along = float(place.s);
                    trace.lowerZ = float(place.lower);
                    trace.upperZ = float(place.upper);
                    if (apart)
                    {
                        double dLo, zLo, dHi, zHi;
                        Section(self, std::min(std::max(place.s, self.sLo), self.sHi), dLo, zLo, dHi, zHi);
                        trace.top = float(zHi);
                        trace.bottom = float(zLo);
                    }
                    if (!found.empty() || foot)
                    {
                        Stood(f, origin, ux, uy);
                        trace.end = float(Ends(place.s, place.lower + 6.0, rift, STAND));
                        trace.endWide = float(Ends(place.s, place.lower + 6.0, rift, 0.5));
                        trace.over = float(box[1][2] - place.lower);
                    }
                }
                if (!found.empty())
                    return PAIR;

                // today's second clause, for steep faces that rise no more than the step: floors at one end alone,
                // or none
                if (!soup.steep[f] || !soup.low[f])
                    return NOT;
                double const middle = 0.5 * (box[0][2] + box[1][2]);
                bool below = false;
                bool above = false;
                double from = -1e30;
                double to = 1e30;
                for (Stretch const& st : stretches)
                {
                    if (0.5 * (st.z0 + st.z1) < middle)
                    {
                        below = true;
                        from = std::max(from, std::max(st.z0, st.z1));
                    }
                    else
                    {
                        above = true;
                        to = std::min(to, std::min(st.z0, st.z1));
                    }
                }
                if (below && above)
                    return NOT;
                if (!below)
                    from = lowest;
                if (!above)
                    to = highest;
                return to - from <= step ? BUMP : NOT;
            }
        };

        std::uint32_t findRoot(std::vector<std::uint32_t>& parent, std::uint32_t i)
        {
            while (parent[i] != i)
            {
                parent[i] = parent[parent[i]];
                i = parent[i];
            }
            return i;
        }

        void unite(std::vector<std::uint32_t>& parent, std::uint32_t a, std::uint32_t b)
        {
            a = findRoot(parent, a);
            b = findRoot(parent, b);
            if (a != b)
                parent[std::max(a, b)] = std::min(a, b);
        }

        // a terrain corner's place on the lattice; off: it does not lie on it
        std::uint32_t latticeKey(float const* p, bool& off)
        {
            double const qx = std::round(double(p[0]) / LATTICE);
            double const qy = std::round(double(p[1]) / LATTICE);
            if (std::fabs(double(p[0]) - qx * LATTICE) > LATTICE_OFF ||
                std::fabs(double(p[1]) - qy * LATTICE) > LATTICE_OFF || std::fabs(qx) > 32000.0 ||
                std::fabs(qy) > 32000.0)
            {
                off = true;
                return 0;
            }
            return (static_cast<std::uint32_t>(int(qx) + 32768) << 16) | static_cast<std::uint32_t>(int(qy) + 32768);
        }

        bool solid(FaceFile const& f, std::size_t i) { return f.surface[i] == 0 && f.flags[i] == 0; }

        double planArea(FaceFile const& f, std::size_t i)
        {
            float const* a = &f.points[std::size_t(f.tris[i * 3]) * 3];
            float const* b = &f.points[std::size_t(f.tris[i * 3 + 1]) * 3];
            float const* c = &f.points[std::size_t(f.tris[i * 3 + 2]) * 3];
            return 0.5 * std::fabs((double(b[0]) - a[0]) * (double(c[1]) - a[1]) -
                                   (double(b[1]) - a[1]) * (double(c[0]) - a[0]));
        }

        std::string number(double v, char const* format = "%.1f")
        {
            char text[48];
            std::snprintf(text, sizeof(text), format, v);
            return text;
        }

        std::string prefix(int map, int tileX, int tileY)
        {
            return "{\"format\":\"mesh-classes\",\"version\":" + std::to_string(VERSION) + ",\"map\":" +
                   std::to_string(map) + ",\"tile\":[" + std::to_string(tileX) + "," + std::to_string(tileY) + "]";
        }

        std::size_t align4(std::size_t n) { return (n + 3) & ~std::size_t(3); }

        // an environment variable's value, empty where it is not set
        std::string environment(char const* name)
        {
#ifdef _WIN32
            char* value = nullptr;
            std::size_t size = 0;
            std::string text;
            if (_dupenv_s(&value, &size, name) == 0 && value)
                text = value;
            std::free(value);
            return text;
#else
            char const* const value = std::getenv(name);
            return value ? value : "";
#endif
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

        bool fail(std::string& error, char const* code, std::string const& what)
        {
            error = std::string(code) + ": " + what;
            return false;
        }

        // what the reader refuses in the tables
        bool validate(Classes const& f, std::string& error)
        {
            std::size_t const n = f.cls.size();
            if (f.rcls.size() != n || f.rule.size() != n || f.mark.size() != n || f.patch.size() != n ||
                n > 0xfffffff0u)
                return fail(error, "bad-class", "the tables do not hold one row per face");
            for (std::size_t i = 0; i < n; ++i)
            {
                std::uint8_t const c = f.cls[i];
                std::uint8_t const r = f.rcls[i];
                std::uint8_t const rule = f.rule[i];
                std::string const at = "face " + std::to_string(i);
                if (c > MeshFaces::CLASS_LIQUID || r > MeshFaces::CLASS_LIQUID ||
                    (rule != RULE_UNCHANGED && rule != RULE_STEP && rule != RULE_OBSTACLE_TOP &&
                     rule != RULE_HILLSIDE))
                    return fail(error, "bad-class", at + ": a class or a rule out of range");
                if (((rule == RULE_STEP || rule == RULE_HILLSIDE) && r != MeshFaces::CLASS_FLOOR) ||
                    (rule == RULE_OBSTACLE_TOP && r != MeshFaces::CLASS_NONE))
                    return fail(error, "bad-class", at + ": its rule does not give its class");
                if (f.mark[i] == NO_MARK ? c != r : (c != MeshFaces::CLASS_FLOOR && c != MeshFaces::CLASS_NONE))
                    return fail(error, "bad-class", at + ": its final class is neither the rules' nor a mark's");
            }
            return true;
        }
    }

    std::uint32_t faceHash(FaceFile const& file)
    {
        std::uint32_t h = 0x811c9dc5u;
        for (std::uint8_t b : file.cls)
            h = (h ^ b) * 0x01000193u;
        for (std::uint8_t b : file.rule)
            h = (h ^ b) * 0x01000193u;
        for (std::uint32_t t : file.tris)
            for (int k = 0; k < 4; ++k)
                h = (h ^ ((t >> (8 * k)) & 0xffu)) * 0x01000193u;
        return h;
    }

    void classify(Input const& in, Classes& out, Stats& stats)
    {
        out = Classes();
        stats = Stats();
        FaceFile const& own = *in.own;
        std::size_t const n = own.Faces();
        out.map = own.map;
        out.tileX = own.tileX;
        out.tileY = own.tileY;
        out.faceHash = faceHash(own);
        out.rcls = own.cls;
        out.rule.assign(n, RULE_UNCHANGED);
        out.mark.assign(n, NO_MARK);
        out.patch.assign(n, NO_PATCH);
        stats.unjudged.assign(n, 0);

        // what is loaded: the tile first, then one file a tile round it
        Region region;
        region.whole = in.whole;
        region.tileX = own.tileX;
        region.tileY = own.tileY;
        region.loaded[1][1] = true;
        std::vector<FaceFile const*> files { &own };
        std::vector<std::string> loaded;
        for (FaceFile const* f : in.around)
        {
            if (!f || f == &own)
                continue;
            if (!in.whole)
            {
                int const dx = f->tileX - own.tileX;
                int const dy = f->tileY - own.tileY;
                if (dx < -1 || dx > 1 || dy < -1 || dy > 1 || region.loaded[dx + 1][dy + 1])
                    continue;
                region.loaded[dx + 1][dy + 1] = true;
            }
            files.push_back(f);
            loaded.push_back(MeshFaces::fileName(f->map, f->tileX, f->tileY).substr(0, 7));
        }
        std::sort(loaded.begin(), loaded.end());

        // the files in one order, whatever order they were given in
        std::sort(files.begin() + 1, files.end(), [](FaceFile const* a, FaceFile const* b)
        {
            return a->tileX != b->tileX ? a->tileX < b->tileX : a->tileY < b->tileY;
        });

        // the faces the rules look at
        Steps steps;
        steps.params = in.params;
        Soup& soup = steps.soup;
        std::vector<std::uint32_t> soupOf(n, NONE);
        double bounds[2][2] = { { 1e30, 1e30 }, { -1e30, -1e30 } };
        for (std::size_t k = 0; k < files.size(); ++k)
        {
            FaceFile const& f = *files[k];
            for (std::size_t i = 0; i < f.Faces(); ++i)
            {
                if (!solid(f, i))
                    continue;
                std::uint8_t const c = f.cls[i];
                bool const judged = (c == MeshFaces::CLASS_NONE || c == MeshFaces::CLASS_STEEP) &&
                                    f.rule[i] == MeshFaces::RULE_SLOPE;
                if (c != MeshFaces::CLASS_FLOOR && !judged)
                    continue;
                float corners[9];
                for (int v = 0; v < 3; ++v)
                    std::memcpy(&corners[v * 3], &f.points[std::size_t(f.tris[i * 3 + std::size_t(v)]) * 3],
                                3 * sizeof(float));
                Vec const a { double(corners[0]), double(corners[1]), double(corners[2]) };
                Tri const t { { Vec(), Vec { double(corners[3]), double(corners[4]), double(corners[5]) } - a,
                                Vec { double(corners[6]), double(corners[7]), double(corners[8]) } - a } };
                Vec const normal = cross(t.v[1], t.v[2]);
                double const length = std::sqrt(dot(normal, normal));
                if (length < 1e-7)
                {
                    stats.degenerate += k == 0 ? 1 : 0;
                    continue;
                }
                Vec const unit = normal * (1.0 / length);
                // a model's face of any height is judged, terrain only where it rises no more than the step
                bool const low = judged && fallRise(t, unit) <= double(in.params.step);
                if (judged && !low && f.origin[i] == MeshFaces::ORIGIN_TERRAIN)
                    continue;
                if (k == 0)
                    soupOf[i] = static_cast<std::uint32_t>(soup.Count());
                soup.xyz.insert(soup.xyz.end(), corners, corners + 9);
                soup.unit.insert(soup.unit.end(), { float(unit.x), float(unit.y), float(unit.z) });
                soup.kind.push_back(judged ? KIND_STEP : KIND_FLOOR);
                soup.steep.push_back(c == MeshFaces::CLASS_STEEP ? 1 : 0);
                soup.low.push_back(low ? 1 : 0);
                soup.file.push_back(static_cast<std::uint16_t>(k));
                soup.at.push_back(static_cast<std::uint32_t>(i));
                for (int v = 0; v < 3; ++v)
                    for (int axis = 0; axis < 2; ++axis)
                    {
                        bounds[0][axis] = std::min(bounds[0][axis], double(corners[v * 3 + axis]));
                        bounds[1][axis] = std::max(bounds[1][axis], double(corners[v * 3 + axis]));
                    }
            }
        }
        if (!in.whole)
        {
            // the loaded tiles' squares: what reaches beyond them lies in the cells at the rim
            bounds[0][0] = (31.0 - double(own.tileX) - 1.0) * GRID;
            bounds[1][0] = (31.0 - double(own.tileX) + 2.0) * GRID;
            bounds[0][1] = (31.0 - double(own.tileY) - 1.0) * GRID;
            bounds[1][1] = (31.0 - double(own.tileY) + 2.0) * GRID;
        }
        if (soup.Count())
            steps.lookup.Build(soup, bounds[0][0], bounds[1][0], bounds[0][1], bounds[1][1]);
        steps.Prepare();
        steps.rift = double(in.params.step);
        steps.tracing = in.trace;

        // Step: collected first, written after, so that no face is judged by another's result
        struct Kept
        {
            std::uint32_t step;
            Steps::Found found;
        };
        std::vector<std::uint8_t> verdict(n, Steps::NOT);
        std::vector<Kept> kept;
        std::vector<Steps::Found> found;
        double const down = std::cos(double(in.params.down) * 3.14159265358979323846 / 180.0);
        for (std::size_t i = 0; i < n; ++i)
        {
            std::uint32_t const f = soupOf[i];
            if (f == NONE || soup.kind[f] != KIND_STEP)
                continue;
            // a face that looks down is never a step; up to 135 degrees it is judged for the count by its lean
            double const lean = double(soup.unit[std::size_t(f) * 3 + 2]);
            bool const applies = lean >= down;
            ++(applies ? stats.candidates : stats.stepCarriers);
            if (lean < UNDERSIDE)
                continue;
            // more faces can change every verdict: a floor, a face of the run, a wall standing on the step
            double lo[3], hi[3];
            soup.Box(f, lo, hi);
            bool const rim = region.Unloaded(lo[0], hi[0], lo[1], hi[1], double(in.params.guard));
            if (rim && applies)
            {
                stats.unjudged[i] = 1;
                ++stats.stepUnjudged;
            }
            bool foot = false;
            Steps::Verdict const v = steps.Judge(f, found, foot);
            if (in.trace)
            {
                StepTrace t = steps.trace;
                t.face = static_cast<std::uint32_t>(i);
                t.verdict = static_cast<std::uint8_t>(v);
                t.applies = applies;
                t.rim = rim;
                stats.trace.push_back(t);
            }
            if (rim)
            {
                stats.stepRim += applies && v != Steps::NOT ? 1 : 0;
                continue;
            }
            if (v == Steps::PAIR)
            {
                int const bucket = lean >= LEAN[0] ? 0 : lean >= LEAN[1] ? 1 : lean >= LEAN[2] ? 2 : 3;
                ++stats.leanSteps[bucket];
                stats.leanArea[bucket] += planArea(own, i);
            }
            if (!applies)
                continue;
            stats.stepFeet += v == Steps::NOT && foot ? 1 : 0;
            stats.stepSunk += v == Steps::PAIR && !soup.low[f] ? 1 : 0;
            verdict[i] = static_cast<std::uint8_t>(v);
            if (v == Steps::PAIR)
                for (Steps::Found const& j : found)
                    kept.push_back({ static_cast<std::uint32_t>(i), j });
        }
        for (std::size_t i = 0; i < n; ++i)
        {
            if (verdict[i] == Steps::NOT)
                continue;
            out.rcls[i] = MeshFaces::CLASS_FLOOR;
            out.rule[i] = RULE_STEP;
            stats.stepPair += verdict[i] == Steps::PAIR ? 1 : 0;
            stats.stepBump += verdict[i] == Steps::BUMP ? 1 : 0;
            stats.stepNone += own.cls[i] == MeshFaces::CLASS_NONE ? 1 : 0;
            stats.stepSteep += own.cls[i] == MeshFaces::CLASS_STEEP ? 1 : 0;
        }

        // Hillside: the steep terrain of everything loaded by its edges on the lattice
        struct SteepFace
        {
            std::uint32_t ownFace = NONE;
            std::uint64_t edge[3] = {};
            float edgeLow[3] = {};
            float edgeHigh[3] = {};
            bool rim = false;
        };
        struct EdgeSlot
        {
            std::uint32_t first = NONE;
            bool floor = false;
        };
        struct Slope
        {
            float low = 1e30f;
            float high = -1e30f;
            bool cut = false;
        };
        std::vector<SteepFace> steepFaces;
        std::vector<std::uint32_t> parent;
        std::unordered_map<std::uint64_t, EdgeSlot> edges;
        auto edgesOf = [&](FaceFile const& f, std::size_t i, std::uint64_t edge[3], float const* corner[3])
        {
            std::uint32_t key[3];
            bool off = false;
            for (int v = 0; v < 3; ++v)
            {
                corner[v] = &f.points[std::size_t(f.tris[i * 3 + std::size_t(v)]) * 3];
                key[v] = latticeKey(corner[v], off);
            }
            for (int e = 0; e < 3; ++e)
            {
                std::uint32_t const a = key[e];
                std::uint32_t const b = key[(e + 1) % 3];
                edge[e] = (std::uint64_t(std::min(a, b)) << 32) | std::max(a, b);
            }
            return !off;
        };
        for (std::size_t k = 0; k < files.size(); ++k)
        {
            FaceFile const& f = *files[k];
            for (std::size_t i = 0; i < f.Faces(); ++i)
            {
                if (f.origin[i] != MeshFaces::ORIGIN_TERRAIN || !solid(f, i) || f.cls[i] != MeshFaces::CLASS_STEEP)
                    continue;
                SteepFace s;
                float const* corner[3];
                if (!edgesOf(f, i, s.edge, corner))
                {
                    stats.offLattice += k == 0 ? 1 : 0;
                    continue;
                }
                double lo[2] = { 1e30, 1e30 };
                double hi[2] = { -1e30, -1e30 };
                for (int v = 0; v < 3; ++v)
                {
                    float const za = corner[v][2];
                    float const zb = corner[(v + 1) % 3][2];
                    s.edgeLow[v] = std::min(za, zb);
                    s.edgeHigh[v] = std::max(za, zb);
                    for (int axis = 0; axis < 2; ++axis)
                    {
                        lo[axis] = std::min(lo[axis], double(corner[v][axis]));
                        hi[axis] = std::max(hi[axis], double(corner[v][axis]));
                    }
                }
                s.rim = region.Unloaded(lo[0], hi[0], lo[1], hi[1], RIM);
                s.ownFace = k == 0 ? static_cast<std::uint32_t>(i) : NONE;
                std::uint32_t const at = static_cast<std::uint32_t>(steepFaces.size());
                steepFaces.push_back(s);
                parent.push_back(at);
                for (std::uint64_t e : s.edge)
                {
                    EdgeSlot& slot = edges[e];
                    if (slot.first == NONE)
                        slot.first = at;
                    else
                        unite(parent, slot.first, at);
                }
            }
        }
        for (FaceFile const* file : files)
            for (std::size_t i = 0; i < file->Faces(); ++i)
            {
                if (file->origin[i] != MeshFaces::ORIGIN_TERRAIN || !solid(*file, i) ||
                    file->cls[i] != MeshFaces::CLASS_FLOOR)
                    continue;
                std::uint64_t edge[3];
                float const* corner[3];
                if (!edgesOf(*file, i, edge, corner))
                    continue;
                for (std::uint64_t e : edge)
                {
                    auto const it = edges.find(e);
                    if (it != edges.end())
                        it->second.floor = true;
                }
            }
        // each connected steep slope: from the lowest to the highest floor along its edges
        std::vector<Slope> slopes(steepFaces.size());
        std::vector<std::uint8_t> floorEdges(steepFaces.size(), 0);
        for (std::uint32_t at = 0; at < steepFaces.size(); ++at)
        {
            SteepFace const& s = steepFaces[at];
            Slope& slope = slopes[findRoot(parent, at)];
            slope.cut = slope.cut || s.rim;
            for (int e = 0; e < 3; ++e)
                if (edges[s.edge[e]].floor)
                {
                    ++floorEdges[at];
                    slope.low = std::min(slope.low, s.edgeLow[e]);
                    slope.high = std::max(slope.high, s.edgeHigh[e]);
                }
        }
        std::vector<std::uint32_t> slopeOf(n, NONE);
        for (std::uint32_t at = 0; at < steepFaces.size(); ++at)
        {
            SteepFace const& s = steepFaces[at];
            if (s.ownFace == NONE)
                continue;
            std::size_t const i = s.ownFace;
            double const area = planArea(own, i);
            stats.steepTerrain[floorEdges[at]] += 1;
            stats.steepTerrainArea[floorEdges[at]] += area;
            if (out.rule[i] != RULE_UNCHANGED)
                continue;
            if (floorEdges[at] < 2)
            {
                // a neighbour in a tile that is not loaded may be the second floor
                if (s.rim)
                {
                    stats.unjudged[i] = 1;
                    ++stats.hillsideUnjudged;
                }
                continue;
            }
            out.rcls[i] = MeshFaces::CLASS_FLOOR;
            out.rule[i] = RULE_HILLSIDE;
            ++stats.hillside;
            std::uint32_t const root = findRoot(parent, at);
            slopeOf[i] = root;
            Slope const& slope = slopes[root];
            bool const within = double(slope.high) - double(slope.low) <= double(in.params.step);
            int const reading = slope.cut ? 2 : within ? 0 : 1;
            stats.slopeFaces[reading] += 1;
            stats.slopeArea[reading] += area;
        }

        // patches: the steps that touch one another within the tile; the hillside faces of one steep slope
        {
            std::vector<std::uint32_t> group(n);
            for (std::size_t i = 0; i < n; ++i)
                group[i] = static_cast<std::uint32_t>(i);
            for (std::size_t i = 0; i < n; ++i)
            {
                if (out.rule[i] != RULE_STEP)
                    continue;
                Steps::Memo const& me = steps.memo[soupOf[i]];
                for (std::uint32_t k = 0; k < me.links; ++k)
                {
                    std::uint32_t const l = steps.linkPool[me.linkAt + k];
                    std::uint32_t const j = soup.file[l] == 0 ? soup.at[l] : NONE;
                    if (j != NONE && out.rule[j] == RULE_STEP)
                        unite(group, static_cast<std::uint32_t>(i), j);
                }
            }
            std::unordered_map<std::uint64_t, std::uint32_t> ids;
            for (std::size_t i = 0; i < n; ++i)
            {
                std::uint64_t key;
                if (out.rule[i] == RULE_STEP)
                    key = findRoot(group, static_cast<std::uint32_t>(i));
                else if (out.rule[i] == RULE_HILLSIDE)
                    key = (std::uint64_t(1) << 32) | slopeOf[i];
                else
                    continue;
                auto const [it, made] = ids.emplace(key, static_cast<std::uint32_t>(ids.size()));
                out.patch[i] = it->second;
                if (made)
                    ++(out.rule[i] == RULE_STEP ? stats.stepPatches : stats.hillsidePatches);
            }
        }

        // The loaded floors as patches: floor faces joined across shared edges (continuous floor), also across the
        // files' rims; and the floors each step joins, named by their files. For the rules that judge a floor by
        // its size and by what leads to it (PA142b).
        {
            std::vector<std::size_t> base(files.size() + 1, 0);
            for (std::size_t k = 0; k < files.size(); ++k)
                base[k + 1] = base[k] + files[k]->Faces();
            std::vector<std::uint32_t> root(base.back());
            for (std::size_t g = 0; g < root.size(); ++g)
                root[g] = static_cast<std::uint32_t>(g);
            auto isFloor = [](FaceFile const& f, std::size_t i)
            {
                return f.cls[i] == MeshFaces::CLASS_FLOOR && solid(f, i);
            };
            // an edge whose other faces the file does not name: in another tile's file, or three and more share it
            struct RimEdge
            {
                float a[3];
                float b[3];
                std::uint32_t face;
                bool otherTile;
                bool met;
            };
            std::vector<RimEdge> rim;
            for (std::size_t k = 0; k < files.size(); ++k)
            {
                FaceFile const& f = *files[k];
                if (f.neighbour.size() < f.Faces() * 3)
                    continue;
                for (std::size_t i = 0; i < f.Faces(); ++i)
                {
                    if (!isFloor(f, i))
                        continue;
                    for (std::size_t e = 0; e < 3; ++e)
                    {
                        std::uint32_t const across = f.neighbour[i * 3 + e];
                        if (across == MeshFaces::EDGE_OPEN)
                            continue;
                        if (across < MeshFaces::EDGE_SHARED)
                        {
                            if (across < f.Faces() && isFloor(f, across))
                                unite(root, static_cast<std::uint32_t>(base[k] + i),
                                      static_cast<std::uint32_t>(base[k] + across));
                            continue;
                        }
                        RimEdge r;
                        std::memcpy(r.a, &f.points[std::size_t(f.tris[i * 3 + e]) * 3], 3 * sizeof(float));
                        std::memcpy(r.b, &f.points[std::size_t(f.tris[i * 3 + (e + 1) % 3]) * 3], 3 * sizeof(float));
                        r.face = static_cast<std::uint32_t>(base[k] + i);
                        r.otherTile = across == MeshFaces::EDGE_OTHER_TILE;
                        r.met = false;
                        rim.push_back(r);
                    }
                }
            }
            // the rim edges by the cell of their middle: two with both ends within the weld are one edge
            auto cell = [](RimEdge const& r, int dx, int dy)
            {
                std::int64_t const qx = std::int64_t(std::floor(0.5 * (double(r.a[0]) + r.b[0]) / 0.25)) + dx;
                std::int64_t const qy = std::int64_t(std::floor(0.5 * (double(r.a[1]) + r.b[1]) / 0.25)) + dy;
                return (std::uint64_t(std::uint32_t(qx)) << 32) | std::uint32_t(qy);
            };
            auto sameEnd = [](float const* p, float const* q)
            {
                double const weld = double(MeshFaces::EDGE_WELD) + 1e-6;
                return std::fabs(double(p[0]) - q[0]) <= weld && std::fabs(double(p[1]) - q[1]) <= weld &&
                       std::fabs(double(p[2]) - q[2]) <= weld;
            };
            std::vector<std::pair<std::uint64_t, std::uint32_t>> byCell(rim.size());
            for (std::size_t r = 0; r < rim.size(); ++r)
                byCell[r] = { cell(rim[r], 0, 0), static_cast<std::uint32_t>(r) };
            std::sort(byCell.begin(), byCell.end());
            for (std::size_t r = 0; r < rim.size(); ++r)
                for (int dx = -1; dx <= 1; ++dx)
                    for (int dy = -1; dy <= 1; ++dy)
                    {
                        std::uint64_t const key = cell(rim[r], dx, dy);
                        auto it = std::lower_bound(byCell.begin(), byCell.end(),
                                                   std::make_pair(key, static_cast<std::uint32_t>(r + 1)));
                        for (; it != byCell.end() && it->first == key; ++it)
                        {
                            RimEdge& o = rim[it->second];
                            if (!((sameEnd(rim[r].a, o.a) && sameEnd(rim[r].b, o.b)) ||
                                  (sameEnd(rim[r].a, o.b) && sameEnd(rim[r].b, o.a))))
                                continue;
                            unite(root, rim[r].face, o.face);
                            rim[r].met = true;
                            o.met = true;
                        }
                    }
            // the patches, numbered in the order of their first face: the tile's own file first
            std::vector<std::uint32_t> idOf(root.size(), NO_PATCH);
            stats.floorPatch.assign(n, NO_PATCH);
            for (std::size_t k = 0; k < files.size(); ++k)
            {
                FaceFile const& f = *files[k];
                for (std::size_t i = 0; i < f.Faces(); ++i)
                {
                    if (!isFloor(f, i))
                        continue;
                    std::uint32_t const r = findRoot(root, static_cast<std::uint32_t>(base[k] + i));
                    if (idOf[r] == NO_PATCH)
                    {
                        idOf[r] = static_cast<std::uint32_t>(stats.floorPatches.size());
                        stats.floorPatches.emplace_back();
                    }
                    FloorPatch& patch = stats.floorPatches[idOf[r]];
                    patch.area += planArea(f, i);
                    ++patch.faces;
                    if (k == 0)
                        stats.floorPatch[i] = idOf[r];
                }
            }
            // a patch goes on where an edge leads into another tile's file and no loaded floor takes it up there
            for (RimEdge const& r : rim)
            {
                if (!r.otherTile || r.met)
                    continue;
                if (region.Unloaded(std::min(r.a[0], r.b[0]), std::max(r.a[0], r.b[0]), std::min(r.a[1], r.b[1]),
                                    std::max(r.a[1], r.b[1]), double(in.params.guard)))
                    stats.floorPatches[idOf[findRoot(root, r.face)]].cut = true;
            }
            auto name = [&](std::uint32_t floorFace, std::uint32_t& tile, std::uint32_t& face, std::uint32_t& patch)
            {
                std::size_t const k = soup.file[floorFace];
                tile = MeshFaces::terrainOwner(files[k]->tileX, files[k]->tileY);
                face = soup.at[floorFace];
                patch = idOf[findRoot(root, static_cast<std::uint32_t>(base[k] + face))];
            };
            stats.joins.reserve(kept.size());
            for (Kept const& k : kept)
            {
                Join join;
                join.step = k.step;
                name(k.found.lower, join.lowerTile, join.lowerFace, join.lowerPatch);
                name(k.found.upper, join.upperTile, join.upperFace, join.upperPatch);
                join.lowerZ = k.found.lowerZ;
                join.upperZ = k.found.upperZ;
                stats.joins.push_back(join);
            }
        }

        out.cls = out.rcls;
        for (std::size_t i = 0; i < n; ++i)
        {
            int const o = std::min<int>(own.origin[i], MeshFaces::ORIGIN_M2);
            double const area = planArea(own, i);
            stats.faces[o][own.cls[i]][out.rcls[i]] += 1;
            stats.area[o][own.cls[i]][out.rcls[i]] += area;
            stats.ruleFaces[out.rule[i]] += 1;
            stats.ruleArea[out.rule[i]] += area;
        }

        // the header
        auto count = [](std::uint64_t v) { return std::to_string(v); };
        char hash[16];
        std::snprintf(hash, sizeof(hash), "%08x", out.faceHash);
        std::string h = ",\"faces\":" + count(n) + ",\"faceHash\":\"" + hash +
                        "\",\"classes\":[\"none\",\"steep\",\"floor\",\"liquid\"],\"rules\":{\"0\":\"unchanged\","
                        "\"5\":\"step\",\"6\":\"obstacle top\",\"7\":\"hillside\"},\"params\":{\"step\":" +
                        number(double(in.params.step), "%g") + ",\"reach\":" + number(double(in.params.reach), "%g") +
                        ",\"touch\":" + number(double(in.params.touch), "%g") + ",\"guard\":" +
                        number(double(in.params.guard), "%g") + "},\"loaded\":";
        if (in.whole)
            h += "\"all\"";
        else
        {
            h += "[";
            for (std::size_t k = 0; k < loaded.size(); ++k)
                h += std::string(k ? "," : "") + "\"" + loaded[k] + "\"";
            h += "]";
        }
        h += ",\"marks\":{\"table\":false,\"faces\":0},\"run\":{";
        for (int part = 0; part < 2; ++part)
        {
            h += part ? ",\"area\":{" : "\"faces\":{";
            for (int o = 0; o < 3; ++o)
            {
                h += std::string(o ? "," : "") + "\"" + ORIGINS[o] + "\":[";
                for (int a = 0; a < 4; ++a)
                {
                    h += a ? ",[" : "[";
                    for (int b = 0; b < 4; ++b)
                        h += std::string(b ? "," : "") +
                             (part ? number(stats.area[o][a][b]) : count(stats.faces[o][a][b]));
                    h += "]";
                }
                h += "]";
            }
            h += "}";
        }
        auto pair = [&](std::uint64_t faces, double area)
        {
            return "{\"faces\":" + count(faces) + ",\"area\":" + number(area) + "}";
        };
        h += ",\"rule\":{\"unchanged\":" + pair(stats.ruleFaces[RULE_UNCHANGED], stats.ruleArea[RULE_UNCHANGED]) +
             ",\"step\":" + pair(stats.ruleFaces[RULE_STEP], stats.ruleArea[RULE_STEP]) + ",\"hillside\":" +
             pair(stats.ruleFaces[RULE_HILLSIDE], stats.ruleArea[RULE_HILLSIDE]) + "}";
        h += ",\"step\":{\"judged\":" + count(stats.candidates) + ",\"betweenFloors\":" + count(stats.stepPair) +
             ",\"secondClause\":" + count(stats.stepBump) + ",\"wasNone\":" + count(stats.stepNone) +
             ",\"wasSteep\":" + count(stats.stepSteep) + ",\"unjudged\":" + count(stats.stepUnjudged) +
             ",\"patches\":" + count(stats.stepPatches) + ",\"lookingDown\":" +
             count(stats.stepCarriers) + "}";
        h += ",\"hillside\":{\"steepTerrainByFloorEdges\":{\"faces\":[";
        for (int e = 0; e < 4; ++e)
            h += std::string(e ? "," : "") + count(stats.steepTerrain[e]);
        h += "],\"area\":[";
        for (int e = 0; e < 4; ++e)
            h += std::string(e ? "," : "") + number(stats.steepTerrainArea[e]);
        h += "]},\"freed\":" + count(stats.hillside) + ",\"unjudged\":" + count(stats.hillsideUnjudged) +
             ",\"offLattice\":" + count(stats.offLattice) + ",\"patches\":" + count(stats.hillsidePatches) +
             ",\"wholeSlope\":{\"within\":" + pair(stats.slopeFaces[0], stats.slopeArea[0]) + ",\"over\":" +
             pair(stats.slopeFaces[1], stats.slopeArea[1]) + ",\"cut\":" +
             pair(stats.slopeFaces[2], stats.slopeArea[2]) + "}}";
        h += ",\"degenerate\":" + count(stats.degenerate) + "}";
        out.fields = h;
    }

    std::string fileName(int map, int tileX, int tileY)
    {
        char name[32];
        std::snprintf(name, sizeof(name), "%03d%02d%02d.mclass", map, tileX, tileY);
        return name;
    }

    bool serialize(Classes const& f, std::vector<std::uint8_t>& bytes, std::string& error)
    {
        bytes.clear();
        if (!validate(f, error))
            return false;
        std::string const header = prefix(f.map, f.tileX, f.tileY) + f.fields + "}";
        if (header.size() > 0xfffffff0u)
            return fail(error, "header", "the header is too long for the file");
        std::size_t const n = f.Faces();
        bytes.reserve(32 + header.size() + n * 10);
        put32(bytes, MAGIC);
        put32(bytes, VERSION);
        put32(bytes, static_cast<std::uint32_t>(header.size()));
        bytes.insert(bytes.end(), header.begin(), header.end());
        pad4(bytes);
        put32(bytes, static_cast<std::uint32_t>(n));
        put32(bytes, f.faceHash);
        for (std::vector<std::uint8_t> const* table : { &f.cls, &f.rcls, &f.rule })
        {
            bytes.insert(bytes.end(), table->begin(), table->end());
            pad4(bytes);
        }
        for (std::uint16_t m : f.mark)
        {
            bytes.push_back(static_cast<std::uint8_t>(m));
            bytes.push_back(static_cast<std::uint8_t>(m >> 8));
        }
        pad4(bytes);
        for (std::uint32_t p : f.patch)
            put32(bytes, p);
        put32(bytes, END);
        return true;
    }

    bool parse(std::uint8_t const* data, std::size_t size, Classes& f, std::string& error)
    {
        f = Classes();
        auto u32 = [&](std::size_t at)
        {
            return std::uint32_t(data[at]) | std::uint32_t(data[at + 1]) << 8 | std::uint32_t(data[at + 2]) << 16 |
                   std::uint32_t(data[at + 3]) << 24;
        };
        if (size < 12)
            return fail(error, "truncated", std::to_string(size) + " bytes, the fixed start alone is 12");
        if (u32(0) != MAGIC)
            return fail(error, "bad-magic", "the file does not start with MCLS");
        if (u32(4) != VERSION)
            return fail(error, "bad-version", "version " + std::to_string(u32(4)) + ", this reader knows 1");
        std::size_t const H = u32(8);
        std::size_t const hEnd = align4(12 + H);
        if (hEnd + 8 > size)
            return fail(error, "truncated", "the bytes end inside the header or the counts");
        std::string const header(reinterpret_cast<char const*>(data + 12), H);
        int map = 0, tileX = 0, tileY = 0;
        std::size_t const mapAt = header.find(",\"map\":");
        bool named = !header.empty() && header.back() == '}' && mapAt != std::string::npos;
        char const* p = header.data() + (named ? mapAt : 0);
        char const* const last = header.data() + header.size();
        for (auto [text, to] : { std::pair<char const*, int*> { ",\"map\":", &map }, { ",\"tile\":[", &tileX },
                                 { ",", &tileY } })
        {
            std::size_t const len = std::strlen(text);
            named = named && std::size_t(last - p) > len && std::memcmp(p, text, len) == 0;
            if (!named)
                break;
            auto const [end, ec] = std::from_chars(p + len, last, *to);
            named = ec == std::errc();
            p = end;
        }
        std::string const head = prefix(map, tileX, tileY);
        if (!named || header.compare(0, head.size(), head) != 0)
            return fail(error, "header", "the header does not name format mesh-classes, version 1, a map and a tile");
        f.map = map;
        f.tileX = tileX;
        f.tileY = tileY;
        f.fields = header.substr(head.size(), header.size() - head.size() - 1);

        std::uint64_t const n = u32(hEnd);
        std::uint64_t const need = hEnd + 8 + 3 * align4(n) + align4(2 * n) + 4 * n + 4;
        if (need > size)
            return fail(error, "truncated", std::to_string(size) + " bytes, the counts need " + std::to_string(need));
        if (need < size)
            return fail(error, "trailing", std::to_string(size - need) + " bytes after the end mark");
        if (u32(std::size_t(need) - 4) != END)
            return fail(error, "bad-end", "the end mark MEND is missing");
        f.faceHash = u32(hEnd + 4);
        std::size_t at = hEnd + 8;
        std::size_t const faces = std::size_t(n);
        for (std::vector<std::uint8_t>* table : { &f.cls, &f.rcls, &f.rule })
        {
            table->assign(data + at, data + at + faces);
            at += align4(faces);
        }
        f.mark.resize(faces);
        for (std::size_t i = 0; i < faces; ++i)
            f.mark[i] = static_cast<std::uint16_t>(data[at + 2 * i] | (data[at + 2 * i + 1] << 8));
        at += align4(2 * faces);
        f.patch.resize(faces);
        for (std::size_t i = 0; i < faces; ++i)
            f.patch[i] = u32(at + 4 * i);
        return validate(f, error);
    }

    bool matches(Classes const& file, FaceFile const& faces, std::string& error)
    {
        if (file.map != faces.map || file.tileX != faces.tileX || file.tileY != faces.tileY)
            return fail(error, "stale", "the classes are another tile's");
        if (file.Faces() != faces.Faces())
            return fail(error, "stale", "the classes hold " + std::to_string(file.Faces()) + " faces, the face file " +
                                            std::to_string(faces.Faces()));
        if (file.faceHash != faceHash(faces))
            return fail(error, "stale", "the face file's classes, rules or corners are not those the classes were "
                                        "made from");
        for (std::size_t i = 0; i < file.Faces(); ++i)
            if (file.rule[i] == RULE_UNCHANGED && file.rcls[i] != faces.cls[i])
                return fail(error, "stale", "face " + std::to_string(i) + " is unchanged with another class");
        return true;
    }

    bool runStage(std::string const& set, int map, std::vector<std::pair<int, int>> const& tiles, Params const& params,
                  double (*peakMegabytes)())
    {
        using Clock = std::chrono::steady_clock;
        auto since = [](Clock::time_point from) { return std::chrono::duration<double>(Clock::now() - from).count(); };
        // the face files read so far: a tile is read once for itself and its neighbours
        std::map<std::pair<int, int>, std::shared_ptr<FaceFile>> cache;
        auto load = [&](int xx, int yy, std::string& error) -> std::shared_ptr<FaceFile>
        {
            auto const it = cache.find({ xx, yy });
            if (it != cache.end())
                return it->second;
            std::string const path = set + "/faces/" + MeshFaces::fileName(map, xx, yy);
            std::ifstream in(path, std::ios::binary);
            if (!in)
            {
                cache[{ xx, yy }] = nullptr;
                return nullptr;
            }
            std::vector<char> bytes((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
            auto file = std::make_shared<FaceFile>();
            if (!MeshFaces::parse(reinterpret_cast<std::uint8_t const*>(bytes.data()), bytes.size(), *file, error))
            {
                error = path + ": " + error;
                return nullptr;
            }
            if (file->map != map || file->tileX != xx || file->tileY != yy)
            {
                error = path + ": the file names another tile";
                return nullptr;
            }
            cache[{ xx, yy }] = file;
            return file;
        };
        // MMAP_CLASSES_TRACE=<file>: one line per face Step judged is appended to it (StepTrace: tile, face,
        // verdict, why, applies, rim, along, lowerZ, upperZ, top, bottom, end, endWide, over)
        std::string const tracePath = environment("MMAP_CLASSES_TRACE");
        bool ok = true;
        for (auto const& [xx, yy] : tiles)
        {
            Clock::time_point const start = Clock::now();
            std::string const name = fileName(map, xx, yy).substr(0, 7);
            if (cache.size() > 18)
                for (auto it = cache.begin(); it != cache.end();)
                {
                    bool const kept = std::abs(it->first.first - xx) <= 1 && std::abs(it->first.second - yy) <= 1;
                    it = kept ? std::next(it) : cache.erase(it);
                }
            std::string error;
            std::shared_ptr<FaceFile> const own = load(xx, yy, error);
            if (!own)
            {
                printf("classes %s: REFUSED %s\n", name.c_str(), error.empty() ? "no face file" : error.c_str());
                ok = false;
                continue;
            }
            Input in;
            in.own = own.get();
            in.params = params;
            in.trace = !tracePath.empty();
            std::vector<std::shared_ptr<FaceFile>> around;
            for (int dx = -1; dx <= 1 && error.empty(); ++dx)
                for (int dy = -1; dy <= 1 && error.empty(); ++dy)
                {
                    if (!dx && !dy)
                        continue;
                    std::shared_ptr<FaceFile> const f = load(xx + dx, yy + dy, error);
                    if (f)
                    {
                        around.push_back(f);
                        in.around.push_back(f.get());
                    }
                }
            if (!error.empty())
            {
                printf("classes %s: REFUSED %s\n", name.c_str(), error.c_str());
                ok = false;
                continue;
            }
            double const loadSeconds = since(start);

            Clock::time_point mark = Clock::now();
            Classes classes;
            Stats stats;
            classify(in, classes, stats);
            double const ruleSeconds = since(mark);
            if (in.trace)
            {
                std::ofstream lines(tracePath, std::ios::app);
                char text[256];
                for (StepTrace const& t : stats.trace)
                {
                    std::snprintf(text, sizeof(text), "%s %u %d %d %d %d %.3f %.3f %.3f %.3f %.3f %.3f %.3f %.3f\n",
                                  name.c_str(), t.face, int(t.verdict), int(t.why), t.applies ? 1 : 0,
                                  t.rim ? 1 : 0, double(t.along), double(t.lowerZ), double(t.upperZ), double(t.top),
                                  double(t.bottom), double(t.end), double(t.endWide), double(t.over));
                    lines << text;
                }
            }

            mark = Clock::now();
            std::vector<std::uint8_t> bytes;
            std::error_code made;
            std::filesystem::create_directories(set + "/classes", made);
            if (!serialize(classes, bytes, error))
            {
                printf("classes %s: REFUSED %s\n", name.c_str(), error.c_str());
                ok = false;
                continue;
            }
            std::string const path = set + "/classes/" + fileName(map, xx, yy);
            std::ofstream out(path, std::ios::binary | std::ios::trunc);
            out.write(reinterpret_cast<char const*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
            out.close();
            if (!out)
            {
                printf("classes %s: FAILED writing %s\n", name.c_str(), path.c_str());
                ok = false;
                continue;
            }
            double const writeSeconds = since(mark);
            auto count = [](std::uint64_t v) { return static_cast<unsigned long long>(v); };
            std::uint64_t cutPatches = 0;
            for (FloorPatch const& p : stats.floorPatches)
                cutPatches += p.cut ? 1 : 0;
            printf("classes %s: %zu faces, %zu files round it; step: %llu judged, %llu between floors, %llu by the "
                   "second clause (%llu were none, %llu steep; %.1f sq yd), %llu unjudged, %llu patches; hillside: "
                   "steep terrain by floor edges %llu/%llu/%llu/%llu, %llu freed (%.1f sq yd; whole slope: %llu within "
                   "the step, %llu over, %llu cut), %llu unjudged, %llu off the lattice; %llu without area; %zu bytes; "
                   "%.2f s (read %.2f, rules %.2f, write %.2f), peak %.0f MB; step detail: %llu standing in the "
                   "ground, %llu walls' feet left, %llu of the unjudged steps by what is loaded, between floors by "
                   "lean to 100/110/120/135 deg %llu/%llu/%llu/%llu (%.1f/%.1f/%.1f/%.1f sq yd), %zu joins, %zu "
                   "floor patches (%llu cut)\n",
                   name.c_str(), classes.Faces(), in.around.size(), count(stats.candidates), count(stats.stepPair),
                   count(stats.stepBump), count(stats.stepNone), count(stats.stepSteep), stats.ruleArea[RULE_STEP],
                   count(stats.stepUnjudged), count(stats.stepPatches), count(stats.steepTerrain[0]),
                   count(stats.steepTerrain[1]), count(stats.steepTerrain[2]), count(stats.steepTerrain[3]),
                   count(stats.hillside), stats.ruleArea[RULE_HILLSIDE], count(stats.slopeFaces[0]),
                   count(stats.slopeFaces[1]), count(stats.slopeFaces[2]), count(stats.hillsideUnjudged),
                   count(stats.offLattice), count(stats.degenerate), bytes.size(), since(start), loadSeconds,
                   ruleSeconds, writeSeconds, peakMegabytes ? peakMegabytes() : 0.0, count(stats.stepSunk),
                   count(stats.stepFeet), count(stats.stepRim), count(stats.leanSteps[0]), count(stats.leanSteps[1]),
                   count(stats.leanSteps[2]), count(stats.leanSteps[3]), stats.leanArea[0], stats.leanArea[1],
                   stats.leanArea[2], stats.leanArea[3], stats.joins.size(), stats.floorPatches.size(),
                   count(cutPatches));
        }
        return ok;
    }
}
