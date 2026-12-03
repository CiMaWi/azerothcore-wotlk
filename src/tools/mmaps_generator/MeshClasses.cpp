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
#include <functional>
#include <iterator>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <tuple>
#include <unordered_map>

namespace MMAP::MeshClasses
{
    namespace
    {
        using MeshFaces::FaceFile;

        constexpr std::uint32_t MAGIC = 0x534c434du; // 'MCLS'
        constexpr std::uint32_t END = 0x444e454du;   // 'MEND'
        constexpr std::uint32_t VERSION = 2;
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
        constexpr std::uint32_t NO_FLOOR = 0xfffffffeu; // a face of the soup that belongs to no floor patch
        constexpr std::uint8_t KIND_FLOOR = 1;  // a floor by the face file that is no object's
        constexpr std::uint8_t KIND_STEP = 2;   // a face Step judges
        // an object's face that is steep or none: it stands on a step as a wall does; never a riser, a face of a run
        // or a floor to one (PA.31: no step touches an object)
        constexpr std::uint8_t KIND_STAND = 3;
        constexpr std::uint8_t KIND_OBJECT = 4; // an object's floor: no floor to a riser, a patch of its placement
        constexpr std::uint8_t KIND_HILL = 5;   // a steep terrain face Hillside frees: floor to the patches alone
        // the terrain's floor under a liquid's surface (the face file's flag): floor to the patches alone, so the
        // ground runs on under the water and onto what stands in it; nothing to Step, as built
        constexpr std::uint8_t KIND_UNDER = 6;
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
                PAIR // a riser: two floors meet it a step apart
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

            // Two floors a riser joins: the stretch along it where both meet it a step apart (its two ends in world
            // yards, at the riser's top there) and the two floors' heights at those ends. At one place of it at
            // least nothing higher than a step stands on the riser.
            struct Found
            {
                std::uint32_t lower;
                std::uint32_t upper;
                float x0, y0, x1, y1;
                float lowerZ0, upperZ0, lowerZ1, upperZ1;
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
                            // an object's floor, a face Hillside frees and a floor under a liquid are nothing
                            // to a riser
                            if (soup.kind[g] == KIND_OBJECT || soup.kind[g] == KIND_HILL ||
                                soup.kind[g] == KIND_UNDER)
                                continue;
                            Tri const other = soup.At(g, origin);
                            if (soup.kind[g] != KIND_FLOOR)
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

            // the row of two stretches that pair from v0 to v1 along the judged face
            Found Joined(Stretch const& a, Stretch const& b, double v0, double v1, Vec const& origin, double ux,
                         double uy) const
            {
                double const touch = double(params.touch);
                Found j;
                j.lower = a.floor;
                j.upper = b.floor;
                double dLo, zLo, dHi, zHi;
                Section(self, v0, dLo, zLo, dHi, zHi);
                j.x0 = float(origin.x + dHi * ux - v0 * uy);
                j.y0 = float(origin.y + dHi * uy + v0 * ux);
                Section(self, v1, dLo, zLo, dHi, zHi);
                j.x1 = float(origin.x + dHi * ux - v1 * uy);
                j.y1 = float(origin.y + dHi * uy + v1 * ux);
                j.lowerZ0 = float(a.At(v0, touch));
                j.upperZ0 = float(b.At(v0, touch));
                j.lowerZ1 = float(a.At(v1, touch));
                j.upperZ1 = float(b.At(v1, touch));
                return j;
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
                            found.push_back(Joined(a, b, v0, v1, origin, ux, uy));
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
                double const reach = double(params.reach);
                double const touch = double(params.touch);
                double box[2][3];
                soup.Box(f, box[0], box[1]);
                self = InFrame(face, ux, uy, origin.z);
                stretches.clear();
                queue.clear();
                queue.push_back(f);
                visited[f] = ++visit;
                for (std::size_t head = 0; head < queue.size(); ++head)
                {
                    std::uint32_t const m = queue[head];
                    Touches(m);
                    Memo const me = memo[m];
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
                        // an object's face carries no run
                        if (soup.kind[l] == KIND_STEP && soup.low[l] &&
                            planOfTriangles(face, soup.At(l, origin)) <= reach)
                            queue.push_back(l);
                    }
                }

                // in one order, whatever order the faces were loaded in: the first pair of stretches that
                // joins two floors gives their row. The longest first: a floor meets a riser's triangle along
                // its edge and the other triangle of the same riser (a face of its run) at a corner, and the row
                // is the stretch along the riser, not that corner
                std::sort(stretches.begin(), stretches.end(), [](Stretch const& a, Stretch const& b)
                {
                    double const la = a.s1 - a.s0;
                    double const lb = b.s1 - b.s0;
                    return la != lb ? la > lb
                           : a.s0 != b.s0 ? a.s0 < b.s0
                           : a.s1 != b.s1 ? a.s1 < b.s1 : a.z0 != b.z0 ? a.z0 < b.z0 : a.z1 < b.z1;
                });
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
                return found.empty() ? NOT : PAIR;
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
                    (rule != RULE_UNCHANGED && rule != RULE_STEP && rule != RULE_NO_WAY_UP && rule != RULE_HILLSIDE))
                    return fail(error, "bad-class", at + ": a class or a rule out of range");
                if ((rule == RULE_HILLSIDE && r != MeshFaces::CLASS_FLOOR) ||
                    (rule == RULE_NO_WAY_UP && r != MeshFaces::CLASS_NONE))
                    return fail(error, "bad-class", at + ": its rule does not give its class");
                if (f.mark[i] == NO_MARK ? c != r : (c != MeshFaces::CLASS_FLOOR && c != MeshFaces::CLASS_NONE))
                    return fail(error, "bad-class", at + ": its final class is neither the rules' nor a mark's");
            }
            auto key = [](Join const& j)
            {
                return std::make_tuple(j.riser, j.lowerOwner, j.lowerFace, j.upperOwner, j.upperFace, j.x0, j.y0, j.x1,
                                       j.y1);
            };
            for (std::size_t k = 0; k < f.joins.size(); ++k)
            {
                Join const& j = f.joins[k];
                std::string const at = "join " + std::to_string(k);
                if (j.riser >= n)
                    return fail(error, "bad-join", at + ": its riser is no face of the file");
                for (float v : { j.x0, j.y0, j.x1, j.y1, j.lowerZ0, j.upperZ0, j.lowerZ1, j.upperZ1 })
                    if (!std::isfinite(v))
                        return fail(error, "bad-join", at + ": a place or a height that is no number");
                if (k && !(key(f.joins[k - 1]) < key(j)))
                    return fail(error, "bad-join", at + ": the rows do not rise by riser, lower floor, upper floor "
                                                        "and place");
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
        stats.floorPatch.assign(n, NO_PATCH);
        double const step = double(in.params.step);
        double const reach = double(in.params.reach);
        double const touch = double(in.params.touch);
        double const guard = double(in.params.guard);
        double const gap = std::max(double(in.params.gap), touch);
        // a patch this near a tile that is not loaded may go on there, or the step that holds it may lie there
        double const rimBy = guard + reach + touch;

        // what is loaded: the tile first, then one file a tile round it, each with its marks table
        Region region;
        region.whole = in.whole;
        region.tileX = own.tileX;
        region.tileY = own.tileY;
        region.loaded[1][1] = true;
        std::vector<FaceFile const*> files { &own };
        std::vector<MarkTable const*> tables { in.marks };
        std::vector<std::string> loaded;
        {
            struct Round
            {
                FaceFile const* file;
                MarkTable const* marks;
            };
            std::vector<Round> round;
            for (std::size_t a = 0; a < in.around.size(); ++a)
            {
                FaceFile const* f = in.around[a];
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
                round.push_back({ f, a < in.aroundMarks.size() ? in.aroundMarks[a] : nullptr });
                loaded.push_back(MeshFaces::fileName(f->map, f->tileX, f->tileY).substr(0, 7));
            }
            std::sort(loaded.begin(), loaded.end());
            // the files in one order, whatever order they were given in
            std::stable_sort(round.begin(), round.end(), [](Round const& a, Round const& b)
            {
                return a.file->tileX != b.file->tileX ? a.file->tileX < b.file->tileX : a.file->tileY < b.file->tileY;
            });
            for (Round const& r : round)
            {
                files.push_back(r.file);
                tables.push_back(r.marks);
            }
        }
        // every loaded face has one place: its file's first face and its place in the file
        std::vector<std::size_t> base(files.size() + 1, 0);
        for (std::size_t k = 0; k < files.size(); ++k)
            base[k + 1] = base[k] + files[k]->Faces();
        std::size_t const total = base.back();

        // Pass 0, objects. A placement is a placed model by its name and its id, in whatever file its faces lie; a
        // placed M2 is an object unless a loaded marks table holds a floor mark of scope placed or model on it
        std::map<std::pair<std::string, std::uint32_t>, std::uint32_t> placementIds;
        std::vector<std::vector<std::uint32_t>> placementOf(files.size());
        for (std::size_t k = 0; k < files.size(); ++k)
            for (MeshFaces::Model const& m : files[k]->models)
            {
                std::uint32_t const next = static_cast<std::uint32_t>(placementIds.size());
                placementOf[k].push_back(placementIds.emplace(std::make_pair(m.name, m.id), next).first->second);
            }
        // a placement's model, from the first loaded file that holds it, and whether it has a face in the tile's
        std::vector<MeshFaces::Model const*> placementModel(placementIds.size(), nullptr);
        for (std::size_t k = 0; k < files.size(); ++k)
            for (std::size_t m = 0; m < files[k]->models.size(); ++m)
                if (!placementModel[placementOf[k][m]])
                    placementModel[placementOf[k][m]] = &files[k]->models[m];
        std::vector<std::uint8_t> ownPlacement(placementIds.size(), 0);
        std::vector<std::uint8_t> markedFloor(placementIds.size(), 0);
        std::vector<std::uint8_t> placementRim(placementIds.size(), 0);
        for (std::size_t k = 0; k < files.size(); ++k)
        {
            MarkTable const* const table = tables[k];
            FaceFile const& f = *files[k];
            if (!table)
                continue;
            for (std::size_t e = 0; e < table->face.size(); ++e)
            {
                std::size_t const i = table->face[e];
                if (table->cls[e] != MeshFaces::CLASS_FLOOR || table->scope[e] < SCOPE_PLACED || i >= f.Faces() ||
                    f.origin[i] != MeshFaces::ORIGIN_M2 || f.owner[i] >= placementOf[k].size())
                    continue;
                std::uint8_t& marked = markedFloor[placementOf[k][f.owner[i]]];
                stats.markedFloor += marked ? 0 : 1;
                marked = 1;
            }
        }
        // the placement of a face that is an object's, else NONE
        auto objectOf = [&](std::size_t k, std::size_t i) -> std::uint32_t
        {
            FaceFile const& f = *files[k];
            if (f.origin[i] != MeshFaces::ORIGIN_M2 || f.owner[i] >= placementOf[k].size())
                return NONE;
            std::uint32_t const p = placementOf[k][f.owner[i]];
            return markedFloor[p] ? NONE : p;
        };

        // Hillside: the steep terrain of everything loaded by its edges on the lattice. It reads the face file's
        // classes alone; the faces it frees are floor to the patches below.
        struct SteepFace
        {
            std::uint32_t ownFace = NONE;
            std::uint32_t place = 0; // among all loaded faces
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
                s.place = static_cast<std::uint32_t>(base[k] + i);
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
        std::vector<std::uint8_t> freed(total, 0); // per loaded face: Hillside frees it
        std::vector<std::uint32_t> slopeOf(n, NONE);
        for (std::uint32_t at = 0; at < steepFaces.size(); ++at)
        {
            SteepFace const& s = steepFaces[at];
            if (floorEdges[at] >= 2)
                freed[s.place] = 1;
            if (s.ownFace == NONE)
                continue;
            std::size_t const i = s.ownFace;
            double const area = planArea(own, i);
            stats.steepTerrain[floorEdges[at]] += 1;
            stats.steepTerrainArea[floorEdges[at]] += area;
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
            bool const within = double(slope.high) - double(slope.low) <= step;
            int const reading = slope.cut ? 2 : within ? 0 : 1;
            stats.slopeFaces[reading] += 1;
            stats.slopeArea[reading] += area;
        }

        // the faces the rules look at
        Steps steps;
        steps.params = in.params;
        Soup& soup = steps.soup;
        Lookup& lookup = steps.lookup;
        std::vector<std::uint32_t> soupAt(total, NONE); // per loaded face: its place in the soup
        // per face of the soup: NO_FLOOR, NONE for a floor that is no object's, else its object's placement
        std::vector<std::uint32_t> floorOf;
        std::vector<std::uint32_t> objectAt; // per face of the soup: its object's placement, else NONE
        double bounds[2][2] = { { 1e30, 1e30 }, { -1e30, -1e30 } };
        for (std::size_t k = 0; k < files.size(); ++k)
        {
            FaceFile const& f = *files[k];
            for (std::size_t i = 0; i < f.Faces(); ++i)
            {
                if (f.surface[i] != 0)
                    continue;
                std::uint8_t const c = f.cls[i];
                bool const floor = c == MeshFaces::CLASS_FLOOR;
                // under a liquid's surface (terrain only): its floor is floor by slope like any other, the rest is
                // left out as before
                bool const under = f.flags[i] != 0;
                if (under && !floor)
                    continue;
                bool const hill = freed[base[k] + i] != 0;
                bool const judged = !hill && (c == MeshFaces::CLASS_NONE || c == MeshFaces::CLASS_STEEP) &&
                                    f.rule[i] == MeshFaces::RULE_SLOPE;
                if (!floor && !judged && !hill)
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
                bool const low = judged && fallRise(t, unit) <= step;
                if (judged && !low && f.origin[i] == MeshFaces::ORIGIN_TERRAIN)
                    continue;
                std::uint32_t const placement = objectOf(k, i);
                soupAt[base[k] + i] = static_cast<std::uint32_t>(soup.Count());
                soup.xyz.insert(soup.xyz.end(), corners, corners + 9);
                soup.unit.insert(soup.unit.end(), { float(unit.x), float(unit.y), float(unit.z) });
                soup.kind.push_back(hill ? KIND_HILL
                                    : under ? KIND_UNDER
                                    : floor ? (placement != NONE ? KIND_OBJECT : KIND_FLOOR)
                                    : placement != NONE ? KIND_STAND : KIND_STEP);
                soup.steep.push_back(c == MeshFaces::CLASS_STEEP ? 1 : 0);
                soup.low.push_back(low ? 1 : 0);
                soup.file.push_back(static_cast<std::uint16_t>(k));
                soup.at.push_back(static_cast<std::uint32_t>(i));
                floorOf.push_back(floor ? placement : hill ? NONE : NO_FLOOR);
                objectAt.push_back(placement);
                if (placement != NONE && k == 0)
                    ownPlacement[placement] = 1;
                double box[2][2] = { { 1e30, 1e30 }, { -1e30, -1e30 } };
                for (int v = 0; v < 3; ++v)
                    for (int axis = 0; axis < 2; ++axis)
                    {
                        box[0][axis] = std::min(box[0][axis], double(corners[v * 3 + axis]));
                        box[1][axis] = std::max(box[1][axis], double(corners[v * 3 + axis]));
                    }
                for (int axis = 0; axis < 2; ++axis)
                {
                    bounds[0][axis] = std::min(bounds[0][axis], box[0][axis]);
                    bounds[1][axis] = std::max(bounds[1][axis], box[1][axis]);
                }
                // an object's mark may lie in a tile that is not loaded
                if (placement != NONE && !placementRim[placement] &&
                    region.Unloaded(box[0][0], box[1][0], box[0][1], box[1][1], guard))
                    placementRim[placement] = 1;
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
            lookup.Build(soup, bounds[0][0], bounds[1][0], bounds[0][1], bounds[1][1]);
        steps.Prepare();
        steps.rift = step;
        steps.tracing = in.trace;
        std::uint32_t const soupFaces = static_cast<std::uint32_t>(soup.Count());

        // Whether two faces of the soup come within `by` of each other in space or cross: judged from the same
        // one of the two whichever is met first, so that no load order decides a pair at the limit
        auto within = [&](std::uint32_t a, std::uint32_t b, double by)
        {
            float const* const pa = &soup.xyz[std::size_t(a) * 9];
            float const* const pb = &soup.xyz[std::size_t(b) * 9];
            if (std::lexicographical_compare(pb, pb + 9, pa, pa + 9))
                std::swap(a, b);
            Vec const origin = soup.Corner(a, 0);
            return touching(soup.At(a, origin), soup.At(b, origin), by, nullptr);
        };
        // the cells a face's box covers, grown by `by`
        auto cellsOf = [&](std::uint32_t f, double by, int cell[4])
        {
            double lo[3], hi[3];
            soup.Box(f, lo, hi);
            cell[0] = lookup.CellX(lo[0] - by);
            cell[1] = lookup.CellX(hi[0] + by);
            cell[2] = lookup.CellY(lo[1] - by);
            cell[3] = lookup.CellY(hi[1] + by);
        };

        // Pass 1, patches: the floors within the gap of each other in space. An object's floors join only those
        // of their own placement; where a floor that is no object's comes within the gap of one, it runs onto it
        struct Onto
        {
            std::uint32_t object; // faces of the soup
            std::uint32_t floor;
        };
        std::vector<Onto> onto;
        std::vector<std::uint32_t> root(soupFaces);
        for (std::uint32_t f = 0; f < soupFaces; ++f)
            root[f] = f;
        // across the shared edges the files name: these faces are within the gap, and need no measuring
        for (std::uint32_t f = 0; f < soupFaces; ++f)
        {
            if (floorOf[f] == NO_FLOOR)
                continue;
            std::size_t const k = soup.file[f];
            FaceFile const& file = *files[k];
            if (file.neighbour.size() < file.Faces() * 3)
                continue;
            for (std::size_t e = 0; e < 3; ++e)
            {
                std::uint32_t const across = file.neighbour[std::size_t(soup.at[f]) * 3 + e];
                if (across >= file.Faces())
                    continue;
                std::uint32_t const g = soupAt[base[k] + across];
                if (g != NONE && floorOf[g] == floorOf[f])
                    unite(root, f, g);
            }
        }
        if (soupFaces)
            for (std::uint32_t f = 0; f < soupFaces; ++f)
            {
                if (floorOf[f] == NO_FLOOR)
                    continue;
                double lo[3], hi[3];
                soup.Box(f, lo, hi);
                int cell[4];
                cellsOf(f, gap, cell);
                ++steps.stamp;
                for (int cy = cell[2]; cy <= cell[3]; ++cy)
                    for (int cx = cell[0]; cx <= cell[1]; ++cx)
                    {
                        std::size_t const at = std::size_t(cy) * std::size_t(lookup.nx) + std::size_t(cx);
                        for (std::uint32_t k = lookup.start[at]; k < lookup.start[at + 1]; ++k)
                        {
                            // each pair once
                            std::uint32_t const g = lookup.item[k];
                            if (g <= f || steps.seen[g] == steps.stamp)
                                continue;
                            steps.seen[g] = steps.stamp;
                            if (floorOf[g] == NO_FLOOR)
                                continue;
                            bool const same = floorOf[g] == floorOf[f];
                            // two placements' floors never meet
                            if (!same && floorOf[g] != NONE && floorOf[f] != NONE)
                                continue;
                            double gLo[3], gHi[3];
                            soup.Box(g, gLo, gHi);
                            if (gLo[0] > hi[0] + gap || gHi[0] < lo[0] - gap || gLo[1] > hi[1] + gap ||
                                gHi[1] < lo[1] - gap || gLo[2] > hi[2] + gap || gHi[2] < lo[2] - gap)
                                continue;
                            if (same && findRoot(root, f) == findRoot(root, g))
                                continue;
                            if (!within(f, g, gap))
                                continue;
                            if (same)
                                unite(root, f, g);
                            else
                                onto.push_back(floorOf[f] == NONE ? Onto { g, f } : Onto { f, g });
                        }
                    }
            }
        // the patches, numbered in the order of their first face: the tile's own file first
        std::vector<FloorPatch>& patches = stats.floorPatches;
        std::vector<std::uint32_t> patchOf(soupFaces, NO_PATCH);
        std::vector<std::uint8_t> ownPatch; // per patch: it has a face in the tile's file
        {
            std::vector<std::uint32_t> idOf(soupFaces, NO_PATCH);
            for (std::uint32_t f = 0; f < soupFaces; ++f)
            {
                if (floorOf[f] == NO_FLOOR)
                    continue;
                std::uint32_t const r = findRoot(root, f);
                if (idOf[r] == NO_PATCH)
                {
                    idOf[r] = static_cast<std::uint32_t>(patches.size());
                    patches.emplace_back();
                    ownPatch.push_back(0);
                    patches.back().object = floorOf[f] != NONE;
                    // an object's mark may lie in a tile that is not loaded
                    patches.back().rim = floorOf[f] != NONE && placementRim[floorOf[f]];
                }
                std::uint32_t const id = idOf[r];
                patchOf[f] = id;
                FloorPatch& patch = patches[id];
                patch.area += planArea(*files[soup.file[f]], soup.at[f]);
                ++patch.faces;
                patch.hillside = patch.hillside || soup.kind[f] == KIND_HILL;
                double lo[3], hi[3];
                soup.Box(f, lo, hi);
                if (!patch.cut && region.Unloaded(lo[0], hi[0], lo[1], hi[1], gap + touch))
                    patch.cut = true;
                if (!patch.rim && region.Unloaded(lo[0], hi[0], lo[1], hi[1], rimBy))
                    patch.rim = true;
                if (soup.file[f] == 0)
                {
                    stats.floorPatch[soup.at[f]] = id;
                    ownPatch[id] = 1;
                }
            }
        }
        std::uint32_t const patchCount = static_cast<std::uint32_t>(patches.size());

        // Pass 3, real floors: a patch that is no object's, of the size, with a place of the width
        {
            // the faces of each patch
            std::vector<std::uint32_t> patchStart(std::size_t(patchCount) + 1, 0);
            for (std::uint32_t f = 0; f < soupFaces; ++f)
                if (patchOf[f] != NO_PATCH)
                    ++patchStart[patchOf[f] + 1];
            for (std::uint32_t p = 0; p < patchCount; ++p)
                patchStart[p + 1] += patchStart[p];
            std::vector<std::uint32_t> patchFaces(patchStart[patchCount]);
            {
                std::vector<std::uint32_t> fill(patchStart.begin(), patchStart.end() - 1);
                for (std::uint32_t f = 0; f < soupFaces; ++f)
                    if (patchOf[f] != NO_PATCH)
                        patchFaces[fill[patchOf[f]]++] = f;
            }
            // Whether edge e of face g borders its patch: no other face of the patch lies across it. The edge's
            // middle, moved the touch distance out of the face in plan view, lies on none within a step of it.
            auto borders = [&](std::uint32_t g, int e)
            {
                Vec const a = soup.Corner(g, e);
                Vec const b = soup.Corner(g, (e + 1) % 3);
                Vec const c = soup.Corner(g, (e + 2) % 3);
                double const ex = b.x - a.x;
                double const ey = b.y - a.y;
                double const length = std::sqrt(ex * ex + ey * ey);
                if (length < 1e-9)
                    return true;
                double nx = ey / length;
                double ny = -ex / length;
                if (nx * (c.x - a.x) + ny * (c.y - a.y) > 0.0)
                {
                    nx = -nx;
                    ny = -ny;
                }
                Vec const q { 0.5 * (a.x + b.x) + nx * touch, 0.5 * (a.y + b.y) + ny * touch, 0.5 * (a.z + b.z) };
                std::size_t const at = std::size_t(lookup.CellY(q.y)) * std::size_t(lookup.nx) +
                                       std::size_t(lookup.CellX(q.x));
                for (std::uint32_t k = lookup.start[at]; k < lookup.start[at + 1]; ++k)
                {
                    std::uint32_t const h = lookup.item[k];
                    if (h == g || patchOf[h] != patchOf[g])
                        continue;
                    double lo[3], hi[3];
                    soup.Box(h, lo, hi);
                    if (lo[2] > q.z + step || hi[2] < q.z - step)
                        continue;
                    if (planInside(q, soup.At(h, Vec())))
                        return false;
                }
                return true;
            };
            // Whether a bot has room at c: no border edge of the patch within half the width of it in plan view,
            // among the edges of the faces within a step of its height
            double const half = 0.5 * double(in.params.realWidth);
            auto wide = [&](Vec const& c, std::uint32_t patch)
            {
                ++steps.stamp;
                for (int cy = lookup.CellY(c.y - half); cy <= lookup.CellY(c.y + half); ++cy)
                    for (int cx = lookup.CellX(c.x - half); cx <= lookup.CellX(c.x + half); ++cx)
                    {
                        std::size_t const at = std::size_t(cy) * std::size_t(lookup.nx) + std::size_t(cx);
                        for (std::uint32_t k = lookup.start[at]; k < lookup.start[at + 1]; ++k)
                        {
                            std::uint32_t const g = lookup.item[k];
                            if (steps.seen[g] == steps.stamp)
                                continue;
                            steps.seen[g] = steps.stamp;
                            if (patchOf[g] != patch)
                                continue;
                            double lo[3], hi[3];
                            soup.Box(g, lo, hi);
                            if (lo[2] > c.z + step || hi[2] < c.z - step)
                                continue;
                            for (int e = 0; e < 3; ++e)
                                if (planToSegment(c, soup.Corner(g, e), soup.Corner(g, (e + 1) % 3)) < half - 1e-6 &&
                                    borders(g, e))
                                    return false;
                        }
                    }
                return true;
            };
            for (std::uint32_t p = 0; p < patchCount; ++p)
            {
                FloorPatch& patch = patches[p];
                // an object's patch is measured too: the report's listing reads it as a building's
                if (patch.area < double(in.params.realArea))
                    continue;
                for (std::uint32_t at = patchStart[p]; at < patchStart[p + 1] && !patch.sized; ++at)
                {
                    // the places looked at: the face's incentre in plan view, the middles of its edges, its corners
                    std::uint32_t const f = patchFaces[at];
                    Vec const v[3] = { soup.Corner(f, 0), soup.Corner(f, 1), soup.Corner(f, 2) };
                    Vec place[7];
                    int places = 0;
                    double w[3];
                    double sum = 0.0;
                    for (int k = 0; k < 3; ++k)
                    {
                        Vec const d = v[(k + 1) % 3] - v[(k + 2) % 3];
                        w[k] = std::sqrt(d.x * d.x + d.y * d.y);
                        sum += w[k];
                    }
                    if (sum > 1e-9)
                        place[places++] = (v[0] * w[0] + v[1] * w[1] + v[2] * w[2]) * (1.0 / sum);
                    for (int k = 0; k < 3; ++k)
                        place[places++] = (v[k] + v[(k + 1) % 3]) * 0.5;
                    for (int k = 0; k < 3; ++k)
                        place[places++] = v[k];
                    for (int k = 0; k < places && !patch.sized; ++k)
                        patch.sized = wide(place[k], p);
                }
                patch.real = patch.sized && !patch.object;
            }
        }

        // Pass 2, Step's pairing: collected first, so that no face is judged by another's result. Every riser of
        // the tile is judged; a riser of a file round it where a patch that needs holding (no object's, no real
        // floor, not held by the rim or a hillside) lies within its reach: its step down may hold that patch.
        struct Row
        {
            std::uint32_t riser; // a face of the soup
            Steps::Found found;
        };
        std::vector<Row> rows;
        {
            std::vector<std::uint8_t> needy(lookup.start.empty() ? 0 : lookup.start.size() - 1, 0);
            for (std::uint32_t f = 0; f < soupFaces; ++f)
            {
                if (patchOf[f] == NO_PATCH)
                    continue;
                FloorPatch const& patch = patches[patchOf[f]];
                if (patch.object || patch.real || patch.rim || patch.hillside)
                    continue;
                int cell[4];
                cellsOf(f, 0.0, cell);
                for (int cy = cell[2]; cy <= cell[3]; ++cy)
                    for (int cx = cell[0]; cx <= cell[1]; ++cx)
                        needy[std::size_t(cy) * std::size_t(lookup.nx) + std::size_t(cx)] = 1;
            }
            std::vector<Steps::Found> found;
            double const down = std::cos(double(in.params.down) * 3.14159265358979323846 / 180.0);
            for (std::uint32_t f = 0; f < soupFaces; ++f)
            {
                if (soup.kind[f] != KIND_STEP)
                    continue;
                bool const mine = soup.file[f] == 0;
                std::size_t const i = soup.at[f];
                // a face that looks down is never a riser; up to 135 degrees it is judged for the count by its lean
                double const lean = double(soup.unit[std::size_t(f) * 3 + 2]);
                bool const applies = lean >= down;
                if (mine)
                    ++(applies ? stats.candidates : stats.stepCarriers);
                if (lean < UNDERSIDE)
                    continue;
                if (!mine)
                {
                    if (!applies)
                        continue;
                    int cell[4];
                    cellsOf(f, reach + touch, cell);
                    bool close = false;
                    for (int cy = cell[2]; cy <= cell[3] && !close; ++cy)
                        for (int cx = cell[0]; cx <= cell[1] && !close; ++cx)
                            close = needy[std::size_t(cy) * std::size_t(lookup.nx) + std::size_t(cx)] != 0;
                    if (!close)
                        continue;
                    ++stats.stepAround;
                }
                // more faces can change every verdict: a floor, a face of the run, a wall standing on the step
                double lo[3], hi[3];
                soup.Box(f, lo, hi);
                bool const rim = region.Unloaded(lo[0], hi[0], lo[1], hi[1], guard);
                if (mine && rim && applies)
                {
                    stats.unjudged[i] = 1;
                    ++stats.stepUnjudged;
                }
                bool foot = false;
                Steps::Verdict const v = steps.Judge(f, found, foot);
                if (in.trace && mine)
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
                    stats.stepRim += mine && applies && v != Steps::NOT ? 1 : 0;
                    // the floors that meet it may be held by a step nobody can judge here
                    if (applies)
                        for (Steps::Stretch const& st : steps.stretches)
                            patches[patchOf[st.floor]].rim = true;
                    continue;
                }
                if (mine && v == Steps::PAIR)
                {
                    int const bucket = lean >= LEAN[0] ? 0 : lean >= LEAN[1] ? 1 : lean >= LEAN[2] ? 2 : 3;
                    ++stats.leanSteps[bucket];
                    stats.leanArea[bucket] += planArea(own, i);
                }
                if (!applies)
                    continue;
                if (mine)
                {
                    stats.stepFeet += v == Steps::NOT && foot ? 1 : 0;
                    stats.stepSunk += v == Steps::PAIR && !soup.low[f] ? 1 : 0;
                    stats.stepPair += v == Steps::PAIR ? 1 : 0;
                }
                if (v == Steps::PAIR)
                    for (Steps::Found const& j : found)
                        rows.push_back({ f, j });
            }
        }

        // Pass 4, held: from the real floors and the hillsides down the steps; then what only the rim holds; then
        // the objects' patches a held floor runs onto. No verdict depends on the order of the rows.
        {
            std::vector<std::pair<std::uint32_t, std::uint32_t>> down; // the upper patch, the lower patch
            for (Row const& r : rows)
            {
                std::uint32_t const upper = patchOf[r.found.upper];
                std::uint32_t const lower = patchOf[r.found.lower];
                if (upper != lower)
                    down.emplace_back(upper, lower);
            }
            std::sort(down.begin(), down.end());
            down.erase(std::unique(down.begin(), down.end()), down.end());
            std::vector<std::uint32_t> queue;
            auto flood = [&](std::uint8_t state)
            {
                queue.clear();
                for (std::uint32_t p = 0; p < patchCount; ++p)
                    if (patches[p].held == state)
                        queue.push_back(p);
                for (std::size_t head = 0; head < queue.size(); ++head)
                {
                    std::uint32_t const p = queue[head];
                    for (auto it = std::lower_bound(down.begin(), down.end(), std::make_pair(p, std::uint32_t(0)));
                         it != down.end() && it->first == p; ++it)
                    {
                        FloorPatch& lower = patches[it->second];
                        if (lower.held != HELD_NOT)
                            continue;
                        lower.held = state;
                        queue.push_back(it->second);
                    }
                }
            };
            for (FloorPatch& patch : patches)
                if (!patch.object && (patch.real || patch.hillside))
                    patch.held = HELD;
            flood(HELD);
            for (FloorPatch& patch : patches)
                if (!patch.object && patch.held == HELD_NOT && patch.rim)
                    patch.held = HELD_BY_RIM;
            flood(HELD_BY_RIM);
            for (Onto const& o : onto)
            {
                FloorPatch& object = patches[patchOf[o.object]];
                std::uint8_t const by = patches[patchOf[o.floor]].held;
                if (by == HELD)
                    object.held = HELD;
                else if (by == HELD_BY_RIM && object.held == HELD_NOT)
                    object.held = HELD_BY_RIM;
            }
            for (FloorPatch& patch : patches)
                if (patch.object && patch.held == HELD_NOT && patch.rim)
                    patch.held = HELD_BY_RIM;
        }

        // Pass 5, classes: a floor patch that is not held is none, "no way up"
        for (std::size_t i = 0; i < n; ++i)
        {
            std::uint32_t const p = stats.floorPatch[i];
            if (p == NO_PATCH)
                continue;
            FloorPatch const& patch = patches[p];
            if (patch.held == HELD_BY_RIM)
            {
                stats.unjudged[i] = 1;
                ++stats.rimFaces;
            }
            if (patch.held == HELD_NOT && out.rule[i] == RULE_UNCHANGED)
            {
                out.rcls[i] = MeshFaces::CLASS_NONE;
                out.rule[i] = RULE_NO_WAY_UP;
            }
        }
        for (std::uint32_t p = 0; p < patchCount; ++p)
        {
            if (!ownPatch[p])
                continue;
            FloorPatch const& patch = patches[p];
            ++stats.patchesOwn;
            stats.patchesReal += patch.real ? 1 : 0;
            stats.patchesHeld += patch.held != HELD_NOT ? 1 : 0;
            stats.patchesRim += patch.held == HELD_BY_RIM ? 1 : 0;
            stats.patchesNone += patch.held == HELD_NOT ? 1 : 0;
            if (patch.object)
            {
                stats.objectsHeld += patch.held != HELD_NOT ? 1 : 0;
                stats.objectsRim += patch.held == HELD_BY_RIM ? 1 : 0;
                stats.objectsNone += patch.held == HELD_NOT ? 1 : 0;
            }
        }

        // the joins: the rows at the tile's risers whose upper patch is held (the lower one then is too)
        {
            auto name = [&](std::uint32_t floorFace, std::uint32_t& owner, std::uint32_t& face, std::uint32_t& patch)
            {
                FaceFile const& file = *files[soup.file[floorFace]];
                owner = MeshFaces::terrainOwner(file.tileX, file.tileY);
                face = soup.at[floorFace];
                patch = patchOf[floorFace];
            };
            for (Row const& r : rows)
            {
                if (soup.file[r.riser] != 0)
                    continue;
                Paired p;
                p.join.riser = soup.at[r.riser];
                name(r.found.lower, p.join.lowerOwner, p.join.lowerFace, p.lowerPatch);
                name(r.found.upper, p.join.upperOwner, p.join.upperFace, p.upperPatch);
                p.join.x0 = r.found.x0;
                p.join.y0 = r.found.y0;
                p.join.x1 = r.found.x1;
                p.join.y1 = r.found.y1;
                p.join.lowerZ0 = r.found.lowerZ0;
                p.join.upperZ0 = r.found.upperZ0;
                p.join.lowerZ1 = r.found.lowerZ1;
                p.join.upperZ1 = r.found.upperZ1;
                p.kept = patches[p.upperPatch].held != HELD_NOT;
                p.rim = patches[p.upperPatch].held == HELD_BY_RIM;
                stats.pairs.push_back(p);
            }
            auto key = [](Join const& j)
            {
                return std::make_tuple(j.riser, j.lowerOwner, j.lowerFace, j.upperOwner, j.upperFace, j.x0, j.y0, j.x1,
                                       j.y1);
            };
            std::sort(stats.pairs.begin(), stats.pairs.end(),
                      [&](Paired const& a, Paired const& b) { return key(a.join) < key(b.join); });
            for (Paired const& p : stats.pairs)
            {
                if (!p.kept)
                {
                    ++stats.joinsRefused;
                    continue;
                }
                ++stats.joinsKept;
                // Surrounding floors recognize a stair front; the front itself is the walkable surface.
                // No separate navigation connection is emitted.
                out.rcls[p.join.riser] = MeshFaces::CLASS_FLOOR;
                out.rule[p.join.riser] = RULE_STEP;
                if (p.rim)
                {
                    // without the tile that is not loaded its upper floor may be none
                    ++stats.joinsRim;
                    stats.unjudged[p.join.riser] = 1;
                }
            }
        }

        // the file's patches: the floor patches in the order of their first face in the tile, then the hillside
        // faces by their steep slope
        {
            std::vector<std::uint32_t> ids(patchCount, NO_PATCH);
            std::uint32_t next = 0;
            for (std::size_t i = 0; i < n; ++i)
            {
                std::uint32_t const p = stats.floorPatch[i];
                if (p == NO_PATCH || out.rule[i] == RULE_HILLSIDE)
                    continue;
                if (ids[p] == NO_PATCH)
                    ids[p] = next++;
                out.patch[i] = ids[p];
            }
            std::unordered_map<std::uint32_t, std::uint32_t> slopeIds;
            for (std::size_t i = 0; i < n; ++i)
            {
                if (out.rule[i] != RULE_HILLSIDE)
                    continue;
                std::uint32_t const id = next + static_cast<std::uint32_t>(slopeIds.size());
                auto const [it, made] = slopeIds.emplace(slopeOf[i], id);
                out.patch[i] = it->second;
                stats.hillsidePatches += made ? 1 : 0;
            }
        }

        // the marks: a face a mark hits takes the mark's class; the rules' class, the patches and the joins stay
        out.cls = out.rcls;
        if (in.marks)
            for (std::size_t e = 0; e < in.marks->face.size(); ++e)
            {
                std::size_t const i = in.marks->face[e];
                if (i >= n)
                    continue;
                out.mark[i] = in.marks->mark[e];
                out.cls[i] = in.marks->cls[e];
                ++stats.markedFaces;
            }

        for (std::size_t i = 0; i < n; ++i)
        {
            int const o = std::min<int>(own.origin[i], MeshFaces::ORIGIN_M2);
            double const area = planArea(own, i);
            stats.faces[o][own.cls[i]][out.rcls[i]] += 1;
            stats.area[o][own.cls[i]][out.rcls[i]] += area;
            stats.ruleFaces[out.rule[i]] += 1;
            stats.ruleArea[out.rule[i]] += area;
        }

        // The report's listing (PA.31's known risk), after every class and join is set: nothing reads it but the
        // stage's report. The pairing once more with the placed objects read as buildings' (an object's steep or
        // none face a riser or a face of a run, its floor a floor to a riser), at the objects with a face in the
        // tile: their own faces in every loaded file, and the other risers within reach of their floors. A row
        // that touches an object is no step (PA.31). It would be one were its upper patch held with the objects'
        // patches read as a building's: held already, of a real floor's size and width, or reached by a step down
        // from such a patch.
        {
            std::chrono::steady_clock::time_point const from = std::chrono::steady_clock::now();
            struct Listed
            {
                std::uint32_t riser; // faces of the soup
                std::uint32_t lower;
                std::uint32_t upper;
            };
            std::vector<Listed> listed;
            if (std::find(ownPlacement.begin(), ownPlacement.end(), std::uint8_t(1)) != ownPlacement.end())
            {
                // the cells with a floor of one of the tile's objects: a building's riser there may pair with it
                std::vector<std::uint8_t> nearObject(lookup.start.empty() ? 0 : lookup.start.size() - 1, 0);
                for (std::uint32_t f = 0; f < soupFaces; ++f)
                {
                    if (soup.kind[f] != KIND_OBJECT || !ownPlacement[objectAt[f]])
                        continue;
                    int cell[4];
                    cellsOf(f, 0.0, cell);
                    for (int cy = cell[2]; cy <= cell[3]; ++cy)
                        for (int cx = cell[0]; cx <= cell[1]; ++cx)
                            nearObject[std::size_t(cy) * std::size_t(lookup.nx) + std::size_t(cx)] = 1;
                }
                std::vector<std::uint8_t> const was(soup.kind);
                for (std::uint32_t f = 0; f < soupFaces; ++f)
                    soup.kind[f] = was[f] == KIND_STAND ? KIND_STEP : was[f] == KIND_OBJECT ? KIND_FLOOR : was[f];
                steps.linkPool.clear();
                steps.contactPool.clear();
                steps.Prepare();
                steps.tracing = false;
                std::vector<Steps::Found> found;
                double const down = std::cos(double(in.params.down) * 3.14159265358979323846 / 180.0);
                for (std::uint32_t f = 0; f < soupFaces; ++f)
                {
                    if (was[f] != KIND_STAND && was[f] != KIND_STEP)
                        continue;
                    double const lean = double(soup.unit[std::size_t(f) * 3 + 2]);
                    if (lean < down || lean < UNDERSIDE)
                        continue;
                    if (was[f] == KIND_STAND)
                    {
                        if (!ownPlacement[objectAt[f]])
                            continue;
                    }
                    else
                    {
                        int cell[4];
                        cellsOf(f, reach + touch, cell);
                        bool close = false;
                        for (int cy = cell[2]; cy <= cell[3] && !close; ++cy)
                            for (int cx = cell[0]; cx <= cell[1] && !close; ++cx)
                                close = nearObject[std::size_t(cy) * std::size_t(lookup.nx) + std::size_t(cx)] != 0;
                        if (!close)
                            continue;
                    }
                    ++stats.objectJudged;
                    bool foot = false;
                    if (steps.Judge(f, found, foot) != Steps::PAIR)
                        continue;
                    for (Steps::Found const& j : found)
                        if (objectAt[f] != NONE || objectAt[j.lower] != NONE || objectAt[j.upper] != NONE)
                            listed.push_back({ f, j.lower, j.upper });
                }
                soup.kind = was;
            }
            if (!listed.empty())
            {
                std::vector<std::uint32_t> patchObject(patchCount, NONE); // a patch's placement, where an object's
                for (std::uint32_t f = 0; f < soupFaces; ++f)
                    if (patchOf[f] != NO_PATCH && floorOf[f] != NO_FLOOR)
                        patchObject[patchOf[f]] = floorOf[f];
                // held floors one of which runs onto the other are one floor to the count
                std::vector<std::uint32_t> level(patchCount);
                for (std::uint32_t p = 0; p < patchCount; ++p)
                    level[p] = p;
                for (Onto const& o : onto)
                    if (patches[patchOf[o.object]].held != HELD_NOT && patches[patchOf[o.floor]].held != HELD_NOT)
                        unite(level, patchOf[o.object], patchOf[o.floor]);
                // what would be held
                std::vector<std::uint8_t> would(patchCount, 0);
                std::vector<std::uint32_t> queue;
                for (std::uint32_t p = 0; p < patchCount; ++p)
                    if (patches[p].held != HELD_NOT || (patches[p].object && patches[p].sized))
                    {
                        would[p] = 1;
                        queue.push_back(p);
                    }
                std::vector<std::pair<std::uint32_t, std::uint32_t>> down; // the upper patch, the lower patch
                for (Row const& r : rows)
                    down.emplace_back(patchOf[r.found.upper], patchOf[r.found.lower]);
                for (Listed const& l : listed)
                    down.emplace_back(patchOf[l.upper], patchOf[l.lower]);
                std::sort(down.begin(), down.end());
                down.erase(std::unique(down.begin(), down.end()), down.end());
                for (std::size_t head = 0; head < queue.size(); ++head)
                {
                    std::uint32_t const p = queue[head];
                    for (auto it = std::lower_bound(down.begin(), down.end(), std::make_pair(p, std::uint32_t(0)));
                         it != down.end() && it->first == p; ++it)
                    {
                        if (would[it->second])
                            continue;
                        would[it->second] = 1;
                        queue.push_back(it->second);
                    }
                }
                // per placement with a face in the tile: the rows that touch it and would be steps
                struct Hit
                {
                    std::uint32_t placement;
                    std::uint32_t riser; // a face of the soup
                    std::uint32_t lower; // patches
                    std::uint32_t upper;
                };
                std::vector<Hit> hits;
                for (Listed const& l : listed)
                {
                    ++stats.objectRows;
                    if (!would[patchOf[l.upper]])
                        continue;
                    ++stats.objectRowsWould;
                    std::uint32_t const touched[3] = { objectAt[l.riser], objectAt[l.lower], objectAt[l.upper] };
                    for (int k = 0; k < 3; ++k)
                    {
                        std::uint32_t const p = touched[k];
                        if (p == NONE || !ownPlacement[p] || (k > 0 && touched[0] == p) || (k > 1 && touched[1] == p))
                            continue;
                        hits.push_back({ p, l.riser, patchOf[l.lower], patchOf[l.upper] });
                    }
                }
                std::sort(hits.begin(), hits.end(), [](Hit const& a, Hit const& b)
                {
                    return std::tie(a.placement, a.riser, a.lower, a.upper) <
                           std::tie(b.placement, b.riser, b.lower, b.upper);
                });
                for (std::size_t a = 0; a < hits.size();)
                {
                    std::size_t b = a;
                    while (b < hits.size() && hits[b].placement == hits[a].placement)
                        ++b;
                    std::uint32_t const placement = hits[a].placement;
                    MeshFaces::Model const& model = *placementModel[placement];
                    ObjectSteps o;
                    o.name = model.name;
                    o.id = model.id;
                    for (int k = 0; k < 3; ++k)
                        o.place[k] = model.place[k];
                    o.rows = static_cast<std::uint32_t>(b - a);
                    // the patches its rows name, grouped by the rows that hang together
                    std::map<std::uint32_t, std::uint32_t> nodeOf;
                    std::vector<std::uint32_t> group;
                    std::vector<std::uint32_t> patchAt;
                    auto node = [&](std::uint32_t patch)
                    {
                        auto const [it, made] = nodeOf.emplace(patch, static_cast<std::uint32_t>(group.size()));
                        if (made)
                        {
                            group.push_back(it->second);
                            patchAt.push_back(patch);
                        }
                        return it->second;
                    };
                    for (std::size_t h = a; h < b; ++h)
                    {
                        o.risers += h == a || hits[h].riser != hits[h - 1].riser ? 1 : 0;
                        std::uint32_t const lower = node(hits[h].lower);
                        std::uint32_t const upper = node(hits[h].upper);
                        unite(group, lower, upper);
                    }
                    // per group: its held floors (the largest patch of each), largest first
                    std::map<std::uint32_t, std::map<std::uint32_t, double>> held;
                    for (std::uint32_t k = 0; k < group.size(); ++k)
                    {
                        FloorPatch const& patch = patches[patchAt[k]];
                        if (patch.held != HELD_NOT)
                        {
                            double& area = held[findRoot(group, k)][findRoot(level, patchAt[k])];
                            area = std::max(area, patch.area);
                        }
                        else if (patchObject[patchAt[k]] == placement)
                            o.carried += patch.area;
                    }
                    for (auto const& [root, floors] : held)
                    {
                        std::vector<double> areas;
                        for (auto const& [floor, area] : floors)
                            areas.push_back(area);
                        std::sort(areas.begin(), areas.end(), std::greater<double>());
                        double const second = areas.size() > 1 ? areas[1] : 0.0;
                        if (std::make_tuple(areas.size(), areas[0], second) >
                            std::make_tuple(std::size_t(o.joined), o.heldArea[0], o.heldArea[1]))
                        {
                            o.joined = static_cast<std::uint32_t>(areas.size());
                            o.heldArea[0] = areas[0];
                            o.heldArea[1] = second;
                        }
                    }
                    stats.objectSteps.push_back(o);
                    a = b;
                }
                std::sort(stats.objectSteps.begin(), stats.objectSteps.end(),
                          [](ObjectSteps const& a, ObjectSteps const& b)
                {
                    return std::tie(a.name, a.id) < std::tie(b.name, b.id);
                });
            }
            stats.listSeconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - from).count();
        }

        // the header
        auto count = [](std::uint64_t v) { return std::to_string(v); };
        char hash[16];
        std::snprintf(hash, sizeof(hash), "%08x", out.faceHash);
        std::string h = ",\"faces\":" + count(n) + ",\"faceHash\":\"" + hash +
                        "\",\"classes\":[\"none\",\"steep\",\"floor\",\"liquid\"],\"rules\":{\"0\":\"unchanged\","
                        "\"5\":\"step face\",\"6\":\"no way up\",\"7\":\"hillside\"},\"params\":{\"step\":" +
                        number(double(in.params.step), "%g") + ",\"reach\":" + number(double(in.params.reach), "%g") +
                        ",\"touch\":" + number(double(in.params.touch), "%g") + ",\"guard\":" +
                        number(double(in.params.guard), "%g") + ",\"gap\":" + number(double(in.params.gap), "%g") +
                        ",\"realArea\":" + number(double(in.params.realArea), "%g") + ",\"realWidth\":" +
                        number(double(in.params.realWidth), "%g") + "},\"loaded\":";
        if (in.whole)
            h += "\"all\"";
        else
        {
            h += "[";
            for (std::size_t k = 0; k < loaded.size(); ++k)
                h += std::string(k ? "," : "") + "\"" + loaded[k] + "\"";
            h += "]";
        }
        h += std::string(",\"marks\":{\"table\":") + (in.marks ? "true" : "false") + ",\"faces\":" +
             count(stats.markedFaces) + ",\"placementsMarkedFloor\":" + count(stats.markedFloor) + "}";
        h += ",\"patches\":{\"all\":" + count(stats.patchesOwn) + ",\"real\":" + count(stats.patchesReal) +
             ",\"held\":" + count(stats.patchesHeld) + ",\"heldByRim\":" + count(stats.patchesRim) + ",\"none\":" +
             count(stats.patchesNone) + ",\"objects\":{\"held\":" + count(stats.objectsHeld) + ",\"heldByRim\":" +
             count(stats.objectsRim) + ",\"none\":" + count(stats.objectsNone) + "}}";
        h += ",\"joins\":{\"count\":" + count(out.joins.size()) + ",\"rowBytes\":52},\"run\":{";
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
             ",\"noWayUp\":" + pair(stats.ruleFaces[RULE_NO_WAY_UP], stats.ruleArea[RULE_NO_WAY_UP]) +
             ",\"hillside\":" + pair(stats.ruleFaces[RULE_HILLSIDE], stats.ruleArea[RULE_HILLSIDE]) + "}";
        h += ",\"step\":{\"judged\":" + count(stats.candidates) + ",\"risers\":" + count(stats.stepPair) +
             ",\"unjudged\":" + count(stats.stepUnjudged) + ",\"lookingDown\":" + count(stats.stepCarriers) +
             ",\"judgedAround\":" + count(stats.stepAround) + ",\"rows\":" + count(stats.pairs.size()) +
             ",\"kept\":" + count(stats.joinsKept) + ",\"keptByRim\":" + count(stats.joinsRim) + ",\"refused\":" +
             count(stats.joinsRefused) + "}";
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
        h += ",\"rimFaces\":" + count(stats.rimFaces) + ",\"degenerate\":" + count(stats.degenerate) + "}";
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
        bytes.reserve(40 + header.size() + n * 10 + f.joins.size() * 52);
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
        // the joins: a count, then 52 bytes a row in the order of Join's fields
        put32(bytes, static_cast<std::uint32_t>(f.joins.size()));
        for (Join const& j : f.joins)
        {
            for (std::uint32_t v : { j.riser, j.lowerOwner, j.lowerFace, j.upperOwner, j.upperFace })
                put32(bytes, v);
            for (float v : { j.x0, j.y0, j.x1, j.y1, j.lowerZ0, j.upperZ0, j.lowerZ1, j.upperZ1 })
            {
                std::uint32_t bits = 0;
                std::memcpy(&bits, &v, sizeof(bits));
                put32(bytes, bits);
            }
        }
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
            return fail(error, "bad-version", "version " + std::to_string(u32(4)) + ", this reader knows 2");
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
            return fail(error, "header", "the header does not name format mesh-classes, version 2, a map and a tile");
        f.map = map;
        f.tileX = tileX;
        f.tileY = tileY;
        f.fields = header.substr(head.size(), header.size() - head.size() - 1);

        std::uint64_t const n = u32(hEnd);
        std::uint64_t const tables = hEnd + 8 + 3 * align4(n) + align4(2 * n) + 4 * n;
        if (tables + 8 > size)
            return fail(error, "truncated", std::to_string(size) + " bytes, the faces alone need " +
                                                std::to_string(tables + 8));
        std::uint64_t const rows = u32(std::size_t(tables));
        std::uint64_t const need = tables + 4 + 52 * rows + 4;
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
        at += 4 * faces + 4;
        f.joins.resize(std::size_t(rows));
        for (Join& j : f.joins)
        {
            std::uint32_t* const names[5] = { &j.riser, &j.lowerOwner, &j.lowerFace, &j.upperOwner, &j.upperFace };
            for (int k = 0; k < 5; ++k)
                *names[k] = u32(at + 4 * std::size_t(k));
            float* const numbers[8] = { &j.x0, &j.y0, &j.x1, &j.y1, &j.lowerZ0, &j.upperZ0, &j.lowerZ1, &j.upperZ1 };
            for (int k = 0; k < 8; ++k)
            {
                std::uint32_t const bits = u32(at + 20 + 4 * std::size_t(k));
                std::memcpy(numbers[k], &bits, sizeof(bits));
            }
            at += 52;
        }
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
        {
            if (file.rule[i] == RULE_UNCHANGED && file.rcls[i] != faces.cls[i])
                return fail(error, "stale", "face " + std::to_string(i) + " is unchanged with another class");
            if (file.rule[i] == RULE_NO_WAY_UP && faces.cls[i] != MeshFaces::CLASS_FLOOR)
                return fail(error, "stale", "face " + std::to_string(i) +
                                                " is no way up, but no floor of the face file");
        }
        return true;
    }

    bool parseMarks(std::uint8_t const* data, std::size_t size, MarkTable& table, std::string& error)
    {
        constexpr std::uint32_t MARKS = 0x4b524d4du; // 'MMRK'
        constexpr std::uint32_t MARKS_VERSION = 2;   // 1 had no scope: the hub exports the tables again
        table = MarkTable();
        auto u32 = [&](std::size_t at)
        {
            return std::uint32_t(data[at]) | std::uint32_t(data[at + 1]) << 8 | std::uint32_t(data[at + 2]) << 16 |
                   std::uint32_t(data[at + 3]) << 24;
        };
        if (size < 28)
            return fail(error, "truncated", std::to_string(size) + " bytes, a table without entries is 28");
        if (u32(0) != MARKS)
            return fail(error, "bad-magic", "the file does not start with MMRK");
        if (u32(4) != MARKS_VERSION)
            return fail(error, "bad-version", "version " + std::to_string(u32(4)) + ", this reader knows 2");
        table.faces = u32(8);
        table.hash = u32(12);
        std::uint64_t const k = u32(16);
        std::uint64_t const trailerAt = 20 + 8 * k;
        if (trailerAt + 8 > size)
            return fail(error, "truncated", std::to_string(size) + " bytes, " + std::to_string(k) + " entries need " +
                                                std::to_string(trailerAt + 8));
        std::uint64_t const trailer = u32(std::size_t(trailerAt));
        std::uint64_t const need = trailerAt + 4 + ((trailer + 3) & ~std::uint64_t(3)) + 4;
        if (need > size)
            return fail(error, "truncated", std::to_string(size) + " bytes, the trailer needs " + std::to_string(need));
        if (need < size)
            return fail(error, "trailing", std::to_string(size - need) + " bytes after the end mark");
        if (u32(std::size_t(need) - 4) != END)
            return fail(error, "bad-end", "the end mark MEND is missing");
        std::size_t const entries = std::size_t(k);
        table.face.reserve(entries);
        table.mark.reserve(entries);
        table.cls.reserve(entries);
        table.scope.reserve(entries);
        for (std::size_t j = 0; j < entries; ++j)
        {
            std::size_t const at = 20 + 8 * j;
            std::uint32_t const face = u32(at);
            std::uint8_t const cls = data[at + 6];
            std::uint8_t const scope = data[at + 7];
            if (face >= table.faces || (j && face <= table.face.back()))
                return fail(error, "bad-order", "entry " + std::to_string(j) + ": face " + std::to_string(face));
            if ((cls != MeshFaces::CLASS_NONE && cls != MeshFaces::CLASS_FLOOR) || scope > SCOPE_MODEL)
                return fail(error, "bad-class", "entry " + std::to_string(j) + ": class " + std::to_string(cls) +
                                                    ", scope " + std::to_string(scope));
            table.face.push_back(face);
            table.mark.push_back(static_cast<std::uint16_t>(data[at + 4] | (data[at + 5] << 8)));
            table.cls.push_back(cls);
            table.scope.push_back(scope);
        }
        return true;
    }

    bool marksMatch(MarkTable const& table, FaceFile const& faces, std::string& error)
    {
        if (table.faces != faces.Faces())
            return fail(error, "stale", "the marks table holds " + std::to_string(table.faces) +
                                            " faces, the face file " + std::to_string(faces.Faces()));
        if (table.hash != faceHash(faces))
            return fail(error, "stale", "the face file's classes, rules or corners are not those the marks table "
                                        "was made from");
        return true;
    }

    bool runStage(std::string const& set, int map, std::vector<std::pair<int, int>> const& tiles, Params const& params,
                  double (*peakMegabytes)())
    {
        using Clock = std::chrono::steady_clock;
        auto since = [](Clock::time_point from) { return std::chrono::duration<double>(Clock::now() - from).count(); };
        // the face files read so far, each with its marks table where the set holds one (<set>/marks/, written by
        // the hub's face-marks.js export): a tile is read once for itself and its neighbours
        struct Loaded
        {
            std::shared_ptr<FaceFile> faces;
            std::shared_ptr<MarkTable> marks;
        };
        std::map<std::pair<int, int>, Loaded> cache;
        auto bytesOf = [](std::string const& path, std::vector<char>& bytes)
        {
            std::ifstream in(path, std::ios::binary);
            if (!in)
                return false;
            bytes.assign((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
            return true;
        };
        auto load = [&](int xx, int yy, std::string& error) -> Loaded
        {
            auto const it = cache.find({ xx, yy });
            if (it != cache.end())
                return it->second;
            Loaded loaded;
            std::string const path = set + "/faces/" + MeshFaces::fileName(map, xx, yy);
            std::vector<char> bytes;
            if (!bytesOf(path, bytes))
            {
                cache[{ xx, yy }] = loaded;
                return loaded;
            }
            auto file = std::make_shared<FaceFile>();
            if (!MeshFaces::parse(reinterpret_cast<std::uint8_t const*>(bytes.data()), bytes.size(), *file, error))
            {
                error = path + ": " + error;
                return loaded;
            }
            if (file->map != map || file->tileX != xx || file->tileY != yy)
            {
                error = path + ": the file names another tile";
                return loaded;
            }
            // a table that is refused or was made from another face file refuses the tile: the marks say which
            // placed models are buildings
            std::string const marksPath = set + "/marks/" + fileName(map, xx, yy).substr(0, 7) + ".mmark";
            if (bytesOf(marksPath, bytes))
            {
                auto table = std::make_shared<MarkTable>();
                if (!parseMarks(reinterpret_cast<std::uint8_t const*>(bytes.data()), bytes.size(), *table, error) ||
                    !marksMatch(*table, *file, error))
                {
                    error = marksPath + ": " + error;
                    return loaded;
                }
                loaded.marks = table;
            }
            loaded.faces = file;
            cache[{ xx, yy }] = loaded;
            return loaded;
        };
        // MMAP_CLASSES_TRACE=<file>: one line per face Step judged is appended to it (StepTrace: tile, face,
        // verdict, why, applies, rim, along, lowerZ, upperZ, top, bottom, end, endWide, over)
        std::string const tracePath = environment("MMAP_CLASSES_TRACE");

        // the report's sums over the tiles
        struct Taken
        {
            std::set<std::uint32_t> copies; // the placements with a face rule 6 takes
            std::set<std::string> tiles;
            std::uint64_t faces = 0;
            double area = 0.0;
        };
        struct Risk
        {
            std::string tile;
            ObjectSteps steps;
        };
        struct Sums
        {
            std::uint64_t faces = 0;
            std::uint64_t ruleFaces[8] = {};
            double ruleArea[8] = {};
            std::uint64_t lost[3] = {}; // floor by slope that rule 6 takes, by origin
            double lostArea[3] = {};
            std::uint64_t markedBack = 0; // of them, faces a floor mark sets floor again
            std::uint64_t patches[8] = {};
            std::uint64_t joins[3] = {};  // kept, kept by the rim only, refused
            std::uint64_t steps[5] = {};  // risers, judged, unjudged, judged round the tile, floor faces by the rim
            std::uint64_t objects[3] = {}; // faces judged for the listing, rows, rows that would be steps
            std::uint64_t marks[3] = {};  // tiles with a table, marked faces, placements marked floor
            std::uint64_t bytes = 0;
        };
        std::map<std::pair<int, std::string>, Taken> taken; // by origin and model ("terrain" for the terrain)
        std::map<std::pair<std::string, std::uint32_t>, Risk> risks; // by model and placement
        Sums sum;
        std::vector<std::string> done;
        std::size_t refused = 0;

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
            Loaded const own = load(xx, yy, error);
            if (!own.faces)
            {
                printf("classes %s: REFUSED %s\n", name.c_str(), error.empty() ? "no face file" : error.c_str());
                ok = false;
                ++refused;
                continue;
            }
            Input in;
            in.own = own.faces.get();
            in.marks = own.marks.get();
            in.params = params;
            in.trace = !tracePath.empty();
            std::vector<Loaded> around;
            for (int dx = -1; dx <= 1 && error.empty(); ++dx)
                for (int dy = -1; dy <= 1 && error.empty(); ++dy)
                {
                    if (!dx && !dy)
                        continue;
                    Loaded const l = load(xx + dx, yy + dy, error);
                    if (l.faces)
                    {
                        around.push_back(l);
                        in.around.push_back(l.faces.get());
                        in.aroundMarks.push_back(l.marks.get());
                    }
                }
            if (!error.empty())
            {
                printf("classes %s: REFUSED %s\n", name.c_str(), error.c_str());
                ok = false;
                ++refused;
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
                ++refused;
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
                ++refused;
                continue;
            }
            double const writeSeconds = since(mark);

            // the report's sums
            {
                FaceFile const& file = *own.faces;
                done.push_back(name);
                sum.faces += classes.Faces();
                sum.bytes += bytes.size();
                for (int r = 0; r < 8; ++r)
                {
                    sum.ruleFaces[r] += stats.ruleFaces[r];
                    sum.ruleArea[r] += stats.ruleArea[r];
                }
                std::uint64_t const patches[8] = { stats.patchesOwn, stats.patchesReal, stats.patchesHeld,
                                                   stats.patchesRim, stats.patchesNone, stats.objectsHeld,
                                                   stats.objectsRim, stats.objectsNone };
                for (int k = 0; k < 8; ++k)
                    sum.patches[k] += patches[k];
                sum.joins[0] += stats.joinsKept;
                sum.joins[1] += stats.joinsRim;
                sum.joins[2] += stats.joinsRefused;
                sum.steps[0] += stats.stepPair;
                sum.steps[1] += stats.candidates;
                sum.steps[2] += stats.stepUnjudged;
                sum.steps[3] += stats.stepAround;
                sum.steps[4] += stats.rimFaces;
                sum.objects[0] += stats.objectJudged;
                sum.objects[1] += stats.objectRows;
                sum.objects[2] += stats.objectRowsWould;
                sum.marks[0] += own.marks ? 1 : 0;
                sum.marks[1] += stats.markedFaces;
                sum.marks[2] += stats.markedFloor;
                for (std::size_t i = 0; i < classes.Faces(); ++i)
                {
                    if (classes.rule[i] != RULE_NO_WAY_UP)
                        continue;
                    int const o = std::min<int>(file.origin[i], MeshFaces::ORIGIN_M2);
                    double const area = planArea(file, i);
                    sum.lost[o] += 1;
                    sum.lostArea[o] += area;
                    sum.markedBack += classes.cls[i] == MeshFaces::CLASS_FLOOR ? 1 : 0;
                    bool const model = o != MeshFaces::ORIGIN_TERRAIN && file.owner[i] < file.models.size();
                    Taken& t = taken[{ o, model ? file.models[file.owner[i]].name : std::string("terrain") }];
                    t.copies.insert(model ? file.models[file.owner[i]].id : file.owner[i]);
                    t.tiles.insert(name);
                    t.faces += 1;
                    t.area += area;
                }
                // a placement in several tiles: the tile that found the most rows for it speaks
                for (ObjectSteps const& o : stats.objectSteps)
                {
                    auto const [it, fresh] = risks.emplace(std::make_pair(o.name, o.id), Risk { name, o });
                    if (!fresh && o.rows > it->second.steps.rows)
                        it->second = Risk { name, o };
                }
            }

            auto count = [](std::uint64_t v) { return static_cast<unsigned long long>(v); };
            printf("classes %s: %zu faces, %zu files round it; no way up: %llu faces (%.1f sq yd); patches: %llu "
                   "(%llu real, %llu held, %llu of them by the rim, %llu none; objects' %llu held, %llu by the rim, "
                   "%llu none); joins: %llu kept (%llu by the rim), %llu refused, at %llu risers of %llu judged "
                   "(%llu unjudged, %llu judged round the tile); hillside: steep terrain by floor edges "
                   "%llu/%llu/%llu/%llu, %llu freed (%.1f sq yd; whole slope: %llu within the step, %llu over, %llu "
                   "cut), %llu unjudged, %llu off the lattice; %llu without area; %llu marked faces, %llu placements "
                   "marked floor; %zu bytes; %.2f s (read %.2f, rules %.2f, write %.2f), peak %.0f MB; step detail: "
                   "%llu standing in the ground, %llu walls' feet, %llu of the unjudged risers by what is loaded, "
                   "between floors by lean to 100/110/120/135 deg %llu/%llu/%llu/%llu (%.1f/%.1f/%.1f/%.1f sq yd), "
                   "%llu floor faces held by the rim; the report's listing: %llu faces judged, %llu rows that touch "
                   "an object, %llu of them steps were it a building's, %zu placements (%.2f s of the rules')\n",
                   name.c_str(), classes.Faces(), in.around.size(), count(stats.ruleFaces[RULE_NO_WAY_UP]),
                   stats.ruleArea[RULE_NO_WAY_UP], count(stats.patchesOwn), count(stats.patchesReal),
                   count(stats.patchesHeld), count(stats.patchesRim), count(stats.patchesNone),
                   count(stats.objectsHeld), count(stats.objectsRim), count(stats.objectsNone),
                   count(stats.joinsKept), count(stats.joinsRim), count(stats.joinsRefused), count(stats.stepPair),
                   count(stats.candidates), count(stats.stepUnjudged), count(stats.stepAround),
                   count(stats.steepTerrain[0]), count(stats.steepTerrain[1]), count(stats.steepTerrain[2]),
                   count(stats.steepTerrain[3]), count(stats.hillside), stats.ruleArea[RULE_HILLSIDE],
                   count(stats.slopeFaces[0]), count(stats.slopeFaces[1]), count(stats.slopeFaces[2]),
                   count(stats.hillsideUnjudged), count(stats.offLattice), count(stats.degenerate),
                   count(stats.markedFaces), count(stats.markedFloor), bytes.size(), since(start), loadSeconds,
                   ruleSeconds, writeSeconds, peakMegabytes ? peakMegabytes() : 0.0, count(stats.stepSunk),
                   count(stats.stepFeet), count(stats.stepRim), count(stats.leanSteps[0]), count(stats.leanSteps[1]),
                   count(stats.leanSteps[2]), count(stats.leanSteps[3]), stats.leanArea[0], stats.leanArea[1],
                   stats.leanArea[2], stats.leanArea[3], count(stats.rimFaces), count(stats.objectJudged),
                   count(stats.objectRows), count(stats.objectRowsWould), stats.objectSteps.size(),
                   stats.listSeconds);
            fflush(stdout);
        }

        // <set>/classes-report.txt: what the run did, without a time or a size of memory in it (two runs give
        // the same bytes)
        {
            std::string text;
            char line[1024];
            // a line with numbers in it (a text without any is appended as it is)
            auto add = [&](char const* format, auto... args)
            {
                std::snprintf(line, sizeof(line), format, args...);
                text += line;
            };
            auto u = [](std::uint64_t v) { return static_cast<unsigned long long>(v); };
            std::sort(done.begin(), done.end());
            add("classes report: the stage classes after PA.31 (.mclass version %u)\n", VERSION);
            add("map %03d: %zu tiles written, %zu refused:", map, done.size(), refused);
            for (std::string const& t : done)
                add(" %s", t.c_str());
            add("\nparams: step %g yd, reach %g, touch %g, guard %g, gap %g; a real floor is %g sq yd in plan view "
                "with a place %g yd wide\n",
                double(params.step), double(params.reach), double(params.touch), double(params.guard),
                double(params.gap), double(params.realArea), double(params.realWidth));
            add("marks: %llu tiles with a table, %llu marked faces, %llu placements marked floor (buildings; one "
                "counts in every tile that loads it)\n",
                u(sum.marks[0]), u(sum.marks[1]), u(sum.marks[2]));

            text += "\n== counts, summed over the tiles\n";
            add("faces: %llu\n", u(sum.faces));
            add("rule 0 unchanged: %llu faces, %.1f sq yd in plan view\n", u(sum.ruleFaces[RULE_UNCHANGED]),
                sum.ruleArea[RULE_UNCHANGED]);
            add("rule 6 no way up: %llu faces, %.1f sq yd (a floor mark sets %llu of them floor again)\n",
                u(sum.ruleFaces[RULE_NO_WAY_UP]), sum.ruleArea[RULE_NO_WAY_UP], u(sum.markedBack));
            add("rule 7 hillside: %llu faces, %.1f sq yd\n", u(sum.ruleFaces[RULE_HILLSIDE]),
                sum.ruleArea[RULE_HILLSIDE]);
            for (int o = 0; o < 3; ++o)
                add("no way up, %s: %llu faces, %.1f sq yd\n", ORIGINS[o], u(sum.lost[o]), sum.lostArea[o]);
            add("patches with a face in a tile's file (one that crosses a tile's edge counts in each): %llu; real "
                "floors %llu; held %llu, of them by the rim only %llu; none %llu\n",
                u(sum.patches[0]), u(sum.patches[1]), u(sum.patches[2]), u(sum.patches[3]), u(sum.patches[4]));
            add("objects' patches: held %llu, of them by the rim only %llu; none %llu\n", u(sum.patches[5]),
                u(sum.patches[6]), u(sum.patches[7]));
            add("joins: %llu kept (%llu of them by a patch only the rim holds); %llu rows refused, the upper patch "
                "is not held\n",
                u(sum.joins[0]), u(sum.joins[1]), u(sum.joins[2]));
            add("rows that touch an object (never judged by the rules; found for this report at the objects of "
                "each tile, %llu faces judged): %llu, of them %llu would be steps were the object a building's\n",
                u(sum.objects[0]), u(sum.objects[1]), u(sum.objects[2]));
            text += "the second clause (a face without two floors) is gone: nothing to count\n";
            add("risers: %llu with a row, of %llu faces judged; %llu within the guard of a tile not loaded "
                "(unjudged); %llu judged round the tiles; %llu floor faces held by the rim only\n",
                u(sum.steps[0]), u(sum.steps[1]), u(sum.steps[2]), u(sum.steps[3]), u(sum.steps[4]));
            add("files: %llu bytes in %zu files, 52 bytes a join\n", u(sum.bytes), done.size());

            // what rule 6 takes
            {
                using Entry = std::pair<std::pair<int, std::string> const, Taken>;
                std::vector<Entry const*> order;
                for (Entry const& e : taken)
                    order.push_back(&e);
                std::sort(order.begin(), order.end(), [](Entry const* a, Entry const* b)
                {
                    return a->second.area != b->second.area ? a->second.area > b->second.area : a->first < b->first;
                });
                std::size_t const shown = std::min<std::size_t>(order.size(), 60);
                add("\n== what rule 6 takes, by model: largest area first, the top %zu of %zu (copies: the "
                    "placements with a face it takes; the terrain: its tiles' squares)\n",
                    shown, order.size());
                add("%-8s %7s %6s %9s %11s  %s\n", "origin", "copies", "tiles", "faces", "sq yd", "model");
                for (std::size_t k = 0; k < shown; ++k)
                    add("%-8s %7zu %6zu %9llu %11.1f  %s\n", ORIGINS[order[k]->first.first],
                        order[k]->second.copies.size(), order[k]->second.tiles.size(), u(order[k]->second.faces),
                        order[k]->second.area, order[k]->first.second.c_str());
            }

            // the known risk
            {
                std::vector<Risk const*> joining, reaching;
                std::size_t small = 0;
                for (auto const& [key, risk] : risks)
                {
                    if (risk.steps.joined >= 2)
                        joining.push_back(&risk);
                    else if (risk.steps.carried >= double(params.realArea))
                        reaching.push_back(&risk);
                    else
                        ++small;
                }
                auto larger = [](Risk const* a, Risk const* b)
                {
                    ObjectSteps const& x = a->steps;
                    ObjectSteps const& y = b->steps;
                    if (x.carried != y.carried)
                        return x.carried > y.carried;
                    if (x.rows != y.rows)
                        return x.rows > y.rows;
                    return std::tie(x.name, x.id) < std::tie(y.name, y.id);
                };
                std::sort(joining.begin(), joining.end(), larger);
                std::sort(reaching.begin(), reaching.end(), larger);
                auto rowsOf = [&](std::vector<Risk const*> const& list, std::size_t shown)
                {
                    add("%7s %6s %6s %10s %10s %10s  %-7s  %s\n", "risers", "rows", "floors", "held 1", "held 2",
                        "own none", "tile", "model, placement, origin x y z");
                    for (std::size_t k = 0; k < shown; ++k)
                    {
                        ObjectSteps const& o = list[k]->steps;
                        add("%7u %6u %6u %10.1f %10.1f %10.1f  %-7s  %s %u at %.1f %.1f %.1f\n", o.risers, o.rows,
                            o.joined, o.heldArea[0], o.heldArea[1], o.carried, list[k]->tile.c_str(), o.name.c_str(),
                            o.id, double(o.place[0]), double(o.place[1]), double(o.place[2]));
                    }
                };
                add("\n== the known risk of PA.31: placed objects whose refused steps would be steps were the "
                    "object a building's (%zu placements)\n",
                    risks.size());
                text += "risers and rows: the faces and the rows of the pairing that touch the object and whose "
                        "upper patch would be held; floors: the held floors those rows hang together with (floors "
                        "one of which runs onto the other count once); held 1, held 2: the two largest of them, sq "
                        "yd of what the tile loads; own none: sq yd of the object's own floor that is none and "
                        "that the rows lead to\n";
                std::size_t const first = std::min<std::size_t>(joining.size(), 400);
                add("\n-- whose refused steps would join two held floors: %zu placements, the first %zu (stairs and "
                    "gangplanks that are objects; the user's mark carries them)\n",
                    joining.size(), first);
                rowsOf(joining, first);
                std::size_t const second = std::min<std::size_t>(reaching.size(), 60);
                add("\n-- with %g sq yd or more of floor that only their own refused steps reach from one held "
                    "floor: %zu placements, the first %zu (a deck, a table)\n",
                    double(params.realArea), reaching.size(), second);
                rowsOf(reaching, second);
                add("\n-- with less such floor, at one held floor: %zu placements, not listed\n", small);
            }

            std::string const path = set + "/classes-report.txt";
            std::ofstream out(path, std::ios::binary | std::ios::trunc);
            out.write(text.data(), static_cast<std::streamsize>(text.size()));
            out.close();
            if (!out)
            {
                printf("classes: FAILED writing %s\n", path.c_str());
                ok = false;
            }
            else
                printf("classes: report %s (%zu bytes)\n", path.c_str(), text.size());
        }
        return ok;
    }
}
