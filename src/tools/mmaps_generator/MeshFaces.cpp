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

#include "MeshFaces.h"
#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <unordered_map>
#include <utility>

namespace MMAP::MeshFaces
{
    namespace
    {
        constexpr std::uint32_t MAGIC = 0x4543464du; // 'MFCE'
        constexpr std::uint32_t END = 0x444e454du;   // 'MEND'
        constexpr std::uint32_t VERSION = 1;
        constexpr double GRID = 1600.0 / 3.0;        // yd, a map tile's side
        constexpr std::size_t COUNTS = 5;            // nPoints, nFaces, nModels, nGroups, nNameBytes
        char const* const FRAME = "world yards: x north, y west, z up; float32";
        char const* const WINDING = "counter-clockwise seen from above for a face that looks up";
        char const* const KINDS[3] = { "walkable", "blocked", "plain" };

        std::string quoted(std::string const& text)
        {
            std::string out = "\"";
            for (char c : text)
            {
                if (c == '"' || c == '\\')
                    out += '\\';
                if (static_cast<unsigned char>(c) < 0x20)
                    out += ' ';
                else
                    out += c;
            }
            return out + "\"";
        }

        std::string prefix(int map, int tileX, int tileY)
        {
            return "{\"format\":\"mesh-faces\",\"version\":" + std::to_string(VERSION) + ",\"frame\":" +
                   quoted(FRAME) + ",\"winding\":" + quoted(WINDING) + ",\"map\":" + std::to_string(map) +
                   ",\"tile\":[" + std::to_string(tileX) + "," + std::to_string(tileY) + "]";
        }

        std::uint8_t classOfArea(unsigned char area)
        {
            return area == MeshRules::AREA_GROUND ? CLASS_FLOOR
                   : area == MeshRules::AREA_STEEP ? CLASS_STEEP
                                                   : CLASS_NONE;
        }

        // the centroid as MeshRules::walkableTriangles takes it, in world x, y, z
        void centroid(float const* verts, int const* tri, float& x, float& y, float& z)
        {
            float c[3] = { 0.0f, 0.0f, 0.0f };
            for (int k = 0; k < 3; ++k)
                rcVadd(c, c, &verts[tri[k] * 3]);
            x = c[2] / 3.0f;
            y = c[0] / 3.0f;
            z = c[1] / 3.0f;
        }

        // the last plain or blocked area holding the centroid (MeshRules::cellArea's order), applied to one face
        void cellRules(std::vector<MeshRules::MarkedBox const*> const& marked, float const* verts, int const* tris,
                       int triCount, std::uint8_t* cls, std::uint8_t* rule, std::uint16_t* mark, bool liquid)
        {
            std::vector<std::size_t> cellAreas;
            for (std::size_t k = 0; k < marked.size(); ++k)
                if (marked[k]->kind != MeshRules::MarkedKind::Walkable)
                    cellAreas.push_back(k);
            if (cellAreas.empty())
                return;
            for (int t = 0; t < triCount; ++t)
            {
                float x, y, z;
                centroid(verts, &tris[t * 3], x, y, z);
                for (auto it = cellAreas.rbegin(); it != cellAreas.rend(); ++it)
                {
                    MeshRules::MarkedBox const& box = *marked[*it];
                    if (!box.Contains(x, y, z))
                        continue;
                    if (box.kind == MeshRules::MarkedKind::Blocked)
                    {
                        cls[t] = CLASS_NONE;
                        rule[t] = RULE_BLOCKED;
                        mark[t] = static_cast<std::uint16_t>(*it);
                    }
                    else if (!liquid && cls[t] == CLASS_STEEP)
                    {
                        cls[t] = CLASS_FLOOR;
                        rule[t] = RULE_PLAIN;
                        mark[t] = static_cast<std::uint16_t>(*it);
                    }
                    break;
                }
            }
        }

        std::vector<MeshRules::MarkedBox const*> walkableOf(std::vector<MeshRules::MarkedBox const*> const& marked)
        {
            std::vector<MeshRules::MarkedBox const*> walkable;
            for (MeshRules::MarkedBox const* box : marked)
                if (box->kind == MeshRules::MarkedKind::Walkable)
                    walkable.push_back(box);
            return walkable;
        }

        // a point's key: its three floats' bits, -0 as 0
        struct PointKey
        {
            std::uint32_t v[3];

            bool operator==(PointKey const& o) const { return v[0] == o.v[0] && v[1] == o.v[1] && v[2] == o.v[2]; }
        };

        struct PointHash
        {
            std::size_t operator()(PointKey const& k) const
            {
                std::uint64_t h = 1469598103934665603ull;
                for (std::uint32_t x : k.v)
                    h = (h ^ x) * 1099511628211ull;
                return static_cast<std::size_t>(h ^ (h >> 29));
            }
        };

        PointKey keyOf(float x, float y, float z)
        {
            PointKey k;
            float const v[3] = { x == 0.0f ? 0.0f : x, y == 0.0f ? 0.0f : y, z == 0.0f ? 0.0f : z };
            std::memcpy(k.v, v, sizeof(k.v));
            return k;
        }

        std::size_t align4(std::size_t n) { return (n + 3) & ~std::size_t(3); }

        void put32(std::vector<std::uint8_t>& bytes, std::uint32_t v)
        {
            for (int k = 0; k < 4; ++k)
                bytes.push_back(static_cast<std::uint8_t>(v >> (8 * k)));
        }

        void putF(std::vector<std::uint8_t>& bytes, float f)
        {
            std::uint32_t v;
            std::memcpy(&v, &f, 4);
            put32(bytes, v);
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

        bool liquidSurface(std::uint8_t s)
        {
            return s == MeshRules::AREA_WATER || s == MeshRules::AREA_MAGMA || s == MeshRules::AREA_SLIME;
        }

        // what the reader refuses in the tables (the header and the counts are checked where they are read)
        bool validate(FaceFile const& f, std::string& error)
        {
            std::size_t const n = f.points.size() / 3;
            std::size_t const faces = f.origin.size();
            if (f.points.size() % 3 || f.tris.size() != 3 * faces || f.surface.size() != faces ||
                f.cls.size() != faces || f.rule.size() != faces || f.flags.size() != faces || f.mark.size() != faces ||
                f.owner.size() != faces || f.group.size() != faces || f.index.size() != faces ||
                f.neighbour.size() != 3 * faces)
                return fail(error, "bad-index", "the tables do not hold one row per face");
            if (n > 0xfffffff0u || faces > 0xfffffff0u)
                return fail(error, "bad-index", "too many points or faces for the file");
            for (float v : f.points)
                if (!std::isfinite(v))
                    return fail(error, "bad-point", "a point is not finite");
            for (std::uint32_t i : f.tris)
                if (i >= n)
                    return fail(error, "bad-index", "a face names point " + std::to_string(i) + " of " +
                                                        std::to_string(n));
            for (std::size_t k = 0; k < f.models.size(); ++k)
                if (f.models[k].groupWmo.size() != f.models[k].groupMogp.size())
                    return fail(error, "bad-index", "model " + std::to_string(k) + "'s group tables differ in length");
            for (std::size_t i = 0; i < faces; ++i)
            {
                std::uint8_t const o = f.origin[i];
                std::uint8_t const s = f.surface[i];
                std::uint8_t const c = f.cls[i];
                std::uint8_t const r = f.rule[i];
                std::string const at = "face " + std::to_string(i);
                if (o > ORIGIN_M2 || (s && !liquidSurface(s)) || c > CLASS_LIQUID || r > RULE_LIQUID ||
                    (f.flags[i] & ~FLAG_UNDER_LIQUID))
                    return fail(error, "bad-class", at + ": an origin, surface, class, rule or flag out of range");
                bool const ok = (c == CLASS_LIQUID) == (r == RULE_LIQUID) && (c != CLASS_LIQUID || s) &&
                                (s == 0 || c == CLASS_LIQUID || r == RULE_BLOCKED) &&
                                (r != RULE_WALKABLE || c == CLASS_FLOOR) && (r != RULE_PLAIN || c == CLASS_FLOOR) &&
                                (r != RULE_BLOCKED || c == CLASS_NONE) &&
                                ((r == RULE_SLOPE || r == RULE_LIQUID) == (f.mark[i] == NO_MARK)) &&
                                (!(f.flags[i] & FLAG_UNDER_LIQUID) || (o == ORIGIN_TERRAIN && s == 0));
                if (!ok)
                    return fail(error, "bad-class", at + ": its class, rule, mark, surface and flags disagree");
                if (o == ORIGIN_TERRAIN)
                {
                    if (f.group[i] > 255 || f.index[i] >= (s ? 32768u : 65536u))
                        return fail(error, "bad-index", at + ": a terrain chunk or square out of range");
                }
                else if (f.owner[i] >= f.models.size() || f.group[i] >= f.models[f.owner[i]].groupWmo.size())
                    return fail(error, "bad-index", at + ": its model or group is not in the model table");
                for (int e = 0; e < 3; ++e)
                {
                    std::uint32_t const to = f.neighbour[i * 3 + std::size_t(e)];
                    if (to < EDGE_SHARED && (to >= faces || to == i))
                        return fail(error, "bad-index", at + ": a neighbour out of range");
                }
            }
            return true;
        }
    }

    void classifySolid(float const* verts, int vertCount, int const* tris, int triCount,
                       std::vector<MeshRules::MarkedBox const*> const& marked, Params const& params, std::uint8_t* cls,
                       std::uint8_t* rule, std::uint16_t* mark)
    {
        std::vector<unsigned char> const areas = todaysAreas(verts, vertCount, tris, triCount, {}, params);
        for (int t = 0; t < triCount; ++t)
        {
            cls[t] = classOfArea(areas[std::size_t(t)]);
            rule[t] = RULE_SLOPE;
            mark[t] = NO_MARK;
        }
        std::vector<MeshRules::MarkedBox const*> const walkable = walkableOf(marked);
        for (int t : MeshRules::walkableTriangles(walkable, verts, tris, triCount))
        {
            float x, y, z;
            centroid(verts, &tris[t * 3], x, y, z);
            cls[t] = CLASS_FLOOR;
            rule[t] = RULE_WALKABLE;
            for (std::size_t k = 0; k < marked.size(); ++k)
                if (marked[k]->kind == MeshRules::MarkedKind::Walkable && marked[k]->Contains(x, y, z))
                {
                    mark[t] = static_cast<std::uint16_t>(k);
                    break;
                }
        }
        cellRules(marked, verts, tris, triCount, cls, rule, mark, false);
    }

    void classifyLiquid(float const* verts, int const* tris, int triCount,
                        std::vector<MeshRules::MarkedBox const*> const& marked, std::uint8_t* cls, std::uint8_t* rule,
                        std::uint16_t* mark)
    {
        for (int t = 0; t < triCount; ++t)
        {
            cls[t] = CLASS_LIQUID;
            rule[t] = RULE_LIQUID;
            mark[t] = NO_MARK;
        }
        cellRules(marked, verts, tris, triCount, cls, rule, mark, true);
    }

    std::vector<unsigned char> todaysAreas(float const* verts, int vertCount, int const* tris, int triCount,
                                           std::vector<MeshRules::MarkedBox const*> const& marked,
                                           Params const& params)
    {
        std::vector<unsigned char> areas(static_cast<std::size_t>(triCount), MeshRules::AREA_GROUND);
        if (triCount <= 0)
            return areas;
        rcContext ctx(false);
        rcClearUnwalkableTriangles(&ctx, params.noneAngle, verts, vertCount, tris, triCount, areas.data());
        MeshRules::modAlmostUnwalkableTriangles(params.steepAngle, verts, tris, triCount, areas.data());
        for (int t : MeshRules::walkableTriangles(walkableOf(marked), verts, tris, triCount))
            areas[static_cast<std::size_t>(t)] = MeshRules::AREA_GROUND;
        return areas;
    }

    std::uint64_t differences(std::vector<unsigned char> const& areas, std::uint8_t const* cls, std::uint8_t const* rule,
                              int triCount)
    {
        std::uint64_t count = 0;
        for (int t = 0; t < triCount; ++t)
        {
            unsigned char const area = areas[static_cast<std::size_t>(t)];
            bool const same = rule[t] == RULE_SLOPE || rule[t] == RULE_WALKABLE ? cls[t] == classOfArea(area)
                              : rule[t] == RULE_PLAIN ? area == MeshRules::AREA_STEEP && cls[t] == CLASS_FLOOR
                              : rule[t] == RULE_BLOCKED ? cls[t] == CLASS_NONE
                                                        : false;
            count += same ? 0 : 1;
        }
        return count;
    }

    void buildTile(TileInput const& in, FaceFile& out, TileStats& stats)
    {
        out = FaceFile();
        stats = TileStats();
        out.map = in.map;
        out.tileX = in.tileX;
        out.tileY = in.tileY;

        // the window's faces: solid, hidden, liquid, each list classified as a whole
        struct List
        {
            float const* verts;
            int const* tris;
            int count;
            Source const* source;
            std::uint8_t flags;
        };
        List const lists[3] = { { in.solidVerts, in.solidTris, in.solidTriCount, in.solidSource, 0 },
                                { in.hiddenVerts, in.hiddenTris, in.hiddenTriCount, in.hiddenSource,
                                  FLAG_UNDER_LIQUID },
                                { in.liquidVerts, in.liquidTris, in.liquidTriCount, in.liquidSource, 0 } };
        std::size_t const total = std::size_t(in.solidTriCount) + std::size_t(in.hiddenTriCount) +
                                  std::size_t(in.liquidTriCount);
        std::vector<std::uint8_t> cls(total), rule(total);
        std::vector<std::uint16_t> mark(total);
        std::size_t const hiddenAt = std::size_t(in.solidTriCount);
        std::size_t const liquidAt = hiddenAt + std::size_t(in.hiddenTriCount);
        if (in.solidTriCount)
        {
            classifySolid(in.solidVerts, in.solidVertCount, in.solidTris, in.solidTriCount, in.marked, in.params,
                          cls.data(), rule.data(), mark.data());
            stats.differences = differences(todaysAreas(in.solidVerts, in.solidVertCount, in.solidTris,
                                                        in.solidTriCount, in.marked, in.params),
                                            cls.data(), rule.data(), in.solidTriCount);
        }
        if (in.hiddenTriCount)
            classifySolid(in.hiddenVerts, in.hiddenVertCount, in.hiddenTris, in.hiddenTriCount, in.marked, in.params,
                          &cls[hiddenAt], &rule[hiddenAt], &mark[hiddenAt]);
        if (in.liquidTriCount)
            classifyLiquid(in.liquidVerts, in.liquidTris, in.liquidTriCount, in.marked, &cls[liquidAt],
                           &rule[liquidAt], &mark[liquidAt]);

        // the corners welded by exact position (world x, y, z), the faces whose centroid lies in the tile
        std::vector<float> world;
        std::vector<std::uint32_t> corner(3 * total);
        std::vector<char> kept(total, 0);
        std::unordered_map<PointKey, std::uint32_t, PointHash> weld;
        weld.reserve(total * 2);
        std::size_t w = 0;
        for (List const& list : lists)
            for (int t = 0; t < list.count; ++t, ++w)
            {
                double c[2] = { 0.0, 0.0 };
                for (int k = 0; k < 3; ++k)
                {
                    float const* v = &list.verts[list.tris[t * 3 + k] * 3];
                    auto const [it, made] = weld.emplace(keyOf(v[2], v[0], v[1]),
                                                         static_cast<std::uint32_t>(world.size() / 3));
                    if (made)
                        world.insert(world.end(), { v[2], v[0], v[1] });
                    corner[w * 3 + std::size_t(k)] = it->second;
                    c[0] += v[2];
                    c[1] += v[0];
                }
                kept[w] = int(std::floor(32.0 - c[0] / 3.0 / GRID)) == in.tileX &&
                          int(std::floor(32.0 - c[1] / 3.0 / GRID)) == in.tileY;
            }

        // the joints: each point joins the first earlier point within EDGE_WELD of it along every axis (a grid of
        // 2 * EDGE_WELD cells, the neighbouring cells searched only where the point lies within EDGE_WELD of a side)
        std::size_t const points = world.size() / 3;
        std::vector<std::uint32_t> joint(points);
        {
            double const cell = 2.0 * double(EDGE_WELD);
            std::unordered_map<PointKey, std::vector<std::uint32_t>, PointHash> grid;
            grid.reserve(points);
            for (std::size_t p = 0; p < points; ++p)
            {
                float const* v = &world[p * 3];
                std::int64_t c[3];
                int lo[3], hi[3];
                for (int a = 0; a < 3; ++a)
                {
                    double const q = double(v[a]) / cell;
                    c[a] = std::int64_t(std::floor(q));
                    double const in = (q - double(c[a])) * cell;
                    lo[a] = in < double(EDGE_WELD) ? -1 : 0;
                    hi[a] = cell - in < double(EDGE_WELD) ? 1 : 0;
                }
                auto keyAt = [&](int dx, int dy, int dz)
                {
                    PointKey k;
                    k.v[0] = std::uint32_t(c[0] + dx);
                    k.v[1] = std::uint32_t(c[1] + dy);
                    k.v[2] = std::uint32_t(c[2] + dz);
                    return k;
                };
                std::uint32_t found = std::uint32_t(p);
                for (int dx = lo[0]; dx <= hi[0] && found == p; ++dx)
                    for (int dy = lo[1]; dy <= hi[1] && found == p; ++dy)
                        for (int dz = lo[2]; dz <= hi[2] && found == p; ++dz)
                        {
                            auto const it = grid.find(keyAt(dx, dy, dz));
                            if (it == grid.end())
                                continue;
                            for (std::uint32_t r : it->second)
                            {
                                float const* w2 = &world[std::size_t(r) * 3];
                                if (std::fabs(v[0] - w2[0]) <= EDGE_WELD && std::fabs(v[1] - w2[1]) <= EDGE_WELD &&
                                    std::fabs(v[2] - w2[2]) <= EDGE_WELD)
                                {
                                    found = r;
                                    break;
                                }
                            }
                        }
                if (found == p)
                    grid[keyAt(0, 0, 0)].push_back(found);
                joint[p] = found;
            }
        }

        // neighbours: faces of one layer (solid and hidden; liquid) joined where they share both joints of an edge
        std::vector<std::uint32_t> across(3 * total, EDGE_OPEN);
        std::vector<std::pair<std::uint64_t, std::uint32_t>> edges;
        auto join = [&](std::size_t from, std::size_t to)
        {
            edges.clear();
            for (std::size_t f = from; f < to; ++f)
                for (int e = 0; e < 3; ++e)
                {
                    std::uint32_t const a = joint[corner[f * 3 + std::size_t(e)]];
                    std::uint32_t const b = joint[corner[f * 3 + std::size_t((e + 1) % 3)]];
                    if (a != b)
                        edges.push_back({ (std::uint64_t(std::min(a, b)) << 32) | std::max(a, b),
                                          static_cast<std::uint32_t>(f * 3 + std::size_t(e)) });
                }
            std::sort(edges.begin(), edges.end());
            for (std::size_t i = 0; i < edges.size();)
            {
                std::size_t j = i;
                while (j < edges.size() && edges[j].first == edges[i].first)
                    ++j;
                // a face welded flat can hold one joint pair on two of its own edges: it is no neighbour of itself
                if (j - i == 2 && edges[i].second / 3 != edges[i + 1].second / 3)
                {
                    across[edges[i].second] = edges[i + 1].second / 3;
                    across[edges[i + 1].second] = edges[i].second / 3;
                }
                else if (j - i > 2)
                {
                    bool any = false;
                    for (std::size_t k = i; k < j; ++k)
                    {
                        across[edges[k].second] = EDGE_SHARED;
                        any = any || kept[edges[k].second / 3];
                    }
                    stats.sharedEdges += any ? 1 : 0;
                }
                i = j;
            }
        };
        join(0, liquidAt);
        join(liquidAt, total);

        // the file: the kept faces in the window's order, their points and models renumbered by first use
        std::vector<std::uint32_t> faceAt(total, EDGE_OPEN);
        std::vector<std::uint32_t> pointAt(world.size() / 3, EDGE_OPEN);
        std::vector<std::uint32_t> modelAt(in.models ? in.models->size() : 0, EDGE_OPEN);
        std::uint32_t faces = 0;
        for (std::size_t f = 0; f < total; ++f)
            if (kept[f])
                faceAt[f] = faces++;
        w = 0;
        for (std::size_t l = 0; l < 3; ++l)
            for (int t = 0; t < lists[l].count; ++t, ++w)
            {
                if (!kept[w])
                    continue;
                for (int k = 0; k < 3; ++k)
                {
                    std::uint32_t& p = pointAt[corner[w * 3 + std::size_t(k)]];
                    if (p == EDGE_OPEN)
                    {
                        p = static_cast<std::uint32_t>(out.points.size() / 3);
                        float const* v = &world[std::size_t(corner[w * 3 + std::size_t(k)]) * 3];
                        out.points.insert(out.points.end(), v, v + 3);
                    }
                    out.tris.push_back(p);
                    std::uint32_t const to = across[w * 3 + std::size_t(k)];
                    out.neighbour.push_back(to >= EDGE_SHARED ? to : kept[to] ? faceAt[to] : EDGE_OTHER_TILE);
                }
                Source s = lists[l].source[t];
                if (s.origin != ORIGIN_TERRAIN)
                {
                    std::uint32_t& m = modelAt[s.owner];
                    if (m == EDGE_OPEN)
                    {
                        m = static_cast<std::uint32_t>(out.models.size());
                        out.models.push_back((*in.models)[s.owner]);
                    }
                    s.owner = m;
                }
                out.origin.push_back(s.origin);
                out.surface.push_back(l == 2 ? s.surface : 0);
                out.cls.push_back(cls[w]);
                out.rule.push_back(rule[w]);
                out.mark.push_back(mark[w]);
                out.flags.push_back(lists[l].flags);
                out.owner.push_back(s.owner);
                out.group.push_back(s.group);
                out.index.push_back(s.index);
                stats.faces[std::min<std::uint8_t>(s.origin, ORIGIN_M2)][cls[w]] += 1;
                stats.hidden += lists[l].flags ? 1 : 0;
            }
        stats.points = out.points.size() / 3;

        // the header's fields
        auto number = [](double v)
        {
            char buf[40];
            auto const [end, ec] = std::to_chars(buf, buf + sizeof(buf), v);
            return ec == std::errc() ? std::string(buf, end) : std::string("0");
        };
        out.fields = ",\"params\":{\"steepAngle\":" + number(in.params.steepAngle) +
                     ",\"noneAngle\":" + number(in.params.noneAngle) + "},\"marked\":[";
        for (std::size_t k = 0; k < in.marked.size(); ++k)
            out.fields += std::string(k ? "," : "") + "{\"place\":" +
                          quoted(k < in.markedPlace.size() ? in.markedPlace[k] : std::string()) + ",\"kind\":\"" +
                          KINDS[std::min<int>(int(in.marked[k]->kind), 2)] + "\",\"index\":" + std::to_string(k) + "}";
        auto row = [&](int origin)
        {
            std::string r = "[";
            for (int c = 0; c < 4; ++c)
                r += (c ? "," : "") + std::to_string(stats.faces[origin][c]);
            return r + "]";
        };
        out.fields += "],\"run\":{\"window\":{\"solid\":" + std::to_string(in.solidTriCount) +
                      ",\"hidden\":" + std::to_string(in.hiddenTriCount) + ",\"liquid\":" +
                      std::to_string(in.liquidTriCount) + "},\"faces\":{\"terrain\":" + row(ORIGIN_TERRAIN) +
                      ",\"wmo\":" + row(ORIGIN_WMO) + ",\"m2\":" + row(ORIGIN_M2) + ",\"hidden\":" +
                      std::to_string(stats.hidden) + "},\"points\":" + std::to_string(stats.points) +
                      ",\"sharedEdges\":" + std::to_string(stats.sharedEdges) + ",\"check\":{\"differences\":" +
                      std::to_string(stats.differences) + "}" + in.runExtra + "}";
    }

    std::string fileName(int map, int tileX, int tileY)
    {
        char name[32];
        std::snprintf(name, sizeof(name), "%03d%02d%02d.mface", map, tileX, tileY);
        return name;
    }

    bool serialize(FaceFile const& f, std::vector<std::uint8_t>& bytes, std::string& error)
    {
        bytes.clear();
        if (!validate(f, error))
            return false;
        std::string const header = prefix(f.map, f.tileX, f.tileY) + f.fields + "}";
        std::string names;
        std::size_t groups = 0;
        for (Model const& m : f.models)
        {
            names += m.name;
            groups += m.groupWmo.size();
        }
        if (header.size() > 0xfffffff0u || names.size() > 0xfffffff0u || groups > 0xfffffff0u)
            return fail(error, "header", "the header, the names or the groups are too long for the file");
        std::size_t const faces = f.Faces();
        bytes.reserve(64 + header.size() + f.points.size() * 4 + faces * 44 + names.size());
        put32(bytes, MAGIC);
        put32(bytes, VERSION);
        put32(bytes, static_cast<std::uint32_t>(header.size()));
        bytes.insert(bytes.end(), header.begin(), header.end());
        pad4(bytes);
        for (std::size_t c : { f.points.size() / 3, faces, f.models.size(), groups, names.size() })
            put32(bytes, static_cast<std::uint32_t>(c));
        for (float v : f.points)
            putF(bytes, v);
        for (std::uint32_t i : f.tris)
            put32(bytes, i);
        for (std::vector<std::uint8_t> const* table : { &f.origin, &f.surface, &f.cls, &f.rule, &f.flags })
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
        for (std::vector<std::uint32_t> const* table : { &f.owner, &f.group, &f.index, &f.neighbour })
            for (std::uint32_t v : *table)
                put32(bytes, v);
        std::uint32_t at = 0;
        put32(bytes, 0);
        for (Model const& m : f.models)
            put32(bytes, at += static_cast<std::uint32_t>(m.name.size()));
        for (Model const& m : f.models)
            put32(bytes, m.id);
        for (Model const& m : f.models)
            put32(bytes, m.adtId);
        for (Model const& m : f.models)
            put32(bytes, m.m2 ? 1 : 0);
        for (Model const& m : f.models)
            for (float v : m.place)
                putF(bytes, v);
        at = 0;
        put32(bytes, 0);
        for (Model const& m : f.models)
            put32(bytes, at += static_cast<std::uint32_t>(m.groupWmo.size()));
        for (Model const& m : f.models)
            for (std::uint32_t v : m.groupWmo)
                put32(bytes, v);
        for (Model const& m : f.models)
            for (std::uint32_t v : m.groupMogp)
                put32(bytes, v);
        bytes.insert(bytes.end(), names.begin(), names.end());
        pad4(bytes);
        put32(bytes, END);
        return true;
    }

    bool writeFile(std::string const& path, FaceFile const& file, std::string& error)
    {
        std::vector<std::uint8_t> bytes;
        if (!serialize(file, bytes, error))
            return false;
        std::ofstream out(path, std::ios::binary | std::ios::trunc);
        out.write(reinterpret_cast<char const*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
        out.close();
        if (!out)
            return fail(error, "write", "the face file " + path + " could not be written");
        return true;
    }

    bool parse(std::uint8_t const* data, std::size_t size, FaceFile& f, std::string& error)
    {
        f = FaceFile();
        auto u32 = [&](std::size_t at)
        {
            return std::uint32_t(data[at]) | std::uint32_t(data[at + 1]) << 8 | std::uint32_t(data[at + 2]) << 16 |
                   std::uint32_t(data[at + 3]) << 24;
        };
        if (size < 12)
            return fail(error, "truncated", std::to_string(size) + " bytes, the fixed start alone is 12");
        if (u32(0) != MAGIC)
            return fail(error, "bad-magic", "the file does not start with MFCE");
        if (u32(4) != VERSION)
            return fail(error, "bad-version", "version " + std::to_string(u32(4)) + ", this reader knows 1");
        std::size_t const H = u32(8);
        std::size_t const hEnd = align4(12 + H);
        if (hEnd + 4 * COUNTS > size)
            return fail(error, "truncated", "the bytes end inside the header or the counts");
        std::string const header(reinterpret_cast<char const*>(data + 12), H);
        int map = 0, tileX = 0, tileY = 0;
        // the fixed fields as this writer puts them, then the free fields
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
        if (!named)
            return fail(error, "header", "the header names no map and tile");
        std::string const head = prefix(map, tileX, tileY);
        if (header.compare(0, head.size(), head) != 0)
            return fail(error, "header", "the header does not name format mesh-faces, version 1");
        // the brackets close in order outside strings
        std::string open;
        bool inString = false;
        for (std::size_t k = 0; k < header.size(); ++k)
        {
            char const c = header[k];
            if (inString)
            {
                if (c == '\\')
                    ++k;
                else if (c == '"')
                    inString = false;
            }
            else if (c == '"')
                inString = true;
            else if (c == '{' || c == '[')
                open += c;
            else if (c == '}' || c == ']')
            {
                if (open.empty() || open.back() != (c == '}' ? '{' : '['))
                    return fail(error, "header", "the header's brackets do not close in order");
                open.pop_back();
                if (open.empty() && k + 1 != header.size())
                    return fail(error, "header", "the header goes on after its end");
            }
        }
        if (!open.empty() || inString)
            return fail(error, "header", "the header's brackets do not close");
        f.map = map;
        f.tileX = tileX;
        f.tileY = tileY;
        f.fields = header.substr(head.size(), header.size() - head.size() - 1);

        std::uint64_t const n = u32(hEnd), faces = u32(hEnd + 4), models = u32(hEnd + 8), groups = u32(hEnd + 12),
                            nameBytes = u32(hEnd + 16);
        std::uint64_t const need = hEnd + 4 * COUNTS + 12 * n + 12 * faces + 5 * align4(faces) +
                                   align4(2 * faces) + 24 * faces + 4 * (models + 1) + 12 * models +
                                   28 * models + 4 * (models + 1) + 8 * groups + align4(nameBytes) + 4;
        if (need > size)
            return fail(error, "truncated", std::to_string(size) + " bytes, the counts need " + std::to_string(need));
        if (need < size)
            return fail(error, "trailing", std::to_string(size - need) + " bytes after the end mark");
        if (u32(std::size_t(need) - 4) != END)
            return fail(error, "bad-end", "the end mark MEND is missing");

        std::size_t o = hEnd + 4 * COUNTS;
        auto words = [&](std::vector<std::uint32_t>& to, std::uint64_t count)
        {
            to.resize(std::size_t(count));
            for (std::size_t k = 0; k < to.size(); ++k, o += 4)
                to[k] = u32(o);
        };
        auto floats = [&](std::vector<float>& to, std::uint64_t count)
        {
            to.resize(std::size_t(count));
            if (count)
                std::memcpy(to.data(), data + o, std::size_t(count) * 4);
            o += std::size_t(count) * 4;
        };
        auto bytesOf = [&](std::vector<std::uint8_t>& to)
        {
            to.assign(data + o, data + o + faces);
            o += align4(std::size_t(faces));
        };
        floats(f.points, 3 * n);
        words(f.tris, 3 * faces);
        bytesOf(f.origin);
        bytesOf(f.surface);
        bytesOf(f.cls);
        bytesOf(f.rule);
        bytesOf(f.flags);
        f.mark.resize(std::size_t(faces));
        for (std::size_t k = 0; k < f.mark.size(); ++k)
            f.mark[k] = static_cast<std::uint16_t>(data[o + 2 * k] | data[o + 2 * k + 1] << 8);
        o += align4(2 * std::size_t(faces));
        words(f.owner, faces);
        words(f.group, faces);
        words(f.index, faces);
        words(f.neighbour, 3 * faces);
        std::vector<std::uint32_t> nameStart, id, adt, modelFlags, groupStart, groupWmo, groupMogp;
        std::vector<float> place;
        words(nameStart, models + 1);
        words(id, models);
        words(adt, models);
        words(modelFlags, models);
        floats(place, 7 * models);
        words(groupStart, models + 1);
        words(groupWmo, groups);
        words(groupMogp, groups);
        auto prefixOk = [](std::vector<std::uint32_t> const& t, std::uint64_t total)
        {
            if (t.front() != 0 || t.back() != total)
                return false;
            for (std::size_t k = 1; k < t.size(); ++k)
                if (t[k] < t[k - 1])
                    return false;
            return true;
        };
        if (!prefixOk(nameStart, nameBytes) || !prefixOk(groupStart, groups))
            return fail(error, "bad-index", "a model's name or group table is not a prefix table");
        f.models.resize(std::size_t(models));
        for (std::size_t m = 0; m < f.models.size(); ++m)
        {
            Model& model = f.models[m];
            if (modelFlags[m] & ~1u)
                return fail(error, "bad-class", "model " + std::to_string(m) + " has unknown flags");
            model.name.assign(reinterpret_cast<char const*>(data + o + nameStart[m]), nameStart[m + 1] - nameStart[m]);
            model.id = id[m];
            model.adtId = adt[m];
            model.m2 = modelFlags[m] & 1u;
            std::copy(place.begin() + std::ptrdiff_t(7 * m), place.begin() + std::ptrdiff_t(7 * m + 7), model.place);
            model.groupWmo.assign(groupWmo.begin() + groupStart[m], groupWmo.begin() + groupStart[m + 1]);
            model.groupMogp.assign(groupMogp.begin() + groupStart[m], groupMogp.begin() + groupStart[m + 1]);
        }
        return validate(f, error);
    }
}
