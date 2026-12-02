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

#include "MeshTiles.h"
#include "DetourAlloc.h"
#include "DetourNavMesh.h"
#include "DetourNavMeshBuilder.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <unordered_map>

namespace MMAP::MeshTiles
{
    namespace
    {
        constexpr unsigned int NULL_INDEX = 0xffffffffu; // a polygon's unused corner; a border's neighbour word
        constexpr unsigned int PORTAL = 0x80000000u;     // a neighbour word's portal bit; the side in its low bits

        std::string number(double v)
        {
            char buffer[32];
            std::snprintf(buffer, sizeof(buffer), "%.4f", v);
            return buffer;
        }

        std::string count(std::uint64_t v)
        {
            return std::to_string(v);
        }

        // the bounds of the tile in Detour's frame, as the map tile route made them (getTileBounds)
        void tileBounds(MeshStage::Stage const& st, float tileSize, float* bmin, float* bmax)
        {
            bmax[0] = float(32 - st.tileY) * tileSize; // Detour x is world y: the stage's tileY
            bmax[2] = float(32 - st.tileX) * tileSize; // Detour z is world x: the stage's tileX
            bmin[0] = bmax[0] - tileSize;
            bmin[2] = bmax[2] - tileSize;
        }

        double distance(float const* detour, float const* world)
        {
            double const dx = double(detour[2]) - double(world[0]);
            double const dy = double(detour[0]) - double(world[1]);
            double const dz = double(detour[1]) - double(world[2]);
            return std::sqrt(dx * dx + dy * dy + dz * dz);
        }

        // a float's step at the magnitude of v
        double floatStep(double v)
        {
            float const f = float(std::fabs(v));
            return double(std::nextafter(f, std::numeric_limits<float>::infinity())) - double(f);
        }

        // a Detour vertex at a world point: within GRID_TOLERANCE plus one float step on each axis
        bool onGrid(float const* detour, float const* world)
        {
            float const d[3] = { detour[2], detour[0], detour[1] };
            for (int i = 0; i < 3; ++i)
            {
                double const step = floatStep(std::max(std::fabs(double(d[i])), std::fabs(double(world[i]))));
                if (std::fabs(double(d[i]) - double(world[i])) > GRID_TOLERANCE + step)
                    return false;
            }
            return true;
        }

        // Detour's sides: 0 x+, 2 z+, 4 x-, 6 z-; a side's line lies across Detour x (0, 4) or z (2, 6)
        int lineAxis(int side)
        {
            return side == 0 || side == 4 ? 0 : 2;
        }

        int alongAxis(int side)
        {
            return side == 0 || side == 4 ? 2 : 0;
        }

        // a polygon edge on a side of its tile, along the side's line from u0 < u1, with its heights there
        struct LineEdge
        {
            int poly = 0;
            float u0 = 0.0f;
            float u1 = 0.0f;
            float z0 = 0.0f;
            float z1 = 0.0f;
            bool portal = false;

            LineEdge(float const* va, float const* vb, int side, int polyIndex, bool isPortal)
                : poly(polyIndex), u0(va[alongAxis(side)]), u1(vb[alongAxis(side)]), z0(va[1]), z1(vb[1]),
                  portal(isPortal)
            {
                if (u0 > u1)
                {
                    std::swap(u0, u1);
                    std::swap(z0, z1);
                }
            }

            double height(double u) const
            {
                return u1 > u0 ? double(z0) + (double(z1) - double(z0)) * (u - double(u0)) / (double(u1) - double(u0))
                               : double(z0);
            }
        };

        // the overlap of two edges on one line, and whether floor continues from a to b there within the climb
        struct Overlap
        {
            double lo = 0.0;
            double hi = 0.0;
            bool within = false;
        };

        Overlap overlap(LineEdge const& a, LineEdge const& b, double climb)
        {
            Overlap o;
            o.lo = std::max(double(a.u0), double(b.u0));
            o.hi = std::min(double(a.u1), double(b.u1));
            // the heights 0.01 yd in from both ends, as Detour's overlapSlabs judges them: edges that only touch at
            // an end are not linked
            double const lo = o.lo + 0.01;
            double const hi = o.hi - 0.01;
            if (lo > hi)
                return o;
            double const d0 = b.height(lo) - a.height(lo);
            double const d1 = b.height(hi) - a.height(hi);
            o.within = d0 * d1 < 0.0 || (std::fabs(d0) <= climb + 0.001 && std::fabs(d1) <= climb + 0.001);
            return o;
        }

        double unionLength(std::vector<std::pair<double, double>> spans)
        {
            std::sort(spans.begin(), spans.end());
            double sum = 0.0;
            double lo = 0.0;
            double hi = 0.0;
            bool open = false;
            for (auto const& [a, b] : spans)
            {
                if (open && a <= hi)
                {
                    hi = std::max(hi, b);
                    continue;
                }
                if (open)
                    sum += hi - lo;
                lo = a;
                hi = b;
                open = true;
            }
            return open ? sum + hi - lo : sum;
        }
    }

    std::string TileReport::Json() const
    {
        return "{\"vertices\":" + count(vertices) + ",\"polygons\":" + count(polygons) + ",\"corners\":" +
               count(corners) + ",\"inner\":" + count(inner) + ",\"portals\":" + count(portals) + ",\"borders\":" +
               count(borders) + ",\"sideUnflagged\":" + count(sideUnflagged) + ",\"links\":" + count(links) +
               ",\"bytes\":" + count(bytes) + ",\"gridError\":" + number(gridError) + "}";
    }

    std::string TilesCheck::Json() const
    {
        std::string quoted;
        for (char c : first)
            quoted += c == '"' || c == '\\' ? std::string("\\") + c : std::string(1, c);
        return "{\"ok\":" + std::string(Ok() ? "true" : "false") + ",\"tiles\":" + count(tiles) + ",\"notLoaded\":" +
               count(notLoaded) + ",\"corners\":" + count(corners) + ",\"inner\":" + count(inner) + ",\"lost\":" +
               count(lost) + ",\"lostYards\":" + number(lostYards) + ",\"split\":" + count(split) +
               ",\"splitYards\":" + number(splitYards) + ",\"links\":" + count(links) + ",\"joined\":" +
               count(joined) + ",\"walls\":" + count(walls) + ",\"wallYards\":" + number(wallYards) +
               ",\"stacked\":" + count(stacked) + ",\"stackedYards\":" + number(stackedYards) +
               ",\"fourLinks\":" + count(fourLinks) + ",\"fourLinksYards\":" + number(fourLinksYards) + ",\"open\":" +
               count(open) + ",\"polygons\":" + count(polygons) + ",\"linksJoined\":" + count(linksJoined) +
               ",\"gridError\":" + number(gridError) + ",\"first\":\"" + quoted + "\",\"fourLinksFirst\":\"" +
               fourLinksFirst + "\"}";
    }

    bool buildTile(MeshStage::Stage const& st, TileParams const& params, std::vector<std::uint8_t>& data,
                   TileReport& report, std::string& error)
    {
        report = TileReport();
        data.clear();
        double const cell = MeshStage::param(st, "cell", 0.0);
        double const cellHeight = MeshStage::param(st, "cellHeight", 0.0);
        if (!(cell > 0.0) || !(cellHeight > 0.0) || !(params.tileSize > 0.0f) || st.stage != "polygons")
        {
            error = "header: a polygons stage with its cell and cellHeight, and a tile size, are needed";
            return false;
        }
        std::size_t const pointCount = st.points.size() / 3;
        if (st.flags.size() != pointCount || st.polys.empty())
        {
            error = st.polys.empty() ? "header: the stage holds no polygon" : "header: a flag per point is needed";
            return false;
        }

        // the grid: half a stage cell across (inner points sit at half cells), the cell height up
        float const cs = float(cell) * 0.5f;
        float const ch = float(cellHeight);
        float bmin[3];
        float bmax[3];
        tileBounds(st, params.tileSize, bmin, bmax);
        long long const across = std::llround(double(params.tileSize) / double(cs)); // the far side's vertex

        // the used points, in the order of their indices
        std::vector<std::uint32_t> vertexOf(pointCount, NULL_INDEX);
        for (MeshStage::Poly const& poly : st.polys)
        {
            if (poly.corners.size() < 3 || poly.corners.size() > std::size_t(DT_VERTS_PER_POLYGON))
            {
                error = "cap: a polygon has " + std::to_string(poly.corners.size()) + " corners, a tile holds 3 to " +
                        std::to_string(DT_VERTS_PER_POLYGON);
                return false;
            }
            if (poly.piece >= st.pieces.size())
            {
                error = "bad-index: a polygon names piece " + std::to_string(poly.piece);
                return false;
            }
            for (std::uint32_t c : poly.corners)
            {
                if (c >= pointCount)
                {
                    error = "bad-index: a polygon names point " + std::to_string(c);
                    return false;
                }
                vertexOf[c] = 0;
            }
        }
        std::vector<std::uint32_t> pointOf;
        long long low = std::numeric_limits<long long>::max();
        long long high = std::numeric_limits<long long>::min();
        for (std::uint32_t p = 0; p < pointCount; ++p)
        {
            if (vertexOf[p] == NULL_INDEX)
                continue;
            vertexOf[p] = std::uint32_t(pointOf.size());
            pointOf.push_back(p);
            long long const k = std::llround(double(st.points[p * 3 + 2]) / double(ch));
            low = std::min(low, k);
            high = std::max(high, k);
        }
        bmin[1] = float(low) * ch;
        bmax[1] = float(high) * ch;
        std::vector<unsigned short> verts(pointOf.size() * 3);
        std::vector<int> side(pointOf.size() * 2); // per vertex: Detour x and z in grid steps
        for (std::size_t v = 0; v < pointOf.size(); ++v)
        {
            float const* w = &st.points[std::size_t(pointOf[v]) * 3];
            long long const iv[3] = { std::llround((double(w[1]) - double(bmin[0])) / double(cs)),
                                      std::llround(double(w[2]) / double(ch)) - low,
                                      std::llround((double(w[0]) - double(bmin[2])) / double(cs)) };
            for (long long i : iv)
            {
                if (i < 0 || i > 0xffff)
                {
                    error = "range: point " + std::to_string(pointOf[v]) + " lies outside the tile's u16 grid";
                    return false;
                }
            }
            // Detour's BV tree measures heights in steps of cs as well
            if (std::ceil(double(iv[1]) * double(ch) / double(cs)) > 65535.0)
            {
                error = "range: point " + std::to_string(pointOf[v]) + " lies too high above the tile's lowest";
                return false;
            }
            // decoded as dtCreateNavMeshData decodes it
            float const decoded[3] = { bmin[0] + float(iv[0]) * cs, bmin[1] + float(iv[1]) * ch,
                                       bmin[2] + float(iv[2]) * cs };
            double const off = distance(decoded, w);
            if (!onGrid(decoded, w))
            {
                error = "off-grid: point " + std::to_string(pointOf[v]) + " lies " + number(off) +
                        " yd from its vertex";
                return false;
            }
            report.gridError = std::max(report.gridError, off);
            for (int i = 0; i < 3; ++i)
                verts[v * 3 + std::size_t(i)] = static_cast<unsigned short>(iv[i]);
            side[v * 2] = int(iv[0]);
            side[v * 2 + 1] = int(iv[2]);
        }

        // the polygons: corners, then a neighbour per edge (the owner of the reversed directed edge)
        int const nvp = DT_VERTS_PER_POLYGON;
        std::size_t const polyCount = st.polys.size();
        std::vector<unsigned int> polys(polyCount * std::size_t(nvp) * 2, NULL_INDEX);
        std::unordered_map<std::uint64_t, std::uint32_t> owner; // directed edge (a << 32 | b): its polygon
        owner.reserve(polyCount * 6);
        auto key = [](std::uint32_t a, std::uint32_t b) { return std::uint64_t(a) << 32 | b; };
        for (std::size_t i = 0; i < polyCount; ++i)
        {
            std::vector<std::uint32_t> const& c = st.polys[i].corners;
            for (std::size_t j = 0; j < c.size(); ++j)
            {
                polys[i * std::size_t(nvp) * 2 + j] = vertexOf[c[j]];
                auto const made = owner.emplace(key(c[j], c[(j + 1) % c.size()]), std::uint32_t(i));
                if (!made.second)
                {
                    error = "edge-twice: the edge from point " + std::to_string(c[j]) + " to " +
                            std::to_string(c[(j + 1) % c.size()]) + " runs the same way in polygons " +
                            std::to_string(made.first->second) + " and " + std::to_string(i);
                    return false;
                }
            }
        }
        std::vector<unsigned char> areas(polyCount);
        std::vector<unsigned short> flags(polyCount);
        for (std::size_t i = 0; i < polyCount; ++i)
        {
            std::vector<std::uint32_t> const& c = st.polys[i].corners;
            unsigned int* nei = &polys[i * std::size_t(nvp) * 2 + std::size_t(nvp)];
            for (std::size_t j = 0; j < c.size(); ++j)
            {
                std::uint32_t const a = c[j];
                std::uint32_t const b = c[(j + 1) % c.size()];
                auto const other = owner.find(key(b, a));
                if (other != owner.end())
                {
                    nei[j] = other->second;
                    ++report.inner;
                    continue;
                }
                int const* va = &side[std::size_t(vertexOf[a]) * 2];
                int const* vb = &side[std::size_t(vertexOf[b]) * 2];
                int dir = -1;
                if (va[0] == 0 && vb[0] == 0)
                    dir = 0; // x-
                else if (va[1] == across && vb[1] == across)
                    dir = 1; // z+
                else if (va[0] == across && vb[0] == across)
                    dir = 2; // x+
                else if (va[1] == 0 && vb[1] == 0)
                    dir = 3; // z-
                bool const flagged = (st.flags[a] & MeshStage::POINT_TILE_EDGE) &&
                                     (st.flags[b] & MeshStage::POINT_TILE_EDGE);
                if (dir >= 0 && flagged)
                {
                    nei[j] = PORTAL | unsigned(dir);
                    ++report.portals;
                }
                else
                {
                    nei[j] = NULL_INDEX;
                    ++report.borders;
                    if (dir >= 0)
                        ++report.sideUnflagged;
                }
            }
            std::uint32_t const area = st.pieces[st.polys[i].piece].area;
            if (area == 0 || area > 63)
            {
                error = "area: piece " + std::to_string(st.polys[i].piece) + " has area " + std::to_string(area);
                return false;
            }
            areas[i] = static_cast<unsigned char>(area);
            flags[i] = static_cast<unsigned short>(area); // the server's filter reads the area's bits as flags
            report.corners += c.size();
        }

        // the links in Detour's frame
        std::vector<float> linkVerts;
        std::vector<float> linkRadius;
        std::vector<unsigned char> linkDir;
        std::vector<unsigned char> linkArea;
        std::vector<unsigned short> linkFlags;
        std::vector<unsigned int> linkUser;
        for (TileLink const& link : params.links)
        {
            for (float const* w : { link.from, link.to })
                linkVerts.insert(linkVerts.end(), { w[1], w[2], w[0] });
            linkRadius.push_back(link.radius);
            linkDir.push_back(link.bothWays ? DT_OFFMESH_CON_BIDIR : 0);
            linkArea.push_back(link.area);
            linkFlags.push_back(link.flags);
            linkUser.push_back(0);
        }

        double const walkableHeight = MeshStage::param(st, "walkableHeight", 0.0) * cell;
        double const walkableClimb = MeshStage::param(st, "walkableClimb", 0.0) * cell;
        double const walkableRadius = MeshStage::param(st, "walkableRadius", 0.0) * cell;

        dtNavMeshCreateParams p;
        std::memset(&p, 0, sizeof(p));
        p.verts = verts.data();
        p.vertCount = int(pointOf.size());
        p.polys = polys.data();
        p.polyAreas = areas.data();
        p.polyFlags = flags.data();
        p.polyCount = int(polyCount);
        p.nvp = nvp;
        p.offMeshConVerts = linkVerts.data();
        p.offMeshConRad = linkRadius.data();
        p.offMeshConDir = linkDir.data();
        p.offMeshConAreas = linkArea.data();
        p.offMeshConFlags = linkFlags.data();
        p.offMeshConUserID = linkUser.data();
        p.offMeshConCount = int(params.links.size());
        p.walkableHeight = float(walkableHeight);
        p.walkableRadius = float(walkableRadius);
        p.walkableClimb = float(walkableClimb);
        p.tileX = int((((bmin[0] + bmax[0]) / 2) - params.orig[0]) / params.tileSize);
        p.tileY = int((((bmin[2] + bmax[2]) / 2) - params.orig[2]) / params.tileSize);
        p.tileLayer = 0;
        std::copy(bmin, bmin + 3, p.bmin);
        std::copy(bmax, bmax + 3, p.bmax);
        p.cs = cs;
        p.ch = ch;
        p.buildBvTree = true;

        unsigned char* navData = nullptr;
        int navDataSize = 0;
        if (!dtCreateNavMeshData(&p, &navData, &navDataSize))
        {
            error = "detour: dtCreateNavMeshData refuses the tile";
            return false;
        }
        data.assign(navData, navData + navDataSize);
        dtFree(navData);
        report.vertices = pointOf.size();
        report.polygons = polyCount;
        report.links = params.links.size();
        report.bytes = data.size();
        return true;
    }

    TilesCheck checkTiles(std::vector<TileInput> const& tiles, TileParams const& params)
    {
        TilesCheck check;
        auto fault = [&check](std::uint64_t& counter, std::string const& words)
        {
            if (check.first.empty())
                check.first = words;
            if (check.rows.size() < TilesCheck::MAX_ROWS)
                check.rows.push_back(words);
            ++counter;
        };

        dtNavMeshParams meshParams;
        std::memset(&meshParams, 0, sizeof(meshParams));
        std::copy(params.orig, params.orig + 3, meshParams.orig);
        meshParams.tileWidth = params.tileSize;
        meshParams.tileHeight = params.tileSize;
        meshParams.maxTiles = int(std::max<std::size_t>(tiles.size(), 1));
        meshParams.maxPolys = 1 << 20;
        dtNavMesh* mesh = dtAllocNavMesh();
        if (!mesh || dtStatusFailed(mesh->init(&meshParams)))
        {
            fault(check.notLoaded, "the navmesh does not initialise");
            dtFreeNavMesh(mesh);
            return check;
        }

        std::vector<std::pair<MeshStage::Stage const*, dtMeshTile const*>> loaded;
        for (TileInput const& in : tiles)
        {
            std::string const name = MeshStage::fileName(in.polygons->map, in.polygons->tileX, in.polygons->tileY);
            auto* copy = static_cast<unsigned char*>(dtAlloc(int(in.data->size()), DT_ALLOC_PERM));
            std::copy(in.data->begin(), in.data->end(), copy);
            dtTileRef ref = 0;
            if (dtStatusFailed(mesh->addTile(copy, int(in.data->size()), DT_TILE_FREE_DATA, 0, &ref)) || !ref)
            {
                dtFree(copy);
                fault(check.notLoaded, name + ": Detour does not load the tile");
                continue;
            }
            loaded.emplace_back(in.polygons, mesh->getTileByRef(ref));
            ++check.tiles;
        }

        // every loaded tile's polygon edges on each of its sides
        dtNavMesh const* const view = mesh;
        std::unordered_map<dtMeshTile const*, std::array<std::vector<LineEdge>, 8>> lines;
        for (auto const& [st, tile] : loaded)
        {
            std::array<std::vector<LineEdge>, 8>& own = lines[tile];
            dtMeshHeader const* const header = tile->header;
            float const at[8] = { header->bmax[0], 0.0f, header->bmax[2], 0.0f, header->bmin[0], 0.0f, header->bmin[2],
                                  0.0f };
            for (int i = 0; i < header->offMeshBase; ++i)
            {
                dtPoly const& poly = tile->polys[i];
                for (int j = 0; j < poly.vertCount; ++j)
                {
                    float const* va = &tile->verts[poly.verts[j] * 3];
                    float const* vb = &tile->verts[poly.verts[(j + 1) % poly.vertCount] * 3];
                    for (int side = 0; side < 8; side += 2)
                    {
                        int const c = lineAxis(side);
                        if (std::fabs(va[c] - at[side]) <= 0.01f && std::fabs(vb[c] - at[side]) <= 0.01f)
                            own[std::size_t(side)].emplace_back(va, vb, side, i, (poly.neis[j] & DT_EXT_LINK) != 0);
                    }
                }
            }
        }

        for (auto const& [st, tile] : loaded)
        {
            std::string const name = MeshStage::fileName(st->map, st->tileX, st->tileY);
            dtPolyRef const base = view->getPolyRefBase(tile);
            dtMeshHeader const* const header = tile->header;
            int const ground = header->offMeshBase;
            check.polygons += std::uint64_t(ground);
            if (std::size_t(ground) != st->polys.size())
                fault(check.corners, name + ": " + std::to_string(ground) + " polygons, the stage has " +
                                         std::to_string(st->polys.size()));
            int const polygons = std::min(ground, int(st->polys.size()));
            auto vertex = [tile](dtPoly const& poly, int j) { return &tile->verts[poly.verts[j] * 3]; };
            for (int i = 0; i < polygons; ++i)
            {
                dtPoly const& poly = tile->polys[i];
                std::vector<std::uint32_t> const& corners = st->polys[std::size_t(i)].corners;
                bool same = poly.vertCount == corners.size();
                for (int j = 0; same && j < poly.vertCount; ++j)
                {
                    float const* w = &st->points[std::size_t(corners[std::size_t(j)]) * 3];
                    same = onGrid(vertex(poly, j), w);
                    check.gridError = std::max(check.gridError, distance(vertex(poly, j), w));
                }
                if (!same)
                    fault(check.corners, name + ": polygon " + std::to_string(i) +
                                             " does not hold the stage's corners in order");

                for (int j = 0; j < poly.vertCount; ++j)
                {
                    unsigned int const nei = poly.neis[j];
                    if (!nei)
                        continue;
                    int const nj = (j + 1) % poly.vertCount;
                    if (!(nei & DT_EXT_LINK))
                    {
                        // an inner edge: the neighbour owns the reversed edge, names this polygon there, and both
                        // hold a link
                        int const k = int(nei) - 1;
                        bool linked = k >= 0 && k < ground;
                        if (linked)
                        {
                            dtPoly const& other = tile->polys[k];
                            linked = false;
                            for (int m = 0; m < other.vertCount && !linked; ++m)
                                linked = other.verts[m] == poly.verts[nj] &&
                                         other.verts[(m + 1) % other.vertCount] == poly.verts[j] &&
                                         other.neis[m] == unsigned(i) + 1;
                        }
                        bool hasLink = false;
                        for (unsigned int l = poly.firstLink; l != DT_NULL_LINK; l = tile->links[l].next)
                            hasLink = hasLink ||
                                      (tile->links[l].edge == j && tile->links[l].ref == (base | dtPolyRef(k)));
                        if (!linked || !hasLink)
                            fault(check.inner, name + ": polygon " + std::to_string(i) + " edge " +
                                                   std::to_string(j) + " is not linked both ways");
                        continue;
                    }

                    // a portal: judged against the neighbour tile's edges on the shared side, when it is loaded
                    static int const step[8][2] = { { 1, 0 }, { 1, 1 }, { 0, 1 }, { -1, 1 },
                                                    { -1, 0 }, { -1, -1 }, { 0, -1 }, { 1, -1 } };
                    int const sideOf = int(nei & 0xff);
                    dtMeshTile const* const next =
                        sideOf > 7 ? nullptr
                                   : view->getTileAt(header->x + step[sideOf][0], header->y + step[sideOf][1], 0);
                    auto const nextLines = next ? lines.find(next) : lines.end();
                    if (nextLines == lines.end())
                    {
                        ++check.open;
                        continue;
                    }
                    std::vector<LineEdge> const& across = nextLines->second[std::size_t((sideOf + 4) & 7)];
                    LineEdge const edge(vertex(poly, j), vertex(poly, nj), sideOf, i, true);
                    double const climb = double(header->walkableClimb);
                    double const length = double(edge.u1) - double(edge.u0);

                    // where floor continues across within the climb
                    std::vector<std::pair<double, double>> continues;
                    std::vector<int> acrossPolys;
                    for (LineEdge const& o : across)
                    {
                        Overlap const over = overlap(edge, o, climb);
                        if (!over.within)
                            continue;
                        continues.emplace_back(over.lo, over.hi);
                        if (std::find(acrossPolys.begin(), acrossPolys.end(), o.poly) == acrossPolys.end())
                            acrossPolys.push_back(o.poly);
                    }

                    // Detour's links, each to the first portal edge of its polygon on the line that overlaps this one
                    int partners = 0;
                    bool exact = true;
                    bool beyond = false;
                    bool unmatched = false;
                    std::vector<std::pair<double, double>> linked;
                    for (unsigned int l = poly.firstLink; l != DT_NULL_LINK; l = tile->links[l].next)
                    {
                        dtLink const& link = tile->links[l];
                        if (link.edge != j || link.side == 0xff)
                            continue;
                        ++partners;
                        dtMeshTile const* otherTile = nullptr;
                        dtPoly const* other = nullptr;
                        view->getTileAndPolyByRefUnsafe(link.ref, &otherTile, &other);
                        int const k = int(other - otherTile->polys);
                        LineEdge const* partner = nullptr;
                        for (LineEdge const& o : across)
                        {
                            if (o.poly == k && o.portal &&
                                std::min(edge.u1, o.u1) - std::max(edge.u0, o.u0) >= 0.02f - 0.0001f)
                            {
                                partner = &o;
                                break;
                            }
                        }
                        if (!partner || otherTile != next)
                        {
                            unmatched = true;
                            exact = false;
                            continue;
                        }
                        Overlap const over = overlap(edge, *partner, climb);
                        if (over.within)
                            linked.emplace_back(over.lo, over.hi);
                        else
                            beyond = true;

                        bool ends = false;
                        for (int m = 0; m < other->vertCount && !ends; ++m)
                        {
                            float const* oa = &otherTile->verts[other->verts[m] * 3];
                            float const* ob = &otherTile->verts[other->verts[(m + 1) % other->vertCount] * 3];
                            float const* a = vertex(poly, j);
                            float const* b = vertex(poly, nj);
                            float const aw[3] = { a[2], a[0], a[1] };
                            float const bw[3] = { b[2], b[0], b[1] };
                            ends = onGrid(oa, bw) && onGrid(ob, aw);
                        }
                        exact = exact && ends && link.bmin == 0 && link.bmax == 255;
                    }
                    double const lost = unionLength(continues) - unionLength(linked);
                    std::string const where = name + ": polygon " + std::to_string(i) + " edge " + std::to_string(j) +
                                              " from " + number(edge.u0) + " to " + number(edge.u1) + " at " +
                                              number(edge.z0) + ".." + number(edge.z1);

                    if (partners == 1 && exact)
                        ++check.joined;
                    else if (continues.empty() && !partners)
                    {
                        ++check.walls;
                        check.wallYards += length;
                    }
                    else if (lost > 0.02 && partners == 4 && acrossPolys.size() > 4 && !unmatched && !beyond)
                    {
                        // Detour links an edge to four polygons at most (connectExtLinks): its limit, no fault
                        ++check.fourLinks;
                        check.fourLinksYards += lost;
                        if (check.fourLinksFirst.empty())
                            check.fourLinksFirst = where + ": " + number(lost) + " yd, " +
                                                   std::to_string(acrossPolys.size()) + " polygons across";
                    }
                    else if (lost > 0.02)
                    {
                        check.lostYards += lost;
                        fault(check.lost, where + ": " + number(lost) + " yd of floor across not linked (" +
                                              std::to_string(partners) + " partner(s))");
                    }
                    else if (beyond && !unmatched)
                    {
                        check.stackedYards += length;
                        fault(check.stacked, where + " is also linked to floor beyond the climb (" +
                                                 std::to_string(partners) + " partner(s))");
                    }
                    else if (partners && !unmatched && !beyond)
                        ++check.joined; // seams overlap (PA.14): every link within the climb, the floor across covered
                    else
                    {
                        check.splitYards += length;
                        fault(check.split, where + " has " + std::to_string(partners) +
                                               " partner(s), not all on the line within the climb");
                    }
                }
            }

            // the links: joined at the start, and at the end where the end's tile is loaded
            for (int c = 0; c < header->offMeshConCount; ++c)
            {
                dtOffMeshConnection const& con = tile->offMeshCons[c];
                dtPoly const& poly = tile->polys[con.poly];
                bool start = false;
                bool end = false;
                for (unsigned int l = poly.firstLink; l != DT_NULL_LINK; l = tile->links[l].next)
                {
                    start = start || tile->links[l].edge == 0;
                    end = end || tile->links[l].edge == 1;
                }
                static int const step[8][2] = { { 1, 0 }, { 1, 1 }, { 0, 1 }, { -1, 1 },
                                                { -1, 0 }, { -1, -1 }, { 0, -1 }, { 1, -1 } };
                bool const endLoaded = con.side == 0xff ||
                                       (con.side < 8 &&
                                        view->getTileAt(header->x + step[con.side][0], header->y + step[con.side][1],
                                                        0));
                if (start && (end || !endLoaded))
                    ++check.linksJoined;
                else
                    fault(check.links, name + ": link " + std::to_string(c) + " is not joined at its " +
                                           (start ? "end" : "start"));
            }
        }
        dtFreeNavMesh(mesh);
        return check;
    }
}
