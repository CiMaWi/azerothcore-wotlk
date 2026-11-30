/*
 * Copyright (C) 2016+     AzerothCore <www.azerothcore.org>, released under GNU GPL v2 license, you may redistribute it
 * and/or modify it under version 2 of the License, or (at your option), any later version.
 */

#ifndef _ACORE_MAP_HEIGHTS_H
#define _ACORE_MAP_HEIGHTS_H

// The ground's heights along a straight piece of a walk (pathing PA105, PA106; moved here from the hub's runner by
// PA115a1, so the runner and the server read one code). The pieces are a corner search's (CornerPath.h): a straight
// line on the map between two of its points, over the polygons its row names.
//
// Positions are Detour's: (x, y, z) = world (y, height, x); "on the map" is (x, z). Pure Detour and std, header only,
// nothing kept between calls. Arithmetic in doubles, relative to the piece's start (world coordinates reach thousands
// of yards as floats).
//
// A piece a -> b is cut where it enters and leaves each polygon of a list (the polygons it crosses, as a search's row
// names them) and again where it crosses an edge of one of the polygon's triangles, so the ground is straight between
// two cut points. A polygon's triangles are its detail mesh's where the tile has one; a tile without a detail mesh
// (detailMeshCount 0, or fewer than its polygons) holds its heights in the polygons, and their triangles are the fan
// from each polygon's first vertex, as Detour itself makes for a tile built without one. The piece's length along the
// slope is the sum of the 3D lengths between the cut points. Where no polygon of the list covers a stretch on the map,
// the stretch is a gap: its length is counted apart and the ground runs straight across it.
//
// A piece between two corners of a way runs along a polygon's border: on the edges of its outer triangles, beside
// them by the floats' error, and up to the slack outside the polygon. It crosses no edge of those triangles, but it
// passes their corners, and the ground bends there as well (a deck's stair: the border's detail vertices lie up to
// 0.87 yd over the line between the polygon's two corners; pathing PA115d2). So a triangle's corner within the slack
// of the piece is a cut point too, at the place where the piece passes it.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <utility>
#include <vector>

#include "DetourNavMesh.h"

namespace Acore::NavHeights
{
// How far outside a polygon (on the map, yards) a point may lie and still count as on it: the search's own slack
// (0.01 yd) and the floats of the tiles.
inline constexpr double SLACK = 0.02;

struct Ring
{
    int n = 0;
    double x[DT_VERTS_PER_POLYGON] = {};
    double z[DT_VERTS_PER_POLYGON] = {};
    double y[DT_VERTS_PER_POLYGON] = {};
};

// The part [t0, t1] of a -> b (on the map, t in 0 .. 1) that lies in the convex ring grown by slack. False when the
// piece misses it. A piece of no length gives 0 .. 1 when its point lies in the ring. Either winding.
inline bool ClipRing(Ring const& r, double ax, double az, double bx, double bz, double slack, double& t0, double& t1)
{
    if (r.n < 3)
        return false;
    double area = 0.0;
    for (int i = 0; i < r.n; ++i)
    {
        int const j = (i + 1) % r.n;
        area += r.x[i] * r.z[j] - r.x[j] * r.z[i];
    }
    double const sign = area >= 0.0 ? 1.0 : -1.0;
    double const dx = bx - ax, dz = bz - az;
    t0 = 0.0;
    t1 = 1.0;
    for (int i = 0; i < r.n; ++i)
    {
        int const j = (i + 1) % r.n;
        double const ex = r.x[j] - r.x[i], ez = r.z[j] - r.z[i];
        double const len = std::hypot(ex, ez);
        if (len < 1e-9)
            continue;
        // the inward normal: left of the edge for a ring of positive area
        double const nx = -ez * sign / len, nz = ex * sign / len;
        double const f0 = nx * (ax - r.x[i]) + nz * (az - r.z[i]) + slack;
        double const fd = nx * dx + nz * dz;
        if (std::fabs(fd) < 1e-12)
        {
            if (f0 < 0.0)
                return false;
            continue;
        }
        double const t = -f0 / fd;
        if (fd > 0.0)
            t0 = std::max(t0, t);
        else
            t1 = std::min(t1, t);
        if (t0 > t1)
            return false;
    }
    return true;
}

// The polygon's ring relative to (ox, oz) on the map; false for a missing polygon or an off-mesh connection
inline bool PolyRing(dtNavMesh const& mesh, dtPolyRef ref, double ox, double oz, Ring& r, dtMeshTile const** tileOut,
                     dtPoly const** polyOut)
{
    dtMeshTile const* tile = nullptr;
    dtPoly const* poly = nullptr;
    if (dtStatusFailed(mesh.getTileAndPolyByRef(ref, &tile, &poly)) ||
        poly->getType() == DT_POLYTYPE_OFFMESH_CONNECTION)
        return false;
    r.n = poly->vertCount;
    for (int i = 0; i < r.n; ++i)
    {
        float const* v = &tile->verts[poly->verts[i] * 3];
        r.x[i] = double(v[0]) - ox;
        r.y[i] = v[1];
        r.z[i] = double(v[2]) - oz;
    }
    *tileOut = tile;
    *polyOut = poly;
    return true;
}

// Whether the tile holds a detail mesh for the polygon.
inline bool HasDetail(dtMeshTile const* tile, dtPoly const* poly)
{
    return tile->detailMeshes && poly - tile->polys < tile->header->detailMeshCount;
}

// How many triangles the polygon's ground has.
inline int TriangleCount(dtMeshTile const* tile, dtPoly const* poly)
{
    if (HasDetail(tile, poly))
        return tile->detailMeshes[poly - tile->polys].triCount;
    return poly->vertCount >= 3 ? poly->vertCount - 2 : 0;
}

// The three corners of the polygon's k-th triangle (Detour positions).
inline void Triangle(dtMeshTile const* tile, dtPoly const* poly, int k, float const* (&corner)[3])
{
    if (!HasDetail(tile, poly))
    {
        corner[0] = &tile->verts[poly->verts[0] * 3];
        corner[1] = &tile->verts[poly->verts[k + 1] * 3];
        corner[2] = &tile->verts[poly->verts[k + 2] * 3];
        return;
    }
    dtPolyDetail const& pd = tile->detailMeshes[poly - tile->polys];
    unsigned char const* t = &tile->detailTris[(pd.triBase + k) * 4];
    for (int i = 0; i < 3; ++i)
        corner[i] = t[i] < poly->vertCount ? &tile->verts[poly->verts[t[i]] * 3]
                                           : &tile->detailVerts[(pd.vertBase + t[i] - poly->vertCount) * 3];
}

// The height of the polygon's ground at (x, z) (relative to ox, oz): the triangle that holds the point, or, for a
// point just outside the polygon (a piece's ends lie up to SLACK off its ring), the height at the nearest point of the
// nearest triangle. A triangle's plane is never carried on outside it: a sliver's plane lies yards off within
// hundredths of a yard (PA106b: 1.2 to 3.8 yd on 11 of 1,000 night pairs).
inline double GroundHeight(dtMeshTile const* tile, dtPoly const* poly, double ox, double oz, double x, double z)
{
    double best = 1e300, height = 0.0;
    bool any = false;
    int const count = TriangleCount(tile, poly);
    for (int j = 0; j < count; ++j)
    {
        float const* corner[3];
        Triangle(tile, poly, j, corner);
        double px[3], py[3], pz[3];
        for (int k = 0; k < 3; ++k)
        {
            px[k] = double(corner[k][0]) - ox;
            py[k] = corner[k][1];
            pz[k] = double(corner[k][2]) - oz;
        }
        double const d = (pz[1] - pz[2]) * (px[0] - px[2]) + (px[2] - px[1]) * (pz[0] - pz[2]);
        if (std::fabs(d) < 1e-12)
            continue;
        double const w0 = ((pz[1] - pz[2]) * (x - px[2]) + (px[2] - px[1]) * (z - pz[2])) / d;
        double const w1 = ((pz[2] - pz[0]) * (x - px[2]) + (px[0] - px[2]) * (z - pz[2])) / d;
        double const w2 = 1.0 - w0 - w1;
        if (std::min({w0, w1, w2}) >= 0.0)
            return w0 * py[0] + w1 * py[1] + w2 * py[2];
        // outside: the nearest point of the triangle's three edges
        for (int k = 0; k < 3; ++k)
        {
            int const m = (k + 1) % 3;
            double const ex = px[m] - px[k], ez = pz[m] - pz[k];
            double const ll = ex * ex + ez * ez;
            double const u = ll > 0.0 ? std::clamp(((x - px[k]) * ex + (z - pz[k]) * ez) / ll, 0.0, 1.0) : 0.0;
            double const dist = std::hypot(px[k] + u * ex - x, pz[k] + u * ez - z);
            if (!any || dist < best)
            {
                any = true;
                best = dist;
                height = py[k] + u * (py[m] - py[k]);
            }
        }
    }
    if (any)
        return height;
    // no triangle with area: the polygon's own vertices' mean
    double sum = 0.0;
    for (int i = 0; i < poly->vertCount; ++i)
        sum += tile->verts[poly->verts[i] * 3 + 1];
    return poly->vertCount ? sum / poly->vertCount : 0.0;
}

// The cut points (t, height) of a -> b inside one polygon from t = s to t = e, appended to out in order of t: the
// ends, where the piece crosses an edge of one of the polygon's triangles, and where it passes one of their corners
// within SLACK
inline void ProfileInPoly(dtMeshTile const* tile, dtPoly const* poly, double ox, double oz, double ax, double az,
                          double bx, double bz, double s, double e, std::vector<std::pair<double, double>>& out)
{
    std::vector<double> ts{s, e};
    double const dx = bx - ax, dz = bz - az;
    double const len = std::hypot(dx, dz);
    int const count = len > 1e-9 ? TriangleCount(tile, poly) : 0;
    for (int j = 0; j < count; ++j)
    {
        float const* corner[3];
        Triangle(tile, poly, j, corner);
        // each corner: how far left of the piece's line it lies (yards) and where along the piece (t)
        double side[3], along[3];
        for (int k = 0; k < 3; ++k)
        {
            double const px = double(corner[k][0]) - ox - ax, pz = double(corner[k][2]) - oz - az;
            side[k] = (dx * pz - dz * px) / len;
            along[k] = (px * dx + pz * dz) / (len * len);
        }
        for (int k = 0; k < 3; ++k)
        {
            int const m = (k + 1) % 3;
            // the piece passes the corner
            if (std::fabs(side[k]) <= SLACK && along[k] > s && along[k] < e)
                ts.push_back(along[k]);
            // the piece crosses the edge from this corner to the next
            if (side[k] * side[m] < 0.0)
            {
                double const u = along[k] + (along[m] - along[k]) * side[k] / (side[k] - side[m]);
                if (u > s && u < e)
                    ts.push_back(u);
            }
        }
    }
    std::sort(ts.begin(), ts.end());
    double last = -1.0;
    for (double const t : ts)
    {
        if (t - last < 1e-9)
            continue;
        last = t;
        out.emplace_back(t, GroundHeight(tile, poly, ox, oz, ax + t * (bx - ax), az + t * (bz - az)));
    }
}

struct PieceHeights
{
    // a -> b on the map
    double mapYards = 0.0;
    // along the ground (the cut points' 3D lengths; a step between two polygons counts its height)
    double slopeYards = 0.0;
    // on the map, the stretch that no polygon of the list covers
    double gapYards = 0.0;
    // the straight line a -> b (with a's and b's own heights) from the ground at the cut points, at most
    double maxOff = 0.0;
    // the cut points: t (0 .. 1 along a -> b) and the ground's height there
    std::vector<std::pair<double, double>> cuts;
};

// The ground under a -> b over the polygons cand[0 .. n), in the order the piece crosses them (a polygon the piece
// misses, or an off-mesh connection, adds nothing)
inline PieceHeights Piece(dtNavMesh const& mesh, float const* a, float const* b, dtPolyRef const* cand, std::size_t n)
{
    PieceHeights out;
    double const ox = a[0], oz = a[2];
    double const bx = double(b[0]) - ox, bz = double(b[2]) - oz;
    double const len = std::hypot(bx, bz);
    out.mapYards = len;
    struct Part
    {
        double t0, t1;
        dtMeshTile const* tile;
        dtPoly const* poly;
    };
    std::vector<Part> parts;
    for (std::size_t k = 0; k < n; ++k)
    {
        Ring r;
        dtMeshTile const* tile = nullptr;
        dtPoly const* poly = nullptr;
        double t0, t1;
        if (PolyRing(mesh, cand[k], ox, oz, r, &tile, &poly) && ClipRing(r, 0.0, 0.0, bx, bz, SLACK, t0, t1))
            parts.push_back({t0, t1, tile, poly});
    }
    std::stable_sort(parts.begin(), parts.end(), [](Part const& l, Part const& r) { return l.t0 < r.t0; });
    double cur = 0.0;
    for (Part const& p : parts)
    {
        if (p.t1 < cur || (p.t1 == cur && !out.cuts.empty()))
            continue;
        double const from = std::max(p.t0, cur);
        if (from > cur)
            out.gapYards += (from - cur) * len;
        ProfileInPoly(p.tile, p.poly, ox, oz, 0.0, 0.0, bx, bz, from, std::max(from, p.t1), out.cuts);
        cur = std::max(cur, p.t1);
    }
    if (cur < 1.0)
        out.gapYards += (1.0 - cur) * len;
    if (out.cuts.empty())
    {
        out.slopeYards = std::sqrt(len * len + double(b[1] - a[1]) * double(b[1] - a[1]));
        return out;
    }
    // a gap before the first cut or after the last is walked flat on the map
    out.slopeYards = (out.cuts.front().first + 1.0 - out.cuts.back().first) * len;
    for (std::size_t i = 1; i < out.cuts.size(); ++i)
    {
        double const dm = (out.cuts[i].first - out.cuts[i - 1].first) * len;
        double const dh = out.cuts[i].second - out.cuts[i - 1].second;
        out.slopeYards += std::sqrt(dm * dm + dh * dh);
    }
    for (auto const& c : out.cuts)
        out.maxOff = std::max(out.maxOff, std::fabs(double(a[1]) + c.first * double(b[1] - a[1]) - c.second));
    return out;
}
}  // namespace Acore::NavHeights

#endif  // _ACORE_MAP_HEIGHTS_H
