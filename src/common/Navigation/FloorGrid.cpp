/*
 * Copyright (C) 2016+     AzerothCore <www.azerothcore.org>, released under GNU GPL v2 license, you may redistribute it
 * and/or modify it under version 2 of the License, or (at your option), any later version.
 */

#include "FloorGrid.h"
#include "CornerPath.h"
#include "MapHeights.h"
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numeric>
#include <tuple>

namespace
{
// The box query's height beyond the band: a polygon's box may come from its corners alone, its ground from its detail
// mesh, which lies off them by the mesher's error
constexpr float BOX_CLIMB = 4.0f;

class Collect : public dtPolyQuery
{
public:
    explicit Collect(std::vector<dtPolyRef>& refs) : _refs(refs) {}

    void process(dtMeshTile const* /*tile*/, dtPoly** /*polys*/, dtPolyRef* refs, int count) override
    {
        _refs.insert(_refs.end(), refs, refs + count);
    }

private:
    std::vector<dtPolyRef>& _refs;
};

struct Candidate
{
    long long i = 0;
    long long j = 0;
    float h = 0.0f;
    dtPolyRef ref = 0;
    float x = 0.0f;
    float z = 0.0f;
};

// The candidates' places in `found` in the order of i, j, height and polygon. One counting pass for each axis brings
// the cells into order: its counters are the lines between the first and the last found along that axis, not the
// cells, so a wide ring with little floor stays cheap. The few floors of one cell are then set by insertion.
std::vector<std::uint32_t> OrderOf(std::vector<Candidate> const& found)
{
    std::vector<std::uint32_t> order(found.size());
    if (found.empty())
        return order;

    std::iota(order.begin(), order.end(), 0u);
    std::vector<std::uint32_t> before(found.size());
    std::vector<std::uint32_t> starts;
    for (long long Candidate::* axis : {&Candidate::j, &Candidate::i})
    {
        long long least = found.front().*axis;
        long long most = least;
        for (Candidate const& one : found)
        {
            least = std::min(least, one.*axis);
            most = std::max(most, one.*axis);
        }
        starts.assign(static_cast<std::size_t>(most - least) + 2, 0);
        for (Candidate const& one : found)
            ++starts[static_cast<std::size_t>(one.*axis - least) + 1];
        for (std::size_t line = 1; line < starts.size(); ++line)
            starts[line] += starts[line - 1];
        before.swap(order);
        for (std::uint32_t const k : before)
            order[starts[static_cast<std::size_t>(found[k].*axis - least)]++] = k;
    }

    for (std::size_t at = 1; at < order.size(); ++at)
    {
        std::uint32_t const k = order[at];
        Candidate const& one = found[k];
        std::size_t to = at;
        for (; to > 0; --to)
        {
            Candidate const& lower = found[order[to - 1]];
            if (lower.i != one.i || lower.j != one.j || std::tie(lower.h, lower.ref) <= std::tie(one.h, one.ref))
                break;

            order[to] = order[to - 1];
        }
        order[to] = k;
    }
    return order;
}
}  // namespace

bool Acore::FloorGrid::Points(dtNavMeshQuery const& query, dtQueryFilter const& filter, Grid const& grid,
                              std::vector<Point>& out)
{
    out.clear();
    auto const finite = [](double value) { return std::isfinite(value); };
    bool const good = finite(grid.centre[0]) && finite(grid.centre[1]) && finite(grid.centre[2]) &&
                      finite(grid.least) && finite(grid.greatest) && finite(grid.below) && finite(grid.above) &&
                      finite(grid.step) && grid.step > 0.0 && grid.least >= 0.0 && grid.greatest >= grid.least &&
                      grid.greatest <= CornerPath::REGION_GREATEST_MOST && grid.below >= 0.0 && grid.above >= 0.0 &&
                      grid.offset[0] >= 0.0 && grid.offset[0] < grid.step && grid.offset[1] >= 0.0 &&
                      grid.offset[1] < grid.step;
    dtNavMesh const* mesh = query.getAttachedNavMesh();
    if (!good || !mesh)
        return false;

    // in doubles relative to the centre, as the search reads a place (CornerPath.cpp, MapOf)
    double const cx = grid.centre[0];
    double const cz = grid.centre[2];
    double const low = static_cast<double>(grid.centre[1]) - grid.below;
    double const high = static_cast<double>(grid.centre[1]) + grid.above;
    float const middle[3] = {grid.centre[0], static_cast<float>((low + high) / 2.0), grid.centre[2]};
    float const half[3] = {static_cast<float>(grid.greatest + grid.step),
                           static_cast<float>((grid.below + grid.above) / 2.0) + BOX_CLIMB,
                           static_cast<float>(grid.greatest + grid.step)};
    std::vector<dtPolyRef> refs;
    Collect collect(refs);
    if (dtStatusFailed(query.queryPolygons(middle, half, &filter, &collect)))
        return false;

    // the lattice's lines within the ring's square
    auto const first = [&grid](double from, double offset) { return std::ceil((from - offset) / grid.step); };
    auto const last = [&grid](double to, double offset) { return std::floor((to - offset) / grid.step); };
    double const ringI0 = first(-grid.greatest, grid.offset[0]);
    double const ringI1 = last(grid.greatest, grid.offset[0]);
    double const ringJ0 = first(-grid.greatest, grid.offset[1]);
    double const ringJ1 = last(grid.greatest, grid.offset[1]);

    std::vector<Candidate> found;
    double vx[DT_VERTS_PER_POLYGON];
    double vz[DT_VERTS_PER_POLYGON];
    for (dtPolyRef const ref : refs)
    {
        dtMeshTile const* tile = nullptr;
        dtPoly const* poly = nullptr;
        if (dtStatusFailed(mesh->getTileAndPolyByRef(ref, &tile, &poly)) || !tile || !poly ||
            poly->getType() == DT_POLYTYPE_OFFMESH_CONNECTION || poly->vertCount < 3)
            continue;
        int const n = poly->vertCount;
        double loX = 0.0;
        double hiX = 0.0;
        double loZ = 0.0;
        double hiZ = 0.0;
        double area = 0.0;
        for (int v = 0; v < n; ++v)
        {
            float const* p = &tile->verts[poly->verts[v] * 3];
            vx[v] = p[0] - cx;
            vz[v] = p[2] - cz;
            loX = v ? std::min(loX, vx[v]) : vx[v];
            hiX = v ? std::max(hiX, vx[v]) : vx[v];
            loZ = v ? std::min(loZ, vz[v]) : vz[v];
            hiZ = v ? std::max(hiZ, vz[v]) : vz[v];
        }
        for (int v = 0; v < n; ++v)
            area += vx[v] * vz[(v + 1) % n] - vx[(v + 1) % n] * vz[v];
        if (std::fabs(area) <= 1e-9)
            continue;  // a polygon without area on the map holds no floor of its own

        double const i0 = std::max(ringI0, first(loX, grid.offset[0]));
        double const i1 = std::min(ringI1, last(hiX, grid.offset[0]));
        double const j0 = std::max(ringJ0, first(loZ, grid.offset[1]));
        double const j1 = std::min(ringJ1, last(hiZ, grid.offset[1]));
        for (double i = i0; i <= i1; ++i)
            for (double j = j0; j <= j1; ++j)
            {
                // the point as it is stored, then read back as a search reads it
                float const x = static_cast<float>(cx + grid.offset[0] + i * grid.step);
                float const z = static_cast<float>(cz + grid.offset[1] + j * grid.step);
                double const dx = static_cast<double>(x) - cx;
                double const dz = static_cast<double>(z) - cz;
                double const across = std::sqrt(dx * dx + dz * dz);
                if (across < grid.least || across > grid.greatest)
                    continue;
                // dtPointInPolygon's crossing count: a polygon whose straight sides bend by a float still holds
                // what lies inside it
                bool inside = false;
                for (int v = 0, w = n - 1; v < n; w = v++)
                    if ((vz[v] > dz) != (vz[w] > dz) && dx < (vx[w] - vx[v]) * (dz - vz[v]) / (vz[w] - vz[v]) + vx[v])
                        inside = !inside;
                if (!inside)
                    continue;
                float const h = static_cast<float>(NavHeights::GroundHeight(tile, poly, cx, cz, dx, dz));
                if (static_cast<double>(h) < low || static_cast<double>(h) > high)
                    continue;
                Candidate& one = found.emplace_back();
                one.i = static_cast<long long>(i);
                one.j = static_cast<long long>(j);
                one.h = h;
                one.ref = ref;
                one.x = x;
                one.z = z;
            }
    }

    out.reserve(found.size());
    Candidate const* kept = nullptr;
    for (std::uint32_t const k : OrderOf(found))
    {
        Candidate const& one = found[k];
        if (kept && kept->i == one.i && kept->j == one.j &&
            static_cast<double>(one.h) - static_cast<double>(kept->h) < STOREY_APART)
            continue;
        kept = &one;
        Point& point = out.emplace_back();
        point.ref = one.ref;
        point.pos[0] = one.x;
        point.pos[1] = one.h;
        point.pos[2] = one.z;
    }
    return true;
}
