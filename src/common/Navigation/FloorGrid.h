/*
 * Copyright (C) 2016+     AzerothCore <www.azerothcore.org>, released under GNU GPL v2 license, you may redistribute it
 * and/or modify it under version 2 of the License, or (at your option), any later version.
 */

#ifndef _ACORE_FLOOR_GRID_H
#define _ACORE_FLOOR_GRID_H

#include "DetourNavMesh.h"
#include "DetourNavMeshQuery.h"
#include <vector>

// The floor of a ring round a centre as points a step apart (pathing PA.55): the ends a region search
// (CornerPath.h, Region::points) may take, for a caller that keeps only the points that serve it (those that see a
// target). The mesh only: Detour and the standard library, nothing kept between calls; any thread may ask it for a
// mesh that nobody changes during the call, with a query of its own (box queries use no node pool, so a shared query
// serves as well while no other call of it runs).
//
// Positions are Detour's: (x, y, z) = world (y, height, x); "on the map" means Detour (x, z), in yards.
namespace Acore::FloorGrid
{
// Heights of one cell nearer than this (yards) are one floor; farther apart, each is a storey of its own.
inline constexpr double STOREY_APART = 0.5;

struct Grid
{
    float centre[3] = {0.0f, 0.0f, 0.0f};
    double least = 0.0;  // the ring on the map round the centre, both included (a region's annulus)
    double greatest = 0.0;
    double below = 0.0;  // the band: a point's floor height within centre[1] - below .. centre[1] + above
    double above = 0.0;
    double step = 1.0;              // yards between two grid points along each axis of the map
    double offset[2] = {0.0, 0.0};  // the lattice's shift from the centre on the map (x, z), each in [0, step)
};

struct Point
{
    dtPolyRef ref = 0;  // the floor polygon the point lies on
    float pos[3] = {0.0f, 0.0f, 0.0f};
};

// The lattice is centre + offset + (i, j) * step on the map. A lattice point is a floor point of the grid on every
// polygon the filter passes (no off-mesh connection, none without area on the map) that holds it on the map by
// Detour's rule (dtPointInPolygon's crossing count, in doubles: a point on an edge two polygons share lies in one of
// them), at the height of that polygon's ground there (its detail mesh's triangles, MapHeights.h), when it lies in
// the ring and the band. Both are judged on the floats it stores, in doubles, as a region search judges a listed
// point, so the region of the same bounds never refuses one. Of a lattice point's floors those nearer than
// STOREY_APART to a lower one are left out: one point per cell and storey (on two polygons that share an edge
// through it, the lower ground's, then the lower reference's).
// `out` is cleared and filled in the order of i, j and height; the same mesh, grid and offset give the same points.
// False, with `out` empty, for a step not above 0, an offset outside [0, step), the ring's or band's bounds below 0,
// greatest below least or above CornerPath::REGION_GREATEST_MOST, a value that is not finite, or a query without a
// mesh. A greatest of the most at a step of 1 yd is about 900,000 points: callers ask at a spell's range.
bool Points(dtNavMeshQuery const& query, dtQueryFilter const& filter, Grid const& grid, std::vector<Point>& out);
}  // namespace Acore::FloorGrid

#endif
