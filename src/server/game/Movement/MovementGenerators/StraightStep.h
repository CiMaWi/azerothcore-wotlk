/*
 * Copyright (C) 2016+     AzerothCore <www.azerothcore.org>, released under GNU GPL v2 license, you may redistribute it
 * and/or modify it under version 2 of the License, or (at your option), any later version.
 */

#ifndef _ACORE_STRAIGHT_STEP_H
#define _ACORE_STRAIGHT_STEP_H

#include "CornerPath.h"
#include "DetourCommon.h"
#include "DetourNavMeshQuery.h"
#include <cfloat>
#include <cmath>
#include <cstdint>

// The straight line on the mesh (awareness-2 AS.18, AS5a): how far a walk from a point in one direction stays on the
// floor a filter passes, and at what height it ends, with no search. Detour's raycast walks the line from polygon to
// polygon and stops at an edge it cannot cross: a wall, a cliff (polygons the mesh does not link), a polygon the
// filter refuses or the mesh's border. It may pass a wall's corner by up to 5 cm where the floor beside it holds the
// line (pathing-3 PD6a: our Detour asks the polygons beside an edge's end, upstream's reports a wall there). Off-mesh
// connections, area costs, doors and jumps play no part.
// Positions are Detour's (x, y, z) = world (y, height, x); lengths are on the map, heights the mesh's. Nothing is
// allocated or kept between calls: a caller hands the query of its own thread. Detour, CornerPath and the standard
// library only: the core's selftest compiles it (tests/straight-step-selftest.cpp). PathGenerator::StraightStep is
// the call for a unit.
namespace Acore::Straight
{
    enum class Ground : std::uint8_t
    {
        UNKNOWN,   // nothing is known: no mesh, or the line crosses more polygons than one call lists
        FLOOR,     // the start stands on the floor; yards and end tell how far the line stays on it
        NO_FLOOR   // the start stands on no polygon of the floor
    };

    // How far a start may lie from its polygon and still stand on it: on the map (the mesh's edges stand back from
    // walls by the walkable radius) and in height (the mesh lies off the ground by its cell height and detail)
    inline constexpr float PLACE_YARDS = 1.0f;
    inline constexpr float PLACE_HEIGHT = 3.0f;
    // The polygons one line lists (on the stack); a line that crosses more answers UNKNOWN
    inline constexpr int MAX_POLYS = 256;
    // A line that meets an edge ends this share of the way to it, inside its last polygon (as PathGenerator's ray)
    inline constexpr float WALK_BACK = 0.99f;

    struct Step
    {
        Ground ground = Ground::UNKNOWN;
        float yards = 0.0f;                 // how far on the map the line stays on the floor
        float end[3] = {0.0f, 0.0f, 0.0f};  // where it ends, at the mesh's height (FLOOR only)
        dtPolyRef endRef = 0;               // the polygon it ends on (FLOOR only)
    };

    // The start's place: the nearest polygon the filter passes (CornerPath::NearestPlace), within PLACE_YARDS of the
    // point on the map and PLACE_HEIGHT in height
    inline bool PlaceOf(dtNavMeshQuery const& query, dtQueryFilter const& filter, float const* point,
                        CornerPath::Place& place)
    {
        float const extents[3] = { PLACE_YARDS, PLACE_HEIGHT, PLACE_YARDS };
        place.ref = CornerPath::NearestPlace(query, point, extents, filter, place.pos);
        if (!place.ref)
            return false;

        float const dx = place.pos[0] - point[0];
        float const dz = place.pos[2] - point[2];
        return dx * dx + dz * dz <= PLACE_YARDS * PLACE_YARDS && std::fabs(place.pos[1] - point[1]) <= PLACE_HEIGHT;
    }

    // The line from a placed start along (dirX, dirZ), a direction of length 1 on the map, for at most `yards`. A
    // length of zero or less answers the start itself.
    inline Step Walk(dtNavMeshQuery const& query, dtQueryFilter const& filter, CornerPath::Place const& start,
                     float dirX, float dirZ, float yards)
    {
        Step step;
        step.ground = Ground::FLOOR;
        dtVcopy(step.end, start.pos);
        step.endRef = start.ref;
        if (!(yards > 0.0f))
            return step;

        float const endPoint[3] = { start.pos[0] + dirX * yards, start.pos[1], start.pos[2] + dirZ * yards };
        float hit = 0.0f;
        float hitNormal[3];
        dtPolyRef polys[MAX_POLYS];
        int count = 0;
        dtStatus const status =
            query.raycast(start.ref, start.pos, endPoint, &filter, &hit, hitNormal, polys, &count, MAX_POLYS);
        // a full list keeps walking: its last polygon is not where the line ends
        if (dtStatusFailed(status) || dtStatusDetail(status, DT_BUFFER_TOO_SMALL))
        {
            step.ground = Ground::UNKNOWN;
            return step;
        }

        // the start's own polygon does not hold the line (a float off its edge): it goes nowhere
        if (!count)
            return step;

        float const along = hit == FLT_MAX ? 1.0f : hit * WALK_BACK;
        float point[3];
        dtVlerp(point, start.pos, endPoint, along);
        // the polygon that holds the end on the map: the line meets each listed polygon once, in order, so the
        // latest that holds it is the one at its height
        for (int i = count - 1; i >= 0; --i)
            if (dtStatusSucceed(query.getPolyHeight(polys[i], point, &point[1])))
            {
                step.yards = along * yards;
                dtVcopy(step.end, point);
                step.endRef = polys[i];
                return step;
            }

        // on none of them by a float: the nearest point of the last
        query.closestPointOnPolyBoundary(polys[count - 1], point, step.end);
        step.endRef = polys[count - 1];
        float const dx = step.end[0] - start.pos[0];
        float const dz = step.end[2] - start.pos[2];
        step.yards = std::sqrt(dx * dx + dz * dz);
        return step;
    }

    // The line from a point: placed by PlaceOf (NO_FLOOR when it stands on no polygon of the filter), then Walk
    inline Step From(dtNavMeshQuery const& query, dtQueryFilter const& filter, float const* point, float dirX,
                     float dirZ, float yards)
    {
        CornerPath::Place start;
        if (!PlaceOf(query, filter, point, start))
        {
            Step step;
            step.ground = Ground::NO_FLOOR;
            dtVcopy(step.end, point);
            return step;
        }

        return Walk(query, filter, start, dirX, dirZ, yards);
    }
}

#endif
