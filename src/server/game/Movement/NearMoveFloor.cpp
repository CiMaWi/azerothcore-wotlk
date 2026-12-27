/*
 * This file is part of the AzerothCore Project. See AUTHORS file for Copyright information
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT
 * ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
 * FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for
 * more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with this program. If not, see <http://www.gnu.org/licenses/>.
 */

#include "NearMoveFloor.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include "JumpCrossing.h"
#include "StraightStep.h"

namespace Acore::NearMove
{
namespace
{
constexpr float NOWHERE = std::numeric_limits<float>::infinity();
// A line this much shorter than asked was stopped
constexpr float LINE_SHORT = 0.01f;

// Detour's axes: the game's y, height and x
void ToMesh(Point const& point, float* out)
{
    out[0] = point.y;
    out[1] = point.z;
    out[2] = point.x;
}

Point FromMesh(float const* point) { return {point[2], point[0], point[1]}; }

// The place a path search takes for the point (PathGenerator::FloorPolygon)
CornerPath::Place PlaceNear(dtNavMeshQuery const& query, dtQueryFilter const& filter, float const* at)
{
    float const box[3] = {PLACE_BESIDE, PLACE_REACH, PLACE_BESIDE};
    CornerPath::Place place;
    place.ref = CornerPath::NearestPlace(query, at, box, filter, place.pos);
    if (place.ref && std::hypot(place.pos[0] - at[0], place.pos[1] - at[1], place.pos[2] - at[2]) > PLACE_REACH)
        place.ref = 0;

    return place;
}
}  // namespace

MeshFloor::MeshFloor(dtNavMesh const& mesh, dtNavMeshQuery const& query, CornerPath::Settings const& settings,
                     CornerPath::Pieces const& pieces, CornerPath::Rims const* rims, Question const& question)
    : _mesh(mesh),
      _query(query),
      _settings(settings),
      _pieces(pieces),
      _rims(rims),
      _from(question.body.from),
      _centre(question.goal),
      _radius(question.goalRadius)
{
    float at[3];
    ToMesh(_from, at);
    // A crate lower than PlaceOf's height stands on no floor of the mesh all the same.
    if (!Straight::PlaceOf(_query, *_settings.filter, at, _start) ||
        std::fabs(_start.pos[1] - at[1]) > JumpArc::LANDING_HIGH)
        _start.ref = 0;

    ToMesh(_centre, at);
    _goal = PlaceNear(_query, *_settings.filter, at);
    _within = _radius;
}

CornerPath::Place MeshFloor::WalkStart() const
{
    if (_start.ref)
        return _start;

    float at[3];
    ToMesh(_from, at);
    CornerPath::Place place;
    for (dtQueryFilter const* filter : {_settings.filter, _settings.startFilter})
    {
        if (!filter)
            continue;

        place = PlaceNear(_query, *filter, at);
        if (place.ref && std::fabs(place.pos[1] - at[1]) <= JumpArc::LANDING_HIGH)
            return place;
    }

    place.ref = 0;
    return place;
}

Walk MeshFloor::WalkToGoal()
{
    Walk walk;
    walk.polygon = _start.ref;
    CornerPath::Place const start = WalkStart();
    if (!start.ref || (_radius <= 0.0f && !_goal.ref))
        return walk;

    CornerPath::Answer answer;
    if (_radius > 0.0f)
    {
        CornerPath::Region region;
        ToMesh(_centre, region.centre);
        region.greatest = _radius;
        region.below = region.above = REGION_BAND;
        answer = CornerPath::FindRegion(_mesh, _settings, start, region, &_pieces, _rims);
    }
    else
        answer = CornerPath::FindPath(_mesh, _settings, start, _goal, &_pieces, _rims);

    if (answer.status != CornerPath::Status::FOUND || answer.points.empty())
        return walk;

    walk.found = true;
    walk.yards = static_cast<float>(answer.mapLength);
    walk.cost = static_cast<float>(answer.cost);
    walk.end = FromMesh(answer.points.back().pos);

    // A target on a pillar of its own is reached at the region's edge alone.
    dtPolyRef const end = answer.polys.back();
    if (!_goal.ref || !_pieces.Reaches(end, _goal.ref))
    {
        _goal.ref = end;
        std::copy_n(answer.points.back().pos, 3, _goal.pos);
        _within = 0.0f;
    }

    return walk;
}

Line MeshFloor::LineFrom(float angle, float yards)
{
    if (!_start.ref)
        return {0.0f, _from, true};

    // From dry floor the line ends at the shore: a way into water costs its entry, which a line does not count, and out
    // of water a unit climbs.
    dtQueryFilter floor = *_settings.filter;
    if (!Wet(_start.ref))
        floor.setExcludeFlags(floor.getExcludeFlags() | _settings.waterFlags);

    // The game's x is Detour's z
    Straight::Step const step = Straight::Walk(_query, floor, _start, std::sin(angle), std::cos(angle), yards);
    // Over more polygons than one line lists nothing is known; such a line has no end to jump from.
    if (step.ground != Straight::Ground::FLOOR)
        return {0.0f, _from, false};

    return {step.yards, FromMesh(step.end), step.yards < yards - LINE_SHORT};
}

Point MeshFloor::OnPolygon(uint64 polygon, Point const& point)
{
    float at[3];
    float on[3];
    ToMesh(point, at);
    if (dtStatusFailed(_query.closestPointOnPoly(polygon, at, on, nullptr)))
        return {NOWHERE, NOWHERE, NOWHERE};

    return FromMesh(on);
}

bool MeshFloor::Wet(dtPolyRef polygon) const
{
    unsigned short flags = 0;
    return dtStatusSucceed(_mesh.getPolyFlags(polygon, &flags)) && (flags & _settings.waterFlags);
}

// A way to the centre comes into the region where that is a radius from it, and goes on for at least so much. So the
// way less the radius is never too little for the region.
std::vector<float> MeshFloor::CostsToGoal(std::vector<Place> const& places, float most)
{
    std::vector<float> costs(places.size(), NOWHERE);
    if (!_goal.ref || most <= 0.0f)
        return costs;

    std::vector<CornerPath::Place> ends;
    for (Place const& place : places)
    {
        CornerPath::Place& end = ends.emplace_back();
        end.ref = place.polygon;
        ToMesh(place.at, end.pos);
    }

    CornerPath::Settings backwards = _settings;
    backwards.startFilter = nullptr;
    backwards.lakeFilter = nullptr;
    backwards.backwards = true;
    backwards.maxCost = most + _within;
    CornerPath::NearestEnds const reached =
        CornerPath::FindNearestEnds(_mesh, backwards, _goal, ends, ends.size(), backwards.maxCost, &_pieces, _rims);
    bool const fromWater = Wet(_start.ref);
    for (CornerPath::ReachedEnd const& end : reached.ends)
    {
        float const entry =
            !fromWater && Wet(ends[end.end].ref) ? static_cast<float>(_settings.waterEntryPenalty) : 0.0f;
        costs[end.end] = std::max(0.0f, static_cast<float>(end.cost) - _within) + entry;
    }

    return costs;
}

bool MeshFloor::ReachesGoal(uint64 polygon) { return _goal.ref && _pieces.Reaches(polygon, _goal.ref); }

bool MeshFloor::ReachesMainFloor(uint64 polygon) { return _pieces.ReachesMain(polygon); }
}  // namespace Acore::NearMove
