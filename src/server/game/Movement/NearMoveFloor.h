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

#ifndef ACORE_NEARMOVEFLOOR_H
#define ACORE_NEARMOVEFLOOR_H

#include "CornerPath.h"
#include "NearMove.h"

// The near move's floor on a Detour mesh, by the searches every unit walks by. No game types, so the selftest compiles
// it; NearMoveProbe.h makes it for a unit.
namespace Acore::NearMove
{
// How far from the floor a walk may start and end, as every path search's (PathGenerator.h, CORNER_PATH_PLACE_YARDS)
constexpr float PLACE_REACH = 7.0f;
// How far its start may lie beside the floor on the map: that search's box
constexpr float PLACE_BESIDE = 3.0f;
// A goal's region reaches so far over and under it
constexpr float REGION_BAND = 6.0f;

// The question's unit and goal on the mesh. It refers to all that it is made from and serves one question.
class MeshFloor : public Floor
{
public:
    // settings: a path search's, for a filter the pieces are built for; its startFilter's polygons are places to walk
    // from too. rims: may be null.
    MeshFloor(dtNavMesh const& mesh, dtNavMeshQuery const& query, CornerPath::Settings const& settings,
              CornerPath::Pieces const& pieces, CornerPath::Rims const* rims, Question const& question);

    Walk WalkToGoal() override;
    Line LineFrom(float angle, float yards) override;
    Point OnPolygon(uint64 polygon, Point const& point) override;
    std::vector<float> CostsToGoal(std::vector<Place> const& places, float most) override;
    bool ReachesGoal(uint64 polygon) override;
    bool ReachesMainFloor(uint64 polygon) override;

private:
    // Where the walk starts: on the unit's own polygon, or on one beside it that is no more than a step off
    CornerPath::Place WalkStart() const;
    bool Wet(dtPolyRef polygon) const;

    dtNavMesh const& _mesh;
    dtNavMeshQuery const& _query;
    CornerPath::Settings const& _settings;
    CornerPath::Pieces const& _pieces;
    CornerPath::Rims const* _rims;
    Point _from;
    Point _centre;
    float _radius;
    CornerPath::Place _start;  // the unit's own polygon; ref 0: none
    // What the walks on from the landings are measured to, and how much nearer the region begins
    CornerPath::Place _goal;
    float _within = 0.0f;
};
}  // namespace Acore::NearMove

#endif
