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

#include "RunUpProbe.h"

#include <utility>

#include "JumpFlight.h"
#include "Map.h"
#include "PathGenerator.h"
#include "Unit.h"

namespace Acore::NearMove
{
namespace
{
// Nearer than this the unit is at the take-off
constexpr float AT_TAKEOFF = 0.1f;
}  // namespace

RunUpArcs::RunUpArcs(Unit const& unit, float speed, std::optional<Point> const& goal)
    : _probe(*unit.GetMap(), unit.GetPhaseMask(), unit.GetCollisionHeight()),
      _query(unit.GetMap()->GetMapCollisionData().GetMMapData().GetNavMeshQuery()),
      _toGoal(goal.has_value())
{
    Point const from{unit.GetPositionX(), unit.GetPositionY(), unit.GetPositionZ()};
    _question.body = JumpArc::QuestionOf(unit, from, unit.GetOrientation(), speed, JumpArc::Takeoff::Jump, 0.0f);
    _question.body.stopAtContact = true;
    _question.goal = goal.value_or(from);
    _question.health = unit.GetHealthPct() / 100.0f;
    if (_query)
        _floor.emplace(*unit.GetMap(), *_query, PathGenerator(&unit).GetFilter(), _question);
}

RunUpArc RunUpArcs::Ask(RunUp const& runUp)
{
    RunUpArc told;
    if (!_floor || !_floor->Known())
        return told;

    JumpArc::Question takeoff = _question.body;
    takeoff.from =
        TakeoffAt(_question.body, runUp.angle, runUp.yards < AT_TAKEOFF ? 0.0f : runUp.yards, runUp.floorZ, _probe);
    takeoff.angle = runUp.angle;
    takeoff.how = runUp.how;
    takeoff.damageLimit = runUp.damageOfHealth * _question.health;
    told.answer = JumpArc::Ask(takeoff, _probe, JumpArc::MeshPlaces(_probe, _query, _floor->Filter()));
    JumpArc::Trajectory& arc = told.answer.arc;
    // One without a segment lands where it starts
    if (told.answer.block != JumpArc::Block::None || arc.segments.empty())
        return told;

    MeshFloor& floor = _floor->Get();
    uint64 const polygon = told.answer.polygon;
    told.lands = LandsOn(told.answer, floor.OnPolygon(polygon, arc.landing));
    told.leadsOn = told.lands && (_toGoal ? floor.ReachesGoal(polygon) : floor.ReachesMainFloor(polygon));
    arc = JumpArc::AfterWalk(_question.body.from, _question.body.speed, std::move(arc));
    told.seconds = SecondsOf(arc);
    told.damageOfHealth = _question.health > 0.0f ? told.answer.damage / _question.health : 0.0f;
    return told;
}
}  // namespace Acore::NearMove
