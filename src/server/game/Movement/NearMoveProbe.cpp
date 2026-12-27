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

#include "NearMoveProbe.h"

#include <cmath>
#include <limits>
#include <string_view>
#include <utility>

#include "JumpProbe.h"
#include "Map.h"
#include "NearMoveFloor.h"
#include "PathGenerator.h"
#include "Unit.h"

namespace Acore::NearMove
{
static_assert(PLACE_REACH == CORNER_PATH_PLACE_YARDS);

namespace
{
Answer JustWalk()
{
    Answer answer;
    answer.kind = Kind::Walk;
    return answer;
}
}  // namespace

Answer Ask(Unit const& unit, Point const& goal, float goalRadius, float price, float damageOfHealth,
           std::optional<float> way)
{
    JumpArc::AskTimer const timer("jump near");
    Map& map = *unit.GetMap();
    dtNavMeshQuery const* query = map.GetMapCollisionData().GetMMapData().GetNavMeshQuery();
    if (!query || unit.GetTransport() || unit.GetVehicle() || unit.IsFlying())
        return JustWalk();

    Question question;
    Point const from{unit.GetPositionX(), unit.GetPositionY(), unit.GetPositionZ()};
    question.body =
        JumpArc::QuestionOf(unit, from, unit.GetOrientation(), unit.GetSpeed(MOVE_RUN), JumpArc::Takeoff::Jump, 0.0f);
    question.goal = goal;
    question.goalRadius = goalRadius;
    question.price = price;
    question.health = unit.GetHealthPct() / 100.0f;
    question.damageOfHealth = damageOfHealth;
    question.way = way;
    PathGenerator const path(&unit);
    return Ask(map, unit.GetPhaseMask(), *query, path.GetFilter(), question);
}

Answer Ask(Map& map, uint32 phaseMask, dtNavMeshQuery const& query, dtQueryFilter const& filter,
           Question const& question)
{
    MMAP::MeshTables const* tables = map.GetMapCollisionData().GetMMapData().GetMeshTables();
    JumpArc::MapProbe const probe(map, phaseMask, question.body.collisionHeight);
    Point const& from = question.body.from;
    if (!tables || probe.LiquidZ(from.x, from.y, from.z) > JumpArc::NO_HEIGHT)
        return JustWalk();

    uint16 const all = tables->floors.KindsOf(filter);
    std::optional<uint16> kinds = PathGenerator::KindsAround(map, query, all, {from.x, from.y, from.z});
    // From a top that moved only a jump leads down: its own polygons lie elsewhere, so the floor is the goal's.
    if (!kinds)
        kinds = PathGenerator::KindsAround(map, query, all, {question.goal.x, question.goal.y, question.goal.z});

    if (!kinds)
        return JustWalk();

    dtQueryFilter floorFilter = filter;
    tables->floors.SetFlags(*kinds, floorFilter);
    // A bot may stand on steep ground and walks off it.
    dtQueryFilter startFilter = filter;
    tables->floors.SetFlags(*kinds | NAV_GROUND_STEEP, startFilter);

    CornerPath::Settings settings;
    settings.filter = &floorFilter;
    settings.startFilter = &startFilter;
    settings.waterFlags = NAV_WATER;
    settings.waterEntryPenalty = CORNER_PATH_WATER_ENTRY_YARDS;
    settings.maxNodes = CORNER_PATH_MAX_NODES;
    MeshFloor floor(*query.getAttachedNavMesh(), query, settings, tables->Floor(*kinds), &tables->rims, question);
    return Choose(question, floor, probe, JumpArc::MeshPlaces(probe, &query, floorFilter));
}

std::optional<JumpWay> WayOver(Unit const& unit, Answer const& answer)
{
    if (answer.kind != Kind::Jump)
        return std::nullopt;

    // Nearer than this the unit is at the take-off
    constexpr float AT_TAKEOFF = 0.1f;
    Point const& from = answer.takeoff.from;
    Point const& landing = answer.arc.arc.landing;
    JumpWay way;
    way.points.emplace_back(unit.GetPositionX(), unit.GetPositionY(), unit.GetPositionZ());
    if (unit.GetExactDist2d(from.x, from.y) > AT_TAKEOFF)
    {
        PathGenerator path(&unit);
        path.SetCaller(CornerPath::Caller::PointOrder);
        if (!path.CalculatePath(from.x, from.y, from.z) || (path.GetPathType() & PATHFIND_NOPATH) ||
            path.GetPath().size() < 2 || !path.GetStretches().empty())
            return std::nullopt;

        // The search puts the first point on the floor. A unit between two points of a way can be a yard off it, and
        // the point generator walks no way that starts elsewhere
        G3D::Vector3 const here = way.points.front();
        way.points = path.GetPath();
        way.points.front() = here;
    }
    else if (JumpArc::Cross(unit, landing, answer.takeoff).step == JumpArc::CrossingStep::Refuse)
        return std::nullopt;  // the answer's take-off lies on the mesh, the unit perhaps not

    uint32 const takeoff = static_cast<uint32>(way.points.size() - 1);
    way.points.emplace_back(landing.x, landing.y, landing.z);
    way.stretches = {{takeoff, takeoff + 1, PathStretches::StretchKind::Connection, true}};
    return way;
}

WayCrossingChoice CrossWay(Unit const& unit, Movement::PointsArray const& way,
                           PathStretches::Stretches const& stretches, bool newThere)
{
    using JumpArc::CrossingStep;

    G3D::Vector3 const& end = way[stretches.front().to];
    WayCrossingChoice choice{JumpArc::Cross(unit, {end.x, end.y, end.z}, stretches.front().jumpLink)};
    CrossingStep const step = choice.crossing.step;
    if (std::string_view(choice.crossing.why) == "walk" || (!newThere && step != CrossingStep::Refuse))
        return choice;

    Ahead const ahead = AheadOf(way, stretches);
    float yards = std::numeric_limits<float>::infinity();
    if (step == CrossingStep::Fly)
        yards = YardsOf(choice.crossing.answer.arc, unit.GetSpeed(MOVE_RUN)) + ahead.yards;
    else if (step == CrossingStep::AsToday)
        yards = unit.GetExactDist2d(end.x, end.y) + ahead.yards;

    Answer answer = Ask(unit, ahead.goal, 0.0f, unit.IsInCombat() ? PRICE_FIGHT : PRICE_CALM, DAMAGE_OF_HEALTH, yards);
    if (answer.kind == Kind::Jump)
        choice = {{CrossingStep::Fly, "none", std::move(answer.arc)}, true};

    return choice;
}
}  // namespace Acore::NearMove
