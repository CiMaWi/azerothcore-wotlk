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

#include "JumpProbe.h"
#include "Map.h"
#include "MapFloor.h"
#include "MotionMaster.h"
#include "PathGenerator.h"
#include "ScriptMgr.h"
#include "Unit.h"
#include "World.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <string_view>
#include <utility>

namespace Acore::JumpArc
{
namespace
{
constexpr float WALL_BACKOFF = 0.3f;  // a hit is told this far before the surface

// The core's lookups tell "no height" by more than one value.
float Normalized(float height)
{
    return height > INVALID_HEIGHT ? height : NO_HEIGHT;
}

// Whether a connection's end is a place to swim in: the liquid over the bed below it. The end may lie a little under
// the true floor.
bool IsWater(MapProbe const& probe, Point const& at)
{
    float const from = at.z + FLOOR_SEARCH_MARGIN;
    float const bed = probe.FloorZ(at.x, at.y, from, std::max(0.0f, from - probe.MinZ(at.x, at.y)));
    return bed > NO_HEIGHT && probe.LiquidZ(at.x, at.y, bed) > NO_HEIGHT;
}

// Of a small step no water is asked
Connection ConnectionOf(Unit const& unit, Point const& from, Point const& to)
{
    Connection connection{from, to};
    if (HowToCross(std::hypot(to.x - from.x, to.y - from.y), to.z - from.z, unit.GetSpeed(MOVE_RUN)).how ==
        Crossing::Walk)
        return connection;

    MapProbe const probe(*unit.GetMap(), unit.GetPhaseMask(), unit.GetCollisionHeight());
    connection.fromWater = IsWater(probe, from);
    connection.intoWater = IsWater(probe, to);
    return connection;
}

// The unit's body thrown at this speed, whatever the landing costs
Launch ThrowOf(Unit const& unit, Point const& from, Point const& velocity)
{
    float const anyDamage = std::numeric_limits<float>::infinity();
    Launch launch = LaunchOf(QuestionOf(unit, from, 0.0f, 0.0f, Takeoff::Jump, anyDamage));
    launch.velocity = velocity;
    return launch;
}

bool IsBotSideOnFoot(Unit const& unit)
{
    return PathGenerator::IsBotOrItsCreature(&unit) && !unit.IsFlying() && !unit.GetTransport() && !unit.GetVehicle();
}
}  // namespace

void (*AskTimeHook)(char const* what, uint64 nanoseconds) = nullptr;

AskTimer::AskTimer(char const* what) : _what(what)
{
    if (AskTimeHook)
        _began = std::chrono::steady_clock::now();
}

AskTimer::~AskTimer()
{
    if (!AskTimeHook)
        return;

    auto const took = std::chrono::steady_clock::now() - _began;
    AskTimeHook(_what, uint64(std::chrono::duration_cast<std::chrono::nanoseconds>(took).count()));
}

bool MapProbe::RayHit(Point const& from, Point const& to, Point& hit) const
{
    MapCollisionData const& collision = _map.GetMapCollisionData();
    Point nearest = to;
    Point met;
    bool found = false;
    if (collision.GetStaticTree().GetObjectHitPos(from.x, from.y, from.z, nearest.x, nearest.y, nearest.z, met.x, met.y,
                                                  met.z, -WALL_BACKOFF))
    {
        nearest = met;
        found = true;
    }

    // An object behind the static hit does not matter, so the second ray ends there.
    if (collision.GetDynamicTree().GetObjectHitPos(_phaseMask, from.x, from.y, from.z, nearest.x, nearest.y, nearest.z,
                                                   met.x, met.y, met.z, -WALL_BACKOFF))
    {
        nearest = met;
        found = true;
    }

    if (found)
        hit = nearest;

    return found;
}

float MapProbe::TerrainZ(float x, float y) const
{
    return Normalized(_map.GetGridHeight(x, y));
}

float MapProbe::FloorZ(float x, float y, float zFrom, float maxSearch) const
{
    return Normalized(_map.GetHeight(_phaseMask, x, y, zFrom, true, maxSearch));
}

float MapProbe::LiquidZ(float x, float y, float z) const
{
    LiquidData const liquid = _map.GetLiquidData(_phaseMask, x, y, z, _collisionHeight, {});
    return (liquid.Status & MAP_LIQUID_STATUS_SWIMMING) ? liquid.Level : NO_HEIGHT;
}

float MapProbe::MinZ(float x, float y) const
{
    return _map.GetMinHeight(x, y);
}

bool MapProbe::Burns(Point const& point) const
{
    LiquidData const liquid = _map.GetLiquidData(_phaseMask, point.x, point.y, point.z, _collisionHeight, {});
    return (liquid.Status & MAP_LIQUID_STATUS_IN_CONTACT) &&
           (liquid.Flags & (MAP_LIQUID_TYPE_MAGMA | MAP_LIQUID_TYPE_SLIME));
}

uint64 MeshPlaces::PolygonAt(Point const& point) const
{
    // NAV_MAGMA stands for both, as in PathGenerator::GetNavTerrain.
    if (!(_filter.getIncludeFlags() & NAV_MAGMA) && _probe.Burns(point))
        return 0;

    return _query ? PathGenerator::FloorPolygon(*_query, _filter, G3D::Vector3(point.x, point.y, point.z)) : 0;
}

Question QuestionOf(Unit const& unit, Point const& from, float angle, float speed, Takeoff how, float damageLimit)
{
    bool const slowFall = unit.HasFeatherFallAura() || unit.HasHoverAura();
    Question question;
    question.from = from;
    question.angle = angle;
    question.speed = speed;
    question.how = how;
    question.damageLimit = damageLimit;
    question.damageRate = sWorld->getRate(RATE_DAMAGE_FALL);
    question.safeFall = unit.GetTotalAuraModifier(SPELL_AURA_SAFE_FALL);
    // Player::HandleFall's rules; no other unit takes fall damage.
    question.harmlessFall = slowFall || !unit.IsPlayer() || unit.HasFlyAura() ||
                            unit.IsImmunedToDamageOrSchool(SPELL_SCHOOL_MASK_NORMAL);
    question.terminalVelocity = slowFall ? SAFE_FALL_TERMINAL_VELOCITY : TERMINAL_VELOCITY;
    question.collisionHeight = unit.GetCollisionHeight();
    // The bounding radius is the model's collision radius the client uses.
    question.stepHeight = unit.GetBoundaryRadius() * STEP_HEIGHT_PER_RADIUS;
    question.hoverHeight = unit.GetHoverHeight();
    question.waterWalking = unit.HasWaterWalkAura();
    return question;
}

Answer Ask(Unit const& unit, Question const& question)
{
    Map& map = *unit.GetMap();
    PathGenerator const path(&unit);
    MapProbe const probe(map, unit.GetPhaseMask(), question.collisionHeight);
    MeshPlaces const places(probe, map.GetMapCollisionData().GetMMapData().GetNavMeshQuery(), path.GetFilter());
    return Ask(question, probe, places);
}

Trajectory FallFrom(Unit const& unit, Point const& velocity)
{
    return FallFrom(unit, {unit.GetPositionX(), unit.GetPositionY(), unit.GetPositionZ()}, velocity);
}

Trajectory FallFrom(Unit const& unit, Point const& from, Point const& velocity)
{
    Launch const launch = ThrowOf(unit, from, velocity);
    return Sweep(launch, MapProbe(*unit.GetMap(), unit.GetPhaseMask(), launch.collisionHeight));
}

bool IsKnockedOntoArc(Unit const& unit)
{
    MovementGeneratorType const held = unit.GetMotionMaster()->GetMotionSlotType(MOTION_SLOT_CONTROLLED);
    return !unit.GetTransport() && !unit.GetVehicle() && !unit.IsFlying() && held != FLEEING_MOTION_TYPE &&
           held != CONFUSED_MOTION_TYPE;
}

Knock KnockFrom(Unit const& unit, Point const& velocity)
{
    Map& map = *unit.GetMap();
    Point const from{unit.GetPositionX(), unit.GetPositionY(), unit.GetPositionZ()};
    Launch const launch = ThrowOf(unit, from, velocity);
    MapProbe const probe(map, unit.GetPhaseMask(), launch.collisionHeight);
    dtNavMeshQuery const* const query = map.GetMapCollisionData().GetMMapData().GetNavMeshQuery();
    return ThrowOff(launch, probe, [&](Point const& landing)
    {
        if (!query)
            return true;

        PathGenerator const path(&unit);
        if (path.IsCornerUnit())
        {
            NearMove::Question back;
            back.body.from = from;
            back.goal = from;
            NearMove::MapFloor floor(map, *query, path.GetFilter(), back);
            if (floor.Known())
            {
                uint64 const polygon = MeshPlaces(probe, query, floor.Filter()).PolygonAt(landing);
                return polygon && (floor.Get().ReachesGoal(polygon) || floor.Get().ReachesMainFloor(polygon));
            }
        }

        return MeshPlaces(probe, query, path.GetFilter()).PolygonAt(landing) != 0;
    });
}

bool CrossesByArc(Unit const& unit)
{
    return IsBotSideOnFoot(unit) && !unit.GetMotionMaster()->GetMotionSlot(MOTION_SLOT_CONTROLLED);
}

bool IsWalkedOver(Unit const& unit, Point const& from, Point const& to)
{
    Connection const connection = ConnectionOf(unit, from, to);
    return HowToCross(std::hypot(to.x - from.x, to.y - from.y), to.z - from.z, unit.GetSpeed(MOVE_RUN),
                      connection.fromWater, connection.intoWater).how == Crossing::Walk;
}

CrossingChoice Cross(Unit const& unit, Point const& to, bool jumpLink)
{
    AskTimer const timer("jump arc");
    Point const from{unit.GetPositionX(), unit.GetPositionY(), unit.GetPositionZ()};
    Connection connection = ConnectionOf(unit, from, to);
    connection.jumpLink = jumpLink;
    // The search weighed no fall damage, so only a landing that kills is none
    float const spareHealth = unit.GetHealth() > 1 ? static_cast<float>(unit.GetHealth() - 1) : 0.0f;
    float const damageLimit = spareHealth / static_cast<float>(unit.GetMaxHealth());
    float const angle = unit.GetAngle(to.x, to.y);
    float const fullSpeed = unit.IsPlayer() ? playerBaseMoveSpeed[MOVE_RUN] : baseMoveSpeed[MOVE_RUN];
    return ChooseCrossing(connection, unit.GetSpeed(MOVE_RUN), fullSpeed, [&](Takeoff how, float speed)
                          { return Ask(unit, QuestionOf(unit, from, angle, speed, how, damageLimit)); });
}

CrossingChoice Cross(Unit const& unit, Point const& to, Question const& takeoff)
{
    AskTimer const timer("jump arc");
    float const speed = unit.GetSpeed(MOVE_RUN);
    Question question = takeoff;
    question.from = {unit.GetPositionX(), unit.GetPositionY(), unit.GetPositionZ()};
    question.speed = std::min(takeoff.speed, speed);
    Answer answer = Ask(unit, question);
    if (LandsAt({question.from, to}, answer))
        return {CrossingStep::Fly, "none", std::move(answer)};

    if (speed < takeoff.speed)
        return {CrossingStep::Wait, "too_slow", {}};

    return {CrossingStep::Refuse, answer.block == Block::None ? "elsewhere" : BlockName(answer.block), {}};
}

bool TakeOff(Unit& unit, CrossingChoice const& choice, char const* asker)
{
    if (!unit.GetMotionMaster()->MoveArc(choice.answer.arc))
        return false;

    sScriptMgr->OnUnitArcTakeoff(&unit, choice.answer, asker);
    return true;
}

void NoteGlide(Unit& unit, Point const& to, CrossingChoice const& choice)
{
    if (std::string_view(choice.why) != "walk")
        sScriptMgr->OnUnitGlide(&unit, {unit.GetPositionX(), unit.GetPositionY(), unit.GetPositionZ()}, to, choice.why);
}

void NoteGlides(Unit& unit, std::vector<G3D::Vector3> const& way, PathStretches::Stretches const& stretches,
                std::size_t count, char const* why)
{
    if (stretches.empty() || !IsBotSideOnFoot(unit))
        return;

    for (PathStretches::Stretch const& stretch : stretches)
    {
        if (stretch.kind != PathStretches::StretchKind::Connection || stretch.to >= count)
            continue;

        Point const from{way[stretch.from].x, way[stretch.from].y, way[stretch.from].z};
        Point const to{way[stretch.to].x, way[stretch.to].y, way[stretch.to].z};
        if (!IsWalkedOver(unit, from, to))
            sScriptMgr->OnUnitGlide(&unit, from, to, why);
    }
}
}  // namespace Acore::JumpArc
