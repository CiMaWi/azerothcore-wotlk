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

#include "MotionMaster.h"
#include "ConfusedMovementGenerator.h"
#include "Creature.h"
#include "CreatureAISelector.h"
#include "EscortMovementGenerator.h"
#include "FleeingMovementGenerator.h"
#include "FormationMovementGenerator.h"
#include "GameTime.h"
#include "HomeMovementGenerator.h"
#include "IdleMovementGenerator.h"
#include "JumpMovementGenerator.h"
#include "JumpProbe.h"
#include "Log.h"
#include "MoveSpline.h"
#include "MoveSplineInit.h"
#include "NearMove.h"
#include "Player.h"
#include "PointMovementGenerator.h"
#include "RandomMovementGenerator.h"
#include "TargetedMovementGenerator.h"
#include "WaypointMgr.h"
#include "WaypointMovementGenerator.h"
#include "SmartScriptMgr.h"
#include <cmath>
#include <utility>

inline MovementGenerator* GetIdleMovementGenerator()
{
    return sMovementGeneratorRegistry->GetRegistryItem(IDLE_MOTION_TYPE)->Create();
}

 // ---- ChaseRange ---- //

ChaseRange::ChaseRange(float range) : MinRange(range > CONTACT_DISTANCE ? 0 : range - CONTACT_DISTANCE), MinTolerance(range), MaxRange(range + CONTACT_DISTANCE), MaxTolerance(range) { }
ChaseRange::ChaseRange(float _minRange, float _maxRange) : MinRange(_minRange), MinTolerance(std::min(_minRange + CONTACT_DISTANCE, (_minRange + _maxRange) / 2)), MaxRange(_maxRange), MaxTolerance(std::max(_maxRange - CONTACT_DISTANCE, MinTolerance)) { }
ChaseRange::ChaseRange(float _minRange, float _minTolerance, float _maxTolerance, float _maxRange) : MinRange(_minRange), MinTolerance(_minTolerance), MaxRange(_maxRange), MaxTolerance(_maxTolerance) { }

// ---- ChaseAngle ---- //

ChaseAngle::ChaseAngle(float angle, float _tolerance/* = M_PI_4*/) : RelativeAngle(Position::NormalizeOrientation(angle)), Tolerance(_tolerance) { }

float ChaseAngle::UpperBound() const
{
    return Position::NormalizeOrientation(RelativeAngle + Tolerance);
}

float ChaseAngle::LowerBound() const
{
    return Position::NormalizeOrientation(RelativeAngle - Tolerance);
}

bool ChaseAngle::IsAngleOkay(float relativeAngle) const
{
    float const diff = std::abs(relativeAngle - RelativeAngle);

    return (std::min(diff, float(2 * M_PI) - diff) <= Tolerance);
}

inline bool isStatic(MovementGenerator* movement)
{
    return (movement == GetIdleMovementGenerator());
}

void MotionMaster::Initialize()
{
    // clear ALL movement generators (including default)
    while (!empty())
    {
        MovementGenerator* curr = top();
        pop();
        if (curr) DirectDelete(curr);
    }

    InitDefault();
}

// set new default movement generator
void MotionMaster::InitDefault()
{
    Mutate(FactorySelector::SelectMovementGenerator(_owner), MOTION_SLOT_IDLE);
}

MotionMaster::~MotionMaster()
{
    // clear ALL movement generators (including default)
    while (!empty())
    {
        MovementGenerator* curr = top();
        pop();
        if (curr && !isStatic(curr))
            delete curr;    // Skip finalizing on delete, it might launch new movement
    }

    delete _controlHeld;
}

void MotionMaster::UpdateMotion(uint32 diff)
{
    if (!_owner)
        return;

    ASSERT(!empty());

    _cleanFlag |= MMCF_INUSE;

    _cleanFlag |= MMCF_UPDATE;
    if (!top()->Update(_owner, diff))
    {
        _cleanFlag &= ~MMCF_UPDATE;
        MovementExpired();
    }
    else
        _cleanFlag &= ~MMCF_UPDATE;

    if (_expList)
    {
        for (std::size_t i = 0; i < _expList->size(); ++i)
        {
            MovementGenerator* mg = (*_expList)[i];
            DirectDelete(mg);
        }

        delete _expList;
        _expList = nullptr;

        if (empty())
            Initialize();
        else if (needInitTop())
            InitTop();
        else if (_cleanFlag & MMCF_RESET)
            top()->Reset(_owner);

        _cleanFlag &= ~MMCF_RESET;
    }

    _cleanFlag &= ~MMCF_INUSE;

    // Held back in the air (HoldRoot, which holds it again if the unit still is there)
    if (_rootHeld && _owner->movespline->Finalized())
        _owner->SendMoveRoot(true);

    if (_controlHeld)
        StartHeldControl();
}

void MotionMaster::DirectClean(bool reset)
{
    while (size() > 1)
    {
        MovementGenerator* curr = top();
        pop();
        if (curr) DirectDelete(curr);
    }

    if (empty())
        return;

    if (needInitTop())
        InitTop();
    else if (reset)
        top()->Reset(_owner);
}

void MotionMaster::DelayedClean()
{
    while (size() > 1)
    {
        MovementGenerator* curr = top();
        pop();
        if (curr) DelayedDelete(curr);
    }
}

void MotionMaster::DirectExpire(bool reset)
{
    if (size() > 1)
    {
        MovementGenerator* curr = top();
        pop();
        if (curr) DirectDelete(curr);
    }

    while (!empty() && !top())
        --_top;

    if (empty())
        Initialize();
    else if (needInitTop())
        InitTop();
    else if (reset)
        top()->Reset(_owner);
}

void MotionMaster::DelayedExpire()
{
    if (size() > 1)
    {
        MovementGenerator* curr = top();
        pop();
        if (curr) DelayedDelete(curr);
    }

    while (!empty() && !top())
        --_top;
}

void MotionMaster::DirectExpireSlot(MovementSlot slot, bool reset)
{
    if (size() > 1)
    {
        MovementGenerator* curr = Impl[slot];

        // pussywizard: clear slot AND decrease top immediately to avoid crashes when referencing null top in DirectDelete
        Impl[slot] = nullptr;
        while (!empty() && !top())
            --_top;

        if (curr) DirectDelete(curr);
    }

    while (!empty() && !top())
        --_top;

    if (empty())
        Initialize();
    else if (needInitTop())
        InitTop();
    else if (reset)
        top()->Reset(_owner);
}

void MotionMaster::ExpireBelowArc()
{
    MovementGenerator* const curr = Impl[MOTION_SLOT_ACTIVE];
    if (!curr)
        return;

    Impl[MOTION_SLOT_ACTIVE] = nullptr;
    if (_cleanFlag & MMCF_UPDATE)
        DelayedDelete(curr);
    else
        DirectDelete(curr);
}

void MotionMaster::CleanBelowArc()
{
    // A Finalize may give the slot a new order, which goes too, as in DirectClean
    while (Impl[MOTION_SLOT_ACTIVE])
        ExpireBelowArc();
}

void MotionMaster::MoveIdle()
{
    //! Should be preceded by MovementExpired or Clear if there's an overlying movementgenerator active
    if (empty() || !isStatic(top()))
        Mutate(GetIdleMovementGenerator(), MOTION_SLOT_IDLE);
}

/**
 * @brief Enable a random movement in desired range around the unit. Doesn't work with UNIT_FLAG_DISABLE_MOVE
 */
void MotionMaster::MoveRandom(float wanderDistance)
{
    if (_owner->HasUnitFlag(UNIT_FLAG_DISABLE_MOVE))
        return;

    if (_owner->IsCreature())
    {
        LOG_DEBUG("movement.motionmaster", "Creature ({}) start moving random", _owner->GetGUID().ToString());
        Mutate(new RandomMovementGenerator<Creature>(wanderDistance), MOTION_SLOT_IDLE);
    }
}

/**
 * @brief The unit will return this initial position (owner for pets and summoned creatures). Doesn't work with UNIT_FLAG_DISABLE_MOVE
 *
 * @param walk The unit will run by default, but you can set it to walk
 */
void MotionMaster::MoveTargetedHome(bool walk /*= false*/)
{
    Clear(false);

    if (_owner->IsCreature() && !_owner->ToCreature()->GetCharmerOrOwnerGUID())
    {
        LOG_DEBUG("movement.motionmaster", "Creature ({}) targeted home", _owner->GetGUID().ToString());
        Mutate(new HomeMovementGenerator<Creature>(walk), MOTION_SLOT_ACTIVE);
    }
    else if (_owner->IsCreature() && _owner->ToCreature()->GetCharmerOrOwnerGUID())
    {
        _owner->ClearUnitState(UNIT_STATE_EVADE);

        if (_owner->HasUnitFlag(UNIT_FLAG_DISABLE_MOVE))
            return;

        LOG_DEBUG("movement.motionmaster", "Pet or controlled creature ({}) targeting home", _owner->GetGUID().ToString());
        Unit* target = _owner->ToCreature()->GetCharmerOrOwner();
        if (target)
        {
            LOG_DEBUG("movement.motionmaster", "Following {} ({})", target->IsPlayer() ? "player" : "creature", target->GetGUID().ToString());
            Mutate(new FollowMovementGenerator<Creature>(target, PET_FOLLOW_DIST, _owner->GetFollowAngle(), true, true), MOTION_SLOT_ACTIVE);
        }
    }
    else
    {
        LOG_ERROR("movement.motionmaster", "Player ({}) attempt targeted home", _owner->GetGUID().ToString());
    }
}

/**
 * @brief Enable the confusion movement. Doesn't work with UNIT_FLAG_DISABLE_MOVE
 */
void MotionMaster::MoveConfused()
{
    // Xinef: do not allow to move with UNIT_FLAG_DISABLE_MOVE
    if (_owner->HasUnitFlag(UNIT_FLAG_DISABLE_MOVE))
        return;

    if (_owner->IsPlayer())
    {
        LOG_DEBUG("movement.motionmaster", "Player ({}) move confused", _owner->GetGUID().ToString());
        MoveUncontrolled(new ConfusedMovementGenerator<Player>());
    }
    else
    {
        LOG_DEBUG("movement.motionmaster", "Creature ({}) move confused", _owner->GetGUID().ToString());
        MoveUncontrolled(new ConfusedMovementGenerator<Creature>());
    }
}

/**
 * @brief Force the unit to chase this target. Doesn't work with UNIT_FLAG_DISABLE_MOVE
 */
void MotionMaster::MoveChase(Unit* target, std::optional<ChaseRange> dist, std::optional<ChaseAngle> angle)
{
    // ignore movement request if target not exist
    if (!target || target == _owner || _owner->HasUnitFlag(UNIT_FLAG_DISABLE_MOVE))
        return;

    if (GetCurrentMovementGeneratorType() == CHASE_MOTION_TYPE)
    {
        if (_owner->IsPlayer())
        {
            ChaseMovementGenerator<Player>* gen = (ChaseMovementGenerator<Player>*)top();
            gen->SetOffsetAndAngle(dist, angle);
            gen->SetNewTarget(target);
        }
        else
        {
            ChaseMovementGenerator<Creature>* gen = (ChaseMovementGenerator<Creature>*)top();
            gen->SetOffsetAndAngle(dist, angle);
            gen->SetNewTarget(target);
        }
        return;
    }

    //_owner->ClearUnitState(UNIT_STATE_FOLLOW);
    if (_owner->IsPlayer())
    {
        LOG_DEBUG("movement.motionmaster", "Player ({}) chase to {} ({})",
            _owner->GetGUID().ToString(), target->IsPlayer() ? "player" : "creature", target->GetGUID().ToString());
        Mutate(new ChaseMovementGenerator<Player>(target, dist, angle), MOTION_SLOT_ACTIVE);
    }
    else
    {
        LOG_DEBUG("movement.motionmaster", "Creature ({}) chase to {} ({})",
            _owner->GetGUID().ToString(), target->IsPlayer() ? "player" : "creature", target->GetGUID().ToString());
        Mutate(new ChaseMovementGenerator<Creature>(target, dist, angle), MOTION_SLOT_ACTIVE);
    }
}

void MotionMaster::DistanceYourself(float dist)
{
    if (GetCurrentMovementGeneratorType() == CHASE_MOTION_TYPE)
    {
        if (_owner->IsPlayer())
        {
            ChaseMovementGenerator<Player>* gen = (ChaseMovementGenerator<Player>*)top();
            gen->DistanceYourself((Player*)_owner, dist);
        }
        else
        {
            ChaseMovementGenerator<Creature>* gen = (ChaseMovementGenerator<Creature>*)top();
            gen->DistanceYourself((Creature*)_owner, dist);
        }
        return;
    }
}

void MotionMaster::MoveBackwards(Unit* target, float dist)
{
    if (!target)
    {
        return;
    }

    Position const& pos = target->GetPosition();
    float angle = target->GetAngle(_owner);
    G3D::Vector3 point;
    point.x = pos.m_positionX + dist * cosf(angle);
    point.y = pos.m_positionY + dist * sinf(angle);
    point.z = pos.m_positionZ;

    if (!_owner->GetMap()->CanReachPositionAndGetValidCoords(_owner, point.x, point.y, point.z, true, true))
    {
        return;
    }

    Movement::MoveSplineInit init(_owner);
    init.MoveTo(point.x, point.y, point.z, false);
    init.SetWalk(true);
    init.SetFacing(target);
    init.SetOrientationInversed();
    init.Launch();
}

void MotionMaster::MoveForwards(Unit* target, float dist)
{
    //like movebackwards, but without the inversion
    if (!target)
    {
        return;
    }

    Position const& pos = target->GetPosition();
    float angle = target->GetAngle(_owner);
    G3D::Vector3 point;
    point.x = pos.m_positionX + dist * cosf(angle);
    point.y = pos.m_positionY + dist * sinf(angle);
    point.z = pos.m_positionZ;

    if (!_owner->GetMap()->CanReachPositionAndGetValidCoords(_owner, point.x, point.y, point.z, true, true))
    {
        return;
    }

    Movement::MoveSplineInit init(_owner);
    init.MoveTo(point.x, point.y, point.z, false);
    init.SetFacing(target);
    init.Launch();
}

void MotionMaster::MoveCircleTarget(Unit* target)
{
    if (!target)
    {
        return;
    }

    Position pos;
    if (!target->GetMeleeAttackPoint(_owner, pos))
    {
        return;
    }

    Movement::MoveSplineInit init(_owner);
    init.MoveTo(pos.GetPositionX(), pos.GetPositionY(), pos.GetPositionZ(), false);
    init.SetWalk(true);
    init.SetFacing(target);
    init.Launch();
}

/**
 * @brief The unit will follow this target. Doesn't work with UNIT_FLAG_DISABLE_MOVE
 */
void MotionMaster::MoveFollow(Unit* target, float dist, float angle, MovementSlot slot, bool inheritWalkState, bool inheritSpeed)
{
    // ignore movement request if target not exist
    if (!target || target == _owner || _owner->HasUnitFlag(UNIT_FLAG_DISABLE_MOVE))
    {
        return;
    }

    //_owner->AddUnitState(UNIT_STATE_FOLLOW);
    if (_owner->IsPlayer())
    {
        LOG_DEBUG("movement.motionmaster", "Player ({}) follow to {} ({})",
            _owner->GetGUID().ToString(), target->IsPlayer() ? "player" : "creature", target->GetGUID().ToString());
        Mutate(new FollowMovementGenerator<Player>(target, dist, angle, inheritWalkState, inheritSpeed), slot);
    }
    else
    {
        LOG_DEBUG("movement.motionmaster", "Creature ({}) follow to {} ({})",
            _owner->GetGUID().ToString(), target->IsPlayer() ? "player" : "creature", target->GetGUID().ToString());
        Mutate(new FollowMovementGenerator<Creature>(target, dist, angle, inheritWalkState, inheritSpeed), slot);
    }
}

void MotionMaster::MoveFormation(Unit* leader, float dist, float angle, uint32 point1, uint32 point2)
{
    if (!leader || leader == _owner || _owner->HasUnitFlag(UNIT_FLAG_DISABLE_MOVE))
        return;

    if (!_owner->IsCreature())
        return;

    Mutate(new FormationMovementGenerator(leader, dist, angle, point1, point2), MOTION_SLOT_IDLE);
}

/**
 * @brief The unit will move to a specific point. Doesn't work with UNIT_FLAG_DISABLE_MOVE
 *
 * For transition movement between the ground and the air, use MoveLand or MoveTakeoff instead.
 */
void MotionMaster::MovePoint(uint32 id, float x, float y, float z, ForcedMovement forcedMovement, float speed, float orientation, bool generatePath, bool forceDestination, MovementSlot slot, std::optional<AnimTier> animTier)
{
    if (_owner->HasUnitFlag(UNIT_FLAG_DISABLE_MOVE))
        return;

    if (_owner->IsPlayer())
    {
        LOG_DEBUG("movement.motionmaster", "Player ({}) targeted point (Id: {} X: {} Y: {} Z: {})", _owner->GetGUID().ToString(), id, x, y, z);
        Mutate(new PointMovementGenerator<Player>(id, x, y, z, forcedMovement, speed, orientation, nullptr, generatePath, forceDestination, animTier), slot);
    }
    else
    {
        LOG_DEBUG("movement.motionmaster", "Creature ({}) targeted point (ID: {} X: {} Y: {} Z: {})", _owner->GetGUID().ToString(), id, x, y, z);
        Mutate(new PointMovementGenerator<Creature>(id, x, y, z, forcedMovement, speed, orientation, nullptr, generatePath, forceDestination, animTier), slot);
    }
}

/**
 * @brief The unit will walk a way of the corner search to its end. Doesn't work with UNIT_FLAG_DISABLE_MOVE
 */
void MotionMaster::MoveCornerWay(uint32 id, Movement::PointsArray const& way,
    Acore::PathStretches::Stretches const& stretches, ForcedMovement forcedMovement)
{
    if (_owner->HasUnitFlag(UNIT_FLAG_DISABLE_MOVE) || way.size() < 2)
        return;

    G3D::Vector3 const& end = way.back();
    if (_owner->IsPlayer())
        Mutate(new PointMovementGenerator<Player>(id, end.x, end.y, end.z, forcedMovement, 0.0f, 0.0f, &way, true,
            false, std::nullopt, ObjectGuid::Empty, false, &stretches), MOTION_SLOT_ACTIVE);
    else
        Mutate(new PointMovementGenerator<Creature>(id, end.x, end.y, end.z, forcedMovement, 0.0f, 0.0f, &way, true,
            false, std::nullopt, ObjectGuid::Empty, false, &stretches), MOTION_SLOT_ACTIVE);
}

bool MotionMaster::MoveNear(uint32 id, Acore::NearMove::Answer const& answer)
{
    if (answer.kind != Acore::NearMove::Kind::Jump || !Acore::JumpArc::CrossesByArc(*_owner) ||
        _owner->HasUnitFlag(UNIT_FLAG_DISABLE_MOVE) || _owner->HasUnitState(UNIT_STATE_NOT_MOVE) ||
        _owner->IsRooted() || _owner->IsMovementPreventedByCasting())
        return false;

    // Nearer than this the unit is at the take-off
    constexpr float AT_TAKEOFF = 0.1f;
    Acore::JumpArc::Point const& from = answer.takeoff.from;
    Acore::JumpArc::Point const& landing = answer.arc.arc.landing;
    Movement::PointsArray way{G3D::Vector3(_owner->GetPositionX(), _owner->GetPositionY(), _owner->GetPositionZ())};
    if (_owner->GetExactDist2d(from.x, from.y) > AT_TAKEOFF)
    {
        PathGenerator path(_owner);
        path.SetCaller(Acore::CornerPath::Caller::PointOrder);
        if (!path.CalculatePath(from.x, from.y, from.z) || (path.GetPathType() & PATHFIND_NOPATH) ||
            path.GetPath().size() < 2 || !path.GetStretches().empty())
            return false;

        // The search puts the first point on the floor. A unit between two points of a way can be a yard off it, and
        // the generator walks no way that starts elsewhere
        G3D::Vector3 const here = way.front();
        way = path.GetPath();
        way.front() = here;
    }
    else if (Acore::JumpArc::Cross(*_owner, landing, answer.takeoff).step == Acore::JumpArc::CrossingStep::Refuse)
        return false;  // the answer's take-off lies on the mesh; from the unit's own height the arc may not land there

    uint32 const takeoff = static_cast<uint32>(way.size() - 1);
    way.emplace_back(landing.x, landing.y, landing.z);
    Acore::PathStretches::Stretches const stretches{
        {takeoff, takeoff + 1, Acore::PathStretches::StretchKind::Connection, true}};
    auto const order = [&](auto* generator)
    {
        generator->SetTakeoff(answer.takeoff);
        Mutate(generator, MOTION_SLOT_ACTIVE);
    };
    if (_owner->IsPlayer())
        order(new PointMovementGenerator<Player>(id, landing.x, landing.y, landing.z, FORCED_MOVEMENT_NONE, 0.0f, 0.0f,
            &way, true, false, std::nullopt, ObjectGuid::Empty, false, &stretches));
    else
        order(new PointMovementGenerator<Creature>(id, landing.x, landing.y, landing.z, FORCED_MOVEMENT_NONE, 0.0f,
            0.0f, &way, true, false, std::nullopt, ObjectGuid::Empty, false, &stretches));

    return true;
}

void MotionMaster::MoveSplinePath(Movement::PointsArray* path, ForcedMovement forcedMovement)
{
    // Xinef: do not allow to move with UNIT_FLAG_DISABLE_MOVE
    if (_owner->HasUnitFlag(UNIT_FLAG_DISABLE_MOVE))
        return;

    if (_owner->IsPlayer())
    {
        Mutate(new EscortMovementGenerator<Player>(forcedMovement, path), MOTION_SLOT_ACTIVE);
    }
    else
    {
        Mutate(new EscortMovementGenerator<Creature>(forcedMovement, path), MOTION_SLOT_ACTIVE);
    }
}

void MotionMaster::MovePath(uint32 path_id, ForcedMovement forcedMovement, PathSource pathSource)
{
    WaypointPath const* path;
    switch (pathSource)
    {
        default:
        case PathSource::WAYPOINT_MGR:
            path = sWaypointMgr->GetPath(path_id);
            break;
        case PathSource::SMART_WAYPOINT_MGR:
            path = sSmartWaypointMgr->GetPath(path_id);
            break;
    }

    if (path == nullptr)
    {
        LOG_ERROR("sql.sql", "WaypointMovementGenerator::LoadPath: creature {} ({}) doesn't have waypoint path id: {} pathSource: {}",
            _owner->GetName(), _owner->GetGUID().ToString(), path_id, pathSource);
        return;
    }

    Movement::PointsArray points;
    for (auto const& node : path->Nodes)
    {
        points.push_back(G3D::Vector3(node.X, node.Y, node.Z));
    }

    // pass the new PointsArray* to the appropriate MoveSplinePath function
    MoveSplinePath(&points, forcedMovement);
}

/**
 * @brief Use to move the unit from the air to the ground. Doesn't work with UNIT_FLAG_DISABLE_MOVE
 */
void MotionMaster::MoveLand(uint32 id, Position const& pos, float speed /* = 0.0f*/)
{
    if (_owner->HasUnitFlag(UNIT_FLAG_DISABLE_MOVE))
        return;

    float x, y, z;
    pos.GetPosition(x, y, z);

    LOG_DEBUG("movement.motionmaster", "Creature (Entry: {}) landing point (ID: {} X: {} Y: {} Z: {})", _owner->GetEntry(), id, x, y, z);

    Movement::MoveSplineInit init(_owner);
    init.MoveTo(x, y, z);

    if (speed > 0.0f)
    {
        init.SetVelocity(speed);
    }

    init.SetAnimation(AnimTier::Ground);

    Mutate(new EffectMovementGenerator(init, id), MOTION_SLOT_ACTIVE);
}

/**
 * @brief Use to move the unit from the air to the ground. Doesn't work with UNIT_FLAG_DISABLE_MOVE
 */
void MotionMaster::MoveLand(uint32 id, float x, float y, float z, float speed /* = 0.0f*/)
{
    Position pos = {x, y, z, 0.0f};
    MoveLand(id, pos, speed);
}

/**
 * @brief Use to move the unit from the ground to the air. Doesn't work with UNIT_FLAG_DISABLE_MOVE
 */
void MotionMaster::MoveTakeoff(uint32 id, Position const& pos, float speed /* = 0.0f*/, bool skipAnimation)
{
    if (_owner->HasUnitFlag(UNIT_FLAG_DISABLE_MOVE))
        return;

    float x, y, z;
    pos.GetPosition(x, y, z);

    LOG_DEBUG("movement.motionmaster", "Creature (Entry: {}) landing point (ID: {} X: {} Y: {} Z: {})", _owner->GetEntry(), id, x, y, z);

    Movement::MoveSplineInit init(_owner);
    init.MoveTo(x, y, z);

    if (speed > 0.0f)
        init.SetVelocity(speed);

    if (!skipAnimation)
        init.SetAnimation(AnimTier::Hover);

    Mutate(new EffectMovementGenerator(init, id), MOTION_SLOT_ACTIVE);
}

/**
 * @brief Use to move the unit from the air to the ground. Doesn't work with UNIT_FLAG_DISABLE_MOVE
 */
void MotionMaster::MoveTakeoff(uint32 id, float x, float y, float z, float speed /* = 0.0f*/, bool skipAnimation)
{
    Position pos = {x, y, z, 0.0f};
    MoveTakeoff(id, pos, speed, skipAnimation);
}

void MotionMaster::MoveKnockbackFrom(float srcX, float srcY, float speedXY, float speedZ,
    bool allowClientControlled /*= false*/)
{
    //this function may make players fall below map
    if (!allowClientControlled && _owner->IsPlayer() && _owner->IsClientControlled())
        return;

    if (speedXY <= 0.1f)
        return;

    // Swept from the unit's place in the air, so that it ends on floor; one that leads nowhere leaves the arc as it is
    if (IsArcInFlight())
    {
        float const angle = _owner->GetAngle(srcX, srcY) + float(M_PI);
        Acore::JumpArc::Trajectory const knock =
            Acore::JumpArc::FallFrom(*_owner, {std::cos(angle) * speedXY, std::sin(angle) * speedXY, speedZ});
        if (Acore::JumpArc::Flight::CanFly(knock))
            Mutate(new JumpMovementGenerator(knock, Acore::JumpArc::FlightKind::Fall), MOTION_SLOT_CONTROLLED, true);

        return;
    }

     Position dest = _owner->GetPosition();
    float moveTimeHalf = speedZ / Movement::gravity;
    float dist = 2 * moveTimeHalf * speedXY;
    float max_height = -Movement::computeFallElevation(moveTimeHalf, false, -speedZ);

    // Use a mmap raycast to get a valid destination.
    _owner->MovePositionToFirstCollision(dest, dist, _owner->GetRelativeAngle(srcX, srcY) + float(M_PI));

    Movement::MoveSplineInit init(_owner);
    init.MoveTo(dest.GetPositionX(), dest.GetPositionY(), dest.GetPositionZ());
    init.SetParabolic(max_height, 0);
    init.SetOrientationFixed(true);
    init.SetVelocity(speedXY);

    // Do not mutate an active fleeing/confused movement generator,
    // doing so breaks the movement upon landing from the knockback
    MovementGeneratorType slotType = GetMotionSlotType(MOTION_SLOT_CONTROLLED);
    if (slotType == FLEEING_MOTION_TYPE || slotType == CONFUSED_MOTION_TYPE)
    {
        init.Launch();
        return;
    }

    Mutate(new EffectMovementGenerator(init, 0), MOTION_SLOT_CONTROLLED);
}

/**
 * @brief The unit will jump in a specific direction
 */
void MotionMaster::MoveJumpTo(float angle, float speedXY, float speedZ)
{
    //this function may make players fall below map
    if (_owner->IsPlayer())
        return;

    float x, y, z;

    float moveTimeHalf = speedZ / Movement::gravity;
    float dist = 2 * moveTimeHalf * speedXY;
    _owner->GetClosePoint(x, y, z, _owner->GetObjectSize(), dist, angle);
    MoveJump(x, y, z, speedXY, speedZ);
}

/**
 * @brief The unit will jump to a specific point
 */
void MotionMaster::MoveJump(float x, float y, float z, float speedXY, float speedZ, uint32 id, Unit const* target)
{
    LOG_DEBUG("movement.motionmaster", "Unit ({}) jump to point (X: {} Y: {} Z: {})", _owner->GetGUID().ToString(), x, y, z);

    if (speedXY <= 0.1f)
        return;

    float moveTimeHalf = speedZ / Movement::gravity;
    float max_height = -Movement::computeFallElevation(moveTimeHalf, false, -speedZ);

    Movement::MoveSplineInit init(_owner);
    init.MoveTo(x, y, z);
    init.SetParabolic(max_height, 0);
    init.SetVelocity(speedXY);
    if (target)
        init.SetFacing(target);

    // The same jump, and a fall from its end if that is not on floor; one that leads nowhere leaves the arc as it is
    if (IsArcInFlight())
    {
        Acore::JumpArc::Point const from{_owner->GetPositionX(), _owner->GetPositionY(), _owner->GetPositionZ()};
        Acore::JumpArc::Point const to{x, y, z};
        Acore::JumpArc::Trajectory const arc =
            Acore::JumpArc::CarryThenFall(from, to, Acore::JumpArc::FallFrom(*_owner, to, {}));
        if (Acore::JumpArc::Flight::CanFly(arc))
            Mutate(new JumpMovementGenerator(arc, init, id), MOTION_SLOT_CONTROLLED, true);

        return;
    }

    Mutate(new EffectMovementGenerator(init, id), MOTION_SLOT_CONTROLLED);
}

bool MotionMaster::MoveArc(Acore::JumpArc::Trajectory const& arc)
{
    if (!Acore::JumpArc::Flight::CanFly(arc) || _owner->IsImmobilizedState() || _owner->IsRooted())
        return false;

    if (IsControlledSlotTaken())
        return false;

    Mutate(new JumpMovementGenerator(arc, Acore::JumpArc::ChosenKind(arc)), MOTION_SLOT_CONTROLLED, true);
    return true;
}

bool MotionMaster::IsArcInFlight() const
{
    return _arcOrderNumber && _arcOrderNumber == GetOrderNumber(MOTION_SLOT_CONTROLLED);
}

void MotionMaster::EndArcOnFoot()
{
    if (!IsArcInFlight() || !static_cast<JumpMovementGenerator*>(Impl[MOTION_SLOT_CONTROLLED])->IsOnFoot(_owner))
        return;

    EndArc();
    _owner->StopMoving();
}

bool MotionMaster::IsControlledSlotTaken() const
{
    MovementGenerator* const curr = Impl[MOTION_SLOT_CONTROLLED];
    return curr && curr->GetMovementGeneratorType() != DISTRACT_MOTION_TYPE;
}

void MotionMaster::MoveUncontrolled(MovementGenerator* m)
{
    delete _controlHeld;
    _controlHeld = nullptr;

    if (IsArcInFlight())
        _controlHeld = m;
    else
        Mutate(m, MOTION_SLOT_CONTROLLED);
}

void MotionMaster::StartHeldControl()
{
    // What took the arc's place moves the unit to its end first; a lower slot's order gives way at once
    if (IsArcInFlight() || (Impl[MOTION_SLOT_CONTROLLED] && !_owner->movespline->Finalized()))
        return;

    MovementGenerator* const held = std::exchange(_controlHeld, nullptr);
    uint32 const state =
        held->GetMovementGeneratorType() == CONFUSED_MOTION_TYPE ? UNIT_STATE_CONFUSED : UNIT_STATE_FLEEING;
    if (_owner->IsAlive() && _owner->HasUnitState(state))
        Mutate(held, MOTION_SLOT_CONTROLLED);
    else
        delete held;
}

bool MotionMaster::HoldRoot(bool apply)
{
    if (apply)
        EndArcOnFoot();

    bool const inFlight = IsArcInFlight();
    _rootHeld = inFlight && apply;
    return inFlight;
}

/**
 * @brief Makes the unit travel a closed, cyclic path around (x, y, z).
 *
 * The unit's position is the leg into the cycle, dropped after the first lap; the circle starts
 * just past the unit's bearing from the centre. Flight state decides whether z pins to the
 * argument or follows the terrain, raised by the unit's hover height, and which speed is used;
 * forcedMovement overrides the walk/run choice, and FORCED_MOVEMENT_FLY flies a unit that is not
 * fly-flagged.
 *
 * @param stepCount Number of points the circle is built from, must be at least 2: a lower count
 *                  leaves no circle to cycle through, and a cyclic spline entered from a
 *                  two-point path would read past its end. The unit is then left idle.
 * @param speed     Fixed velocity; 0.0f keeps the speed the movement flags select.
 */
void MotionMaster::MoveCirclePath(float x, float y, float z, float radius, bool clockwise, uint8 stepCount,
    ForcedMovement forcedMovement, float speed)
{
    if (stepCount < 2)
    {
        LOG_ERROR("movement.motionmaster", "MotionMaster::MoveCirclePath: stepCount {} for unit ({}), no path launched",
            stepCount, _owner->GetGUID().ToString());
        return;
    }

    // FORCED_MOVEMENT_FLY flies units that are not fly-flagged, so z and the spline flags have to
    // key off the same value.
    bool const flying = _owner->IsFlying() || forcedMovement == FORCED_MOVEMENT_FLY;

    float step = 2 * float(M_PI) / stepCount * (clockwise ? -1.0f : 1.0f);
    Position const pos = { x, y, z, 0.0f };
    // The client drops a first circle point within 1/36 yd of the unit and would loop one point less
    // than the server, so the circle starts 0.1 yd past the unit's bearing. Every lap keeps the first
    // lap's duration, leg into the cycle included, so that leg has to stay short.
    float const lead = radius > 0.0f ? std::min(0.1f / radius, std::fabs(step) / 2) : 0.0f;
    float angle = pos.GetAngle(_owner->GetPositionX(), _owner->GetPositionY()) + std::copysign(lead, step);

    Movement::MoveSplineInit init(_owner);

    // add the owner's current position as starting point as it gets removed after entering the cycle
    init.Path().push_back(G3D::Vector3(_owner->GetPositionX(), _owner->GetPositionY(), _owner->GetPositionZ()));

    for (uint8 i = 0; i < stepCount; angle += step, ++i)
    {
        G3D::Vector3 point;
        point.x = x + radius * cosf(angle);
        point.y = y + radius * sinf(angle);

        if (flying)
            point.z = z;
        else
        {
            point.z = _owner->GetMapHeight(point.x, point.y, z);

            if (point.z <= INVALID_HEIGHT)
            {
                LOG_ERROR("movement.motionmaster",
                    "MotionMaster::MoveCirclePath: no ground below ({}, {}) for unit ({}), no path launched",
                    point.x, point.y, _owner->GetGUID().ToString());
                return;
            }

            point.z += _owner->GetHoverHeight();
        }

        init.Path().push_back(point);
    }

    if (flying)
    {
        init.SetFly();
        init.SetCyclic();
        init.SetAnimation(AnimTier::Fly);
    }
    else
    {
        init.SetWalk(true);
        init.SetSmooth();
        init.SetCyclic();
    }

    if (forcedMovement == FORCED_MOVEMENT_WALK)
        init.SetWalk(true);
    else if (forcedMovement == FORCED_MOVEMENT_RUN)
        init.SetWalk(false);

    if (speed > 0.0f)
        init.SetVelocity(speed);

    init.Launch();
}

/**
 * @brief The unit will fall. Used when in the air. Doesn't work with UNIT_FLAG_DISABLE_MOVE
 */
void MotionMaster::MoveFall(uint32 id /*=0*/, bool addFlagForNPC)
{
    if (_owner->HasUnitFlag(UNIT_FLAG_DISABLE_MOVE))
        return;

    // It falls already, and to a known end; a creature's death orders this for a body above the floor
    if (IsArcInFlight())
        return;

    // use larger distance for vmap height search than in most other cases
    float tz = _owner->GetMapHeight(_owner->GetPositionX(), _owner->GetPositionY(), _owner->GetPositionZ(), true, MAX_FALL_DISTANCE);
    if (tz <= INVALID_HEIGHT)
    {
        LOG_DEBUG("movement.motionmaster", "MotionMaster::MoveFall: unable retrive a proper height at map {} (x: {}, y: {}, z: {}).",
                             _owner->GetMap()->GetId(), _owner->GetPositionX(), _owner->GetPositionX(), _owner->GetPositionZ() + _owner->GetPositionZ());
        return;
    }

    // Abort too if the ground is very near
    if (std::fabs(_owner->GetPositionZ() - tz) < 0.1f)
        return;

    if (_owner->IsPlayer())
    {
        _owner->AddUnitMovementFlag(MOVEMENTFLAG_FALLING);
        _owner->m_movementInfo.SetFallTime(0);
        _owner->ToPlayer()->SetFallInformation(GameTime::GetGameTime().count(), _owner->GetPositionZ());
    }
    else if (_owner->IsCreature() && addFlagForNPC) // pussywizard
    {
        _owner->RemoveUnitMovementFlag(MOVEMENTFLAG_MASK_MOVING);
        _owner->RemoveUnitMovementFlag(MOVEMENTFLAG_FLYING | MOVEMENTFLAG_CAN_FLY);
        _owner->AddUnitMovementFlag(MOVEMENTFLAG_FALLING);
        _owner->m_movementInfo.SetFallTime(0);
        _owner->SendMovementFlagUpdate();
    }

    Movement::MoveSplineInit init(_owner);
    init.MoveTo(_owner->GetPositionX(), _owner->GetPositionY(), tz + _owner->GetHoverHeight());
    init.SetFall();

    Mutate(new EffectMovementGenerator(init, id), MOTION_SLOT_CONTROLLED);
}

/**
 * @brief The unit will charge the target. Doesn't work with UNIT_FLAG_DISABLE_MOVE
 */
void MotionMaster::MoveCharge(float x, float y, float z, float speed, uint32 id, Movement::PointsArray const* path, bool generatePath, float orientation /* = 0.0f*/, ObjectGuid targetGUID /*= ObjectGuid::Empty*/)
{
    if (_owner->HasUnitFlag(UNIT_FLAG_DISABLE_MOVE))
        return;

    if (IsControlledSlotTaken())
        return;

    if (_owner->IsPlayer())
    {
        LOG_DEBUG("movement.motionmaster", "Player ({}) charge point (X: {} Y: {} Z: {})", _owner->GetGUID().ToString(), x, y, z);
        Mutate(new PointMovementGenerator<Player>(id, x, y, z, FORCED_MOVEMENT_NONE, speed, orientation, path, generatePath, generatePath, std::nullopt, targetGUID), MOTION_SLOT_CONTROLLED);
    }
    else
    {
        LOG_DEBUG("movement.motionmaster", "Creature ({}) charge point (X: {} Y: {} Z: {})", _owner->GetGUID().ToString(), x, y, z);
        Mutate(new PointMovementGenerator<Creature>(id, x, y, z, FORCED_MOVEMENT_NONE, speed, orientation, path, generatePath, generatePath, std::nullopt, targetGUID), MOTION_SLOT_CONTROLLED);
    }
}

/**
 * @brief The unit will charge the target. Doesn't work with UNIT_FLAG_DISABLE_MOVE
 */
void MotionMaster::MoveCharge(PathGenerator const& path, float speed /*= SPEED_CHARGE*/, ObjectGuid targetGUID /*= ObjectGuid::Empty*/)
{
    // Refused as a whole: the spline below would move the unit although the order is not taken
    if (_owner->HasUnitFlag(UNIT_FLAG_DISABLE_MOVE) || IsControlledSlotTaken())
        return;

    G3D::Vector3 dest = path.GetActualEndPosition();

    MoveCharge(dest.x, dest.y, dest.z, speed, EVENT_CHARGE_PREPATH, nullptr, false, 0.0f, targetGUID);

    // Charge movement is not started when using EVENT_CHARGE_PREPATH
    Movement::MoveSplineInit init(_owner);
    init.MovebyPath(path.GetPath());
    Acore::JumpArc::NoteGlides(*_owner, path.GetPath(), path.GetStretches(), path.GetPath().size(), "charge");
    init.SetVelocity(speed);
    init.Launch();
}

void MotionMaster::MoveSeekAssistance(float x, float y, float z)
{
    // Xinef: do not allow to move with UNIT_FLAG_DISABLE_MOVE
    if (_owner->HasUnitFlag(UNIT_FLAG_DISABLE_MOVE))
        return;

    if (_owner->IsPlayer())
    {
        LOG_ERROR("movement.motionmaster", "Player ({}) attempt to seek assistance", _owner->GetGUID().ToString());
    }
    else
    {
        LOG_DEBUG("movement.motionmaster", "Creature ({}) seek assistance (X: {} Y: {} Z: {})", _owner->GetGUID().ToString(), x, y, z);
        _owner->AttackStop();
        _owner->CastStop(0, false);
        _owner->ToCreature()->SetReactState(REACT_PASSIVE);
        Mutate(new AssistanceMovementGenerator(x, y, z), MOTION_SLOT_ACTIVE);
    }
}

void MotionMaster::MoveSeekAssistanceDistract(uint32 time)
{
    // Xinef: do not allow to move with UNIT_FLAG_DISABLE_MOVE
    if (_owner->HasUnitFlag(UNIT_FLAG_DISABLE_MOVE))
        return;

    if (_owner->IsPlayer())
    {
        LOG_ERROR("movement.motionmaster", "Player ({}) attempt to call distract after assistance", _owner->GetGUID().ToString());
    }
    else
    {
        LOG_DEBUG("movement.motionmaster", "Creature ({}) is distracted after assistance call (Time: {})", _owner->GetGUID().ToString(), time);
        Mutate(new AssistanceDistractMovementGenerator(time), MOTION_SLOT_ACTIVE);
    }
}

/**
 * @brief Enable the target's fleeing movement. Doesn't work with UNIT_FLAG_DISABLE_MOVE
 */
void MotionMaster::MoveFleeing(Unit* enemy, uint32 time)
{
    if (!enemy)
        return;

    if (_owner->HasUnitFlag(UNIT_FLAG_DISABLE_MOVE))
        return;

    if (_owner->IsPlayer())
    {
        LOG_DEBUG("movement.motionmaster", "Player ({}) flee from {} ({})",
            _owner->GetGUID().ToString(), enemy->IsPlayer() ? "player" : "creature", enemy->GetGUID().ToString());
        MoveUncontrolled(new FleeingMovementGenerator<Player>(enemy->GetGUID()));
    }
    else
    {
        LOG_DEBUG("movement.motionmaster", "Creature ({}) flee from {} ({}) {}",
            _owner->GetGUID().ToString(), enemy->IsPlayer() ? "player" : "creature", enemy->GetGUID().ToString(), time ? " for a limited time" : "");
        if (time)
            MoveUncontrolled(new TimedFleeingMovementGenerator(enemy->GetGUID(), time));
        else
            MoveUncontrolled(new FleeingMovementGenerator<Creature>(enemy->GetGUID()));
    }
}

void MotionMaster::MoveTaxiFlight(uint32 path, uint32 pathnode)
{
    if (_owner->IsPlayer())
    {
        if (path < sTaxiPathNodesByPath.size())
        {
            LOG_DEBUG("movement.motionmaster", "{} taxi to (Path {} node {})", _owner->GetName(), path, pathnode);
            FlightPathMovementGenerator* mgen = new FlightPathMovementGenerator(pathnode);
            Player* player = _owner->ToPlayer();
            if (!mgen->LoadPath(player))
            {
                LOG_ERROR("movement.motionmaster", "{} failed to build taxi path (Path {} node {}), clearing taxi destinations",
                    _owner->GetName(), path, pathnode);
                player->m_taxi.ClearTaxiDestinations();
                player->Dismount();
                delete mgen;
                return;
            }

            Mutate(mgen, MOTION_SLOT_CONTROLLED);
        }
        else
        {
            LOG_ERROR("movement.motionmaster", "{} attempt taxi to (not existed Path {} node {})",
                           _owner->GetName(), path, pathnode);
        }
    }
    else
    {
        LOG_ERROR("movement.motionmaster", "Creature ({}) attempt taxi to (Path {} node {})", _owner->GetGUID().ToString(), path, pathnode);
    }
}

/**
 * @brief Enable the target's distract movement. Doesn't work with UNIT_FLAG_DISABLE_MOVE and
 * if the unit has MOTION_SLOT_CONTROLLED (generaly apply when the unit is controlled).
 */
void MotionMaster::MoveDistract(uint32 timer)
{
    if (Impl[MOTION_SLOT_CONTROLLED])
        return;

    if (_owner->HasUnitFlag(UNIT_FLAG_DISABLE_MOVE))
        return;

    /*if (_owner->IsPlayer())
    {
        LOG_DEBUG("movement.motionmaster", "Player ({}) distracted (timer: {})", _owner->GetGUID().ToString(), timer);
    }
    else
    {
        LOG_DEBUG("movement.motionmaster", "Creature ({}) (timer: {})", _owner->GetGUID().ToString(), timer);
    }*/

    DistractMovementGenerator* mgen = new DistractMovementGenerator(timer);
    Mutate(mgen, MOTION_SLOT_CONTROLLED);
}

void MotionMaster::Mutate(MovementGenerator* m, MovementSlot slot, bool arc)
{
    bool const delayed = (_cleanFlag & MMCF_UPDATE);

    while (MovementGenerator* curr = Impl[slot])
    {
        // clear slot AND decrease top immediately to avoid crashes when referencing null top in DirectDelete
        Impl[slot] = nullptr;
        while (!empty() && !top())
            --_top;

        if (delayed)
            DelayedDelete(curr);
        else
            DirectDelete(curr);
    }

    if (_top < slot)
        _top = slot;

    Impl[slot] = m;

    // Only now: a Finalize above may have given an order to this slot itself
    if (!++_lastOrderNumber)
        ++_lastOrderNumber;

    _orderNumber[slot] = _lastOrderNumber;

    // Before its launch, which has to meet an arc in flight
    if (arc)
        _arcOrderNumber = _lastOrderNumber;

    if (_top > slot)
        _needInit[slot] = true;
    else
    {
        _needInit[slot] = false;
        m->Initialize(_owner);
    }
}

/**
 * @brief Move the unit following a specific path. Doesn't work with UNIT_FLAG_DISABLE_MOVE
 */
void MotionMaster::MoveWaypoint(uint32 path_id, bool repeatable, PathSource pathSource)
{
    if (!path_id)
        return;

    if (_owner->HasUnitFlag(UNIT_FLAG_DISABLE_MOVE))
        return;

    Mutate(new WaypointMovementGenerator<Creature>(path_id, repeatable, pathSource), MOTION_SLOT_IDLE);

    LOG_DEBUG("movement.motionmaster", "{} ({}) start moving over path(Id:{}, repeatable: {})",
        _owner->IsPlayer() ? "Player" : "Creature", _owner->GetGUID().ToString(), path_id, repeatable ? "YES" : "NO");
}

/**
 * @brief Rotate the unit. You can specify the time of the rotation.
 */
void MotionMaster::MoveRotate(uint32 time, RotateDirection direction)
{
    if (!time)
        return;

    Mutate(new RotateMovementGenerator(time, direction), MOTION_SLOT_ACTIVE);
}

// Same as MovePoint, but the unit keeps facing away from the destination (walks backwards)
void MotionMaster::MovePointBackwards(uint32 id, float x, float y, float z, bool generatePath, bool forceDestination,
    MovementSlot slot, float orientation /* = 0.0f*/)
{
    if (_owner->HasUnitFlag(UNIT_FLAG_DISABLE_MOVE))
        return;

    if (_owner->IsPlayer())
    {
        LOG_DEBUG("movement.motionmaster", "Player ({}) targeted point backwards (Id: {} X: {} Y: {} Z: {})",
            _owner->GetGUID().ToString(), id, x, y, z);
        Mutate(new PointMovementGenerator<Player>(id, x, y, z, FORCED_MOVEMENT_NONE, 0.0f, orientation, nullptr,
            generatePath, forceDestination, std::nullopt, ObjectGuid::Empty, true), slot);
    }
    else
    {
        LOG_DEBUG("movement.motionmaster", "Creature ({}) targeted point backwards (ID: {} X: {} Y: {} Z: {})",
            _owner->GetGUID().ToString(), id, x, y, z);
        Mutate(new PointMovementGenerator<Creature>(id, x, y, z, FORCED_MOVEMENT_NONE, 0.0f, orientation, nullptr,
            generatePath, forceDestination, std::nullopt, ObjectGuid::Empty, true), slot);
    }
}

void MotionMaster::propagateSpeedChange()
{
    /*Impl::container_type::iterator it = Impl::c.begin();
    for (; it != end(); ++it)
    {
        (*it)->unitSpeedChanged();
    }*/
    for (int i = 0; i <= _top; ++i)
    {
        if (Impl[i])
            Impl[i]->unitSpeedChanged();
    }
}

void MotionMaster::FloorMoved()
{
    for (int i = 0; i <= _top; ++i)
    {
        if (Impl[i])
            Impl[i]->FloorMoved();
    }
}

void MotionMaster::ReinitializeMovement()
{
    for (int i = 0; i <= _top; ++i)
    {
        if (Impl[i])
            Impl[i]->Reset(_owner);
    }
}

MovementGeneratorType MotionMaster::GetCurrentMovementGeneratorType() const
{
    if (empty())
        return IDLE_MOTION_TYPE;

    return top()->GetMovementGeneratorType();
}

MovementGeneratorType MotionMaster::GetMotionSlotType(int slot) const
{
    if (!Impl[slot])
        return NULL_MOTION_TYPE;
    else
        return Impl[slot]->GetMovementGeneratorType();
}

bool MotionMaster::HasMovementGeneratorType(MovementGeneratorType type) const
{
    if (empty() && type == IDLE_MOTION_TYPE)
        return true;

    for (int i = _top; i >= 0; --i)
    {
        if (Impl[i] && Impl[i]->GetMovementGeneratorType() == type)
            return true;
    }

    return false;
}

// Xinef: Escort system
uint32 MotionMaster::GetCurrentSplineId() const
{
    if (empty())
        return 0;

    return top()->GetSplineId();
}

uint32 MotionMaster::GetOrderNumber(MovementSlot slot) const
{
    if (slot >= MAX_MOTION_SLOT || !Impl[slot])
        return 0;

    return _orderNumber[slot];
}

uint32 MotionMaster::GetRunningOrderNumber() const
{
    if (empty() || needInitTop())
        return 0;

    return _orderNumber[_top];
}

void MotionMaster::InitTop()
{
    top()->Initialize(_owner);
    _needInit[_top] = false;
}

void MotionMaster::DirectDelete(_Ty curr)
{
    if (isStatic(curr))
        return;
    curr->Finalize(_owner);
    delete curr;
}

void MotionMaster::DelayedDelete(_Ty curr)
{
    LOG_DEBUG("movement.motionmaster", "Unit (Entry {}) is trying to delete its updating MG (Type {})!", _owner->GetEntry(), curr->GetMovementGeneratorType());
    if (isStatic(curr))
        return;
    if (!_expList)
        _expList = new ExpireList();
    _expList->push_back(curr);
}

bool MotionMaster::GetDestination(float& x, float& y, float& z)
{
    if (_owner->movespline->Finalized())
        return false;

    G3D::Vector3 const& dest = _owner->movespline->FinalDestination();
    x = dest.x;
    y = dest.y;
    z = dest.z;
    return true;
}
