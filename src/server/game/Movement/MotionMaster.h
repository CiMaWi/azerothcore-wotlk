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

#ifndef ACORE_MOTIONMASTER_H
#define ACORE_MOTIONMASTER_H

#include "Common.h"
#include "ObjectGuid.h"
#include "PathGenerator.h"
#include "Position.h"
#include "SharedDefines.h"
#include "Spline/MoveSpline.h"
#include <optional>
#include <vector>

class MovementGenerator;
class Unit;

namespace Acore::JumpArc
{
    struct Trajectory;
}

namespace Acore::NearMove
{
    struct Answer;
}

// Creature Entry ID used for waypoints show, visible only for GMs
#define VISUAL_WAYPOINT 1

// values 0 ... MAX_DB_MOTION_TYPE-1 used in DB
enum MovementGeneratorType
{
    IDLE_MOTION_TYPE      = 0,                              // IdleMovementGenerator.h
    RANDOM_MOTION_TYPE    = 1,                              // RandomMovementGenerator.h
    WAYPOINT_MOTION_TYPE  = 2,                              // WaypointMovementGenerator.h
    MAX_DB_MOTION_TYPE    = 3,                              // *** this and below motion types can't be set in DB.
    ANIMAL_RANDOM_MOTION_TYPE = MAX_DB_MOTION_TYPE,         // AnimalRandomMovementGenerator.h
    CONFUSED_MOTION_TYPE  = 4,                              // ConfusedMovementGenerator.h
    CHASE_MOTION_TYPE     = 5,                              // TargetedMovementGenerator.h
    HOME_MOTION_TYPE      = 6,                              // HomeMovementGenerator.h
    FLIGHT_MOTION_TYPE    = 7,                              // WaypointMovementGenerator.h
    POINT_MOTION_TYPE     = 8,                              // PointMovementGenerator.h
    FLEEING_MOTION_TYPE   = 9,                              // FleeingMovementGenerator.h
    DISTRACT_MOTION_TYPE  = 10,                             // IdleMovementGenerator.h
    ASSISTANCE_MOTION_TYPE = 11,                            // PointMovementGenerator.h (first part of flee for assistance)
    ASSISTANCE_DISTRACT_MOTION_TYPE = 12,                   // IdleMovementGenerator.h (second part of flee for assistance)
    TIMED_FLEEING_MOTION_TYPE = 13,                         // FleeingMovementGenerator.h (alt.second part of flee for assistance)
    FOLLOW_MOTION_TYPE    = 14,
    ROTATE_MOTION_TYPE    = 15,
    EFFECT_MOTION_TYPE    = 16,
    ESCORT_MOTION_TYPE    = 17,                             // xinef: EscortMovementGenerator.h
    FORMATION_MOTION_TYPE = 18,                             // FormationMovementGenerator.h
    NULL_MOTION_TYPE      = 19
};

enum MovementSlot
{
    MOTION_SLOT_IDLE,
    MOTION_SLOT_ACTIVE,
    MOTION_SLOT_CONTROLLED,
    MAX_MOTION_SLOT
};

enum MMCleanFlag
{
    MMCF_NONE   = 0x00,
    MMCF_UPDATE = 0x01, // Clear or Expire called from update
    MMCF_RESET  = 0x02, // Flag if need top()->Reset()
    MMCF_INUSE  = 0x04, // pussywizard: Flag if in MotionMaster::UpdateMotion
};

enum RotateDirection
{
    ROTATE_DIRECTION_LEFT,
    ROTATE_DIRECTION_RIGHT
};

enum ForcedMovement
{
    FORCED_MOVEMENT_NONE    = 0,
    FORCED_MOVEMENT_WALK    = 1,
    FORCED_MOVEMENT_RUN     = 2,
    FORCED_MOVEMENT_FLY     = 3,

    FORCED_MOVEMENT_MAX
};

enum class PathSource
{
    WAYPOINT_MGR        = 0,
    SMART_WAYPOINT_MGR  = 1,
};

enum class AnimTier : uint8
{
    Ground      = 0,
    Swim        = 1,
    Hover       = 2,
    Fly         = 3,
    Submerged   = 4,
    Max
};

struct ChaseRange
{
    ChaseRange(float range);
    ChaseRange(float _minRange, float _maxRange);
    ChaseRange(float _minRange, float _minTolerance, float _maxTolerance, float _maxRange);

    // this contains info that informs how we should path!
    float MinRange;     // we have to move if we are within this range...    (min. attack range)
    float MinTolerance; // ...and if we are, we will move this far away
    float MaxRange;     // we have to move if we are outside this range...   (max. attack range)
    float MaxTolerance; // ...and if we are, we will move into this range
};

struct ChaseAngle
{
    ChaseAngle(float angle, float _tolerance = M_PI_4);

    float RelativeAngle; // we want to be at this angle relative to the target (0 = front, M_PI = back)
    float Tolerance;     // but we'll tolerate anything within +- this much

    [[nodiscard]] float UpperBound() const;
    [[nodiscard]] float LowerBound() const;
    [[nodiscard]] bool IsAngleOkay(float relativeAngle) const;
};

// assume it is 25 yard per 0.6 second
#define SPEED_CHARGE    42.0f

class MotionMaster //: private std::stack<MovementGenerator *>
{
private:
    //typedef std::stack<MovementGenerator *> Impl;
    typedef MovementGenerator* _Ty;

    void pop()
    {
        if (empty())
            return;

        Impl[_top] = nullptr;
        while (!empty() && !top())
            --_top;
    }

    [[nodiscard]] bool needInitTop() const
    {
        if (empty())
            return false;
        return _needInit[_top];
    }
    void InitTop();
public:
    explicit MotionMaster(Unit* unit) : _expList(nullptr), _top(-1), _owner(unit), _cleanFlag(MMCF_NONE),
        _lastOrderNumber(0), _arcOrderNumber(0), _controlHeld(nullptr), _rootHeld(false)
    {
        for (uint8 i = 0; i < MAX_MOTION_SLOT; ++i)
        {
            Impl[i] = nullptr;
            _needInit[i] = true;
            _orderNumber[i] = 0;
        }
    }
    ~MotionMaster();

    void Initialize();
    void InitDefault();

    [[nodiscard]] bool empty() const { return (_top < 0); }
    [[nodiscard]] int size() const { return _top + 1; }
    [[nodiscard]] _Ty top() const
    {
        ASSERT(!empty());
        return Impl[_top];
    }
    [[nodiscard]] _Ty GetMotionSlot(int slot) const
    {
        ASSERT(slot >= 0);
        return Impl[slot];
    }

    [[nodiscard]] uint8 GetCleanFlags() const { return _cleanFlag; }

    void DirectDelete(_Ty curr);
    void DelayedDelete(_Ty curr);

    void UpdateMotion(uint32 diff);
    void Clear(bool reset = true)
    {
        if (IsArcInFlight())
        {
            CleanBelowArc();
            return;
        }

        if (_cleanFlag & MMCF_UPDATE)
        {
            if (reset)
                _cleanFlag |= MMCF_RESET;
            else
                _cleanFlag &= ~MMCF_RESET;
            DelayedClean();
        }
        else
            DirectClean(reset);
    }
    void MovementExpired(bool reset = true)
    {
        if (IsArcInFlight())
        {
            ExpireBelowArc();
            return;
        }

        if (_cleanFlag & MMCF_UPDATE)
        {
            if (reset)
                _cleanFlag |= MMCF_RESET;
            else
                _cleanFlag &= ~MMCF_RESET;
            DelayedExpire();
        }
        else
            DirectExpire(reset);
    }

    void MovementExpiredOnSlot(MovementSlot slot, bool reset = true)
    {
        // xinef: cannot be used during motion update!
        if (!(_cleanFlag & MMCF_UPDATE))
            DirectExpireSlot(slot, reset);
    }

    void MoveIdle();
    void MoveTargetedHome(bool walk = false);
    void MoveRandom(float wanderDistance = 0.0f);
    void MoveFollow(Unit* target, float dist, float angle, MovementSlot slot = MOTION_SLOT_ACTIVE, bool inheritWalkState = true, bool inheritSpeed = true);
    void MoveFormation(Unit* leader, float dist, float angle, uint32 point1, uint32 point2);
    void MoveChase(Unit* target, std::optional<ChaseRange> dist = {}, std::optional<ChaseAngle> angle = {});
    void MoveChase(Unit* target, float dist, float angle) { MoveChase(target, ChaseRange(dist), ChaseAngle(angle)); }
    void MoveChase(Unit* target, float dist) { MoveChase(target, ChaseRange(dist)); }
    void MoveCircleTarget(Unit* target);
    void MoveBackwards(Unit* target, float dist);
    void MoveForwards(Unit* target, float dist);
    void MoveConfused();
    void MoveFleeing(Unit* enemy, uint32 time = 0);
    void MovePoint(uint32 id, Position const& pos, ForcedMovement forcedMovement = FORCED_MOVEMENT_NONE, float speed = 0.f, bool generatePath = true, bool forceDestination = true, std::optional<AnimTier> animTier = std::nullopt)
    { MovePoint(id, pos.m_positionX, pos.m_positionY, pos.m_positionZ, forcedMovement, speed, pos.GetOrientation(), generatePath, forceDestination, MOTION_SLOT_ACTIVE, animTier); }
    void MovePoint(uint32 id, float x, float y, float z, ForcedMovement forcedMovement = FORCED_MOVEMENT_NONE, float speed = 0.f, float orientation = 0.0f, bool generatePath = true, bool forceDestination = true, MovementSlot slot = MOTION_SLOT_ACTIVE, std::optional<AnimTier> animTier = std::nullopt);
    // MovePoint to the end of a way of the corner search the caller has just made for this unit (pathing-cost PC4;
    // mod-playerbots rounds its corners first): the way is walked as it is, without a second search. Its first point is
    // the unit's place, its last the order's end; a way of fewer than two points orders nothing. A unit that cannot move
    // or is not at the way's start when the order begins searches as with MovePoint. stretches: the way's pieces that
    // are not walked on floor (PathGenerator::GetStretches), by the points of the way as it is handed.
    void MoveCornerWay(uint32 id, Movement::PointsArray const& way, Acore::PathStretches::Stretches const& stretches,
        ForcedMovement forcedMovement = FORCED_MOVEMENT_NONE);
    // Carries out a near move that is a jump (Acore::NearMove::Ask, asked for this unit where it stands): walks to its
    // take-off, flies its arc and ends at the landing. The arc is asked again at the take-off: a slowed unit waits there
    // a while, and one that no longer gets to the landing ends there. False, and nothing is ordered: no jump, no unit
    // that flies arcs (CrossesByArc), it cannot move now, no way leads to the take-off, or it stands there and the arc
    // does not get to the landing from its own height.
    bool MoveNear(uint32 id, Acore::NearMove::Answer const& answer);
    void MoveSplinePath(Movement::PointsArray* path, ForcedMovement forcedMovement = FORCED_MOVEMENT_NONE);
    void MovePath(uint32 path_id, ForcedMovement forcedMovement = FORCED_MOVEMENT_NONE, PathSource pathSource = PathSource::WAYPOINT_MGR);

    // These two movement types should only be used with creatures having landing/takeoff animations
    void MoveLand(uint32 id, Position const& pos, float speed = 0.0f);
    void MoveLand(uint32 id, float x, float y, float z, float speed = 0.0f); // pussywizard: added for easy calling by passing 3 floats x, y, z
    void MoveTakeoff(uint32 id, Position const& pos, float speed = 0.0f, bool skipAnimation = false);
    void MoveTakeoff(uint32 id, float x, float y, float z, float speed = 0.0f, bool skipAnimation = false); // pussywizard: added for easy calling by passing 3 floats x, y, z

    // Both charges are refused, before anything launches, while another move holds the controlled slot.
    void MoveCharge(float x, float y, float z, float speed = SPEED_CHARGE, uint32 id = EVENT_CHARGE, Movement::PointsArray const* path = nullptr, bool generatePath = false, float orientation = 0.0f, ObjectGuid targetGUID = ObjectGuid::Empty);
    void MoveCharge(PathGenerator const& path, float speed = SPEED_CHARGE, ObjectGuid targetGUID = ObjectGuid::Empty);
    // For a unit no client moves the knock is a swept arc. In the air (IsArcInFlight) it takes the arc's place and goes
    // down to where it lands. From the ground (JumpArc::IsKnockedOntoArc) it lands where the unit can leave, or goes up
    // and comes down in place (JumpArc::KnockFrom). Any other knock is a parabola to the first obstacle.
    void MoveKnockbackFrom(float srcX, float srcY, float speedXY, float speedZ, bool allowClientControlled = false);
    // So does a jump: to its point as ever, and down to floor from there. Its id is told once it has landed.
    void MoveJumpTo(float angle, float speedXY, float speedZ);
    void MoveJump(Position const& pos, float speedXY, float speedZ, uint32 id = 0)
    { MoveJump(pos.m_positionX, pos.m_positionY, pos.m_positionZ, speedXY, speedZ, id); };
    void MoveJump(float x, float y, float z, float speedXY, float speedZ, uint32 id = 0, Unit const* target = nullptr);
    // Flies a swept arc (JumpProbe.h) from the unit's place to its landing; for a unit no client moves. False, and
    // nothing happens: rooted (its flag alone counts), stunned, another move holds the controlled slot, or the arc
    // leads nowhere.
    bool MoveArc(Acore::JumpArc::Trajectory const& arc);
    // From MoveArc until the landing. A knock or a jump that takes its place is an arc in flight in turn; whatever else
    // takes the slot ends it (another order in it, a taxi, Initialize, MovementExpiredOnSlot). Nothing else stops or
    // steers a unit in the air: Clear, MovementExpired and Unit::StopMoving spare the arc, MoveFall leaves it alone,
    // and an order for a lower slot waits for the landing. So do MoveFleeing and MoveConfused, whose order is dropped
    // if the fear or the confusion ends before.
    [[nodiscard]] bool IsArcInFlight() const;
    // The arc is over: at its landing (its own generator), or without one for a unit that is elsewhere now (a teleport
    // that takes place, the removal from the world). The generator then leaves the slot at its next update, without
    // flying or landing any more.
    void EndArc() { _arcOrderNumber = 0; }
    // For a stun, a root or a death: a unit that still walks to the edge it will run off stops there, as on any walk.
    void EndArcOnFoot();
    // For Unit::SendMoveRoot, before it sends anything; true: it sends nothing now. In the air a root is held back, as
    // its flag beside a moving flag freezes clients and its stop would leave the unit there; an unroot takes it back.
    // What is still held goes out in UpdateMotion once the arc is over, whatever ended it, and the unit moves no more.
    bool HoldRoot(bool apply);
    void MoveCirclePath(float x, float y, float z, float radius, bool clockwise, uint8 stepCount,
        ForcedMovement forcedMovement = FORCED_MOVEMENT_NONE, float speed = 0.0f);
    void MoveFall(uint32 id = 0, bool addFlagForNPC = false);

    void MoveSeekAssistance(float x, float y, float z);
    void MoveSeekAssistanceDistract(uint32 timer);
    void MoveTaxiFlight(uint32 path, uint32 pathnode);
    void MoveDistract(uint32 time);
    void MoveWaypoint(uint32 path_id, bool repeatable, PathSource pathSource = PathSource::WAYPOINT_MGR);
    void MoveRotate(uint32 time, RotateDirection direction);
    void MovePointBackwards(uint32 id, float x, float y, float z, bool generatePath = true,
        bool forceDestination = true, MovementSlot slot = MOTION_SLOT_ACTIVE, float orientation = 0.0f);

    [[nodiscard]] MovementGeneratorType GetCurrentMovementGeneratorType() const;
    [[nodiscard]] MovementGeneratorType GetMotionSlotType(int slot) const;
    bool HasMovementGeneratorType(MovementGeneratorType type) const;
    [[nodiscard]] uint32 GetCurrentSplineId() const; // Xinef: Escort system
    // Every order gets its own number, never 0, which stays the same while its generator relaunches splines.
    // The number of the slot's order, running or waiting under a higher slot; 0 for an empty slot.
    [[nodiscard]] uint32 GetOrderNumber(MovementSlot slot) const;
    // The number of the order that moves the unit now; 0 when there is none or it has not been initialized yet.
    [[nodiscard]] uint32 GetRunningOrderNumber() const;

    void propagateSpeedChange();
    // Every generator searches its way again (MovementGenerator::FloorMoved)
    void FloorMoved();
    void ReinitializeMovement();

    bool GetDestination(float& x, float& y, float& z);

    void DistanceYourself(float range);
private:
    void Mutate(MovementGenerator* m, MovementSlot slot, bool arc = false); // use Move* functions instead

    void DirectClean(bool reset);
    void DelayedClean();

    void DirectExpire(bool reset);
    void DirectExpireSlot(MovementSlot slot, bool reset);
    void DelayedExpire();

    // Clear and MovementExpired while an arc is in flight: the orders that wait below it
    void CleanBelowArc();
    void ExpireBelowArc();

    // A fear's or a confusion's move: takes the controlled slot, at once or once the arc in flight is over
    void MoveUncontrolled(MovementGenerator* m);
    void StartHeldControl();
    // By a move that is not to be replaced; a distraction gives way
    [[nodiscard]] bool IsControlledSlotTaken() const;

    typedef std::vector<_Ty> ExpireList;
    ExpireList* _expList;
    _Ty Impl[MAX_MOTION_SLOT];
    int _top;
    Unit* _owner;
    bool _needInit[MAX_MOTION_SLOT];
    uint8 _cleanFlag;
    uint32 _orderNumber[MAX_MOTION_SLOT]; // beside the generators, as all units share the idle one
    uint32 _lastOrderNumber;
    uint32 _arcOrderNumber; // of the last arc, 0 once it has landed
    MovementGenerator* _controlHeld; // of MoveUncontrolled; not initialized yet
    bool _rootHeld;
};
#endif
