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

#ifndef ACORE_POINTMOVEMENTGENERATOR_H
#define ACORE_POINTMOVEMENTGENERATOR_H

#include "Creature.h"
#include "JumpAsk.h"
#include "MoveSplineInit.h"
#include "MovementGenerator.h"
#include "PathStretches.h"
#include <optional>

namespace Movement
{
    class MoveSplineInit;
}

class PathGenerator;

template<class T>
class PointMovementGenerator : public MovementGeneratorMedium< T, PointMovementGenerator<T> >
{
public:
    // handedStretches: given, _path is a way of the corner search from the unit's place to the point, and these are its
    // stretches (MotionMaster::MoveCornerWay)
    PointMovementGenerator(uint32 _id, float _x, float _y, float _z, ForcedMovement forcedMovement, float _speed = 0.0f,
        float orientation = 0.0f, Movement::PointsArray const* _path = nullptr, bool generatePath = false, bool forceDestination = false,
        std::optional<AnimTier> animTier = std::nullopt, ObjectGuid chargeTargetGUID = ObjectGuid::Empty,
        bool reverseOrientation = false, Acore::PathStretches::Stretches const* handedStretches = nullptr)
        : id(_id), i_x(_x), i_y(_y), i_z(_z), speed(_speed), i_orientation(orientation), _generatePath(generatePath), _forceDestination(forceDestination), _reverseOrientation(reverseOrientation),
        _chargeTargetGUID(chargeTargetGUID), _forcedMovement(forcedMovement), _animTier(animTier),
        _handedWay(handedStretches != nullptr)
    {
        if (_path)
            m_precomputedPath = *_path;

        if (handedStretches)
            _stretches = *handedStretches;
    }

    // The handed way ends with one connection, crossed by this take-off's arc (MotionMaster::MoveNear)
    void SetTakeoff(Acore::JumpArc::Question const& takeoff) { _takeoff = takeoff; }

    void DoInitialize(T*);
    void DoFinalize(T*);
    void DoReset(T*);

    bool DoUpdate(T*, uint32);

    void MovementInform(T*);

    void Pause(uint32 timer = 0) override;
    void Resume(uint32 overrideTimer = 0) override;

    void unitSpeedChanged() override { i_recalculateSpeed = true; }
    // A way of the corner search is searched again from where the unit stands (OrderToPoint); any other relaunches
    // as on a speed change
    void FloorMoved() override
    {
        if (_cornerPath || _handedWay)
            DropWay();

        i_recalculateSpeed = true;
    }

    MovementGeneratorType GetMovementGeneratorType() override { return POINT_MOTION_TYPE; }

    bool GetDestination(float& x, float& y, float& z) const { x = i_x; y = i_y; z = i_z; return true; }

    // The way the generator keeps, also where the spline holds only a piece of it. It begins where the unit stood at the
    // last order and is cut only at the next one, so its first points may lie behind the unit. Empty: the order has no
    // way of its own, and only the spline knows how it goes.
    [[nodiscard]] Movement::PointsArray const& GetWay() const { return m_precomputedPath; }
private:
    uint32 id;
    float i_x, i_y, i_z;
    float speed;
    float i_orientation;
    bool i_recalculateSpeed{};
    Movement::PointsArray m_precomputedPath;
    // the pieces of m_precomputedPath that are not walked on floor (PathGenerator::GetStretches); both change together,
    // in TakeWay, DropWay and RebaseWay
    Acore::PathStretches::Stretches _stretches;
    bool _generatePath;
    bool _forceDestination;
    bool _reverseOrientation;
    ObjectGuid _chargeTargetGUID;
    ForcedMovement _forcedMovement;
    std::optional<AnimTier> _animTier;
    bool _stalled{};
    bool _hasBeenStalled{};
    std::optional<int32> _pauseTime;

    // A unit of the corner search (PathGenerator::IsCornerSearch, pathing PA115a): one search answers its order, the
    // way is walked whatever its point count, in pieces that one move packet carries, and without a way nothing is
    // ordered. _orderedPoints: so many of m_precomputedPath's first points are the piece on the unit's spline (0:
    // the spline is not a piece of a longer way).
    bool _cornerPath{};
    std::size_t _orderedPoints{};
    // m_precomputedPath is the caller's way and the order has not begun: DoInitialize walks it if the unit can move
    // and stands at its start, else drops it, and the unit searches from where it stands
    bool _handedWay;
    [[nodiscard]] bool AtWayStart(T const* unit) const;

    // How a way of the corner search gets over the connection it starts with, for a unit that flies arcs
    // (Acore::JumpArc::CrossesByArc). A piece ends at the take-off; the generator stays under the arc and keeps the
    // rest of the way, which it owes until it is None again.
    enum class Crossing : uint8
    {
        None,
        AtTakeoff,  // stands there and flies as soon as an arc leads over it
        InAir,      // under its arc; updated again once that is over
        InLine      // no arc: the next order leads over it in a line
    };
    Crossing _crossing = Crossing::None;
    // The unit is on the connection the way starts with, and walks it: no take-off is left there
    bool _onConnection{};
    bool _endsShort{};  // gave up at a take-off: no arrival is told
    uint32 _waited{};   // ms at the take-off
    Acore::JumpArc::Point _landing;
    std::optional<Acore::JumpArc::Question> _takeoff;  // of the way's connection (SetTakeoff); gone with the way
    bool CrossConnection(T* unit, uint32 diff);

    void TakeWay(PathGenerator const& path);
    void DropWay()
    {
        m_precomputedPath.clear();
        _stretches.clear();
        _takeoff.reset();
        _crossing = Crossing::None;
        _onConnection = false;
    }
    void RebaseWay(T const* unit, std::size_t passed);
    [[nodiscard]] std::size_t NearestPoint(T const* unit) const;
    void OrderPrecomputedPath(T* unit, Movement::MoveSplineInit& init);
    void OrderToPoint(T* unit, Movement::MoveSplineInit& init);
};

class AssistanceMovementGenerator : public PointMovementGenerator<Creature>
{
public:
    AssistanceMovementGenerator(float _x, float _y, float _z) :
        PointMovementGenerator<Creature>(0, _x, _y, _z, FORCED_MOVEMENT_NONE) {}

    MovementGeneratorType GetMovementGeneratorType() override { return ASSISTANCE_MOTION_TYPE; }
    void Finalize(Unit*) override;
};

// Does almost nothing - just doesn't allows previous movegen interrupt current effect.
class EffectMovementGenerator : public MovementGenerator
{
public:
    explicit EffectMovementGenerator(Movement::MoveSplineInit& spline, uint32 Id) : m_Id(Id), i_spline(spline) {}
    void Initialize(Unit*) override;
    void Finalize(Unit*) override;
    void Reset(Unit*) override {}
    bool Update(Unit*, uint32) override;
    MovementGeneratorType GetMovementGeneratorType() override { return EFFECT_MOTION_TYPE; }
private:
    uint32 m_Id;
    Movement::MoveSplineInit i_spline;
};

#endif
