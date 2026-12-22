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

#include "PointMovementGenerator.h"
#include "Creature.h"
#include "CreatureAI.h"
#include "MoveSpline.h"
#include "MoveSplineInit.h"
#include "ObjectAccessor.h"
#include "Player.h"
#include "World.h"
#include <cmath>
#include <limits>
#include <utility>

// PC4 TRACE BEGIN (pathing-cost PC4a; PC4b removes it): beside each handed way the search it saves, compared
#include "Log.h"
#include <atomic>

namespace
{
    std::atomic<uint32> TraceCompared{ 0 };
    std::atomic<uint32> TraceMismatched{ 0 };
    std::atomic<uint32> TraceUnable{ 0 };
    std::atomic<uint32> TraceMoved{ 0 };

    void TraceCount(std::atomic<uint32>& count)
    {
        ++count;
        uint32 const compared = TraceCompared;
        uint32 const unable = TraceUnable;
        uint32 const moved = TraceMoved;
        if ((compared + unable + moved) % 25 == 0)
            LOG_INFO("server",
                "PC4 trace: {} ways compared, {} mismatched; dropped: {} unit unable to move, {} not at the start",
                compared, TraceMismatched.load(), unable, moved);
    }

    float TraceLength(Movement::PointsArray const& points)
    {
        float yards = 0.0f;
        for (std::size_t i = 1; i < points.size(); ++i)
            yards += (points[i] - points[i - 1]).length();
        return yards;
    }

    void TraceHandedWay(Unit const* unit, Movement::PointsArray const& way)
    {
        G3D::Vector3 const& end = way.back();
        PathGenerator path(unit);
        path.SetCaller(Acore::CornerPath::Caller::PointOrder);
        path.CalculatePath(end.x, end.y, end.z);
        Movement::PointsArray const& fresh = path.GetPath();
        G3D::Vector3 const freshEnd = fresh.empty() ? G3D::Vector3() : fresh.back();
        float const yards = TraceLength(way);
        float const freshYards = TraceLength(fresh);
        if ((path.GetPathType() & PATHFIND_NOPATH) || (freshEnd - end).length() > 0.1f ||
            std::fabs(yards - freshYards) > 0.1f)
        {
            ++TraceMismatched;
            LOG_INFO("server", "PC4 trace mismatch: {} on map {} from ({}, {}, {}): kept end ({}, {}, {}) {} yd "
                "{} points, searched end ({}, {}, {}) {} yd {} points, type {:#x}", unit->GetName(), unit->GetMapId(),
                unit->GetPositionX(), unit->GetPositionY(), unit->GetPositionZ(), end.x, end.y, end.z, yards,
                way.size(), freshEnd.x, freshEnd.y, freshEnd.z, freshYards, fresh.size(), uint32(path.GetPathType()));
        }
        TraceCount(TraceCompared);
    }
}
// PC4 TRACE END

//----- Point Movement Generator
template<class T>
void PointMovementGenerator<T>::DoInitialize(T* unit)
{
    _stalled = false;
    _hasBeenStalled = false;
    _pauseTime.reset();

    // A handed way is walked now or never: a unit that starts later may stand elsewhere, and searches then
    bool const handed = std::exchange(_handedWay, false) && !m_precomputedPath.empty();

    if (unit->HasUnitState(UNIT_STATE_NOT_MOVE) || unit->IsMovementPreventedByCasting())
    {
        if (handed)
        {
            m_precomputedPath.clear();
            TraceCount(TraceUnable);  // PC4 TRACE
        }

        // the next line is to ensure that a new spline is created in DoUpdate() once the unit is no longer rooted/stunned
        /// @todo: rename this flag to something more appropriate since it is set to true even without speed change now.
        i_recalculateSpeed = true;
        return;
    }

    if (!unit->IsStopped())
        unit->StopMoving();

    unit->AddUnitState(UNIT_STATE_ROAMING | UNIT_STATE_ROAMING_MOVE);
    if (id == EVENT_CHARGE || id == EVENT_CHARGE_PREPATH)
    {
        unit->AddUnitState(UNIT_STATE_CHARGING);
    }

    i_recalculateSpeed = false;
    Movement::MoveSplineInit init(unit);

    if (_reverseOrientation)
        init.SetOrientationInversed();

    if (handed)
    {
        // StopMoving above has moved a walking unit up to its spline's place
        if (AtWayStart(unit))
            _cornerPath = true;
        else
        {
            m_precomputedPath.clear();
            TraceCount(TraceMoved);  // PC4 TRACE
        }
    }

    if (handed && _cornerPath)
    {
        TraceHandedWay(unit, m_precomputedPath);  // PC4 TRACE
        OrderPrecomputedPath(init);
    }
    else if (m_precomputedPath.size() > 2 && !_cornerPath) // pussywizard: for charge
        init.MovebyPath(m_precomputedPath);
    else if (_generatePath || _cornerPath)
    {
        PathGenerator path(unit);
        path.SetCaller(Acore::CornerPath::Caller::PointOrder);
        bool result = path.CalculatePath(i_x, i_y, i_z, _forceDestination);
        if (result && path.IsCornerSearch())
        {
            // this search is the order's only one: its way is walked, and no way orders nothing
            _cornerPath = true;
            _orderedPoints = 0;
            m_precomputedPath.clear();
            if (!(path.GetPathType() & PATHFIND_NOPATH))
            {
                m_precomputedPath = path.GetPath();
                OrderPrecomputedPath(init);
            }
        }
        else if (result && !(path.GetPathType() & PATHFIND_NOPATH) && path.GetPath().size() > 2)
        {
            m_precomputedPath = path.GetPath();
            init.MovebyPath(m_precomputedPath);
        }
        else
        {
            // Xinef: fix strange client visual bug, moving on z coordinate only switches orientation by 180 degrees (visual only)
            if (G3D::fuzzyEq(unit->GetPositionX(), i_x) && G3D::fuzzyEq(unit->GetPositionY(), i_y))
            {
                i_x += 0.2f * cos(unit->GetOrientation());
                i_y += 0.2f * std::sin(unit->GetOrientation());
            }

            init.MoveTo(i_x, i_y, i_z, true);
        }
    }
    else
    {
        // Xinef: fix strange client visual bug, moving on z coordinate only switches orientation by 180 degrees (visual only)
        if (G3D::fuzzyEq(unit->GetPositionX(), i_x) && G3D::fuzzyEq(unit->GetPositionY(), i_y))
        {
            i_x += 0.2f * cos(unit->GetOrientation());
            i_y += 0.2f * std::sin(unit->GetOrientation());
        }

        init.MoveTo(i_x, i_y, i_z, true);
    }
    if (speed > 0.0f)
        init.SetVelocity(speed);

    if (_forcedMovement == FORCED_MOVEMENT_WALK)
        init.SetWalk(true);
    else if (_forcedMovement == FORCED_MOVEMENT_RUN)
        init.SetWalk(false);

    if (i_orientation > 0.0f)
    {
        init.SetFacing(i_orientation);
    }

    if (_animTier)
        init.SetAnimation(*_animTier);

    init.Launch();
}

// Whether the unit stands at m_precomputedPath's first point. That point lies on the ground lookup's height, which may
// differ a little from the unit's own.
template<class T>
bool PointMovementGenerator<T>::AtWayStart(T const* unit) const
{
    G3D::Vector3 const& start = m_precomputedPath.front();
    return unit->GetExactDist2dSq(start.x, start.y) < 0.01f && std::fabs(unit->GetPositionZ() - start.z) < 1.0f;
}

// m_precomputedPath to the spline: all of it, or for a unit of the corner search the piece one move packet carries
template<class T>
void PointMovementGenerator<T>::OrderPrecomputedPath(Movement::MoveSplineInit& init)
{
    _orderedPoints = 0;
    std::size_t const reach =
        _cornerPath ? Movement::MoveSplineInit::PacketReach(m_precomputedPath) : m_precomputedPath.size();
    if (reach >= m_precomputedPath.size())
    {
        init.MovebyPath(m_precomputedPath);
        return;
    }

    _orderedPoints = reach;
    init.MovebyPath(Movement::PointsArray(m_precomputedPath.begin(), m_precomputedPath.begin() + reach));
}

// The order to the generator's point from where the unit stands: for a unit of the corner search one search, its way
// kept and ordered by pieces (no way: nothing); for every other unit as before. An order with a path of its own that
// has not searched yet (DoInitialize found the unit unable to move) learns here whether its unit is of the corner
// search: left to MoveTo, its way would end with the first piece.
template<class T>
void PointMovementGenerator<T>::OrderToPoint(T* unit, Movement::MoveSplineInit& init)
{
    if (!_cornerPath && !_generatePath)
    {
        init.MoveTo(i_x, i_y, i_z, true);
        return;
    }

    PathGenerator path(unit);
    path.SetCaller(Acore::CornerPath::Caller::PointOrder);
    bool const result = path.IsCornerUnit() && path.CalculatePath(i_x, i_y, i_z, _forceDestination);
    if (!path.IsCornerSearch())
    {
        // No unit of the corner search: as before. A vessel's deck answered: as before too, by the answer at hand
        // and not by a second search (MoveTo orders a deck's way whole, and the line when there is none).
        if (result && !(path.GetPathType() & PATHFIND_NOPATH))
            init.MovebyPath(path.GetPath());
        else
            init.MoveTo(i_x, i_y, i_z, !result);

        return;
    }

    _cornerPath = true;
    _orderedPoints = 0;
    m_precomputedPath.clear();
    if (result && !(path.GetPathType() & PATHFIND_NOPATH))
    {
        m_precomputedPath = path.GetPath();
        OrderPrecomputedPath(init);
    }
}

template<class T>
bool PointMovementGenerator<T>::DoUpdate(T* unit, uint32 diff)
{
    if (!unit)
        return false;

    if (unit->IsMovementPreventedByCasting())
    {
        unit->StopMoving();
        return true;
    }

    if (unit->HasUnitState(UNIT_STATE_NOT_MOVE))
    {
        if (!unit->HasUnitState(UNIT_STATE_CHARGING))
            unit->StopMoving();
        return true;
    }

    unit->AddUnitState(UNIT_STATE_ROAMING_MOVE);

    if (_pauseTime.has_value())
    {
        if (diff >= static_cast<uint32>(_pauseTime.value()))
            _pauseTime.reset();
        else
        {
            _pauseTime = static_cast<int32>(_pauseTime.value() - diff);
            return true;
        }

        _hasBeenStalled = false;
        _stalled = false;
        i_recalculateSpeed = true;
    }

    // A way longer than one move packet carries (OrderPrecomputedPath) goes on with its next piece where the last one
    // ended. A spline that ended elsewhere was stopped: that ends the generator below, as before.
    bool nextPiece = false;
    if (_orderedPoints > 1 && _orderedPoints < m_precomputedPath.size() && !_stalled && !_hasBeenStalled &&
        unit->movespline->Finalized() &&
        (unit->movespline->FinalDestination() - m_precomputedPath[_orderedPoints - 1]).squaredLength() < 0.25f)
    {
        m_precomputedPath.erase(m_precomputedPath.begin(), m_precomputedPath.begin() + (_orderedPoints - 1));
        i_recalculateSpeed = true;
        nextPiece = true;
    }

    // Relaunch path when speed changed or when resuming from a stall.
    // Keep an indefinitely paused movement stalled until Resume() clears _stalled.
    if (id != EVENT_CHARGE_PREPATH && !_stalled && (i_recalculateSpeed || _hasBeenStalled))
    {
        i_recalculateSpeed = false;
        _orderedPoints = 0;
        Movement::MoveSplineInit init(unit);

        if (_reverseOrientation)
            init.SetOrientationInversed();

        auto rebasePrecomputedPath = [this, unit](std::optional<uint32> offset = std::nullopt)
        {
            Movement::PointsArray rebasedPath;
            G3D::Vector3 currentPos(unit->GetPositionX(), unit->GetPositionY(), unit->GetPositionZ());

            if (m_precomputedPath.empty())
                return rebasedPath;

            if (offset.has_value())
            {
                if (offset.value() >= m_precomputedPath.size())
                {
                    rebasedPath.push_back(currentPos);
                    rebasedPath.push_back(m_precomputedPath.back());
                    return rebasedPath;
                }

                rebasedPath.insert(rebasedPath.end(), m_precomputedPath.begin() + offset.value(), m_precomputedPath.end());
            }
            else
            {
                uint32 closestPointIndex = 0;
                float closestPointDist = std::numeric_limits<float>::max();
                for (uint32 pointIndex = 1; pointIndex < m_precomputedPath.size(); ++pointIndex)
                {
                    float const sqDist = (currentPos - m_precomputedPath[pointIndex]).squaredLength();
                    if (sqDist < closestPointDist)
                    {
                        closestPointDist = sqDist;
                        closestPointIndex = pointIndex;
                    }
                }

                rebasedPath.insert(rebasedPath.end(), m_precomputedPath.begin() + closestPointIndex, m_precomputedPath.end());
            }

            // MovebyPath requires the first point to be the mover's current position.
            rebasedPath.insert(rebasedPath.begin(), currentPos);
            return rebasedPath;
        };

        if (m_precomputedPath.size())
        {
            if (!unit->movespline->Finalized())
            {
                uint32 offset = std::min(uint32(unit->movespline->_currentSplineIdx()), uint32(m_precomputedPath.size()));
                m_precomputedPath = rebasePrecomputedPath(offset);

                // a kept way of the corner search is ordered down to its last two points: MoveTo would search again
                if (m_precomputedPath.size() > 2 || (_cornerPath && m_precomputedPath.size() == 2))
                    OrderPrecomputedPath(init);
                else if (m_precomputedPath.size() == 2)
                    init.MoveTo(m_precomputedPath[1].x, m_precomputedPath[1].y, m_precomputedPath[1].z, true);
            }
            else
            {
                // Unit was stopped (finalized) due to Pause/StopMoving; trim path from current position. A way's next
                // piece starts at the point the unit stands on, so the rest goes on from its second point: the nearest
                // point of the rest may lie behind a turn of the way.
                m_precomputedPath = nextPiece ? rebasePrecomputedPath(uint32(1)) : rebasePrecomputedPath();

                if (m_precomputedPath.size() > 2 || (_cornerPath && m_precomputedPath.size() == 2))
                    OrderPrecomputedPath(init);
                else if (m_precomputedPath.size() == 2)
                    init.MoveTo(m_precomputedPath[1].x, m_precomputedPath[1].y, m_precomputedPath[1].z, true);
                else
                    OrderToPoint(unit, init);
            }
        }
        else
            OrderToPoint(unit, init);

        if (speed > 0.0f) // Default value for point motion type is 0.0, if 0.0 spline will use GetSpeed on unit
            init.SetVelocity(speed);

        if (_forcedMovement == FORCED_MOVEMENT_WALK)
            init.SetWalk(true);
        else if (_forcedMovement == FORCED_MOVEMENT_RUN)
            init.SetWalk(false);

        if (_animTier)
            init.SetAnimation(*_animTier);

        if (i_orientation > 0.0f)
            init.SetFacing(i_orientation);

        init.Launch();
    }

    // If finalized but we were stalled (paused) keep generator active so Finalize() won't be called
    if (unit->movespline->Finalized())
    {
        if (_hasBeenStalled)
            return true;

        return false;
    }

    return true;
}

template<class T>
void PointMovementGenerator<T>::DoFinalize(T* unit)
{
    unit->ClearUnitState(UNIT_STATE_ROAMING | UNIT_STATE_ROAMING_MOVE);
    if (id == EVENT_CHARGE || id == EVENT_CHARGE_PREPATH)
    {
        unit->ClearUnitState(UNIT_STATE_CHARGING);

        if (_chargeTargetGUID && _chargeTargetGUID == unit->GetTarget())
        {
            if (Unit* target = ObjectAccessor::GetUnit(*unit, _chargeTargetGUID))
            {
                unit->Attack(target, true);
            }
        }
    }

    // Only inform AI if this is a real arrival, not a finalize caused by a Pause/Stop
    if (unit->movespline->Finalized() && !_hasBeenStalled)
        MovementInform(unit);
}

template<class T>
void PointMovementGenerator<T>::Pause(uint32 timer)
{
    _stalled = timer ? false : true;
    _hasBeenStalled = true;
    if (timer)
        _pauseTime = static_cast<int32>(timer);
    else
        _pauseTime.reset();
}

template<class T>
void PointMovementGenerator<T>::Resume(uint32 overrideTimer)
{
    _hasBeenStalled = false;
    _stalled = false;
    if (overrideTimer)
        _pauseTime = static_cast<int32>(overrideTimer);
    else
        _pauseTime.reset();

    i_recalculateSpeed = true;
}

template<class T>
void PointMovementGenerator<T>::DoReset(T* unit)
{
    if (!unit->IsStopped())
        unit->StopMoving();

    unit->AddUnitState(UNIT_STATE_ROAMING | UNIT_STATE_ROAMING_MOVE);
    if (id == EVENT_CHARGE || id == EVENT_CHARGE_PREPATH)
    {
        unit->AddUnitState(UNIT_STATE_CHARGING);
    }
}

template<class T>
void PointMovementGenerator<T>::MovementInform(T* /*unit*/)
{
}

template <> void PointMovementGenerator<Creature>::MovementInform(Creature* unit)
{
    if (unit->AI())
        unit->AI()->MovementInform(POINT_MOTION_TYPE, id);

    if (Unit* summoner = unit->GetCharmerOrOwner())
    {
        if (UnitAI* AI = summoner->GetAI())
            AI->SummonMovementInform(unit, POINT_MOTION_TYPE, id);
    }
    else
    {
        if (TempSummon* tempSummon = unit->ToTempSummon())
            if (Unit* summoner = tempSummon->GetSummonerUnit())
                if (UnitAI* AI = summoner->GetAI())
                    AI->SummonMovementInform(unit, POINT_MOTION_TYPE, id);
    }
}

template void PointMovementGenerator<Player>::DoInitialize(Player*);
template void PointMovementGenerator<Creature>::DoInitialize(Creature*);
template void PointMovementGenerator<Player>::DoFinalize(Player*);
template void PointMovementGenerator<Creature>::DoFinalize(Creature*);
template void PointMovementGenerator<Player>::DoReset(Player*);
template void PointMovementGenerator<Creature>::DoReset(Creature*);
template bool PointMovementGenerator<Player>::DoUpdate(Player*, uint32);
template bool PointMovementGenerator<Creature>::DoUpdate(Creature*, uint32);

template void PointMovementGenerator<Player>::Pause(uint32);
template void PointMovementGenerator<Creature>::Pause(uint32);
template void PointMovementGenerator<Player>::Resume(uint32);
template void PointMovementGenerator<Creature>::Resume(uint32);

void AssistanceMovementGenerator::Finalize(Unit* unit)
{
    unit->ToCreature()->SetNoCallAssistance(false);
    unit->ToCreature()->CallAssistance();
    if (unit->IsAlive())
        unit->GetMotionMaster()->MoveSeekAssistanceDistract(sWorld->getIntConfig(CONFIG_CREATURE_FAMILY_ASSISTANCE_DELAY));
}

bool EffectMovementGenerator::Update(Unit* unit, uint32)
{
    return !unit->movespline->Finalized();
}

void EffectMovementGenerator::Initialize(Unit*)
{
    i_spline.Launch();
}

void EffectMovementGenerator::Finalize(Unit* unit)
{
    if (!unit->IsCreature())
        return;

    if (unit->IsCreature() && unit->HasUnitMovementFlag(MOVEMENTFLAG_FALLING) && unit->movespline->isFalling()) // pussywizard
        unit->RemoveUnitMovementFlag(MOVEMENTFLAG_FALLING);

    // Need restore previous movement since we have no proper states system
    //if (unit->IsAlive() && !unit->HasUnitState(UNIT_STATE_CONFUSED | UNIT_STATE_FLEEING))
    //{
    //    if (Unit* victim = unit->GetVictim())
    //        unit->GetMotionMaster()->MoveChase(victim);
    //    else
    //        unit->GetMotionMaster()->Initialize();
    //}

    if (unit->ToCreature()->AI())
        unit->ToCreature()->AI()->MovementInform(EFFECT_MOTION_TYPE, m_Id);
}
