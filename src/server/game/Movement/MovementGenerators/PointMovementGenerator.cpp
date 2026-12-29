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
#include "JumpProbe.h"
#include "Map.h"
#include "MovePieces.h"
#include "MoveSpline.h"
#include "MoveSplineInit.h"
#include "NearMoveProbe.h"
#include "ObjectAccessor.h"
#include "PathGenerator.h"
#include "Player.h"
#include "World.h"
#include <cmath>
#include <limits>
#include <utility>

// Whether an order without a path of its own is still searched on the ground. Not for a flying player: its point is in
// the air, where the corner search finds no way, and a bot without a way gets no order at all and hovers in place. Nor
// for a swimming player with its head or its point under water, for the same reason. One that floats still searches:
// the way over the water leads it up the bank.
template<class T>
static bool SearchesGround(T const* unit, float x, float y, float z)
{
    if (!unit->IsPlayer())
        return true;

    if (unit->IsFlying())
        return false;

    // Not in lava or slime
    if (!unit->IsInWater() || !(unit->GetLiquidData().Flags & (MAP_LIQUID_TYPE_WATER | MAP_LIQUID_TYPE_OCEAN)))
        return true;

    return !unit->IsUnderWater() &&
           !unit->GetMap()->IsUnderWater(unit->GetPhaseMask(), x, y, z, unit->GetCollisionHeight());
}

//----- Point Movement Generator
template<class T>
void PointMovementGenerator<T>::DoInitialize(T* unit)
{
    _stalled = false;
    _hasBeenStalled = false;
    _pauseTime.reset();
    _endsShort = false;

    // A handed way is walked now or never: a unit that starts later may stand elsewhere, and searches then
    bool const handed = std::exchange(_handedWay, false) && !m_precomputedPath.empty();

    if (unit->HasUnitState(UNIT_STATE_NOT_MOVE) || unit->IsMovementPreventedByCasting())
    {
        if (handed)
            DropWay();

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
            DropWay();
    }

    if (handed && _cornerPath)
        OrderPrecomputedPath(unit, init);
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
            DropWay();
            if (!(path.GetPathType() & PATHFIND_NOPATH))
            {
                TakeWay(path);
                OrderPrecomputedPath(unit, init);
            }
        }
        else if (result && !(path.GetPathType() & PATHFIND_NOPATH) && path.GetPath().size() > 2)
        {
            TakeWay(path);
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

        // The caller states the place: without a way a creature goes there in a line (a player as before)
        init.MoveTo(i_x, i_y, i_z, SearchesGround(unit, i_x, i_y, i_z), !unit->IsPlayer());
    }

    // The way starts at a take-off: the next update flies
    if (_crossing == Crossing::AtTakeoff)
        return;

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

template<class T>
void PointMovementGenerator<T>::TakeWay(PathGenerator const& path)
{
    m_precomputedPath = path.GetPath();
    _stretches = path.GetStretches();
}

// The rest of the way from where the unit stands (Movement::ReplaceFirstPoints)
template<class T>
void PointMovementGenerator<T>::RebaseWay(T const* unit, std::size_t passed)
{
    Movement::ReplaceFirstPoints(m_precomputedPath, _stretches,
        G3D::Vector3(unit->GetPositionX(), unit->GetPositionY(), unit->GetPositionZ()), passed);
}

// The way's point nearest to the unit, its first one aside
template<class T>
std::size_t PointMovementGenerator<T>::NearestPoint(T const* unit) const
{
    G3D::Vector3 const place(unit->GetPositionX(), unit->GetPositionY(), unit->GetPositionZ());
    std::size_t nearest = 0;
    float nearestSq = std::numeric_limits<float>::max();
    for (std::size_t index = 1; index < m_precomputedPath.size(); ++index)
    {
        float const sq = (place - m_precomputedPath[index]).squaredLength();
        if (sq < nearestSq)
        {
            nearestSq = sq;
            nearest = index;
        }
    }

    return nearest;
}

// m_precomputedPath to the spline: all of it, or for a unit of the corner search the piece one move packet carries, and
// at most up to the next connection an arc has to cross. Nothing when that one is next: the crossing begins.
template<class T>
void PointMovementGenerator<T>::OrderPrecomputedPath(T* unit, Movement::MoveSplineInit& init)
{
    _orderedPoints = 0;
    std::size_t reach = m_precomputedPath.size();
    if (_cornerPath && !_stretches.empty() && Acore::JumpArc::CrossesByArc(*unit))
        reach = Movement::PieceReachOf(m_precomputedPath, _stretches, [&](Acore::PathStretches::Stretch const& stretch)
        {
            if (!stretch.from && _onConnection)
                return true;

            if (_takeoff)
                return false;

            G3D::Vector3 const& from = m_precomputedPath[stretch.from];
            G3D::Vector3 const& to = m_precomputedPath[stretch.to];
            return Acore::JumpArc::IsWalkedOver(*unit, {from.x, from.y, from.z}, {to.x, to.y, to.z});
        });
    else if (_cornerPath)
    {
        reach = Movement::MoveSplineInit::PacketReach(m_precomputedPath);
        // Of the units that fly arcs only one in the controlled slot comes here
        if (!_onConnection)
            Acore::JumpArc::NoteGlides(*unit, m_precomputedPath, _stretches, reach, "controlled");
    }

    if (reach == 1)
    {
        _crossing = Crossing::AtTakeoff;
        _waited = 0;
        return;
    }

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
        init.MoveTo(i_x, i_y, i_z, SearchesGround(unit, i_x, i_y, i_z), !unit->IsPlayer());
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
    DropWay();
    if (result && !(path.GetPathType() & PATHFIND_NOPATH))
    {
        TakeWay(path);
        OrderPrecomputedPath(unit, init);
    }
}

// At the take-off of the connection the way starts with: flies, waits, takes the line, or gives up. False: the move
// ends here. The arc goes on top of this generator in the middle of its update, which must not end it then: the motion
// master would take the arc away instead.
template<class T>
bool PointMovementGenerator<T>::CrossConnection(T* unit, uint32 diff)
{
    Acore::PathStretches::Stretch const& stretch = _stretches.front();
    G3D::Vector3 const& to = m_precomputedPath[stretch.to];
    auto const [choice, leavesWay] =
        _takeoff ? Acore::NearMove::WayCrossingChoice{Acore::JumpArc::Cross(*unit, {to.x, to.y, to.z}, *_takeoff)}
                 : Acore::NearMove::CrossWay(*unit, m_precomputedPath, _stretches, !_waited);
    switch (choice.step)
    {
        case Acore::JumpArc::CrossingStep::AsToday:
            Acore::JumpArc::NoteGlide(*unit, {to.x, to.y, to.z}, choice);
            _crossing = Crossing::InLine;
            return true;
        case Acore::JumpArc::CrossingStep::Refuse:
            _endsShort = true;
            return false;
        case Acore::JumpArc::CrossingStep::Fly:
            _landing = choice.answer.arc.landing;
            if (Acore::JumpArc::TakeOff(
                    *unit, choice,
                    _takeoff || leavesWay ? Acore::JumpArc::ASKER_NEAR : Acore::JumpArc::ASKER_CONNECTION))
            {
                // Without its way it searches from the landing (AfterArc::Elsewhere)
                if (leavesWay)
                    DropWay();

                _crossing = Crossing::InAir;
                return true;
            }

            break;
        case Acore::JumpArc::CrossingStep::Wait:
            break;
    }

    _waited += diff;
    _endsShort = _waited >= Acore::JumpArc::TAKEOFF_WAIT;
    return !_endsShort;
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
    std::size_t pieceWalked = 0;
    if (_crossing != Crossing::None && !_stalled && !_hasBeenStalled)
    {
        if (_crossing == Crossing::InAir)
        {
            G3D::Vector3 const place(unit->GetPositionX(), unit->GetPositionY(), unit->GetPositionZ());
            switch (Movement::AfterArcOf(m_precomputedPath, _stretches, place, _landing))
            {
                case Movement::AfterArc::Arrived:
                    _crossing = Crossing::None;
                    if (i_orientation > 0.0f)
                    {
                        unit->SetOrientation(i_orientation);
                        unit->SendMovementFlagUpdate();
                    }

                    return false;
                case Movement::AfterArc::GoOn:
                    pieceWalked = _stretches.front().to + 1;
                    _crossing = Crossing::None;
                    break;
                case Movement::AfterArc::Elsewhere:
                    DropWay();
                    break;
            }
        }
        else if (!AtWayStart(unit)) // something moved it away while it waited
            DropWay();
        else if (_crossing == Crossing::AtTakeoff)
        {
            i_recalculateSpeed = false;
            return CrossConnection(unit, diff);
        }
        else
        {
            pieceWalked = 1;
            _crossing = Crossing::None;
            _onConnection = true;
        }

        i_recalculateSpeed = true;
    }
    else if (_orderedPoints > 1 && _orderedPoints < m_precomputedPath.size() && !_stalled && !_hasBeenStalled &&
        unit->movespline->Finalized() &&
        (unit->movespline->FinalDestination() - m_precomputedPath[_orderedPoints - 1]).squaredLength() < 0.25f)
    {
        pieceWalked = _orderedPoints;
        i_recalculateSpeed = true;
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

        if (m_precomputedPath.size())
        {
            // A turn on the spot at a take-off or after a landing is a spline too, and none of the way
            if (!pieceWalked && !unit->movespline->Finalized())
            {
                // The index is that of the point behind the unit, which stays on the way. Not a take-off: on the
                // line over a connection the unit would turn back to it through the air.
                std::size_t passed = unit->movespline->_currentSplineIdx();
                if (_onConnection && Acore::PathStretches::StartsWithConnection(_stretches) &&
                    passed < _stretches.front().to)
                    ++passed;

                RebaseWay(unit, passed);
                // no piece leads over a take-off, so it walks what it is on
                _onConnection = Acore::PathStretches::StartsWithConnection(_stretches);

                // a kept way of the corner search is ordered down to its last two points: MoveTo would search again
                if (m_precomputedPath.size() > 2 || (_cornerPath && m_precomputedPath.size() == 2))
                    OrderPrecomputedPath(unit, init);
                else if (m_precomputedPath.size() == 2)
                    init.MoveTo(m_precomputedPath[1].x, m_precomputedPath[1].y, m_precomputedPath[1].z, true);
            }
            else
            {
                // Unit was stopped (finalized) due to Pause/StopMoving; trim path from current position. A way's next
                // piece starts where the unit stands, on the last piece's end, and not at the nearest point: that may
                // lie behind a turn of the way.
                std::size_t const passed = pieceWalked ? pieceWalked : NearestPoint(unit);
                // Stopped short of a connection, on it or behind it: the nearest point does not tell which, and in a
                // line from here to a point beyond it there may be no floor
                bool const unsure = !pieceWalked && _cornerPath && Acore::JumpArc::CrossesByArc(*unit) &&
                    Acore::PathStretches::ConnectionBefore(_stretches, passed);
                // of a way that starts with a connection only the choice for the line begins behind its take-off
                _onConnection = _onConnection && pieceWalked == 1;
                if (unsure)
                    DropWay();
                else
                    RebaseWay(unit, passed);

                if (m_precomputedPath.size() > 2 || (_cornerPath && m_precomputedPath.size() == 2))
                    OrderPrecomputedPath(unit, init);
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

        // No way from here (a floor moved under the order), or one that starts at a take-off: the way ordered before
        // must not go on
        if (_cornerPath && (m_precomputedPath.empty() || _crossing == Crossing::AtTakeoff))
            unit->StopMoving();
        else
            init.Launch();

        if (_crossing == Crossing::AtTakeoff)
        {
            // StopMoving above took it: an order still stands
            unit->AddUnitState(UNIT_STATE_ROAMING_MOVE);
            return CrossConnection(unit, diff);
        }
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

    // Only inform AI if this is a real arrival, not a finalize caused by a Pause/Stop, nor one at a take-off
    if (unit->movespline->Finalized() && !_hasBeenStalled && _crossing == Crossing::None && !_endsShort)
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
