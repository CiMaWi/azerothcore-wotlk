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

#include "JumpMovementGenerator.h"
#include "Creature.h"
#include "CreatureAI.h"
#include "GameTime.h"
#include "JumpProbe.h"
#include "Log.h"
#include "MoveSpline.h"
#include "Player.h"
#include "ScriptMgr.h"

namespace
{
    // What the server does at a client's MSG_MOVE_FALL_LAND or MSG_MOVE_START_SWIM, or at any move under the map
    void Land(Unit* unit, Acore::JumpArc::FlightLanding const& landing)
    {
        unit->RemoveUnitMovementFlag(MOVEMENTFLAG_FALLING | MOVEMENTFLAG_FALLING_FAR);
        Player* player = unit->ToPlayer();

        if (landing.outcome == Acore::JumpArc::Outcome::Void)
        {
            // Nothing kills a pet there: Pet::Update sends it away, but only beyond the map's sight from its owner
            if (player)
                player->HandleFallToVoid();

            return;
        }

        if (player)
        {
            if (landing.outcome == Acore::JumpArc::Outcome::Landed)
            {
                // Only now: whoever updates the player in the air may note another height
                player->SetFallInformation(GameTime::GetGameTime().count(), landing.highest);
                MovementInfo movementInfo = player->m_movementInfo;
                movementInfo.pos.Relocate(player->GetPosition());
                player->HandleFall(movementInfo);
            }

            // The next fall starts here
            player->SetFallInformation(GameTime::GetGameTime().count(), player->GetPositionZ());
        }

        unit->RemoveAurasWithInterruptFlags(AURA_INTERRUPT_FLAG_LANDING);
    }
}

void JumpMovementGenerator::Initialize(Unit* unit)
{
    LaunchNext(unit);
}

bool JumpMovementGenerator::Update(Unit* unit, uint32 diff)
{
    _flight.Pass(diff);
    MotionMaster* motionMaster = unit->GetMotionMaster();
    switch (Acore::JumpArc::StepAt(Look(unit)))
    {
        case Acore::JumpArc::Step::Wait:
            return true;
        case Acore::JumpArc::Step::Leave:
            motionMaster->EndArc();
            return false;
        case Acore::JumpArc::Step::FallOn:
            FallOn(unit);
            break;
        case Acore::JumpArc::Step::Next:
            break;
    }

    if (LaunchNext(unit))
        return true;

    // Landed: what the landing does to the unit already meets a unit on the ground
    uint32 const order = motionMaster->GetOrderNumber(MOTION_SLOT_CONTROLLED);
    motionMaster->EndArc();

    if (std::optional<Acore::JumpArc::FlightLanding> const landing = _flight.Land())
    {
        uint32 const health = unit->GetHealth();
        Land(unit, *landing);
        uint32 const left = unit->GetHealth();
        sScriptMgr->OnUnitArcLanding(unit, *landing, health > left ? health - left : 0);
    }

    // A death or an ended aura may have cleared the slot or given it a new order, which must not expire for this one.
    // This generator may be gone then: no member below.
    return motionMaster->GetOrderNumber(MOTION_SLOT_CONTROLLED) != order;
}

void JumpMovementGenerator::Finalize(Unit* unit)
{
    if (Creature* creature = unit->ToCreature())
        if (creature->AI())
            creature->AI()->MovementInform(EFFECT_MOTION_TYPE, _id);
}

bool JumpMovementGenerator::IsOnFoot(Unit const* unit)
{
    return Acore::JumpArc::StepAt(Look(unit)) == Acore::JumpArc::Step::Wait && _flight.OnFoot();
}

Acore::JumpArc::Moment JumpMovementGenerator::Look(Unit const* unit)
{
    Movement::MoveSpline const& spline = *unit->movespline;
    Player const* player = unit->ToPlayer();

    Acore::JumpArc::Moment moment;
    moment.inFlight = unit->GetMotionMaster()->IsArcInFlight();
    moment.ownSpline = _splineId && spline.GetId() == _splineId;
    moment.splineEnded = spline.Finalized();
    moment.teleportDue = player && player->HasDelayedTeleport();
    moment.aboard = unit->GetVehicle() || unit->GetTransport();
    if (moment.ownSpline)
    {
        moment.splineWhole = spline.timePassed() >= spline.Duration();
        _flight.SetFlown(static_cast<float>(spline.timePassed()) / static_cast<float>(spline.Duration()));
    }

    return moment;
}

void JumpMovementGenerator::FallOn(Unit* unit)
{
    char const* reason = "another spline took its place";
    if (!_splineId)
        reason = "its spline was refused";
    else if (unit->movespline->GetId() == _splineId)
        reason = "its spline was stopped";

    // A fault to look for: nothing should do this to a unit in the air (MotionMaster::IsArcInFlight)
    LOG_ERROR("movement.motionmaster", "Unit ({}) lost its arc in the air on map {} at {}: {}",
        unit->GetGUID().ToString(), unit->GetMapId(), unit->GetPosition().ToString(), reason);

    if (_flight.FallOn(Acore::JumpArc::FallFrom(*unit, _flight.Velocity())))
        return;

    Acore::JumpArc::Point const end = _flight.SkipToEnd();
    unit->DisableSpline();
    unit->UpdatePosition(end.x, end.y, end.z, unit->GetOrientation(), true);
    // Sends nothing for a rooted unit, which nobody is in the air (MotionMaster::HoldRoot)
    unit->SendMovementFlagUpdate();
}

bool JumpMovementGenerator::LaunchNext(Unit* unit)
{
    Acore::JumpArc::Segment const* segment = _flight.Next();
    if (!segment)
        return false;

    if (_jump)
    {
        _splineId = _jump->Launch() ? unit->movespline->GetId() : 0;
        _jump.reset();
        // Clients turn it along the jump, but an arc's spline turns nobody here (Unit::UpdateSplinePosition)
        unit->SetOrientation(unit->GetAngle(segment->end.x, segment->end.y));
        return true;
    }

    // Launch caps the speed; a deep fall then takes longer, on the same path, as the parabola goes by the spline's
    // own duration
    Movement::MoveSplineInit init(unit);
    init.MoveTo(segment->end.x, segment->end.y, segment->end.z);
    if (float const amplitude = Acore::JumpArc::AmplitudeOf(*segment))
        init.SetParabolic(amplitude, 0.0f);

    // On the walk clients turn it the way it goes, as on any walk
    init.SetOrientationFixed(!Acore::JumpArc::IsWalk(*segment));
    init.SetVelocity(Acore::JumpArc::SegmentVelocity(*segment));
    _splineId = init.Launch() ? unit->movespline->GetId() : 0;
    return true;
}
