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
#include "MoveSpline.h"
#include "MoveSplineInit.h"
#include "Player.h"

namespace
{
    // What the server does at a client's MSG_MOVE_FALL_LAND or MSG_MOVE_START_SWIM
    void Land(Unit* unit, Acore::JumpArc::FlightLanding const& landing)
    {
        unit->RemoveUnitMovementFlag(MOVEMENTFLAG_FALLING | MOVEMENTFLAG_FALLING_FAR);

        if (Player* player = unit->ToPlayer())
        {
            if (landing.onFloor)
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

bool JumpMovementGenerator::Update(Unit* unit, uint32 /*diff*/)
{
    if (!unit->movespline->Finalized() || LaunchNext(unit))
        return true;

    // Landed: what the landing does to the unit already meets a unit on the ground
    MotionMaster* motionMaster = unit->GetMotionMaster();
    uint32 const order = motionMaster->GetOrderNumber(MOTION_SLOT_CONTROLLED);
    motionMaster->EndArc();

    if (std::optional<Acore::JumpArc::FlightLanding> const landing = _flight.Land())
        Land(unit, *landing);

    // A death or an ended aura may have cleared the slot or given it a new order, which must not expire for this one.
    // This generator may be gone then: no member below.
    return motionMaster->GetOrderNumber(MOTION_SLOT_CONTROLLED) != order;
}

void JumpMovementGenerator::Finalize(Unit* unit)
{
    if (Creature* creature = unit->ToCreature())
        if (creature->AI())
            creature->AI()->MovementInform(EFFECT_MOTION_TYPE, 0);
}

bool JumpMovementGenerator::LaunchNext(Unit* unit)
{
    Acore::JumpArc::Segment const* segment = _flight.Next();
    if (!segment)
        return false;

    // Launch caps the speed; a deep fall then takes longer, on the same path, as the parabola goes by the spline's
    // own duration
    Movement::MoveSplineInit init(unit);
    init.MoveTo(segment->end.x, segment->end.y, segment->end.z);
    if (float const amplitude = Acore::JumpArc::AmplitudeOf(*segment))
        init.SetParabolic(amplitude, 0.0f);

    init.SetOrientationFixed(true);
    init.SetVelocity(Acore::JumpArc::SegmentVelocity(*segment));
    init.Launch();
    return true;
}
