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

#ifndef ACORE_JUMPMOVEMENTGENERATOR_H
#define ACORE_JUMPMOVEMENTGENERATOR_H

#include "JumpFlight.h"
#include "MoveSplineInit.h"
#include "MovementGenerator.h"
#include <optional>

// Flies a swept arc (JumpProbe.h), one spline per segment, and lands: the server's side of what a client reports of its
// own jump. Ordered by MotionMaster::MoveArc. It never leaves its unit in the air: a spline that something takes or
// stops on the way is followed by a fall from there.
class JumpMovementGenerator : public MovementGenerator
{
public:
    JumpMovementGenerator(Acore::JumpArc::Trajectory const& arc, Acore::JumpArc::FlightKind kind)
        : _flight(arc, kind) { }
    // A spell's jump in the air: its own spline first, then the arc's other segments (CarryThenFall)
    JumpMovementGenerator(Acore::JumpArc::Trajectory const& arc, Movement::MoveSplineInit const& jump, uint32 id)
        : _flight(arc), _jump(jump), _id(id) { }

    void Initialize(Unit* unit) override;
    void Finalize(Unit* unit) override;
    void Reset(Unit*) override { }
    bool Update(Unit* unit, uint32 diff) override;
    MovementGeneratorType GetMovementGeneratorType() override { return EFFECT_MOTION_TYPE; }

    // Still walks to the edge it will run off, and stands on floor where it is
    bool IsOnFoot(Unit const* unit);

private:
    // Notes how far the segment is flown
    Acore::JumpArc::Moment Look(Unit const* unit);
    // False when every segment is flown
    bool LaunchNext(Unit* unit);
    void FallOn(Unit* unit);

    Acore::JumpArc::Flight _flight;
    std::optional<Movement::MoveSplineInit> _jump; // until it is launched
    uint32 _id = 0; // told at the end
    uint32 _splineId = 0; // of the segment launched last; 0: it was refused
};

#endif
