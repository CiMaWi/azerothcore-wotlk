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

#ifndef ACORE_RUNUPPROBE_H
#define ACORE_RUNUPPROBE_H

#include <optional>

#include "JumpProbe.h"
#include "MapFloor.h"

class Unit;

// Arcs from the straight lines a unit could walk: some yards of floor, then a jump or a run off the edge. The caller
// chooses the lines and what a landing is worth; this tells where each lands and whether a walk leads on from there.
namespace Acore::NearMove
{
struct RunUp
{
    float angle = 0.0f;   // the game's orientation
    float yards = 0.0f;   // of floor before the take-off; a run-off walks on to its edge
    float floorZ = 0.0f;  // the mesh's height there
    JumpArc::Takeoff how = JumpArc::Takeoff::Jump;
    float damageOfHealth = DAMAGE_OF_HEALTH;  // the most the landing may cost, as a share of the current health
};

struct RunUpArc
{
    // The flight, with the run-up before it, ready for JumpArc::TakeOff from where the unit stands
    JumpArc::Answer answer;
    bool lands = false;    // nothing blocks it, and it lands level with its polygon
    bool leadsOn = false;  // it lands, and a walk of any length leads from there to the goal, or to the main floor
    float seconds = 0.0f;  // the run-up and the flight
    float damageOfHealth = 0.0f;
};

// The arcs from one place. On the unit's map thread, for a unit on foot; it must not outlive the call it is made for.
class RunUpArcs
{
public:
    // speed: over the ground, on the run-up and in the air. goal: a place on the floor a landing must lead to; without
    // one, that is the map's main floor.
    RunUpArcs(Unit const& unit, float speed, std::optional<Point> const& goal);

    RunUpArc Ask(RunUp const& runUp);

private:
    Question _question;
    JumpArc::MapProbe _probe;
    dtNavMeshQuery const* _query;
    std::optional<MapFloor> _floor;
    bool _toGoal;
};
}  // namespace Acore::NearMove

#endif
