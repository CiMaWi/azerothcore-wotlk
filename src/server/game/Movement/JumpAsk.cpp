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

#include "JumpAsk.h"
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <utility>

namespace Acore::JumpArc
{
namespace
{
constexpr float DEPTH_MARGIN = 0.1f;

bool Harmless(Question const& question)
{
    return question.harmlessFall || question.damageRate <= 0.0f;
}

// The height under which every landing costs more than the limit, so the sweep need not follow the fall further. The
// damage counts from the flight's highest point, which is never lower than the take-off.
float DeepestLanding(Question const& question)
{
    if (Harmless(question))
        return NO_HEIGHT;

    float const share = question.damageLimit / question.damageRate;
    float const fall = std::max(MIN_FALL_DMG_DIST, (share - FALL_DMG_EQU_INTERCEPT) / FALL_DMG_EQU_SLOPE +
                                                       static_cast<float>(question.safeFall));
    // The walk to an edge can lead down by a step's search depth each time.
    float const walkedDown = question.how == Takeoff::RunOff ? question.walk / WALK_STEP * FLOOR_SEARCH_MARGIN : 0.0f;
    return std::max(NO_HEIGHT, question.from.z - fall - walkedDown - DEPTH_MARGIN);
}

Block BlockOf(Question const& question, Trajectory const& arc, float damage)
{
    if (!question.forced && arc.contact != Contact::None)
        return arc.contact == Contact::Wall ? Block::Wall : Block::Ceiling;

    switch (arc.outcome)
    {
        case Outcome::Void:
            return Block::Void;
        case Outcome::DropCap:
            return Block::TooDeep;
        case Outcome::StepCap:
            return Block::NoFloor;
        default:
            return damage > question.damageLimit ? Block::TooDeep : Block::None;
    }
}
}  // namespace

char const* BlockName(Block block)
{
    switch (block)
    {
        case Block::None:
            return "none";
        case Block::Wall:
            return "wall";
        case Block::Ceiling:
            return "ceiling";
        case Block::NoFloor:
            return "no_floor";
        case Block::OffMesh:
            return "off_mesh";
        case Block::TooDeep:
            return "too_deep";
        case Block::Void:
            return "void";
    }

    return "unknown";
}

char const* OutcomeName(Outcome outcome)
{
    switch (outcome)
    {
        case Outcome::Landed:
            return "floor";
        case Outcome::Liquid:
            return "water";
        case Outcome::Void:
            return "void";
        case Outcome::DropCap:
            return "cut";
        case Outcome::StepCap:
            return "airborne";
    }

    return "unknown";
}

Launch LaunchOf(Question const& question)
{
    Launch launch;
    launch.position = question.from;
    launch.velocity = {std::cos(question.angle) * question.speed, std::sin(question.angle) * question.speed,
                       question.how == Takeoff::Jump ? JUMP_VELOCITY : 0.0f};
    launch.terminalVelocity = question.terminalVelocity;
    launch.collisionHeight = question.collisionHeight;
    launch.landingOffset = question.hoverHeight;
    launch.minZ = DeepestLanding(question);
    launch.stepHeight = question.stepHeight;
    launch.waterWalking = question.waterWalking;
    launch.stopAtContact = question.stopAtContact && !question.forced;
    return launch;
}

Answer Ask(Question const& question, CollisionProbe const& probe, FloorPlaces const& places)
{
    bool const jumps = question.how == Takeoff::Jump;
    Launch const launch = LaunchOf(question);

    Answer answer;
    answer.arc = jumps ? Sweep(launch, probe) : WalkOff(launch, probe, question.walk);

    Trajectory const& arc = answer.arc;
    uint32 airMs = 0;
    for (std::size_t i = jumps ? 0 : 1; i < arc.segments.size(); ++i)
        airMs += arc.segments[i].durationMs;
    answer.airTime = static_cast<float>(airMs) / 1000.0f;

    // Water takes the fall.
    if (arc.outcome == Outcome::Landed && !Harmless(question))
        answer.damage = FallDamageShare(HighestPoint(arc) - arc.landing.z, question.safeFall) * question.damageRate;

    answer.block = BlockOf(question, arc, answer.damage);
    if (answer.block == Block::None)
    {
        answer.polygon = places.PolygonAt(arc.landing);
        if (!answer.polygon)
            answer.block = Block::OffMesh;
    }

    return answer;
}

Knock ThrowOff(Launch launch, CollisionProbe const& probe, std::function<bool(Point const&)> const& leaves)
{
    Trajectory thrown = Sweep(launch, probe);
    if (thrown.outcome == Outcome::Liquid || (thrown.outcome == Outcome::Landed && leaves(thrown.landing)))
        return {std::move(thrown), false};

    launch.velocity.x = 0.0f;
    launch.velocity.y = 0.0f;
    Trajectory up = Sweep(launch, probe);
    return {up.Landed() ? std::move(up) : Trajectory(), true};
}
}  // namespace Acore::JumpArc
