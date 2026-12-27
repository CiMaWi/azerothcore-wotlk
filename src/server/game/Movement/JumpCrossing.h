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

#ifndef ACORE_JUMPCROSSING_H
#define ACORE_JUMPCROSSING_H

#include "JumpAsk.h"
#include <algorithm>
#include <cmath>
#include <optional>
#include <utility>

// How a unit that stands at a connection's take-off crosses it: which arc, or why none. The arcs are asked through a
// function, so the choice is proven without a server; JumpProbe.h asks them of a map.
namespace Acore::JumpArc
{
// A landing counts as the connection's far end this near to it. The ends lie on the mesh, a little off the true floor.
constexpr float LANDING_ACROSS = 0.5f;
constexpr float LANDING_HIGH = 1.07f;
// Water takes a body that falls in short of the far end, and it floats below the surface that end lies on.
constexpr float WATER_LANDING_ACROSS = 2.0f;
constexpr float WATER_LANDING_DEPTH = 2.0f;
// A unit slowed too much to jump waits this long at a take-off, in ms
constexpr uint32 TAKEOFF_WAIT = 10000;

struct Connection
{
    Point from;  // where the unit stands
    Point to;
    bool fromWater = false;
    bool intoWater = false;
    // Only an arc crosses it; an ordinary join without one is crossed in a line, as other units do
    bool jumpLink = false;
};

enum class CrossingStep : uint8
{
    Fly,      // the answer's arc
    AsToday,  // walked, or a line through the air
    Wait,     // the unit is slowed: at its full speed there may be an arc
    Refuse    // a jump link that no arc crosses now
};

struct CrossingChoice
{
    CrossingStep step = CrossingStep::AsToday;
    // Why there is no arc: "walk", "too_slow", "no_arc" (none at the full speed either), "elsewhere" (it ends beside
    // the far end), or a block's name (BlockName)
    char const* why = "walk";
    Answer answer;
};

inline bool LandsAt(Connection const& connection, Answer const& answer)
{
    if (answer.block != Block::None)
        return false;

    Point const& land = answer.arc.landing;
    float const across = std::hypot(land.x - connection.to.x, land.y - connection.to.y);
    float const rise = land.z - connection.to.z;
    if (answer.arc.outcome == Outcome::Liquid)
        return across <= WATER_LANDING_ACROSS &&
               (connection.intoWater || (rise <= LANDING_ACROSS && rise >= -WATER_LANDING_DEPTH));

    return across <= LANDING_ACROSS && std::fabs(rise) <= LANDING_HIGH;
}

// ask(how, speed) answers the arc from the connection's take-off towards its far end. speed is the unit's own now,
// which no arc exceeds; fullSpeed the one it has when nothing slows it.
template <class AskArc>
CrossingChoice ChooseCrossing(Connection const& connection, float speed, float fullSpeed, AskArc&& ask)
{
    float const length = std::hypot(connection.to.x - connection.from.x, connection.to.y - connection.from.y);
    float const rise = connection.to.z - connection.from.z;
    fullSpeed = std::max(fullSpeed, speed);

    auto const without = [&](char const* why)
    { return CrossingChoice{connection.jumpLink ? CrossingStep::Refuse : CrossingStep::AsToday, why, {}}; };

    CrossingPlan const plan = HowToCross(length, rise, speed, connection.fromWater, connection.intoWater);
    if (plan.how == Crossing::Walk)
        return {};

    if (plan.how == Crossing::NoArc)
        return without("no_arc");

    if (plan.how == Crossing::TooSlow)
        return plan.speed <= fullSpeed ? CrossingChoice{CrossingStep::Wait, "too_slow", {}} : without("no_arc");

    bool slowed = false;
    char const* why = "elsewhere";
    // The plan's speed is for the bare gap: a run-off walks to its edge first and then lands that much too far, and
    // the floor is not quite where the mesh has it. The answer tells by how much, so the next ask leaves that out.
    auto const fly = [&](Takeoff how, float wanted) -> std::optional<Answer>
    {
        constexpr int ASKS = 3;
        constexpr float TUNED = 0.3f;
        for (int i = 0; i < ASKS; ++i)
        {
            Answer answer = ask(how, wanted);
            if (LandsAt(connection, answer))
                return answer;

            why = answer.block == Block::None ? "elsewhere" : BlockName(answer.block);
            if (length <= 0.0f || (!answer.arc.Ends() && answer.arc.outcome != Outcome::DropCap))
                return std::nullopt;

            Point const& land = answer.arc.landing;
            float const past = ((land.x - connection.from.x) * (connection.to.x - connection.from.x) +
                                (land.y - connection.from.y) * (connection.to.y - connection.from.y)) / length - length;
            if (std::fabs(past) <= TUNED || past >= length || length + past <= 0.0f)
                return std::nullopt;

            float const tuned =
                how == Takeoff::RunOff ? wanted * (length - past) / length : wanted * length / (length + past);
            // What a wall cut short is not made longer by speed
            if (tuned > speed && speed < fullSpeed && answer.arc.contact == Contact::None)
                slowed = true;

            float const next = std::min(tuned, speed);
            if (std::fabs(next - wanted) < 0.001f)
                return std::nullopt;

            wanted = next;
        }

        return std::nullopt;
    };

    std::optional<Answer> found = fly(plan.how == Crossing::RunOff ? Takeoff::RunOff : Takeoff::Jump, plan.speed);
    if (!found && plan.how == Crossing::RunOff)
    {
        // No ledge within reach, or the fall ends elsewhere: a drop can be jumped down too
        std::optional<float> const airTime = AirTime(rise, JUMP_VELOCITY);
        if (airTime && *airTime > 0.0f)
        {
            float const wanted = length / *airTime;
            if (wanted <= speed)
                found = fly(Takeoff::Jump, wanted);
            else if (wanted <= fullSpeed)
                slowed = true;
        }
    }

    if (found)
        return {CrossingStep::Fly, "none", std::move(*found)};

    return slowed ? CrossingChoice{CrossingStep::Wait, "too_slow", {}} : without(why);
}
}  // namespace Acore::JumpArc

#endif
