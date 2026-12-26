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

// Offline selftest of how a unit flies an arc (src/server/game/Movement/JumpFlight.h; jump movement JM2a): each segment
// once and in order, the landing told once and after them, and the height its fall counts from. Run by the hub's
// tools/selftests.js (tests/selftests.json).

#include "JumpFlight.h"
#include <cmath>
#include <iostream>
#include <string>

using namespace Acore::JumpArc;

namespace
{
int passed = 0;
int failed = 0;

void Check(bool ok, std::string const& name)
{
    ++(ok ? passed : failed);
    if (!ok)
        std::cout << "FAILED: " << name << "\n";
}

bool Near(float value, float expected) { return std::fabs(value - expected) < 0.01f; }

// Up, against a wall, down it to the terminal velocity, and on in a straight line
Trajectory ThreeSegments(Outcome outcome)
{
    Trajectory arc;
    arc.outcome = outcome;
    arc.takeoff = {0.0f, 0.0f, 100.0f};
    arc.landing = {3.0f, 0.0f, -80.0f};
    float const wallVz = JUMP_VELOCITY - GRAVITY * 0.5f;
    float const wallZ = 100.0f + JUMP_VELOCITY * 0.5f - 0.5f * GRAVITY * 0.25f;
    arc.segments.push_back({arc.takeoff, {3.0f, 0.0f, wallZ}, 500, JUMP_VELOCITY, SegmentKind::Parabolic});
    arc.segments.push_back({{3.0f, 0.0f, wallZ}, {3.0f, 0.0f, 10.0f}, 3000, wallVz, SegmentKind::Parabolic});
    arc.segments.push_back({{3.0f, 0.0f, 10.0f}, arc.landing, 1496, -TERMINAL_VELOCITY, SegmentKind::Linear});
    return arc;
}

void Segments()
{
    Flight flight(ThreeSegments(Outcome::Landed));
    Segment const* first = flight.Next();
    Check(first && first->durationMs == 500 && !flight.Land(), "the first segment, no landing yet");
    Segment const* second = flight.Next();
    Check(second && second->durationMs == 3000 && !flight.Land(), "the second segment, no landing yet");
    Segment const* third = flight.Next();
    Check(third && third->durationMs == 1496, "the third segment");
    Check(!flight.Next() && !flight.Next(), "no segment after the last");

    Check(first && Near(AmplitudeOf(*first), GRAVITY * 0.25f / 8.0f), "a parabola of the segment's own duration");
    Check(third && AmplitudeOf(*third) == 0.0f, "a straight line has no parabola");
}

std::optional<FlightLanding> LandingOf(Flight& flight)
{
    while (flight.Next())
        ;

    return flight.Land();
}

void Landings()
{
    float const apex = 100.0f + ApexHeight(JUMP_VELOCITY);

    Flight floor(ThreeSegments(Outcome::Landed));
    std::optional<FlightLanding> landing = LandingOf(floor);
    Check(landing && landing->onFloor, "a floor takes no fall away");
    Check(landing && Near(landing->highest, apex), "the fall counts from the apex inside the segment");
    Check(!floor.Land(), "the fall costs once");

    Flight water(ThreeSegments(Outcome::Liquid));
    landing = LandingOf(water);
    Check(landing && !landing->onFloor, "water takes the fall, and is a landing");
    Check(!water.Land(), "a landing in water is told once");

    Flight abyss(ThreeSegments(Outcome::Void));
    Check(!LandingOf(abyss), "nobody lands in the void");

    // A run off an edge, down a slope first: that way down is walked
    Trajectory runOff;
    runOff.outcome = Outcome::Landed;
    runOff.takeoff = {2.0f, 0.0f, 48.0f};
    runOff.landing = {8.0f, 0.0f, 40.0f};
    runOff.segments.push_back({{0.0f, 0.0f, 50.0f}, runOff.takeoff, 286, 0.0f, SegmentKind::Linear});
    runOff.segments.push_back({runOff.takeoff, runOff.landing, 911, 0.0f, SegmentKind::Parabolic});
    Flight walked(runOff);
    landing = LandingOf(walked);
    Check(landing && Near(landing->highest, 48.0f), "the fall counts from the edge, not from the walk to it");

    // A ceiling before the apex
    Trajectory low;
    low.outcome = Outcome::Landed;
    low.segments.push_back({{0.0f, 0.0f, 0.0f}, {1.0f, 0.0f, 0.7f}, 100, JUMP_VELOCITY, SegmentKind::Parabolic});
    low.segments.push_back({{1.0f, 0.0f, 0.7f}, {3.0f, 0.0f, 0.0f}, 269, 0.0f, SegmentKind::Parabolic});
    Flight ducked(low);
    landing = LandingOf(ducked);
    Check(landing && Near(landing->highest, 0.7f), "under a ceiling the fall counts from the ceiling");
}

void Refusals()
{
    Check(Flight::CanFly(ThreeSegments(Outcome::Landed)), "an arc to floor flies");
    Check(Flight::CanFly(ThreeSegments(Outcome::Liquid)), "an arc into water flies");
    Check(Flight::CanFly(ThreeSegments(Outcome::Void)), "an arc into the void flies");
    Check(!Flight::CanFly(ThreeSegments(Outcome::DropCap)), "an arc cut in the air does not fly: too deep");
    Check(!Flight::CanFly(ThreeSegments(Outcome::StepCap)), "an arc cut in the air does not fly: too long");

    Trajectory inPlace;
    inPlace.outcome = Outcome::Landed;
    Check(!Flight::CanFly(inPlace), "an arc that lands where it starts is no flight");
}
}  // namespace

int main()
{
    Segments();
    Landings();
    Refusals();
    std::cout << "jump-flight: " << passed << " passed, " << failed << " failed\n";
    return failed ? 1 : 0;
}
