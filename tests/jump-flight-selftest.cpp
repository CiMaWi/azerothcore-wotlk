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

// Offline selftest of how a unit flies an arc (src/server/game/Movement/JumpFlight.h; jump movement JM2a to JM2c):
// each segment once and in order, what an update does in every phase of the flight, the fall that follows a lost
// spline, the landing told once and after all segments, and the height its fall counts from. Run by the hub's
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
    Check(landing && landing->outcome == Outcome::Landed, "a floor takes no fall away");
    Check(landing && Near(landing->highest, apex), "the fall counts from the apex inside the segment");
    Check(!floor.Land(), "the fall costs once");

    Flight water(ThreeSegments(Outcome::Liquid));
    landing = LandingOf(water);
    Check(landing && landing->outcome == Outcome::Liquid, "water takes the fall, and is a landing");
    Check(!water.Land(), "a landing in water is told once");

    Flight abyss(ThreeSegments(Outcome::Void));
    landing = LandingOf(abyss);
    Check(landing && landing->outcome == Outcome::Void, "the void is an end, told as what it is");
    Check(!abyss.Land(), "the void is told once");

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

Moment When(bool own, bool ended, bool whole)
{
    Moment moment;
    moment.ownSpline = own;
    moment.splineEnded = ended;
    moment.splineWhole = whole;
    return moment;
}

// The phases of the flight at an update, with everything that may happen to the unit since the last one
void Updates()
{
    Moment const flying = When(true, false, false);
    Moment const between = When(true, true, true);
    Moment const stopped = When(true, true, false);
    Moment const taken = When(false, false, false);
    Moment const takenOver = When(false, true, true);

    Check(StepAt(flying) == Step::Wait, "in the air: the spline flies on");
    Check(StepAt(between) == Step::Next, "a spline at its end: the next segment or the landing");
    Check(StepAt(stopped) == Step::FallOn, "a spline that ends early: falls on");
    Check(StepAt(taken) == Step::FallOn, "another spline that runs: falls on");
    Check(StepAt(takenOver) == Step::FallOn, "another spline that got to its end is no end of the arc");

    for (Moment moment : {flying, between, stopped, taken, takenOver})
        for (bool due : {false, true})
            for (bool aboard : {false, true})
            {
                moment.inFlight = false;
                moment.teleportDue = due;
                moment.aboard = aboard;
                Check(StepAt(moment) == Step::Leave, "an arc ended from outside does nothing more, in any phase");
            }

    auto due = [](Moment moment)
    {
        moment.teleportDue = true;
        return StepAt(moment);
    };
    Check(due(flying) == Step::Wait, "a teleport to come: the spline flies on");
    Check(due(between) == Step::Next, "a teleport to come: what ended lands");
    Check(due(stopped) == Step::Wait, "a teleport to come has stopped the spline: no new fall");
    Check(due(taken) == Step::Wait && due(takenOver) == Step::Wait, "a teleport to come: no fall after another spline");

    auto aboard = [](Moment moment)
    {
        moment.aboard = true;
        return StepAt(moment);
    };
    Check(aboard(flying) == Step::Wait, "aboard with its own spline: flies on");
    Check(aboard(between) == Step::Next, "aboard with its own spline: lands");
    Check(aboard(taken) == Step::Wait, "boarding: the way to the seat is flown");
    Check(aboard(takenOver) == Step::Leave && aboard(stopped) == Step::Leave, "aboard: the seat holds it");
}

// A sweep of a lost flight: a straight fall
Trajectory Fall(Point const& from, float toZ, Outcome outcome = Outcome::Landed)
{
    Trajectory arc;
    arc.outcome = outcome;
    arc.takeoff = from;
    arc.landing = {from.x, from.y, toZ};
    arc.segments.push_back({from, arc.landing, 1000, -1.0f, SegmentKind::Parabolic});
    return arc;
}

void Losses()
{
    float const apex = 100.0f + ApexHeight(JUMP_VELOCITY);

    Flight speeds(ThreeSegments(Outcome::Landed));
    Point const before = speeds.Velocity();
    Check(before.x == 0.0f && before.z == 0.0f, "no speed before the first segment");
    speeds.Next();
    Point const atFirst = speeds.Velocity();
    Check(Near(atFirst.x, 6.0f) && Near(atFirst.y, 0.0f) && Near(atFirst.z, JUMP_VELOCITY),
          "the speed at the take-off");
    speeds.SetFlown(0.5f);
    Point const midway = speeds.Velocity();
    Check(Near(midway.x, 6.0f) && Near(midway.z, JUMP_VELOCITY - GRAVITY * 0.25f), "the speed on the way");
    speeds.Next();
    // Down the wall from there: -1.6 yd/s, the terminal speed is far
    Check(Near(speeds.Velocity().x, 0.0f) && speeds.Velocity().z > -2.0f, "a new segment is flown from its start");
    speeds.Next();
    speeds.SetFlown(0.7f);
    Check(Near(speeds.Velocity().z, -TERMINAL_VELOCITY), "the terminal speed stays");

    // Lost after the apex, which counts still; the new arc starts lower
    Flight late(ThreeSegments(Outcome::Landed));
    late.Next();
    late.SetFlown(1.0f);
    Trajectory const rest = Fall({3.0f, 0.0f, 90.0f}, 50.0f);
    Check(late.FallOn(rest), "falls on");
    Check(!late.Land(), "no landing before the new arc is flown");
    Segment const* segment = late.Next();
    Check(segment && segment->durationMs == 1000 && !late.Next(), "the new arc's segments, not the old one's");
    std::optional<FlightLanding> landing = late.Land();
    Check(landing && Near(landing->highest, apex), "the fall counts from the lost arc's apex");
    Check(landing && landing->outcome == Outcome::Landed && !late.Land(), "it lands once");

    // Lost on the way up: what was not reached does not count
    Flight early(ThreeSegments(Outcome::Landed));
    early.Next();
    early.SetFlown(0.2f);
    float const height = 100.0f + JUMP_VELOCITY * 0.1f - 0.5f * GRAVITY * 0.01f;
    early.FallOn(Fall({0.6f, 0.0f, 100.5f}, 50.0f, Outcome::Liquid));
    landing = LandingOf(early);
    Check(landing && Near(landing->highest, height), "an apex never reached does not count");
    Check(landing && landing->outcome == Outcome::Liquid, "the new arc's end is the end");

    // Lost on the walk down to an edge: nothing has fallen yet
    Trajectory runOff;
    runOff.outcome = Outcome::Landed;
    runOff.takeoff = {2.0f, 0.0f, 48.0f};
    runOff.landing = {8.0f, 0.0f, 40.0f};
    runOff.segments.push_back({{0.0f, 0.0f, 50.0f}, runOff.takeoff, 286, 0.0f, SegmentKind::Linear});
    runOff.segments.push_back({runOff.takeoff, runOff.landing, 911, 0.0f, SegmentKind::Parabolic});
    Flight walking(runOff);
    walking.Next();
    walking.SetFlown(0.5f);
    Check(Near(walking.Velocity().z, 0.0f) && Near(walking.Velocity().x, 2.0f / 0.286f), "a walk does not fall");
    walking.FallOn(Fall({1.0f, 0.0f, 47.0f}, 40.0f));
    landing = LandingOf(walking);
    Check(landing && Near(landing->highest, 47.0f), "a fall from the walk counts from there");

    // It stands on floor where it lost the spline
    Flight grounded(ThreeSegments(Outcome::Landed));
    grounded.Next();
    grounded.SetFlown(1.0f);
    Trajectory here;
    here.outcome = Outcome::Landed;
    here.takeoff = here.landing = {3.0f, 0.0f, 90.0f};
    Check(grounded.FallOn(here) && !grounded.Next(), "on floor already: nothing left to fly");
    landing = grounded.Land();
    Check(landing && Near(landing->highest, apex), "on floor already: the fall until there counts");
}

// A spell's jump ordered in the air: its own spline first, then the fall from its end
void Carried()
{
    Trajectory const jump = CarryThenFall({0.0f, 0.0f, 90.0f}, {9.0f, 0.0f, 60.0f}, Fall({9.0f, 0.0f, 60.0f}, 40.0f));
    Check(Flight::CanFly(jump), "a jump and its fall fly");
    Flight whole(jump);
    Segment const* segment = whole.Next();
    Check(segment && Near(segment->end.x, 9.0f) && Near(segment->end.z, 60.0f), "the jump comes first");
    Check(!whole.OnFoot(), "a jump is not on foot");
    segment = whole.Next();
    Check(segment && segment->durationMs == 1000 && !whole.Next(), "then the fall");
    std::optional<FlightLanding> landing = whole.Land();
    Check(landing && Near(landing->highest, 60.0f), "the fall counts from the jump's end");

    // Its end is on floor, or where the unit already is
    Trajectory here;
    here.outcome = Outcome::Landed;
    here.takeoff = here.landing = {9.0f, 0.0f, 60.0f};
    Flight grounded(CarryThenFall({0.0f, 0.0f, 90.0f}, here.landing, here));
    Check(grounded.Next() && !grounded.Next(), "a jump to floor has no fall");
    landing = grounded.Land();
    Check(landing && Near(landing->highest, 60.0f), "a jump to floor costs nothing");

    // Lost on the way up to its end, which it never reached
    Flight lost(CarryThenFall({0.0f, 0.0f, 30.0f}, {9.0f, 0.0f, 60.0f}, Fall({9.0f, 0.0f, 60.0f}, 0.0f)));
    lost.Next();
    lost.SetFlown(0.5f);
    Check(Near(lost.Velocity().x, 0.0f) && Near(lost.Velocity().z, 0.0f), "a carried unit has no speed of its own");
    lost.FallOn(Fall({4.0f, 0.0f, 45.0f}, 0.0f));
    landing = LandingOf(lost);
    Check(landing && Near(landing->highest, 45.0f), "a fall from the jump counts from there");

    // Lost in the fall after it: the fall's start counts, the jump's does not
    Flight late(jump);
    late.Next();
    late.Next();
    late.SetFlown(0.5f);
    late.FallOn(Fall({9.0f, 0.0f, 50.0f}, 40.0f));
    landing = LandingOf(late);
    Check(landing && Near(landing->highest, 60.0f), "a fall lost after the jump counts from the jump's end");

    Check(!Flight::CanFly(CarryThenFall({}, {}, ThreeSegments(Outcome::StepCap))), "a jump to nowhere does not fly");
}

// Where a stun, a root or a death still finds the unit on floor
void Walks()
{
    Trajectory runOff;
    runOff.outcome = Outcome::Landed;
    runOff.takeoff = {2.0f, 0.0f, 48.0f};
    runOff.landing = {8.0f, 0.0f, 40.0f};
    runOff.segments.push_back({{0.0f, 0.0f, 50.0f}, runOff.takeoff, 286, 0.0f, SegmentKind::Linear});
    runOff.segments.push_back({runOff.takeoff, runOff.landing, 911, 0.0f, SegmentKind::Parabolic});
    Flight walk(runOff);
    Check(!walk.OnFoot(), "nothing given out yet: not on a walk");
    walk.Next();
    Check(walk.OnFoot(), "the walk's start is on foot");
    walk.SetFlown(0.7f);
    Check(walk.OnFoot(), "the walk is on foot up to its last step");
    walk.SetFlown(0.8f);
    Check(!walk.OnFoot(), "the last step leads past the edge");
    walk.SetFlown(1.0f);
    Check(!walk.OnFoot(), "the walk's end is past the edge");
    walk.Next();
    Check(!walk.OnFoot(), "the fall is not on foot");

    runOff.takeoff.x = runOff.segments[0].end.x = WALK_STEP;
    Flight step(runOff);
    step.Next();
    Check(step.OnFoot(), "before a walk of one step the unit stands");
    step.SetFlown(0.5f);
    Check(!step.OnFoot(), "a walk of one step leads past the edge");

    Trajectory jump = ThreeSegments(Outcome::Landed);
    jump.landing.x = jump.segments[2].end.x = 13.0f;
    Flight arc(jump);
    arc.Next();
    Check(!arc.OnFoot(), "a jump's start is not on foot");
    arc.Next();
    arc.Next();
    Check(!arc.OnFoot(), "a straight fall is not on foot");
}

void NoEndlessLosses()
{
    // Without an end the unit would hang again
    Flight cut(ThreeSegments(Outcome::Landed));
    cut.Next();
    Check(!cut.FallOn(Fall({0.0f, 0.0f, 100.0f}, 50.0f, Outcome::StepCap)), "a sweep that ends in the air is refused");
    Point const end = cut.SkipToEnd();
    Check(Near(end.x, 3.0f) && Near(end.z, -80.0f), "it is put at the end of the arc it had");
    Check(!cut.Next(), "nothing is flown after that");
    std::optional<FlightLanding> const landing = cut.Land();
    Check(landing && Near(landing->highest, 100.0f + ApexHeight(JUMP_VELOCITY)), "that landing costs the arc's fall");

    Flight held(ThreeSegments(Outcome::Landed));
    held.Next();
    uint32 losses = 0;
    while (losses < 100 && held.FallOn(Fall({0.0f, 0.0f, 100.0f}, 50.0f)))
    {
        held.Next();
        ++losses;
    }

    Check(losses == Flight::MAX_LOSSES, "a spline taken again and again does not hold it in the air");
    Check(Near(held.SkipToEnd().z, 50.0f), "it is put at the end of the last sweep");
}

void KindsAndTime()
{
    Check(ChosenKind(ThreeSegments(Outcome::Landed)) == FlightKind::Jump, "what rises at the start is a jump");
    Trajectory const drop = Fall({0.0f, 0.0f, 100.0f}, 50.0f);
    Check(ChosenKind(drop) == FlightKind::RunOff, "what does not rise runs off");

    Trajectory walked = drop;
    walked.segments.insert(walked.segments.begin(), {{-2.0f, 0.0f, 100.0f}, walked.takeoff, 286, 0.0f,
                                                     SegmentKind::Linear});
    Check(ChosenKind(walked) == FlightKind::RunOff, "with a walk to the edge too");

    Flight flight(walked, FlightKind::RunOff);
    flight.Pass(1000);
    flight.Next();
    flight.Pass(300);
    flight.Next();
    flight.Pass(400);
    flight.Pass(50);
    std::optional<FlightLanding> landing = flight.Land();
    Check(landing && landing->airMs == 450, "the walk to the edge is no time in the air");
    Check(landing && landing->kind == FlightKind::RunOff, "the landing tells the kind");

    Flight lost(ThreeSegments(Outcome::Landed), FlightKind::Jump);
    lost.Next();
    lost.Pass(200);
    lost.FallOn(drop);
    lost.Next();
    lost.Pass(300);
    landing = lost.Land();
    Check(landing && landing->airMs == 500, "the time in the air goes on over a lost arc");
    Check(landing && landing->kind == FlightKind::Fall, "what follows a lost arc is a fall");
}

// A walk over floor before the arc: a jump from farther along, or a run-off whose edge lies beyond the floor found
void AfterAWalk()
{
    Trajectory const jump = ThreeSegments(Outcome::Landed);
    Trajectory const longer = AfterWalk({-3.5f, 0.0f, 101.0f}, 7.0f, jump);
    Check(longer.segments.size() == 4 && longer.segments[0].durationMs == 500 && IsWalk(longer.segments[0]),
          "the walk takes its yards at the speed");
    Check(Near(SegmentVelocity(longer.segments[0]), std::hypot(3.5f, 1.0f) / 0.5f), "and leads down to the take-off");
    Check(ChosenKind(longer) == FlightKind::Jump, "a jump after a walk is a jump");
    Check(Near(HighestPoint(longer), HighestPoint(jump)), "the walk's height is no part of the fall");

    Flight flight(longer, FlightKind::Jump);
    flight.Next();
    flight.Pass(500);
    flight.SetFlown(0.5f);
    Check(flight.OnFoot(), "a stun on the walk ends it there");
    flight.Next();
    flight.Pass(300);
    Check(!flight.OnFoot(), "in the air it does not");
    std::optional<FlightLanding> const landing = LandingOf(flight);
    Check(landing && landing->airMs == 300 && landing->kind == FlightKind::Jump, "the walk is no time in the air");

    Trajectory edge = Fall({2.0f, 0.0f, 100.0f}, 50.0f);
    edge.segments.insert(edge.segments.begin(), {{0.0f, 0.0f, 100.0f}, edge.takeoff, 286, 0.0f, SegmentKind::Linear});
    Trajectory const off = AfterWalk({-1.4f, 0.0f, 100.0f}, 7.0f, edge);
    Check(off.segments.size() == edge.segments.size() + 1 && ChosenKind(off) == FlightKind::RunOff,
          "a run-off after a walk is a run-off");

    Check(AfterWalk(jump.takeoff, 7.0f, jump).segments.size() == 3, "no walk where it takes off");
    Check(AfterWalk({-3.5f, 0.0f, 100.0f}, 7.0f, Trajectory()).segments.empty(), "no walk to no arc");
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
    Updates();
    Losses();
    Walks();
    Carried();
    NoEndlessLosses();
    KindsAndTime();
    AfterAWalk();
    Refusals();
    std::cout << "jump-flight: " << passed << " passed, " << failed << " failed\n";
    return failed ? 1 : 0;
}
