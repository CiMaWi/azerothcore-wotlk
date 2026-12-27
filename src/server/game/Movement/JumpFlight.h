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

#ifndef ACORE_JUMPFLIGHT_H
#define ACORE_JUMPFLIGHT_H

#include "JumpArc.h"
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>
#include <utility>

// How a unit flies a swept arc, without the unit: which segment comes next, what becomes of an arc that is disturbed,
// and what the end costs. No game types, so that the rules are proven without a server; JumpMovementGenerator flies
// them.
namespace Acore::JumpArc
{
// The parabola of the segment's spline; 0: a straight line.
inline float AmplitudeOf(Segment const& segment)
{
    return segment.kind == SegmentKind::Parabolic ? ParabolicAmplitude(segment.durationMs) : 0.0f;
}

// The walk to an edge (WalkOff); any other straight line falls.
inline bool IsWalk(Segment const& segment)
{
    return segment.kind == SegmentKind::Linear && segment.startVz >= 0.0f;
}

// A move the arc did not sweep: a spell's jump, on a spline of its own. It has neither time nor speed here.
inline bool IsCarried(Segment const& segment)
{
    return !segment.durationMs;
}

// A spell's jump and the fall from its end. It is no fall itself: a client's, too, begins where the spline ends.
inline Trajectory CarryThenFall(Point const& from, Point const& to, Trajectory fall)
{
    fall.segments.insert(fall.segments.begin(), {from, to, 0, 0.0f, SegmentKind::Parabolic});
    return fall;
}

// What the flight meets at an update of its unit.
struct Moment
{
    bool inFlight = true;      // false: ended from outside, for a unit that is elsewhere now
    bool ownSpline = true;     // the unit's spline is the one the flight launched last
    bool splineEnded = false;  // it moves the unit no more...
    bool splineWhole = false;  // ...and got to its end
    bool teleportDue = false;  // a teleport waits for the end of the unit's update
    bool aboard = false;       // a vehicle or a transport carries the unit
};

enum class Step : uint8
{
    Wait,
    Next,    // the next segment, or the landing after the last
    FallOn,  // the spline was taken or stopped in the air: on along a new sweep from there
    Leave    // over, without a landing
};

constexpr Step StepAt(Moment const& moment)
{
    if (!moment.inFlight)
        return Step::Leave;

    if (moment.ownSpline && !moment.splineEnded)
        return Step::Wait;

    if (moment.ownSpline && moment.splineWhole)
        return Step::Next;

    // The teleport has stopped the spline already. It ends the arc, or it is refused after all and the unit falls on.
    if (moment.teleportDue)
        return Step::Wait;

    // What carries the unit holds it, once the way to the seat is done; nothing is swept there.
    if (moment.aboard)
        return moment.splineEnded ? Step::Leave : Step::Wait;

    return Step::FallOn;
}

enum class FlightKind : uint8
{
    Jump,
    RunOff,
    Fall  // nobody chose it: a knock, a pull, or the rest of a flight that lost its arc
};

// The names as logs write them
constexpr char const* KindName(FlightKind kind)
{
    switch (kind)
    {
        case FlightKind::Jump:
            return "jump";
        case FlightKind::RunOff:
            return "run_off";
        case FlightKind::Fall:
            return "fall";
    }

    return "?";
}

// Of an arc a unit chose; a walk before it tells nothing
inline FlightKind ChosenKind(Trajectory const& arc)
{
    auto const leaves =
        std::find_if(arc.segments.begin(), arc.segments.end(), [](Segment const& segment) { return !IsWalk(segment); });
    return leaves != arc.segments.end() && leaves->startVz > 0.0f ? FlightKind::Jump : FlightKind::RunOff;
}

// The arc with a straight walk over floor before it, from there to where it begins
inline Trajectory AfterWalk(Point const& from, float speed, Trajectory arc)
{
    if (arc.segments.empty() || speed <= 0.0f)
        return arc;

    Point const to = arc.segments.front().start;
    float const yards = std::hypot(to.x - from.x, to.y - from.y);
    uint32 const ms = static_cast<uint32>(yards / speed * 1000.0f + 0.5f);
    // One without a time would be a spell's move (IsCarried)
    if (ms)
        arc.segments.insert(arc.segments.begin(), {from, to, ms, 0.0f, SegmentKind::Linear});

    return arc;
}

struct FlightLanding
{
    Outcome outcome = Outcome::Landed;  // on floor the fall counts; water takes it; the void kills
    float highest = 0.0f;               // the height the fall counts from
    FlightKind kind = FlightKind::Fall;
    uint32 airMs = 0;                   // from the edge or the take-off, over every arc of the flight
};

class Flight
{
public:
    // Whatever takes the spline at every update would hold the unit in the air: after so many it is put at the end.
    static constexpr uint32 MAX_LOSSES = 5;

    explicit Flight(Trajectory arc, FlightKind kind = FlightKind::Fall) : _arc(std::move(arc)), _kind(kind) { }

    // Only an arc whose end is known leaves nobody in the air; one that lands where it starts is no flight.
    static bool CanFly(Trajectory const& arc) { return arc.Ends() && !arc.segments.empty(); }

    // The segment to fly once the one before has ended, each once; nullptr when all are flown.
    Segment const* Next()
    {
        if (_next >= _arc.segments.size())
            return nullptr;

        _flown = 0.0f;
        return &_arc.segments[_next++];
    }

    // How far the segment given out last is flown, 0 to 1. A share, as Launch may have stretched its time.
    void SetFlown(float share) { _flown = share; }

    // The time since the update before; the walk to an edge is none in the air.
    void Pass(uint32 ms)
    {
        if (_next && !IsWalk(Current()))
            _airMs += ms;
    }

    // On the walk to an edge, with floor below; the walk's last step leads past the edge.
    bool OnFoot() const
    {
        if (!_next || !IsWalk(Current()))
            return false;

        Segment const& walk = Current();
        float const length = std::hypot(walk.end.x - walk.start.x, walk.end.y - walk.start.y);
        // The hair is for a walk of one step, at whose start the unit stands
        return length * (1.0f - _flown) > WALK_STEP - 0.01f;
    }

    // The speed the unit has there; none of its own while it is carried.
    Point Velocity() const
    {
        if (!_next || !Current().durationMs)
            return {};

        Segment const& segment = Current();
        float const seconds = static_cast<float>(segment.durationMs) / 1000.0f;
        // A straight line falls at its own speed all along; the walk to an edge does not fall, whatever its slope.
        float const vz = segment.kind == SegmentKind::Linear ? segment.startVz : VerticalSpeedAt(segment, FlownMs());
        return {(segment.end.x - segment.start.x) / seconds, (segment.end.y - segment.start.y) / seconds, vz};
    }

    // Goes on along a new sweep from where the unit lost this arc's spline; the fall counts from the highest point of
    // both. False, and the arc stays: the sweep ends in the air, or the spline was lost too often.
    bool FallOn(Trajectory rest)
    {
        if (!rest.Ends() || ++_losses > MAX_LOSSES)
            return false;

        _highest = std::max(_highest, HighestSoFar());
        _arc = std::move(rest);
        _kind = FlightKind::Fall;
        _next = 0;
        _flown = 0.0f;
        return true;
    }

    // Counts every segment as flown; the arc's end, where the unit has to be put.
    Point SkipToEnd()
    {
        _next = _arc.segments.size();
        return _arc.landing;
    }

    // The end, told once, after the last segment was given out.
    std::optional<FlightLanding> Land()
    {
        if (_landed || _next < _arc.segments.size())
            return std::nullopt;

        _landed = true;
        return FlightLanding{_arc.outcome, std::max(_highest, HighestPoint(_arc)), _kind, _airMs};
    }

private:
    Segment const& Current() const { return _arc.segments[_next - 1]; }
    uint32 FlownMs() const { return static_cast<uint32>(static_cast<float>(Current().durationMs) * _flown + 0.5f); }

    float HighestSoFar() const
    {
        // On the walk to an edge it has not left the ground yet; a carried unit does not fall.
        if (!_next || IsWalk(Current()) || IsCarried(Current()))
            return std::numeric_limits<float>::lowest();

        Trajectory flown = _arc;
        flown.segments.resize(_next);
        flown.segments.back().end = PositionAt(Current(), FlownMs());
        flown.segments.back().durationMs = FlownMs();
        return HighestPoint(flown);
    }

    Trajectory _arc;
    FlightKind _kind;
    uint32 _airMs = 0;
    std::size_t _next = 0;
    float _flown = 0.0f;
    float _highest = std::numeric_limits<float>::lowest();  // of the arcs lost before this one
    uint32 _losses = 0;
    bool _landed = false;
};
}  // namespace Acore::JumpArc

#endif
