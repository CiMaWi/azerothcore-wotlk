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
#include <cstddef>
#include <optional>
#include <utility>

// How a unit flies a swept arc, without the unit: which segment comes next and what the end costs. No game types, so
// that the rules are proven without a server; JumpMovementGenerator flies them.
namespace Acore::JumpArc
{
// The parabola of the segment's spline; 0: a straight line.
inline float AmplitudeOf(Segment const& segment)
{
    return segment.kind == SegmentKind::Parabolic ? ParabolicAmplitude(segment.durationMs) : 0.0f;
}

struct FlightLanding
{
    bool onFloor = false;   // the fall counts; water takes it
    float highest = 0.0f;   // the height it counts from
};

class Flight
{
public:
    explicit Flight(Trajectory arc) : _arc(std::move(arc)) { }

    // Only an arc whose end is known leaves nobody in the air; one that lands where it starts is no flight.
    static bool CanFly(Trajectory const& arc) { return arc.Ends() && !arc.segments.empty(); }

    // The segment to fly once the one before has ended, each once; nullptr when all are flown.
    Segment const* Next() { return _next < _arc.segments.size() ? &_arc.segments[_next++] : nullptr; }

    // The landing, told once, after the last segment was given out. None in the void.
    std::optional<FlightLanding> Land()
    {
        if (_landed || _next < _arc.segments.size() || !_arc.Landed())
            return std::nullopt;

        _landed = true;
        return FlightLanding{_arc.outcome == Outcome::Landed, HighestPoint(_arc)};
    }

private:
    Trajectory _arc;
    std::size_t _next = 0;
    bool _landed = false;
};
}  // namespace Acore::JumpArc

#endif
