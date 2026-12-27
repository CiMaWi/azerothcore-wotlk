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

#ifndef ACORE_MOVEPIECES_H
#define ACORE_MOVEPIECES_H

#include "PathStretches.h"
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

// The pieces of a way that are ordered one after the other: one move packet carries each (pathing PA115a, G505), and
// each ends where an arc has to go on (jump-movement JM8a). Written for any list of points with x, y and z, so that
// its selftest (tests/move-pieces-selftest.cpp) needs no game types.
namespace Movement
{
// A linear move packet packs its points as offsets from the middle between its ends, in 11, 11 and 10 bits of
// 0.25 yd (ByteBuffer::appendPackXYZ), that is 256 yd across and 128 yd up or down. Points in a box of 250 x 250 x
// 124 yd lie within that range of every point in it, so of the middle; the rest of the range is left to the first
// point, which MoveSplineInit::Launch replaces with the unit's place.
constexpr float PIECE_ACROSS = 250.0f;
constexpr float PIECE_HIGH = 124.0f;

// The index past the last point of the piece that starts at first. A piece holds two points at least, so pieces
// that each start where the last one ended reach the path's end.
template <class Points>
std::size_t PacketReachOf(Points const& path, std::size_t first = 0)
{
    if (first >= path.size())
        return path.size();

    float lowX = path[first].x;
    float lowY = path[first].y;
    float lowZ = path[first].z;
    float highX = lowX;
    float highY = lowY;
    float highZ = lowZ;
    std::size_t end = first + 1;
    for (; end < path.size(); ++end)
    {
        float const nextLowX = std::min(lowX, path[end].x);
        float const nextLowY = std::min(lowY, path[end].y);
        float const nextLowZ = std::min(lowZ, path[end].z);
        float const nextHighX = std::max(highX, path[end].x);
        float const nextHighY = std::max(highY, path[end].y);
        float const nextHighZ = std::max(highZ, path[end].z);
        if (end > first + 1 && (nextHighX - nextLowX > PIECE_ACROSS || nextHighY - nextLowY > PIECE_ACROSS ||
                                nextHighZ - nextLowZ > PIECE_HIGH))
            break;

        lowX = nextLowX;
        lowY = nextLowY;
        lowZ = nextLowZ;
        highX = nextHighX;
        highY = nextHighY;
        highZ = nextHighZ;
    }

    return end;
}

// A way that one packet does not carry: path keeps its first piece and rest gets the remainder, from the piece's
// last point on (a piece ends where the next one starts). False, and nothing changed, when one packet carries it.
template <class Points>
bool CutFirstPiece(Points& path, Points& rest)
{
    std::size_t const reach = PacketReachOf(path);
    if (reach >= path.size())
        return false;

    rest.assign(path.begin() + (reach - 1), path.end());
    path.resize(reach);
    return true;
}

// The index past the last point of the way's first piece for a unit that flies arcs: what one packet carries, or less,
// up to the take-off of the first connection that is not walked. 1: the way starts at that take-off, and the arc is
// next. walked(stretch) is asked only for the connections the packet would cross.
template <class Points, class Walked>
std::size_t PieceReachOf(Points const& path, Acore::PathStretches::Stretches const& stretches, Walked&& walked)
{
    std::size_t const reach = PacketReachOf(path);
    for (Acore::PathStretches::Stretch const& stretch : stretches)
        if (stretch.kind == Acore::PathStretches::StretchKind::Connection && stretch.from + 1 < reach &&
            !walked(stretch))
            return stretch.from + 1;

    return reach;
}

// The way from its point first on: what is left where a piece ends
template <class Points>
void CutPassedPoints(Points& path, Acore::PathStretches::Stretches& stretches, std::size_t first)
{
    path.erase(path.begin(), path.begin() + first);
    Acore::PathStretches::CutFront(stretches, std::uint32_t(first));
}

// The rest of a way (not empty) from the unit's place, which a spline must begin with: it takes the place of the first
// passed points. The way's last point always stays.
template <class Points>
void ReplaceFirstPoints(Points& path, Acore::PathStretches::Stretches& stretches,
                        typename Points::value_type const& place, std::size_t passed)
{
    passed = std::min(passed, path.size() - 1);
    path.erase(path.begin(), path.begin() + passed);
    path.insert(path.begin(), place);
    Acore::PathStretches::ReplaceFront(stretches, std::uint32_t(passed));
}

enum class AfterArc : std::uint8_t
{
    Arrived,   // the connection's far end is the way's
    GoOn,      // the way's points up to the far end are passed
    Elsewhere  // the rest of the way does not start here
};

// How a way that starts with a connection goes on after the arc over it: place is where the unit is, landing where the
// arc was to end, which was found near enough to the far end before the take-off.
template <class Points, class Place, class Landing>
AfterArc AfterArcOf(Points const& path, Acore::PathStretches::Stretches const& stretches, Place const& place,
                    Landing const& landing)
{
    constexpr float NEAR_ACROSS = 0.5f;
    constexpr float NEAR_HIGH = 1.07f;
    if (!Acore::PathStretches::StartsWithConnection(stretches) ||
        std::hypot(place.x - landing.x, place.y - landing.y) > NEAR_ACROSS ||
        std::fabs(place.z - landing.z) > NEAR_HIGH)
        return AfterArc::Elsewhere;

    return stretches.front().to + 1 < path.size() ? AfterArc::GoOn : AfterArc::Arrived;
}
}  // namespace Movement

#endif
