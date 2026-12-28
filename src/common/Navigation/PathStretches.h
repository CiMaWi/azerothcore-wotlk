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

#ifndef ACORE_PATHSTRETCHES_H
#define ACORE_PATHSTRETCHES_H

#include <algorithm>
#include <cstdint>
#include <vector>

// The stretches of a way: its pieces that are not walked on floor (PathGenerator::GetStretches). A stretch names two
// points of the way by index, so whoever cuts or changes the points tells the list with one of the operations below:
// each stretch then still names the same two places, or it is gone; only a dive cut short stays, up to the cut, for its
// points are under water still. Nearly every way has none. Standard library only:
// the core's and the module's selftests compile it (tests/path-stretches-selftest.cpp).
namespace Acore::PathStretches
{
enum class StretchKind : std::uint8_t
{
    Lake,        // out of a liquid that hurts, from the way's start to the shore (Acore::CornerPath, rule 11)
    Connection,  // an off-mesh connection
    Dive         // under water: its inner points keep the height they were given
};

// The points from and to (from < to) and those between them
struct Stretch
{
    std::uint32_t from;
    std::uint32_t to;
    StretchKind kind;
    // Of a connection: only jumps and drops cross it (NAV_JUMP). Any other joins two floors both ways.
    bool jumpLink = false;
};

// In the way's order; two of them share an end at most
using Stretches = std::vector<Stretch>;

// The way keeps its first count points. A dive that loses its end ends at the last of them, any other stretch is gone.
inline void CutEnd(Stretches& stretches, std::uint32_t count)
{
    for (Stretch& stretch : stretches)
        if (stretch.kind == StretchKind::Dive && stretch.to >= count && stretch.from + 1 < count)
            stretch.to = count - 1;

    std::erase_if(stretches, [count](Stretch const& stretch) { return stretch.to >= count; });
}

// The way loses its first count points. A stretch that loses its start is gone.
inline void CutFront(Stretches& stretches, std::uint32_t count)
{
    std::erase_if(stretches, [count](Stretch const& stretch) { return stretch.from < count; });
    for (Stretch& stretch : stretches)
    {
        stretch.from -= count;
        stretch.to -= count;
    }
}

// The unit's place takes the place of the way's first count points (0: it stands before them all). A stretch whose end
// is left starts at the unit: it is still on it.
inline void ReplaceFront(Stretches& stretches, std::uint32_t count)
{
    std::erase_if(stretches, [count](Stretch const& stretch) { return stretch.to < count; });
    for (Stretch& stretch : stretches)
    {
        stretch.from = std::max(stretch.from + 1, count) - count;
        stretch.to = stretch.to + 1 - count;
    }
}

// count new points stand before the point at. Between a stretch's two points they belong to it.
inline void InsertPoints(Stretches& stretches, std::uint32_t at, std::uint32_t count)
{
    for (Stretch& stretch : stretches)
    {
        if (stretch.from >= at)
            stretch.from += count;

        if (stretch.to >= at)
            stretch.to += count;
    }
}

// The index of the way's point on the shore, where it leaves a liquid that hurts; 0 for a way that starts in none
[[nodiscard]] inline std::uint32_t LakeEnd(Stretches const& stretches)
{
    return !stretches.empty() && stretches.front().kind == StretchKind::Lake ? stretches.front().to : 0;
}

// Whether the point is one of a stretch's, its two ends too
[[nodiscard]] inline bool Touches(Stretches const& stretches, std::uint32_t point)
{
    return std::any_of(stretches.begin(), stretches.end(), [point](Stretch const& stretch)
                       { return stretch.from <= point && point <= stretch.to; });
}

// Whether a connection starts before the point: a unit that goes on from there has it behind, or stands somewhere on it
[[nodiscard]] inline bool ConnectionBefore(Stretches const& stretches, std::uint32_t point)
{
    return std::any_of(stretches.begin(), stretches.end(), [point](Stretch const& stretch)
                       { return stretch.kind == StretchKind::Connection && stretch.from < point; });
}

// Whether the way starts with a connection, or with what is left of one (ReplaceFront)
[[nodiscard]] inline bool StartsWithConnection(Stretches const& stretches)
{
    return !stretches.empty() && stretches.front().kind == StretchKind::Connection && !stretches.front().from;
}

// Whether the point lies inside a dive (not at one of its ends)
[[nodiscard]] inline bool InsideDive(Stretches const& stretches, std::uint32_t point)
{
    return std::any_of(stretches.begin(), stretches.end(), [point](Stretch const& stretch)
                       { return stretch.kind == StretchKind::Dive && stretch.from < point && point < stretch.to; });
}

// Whether the way goes on under water from the point to the next one
[[nodiscard]] inline bool DivesFrom(Stretches const& stretches, std::uint32_t point)
{
    return std::any_of(stretches.begin(), stretches.end(), [point](Stretch const& stretch)
                       { return stretch.kind == StretchKind::Dive && stretch.from <= point && point < stretch.to; });
}
}  // namespace Acore::PathStretches

#endif
