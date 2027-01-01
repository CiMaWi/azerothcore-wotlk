/*
 * This file is part of the AzerothCore Project. See AUTHORS file for Copyright information
 *
 * This program is free software; you can redistribute it and/or modify it
 * under the terms of the GNU General Public License as published by the
 * Free Software Foundation; either version 2 of the License, or (at your
 * option) any later version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT
 * ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
 * FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for
 * more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with this program. If not, see <http://www.gnu.org/licenses/>.
 */

#ifndef REFUSED_MOVE_H
#define REFUSED_MOVE_H

#include "Define.h"
#include <string_view>

class Unit;

// A move the core refuses, or should not have been asked for, with the unit and what it was doing (pathing PF10a)
namespace RefusedMove
{
    enum class Kind : uint8
    {
        Far,    // a relocation beyond the reach inside a map chunk's task (the move is made, ChunkPass)
        Speed,  // a spline at no speed
        Floor   // a teleport to a height that says there is no ground
    };

    // A slow of 100 % or more (the creature spell Slow, 246) takes the speed and sets no root: the unit stands as if
    // rooted, and who orders moves asks this beside the root
    bool HasNoSpeed(Unit const& unit);

    // Called for every refusal, on the refusing thread; mod-playerbots counts them in the world log
    extern void (*Hook)(Kind kind, Unit& unit, uint32 spellId);

    // Calls Hook and writes a "Refused move:" line, at most one a kind, unit and minute of game time. to is where the
    // move would go, what the fields only this kind has
    void Note(Kind kind, Unit& unit, std::string_view to, std::string_view what);
}

#endif
