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

#include "ReachLimit.h"

#include "GridDefines.h"
#include "Object.h"

namespace ReachCounter
{
bool Far(WorldObject const& subject, WorldObject const& other)
{
    CellCoord const from = Acore::ComputeCellCoord(subject.GetPositionX(), subject.GetPositionY());
    CellCoord const to = Acore::ComputeCellCoord(other.GetPositionX(), other.GetPositionY());
    return ChunkGrid::Default::Far(static_cast<int>(from.x_coord), static_cast<int>(from.y_coord),
                                   static_cast<int>(to.x_coord), static_cast<int>(to.y_coord));
}

// A chunk phase's task runs on this thread (PhaseScope)
thread_local bool phaseOpen = false;

// MC16: the innermost Scope's subject
thread_local WorldObject const* lookupSubject = nullptr;

bool PhaseScope::Enter()
{
    bool const previous = phaseOpen;
    phaseOpen = true;
    return previous;
}

void PhaseScope::Leave(bool previous) { phaseOpen = previous; }
}  // namespace ReachCounter
