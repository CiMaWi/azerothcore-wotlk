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

#include "ChunkPass.h"

#include "Map.h"
#include "Object.h"
#include "StringFormat.h"
#include <memory>

void Map::UpdateChunked(uint32 const t_diff, uint32 const s_diff)
{
    if (!_chunkPass)
        _chunkPass = std::make_unique<ChunkPass>();

    // MC9c: the frame only; MC9d puts the chunk order here
    UpdateWhole(t_diff, s_diff);
}

std::string Map::GetChunkStatus() const { return Acore::StringFormat("map {} switch {}", GetId(), _chunksSwitch); }

bool Map::GetRunningChunkArea(ChunkGrid::Span& /*x*/, ChunkGrid::Span& /*y*/) const { return false; }

Cell const& Map::CurrentCellOf(MovableMapObject const& obj) { return obj.GetCurrentCell(); }

uint8 Map::MoveStateOf(MovableMapObject const& obj) { return static_cast<uint8>(obj._moveState); }

uint8 Map::UpdateStateOf(UpdatableMapObject const& obj) { return static_cast<uint8>(obj.GetUpdateState()); }
