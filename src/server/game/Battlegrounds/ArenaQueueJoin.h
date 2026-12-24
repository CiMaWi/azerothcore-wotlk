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

#ifndef _ARENA_QUEUE_JOIN_H
#define _ARENA_QUEUE_JOIN_H

#include "Define.h"
#include "ObjectGuid.h"
#include "SharedDefines.h"

class Player;

enum class ArenaJoinStatus : uint8
{
    Joined,
    Unavailable,   // unknown slot, no arena template, or arenas disabled
    NoBracket,     // no arena bracket for the player's level
    AlreadyQueued, // the player waits in a battleground or arena queue
    NotLeader,     // join as group: no group, or not its leader
    NoSeason,      // rated: no arena season in progress
    NoTeam,        // rated: the leader has no arena team of this size
    InBattleground,
    Refused        // ArenaJoinResult::Error says why
};

struct ArenaJoinResult
{
    ArenaJoinStatus Status = ArenaJoinStatus::Unavailable;
    GroupJoinBattlegroundResult Error = ERR_BATTLEGROUND_NONE;
};

// What CMSG_BATTLEMASTER_JOIN_ARENA asks for, once the battlemaster is checked: queues the player (a skirmish), or the
// group the player leads, for the arena of this slot, and sends the client packets. World thread
ArenaJoinResult JoinArenaQueue(Player* player, ObjectGuid battlemaster, uint8 arenaslot, bool asGroup, bool isRated);

#endif
