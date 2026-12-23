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

#ifndef AZEROTHCORE_REACH_COUNTER_H
#define AZEROTHCORE_REACH_COUNTER_H

#include "ReachCut.h"
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

class Map;
class Player;
class WorldObject;

// Lookups by id that reach far. While an entity updates on a continent (maps 0, 1, 530, 571), a lookup that finds
// an object on the same map out of reach (Far) is a far hit, filed under the lookup (the site) and the code that
// asked. Map::Update opens the task buffer, its update loops name the subject, the lookups check.
// Option MapUpdate.ReachCounter; off, a lookup tests one flag.
namespace ReachCounter
{
// The leaf lookups: a wrapper that delegates to one of them is counted there only
enum Site : std::size_t
{
    SiteCreature,            // Map::GetCreature
    SiteGameObject,          // Map::GetGameObject, also through Map::GetTransport
    SitePet,                 // Map::GetPet
    SiteCorpse,              // Map::GetCorpse
    SiteDynamicObject,       // Map::GetDynamicObject
    SitePlayerOnMap,         // ObjectAccessor::GetPlayer(Map const*, ...)
    SiteFindPlayer,          // ObjectAccessor::FindPlayer, also through FindPlayerByLowGUID
    SiteFindConnectedPlayer, // ObjectAccessor::FindConnectedPlayer
    SiteFindPlayerByName,    // ObjectAccessor::FindPlayerByName
    SiteSpawnedCreature,     // ObjectAccessor::GetSpawnedCreatureByDBGUID, SmartScript::FindCreatureNear
    SiteSpawnedGameObject,   // ObjectAccessor::GetSpawnedGameObjectByDBGUID, SmartScript::FindGameObjectNear
    SiteCount
};

void Configure(bool on);
char const* SiteName(std::size_t site);
// The maps that update in chunks (Map::Update) and are counted: the four continents, never an instance
bool CountsMap(Map const* map);

// Counts one lookup made while a subject updates (found may be null); out of line, called only while on
void Record(Site site, WorldObject const* found);

inline void Check(Site site, WorldObject const* found)
{
    if (Enabled())
        Record(site, found);
}

// One map task's buffer on this thread, merged into the shared table and the lightweight perf rows when it ends.
// Off, on another map, or inside another task scope it does nothing.
class TaskScope
{
public:
    explicit TaskScope(Map const* map)
    {
        if (Enabled())
            _on = Begin(map);
    }
    ~TaskScope()
    {
        if (_on)
            End();
    }
    TaskScope(TaskScope const&) = delete;
    TaskScope& operator=(TaskScope const&) = delete;

private:
    static bool Begin(Map const* map);
    static void End();

    bool _on = false;
};

// Far hits of this thread's open task scope so far, all sites; none open: 0
std::uint64_t TaskFarHits();

// The row name without "count_" ("shared_guid")
char const* SharedName(std::size_t member);

// map-chunks MC14: the bot module's shared structures. The first five are written only on the world thread while
// the maps wait; a write inside a chunk task is counted (row count_botshared_<name>, expected 0) and its first one
// logged. The last is the shared value context, which bots fill from their updates under its lock: a value built
// inside a task is counted as a readout (the locked path ran there)
enum BotShared : std::size_t
{
    BotSharedAiMap,       // PlayerbotsMgr::_playerbotsAIMap (AddPlayerbotData, RemovePlayerBotData)
    BotSharedMgrMap,      // PlayerbotsMgr::_playerbotsMgrMap (the same)
    BotSharedHolderBots,  // PlayerbotHolder::playerBots, a master's bots and the random bots (login, logout)
    BotSharedPlayers,     // RandomPlayerbotMgr::players (OnPlayerLogin, OnPlayerLogout)
    BotSharedTravelMgr,   // TravelMgr's caches (TravelMgr::Init)
    BotSharedContext,     // SharedValueContext: a value made and calculated (getGlobalValue, under its lock)
    BotSharedCount
};

// Out of line, called only inside a chunk task
void RecordBotShared(BotShared member);

// Off a phase: one flag test
inline void BotSharedWrite(BotShared member)
{
    if (PhaseOpen())
        RecordBotShared(member);
}

// A packet sent to a player's session while a subject updates (WorldSession::SendPacket). Row count_packet_far:
// calls = packets to a player other than the subject, total = those to one on the task's map out of reach (Far);
// far ones are filed with their caller and opcode like far hits
void RecordPacket(Player const* target, std::uint32_t opcode);

inline void CheckPacket(Player const* target, std::uint32_t opcode)
{
    if (Enabled())
        RecordPacket(target, opcode);
}

// This thread's open task scope so far; none open: 0. inScope: only the writes made inside a subject scope
std::uint64_t TaskShared(SharedMember member, bool inScope);
// farOnly: only the far ones
std::uint64_t TaskPackets(bool farOnly);

// The sampled pass (Map::UpdateChunked on one thread): while the cell sample is on (SetCells), from here until the task
// ends, the outermost subject scopes are timed per search cell and the pass is appended to chunk-times.csv in the logs
// folder.
// Sample off or no open task buffer: it does nothing (no clock, no file)
void SampleCells();

// The console switch of the time per cell (SampleCells): off at start
extern std::atomic<bool> cellsOn;
void SetCells(bool on);

// The tally of this thread's open task scope, written to the map's link rows when the task ends; none: nullptr
LinkTally* TaskTally();
// World thread: the far hits ranked by count, callers resolved to function and line; the whole table goes to
// tsvPath. Returns the lines to print (top lines of the table at most)
std::vector<std::string> Report(std::size_t top, std::string const& tsvPath);
void Reset();

// MC29: Map::ForEachPlayer's copy inside a task, filed once per walk with its farthest player beyond the reach of the
// subject
void RecordMapWide(std::vector<Player*> const& players);
// MC19c: a far holder found in a task, kept with its stack; the caller report writes them to
// logs/reach-cleanup-far.tsv
void KeepCleanupFar(Map const& map, WorldObject const& subject, WorldObject const& found);
// MC28: a far link met inside a phase, by the census or by the cut's walk (one it keeps for the tail), noted for its
// map's recheck after the pass's last drain; off a phase nothing
void NoteFarLink(WorldObject const& subject, std::size_t family, WorldObject const& other, float yards);
}  // namespace ReachCounter

#endif
