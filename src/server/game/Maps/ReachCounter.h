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

#include "ChunkGrid.h"
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

struct CellArea;
class Map;
class Player;
class Unit;
class WorldObject;

// Lookups by id that reach far. While an entity updates on a continent (maps 0, 1, 530, 571), a lookup that finds
// an object on the same map out of reach (Far) is a far hit, filed under the lookup (the site) and the code that
// asked. Map::Update opens the task buffer, its update loops name the subject, the lookups check.
// Option MapUpdate.ReachCounter; off, a lookup tests one flag.
namespace ReachCounter
{
// The reach around the subject's search cell, in cells (8 x 66.67 = 533.33 yd): the chunk grid's (MC.10)
constexpr int ReachCells = ChunkGrid::Default::Reach;

// Out of reach: the two positions' search cells (GridDefines.h) are more than ReachCells apart in x or in y
// (ChunkGrid::Default::Far)
bool Far(WorldObject const& subject, WorldObject const& other);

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

extern std::atomic<bool> active;

inline bool Enabled() { return active.load(std::memory_order_relaxed); }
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

// A chunk phase's task runs on this thread (map-chunks: MC10a opens it around a task of a phase, off the serial
// head and tail). Scopes nest; with none open PhaseOpen is false. It holds whether the counter is on or off.
class PhaseScope
{
public:
    PhaseScope() : _previous(Enter()) { }
    ~PhaseScope() { Leave(_previous); }
    PhaseScope(PhaseScope const&) = delete;
    PhaseScope& operator=(PhaseScope const&) = delete;

private:
    static bool Enter();
    static void Leave(bool previous);

    bool _previous;
};

// Set by PhaseScope; read inline, so a check off a phase costs one flag test
extern thread_local bool phaseOpen;

inline bool PhaseOpen() { return phaseOpen; }

// MC16: the subject of this thread's innermost Scope, set whether the counter is on or off (null outside one). A
// lookup by id in a chunk task finds nothing beyond its reach (ChunkPass::LookupCut)
extern thread_local WorldObject const* lookupSubject;

inline WorldObject const* LookupSubject() { return lookupSubject; }

// MC16: open while an object signs off (its removal from the map or the world, its cleanup before delete, a game
// object's or single-target aura's sign-off at its owner): its lookups stay whole, so the far owner is found; such a
// far find in a task is counted (count_chunk_cleanup_far, expected 0 in play). Depths nest
extern thread_local std::uint32_t lookupWhole;

class LookupWhole
{
public:
    LookupWhole() { ++lookupWhole; }
    ~LookupWhole() { --lookupWhole; }
    LookupWhole(LookupWhole const&) = delete;
    LookupWhole& operator=(LookupWhole const&) = delete;
};

// The two checks against the running task's widened area; off a phase each is one flag test. A write to a cell outside
// it is counted (count_chunk_cell_write_outside). A grid search that reaches outside it is clipped to it, counter on or
// off: true, and limit is the area whose cells the search may read; counted with the cells lost
// (count_chunk_search_outside)
void RecordCellWrite(Map const& map, int cellX, int cellY);
bool ClipSearchArea(Map const& map, CellArea const& area, ChunkGrid::Area& limit);

inline void CheckCellWrite(Map const& map, int cellX, int cellY)
{
    if (PhaseOpen())
        RecordCellWrite(map, cellX, cellY);
}

inline bool ClipSearch(Map const& map, CellArea const& area, ChunkGrid::Area& limit)
{
    return PhaseOpen() && ClipSearchArea(map, area, limit);
}

// The entity whose update makes the lookups. Scopes nest: an inner one names its subject until it ends. Without
// a task scope on this thread it does nothing.
class Scope
{
public:
    explicit Scope(WorldObject const* subject) : _lookupPrevious(lookupSubject)
    {
        lookupSubject = subject;
        if (Enabled())
            _on = Enter(subject, _previous);
    }
    ~Scope()
    {
        if (_on)
            Leave(_previous);
        lookupSubject = _lookupPrevious;
    }
    Scope(Scope const&) = delete;
    Scope& operator=(Scope const&) = delete;

private:
    static bool Enter(WorldObject const* subject, WorldObject const*& previous);
    static void Leave(WorldObject const* previous);

    WorldObject const* _lookupPrevious;
    WorldObject const* _previous = nullptr;
    bool _on = false;
};

// Far hits of this thread's open task scope so far, all sites; none open: 0
std::uint64_t TaskFarHits();

// Writes to the lists the whole map shares, counted while a map task runs on a continent; no task buffer on this
// thread (world thread, instances): not counted. Row count_<SharedName>: calls = writes made while the task buffer
// is open (inside a subject scope or not, e.g. the map's own timers), total = those made inside a subject scope,
// the writes that would race once subjects update side by side
enum SharedMember : std::size_t
{
    SharedObjectStoreInsert, // GetObjectsStore().Insert in AddToWorld (creature, pet, gameobject, dynobject, corpse)
    SharedObjectStoreErase,  // GetObjectsStore().Remove in RemoveFromWorld
    SharedUpdateListAdd,     // AddObjectToPendingUpdateList when it inserts, _AddObjectToUpdateList
    SharedUpdateListRemove,  // _RemoveObjectFromUpdateList (the swap-remove), the pending erase
    SharedRemoveList,        // Map::AddObjectToRemoveList
    SharedMoveList,          // Add{Creature,GameObject,DynamicObject}ToMoveList when it appends
    SharedUpdateObjects,     // Map::AddUpdateObject, Map::RemoveUpdateObject
    SharedGuid,              // Map::GenerateLowGuid
    SharedRespawn,           // Save/Remove{Creature,GO}RespawnTime
    SharedGridCreated,       // MapGridManager::CreateGrid when it creates
    SharedGridLoaded,        // MapGridManager::LoadGrid when it loads
    SharedCollisionRebuild,  // BIHWrap::balance when it rebuilds (the map's dynamic collision tree)
    SharedPathSearch,        // PathGenerator::CalculatePath on the map's own nav mesh query
    // Batch C2: the writes a phase hands to the tail (MC10a, MC10b add the call sites; until then they count nothing)
    SharedPoolStep,          // a pool's spawn step (PoolMgr)
    SharedSpawnGroup,        // a spawn group's spawn or despawn
    SharedZoneWideList,      // a change of the map's zone-wide visible list
    SharedScriptRun,         // a run of the map's script schedule (ScriptsProcess)
    SharedDeferredSpawn,     // a spawn the phase hands to the tail
    // Batch D (MC12a declares them; MC12b, MC12d, MC12e add the call sites)
    SharedZoneCount,         // a change of the map's player count per zone
    SharedZoneInfo,          // a change of the map's zone dynamic info (weather, music, light)
    SharedCorpse,            // a change of the map's corpse lists
    SharedSpawnIdLookup,     // a lookup in a spawn-id store (Map::GetCreaturesBySpawnId, GetGameObjectsBySpawnId)
    SharedStoreSlot,         // an object store change a chunk task keeps in its slot's table
    SharedCount
};

// The row name without "count_" ("shared_guid")
char const* SharedName(std::size_t member);
// Out of line, called only while on
void RecordShared(SharedMember member);

inline void Shared(SharedMember member)
{
    if (Enabled())
        RecordShared(member);
}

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

// The sampled pass (Map::UpdateChunked on one thread): while the cell sample is on (SetCells), from here until the task ends, the
// outermost subject scopes are timed per search cell and the pass is appended to chunk-times.csv in the logs folder.
// Sample off or no open task buffer: it does nothing (no clock, no file)
void SampleCells();

// The census of stored links: what a unit keeps of other objects (pointers and ids), by family. It walks the
// families the map-change cleanup tears down (Unit::RemoveFromWorld, CleanupBeforeRemoveFromMap); batch E turns
// the same walk into the cut of far links.
enum class LinkAction : std::uint8_t
{
    Count,
    // MC17a: ends the far links of the fights (victim, attackers, combat references, threat), of the chases and
    // follows and of the combo points; MC17b the controlled units; MC18 the duel, the trade, the single-target and
    // area auras and the dynamic objects. The other families are only walked; the modules' walkers count into a
    // tally of their own
    Cut
};

// Core families; the printed row is count_link_<name> (LinkFamilyName)
enum LinkFamily : std::size_t
{
    LinkVictim,       // Unit::GetVictim
    LinkAttacker,     // Unit::getAttackers
    LinkCombatPvE,    // CombatManager PvE references
    LinkCombatPvP,    // CombatManager PvP references
    LinkThreat,       // own threat list victims and the threat lists this unit is on
    LinkOwner,        // UNIT_FIELD_SUMMONEDBY
    LinkCharmer,      // UNIT_FIELD_CHARMEDBY
    LinkCharmed,      // UNIT_FIELD_CHARM
    LinkControlled,   // m_Controlled entries that are neither pet, totem nor guardian (charmed units)
    LinkPet,          // summon slot pet
    LinkTotem,        // the other summon slots (totems, mini-pet, quest summon)
    LinkGuardian,     // m_Controlled guardians and minions other than pets and totems
    LinkVehicle,      // the vehicle base ridden and the passengers of the own vehicle kit
    LinkSingleAura,   // single-target auras this unit cast (the unit the aura is on) and those on it (their caster)
    LinkAuraCaster,   // the caster of each other aura this unit owns (an aura's ordinary caster, kept by id)
    LinkDynObj,       // own dynamic objects
    LinkGameObj,      // own game objects
    LinkFollow,       // the target of the current follow movement
    LinkFormation,    // the other members of the creature's formation
    LinkCombo,        // combo target and the units holding combo points on this one
    LinkSummoner,     // TempSummon summoner
    LinkGroupMember,  // player: every other member of the group
    LinkSelection,    // player: the selected unit
    LinkViewpoint,    // player: the seer when it is not the player
    LinkAreaAura,     // the units holding an application of an aura this unit owns, the owners of those it holds
    LinkDuel,         // player: the duel opponent
    LinkTrade,        // player: the trader
    LinkFamilyCoreCount
};

// Core families and those modules register; LightweightPerf::LinkFamilyCount rows
constexpr std::size_t LinkFamilyMax = 40;

struct LinkTally
{
    std::array<std::uint32_t, LinkFamilyMax> seen{};
    std::array<std::uint32_t, LinkFamilyMax> distant{};
    std::array<float, LinkFamilyMax> farthest{}; // flat yd of the farthest far link
    // Cut: distant holds the far links ended; kept the far ends this thread may not write (outside the running
    // task's widened area, ChunkPass::CutsInTask), left for the tail
    std::uint32_t kept = 0;
};

// The last cuts (a ring of 256 since the start), for a test's check (.debug reach cutcheck): raw guids
struct CutRecord
{
    std::uint64_t unit = 0;
    std::uint64_t other = 0;
    std::size_t family = 0;
    float yards = 0.0f;
};
// The cuts with this raw guid at either end, oldest first
std::vector<CutRecord> CutsNaming(std::uint64_t guid);

// Walks every stored link of the unit once. A link counts when its other end exists and is on the unit's map (one
// to another map is no reach); it is far when out of reach (Far). Reads only; its lookups are never counted
// as such. Works on any map: from a map task, or from the world thread for the console.
void Census(Unit& unit, LinkAction action, LinkTally& tally);
// One link of a walker outside Census's own list (a module)
void CountLink(LinkTally& tally, std::size_t family, WorldObject const& subject, WorldObject const* other);
// Module init, before the first map update: the row name without "count_" (e.g. "botlink_master"); full:
// LinkFamilyMax
std::size_t RegisterLinkFamily(char const* name);
// The row name without "count_" ("link_victim"); a free slot: nullptr
char const* LinkFamilyName(std::size_t family);
using LinkWalker = void (*)(Unit&, LinkAction, LinkTally&);
// Module init: Census calls each walker after its own list
void RegisterLinkWalker(LinkWalker walker);

// The console switch: while on, every pass on a continent takes the census, not only the sampled one
extern std::atomic<bool> censusOn;
void SetCensus(bool on);

// The console switch of the time per cell (SampleCells): off at start
extern std::atomic<bool> cellsOn;
void SetCells(bool on);

inline bool CensusDue(bool sampledPass)
{
    return Enabled() && (sampledPass || censusOn.load(std::memory_order_relaxed));
}

// The tally of this thread's open task scope, written to the map's link rows when the task ends; none: nullptr
LinkTally* TaskTally();
// World thread: the far hits ranked by count, callers resolved to function and line; the whole table goes to
// tsvPath. Returns the lines to print (top lines of the table at most)
std::vector<std::string> Report(std::size_t top, std::string const& tsvPath);
void Reset();
}  // namespace ReachCounter

#endif
