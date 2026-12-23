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

#ifndef AZEROTHCORE_LIGHTWEIGHT_PERF_H
#define AZEROTHCORE_LIGHTWEIGHT_PERF_H

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>

namespace LightweightPerf
{
struct Row
{
    std::uint64_t calls = 0;
    std::uint64_t total = 0;
    std::uint64_t maximum = 0;

    void Add(std::uint64_t value);
    void Merge(Row const& other);
};

enum WorldPhase : std::size_t
{
    Update,
    Sessions,
    Maps,
    Scripts,
    Other,
    MapsWait,
    MapsDelayed,
    WorldCpu,
    WorldPhaseCount
};

// MapUpdateSection (MapSectionStats.h): the laps, then a chunked pass's two wall times over them
constexpr std::size_t MapLapSectionCount = 11;
constexpr std::size_t MapSectionCount = 19;
// ReachCounter::SiteCount, checked there
constexpr std::size_t ReachSiteCount = 11;
// ReachCounter::LinkFamilyMax (core and registered families), checked there
constexpr std::size_t LinkFamilyCount = 40;
// ReachCounter::SharedCount, checked there
constexpr std::size_t SharedMemberCount = 23;

// Why a non-player object is on a map's update list: the first reason that holds, in this order. Seen: a player
// has it in view. Cell: a player's marked cells cover it, but no player sees it. The reasons after those keep an
// object updating with no player near. Leaving: no reason holds any more, the recheck drops it.
enum ObjectKind : std::size_t
{
    CreatureSeen,
    CreatureCell,
    CreatureActive,
    CreatureCombat,
    CreatureSummon,
    CreatureWaypoint,
    CreatureEvade,
    CreatureFormation,
    CreatureLeaving,
    GameObjectSeen,
    GameObjectCell,
    GameObjectActive,
    GameObjectTransport,
    GameObjectLeaving,
    DynamicObjects,
    ObjectKindCount
};

// Where a unit's update spends its time, in the order Unit::Update and its callers run it. A sample, taken with the
// object kinds: a phase row counts the units and their time in that phase
enum UnitPhase : std::size_t
{
    PhaseEvents,
    PhaseNotify,
    PhaseSpells,
    PhaseCombat,
    PhaseCombatClock, // the clocks of a player-side unit's references with creatures (CombatManager)
    PhaseMovement,
    PhaseAi,
    PhaseRegen,
    PhaseHooks,
    PhaseRest,
    UnitPhaseCount
};

// In combat or not, read before the update
enum UnitGroup : std::size_t
{
    PlayerFight,
    PlayerIdle,
    CreatureFight,
    CreatureIdle,
    UnitGroupCount
};

enum MapRow : std::size_t
{
    Task = MapSectionCount,
    Queue,
    Cpu,
    Ai,
    Pregate,
    // A sample, not a total: taken on the map update that rechecks the update list (every 30 s). ObjectsSampled
    // counts those updates and their object time; the kind rows count the objects and their update time
    ObjectsSampled,
    ObjectKinds,
    // Per UnitGroup the UnitPhase rows, then the delayed relocations of the same pass: per mover type its time, and
    // (calls only) the objects its notifiers visited
    UnitPhases = ObjectKinds + ObjectKindCount,
    VisibilityPlayer = UnitPhases + UnitGroupCount * UnitPhaseCount,
    VisibilityCreature,
    VisibilityCheckedPlayer,
    VisibilityCheckedCreature,
    Players,
    PlayerUpdates,
    CpuValid,
    CpuInvalid,
    OverflowTasks,
    // Pair counters (calls = all, total = hits): updates with a non-zero work mask, AI checks with live
    WorkMaskUpdates,
    LiveAiChecks,
    // One call per chunked pass (map-chunks MC9d), total = the passes whose subjects did not add up
    ChunkMismatch,
    // One call per chunked pass each (MC9e), total = the players that left the map while the phases ran, the
    // move-list entries and the queued units the tasks handed to the tail
    ChunkPlayerLeft,
    ChunkRelinkTail,
    ChunkVisibilityTail,
    // One call per chunked pass each (MC10a), total = the grid loads, RunSerial calls and immediate script starts the
    // tasks queued for the tail, and the grid object loads and script schedule runs inside a task (expected 0)
    ChunkSerialQueued,
    ChunkPhaseGridLoaded,
    ChunkPhaseScriptRun,
    // One call per chunked pass each (MC10b), total = the pool steps, spawn-group spawns and despawns and changes of
    // the zone-wide visible list inside a task (expected 0), and the spawns whose cell link a task queued for the tail
    ChunkPhasePoolStep,
    ChunkPhaseSpawnGroup,
    ChunkPhaseZoneWide,
    ChunkDeferredSpawn,
    // One call per chunked pass each (MC11), total = the dynamic collision tree nodes rebuilt before the phases (H9),
    // by reads in the phases (expected 0) and by reads in the serial slice's updates (L1)
    ChunkCollisionBalance,
    ChunkPhaseCollisionRebuild,
    ChunkSerialCollisionRebuild,
    // One call per chunked pass each (batch D: MC12a fills the first, MC12c to MC12h the others), total = the list
    // lock taken while holding one (expected 0), the slots that left a barrier, the object store changes kept in a
    // slot's table, the grids created in a phase, the collision models whose free waited for the tail, the raw
    // spawn-id store reads in a phase, the nav queries a phase shared, the nav queries made, the cell writes
    // outside the task's widened area (expected 0) and the grid searches clipped to it; MC19: the
    // relocations inside a task beyond the reach or outside its widened area (expected 0)
    ChunkListLockNested,
    ChunkSlotLeft,
    ChunkStoreSlot,
    ChunkPhaseGridCreated,
    ChunkModelDeferred,
    ChunkPhaseRawSpawnStore,
    ChunkPhaseSharedNavQuery,
    ChunkNavQueryMade,
    ChunkCellWriteOutside,
    ChunkSearchOutside,
    ChunkFarRelocation,
    // MC16, one call per chunked pass each: total = the lookups by id a task's subject made of an object beyond its
    // reach, which found nothing, and those made while an object signed off, which found it (expected 0)
    ChunkLookupCut,
    ChunkCleanupFar,
    // One call per chunked pass each (MC14, ReachCounter::BotShared), total = the writes inside a task to the bot
    // module's structures kept to the world thread (expected 0), and the shared value context's values built in a
    // task under its lock (a readout)
    ChunkBotSharedAiMap,
    ChunkBotSharedMgrMap,
    ChunkBotSharedHolderBots,
    ChunkBotSharedPlayers,
    ChunkBotSharedTravelMgr,
    ChunkBotSharedContext,
    // One call per chunked pass each (MC15a), total = the tasks helper threads ran, the help tickets pushed, the
    // tickets that found every task of their phase claimed (one that runs after its pass ended counts in the next),
    // and the game object model moves a task left to the tail because other threads run tasks of its map
    ChunkHelperTasks,
    ChunkTickets,
    ChunkTicketsLate,
    ChunkModelMoveQueued,
    // MC15a: calls = the helper runs that ran a task, total = their thread CPU (ns). The map's cpu row holds the same
    // time without a call, so cpu / task is the number of threads the map's updates used
    ChunkHelperCpu,
    // Reserved for MC15b: the tickets that claimed a task (one call per chunked pass); the coordinator's wait at the
    // barriers, the helpers' wake from a phase's publish to their first claim, and the contended takes of the list
    // lock and the pass mutex (calls = waits, total = ns)
    ChunkTicketsClaimed,
    ChunkBarrierWait,
    ChunkHelperWake,
    ChunkListLockWait,
    ChunkPassMutexWait,
    // MC17a, one call per chunked pass: total = the units whose cut of far links (Map::NoteCellChange) found a far
    // end outside their task's widened area and cut in the tail
    ChunkCutTail,
    // MC23, one call per chunked pass: total = the game events a task's SmartScript started or stopped, run in the
    // serial step
    ChunkEventSerial,
    // MC20, one call per chunked pass: total = the writes to a player out of a task (an offer, a failed escort, an
    // area's kill credit) the task queued for the serial step
    ChunkFarOfferSerial,
    // MC20, one call per chunked pass: total = such writes made inside a task (expected 0)
    ChunkFarWrite,
    // MCL6, one call per chunked pass each: total = the fights across the reach refused or cut in the serial step,
    // and a fight's writes made inside a task to a unit outside the task's widened area (expected 0)
    ChunkFarFight,
    ChunkFarFightWrite,
    // Pair counters per ReachCounter::Site (calls = lookups made while a subject updates, total = far ones)
    ReachRows,
    // Census per ReachCounter link family (calls = links seen, total = far ones, maximum = farthest far one in yd)
    LinkRows = ReachRows + ReachSiteCount,
    // Pair counters per ReachCounter::SharedMember (calls = writes during the task, total = inside a subject scope)
    SharedRows = LinkRows + LinkFamilyCount,
    // Pair counter (calls = packets from a subject scope to another player, total = far ones)
    PacketFar = SharedRows + SharedMemberCount,
    // MC17a, per ReachCounter link family, one call per chunked pass: total = the far links the cut ended
    // (count_chunk_cut_<family>)
    CutRows,
    MapRowCount = CutRows + LinkFamilyCount
};

bool Enabled();
void Configure(bool enabled);
std::uint64_t QueuedAt();
void SetMapQueuedAt(std::uint64_t queuedAt);
// chunked: the pass ran in chunk order, so its two wall-time sections are recorded too
void RecordMapSections(std::uint64_t const* sections, std::uint32_t players, std::uint32_t playerUpdates, bool chunked);
// True while a timed map task runs on this thread
bool MapTimed();
// Nanoseconds since this thread's timed map task began; none: 0
std::uint64_t TaskElapsedNs();
// One sampled pass over a map's update list: per ObjectKind the objects and their update time (ns)
void RecordObjectKinds(std::array<Row, ObjectKindCount> const& kinds);
// Files the time since the previous lap of the current UnitScope under the phase; no scope: returns
void UnitLap(UnitPhase phase);
// Adds visited objects to the current VisibilityScope; none: returns
void CountChecked(std::uint32_t objects);
// Merges count rows into the current map task's buffer; outside a task, into the interval of the map
void MergeMapRows(std::uint32_t mapId, std::size_t first, Row const* rows, std::size_t count);
// World thread only: it reads the world update-time table, whose percentiles sort it without a lock.
std::string Snapshot(bool reset, bool metricsEnabled);

// One task owns its buffer. Only completion merges into the bounded shared interval. A chunk helper's scope (helper,
// map-chunks MC15a) joins a map task another thread times: its rows merge as that task's, its CPU joins the task's
// cpu row without a call and fills ChunkHelperCpu, and it adds no task, queue or CPU validity row.
class MapScope
{
public:
    explicit MapScope(std::uint32_t mapId, bool helper = false);
    ~MapScope();
    MapScope(MapScope const&) = delete;
    MapScope& operator=(MapScope const&) = delete;

    void Add(std::size_t row, std::uint64_t value) { _rows[row].Add(value); }
    void Merge(std::size_t row, Row const& other) { _rows[row].Merge(other); }

private:
    friend std::uint64_t TaskElapsedNs();

    bool _on;
    bool _helper;
    bool _cpuValid = false;
    std::uint32_t _mapId;
    std::uint64_t _epoch = 0;
    std::uint64_t _start = 0;
    std::uint64_t _cpuStart = 0;
    std::array<Row, MapRowCount> _rows;
};

// One sampled unit update on a timed map task. Scopes do not nest: one made while another is current is off
class UnitScope
{
public:
    UnitScope(bool on, UnitGroup group) : _group(group)
    {
        if (on)
            Begin();
    }

    ~UnitScope()
    {
        if (_on)
            End();
    }

    UnitScope(UnitScope const&) = delete;
    UnitScope& operator=(UnitScope const&) = delete;

    void Lap(UnitPhase phase);

private:
    void Begin();
    void End();

    bool _on = false;
    UnitGroup _group;
    MapScope* _task = nullptr;
    std::uint64_t _last = 0;
    std::array<std::uint64_t, UnitPhaseCount> _ns{};
};

// One sampled delayed relocation: its time and the objects its notifiers visit, by mover type
class VisibilityScope
{
public:
    VisibilityScope(bool on, bool player) : _player(player)
    {
        if (on)
            Begin();
    }

    ~VisibilityScope()
    {
        if (_on)
            End();
    }

    VisibilityScope(VisibilityScope const&) = delete;
    VisibilityScope& operator=(VisibilityScope const&) = delete;

    void Count(std::uint32_t objects) { _checked += objects; }

private:
    void Begin();
    void End();

    bool _on = false;
    bool _player;
    MapScope* _task = nullptr;
    std::uint64_t _start = 0;
    std::uint64_t _checked = 0;
};

class AiScope
{
public:
    AiScope();
    ~AiScope();
    AiScope(AiScope const&) = delete;
    AiScope& operator=(AiScope const&) = delete;

    void MarkPregate();
    void Count(MapRow row, bool hit);

private:
    MapScope* _task;
    std::uint64_t _start;
};

class WorldScope
{
public:
    WorldScope();
    ~WorldScope();
    WorldScope(WorldScope const&) = delete;
    WorldScope& operator=(WorldScope const&) = delete;
    void Add(WorldPhase phase, std::uint64_t value) { _rows[phase].Add(value); }

private:
    bool _on;
    bool _cpuValid = false;
    std::uint64_t _epoch = 0;
    std::uint64_t _start = 0;
    std::uint64_t _cpuStart = 0;
    std::uint64_t _tscStart = 0;
    std::array<Row, WorldPhaseCount> _rows;
};

class WorldPhaseScope
{
public:
    explicit WorldPhaseScope(WorldPhase phase);
    ~WorldPhaseScope();
    WorldPhaseScope(WorldPhaseScope const&) = delete;
    WorldPhaseScope& operator=(WorldPhaseScope const&) = delete;

private:
    WorldScope* _world;
    WorldPhase _phase;
    std::uint64_t _start;
};
}  // namespace LightweightPerf

#endif
