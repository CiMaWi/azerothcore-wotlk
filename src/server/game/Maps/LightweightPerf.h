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
#include <iterator>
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

// One sampled pass over a map's update list, in ns. The loops' time is split without a gap (Begin, then Object after
// each object): per ObjectKind the objects and their update time, the objects the pass skipped, and for the updated
// ones what is not the update (the sample's own work and the walk). A chunked pass fills one per chunk slot and merges
// them
struct ObjectSample
{
    std::array<Row, ObjectKindCount> kinds{};
    Row skipped;
    Row sampleCost;
    std::uint64_t loopNs = 0;

    // A loop over listed objects starts
    void Begin();
    // Files the time since Begin or the last object: updated, updateNs of it is the kind's; else skipped
    void Object(bool updated, ObjectKind kind, std::uint64_t updateNs);
    // The loop ends
    void End();
    void Merge(ObjectSample const& other);

private:
    std::uint64_t _begun = 0;
    std::uint64_t _last = 0;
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

// The bins of the place search rows, by the least circles of each
inline constexpr std::size_t PlaceCircleFloors[] = {0, 1, 5, 17, 65};
constexpr std::size_t PlaceCircleBins = std::size(PlaceCircleFloors);

// The chunked pass's rows (map-chunks), one entry per row: id, row name, expected value. Every Zero and Readout row
// gets one call per chunked pass (ChunkPass::EndPass), so "0" is told apart from "no chunked pass"; total = the count
// (Zero: a fault count). A Time row is filled from its own source: calls = waits or runs, total = ns
#define LIGHTWEIGHT_CHUNK_ROWS(X) \
    /* map-chunks MC9d: the passes whose subjects did not add up */ \
    X(ChunkMismatch, "count_chunk_mismatch", Zero) \
    /* MC9e: the players that left the map while the phases ran */ \
    X(ChunkPlayerLeft, "count_chunk_player_left", Readout) \
    /* MC9e: the move-list entries the tasks handed to the tail */ \
    X(ChunkRelinkTail, "count_chunk_relink_tail", Readout) \
    /* MC9e: the queued units the tasks handed to the tail */ \
    X(ChunkVisibilityTail, "count_chunk_visibility_tail", Readout) \
    /* MC10a: the grid loads, RunSerial calls and immediate script starts the tasks queued for the tail */ \
    X(ChunkSerialQueued, "count_chunk_serial_queued", Readout) \
    /* MC10a: grid object loads inside a task */ \
    X(ChunkPhaseGridLoaded, "count_chunk_phase_grid_loaded", Zero) \
    /* MC10a: script schedule runs inside a task */ \
    X(ChunkPhaseScriptRun, "count_chunk_phase_script_run", Zero) \
    /* MC10b: pool steps inside a task */ \
    X(ChunkPhasePoolStep, "count_chunk_phase_pool_step", Zero) \
    /* MC10b: spawn-group spawns and despawns inside a task */ \
    X(ChunkPhaseSpawnGroup, "count_chunk_phase_spawn_group", Zero) \
    /* MC10b: zone-wide visible list changes inside a task */ \
    X(ChunkPhaseZoneWide, "count_chunk_phase_zone_wide", Zero) \
    /* MC10b: spawns whose cell link a task queued for the tail */ \
    X(ChunkDeferredSpawn, "count_chunk_deferred_spawn", Readout) \
    /* MC11: dynamic collision tree nodes rebuilt before the phases (H9) */ \
    X(ChunkCollisionBalance, "count_chunk_collision_balance", Readout) \
    /* MC11: ... by reads in the phases */ \
    X(ChunkPhaseCollisionRebuild, "count_chunk_phase_collision_rebuild", Zero) \
    /* MC11: ... by reads in the serial slice's updates (L1) */ \
    X(ChunkSerialCollisionRebuild, "count_chunk_serial_collision_rebuild", Readout) \
    /* MC12a: the list lock taken while holding one, since the last chunked pass, on any thread */ \
    X(ChunkListLockNested, "count_chunk_list_lock_nested", Zero) \
    /* MC12c: the slots that left a barrier with an entry */ \
    X(ChunkSlotLeft, "count_chunk_slot_left", Zero) \
    /* MC12d: the object store changes kept in a slot's table */ \
    X(ChunkStoreSlot, "count_chunk_store_slot", Readout) \
    /* MC12f: the grids created in a phase */ \
    X(ChunkPhaseGridCreated, "count_chunk_phase_grid_created", Zero) \
    /* MC12g: the collision models whose free waited for the tail */ \
    X(ChunkModelDeferred, "count_chunk_model_deferred", Readout) \
    /* MC12e: the raw spawn-id store reads in a phase */ \
    X(ChunkPhaseRawSpawnStore, "count_chunk_phase_raw_spawn_store", Zero) \
    /* MC32: the nav queries a phase shared */ \
    X(ChunkPhaseSharedNavQuery, "count_chunk_phase_shared_nav_query", Zero) \
    /* MC32: the nav queries made for a task's thread */ \
    X(ChunkNavQueryMade, "count_chunk_nav_query_made", Readout) \
    /* MC12h: cell writes outside the task's widened area */ \
    X(ChunkCellWriteOutside, "count_chunk_cell_write_outside", Zero) \
    /* MC12h: the grid searches clipped to the task's widened area */ \
    X(ChunkSearchOutside, "count_chunk_search_outside", Readout) \
    /* MC19: the relocations inside a task beyond the reach or outside its widened area */ \
    X(ChunkFarRelocation, "count_chunk_far_relocation", Zero) \
    /* MC16: the lookups by id a task's subject made of an object beyond its reach, which found nothing */ \
    X(ChunkLookupCut, "count_chunk_lookup_cut", Readout) \
    /* MC16: the far holders Map::FindHolder found in a task */ \
    X(ChunkCleanupFar, "count_chunk_cleanup_far", Zero) \
    /* MC14: the writes inside a task to the bot module's structures kept to the world thread \
     (ReachCounter::BotShared, in its members' order) */ \
    X(ChunkBotSharedAiMap, "count_botshared_ai_map", Zero) \
    X(ChunkBotSharedMgrMap, "count_botshared_mgr_map", Zero) \
    X(ChunkBotSharedHolderBots, "count_botshared_holder_bots", Zero) \
    X(ChunkBotSharedPlayers, "count_botshared_players", Zero) \
    X(ChunkBotSharedTravelMgr, "count_botshared_travel_mgr", Zero) \
    /* MC14: the shared value context's values built in a task under its lock */ \
    X(ChunkBotSharedContext, "count_botshared_shared_context", Readout) \
    /* MC15a: the tasks helper threads ran */ \
    X(ChunkHelperTasks, "count_chunk_helper_tasks", Readout) \
    /* MC15a: the help tickets pushed */ \
    X(ChunkTickets, "count_chunk_tickets", Readout) \
    /* MC15a: the tickets that found every task of their phase claimed (one that runs after its pass ended counts in \
     the next) */ \
    X(ChunkTicketsLate, "count_chunk_tickets_late", Readout) \
    /* MC15a: game object model moves a task left to the tail because other threads run tasks of its map */ \
    X(ChunkModelMoveQueued, "count_chunk_model_move_queued", Readout) \
    /* MC15a: calls = the helper runs that ran a task, total = their thread CPU (ns). The map's cpu row holds the same \
     time without a call, so cpu / task is the number of threads the map's updates used */ \
    X(ChunkHelperCpu, "chunk_helper_cpu", Time) \
    /* MC15b: the tickets that claimed a task */ \
    X(ChunkTicketsClaimed, "count_chunk_tickets_claimed", Readout) \
    /* MC15b: the coordinator's wait at the barriers */ \
    X(ChunkBarrierWait, "chunk_barrier_wait", Time) \
    /* MC15b: the helpers' wake from a phase's publish to their first claim */ \
    X(ChunkHelperWake, "chunk_helper_wake", Time) \
    /* MC15b: the contended takes of the list lock */ \
    X(ChunkListLockWait, "chunk_list_lock_wait", Time) \
    /* MC15b: the contended takes of the pass mutex */ \
    X(ChunkPassMutexWait, "chunk_pass_mutex_wait", Time) \
    /* MC17a: the units whose cut of far links (Map::NoteCellChange) found a far end outside their task's widened \
     area and cut in the tail */ \
    X(ChunkCutTail, "count_chunk_cut_tail", Readout) \
    /* MC23: the game events a task's SmartScript started or stopped, run in the serial step */ \
    X(ChunkEventSerial, "count_chunk_event_serial", Readout) \
    /* MC20: the writes to a player out of a task (an offer, a failed escort, an area's kill credit) the task queued \
     for the serial step */ \
    X(ChunkFarOfferSerial, "count_chunk_far_offer_serial", Readout) \
    /* MC20: such writes made inside a task */ \
    X(ChunkFarWrite, "count_chunk_far_write", Zero) \
    /* MCL6: the fights across the reach refused or cut in the serial step */ \
    X(ChunkFarFight, "count_chunk_far_fight", Readout) \
    /* MCL6: a fight's writes made inside a task to a unit outside the task's widened area */ \
    X(ChunkFarFightWrite, "count_chunk_far_fight_write", Zero)

// What a chunked pass's row is expected to read
enum class CounterExpect
{
    Zero,
    Readout,
    Time
};

#define LIGHTWEIGHT_CHUNK_ID(id, name, expect) id,
#define LIGHTWEIGHT_CHUNK_EXPECT(id, name, expect) CounterExpect::expect,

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
    // The loops over the update list on the same passes, one call a pass: the kinds' time and the next two rows'
    ObjectLoopSampled,
    // The objects those passes did not update, and the time they took
    ObjectsSkipped,
    // The updated objects' time outside their update: the sample's own work and the walk to them
    ObjectsSampleCost,
    // The region place searches a map task ran (RecordPlaceSearch), by the circles the end keeps clear of
    PlaceSearches,
    // From here on the rows count (WriteRow): their totals are no times
    Players = PlaceSearches + PlaceCircleBins,
    PlayerUpdates,
    CpuValid,
    CpuInvalid,
    OverflowTasks,
    // Pair counters (calls = all, total = hits): updates with a non-zero work mask, AI checks with live
    WorkMaskUpdates,
    LiveAiChecks,
    // The auras of the units the sampled pass updates: calls = units, total = auras, maximum = the most on one unit.
    // Quiet: an owned aura whose update does nothing but look for targets (Aura::IsQuiet)
    AurasOwnedPlayer,
    AurasQuietPlayer,
    AurasOwnedCreature,
    AurasQuietCreature,
    // The chunked pass's rows (LIGHTWEIGHT_CHUNK_ROWS)
    LIGHTWEIGHT_CHUNK_ROWS(LIGHTWEIGHT_CHUNK_ID)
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

inline constexpr std::size_t ChunkRowCount = ReachRows - ChunkMismatch;
// By row, from ChunkMismatch on
inline constexpr CounterExpect ChunkExpects[] = {LIGHTWEIGHT_CHUNK_ROWS(LIGHTWEIGHT_CHUNK_EXPECT)};
static_assert(std::size(ChunkExpects) == ChunkRowCount);

#undef LIGHTWEIGHT_CHUNK_ID
#undef LIGHTWEIGHT_CHUNK_EXPECT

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
// One sampled pass; a chunked one is recorded once, after its tasks
void RecordObjectKinds(ObjectSample const& sample);
// The auras one unit of a sampled pass owns, and the quiet ones among them
void RecordAuras(bool player, std::uint32_t owned, std::uint32_t quiet);
// One region place search of the thread's map task: the circles its end keeps clear of and its time
void RecordPlaceSearch(std::size_t circles, std::uint64_t nanoseconds);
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
