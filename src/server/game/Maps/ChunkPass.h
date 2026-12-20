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

#ifndef AZEROTHCORE_CHUNK_PASS_H
#define AZEROTHCORE_CHUNK_PASS_H

#include "ChunkClaim.h"
#include "ChunkGrid.h"
#include "Define.h"
#include "GridDefines.h"
#include "MapSectionStats.h"
#include "ObjectGuid.h"
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <functional>
#include <memory>
#include <string>
#include <type_traits>
#include <vector>

class Creature;
class DynamicObject;
class GameObject;
class GameObjectModel;
class Map;
class MapSectionClock;
class Player;
class Unit;
class WorldObject;
class dtNavMesh;
class dtNavMeshQuery;

namespace ReachCounter
{
struct LinkTally;

// MC12c, a chunk slot's reach rows (defined in ReachCounter.cpp beside the task buffer; declared here, since Map.h
// includes ReachCounter.h): in a slot other than 0, the pair counters a task adds to this thread's pass buffer move
// into the slot's buffer when the task ends, and the barrier adds the buffer back. Without a counting pass on this
// thread they do nothing
void BeginSlotTask();
void EndSlotTask(uint8 slot);
void MergeSlot(uint8 slot);
}  // namespace ReachCounter

// MC15a: a help ticket for a chunked phase of the map, pushed into the map update pool (defined in MapUpdater.cpp, so
// MapUpdater.h stays as it is); false without the pool, where the map's own thread runs every task
bool ScheduleChunkHelp(Map& map, uint64 sequence, uint8 slot);

// A continent's pass in chunk order (map-chunks batch C; MapUpdate.Chunks not 0 on maps 0, 1, 530, 571): Map holds one
// per continent from its first chunked pass and Map::UpdateChunked (ChunkPass.cpp) runs it. Included by Map.cpp,
// ChunkPass.cpp, MapGridManager.cpp, MapScripts.cpp, MapCollisionData.cpp, MapUpdater.cpp, PoolMgr.cpp, Player.cpp,
// GameObject.cpp, ReachCounter.cpp and cs_debug.cpp only.
// Every pass the assign puts each subject in the world in one place: a bot player and a listed object in the slice of
// its position's chunk, a listed transport in the serial slice (MC.8); a real client's player is only counted, it
// updates in the head. A task relinks and refreshes what lies near its chunk (P-d, P-e) and hands the rest to the tail
// (L5). Of a pass only its counts, its task times and the offset are kept.
class ChunkPass
{
public:
    using Grid = ChunkGrid::Default;
    // P-e: a queued unit refreshes in the task when it stands at most this many cells outside the chunk; the refresh
    // reads up to 7 cells around it (design 1.2), so it stays inside the widened area
    static constexpr int RefreshCells = 1;

    // One chunk's subjects in list order, for one pass; the vectors keep their capacity from pass to pass
    struct Slice
    {
        std::vector<Player*> players;
        std::vector<WorldObject*> objects;
    };

    // A chunk's task in one pass (MC.24); a chunk without a subject has no task and an empty entry
    struct TaskTime
    {
        uint32 us = 0;        // the task's time, P-a to P-e
        uint32 subjects = 0;  // its slice: bot players and listed objects
        uint32 players = 0;   // of them bot players
        // MC15b, while the pass logs its tasks: the task's start after its phase's publish, its thread CPU time (us;
        // 0 off Windows), its phase and slot
        uint32 startUs = 0;
        uint32 cpuUs = 0;
        uint8 phase = 0;
        uint8 slot = 0;
    };

    // H4: the pass that rechecks the update list (every 30 s) is the perf sample, and the census rides the sample
    struct Recheck
    {
        bool recheck = false;
        bool sample = false;
        ReachCounter::LinkTally* census = nullptr;
    };

    // The chunk task that runs on this thread (one per task in RunPhases, kept thread-local in ChunkPass.cpp): inside
    // it, what must run on one thread queues for the tail (MC10a), and a collision read rebuilds no tree (MC11).
    // Only this map's own task counts: a task may reach another map (a flight's grid preload), which is not in its
    // phases on this thread. It sets the thread's chunk slot (Map::GetChunkSlot, MC12c); in a slot other than 0 the
    // section rows the task adds move into the slot's buffer in the pass when it ends, and so do its reach rows on one
    // thread (a helper thread's reach scope files its own, MC15a)
    class RunningTask
    {
    public:
        RunningTask(ChunkPass& pass, Map const& map, ChunkGrid::Chunk chunk, int phase, uint8 slot);
        ~RunningTask();
        RunningTask(RunningTask const&) = delete;
        RunningTask& operator=(RunningTask const&) = delete;

        ChunkPass& pass;
        Map const& map;
        ChunkGrid::Chunk const chunk;
        int const phase;
        uint8 const slot;

    private:
        RunningTask const* _previous;
        uint8 _previousSlot;
    };

    ChunkPass();
    ChunkPass(ChunkPass const&) = delete;
    ChunkPass& operator=(ChunkPass const&) = delete;

    // The recheck pass, before the assign: every player's cell, then the offset whose phases carry the fewest
    // players in their fullest chunk (MC.7; a tie keeps the offset). A new offset voids the previous task times
    void AddPlayerCell(WorldObject const& player);
    void ChooseOffset();

    // The assign: each player and each listed object in the world, once; each slice's size goes into the current
    // task table. chunks: the map's MapUpdate.Chunks, read at the start of its update, gives the pass's threads;
    // timed: the pass's section clock runs (OpenPass); recheck: the pass rechecks the update list, where a burst of
    // the task log begins (MC15b)
    void BeginAssign(uint32 chunks, bool timed, bool recheck);
    void AddPlayer(Player* player);
    // A transport, and (MC21) what a task must not update beside a far end it reads: a far-sight object, a unit a
    // real client's player looks through or steers, a companion beyond the reach of its owner, go to the serial slice
    void AddObject(WorldObject* object);

    // Phases 0 to 3: task(chunk, slice) runs once for each chunk with a subject, as the RunningTask of the thread that
    // claimed it, and is timed into the current table; the slice is then emptied. On one thread a phase's tasks run
    // by chunk row, then column, and take the slots 0 to Slots() - 1 in turn (MC12c). With threads (MC15a) they are
    // claimed largest first (MC.24, ChunkClaim::Key): this thread in slot 0, a helper in its ticket's slot. The
    // barrier ends each phase once every task has ended. task is called on several threads at once
    template <class Task>
    void RunPhases(Map& map, Task&& task);
    // MC15a, a help ticket's run on a pool thread: tasks of the ticket's phase in the ticket's slot until none is left;
    // a ticket of a phase that ended (another sequence) or whose tasks are all claimed runs none
    static void Help(Map& map, uint64 sequence, uint8 slot);
    // The threads one phase of this pass may use: 1 at MapUpdate.Chunks 0 or 1, else at most the switch
    [[nodiscard]] uint8 Threads() const { return _threads; }

    // This map's task running on this thread; none outside the phases or on another map
    static RunningTask const* TaskOn(Map const& map);
    // MC12c: the slot of this map's task running on this thread; 0 outside its tasks. Slot 0's move lists and
    // delayed-visibility set are the map's own; slot k's are the map's chunk slot lists k - 1
    static uint8 SlotOn(Map const& map);
    // The slots this pass's tasks take: ".debug chunks slots" when set, else MapUpdate.ChunkSlots, raised to the pass's
    // threads, 1 to Map::MaxChunkSlots, read at the assign. On one thread the slots only rotate (MC12c's seam)
    [[nodiscard]] uint8 Slots() const { return _slots; }
    // MC12d: the object store table of this map's task running on this thread when the pass has more than one slot
    // (slot k's is the map's chunk slot lists k - 1, slot 0's the pass's own); none outside its tasks or at one slot,
    // where the store is written directly. Map::ApplyChunkSlotStores empties the tables into the store and counts the
    // entries (count_chunk_store_slot)
    static MapStoredObjectTypesContainer* StoreTableOn(Map& map);
    MapStoredObjectTypesContainer& SlotZeroStore() { return _slotZeroStore; }
    void CountStoreApplied(uint32 entries) { _counts.storeSlot += entries; }
    // Map::GetRunningChunkArea: the chunk's widened area in search cells
    void WidenedArea(ChunkGrid::Chunk chunk, ChunkGrid::Span& x, ChunkGrid::Span& y) const;
    // MC10a, inside one of this map's tasks (else false and nothing queued): Map::EnsureGridLoaded's caller has created
    // the grid and its objects load in L2 (true; a grid asked twice in a pass loads once). An immediate script start
    // is held (true): it stays scheduled and L4 runs it
    static bool QueueGridLoad(Map const& map, uint16 gridX, uint16 gridY);
    static bool HoldScript(Map const& map);
    // Map::RunSerial inside one of this map's tasks: L2 runs the work after the grid loads, in arrival order. The
    // queues (_gridLoads, _work, _spawns, _poolSteps) are written under the map's list lock (MC12a)
    void QueueWork(Map const& map, std::function<void()> work);
    // Counted only inside one of this map's tasks (expected 0 since MC10a): a load of the map's grid objects and a run
    // of its script schedule (count_chunk_phase_grid_loaded, count_chunk_phase_script_run)
    static void NoteGridLoaded(Map const& map);
    static void NoteScriptRun(Map const& map);
    // MC12f: a grid created inside one of this map's tasks (count_chunk_phase_grid_created, expected 0: a chunked
    // map creates all its grids in the head of its first chunked pass)
    static void NoteGridCreated(Map const& map);
    // MC12g: a collision model released inside one of this map's tasks waits for the tail (Map::FreeModelDeferred,
    // count_chunk_model_deferred); the caller holds the map's list lock
    static void NoteModelDeferred(Map const& map);
    // MC32, the Detour queries inside a phase (ReachCounter::PhaseOpen): MMapData's two accessors hand out the calling
    // thread's own query on the mesh (a vessel's mesh included), made at the thread's first request for that mesh
    // (count_chunk_nav_query_made) and freed when the thread ends; the entry holds the mesh, so it outlives the query.
    // The map's own queries serve the head, the tail and the maps updated whole. Null under the navshared seed: the
    // accessor then hands out the map's own, counted (NoteSharedNavQuery, count_chunk_phase_shared_nav_query,
    // expected 0 in play)
    static dtNavMeshQuery const* ThreadNavQuery(std::shared_ptr<dtNavMesh> const& mesh);
    static dtNavMeshQuery const* ThreadNavQuery(std::shared_ptr<dtNavMesh const> const& mesh);
    static void NoteSharedNavQuery();
    // MC12h, the reach counter's two checks: a cell written (linked, unlinked, far-visible list) and a grid search's
    // cell area read outside the running task's widened area (count_chunk_cell_write_outside,
    // count_chunk_search_outside); counted when the hit is filed (reach counter on), never fatal
    static void NoteCellWriteOutside(Map const& map);
    static void NoteSearchOutside(Map const& map);
    // MC19, a move beyond the reach inside a task: a task of the object's map runs on this thread and (x, y) lies more
    // than Reach search cells from the object (ReachCounter::Far's rule) or outside the task's widened area (R6).
    // Unit::NearTeleportTo moves such a creature in Map::RunSerial; Map's player and creature relocations count one
    // made in the task (NoteRelocation before the move, count_chunk_far_relocation, expected 0)
    static bool MovesFarInTask(WorldObject const& object, float x, float y);
    static void NoteRelocation(WorldObject const& object, float x, float y);
    // The cell writes and grid searches outside the widened area and the far relocations counted since the start,
    // on every map, in this order (a test verb reads them before and after its move)
    static std::array<uint32, 3> OutsideTotals();
    // MC16, a lookup by id (Map::GetCreature, GetGameObject, GetPet, GetCorpse, ObjectAccessor::GetPlayer on the map,
    // the spawn-id lookups) that found found: true, so the lookup gives nothing, when a task of the map runs on this
    // thread, its subject (ReachCounter::LookupSubject) stands on the map and found lies beyond the subject's reach
    // (ReachCounter::Far) and is no transport (MC.35); counted (count_chunk_lookup_cut). While an object signs off
    // (ReachCounter::LookupWhole) it is false and such a far find is counted (count_chunk_cleanup_far, expected 0).
    // The head, the tail, the world thread and the maps updated whole find everything
    static bool LookupCut(Map const& map, WorldObject const* found);
    // The lookup cuts and the far finds while signing off counted since the start, on every map, in this order
    static std::array<uint32, 2> LookupTotals();
    // MC23, a game event a SmartScript starts or stops inside a task of the map: Map::RunSerial runs the start in the
    // serial step; counted per pass (count_chunk_event_serial) and since the start on every map (EventSerialTotal)
    static void NoteEventSerial(Map const& map);
    static uint32 EventSerialTotal();
    // MC20, a write to a player (a resurrect or summon offer, a failed escort, an area's kill credit) from code that
    // runs on map: true when a task of map runs on this thread and the player stands on another map or beyond the
    // reach of the task's subject (what MC16's lookups cut). Such a write goes through WritePlayerSerial
    static bool PlayerOutOfTask(Map const& map, Player const& player);
    // MC20: write runs in map's serial step on the player found again by id (gone: nothing); counted per pass
    // (count_chunk_far_offer_serial) and since the start (FarOfferTotals()[0])
    static void WritePlayerSerial(Map& map, ObjectGuid player, std::function<void(Player&)> write);
    // MC20, at the offers' and results' writes: one made inside a task to a player out of it (PlayerOutOfTask of the
    // task's map) is counted per pass (count_chunk_far_write, expected 0) and since the start (FarOfferTotals()[1])
    static void NoteFarWrite(Player const& player);
    // MC20, an escort's or follower's failure: the quest fails for the player of map while it is incomplete; checked
    // and written at once, or for a player out of the task in the map's serial step (still on map)
    static void FailIncompleteQuest(Map& map, Player& player, uint32 questId);
    static std::array<uint32, 2> FarOfferTotals();
    // The farlink seed's write, defined in Map.cpp beside the checked AddToGrid it calls
    static void LinkSeedFar(Map& map, Creature* creature, int cellX, int cellY);
    // MC12g, the tail's start: the models the tasks released are freed (no task runs, so no ray holds one)
    void FreeDeferredModels(Map& map);
    // MC15a, GameObject::UpdateModelPosition inside one of this map's tasks while other threads run its tasks: true,
    // the caller queues the move for L2 (a ray of another task could read the model between its removal and its
    // insert), counted in count_chunk_model_move_queued. On one thread or outside a task false: it moves at once
    static bool DefersModelMove(Map const& map);
    // MC12e: a raw spawn-id store getter called inside a chunk task of any map (count_chunk_phase_raw_spawn_store,
    // expected 0); the first one is logged with both maps and the task's phase and slot
    static void NoteRawSpawnStore(Map const& map);
    // MC14: a write to one of the bot module's structures inside a chunk task (ReachCounter::BotShared, rows
    // count_botshared_<name>); the first one per structure kept to the world thread is logged with the task
    static void NoteBotShared(std::size_t member);
    static constexpr std::size_t BotSharedRows = 6;  // ReachCounter::BotSharedCount, checked there
    // L2, after the transports: the queued grid loads (each with the collision tree's balance), then the queued work
    void ApplySerial(Map& map);

    // MC10b, Map::AddToMap inside one of this map's tasks: DefersSpawn tells whether a spawn's search cell lies
    // outside the task's widened area (under ".debug chunks handover all" every spawn is deferred); QueueSpawn then
    // queues its cell link for L2, in arrival order with the other work (count_chunk_deferred_spawn). Until the link
    // runs the object is in the world in no cell: SpawnPending tells such an object apart, and CancelSpawn, at its
    // removal from the map, drops the link, so the queue keeps no pointer to an object that may be deleted
    static bool DefersSpawn(Map const& map, int cellX, int cellY);
    static void QueueSpawn(Map const& map, WorldObject const* object, std::function<void()> link);
    static bool SpawnPending(Map const& map, WorldObject const* object);
    static bool CancelSpawn(Map const& map, WorldObject const* object);

    enum class PoolKind : uint8
    {
        Creature,
        GameObject,
        Pool,
        Quest
    };

    // MC10b, PoolMgr::UpdatePool inside one of this map's tasks: the pool step waits for L2 (true). A second step for
    // the same object in the pass is dropped: the first re-rolls the object and despawns it, a second would spawn one
    // more. Outside a task false: the caller steps at once
    static bool QueuePoolStep(Map const& map, PoolKind kind, uint32 id, std::function<void()> step);

    // MC10b: the writes a task hands to the tail besides grid loads and scripts, counted where they happen: by the
    // reach counter (count_shared_pool_step, _spawn_group, _zone_wide_list) and, inside one of this map's tasks, in
    // the chunk rows (count_chunk_phase_pool_step, _spawn_group, _zone_wide; expected 0)
    enum class SerialWrite : uint8
    {
        PoolStep,    // PoolMgr::UpdatePool, SpawnPool, DespawnPool
        SpawnGroup,  // Map::SpawnGroupSpawn, SpawnGroupDespawn
        ZoneWide     // Map::Add/RemoveWorldObjectToZoneWideVisibleMap
    };

    static void NoteSerialWrite(Map const& map, SerialWrite write);

    // ".debug chunks seed", test only. ArmSeed (console): "gridload" with a grid as Cell::GridX/GridY, "script",
    // "pool", "spawn" or "bones" on a map; false for a wrong kind or grid. The map's next chunk-order pass takes it
    // (TakeSeed, at the assign), its first task performs it (PlantSeed; the script, a gossip close, needs a task with
    // a bot player as its source; pool steps the first spawned pool member on the map; spawn summons a creature one
    // cell beyond the task's widened area; bones registers a corpse of a made-up owner at the task's first subject
    // and turns it into bones, MC12b; store summons a creature as spawn does and looks it up at once, in the store and,
    // from the phase's next task of another slot, by guid, MC12d; model replaces the collision model of the first
    // game object with one in a task's slice, whose old model the tail frees, MC12g), and after L4 ReportSeed stores
    // and logs in which phase it was queued and whether the tail applied it. MC32: navquery asks the accessor twice in
    // a task (one pointer, the thread's, not the map's own read in the head); navshared calculates a path, built in
    // the head with the map's own query, in its source's task while the accessor hands out the map's own, then asks
    // the accessor once: each ask is counted shared, so a path object that kept its query would count none
    static bool ArmSeed(std::string const& kind, uint32 mapId, uint32 gridX, uint32 gridY);
    static std::string SeedResult();
    void TakeSeed(Map& map);
    void PlantSeed(Map& map, Slice const& slice);
    void ReportSeed(Map& map);

    // P-d: the move lists' entries whose old and new cell lie in the chunk's widened area are relinked; the others
    // go to the tail with their move state unchanged, so one reset or moved again later is still the tail's
    void Relink(Map& map, ChunkGrid::Chunk chunk);
    // P-e: the queued units on this map at most RefreshCells outside the chunk refresh their visibility; the others
    // go to the tail, and so do those whose refresh reads around another viewpoint (shared vision; a player's seer,
    // far sight or cinematic) or would load a grid (a player with an unloaded grid in range)
    void RefreshVisibility(Map& map, ChunkGrid::Chunk chunk, bool sample);

    // MC17a, the drain of the cell changes noted (Map::NoteCellChange): each noted unit still on the map cuts its far
    // links (ReachCounter::Census, LinkAction::Cut). In a task (before its relinks) it drains the task's slot's list
    // and a unit with a far end outside the task's widened area waits for the tail; outside a task (the head before
    // the phases, the end of the tail) it drains the map's list and those that waited. Rows count_chunk_cut_*
    void DrainCuts(Map& map);
    // The cut may write that object here: no task of its map runs on this thread, or it lies in the running task's
    // widened area (R6). Called by ReachCounter::Census with LinkAction::Cut
    static bool CutsInTask(WorldObject const& object);

    // MCL6, fights across the reach (MC.4, MC17a): true when unit and other stand on one map whose pass runs chunked
    // (MapUpdate.Chunks 1 or more) beyond the reach of each other (ReachCounter::Far). CombatManager starts no fight
    // between such two (counted with the far fights) and acts on no reference between them
    static bool FarFight(Unit const& unit, Unit const& other);
    // MCL6, the bound for a reference across the reach that no cut ended: unit's far links are cut in the serial step,
    // never from a task (inside one unit waits in the tail's list, outside one in the map's notes, drained in the tail
    // or the next head). Both count far fights (count_chunk_far_fight); with the reach counter on the first ones are
    // logged with both ends and the subject whose update met them ("chunk far fight:")
    static void NoteFarFightRefused(Unit const& unit, Unit const& other, char const* how);
    static void CutFarFightInTail(Unit const& unit, Unit const& other, char const* how);
    // MCL6: a fight's write (a reference's start or end) made inside a task while one end stands outside the task's
    // widened area, where another task may write it: counted (count_chunk_far_fight_write, expected 0) and logged
    static void NoteFightWrite(Unit const& first, Unit const& second, char const* how);
    // The far fights and such writes since the start, on every map, in this order
    static std::array<uint32, 2> FarFightTotals();
    // MCL6's fixture (.debug reach seedlink fight): while on, FarFight is false on this thread, so a far fight is made
    static void SeedFarFight(bool on);
    // For the far fight log: where unit stands from the task (in or outside its widened area; "" outside a task)
    static char const* FightArea(RunningTask const* task, Unit const& unit);

    // Map::RemovePlayerFromMap: a player that leaves the map while the phases run (count_chunk_player_left)
    void NotePlayerLeft()
    {
        if (_inPhases)
            ++_counts.playersLeft;
    }

    // H9 (MC11), the head's last act: every dirty node of the map's dynamic collision tree rebuilt, counted in
    // count_chunk_collision_balance. A read inside a task then takes the built tree (BIHHoldRebuild, set by
    // RunningTask); the head's and tail's reads rebuild a dirty node as before
    void BalanceCollision(Map& map);
    // The collision tree nodes rebuilt on this thread in the phases and in L1 (count_chunk_phase_collision_rebuild,
    // count_chunk_serial_collision_rebuild): what is left of count_shared_collision_rebuild's in-scope count. The
    // helpers' tasks added theirs to the phases' count already (MC15a)
    void CountRebuilds(uint32 phases, uint32 serial)
    {
        _counts.phaseRebuilds += phases;
        _counts.serialRebuilds = serial;
    }
    [[nodiscard]] std::vector<WorldObject*> const& SerialSlice() const { return _serial; }
    // L5, before the relinks: what the tasks handed over goes back to the map's lists
    void HandBack(Map& map);
    // After L5: the count check (a mismatch is logged and counted in count_chunk_mismatch), the pass's count rows,
    // the mean time per subject, and the current task table becomes the previous one; the serial slice is emptied
    void EndPass(Map const& map);
    // The first chunked pass after the switch was 0: no previous task times and no mean
    void VoidTimes();

    // ".debug chunks status": the offset, the last pass's counts and longest task, the mismatches so far
    [[nodiscard]] std::string Status() const;
    // ".debug chunks tasks": the last pass's tasks, a total line, then one line per chunk row with a task
    void TaskLines(uint32 mapId, std::vector<std::string>& lines) const;
    // A continent's pass state; none before its first chunked pass
    static ChunkPass const* Of(Map const& map);
    // ".debug chunks handover all|area", test only: all hands every relink and refresh of a task to the tail, so the
    // hand-over runs on ordinary traffic; each map reads it at its next assign
    static void SetHandOverAll(bool all);
    // ".debug chunks slots N", test only: 1 to Map::MaxChunkSlots wins over MapUpdate.ChunkSlots, 0 gives it back;
    // each map reads it at its next assign. SlotsSeam is the value set, 0 for none
    static void SetSlots(uint32 slots);
    static uint32 SlotsSeam();
    // ".debug chunks tasklog on|off" (MC15b): while on, each continent logs the 20 chunked passes from each recheck
    // pass on, one line per task, to chunk-tasks.csv in the logs folder; off, the start, no file is opened
    static void SetTaskLog(bool on);
    // MC15b: the end of chunk_phases, where chunk_tail starts (ClosePass ends it)
    void OpenTail(std::chrono::steady_clock::time_point start) { _tailStart = start; }
    // MC15b: the contended takes of the map's list lock (Map::ListGuard)
    ChunkClaim::WaitCount& ListLockWaits() { return _listLockWaits; }

    // UpdateWhole's serial sections, which the chunk order shares: defined in Map.cpp beside UpdateWhole, so an
    // upstream change to them lands in one place. As Map's friend they reach its private members without Map.h.
    // OpenPass returns whether the pass is timed (the section clock's switch)
    static bool OpenPass(Map& map, uint32 t_diff, uint32 players);
    static void EventsAndRespawns(Map& map, uint32 t_diff, MapSectionClock& clock);
    static Recheck RecheckHead(Map& map, uint32 t_diff, MapSectionClock& clock);
    static void SendAndScripts(Map& map, MapSectionClock& clock);
    static void MovesAndVisibility(Map& map, bool sample, MapSectionClock& clock);
    static void ClosePass(Map& map, uint32 t_diff, uint32 players, bool chunked, MapSectionClock& clock);

private:
    // MC15b: a wait the map's thread timed (calls = waits, total and maximum in ns)
    struct WaitSum
    {
        uint32 calls = 0;
        uint64 total = 0;
        uint64 maximum = 0;

        void Add(uint64 ns)
        {
            ++calls;
            total += ns;
            maximum = std::max(maximum, ns);
        }
    };

    // LightweightPerf::LinkFamilyCount (the link families' rows), checked in ChunkPass.cpp
    static constexpr std::size_t CutFamilies = 40;

    // A count the tasks of a phase add to from several threads (MC15a): relaxed adds, read once the barrier passed.
    // Copied and reset with the pass's counts
    class TaskCount
    {
    public:
        TaskCount() = default;
        TaskCount(TaskCount const& other) : _value(static_cast<uint32>(other)) { }
        TaskCount& operator=(TaskCount const& other)
        {
            _value.store(static_cast<uint32>(other), std::memory_order_relaxed);
            return *this;
        }

        TaskCount& operator++()
        {
            _value.fetch_add(1, std::memory_order_relaxed);
            return *this;
        }

        TaskCount& operator+=(uint32 value)
        {
            _value.fetch_add(value, std::memory_order_relaxed);
            return *this;
        }

        operator uint32() const { return _value.load(std::memory_order_relaxed); }

    private:
        std::atomic<uint32> _value{0};
    };

    // One pass's counts: the subjects the tasks, the serial slice and the head updated add up to those in the world.
    // A TaskCount is written inside the tasks, a uint32 by the map's own thread only
    struct Counts
    {
        std::array<uint32, ChunkGrid::PhaseCount> phaseChunks{};  // chunks with a subject per phase
        uint32 world = 0;                                         // players and listed objects in the world
        TaskCount tasks;                                          // subjects in the slices the phases ran
        uint32 serial = 0;                                        // the serial slice
        uint32 real = 0;                                          // real clients' players
        TaskCount playersLeft;                                    // players that left the map in the phases
        uint32 relinkTail = 0;                                    // move-list entries the tasks handed over
        uint32 visibilityTail = 0;                                // queued units the tasks handed over
        TaskCount serialQueued;    // grid loads, RunSerial calls and immediate script starts the tasks queued
        TaskCount phaseGridLoads;  // grid object loads inside a task (NoteGridLoaded)
        TaskCount phaseScripts;    // script schedule runs inside a task (NoteScriptRun)
        std::array<TaskCount, 3> phaseWrites{};  // NoteSerialWrite inside a task, by SerialWrite
        TaskCount deferredSpawns;                // spawns whose cell link the tasks queued (QueueSpawn)
        uint32 collisionBalance = 0;             // dynamic collision tree nodes rebuilt in H9 (BalanceCollision)
        TaskCount phaseRebuilds;                 // ... rebuilt by the tasks' threads in the phases (expected 0)
        uint32 serialRebuilds = 0;               // ... rebuilt in L1, by the reads of the serial slice's updates
        uint32 slotsLeft = 0;                    // slots that held an entry at a barrier (expected 0)
        uint32 storeSlot = 0;                    // object store entries the slots' tables gave the store (MC12d)
        TaskCount phaseRawSpawnStore;            // raw spawn-id store reads inside a task (MC12e, expected 0)
        TaskCount phaseGridCreated;              // grids created inside a task (MC12f, expected 0)
        TaskCount modelDeferred;                 // collision models released inside a task, freed in the tail (MC12g)
        TaskCount cellWriteOutside;              // cells written outside the task's widened area (MC12h)
        TaskCount searchOutside;                 // grid searches reading cells outside it (MC12h)
        TaskCount farRelocation;                 // relocations in a task beyond the reach (MC19, expected 0)
        TaskCount lookupCut;                     // lookups by id in a task that found a far one: nothing (MC16)
        TaskCount cleanupFar;                    // ... made while signing off: found (MC16, expected 0)
        TaskCount navQueryMade;                  // Detour queries made for a thread in a task (MC32)
        TaskCount phaseSharedNavQuery;           // the map's own query handed out in a task (MC32, expected 0)
        std::array<TaskCount, BotSharedRows> botShared{};  // the bot module's structures written in a task (MC14)
        TaskCount helperTasks;                             // tasks helper threads ran (MC15a)
        uint32 tickets = 0;                                // help tickets pushed (MC15a)
        uint32 ticketsLate = 0;                            // tickets that claimed nothing, as EndPass took them
        TaskCount modelMoveQueued;                         // model moves left to the tail (DefersModelMove)
        TaskCount ticketsClaimed;                          // tickets whose first claim took a task (MC15b)
        WaitSum barrierWait;  // per phase with tasks and threads: the end of this thread's last task to the barrier
        WaitSum helperWake;   // per phase a ticket claimed in: the publish to the first ticket's claim
        std::array<TaskCount, CutFamilies> cut{};  // far links the drains ended, by link family (MC17a)
        TaskCount cutTail;  // units whose far end lay outside their task's widened area: cut in the tail (MC17a)
        TaskCount eventSerial;  // game events a task started or stopped, run in the serial step (MC23)
        TaskCount farOfferSerial;  // writes to a player out of the task, run in the serial step (MC20)
        TaskCount farWrite;        // writes to a player out of the task made in it (MC20, expected 0)
        TaskCount farFight;        // fights across the reach refused or cut in the serial step (MCL6)
        TaskCount farFightWrite;   // fight writes in a task to a unit outside its widened area (MCL6, expected 0)
    };

    // MC15a, the phase the tasks run in: its claims, its tasks in claim order, and what a helper needs to run one.
    // The map's thread writes it before it publishes the phase; a thread reads it after a claim, whose lock orders
    // the two. The pass's breakdown (MC15b) keeps its times and waits here
    struct PhaseState
    {
        ChunkClaim::Phase claims;
        std::vector<ChunkClaim::Task> order;
        int phase = 0;
        bool sectionsOn = false;  // the map's section stats count blocks (metrics on): a helper's count them too
        void (*call)(void const* task, ChunkGrid::Chunk chunk, Slice const& slice) = nullptr;
        void const* task = nullptr;
        // MC15b: the pass logs its tasks; it reads clocks for its breakdown (timed or logging, else none); the
        // phase's publish; whether a ticket claimed in the phase, and the wake of the first that did (written by that
        // ticket before its task's Finish, read after the barrier)
        bool logging = false;
        bool clocked = false;
        std::chrono::steady_clock::time_point published;
        std::atomic<bool> woken{false};
        uint64 wakeNs = 0;
    };

    struct GridLoad
    {
        uint16 x;
        uint16 y;
    };

    // A queued pool step's object: a creature's or game object's spawn id, a pool id, a quest id
    struct PoolStep
    {
        PoolKind kind = PoolKind::Creature;
        uint32 id = 0;

        bool operator==(PoolStep const&) const = default;
    };

    enum class SeedKind : uint8
    {
        None,
        GridLoad,
        Script,
        Pool,
        Spawn,
        Bones,
        Store,
        Model,
        FarLink,
        FarSearch,
        NavQuery,
        NavShared,
        Lookup,
        Farsight
    };

    // An armed ".debug chunks seed"; phase -1 until a task performs it
    struct Seed
    {
        SeedKind kind = SeedKind::None;
        uint32 mapId = 0;
        uint16 gridX = 0;
        uint16 gridY = 0;
        int phase = -1;
        ChunkGrid::Chunk chunk{};
        bool loadedBefore = false;  // gridload: the grid was loaded when the task asked for it
        bool queued = false;        // still pending right after the task's call
        PoolStep pool{};            // pool: the member stepped (id 0: none spawned on the map)
        uint32 poolId = 0;
        bool applied = false;  // pool: the tail ran its step
        ObjectGuid spawn;      // spawn: the summoned creature
        int cellX = 0;         // spawn: its search cell
        int cellY = 0;
        bool foundBefore = false;    // spawn: a grid search found it right after the summon
        ObjectGuid corpseOwner;      // bones: the corpse's made-up owner
        uint8 slot = 0;              // store: the slot of the task that summoned
        bool foundByTask = false;    // store: Map::GetCreature found it right after the summon
        bool inStoreBefore = false;  // store: the store itself held it right after the summon
        bool nextProbed = false;     // store: a later task of the phase in another slot looked it up
        bool foundByNext = false;    // store: ... and found it
        bool modelTaken = false;     // model: a task took the seed (set under the map's list lock)
        uint32 modelEntry = 0;       // model: the game object's entry
        GameObjectModel const* oldModel = nullptr;  // model: the replaced model, compared only, never read
        bool modelFreed = false;                    // model: FreeDeferredModels freed it
        uint32 farCounted = 0;                      // farlink, farsearch: the counter's rise in the call
        dtNavMeshQuery const* mapQuery = nullptr;   // navquery, navshared: the map's own, read in the head (compared)
        bool sameQuery = false;                     // navquery: the two asks gave one pointer
        bool threadQuery = false;                   // navquery: ... and not the map's own
        uint32 navMade = 0;                         // navquery: queries made by the two asks
        std::size_t threadMeshes = 0;               // navquery: meshes the thread holds a query on
        Player const* pathSource = nullptr;         // navshared: the path's source, chosen in the head (compared only)
        bool pathRan = false;                       // navshared: the path was calculated
        uint32 sharedByPath = 0;                    // navshared: the shared count's rise in the calculation
        uint32 sharedByAsk = 0;                     // navshared: ... in the one ask
        ObjectGuid nearSpawn;                       // lookup: the creature summoned beside the task's subject
        bool nearFound = false;                     // lookup: the task's subject found it by guid
        bool farFound = false;                      // lookup: ... the spawn seed's creature, beyond its reach
        bool farWhole = false;                      // lookup: ... that one while a sign-off held the lookups whole
        uint32 lookupCuts = 0;                      // lookup: the cut count's rise in the task's three asks
        uint32 cleanupFar = 0;                      // lookup: the sign-off count's rise
        bool tailFound = false;                     // lookup: the tail found the far one, its subject the near one
        bool tailProbed = false;                    // lookup: the tail asked; the next head reports
        uint8 farsightWaits = 0;                    // farsight: the tails that found the object not yet assigned
    };

    static std::size_t IndexOf(ChunkGrid::Chunk chunk)
    {
        return static_cast<std::size_t>(chunk.row * Grid::MaxChunksPerAxis + chunk.column);
    }

    std::size_t SliceIndexOf(WorldObject const& subject) const;
    // RunPhases' work once the task is stored in _running: per phase the publish, the tickets, this thread's claims
    // and the barrier
    void RunStoredPhases(Map& map);
    // One claimed task: its position in the phase's claim order, in the slot of the thread that claimed it
    void RunTask(Map& map, std::size_t position, uint8 slot, bool helper);
    void FinishTask(std::size_t index, std::chrono::steady_clock::duration elapsed);
    // MC15b, in ClosePass: chunk_tail ends; in EndPass while a burst runs: this pass's task lines to chunk-tasks.csv
    void CloseTail();
    void WriteTaskLog(uint32 mapId) const;
    template <class T>
    bool RelinksOutside(Map const& map, T const& obj, ChunkGrid::Chunk chunk) const;
    template <class T>
    void HandOver(Map const& map, ChunkGrid::Chunk chunk, std::vector<T*>& moves, std::vector<T*>& tail);
    // MC12c, after each phase on the coordinator (RunPhases), once its tasks have all ended: what a slot other than 0
    // still holds after its tasks' drains joins the tail's lists (count_chunk_slot_left), and each slot's section and
    // reach rows go back to the coordinator's rows
    void SlotBarrier(Map& map);
    bool RefreshesInTask(Map const& map, Unit const& unit, ChunkGrid::Chunk chunk) const;
    static bool GridsLoadedAround(Map const& map, WorldObject const& player);
    static bool HoldsSeedScript(Map const& map);
    bool HasPoolStep(PoolStep step) const;
    // QueueWork's append; the caller holds the map's list lock
    void AppendWork(std::function<void()> work);
    void NotePoolStepApplied(PoolStep step);
    bool PlantPoolStep(Map& map);
    bool PlantSpawn(Map& map, ChunkGrid::Chunk chunk, Slice const& slice);
    std::string SpawnSeedResult(Map& map) const;
    bool PlantBones(Map& map, Slice const& slice);
    std::string BonesSeedResult(Map& map) const;
    void ProbeStoreSeed(Map& map);
    std::string StoreSeedResult(Map& map) const;
    bool PlantModel(Map& map, Slice const& slice);
    std::string ModelSeedResult() const;
    bool PlantFarLink(Map& map, ChunkGrid::Chunk chunk, Slice const& slice);
    bool PlantFarSearch(Map& map, ChunkGrid::Chunk chunk, Slice const& slice);
    std::string FarSeedResult(Map& map) const;
    bool PlantNavQuery(Map& map, Slice const& slice);
    std::string NavQuerySeedResult() const;
    bool PlantLookup(Map& map, ChunkGrid::Chunk chunk, Slice const& slice);
    // The lookup seed's asks outside a task, its subject the near creature: whether the far one is found
    bool LookupSeedFinds(Map& map) const;
    // The next head's ask; then the result is stored, both creatures unsummoned and the seed ended
    void LookupSeedHead(Map& map);
    // MC21: a far-sight object beside the slice's first player; its result once a head assigned it
    bool PlantFarsight(Map& map, Slice const& slice);
    std::string FarsightSeedResult(Map& map);

    std::vector<Slice> _slices;
    std::vector<WorldObject*> _serial;
    std::vector<ChunkGrid::CellLoad> _playerCells;
    // What the tasks handed to the tail, in the order they did; a task appends under the map's list lock (MC12c)
    // MC17a: the units a task's drain left for the tail (a far end outside its widened area); under the list lock
    std::vector<ObjectGuid> _cutsTail;
    std::vector<Creature*> _creaturesTail;
    std::vector<GameObject*> _gameObjectsTail;
    std::vector<DynamicObject*> _dynamicObjectsTail;
    std::vector<Unit*> _visibilityTail;
    // What the tasks queued for L2 (MC10a); of the work, the spawns whose cell link waits (an entry is cleared when
    // the link runs or is dropped) and the pool steps (MC10b)
    std::vector<GridLoad> _gridLoads;
    std::vector<std::function<void()>> _work;
    std::vector<WorldObject const*> _spawns;
    std::vector<PoolStep> _poolSteps;
    Seed _seed;
    // MC12d: slot 0's object store table while a pass has more than one slot (StoreTableOn)
    MapStoredObjectTypesContainer _slotZeroStore;
    // Task times (MC.24), one entry per chunk: this pass's and the previous pass's; the mean of the previous pass
    std::vector<TaskTime> _current;
    std::vector<TaskTime> _previous;
    std::atomic<uint64> _taskNs{0};
    double _nsPerSubject = 0;
    // MC15a: the running phase; per slot (index slot - 1) the section rows its tasks added since the last barrier,
    // written by the slot's one thread, read by the coordinator after the barrier; the tickets that claimed nothing
    // since the last EndPass; the slots that ran a task in this pass (a bit each) and in the last one
    static constexpr uint8 MaxSlots = 16;  // Map::MaxChunkSlots, checked in ChunkPass.cpp
    PhaseState _running;
    // MC15b: the list lock's contended takes; the pass's section clock runs; where its tail began; the passes the
    // task log's burst has left and the Chunks it latched
    ChunkClaim::WaitCount _listLockWaits;
    bool _timed = false;
    std::chrono::steady_clock::time_point _tailStart;
    uint32 _burstLeft = 0;
    uint32 _burstChunks = 0;
    std::array<MapSectionStats, MaxSlots> _slotSections{};
    std::atomic<uint32> _ticketsLate{0};
    std::atomic<uint32> _slotsRan{0};
    uint32 _lastSlotsRan = 0;
    ChunkGrid::Offset _offset;
    uint64 _offsetScore = 0;
    uint32 _offsetChoices = 0;
    uint32 _offsetChanges = 0;
    Counts _counts;
    uint64 _passes = 0;
    uint64 _mismatches = 0;
    bool _inPhases = false;
    bool _handOverAll = false;
    uint8 _slots = 1;
    uint8 _threads = 1;
};

template <class Task>
void ChunkPass::RunPhases(Map& map, Task&& task)
{
    // A helper thread reaches the task through _running: the task lives on this thread's stack until the last
    // barrier, past which no helper runs one
    using Callable = std::remove_reference_t<Task>;
    _running.task = &task;
    _running.call = [](void const* callable, ChunkGrid::Chunk chunk, Slice const& slice)
    {
        (*static_cast<Callable const*>(callable))(chunk, slice);
    };
    RunStoredPhases(map);
    _running.call = nullptr;
    _running.task = nullptr;
}

#endif
