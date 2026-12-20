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

#include "BoundingIntervalHierarchyWrapper.h"
#include "Cell.h"
#include "CellImpl.h"
#include "Config.h"
#include "Corpse.h"
#include "Creature.h"
#include "DynamicObject.h"
#include "GameObject.h"
#include "GameObjectModel.h"
#include "GridDefines.h"
#include "GridTerrainData.h"
#include "LightweightPerf.h"
#include "Log.h"
#include "MMapMgr.h"
#include "Map.h"
#include "MapMgr.h"
#include "MapSectionStats.h"
#include "Object.h"
#include "ObjectAccessor.h"
#include "ObjectDefines.h"
#include "ObjectMgr.h"
#include "PathGenerator.h"
#include "Pet.h"
#include "Player.h"
#include "PoolMgr.h"
#include "ReachAllowed.h"
#include "ReachCounter.h"
#include "StringFormat.h"
#include "TemporarySummon.h"
#include "World.h"
#include "WorldSession.h"
#include <algorithm>
#include <atomic>
#include <fstream>
#include <limits>
#include <list>
#include <memory>
#include <mutex>
#include <unordered_map>
#include <unordered_set>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <intrin.h>
#include <windows.h>
#endif

namespace
{
// ".debug chunks handover", written by the console, read at each assign
std::atomic<bool> handOverAll{false};
// ".debug chunks slots", written by the console, read at each assign; 0: MapUpdate.ChunkSlots decides
std::atomic<uint32> slotsSeam{0};
// ".debug chunks tasklog" (MC15b), written by the console, read at each assign; a burst's passes; the file's lock
// (four continents write one file) and whether this process wrote it already (the first write truncates)
std::atomic<bool> taskLog{false};
constexpr uint32 TaskLogBurst = 20;
std::mutex taskLogMutex;
bool taskLogOpened = false;

uint64 NsOf(std::chrono::steady_clock::duration elapsed)
{
    return static_cast<uint64>(std::chrono::duration_cast<std::chrono::nanoseconds>(elapsed).count());
}

uint32 UsOf(uint64 ns)
{
    return static_cast<uint32>(std::min<uint64>((ns + 500) / 1000, std::numeric_limits<uint32>::max()));
}

// MC15b, the task log's CPU clock, as the world row's (LightweightPerf): Windows counts the thread's TSC cycles
// (GetThreadTimes moves in scheduler ticks), scaled to time by the TSC rate over the task; none elsewhere
bool ThreadCycles(uint64& cycles)
{
#ifdef _WIN32
    ULONG64 value = 0;
    if (!QueryThreadCycleTime(GetCurrentThread(), &value))
        return false;

    cycles = value;
    return true;
#else
    (void)cycles;
    return false;
#endif
}

uint64 Tsc()
{
#ifdef _WIN32
    return __rdtsc();
#else
    return 0;
#endif
}

// MC12c: the map section rows at the start of the slot task running on this thread; the slots' buffers are the
// pass's (ChunkPass::_slotSections, MC15a), as a helper thread's task fills one the coordinator adds at the barrier
thread_local MapSectionStats sectionsAtTaskStart{};

// The section rows a slot task added move into its slot's buffer; the thread's rows are as at the task's start
void MoveTaskSections(MapSectionStats& buffer)
{
    for (std::size_t section = 0; section < MAX_MAP_SECTIONS; ++section)
        buffer.sectionNs[section] += mapSectionStats.sectionNs[section] - sectionsAtTaskStart.sectionNs[section];
    buffer.playerUpdates += mapSectionStats.playerUpdates - sectionsAtTaskStart.playerUpdates;
    for (std::size_t target = 0; target < MAX_MAP_BLOCK_TARGETS; ++target)
    {
        buffer.valuesBuilt[target] += mapSectionStats.valuesBuilt[target] - sectionsAtTaskStart.valuesBuilt[target];
        buffer.createBuilt[target] += mapSectionStats.createBuilt[target] - sectionsAtTaskStart.createBuilt[target];
    }

    bool const on = mapSectionStats.on;
    mapSectionStats = sectionsAtTaskStart;
    mapSectionStats.on = on;
}

// The barrier: a slot's section rows back into the thread's rows
void MergeSlotSections(MapSectionStats& buffer)
{
    for (std::size_t section = 0; section < MAX_MAP_SECTIONS; ++section)
        mapSectionStats.sectionNs[section] += buffer.sectionNs[section];
    mapSectionStats.playerUpdates += buffer.playerUpdates;
    for (std::size_t target = 0; target < MAX_MAP_BLOCK_TARGETS; ++target)
    {
        mapSectionStats.valuesBuilt[target] += buffer.valuesBuilt[target];
        mapSectionStats.createBuilt[target] += buffer.createBuilt[target];
    }

    buffer = MapSectionStats();
}

// The chunk task running on this thread (ChunkPass::RunningTask); none outside the phases
thread_local ChunkPass::RunningTask const* runningTask = nullptr;

// MC32: the thread's own Detour queries, one per mesh (keyed by the mesh, as an instance shares its parent's; a
// vessel's mesh has its own key), each holding its mesh so the mesh outlives the query. Made inside a phase only,
// freed when the thread ends: a pool thread lives as long as the process. navSharedSeam: the navshared seed's switch,
// under which the accessors hand out the map's own query (counted)
struct ThreadNavQueryEntry
{
    std::shared_ptr<dtNavMesh const> mesh;
    MMAP::ManagedNavMeshQuery query;
};

thread_local std::unordered_map<dtNavMesh const*, ThreadNavQueryEntry> threadNavQueries;
thread_local bool navSharedSeam = false;

// The thread's query on the mesh, made at its first request; made tells whether this call made it
template <class Mesh>
dtNavMeshQuery const* OwnNavQuery(std::shared_ptr<Mesh> const& mesh, bool& made)
{
    made = false;
    if (navSharedSeam || !mesh)
        return nullptr;

    ThreadNavQueryEntry& entry = threadNavQueries[mesh.get()];
    if (!entry.query)
    {
        entry.query = MMAP::MMapMgr::CreateNavMeshQuery(mesh.get());
        made = entry.query != nullptr;
        if (made)
            entry.mesh = mesh;
    }

    return entry.query.get();
}

// The navshared seed's path object: made in the head (TakeSeed) with the map's own query, used in its source's task,
// dropped by ReportSeed. One seed is armed at a time
std::unique_ptr<PathGenerator> seedPath;

// ".debug chunks seed": armed by the console (world thread), taken by the named map at its next chunk-order assign;
// the flag spares the maps the lock while nothing is armed. The result is written by the map thread and read by the
// console, under the lock
std::atomic<bool> seedArmed{false};
std::mutex seedMutex;
uint8 armedKind = 0;
uint32 armedMap = 0;
uint16 armedGridX = 0;
uint16 armedGridY = 0;
std::string seedResult = "none";

// The seed's script command: a gossip close sent to its bot player (a source-less command logs an error). Static, as
// the schedule keeps a pointer to it until it runs
ScriptInfo const& SeedScript()
{
    static ScriptInfo const script = []()
    {
        ScriptInfo info{};
        info.type = SCRIPTS_EVENT;
        info.command = SCRIPT_COMMAND_CLOSE_GOSSIP;
        return info;
    }();
    return script;
}

// The seed's spawn: a World Invisible Trigger for a minute
constexpr uint32 SeedCreature = 12999;
constexpr uint32 SeedSpawnMs = 60 * IN_MILLISECONDS;

// A grid search around the creature finds it: it is linked into a cell of a loaded grid
bool FoundBySearch(Creature const& creature)
{
    std::list<Creature*> found;
    creature.GetCreatureListWithEntryInGrid(found, creature.GetEntry(), 5.0f);
    return std::find(found.begin(), found.end(), &creature) != found.end();
}

struct SearchCell
{
    int x;
    int y;
};

// A subject's search cell (GridDefines.h), clipped to the map: a subject off the map's cells counts in the nearest
// edge chunk
SearchCell CellOf(WorldObject const& subject)
{
    CellCoord const cell = Acore::ComputeCellCoord(subject.GetPositionX(), subject.GetPositionY());
    return {std::clamp(static_cast<int>(cell.x_coord), 0, ChunkGrid::MapCells - 1),
            std::clamp(static_cast<int>(cell.y_coord), 0, ChunkGrid::MapCells - 1)};
}

// The area tests take cells unclipped: a position off the map's cells lies outside every area near it
SearchCell CellOf(CellCoord const& cell) { return {static_cast<int>(cell.x_coord), static_cast<int>(cell.y_coord)}; }

// ChunkPass::OutsideTotals: the cell writes, grid searches and far relocations outside the widened area, every map
std::array<std::atomic<uint32>, 3> outsideTotals{};
// ChunkPass::LookupTotals: the lookups cut and the far finds while signing off, every map
std::array<std::atomic<uint32>, 2> lookupTotals{};
// ChunkPass::EventSerialTotal: the game events tasks queued for the serial step, every map
std::atomic<uint32> eventSerialTotal{0};
// ChunkPass::FarOfferTotals: the writes to a player out of a task queued for the serial step, and those made in it
std::array<std::atomic<uint32>, 2> farOfferTotals{};
// MC29, the writes a serial step found for a player on another map by then: that map may be updating beside it, so
// the world thread writes them once every map has updated (ChunkCrossMap::RunWrites); the total since the start
std::mutex crossMapLock;
std::vector<std::pair<ObjectGuid, std::function<void(Player&)>>> crossMapWrites;
std::atomic<uint32> crossMapTotal{0};

// MC21, the farsight seed's object: Far Sight's (a DYNAMIC_OBJECT_FARSIGHT_FOCUS) for 30 s
constexpr uint32 FarsightSeedSpell = 6196;
constexpr int32 FarsightSeedMs = 30 * IN_MILLISECONDS;
constexpr uint8 FarsightSeedWaits = 3;

// MC21: an object whose update reads or writes a far end a task must not touch updates in the serial slice (L1), as
// a transport does: a far-sight object (it refreshes its caster's view wherever the caster stands); a unit a real
// client's player looks through or steers (the client moves it, its view is the player's); a companion
// (SummonProperties MINIPET, MC17b's exempt pair: the escort calf of 46233 stands 544 yd off) beyond the reach of the
// owner it follows. A bot takes no far viewpoint (Player::SetViewpoint, MC.9) and its far charm is cut (MC17b), so a
// bot's are left
bool UpdatesSerial(WorldObject& object)
{
    if (DynamicObject const* const dynObject = object.ToDynObject())
        return dynObject->GetByteValue(DYNAMICOBJECT_BYTES, 0) == DYNAMIC_OBJECT_FARSIGHT_FOCUS;

    Unit* const unit = object.ToUnit();
    if (!unit)
        return false;

    if (unit->HasSharedVision())
        for (Player const* viewer : unit->GetSharedVisionList())
            if (!viewer->GetSession()->IsHeadless())
                return true;

    if (unit->isPossessed())
        if (Player const* charmer = ObjectAccessor::GetPlayer(*unit, unit->GetCharmerGUID()))
            if (!charmer->GetSession()->IsHeadless())
                return true;

    TempSummon const* const summon = unit->ToTempSummon();
    if (!summon || !summon->m_Properties || summon->m_Properties->Type != SUMMON_TYPE_MINIPET)
        return false;

    Unit const* const owner = summon->GetSummonerUnit();
    return owner && owner->FindMap() == unit->FindMap() && ReachCounter::Far(*unit, *owner);
}
}  // namespace

ChunkPass::RunningTask::RunningTask(ChunkPass& pass, Map const& map, ChunkGrid::Chunk chunk, int phase, uint8 slot)
    : pass(pass),
      map(map),
      chunk(chunk),
      phase(phase),
      slot(slot),
      _previous(runningTask),
      _previousSlot(Map::GetChunkSlot())
{
    runningTask = this;
    BIHHoldRebuild = true;
    Map::SetChunkSlot(slot);
    if (slot)
    {
        sectionsAtTaskStart = mapSectionStats;
        // With threads a slot other than 0 is a helper's, whose own reach scope files its rows (ChunkPass::Help)
        if (pass._threads < 2)
            ReachCounter::BeginSlotTask();
    }
}

ChunkPass::RunningTask::~RunningTask()
{
    if (slot)
    {
        MoveTaskSections(pass._slotSections[slot - 1]);
        if (pass._threads < 2)
            ReachCounter::EndSlotTask(slot);
    }

    Map::SetChunkSlot(_previousSlot);
    runningTask = _previous;
    BIHHoldRebuild = _previous != nullptr;
}

ChunkPass::ChunkPass() : _slices(Grid::MaxChunks), _current(Grid::MaxChunks), _previous(Grid::MaxChunks)
{
    static_assert(MaxSlots == Map::MaxChunkSlots);
}

ChunkPass::RunningTask const* ChunkPass::TaskOn(Map const& map)
{
    RunningTask const* const task = runningTask;
    return task && &task->map == &map ? task : nullptr;
}

uint8 ChunkPass::SlotOn(Map const& map)
{
    RunningTask const* const task = TaskOn(map);
    return task ? task->slot : 0;
}

MapStoredObjectTypesContainer* ChunkPass::StoreTableOn(Map& map)
{
    RunningTask const* const task = TaskOn(map);
    if (!task || task->pass._slots < 2 || !map._chunkSlotLists)
        return nullptr;

    return task->slot ? &(*map._chunkSlotLists)[task->slot - 1].store : &task->pass._slotZeroStore;
}

void ChunkPass::WidenedArea(ChunkGrid::Chunk chunk, ChunkGrid::Span& x, ChunkGrid::Span& y) const
{
    x = Grid::WidenedSpan(chunk.column, _offset.x);
    y = Grid::WidenedSpan(chunk.row, _offset.y);
}

bool ChunkPass::QueueGridLoad(Map const& map, uint16 gridX, uint16 gridY)
{
    RunningTask const* const task = TaskOn(map);
    if (!task)
        return false;

    std::vector<GridLoad>& loads = task->pass._gridLoads;
    auto const same = [gridX, gridY](GridLoad const& load) { return load.x == gridX && load.y == gridY; };
    Map::ListGuard const guard(map);
    if (std::none_of(loads.begin(), loads.end(), same))
    {
        loads.push_back({gridX, gridY});
        ++task->pass._counts.serialQueued;
    }

    return true;
}

bool ChunkPass::HoldScript(Map const& map)
{
    RunningTask const* const task = TaskOn(map);
    if (!task)
        return false;

    ++task->pass._counts.serialQueued;
    return true;
}

void ChunkPass::QueueWork(Map const& map, std::function<void()> work)
{
    Map::ListGuard const guard(map);
    AppendWork(std::move(work));
}

void ChunkPass::AppendWork(std::function<void()> work)
{
    _work.push_back(std::move(work));
    ++_counts.serialQueued;
}

void ChunkPass::NoteGridLoaded(Map const& map)
{
    if (RunningTask const* task = TaskOn(map))
        ++task->pass._counts.phaseGridLoads;
}

void ChunkPass::NoteGridCreated(Map const& map)
{
    if (RunningTask const* task = TaskOn(map))
        ++task->pass._counts.phaseGridCreated;
}

void ChunkPass::NoteModelDeferred(Map const& map)
{
    if (RunningTask const* task = TaskOn(map))
        ++task->pass._counts.modelDeferred;
}

// MC32: counted to the task running on this thread, whichever map's mesh it asks for (a task may reach another map)
dtNavMeshQuery const* ChunkPass::ThreadNavQuery(std::shared_ptr<dtNavMesh> const& mesh)
{
    bool made = false;
    dtNavMeshQuery const* const query = OwnNavQuery(mesh, made);
    if (made && runningTask)
        ++runningTask->pass._counts.navQueryMade;

    return query;
}

dtNavMeshQuery const* ChunkPass::ThreadNavQuery(std::shared_ptr<dtNavMesh const> const& mesh)
{
    bool made = false;
    dtNavMeshQuery const* const query = OwnNavQuery(mesh, made);
    if (made && runningTask)
        ++runningTask->pass._counts.navQueryMade;

    return query;
}

void ChunkPass::NoteSharedNavQuery()
{
    if (runningTask)
        ++runningTask->pass._counts.phaseSharedNavQuery;
}

void ChunkPass::NoteCellWriteOutside(Map const& map)
{
    if (RunningTask const* task = TaskOn(map))
    {
        ++task->pass._counts.cellWriteOutside;
        outsideTotals[0].fetch_add(1, std::memory_order_relaxed);
    }
}

void ChunkPass::NoteSearchOutside(Map const& map)
{
    if (RunningTask const* task = TaskOn(map))
    {
        ++task->pass._counts.searchOutside;
        outsideTotals[1].fetch_add(1, std::memory_order_relaxed);
    }
}

bool ChunkPass::MovesFarInTask(WorldObject const& object, float x, float y)
{
    Map const* const map = object.FindMap();
    RunningTask const* const task = map ? TaskOn(*map) : nullptr;
    if (!task)
        return false;

    SearchCell const from = CellOf(object);
    SearchCell const to = CellOf(Acore::ComputeCellCoord(x, y));
    return Grid::Far(from.x, from.y, to.x, to.y) || !Grid::InWidened(to.x, to.y, task->chunk, task->pass._offset);
}

void ChunkPass::NoteRelocation(WorldObject const& object, float x, float y)
{
    if (!MovesFarInTask(object, x, y))
        return;

    ++TaskOn(*object.FindMap())->pass._counts.farRelocation;
    outsideTotals[2].fetch_add(1, std::memory_order_relaxed);
}

void ChunkPass::NoteEventSerial(Map const& map)
{
    RunningTask const* const task = TaskOn(map);
    if (!task)
        return;

    ++task->pass._counts.eventSerial;
    eventSerialTotal.fetch_add(1, std::memory_order_relaxed);
}

uint32 ChunkPass::EventSerialTotal() { return eventSerialTotal.load(std::memory_order_relaxed); }

bool ChunkPass::PlayerOutOfTask(Map const& map, Player const& player)
{
    if (!TaskOn(map))
        return false;

    if (player.FindMap() != &map)
        return true;

    // The rule of MC16's lookups: off a subject a task finds everything
    WorldObject const* const subject = ReachCounter::LookupSubject();
    return subject && subject != &player && subject->FindMap() == &map && ReachCounter::Far(*subject, player);
}

void ChunkPass::WritePlayerSerial(Map& map, ObjectGuid player, std::function<void(Player&)> write)
{
    if (RunningTask const* const task = TaskOn(map))
        ++task->pass._counts.farOfferSerial;
    farOfferTotals[0].fetch_add(1, std::memory_order_relaxed);

    map.RunSerial(
        [player, on = &map, write = std::move(write)]()
        {
            Player* const found = ObjectAccessor::FindPlayer(player);
            if (!found)
                return;

            // MC29: a player on another map (a summon's target there) is written by the world thread
            if (found->FindMap() != on)
            {
                std::lock_guard<std::mutex> const guard(crossMapLock);
                crossMapWrites.emplace_back(player, write);
                crossMapTotal.fetch_add(1, std::memory_order_relaxed);
                return;
            }

            write(*found);
        });
}

void ChunkPass::NoteFarWrite(Player const& player)
{
    RunningTask const* const task = runningTask;
    if (!task || !PlayerOutOfTask(task->map, player))
        return;

    ++task->pass._counts.farWrite;
    farOfferTotals[1].fetch_add(1, std::memory_order_relaxed);
}

void ChunkPass::FailIncompleteQuest(Map& map, Player& player, uint32 questId)
{
    auto const fail = [on = &map, questId](Player& member)
    {
        if (member.FindMap() == on && member.GetQuestStatus(questId) == QUEST_STATUS_INCOMPLETE)
            member.FailQuest(questId);
    };

    if (PlayerOutOfTask(map, player))
        WritePlayerSerial(map, player.GetGUID(), fail);
    else
        fail(player);
}

std::array<uint32, 2> ChunkPass::FarOfferTotals()
{
    return {farOfferTotals[0].load(std::memory_order_relaxed), farOfferTotals[1].load(std::memory_order_relaxed)};
}

namespace
{
// MCL6: the fights across the reach refused or cut in the serial step, and the fight writes made in a task to a unit
// outside its widened area, every map
std::array<std::atomic<uint32>, 2> farFightTotals{};
// MCL6: with the reach counter on, the first ones a run meets are logged, then no more
std::atomic<uint32> farFightLogged{0};
constexpr uint32 FarFightLogLimit = 300;
// MCL6's fixture (.debug reach seedlink fight): on, FarFight is false on this thread
thread_local bool seedFarFight = false;

// An end of a fight across the reach, for the log: what it is, where, how it moves or is held, whose it is
std::string FightEnd(Unit const& unit, char const* area)
{
    SearchCell const cell = CellOf(unit);
    Player const* const player = unit.ToPlayer();
    Creature const* const creature = unit.ToCreature();
    std::string line =
        Acore::StringFormat("{} at ({:.0f}, {:.0f}) cell ({}, {}){}{}", unit.GetGUID().ToString(), unit.GetPositionX(),
                            unit.GetPositionY(), cell.x, cell.y, area, unit.IsInCombat() ? " in combat" : "");
    if (!unit.IsAlive())
        line += " dead";
    if (unit.GetTransport())
        line += " on a transport";
    if (unit.IsInFlight())
        line += " in flight";
    if (player && player->IsBeingTeleportedNear())
        line += " near-teleporting";
    if (player && player->IsBeingTeleportedFar())
        line += " far-teleporting";
    if (creature && creature->IsInEvadeMode())
        line += " evading";
    if (unit.IsPet() || unit.IsTotem() || unit.IsSummon())
        line += unit.IsPet() ? " pet" : (unit.IsTotem() ? " totem" : " summon");
    if (unit.GetOwnerGUID())
        line += " owner " + unit.GetOwnerGUID().ToString();
    if (unit.GetCharmerGUID())
        line += " charmer " + unit.GetCharmerGUID().ToString();
    return line;
}

// MCL6: the log of a fight across the reach (the reach counter's runs only, the first FarFightLogLimit)
void LogFarFight(char const* what, char const* how, Unit const& unit, char const* unitArea, Unit const& other,
                 char const* otherArea, ChunkPass::RunningTask const* task)
{
    if (!ReachCounter::Enabled() || farFightLogged.fetch_add(1, std::memory_order_relaxed) >= FarFightLogLimit)
        return;

    WorldObject const* const subject = ReachCounter::LookupSubject();
    LOG_INFO("maps", "Map {} chunk far fight: {} ({}) {} yd apart, {} | {} | subject {} | {}", unit.GetMapId(), what,
             how, static_cast<uint32>(unit.GetExactDist2d(&other)), FightEnd(unit, unitArea),
             FightEnd(other, otherArea), subject ? subject->GetGUID().ToString() : std::string("none"),
             task ? Acore::StringFormat("slot {} phase {}", task->slot, task->phase) : std::string("serial"));
}
}  // namespace

char const* ChunkPass::FightArea(RunningTask const* task, Unit const& unit)
{
    if (!task)
        return "";

    SearchCell const cell = CellOf(unit);
    return Grid::InWidened(cell.x, cell.y, task->chunk, task->pass._offset) ? " in the task's area"
                                                                            : " outside the task's area";
}

bool ChunkPass::FarFight(Unit const& unit, Unit const& other)
{
    Map const* const map = unit.FindMap();
    return map && map->GetChunksSwitch() && !seedFarFight && other.FindMap() == map && ReachCounter::Far(unit, other);
}

void ChunkPass::NoteFarFightRefused(Unit const& unit, Unit const& other, char const* how)
{
    Map const* const map = unit.FindMap();
    RunningTask const* const task = map ? TaskOn(*map) : nullptr;
    if (task)
        ++task->pass._counts.farFight;
    else if (map && map->_chunkPass)
        ++map->_chunkPass->_counts.farFight;

    farFightTotals[0].fetch_add(1, std::memory_order_relaxed);
    LogFarFight("refused", how, unit, FightArea(task, unit), other, FightArea(task, other), task);
}

void ChunkPass::CutFarFightInTail(Unit const& unit, Unit const& other, char const* how)
{
    Map* const map = unit.FindMap();
    if (!map || !map->_chunkPass)
        return;

    // Inside a task the unit waits in the tail's list; outside one (the head, the serial step) in the map's notes,
    // which the tail's or the next head's drain takes. The cut ends all of its far links (ReachCounter::Census)
    RunningTask const* const task = TaskOn(*map);
    if (task)
    {
        Map::ListGuard const guard(*map);
        task->pass._cutsTail.push_back(unit.GetGUID());
        ++task->pass._counts.farFight;
    }
    else
    {
        map->_cellChanges.push_back(unit.GetGUID());
        ++map->_chunkPass->_counts.farFight;
    }

    farFightTotals[0].fetch_add(1, std::memory_order_relaxed);
    LogFarFight("cut in the serial step", how, unit, FightArea(task, unit), other, FightArea(task, other), task);
}

void ChunkPass::NoteFightWrite(Unit const& first, Unit const& second, char const* how)
{
    Map const* const map = first.FindMap();
    RunningTask const* const task = map ? TaskOn(*map) : nullptr;
    if (!task)
        return;

    SearchCell const firstCell = CellOf(first);
    SearchCell const secondCell = CellOf(second);
    bool const firstIn = Grid::InWidened(firstCell.x, firstCell.y, task->chunk, task->pass._offset);
    bool const secondIn =
        second.FindMap() != map || Grid::InWidened(secondCell.x, secondCell.y, task->chunk, task->pass._offset);
    if (firstIn && secondIn)
        return;

    ++task->pass._counts.farFightWrite;
    farFightTotals[1].fetch_add(1, std::memory_order_relaxed);
    LogFarFight("written in a task", how, first, FightArea(task, first), second, FightArea(task, second), task);
}

std::array<uint32, 2> ChunkPass::FarFightTotals()
{
    return {farFightTotals[0].load(std::memory_order_relaxed), farFightTotals[1].load(std::memory_order_relaxed)};
}

void ChunkPass::SeedFarFight(bool on) { seedFarFight = on; }

// MC29: declared where they are used alone (MapMgr.cpp, cs_debug.cpp), so ChunkPass.h stays as it is
namespace ChunkCrossMap
{
// On the world thread once every map has updated (MapMgr::Update): the writes WritePlayerSerial handed over
void RunWrites()
{
    std::vector<std::pair<ObjectGuid, std::function<void(Player&)>>> writes;
    {
        std::lock_guard<std::mutex> const guard(crossMapLock);
        writes.swap(crossMapWrites);
    }

    for (auto const& [guid, write] : writes)
        if (Player* const found = ObjectAccessor::FindPlayer(guid))
            write(*found);
}

// The writes handed over since the start
uint32 Total() { return crossMapTotal.load(std::memory_order_relaxed); }
}  // namespace ChunkCrossMap

std::array<uint32, 3> ChunkPass::OutsideTotals()
{
    return {outsideTotals[0].load(std::memory_order_relaxed), outsideTotals[1].load(std::memory_order_relaxed),
            outsideTotals[2].load(std::memory_order_relaxed)};
}

// MC19c: a far find while signing off in a task, kept with its stack (ReachCounter.cpp; the caller report writes them
// to logs/reach-cleanup-far.tsv). Declared here alone: ReachCounter.h is included widely
namespace ReachCounter
{
void KeepCleanupFar(Map const& map, WorldObject const& subject, WorldObject const& found);
}

namespace
{
enum class LookupFate : uint8
{
    Whole,
    CleanupFar,
    Cut
};

// LookupCut's decision without its counts; task is set when a task of the map runs on this thread
LookupFate FateOf(Map const& map, WorldObject const* found, ChunkPass::RunningTask const*& task)
{
    // Off a subject (the world thread, the map's own timers) a lookup is whole at one flag test
    WorldObject const* const subject = ReachCounter::LookupSubject();
    if (!subject || !found)
        return LookupFate::Whole;

    task = ChunkPass::TaskOn(map);
    if (!task || subject->FindMap() != &map)
        return LookupFate::Whole;

    // MC.35: a transport is never cut
    if (GameObject const* const gameObject = found->ToGameObject(); gameObject && gameObject->IsTransport())
        return LookupFate::Whole;

    if (!ReachCounter::Far(*subject, *found))
        return LookupFate::Whole;

    return ReachCounter::lookupWhole ? LookupFate::CleanupFar : LookupFate::Cut;
}
}  // namespace

bool ChunkPass::LookupCut(Map const& map, WorldObject const* found)
{
    RunningTask const* task = nullptr;
    LookupFate const fate = FateOf(map, found, task);
    if (fate == LookupFate::Whole)
        return false;

    if (fate == LookupFate::CleanupFar)
    {
        ++task->pass._counts.cleanupFar;
        lookupTotals[1].fetch_add(1, std::memory_order_relaxed);
        ReachCounter::KeepCleanupFar(map, *ReachCounter::LookupSubject(), *found);
        return false;
    }

    ++task->pass._counts.lookupCut;
    lookupTotals[0].fetch_add(1, std::memory_order_relaxed);
    return true;
}

// MC28: the checker files a far find's stack only when the lookup is not cut
bool ReachCounter::LookupIsCut(Map const& map, WorldObject const* found)
{
    ChunkPass::RunningTask const* task = nullptr;
    return FateOf(map, found, task) == LookupFate::Cut;
}

std::array<uint32, 2> ChunkPass::LookupTotals()
{
    return {lookupTotals[0].load(std::memory_order_relaxed), lookupTotals[1].load(std::memory_order_relaxed)};
}

void ChunkPass::FreeDeferredModels(Map& map)
{
    // RunPhases has joined every task: the list is the tail's alone, and no ray holds a model in it
    for (GameObjectModel* const model : map._modelsToFree)
    {
        if (_seed.kind == SeedKind::Model && model == _seed.oldModel)
            _seed.modelFreed = true;

        delete model;
    }

    map._modelsToFree.clear();
}

void ChunkPass::NoteScriptRun(Map const& map)
{
    if (RunningTask const* task = TaskOn(map))
        ++task->pass._counts.phaseScripts;
}

void ChunkPass::NoteRawSpawnStore(Map const& map)
{
    // Any map's store: a task may read another map's (a module's lookup by map id); counted on the task's pass
    RunningTask const* const task = runningTask;
    if (!task)
        return;

    ++task->pass._counts.phaseRawSpawnStore;

    // The getter's caller (frame 0 is this function, 1 the getter), logged once per caller as an offset into the
    // executable, so the code location resolves from its symbols: a core reader is a fault, a module's is MC14's
    std::uintptr_t caller = 0;
    std::uintptr_t base = 0;
#ifdef _WIN32
    void* raw[1] = {};
    if (CaptureStackBackTrace(2, 1, raw, nullptr) == 1)
        caller = reinterpret_cast<std::uintptr_t>(raw[0]);
    base = reinterpret_cast<std::uintptr_t>(GetModuleHandle(nullptr));
#endif
    static std::mutex loggedMutex;
    static std::array<std::uintptr_t, 32> logged{};
    static std::size_t loggedCount = 0;
    {
        std::lock_guard<std::mutex> const lock(loggedMutex);
        if (loggedCount == logged.size() ||
            std::find(logged.begin(), logged.begin() + loggedCount, caller) != logged.begin() + loggedCount)
            return;

        logged[loggedCount++] = caller;
    }

    LOG_ERROR("maps",
              "Map {}: a raw spawn-id store read inside a chunk task of map {} (phase {}, slot {}), caller "
              "exe+0x{:x}; readers inside an update use Map::GetCreaturesBySpawnId/GetGameObjectsBySpawnId (logged "
              "once per caller)",
              map.GetId(), task->map.GetId(), task->phase, task->slot, caller ? caller - base : 0);
}

static_assert(ChunkPass::BotSharedRows == ReachCounter::BotSharedCount);

void ChunkPass::NoteBotShared(std::size_t member)
{
    RunningTask const* const task = runningTask;
    if (!task || member >= BotSharedRows)
        return;

    ++task->pass._counts.botShared[member];
    if (member == ReachCounter::BotSharedContext)
        return;

    static std::array<std::atomic<bool>, BotSharedRows> logged{};
    if (logged[member].exchange(true, std::memory_order_relaxed))
        return;

    LOG_ERROR("maps",
              "Map {}: the bot module's structure {} (ReachCounter::BotShared) written inside a chunk task (phase {}, "
              "slot {}); it is kept to the world thread (logged once per structure)",
              task->map.GetId(), member, task->phase, task->slot);
}

void ReachCounter::RecordBotShared(BotShared member)
{
    ChunkPass::NoteBotShared(member);
}

void ChunkPass::ApplySerial(Map& map)
{
    // No task runs now: a load or a work item here runs at once and queues nothing. The queues are taken under the
    // list lock and run from the copy
    std::vector<GridLoad> loads;
    std::vector<std::function<void()>> works;
    {
        Map::ListGuard const guard(map);
        loads.swap(_gridLoads);
        works.swap(_work);
    }

    for (GridLoad const& load : loads)
        if (map._mapGridManager.LoadGrid(load.x, load.y))
            map.Balance();

    for (std::function<void()>& work : works)
        work();

    Map::ListGuard const guard(map);
    _spawns.clear();
    _poolSteps.clear();
}

bool ChunkPass::DefersSpawn(Map const& map, int cellX, int cellY)
{
    RunningTask const* const task = TaskOn(map);
    return task && (task->pass._handOverAll || !Grid::InWidened(cellX, cellY, task->chunk, task->pass._offset));
}

void ChunkPass::QueueSpawn(Map const& map, WorldObject const* object, std::function<void()> link)
{
    RunningTask const* const task = TaskOn(map);
    // Called after DefersSpawn only: outside a task the link runs at once
    if (!task)
    {
        link();
        return;
    }

    ChunkPass& pass = task->pass;
    ReachCounter::Shared(ReachCounter::SharedDeferredSpawn);
    Map::ListGuard const guard(map);
    std::size_t const index = pass._spawns.size();
    pass._spawns.push_back(object);
    ++pass._counts.deferredSpawns;
    pass.AppendWork(
        [&pass, mapOf = &map, index, link = std::move(link)]()
        {
            // Dropped when the object left the map before the tail (CancelSpawn): the pointer is not read
            {
                Map::ListGuard const guard(*mapOf);
                if (!pass._spawns[index])
                    return;

                pass._spawns[index] = nullptr;
            }

            link();
        });
}

bool ChunkPass::SpawnPending(Map const& map, WorldObject const* object)
{
    ChunkPass const* const pass = map._chunkPass.get();
    if (!pass)
        return false;

    Map::ListGuard const guard(map);
    return std::find(pass->_spawns.begin(), pass->_spawns.end(), object) != pass->_spawns.end();
}

bool ChunkPass::CancelSpawn(Map const& map, WorldObject const* object)
{
    ChunkPass* const pass = map._chunkPass.get();
    if (!pass)
        return false;

    Map::ListGuard const guard(map);
    auto const entry = std::find(pass->_spawns.begin(), pass->_spawns.end(), object);
    if (entry == pass->_spawns.end())
        return false;

    *entry = nullptr;
    return true;
}

bool ChunkPass::QueuePoolStep(Map const& map, PoolKind kind, uint32 id, std::function<void()> step)
{
    RunningTask const* const task = TaskOn(map);
    if (!task)
        return false;

    ChunkPass& pass = task->pass;
    PoolStep const key{kind, id};
    Map::ListGuard const guard(map);
    if (pass.HasPoolStep(key))
        return true;

    pass._poolSteps.push_back(key);
    pass.AppendWork(
        [&pass, key, step = std::move(step)]()
        {
            step();
            pass.NotePoolStepApplied(key);
        });
    return true;
}

bool ChunkPass::HasPoolStep(PoolStep step) const
{
    return std::find(_poolSteps.begin(), _poolSteps.end(), step) != _poolSteps.end();
}

void ChunkPass::NotePoolStepApplied(PoolStep step)
{
    if (_seed.kind == SeedKind::Pool && _seed.pool == step)
        _seed.applied = true;
}

void ChunkPass::NoteSerialWrite(Map const& map, SerialWrite write)
{
    static constexpr std::array<ReachCounter::SharedMember, 3> Members{
        ReachCounter::SharedPoolStep, ReachCounter::SharedSpawnGroup, ReachCounter::SharedZoneWideList};
    std::size_t const index = static_cast<std::size_t>(write);
    ReachCounter::Shared(Members[index]);
    if (RunningTask const* task = TaskOn(map))
        ++task->pass._counts.phaseWrites[index];
}

bool ChunkPass::ArmSeed(std::string const& kind, uint32 mapId, uint32 gridX, uint32 gridY)
{
    // "listlock" runs at once on this thread (MC12a): the list lock taken twice counts one nest, does not lock again
    // and is free after; the nest is taken back from the map's count, so the pass rows stay those of play
    if (kind == "listlock")
    {
        Map* const map = sMapMgr->FindBaseMap(mapId);
        if (!map)
            return false;

        uint32 nested = 0;
        {
            uint32 const before = map->_listLockNested.load(std::memory_order_relaxed);
            Map::ListGuard const outer(*map);
            Map::ListGuard const inner(*map);
            nested = map->_listLockNested.load(std::memory_order_relaxed) - before;
        }

        bool const free = map->_listLock.try_lock();
        if (free)
            map->_listLock.unlock();

        if (nested)
            map->_listLockNested.fetch_sub(1, std::memory_order_relaxed);

        std::lock_guard<std::mutex> lock(seedMutex);
        seedResult = Acore::StringFormat("listlock map {}: {} nest counted (expected 1), lock free after: {}", mapId,
                                         nested, free ? "yes" : "no");
        return true;
    }

    SeedKind seedKind = SeedKind::None;
    if (kind == "gridload" && gridX < MAX_NUMBER_OF_GRIDS && gridY < MAX_NUMBER_OF_GRIDS)
        seedKind = SeedKind::GridLoad;
    else if (kind == "script")
        seedKind = SeedKind::Script;
    else if (kind == "pool")
        seedKind = SeedKind::Pool;
    else if (kind == "spawn")
        seedKind = SeedKind::Spawn;
    else if (kind == "bones")
        seedKind = SeedKind::Bones;
    else if (kind == "store")
        seedKind = SeedKind::Store;
    else if (kind == "model")
        seedKind = SeedKind::Model;
    else if (kind == "farlink")
        seedKind = SeedKind::FarLink;
    else if (kind == "farsearch")
        seedKind = SeedKind::FarSearch;
    else if (kind == "navquery")
        seedKind = SeedKind::NavQuery;
    else if (kind == "navshared")
        seedKind = SeedKind::NavShared;
    else if (kind == "lookup")
        seedKind = SeedKind::Lookup;
    else if (kind == "farsight")
        seedKind = SeedKind::Farsight;
    else
        return false;

    std::lock_guard<std::mutex> lock(seedMutex);
    armedKind = static_cast<uint8>(seedKind);
    armedMap = mapId;
    armedGridX = static_cast<uint16>(gridX);
    armedGridY = static_cast<uint16>(gridY);
    seedResult = seedKind == SeedKind::GridLoad
                     ? Acore::StringFormat("armed gridload map {} grid {},{}", mapId, gridX, gridY)
                     : Acore::StringFormat("armed {} map {}", kind, mapId);
    seedArmed.store(true, std::memory_order_release);
    return true;
}

std::string ChunkPass::SeedResult()
{
    std::lock_guard<std::mutex> lock(seedMutex);
    return seedResult;
}

void ChunkPass::TakeSeed(Map& map)
{
    // The lookup seed's tail has asked: the head asks and reports
    if (_seed.kind == SeedKind::Lookup && _seed.tailProbed)
        LookupSeedHead(map);

    // A seed's state is written by the task that plants it: a pass with threads leaves it armed (MC15a)
    if (_threads > 1 || !seedArmed.load(std::memory_order_acquire))
        return;

    uint32 const mapId = map.GetId();
    std::lock_guard<std::mutex> lock(seedMutex);
    if (!seedArmed.load(std::memory_order_relaxed) || armedMap != mapId)
        return;

    _seed = Seed();
    _seed.kind = static_cast<SeedKind>(armedKind);
    _seed.mapId = mapId;
    _seed.gridX = armedGridX;
    _seed.gridY = armedGridY;
    seedArmed.store(false, std::memory_order_relaxed);
    if (_seed.kind != SeedKind::NavQuery && _seed.kind != SeedKind::NavShared)
        return;

    // MC32: the head (no phase open), so the accessor gives the map's own query, and so does the path made here
    _seed.mapQuery = map.GetMapCollisionData().GetMMapData().GetNavMeshQuery();
    seedPath.reset();
    if (_seed.kind != SeedKind::NavShared)
        return;

    for (auto itr = map.GetPlayers().begin(); itr != map.GetPlayers().end(); ++itr)
        if (Player* player = itr->GetSource(); player && player->IsInWorld())
        {
            _seed.pathSource = player;
            seedPath = std::make_unique<PathGenerator>(player);
            break;
        }
}

bool ChunkPass::HoldsSeedScript(Map const& map)
{
    ScriptInfo const* const script = &SeedScript();
    Map::ListGuard const guard(map);
    return std::any_of(map.m_scriptSchedule.begin(), map.m_scriptSchedule.end(),
                       [script](auto const& entry) { return entry.second.script == script; });
}

void ChunkPass::PlantSeed(Map& map, Slice const& slice)
{
    // One taken on one thread and not yet planted waits too: its tasks would write it from several threads
    if (_seed.kind == SeedKind::None || _threads > 1)
        return;

    if (_seed.phase >= 0)
    {
        ProbeStoreSeed(map);
        return;
    }

    RunningTask const* const task = TaskOn(map);
    if (!task)
        return;

    if (_seed.kind == SeedKind::GridLoad)
    {
        GridCoord const grid(_seed.gridX, _seed.gridY);
        _seed.loadedBefore = map.IsGridLoaded(grid);
        if (!_seed.loadedBefore)
        {
            map.EnsureGridLoaded(Cell(CellCoord(_seed.gridX * MAX_NUMBER_OF_CELLS, _seed.gridY * MAX_NUMBER_OF_CELLS)));
            _seed.queued = !map.IsGridLoaded(grid);
        }
    }
    else if (_seed.kind == SeedKind::Script)
    {
        auto const source = std::find_if(slice.players.begin(), slice.players.end(), [&map](Player* player)
                                         { return player->IsInWorld() && player->FindMap() == &map; });
        if (source == slice.players.end())
            return;

        map.ScriptCommandStart(SeedScript(), 0, *source, nullptr);
        _seed.queued = HoldsSeedScript(map);
    }
    else if (_seed.kind == SeedKind::Pool)
        _seed.queued = PlantPoolStep(map);
    else if (_seed.kind == SeedKind::Bones)
        _seed.queued = PlantBones(map, slice);
    else if (_seed.kind == SeedKind::Model)
    {
        // A task whose slice holds no game object with a model, or after another task took the seed, plants nothing
        if (!PlantModel(map, slice))
            return;
    }
    else if (_seed.kind == SeedKind::FarLink)
    {
        if (!PlantFarLink(map, task->chunk, slice))
            return;
    }
    else if (_seed.kind == SeedKind::FarSearch)
    {
        if (!PlantFarSearch(map, task->chunk, slice))
            return;
    }
    else if (_seed.kind == SeedKind::NavQuery || _seed.kind == SeedKind::NavShared)
    {
        if (!PlantNavQuery(map, slice))
            return;
    }
    else if (_seed.kind == SeedKind::Lookup)
    {
        if (!PlantLookup(map, task->chunk, slice))
            return;

        _seed.slot = task->slot;
    }
    else if (_seed.kind == SeedKind::Farsight)
    {
        if (!PlantFarsight(map, slice))
            return;
    }
    else
    {
        _seed.queued = PlantSpawn(map, task->chunk, slice);
        // store: the summoning task finds its creature by guid at once; the store itself holds it only at one slot
        if (_seed.kind == SeedKind::Store && !_seed.spawn.IsEmpty())
        {
            _seed.slot = task->slot;
            _seed.foundByTask = map.GetCreature(_seed.spawn) != nullptr;
            _seed.inStoreBefore = map.GetObjectsStore().Find<Creature>(_seed.spawn) != nullptr;
        }
    }

    _seed.phase = task->phase;
    _seed.chunk = task->chunk;
}

// The first pool member in the world on the map, a game object (a herb, a vein) before a creature: its step is asked
// inside the task, which queues it. True when it is queued
bool ChunkPass::PlantPoolStep(Map& map)
{
    // The task reads the spawn-id stores under the list lock (MC12e) and asks for the step after releasing it
    PoolStep member{};
    uint32 poolId = 0;
    {
        Map::ListGuard const guard(map);
        for (auto const& entry : map._gameobjectBySpawnIdStore)
        {
            if ((poolId = sPoolMgr->IsPartOfAPool<GameObject>(entry.first)))
            {
                member = {PoolKind::GameObject, entry.first};
                break;
            }
        }

        if (!poolId)
        {
            for (auto const& entry : map._creatureBySpawnIdStore)
            {
                if ((poolId = sPoolMgr->IsPartOfAPool<Creature>(entry.first)))
                {
                    member = {PoolKind::Creature, entry.first};
                    break;
                }
            }
        }
    }

    if (!poolId)
        return false;

    _seed.pool = member;
    _seed.poolId = poolId;
    if (member.kind == PoolKind::GameObject)
        sPoolMgr->UpdatePool<GameObject>(map.GetPoolData(), poolId, member.id);
    else
        sPoolMgr->UpdatePool<Creature>(map.GetPoolData(), poolId, member.id);

    return HasPoolStep(_seed.pool);
}

// The seed creature, summoned in the row of the task's first subject one cell beyond the widened area's far side (10
// cells outside the chunk; at the map's edge its near side). True when its cell link is queued
bool ChunkPass::PlantSpawn(Map& map, ChunkGrid::Chunk chunk, Slice const& slice)
{
    WorldObject const* const subject =
        slice.players.empty() ? slice.objects.front() : static_cast<WorldObject const*>(slice.players.front());
    ChunkGrid::Span x;
    ChunkGrid::Span y;
    WidenedArea(chunk, x, y);
    _seed.cellX = x.hi + 1 < ChunkGrid::MapCells ? x.hi + 1 : x.lo - 1;
    _seed.cellY = CellOf(*subject).y;
    // The middle of the search cell (Acore::ComputeCellCoord inverted)
    float const posX = (CENTER_GRID_CELL_ID - _seed.cellX - 0.5f) * SIZE_OF_GRID_CELL;
    float const posY = (CENTER_GRID_CELL_ID - _seed.cellY - 0.5f) * SIZE_OF_GRID_CELL;
    float posZ = map.GetHeight(subject->GetPhaseMask(), posX, posY, MAX_HEIGHT);
    if (posZ <= INVALID_HEIGHT)
        posZ = subject->GetPositionZ();

    TempSummon* const summon = map.SummonCreature(SeedCreature, Position(posX, posY, posZ, 0.0f), nullptr, SeedSpawnMs);
    if (!summon)
        return false;

    _seed.spawn = summon->GetGUID();
    _seed.foundBefore = FoundBySearch(*summon);
    return !summon->IsInGrid();
}

// MC21: a far-sight object put 2 yd beside the slice's first player, its caster, from inside the task; a later
// head lists it (AddObject) in the serial slice
bool ChunkPass::PlantFarsight(Map& map, Slice const& slice)
{
    auto const caster = std::find_if(slice.players.begin(), slice.players.end(), [&map](Player* player)
                                     { return player->IsInWorld() && player->FindMap() == &map; });
    if (caster == slice.players.end())
        return false;

    Position const at((*caster)->GetPositionX() + 2.0f, (*caster)->GetPositionY(), (*caster)->GetPositionZ());
    DynamicObject* const dynObject = new DynamicObject();
    if (!dynObject->CreateDynamicObject(map.GenerateLowGuid<HighGuid::DynamicObject>(), *caster, FarsightSeedSpell, at,
                                        0.0f, DYNAMIC_OBJECT_FARSIGHT_FOCUS))
    {
        delete dynObject;
        return false;
    }

    dynObject->SetDuration(FarsightSeedMs);
    _seed.spawn = dynObject->GetGUID();
    return true;
}

// MC21: "ok" once a tail finds the object in the serial slice (the serial loop updated it there just before), "gap"
// when it is gone or not there after FarsightSeedWaits tails; empty while it waits. The object is removed with the
// result
std::string ChunkPass::FarsightSeedResult(Map& map)
{
    DynamicObject* const dynObject = map.GetDynamicObject(_seed.spawn);
    bool const serial = dynObject && std::find(_serial.begin(), _serial.end(), dynObject) != _serial.end();
    if (dynObject && !serial && ++_seed.farsightWaits < FarsightSeedWaits)
        return {};

    if (dynObject)
        dynObject->Remove();

    return Acore::StringFormat("farsight map {}: {}, planted in phase {} (task {},{}), {} after {} tail(s)",
                               _seed.mapId, serial ? "ok" : "gap", _seed.phase, _seed.chunk.column, _seed.chunk.row,
                               !dynObject ? "gone"
                               : serial   ? "in the serial slice, updated there"
                                          : "not in the serial slice",
                               _seed.farsightWaits + 1);
}

// The lookup seed (MC16): the spawn seed's creature beyond the reach of the task's first subject and one summoned
// beside it; the task asks for both by guid as that subject, then for the far one while a sign-off holds the lookups
// whole. False when no task could plant it
bool ChunkPass::PlantLookup(Map& map, ChunkGrid::Chunk chunk, Slice const& slice)
{
    if (slice.players.empty() && slice.objects.empty())
        return false;

    WorldObject* const subject =
        slice.players.empty() ? slice.objects.front() : static_cast<WorldObject*>(slice.players.front());
    PlantSpawn(map, chunk, slice);
    TempSummon* const nearOne = map.SummonCreature(
        SeedCreature, Position(subject->GetPositionX() + 2.0f, subject->GetPositionY(), subject->GetPositionZ(), 0.0f),
        nullptr, SeedSpawnMs);
    Creature* const farOne = _seed.spawn.IsEmpty() ? nullptr : map.GetCreature(_seed.spawn);
    if (!nearOne || !farOne)
    {
        if (nearOne)
            nearOne->DespawnOrUnsummon();
        if (farOne)
            farOne->DespawnOrUnsummon();
        _seed.spawn.Clear();
        return false;
    }

    _seed.nearSpawn = nearOne->GetGUID();
    std::array<uint32, 2> const before = LookupTotals();
    {
        ReachCounter::Scope const reach(subject);
        _seed.nearFound = map.GetCreature(_seed.nearSpawn) != nullptr;
        _seed.farFound = map.GetCreature(_seed.spawn) != nullptr;
        ReachCounter::LookupWhole const whole;
        _seed.farWhole = map.GetCreature(_seed.spawn) != nullptr;
    }

    std::array<uint32, 2> const after = LookupTotals();
    _seed.lookupCuts = after[0] - before[0];
    _seed.cleanupFar = after[1] - before[1];
    return true;
}

bool ChunkPass::LookupSeedFinds(Map& map) const
{
    Creature const* const nearOne = map.GetCreature(_seed.nearSpawn);
    ReachCounter::Scope const reach(nearOne);
    return map.GetCreature(_seed.spawn) != nullptr;
}

void ChunkPass::LookupSeedHead(Map& map)
{
    bool const headFound = LookupSeedFinds(map);
    for (ObjectGuid const& guid : {_seed.spawn, _seed.nearSpawn})
        if (Creature* const summon = map.GetCreature(guid))
            summon->DespawnOrUnsummon();

    std::string const result = Acore::StringFormat(
        "lookup map {}: near {}, far {} in the task (lookup cuts +{}), far {} while signing off (cleanup far +{}); "
        "far {} in the head, {} in the tail (phase {}, slot {} of {}, task {},{})",
        _seed.mapId, _seed.nearFound ? "found" : "nothing", _seed.farFound ? "found" : "nothing", _seed.lookupCuts,
        _seed.farWhole ? "found" : "nothing", _seed.cleanupFar, headFound ? "found" : "nothing",
        _seed.tailFound ? "found" : "nothing", _seed.phase, _seed.slot, _slots, _seed.chunk.column, _seed.chunk.row);
    LOG_INFO("maps", "Map {} chunk seed: {}", map.GetId(), result);
    _seed = Seed();
    std::lock_guard<std::mutex> lock(seedMutex);
    seedResult = result;
}

// The farlink seed: the spawn seed's creature, linked at once into its cell 10 cells outside the widened area (the
// first one outside: 12 would lie in the same-phase neighbour's area too, and a chunk order at one task thread runs
// one task at a time, so the write races nothing); the checked write counts once. The tail's own link finds it
// linked, and FarSeedResult unlinks it by despawning it. False when no task could plant it
bool ChunkPass::PlantFarLink(Map& map, ChunkGrid::Chunk chunk, Slice const& slice)
{
    PlantSpawn(map, chunk, slice);
    Creature* const summon = _seed.spawn.IsEmpty() ? nullptr : map.GetCreature(_seed.spawn);
    if (!summon || summon->IsInGrid())
        return false;

    uint32 const before = _counts.cellWriteOutside;
    LinkSeedFar(map, summon, _seed.cellX, _seed.cellY);
    _seed.farCounted = _counts.cellWriteOutside - before;
    return true;
}

namespace
{
// A grid search that looks at nothing: its cell area is the counted thing
struct EmptyVisitor
{
    template <class T>
    void Visit(GridRefMgr<T>&)
    {
    }

    template <class T>
    void Visit(std::vector<T>&)
    {
    }
};
}  // namespace

// The farsearch seed: a grid search of a few yards, centred in the cell 10 cells outside the widened area (read only)
bool ChunkPass::PlantFarSearch(Map& map, ChunkGrid::Chunk chunk, Slice const& slice)
{
    WorldObject const* const subject =
        slice.players.empty() ? slice.objects.front() : static_cast<WorldObject const*>(slice.players.front());
    ChunkGrid::Span x;
    ChunkGrid::Span y;
    WidenedArea(chunk, x, y);
    _seed.cellX = x.hi + 1 < ChunkGrid::MapCells ? x.hi + 1 : x.lo - 1;
    _seed.cellY = CellOf(*subject).y;
    float const posX = (CENTER_GRID_CELL_ID - _seed.cellX - 0.5f) * SIZE_OF_GRID_CELL;
    float const posY = (CENTER_GRID_CELL_ID - _seed.cellY - 0.5f) * SIZE_OF_GRID_CELL;
    EmptyVisitor visitor;
    uint32 const before = _counts.searchOutside;
    Cell::VisitObjects(posX, posY, &map, visitor, 5.0f);
    _seed.farCounted = _counts.searchOutside - before;
    return true;
}

// The far seeds' line; the farlink creature is unlinked by its despawn now (the tail: no phase, no count)
std::string ChunkPass::FarSeedResult(Map& map) const
{
    bool const link = _seed.kind == SeedKind::FarLink;
    if (link)
        if (Creature* const summon = _seed.spawn.IsEmpty() ? nullptr : map.GetCreature(_seed.spawn))
            summon->DespawnOrUnsummon();

    return Acore::StringFormat("{} map {}: {} counted outside the widened area in phase {} (task {},{}), counter +{}",
                               link ? "farlink" : "farsearch", _seed.mapId, link ? "cell write" : "search", _seed.phase,
                               _seed.chunk.column, _seed.chunk.row, _seed.farCounted);
}

// The navquery seeds, inside a task. navquery: two asks of the accessor give one pointer, the thread's own, not the
// map's. navshared, in the task whose slice holds the path's source: under the seam every ask hands out the map's own
// query and is counted, so the calculation of the path made in the head counts only if it asks again (a kept query
// counts none); then one ask counts exactly 1. The seam's map query in a task is safe only at one task thread (test
// only). False while no task of the pass holds the source
bool ChunkPass::PlantNavQuery(Map& map, Slice const& slice)
{
    MMapData& mmap = map.GetMapCollisionData().GetMMapData();
    if (_seed.kind == SeedKind::NavQuery)
    {
        uint32 const made = _counts.navQueryMade;
        dtNavMeshQuery const* const first = mmap.GetNavMeshQuery();
        dtNavMeshQuery const* const second = mmap.GetNavMeshQuery();
        _seed.sameQuery = first && first == second;
        _seed.threadQuery = first && first != _seed.mapQuery;
        _seed.navMade = _counts.navQueryMade - made;
        _seed.threadMeshes = threadNavQueries.size();
        return true;
    }

    auto const source =
        std::find_if(slice.players.begin(), slice.players.end(), [this, &map](Player* player)
                     { return player == _seed.pathSource && player->IsInWorld() && player->FindMap() == &map; });
    if (!seedPath || source == slice.players.end())
        return false;

    navSharedSeam = true;
    uint32 const before = _counts.phaseSharedNavQuery;
    seedPath->CalculatePath((*source)->GetPositionX() + 5.0f, (*source)->GetPositionY() + 5.0f,
                            (*source)->GetPositionZ(), false);
    uint32 const afterPath = _counts.phaseSharedNavQuery;
    (void)mmap.GetNavMeshQuery();
    navSharedSeam = false;
    _seed.pathRan = true;
    _seed.sharedByPath = afterPath - before;
    _seed.sharedByAsk = _counts.phaseSharedNavQuery - afterPath;
    return true;
}

std::string ChunkPass::NavQuerySeedResult() const
{
    if (_seed.kind == SeedKind::NavQuery)
        return Acore::StringFormat(
            "navquery map {}: same pointer {}, {} the map's own, made +{}, the thread holds queries on {} meshes "
            "(phase {}, task {},{})",
            _seed.mapId, _seed.sameQuery ? "2/2" : "no", _seed.threadQuery ? "differs from" : "IS", _seed.navMade,
            _seed.threadMeshes, _seed.phase, _seed.chunk.column, _seed.chunk.row);

    return Acore::StringFormat(
        "navshared map {}: the path made in the head {} in phase {} (task {},{}): shared +{} (a kept query: +0), "
        "one ask: shared +{}",
        _seed.mapId, _seed.pathRan ? "calculated" : "not calculated", _seed.phase, _seed.chunk.column, _seed.chunk.row,
        _seed.sharedByPath, _seed.sharedByAsk);
}

// The bones seed's corpse: of a made-up owner, at the task's first subject, registered in the map's corpse lists but
// not in a cell, then turned into bones inside the task. True when the conversion is queued (the corpse is still
// registered right after the call)
bool ChunkPass::PlantBones(Map& map, Slice const& slice)
{
    static constexpr ObjectGuid::LowType SeedCorpseOwner = 0xFFFFFFF0;
    WorldObject const* const subject =
        slice.players.empty() ? slice.objects.front() : static_cast<WorldObject const*>(slice.players.front());
    _seed.corpseOwner = ObjectGuid::Create<HighGuid::Player>(SeedCorpseOwner);
    if (map.GetCorpseByPlayer(_seed.corpseOwner))
        return false;

    Corpse* const corpse = new Corpse(CORPSE_RESURRECTABLE_PVE);
    corpse->Create(SeedCorpseOwner);
    corpse->SetGuidValue(CORPSE_FIELD_OWNER, _seed.corpseOwner);
    corpse->Relocate(subject->GetPositionX(), subject->GetPositionY(), subject->GetPositionZ(), 0.0f);
    corpse->SetPhaseMask(subject->GetPhaseMask(), false);
    corpse->SetCellCoord(Acore::ComputeCellCoord(corpse->GetPositionX(), corpse->GetPositionY()));
    map.AddCorpse(corpse);
    map.ConvertCorpseToBones(_seed.corpseOwner);
    return map.GetCorpseByPlayer(_seed.corpseOwner) != nullptr;
}

// The first game object of the task's slice with a collision model (transports are in the serial slice) has its
// model replaced, as a display change does; the old one waits for the tail (queued). False when the slice has none
// or another task took the seed
bool ChunkPass::PlantModel(Map& map, Slice const& slice)
{
    auto const withModel = [](WorldObject* object)
    {
        GameObject const* const gameObject = object->ToGameObject();
        return gameObject && gameObject->IsInWorld() && gameObject->m_model && !gameObject->IsTransport();
    };
    auto const found = std::find_if(slice.objects.begin(), slice.objects.end(), withModel);
    if (found == slice.objects.end())
        return false;

    {
        Map::ListGuard const guard(map);
        if (_seed.modelTaken)
            return false;

        _seed.modelTaken = true;
    }

    GameObject* const gameObject = (*found)->ToGameObject();
    _seed.modelEntry = gameObject->GetEntry();
    _seed.oldModel = gameObject->m_model;
    // The display change's path (UpdateModel is protected): the same display id leaves the field as it is
    gameObject->SetDisplayId(gameObject->GetDisplayId());
    Map::ListGuard const guard(map);
    _seed.queued =
        std::find(map._modelsToFree.begin(), map._modelsToFree.end(), _seed.oldModel) != map._modelsToFree.end();
    return true;
}

// Whether the tail's start freed the old model of the seed's game object
std::string ChunkPass::ModelSeedResult() const
{
    if (_seed.phase < 0)
        return Acore::StringFormat("model map {}: no game object with a model on the map", _seed.mapId);

    char const* const old = _seed.modelFreed ? "freed in the tail"
                            : _seed.queued   ? "queued but left in the list"
                                             : "not queued (released at once)";
    return Acore::StringFormat("model map {}: game object {} replaced in phase {}, old model {} (task {},{})",
                               _seed.mapId, _seed.modelEntry, _seed.phase, old, _seed.chunk.column, _seed.chunk.row);
}

// Whether the tail turned the seed's corpse into bones; the bones (or a corpse left over) are removed then
std::string ChunkPass::BonesSeedResult(Map& map) const
{
    Corpse* const leftover = map.GetCorpseByPlayer(_seed.corpseOwner);
    std::vector<Corpse*> bonesList;
    {
        Map::ListGuard const guard(map);
        bonesList.assign(map._corpseBones.begin(), map._corpseBones.end());
    }

    ObjectGuid const owner = _seed.corpseOwner;
    auto const bones = std::find_if(bonesList.begin(), bonesList.end(),
                                    [owner](Corpse const* corpse) { return corpse->GetOwnerGUID() == owner; });
    bool const made = bones != bonesList.end();
    for (Corpse* const corpse : {made ? *bones : nullptr, leftover})
    {
        if (!corpse)
            continue;

        map.RemoveCorpse(corpse);
        delete corpse;
    }

    return Acore::StringFormat("bones map {}: {} in phase {}, {} in the tail (task {},{}; bones {})", _seed.mapId,
                               _seed.queued ? "queued" : "not queued", _seed.phase,
                               leftover ? "not applied" : "applied", _seed.chunk.column, _seed.chunk.row,
                               made ? "made and removed" : "not made");
}

// The store seed's probe: the first later task of the seed's phase that runs in another slot looks the creature up
void ChunkPass::ProbeStoreSeed(Map& map)
{
    if (_seed.kind != SeedKind::Store || _seed.nextProbed || _seed.spawn.IsEmpty())
        return;

    RunningTask const* const task = TaskOn(map);
    if (!task || task->phase != _seed.phase || task->slot == _seed.slot)
        return;

    _seed.nextProbed = true;
    _seed.foundByNext = map.GetCreature(_seed.spawn) != nullptr;
}

// Whether the store holds the store seed's creature after the barriers and the tail's start; then it is unsummoned
std::string ChunkPass::StoreSeedResult(Map& map) const
{
    if (_seed.spawn.IsEmpty())
        return Acore::StringFormat("store map {}: the summon failed in phase {}", _seed.mapId, _seed.phase);

    bool const inStoreAfter = map.GetObjectsStore().Find<Creature>(_seed.spawn) != nullptr;
    if (Creature* const summon = map.GetCreature(_seed.spawn))
        summon->DespawnOrUnsummon();

    char const* const next = !_seed.nextProbed   ? "no task of another slot in the phase"
                             : _seed.foundByNext ? "found by the next slot"
                                                 : "not found by the next slot";
    return Acore::StringFormat(
        "store map {}: {} by its task, {} the store before the barrier, {} after, {} (phase {}, "
        "slot {} of {}, task {},{})",
        _seed.mapId, _seed.foundByTask ? "found" : "not found", _seed.inStoreBefore ? "in" : "not in",
        inStoreAfter ? "in it" : "not in it", next, _seed.phase, _seed.slot, _slots, _seed.chunk.column,
        _seed.chunk.row);
}

// Whether the creature is in its cell and found by a grid search after the tail; then it is unsummoned
std::string ChunkPass::SpawnSeedResult(Map& map) const
{
    if (_seed.spawn.IsEmpty())
        return Acore::StringFormat("spawn map {}: the summon failed in phase {}", _seed.mapId, _seed.phase);

    Creature* const summon = map.GetCreature(_seed.spawn);
    bool const inCell = summon && summon->IsInGrid();
    bool const foundAfter = summon && FoundBySearch(*summon);
    if (summon)
        summon->DespawnOrUnsummon();

    return Acore::StringFormat(
        "spawn map {} cell {},{}: {} before the tail, {} after (queued in phase {}, task {},{}; grid search before: "
        "{}, after: {})",
        _seed.mapId, _seed.cellX, _seed.cellY, _seed.queued ? "not in its cell" : "in its cell",
        inCell ? "in its cell" : "not in its cell", _seed.phase, _seed.chunk.column, _seed.chunk.row,
        _seed.foundBefore ? "found" : "not found", foundAfter ? "found" : "not found");
}

void ChunkPass::ReportSeed(Map& map)
{
    // A model seed no task could plant reports so after its pass; the other kinds wait for a task that performs them
    if (_seed.kind == SeedKind::None || (_seed.phase < 0 && _seed.kind != SeedKind::Model))
        return;

    // The lookup seed asks in the tail once and reports from the next head (LookupSeedHead)
    if (_seed.kind == SeedKind::Lookup)
    {
        if (!_seed.tailProbed)
        {
            _seed.tailProbed = true;
            _seed.tailFound = LookupSeedFinds(map);
        }
        return;
    }

    bool const gridLoad = _seed.kind == SeedKind::GridLoad;
    std::string const what =
        gridLoad ? Acore::StringFormat("gridload map {} grid {},{}", _seed.mapId, _seed.gridX, _seed.gridY)
                 : Acore::StringFormat("script map {}", _seed.mapId);
    std::string result;
    if (_seed.kind == SeedKind::Spawn)
        result = SpawnSeedResult(map);
    else if (_seed.kind == SeedKind::Store)
        result = StoreSeedResult(map);
    else if (_seed.kind == SeedKind::Bones)
        result = BonesSeedResult(map);
    else if (_seed.kind == SeedKind::Model)
        result = ModelSeedResult();
    else if (_seed.kind == SeedKind::FarLink || _seed.kind == SeedKind::FarSearch)
        result = FarSeedResult(map);
    else if (_seed.kind == SeedKind::Farsight)
    {
        // The planting pass's head ran before the object was listed: a later tail reports
        result = FarsightSeedResult(map);
        if (result.empty())
            return;
    }
    else if (_seed.kind == SeedKind::NavQuery || _seed.kind == SeedKind::NavShared)
    {
        result = NavQuerySeedResult();
        seedPath.reset();
    }
    else if (_seed.kind == SeedKind::Pool && !_seed.pool.id)
        result = Acore::StringFormat("pool map {}: no pool member in the world in phase {}", _seed.mapId, _seed.phase);
    else if (_seed.kind == SeedKind::Pool)
        result = Acore::StringFormat("pool map {} {} {} (pool {}): {} in phase {}, {} in the tail (task {},{})",
                                     _seed.mapId, _seed.pool.kind == PoolKind::GameObject ? "gameobject" : "creature",
                                     _seed.pool.id, _seed.poolId, _seed.queued ? "queued" : "not queued", _seed.phase,
                                     _seed.applied ? "applied" : "not applied", _seed.chunk.column, _seed.chunk.row);
    else if (_seed.loadedBefore)
        result = Acore::StringFormat("{}: the grid was loaded already in phase {}, nothing queued", what, _seed.phase);
    else
    {
        bool const applied = gridLoad ? map.IsGridLoaded(GridCoord(_seed.gridX, _seed.gridY)) : !HoldsSeedScript(map);
        result = Acore::StringFormat("{}: {} in phase {}, {} in the tail (task {},{}{})", what,
                                     _seed.queued ? "queued" : "not queued", _seed.phase,
                                     applied ? "applied" : "not applied", _seed.chunk.column, _seed.chunk.row,
                                     gridLoad ? (applied ? "; grid loaded" : "; grid not loaded") : "");
    }

    LOG_INFO("maps", "Map {} chunk seed: {}", map.GetId(), result);
    _seed = Seed();
    std::lock_guard<std::mutex> lock(seedMutex);
    seedResult = result;
}

void ChunkPass::AddPlayerCell(WorldObject const& player)
{
    SearchCell const cell = CellOf(player);
    _playerCells.push_back({static_cast<uint16>(cell.x), static_cast<uint16>(cell.y), 1});
}

void ChunkPass::ChooseOffset()
{
    // One entry per occupied cell: the chooser's cost is per cell, not per player
    auto const byCell = [](ChunkGrid::CellLoad const& a, ChunkGrid::CellLoad const& b)
    { return a.y != b.y ? a.y < b.y : a.x < b.x; };
    std::sort(_playerCells.begin(), _playerCells.end(), byCell);
    std::size_t cells = 0;
    for (std::size_t i = 0; i < _playerCells.size(); ++i)
    {
        if (cells && _playerCells[cells - 1].x == _playerCells[i].x && _playerCells[cells - 1].y == _playerCells[i].y)
            _playerCells[cells - 1].players += _playerCells[i].players;
        else
            _playerCells[cells++] = _playerCells[i];
    }
    _playerCells.resize(cells);

    ChunkGrid::Choice const choice = Grid::Choose(_playerCells, _offset);
    _playerCells.clear();
    ++_offsetChoices;
    if (choice.offset != _offset)
    {
        ++_offsetChanges;
        // The chunks are other squares now: no chunk has a previous time
        std::fill(_previous.begin(), _previous.end(), TaskTime());
    }

    _offset = choice.offset;
    _offsetScore = choice.score;
}

void ChunkPass::BalanceCollision(Map& map)
{
    uint32 const before = BIHRebuildCount;
    map.Balance();
    _counts.collisionBalance = BIHRebuildCount - before;
}

void ChunkPass::BeginAssign(uint32 chunks, bool timed, bool recheck)
{
    _counts = Counts();
    std::fill(_current.begin(), _current.end(), TaskTime());
    _handOverAll = handOverAll.load(std::memory_order_relaxed);
    // MC15a: the threads one phase may use; each runs its tasks in a slot of its own, so a pass has at least one
    // slot per thread. The slots are a test switch, read once per pass on four maps (MC12c): a config read is no
    // cost here
    _threads = static_cast<uint8>(ChunkClaim::Threads(chunks, Map::MaxChunkSlots));
    uint32 const seam = slotsSeam.load(std::memory_order_relaxed);
    uint32 const slots = seam ? seam : sConfigMgr->GetOption<uint32>("MapUpdate.ChunkSlots", 1, false);
    _slots = static_cast<uint8>(std::clamp<uint32>(std::max<uint32>(slots, _threads), 1, Map::MaxChunkSlots));
    // MC15b: a burst of the task log begins on a recheck pass while the log is on and runs TaskLogBurst passes; the
    // log switched off or another latched Chunks (a reload) ends it
    bool const logOn = taskLog.load(std::memory_order_relaxed);
    if (!logOn || _burstChunks != chunks)
        _burstLeft = 0;
    if (logOn && recheck && !_burstLeft)
    {
        _burstLeft = TaskLogBurst;
        _burstChunks = chunks;
    }

    _timed = timed;
    _running.logging = _burstLeft != 0;
    _running.clocked = timed || _running.logging;
}

void ChunkPass::AddPlayer(Player* player)
{
    ++_counts.world;
    // A real client's player updates in the head (design 1.3); a headless session is a bot's, the module's test
    // player's or a real player's own bot's
    if (!player->GetSession()->IsHeadless())
    {
        ++_counts.real;
        return;
    }

    std::size_t const index = SliceIndexOf(*player);
    _slices[index].players.push_back(player);
    ++_current[index].subjects;
    ++_current[index].players;
}

void ChunkPass::AddObject(WorldObject* object)
{
    ++_counts.world;
    GameObject const* gameObject = object->ToGameObject();
    if ((gameObject && gameObject->IsTransport()) || UpdatesSerial(*object))
    {
        _serial.push_back(object);
        return;
    }

    std::size_t const index = SliceIndexOf(*object);
    _slices[index].objects.push_back(object);
    ++_current[index].subjects;
}

std::size_t ChunkPass::SliceIndexOf(WorldObject const& subject) const
{
    SearchCell const cell = CellOf(subject);
    return IndexOf(Grid::ChunkOf(cell.x, cell.y, _offset));
}

void ChunkPass::FinishTask(std::size_t index, std::chrono::steady_clock::duration elapsed)
{
    uint64 const ns = static_cast<uint64>(std::chrono::duration_cast<std::chrono::nanoseconds>(elapsed).count());
    _taskNs.fetch_add(ns, std::memory_order_relaxed);
    // One task per chunk in a pass: the entry is this task's alone
    _current[index].us = static_cast<uint32>(std::min<uint64>((ns + 500) / 1000, std::numeric_limits<uint32>::max()));
}

void ChunkPass::RunStoredPhases(Map& map)
{
    int const columns = Grid::ChunksPerAxis(_offset.x);
    int const rows = Grid::ChunksPerAxis(_offset.y);
    bool const threaded = _threads > 1;
    bool const clocked = _running.clocked;
    _running.sectionsOn = mapSectionStats.on;
    _inPhases = true;
    for (int phase = 0; phase < ChunkGrid::PhaseCount; ++phase)
    {
        // MC15b: chunk_phase_N, the order's build to the barrier
        std::chrono::steady_clock::time_point const phaseStart =
            _timed ? std::chrono::steady_clock::now() : std::chrono::steady_clock::time_point();
        // Grid::PhaseOf: column parity + 2 x row parity; the tasks in list order, by chunk row, then column. With
        // threads the largest go first (MC.24), so the last task to start is a short one
        _running.order.clear();
        for (int row = phase / 2; row < rows; row += 2)
        {
            for (int column = phase % 2; column < columns; column += 2)
            {
                std::size_t const index = IndexOf({column, row});
                Slice const& slice = _slices[index];
                if (slice.players.empty() && slice.objects.empty())
                    continue;

                uint64 const key = threaded ? ChunkClaim::Key(_previous[index].us, _previous[index].subjects,
                                                              _current[index].subjects, _nsPerSubject)
                                            : 0;
                _running.order.push_back({key, index});
            }
        }

        if (threaded)
            ChunkClaim::Sort(_running.order);

        _running.phase = phase;
        // MC15b: the wake and the task starts count from here; the publish orders these writes before any claim
        _running.woken.store(false, std::memory_order_relaxed);
        if (clocked)
            _running.published = std::chrono::steady_clock::now();
        std::size_t const tasks = _running.order.size();
        uint64 const sequence = _running.claims.Publish(tasks);
        // A ticket per thread beyond this one, each with a slot of its own; none without the pool
        std::size_t const tickets = ChunkClaim::Tickets(tasks, _threads);
        for (std::size_t slot = 1; slot <= tickets; ++slot)
            if (ScheduleChunkHelp(map, sequence, static_cast<uint8>(slot)))
                ++_counts.tickets;

        // This thread claims until none is left: with threads in slot 0, on one thread the slots in turn (MC12c).
        // Then it waits for the tasks other threads claimed; it never waits for a ticket to start
        std::size_t position = 0;
        while (_running.claims.Claim(sequence, position))
            RunTask(map, position, threaded ? 0 : static_cast<uint8>(position % _slots), false);

        // MC15b: this thread's wait from its last own task to the barrier's release, with threads only; the wake of
        // the first ticket that claimed (Wait orders its write before this read)
        bool const barrierTimed = clocked && threaded && tasks;
        std::chrono::steady_clock::time_point const ownEnd =
            barrierTimed ? std::chrono::steady_clock::now() : std::chrono::steady_clock::time_point();
        _running.claims.Wait();
        if (barrierTimed)
            _counts.barrierWait.Add(NsOf(std::chrono::steady_clock::now() - ownEnd));
        if (_running.woken.load(std::memory_order_relaxed))
            _counts.helperWake.Add(_running.wakeNs);
        if (_slots > 1)
            SlotBarrier(map);

        _counts.phaseChunks[phase] = static_cast<uint32>(tasks);
        if (_timed)
            mapSectionStats.sectionNs[MAP_SECTION_CHUNK_PHASE_0 + phase] +=
                NsOf(std::chrono::steady_clock::now() - phaseStart);
    }

    _inPhases = false;
}

void ChunkPass::RunTask(Map& map, std::size_t position, uint8 slot, bool helper)
{
    std::size_t const index = _running.order[position].index;
    Slice& slice = _slices[index];
    ChunkGrid::Chunk const chunk{static_cast<int>(index % Grid::MaxChunksPerAxis),
                                 static_cast<int>(index / Grid::MaxChunksPerAxis)};
    _counts.tasks += static_cast<uint32>(slice.players.size() + slice.objects.size());
    _slotsRan.fetch_or(1u << slot, std::memory_order_relaxed);
    if (helper)
        ++_counts.helperTasks;

    uint32 const rebuildsBefore = BIHRebuildCount;
    // MC15b: the task log's thread CPU time, read only while the pass logs
    bool const logging = _running.logging;
    uint64 cyclesStart = 0;
    bool const cycles = logging && ThreadCycles(cyclesStart);
    uint64 const tscStart = cycles ? Tsc() : 0;
    std::chrono::steady_clock::time_point const start = std::chrono::steady_clock::now();
    {
        RunningTask const running(*this, map, chunk, _running.phase, slot);
        _running.call(_running.task, chunk, slice);
    }
    std::chrono::steady_clock::time_point const end = std::chrono::steady_clock::now();
    FinishTask(index, end - start);
    if (logging)
    {
        // One task per chunk in a pass: the entry is this task's alone
        TaskTime& entry = _current[index];
        entry.startUs = UsOf(NsOf(start - _running.published));
        entry.phase = static_cast<uint8>(_running.phase);
        entry.slot = slot;
        uint64 const tscEnd = cycles ? Tsc() : 0;
        uint64 cyclesEnd = 0;
        if (cycles && ThreadCycles(cyclesEnd) && cyclesEnd >= cyclesStart && tscEnd > tscStart)
            entry.cpuUs = UsOf(static_cast<uint64>(static_cast<double>(cyclesEnd - cyclesStart) *
                                                   static_cast<double>(NsOf(end - start)) /
                                                   static_cast<double>(tscEnd - tscStart)));
    }
    // The coordinator counts its own over the phases (CountRebuilds)
    if (helper)
        _counts.phaseRebuilds += BIHRebuildCount - rebuildsBefore;

    slice.players.clear();
    slice.objects.clear();
    // Last: past it the coordinator may leave the barrier
    _running.claims.Finish();
}

void ChunkPass::Help(Map& map, uint64 sequence, uint8 slot)
{
    ChunkPass& pass = *map._chunkPass;
    std::size_t position = 0;
    if (!pass._running.claims.Claim(sequence, position))
    {
        pass._ticketsLate.fetch_add(1, std::memory_order_relaxed);
        return;
    }

    // MC15b, before the claimed task's Finish (past it the coordinator may leave): the ticket claimed, and the first
    // ticket of the phase to claim gives the phase's wake
    ++pass._counts.ticketsClaimed;
    if (pass._running.clocked && !pass._running.woken.exchange(true, std::memory_order_relaxed))
        pass._running.wakeNs = NsOf(std::chrono::steady_clock::now() - pass._running.published);

    // The helper's own scopes for the map (design 4.2): its perf rows and its reach rows merge as the map task's when
    // they end, which touches nothing of the pass; its laps move into its slot's sections task by task. The section
    // stats count blocks while the map's do
    LightweightPerf::MapScope const perf(map.GetId(), true);
    ReachCounter::TaskScope const reach(&map);
    bool const sectionsOn = mapSectionStats.on;
    mapSectionStats.on = pass._running.sectionsOn;
    do
    {
        pass.RunTask(map, position, slot, true);
    } while (pass._running.claims.Claim(sequence, position));

    mapSectionStats.on = sectionsOn;
}

bool ChunkPass::DefersModelMove(Map const& map)
{
    RunningTask const* const task = TaskOn(map);
    if (!task || task->pass._threads < 2)
        return false;

    ++task->pass._counts.modelMoveQueued;
    return true;
}

// An entry that MoveAll* would skip or only reset stays in the task; one it would relink goes to the tail unless the
// cell it is linked in and its position's cell both lie in the chunk's widened area
template <class T>
bool ChunkPass::RelinksOutside(Map const& map, T const& obj, ChunkGrid::Chunk chunk) const
{
    if (obj.FindMap() != &map || Map::MoveStateOf(obj) != MAP_OBJECT_CELL_MOVE_ACTIVE || !obj.IsInWorld())
        return false;

    // A spawn whose cell link waits for L2 (MC10b) has no cell to leave yet: it relinks in L5
    if (_handOverAll || !obj.IsInGrid())
        return true;

    SearchCell const from = CellOf(Map::CurrentCellOf(obj).GetCellCoord());
    SearchCell const to = CellOf(Acore::ComputeCellCoord(obj.GetPositionX(), obj.GetPositionY()));
    return !Grid::InWidened(from.x, from.y, chunk, _offset) || !Grid::InWidened(to.x, to.y, chunk, _offset);
}

// In list order: the kept entries close up, the others join the tail's list. The tasks share the tail's list: the
// entries leaving gather in this thread's list first and join it under the map's list lock (MC12c)
template <class T>
void ChunkPass::HandOver(Map const& map, ChunkGrid::Chunk chunk, std::vector<T*>& moves, std::vector<T*>& tail)
{
    static thread_local std::vector<T*> leaving;
    std::size_t kept = 0;
    for (T* obj : moves)
    {
        if (RelinksOutside(map, *obj, chunk))
            leaving.push_back(obj);
        else
            moves[kept++] = obj;
    }

    moves.resize(kept);
    if (leaving.empty())
        return;

    {
        Map::ListGuard const guard(map);
        tail.insert(tail.end(), leaving.begin(), leaving.end());
    }

    leaving.clear();
}

// The task's own slot's lists (MC12c); MoveAll* drain the same ones
void ChunkPass::Relink(Map& map, ChunkGrid::Chunk chunk)
{
    uint8 const slot = SlotOn(map);
    auto* const lists = slot ? &(*map._chunkSlotLists)[slot - 1] : nullptr;
    HandOver(map, chunk, lists ? lists->creaturesToMove : map._creaturesToMove, _creaturesTail);
    HandOver(map, chunk, lists ? lists->gameObjectsToMove : map._gameObjectsToMove, _gameObjectsTail);
    HandOver(map, chunk, lists ? lists->dynamicObjectsToMove : map._dynamicObjectsToMove, _dynamicObjectsTail);
    map.MoveAllCreaturesInMoveList();
    map.MoveAllGameObjectsInMoveList();
    map.MoveAllDynamicObjectsInMoveList();
}

namespace
{
// A noted unit by its guid, on this map; gone: nullptr
Unit* NotedUnit(Map& map, ObjectGuid const& guid)
{
    if (guid.IsPlayer())
        return ObjectAccessor::GetPlayer(&map, guid);
    if (guid.IsPet())
        return map.GetPet(guid);
    return map.GetCreature(guid);
}
}  // namespace

void ChunkPass::DrainCuts(Map& map)
{
    RunningTask const* const task = TaskOn(map);
    uint8 const slot = task ? task->slot : 0;
    std::vector<ObjectGuid>& notes = slot ? (*map._chunkSlotLists)[slot - 1].cellChanges : map._cellChanges;
    // A cut ends fights and follows, which moves nobody at once; a note it makes anyway waits for the next drain
    static thread_local std::vector<ObjectGuid> draining;
    draining.swap(notes);
    if (!task)
    {
        draining.insert(draining.end(), _cutsTail.begin(), _cutsTail.end());
        _cutsTail.clear();
    }

    if (draining.empty())
        return;

    std::sort(draining.begin(), draining.end());
    draining.erase(std::unique(draining.begin(), draining.end()), draining.end());
    ReachCounter::LinkTally tally;
    for (ObjectGuid const& guid : draining)
    {
        Unit* const unit = NotedUnit(map, guid);
        if (!unit || !unit->IsInWorld() || unit->FindMap() != &map)
            continue;

        tally.kept = 0;
        ReachCounter::Census(*unit, ReachCounter::LinkAction::Cut, tally);
        if (tally.kept && task)
        {
            Map::ListGuard const guard(map);
            _cutsTail.push_back(guid);
            ++_counts.cutTail;
        }
    }

    draining.clear();
    static_assert(CutFamilies == LightweightPerf::LinkFamilyCount && CutFamilies == ReachCounter::LinkFamilyMax);
    for (std::size_t family = 0; family < CutFamilies; ++family)
        if (tally.distant[family])
            _counts.cut[family] += tally.distant[family];
}

bool ChunkPass::CutsInTask(WorldObject const& object)
{
    Map const* const map = object.FindMap();
    RunningTask const* const task = map ? TaskOn(*map) : nullptr;
    if (!task)
        return true;

    if (task->pass._handOverAll)
        return false;

    SearchCell const cell = CellOf(object);
    return Grid::InWidened(cell.x, cell.y, task->chunk, task->pass._offset);
}

// Unit::ExecuteDelayedUnitRelocationEvent reads around the unit's own position only without shared vision and, for a
// player, with itself as the seer, no far sight and no cinematic (MC9e review); a player's refresh also loads the
// grids in its range (Map::LoadGridsInRange), so one with an unloaded grid there refreshes in the tail, after L2
bool ChunkPass::RefreshesInTask(Map const& map, Unit const& unit, ChunkGrid::Chunk chunk) const
{
    if (_handOverAll || unit.FindMap() != &map || unit.HasSharedVision())
        return false;

    SearchCell const cell = CellOf(Acore::ComputeCellCoord(unit.GetPositionX(), unit.GetPositionY()));
    if (!Grid::AtMostOutside(cell.x, cell.y, chunk, _offset, RefreshCells))
        return false;

    Player const* const player = unit.ToPlayer();
    if (!player)
        return true;

    if (player->GetSeer() != player || player->GetFarSightDistance() || player->GetCinematicMgr().IsOnCinematic())
        return false;

    return GridsLoadedAround(map, *player);
}

// As Map::LoadGridsInRange(*player, MAX_VISIBILITY_DISTANCE), by grid (at most 2 x 2: the radius is below a grid)
bool ChunkPass::GridsLoadedAround(Map const& map, WorldObject const& player)
{
    if (map._mapGridManager.IsGridsFullyLoaded())
        return true;

    float const x = player.GetPositionX();
    float const y = player.GetPositionY();
    if (!Acore::ComputeCellCoord(x, y).IsCoordValid())
        return true;

    CellArea const area = Cell::CalculateCellArea(x, y, MAX_VISIBILITY_DISTANCE);
    if (!area)
        return true;

    for (uint32 gridX = area.low_bound.x_coord / MAX_NUMBER_OF_CELLS;
         gridX <= area.high_bound.x_coord / MAX_NUMBER_OF_CELLS; ++gridX)
        for (uint32 gridY = area.low_bound.y_coord / MAX_NUMBER_OF_CELLS;
             gridY <= area.high_bound.y_coord / MAX_NUMBER_OF_CELLS; ++gridY)
            if (!map.IsGridLoaded(GridCoord(gridX, gridY)))
                return false;

    return true;
}

void ChunkPass::RefreshVisibility(Map& map, ChunkGrid::Chunk chunk, bool sample)
{
    // The task's own slot's set (MC12c)
    uint8 const slot = SlotOn(map);
    std::unordered_set<Unit*>& queued =
        slot ? (*map._chunkSlotLists)[slot - 1].objectsForDelayedVisibility : map.i_objectsForDelayedVisibility;
    if (queued.empty())
        return;

    // The set is drained before a refresh runs, so nothing writes it while it is read. This thread's share and the
    // tail's gather in its own lists; the tail's joins the pass's list under the map's list lock
    static thread_local std::vector<Unit*> refresh;
    static thread_local std::vector<Unit*> leaving;
    for (Unit* unit : queued)
    {
        if (RefreshesInTask(map, *unit, chunk))
            refresh.push_back(unit);
        else
            leaving.push_back(unit);
    }

    queued.clear();
    if (!leaving.empty())
    {
        {
            Map::ListGuard const guard(map);
            _visibilityTail.insert(_visibilityTail.end(), leaving.begin(), leaving.end());
        }

        leaving.clear();
    }

    // As HandleDelayedVisibility, with SampleDelayedVisibility's scope on the sample pass
    for (Unit* unit : refresh)
    {
        LightweightPerf::VisibilityScope scope(sample, unit->IsPlayer());
        ReachCounter::Scope reach(unit);
        unit->ExecuteDelayedUnitRelocationEvent();
    }

    refresh.clear();
}

void ChunkPass::SlotBarrier(Map& map)
{
    for (uint8 slot = 1; slot < _slots; ++slot)
    {
        auto& lists = (*map._chunkSlotLists)[slot - 1];
        if (!lists.creaturesToMove.empty() || !lists.gameObjectsToMove.empty() || !lists.dynamicObjectsToMove.empty() ||
            !lists.objectsForDelayedVisibility.empty())
        {
            // An entry queued after its task's drain: the tail handles it, after what the tasks handed over
            ++_counts.slotsLeft;
            {
                Map::ListGuard const guard(map);
                _creaturesTail.insert(_creaturesTail.end(), lists.creaturesToMove.begin(), lists.creaturesToMove.end());
                _gameObjectsTail.insert(_gameObjectsTail.end(), lists.gameObjectsToMove.begin(),
                                        lists.gameObjectsToMove.end());
                _dynamicObjectsTail.insert(_dynamicObjectsTail.end(), lists.dynamicObjectsToMove.begin(),
                                           lists.dynamicObjectsToMove.end());
                _visibilityTail.insert(_visibilityTail.end(), lists.objectsForDelayedVisibility.begin(),
                                       lists.objectsForDelayedVisibility.end());
            }

            lists.creaturesToMove.clear();
            lists.gameObjectsToMove.clear();
            lists.dynamicObjectsToMove.clear();
            lists.objectsForDelayedVisibility.clear();
        }

        // MC17a: a note made after its task's drain is cut in the tail
        if (!lists.cellChanges.empty())
        {
            {
                Map::ListGuard const guard(map);
                _cutsTail.insert(_cutsTail.end(), lists.cellChanges.begin(), lists.cellChanges.end());
            }
            lists.cellChanges.clear();
        }

        MergeSlotSections(_slotSections[slot - 1]);
        ReachCounter::MergeSlot(slot);
    }

    // MC17b (MC17a review NOTE 1): slot 0's notes made after its task's drain too, so they are cut in the tail and
    // never by the next phase's slot-0 task of another chunk
    if (!map._cellChanges.empty())
    {
        {
            Map::ListGuard const guard(map);
            _cutsTail.insert(_cutsTail.end(), map._cellChanges.begin(), map._cellChanges.end());
        }
        map._cellChanges.clear();
    }

    // MC12d: the phase's object store changes, slot 0's included, reach the store; the next phase's tasks see them
    map.ApplyChunkSlotStores();
}

void ChunkPass::HandBack(Map& map)
{
    _counts.relinkTail =
        static_cast<uint32>(_creaturesTail.size() + _gameObjectsTail.size() + _dynamicObjectsTail.size());
    _counts.visibilityTail = static_cast<uint32>(_visibilityTail.size());
    // Ahead of what the tail queued itself, in the order the entries were added
    map._creaturesToMove.insert(map._creaturesToMove.begin(), _creaturesTail.begin(), _creaturesTail.end());
    map._gameObjectsToMove.insert(map._gameObjectsToMove.begin(), _gameObjectsTail.begin(), _gameObjectsTail.end());
    map._dynamicObjectsToMove.insert(map._dynamicObjectsToMove.begin(), _dynamicObjectsTail.begin(),
                                     _dynamicObjectsTail.end());
    map.i_objectsForDelayedVisibility.insert(_visibilityTail.begin(), _visibilityTail.end());
    _creaturesTail.clear();
    _gameObjectsTail.clear();
    _dynamicObjectsTail.clear();
    _visibilityTail.clear();
}

void ChunkPass::EndPass(Map const& map)
{
    uint32 const mapId = map.GetId();
    _counts.serial = static_cast<uint32>(_serial.size());
    _serial.clear();
    ++_passes;
    // MC15a: a ticket that comes after this pass counts in the next one
    _counts.ticketsLate = _ticketsLate.exchange(0, std::memory_order_relaxed);
    _lastSlotsRan = _slotsRan.exchange(0, std::memory_order_relaxed);

    uint32 const tasks = _counts.tasks;
    bool const mismatch = tasks + _counts.serial + _counts.real != _counts.world;
    if (mismatch)
    {
        ++_mismatches;
        // Logged at the map's 1st, 2nd, 4th, 8th ... mismatch
        if (!(_mismatches & (_mismatches - 1)))
            LOG_ERROR("maps",
                      "Map {} chunk pass: {} subjects in the world, {} in tasks + {} serial + {} real clients "
                      "({} mismatches in {} passes)",
                      mapId, _counts.world, tasks, _counts.serial, _counts.real, _mismatches, _passes);
    }

    // L2 ran the queue and no task has run since (design 2.1)
    if (!_gridLoads.empty() || !_work.empty())
        LOG_ERROR("maps", "Map {} chunk pass: {} grid loads and {} calls still queued after the tail", mapId,
                  _gridLoads.size(), _work.size());

    // A call on every chunked pass in each row, so "0" is told apart from "no chunked pass"
    static_assert(LightweightPerf::ChunkModelMoveQueued == LightweightPerf::ChunkMismatch + 36);
    std::array<LightweightPerf::Row, 37> rows{};
    rows[0].Add(mismatch ? 1 : 0);
    rows[1].Add(_counts.playersLeft);
    rows[2].Add(_counts.relinkTail);
    rows[3].Add(_counts.visibilityTail);
    rows[4].Add(_counts.serialQueued);
    rows[5].Add(_counts.phaseGridLoads);
    rows[6].Add(_counts.phaseScripts);
    rows[7].Add(_counts.phaseWrites[static_cast<std::size_t>(SerialWrite::PoolStep)]);
    rows[8].Add(_counts.phaseWrites[static_cast<std::size_t>(SerialWrite::SpawnGroup)]);
    rows[9].Add(_counts.phaseWrites[static_cast<std::size_t>(SerialWrite::ZoneWide)]);
    rows[10].Add(_counts.deferredSpawns);
    rows[11].Add(_counts.collisionBalance);
    rows[12].Add(_counts.phaseRebuilds);
    rows[13].Add(_counts.serialRebuilds);
    // The nests since the last chunked pass, on any thread (MC12a); the slots left at a barrier (MC12c); the store
    // entries the slots' tables gave (MC12d); the grids created in a task (MC12f); the raw spawn-id store reads in a
    // task (MC12e); the models freed in the tail (MC12g); the reach counter's two checks (MC12h); the Detour queries
    // made for a task's thread and the map's own handed out in a task (MC32); the far relocations in a task (MC19);
    // the lookups by id a task's subject made of a far object, cut and found while signing off (MC16)
    rows[14].Add(map._listLockNested.exchange(0, std::memory_order_relaxed));
    rows[15].Add(_counts.slotsLeft);
    rows[16].Add(_counts.storeSlot);
    constexpr std::size_t gridCreated = LightweightPerf::ChunkPhaseGridCreated - LightweightPerf::ChunkMismatch;
    constexpr std::size_t rawSpawnStore = LightweightPerf::ChunkPhaseRawSpawnStore - LightweightPerf::ChunkMismatch;
    constexpr std::size_t modelDeferred = LightweightPerf::ChunkModelDeferred - LightweightPerf::ChunkMismatch;
    constexpr std::size_t cellWrite = LightweightPerf::ChunkCellWriteOutside - LightweightPerf::ChunkMismatch;
    constexpr std::size_t searchOutside = LightweightPerf::ChunkSearchOutside - LightweightPerf::ChunkMismatch;
    constexpr std::size_t farRelocation = LightweightPerf::ChunkFarRelocation - LightweightPerf::ChunkMismatch;
    constexpr std::size_t lookupCut = LightweightPerf::ChunkLookupCut - LightweightPerf::ChunkMismatch;
    constexpr std::size_t sharedNavQuery = LightweightPerf::ChunkPhaseSharedNavQuery - LightweightPerf::ChunkMismatch;
    constexpr std::size_t navQueryMade = LightweightPerf::ChunkNavQueryMade - LightweightPerf::ChunkMismatch;
    // MC14: the bot module's structures written in a task, one row each from ChunkBotSharedAiMap on
    constexpr std::size_t botShared = LightweightPerf::ChunkBotSharedAiMap - LightweightPerf::ChunkMismatch;
    // MC15a: the tasks helpers ran, the tickets pushed, the late ones taken above, the model moves left to the tail
    constexpr std::size_t helperTasks = LightweightPerf::ChunkHelperTasks - LightweightPerf::ChunkMismatch;
    rows[gridCreated].Add(_counts.phaseGridCreated);
    rows[rawSpawnStore].Add(_counts.phaseRawSpawnStore);
    rows[modelDeferred].Add(_counts.modelDeferred);
    rows[cellWrite].Add(_counts.cellWriteOutside);
    rows[searchOutside].Add(_counts.searchOutside);
    rows[farRelocation].Add(_counts.farRelocation);
    rows[lookupCut].Add(_counts.lookupCut);
    rows[lookupCut + 1].Add(_counts.cleanupFar);
    rows[sharedNavQuery].Add(_counts.phaseSharedNavQuery);
    rows[navQueryMade].Add(_counts.navQueryMade);
    for (std::size_t member = 0; member < BotSharedRows; ++member)
        rows[botShared + member].Add(_counts.botShared[member]);

    rows[helperTasks].Add(_counts.helperTasks);
    rows[helperTasks + 1].Add(_counts.tickets);
    rows[helperTasks + 2].Add(_counts.ticketsLate);
    rows[helperTasks + 3].Add(_counts.modelMoveQueued);
    LightweightPerf::MergeMapRows(mapId, LightweightPerf::ChunkMismatch, rows.data(), rows.size());

    // MC15b: the tickets that claimed a task (a call per chunked pass), then the waits: calls = waits, total and
    // maximum in ns. A wait row without a wait is left out of a take: at one thread none has one
    static_assert(LightweightPerf::ChunkPassMutexWait == LightweightPerf::ChunkTicketsClaimed + 4);
    std::array<LightweightPerf::Row, 5> waits{};
    waits[0].Add(_counts.ticketsClaimed);
    auto const fill = [](LightweightPerf::Row& row, uint64 calls, uint64 total, uint64 maximum)
    {
        row.calls = calls;
        row.total = total;
        row.maximum = maximum;
    };
    fill(waits[1], _counts.barrierWait.calls, _counts.barrierWait.total, _counts.barrierWait.maximum);
    fill(waits[2], _counts.helperWake.calls, _counts.helperWake.total, _counts.helperWake.maximum);
    uint64 calls = 0;
    uint64 total = 0;
    uint64 maximum = 0;
    _listLockWaits.Drain(calls, total, maximum);
    fill(waits[3], calls, total, maximum);
    _running.claims.DrainWaits(calls, total, maximum);
    fill(waits[4], calls, total, maximum);
    LightweightPerf::MergeMapRows(mapId, LightweightPerf::ChunkTicketsClaimed, waits.data(), waits.size());

    // MC17a: the far links the drains cut, per named link family, and the units cut in the tail
    std::array<LightweightPerf::Row, CutFamilies> cuts{};
    for (std::size_t family = 0; family < CutFamilies; ++family)
        if (ReachCounter::LinkFamilyName(family))
            cuts[family].Add(_counts.cut[family]);
    LightweightPerf::MergeMapRows(mapId, LightweightPerf::CutRows, cuts.data(), cuts.size());
    LightweightPerf::Row cutTail;
    cutTail.Add(_counts.cutTail);
    LightweightPerf::MergeMapRows(mapId, LightweightPerf::ChunkCutTail, &cutTail, 1);
    // MC23: the game events the tasks queued for the serial step
    LightweightPerf::Row eventSerial;
    eventSerial.Add(_counts.eventSerial);
    LightweightPerf::MergeMapRows(mapId, LightweightPerf::ChunkEventSerial, &eventSerial, 1);
    // MC20: the writes to a player out of a task, queued for the serial step and made in the task
    LightweightPerf::Row farOfferSerial;
    farOfferSerial.Add(_counts.farOfferSerial);
    LightweightPerf::MergeMapRows(mapId, LightweightPerf::ChunkFarOfferSerial, &farOfferSerial, 1);
    LightweightPerf::Row farWrite;
    farWrite.Add(_counts.farWrite);
    LightweightPerf::MergeMapRows(mapId, LightweightPerf::ChunkFarWrite, &farWrite, 1);
    // MCL6: the fights across the reach refused or cut in the serial step, and the fight writes a task made outside
    // its widened area (expected 0)
    std::array<LightweightPerf::Row, 2> farFights{};
    farFights[0].Add(_counts.farFight);
    farFights[1].Add(_counts.farFightWrite);
    LightweightPerf::MergeMapRows(mapId, LightweightPerf::ChunkFarFight, farFights.data(), farFights.size());

    // MC15b: a burst's pass logs its tasks
    if (_burstLeft)
    {
        WriteTaskLog(mapId);
        --_burstLeft;
    }

    // MC.24: the mean over this pass's tasks, then this pass is the previous one
    if (tasks)
        _nsPerSubject = static_cast<double>(_taskNs.exchange(0, std::memory_order_relaxed)) / tasks;
    else
        _taskNs.store(0, std::memory_order_relaxed);

    _current.swap(_previous);
}

void ChunkPass::VoidTimes()
{
    std::fill(_previous.begin(), _previous.end(), TaskTime());
    _nsPerSubject = 0;
    // A burst's passes follow each other: one cut by passes in list order ends
    _burstLeft = 0;
}

void ChunkPass::CloseTail()
{
    if (_timed)
        mapSectionStats.sectionNs[MAP_SECTION_CHUNK_TAIL] += NsOf(std::chrono::steady_clock::now() - _tailStart);
}

// One line per task of the pass, in chunk order; the first write of the process makes the file anew with its header
void ChunkPass::WriteTaskLog(uint32 mapId) const
{
    std::string text;
    for (std::size_t index = 0; index < _current.size(); ++index)
    {
        TaskTime const& time = _current[index];
        if (!time.subjects)
            continue;

        text += Acore::StringFormat("{},{},{},{},{},{},{},{},{},{},{},{},{},{}\n", mapId, _passes, _burstChunks,
                                    _offset.x, _offset.y, time.phase, index % Grid::MaxChunksPerAxis,
                                    index / Grid::MaxChunksPerAxis, time.slot, time.subjects, time.players,
                                    time.startUs, time.us, time.cpuUs);
    }

    std::lock_guard<std::mutex> const guard(taskLogMutex);
    std::ofstream file(sLog->GetLogsDir() + "chunk-tasks.csv", taskLogOpened ? std::ios::app : std::ios::trunc);
    if (!file)
        return;

    if (!taskLogOpened)
        file << "map,pass,chunks,offset_x,offset_y,phase,column,row,slot,subjects,bots,start_us,wall_us,cpu_us\n";
    file << text;
    taskLogOpened = true;
}

std::string ChunkPass::Status() const
{
    std::size_t longest = _previous.size();
    for (std::size_t i = 0; i < _previous.size(); ++i)
        if (_previous[i].subjects && (longest == _previous.size() || _previous[i].us > _previous[longest].us))
            longest = i;

    std::string task = "none";
    if (longest < _previous.size())
    {
        TaskTime const& time = _previous[longest];
        task = Acore::StringFormat("{},{} us {} subjects {} players {}", longest % Grid::MaxChunksPerAxis,
                                   longest / Grid::MaxChunksPerAxis, time.us, time.subjects, time.players);
    }

    // MC15a: the slots that ran a task in the last pass name its threads (0 the map's own, k the ticket of slot k)
    std::string ran;
    for (uint8 slot = 0; slot < MaxSlots; ++slot)
        if (_lastSlotsRan & (1u << slot))
            ran += Acore::StringFormat("{}{}", ran.empty() ? "" : ",", slot);

    return Acore::StringFormat(
        " offset {},{} chosen {} changed {} score {} | passes {} slots {} | threads {} ran in slots {} tickets {} late "
        "{} helper tasks {}{} | chunks per phase {}/{}/{}/{} | slices {} serial {} real {} world {} | mismatches {} | "
        "longest task {} | far fights {} written in a task {}",
        _offset.x, _offset.y, _offsetChoices, _offsetChanges, _offsetScore, _passes, _slots, _threads,
        ran.empty() ? "none" : ran, _counts.tickets, _counts.ticketsLate, static_cast<uint32>(_counts.helperTasks),
        _threads > 1 ? " (seeds wait for one thread)" : "", _counts.phaseChunks[0], _counts.phaseChunks[1],
        _counts.phaseChunks[2], _counts.phaseChunks[3], static_cast<uint32>(_counts.tasks), _counts.serial,
        _counts.real, _counts.world, _mismatches, task, farFightTotals[0].load(std::memory_order_relaxed),
        farFightTotals[1].load(std::memory_order_relaxed));
}

void ChunkPass::TaskLines(uint32 mapId, std::vector<std::string>& lines) const
{
    std::size_t const first = lines.size();
    lines.emplace_back();
    uint32 tasks = 0;
    uint64 subjects = 0;
    uint64 players = 0;
    uint64 us = 0;
    for (int row = 0; row < Grid::MaxChunksPerAxis; ++row)
    {
        std::string line;
        for (int column = 0; column < Grid::MaxChunksPerAxis; ++column)
        {
            TaskTime const& time = _previous[IndexOf({column, row})];
            if (!time.subjects)
                continue;

            ++tasks;
            subjects += time.subjects;
            players += time.players;
            us += time.us;
            line += Acore::StringFormat(" {}:{}/{}/{}", column, time.subjects, time.players, time.us);
        }

        if (!line.empty())
            lines.push_back(Acore::StringFormat("map {} row {} |{}", mapId, row, line));
    }

    lines[first] = Acore::StringFormat("map {} offset {},{} tasks {} subjects {} players {} us {} ns per subject {}",
                                       mapId, _offset.x, _offset.y, tasks, subjects, players, us,
                                       static_cast<uint64>(_nsPerSubject + 0.5));
}

ChunkPass const* ChunkPass::Of(Map const& map) { return map._chunkPass.get(); }

void ChunkPass::SetHandOverAll(bool all) { handOverAll.store(all, std::memory_order_relaxed); }

void ChunkPass::SetSlots(uint32 slots)
{
    slotsSeam.store(std::min<uint32>(slots, Map::MaxChunkSlots), std::memory_order_relaxed);
}

uint32 ChunkPass::SlotsSeam() { return slotsSeam.load(std::memory_order_relaxed); }

void ChunkPass::SetTaskLog(bool on) { taskLog.store(on, std::memory_order_relaxed); }

// Design 1.2: the head (H1 to H9), the phases (P-a to P-e), the tail (L1, L3 to L8, the recheck's removal as a sweep
// in L6). The serial sections are UpdateWhole's, shared through ChunkPass's static helpers (Map.cpp).
// MC12f (design 2.5, U1): every grid of the map with its terrain, collision and nav tiles and its 64 cells, once, in
// the head of the map's first chunked pass, so no phase creates any of them. A grid's objects still load on demand
// (in the tail inside a pass, MC10a). The status line names the grids and the time
void Map::CreateGridsUpFront()
{
    auto const start = std::chrono::steady_clock::now();
    uint32 created = 0;
    uint32 withTerrain = 0;
    for (uint16 x = 0; x < MAX_NUMBER_OF_GRIDS; ++x)
        for (uint16 y = 0; y < MAX_NUMBER_OF_GRIDS; ++y)
        {
            if (!_mapGridManager.IsGridCreated(x, y))
            {
                EnsureGridCreated(GridCoord(x, y));
                ++created;
            }

            MapGridType* const grid = _mapGridManager.GetGrid(x, y);
            grid->CreateAllCells();
            if (grid->GetTerrainData())
                ++withTerrain;
        }

    _gridsCreatedUpFront = created;
    auto const elapsed = std::chrono::steady_clock::now() - start;
    _gridsUpFrontMs = uint32(std::chrono::duration_cast<std::chrono::milliseconds>(elapsed).count());
    LOG_INFO("maps", "Map {} chunk order: {} grids created up front ({} of {} with terrain), all cells, in {} ms",
             GetId(), created, withTerrain, MAX_NUMBER_OF_GRIDS * MAX_NUMBER_OF_GRIDS, _gridsUpFrontMs);
}

// MC12g: inside one of this map's chunk tasks a ray of another task may hold the model, so it waits for the tail
// (ChunkPass::FreeDeferredModels); elsewhere (the head, the tail, a map updated whole) it is freed at once
void Map::FreeModelDeferred(GameObjectModel* model)
{
    if (!model)
        return;

    if (!ChunkPass::TaskOn(*this))
    {
        delete model;
        return;
    }

    ListGuard const guard(*this);
    _modelsToFree.push_back(model);
    ChunkPass::NoteModelDeferred(*this);
}

void Map::UpdateChunked(uint32 const t_diff, uint32 const s_diff)
{
    // MC15b: chunk_head starts here (one clock read a pass; the pass's timing is known only after OpenPass)
    std::chrono::steady_clock::time_point const passStart = std::chrono::steady_clock::now();
    // The pass state is made once per map, at its first chunked pass: the grids are created with it, in the head
    if (!_chunkPass)
    {
        _chunkPass = std::make_unique<ChunkPass>();
        CreateGridsUpFront();
        // MC32: the map's own query, made here on the map's thread; inside a phase the accessor gives each thread
        // its own (ChunkPass::ThreadNavQuery), so the map's own is used in the head and the tail only
        (void)GetMapCollisionData().GetMMapData().GetNavMeshQuery();
    }

    ChunkPass& pass = *_chunkPass;

    // Off, or on a map other than the four continents, the reach scopes below cost a flag test
    ReachCounter::TaskScope reachTask(this);
    uint32 const players = m_mapRefMgr.getSize();
    bool const timed = ChunkPass::OpenPass(*this, t_diff, players);
    MapSectionClock clock(timed);
    // chunk_assign and chunk_phases span laps (a lap is exclusive), so they take their own clock reads
    using WallClock = std::chrono::steady_clock;
    auto const wallStart = [timed]() { return timed ? WallClock::now() : WallClock::time_point(); };
    auto const wallEnd = [timed](MapUpdateSection section, WallClock::time_point start)
    {
        if (timed)
            mapSectionStats.sectionNs[section] +=
                uint64(std::chrono::duration_cast<std::chrono::nanoseconds>(WallClock::now() - start).count());
    };

    // No timer rebuild of the collision tree here (UpdateWhole keeps it): H9 rebuilds before the phases
    clock.Lap(MAP_SECTION_REST);

    // H1: the sessions of players with a real client; a bot's session updates in its chunk's task
    for (m_mapRefIter = m_mapRefMgr.begin(); m_mapRefIter != m_mapRefMgr.end(); ++m_mapRefIter)
    {
        Player* player = m_mapRefIter->GetSource();
        if (player && player->IsInWorld() && !player->GetSession()->IsHeadless())
        {
            WorldSession* session = player->GetSession();
            MapSessionFilter updater(session);
            ReachCounter::Scope reach(player);
            session->Update(s_diff, updater);
            clock.Lap(MAP_SECTION_SESSIONS);
        }
    }

    // H2, H3
    ChunkPass::EventsAndRespawns(*this, t_diff, clock);

    // H4; only the sweep (L6) resets the recheck timer
    ChunkPass::Recheck const head = ChunkPass::RecheckHead(*this, t_diff, clock);
    bool const recheck = head.recheck;
    bool const sample = head.sample;
    ReachCounter::LinkTally* const census = head.census;

    // H5: the update of players with a real client
    for (m_mapRefIter = m_mapRefMgr.begin(); m_mapRefIter != m_mapRefMgr.end(); ++m_mapRefIter)
    {
        Player* player = m_mapRefIter->GetSource();
        if (player && player->IsInWorld() && !player->GetSession()->IsHeadless())
            UpdatePlayerSubject(player, s_diff, sample, census, clock);
    }

    // H6: the pending adds join the update list
    WallClock::time_point const assignStart = wallStart();
    AddPendingObjectsToUpdateList();
    clock.Lap(MAP_SECTION_NON_PLAYER_OBJECTS);

    // H7, the recheck pass: the offset from where the players stand, and the cells near every player and its
    // viewpoint marked (before the bots' updates, design 1.4)
    if (recheck)
    {
        for (MapRefMgr::iterator itr = m_mapRefMgr.begin(); itr != m_mapRefMgr.end(); ++itr)
        {
            Player* player = itr->GetSource();
            if (!player || !player->IsInWorld())
                continue;

            pass.AddPlayerCell(*player);
            MarkNearbyCellsOf(player);
            if (WorldObject* viewPoint = player->GetViewpoint())
            {
                if (Creature* viewCreature = viewPoint->ToCreature())
                    MarkNearbyCellsOf(viewCreature);
                else if (DynamicObject* viewObject = viewPoint->ToDynObject())
                    MarkNearbyCellsOf(viewObject);
            }
        }

        pass.ChooseOffset();
        clock.Lap(MAP_SECTION_MARK_CELLS);
    }

    // H7: every subject in the world to its slice; the slots' lists are made by the first pass with more than one slot
    pass.BeginAssign(_chunksSwitch, timed, recheck);
    bool const threaded = pass.Threads() > 1;
    if (pass.Slots() > 1 && !_chunkSlotLists)
        _chunkSlotLists = std::make_unique<std::array<ChunkSlotLists, MaxChunkSlots>>();

    pass.TakeSeed(*this);
    for (MapRefMgr::iterator itr = m_mapRefMgr.begin(); itr != m_mapRefMgr.end(); ++itr)
    {
        Player* player = itr->GetSource();
        if (player && player->IsInWorld())
            pass.AddPlayer(player);
    }

    for (WorldObject* obj : _updatableObjectList)
        if (obj->IsInWorld())
            pass.AddObject(obj);

    clock.Lap(MAP_SECTION_NON_PLAYER_OBJECTS);
    wallEnd(MAP_SECTION_CHUNK_ASSIGN, assignStart);

    // H8: what the head moved and queued, so the first task drains only its own
    ChunkPass::MovesAndVisibility(*this, sample, clock);

    // H9: the dynamic collision tree rebuilt once; a line-of-sight or height read inside a task takes it as built
    pass.BalanceCollision(*this);
    clock.Lap(MAP_SECTION_REST);

    // The phases: per chunk P-a the bots' sessions, P-b the bots' updates, P-c the listed objects, each in list order,
    // then P-d the relinks and P-e the visibility refresh of what they moved. A session or an update can take a
    // player off the map, so each step skips what is no longer here; nothing leaves the update list in a phase (the
    // flush rule runs, the removal waits for L6). Inside a task this map's grid object loads, RunSerial calls and
    // immediate script starts wait for the tail (L2, L4)
    uint32 const unseenInterval = sWorld->getIntConfig(CONFIG_MAP_UPDATE_UNSEEN_CREATURE_INTERVAL);
    // The object-kind sample is one array on this thread: with threads it is not taken (MC15a)
    std::array<LightweightPerf::Row, LightweightPerf::ObjectKindCount> kinds{};
    LightweightPerf::Row* const sampledKinds = sample && !threaded ? kinds.data() : nullptr;
    auto const onMap = [this](Player const* player) { return player->IsInWorld() && player->FindMap() == this; };
    // With threads the task runs on several at once: what it captures is read only, and each task laps a clock of its
    // own (the pass's is this thread's); on one thread the pass's clock runs on through the tasks
    auto const task = [&](ChunkGrid::Chunk chunk, ChunkPass::Slice const& slice)
    {
        MapSectionClock own(threaded && timed);
        MapSectionClock& lap = threaded ? own : clock;
        ReachCounter::PhaseScope const phaseScope;
        // The census tally of the thread that runs the task (MC29); on the coordinator it is head.census itself
        ReachCounter::LinkTally* const taskCensus = census && threaded ? ReachCounter::TaskTally() : census;
        pass.PlantSeed(*this, slice);
        for (Player* player : slice.players)
        {
            if (!onMap(player))
                continue;

            WorldSession* session = player->GetSession();
            MapSessionFilter updater(session);
            ReachCounter::Scope reach(player);
            session->Update(s_diff, updater);
            lap.Lap(MAP_SECTION_SESSIONS);
        }

        for (Player* player : slice.players)
            if (onMap(player))
                UpdatePlayerSubject(player, s_diff, sample, taskCensus, lap);

        for (WorldObject* obj : slice.objects)
            if (obj->IsInWorld())
                UpdateObjectSubject(obj, t_diff, unseenInterval, taskCensus, recheck, sampledKinds);

        lap.Lap(MAP_SECTION_NON_PLAYER_OBJECTS);
        // MC17a: the units of this task that entered another cell cut their far links, before the relinks
        pass.DrainCuts(*this);
        pass.Relink(*this, chunk);
        lap.Lap(MAP_SECTION_MOVES);
        pass.RefreshVisibility(*this, chunk, sample);
        lap.Lap(MAP_SECTION_DELAYED_VISIBILITY);
    };
    WallClock::time_point const phasesStart = wallStart();
    // MC15b: chunk_head, from the top of the pass to the phases
    if (timed)
        mapSectionStats.sectionNs[MAP_SECTION_CHUNK_HEAD] += NsOf(phasesStart - passStart);
    uint32 const rebuildsBefore = BIHRebuildCount;
    // MC17a, the head's drain: the cell changes noted since the last pass's tail (the real clients' updates, the
    // world thread's commands)
    pass.DrainCuts(*this);
    pass.RunPhases(*this, task);
    // The tasks lapped their own clocks: the pass's starts again, so the serial slice's lap holds the slice alone
    if (threaded)
        clock = MapSectionClock(timed);
    // MC12d: the tail starts with every slot's object store table applied (each barrier applied its phase's already)
    ApplyChunkSlotStores();
    // MC12g: and with the collision models the tasks released freed
    pass.FreeDeferredModels(*this);
    // MC15b: chunk_tail runs from the end of chunk_phases to the section stats' send (ClosePass)
    WallClock::time_point const tailStart = wallStart();
    if (timed)
        mapSectionStats.sectionNs[MAP_SECTION_CHUNK_PHASES] += NsOf(tailStart - phasesStart);
    pass.OpenTail(tailStart);
    uint32 const phaseRebuilds = BIHRebuildCount - rebuildsBefore;

    // L1: the serial slice, transports after their passengers (MC.8)
    for (WorldObject* obj : pass.SerialSlice())
        if (obj->IsInWorld())
            UpdateObjectSubject(obj, t_diff, unseenInterval, census, recheck, sampledKinds);

    clock.Lap(MAP_SECTION_NON_PLAYER_OBJECTS);
    pass.CountRebuilds(phaseRebuilds, BIHRebuildCount - rebuildsBefore - phaseRebuilds);
    if (sample)
        LightweightPerf::RecordObjectKinds(kinds);

    // L2: what the tasks queued, the grid loads first (timed with the moves, whose relinks asked for most of them)
    pass.ApplySerial(*this);
    clock.Lap(MAP_SECTION_MOVES);

    // L3, L4 (the scripts the tasks held run here)
    ChunkPass::SendAndScripts(*this, clock);
    pass.ReportSeed(*this);

    // L5: what the tail moved and queued, with what the tasks handed over
    pass.HandBack(*this);
    ChunkPass::MovesAndVisibility(*this, sample, clock);
    // MC17a, the tail's drain: the cell changes noted in the tail and the units the tasks left
    pass.DrainCuts(*this);
    // MC28: what the phases met far and no drain cut is an unexplained link
    ReachCounter::RecheckLinks(*this);
    pass.EndPass(*this);

    // L6, the recheck pass: every object in the world that no longer needs updates leaves the list (one out of the
    // world stays, as in UpdateWhole)
    if (recheck)
    {
        for (uint32 i = 0; i < _updatableObjectList.size();)
        {
            WorldObject* obj = _updatableObjectList[i];
            // The swap-remove moves the last entry to this index: no step
            if (obj->IsInWorld() && !obj->IsUpdateNeeded())
                _RemoveObjectFromUpdateList(obj);
            else
                ++i;
        }

        _updatableObjectListRecheckTimer.Reset();
        clock.Lap(MAP_SECTION_NON_PLAYER_OBJECTS);
    }

    // L7, L8
    ChunkPass::ClosePass(*this, t_diff, players, true, clock);
}

std::string Map::GetChunkStatus() const
{
    std::string status = Acore::StringFormat("map {} switch {}", GetId(), _chunksSwitch);
    if (_chunkPass)
        status += _chunkPass->Status();

    return status;
}

bool Map::GetRunningChunkArea(ChunkGrid::Span& x, ChunkGrid::Span& y) const
{
    ChunkPass::RunningTask const* const task = ChunkPass::TaskOn(*this);
    if (!task)
        return false;

    task->pass.WidenedArea(task->chunk, x, y);
    return true;
}

void Map::RunSerial(std::function<void()> work)
{
    if (ChunkPass::RunningTask const* task = ChunkPass::TaskOn(*this))
        task->pass.QueueWork(*this, std::move(work));
    else
        work();
}

Cell const& Map::CurrentCellOf(MovableMapObject const& obj) { return obj.GetCurrentCell(); }

uint8 Map::MoveStateOf(MovableMapObject const& obj) { return static_cast<uint8>(obj._moveState); }

uint8 Map::UpdateStateOf(UpdatableMapObject const& obj) { return static_cast<uint8>(obj.GetUpdateState()); }
