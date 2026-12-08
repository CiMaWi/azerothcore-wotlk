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

#include "Creature.h"
#include "DynamicObject.h"
#include "GameObject.h"
#include "GridDefines.h"
#include "LightweightPerf.h"
#include "Log.h"
#include "Map.h"
#include "MapSectionStats.h"
#include "Metric.h"
#include "Object.h"
#include "Player.h"
#include "ReachCounter.h"
#include "ScriptMgr.h"
#include "StringFormat.h"
#include "World.h"
#include "WorldSession.h"
#include <algorithm>
#include <chrono>
#include <memory>

namespace
{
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
}  // namespace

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
        ++_offsetChanges;

    _offset = choice.offset;
    _offsetScore = choice.score;
}

void ChunkPass::BeginAssign() { _counts = Counts(); }

void ChunkPass::AddPlayer(Player* player)
{
    ++_counts.world;
    // A real client's player updates in the head (design 1.3); a headless session is a bot's, the module's test
    // player's or a real player's own bot's
    if (!player->GetSession()->IsHeadless())
        ++_counts.real;
    else
        SliceOf(*player).players.push_back(player);
}

void ChunkPass::AddObject(WorldObject* object)
{
    ++_counts.world;
    GameObject const* gameObject = object->ToGameObject();
    if (gameObject && gameObject->IsTransport())
        _serial.push_back(object);
    else
        SliceOf(*object).objects.push_back(object);
}

ChunkPass::Slice& ChunkPass::SliceOf(WorldObject const& subject)
{
    SearchCell const cell = CellOf(subject);
    return _slices[IndexOf(Grid::ChunkOf(cell.x, cell.y, _offset))];
}

void ChunkPass::EndPass(uint32 mapId)
{
    _counts.serial = static_cast<uint32>(_serial.size());
    _serial.clear();
    ++_passes;

    bool const mismatch = _counts.tasks + _counts.serial + _counts.real != _counts.world;
    if (mismatch)
    {
        ++_mismatches;
        // Logged at the map's 1st, 2nd, 4th, 8th ... mismatch
        if (!(_mismatches & (_mismatches - 1)))
            LOG_ERROR("maps",
                      "Map {} chunk pass: {} subjects in the world, {} in tasks + {} serial + {} real clients "
                      "({} mismatches in {} passes)",
                      mapId, _counts.world, _counts.tasks, _counts.serial, _counts.real, _mismatches, _passes);
    }

    // A call on every chunked pass, so "0 mismatches" is told apart from "no chunked pass"
    LightweightPerf::Row row;
    row.Add(mismatch ? 1 : 0);
    LightweightPerf::MergeMapRows(mapId, LightweightPerf::ChunkMismatch, &row, 1);
}

std::string ChunkPass::Status() const
{
    return Acore::StringFormat(
        " offset {},{} chosen {} changed {} score {} | passes {} | chunks per phase {}/{}/{}/{} | slices {} serial {} "
        "real {} world {} | mismatches {}",
        _offset.x, _offset.y, _offsetChoices, _offsetChanges, _offsetScore, _passes, _counts.phaseChunks[0],
        _counts.phaseChunks[1], _counts.phaseChunks[2], _counts.phaseChunks[3], _counts.tasks, _counts.serial,
        _counts.real, _counts.world, _mismatches);
}

// Design 1.2: the head (H1 to H7), the phases (P-a to P-c), the tail (L1, then UpdateWhole's sections in their
// order with the recheck's removal as a sweep, L6). The serial sections are UpdateWhole's lines; keep them alike.
void Map::UpdateChunked(uint32 const t_diff, uint32 const s_diff)
{
    if (!_chunkPass)
        _chunkPass = std::make_unique<ChunkPass>();

    ChunkPass& pass = *_chunkPass;

    // Off, or on a map other than the four continents, the reach scopes below cost a flag test
    ReachCounter::TaskScope reachTask(this);
    // The pass that rechecks the update list is the perf sample (below): known here, before the timer moves, so the
    // sessions' time also lands in their players' search cells
    if (ReachCounter::Enabled() && LightweightPerf::MapTimed() &&
        _updatableObjectListRecheckTimer.GetCurrent() + static_cast<time_t>(t_diff) >=
            _updatableObjectListRecheckTimer.GetInterval())
        ReachCounter::SampleCells();
    uint32 const players = m_mapRefMgr.getSize();
    bool const metrics = players && sMetric->IsEnabled();
    bool const timed = metrics || LightweightPerf::Enabled();
    if (timed)
        mapSectionStats = MapSectionStats();

    mapSectionStats.on = metrics;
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

    if (t_diff)
        _mapCollisionData.GetDynamicTree().update(t_diff);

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

    // H2
    Events.Update(t_diff);
    clock.Lap(MAP_SECTION_EVENTS);

    // H3: due respawns (non-compatibility mode spawns)
    if (!sWorld->getBoolConfig(CONFIG_RESPAWN_FORCE_COMPATIBILITY_MODE))
    {
        if (_respawnCheckTimer <= t_diff)
        {
            ProcessRespawns();
            _respawnCheckTimer = 5000;  // Check every 5 seconds
        }
        else
            _respawnCheckTimer -= t_diff;
    }

    clock.Lap(MAP_SECTION_RESPAWNS);

    // H4. The recheck pass (every 30 s) is also the perf sample; only the sweep (L6) resets the timer
    _updatableObjectListRecheckTimer.Update(t_diff);
    bool const recheck = _updatableObjectListRecheckTimer.Passed();
    bool const sample = recheck && LightweightPerf::MapTimed();
    // The census of stored links rides the sample (or the console switch); off, the flag test is all it costs
    ReachCounter::LinkTally* const census = ReachCounter::CensusDue(sample) ? ReachCounter::TaskTally() : nullptr;
    resetMarkedCells();
    clock.Lap(MAP_SECTION_MARK_CELLS);

    // H5: the update of players with a real client
    for (m_mapRefIter = m_mapRefMgr.begin(); m_mapRefIter != m_mapRefMgr.end(); ++m_mapRefIter)
    {
        Player* player = m_mapRefIter->GetSource();
        if (player && player->IsInWorld() && !player->GetSession()->IsHeadless())
            UpdatePlayerSubject(player, s_diff, sample, census, clock);
    }

    // H6: the pending adds join the update list
    WallClock::time_point const assignStart = wallStart();
    for (WorldObject* obj : _pendingAddUpdatableObjectList)
        _AddObjectToUpdateList(obj);
    _pendingAddUpdatableObjectList.clear();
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

    // H7: every subject in the world to its slice
    pass.BeginAssign();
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

    // The phases: per chunk P-a the bots' sessions, P-b the bots' updates, P-c the listed objects, each in list order.
    // A session or an update can take a player off the map, so each step skips what is no longer here; nothing
    // leaves the update list in a phase (the flush rule runs, the removal waits for L6)
    uint32 const unseenInterval = sWorld->getIntConfig(CONFIG_MAP_UPDATE_UNSEEN_CREATURE_INTERVAL);
    std::array<LightweightPerf::Row, LightweightPerf::ObjectKindCount> kinds{};
    LightweightPerf::Row* const sampledKinds = sample ? kinds.data() : nullptr;
    auto const onMap = [this](Player const* player) { return player->IsInWorld() && player->FindMap() == this; };
    auto const task = [&](ChunkPass::Slice const& slice)
    {
        for (Player* player : slice.players)
        {
            if (!onMap(player))
                continue;

            WorldSession* session = player->GetSession();
            MapSessionFilter updater(session);
            ReachCounter::Scope reach(player);
            session->Update(s_diff, updater);
            clock.Lap(MAP_SECTION_SESSIONS);
        }

        for (Player* player : slice.players)
            if (onMap(player))
                UpdatePlayerSubject(player, s_diff, sample, census, clock);

        for (WorldObject* obj : slice.objects)
            if (obj->IsInWorld())
                UpdateObjectSubject(obj, t_diff, unseenInterval, census, recheck, sampledKinds);

        clock.Lap(MAP_SECTION_NON_PLAYER_OBJECTS);
    };
    WallClock::time_point const phasesStart = wallStart();
    pass.RunPhases(task);
    wallEnd(MAP_SECTION_CHUNK_PHASES, phasesStart);

    // L1: the serial slice, transports after their passengers (MC.8)
    for (WorldObject* obj : pass.SerialSlice())
        if (obj->IsInWorld())
            UpdateObjectSubject(obj, t_diff, unseenInterval, census, recheck, sampledKinds);

    clock.Lap(MAP_SECTION_NON_PLAYER_OBJECTS);
    pass.EndPass(GetId());
    if (sample)
        LightweightPerf::RecordObjectKinds(kinds);

    // L3
    SendObjectUpdates();
    clock.Lap(MAP_SECTION_SEND_OBJECT_UPDATES);

    // L4: necessary scripts
    if (!m_scriptSchedule.empty())
    {
        i_scriptLock = true;
        ScriptsProcess();
        i_scriptLock = false;
    }

    clock.Lap(MAP_SECTION_SCRIPTS);

    // L5
    MoveAllCreaturesInMoveList();
    MoveAllGameObjectsInMoveList();
    MoveAllDynamicObjectsInMoveList();
    clock.Lap(MAP_SECTION_MOVES);

    if (sample)
        SampleDelayedVisibility(i_objectsForDelayedVisibility);
    HandleDelayedVisibility();
    clock.Lap(MAP_SECTION_DELAYED_VISIBILITY);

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

    // L7
    UpdatePlayersRedirectKickEvent(t_diff);

    UpdateWeather(t_diff);
    UpdateExpiredCorpses(t_diff);

    sScriptMgr->OnMapUpdate(this, t_diff);
    clock.Lap(MAP_SECTION_REST);

    // L8
    METRIC_VALUE("map_creatures", uint64(GetObjectsStore().Size<Creature>()),
                 METRIC_TAG("map_id", std::to_string(GetId())),
                 METRIC_TAG("map_instanceid", std::to_string(GetInstanceId())));

    METRIC_VALUE("map_gameobjects", uint64(GetObjectsStore().Size<GameObject>()),
                 METRIC_TAG("map_id", std::to_string(GetId())),
                 METRIC_TAG("map_instanceid", std::to_string(GetInstanceId())));

    SendMapSectionStats(GetId(), players, true);
}

std::string Map::GetChunkStatus() const
{
    std::string status = Acore::StringFormat("map {} switch {}", GetId(), _chunksSwitch);
    if (_chunkPass)
        status += _chunkPass->Status();

    return status;
}

bool Map::GetRunningChunkArea(ChunkGrid::Span& /*x*/, ChunkGrid::Span& /*y*/) const { return false; }

Cell const& Map::CurrentCellOf(MovableMapObject const& obj) { return obj.GetCurrentCell(); }

uint8 Map::MoveStateOf(MovableMapObject const& obj) { return static_cast<uint8>(obj._moveState); }

uint8 Map::UpdateStateOf(UpdatableMapObject const& obj) { return static_cast<uint8>(obj.GetUpdateState()); }
