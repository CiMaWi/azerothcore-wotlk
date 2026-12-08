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
#include "Object.h"
#include "Player.h"
#include "ReachCounter.h"
#include "StringFormat.h"
#include "World.h"
#include "WorldSession.h"
#include <algorithm>
#include <atomic>
#include <limits>
#include <memory>
#include <unordered_set>

namespace
{
// ".debug chunks handover", written by the console, read at each assign
std::atomic<bool> handOverAll{false};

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
}  // namespace

ChunkPass::ChunkPass() : _slices(Grid::MaxChunks), _current(Grid::MaxChunks), _previous(Grid::MaxChunks) {}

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

void ChunkPass::BeginAssign()
{
    _counts = Counts();
    std::fill(_current.begin(), _current.end(), TaskTime());
    _handOverAll = handOverAll.load(std::memory_order_relaxed);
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
    if (gameObject && gameObject->IsTransport())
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
    _taskNs += ns;
    _current[index].us = static_cast<uint32>(std::min<uint64>((ns + 500) / 1000, std::numeric_limits<uint32>::max()));
}

// An entry that MoveAll* would skip or only reset stays in the task; one it would relink goes to the tail unless the
// cell it is linked in and its position's cell both lie in the chunk's widened area
template <class T>
bool ChunkPass::RelinksOutside(Map const& map, T const& obj, ChunkGrid::Chunk chunk) const
{
    if (obj.FindMap() != &map || Map::MoveStateOf(obj) != MAP_OBJECT_CELL_MOVE_ACTIVE || !obj.IsInWorld())
        return false;

    if (_handOverAll)
        return true;

    SearchCell const from = CellOf(Map::CurrentCellOf(obj).GetCellCoord());
    SearchCell const to = CellOf(Acore::ComputeCellCoord(obj.GetPositionX(), obj.GetPositionY()));
    return !Grid::InWidened(from.x, from.y, chunk, _offset) || !Grid::InWidened(to.x, to.y, chunk, _offset);
}

// In list order: the kept entries close up, the others join the tail's list
template <class T>
void ChunkPass::HandOver(Map const& map, ChunkGrid::Chunk chunk, std::vector<T*>& moves, std::vector<T*>& tail)
{
    std::size_t kept = 0;
    for (T* obj : moves)
    {
        if (RelinksOutside(map, *obj, chunk))
            tail.push_back(obj);
        else
            moves[kept++] = obj;
    }

    moves.resize(kept);
}

void ChunkPass::Relink(Map& map, ChunkGrid::Chunk chunk)
{
    HandOver(map, chunk, map._creaturesToMove, _creaturesTail);
    HandOver(map, chunk, map._gameObjectsToMove, _gameObjectsTail);
    HandOver(map, chunk, map._dynamicObjectsToMove, _dynamicObjectsTail);
    map.MoveAllCreaturesInMoveList();
    map.MoveAllGameObjectsInMoveList();
    map.MoveAllDynamicObjectsInMoveList();
}

void ChunkPass::RefreshVisibility(Map& map, ChunkGrid::Chunk chunk, bool sample)
{
    std::unordered_set<Unit*>& queued = map.i_objectsForDelayedVisibility;
    if (queued.empty())
        return;

    // The set is drained before a refresh runs, so nothing writes it while it is read
    for (Unit* unit : queued)
    {
        SearchCell const cell = CellOf(Acore::ComputeCellCoord(unit->GetPositionX(), unit->GetPositionY()));
        if (!_handOverAll && unit->FindMap() == &map &&
            Grid::AtMostOutside(cell.x, cell.y, chunk, _offset, RefreshCells))
            _refresh.push_back(unit);
        else
            _visibilityTail.push_back(unit);
    }

    queued.clear();
    // As HandleDelayedVisibility, with SampleDelayedVisibility's scope on the sample pass
    for (Unit* unit : _refresh)
    {
        LightweightPerf::VisibilityScope scope(sample, unit->IsPlayer());
        ReachCounter::Scope reach(unit);
        unit->ExecuteDelayedUnitRelocationEvent();
    }

    _refresh.clear();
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

    // A call on every chunked pass in each row, so "0" is told apart from "no chunked pass"
    static_assert(LightweightPerf::ChunkVisibilityTail == LightweightPerf::ChunkMismatch + 3);
    std::array<LightweightPerf::Row, 4> rows{};
    rows[0].Add(mismatch ? 1 : 0);
    rows[1].Add(_counts.playersLeft);
    rows[2].Add(_counts.relinkTail);
    rows[3].Add(_counts.visibilityTail);
    LightweightPerf::MergeMapRows(mapId, LightweightPerf::ChunkMismatch, rows.data(), rows.size());

    // MC.24: the mean over this pass's tasks, then this pass is the previous one
    if (_counts.tasks)
        _nsPerSubject = static_cast<double>(_taskNs) / _counts.tasks;

    _taskNs = 0;
    _current.swap(_previous);
}

void ChunkPass::VoidTimes()
{
    std::fill(_previous.begin(), _previous.end(), TaskTime());
    _nsPerSubject = 0;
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

    return Acore::StringFormat(
        " offset {},{} chosen {} changed {} score {} | passes {} | chunks per phase {}/{}/{}/{} | slices {} serial {} "
        "real {} world {} | mismatches {} | longest task {}",
        _offset.x, _offset.y, _offsetChoices, _offsetChanges, _offsetScore, _passes, _counts.phaseChunks[0],
        _counts.phaseChunks[1], _counts.phaseChunks[2], _counts.phaseChunks[3], _counts.tasks, _counts.serial,
        _counts.real, _counts.world, _mismatches, task);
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

// Design 1.2: the head (H1 to H8), the phases (P-a to P-e), the tail (L1, L3 to L8, the recheck's removal as a sweep
// in L6). The serial sections are UpdateWhole's, shared through ChunkPass's static helpers (Map.cpp).
void Map::UpdateChunked(uint32 const t_diff, uint32 const s_diff)
{
    if (!_chunkPass)
        _chunkPass = std::make_unique<ChunkPass>();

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

    // H8: what the head moved and queued, so the first task drains only its own
    ChunkPass::MovesAndVisibility(*this, sample, clock);

    // The phases: per chunk P-a the bots' sessions, P-b the bots' updates, P-c the listed objects, each in list order,
    // then P-d the relinks and P-e the visibility refresh of what they moved. A session or an update can take a
    // player off the map, so each step skips what is no longer here; nothing leaves the update list in a phase (the
    // flush rule runs, the removal waits for L6)
    uint32 const unseenInterval = sWorld->getIntConfig(CONFIG_MAP_UPDATE_UNSEEN_CREATURE_INTERVAL);
    std::array<LightweightPerf::Row, LightweightPerf::ObjectKindCount> kinds{};
    LightweightPerf::Row* const sampledKinds = sample ? kinds.data() : nullptr;
    auto const onMap = [this](Player const* player) { return player->IsInWorld() && player->FindMap() == this; };
    auto const task = [&](ChunkGrid::Chunk chunk, ChunkPass::Slice const& slice)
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
        pass.Relink(*this, chunk);
        clock.Lap(MAP_SECTION_MOVES);
        pass.RefreshVisibility(*this, chunk, sample);
        clock.Lap(MAP_SECTION_DELAYED_VISIBILITY);
    };
    WallClock::time_point const phasesStart = wallStart();
    pass.RunPhases(task);
    wallEnd(MAP_SECTION_CHUNK_PHASES, phasesStart);

    // L1: the serial slice, transports after their passengers (MC.8)
    for (WorldObject* obj : pass.SerialSlice())
        if (obj->IsInWorld())
            UpdateObjectSubject(obj, t_diff, unseenInterval, census, recheck, sampledKinds);

    clock.Lap(MAP_SECTION_NON_PLAYER_OBJECTS);
    if (sample)
        LightweightPerf::RecordObjectKinds(kinds);

    // L3, L4
    ChunkPass::SendAndScripts(*this, clock);

    // L5: what the tail moved and queued, with what the tasks handed over
    pass.HandBack(*this);
    ChunkPass::MovesAndVisibility(*this, sample, clock);
    pass.EndPass(GetId());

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

bool Map::GetRunningChunkArea(ChunkGrid::Span& /*x*/, ChunkGrid::Span& /*y*/) const { return false; }

Cell const& Map::CurrentCellOf(MovableMapObject const& obj) { return obj.GetCurrentCell(); }

uint8 Map::MoveStateOf(MovableMapObject const& obj) { return static_cast<uint8>(obj._moveState); }

uint8 Map::UpdateStateOf(UpdatableMapObject const& obj) { return static_cast<uint8>(obj.GetUpdateState()); }
