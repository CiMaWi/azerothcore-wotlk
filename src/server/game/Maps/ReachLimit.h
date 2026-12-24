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

#ifndef AZEROTHCORE_REACH_LIMIT_H
#define AZEROTHCORE_REACH_LIMIT_H

#include "ChunkGrid.h"
#include <atomic>
#include <cstddef>

struct CellArea;
class Map;
class WorldObject;

// The reach rule of the maps that update in chunks (MC.10): the distance, the subject whose update runs and the chunk
// phase open on this thread. Map.h includes this header alone; the instruments are in ReachCounter.h, the cut of far
// links in ReachCut.h.
namespace ReachCounter
{
// The reach around the subject's search cell, in cells (8 x 66.67 = 533.33 yd): the chunk grid's (MC.10)
constexpr int ReachCells = ChunkGrid::Default::Reach;

// Out of reach: the two positions' search cells (GridDefines.h) are more than ReachCells apart in x or in y
// (ChunkGrid::Default::Far)
bool Far(WorldObject const& subject, WorldObject const& other);

extern std::atomic<bool> active;

inline bool Enabled() { return active.load(std::memory_order_relaxed); }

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

struct LinkTally; // ReachCut.h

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

// Out of line, called only while on
void RecordShared(SharedMember member);

inline void Shared(SharedMember member)
{
    if (Enabled())
        RecordShared(member);
}
}  // namespace ReachCounter

#endif
