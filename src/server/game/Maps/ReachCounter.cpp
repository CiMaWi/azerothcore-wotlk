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

#include "ReachCounter.h"

#include "AbstractFollower.h"
#include "BoundingIntervalHierarchyWrapper.h"
#include "ChunkPass.h"
#include "CombatManager.h"
#include "Creature.h"
#include "CreatureGroups.h"
#include "DBCStructure.h"
#include "DynamicObject.h"
#include "GameTime.h"
#include "GridDefines.h"
#include "Group.h"
#include "GroupReference.h"
#include "LightweightPerf.h"
#include "Log.h"
#include "Map.h"
#include "MotionMaster.h"
#include "MovementGenerator.h"
#include "Object.h"
#include "ObjectAccessor.h"
#include "Opcodes.h"
#include "Player.h"
#include "ReachTrace.h"
#include "Spell.h"
#include "SpellAuras.h"
#include "SpellInfo.h"
#include "StringFormat.h"
#include "TemporarySummon.h"
#include "ThreatManager.h"
#include "Unit.h"
#include "Vehicle.h"
#include "WorldSession.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <map>
#include <mutex>
#include <tuple>
#include <unordered_map>
#include <utility>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <dbghelp.h>
#pragma comment(lib, "dbghelp.lib")
#endif

namespace ReachCounter
{
std::atomic<bool> active{false};

namespace
{
// The leaf lookup and the four frames above it: wrappers among them are dropped when the report resolves them
constexpr std::size_t FrameCount = 5;
constexpr std::size_t TaskHits = 64;
constexpr std::size_t MaxHits = 4096;

constexpr char const* SiteNames[] = {"creature",
                                     "gameobject",
                                     "pet",
                                     "corpse",
                                     "dynamic_object",
                                     "player_on_map",
                                     "find_player",
                                     "find_connected_player",
                                     "find_player_by_name",
                                     "spawned_creature",
                                     "spawned_gameobject"};
static_assert(std::size(SiteNames) == SiteCount);
static_assert(SiteCount == LightweightPerf::ReachSiteCount);
static_assert(LinkFamilyMax == LightweightPerf::LinkFamilyCount);

// Far packets are filed in the hit table under this site, one past the lookups
constexpr std::size_t SitePacketFar = SiteCount;
// Cell writes and search areas outside the running task's widened area (map-chunks MC12h), two sites after it
constexpr std::size_t SiteCellWrite = SiteCount + 1;
constexpr std::size_t SiteSearchOutside = SiteCount + 2;

constexpr char const* SharedNames[] = {"shared_object_store_insert",
                                       "shared_object_store_erase",
                                       "shared_update_list_add",
                                       "shared_update_list_remove",
                                       "shared_remove_list",
                                       "shared_move_list",
                                       "shared_update_objects",
                                       "shared_guid",
                                       "shared_respawn",
                                       "shared_grid_created",
                                       "shared_grid_loaded",
                                       "shared_collision_rebuild",
                                       "shared_path_search",
                                       "shared_pool_step",
                                       "shared_spawn_group",
                                       "shared_zone_wide_list",
                                       "shared_script_run",
                                       "shared_deferred_spawn",
                                       "shared_zone_count",
                                       "shared_zone_info",
                                       "shared_corpse",
                                       "shared_spawn_id_lookup",
                                       "shared_store_slot"};
static_assert(std::size(SharedNames) == SharedCount);
static_assert(SharedCount == LightweightPerf::SharedMemberCount);
static_assert(LightweightPerf::PacketFar == LightweightPerf::SharedRows + SharedCount);

constexpr char const* CoreLinkNames[] = {
    "link_victim",    "link_attacker",    "link_combat_pve",  "link_combat_pvp",   "link_threat",    "link_owner",
    "link_charmer",   "link_charmed",     "link_controlled",  "link_pet",          "link_totem",     "link_guardian",
    "link_vehicle",   "link_single_aura", "link_aura_caster", "link_dynobj",       "link_gameobj",   "link_follow",
    "link_formation", "link_combo",       "link_summoner",    "link_group_member", "link_selection", "link_viewpoint",
    "link_area_aura", "link_duel",        "link_trade",
};
static_assert(std::size(CoreLinkNames) == LinkFamilyCoreCount);
static_assert(LinkFamilyCoreCount <= LinkFamilyMax);

constexpr std::size_t MaxLinkWalkers = 8;

using Frames = std::array<std::uintptr_t, FrameCount>;
// Site, frames, opcode (far packets; 0 for lookups)
using Key = std::tuple<std::size_t, Frames, std::uint32_t>;

// One caller's far hits, with the farthest one as the example
struct Hit
{
    std::size_t site = 0;
    Frames frames{};
    std::uint32_t opcode = 0;
    std::uint64_t count = 0;
    float maximum = 0.0f;
    std::uint32_t mapId = 0;
    std::uint8_t subjectType = 0;
    std::uint8_t foundType = 0;
    std::uint32_t subjectEntry = 0;
    std::uint32_t foundEntry = 0;

    void Merge(Hit const& other)
    {
        std::uint64_t const sum = count + other.count;
        if (other.maximum > maximum)
            *this = other;
        count = sum;
    }
};

// One search cell's share of a sampled pass: the outermost subject scopes entered there
struct CellTime
{
    std::uint64_t ns = 0;
    std::uint32_t subjects = 0;
    std::uint32_t players = 0;
};

// Search cells a pass usually touches: reserved once per thread, so the sampled pass rarely rehashes
constexpr std::size_t CellsReserved = 1024;
constexpr std::uint32_t LastCell = TOTAL_NUMBER_OF_CELLS_PER_MAP - 1;

std::uint64_t Clock()
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

struct Buffer
{
    Map const* map = nullptr;
    std::uint32_t mapId = 0;
    std::array<std::uint64_t, SiteCount> calls{};
    std::array<std::uint64_t, SiteCount> distant{};
    std::array<std::uint64_t, SharedCount> sharedCalls{};
    std::array<std::uint64_t, SharedCount> sharedInScope{};
    std::uint64_t packets = 0;
    std::uint64_t packetsFar = 0;
    std::array<Hit, TaskHits> hits{};
    std::size_t hitCount = 0;
    std::uint64_t lost = 0;
    // Zeroed when TaskTally first hands it out in this task, so a task without a census costs nothing
    LinkTally links;
    bool linksUsed = false;
    // The sampled pass (SampleCells): open subject scopes, the outermost one's cell and start, the cells so far
    bool sampling = false;
    std::uint32_t depth = 0;
    std::uint32_t cell = 0;
    bool player = false;
    std::uint64_t entered = 0;
    std::uint64_t start = 0;
    std::unordered_map<std::uint32_t, CellTime> cells;
};

thread_local Buffer taskBuffer;
thread_local Buffer* currentTask = nullptr;
thread_local WorldObject const* currentSubject = nullptr;

// MC12c, a chunk slot's reach rows (ChunkPass.h): the pair counters of the pass buffer at the start of the slot task
// running on this thread, and per slot (index slot - 1) what its tasks added since the last barrier. The hits, the
// census and the sampled cells stay in the pass buffer
struct SlotRows
{
    std::array<std::uint64_t, SiteCount> calls{};
    std::array<std::uint64_t, SiteCount> distant{};
    std::array<std::uint64_t, SharedCount> sharedCalls{};
    std::array<std::uint64_t, SharedCount> sharedInScope{};
    std::uint64_t packets = 0;
    std::uint64_t packetsFar = 0;
};

thread_local SlotRows slotTaskStart;
thread_local std::array<SlotRows, Map::MaxChunkSlots> slotRows;

// MC15e: each open subject scope's subject as it entered (index = the task's depth then), so an outside search names
// where its subject started its update and the outermost subject (the task's own) whose update led to it
struct Entered
{
    WorldObject const* subject = nullptr;
    std::uint64_t guid = 0;
    std::uint8_t type = 0;
    std::uint32_t entry = 0;
    float x = 0.0f;
    float y = 0.0f;
};

constexpr std::size_t EnteredDepth = 16;
thread_local std::array<Entered, EnteredDepth> entered;

// One search or cell write outside its task's widened area, with its task, subjects, mark and a deep stack; written
// by the caller report to logs/reach-outside.tsv
constexpr std::size_t OutsideFrames = 32;
constexpr std::size_t MaxOutside = 2000;

struct Outside
{
    std::uint64_t gameMs = 0;
    std::uint32_t mapId = 0;
    std::size_t site = 0;
    int column = 0;
    int row = 0;
    int phase = 0;
    int slot = 0;
    ChunkGrid::Span x{};
    ChunkGrid::Span y{};
    int lowX = 0;
    int highX = 0;
    int lowY = 0;
    int highY = 0;
    int beyond = 0;
    std::uint32_t depth = 0;
    Entered subject;
    bool subjectEntered = false;
    float nowX = 0.0f;
    float nowY = 0.0f;
    bool insideNow = false;
    Entered outer;
    bool hasNote = false;
    ReachTrace::Note note{};
    std::array<std::uintptr_t, OutsideFrames> frames{};
};

std::mutex outsideMutex;
std::vector<Outside> outsides;
std::uint64_t outsideLost = 0;

// MC19c: one far find while signing off in a task, with its stack; written by the caller report
constexpr std::size_t CleanupFrames = 24;
constexpr std::size_t MaxCleanupFar = 1000;

struct CleanupFar
{
    std::uint64_t gameMs = 0;
    std::uint32_t mapId = 0;
    std::uint64_t subject = 0;
    std::uint32_t subjectEntry = 0;
    std::uint64_t found = 0;
    std::uint32_t foundEntry = 0;
    float distance = 0.0f;
    std::array<std::uintptr_t, CleanupFrames> frames{};
};

std::mutex cleanupMutex;
std::vector<CleanupFar> cleanups;
std::uint64_t cleanupLost = 0;

// Module families and walkers: written at module init before the first map update, published by the counts; read
// by the census and the snapshot
std::mutex registryMutex;
std::array<std::string, LinkFamilyMax - LinkFamilyCoreCount> moduleLinkNames;
std::atomic<std::size_t> linkFamilies{LinkFamilyCoreCount};
std::array<LinkWalker, MaxLinkWalkers> linkWalkers{};
std::atomic<std::size_t> linkWalkerCount{0};

std::mutex tableMutex;
std::map<Key, Hit> table;
std::array<std::uint64_t, SiteCount> totalCalls{};
std::array<std::uint64_t, SiteCount> totalFar{};
std::uint64_t totalPackets = 0;
std::uint64_t totalPacketsFar = 0;
// Far hits counted but not filed under a caller: a task's or the shared table was full
std::uint64_t lostHits = 0;

// chunk-times.csv: truncated and headed by the first write of the process (or after a reset), numbered per map
std::mutex cellsMutex;
bool cellsFileOpened = false;
std::unordered_map<std::uint32_t, std::uint64_t> cellPasses;
std::uint64_t cellPassesWritten = 0;
// Passes whose cells summed to more than the pass (the remainder clamped at 0)
std::uint64_t cellClamps = 0;

char const* TypeName(std::uint8_t type)
{
    switch (type)
    {
        case TYPEID_UNIT:
            return "creature";
        case TYPEID_PLAYER:
            return "player";
        case TYPEID_GAMEOBJECT:
            return "gameobject";
        case TYPEID_DYNAMICOBJECT:
            return "dynamic_object";
        case TYPEID_CORPSE:
            return "corpse";
        default:
            return "object";
    }
}

struct Frame
{
    std::string text;
    bool wrapper = false;
};

// The lookups themselves, the send function and their wrappers: the report names the code above them
bool IsWrapper(std::string const& function)
{
    static constexpr char const* Prefixes[] = {"ReachCounter::", "ObjectAccessor::Get", "ObjectAccessor::Find"};
    static constexpr char const* Leaves[] = {"Map::GetCreature",         "Map::GetGameObject",
                                             "Map::GetPet",              "Map::GetCorpse",
                                             "Map::GetDynamicObject",    "Map::GetTransport",
                                             "WorldSession::SendPacket", "Player::SendDirectMessage"};
    for (char const* prefix : Prefixes)
        if (function.rfind(prefix, 0) == 0)
            return true;
    for (char const* leaf : Leaves)
        if (function == leaf)
            return true;
    return false;
}

class Resolver
{
public:
    Resolver()
    {
#ifdef _WIN32
        _process = GetCurrentProcess();
        _options = SymGetOptions();
        SymSetOptions(SYMOPT_UNDNAME | SYMOPT_DEFERRED_LOADS | SYMOPT_LOAD_LINES);
        _symbols = SymInitialize(_process, nullptr, TRUE) != FALSE;
#endif
    }

    // The crash report initializes the symbol handler itself: leave it free
    ~Resolver()
    {
#ifdef _WIN32
        if (_symbols)
            SymCleanup(_process);
        SymSetOptions(_options);
#endif
    }

    Resolver(Resolver const&) = delete;
    Resolver& operator=(Resolver const&) = delete;

    Frame const& Resolve(std::uintptr_t address)
    {
        auto const known = _frames.find(address);
        if (known != _frames.end())
            return known->second;

        Frame frame;
        std::string function;
        std::string where;
#ifdef _WIN32
        if (_symbols)
        {
            alignas(SYMBOL_INFO) char storage[sizeof(SYMBOL_INFO) + MAX_SYM_NAME] = {};
            SYMBOL_INFO* symbol = reinterpret_cast<SYMBOL_INFO*>(storage);
            symbol->SizeOfStruct = sizeof(SYMBOL_INFO);
            symbol->MaxNameLen = MAX_SYM_NAME;
            DWORD64 displacement = 0;
            if (SymFromAddr(_process, address, &displacement, symbol))
                function = symbol->Name;

            // A return address points behind the call
            IMAGEHLP_LINE64 line = {};
            line.SizeOfStruct = sizeof(line);
            DWORD lineDisplacement = 0;
            if (SymGetLineFromAddr64(_process, address - 1, &lineDisplacement, &line) && line.FileName)
            {
                std::string file = line.FileName;
                std::size_t const slash = file.find_last_of("\\/");
                if (slash != std::string::npos)
                    file = file.substr(slash + 1);
                where = Acore::StringFormat("{}:{}", file, line.LineNumber);
            }
        }
#endif
        frame.wrapper = !function.empty() && IsWrapper(function);
        if (function.empty())
            frame.text = Acore::StringFormat("0x{:x}", address);
        else if (where.empty())
            frame.text = function;
        else
            frame.text = Acore::StringFormat("{} ({})", function, where);
        return _frames.emplace(address, std::move(frame)).first->second;
    }

private:
    std::unordered_map<std::uintptr_t, Frame> _frames;
#ifdef _WIN32
    HANDLE _process = nullptr;
    DWORD _options = 0;
    bool _symbols = false;
#endif
};

struct Group
{
    std::size_t site = 0;
    std::uint32_t opcode = 0;
    std::string caller;
    std::string next;
    Hit best;
    std::uint64_t count = 0;
};

// A hit of the open task: merged with an earlier one of the same caller, else filed while there is room
void File(Buffer& task, Hit const& hit)
{
    for (std::size_t i = 0; i < task.hitCount; ++i)
    {
        Hit& filed = task.hits[i];
        if (filed.site == hit.site && filed.opcode == hit.opcode && filed.frames == hit.frames)
        {
            filed.Merge(hit);
            return;
        }
    }
    if (task.hitCount < TaskHits)
        task.hits[task.hitCount++] = hit;
    else
        ++task.lost;
}

void CollisionRebuilt() { Shared(SharedCollisionRebuild); }

std::string OpcodeText(Group const& group)
{
    return group.site == SitePacketFar ? GetOpcodeNameForLogging(static_cast<Opcodes>(group.opcode)) : std::string();
}

// One sampled pass: a line per search cell and the time outside every subject scope as cell -1,-1. taskNs is the
// enclosing MapScope's time, the independent number the cells and the remainder are checked against
void WriteCells(Buffer const& buffer, std::uint64_t passNs, std::uint64_t taskNs)
{
    std::uint64_t inCells = 0;
    for (auto const& [key, cell] : buffer.cells)
        inCells += cell.ns;
    bool const clamped = inCells > passNs;
    std::uint64_t const remainder = clamped ? 0 : passNs - inCells;

    std::lock_guard<std::mutex> guard(cellsMutex);
    std::uint64_t const pass = ++cellPasses[buffer.mapId];
    std::string text;
    text.reserve((buffer.cells.size() + 2) * 48);
    if (!cellsFileOpened)
        text += "map,pass,cell_x,cell_y,ns,subjects,players,task_ns\n";
    for (auto const& [key, cell] : buffer.cells)
        text += Acore::StringFormat("{},{},{},{},{},{},{},{}\n", buffer.mapId, pass, key >> 16, key & 0xFFFF, cell.ns,
                                    cell.subjects, cell.players, taskNs);
    text += Acore::StringFormat("{},{},-1,-1,{},0,0,{}\n", buffer.mapId, pass, remainder, taskNs);

    std::ofstream file(sLog->GetLogsDir() + "chunk-times.csv", cellsFileOpened ? std::ios::app : std::ios::trunc);
    if (!file)
        return;
    file << text;
    cellsFileOpened = true;
    ++cellPassesWritten;
    if (clamped)
        ++cellClamps;
}
}  // namespace

bool Far(WorldObject const& subject, WorldObject const& other)
{
    CellCoord const from = Acore::ComputeCellCoord(subject.GetPositionX(), subject.GetPositionY());
    CellCoord const to = Acore::ComputeCellCoord(other.GetPositionX(), other.GetPositionY());
    return ChunkGrid::Default::Far(static_cast<int>(from.x_coord), static_cast<int>(from.y_coord),
                                   static_cast<int>(to.x_coord), static_cast<int>(to.y_coord));
}

// A chunk phase's task runs on this thread (PhaseScope)
thread_local bool phaseOpen = false;

// MC16: the innermost Scope's subject, and the sign-off depth (LookupWhole)
thread_local WorldObject const* lookupSubject = nullptr;
thread_local std::uint32_t lookupWhole = 0;

bool PhaseScope::Enter()
{
    bool const previous = phaseOpen;
    phaseOpen = true;
    return previous;
}

void PhaseScope::Leave(bool previous) { phaseOpen = previous; }

void KeepCleanupFar(Map const& map, WorldObject const& subject, WorldObject const& found)
{
    CleanupFar record;
#ifdef _WIN32
    void* raw[CleanupFrames] = {};
    USHORT const captured = CaptureStackBackTrace(1, static_cast<DWORD>(CleanupFrames), raw, nullptr);
    for (USHORT i = 0; i < captured; ++i)
        record.frames[i] = reinterpret_cast<std::uintptr_t>(raw[i]);
#endif
    record.gameMs = static_cast<std::uint64_t>(GameTime::GetGameTimeMS().count());
    record.mapId = map.GetId();
    record.subject = subject.GetGUID().GetRawValue();
    record.subjectEntry = subject.GetEntry();
    record.found = found.GetGUID().GetRawValue();
    record.foundEntry = found.GetEntry();
    record.distance = subject.GetExactDist2d(&found);

    std::lock_guard<std::mutex> guard(cleanupMutex);
    if (cleanups.size() < MaxCleanupFar)
        cleanups.push_back(record);
    else
        ++cleanupLost;
}

// MC15e: the outside record of FileOutside (the area in search cells), kept while there is room
static void KeepOutside(Map const& map, Buffer const& task, std::size_t site, ChunkGrid::Span const& x,
                        ChunkGrid::Span const& y, CellArea const& area, int beyond)
{
    Outside record;
#ifdef _WIN32
    void* raw[OutsideFrames] = {};
    USHORT const captured = CaptureStackBackTrace(1, static_cast<DWORD>(OutsideFrames), raw, nullptr);
    for (USHORT i = 0; i < captured; ++i)
        record.frames[i] = reinterpret_cast<std::uintptr_t>(raw[i]);
#endif
    record.gameMs = static_cast<std::uint64_t>(GameTime::GetGameTimeMS().count());
    record.mapId = task.mapId;
    record.site = site;
    if (ChunkPass::RunningTask const* running = ChunkPass::TaskOn(map))
    {
        record.column = running->chunk.column;
        record.row = running->chunk.row;
        record.phase = running->phase;
        record.slot = running->slot;
    }
    record.x = x;
    record.y = y;
    record.lowX = std::min<int>(area.low_bound.x_coord, area.high_bound.x_coord);
    record.highX = std::max<int>(area.low_bound.x_coord, area.high_bound.x_coord);
    record.lowY = std::min<int>(area.low_bound.y_coord, area.high_bound.y_coord);
    record.highY = std::max<int>(area.low_bound.y_coord, area.high_bound.y_coord);
    record.beyond = beyond;
    record.depth = task.depth;

    std::size_t const levels = std::min<std::size_t>(task.depth, EnteredDepth);
    if (levels)
        record.outer = entered[0];
    if (WorldObject const* const subject = currentSubject)
    {
        record.subject.subject = subject;
        record.subject.guid = subject->GetGUID().GetRawValue();
        record.subject.type = static_cast<std::uint8_t>(subject->GetTypeId());
        record.subject.entry = subject->GetEntry();
        record.nowX = subject->GetPositionX();
        record.nowY = subject->GetPositionY();
        CellCoord const cell = Acore::ComputeCellCoord(record.nowX, record.nowY);
        record.insideNow = x.Contains(static_cast<int>(cell.x_coord)) && y.Contains(static_cast<int>(cell.y_coord));
        for (std::size_t level = levels; level-- > 0;)
        {
            if (entered[level].subject != subject)
                continue;
            record.subject.x = entered[level].x;
            record.subject.y = entered[level].y;
            record.subjectEntered = true;
            break;
        }
    }
    if (ReachTrace::Note const* const note = ReachTrace::current)
    {
        record.hasNote = true;
        record.note = *note;
    }

    std::lock_guard<std::mutex> guard(outsideMutex);
    if (outsides.size() < MaxOutside)
        outsides.push_back(record);
    else
        ++outsideLost;
}

// A cell write or search area outside the widened area: filed with its code location (the frames), not fatal;
// beyond = the farthest cell's distance past the area. Counted only with the reach counter on, on a map thread inside
// a task scope
static void FileOutside(Map const& map, std::size_t site, ChunkGrid::Span const& x, ChunkGrid::Span const& y,
                        CellArea const& area, int beyond)
{
    Buffer* const task = currentTask;
    if (!task || task->map != &map)
        return;

    Hit hit;
    hit.site = site;
#ifdef _WIN32
    void* raw[FrameCount] = {};
    USHORT const captured = CaptureStackBackTrace(2, static_cast<DWORD>(FrameCount), raw, nullptr);
    for (USHORT i = 0; i < captured; ++i)
        hit.frames[i] = reinterpret_cast<std::uintptr_t>(raw[i]);
#endif
    hit.count = 1;
    hit.maximum = static_cast<float>(beyond);
    hit.mapId = task->mapId;
    if (WorldObject const* const subject = currentSubject)
    {
        hit.subjectType = static_cast<std::uint8_t>(subject->GetTypeId());
        hit.subjectEntry = subject->GetEntry();
    }
    File(*task, hit);
    KeepOutside(map, *task, site, x, y, area, beyond);
    if (site == SiteCellWrite)
        ChunkPass::NoteCellWriteOutside(map);
    else
        ChunkPass::NoteSearchOutside(map);
}

static int Beyond(ChunkGrid::Span const& span, int low, int high)
{
    return std::max({span.lo - low, high - span.hi, 0});
}

void RecordCellWrite(Map const& map, int cellX, int cellY)
{
    if (!Enabled())
        return;

    ChunkGrid::Span x;
    ChunkGrid::Span y;
    if (!map.GetRunningChunkArea(x, y) || (x.Contains(cellX) && y.Contains(cellY)))
        return;

    CellCoord const cell(static_cast<uint32>(cellX), static_cast<uint32>(cellY));
    FileOutside(map, SiteCellWrite, x, y, CellArea(cell, cell),
                std::max(Beyond(x, cellX, cellX), Beyond(y, cellY, cellY)));
}

void RecordSearchArea(Map const& map, CellArea const& area)
{
    if (!Enabled())
        return;

    ChunkGrid::Span x;
    ChunkGrid::Span y;
    if (!map.GetRunningChunkArea(x, y))
        return;

    int const lowX = std::min<int>(area.low_bound.x_coord, area.high_bound.x_coord);
    int const highX = std::max<int>(area.low_bound.x_coord, area.high_bound.x_coord);
    int const lowY = std::min<int>(area.low_bound.y_coord, area.high_bound.y_coord);
    int const highY = std::max<int>(area.low_bound.y_coord, area.high_bound.y_coord);
    if (lowX >= x.lo && highX <= x.hi && lowY >= y.lo && highY <= y.hi)
        return;

    FileOutside(map, SiteSearchOutside, x, y, area, std::max(Beyond(x, lowX, highX), Beyond(y, lowY, highY)));
}

void Configure(bool on)
{
    // Set at the first configuration, before any map update, and never changed after: map threads read it unlocked
    if (BIHRebuildHook != &CollisionRebuilt)
        BIHRebuildHook = &CollisionRebuilt;
    active.store(on, std::memory_order_relaxed);
}

char const* SiteName(std::size_t site)
{
    if (site < SiteCount)
        return SiteNames[site];
    if (site == SiteCellWrite)
        return "cell_write_outside";
    if (site == SiteSearchOutside)
        return "search_outside";
    return site == SitePacketFar ? "packet_far" : "unknown";
}

char const* SharedName(std::size_t member) { return member < SharedCount ? SharedNames[member] : "unknown"; }

bool CountsMap(Map const* map)
{
    if (!map || map->Instanceable())
        return false;

    std::uint32_t const id = map->GetId();
    return id == 0 || id == 1 || id == 530 || id == 571;
}

void Record(Site site, WorldObject const* found)
{
    Buffer* const task = currentTask;
    WorldObject const* const subject = currentSubject;
    if (!task || !subject)
        return;

    ++task->calls[site];
    // A player from the global store may be on another map: only one on this task's map can be far
    if (!found || found->FindMap() != task->map || !Far(*subject, *found))
        return;

    ++task->distant[site];
    float const dx = found->GetPositionX() - subject->GetPositionX();
    float const dy = found->GetPositionY() - subject->GetPositionY();
    float const squared = dx * dx + dy * dy;
    Hit hit;
    hit.site = site;
#ifdef _WIN32
    void* raw[FrameCount] = {};
    USHORT const captured = CaptureStackBackTrace(1, static_cast<DWORD>(FrameCount), raw, nullptr);
    for (USHORT i = 0; i < captured; ++i)
        hit.frames[i] = reinterpret_cast<std::uintptr_t>(raw[i]);
#endif
    hit.count = 1;
    hit.maximum = std::sqrt(squared);
    hit.mapId = task->mapId;
    hit.subjectType = static_cast<std::uint8_t>(subject->GetTypeId());
    hit.subjectEntry = subject->GetEntry();
    hit.foundType = static_cast<std::uint8_t>(found->GetTypeId());
    hit.foundEntry = found->GetEntry();
    File(*task, hit);
}

void RecordShared(SharedMember member)
{
    Buffer* const task = currentTask;
    if (!task || member >= SharedCount)
        return;

    ++task->sharedCalls[member];
    if (currentSubject)
        ++task->sharedInScope[member];
}

void RecordPacket(Player const* target, std::uint32_t opcode)
{
    Buffer* const task = currentTask;
    WorldObject const* const subject = currentSubject;
    if (!task || !subject || !target || target == subject)
        return;

    ++task->packets;
    // A player on another map (or between maps) is no reach
    if (target->FindMap() != task->map || !Far(*subject, *target))
        return;

    ++task->packetsFar;
    float const dx = target->GetPositionX() - subject->GetPositionX();
    float const dy = target->GetPositionY() - subject->GetPositionY();
    float const squared = dx * dx + dy * dy;
    Hit hit;
    hit.site = SitePacketFar;
    hit.opcode = opcode;
#ifdef _WIN32
    void* raw[FrameCount] = {};
    USHORT const captured = CaptureStackBackTrace(1, static_cast<DWORD>(FrameCount), raw, nullptr);
    for (USHORT i = 0; i < captured; ++i)
        hit.frames[i] = reinterpret_cast<std::uintptr_t>(raw[i]);
#endif
    hit.count = 1;
    hit.maximum = std::sqrt(squared);
    hit.mapId = task->mapId;
    hit.subjectType = static_cast<std::uint8_t>(subject->GetTypeId());
    hit.subjectEntry = subject->GetEntry();
    hit.foundType = static_cast<std::uint8_t>(target->GetTypeId());
    hit.foundEntry = target->GetEntry();
    File(*task, hit);
}

bool TaskScope::Begin(Map const* map)
{
    if (currentTask || !CountsMap(map))
        return false;

    Buffer& buffer = taskBuffer;
    buffer.map = map;
    buffer.mapId = map->GetId();
    buffer.calls.fill(0);
    buffer.distant.fill(0);
    buffer.sharedCalls.fill(0);
    buffer.sharedInScope.fill(0);
    buffer.packets = 0;
    buffer.packetsFar = 0;
    buffer.hitCount = 0;
    buffer.lost = 0;
    buffer.linksUsed = false;
    buffer.sampling = false;
    buffer.depth = 0;
    currentSubject = nullptr;
    currentTask = &buffer;
    return true;
}

void TaskScope::End()
{
    Buffer const& buffer = taskBuffer;
    currentTask = nullptr;
    currentSubject = nullptr;

    // The pass's clocks first, so the file and the merges below stay outside it
    if (buffer.sampling)
    {
        std::uint64_t const passNs = Clock() - buffer.start;
        std::uint64_t const taskNs = LightweightPerf::TaskElapsedNs();
        WriteCells(buffer, passNs, taskNs);
        // Emptied here, outside the pass's clock: freeing a pass's cells takes tens of microseconds
        taskBuffer.cells.clear();
        if (taskBuffer.cells.bucket_count() < CellsReserved)
            taskBuffer.cells.reserve(CellsReserved);
    }

    if (buffer.linksUsed)
    {
        std::array<LightweightPerf::Row, LinkFamilyMax> links{};
        bool anyLink = false;
        for (std::size_t family = 0; family < LinkFamilyMax; ++family)
        {
            if (!buffer.links.seen[family])
                continue;
            links[family].calls = buffer.links.seen[family];
            links[family].total = buffer.links.distant[family];
            links[family].maximum = static_cast<std::uint64_t>(buffer.links.farthest[family]);
            anyLink = true;
        }
        if (anyLink)
            LightweightPerf::MergeMapRows(buffer.mapId, LightweightPerf::LinkRows, links.data(), links.size());
    }

    std::array<LightweightPerf::Row, SiteCount> rows{};
    bool any = false;
    for (std::size_t site = 0; site < SiteCount; ++site)
    {
        if (!buffer.calls[site])
            continue;
        rows[site].calls = buffer.calls[site];
        rows[site].total = buffer.distant[site];
        rows[site].maximum = buffer.distant[site] ? 1 : 0;
        any = true;
    }
    if (any)
        LightweightPerf::MergeMapRows(buffer.mapId, LightweightPerf::ReachRows, rows.data(), rows.size());

    // The shared rows and, right behind them, the far packet row
    std::array<LightweightPerf::Row, SharedCount + 1> shared{};
    bool anyShared = false;
    for (std::size_t member = 0; member < SharedCount; ++member)
    {
        if (!buffer.sharedCalls[member])
            continue;
        shared[member].calls = buffer.sharedCalls[member];
        shared[member].total = buffer.sharedInScope[member];
        shared[member].maximum = buffer.sharedInScope[member] ? 1 : 0;
        anyShared = true;
    }
    if (buffer.packets)
    {
        shared[SharedCount].calls = buffer.packets;
        shared[SharedCount].total = buffer.packetsFar;
        shared[SharedCount].maximum = buffer.packetsFar ? 1 : 0;
        anyShared = true;
    }
    if (anyShared)
        LightweightPerf::MergeMapRows(buffer.mapId, LightweightPerf::SharedRows, shared.data(), shared.size());

    if (!any && !buffer.packets)
        return;

    std::lock_guard<std::mutex> guard(tableMutex);
    for (std::size_t site = 0; site < SiteCount; ++site)
    {
        totalCalls[site] += buffer.calls[site];
        totalFar[site] += buffer.distant[site];
    }
    totalPackets += buffer.packets;
    totalPacketsFar += buffer.packetsFar;
    lostHits += buffer.lost;
    for (std::size_t i = 0; i < buffer.hitCount; ++i)
    {
        Hit const& hit = buffer.hits[i];
        Key const key(hit.site, hit.frames, hit.opcode);
        auto const filed = table.find(key);
        if (filed != table.end())
            filed->second.Merge(hit);
        else if (table.size() < MaxHits)
            table.emplace(key, hit);
        else
            lostHits += hit.count;
    }
}

void BeginSlotTask()
{
    if (!currentTask)
        return;

    Buffer const& buffer = *currentTask;
    slotTaskStart.calls = buffer.calls;
    slotTaskStart.distant = buffer.distant;
    slotTaskStart.sharedCalls = buffer.sharedCalls;
    slotTaskStart.sharedInScope = buffer.sharedInScope;
    slotTaskStart.packets = buffer.packets;
    slotTaskStart.packetsFar = buffer.packetsFar;
}

void EndSlotTask(std::uint8_t slot)
{
    if (!currentTask)
        return;

    Buffer& buffer = *currentTask;
    SlotRows& rows = slotRows[slot - 1];
    for (std::size_t site = 0; site < SiteCount; ++site)
    {
        rows.calls[site] += buffer.calls[site] - slotTaskStart.calls[site];
        rows.distant[site] += buffer.distant[site] - slotTaskStart.distant[site];
    }
    for (std::size_t member = 0; member < SharedCount; ++member)
    {
        rows.sharedCalls[member] += buffer.sharedCalls[member] - slotTaskStart.sharedCalls[member];
        rows.sharedInScope[member] += buffer.sharedInScope[member] - slotTaskStart.sharedInScope[member];
    }
    rows.packets += buffer.packets - slotTaskStart.packets;
    rows.packetsFar += buffer.packetsFar - slotTaskStart.packetsFar;

    buffer.calls = slotTaskStart.calls;
    buffer.distant = slotTaskStart.distant;
    buffer.sharedCalls = slotTaskStart.sharedCalls;
    buffer.sharedInScope = slotTaskStart.sharedInScope;
    buffer.packets = slotTaskStart.packets;
    buffer.packetsFar = slotTaskStart.packetsFar;
}

void MergeSlot(std::uint8_t slot)
{
    SlotRows& rows = slotRows[slot - 1];
    if (currentTask)
    {
        Buffer& buffer = *currentTask;
        for (std::size_t site = 0; site < SiteCount; ++site)
        {
            buffer.calls[site] += rows.calls[site];
            buffer.distant[site] += rows.distant[site];
        }
        for (std::size_t member = 0; member < SharedCount; ++member)
        {
            buffer.sharedCalls[member] += rows.sharedCalls[member];
            buffer.sharedInScope[member] += rows.sharedInScope[member];
        }
        buffer.packets += rows.packets;
        buffer.packetsFar += rows.packetsFar;
    }

    rows = SlotRows();
}

bool Scope::Enter(WorldObject const* subject, WorldObject const*& previous)
{
    if (!currentTask)
        return false;

    previous = currentSubject;
    currentSubject = subject;
    // While sampling, the outermost scope times its subject under the search cell it starts in; inner ones add nothing
    Buffer* const task = currentTask;
    if (task->depth < EnteredDepth)
    {
        Entered& level = entered[task->depth];
        level.subject = subject;
        if (subject)
        {
            level.guid = subject->GetGUID().GetRawValue();
            level.type = static_cast<std::uint8_t>(subject->GetTypeId());
            level.entry = subject->GetEntry();
            level.x = subject->GetPositionX();
            level.y = subject->GetPositionY();
        }
        else
            level = Entered();
    }
    if (!task->depth++ && task->sampling && subject)
    {
        CellCoord const cell = Acore::ComputeCellCoord(subject->GetPositionX(), subject->GetPositionY());
        task->cell = (std::min(cell.x_coord, LastCell) << 16) | std::min(cell.y_coord, LastCell);
        task->player = subject->IsPlayer();
        task->entered = Clock();
    }
    return true;
}

void Scope::Leave(WorldObject const* previous)
{
    currentSubject = previous;
    Buffer* const task = currentTask;
    if (!task || !task->depth || --task->depth || !task->entered)
        return;

    CellTime& cell = task->cells[task->cell];
    cell.ns += Clock() - task->entered;
    ++cell.subjects;
    if (task->player)
        ++cell.players;
    task->entered = 0;
}

void SampleCells()
{
    // Off (the start): no clock per cell and chunk-times.csv is not opened
    if (!cellsOn.load(std::memory_order_relaxed))
        return;

    Buffer* const task = currentTask;
    if (!task || task->sampling || task->depth)
        return;

    // The cells were emptied when the previous sampled pass of this thread ended
    task->entered = 0;
    task->sampling = true;
    task->start = Clock();
}

std::uint64_t TaskFarHits()
{
    Buffer const* const task = currentTask;
    std::uint64_t sum = 0;
    if (task)
        for (std::uint64_t distant : task->distant)
            sum += distant;
    return sum;
}

std::uint64_t TaskShared(SharedMember member, bool inScope)
{
    Buffer const* const task = currentTask;
    if (!task || member >= SharedCount)
        return 0;
    return inScope ? task->sharedInScope[member] : task->sharedCalls[member];
}

std::uint64_t TaskPackets(bool farOnly)
{
    Buffer const* const task = currentTask;
    if (!task)
        return 0;
    return farOnly ? task->packetsFar : task->packets;
}

std::atomic<bool> censusOn{false};

void SetCensus(bool on) { censusOn.store(on, std::memory_order_relaxed); }

std::atomic<bool> cellsOn{false};

void SetCells(bool on) { cellsOn.store(on, std::memory_order_relaxed); }

LinkTally* TaskTally()
{
    Buffer* const task = currentTask;
    if (!task)
        return nullptr;

    if (!task->linksUsed)
    {
        task->links = LinkTally();
        task->linksUsed = true;
    }
    return &task->links;
}

std::size_t RegisterLinkFamily(char const* name)
{
    std::lock_guard<std::mutex> guard(registryMutex);
    std::size_t const family = linkFamilies.load(std::memory_order_relaxed);
    if (!name || family >= LinkFamilyMax)
        return LinkFamilyMax;

    moduleLinkNames[family - LinkFamilyCoreCount] = name;
    linkFamilies.store(family + 1, std::memory_order_release);
    return family;
}

char const* LinkFamilyName(std::size_t family)
{
    if (family < LinkFamilyCoreCount)
        return CoreLinkNames[family];
    if (family < linkFamilies.load(std::memory_order_acquire))
        return moduleLinkNames[family - LinkFamilyCoreCount].c_str();
    return nullptr;
}

void RegisterLinkWalker(LinkWalker walker)
{
    std::lock_guard<std::mutex> guard(registryMutex);
    std::size_t const count = linkWalkerCount.load(std::memory_order_relaxed);
    if (!walker || count >= MaxLinkWalkers)
        return;

    linkWalkers[count] = walker;
    linkWalkerCount.store(count + 1, std::memory_order_release);
}

void CountLink(LinkTally& tally, std::size_t family, WorldObject const& subject, WorldObject const* other)
{
    if (!other || other == &subject || family >= LinkFamilyMax)
        return;

    // A link to another map is no reach; only an end on the subject's own map is read further
    Map const* const map = subject.FindMap();
    if (!map || other->FindMap() != map)
        return;

    ++tally.seen[family];
    if (!Far(subject, *other))
        return;

    ++tally.distant[family];
    float const dx = other->GetPositionX() - subject.GetPositionX();
    float const dy = other->GetPositionY() - subject.GetPositionY();
    tally.farthest[family] = std::max(tally.farthest[family], std::sqrt(dx * dx + dy * dy));
}

namespace
{
std::mutex cutLogMutex;
std::array<CutRecord, 256> cutLog{};
std::size_t cutLogCount = 0;  // cuts logged since the start; the ring holds the last cutLog.size()

void LogCut(Unit const& unit, WorldObject const& other, std::size_t family)
{
    float const dx = other.GetPositionX() - unit.GetPositionX();
    float const dy = other.GetPositionY() - unit.GetPositionY();
    std::lock_guard<std::mutex> guard(cutLogMutex);
    cutLog[cutLogCount % cutLog.size()] = {unit.GetGUID().GetRawValue(), other.GetGUID().GetRawValue(), family,
                                           std::sqrt(dx * dx + dy * dy)};
    ++cutLogCount;
}

// MC17b: the controlled units the cut leaves with their far controller, each with its follow (MC17a review NOTE 2):
// (1) a unit a real player looks through or steers (possessed, or the player's far sight): the client moves it, so its
// link stays until MC21 moves its update into the serial part; a bot's session is headless, its charm is cut. (2) a
// companion (SummonProperties type MINIPET): harmless, held as the owner's critter, and the one summon at a fixed far
// point (spell 46233, a calf 544 yd off) has to follow its owner over that distance. A temporary summon that only
// names its summoner (no owner, not in m_Controlled) is no controlled unit: it keeps its life, the summoner is absent
bool KeptControlled(Unit const& controller, Unit const& controlled)
{
    ObjectGuid const guid = controller.GetGUID();
    if (controlled.GetCharmerGUID() != guid && controlled.GetOwnerGUID() != guid)
        return false;

    if (Player const* player = controller.ToPlayer())
        if (!player->GetSession()->IsHeadless() &&
            (controlled.isPossessed() || player->GetGuidValue(PLAYER_FARSIGHT) == controlled.GetGUID()))
            return true;

    TempSummon const* summon = controlled.ToTempSummon();
    return summon && summon->m_Properties && summon->m_Properties->Type == SUMMON_TYPE_MINIPET;
}

bool KeptPair(Unit const& unit, Unit const* other)
{
    return other && (KeptControlled(unit, *other) || KeptControlled(*other, unit));
}

LinkFamily ControlledFamily(Unit const& controller, Unit const& controlled)
{
    if (controlled.GetCharmerGUID() == controller.GetGUID())
        return LinkCharmed;
    if (controlled.IsPet())
        return LinkPet;
    if (controlled.IsTotem())
        return LinkTotem;
    return controlled.HasUnitTypeMask(UNIT_MASK_GUARDIAN | UNIT_MASK_MINION) ? LinkGuardian : LinkControlled;
}

// One controlled unit's end, as Unit::RemoveAllControlled makes it at a map change: a charm by its auras (the set
// entry goes first, unless the controller also owns the unit), then an owned summon: a player's pet by
// Player::RemovePet as Player::Update's rule for a pet beyond sight (saved out of the slot: it can be called again),
// any other pet, guardian or totem by its unsummon
void EndControlled(Unit& controller, Unit& controlled)
{
    bool const owned = controlled.GetOwnerGUID() == controller.GetGUID() && controlled.IsSummon();
    if (controlled.GetCharmerGUID() == controller.GetGUID())
    {
        if (!owned)
            controller.m_Controlled.erase(&controlled);
        controlled.RemoveCharmAuras();
    }

    if (!owned)
    {
        controller.m_Controlled.erase(&controlled);
        return;
    }

    if (!controlled.IsInWorld())
        return;

    if (Pet* pet = controlled.ToPet())
        if (Player* player = controller.ToPlayer())
        {
            player->RemovePet(pet, PET_SAVE_NOT_IN_SLOT, true);
            return;
        }

    controlled.ToTempSummon()->UnSummon();
}

// Census with LinkAction::Cut. The far ends are collected first, then ended with the calls a map change makes
// (Unit::CleanupBeforeRemoveFromMap: CombatStop's AttackStop, attackers, combat references and threat;
// RemoveAllFollowers' SetTarget(nullptr); ClearComboPoints). The follows and chases end first: they only drop a
// pointer, while a fight's end may make a creature evade and replace its movement. A far end this thread may not
// write is left (tally.kept)
void Cut(Unit& unit, Map const* map, LinkTally& tally)
{
    auto const farEnd = [&](LinkFamily family, WorldObject const* other)
    {
        if (!other || other == &unit || other->FindMap() != map)
            return false;

        ++tally.seen[family];
        if (!Far(unit, *other))
            return false;

        if (!ChunkPass::CutsInTask(*other))
        {
            ++tally.kept;
            return false;
        }

        ++tally.distant[family];
        LogCut(unit, *other, family);
        return true;
    };

    // The own follow or chase whose target is far, and the follows and chases of this unit whose owner is; a pair the
    // controlled cut keeps (KeptControlled) keeps its follow too
    auto const farFollow = [&](Unit const* other) { return !KeptPair(unit, other) && farEnd(LinkFollow, other); };
    AbstractFollower* own = nullptr;
    MotionMaster* const motion = unit.GetMotionMaster();
    MovementGeneratorType const type = motion->GetCurrentMovementGeneratorType();
    if (type == FOLLOW_MOTION_TYPE || type == CHASE_MOTION_TYPE)
        if (auto* const follower = dynamic_cast<AbstractFollower*>(motion->top()))
            if (farFollow(follower->GetTarget()))
                own = follower;

    std::vector<AbstractFollower*> followers;
    for (AbstractFollower* follower : unit.GetFollowers())
        if (farFollow(follower->GetFollower()))
            followers.push_back(follower);

    bool const comboTarget = farEnd(LinkCombo, unit.GetComboTarget());
    std::vector<Unit*> comboHolders;
    for (Unit* holder : unit.GetComboPointHolders())
        if (farEnd(LinkCombo, holder))
            comboHolders.push_back(holder);

    Unit* const victim = unit.GetVictim();
    bool const victimFar = farEnd(LinkVictim, victim);
    std::vector<Unit*> attackers;
    for (Unit* attacker : unit.getAttackers())
        if (farEnd(LinkAttacker, attacker))
            attackers.push_back(attacker);

    CombatManager& combat = unit.GetCombatManager();
    std::vector<ObjectGuid> pve;
    for (auto const& [guid, reference] : combat.GetPvECombatRefs())
        if (farEnd(LinkCombatPvE, reference->GetOther(&unit)))
            pve.push_back(guid);
    std::vector<ObjectGuid> pvp;
    for (auto const& [guid, reference] : combat.GetPvPCombatRefs())
        if (farEnd(LinkCombatPvP, reference->GetOther(&unit)))
            pvp.push_back(guid);

    ThreatManager& threat = unit.GetThreatMgr();
    std::vector<Unit*> threatVictims;
    if (threat.GetThreatListSize())
        for (ThreatReference const* reference : threat.GetUnsortedThreatList())
            if (farEnd(LinkThreat, reference->GetVictim()))
                threatVictims.push_back(reference->GetVictim());
    std::vector<Unit*> threatOwners;
    for (auto const& [guid, reference] : threat.GetThreatenedByMeList())
        if (farEnd(LinkThreat, reference->GetOwner()))
            threatOwners.push_back(reference->GetOwner());

    if (own && own->GetTarget())
        own->SetTarget(nullptr);
    for (AbstractFollower* follower : followers)
        follower->SetTarget(nullptr);

    if (comboTarget)
        unit.ClearComboPoints();
    for (Unit* holder : comboHolders)
        if (holder->GetComboTarget() == &unit)
            holder->ClearComboPoints();

    if (victimFar && unit.GetVictim() == victim)
        unit.AttackStop();
    for (Unit* attacker : attackers)
        if (attacker->GetVictim() == &unit)
            attacker->AttackStop();

    // A reference ended once is gone from the list: each is found again by the other end's guid
    for (ObjectGuid const& guid : pve)
    {
        auto const& references = combat.GetPvECombatRefs();
        if (auto const found = references.find(guid); found != references.end())
            found->second->EndCombat();
    }
    for (ObjectGuid const& guid : pvp)
    {
        auto const& references = combat.GetPvPCombatRefs();
        if (auto const found = references.find(guid); found != references.end())
            found->second->EndCombat();
    }

    // ClearThreat does nothing for an entry a combat end has removed
    for (Unit* threatVictim : threatVictims)
        threat.ClearThreat(threatVictim);
    for (Unit* owner : threatOwners)
        owner->GetThreatMgr().ClearThreat(&unit);

    // MC17b: the controlled units, from both ends (the unit's set, then the unit's own charmer or owner), ended by
    // EndControlled. Those ends write beyond the two units (a pet's save and its owner's group, a totem's auras on
    // group members anywhere on the map, a charm's AI and client control), so they are made outside the tasks only:
    // inside one a far end is kept and the unit is cut again in the pass's tail (R3, R6), as Totem::Update's own
    // distance rule waits for it (MC.33). Stored links first (MC.34): the set is read before any end, each entry is
    // checked again before its end, and the controller is looked up by guid last
    bool const inTask = ChunkPass::TaskOn(*map) != nullptr;
    auto const farControlled = [&](LinkFamily family, WorldObject const* other)
    {
        if (!inTask)
            return farEnd(family, other);

        if (other && other != &unit && other->FindMap() == map)
        {
            ++tally.seen[family];
            if (Far(unit, *other))
                ++tally.kept;
        }
        return false;
    };

    std::vector<Unit*> controlled;
    for (Unit* member : unit.m_Controlled)
        if (!KeptControlled(unit, *member) && farControlled(ControlledFamily(unit, *member), member))
            controlled.push_back(member);
    for (Unit* member : controlled)
        if (unit.m_Controlled.contains(member))
            EndControlled(unit, *member);

    // Inside a task the far controller's set is not read: a charmed unit or a minion stands in it
    ObjectGuid const controllerGuid = unit.GetCharmerOrOwnerGUID();
    Unit* const controller = controllerGuid ? ObjectAccessor::GetUnit(unit, controllerGuid) : nullptr;
    bool const linked = controller && (inTask ? unit.GetCharmerGUID() || unit.HasUnitTypeMask(UNIT_MASK_MINION)
                                              : controller->m_Controlled.contains(&unit));
    if (linked && !KeptControlled(*controller, unit) &&
        farControlled(unit.GetCharmerGUID() ? LinkCharmer : LinkOwner, controller))
        EndControlled(*controller, unit);

    // MC18: the duel, the trade, the single-target auras, the area auras' applications and the dynamic objects, from
    // both ends, ended as a map change ends them (Player::DuelComplete as CheckDuelDistance's flight, TradeCancel,
    // Unit::RemoveNotOwnSingleTargetAuras, RemoveAreaAurasDueToLeaveWorld for the far ones only, the dynamic object's
    // Remove, whose Update asserts on its caster). Their ends run aura handlers and send packets beyond the two ends,
    // so they are made outside the tasks only, as the controlled units' (farControlled). Stored pointers first, each
    // checked again before its end (an end's handlers may end another: review NOTE 5); the caster of a single-target
    // aura on this unit is looked up by guid last (MC.34). An aura's ordinary caster (a damage over time on a far
    // target) is a link by id: its aura stays and ticks (MC16)
    if (Player* const player = unit.ToPlayer())
    {
        if (player->duel && farControlled(LinkDuel, player->duel->Opponent))
            player->DuelComplete(DUEL_FLED);
        if (farControlled(LinkTrade, player->GetTrader()))
            player->TradeCancel(true);
    }

    std::vector<Aura*> singleCast;
    for (Aura* aura : unit.GetSingleCastAuras())
        if (aura->GetType() == UNIT_AURA_TYPE && farControlled(LinkSingleAura, aura->GetOwner()))
            singleCast.push_back(aura);
    for (Aura* aura : singleCast)
        if (std::ranges::find(unit.GetSingleCastAuras(), aura) != unit.GetSingleCastAuras().end())
            aura->Remove();

    // An aura this unit owns, found again by its spell id (a removed aura is deleted only by the owner's update)
    auto const owns = [&](std::uint32_t spellId, Aura const* aura)
    {
        auto const [first, last] = unit.GetOwnedAuras().equal_range(spellId);
        return std::any_of(first, last, [aura](auto const& owned) { return owned.second == aura; }) &&
               !aura->IsRemoved();
    };

    struct FarApplication
    {
        std::uint32_t spellId;
        Aura* aura;
        ObjectGuid target;
    };
    std::vector<FarApplication> applications;
    for (auto const& [spellId, aura] : unit.GetOwnedAuras())
        for (auto const& [guid, application] : aura->GetApplicationMap())
            if (application->GetTarget() != &unit && farControlled(LinkAreaAura, application->GetTarget()))
                applications.push_back({spellId, aura, guid});
    for (FarApplication const& entry : applications)
        if (owns(entry.spellId, entry.aura))
            if (AuraApplication* const application = entry.aura->GetApplicationOfTarget(entry.target))
                application->GetTarget()->RemoveAura(application);

    std::vector<std::pair<std::uint32_t, AuraApplication*>> held;
    for (auto const& [spellId, application] : unit.GetAppliedAuras())
        if (application->GetBase()->GetOwner() != &unit &&
            farControlled(LinkAreaAura, application->GetBase()->GetOwner()))
            held.emplace_back(spellId, application);
    for (auto const& [spellId, application] : held)
    {
        auto const [first, last] = unit.GetAppliedAuras().equal_range(spellId);
        if (std::any_of(first, last, [application](auto const& applied) { return applied.second == application; }))
            unit.RemoveAura(application);
    }

    // A real player's far sight stays with its far player until MC21 moves its update into the serial part
    Player const* const looker = unit.ToPlayer();
    std::vector<DynamicObject*> dynObjects;
    for (DynamicObject* dynObject : unit.GetDynObjects())
        if (!(looker && !looker->GetSession()->IsHeadless() &&
              looker->GetGuidValue(PLAYER_FARSIGHT) == dynObject->GetGUID()) &&
            farControlled(LinkDynObj, dynObject))
            dynObjects.push_back(dynObject);
    for (DynamicObject* dynObject : dynObjects)
        if (std::ranges::find(unit.GetDynObjects(), dynObject) != unit.GetDynObjects().end())
            dynObject->Remove();

    std::vector<std::pair<std::uint32_t, Aura*>> singleHeld;
    for (auto const& [spellId, aura] : unit.GetOwnedAuras())
        if (aura->IsSingleTarget() && aura->GetCasterGUID() != unit.GetGUID())
            singleHeld.emplace_back(spellId, aura);
    for (auto const& [spellId, aura] : singleHeld)
        if (owns(spellId, aura) && farControlled(LinkSingleAura, ObjectAccessor::GetUnit(unit, aura->GetCasterGUID())))
            unit.RemoveOwnedAura(aura);
}
}  // namespace

std::vector<CutRecord> CutsNaming(std::uint64_t guid)
{
    std::vector<CutRecord> cuts;
    std::lock_guard<std::mutex> guard(cutLogMutex);
    std::size_t const held = std::min(cutLogCount, cutLog.size());
    for (std::size_t i = cutLogCount - held; i < cutLogCount; ++i)
    {
        CutRecord const& record = cutLog[i % cutLog.size()];
        if (record.unit == guid || record.other == guid)
            cuts.push_back(record);
    }
    return cuts;
}

void Census(Unit& unit, LinkAction action, LinkTally& tally)
{
    if (!unit.IsInWorld())
        return;

    Map* const map = unit.FindMap();
    if (!map)
        return;

    // The census's own lookups are not the subject's: a null subject leaves them uncounted
    Scope quiet(nullptr);
    if (action == LinkAction::Cut)
    {
        Cut(unit, map, tally);
        // The modules' walkers count only (bot links: batch G), into a tally of their own
        LinkTally walked;
        std::size_t const cutWalkers = linkWalkerCount.load(std::memory_order_acquire);
        for (std::size_t i = 0; i < cutWalkers; ++i)
            linkWalkers[i](unit, action, walked);
        return;
    }

    auto const link = [&](LinkFamily family, WorldObject const* other) { CountLink(tally, family, unit, other); };
    auto const linkUnit = [&](LinkFamily family, ObjectGuid const& guid)
    {
        if (guid)
            link(family, ObjectAccessor::GetUnit(unit, guid));
    };
    auto const linkObject = [&](LinkFamily family, ObjectGuid const& guid)
    {
        if (guid)
            link(family, ObjectAccessor::GetWorldObject(unit, guid));
    };

    link(LinkVictim, unit.GetVictim());
    for (Unit const* attacker : unit.getAttackers())
        link(LinkAttacker, attacker);

    CombatManager const& combat = unit.GetCombatManager();
    for (auto const& [guid, reference] : combat.GetPvECombatRefs())
        link(LinkCombatPvE, reference->GetOther(&unit));
    for (auto const& [guid, reference] : combat.GetPvPCombatRefs())
        link(LinkCombatPvP, reference->GetOther(&unit));

    ThreatManager const& threat = unit.GetThreatMgr();
    if (threat.GetThreatListSize())
        for (ThreatReference const* reference : threat.GetUnsortedThreatList())
            link(LinkThreat, reference->GetVictim());
    for (auto const& [guid, reference] : threat.GetThreatenedByMeList())
        link(LinkThreat, reference->GetOwner());

    linkUnit(LinkOwner, unit.GetOwnerGUID());
    linkUnit(LinkCharmer, unit.GetCharmerGUID());
    linkUnit(LinkCharmed, unit.GetCharmGUID());
    for (Unit const* controlled : unit.m_Controlled)
    {
        if (controlled->IsPet() || controlled->IsTotem())
            continue;
        link(controlled->HasUnitTypeMask(UNIT_MASK_GUARDIAN | UNIT_MASK_MINION) ? LinkGuardian : LinkControlled,
             controlled);
    }

    linkUnit(LinkPet, unit.GetPetGUID());
    for (std::size_t slot = SUMMON_SLOT_TOTEM_FIRE; slot < MAX_SUMMON_SLOT; ++slot)
        linkUnit(LinkTotem, unit.m_SummonSlot[slot]);

    link(LinkVehicle, unit.GetVehicleBase());
    if (Vehicle const* kit = unit.GetVehicleKit())
        for (auto const& [seatId, seat] : kit->Seats)
            linkUnit(LinkVehicle, seat.Passenger.Guid);

    // MC18: an applied aura another object owns is an area aura's application (a unit's or a dynamic object's); one
    // this unit owns names its caster, single-target or ordinary
    for (Aura const* aura : unit.GetSingleCastAuras())
        link(LinkSingleAura, aura->GetOwner());
    for (auto const& [spellId, aura] : unit.GetOwnedAuras())
        for (auto const& [guid, application] : aura->GetApplicationMap())
            link(LinkAreaAura, application->GetTarget());
    for (auto const& [spellId, application] : unit.GetAppliedAuras())
    {
        Aura const* const aura = application->GetBase();
        if (aura->GetOwner() != &unit)
            link(LinkAreaAura, aura->GetOwner());
        else if (aura->GetCasterGUID() != unit.GetGUID())
            linkObject(aura->IsSingleTarget() ? LinkSingleAura : LinkAuraCaster, aura->GetCasterGUID());
    }

    for (DynamicObject const* dynObject : unit.GetDynObjects())
        link(LinkDynObj, dynObject);
    for (ObjectGuid const& guid : unit.GetGameObjects())
        link(LinkGameObj, map->GetGameObject(guid));

    MotionMaster const* motion = unit.GetMotionMaster();
    if (motion->GetCurrentMovementGeneratorType() == FOLLOW_MOTION_TYPE)
        if (auto const* follower = dynamic_cast<AbstractFollower const*>(motion->top()))
            link(LinkFollow, follower->GetTarget());
    for (AbstractFollower const* follower : unit.GetFollowers())
        link(LinkFollow, follower->GetFollower());

    if (Creature const* creature = unit.ToCreature())
        if (CreatureGroup const* formation = creature->GetFormation())
            for (auto const& [member, info] : formation->GetMembers())
                link(LinkFormation, member);

    link(LinkCombo, unit.GetComboTarget());
    for (Unit const* holder : unit.GetComboPointHolders())
        link(LinkCombo, holder);

    if (TempSummon const* summon = unit.ToTempSummon())
        linkObject(LinkSummoner, summon->GetSummonerGUID());

    if (Player const* player = unit.ToPlayer())
    {
        if (::Group const* group = player->GetGroup())
            for (GroupReference const* member = group->GetFirstMember(); member; member = member->next())
                link(LinkGroupMember, member->GetSource());
        linkUnit(LinkSelection, player->GetTarget());
        link(LinkViewpoint, player->GetSeer());
        if (player->duel)
            link(LinkDuel, player->duel->Opponent);
        link(LinkTrade, player->GetTrader());
    }

    std::size_t const walkers = linkWalkerCount.load(std::memory_order_acquire);
    for (std::size_t i = 0; i < walkers; ++i)
        linkWalkers[i](unit, action, tally);
}

void Reset()
{
    std::lock_guard<std::mutex> guard(tableMutex);
    table.clear();
    totalCalls.fill(0);
    totalFar.fill(0);
    totalPackets = 0;
    totalPacketsFar = 0;
    lostHits = 0;

    {
        std::lock_guard<std::mutex> outsideGuard(outsideMutex);
        outsides.clear();
        outsideLost = 0;
    }

    {
        std::lock_guard<std::mutex> cleanupGuard(cleanupMutex);
        cleanups.clear();
        cleanupLost = 0;
    }

    // chunk-times.csv starts over with the next sampled pass
    std::lock_guard<std::mutex> cellsGuard(cellsMutex);
    cellsFileOpened = false;
    cellPasses.clear();
    cellPassesWritten = 0;
    cellClamps = 0;
}

// MC15e: the outside records, one line each, every frame resolved (wrappers kept), innermost first
static std::string WriteOutside(std::string const& path)
{
    std::vector<Outside> records;
    std::uint64_t lost = 0;
    {
        std::lock_guard<std::mutex> guard(outsideMutex);
        records = outsides;
        lost = outsideLost;
    }

    std::ofstream file(path, std::ios::trunc);
    if (!file)
        return Acore::StringFormat("reach: could not write {}", path);

    file << "game_ms\tmap\tsite\tchunk\tphase\tslot\twidened_x\twidened_y\tarea_x\tarea_y\tbeyond\tdepth"
            "\tsubject\tsubject_entered_xy\tsubject_now_xy\tinside_now\touter\touter_entered_xy"
            "\tnote_kind\tspell\taura_spell\ttriggered\tref_type\treason\ttarget_mask\ttargets\tsrc_xy\tdst_xy"
            "\tunit_target\toriginal_caster\tobject\tobject_xy\towner\tcentre_xy\tradius\tframes\n";
    auto const guid = [](std::uint64_t raw) { return raw ? ObjectGuid(raw).ToString() : std::string("-"); };
    auto const point = [](float x, float y) { return Acore::StringFormat("{:.1f},{:.1f}", x, y); };
    Resolver resolver;
    for (Outside const& record : records)
    {
        std::string frames;
        for (std::uintptr_t address : record.frames)
        {
            if (!address)
                break;
            if (!frames.empty())
                frames += " < ";
            frames += resolver.Resolve(address).text;
        }

        file << record.gameMs << '\t' << record.mapId << '\t' << SiteName(record.site) << '\t' << record.column << ','
             << record.row << '\t' << record.phase << '\t' << record.slot << '\t' << record.x.lo << '-' << record.x.hi
             << '\t' << record.y.lo << '-' << record.y.hi << '\t' << record.lowX << '-' << record.highX << '\t'
             << record.lowY << '-' << record.highY << '\t' << record.beyond << '\t' << record.depth << '\t'
             << guid(record.subject.guid) << '\t'
             << (record.subjectEntered ? point(record.subject.x, record.subject.y) : std::string("-")) << '\t'
             << point(record.nowX, record.nowY) << '\t' << (record.insideNow ? 1 : 0) << '\t' << guid(record.outer.guid)
             << '\t' << point(record.outer.x, record.outer.y) << '\t';
        if (record.hasNote)
        {
            ReachTrace::Note const& note = record.note;
            std::string targets;
            for (std::uint8_t target : note.targets)
                targets += Acore::StringFormat("{}{}", targets.empty() ? "" : "/", target);
            file << (note.kind == ReachTrace::Kind::SpellArea ? "spell_area" : "visibility") << '\t' << note.spellId
                 << '\t' << note.auraSpellId << '\t' << static_cast<int>(note.triggered) << '\t'
                 << static_cast<int>(note.referenceType) << '\t' << static_cast<int>(note.searchReason) << '\t'
                 << Acore::StringFormat("0x{:x}", note.targetMask) << '\t' << targets << '\t'
                 << (note.hasSrc ? point(note.srcX, note.srcY) : std::string("-")) << '\t'
                 << (note.hasDst ? point(note.dstX, note.dstY) : std::string("-")) << '\t' << guid(note.unitTarget)
                 << '\t' << guid(note.originalCaster) << '\t' << guid(note.objectGuid) << '\t'
                 << point(note.objectX, note.objectY) << '\t' << guid(note.owner) << '\t'
                 << point(note.centreX, note.centreY) << '\t' << Acore::StringFormat("{:.1f}", note.radius) << '\t';
        }
        else
            file << "-\t-\t-\t-\t-\t-\t-\t-\t-\t-\t-\t-\t-\t-\t-\t-\t-\t";
        file << frames << '\n';
    }
    return Acore::StringFormat("reach: {} outside records written to {} ({} not kept)", records.size(), path, lost);
}

// MC19c: the far finds while signing off, one line each, every frame resolved, innermost first
static std::string WriteCleanupFar(std::string const& path)
{
    std::vector<CleanupFar> records;
    std::uint64_t lost = 0;
    {
        std::lock_guard<std::mutex> guard(cleanupMutex);
        records = cleanups;
        lost = cleanupLost;
    }

    std::ofstream file(path, std::ios::trunc);
    if (!file)
        return Acore::StringFormat("reach: could not write {}", path);

    file << "game_ms\tmap\tsubject\tsubject_entry\tfound\tfound_entry\tdistance\tframes\n";
    Resolver resolver;
    for (CleanupFar const& record : records)
    {
        std::string frames;
        for (std::uintptr_t address : record.frames)
        {
            if (!address)
                break;
            if (!frames.empty())
                frames += " < ";
            frames += resolver.Resolve(address).text;
        }

        file << record.gameMs << '\t' << record.mapId << '\t' << ObjectGuid(record.subject).ToString() << '\t'
             << record.subjectEntry << '\t' << ObjectGuid(record.found).ToString() << '\t' << record.foundEntry << '\t'
             << Acore::StringFormat("{:.0f}", record.distance) << '\t' << frames << '\n';
    }
    return Acore::StringFormat("reach: {} cleanup far records written to {} ({} not kept)", records.size(), path, lost);
}

std::vector<std::string> Report(std::size_t top, std::string const& tsvPath)
{
    std::vector<Hit> hits;
    std::array<std::uint64_t, SiteCount> calls{};
    std::array<std::uint64_t, SiteCount> distant{};
    std::uint64_t packets = 0;
    std::uint64_t packetsFar = 0;
    std::uint64_t lost = 0;
    {
        std::lock_guard<std::mutex> guard(tableMutex);
        hits.reserve(table.size());
        for (auto const& [key, hit] : table)
            hits.push_back(hit);
        calls = totalCalls;
        distant = totalFar;
        packets = totalPackets;
        packetsFar = totalPacketsFar;
        lost = lostHits;
    }

    // Entries that resolve to the same two callers (and opcode) are one line
    std::map<std::tuple<std::size_t, std::uint32_t, std::string, std::string>, Group> groups;
    {
        Resolver resolver;
        for (Hit const& hit : hits)
        {
            std::array<std::string, 2> callers;
            std::size_t found = 0;
            for (std::uintptr_t address : hit.frames)
            {
                if (!address || found == callers.size())
                    continue;
                Frame const& frame = resolver.Resolve(address);
                if (!frame.wrapper)
                    callers[found++] = frame.text;
            }

            Group& group = groups[std::make_tuple(hit.site, hit.opcode, callers[0], callers[1])];
            if (!group.count || hit.maximum > group.best.maximum)
                group.best = hit;
            group.site = hit.site;
            group.opcode = hit.opcode;
            group.caller = callers[0];
            group.next = callers[1];
            group.count += hit.count;
        }
    }

    std::vector<Group const*> ranked;
    ranked.reserve(groups.size());
    for (auto const& [key, group] : groups)
        ranked.push_back(&group);
    std::sort(ranked.begin(), ranked.end(), [](Group const* a, Group const* b) { return a->count > b->count; });

    std::vector<std::string> lines;
    std::string sites;
    for (std::size_t site = 0; site < SiteCount; ++site)
        if (calls[site])
            sites += Acore::StringFormat(" {} {}/{}", SiteNames[site], distant[site], calls[site]);
    lines.push_back(Acore::StringFormat("reach: far/lookups by site:{}; packets far/sent {}/{}; unfiled far hits {}; "
                                        "{} callers",
                                        sites.empty() ? " none" : sites, packetsFar, packets, lost, ranked.size()));

    std::ofstream tsv(tsvPath, std::ios::trunc);
    if (tsv)
        tsv << "count\tsite\tmax_yd\tcaller\tnext_caller\tmap\tsubject_type\tsubject_entry\tfound_type\tfound_entry"
               "\topcode\n";
    for (std::size_t i = 0; i < ranked.size(); ++i)
    {
        Group const& group = *ranked[i];
        Hit const& best = group.best;
        std::string const opcode = OpcodeText(group);
        if (tsv)
            tsv << group.count << '\t' << SiteName(group.site) << '\t' << static_cast<std::uint32_t>(best.maximum)
                << '\t' << group.caller << '\t' << group.next << '\t' << best.mapId << '\t'
                << TypeName(best.subjectType) << '\t' << best.subjectEntry << '\t' << TypeName(best.foundType)
                << '\t' << best.foundEntry << '\t' << opcode << '\n';
        if (i < top)
            lines.push_back(Acore::StringFormat("{} x {}{}{} max {:.0f} yd: {} <- {} (map {}: {} {} -> {} {})",
                                                group.count, SiteName(group.site), opcode.empty() ? "" : " ", opcode,
                                                best.maximum, group.caller, group.next.empty() ? "-" : group.next,
                                                best.mapId, TypeName(best.subjectType), best.subjectEntry,
                                                TypeName(best.foundType), best.foundEntry));
    }
    lines.push_back(tsv ? Acore::StringFormat("reach: table written to {}", tsvPath)
                        : Acore::StringFormat("reach: could not write {}", tsvPath));
    lines.push_back(WriteOutside(tsvPath.substr(0, tsvPath.find_last_of("\\/") + 1) + "reach-outside.tsv"));
    lines.push_back(WriteCleanupFar(tsvPath.substr(0, tsvPath.find_last_of("\\/") + 1) + "reach-cleanup-far.tsv"));
    {
        std::lock_guard<std::mutex> guard(cellsMutex);
        lines.push_back(Acore::StringFormat("reach: chunk-times.csv {} sampled passes, {} clamped, sample {}",
                                            cellPassesWritten, cellClamps,
                                            cellsOn.load(std::memory_order_relaxed) ? "on" : "off"));
    }
    return lines;
}
}  // namespace ReachCounter

namespace ReachTrace
{
thread_local Note const* current = nullptr;

namespace
{
void FillObject(Note& note, WorldObject const& object)
{
    note.objectType = static_cast<std::uint8_t>(object.GetTypeId());
    note.objectEntry = object.GetEntry();
    note.objectGuid = object.GetGUID().GetRawValue();
    note.objectX = object.GetPositionX();
    note.objectY = object.GetPositionY();
    Unit const* const unit = object.ToUnit();
    note.owner = unit ? unit->GetOwnerGUID().GetRawValue() : 0;
}
}  // namespace

bool Mark::BeginSpell(Spell const& spell, Position const* centre, float radius, std::uint8_t searchReason,
                      std::uint8_t referenceType)
{
    _note = Note();
    _note.kind = Kind::SpellArea;
    SpellInfo const* const info = spell.GetSpellInfo();
    _note.spellId = info ? info->Id : 0;
    SpellInfo const* const aura = spell.GetTriggeredByAuraSpellInfo();
    _note.auraSpellId = aura ? aura->Id : 0;
    _note.referenceType = referenceType;
    _note.searchReason = searchReason;
    _note.triggered = spell.IsTriggered() ? 1 : 0;
    _note.targetMask = spell.m_targets.GetTargetMask();
    if (info)
        for (std::size_t effect = 0; effect < MAX_SPELL_EFFECTS; ++effect)
        {
            _note.targets[effect * 2] = static_cast<std::uint8_t>(info->Effects[effect].TargetA.GetTarget());
            _note.targets[effect * 2 + 1] = static_cast<std::uint8_t>(info->Effects[effect].TargetB.GetTarget());
        }
    _note.hasSrc = spell.m_targets.HasSrc();
    _note.hasDst = spell.m_targets.HasDst();
    if (_note.hasSrc)
    {
        _note.srcX = spell.m_targets.GetSrcPos()->GetPositionX();
        _note.srcY = spell.m_targets.GetSrcPos()->GetPositionY();
    }
    if (_note.hasDst)
    {
        _note.dstX = spell.m_targets.GetDstPos()->GetPositionX();
        _note.dstY = spell.m_targets.GetDstPos()->GetPositionY();
    }
    _note.unitTarget = spell.m_targets.GetUnitTargetGUID().GetRawValue();
    Unit const* const original = spell.GetOriginalCaster();
    _note.originalCaster = original ? original->GetGUID().GetRawValue() : 0;
    if (WorldObject const* const caster = spell.GetCaster())
        FillObject(_note, *caster);
    if (centre)
    {
        _note.centreX = centre->GetPositionX();
        _note.centreY = centre->GetPositionY();
    }
    _note.radius = radius;
    _previous = current;
    current = &_note;
    return true;
}

bool Mark::BeginObject(WorldObject const& object, float radius)
{
    _note = Note();
    _note.kind = Kind::Visibility;
    FillObject(_note, object);
    _note.centreX = object.GetPositionX();
    _note.centreY = object.GetPositionY();
    _note.radius = radius;
    _previous = current;
    current = &_note;
    return true;
}
}  // namespace ReachTrace
