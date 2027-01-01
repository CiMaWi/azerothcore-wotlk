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

#include "PathGenerator.h"
#include "Battleground.h"
#include "CornerGround.h"
#include "CornerPath.h"
#include "Creature.h"
#include "DetourCommon.h"
#include "FloorGrid.h"
#include "GameTime.h"
#include "Geometry.h"
#include "LightweightPerf.h"
#include "Log.h"
#include "MMapMgr.h"
#include "Map.h"
#include "MapHeights.h"
#include "Metric.h"
#include "Player.h"
#include "PricedEnds.h"
#include "Random.h"
#include "Transport.h"
#include "VesselFrame.h"
#include "WaterWay.h"
#include "WorldSession.h"
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <utility>
#include <vector>

void (*PathGenerator::CalculatePathTimeHook)(PathGenerator::PathCall const& call) = nullptr;
void (*PathGenerator::CornerSearchHook)(PathGenerator::CornerSearch const& search) = nullptr;
PathGenerator::SwimLimits (*PathGenerator::SwimLimitsHook)(Player const& bot) = nullptr;

// The floors CreateFilter gives, as tests/corner-path-selftest.cpp writes them (CheckJumpLinkFloors): the jump links
// are in those of a bot and its pets, and in no other
static_assert(NAV_JUMP == 0x80 && MMAP::NAV_KINDS == 0xff && MMAP::CORNER_FLOOR_INCLUDE == 0xe9 &&
              MMAP::CORNER_FLOOR_EXCLUDE == 0x16 && MMAP::BOT_PET_FLOOR == 0xf1 &&
              MMAP::BOT_PET_SWIMMER_FLOOR == 0xfb && MMAP::WALKER_FLOOR == 0x71 && MMAP::WALKER_SWIMMER_FLOOR == 0x7b,
              "the floors of MMapMgr.h and of the selftest's CheckJumpLinkFloors must be the same");

// The polygons one ray records (BuildRayPath, BuildVesselPath): the last one gives the height where the ray stops
static constexpr int RAY_MAX_POLYS = 256;

// Blades Edge Arena Ropes normalization
namespace
{
    // Times one call for PathGenerator::CalculatePathTimeHook; without a hook it reads no clock
    class CalculatePathTimer
    {
    public:
        CalculatePathTimer(void (*hook)(PathGenerator::PathCall const&), PathGenerator::PathCall& call,
                           std::chrono::steady_clock::time_point& began,
                           std::chrono::steady_clock::time_point& heightsBegan)
            : _hook(hook), _call(call), _began(began), _heightsBegan(heightsBegan)
        {
            if (!_hook)
                return;

            _heightsBegan = {};
            _began = std::chrono::steady_clock::now();
        }

        ~CalculatePathTimer()
        {
            if (!_hook)
                return;

            auto const ended = std::chrono::steady_clock::now();
            _call.nanoseconds = Nanoseconds(ended - _began);
            if (_heightsBegan != std::chrono::steady_clock::time_point{})
                _call.heightsNs = Nanoseconds(ended - _heightsBegan);

            _hook(_call);
        }

        CalculatePathTimer(CalculatePathTimer const&) = delete;
        CalculatePathTimer& operator=(CalculatePathTimer const&) = delete;

        static uint64 Nanoseconds(std::chrono::steady_clock::duration elapsed)
        {
            return uint64(std::chrono::duration_cast<std::chrono::nanoseconds>(elapsed).count());
        }

    private:
        void (*_hook)(PathGenerator::PathCall const&);
        PathGenerator::PathCall& _call;
        std::chrono::steady_clock::time_point& _began;
        std::chrono::steady_clock::time_point& _heightsBegan;
    };

    constexpr float BLADE_EDGE_ROPE_SNAP_DIST = 1.5f;
    constexpr float BLADE_EDGE_ROPE_SNAP_DIST2 = BLADE_EDGE_ROPE_SNAP_DIST * BLADE_EDGE_ROPE_SNAP_DIST;

    struct BladeEdgeArenaRope
    {
        G3D::Vector3 Start;
        G3D::Vector3 End;
        float Sag;
    };

    static const std::array<BladeEdgeArenaRope, 2> BladeEdgeArenaRopes =
    {{
        {
            {6243.1523f, 267.53094f, 10.929295f},
            {6245.9717f, 271.29346f, 10.879172f},
            0.43f
        },
        {
            {6234.3213f, 256.29733f, 11.002348f},
            {6231.3247f, 252.58781f, 10.976968f},
            0.46f
        }
    }};

    bool IsOutsideExpandedXYBounds(G3D::Vector3 const& point, BladeEdgeArenaRope const& rope)
    {
        float const minX = std::min(rope.Start.x, rope.End.x) - BLADE_EDGE_ROPE_SNAP_DIST;
        float const maxX = std::max(rope.Start.x, rope.End.x) + BLADE_EDGE_ROPE_SNAP_DIST;
        float const minY = std::min(rope.Start.y, rope.End.y) - BLADE_EDGE_ROPE_SNAP_DIST;
        float const maxY = std::max(rope.Start.y, rope.End.y) + BLADE_EDGE_ROPE_SNAP_DIST;

        return point.x < minX || point.x > maxX || point.y < minY || point.y > maxY;
    }

    bool GetClosestPointOnBladeEdgeArenaRope(G3D::Vector3 const& point, BladeEdgeArenaRope const& rope, G3D::Vector3& closestPoint)
    {
        G3D::Vector3 const ropeVector = rope.End - rope.Start;

        float const ropeLength2XY = ropeVector.x * ropeVector.x + ropeVector.y * ropeVector.y;
        if (ropeLength2XY < 0.00001f)
            return false;

        G3D::Vector3 const pointVector = point - rope.Start;

        float t = (pointVector.x * ropeVector.x + pointVector.y * ropeVector.y) / ropeLength2XY;
        t = std::clamp(t, 0.0f, 1.0f);

        float const closestX = rope.Start.x + ropeVector.x * t;
        float const closestY = rope.Start.y + ropeVector.y * t;

        float const dx = point.x - closestX;
        float const dy = point.y - closestY;

        // If the point is already too far in XY, it cannot be within the 3D snap radius.
        if (dx * dx + dy * dy >= BLADE_EDGE_ROPE_SNAP_DIST2)
            return false;

        float const linearZ = rope.Start.z + (rope.End.z - rope.Start.z) * t;
        float const sagZ = rope.Sag * std::sin(M_PI * t);

        closestPoint = { closestX, closestY, linearZ - sagZ };
        return true;
    }

    bool TrySnapToBladeEdgeArenaRope(G3D::Vector3& point)
    {
        bool snapped = false;
        float bestDist2 = BLADE_EDGE_ROPE_SNAP_DIST2;
        G3D::Vector3 bestPoint;

        for (BladeEdgeArenaRope const& rope : BladeEdgeArenaRopes)
        {
            if (IsOutsideExpandedXYBounds(point, rope))
                continue;

            G3D::Vector3 closestPoint;
            if (!GetClosestPointOnBladeEdgeArenaRope(point, rope, closestPoint))
                continue;

            float const dist2 = (point - closestPoint).squaredLength();
            if (dist2 < bestDist2)
            {
                bestDist2 = dist2;
                bestPoint = closestPoint;
                snapped = true;
            }
        }

        if (snapped)
            point = bestPoint;

        return snapped;
    }
}

 ////////////////// PathGenerator //////////////////
PathGenerator::PathGenerator(WorldObject const* owner) :
    _type(PATHFIND_BLANK), _useStraightPath(false), _forceDestination(false),
    _slopeCheck(false), _useRaycast(false),
    _endPosition(G3D::Vector3::zero()), _source(owner), _navMesh(nullptr),
    _navMeshQuery(nullptr)
{
    //if (sDisableMgr->IsPathfindingEnabled(_sourceUnit->FindMap()))
    {
        _navMesh = _source->GetMap()->GetMapCollisionData().GetMMapData().GetNavMesh();
        _navMeshQuery = _source->GetMap()->GetMapCollisionData().GetMMapData().GetNavMeshQuery();
    }

    CreateFilter();
}

PathGenerator::PathGenerator(dtNavMesh const* navMesh, dtNavMeshQuery const* navMeshQuery, dtQueryFilterExt const& filter) :
    _type(PATHFIND_BLANK), _useStraightPath(false), _forceDestination(false),
    _slopeCheck(false), _useRaycast(false),
    _endPosition(G3D::Vector3::zero()), _source(nullptr), _navMesh(navMesh),
    _navMeshQuery(navMeshQuery), _filter(filter)
{
    _queryGiven = true;
}

PathGenerator::~PathGenerator()
{
}

bool PathGenerator::CalculatePath(float destX, float destY, float destZ, bool forceDest)
{
    float x, y, z;
    _source->GetPosition(x, y, z);

    return CalculatePath(x, y, z, destX, destY, destZ, forceDest);
}

bool PathGenerator::CalculatePath(float x, float y, float z, float destX, float destY, float destZ, bool forceDest)
{
    if (!Acore::IsValidMapCoord(destX, destY, destZ) || !Acore::IsValidMapCoord(x, y, z))
        return false;

    _call = PathCall{_source, _cornerBot, _caller};
    CalculatePathTimer const timer(CalculatePathTimeHook, _call, _callBegan, _heightsBegan);
    METRIC_DETAILED_EVENT("mmap_events", "CalculatePath", "");

    G3D::Vector3 dest(destX, destY, destZ);
    SetEndPosition(dest);

    G3D::Vector3 start(x, y, z);
    SetStartPosition(start);

    _forceDestination = forceDest;
    _searchStatus = 0;
    _cornerSearch = CornerSearch();
    _stretches.clear();
    _vesselAnswer = false;
    // map-chunks MC32: a query taken from the map is taken again at each calculation, as a movement generator keeps
    // its path object over passes that may run on other threads (MMapData::GetNavMeshQuery: a phase's thread has its
    // own); a given query stays. The mesh and its tables are taken with it from the same map, so a path object whose
    // unit was teleported to another map never pairs one map's query with another's mesh
    if (!_queryGiven)
    {
        MMapData& mmap = _source->GetMap()->GetMapCollisionData().GetMMapData();
        _navMesh = mmap.GetNavMesh();
        _navMeshQuery = mmap.GetNavMeshQuery();
        _cornerTables = mmap.GetMeshTables();
    }

    // The search bound (SearchBound.h, pathing PA158): a bounded caller's range and cost bound by the straight line on
    // the map; a caller's own limit stands before the cost bound
    Acore::CornerPath::BoundRule const rule = Acore::CornerPath::RuleFor(
        _caller, std::hypot(destX - x, destY - y), _lengthLimit > 0.0f || _costLimit > 0.0f);
    _ruleBound = rule.costBound;

    // Vessel mode is decided at each call: a movement generator keeps its path object over many calls, and its unit
    // boards or leaves between two of them.
    if (CalculateVesselPath(start, dest))
    {
        _vesselAnswer = true;
        _call.noSearch = NoSearch::VESSEL;
        return true;
    }

    // make sure navMesh works - we can run on map w/o mmap (a map with path finding off has a mesh without tiles
    // and no tables)
    // check if the start and end point have a .mmtile loaded (can we pass via not loaded tile on the way?)
    Unit const* _sourceUnit = _source->ToUnit();
    if (!_navMesh || !_navMeshQuery || !_cornerTables ||
        (_sourceUnit && _sourceUnit->HasUnitState(UNIT_STATE_IGNORE_PATHFINDING)))
    {
        _call.noSearch =
            !_navMesh || !_navMeshQuery || !_cornerTables ? NoSearch::NO_TABLES : NoSearch::IGNORED;
        BuildShortcut();
        _type = PathType(PATHFIND_NORMAL | PATHFIND_NOT_USING_PATH);
        return true;
    }

    // An end under water, before the tiles: the open sea has none everywhere. The bound's range holds there too.
    if (_cornerBot && !_useRaycast && !rule.refused && BuildWaterPath(start, dest))
        return true;

    bool const startTile = HaveTile(start);
    bool const destTile = HaveTile(dest);
    if (!startTile || !destTile)
    {
        _call.noSearch = NoSearch::NO_TILE;
        // A unit of the corner search holds its map's whole mesh: a point outside every tile has no floor, so there is
        // no way (pathing PA115b; DP.17: a line the mesh does not carry is no answer) unless the floor does not bind
        // the unit (AnswerNoCornerWay). The ray keeps its line.
        if (!_useRaycast)
            AnswerNoCornerWay(startTile, destTile, KeepsLineOffFloor(start, dest));
        else
        {
            BuildShortcut();
            _type = PathType(PATHFIND_NORMAL | PATHFIND_NOT_USING_PATH);
        }

        return true;
    }

    // Over the bound's range a bounded caller gets no way and no search runs: the answer of a search that found no
    // way within its bound (BuildCornerPath), built here as AnswerNoCornerWay would give a stated place its line
    if (rule.refused)
    {
        _call.noSearch = NoSearch::OVER_RANGE;
        BuildShortcut();
        _type = PathType(PATHFIND_NOPATH | PATHFIND_SHORT);
        _searchStatus = DT_FAILURE | DT_BUFFER_TOO_SMALL;
        _cornerSearch.source = _source;
        _cornerSearch.bot = _cornerBot;
        _cornerSearch.caller = _caller;
        _cornerSearch.refused = true;
        _cornerSearch.answer = _refusalIsAnswer;
        if (void (*const hook)(CornerSearch const&) = CornerSearchHook)
            hook(_cornerSearch);

        if (!_refusalIsAnswer)
            TellBoundHit("refused at range", Acore::CornerPath::SEARCH_RANGE_YARDS, start, dest);

        return true;
    }

    // An owner's generator searches on its map's own query; one built on a caller's query has no source
    if (_source)
        ReachCounter::Shared(ReachCounter::SharedPathSearch);

    UpdateFilter();

    // Every unit's world path is one search that turns only at corners (pathing PA115a, PA115d1). A question to the
    // surface (raycast) stays Detour's.
    if (_useRaycast)
    {
        _call.noSearch = NoSearch::RAY;
        BuildRayPath(start, dest);
    }
    else
        BuildCornerPath(start, dest);

    return true;
}

// How far over its polygons a moving floor's top may stand (Acore::CornerPath::FloorAt): the place lookup's high box
static constexpr float MOVED_TOP_REACH_YARDS = 50.0f;

// The moving floors (pathing PA.42 item 4): the kinds of the map's moving floors that are away from their rest now
// (Battleground::GetMovingFloorsAway), 0 on a map that is no battleground's. On a battleground's map only on its thread.
// A battleground's base map (MapInstanced, instance id 0: the route check's and the tools' map) is no BattlegroundMap
// and has no moving floor away.
static uint16 MovingFloorsAway(Map const* map)
{
    BattlegroundMap const* bgMap = map && map->GetInstanceId() ? map->ToBattlegroundMap() : nullptr;
    Battleground const* bg = bgMap ? bgMap->GetBG() : nullptr;
    return bg ? bg->GetMovingFloorsAway() : 0;
}

// The moving floors' rule, the one place every search of the world asks (a way, a region, the nearest ends, the ray,
// the pieces' check): while kinds of the map's moving floors are away, a start on a top of one of them walks that top
// alone and every other start walks round them (Acore::CornerPath::FloorAt). The top's polygons lie where it rests:
// a search from it runs at that height and its points are lifted by `rise`, the start's own height over its polygon,
// which is the top's live height.
struct Island
{
    uint16 kinds = 0;                // the floor the search walks
    Acore::CornerPath::Place start;  // the start's place on its top; ref 0: the start stands on no top that moved
    float rise = 0.0f;
};

static Island IslandOf(Map const* map, dtNavMeshQuery const& query, float const* startPoint, uint16 kinds)
{
    Island island;
    island.kinds = kinds;
    uint16 const away = MovingFloorsAway(map);
    if (!(kinds & away))
        return island;

    Acore::CornerPath::MovedFloor const moved =
        Acore::CornerPath::FloorAt(query, startPoint, kinds, away, MOVED_TOP_REACH_YARDS);
    island.kinds = moved.kinds;
    if (moved.top)
    {
        island.start.ref = moved.top;
        dtVcopy(island.start.pos, moved.onTop);
        island.rise = std::max(0.0f, startPoint[1] - moved.onTop[1]);
    }

    return island;
}

// A goal's place for a start on a top that moved: a point on a top of its kind (its own, or the kind's other tops,
// which no way joins to it); no other goal has one
static bool IslandPlace(dtNavMeshQuery const& query, Island const& island, float const* point,
                        Acore::CornerPath::Place& place)
{
    Acore::CornerPath::MovedFloor const moved =
        Acore::CornerPath::FloorAt(query, point, island.kinds, island.kinds, MOVED_TOP_REACH_YARDS);
    place.ref = moved.top;
    dtVcopy(place.pos, moved.onTop);
    return moved.top != 0;
}

std::size_t PathRegion::FitPoints()
{
    Acore::PricedEnds::Fit fit;
    std::size_t const cut = std::erase_if(points, [&](Point const& point)
    {
        return !fit.Take(double(point.at.x) - centre.x, double(point.at.y) - centre.y, double(point.at.z) - centre.z);
    });
    least = 0.0f;
    greatest = float(fit.Greatest());
    below = float(fit.Below());
    above = float(fit.Above());
    return cut;
}

bool PathGenerator::CalculateRegionPath(float x, float y, float z, PathRegion const& region)
{
    G3D::Vector3 const& centre = region.centre;
    if (!Acore::IsValidMapCoord(centre.x, centre.y, centre.z) || !Acore::IsValidMapCoord(x, y, z))
        return false;

    _call = PathCall{_source, _cornerBot, _caller};
    CalculatePathTimer const timer(CalculatePathTimeHook, _call, _callBegan, _heightsBegan);
    METRIC_DETAILED_EVENT("mmap_events", "CalculateRegionPath", "");

    SetEndPosition(centre);
    G3D::Vector3 const start(x, y, z);
    SetStartPosition(start);

    _forceDestination = false;
    _searchStatus = 0;
    _cornerSearch = CornerSearch();
    _stretches.clear();
    _vesselAnswer = false;
    _ruleBound = 0.0f;
    // map-chunks MC32: as CalculatePath, the mesh, its tables and the query from the unit's map
    if (!_queryGiven)
    {
        MMapData& mmap = _source->GetMap()->GetMapCollisionData().GetMMapData();
        _navMesh = mmap.GetNavMesh();
        _navMeshQuery = mmap.GetNavMeshQuery();
        _cornerTables = mmap.GetMeshTables();
    }

    // aboard a transport there is no world floor under the unit to search from
    if (_source->GetTransport())
    {
        _call.noSearch = NoSearch::TRANSPORT;
        BuildShortcut();
        _type = PATHFIND_NOPATH;
        return true;
    }

    Unit const* unit = _source->ToUnit();
    if (!_navMesh || !_navMeshQuery || !_cornerTables || (unit && unit->HasUnitState(UNIT_STATE_IGNORE_PATHFINDING)))
    {
        _call.noSearch =
            !_navMesh || !_navMeshQuery || !_cornerTables ? NoSearch::NO_TABLES : NoSearch::IGNORED;
        // the line to the region's point nearest the start, as CalculatePath's line to its end
        float const dx = x - centre.x;
        float const dy = y - centre.y;
        float const across = std::sqrt(dx * dx + dy * dy);
        float const radius = std::clamp(across, region.least, std::max(region.least, region.greatest));
        G3D::Vector3 end = centre;
        if (across > 0.01f)
        {
            end.x += dx / across * radius;
            end.y += dy / across * radius;
        }
        else
            end.x += radius;

        SetActualEndPosition(end);
        BuildShortcut();
        _type = PathType(PATHFIND_NORMAL | PATHFIND_NOT_USING_PATH);
        return true;
    }

    bool const startTile = HaveTile(start);
    bool const centreTile = HaveTile(centre);
    if (!startTile || !centreTile)
    {
        _call.noSearch = NoSearch::NO_TILE;
        AnswerNoCornerWay(startTile, centreTile, KeepsLineOffFloor(start, centre));
        return true;
    }

    if (_source)
        ReachCounter::Shared(ReachCounter::SharedPathSearch);

    UpdateFilter();
    BuildCornerPath(start, centre, &region);
    return true;
}

// Vessel mode: a unit aboard a transport whose model has a deck mesh gets its path on that mesh, in the vessel's own
// coordinates, and the answer in world points. Returns false when the call is not one for vessel mode; the world's
// search then runs as it always did.
//
// Rule 1, no mesh: a transport without a mesh (no file, no folder, a size other than 1) takes the world's code path
// unchanged, straight line included. A unit on a vehicle and a unit on the ground are untouched. A unit on the dock
// that asks for a point on a deck paths on the world's mesh.
//
// Rule 2, deck to dock: an end that is not on the deck (a point on the dock, in the water) is PATHFIND_NOPATH, with
// no straight line; so is a start off the deck's mesh. The rule is this answer only: what a caller does with it is
// the caller's (the point generator and MoveSplineInit::MoveTo start a straight two-point move on no path, as for a
// creature on the ground).
//
// None of the world's lookups runs on the vessel's coordinates, where they would read the world at an offset or
// decide a straight line off the deck: the tile check, the player's shortcut over a hole in the mesh, the water at
// the ends with the swim, fly and fall shortcut, the ground height of each point (NormalizePath, also in
// BuildShortcut), the slope check with its water test, and the forced destination. BuildVesselPath says what each
// case answers instead. UpdateFilter reads the unit's own world position and runs as on the ground.
//
// The spline tells "aboard" by the unit's movement flag and transport guid (MoveSplineInit::Launch), this test by
// the transport pointer. The two can differ while a unit boards or leaves. That is harmless: the points returned are
// world points, right for both, and the spline turns them into offsets itself when it moves the unit aboard.
bool PathGenerator::CalculateVesselPath(G3D::Vector3 const& start, G3D::Vector3 const& dest)
{
    Unit const* unit = _source->ToUnit();
    if (!unit || unit->GetVehicle())
        return false;

    Transport const* transport = unit->GetTransport();
    if (!transport || transport->FindMap() != unit->FindMap())
        return false;

    // a unit told to ignore the mesh gets the world's straight line, as before
    std::shared_ptr<dtNavMesh const> const& navMesh = transport->GetVesselNavMesh();
    if (!navMesh || unit->HasUnitState(UNIT_STATE_IGNORE_PATHFINDING))
        return false;

    // a vessel sails from map to map: the query is the one of the map the unit is on now
    dtNavMeshQuery const* navMeshQuery = unit->GetMap()->GetMapCollisionData().GetMMapData().GetVesselNavMeshQuery(transport->GetDisplayId(), navMesh);
    if (!navMeshQuery)
        return false;

    // The vessel's pose at this call turns both ways. A call that starts at the unit takes the unit's own offset,
    // which is exact; its world position is that offset turned by the pose of the vessel's last move.
    VesselFrame::Pose const pose{ transport->GetPositionX(), transport->GetPositionY(), transport->GetPositionZ(), transport->GetOrientation() };

    G3D::Vector3 startOffset = start;
    if (start.x == unit->GetPositionX() && start.y == unit->GetPositionY() && start.z == unit->GetPositionZ())
        startOffset = G3D::Vector3(unit->GetTransOffsetX(), unit->GetTransOffsetY(), unit->GetTransOffsetZ());
    else
        VesselFrame::ToOffset(pose, startOffset.x, startOffset.y, startOffset.z);

    G3D::Vector3 endOffset = dest;
    VesselFrame::ToOffset(pose, endOffset.x, endOffset.y, endOffset.z);

    UpdateFilter();

    // The deck's rule (navigation NV.25): a unit that walks ground walks a deck's steep ground too. Ashore a bot keeps
    // off steep mountainsides (CreateFilter); a deck has none, and its steep polygons join one part of the deck to the
    // next. Creatures and real players take steep ground already. The search gets a copy: the unit's own filter stays
    // as it is for its next call on the world's mesh. Transport's deck-place helpers search by the same rule.
    dtQueryFilterExt deckFilter = _filter;
    if (deckFilter.getIncludeFlags() & NAV_GROUND)
    {
        uint16 includeFlags = deckFilter.getIncludeFlags();
        uint16 excludeFlags = deckFilter.getExcludeFlags();
        includeFlags |= NAV_GROUND_STEEP;
        excludeFlags &= ~uint16(NAV_GROUND_STEEP);
        deckFilter.setIncludeFlags(includeFlags);
        deckFilter.setExcludeFlags(excludeFlags);
    }

    Movement::PointsArray points;
    PathType const type = FindVesselPath(navMesh.get(), navMeshQuery, deckFilter, startOffset, endOffset, points, _lengthLimit, _useStraightPath, _useRaycast,
                                         &_stretches);

    if ((type & PATHFIND_NOPATH) || points.size() < 2)
    {
        // As on the ground, no path still carries the two ends, since callers read GetPath() before the type. It is
        // an answer, not a line to walk: the type says no path (and PATHFIND_SHORT with it: none within the
        // caller's length limit).
        _pathPoints.resize(2);
        _pathPoints[0] = start;
        _pathPoints[1] = dest;
        _type = PathType(PATHFIND_NOPATH | (type & PATHFIND_SHORT));
        return true;
    }

    _pathPoints.resize(points.size());
    for (std::size_t i = 0; i < points.size(); ++i)
    {
        G3D::Vector3 point = points[i];
        VesselFrame::ToWorld(pose, point.x, point.y, point.z);
        _pathPoints[i] = point;
    }

    SetActualEndPosition(_pathPoints.back());
    _type = type;
    return true;
}

PathType PathGenerator::FindVesselPath(dtNavMesh const* navMesh, dtNavMeshQuery const* navMeshQuery, dtQueryFilterExt const& filter,
    G3D::Vector3 const& start, G3D::Vector3 const& end, Movement::PointsArray& points, float lengthLimit, bool useStraightPath, bool useRaycast,
    Acore::PathStretches::Stretches* stretches)
{
    points.clear();
    if (stretches)
        stretches->clear();

    if (!navMesh || !navMeshQuery)
        return PATHFIND_NOPATH;

    // The search runs in a path object of its own, without an owner: it shares the world's place rule and corner
    // search (CornerPlaceOf, Acore::CornerPath::FindPath) and cannot reach a world lookup. The slope check stays off.
    PathGenerator search(navMesh, navMeshQuery, filter);
    search._lengthLimit = lengthLimit;
    search._useStraightPath = useStraightPath;
    search._useRaycast = useRaycast;
    PathType const type = search.BuildVesselPath(start, end, points);
    if (stretches)
        *stretches = std::move(search._stretches);

    return type;
}

namespace
{
    // Detour's random callback for a deck place: numbers in [0, 1)
    float VesselRandom()
    {
        return static_cast<float>(rand_norm());
    }

    // the deck polygon nearest a point in Detour's order, by the search's two boxes (GetPolyByLocation)
    dtPolyRef FindVesselPoly(dtNavMeshQuery const* navMeshQuery, dtQueryFilterExt const& filter, float const* point, float* closestPoint)
    {
        float const nearExtents[VERTEX_SIZE] = { 3.0f, 5.0f, 3.0f };
        float const farExtents[VERTEX_SIZE] = { 3.0f, 50.0f, 3.0f };

        dtPolyRef polyRef = INVALID_POLYREF;
        if (dtStatusSucceed(navMeshQuery->findNearestPoly(point, nearExtents, &filter, &polyRef, closestPoint)) && polyRef != INVALID_POLYREF)
            return polyRef;

        polyRef = INVALID_POLYREF;
        if (dtStatusSucceed(navMeshQuery->findNearestPoly(point, farExtents, &filter, &polyRef, closestPoint)) && polyRef != INVALID_POLYREF)
            return polyRef;

        return INVALID_POLYREF;
    }
}

bool PathGenerator::FindVesselNearestPoint(dtNavMeshQuery const* navMeshQuery, dtQueryFilterExt const& filter, G3D::Vector3 const& offset, G3D::Vector3& point)
{
    if (!navMeshQuery)
        return false;

    float const askedPoint[VERTEX_SIZE] = { offset.y, offset.z, offset.x };
    float closest[VERTEX_SIZE] = { 0.0f, 0.0f, 0.0f };
    if (FindVesselPoly(navMeshQuery, filter, askedPoint, closest) == INVALID_POLYREF)
        return false;

    point = G3D::Vector3(closest[2], closest[0], closest[1]);
    return true;
}

bool PathGenerator::FindVesselRandomPoint(dtNavMeshQuery const* navMeshQuery, dtQueryFilterExt const& filter, G3D::Vector3 const& offset, float radius,
    G3D::Vector3& point, float (*random)())
{
    if (!navMeshQuery)
        return false;

    float const centre[VERTEX_SIZE] = { offset.y, offset.z, offset.x };
    float closest[VERTEX_SIZE] = { 0.0f, 0.0f, 0.0f };
    dtPolyRef const startRef = FindVesselPoly(navMeshQuery, filter, centre, closest);
    if (startRef == INVALID_POLYREF)
        return false;

    dtPolyRef randomRef = INVALID_POLYREF;
    float randomPoint[VERTEX_SIZE] = { 0.0f, 0.0f, 0.0f };
    if (dtStatusFailed(navMeshQuery->findRandomPointAroundCircle(startRef, closest, radius, &filter, random ? random : VesselRandom, &randomRef, randomPoint)) ||
        randomRef == INVALID_POLYREF)
        return false;

    // Detour draws the point anywhere in a polygon its flood entered inside the circle: on a polygon larger than the
    // circle it lies beyond the radius. Such a point is pulled back along the straight line from the centre's deck
    // point: to the radius, or to where Detour's ray along the deck stops before it. The point is then within the
    // radius and joined to the centre whatever the polygons' size (pathing PA115d2).
    float const flat = dtVdist2D(closest, randomPoint);
    if (flat > radius)
    {
        constexpr int RAY_POLYS = 64;
        float target[VERTEX_SIZE];
        dtVlerp(target, closest, randomPoint, radius / flat);

        float hit = 0.0f;
        float hitNormal[VERTEX_SIZE] = {0.0f, 0.0f, 0.0f};
        dtPolyRef rayPolys[RAY_POLYS];
        int rayCount = 0;
        dtStatus const rayResult =
            navMeshQuery->raycast(startRef, closest, target, &filter, &hit, hitNormal, rayPolys, &rayCount, RAY_POLYS);
        if (dtStatusFailed(rayResult))
            return false;

        if (hit != FLT_MAX)
            dtVlerp(randomPoint, closest, target, hit * 0.99f);
        else
            dtVcopy(randomPoint, target);

        // the height is the deck's where the point now lies: the ray's last polygon, or the nearest one when the
        // ray crossed more polygons than its list holds
        bool const whole = rayCount > 0 && !dtStatusDetail(rayResult, DT_BUFFER_TOO_SMALL);
        dtPolyRef const lastPoly = whole ? rayPolys[rayCount - 1] : INVALID_POLYREF;
        if (lastPoly == INVALID_POLYREF)
        {
            float onDeck[VERTEX_SIZE] = {0.0f, 0.0f, 0.0f};
            if (FindVesselPoly(navMeshQuery, filter, randomPoint, onDeck) == INVALID_POLYREF)
                return false;

            dtVcopy(randomPoint, onDeck);
        }
        else if (dtStatusFailed(navMeshQuery->getPolyHeight(lastPoly, randomPoint, &randomPoint[1])))
            navMeshQuery->closestPointOnPolyBoundary(lastPoly, randomPoint, randomPoint);
    }

    point = G3D::Vector3(randomPoint[2], randomPoint[0], randomPoint[1]);
    return true;
}

dtPolyRef PathGenerator::GetPolyByLocation(float const* point, dtQueryFilter const& filter, float* distance) const
{
    // first try with low search box
    dtPolyRef polyRef = INVALID_POLYREF;
    float extents[VERTEX_SIZE] = { 3.0f, 5.0f, 3.0f };    // bounds of poly search area
    float closestPoint[VERTEX_SIZE] = { 0.0f, 0.0f, 0.0f };
    if (dtStatusSucceed(_navMeshQuery->findNearestPoly(point, extents, &filter, &polyRef, closestPoint)) && polyRef != INVALID_POLYREF)
    {
        *distance = dtVdist(closestPoint, point);
        return polyRef;
    }

    // still nothing ..
    // try with bigger search box
    // Note that the extent should not overlap more than 128 polygons in the navmesh (see dtNavMeshQuery::findNearestPoly)
    extents[1] = 50.0f;

    if (dtStatusSucceed(_navMeshQuery->findNearestPoly(point, extents, &filter, &polyRef, closestPoint)) && polyRef != INVALID_POLYREF)
    {
        *distance = dtVdist(closestPoint, point);
        return polyRef;
    }

    *distance = FLT_MAX;
    return INVALID_POLYREF;
}

// Ray mode (SetUseRaycast: how far a straight line goes on the mesh, Map::CheckCollisionAndGetValidCoords): Detour's
// ray from the start's polygon toward the end, on the surface. Two points: the end when the ray reaches it, else the
// place where it leaves the mesh (PATHFIND_INCOMPLETE). It searches no way; the rules for an end without a polygon
// are the ones every unit's world path had before the corner search (pathing PA115d3).
void PathGenerator::BuildRayPath(G3D::Vector3 const& startPos, G3D::Vector3 const& endPos)
{
    // *** getting start/end poly logic ***

    float distToStartPoly, distToEndPoly;
    float startPoint[VERTEX_SIZE] = { startPos.y, startPos.z, startPos.x };
    float endPoint[VERTEX_SIZE] = { endPos.y, endPos.z, endPos.x };

    // The moving floors (IslandOf): a ray from elsewhere stops at a top that moved; one from such a top stays on it,
    // cast at the top's resting height, and its points are lifted to the top's
    uint16 const kinds = _cornerTables->floors.KindsOf(_filter);
    Island const island = IslandOf(_source->GetMap(), *_navMeshQuery, startPoint, kinds);
    dtQueryFilter rayFilter = _filter;
    rayFilter.setExcludeFlags(uint16(_filter.getExcludeFlags() | (kinds & ~island.kinds)));
    startPoint[1] -= island.rise;
    endPoint[1] -= island.rise;

    dtPolyRef startPoly = GetPolyByLocation(startPoint, rayFilter, &distToStartPoly);
    dtPolyRef endPoly = GetPolyByLocation(endPoint, rayFilter, &distToEndPoly);

    _type = PathType(PATHFIND_NORMAL);

    Creature const* creature = _source->ToCreature();

    // we have a hole in our mesh
    // make shortcut path and mark it as NOPATH ( with flying and swimming exception )
    // its up to caller how he will use this info
    if (startPoly == INVALID_POLYREF || endPoly == INVALID_POLYREF)
    {
        BuildShortcut();

        bool canSwim = creature ? creature->CanSwim() : true;
        bool path = creature ? creature->CanFly() : true;
        bool waterPath = IsWaterPath(_pathPoints);
        if (path || (waterPath && canSwim))
        {
            _type = PathType(PATHFIND_NORMAL | PATHFIND_NOT_USING_PATH);
            return;
        }

        // raycast doesn't need endPoly to be valid
    }

    // we may need a better number here
    bool startFarFromPoly = distToStartPoly > 7.0f;
    bool endFarFromPoly = distToEndPoly > 7.0f;

    // create a shortcut if the path begins or end too far
    // away from the desired path points.
    // swimming creatures should not use a shortcut
    // because exiting the water must be done following a proper path
    // we just need to remove/normalize paths between 2 adjacent points
    if (startFarFromPoly || endFarFromPoly)
    {
        bool buildShortcut = false;

        auto liquidDataStart = _source->GetMap()->GetLiquidData(_source->GetPhaseMask(), startPos.x, startPos.y, startPos.z, _source->GetCollisionHeight(), {});
        auto liquidDataEnd = _source->GetMap()->GetLiquidData(_source->GetPhaseMask(), endPos.x, endPos.y, endPos.z, _source->GetCollisionHeight(), {});

        bool startUnderWaterEndInWater = liquidDataStart.Status == LIQUID_MAP_UNDER_WATER &&
                                         (liquidDataEnd.Status & MAP_LIQUID_STATUS_IN_CONTACT) != 0;
        bool startInWaterEndUnderWater = (liquidDataStart.Status & MAP_LIQUID_STATUS_IN_CONTACT) != 0 &&
                                         liquidDataEnd.Status == LIQUID_MAP_UNDER_WATER;
        bool waterPath = startUnderWaterEndInWater || startInWaterEndUnderWater;
        Unit const* _sourceUnit = _source->ToUnit();

        if (_sourceUnit)
        {
            bool isWater = (_sourceUnit->CanSwim() && waterPath);

            if (isWater || _sourceUnit->CanFly() || (_sourceUnit->IsFalling() && endPos.z < startPos.z))
            {
                buildShortcut = true;
            }
        }

        if (buildShortcut)
        {
            BuildShortcut();
            _type = PathType(PATHFIND_NORMAL | PATHFIND_NOT_USING_PATH);

            AddFarFromPolyFlags(startFarFromPoly, endFarFromPoly);

            return;
        }
        else
        {
            float closestPoint[VERTEX_SIZE];
            // we may want to use closestPointOnPolyBoundary instead
            if (dtStatusSucceed(_navMeshQuery->closestPointOnPoly(endPoly, endPoint, closestPoint, nullptr)))
            {
                dtVcopy(endPoint, closestPoint);
                SetActualEndPosition(G3D::Vector3(endPoint[2], endPoint[0], endPoint[1] + island.rise));
            }

            _type = PathType(PATHFIND_INCOMPLETE);

            AddFarFromPolyFlags(startFarFromPoly, endFarFromPoly);
        }
    }

    // *** the ray ***

    float hit = 0;
    float hitNormal[3];
    memset(hitNormal, 0, sizeof(hitNormal));

    dtPolyRef rayPolys[RAY_MAX_POLYS];
    int rayPolyCount = 0;
    dtStatus const dtResult = _navMeshQuery->raycast(startPoly, startPoint, endPoint, &rayFilter, &hit, hitNormal,
                                                     rayPolys, &rayPolyCount, RAY_MAX_POLYS);

    if (!rayPolyCount || dtStatusFailed(dtResult))
    {
        BuildShortcut();
        _type = PATHFIND_NOPATH;
        AddFarFromPolyFlags(startFarFromPoly, endFarFromPoly);
        return;
    }

    // raycast() sets hit to FLT_MAX if there is a ray between start and end
    if (hit != FLT_MAX)
    {
        float hitPos[3];

        // Walk back a bit from the hit point to make sure it's in the mesh (sometimes the point is actually outside of the polygons due to float precision issues)
        hit *= 0.99f;
        dtVlerp(hitPos, startPoint, endPoint, hit);

        // if it fails again, clamp to poly boundary
        if (dtStatusFailed(_navMeshQuery->getPolyHeight(rayPolys[rayPolyCount - 1], hitPos, &hitPos[1])))
            _navMeshQuery->closestPointOnPolyBoundary(rayPolys[rayPolyCount - 1], hitPos, hitPos);

        _pathPoints.resize(2);
        _pathPoints[0] = GetStartPosition();
        _pathPoints[1] = G3D::Vector3(hitPos[2], hitPos[0], hitPos[1] + island.rise);

        NormalizePath();
        _type = PATHFIND_INCOMPLETE;
        AddFarFromPolyFlags(startFarFromPoly, false);
        return;
    }
    else
    {
        // clamp to poly boundary if we fail to get the height
        if (dtStatusFailed(_navMeshQuery->getPolyHeight(rayPolys[rayPolyCount - 1], endPoint, &endPoint[1])))
            _navMeshQuery->closestPointOnPolyBoundary(rayPolys[rayPolyCount - 1], endPoint, endPoint);

        _pathPoints.resize(2);
        _pathPoints[0] = GetStartPosition();
        _pathPoints[1] = G3D::Vector3(endPoint[2], endPoint[0], endPoint[1] + island.rise);

        NormalizePath();
        if (startFarFromPoly || endFarFromPoly)
        {
            _type = PathType(PATHFIND_INCOMPLETE);

            AddFarFromPolyFlags(startFarFromPoly, endFarFromPoly);
        }
        else
            _type = PATHFIND_NORMAL;
        return;
    }
}

namespace
{
    // Cut searches told per minute of game time at most (pathing PA149, PA.42 item 1): a mesh fault that cuts every
    // search of a crowd (thousands of bots at one blind spot) would else write a line per search. The next line told
    // says how many went untold before it, so the log keeps the count.
    constexpr uint32 CUT_TOLD_PER_MINUTE = 10;

    // Lines of one kind told per minute of game time at most. Tell is true when a line is told now; untold gets the
    // lines not told since the last one. A minute's count is reset by the first line in the next minute; two threads
    // that meet at the reset may tell one line more or less.
    struct MinuteBudget
    {
        std::atomic<int64> minute{-1};
        std::atomic<uint32> toldThisMinute{0};
        std::atomic<uint32> notTold{0};

        bool Tell(uint32 perMinute, uint32& untold)
        {
            int64 const now = int64(GameTime::GetGameTime().count() / 60);
            int64 seen = minute.load(std::memory_order_relaxed);
            if (seen != now && minute.compare_exchange_strong(seen, now, std::memory_order_relaxed))
                toldThisMinute.store(0, std::memory_order_relaxed);
            if (toldThisMinute.fetch_add(1, std::memory_order_relaxed) >= perMinute)
            {
                notTold.fetch_add(1, std::memory_order_relaxed);
                return false;
            }
            untold = notTold.exchange(0, std::memory_order_relaxed);
            return true;
        }
    };

    // True when a search cut at CORNER_PATH_MAX_NODES is told now
    bool TellCutSearch(uint32& untold)
    {
        static MinuteBudget budget;
        return budget.Tell(CUT_TOLD_PER_MINUTE, untold);
    }

    // True when a search the bound ended is told now (PathGenerator::TellBoundHit), with its own budget
    bool TellBoundSearch(uint32& untold)
    {
        static MinuteBudget budget;
        return budget.Tell(CUT_TOLD_PER_MINUTE, untold);
    }

    // How far a corner path's points lie over the mesh before the ground lookup
    constexpr float MESH_LIFT_YARDS = 0.5f;

    // Points that keep the mesh's height, told per minute at most (logger movement.heights, info)
    constexpr uint32 KEPT_TOLD_PER_MINUTE = 10;

    bool TellKeptHeight(uint32& untold)
    {
        static MinuteBudget budget;
        return budget.Tell(KEPT_TOLD_PER_MINUTE, untold);
    }

    // Per corner path, the largest drop of a point's lookup below the mesh (yards), counted between these bounds (the
    // last count holds the rest) and told with the points kept once per DROP_TOLD_SECONDS of game time (logger
    // movement.heights, info): the evidence for Acore::CornerGround::DROP_YARDS, and the nights' count of
    // kept points
    constexpr std::array<float, 8> DROP_BOUNDS = {0.25f, 0.5f, 1.0f, 1.5f, 2.0f, 3.0f, 5.0f, 10.0f};
    constexpr int64 DROP_TOLD_SECONDS = 300;

    void CountDrop(float largest, uint32 kept)
    {
        static std::array<std::atomic<uint32>, DROP_BOUNDS.size() + 1> paths{};
        static std::atomic<uint32> keptPoints{0};
        static std::atomic<int64> period{-1};

        std::size_t bucket = 0;
        while (bucket < DROP_BOUNDS.size() && largest >= DROP_BOUNDS[bucket])
            ++bucket;
        paths[bucket].fetch_add(1, std::memory_order_relaxed);
        if (kept)
            keptPoints.fetch_add(kept, std::memory_order_relaxed);

        int64 const now = int64(GameTime::GetGameTime().count() / DROP_TOLD_SECONDS);
        int64 seen = period.load(std::memory_order_relaxed);
        if (seen == now || !period.compare_exchange_strong(seen, now, std::memory_order_relaxed) || seen < 0)
            return;

        std::array<uint32, DROP_BOUNDS.size() + 1> counts{};
        for (std::size_t i = 0; i < counts.size(); ++i)
            counts[i] = paths[i].exchange(0, std::memory_order_relaxed);
        LOG_INFO("movement.heights",
                 "PathGenerator::BuildCornerPath: corner paths by their largest drop of the ground lookup below the "
                 "mesh since the last line: under 0.25 yd {}, 0.25-0.5 {}, 0.5-1 {}, 1-1.5 {}, 1.5-2 {}, 2-3 {}, "
                 "3-5 {}, 5-10 {}, 10 and more {}; {} points kept the mesh's height (the lookup "
                 "over {} yd below it or {} above)",
                 counts[0], counts[1], counts[2], counts[3], counts[4], counts[5], counts[6], counts[7], counts[8],
                 keptPoints.exchange(0, std::memory_order_relaxed), Acore::CornerGround::DROP_YARDS,
                 Acore::CornerGround::RISE_YARDS);
    }

    // The ground's height at t (0 .. 1) of a straight piece from its cut points (Acore::NavHeights::Piece), for
    // rising t: cut is the caller's place in the list. Without cut points, the line between the ends' heights.
    float CornerPieceHeight(std::vector<std::pair<double, double>> const& cuts, std::size_t& cut, double t,
                            float fromHeight, float toHeight)
    {
        if (cuts.empty())
            return float(fromHeight + t * (double(toHeight) - fromHeight));

        if (t <= cuts.front().first)
            return float(cuts.front().second);

        while (cut < cuts.size() && cuts[cut].first < t)
            ++cut;

        if (cut == 0)
            cut = 1;

        if (cut >= cuts.size())
            return float(cuts.back().second);

        double const span = cuts[cut].first - cuts[cut - 1].first;
        double const part = span > 0.0 ? (t - cuts[cut - 1].first) / span : 1.0;
        return float(cuts[cut - 1].second + part * (cuts[cut].second - cuts[cut - 1].second));
    }
}

void PathGenerator::TellBoundHit(char const* what, float bound, G3D::Vector3 const& startPos,
                                 G3D::Vector3 const& endPos)
{
    // A follow's are ordinary, and a caller that asks every tick is told once per target (its mark, SetCaller): the
    // count rows (CornerSearchHook) hold every one
    if (!Acore::CornerPath::TellsAtBound(_caller) || (_toldBound && *_toldBound))
        return;

    if (_toldBound)
        *_toldBound = true;

    uint32 untold = 0;
    if (!TellBoundSearch(untold))
        return;

    Unit const* mover = _source->ToUnit();
    Unit const* victim = mover ? mover->GetVictim() : nullptr;
    LOG_ERROR("movement",
              "PathGenerator::CalculatePath: {} (bot {}) corner search {} {} yd (straight {} yd), caller {}, mover {}, "
              "on map {} from ({}, {}, {}) to ({}, {}, {}); victim {} at ({}, {}, {}); {} bound searches untold "
              "before",
              _source->GetGUID().ToString(), _cornerBot, what, bound,
              std::hypot(endPos.x - startPos.x, endPos.y - startPos.y), Acore::CornerPath::CallerWord(_caller),
              mover ? uint32(mover->GetMotionMaster()->GetCurrentMovementGeneratorType()) : 0u, _source->GetMapId(),
              startPos.x, startPos.y, startPos.z, endPos.x, endPos.y, endPos.z,
              victim ? victim->GetGUID().ToString() : std::string("none"), victim ? victim->GetPositionX() : 0.0f,
              victim ? victim->GetPositionY() : 0.0f, victim ? victim->GetPositionZ() : 0.0f, untold);
}

// A place of the corner search by the query given: PathGenerator::CornerPlace's rule
static bool CornerPlaceOf(dtNavMeshQuery const* query, float const* point, dtQueryFilter const& filter, dtPolyRef& ref,
                          float* onPoly, float bound = CORNER_PATH_PLACE_YARDS)
{
    // GetPolyByLocation's boxes: the low one first, and what it finds is the answer. Between two floors within the
    // climb of the point, the nearer in height (CornerPath::NearestPlace; Detour's own query takes the first it meets)
    float extents[VERTEX_SIZE] = { 3.0f, 5.0f, 3.0f };
    for (int box = 0; box < 2; ++box)
    {
        ref = Acore::CornerPath::NearestPlace(*query, point, extents, filter, onPoly);
        if (ref != INVALID_POLYREF)
            return dtVdist(onPoly, point) <= bound;

        extents[1] = 50.0f;
    }

    ref = INVALID_POLYREF;
    return false;
}

// The corner search's region (Acore::CornerPath::Region) of a PathRegion: Detour's positions, rise yards lower (a
// search from a top that moved runs at the top's resting height, IslandOf). A listed point of ref 0 takes its place
// by the query and the filter (CornerPlaceOf); without one it stays at ref 0, which the search leaves out, so
// the list keeps saying that the ends are listed.
static Acore::CornerPath::Region CornerRegionOf(PathRegion const& region, float rise, dtNavMeshQuery const* query,
                                                dtQueryFilter const& filter)
{
    Acore::CornerPath::Region out;
    out.centre[0] = region.centre.y;
    out.centre[1] = region.centre.z - rise;
    out.centre[2] = region.centre.x;
    out.least = region.least;
    out.greatest = region.greatest;
    out.below = region.below;
    out.above = region.above;
    out.occupants.reserve(region.occupants.size());
    for (PathRegion::Occupant const& occupant : region.occupants)
    {
        Acore::CornerPath::Region::Occupant& added = out.occupants.emplace_back();
        added.pos[0] = occupant.at.y;
        added.pos[1] = occupant.at.z - rise;
        added.pos[2] = occupant.at.x;
        added.apart = occupant.apart;
    }

    out.heightPrice = region.heightPrice;
    out.points.reserve(region.points.size());
    for (PathRegion::Point const& point : region.points)
    {
        Acore::CornerPath::Region::Point& added = out.points.emplace_back();
        added.price = point.price;
        added.ref = point.ref;
        added.pos[0] = point.at.y;
        added.pos[1] = point.at.z - rise;
        added.pos[2] = point.at.x;
        if (added.ref == INVALID_POLYREF)
        {
            float const at[VERTEX_SIZE] = { added.pos[0], added.pos[1], added.pos[2] };
            if (!CornerPlaceOf(query, at, filter, added.ref, added.pos))
                added.ref = INVALID_POLYREF;
        }
    }

    return out;
}

// A region search, counted and timed for the perf rows on a timed map task (LightweightPerf::RecordPlaceSearch). Its
// circles are the occupants that keep the end off: one without a distance makes none in the search
template <class Search>
static Acore::CornerPath::Answer CountedRegionSearch(Acore::CornerPath::Region const& region, Search const& search)
{
    if (!LightweightPerf::MapTimed())
        return search();

    auto const start = std::chrono::steady_clock::now();
    Acore::CornerPath::Answer answer = search();
    auto const elapsed = std::chrono::steady_clock::now() - start;
    auto const circles = std::count_if(region.occupants.begin(), region.occupants.end(),
                                       [](auto const& occupant) { return occupant.apart > 0.0; });
    LightweightPerf::RecordPlaceSearch(
        circles, std::chrono::duration_cast<std::chrono::nanoseconds>(elapsed).count());
    return answer;
}

// Whether a connection's far end is this point: between it and the point before there is no floor to end a way on
static bool EndsConnection(Acore::PathStretches::Stretches const& stretches, uint32 point)
{
    return std::any_of(stretches.begin(), stretches.end(), [point](Acore::PathStretches::Stretch const& stretch)
                       { return stretch.kind == Acore::PathStretches::StretchKind::Connection && stretch.to == point; });
}

// The place of a point in liquid that has none within the bound (BuildCornerPath): the liquid polygon of the floor
// that the same boxes find under it, however deep the water
static bool LiquidPlaceOf(dtNavMesh const* mesh, dtNavMeshQuery const* query, float const* point,
                          dtQueryFilter const& filter, dtPolyRef& ref, float* onPoly)
{
    unsigned short flags = 0;
    if (CornerPlaceOf(query, point, filter, ref, onPoly, FLT_MAX) && dtStatusSucceed(mesh->getPolyFlags(ref, &flags)) &&
        (flags & (NAV_WATER | NAV_MAGMA | NAV_SLIME)))
        return true;

    ref = INVALID_POLYREF;
    return false;
}

// The liquids that hurt and that a bot's floor leaves out (NavTerrain)
static constexpr uint16 HURTING_LIQUIDS = NAV_MAGMA | NAV_SLIME;

// The points of a corner search's answer after its first, in game order: the way's turns and its end, and with
// stepped between two of them a point every SMOOTH_PATH_STEP_SIZE on the map (callers count on that step: chase's
// ShortenPathUntilDist, the flee's slope check). Heights are the mesh's along each straight piece, lift above it.
// stretches gets the way's pieces off the floor: its connections, and the way out of a liquid that hurts up to the shore.
static void AppendCornerPoints(dtNavMesh const& mesh, Acore::CornerPath::Answer const& answer, bool stepped,
                               float lift, Movement::PointsArray& points,
                               Acore::PathStretches::Stretches& stretches)
{
    namespace CP = Acore::CornerPath;
    using Acore::PathStretches::StretchKind;

    for (std::size_t i = 0; i + 1 < answer.points.size(); ++i)
    {
        CP::PathPoint const& from = answer.points[i];
        CP::PathPoint const& to = answer.points[i + 1];
        bool const hop = from.kind == CP::PointKind::CONNECTION_START && to.kind == CP::PointKind::CONNECTION_END;
        if (!hop && stepped && from.firstPoly <= to.firstPoly && to.firstPoly < answer.polys.size())
        {
            Acore::NavHeights::PieceHeights const ground = Acore::NavHeights::Piece(
                mesh, from.pos, to.pos, &answer.polys[from.firstPoly], to.firstPoly - from.firstPoly + 1);
            uint32 const steps = uint32(std::ceil(ground.mapYards / SMOOTH_PATH_STEP_SIZE));
            std::size_t cut = 0;
            for (uint32 step = 1; step < steps; ++step)
            {
                double const t = double(step) / double(steps);
                float point[VERTEX_SIZE];
                dtVlerp(point, from.pos, to.pos, float(t));
                points.emplace_back(point[2], point[0],
                                    CornerPieceHeight(ground.cuts, cut, t, from.pos[1], to.pos[1]) + lift);
            }
        }

        points.emplace_back(to.pos[2], to.pos[0], to.pos[1] + lift);
        uint32 const last = uint32(points.size() - 1);
        if (hop)
        {
            unsigned short flags = 0;
            mesh.getPolyFlags(to.vertexPoly, &flags);
            stretches.push_back({last - 1, last, StretchKind::Connection, (flags & NAV_JUMP) != 0});
        }
        else if (to.kind == CP::PointKind::SHORE)
            stretches.assign(1, {0, last, StretchKind::Lake});  // all of the way so far
    }
}

bool PathGenerator::CornerPlace(float const* point, dtQueryFilter const& filter, dtPolyRef& ref, float* onPoly) const
{
    return CornerPlaceOf(_navMeshQuery, point, filter, ref, onPoly);
}

dtPolyRef PathGenerator::FloorPolygon(dtNavMeshQuery const& query, dtQueryFilter const& filter, G3D::Vector3 const& at)
{
    float const point[VERTEX_SIZE] = { at.y, at.z, at.x };
    float onPoly[VERTEX_SIZE];
    dtPolyRef ref = INVALID_POLYREF;
    return CornerPlaceOf(&query, point, filter, ref, onPoly) ? ref : INVALID_POLYREF;
}

std::optional<uint16> PathGenerator::KindsAround(Map const& map, dtNavMeshQuery const& query, uint16 kinds,
                                                 G3D::Vector3 const& at)
{
    float const point[VERTEX_SIZE] = { at.y, at.z, at.x };
    Island const island = IslandOf(&map, query, point, kinds);
    if (island.start.ref != INVALID_POLYREF)
        return std::nullopt;

    return island.kinds;
}

// The search on a vessel's mesh, in offsets: the corner search (pathing PA115d2), as in the world but without tables
// (a deck is a handful of polygons) and without the world's lookups. Where the world's search looks at the world or
// draws a straight line, this one answers as follows:
// - An end is on the deck when the search's two boxes (3 x 5 x 3 yd, then 3 x 50 x 3 yd) find a deck polygon no
//   farther than CORNER_PATH_PLACE_YARDS, the world's bound. Otherwise there is no path (rule 2), and the same for
//   the start. No line over a hole, no liquid place and no far-from-polygon flag exist here.
// - An end on the deck but beside its polygon (up to 3 yd, the box: the margin the mesh keeps from a rail, the dock
//   beside a gangway) is moved onto the polygon: the path ends on the deck and is PATHFIND_NORMAL.
// - Heights are the deck's as the mesh gives them, since no ground lookup follows: no lift and no NormalizePath. The
//   end keeps the height asked for when that is within the mesh's own step height of the surface: the caller's foot
//   is more exact than the mesh.
// - A deck can have surfaces no polygon joins (a castle, an envelope's top). An end on another surface than the
//   start is no path, as every "no way" of the corner search: no partial answer, never PATHFIND_INCOMPLETE.
// - No slope check: what is walkable aboard is the mesh's decision, and the check's water test asks the world.
// - No forced destination: the path's end is never replaced by the point asked for, nor the path by a straight line.
// - A length limit is the search's cost bound, as in the world: no way within it is PATHFIND_NOPATH |
//   PATHFIND_SHORT.
// - Water costs as in the world, once per entry (the filter's area costs are not read).
// - With the ray cast (how far a straight line goes, Map::CheckCollisionAndGetValidCoords) Detour's ray runs on the
//   mesh from a start on the deck toward the end, on the deck or not, and stops where the deck ends: two points,
//   PATHFIND_NORMAL when it reaches an end on the deck, else PATHFIND_INCOMPLETE.
PathType PathGenerator::BuildVesselPath(G3D::Vector3 const& start, G3D::Vector3 const& end, Movement::PointsArray& points)
{
    namespace CP = Acore::CornerPath;

    float const startPoint[VERTEX_SIZE] = { start.y, start.z, start.x };
    float endPoint[VERTEX_SIZE] = { end.y, end.z, end.x };

    CP::Place from;
    CP::Place goal;
    bool const startOnDeck = CornerPlaceOf(_navMeshQuery, startPoint, _filter, from.ref, from.pos);
    bool const endOnDeck = CornerPlaceOf(_navMeshQuery, endPoint, _filter, goal.ref, goal.pos);

    // rule 2
    if (!startOnDeck || (!endOnDeck && !_useRaycast))
        return PATHFIND_NOPATH;

    if (endOnDeck)
    {
        dtMeshTile const* tile = _navMesh->getTile(0);
        float const stepHeight = tile && tile->header ? tile->header->walkableClimb : 0.0f;

        float closestPoint[VERTEX_SIZE];
        bool overPoly = false;
        if (dtStatusSucceed(_navMeshQuery->closestPointOnPoly(goal.ref, endPoint, closestPoint, &overPoly)) &&
            (!overPoly || std::fabs(endPoint[1] - closestPoint[1]) > stepHeight))
            dtVcopy(endPoint, closestPoint);
    }

    if (_useRaycast)
    {
        float hit = 0.0f;
        float hitNormal[VERTEX_SIZE] = { 0.0f, 0.0f, 0.0f };

        dtPolyRef rayPolys[RAY_MAX_POLYS];
        int rayPolyCount = 0;
        dtStatus const rayResult = _navMeshQuery->raycast(from.ref, startPoint, endPoint, &_filter, &hit, hitNormal,
                                                          rayPolys, &rayPolyCount, RAY_MAX_POLYS);
        if (!rayPolyCount || dtStatusFailed(rayResult))
            return PATHFIND_NOPATH;

        // raycast() sets hit to FLT_MAX if the ray reaches the end; else walk back a bit from the hit, as the
        // world's search does, to stay inside the polygon
        bool const stopped = hit != FLT_MAX;
        float lastPoint[VERTEX_SIZE];
        if (stopped)
            dtVlerp(lastPoint, startPoint, endPoint, hit * 0.99f);
        else
            dtVcopy(lastPoint, endPoint);

        dtPolyRef const lastPoly = rayPolys[rayPolyCount - 1];
        if ((stopped || !endOnDeck) && dtStatusFailed(_navMeshQuery->getPolyHeight(lastPoly, lastPoint, &lastPoint[1])))
            _navMeshQuery->closestPointOnPolyBoundary(lastPoly, lastPoint, lastPoint);

        points.resize(2);
        points[0] = start;
        points[1] = G3D::Vector3(lastPoint[2], lastPoint[0], lastPoint[1]);
        return (stopped || !endOnDeck) ? PATHFIND_INCOMPLETE : PATHFIND_NORMAL;
    }

    CP::Settings settings;
    settings.filter = &_filter;
    settings.waterFlags = NAV_WATER;
    settings.waterEntryPenalty = CORNER_PATH_WATER_ENTRY_YARDS;
    settings.waterRule = CP::WaterRule::FLAT;
    settings.maxNodes = CORNER_PATH_MAX_NODES;
    // a caller's length limit is the cost bound, and water costs nothing then (BuildCornerPath)
    if (_lengthLimit > 0.0f)
    {
        settings.maxCost = _lengthLimit;
        settings.waterEntryPenalty = 0.0;
    }
    else if (_ruleBound > 0.0f)
        settings.maxCost = _ruleBound;

    CP::Answer const answer = CP::FindPath(*_navMesh, settings, from, goal);
    uint32 untold = 0;
    if (answer.status == CP::Status::LIMIT && TellCutSearch(untold))
        LOG_ERROR("movement",
                  "PathGenerator::BuildVesselPath: corner search cut at {} nodes on a vessel's mesh from ({}, {}, {}) to "
                  "({}, {}, {}) in the vessel's frame; {} cut searches untold before",
                  answer.counters.nodesMade, start.x, start.y, start.z, end.x, end.y, end.z, untold);
    if (answer.status == CP::Status::TOO_LONG)
        return PathType(PATHFIND_NOPATH | PATHFIND_SHORT);

    if (answer.status != CP::Status::FOUND || answer.points.size() < 2)
        return PATHFIND_NOPATH;

    // The points: the place asked from, the start's point on the deck where it lies beside that, the way's turns
    // with a point every SMOOTH_PATH_STEP_SIZE between them, and the end as decided above
    points.push_back(start);
    float const* first = answer.points.front().pos;
    if (dtVdist2DSqr(first, startPoint) > 0.01f)
        points.emplace_back(first[2], first[0], first[1]);

    AppendCornerPoints(*_navMesh, answer, !_useStraightPath, 0.0f, points, _stretches);
    points.back() = G3D::Vector3(endPoint[2], endPoint[0], endPoint[1]);
    return PATHFIND_NORMAL;
}

// The nodes, the water's price and the bound of a world search. A caller's length limit (flee, charge, a random walk)
// is the search's cost bound (pathing PA115d2): no way of more yards is wanted, so the search looks no further. Water
// costs nothing then: the bound is the way's length.
static void SetBounds(Acore::CornerPath::Settings& settings, float lengthLimit, float costLimit, float ruleBound)
{
    settings.waterFlags = NAV_WATER;
    settings.waterEntryPenalty = CORNER_PATH_WATER_ENTRY_YARDS;
    settings.waterRule = Acore::CornerPath::WaterRule::FLAT;
    settings.maxNodes = CORNER_PATH_MAX_NODES;
    if (lengthLimit > 0.0f)
    {
        settings.maxCost = lengthLimit;
        settings.waterEntryPenalty = 0.0;
    }
    else if (costLimit > 0.0f)
        settings.maxCost = costLimit;
    else if (ruleBound > 0.0f)
        settings.maxCost = ruleBound;
}

bool PathGenerator::BuildWaterPath(G3D::Vector3 const& startPos, G3D::Vector3 const& endPos, bool startAfloat,
                                   bool endAfloat)
{
    namespace CP = Acore::CornerPath;
    namespace WW = Acore::WaterWay;

    // an owner that only asks as a bot (SetBotRules) has no breath of its own: it states its limits, or knows no dive
    Player const* player = _source->ToPlayer();
    if (!player && !_swimLimits)
        return false;

    Map* map = _source->GetMap();
    float const headHeight = player ? player->GetCollisionHeight() : DEFAULT_COLLISION_HEIGHT;
    auto const isUnder = [&](G3D::Vector3 const& point)
    {
        return map->IsUnderWater(_source->GetPhaseMask(), point.x, point.y, point.z, headHeight);
    };
    // the bot's own state is known without a look at the map
    bool const ownPlace = player && startPos == G3D::Vector3(player->GetPositionX(), player->GetPositionY(),
                                                             player->GetPositionZ());
    bool const startUnder = (!ownPlace || player->IsUnderWater()) && isUnder(startPos);
    bool const endUnder = isUnder(endPos);
    bool const afloat = startAfloat || endAfloat;
    if (afloat == (startUnder || endUnder))
        return false;

    // out of a liquid that hurts first (BuildCornerPath)
    if (!startUnder && InLiquid(startPos) && GetNavTerrain(startPos.x, startPos.y, startPos.z) == NAV_MAGMA)
        return false;

    UpdateFilter();
    float const startPoint[VERTEX_SIZE] = { startPos.y, startPos.z, startPos.x };
    float const endPoint[VERTEX_SIZE] = { endPos.y, endPos.z, endPos.x };
    CP::Floors const& floors = _cornerTables->floors;
    Island const island = IslandOf(map, *_navMeshQuery, startPoint, floors.KindsOf(_filter));
    if (island.start.ref != INVALID_POLYREF)
        return false;

    dtQueryFilter floor = _filter;
    floors.SetFlags(island.kinds, floor);
    dtQueryFilter steepFilter = floor;
    steepFilter.setIncludeFlags(uint16(floor.getIncludeFlags() | NAV_GROUND_STEEP));
    steepFilter.setExcludeFlags(uint16(floor.getExcludeFlags() & ~NAV_GROUND_STEEP));

    WW::Question question;
    question.Mesh = _navMesh;
    question.Query = _navMeshQuery;
    question.Settings.filter = &floor;
    SetBounds(question.Settings, _lengthLimit, _costLimit, _ruleBound);
    question.Pieces = &_cornerTables->Floor(island.kinds);
    question.Rims = &_cornerTables->rims;
    question.Water = map->GetMapCollisionData().GetWater();
    question.Start.At = {startPos.x, startPos.y, startPos.z};
    question.Start.Under = startUnder;
    question.Goal.At = {endPos.x, endPos.y, endPos.z};
    question.Goal.Under = endUnder;
    // the places of a dry end by BuildCornerPath's rule; without one the boxes are asked for it
    if (!startUnder)
    {
        CP::Place& place = question.Start.Floor;
        if (!CornerPlace(startPoint, floor, place.ref, place.pos) &&
            CornerPlace(startPoint, steepFilter, place.ref, place.pos))
            question.Settings.startFilter = &steepFilter;
    }

    if (!endUnder)
        CornerPlace(endPoint, floor, question.Goal.Floor.ref, question.Goal.Floor.pos);

    question.Start.Afloat = startAfloat;
    question.Goal.Afloat = endAfloat;

    if (_walls)
        question.Walls.wall = [this](float const* centre) { return _walls(centre[2], centre[0], centre[1]); };

    // no place to come up is looked for farther off
    constexpr float farthest = float(Acore::PricedEnds::FARTHEST);
    SwimLimits const limits = _swimLimits ? *_swimLimits
        : SwimLimitsHook ? SwimLimitsHook(*player) : SwimLimits{farthest, farthest};
    question.StartLimit = limits.fromStart;
    question.GoalLimit = limits.toEnd;

    void (*const hook)(CornerSearch const&) = CornerSearchHook;
    bool const timed = hook || CalculatePathTimeHook;
    std::chrono::steady_clock::time_point began;
    if (timed)
        began = std::chrono::steady_clock::now();

    WW::Answer answer = WW::Find(question);
    _cornerSearch.water = answer.Is;
    if (answer.Is == WW::Word::NoDive || answer.Is == WW::Word::NoWater)
        return false;

    ReachCounter::Shared(ReachCounter::SharedPathSearch);
    bool const found = answer.Is == WW::Word::Found;
    CP::Status const status = found ? CP::Status::FOUND
        : answer.Is == WW::Word::TooLong ? CP::Status::TOO_LONG
        : answer.Is == WW::Word::Cut ? CP::Status::LIMIT : CP::Status::NO_CONNECTION;
    _cornerSearch.source = _source;
    _cornerSearch.bot = true;
    _cornerSearch.caller = _caller;
    _cornerSearch.status = uint8(status);
    _cornerSearch.nodes = answer.Nodes;
    _cornerSearch.mapYards = float(answer.SwimYards + answer.WalkYards);
    _cornerSearch.swimYards = float(answer.SwimYards);
    _cornerSearch.cost = float(answer.Cost);
    for (WW::Leg const& leg : answer.Legs)
    {
        _cornerSearch.waterEntries += uint32(leg.Walk.waterEntries.size());
        _cornerSearch.ignoredWalls = _cornerSearch.ignoredWalls || leg.Walk.ignoredWalls;
        _call.corners += uint32(leg.IsDive() ? leg.Swim.size() : leg.Walk.points.size());
    }

    if (found)
        _cornerSearch.endFloor = answer.Legs.back().IsDive() ? float(answer.Legs.back().Swim.back().Z)
                                                             : answer.Legs.back().Walk.points.back().pos[1];

    if (timed)
    {
        auto const elapsed = std::chrono::steady_clock::now() - began;
        _cornerSearch.microseconds = uint32(std::chrono::duration_cast<std::chrono::microseconds>(elapsed).count());
        _cornerSearch.nanoseconds = CalculatePathTimer::Nanoseconds(elapsed);
        _call.placesNs = CalculatePathTimer::Nanoseconds(began - _callBegan);
        if (hook)
            hook(_cornerSearch);

        _heightsBegan = std::chrono::steady_clock::now();
    }

    if (!found)
    {
        AnswerNoCornerWay(true, true, false);
        uint32 untold = 0;
        if (status == CP::Status::TOO_LONG)
        {
            _searchStatus = DT_FAILURE | DT_BUFFER_TOO_SMALL;
            _type = PathType(_type | PATHFIND_SHORT);
            if (_ruleBound > 0.0f)
                TellBoundHit("ended at cost bound", _ruleBound, startPos, endPos);
        }
        else if (status == CP::Status::LIMIT)
        {
            _searchStatus = DT_FAILURE | DT_OUT_OF_NODES;
            if (TellCutSearch(untold))
                LOG_ERROR("movement",
                          "PathGenerator::BuildWaterPath: {} (caller {}) corner search cut at its limit, {} nodes in "
                          "all, on map {} from ({}, {}, {}) (under water {}) to ({}, {}, {}) (under water {}); {} cut "
                          "searches untold before",
                          _source->GetGUID().ToString(), CP::CallerWord(_caller), answer.Nodes, _source->GetMapId(),
                          startPos.x, startPos.y, startPos.z, startUnder, endPos.x, endPos.y, endPos.z, endUnder,
                          untold);
        }
        else
            _searchStatus = DT_FAILURE | DT_PARTIAL_RESULT;

        return true;
    }

    _searchStatus = DT_SUCCESS;
    // the points as BuildCornerPath gives them; those of a dive lie on its line, as near to each other
    constexpr float lift = MESH_LIFT_YARDS;
    if (!_useStraightPath)
        WW::Step(answer, SMOOTH_PATH_STEP_SIZE);

    Clear();
    if (!answer.Legs.front().IsDive())
    {
        _pathPoints.push_back(startPos);
        float const* first = answer.Legs.front().Walk.points.front().pos;
        if (dtVdist2DSqr(first, startPoint) > 0.01f)
            _pathPoints.emplace_back(first[2], first[0], first[1] + lift);
    }

    WW::Lay(answer, _pathPoints, _stretches,
            [](Acore::WaterBoxes::Point const& place)
            { return G3D::Vector3(float(place.X), float(place.Y), float(place.Z)); },
            [&](CP::Answer const& walk, Movement::PointsArray& points, Acore::PathStretches::Stretches& stretches)
            { AppendCornerPoints(*_navMesh, walk, !_useStraightPath, lift, points, stretches); });
    // where a dive ends on the floor its point is lifted as the walk's are; where it starts there, the walk has done it
    for (Acore::PathStretches::Stretch const& stretch : _stretches)
        if (stretch.kind == Acore::PathStretches::StretchKind::Dive &&
            (stretch.to + 1 < _pathPoints.size() || !endUnder))
            _pathPoints[stretch.to].z += lift;

    FinishCornerPath(_pathPoints.size(), lift, 0.0f, false, startUnder, endUnder);
    return true;
}

void PathGenerator::BuildCornerPath(G3D::Vector3 const& startPos, G3D::Vector3 const& endPos, PathRegion const* region)
{
    namespace CP = Acore::CornerPath;

    float const startPoint[VERTEX_SIZE] = { startPos.y, startPos.z, startPos.x };
    float const endPoint[VERTEX_SIZE] = { endPos.y, endPos.z, endPos.x };

    // The unit's floor (pathing PA115d1): the kinds of polygon its filter lets pass, whichever flags say so, less the
    // moving floors that are away (IslandOf; on a top that moved: that top alone). The places and the search are asked
    // with the floor's own filter: it passes the same polygons, and the floor's pieces are built for it.
    CP::Floors const& floors = _cornerTables->floors;
    Island const island = IslandOf(_source->GetMap(), *_navMeshQuery, startPoint, floors.KindsOf(_filter));
    uint16 const kinds = island.kinds;
    dtQueryFilter floor = _filter;
    floors.SetFlags(kinds, floor);

    // The start rule (pathing PA107): a polygon of the unit's floor within the bound; else, for a bot, the steep
    // polygon under it within the same bound, which the way leaves for the floor; nothing else is a start. An end is
    // a place on the floor within the bound; a region's ends are the search's. On a top that moved, the start is the
    // top under the unit and an end a point on a top of its kind (IslandPlace).
    // A bot in a liquid that hurts, with no floor within the bound that is joined to the end's, starts on the liquid's
    // polygon under it, however deep it is: its way leads to the nearest shore first (Acore::CornerPath, rule 11;
    // pathing-2 PB57c). It is asked before the steep ground, which under such a liquid leads nowhere. An end never lies
    // there.
    dtQueryFilter steepFilter = floor;
    steepFilter.setIncludeFlags(uint16(floor.getIncludeFlags() | NAV_GROUND_STEEP));
    steepFilter.setExcludeFlags(uint16(floor.getExcludeFlags() & ~NAV_GROUND_STEEP));
    CP::Place start = island.start;
    CP::Place goal;
    dtQueryFilter lake;
    lake.setIncludeFlags(HURTING_LIQUIDS);
    lake.setExcludeFlags(uint16(~HURTING_LIQUIDS));
    bool steepStart = false;
    bool lakeStart = false;
    bool haveStart = start.ref != INVALID_POLYREF;
    bool haveEnd = region != nullptr;
    if (haveStart)
        haveEnd = haveEnd || IslandPlace(*_navMeshQuery, island, endPoint, goal);
    else
    {
        haveStart = CornerPlaceOf(_navMeshQuery, startPoint, floor, start.ref, start.pos);
        haveEnd = haveEnd || CornerPlaceOf(_navMeshQuery, endPoint, floor, goal.ref, goal.pos);
        // not for an owner that only asks as a bot (SetBotRules): a place in lava is no place to start a link from
        CP::Place liquid;
        if (_cornerBot && _source->IsPlayer() &&
            (!haveStart || (goal.ref && _cornerTables->Floor(kinds).Apart(start.ref, goal.ref))) &&
            LiquidPlaceOf(_navMesh, _navMeshQuery, startPoint, lake, liquid.ref, liquid.pos) && InLiquid(startPos))
        {
            start = liquid;
            haveStart = lakeStart = true;
        }

        if (!haveStart && _cornerBot)
            haveStart = steepStart = CornerPlace(startPoint, steepFilter, start.ref, start.pos);
    }
    if (!haveStart || !haveEnd)
    {
        // Off the floor. A unit the floor does not bind keeps its line (KeepsLineOffFloor; never a bot). Of any other
        // unit that is no bot, an end in liquid stands on the liquid polygon of its floor under it, however deep the
        // water: the way leads there along the bed, and once the unit is in the water the line goes on (before, the
        // partial way to that polygon did this). Without a place after that there is no way, and no search runs.
        bool const line = KeepsLineOffFloor(startPos, endPos);
        if (!line && !_cornerBot)
        {
            if (!haveStart && InLiquid(startPos))
                haveStart = LiquidPlaceOf(_navMesh, _navMeshQuery, startPoint, floor, start.ref, start.pos);

            if (!haveEnd && InLiquid(endPos))
                haveEnd = LiquidPlaceOf(_navMesh, _navMeshQuery, endPoint, floor, goal.ref, goal.pos);
        }

        if (line || !haveStart || !haveEnd)
        {
            _call.noSearch = NoSearch::OFF_FLOOR;
            AnswerNoCornerWay(haveStart, haveEnd, line);
            return;
        }
    }

    // Between a piece of surface and a floor that nothing joins to it the way is a dive. The mesh says what is surface:
    // it lies up to a yard over the water, and the terrain knows no water at some of its places.
    if (_cornerBot && !region && !lakeStart && !steepStart && !island.start.ref)
    {
        Player const* player = _source->ToPlayer();
        auto const isSurface = [&](dtPolyRef ref)
        {
            uint16 flags = 0;
            return dtStatusSucceed(_navMesh->getPolyFlags(ref, &flags)) && (flags & NAV_WATER);
        };
        bool const startAfloat = isSurface(start.ref);
        bool const endAfloat = isSurface(goal.ref);
        if ((startAfloat || endAfloat) && player &&
            startPos == G3D::Vector3(player->GetPositionX(), player->GetPositionY(), player->GetPositionZ()) &&
            _cornerTables->Floor(kinds).Apart(start.ref, goal.ref) &&
            BuildWaterPath(startPos, endPos, startAfloat, endAfloat))
            return;
    }

    CP::Settings settings;
    settings.filter = &floor;
    settings.startFilter = steepStart ? &steepFilter : nullptr;
    settings.lakeFilter = &lake;
    SetBounds(settings, _lengthLimit, _costLimit, _ruleBound);

    void (*const hook)(CornerSearch const&) = CornerSearchHook;
    bool const timed = hook || CalculatePathTimeHook;
    std::chrono::steady_clock::time_point began;
    if (timed)
        began = std::chrono::steady_clock::now();

    CP::Walls walls;
    if (_walls)
        walls.wall = [this](float const* centre) { return _walls(centre[2], centre[0], centre[1]); };

    CP::Region cornerRegion;
    if (region)
        cornerRegion = CornerRegionOf(*region, island.rise, _navMeshQuery, floor);

    // without walls each is the plain search
    CP::Answer const answer =
        region ? CountedRegionSearch(cornerRegion,
                                     [&]
                                     {
                                         return CP::FindRegion(*_navMesh, settings, walls, start, cornerRegion,
                                                               &_cornerTables->Floor(kinds), &_cornerTables->rims);
                                     })
               : CP::FindPath(*_navMesh, settings, walls, start, goal, &_cornerTables->Floor(kinds),
                              &_cornerTables->rims);

    _cornerSearch.source = _source;
    _cornerSearch.region = region != nullptr;
    _cornerSearch.bot = _cornerBot;
    _cornerSearch.caller = _caller;
    _cornerSearch.status = uint8(answer.status);
    _cornerSearch.waterEntries = uint32(answer.waterEntries.size());
    _cornerSearch.nodes = answer.counters.nodesMade;
    _cornerSearch.mapYards = float(answer.mapLength);
    _cornerSearch.cost = float(answer.cost);
    _cornerSearch.ignoredWalls = answer.ignoredWalls;
    _cornerSearch.listedPoint = Acore::PricedEnds::ChosenPoint(answer, cornerRegion);
    _cornerSearch.endFloor = answer.points.empty() ? 0.0f : answer.points.back().pos[1] + island.rise;
    if (timed)
    {
        auto const elapsed = std::chrono::steady_clock::now() - began;
        _cornerSearch.microseconds = uint32(std::chrono::duration_cast<std::chrono::microseconds>(elapsed).count());
        _cornerSearch.nanoseconds = CalculatePathTimer::Nanoseconds(elapsed);
        _call.placesNs = CalculatePathTimer::Nanoseconds(began - _callBegan);
        if (hook)
            hook(_cornerSearch);

        _heightsBegan = std::chrono::steady_clock::now();
    }

    // A search cut at CORNER_PATH_MAX_NODES is told for every unit kind, bots too (pathing PA.42 item 1), with the
    // caller's length limit: a mover that picks its own point states one, and its search then ends there (pathing
    // PA115d2). TellCutSearch bounds the lines per minute.
    uint32 untold = 0;
    if (answer.status == CP::Status::LIMIT && TellCutSearch(untold))
    {
        // the mover is the unit's movement generator at the call (MovementGeneratorType), which a spell's or a
        // script's own search does not change; the victim, whom a chase follows, and its place (G504)
        Unit const* mover = _source->ToUnit();
        Unit const* victim = mover ? mover->GetVictim() : nullptr;
        LOG_ERROR("movement",
                  "PathGenerator::BuildCornerPath: {} (bot {}, caller {}) corner search cut at {} nodes, length limit "
                  "{} yd, mover {}, forced end {}, way {} yd, on floor {:#04x} of map {} from ({}, {}, {}) "
                  "to {} ({}, {}, {}); "
                  "victim {} at ({}, {}, {}); {} cut searches untold before",
                  _source->GetGUID().ToString(), _cornerBot, CP::CallerWord(_caller), answer.counters.nodesMade,
                  _lengthLimit,
                  mover ? uint32(mover->GetMotionMaster()->GetCurrentMovementGeneratorType()) : 0u, _forceDestination,
                  answer.mapLength, kinds, _source->GetMapId(), startPos.x, startPos.y, startPos.z,
                  region ? "the region round" : "the point", endPos.x, endPos.y, endPos.z,
                  victim ? victim->GetGUID().ToString() : std::string("none"), victim ? victim->GetPositionX() : 0.0f,
                  victim ? victim->GetPositionY() : 0.0f, victim ? victim->GetPositionZ() : 0.0f, untold);
    }

    // A chase's or a fight's search that found no way within the bound's cost (SearchBound.h): a fault, told
    if (answer.status == CP::Status::TOO_LONG && _ruleBound > 0.0f)
        TellBoundHit("ended at cost bound", _ruleBound, startPos, endPos);

    // A region's way may be the start alone (a start in the region); its SHORT is a way, to the nearest point
    bool const shortOf = region && answer.status == CP::Status::SHORT;
    if ((answer.status != CP::Status::FOUND && !shortOf) || answer.points.empty() ||
        (!region && answer.points.size() < 2))
    {
        // No way is no way: nothing stands in for it but the line of a unit that flies or whose place is stated
        Unit const* unit = _source->ToUnit();
        AnswerNoCornerWay(true, true, unit && unit->CanFly());
        if (answer.status == CP::Status::NO_CONNECTION)
            _searchStatus = DT_FAILURE | DT_PARTIAL_RESULT;
        else if (answer.status == CP::Status::TOO_LONG)
        {
            // no way within the caller's length limit
            _searchStatus = DT_FAILURE | DT_BUFFER_TOO_SMALL;
            _type = PathType(_type | PATHFIND_SHORT);
        }
        else if (answer.status == CP::Status::LIMIT)
            _searchStatus = DT_FAILURE | DT_OUT_OF_NODES;
        else
        {
            _searchStatus = DT_FAILURE | DT_INVALID_PARAM;
            // The first 20 are told in full; every one is counted by CornerSearchHook (mod-playerbots' monitor row
            // "CornerPath::FindPath refused <kind>", G503)
            static std::atomic<uint32> logged{0};
            if (logged.fetch_add(1, std::memory_order_relaxed) < 20)
            {
                // which of the two places the search did not take, and why (Acore::CornerPath::PlaceFault)
                double startOff = 0.0;
                double endOff = 0.0;
                uint32 const startFault = uint32(CP::JudgePlace(*_navMesh, settings, start, true, &startOff));
                uint32 const endFault = region ? 0u : uint32(CP::JudgePlace(*_navMesh, settings, goal, false, &endOff));
                LOG_ERROR("movement",
                          "PathGenerator::BuildCornerPath: {} corner search status {} on floor {:#04x} of map {} "
                          "from ({}, {}, {}) to ({}, {}, {}); start polygon {:#x} fault {} ({} yd outside), end "
                          "polygon {:#x} fault {} ({} yd outside)",
                          _source->GetGUID().ToString(), uint32(answer.status), kinds, _source->GetMapId(), startPos.x,
                          startPos.y, startPos.z, endPos.x, endPos.y, endPos.z, uint64(start.ref), startFault, startOff,
                          uint64(goal.ref), endFault, endOff);
            }
        }

        return;
    }

    _searchStatus = DT_SUCCESS;
    _call.corners = uint32(answer.points.size());

    // The points: the unit's place, the way's turns and its end, and between two of them a point every
    // SMOOTH_PATH_STEP_SIZE on the map (callers count on that step). Heights are the mesh's along each straight piece
    // (its detail mesh's where it has one), 0.5 above it, and NormalizePath then puts every point on the ground, except
    // where the ground it finds is not the mesh's floor (Acore::CornerGround::KeepsMesh): such a point keeps the mesh's
    // height. The lookup searches the server's collision down from the point, so where the mesh reaches past the
    // collision's floor (a pier's or a tower's edge) it finds the next floor below, the seabed or the ground far down,
    // and a path's end there would put the unit in the water under the pier. Where something hangs close over the mesh
    // it finds that thing's top, and a path's end there would put the unit up on it. In water the drop is measured
    // from the surface: a swimmer's point lies its depth in water below it. The rule holds for every unit on a corner
    // path, on a mesh with a detail mesh and on one without; the start is the unit's own place and keeps the lookup's.
    // On a top that moved the mesh's height is the top's live height (IslandOf).
    float const lift = MESH_LIFT_YARDS + island.rise;
    Clear();
    _pathPoints.push_back(startPos);
    float const* first = answer.points.front().pos;
    if (dtVdist2DSqr(first, startPoint) > 0.01f)
        _pathPoints.emplace_back(first[2], first[0], first[1] + lift);

    AppendCornerPoints(*_navMesh, answer, !_useStraightPath, lift, _pathPoints, _stretches);
    std::size_t const onMesh = _pathPoints.size();
    // a way that ends on the shore names no other place there (rule 11)
    if (lakeStart && onMesh > 1 && !Acore::PathStretches::LakeEnd(_stretches))
        _stretches.assign(1, {0, uint32(onMesh - 1), Acore::PathStretches::StretchKind::Lake});

    if (_pathPoints.size() < 2)
        _pathPoints.push_back(_pathPoints.back());

    FinishCornerPath(onMesh, lift, island.rise, shortOf, false, false);
}

void PathGenerator::FinishCornerPath(std::size_t onMesh, float lift, float rise, bool shortOf, bool keepsStart,
                                     bool keepsEnd)
{
    G3D::Vector3 const givenStart = _pathPoints.front();
    G3D::Vector3 const givenEnd = _pathPoints.back();
    std::vector<float> meshHeights;
    meshHeights.reserve(onMesh);
    for (std::size_t i = 0; i < onMesh; ++i)
        meshHeights.push_back(_pathPoints[i].z - lift + rise);

    NormalizePath();
    if (keepsStart)
        _pathPoints.front() = givenStart;
    if (keepsEnd)
        _pathPoints.back() = givenEnd;

    Unit const* const unit = _source->ToUnit();
    float const hover = unit ? unit->GetHoverHeight() : 0.0f;
    float largestDrop = 0.0f;
    uint32 kept = 0;
    for (std::size_t i = 1; i < onMesh; ++i)
    {
        if (Acore::PathStretches::InsideDive(_stretches, uint32(i)) || (keepsEnd && i + 1 == _pathPoints.size()))
            continue;

        G3D::Vector3& point = _pathPoints[i];
        float drop = meshHeights[i] - point.z;
        if (drop > Acore::CornerGround::DROP_YARDS &&
            _source->GetMap()->IsInWater(_source->GetPhaseMask(), point.x, point.y, point.z,
                                         _source->GetCollisionHeight()))
            drop -= _source->GetMinHeightInWater();

        largestDrop = std::max(largestDrop, drop);
        // the floor under what hangs over the mesh: searched from as far over the mesh as the points are lifted
        float const meshHeight = meshHeights[i];
        auto const floorUnder = [&]
        {
            return _source->GetMap()->GetHeight(_source->GetPhaseMask(), point.x, point.y,
                                                meshHeight + MESH_LIFT_YARDS) > INVALID_HEIGHT;
        };
        // a unit that hovers is set that far over the ground it finds
        float const above = drop < 0.0f ? -drop - hover : -drop;
        if (!Acore::CornerGround::KeepsMesh(above, floorUnder))
            continue;

        uint32 untold = 0;
        if (TellKeptHeight(untold))
            LOG_INFO("movement.heights",
                     "PathGenerator::BuildCornerPath: {} keeps the mesh's height {} at ({}, {}) on map {}, point {} of "
                     "{}: the ground lookup gave {} ({} yd below it); {} kept points untold before",
                     _source->GetGUID().ToString(), meshHeight, point.x, point.y, _source->GetMapId(), i, onMesh,
                     point.z, drop, untold);
        point.z = drop < 0.0f ? meshHeight + hover : meshHeight;
        ++kept;
    }
    CountDrop(largestDrop, kept);

    // The slope check (a feared player's flee): the way ends before its first step that the unit neither swims nor
    // climbs. The points are on the ground by now, so the step's heights are the ground's and not the mesh's. A first
    // step too steep is no way.
    bool cut = false;
    if (_slopeCheck)
    {
        for (std::size_t i = 0; i + 1 < _pathPoints.size() && !cut; ++i)
        {
            G3D::Vector3 const& from = _pathPoints[i];
            G3D::Vector3 const& to = _pathPoints[i + 1];
            if (Acore::PathStretches::DivesFrom(_stretches, uint32(i)) ||
                IsSwimmableSegment(from.x, from.y, from.z, to.x, to.y, to.z) ||
                IsWalkableClimb(from.x, from.y, from.z, to.x, to.y, to.z))
                continue;

            if (i == 0)
            {
                BuildShortcut();
                _type = PATHFIND_NOPATH;
                _searchStatus = DT_FAILURE | DT_SLOPE_TOO_STEEP;
                return;
            }

            _pathPoints.resize(i + 1);
            Acore::PathStretches::CutEnd(_stretches, uint32(i + 1));
            cut = true;
        }
    }

    SetActualEndPosition(_pathPoints.back());
    _type = shortOf ? PathType(PATHFIND_NORMAL | PATHFIND_SHORT_OF_REGION) : PATHFIND_NORMAL;

    // force the given destination, if needed: it lies within the bound of the way's end
    if (!cut && _forceDestination && !InRange(GetEndPosition(), GetActualEndPosition(), 1.0f, 1.0f))
    {
        SetActualEndPosition(GetEndPosition());
        // the far end of a connection stays: from its start no line leads to the place
        if (EndsConnection(_stretches, uint32(_pathPoints.size() - 1)))
            _pathPoints.push_back(GetEndPosition());
        else if (keepsEnd)
            _pathPoints.back() = GetEndPosition();  // beside the boxes, in the same water: still the dive's end
        else
        {
            _pathPoints.back() = GetEndPosition();
            Acore::PathStretches::CutEnd(_stretches, uint32(_pathPoints.size() - 1));
        }

        _type = PathType(PATHFIND_NORMAL | PATHFIND_NOT_USING_PATH);
    }
}

// What a unit of the corner search gets that has no way (the contract at PathGenerator::CornerSearch). line: the floor
// does not bind the unit here. The two points of "no way" are for readers of points only; the line's are walked.
void PathGenerator::AnswerNoCornerWay(bool haveStart, bool haveEnd, bool line)
{
    BuildShortcut();
    uint32 const offFloor = (haveStart ? 0 : PATHFIND_FARFROMPOLY_START) | (haveEnd ? 0 : PATHFIND_FARFROMPOLY_END);
    if (_cornerBot || (!line && !_forceDestination))
    {
        _type = PathType(PATHFIND_NOPATH | offFloor);
        return;
    }

    // a stated place is the point itself, not the ground under it
    if (_forceDestination)
    {
        SetActualEndPosition(GetEndPosition());
        _pathPoints.back() = GetEndPosition();
    }

    _type = PathType(PATHFIND_NORMAL | PATHFIND_NOT_USING_PATH | offFloor);
}

// Whether the floor does not bind a unit that has no place on it (the rule of Detour's search, before the corner
// search, for a unit far from its polygon; BuildRayPath keeps it): it can fly; it falls to a lower end; it swims and
// both ends are in liquid. Never a bot.
bool PathGenerator::KeepsLineOffFloor(G3D::Vector3 const& startPos, G3D::Vector3 const& endPos) const
{
    Unit const* unit = _source->ToUnit();
    if (!unit || _cornerBot)
        return false;

    return unit->CanFly() || (unit->IsFalling() && endPos.z < startPos.z) ||
           (unit->CanSwim() && InLiquid(startPos) && InLiquid(endPos));
}

bool PathGenerator::InLiquid(G3D::Vector3 const& point) const
{
    auto const liquid = _source->GetMap()->GetLiquidData(_source->GetPhaseMask(), point.x, point.y, point.z,
                                                         _source->GetCollisionHeight(), {});
    return (liquid.Status & MAP_LIQUID_STATUS_IN_CONTACT) != 0;
}

PathGenerator::Piece PathGenerator::SamePiece(WorldObject const* unit, G3D::Vector3 const& first,
                                              G3D::Vector3 const& second)
{
    PathGenerator path(unit);
    if (!path._cornerTables || !path._navMesh || !path._navMeshQuery ||
        !path._cornerTables->cornerFloor.BuiltFor(path._filter))
        return Piece::UNKNOWN;

    float const firstPoint[VERTEX_SIZE] = { first.y, first.z, first.x };
    float const secondPoint[VERTEX_SIZE] = { second.y, second.z, second.x };
    // the floor and the places of a search from the first point, moving floors included (IslandOf)
    Acore::CornerPath::Floors const& floors = path._cornerTables->floors;
    Island const island = IslandOf(unit->GetMap(), *path._navMeshQuery, firstPoint, floors.KindsOf(path._filter));
    dtQueryFilterExt floor = path._filter;
    floors.SetFlags(island.kinds, floor);
    Acore::CornerPath::Place one = island.start;
    Acore::CornerPath::Place other;
    bool const placed = one.ref != INVALID_POLYREF
                            ? IslandPlace(*path._navMeshQuery, island, secondPoint, other)
                            : path.CornerPlace(firstPoint, floor, one.ref, one.pos) &&
                                  path.CornerPlace(secondPoint, floor, other.ref, other.pos);
    if (!placed)
        return Piece::UNKNOWN;

    Acore::CornerPath::Pieces const& pieces = path._cornerTables->Floor(island.kinds);
    if (pieces.Apart(one.ref, other.ref))
        return Piece::APART;

    return pieces.Reaches(one.ref, other.ref) ? Piece::SAME : Piece::UNKNOWN;
}

PathGenerator::StraightLine PathGenerator::StraightStep(WorldObject const* unit, G3D::Vector3 const& from, float angle,
                                                        float yards)
{
    StraightLine answer;
    answer.end = from;
    // aboard, the unit's world place may lie over a dock's polygons; it stands on none of them
    if (unit->GetTransport())
    {
        answer.ground = Acore::Straight::Ground::NO_FLOOR;
        return answer;
    }

    PathGenerator path(unit);
    if (!path._cornerTables || !path._navMesh || !path._navMeshQuery)
        return answer;

    float const point[VERTEX_SIZE] = { from.y, from.z, from.x };
    // the moving floors as BuildRayPath's ray: a start on a top that moved walks that top alone, at its resting
    // height, and every other start walks round the tops that are away
    uint16 const kinds = path._cornerTables->floors.KindsOf(path._filter);
    Island const island = IslandOf(unit->GetMap(), *path._navMeshQuery, point, kinds);
    dtQueryFilter filter = path._filter;
    filter.setExcludeFlags(uint16(path._filter.getExcludeFlags() | (kinds & ~island.kinds)));
    Acore::CornerPath::Place start = island.start;
    if (start.ref == INVALID_POLYREF && !Acore::Straight::PlaceOf(*path._navMeshQuery, filter, point, start))
    {
        answer.ground = Acore::Straight::Ground::NO_FLOOR;
        return answer;
    }

    // the game's angle on Detour's axes: game x is Detour's z, game y Detour's x
    Acore::Straight::Step const step =
        Acore::Straight::Walk(*path._navMeshQuery, filter, start, std::sin(angle), std::cos(angle), yards);
    answer.ground = step.ground;
    if (step.ground == Acore::Straight::Ground::FLOOR)
    {
        answer.yards = step.yards;
        answer.end = G3D::Vector3(step.end[2], step.end[0], step.end[1] + island.rise);
    }

    return answer;
}

PathGenerator::WalkEnds PathGenerator::NearestByWalk(Map const* map, G3D::Vector3 const& from,
                                                     std::vector<G3D::Vector3> const& ends, std::size_t most,
                                                     float reachYards, bool steepStart, bool backwards)
{
    namespace CP = Acore::CornerPath;

    WalkEnds answer;
    if (!map || !most)
        return answer;

    MMapData const& data = map->GetMapCollisionData().GetMMapData();
    dtNavMesh const* mesh = data.GetNavMesh();
    MMAP::MeshTables const* tables = data.GetMeshTables();
    dtQueryFilter flags;
    flags.setIncludeFlags(MMAP::CORNER_FLOOR_INCLUDE);
    flags.setExcludeFlags(MMAP::CORNER_FLOOR_EXCLUDE);
    if (!mesh || !tables || !tables->cornerFloor.BuiltFor(flags))
        return answer;

    // The places are found with a query of this call (no search runs on it): the map's own belongs to its thread
    MMAP::ManagedNavMeshQuery query(dtAllocNavMeshQuery());
    if (!query || dtStatusFailed(query->init(mesh, 16)))
        return answer;

    // the moving floors (IslandOf): on a top that moved the start is the top and the ends are on tops of its kind
    float const startPoint[VERTEX_SIZE] = {from.y, from.z, from.x};
    Island const island = IslandOf(map, *query, startPoint, tables->floors.KindsOf(flags));
    dtQueryFilter floor = flags;
    tables->floors.SetFlags(island.kinds, floor);
    dtQueryFilter steepFilter = floor;
    steepFilter.setIncludeFlags(uint16(floor.getIncludeFlags() | NAV_GROUND_STEEP));
    steepFilter.setExcludeFlags(uint16(floor.getExcludeFlags() & ~NAV_GROUND_STEEP));
    CP::Place start = island.start;
    bool steep = false;
    bool haveStart = start.ref != INVALID_POLYREF ||
                     CornerPlaceOf(query.get(), startPoint, floor, start.ref, start.pos);
    if (!haveStart && steepStart && !backwards)
        haveStart = steep = CornerPlaceOf(query.get(), startPoint, steepFilter, start.ref, start.pos);
    if (!haveStart)
        return answer;

    std::vector<CP::Place> places;
    std::vector<uint32> indexOf;
    for (std::size_t i = 0; i < ends.size(); ++i)
    {
        float const point[VERTEX_SIZE] = {ends[i].y, ends[i].z, ends[i].x};
        CP::Place place;
        if (island.start.ref ? !IslandPlace(*query, island, point, place)
                             : !CornerPlaceOf(query.get(), point, floor, place.ref, place.pos))
            continue;

        places.push_back(place);
        indexOf.push_back(uint32(i));
    }

    answer.known = true;
    if (places.empty())
        return answer;

    CP::Settings settings;
    settings.filter = &floor;
    settings.startFilter = steep ? &steepFilter : nullptr;
    settings.waterFlags = NAV_WATER;
    settings.waterEntryPenalty = CORNER_PATH_WATER_ENTRY_YARDS;
    settings.waterRule = CP::WaterRule::FLAT;
    settings.maxNodes = CORNER_PATH_MAX_NODES;
    settings.backwards = backwards;
    CP::NearestEnds const nearest = CP::FindNearestEnds(*mesh, settings, start, places, most, reachYards,
                                                        &tables->Floor(island.kinds), &tables->rims);
    answer.nodes = nearest.counters.nodesMade;
    uint32 untold = 0;
    if (nearest.status == CP::Status::LIMIT && TellCutSearch(untold))
    {
        // the end places too, the first NAMED_ENDS of them, in BuildCornerPath's "(x, y, z)" style, so that a parser
        // reads both lines alike (pathing PA115e: where searches hit the node limit, with both ends)
        std::size_t constexpr NAMED_ENDS = 8;
        std::string endPlaces;
        for (std::size_t i = 0; i < places.size() && i < NAMED_ENDS; ++i)
        {
            G3D::Vector3 const& end = ends[indexOf[i]];
            endPlaces += Acore::StringFormat("{}({}, {}, {})", i ? ", " : "", end.x, end.y, end.z);
        }
        if (places.size() > NAMED_ENDS)
            endPlaces += Acore::StringFormat(" +{} more", places.size() - NAMED_ENDS);
        LOG_ERROR("movement",
                  "PathGenerator::NearestByWalk: corner search for {} ends cut at {} nodes on map {} from ({}, {}, {}) "
                  "to {} (the caller's unit is not known here{}); {} cut searches untold before",
                  places.size(), nearest.counters.nodesMade, map->GetId(), from.x, from.y, from.z, endPlaces,
                  backwards ? "; asked backwards, the walks lead to the first place" : "", untold);
    }
    if (nearest.status != CP::Status::FOUND && nearest.status != CP::Status::NO_CONNECTION)
    {
        answer.known = false;  // the node limit before any end: nothing is known
        return answer;
    }

    for (CP::ReachedEnd const& end : nearest.ends)
        answer.ends.push_back({indexOf[std::size_t(end.end)], float(end.mapLength), float(end.cost)});

    return answer;
}

PathGenerator::RegionWay PathGenerator::FindRegionWay(Map const* map, G3D::Vector3 const& from,
                                                      PathRegion const& region, bool steepStart, bool backwards)
{
    namespace CP = Acore::CornerPath;

    RegionWay answer;
    if (!map)
        return answer;

    MMapData const& data = map->GetMapCollisionData().GetMMapData();
    dtNavMesh const* mesh = data.GetNavMesh();
    MMAP::MeshTables const* tables = data.GetMeshTables();
    dtQueryFilter flags;
    flags.setIncludeFlags(MMAP::CORNER_FLOOR_INCLUDE);
    flags.setExcludeFlags(MMAP::CORNER_FLOOR_EXCLUDE);
    if (!mesh || !tables || !tables->cornerFloor.BuiltFor(flags))
        return answer;

    MMAP::ManagedNavMeshQuery query(dtAllocNavMeshQuery());
    if (!query || dtStatusFailed(query->init(mesh, 16)))
        return answer;

    // the moving floors (IslandOf): on a top that moved the start is the top, the region lies at its resting height
    float const startPoint[VERTEX_SIZE] = {from.y, from.z, from.x};
    Island const island = IslandOf(map, *query, startPoint, tables->floors.KindsOf(flags));
    dtQueryFilter floor = flags;
    tables->floors.SetFlags(island.kinds, floor);
    dtQueryFilter steepFilter = floor;
    steepFilter.setIncludeFlags(uint16(floor.getIncludeFlags() | NAV_GROUND_STEEP));
    steepFilter.setExcludeFlags(uint16(floor.getExcludeFlags() & ~NAV_GROUND_STEEP));
    CP::Place start = island.start;
    bool steep = false;
    bool haveStart = start.ref != INVALID_POLYREF ||
                     CornerPlaceOf(query.get(), startPoint, floor, start.ref, start.pos);
    if (!haveStart && steepStart && !backwards)
        haveStart = steep = CornerPlaceOf(query.get(), startPoint, steepFilter, start.ref, start.pos);
    if (!haveStart)
        return answer;

    CP::Settings settings;
    settings.filter = &floor;
    settings.startFilter = steep ? &steepFilter : nullptr;
    settings.waterFlags = NAV_WATER;
    settings.waterEntryPenalty = CORNER_PATH_WATER_ENTRY_YARDS;
    settings.waterRule = CP::WaterRule::FLAT;
    settings.maxNodes = CORNER_PATH_MAX_NODES;
    settings.backwards = backwards;
    CP::Region const cornerRegion = CornerRegionOf(region, island.rise, query.get(), floor);
    CP::Answer const way = CountedRegionSearch(
        cornerRegion,
        [&]
        {
            return CP::FindRegion(*mesh, settings, start, cornerRegion, &tables->Floor(island.kinds), &tables->rims);
        });
    answer.nodes = way.counters.nodesMade;
    if ((way.status != CP::Status::FOUND && way.status != CP::Status::SHORT) || way.points.empty())
        return answer;

    float const* end = way.points.back().pos;
    answer.known = true;
    answer.shortOf = way.status == CP::Status::SHORT;
    answer.end = G3D::Vector3(end[2], end[0], end[1] + island.rise);
    answer.listedPoint = Acore::PricedEnds::ChosenPoint(way, cornerRegion);
    answer.mapYards = float(way.mapLength);
    answer.cost = float(way.cost);
    return answer;
}

std::vector<PathRegion::Point> PathGenerator::FloorPoints(Map const* map, PathRegion const& region, float step,
                                                          float offsetX, float offsetY)
{
    std::vector<PathRegion::Point> points;
    if (!map)
        return points;

    MMapData const& data = map->GetMapCollisionData().GetMMapData();
    dtNavMesh const* mesh = data.GetNavMesh();
    if (!mesh)
        return points;

    MMAP::ManagedNavMeshQuery query(dtAllocNavMeshQuery());
    if (!query || dtStatusFailed(query->init(mesh, 16)))
        return points;

    MMAP::MeshTables const* tables = data.GetMeshTables();
    dtQueryFilter flags;
    flags.setIncludeFlags(MMAP::CORNER_FLOOR_INCLUDE);
    flags.setExcludeFlags(MMAP::CORNER_FLOOR_EXCLUDE);
    dtQueryFilter floor = flags;
    // the moving floors (IslandOf), with the centre as the start: a centre on a top that moved (it stands on the same
    // top as the region's ends) takes that top's points, found at its resting height and raised by its rise to where
    // it stands now, so a ray from them starts at the live height and CornerRegionOf lowers them once; a centre
    // elsewhere walks round the tops that moved. Rise 0 and the same kinds on every other map: the points unchanged
    float rise = 0.0f;
    if (tables)
    {
        float const centre[VERTEX_SIZE] = {region.centre.y, region.centre.z, region.centre.x};
        uint16 const kinds = tables->floors.KindsOf(floor);
        Island const island = IslandOf(map, *query, centre, kinds);
        if (island.kinds != kinds)
            tables->floors.SetFlags(island.kinds, floor);
        rise = island.rise;
    }

    // Detour's axes: the map's first is world y, its second world x
    Acore::FloorGrid::Grid grid;
    grid.centre[0] = region.centre.y;
    grid.centre[1] = region.centre.z - rise;
    grid.centre[2] = region.centre.x;
    grid.least = region.least;
    grid.greatest = region.greatest;
    grid.below = region.below;
    grid.above = region.above;
    grid.step = step;
    grid.offset[0] = offsetY;
    grid.offset[1] = offsetX;
    std::vector<Acore::FloorGrid::Point> found;
    if (!Acore::FloorGrid::Points(*query, floor, grid, found))
        return points;

    points.reserve(found.size());
    for (Acore::FloorGrid::Point const& point : found)
        points.push_back({G3D::Vector3(point.pos[2], point.pos[0], point.pos[1] + rise), point.ref});

    return points;
}

void PathGenerator::NormalizePath()
{
    bool const snapBladeEdgeArenaRopes = _source->GetMapId() == MAP_BLADES_EDGE_ARENA;
    for (std::size_t i = 0; i < _pathPoints.size(); ++i)
    {
        if (Acore::PathStretches::InsideDive(_stretches, uint32(i)))
            continue;

        G3D::Vector3& point = _pathPoints[i];
        if (snapBladeEdgeArenaRopes && TrySnapToBladeEdgeArenaRope(point))
            continue;

        _source->UpdateAllowedPositionZ(point.x, point.y, point.z);
    }
}

void PathGenerator::BuildShortcut()
{
    Clear();

    // make two point path, our curr pos is the start, and dest is the end
    _pathPoints.resize(2);

    // set start and a default next position
    _pathPoints[0] = GetStartPosition();
    _pathPoints[1] = GetActualEndPosition();

    NormalizePath();

    _type = PATHFIND_SHORTCUT;
}

static bool IsBot(Player const* player)
{
    return player && player->GetSession() && player->GetSession()->IsHeadless();
}

bool PathGenerator::IsBotOrItsCreature(Unit const* unit)
{
    if (Creature const* creature = unit->ToCreature())
        return creature->CanWalk() && IsBot(creature->GetCharmerOrOwnerPlayerOrPlayerItself());

    return IsBot(unit->ToPlayer());
}

void PathGenerator::CreateFilter()
{
    uint16 includeFlags = 0;
    uint16 excludeFlags = 0;
    bool isHeadless = false;

    if (_source->IsCreature())
    {
        Creature* creature = (Creature*)_source;
        if (creature->CanWalk())
        {
            includeFlags |= MMAP::WALKER_FLOOR;

            // a creature that a bot owns or charms follows it over the jump links; a generator keeps the answer of
            // its making when the charm ends
            if (IsBotOrItsCreature(creature))
                includeFlags |= NAV_JUMP;
        }

        // creatures don't take environmental damage
        if (creature->CanEnterWater())
            includeFlags |= (NAV_WATER | NAV_MAGMA);
    }
    else // assume Player
    {
        // Bots navigate with a stricter filter: include ground + water but exclude lava/slime and
        // NAV_GROUND_STEEP (the 50-60deg slopes the extractor tags via modAlmostUnwalkableTriangles), so
        // they keep off steep mountainsides and follow gentle ground/roads. They also take the jump links.
        // Real players may path across steep terrain, and a charge or a fear never leads them over a jump link.
        if (IsBot(_source->ToPlayer()))
        {
            includeFlags |= MMAP::CORNER_FLOOR_INCLUDE;
            excludeFlags |= MMAP::CORNER_FLOOR_EXCLUDE;
            isHeadless = true;
        }
        else
        {
            // perfect support not possible, just stay 'safe'
            includeFlags |= MMAP::WALKER_SWIMMER_FLOOR;
        }
    }

    _filter.setIncludeFlags(includeFlags);
    _filter.setExcludeFlags(excludeFlags);

    // Every unit walks by the corner search where the map's mesh has its tables (pathing PA115a, PA115d1), a bot by
    // two rules of its own (the steep start, never the line off the floor)
    if (Map const* map = _source->FindMap())
        _cornerTables = map->GetMapCollisionData().GetMMapData().GetMeshTables();

    _cornerBot = isHeadless;

    UpdateFilter();
}

// A swimming bot gets no floor here that a walking one lacks: the pieces of its floor are those of the bots' floor
static_assert(MMAP::CORNER_FLOOR_INCLUDE & NAV_WATER, "the bots' floor must hold the water UpdateFilter adds");
// Nor with its head under lava: UpdateFilter includes the lava, but what a filter excludes stands before that
static_assert((MMAP::CORNER_FLOOR_EXCLUDE & (NAV_MAGMA | NAV_SLIME)) == (NAV_MAGMA | NAV_SLIME),
              "lava and slime must be no floor of a bot, whatever UpdateFilter adds");

void PathGenerator::UpdateFilter()
{
    // allow creatures to cheat and use different movement types if they are moved
    // forcefully into terrain they can't normally move in
    if (Unit const* _sourceUnit = _source->ToUnit())
    {
        if (_sourceUnit->IsInWater() || _sourceUnit->IsUnderWater())
        {
            uint16 includedFlags = _filter.getIncludeFlags();
            includedFlags |= GetNavTerrain(_source->GetPositionX(),
                _source->GetPositionY(),
                _source->GetPositionZ());

            _filter.setIncludeFlags(includedFlags);
        }

        /*if (Creature const* _sourceCreature = _source->ToCreature())
            if (_sourceCreature->IsInCombat() || _sourceCreature->IsInEvadeMode())
                _filter.setIncludeFlags(_filter.getIncludeFlags() | NAV_GROUND_STEEP);*/
    }
}

NavTerrain PathGenerator::GetNavTerrain(float x, float y, float z) const
{
    LiquidData const& liquidData = _source->GetMap()->GetLiquidData(_source->GetPhaseMask(), x, y, z, _source->GetCollisionHeight(), {});
    if (liquidData.Status == LIQUID_MAP_NO_WATER)
        return NAV_GROUND;

    switch (liquidData.Flags)
    {
        case MAP_LIQUID_TYPE_WATER:
        case MAP_LIQUID_TYPE_OCEAN:
            return NAV_WATER;
        case MAP_LIQUID_TYPE_MAGMA:
        case MAP_LIQUID_TYPE_SLIME:
            return NAV_MAGMA;
        default:
            return NAV_GROUND;
    }
}

bool PathGenerator::HaveTile(G3D::Vector3 const& p) const
{
    int tx = -1, ty = -1;
    float point[VERTEX_SIZE] = { p.y, p.z, p.x };

    _navMesh->calcTileLoc(point, &tx, &ty);

    /// Workaround
    /// For some reason, often the tx and ty variables wont get a valid value
    /// Use this check to prevent getting negative tile coords and crashing on getTileAt
    if (tx < 0 || ty < 0)
        return false;

    return (_navMesh->getTileAt(tx, ty, 0) != nullptr);
}

bool PathGenerator::IsWalkableClimb(float const* v1, float const* v2) const
{
    return IsWalkableClimb(v1[2], v1[0], v1[1], v2[2], v2[0], v2[1]);
}

bool PathGenerator::IsWalkableClimb(float x, float y, float z, float destX, float destY, float destZ) const
{
    return IsWalkableClimb(x, y, z, destX, destY, destZ, _source->GetCollisionHeight());
}

/**
 * @brief Check if a slope can be climbed based on source height
 * This method is meant for short distances or linear paths
 *
 * @param x start x coord
 * @param y start y coord
 * @param z start z coord
 * @param destX destination x coord
 * @param destY destination y coord
 * @param destZ destination z coord
 * @param sourceHeight height of the source
 * @return bool check if you can climb the path
 */
bool PathGenerator::IsWalkableClimb(float x, float y, float z, float destX, float destY, float destZ, float sourceHeight)
{
    float diffHeight = std::abs(destZ - z);
    float reqHeight = GetRequiredHeightToClimb(x, y, z, destX, destY, destZ, sourceHeight);
    // check walkable slopes, based on unit height
    return diffHeight <= reqHeight;
}

/**
 * @brief Return the height of a slope that can be climbed based on source height
 * This method is meant for short distances or linear paths
 *
 * @param x start x coord
 * @param y start y coord
 * @param z start z coord
 * @param destX destination x coord
 * @param destY destination y coord
 * @param destZ destination z coord
 * @param sourceHeight height of the source
 * @return float the maximum height that a source can climb based on slope angle
 */
float PathGenerator::GetRequiredHeightToClimb(float x, float y, float z, float destX, float destY, float destZ, float sourceHeight)
{
    float slopeAngle = getSlopeAngleAbs(x, y, z, destX, destY, destZ);
    float slopeAngleDegree = (slopeAngle * 180.0f / M_PI);
    float climbableHeight = sourceHeight - (sourceHeight * (slopeAngleDegree / 100));
    return climbableHeight;
}

bool PathGenerator::InRange(G3D::Vector3 const& p1, G3D::Vector3 const& p2, float r, float h) const
{
    G3D::Vector3 d = p1 - p2;
    return (d.x * d.x + d.y * d.y) < r * r && fabsf(d.z) < h;
}

void PathGenerator::ShortenPathUntilDist(G3D::Vector3 const& target, float dist)
{
    if (GetPathType() == PATHFIND_BLANK || _pathPoints.size() < 2)
    {
        LOG_ERROR("movement", "PathGenerator::ReducePathLengthByDist called before path was successfully built");
        return;
    }

    float const distSq = dist * dist;

    // the first point of the path must be outside the specified range
    // (this should have really been checked by the caller...)
    if ((_pathPoints[0] - target).squaredLength() < distSq)
        return;

    // check if we even need to do anything
    if ((*_pathPoints.rbegin() - target).squaredLength() >= distSq)
        return;

    std::size_t i = _pathPoints.size() - 1;
    float x, y, z, collisionHeight = _source->GetCollisionHeight();
    // find the first i s.t.:
    //  - _pathPoints[i] is still too close
    //  - _pathPoints[i-1] is too far away
    // => the end point is somewhere on the line between the two
    while (1)
    {
        // we know that pathPoints[i] is too close already (from the previous iteration)
        if ((_pathPoints[i - 1] - target).squaredLength() >= distSq)
            break; // bingo!

        bool canCheckSlope = _slopeCheck && (GetPathType() & ~(PATHFIND_NOT_USING_PATH));

        // check if the shortened path is still in LoS with the target and it is walkable
        _source->GetHitSpherePointFor({ _pathPoints[i - 1].x, _pathPoints[i - 1].y, _pathPoints[i - 1].z + collisionHeight }, x, y, z);
        if (!_source->GetMap()->isInLineOfSight(x, y, z, _pathPoints[i - 1].x, _pathPoints[i - 1].y, _pathPoints[i - 1].z + collisionHeight,
            _source->GetPhaseMask(), LINEOFSIGHT_ALL_CHECKS, VMAP::ModelIgnoreFlags::Nothing) || (canCheckSlope &&
                !IsSwimmableSegment(_source->GetPositionX(), _source->GetPositionY(), _source->GetPositionZ(), _pathPoints[i - 1].x, _pathPoints[i - 1].y, _pathPoints[i - 1].z) &&
                !IsWalkableClimb(_source->GetPositionX(), _source->GetPositionY(), _source->GetPositionZ(), _pathPoints[i - 1].x, _pathPoints[i - 1].y, _pathPoints[i - 1].z)))
        {
            // whenver we find a point that is not valid anymore, simply use last valid path
            _pathPoints.resize(i + 1);
            Acore::PathStretches::CutEnd(_stretches, uint32(i + 1));
            return;
        }

        if (!--i)
        {
            // no point found that fulfills the condition
            _pathPoints[0] = _pathPoints[1];
            _pathPoints.resize(2);
            _stretches.clear();
            return;
        }
    }

    // over a connection there is no floor between the two: the way ends at its far end, a little nearer than asked
    if (EndsConnection(_stretches, uint32(i)))
    {
        _pathPoints.resize(i + 1);
        Acore::PathStretches::CutEnd(_stretches, uint32(i + 1));
        return;
    }

    // ok, _pathPoints[i] is too close, _pathPoints[i-1] is not, so our target point is somewhere between the two...
    //   ... settle for a guesstimate since i'm not confident in doing trig on every chase motion tick...
    // (@todo review this)
    _pathPoints[i] += (_pathPoints[i - 1] - _pathPoints[i]).direction() * (dist - (_pathPoints[i] - target).length());
    _pathPoints.resize(i + 1);
    // point i moved: along its line in a dive, which ends there now
    Acore::PathStretches::CutEnd(_stretches,
                                 uint32(Acore::PathStretches::DivesFrom(_stretches, uint32(i - 1)) ? i + 1 : i));
}

bool PathGenerator::IsInvalidDestinationZ(Unit const* target) const
{
    return (target->GetPositionZ() - GetActualEndPosition().z) > 5.0f;
}

void PathGenerator::AddFarFromPolyFlags(bool startFarFromPoly, bool endFarFromPoly)
{
    if (startFarFromPoly)
    {
        _type = PathType(_type | PATHFIND_FARFROMPOLY_START);
    }
    if (endFarFromPoly)
    {
        _type = PathType(_type | PATHFIND_FARFROMPOLY_END);
    }
}

/**
 * @brief predict if a certain segment is underwater and the unit can swim
 * Must only be used for very short segments since this check doesn't work on
 * long paths that alternate terrain and water.
 *
 * @param v1
 * @param v2
 * @return true
 * @return false
 */
bool PathGenerator::IsSwimmableSegment(float const* v1, float const* v2, bool checkSwim) const
{
    return IsSwimmableSegment(v1[2], v1[0], v1[1], v2[2], v2[0], v2[1], checkSwim);
}

/**
 * @brief predict if a certain segment is underwater and the unit can swim
 * Must only be used for very short segments since this check doesn't work on
 * long paths that alternate terrain and water.
 *
 * @param x
 * @param y
 * @param z
 * @param destX
 * @param destY
 * @param destZ
 * @param checkSwim also check if the unit can swim
 * @return true if there's water at the end AND at the start of the segment
 * @return false if there's no water at the end OR at the start of the segment
 */
bool PathGenerator::IsSwimmableSegment(float x, float y, float z, float destX, float destY, float destZ, bool checkSwim) const
{
    Creature const* _sourceCreature = _source->ToCreature();
    return _source->GetMap()->IsInWater(_source->GetPhaseMask(), x, y, z, _source->GetCollisionHeight()) &&
        _source->GetMap()->IsInWater(_source->GetPhaseMask(), destX, destY, destZ, _source->GetCollisionHeight()) &&
        (!checkSwim || !_sourceCreature || _sourceCreature->CanSwim());
}

bool PathGenerator::IsWaterPath(Movement::PointsArray pathPoints) const
{
    bool waterPath = true;
    // Check both start and end points, if they're both in water, then we can *safely* let the creature move
    for (uint32 i = 0; i < pathPoints.size(); ++i)
    {
        NavTerrain terrain = GetNavTerrain(pathPoints[i].x, pathPoints[i].y, pathPoints[i].z);
        // One of the points is not in the water
        if (terrain != NAV_MAGMA && terrain != NAV_WATER)
        {
            waterPath = false;
            break;
        }
    }

    return waterPath;
}
