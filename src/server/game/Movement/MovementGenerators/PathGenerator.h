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

#ifndef _PATH_GENERATOR_H
#define _PATH_GENERATOR_H

#include "DetourNavMesh.h"
#include "DetourNavMeshQuery.h"
#include "MMapMgr.h"
#include "MapDefines.h"
#include "MoveSplineInitArgs.h"
#include "PathStretches.h"
#include "SearchBound.h"
#include "SharedDefines.h"
#include "StraightStep.h"
#include <G3D/Vector3.h>
#include <chrono>
#include <functional>
#include <optional>
#include <vector>

namespace Acore::WaterWay
{
enum class Word : std::uint8_t;
}

class Map;
class Player;
class Unit;
class WorldObject;

// The most nodes one corner search makes before it answers with its limit's word (CornerPath.h, Settings::maxNodes):
// the same bound for bots, creatures, pets and players, and every search it cuts is told with its unit and place
// (pathing PA.42 item 1, the user 2026-12-06; PathGenerator.cpp, TellCutSearch). A search of 405,536 nodes held a
// map thread for 1.17 s (PA146, Kharanos), so the bound keeps one search near a third of a second at worst.
inline constexpr std::size_t CORNER_PATH_MAX_NODES = 100000;
// Yards that every entry into water adds to the cost of a corner search's way (pathing PA.23, item 3)
inline constexpr double CORNER_PATH_WATER_ENTRY_YARDS = 40.0;
// How far from its polygon a corner search's start or end may lie (pathing PA107: today's bound)
inline constexpr float CORNER_PATH_PLACE_YARDS = 7.0f;

// The most yards between two points of a world path between its turns (PathGenerator::CornerSearch); callers count
// on that step (chase's ShortenPathUntilDist, the flee's slope check)
#define SMOOTH_PATH_STEP_SIZE   4.0f
#define VERTEX_SIZE       3
#define INVALID_POLYREF   0

enum PathType
{
    PATHFIND_BLANK             = 0x00,   // path not built yet
    PATHFIND_NORMAL            = 0x01,   // normal path
    PATHFIND_SHORTCUT          = 0x02,   // travel through obstacles, terrain, air, etc (old behavior)
    PATHFIND_INCOMPLETE        = 0x04,   // we have partial path to follow - getting closer to target
    PATHFIND_NOPATH            = 0x08,   // no valid path at all or error in generating one
    PATHFIND_NOT_USING_PATH    = 0x10,   // used when we are either flying/swiming or on map w/o mmaps
    PATHFIND_SHORT             = 0x20,   // path is longer or equal to its limited path length
    PATHFIND_FARFROMPOLY_START = 0x40,   // start position is far from the mmap poligon
    PATHFIND_FARFROMPOLY_END   = 0x80,   // end positions is far from the mmap poligon
    PATHFIND_FARFROMPOLY       = PATHFIND_FARFROMPOLY_START | PATHFIND_FARFROMPOLY_END, // start or end positions are far from the mmap poligon
    // a region search reached no point of its region: the way to the reachable floor point nearest its centre
    PATHFIND_SHORT_OF_REGION   = 0x100,
};

// A walk's goal as a region round a target (pathing PA.40; Acore::CornerPath::Region, which says which floor points
// belong to it). World positions (x, y, z); distances on the map, in yards.
struct PathRegion
{
    struct Occupant
    {
        G3D::Vector3 at;    // a unit that stands or is headed there, on the target's floor
        float apart = 0.0f; // no end nearer to it than this
    };

    G3D::Vector3 centre;  // the target's place; it need not lie on the floor
    float least = 0.0f;   // the annulus round the centre; least == greatest is a ring
    float greatest = 0.0f;
    float below = 0.0f;   // the band: the end's floor height within centre.z - below .. centre.z + above
    float above = 0.0f;
    std::vector<Occupant> occupants;
    float heightPrice = 0.0f;  // yards an end costs per yard of height off the centre: the target's floor (PA155)
    // The ends a caller lists (pathing PA.55; Region::points): points on their polygon's ground, e.g.
    // PathGenerator::FloorPoints's. Empty: every floor point of the region, so an empty list cannot say that no point
    // serves: the caller decides that case itself. A point with ref 0 (a unit's own place) takes the floor polygon
    // under it by CalculatePath's place rule, and is left out where there is none.
    struct Point
    {
        G3D::Vector3 at;
        dtPolyRef ref = 0;
        float price = 0.0f;  // yards this end costs more than its way (Region::Point::price); never below 0
    };
    std::vector<Point> points;

    // Makes the region hold the listed points, no wider than they need: least 0, greatest and the band from the centre.
    // A point farther from the centre on the map than Acore::PricedEnds::FARTHEST (525 yd: no search takes a wider
    // region) is taken off the list; how many were. The rest keep their order, and an answer's index counts in the list
    // as it is afterwards. No point left: do not ask, an empty list means every floor point.
    std::size_t FitPoints();
};

class PathGenerator
{
    public:
        explicit PathGenerator(WorldObject const* owner);
        ~PathGenerator();

        // Calculate the path from owner to given destination
        // return: true if new path was calculated, false otherwise (no change needed)
        bool CalculatePath(float destX, float destY, float destZ, bool forceDest = false);
        bool CalculatePath(float x, float y, float z, float destX, float destY, float destZ, bool forceDest);
        // The way from x, y, z to any floor point of a region (pathing PA.40): one Acore::CornerPath::FindRegion on the
        // map's whole mesh with its pieces and rims, as CalculatePath's corner search (CornerSearch, below; its hooks
        // and its told row, with CornerSearch::region set). The way's end lies on the ground: no caller snaps it. It
        // answers as CalculatePath does, and:
        // - a point of the region reached: PATHFIND_NORMAL, GetActualEndPosition the end;
        // - no point of it reachable: PATHFIND_NORMAL | PATHFIND_SHORT_OF_REGION, the way to the reachable floor point
        //   nearest the centre on the map, whatever its height: the caller decides (a crowd: ask again without the
        //   occupants; an end outside the band: the target is not reachable from here);
        // - a start in the region: its own place, PATHFIND_NORMAL, two points (with points listed: a start that is
        //   one of them);
        // - points listed: the way to the cheapest of those that lie in the region, its way and its price together,
        //   never to another point; CornerSearch::listedPoint says which;
        // - no forced end, no vessel's deck (aboard there is no world floor to search), no ray; a map without tables
        //   gives the line to the region's point nearest the start, as CalculatePath gives its line.
        bool CalculateRegionPath(float x, float y, float z, PathRegion const& region);
        [[nodiscard]] bool IsInvalidDestinationZ(Unit const* target) const;
        [[nodiscard]] bool IsWalkableClimb(float const* v1, float const* v2) const;
        [[nodiscard]] bool IsWalkableClimb(float x, float y, float z, float destX, float destY, float destZ) const;
        [[nodiscard]] static bool IsWalkableClimb(float x, float y, float z, float destX, float destY, float destZ, float sourceHeight);
        [[nodiscard]] bool IsWaterPath(Movement::PointsArray pathPoints) const;
        [[nodiscard]] bool IsSwimmableSegment(float const* v1, float const* v2, bool checkSwim = true) const;
        [[nodiscard]] bool IsSwimmableSegment(float x, float y, float z, float destX, float destY, float destZ, bool checkSwim = true) const;
        [[nodiscard]] static float GetRequiredHeightToClimb(float x, float y, float z, float destX, float destY, float destZ, float sourceHeight);

        // option setters - use optional

        // when set, it skips paths with too high slopes (doesn't work with StraightPath enabled)
        void SetSlopeCheck(bool checkSlope) { _slopeCheck = checkSlope; }
        void SetUseStraightPath(bool useStraightPath) { _useStraightPath = useStraightPath; }
        // The longest way the caller wants, in yards (flee, charge, a random walk): the corner search's cost bound
        // (CornerSearch, below), on the world's mesh and on a deck's.
        void SetPathLengthLimit(float distance) { _lengthLimit = distance; }
        // The dearest way the caller wants in the search's cost, the water's entry price kept (an approach's bound,
        // pathing PA115e); a length limit stands before it
        void SetPathCostLimit(float cost) { _costLimit = cost; }
        // The yards a bot may swim under water in one breath: to come up from a start under water, and to reach an end
        // under water after breathing (CornerSearch, below)
        struct SwimLimits
        {
            float fromStart = 0.0f;
            float toEnd = 0.0f;
        };
        // For one search. Until stated they are SwimLimitsHook's; the caller of a bot that is out of breath states its
        // own.
        void SetSwimLimits(float fromStart, float toEnd) { _swimLimits = {fromStart, toEnd}; }
        // What a bot's breath allows: the one rule of every search with an end under water, a chase's and a follow's
        // too, so that whoever judges a way and whoever orders it state the same. Called on the searching thread, set
        // once at startup; unset: Acore::PricedEnds::FARTHEST (525 yd)
        static SwimLimits (*SwimLimitsHook)(Player const& bot);
        // Who asks (SearchBound.h): a chase, a follow, a bot's fight approach and its line of sight take the search
        // bound and the range, and the told rows and the count rows name the caller. told, when given, is the
        // caller's mark that its target was told at the bound already (a chase's or a fight's: once per target).
        void SetCaller(Acore::CornerPath::Caller caller, bool* told = nullptr)
        {
            _caller = caller;
            _toldBound = told;
        }
        // A refusal at the range would be the caller's answer, not a fault (RangeRefusal): it is not told, and the
        // count rows hold it apart
        void SetRefusalIsAnswer(bool answer) { _refusalIsAnswer = answer; }
        void SetUseRaycast(bool useRaycast) { _useRaycast = useRaycast; }
        // Replace the active filter's exclude bitmask. Caller may pass
        // a single NavTerrain or an OR'd combination (NavTerrain values
        // implicitly convert through uint16).
        void SetExcludeFlags(uint16 flags) { _filter.setExcludeFlags(flags); }
        // The bots' rules of the start and the end (the steep start; no line and no liquid place off the floor) for an
        // owner that is no player: a check that asks as a bot does. It takes the jump links too, as a bot does
        // (CreateFilter); the rest of the filter stays the caller's, and a start in a liquid that hurts stays none.
        void SetBotRules()
        {
            _cornerBot = true;
            _filter.setIncludeFlags(static_cast<uint16>(_filter.getIncludeFlags() | NAV_JUMP));
        }
        // Ground the way goes round where another way leads (pathing-instances PI4): isWall is asked with a polygon's
        // centre (the mean of its vertices, in the world's coordinates at the mesh's height) and says whether that
        // polygon is a wall. Where that leaves no way, also because the start or the end lies in a wall, the search is
        // asked once more without any wall (never through a liquid that hurts: pathing-2 PB57c); the way
        // found so is an ordinary answer and CornerSearch::ignoredWalls is set (Acore::CornerPath::Walls). It holds
        // for CalculatePath and CalculateRegionPath on the world's mesh, not for the ray, a vessel's deck or the
        // questions about pieces (SamePiece), and until it is set again; an empty function takes it away. It is called
        // on the caller's thread many times per search, so it must be cheap and safe there. Unset, nothing of this
        // runs.
        void SetWalls(std::function<bool(float x, float y, float z)> isWall) { _walls = std::move(isWall); }
        // The Detour query this generator's world searches use instead of its map's own, which serves the map's thread
        // alone (Detour gives a query no thread promise): a caller that searches the same mesh on threads of its own
        // gives each thread its own query on that mesh (mod-playerbots' route check pairs threads=N, pathing PA.44).
        void SetNavMeshQuery(dtNavMeshQuery const* navMeshQuery)
        {
            _navMeshQuery = navMeshQuery;
            _queryGiven = true;
        }

        // The search on a vessel's mesh (MMapMgr::GetVesselNavMesh), the only one: vessel mode wraps it with the turn
        // from the world into the vessel's coordinates and back, a probe calls it with a query of its own. start,
        // end and points are passenger offsets. It is the corner search on the deck's mesh (pathing PA115d2), which
        // has no tables and needs none; what it answers where the world's search would look at the world or leave
        // the mesh is said at BuildVesselPath. lengthLimit is the longest way wanted in yards (SetPathLengthLimit),
        // 0 for none. No path leaves points empty. stretches, when given, gets the way's stretches (GetStretches). The
        // query is not thread safe: one per caller's thread.
        static PathType FindVesselPath(dtNavMesh const* navMesh, dtNavMeshQuery const* navMeshQuery, dtQueryFilterExt const& filter,
                                       G3D::Vector3 const& start, G3D::Vector3 const& end, Movement::PointsArray& points,
                                       float lengthLimit = 0.0f, bool useStraightPath = false, bool useRaycast = false,
                                       Acore::PathStretches::Stretches* stretches = nullptr);

        // Deck places on a vessel's mesh, in offsets, with the caller's query: the nearest deck point to an offset,
        // found by the search's two boxes (3 x 5 x 3 yd, then 3 x 50 x 3 yd); and a random deck point within a
        // radius of an offset and connected to it (Detour's findRandomPointAroundCircle from the offset's nearest
        // polygon; random returns numbers in [0, 1), rand_norm when none is given). Detour draws the point anywhere
        // in a polygon its flood enters inside the circle, so on a polygon larger than the circle it can lie beyond
        // the radius: such a point is pulled back along the straight line from the offset's deck point, to the
        // radius or to where that line leaves the deck (pathing PA115d2). False when no deck polygon is near the
        // offset.
        static bool FindVesselNearestPoint(dtNavMeshQuery const* navMeshQuery, dtQueryFilterExt const& filter, G3D::Vector3 const& offset, G3D::Vector3& point);
        static bool FindVesselRandomPoint(dtNavMeshQuery const* navMeshQuery, dtQueryFilterExt const& filter, G3D::Vector3 const& offset, float radius,
                                          G3D::Vector3& point, float (*random)() = nullptr);

        // Why a CalculatePath or CalculateRegionPath ran no corner search (PathCall::noSearch)
        enum class NoSearch : uint8
        {
            NONE,  // a corner search ran
            NO_TABLES,
            IGNORED,  // the unit is told to ignore the mesh
            NO_TILE,
            OVER_RANGE,  // a bounded caller's range (SearchBound.h)
            OFF_FLOOR,   // no place for the start or the end
            VESSEL,      // a vessel's deck's own search
            RAY,         // SetUseRaycast
            TRANSPORT,   // CalculateRegionPath aboard a transport
            COUNT
        };
        // What one CalculatePath or CalculateRegionPath cost. Its parts and its search's time
        // (CornerSearch::nanoseconds) sum to the whole, but for the hooks' own work; a call without a search has
        // no parts.
        struct PathCall
        {
            WorldObject const* source = nullptr;  // the unit asked for (valid during the hook's call)
            bool bot = false;
            Acore::CornerPath::Caller caller = Acore::CornerPath::Caller::Other;
            NoSearch noSearch = NoSearch::NONE;
            uint32 corners = 0;      // a found way's corner points (2: a straight line); 0: no way
            uint64 nanoseconds = 0;  // the whole call
            uint64 placesNs = 0;     // from the call's start to the search: filter, floor, places
            uint64 heightsNs = 0;    // from the search to the call's end: points, heights, slope
        };
        // Called, when set, after each CalculatePath and CalculateRegionPath, on the caller's thread. A module's
        // performance monitor sets it once at load, before the map threads run; unset, no clock is read.
        static void (*CalculatePathTimeHook)(PathCall const& call);

        // The corner search (pathing PA115a, PA115d1, PA.23). Every unit on a map whose mesh has its tables (a unit
        // of the corner search: creature, pet, player, bot) gets its world path from one Acore::CornerPath::FindPath
        // on the map's whole mesh: turns only at corners, water at CORNER_PATH_WATER_ENTRY_YARDS per entry, what the
        // unit's filter leaves out is a wall. The filter's floor, the kinds of polygon it lets pass, has its pieces
        // (MMAP::MeshTables::Floor), so two places that no way joins cost no search, whatever the filter. A vessel's
        // deck has its own corner search (FindVesselPath); SetUseRaycast asks Detour's ray, which searches no way. A
        // map without tables (path finding off) gives the straight line, as a map without a mesh. Detour's search is
        // gone (pathing PA115d3): no corridor, no smoothing, no node pool of its own. What CalculatePath answers:
        // - a way: PATHFIND_NORMAL, GetSearchStatus DT_SUCCESS. The points are the unit's place, the way's turns and
        //   its end, with a point every SMOOTH_PATH_STEP_SIZE between two of them (SetUseStraightPath: none between)
        //   at the mesh's height (Acore::NavHeights), then put on the ground by NormalizePath. Any length. With
        //   forceDest the asked point replaces the last one (PATHFIND_NORMAL | PATHFIND_NOT_USING_PATH, as before).
        // - a length limit (SetPathLengthLimit; pathing PA115d2) is the search's cost bound: the caller wants a way
        //   of so many yards at most, so the search looks no further than that (Acore::CornerPath, rule 10) and
        //   prices water at nothing, the bound being the way's length on the map. A way within it is answered as
        //   any way. When none is: PATHFIND_NOPATH | PATHFIND_SHORT, GetSearchStatus DT_BUFFER_TOO_SMALL, and the two
        //   points nobody may walk (before: a way of more points than the limit was a straight line and
        //   PATHFIND_SHORT, which flee walked). The search's cost is then what lies within the limit, wherever the
        //   end's floor leads: a random walk's point under a city's floor cost a search of the whole piece.
        // - the slope check (SetSlopeCheck: a feared player's flee) reads the way's points once they are on the ground
        //   (before: the smoothing read the mesh's heights, which may err by its tolerance at both ends of a step).
        //   The way ends before its first step that is neither swum nor climbed (IsWalkableClimb); a first step too
        //   steep is PATHFIND_NOPATH, GetSearchStatus DT_SLOPE_TOO_STEEP.
        // - no way: PATHFIND_NOPATH and the two points of a shortcut, as a caller that reads points expects them;
        //   nobody may walk them. Why: no polygon of the floor within CORNER_PATH_PLACE_YARDS of the start (nor, for
        //   a bot, the steep polygon under it, pathing PA107, or the liquid that hurts, below) adds
        //   PATHFIND_FARFROMPOLY_START, none at the end PATHFIND_FARFROMPOLY_END, and no search runs; the search's "no
        //   way joins the two" is GetSearchStatus DT_PARTIAL_RESULT, its node limit DT_OUT_OF_NODES ("nothing is
        //   known"), bad input DT_INVALID_PARAM.
        //   An end outside every tile of the map's mesh has no floor either: its FARFROMPOLY bit, no search (pathing
        //   PA115b; before, a straight line). There is no partial way, for no unit.
        // - the line instead of "no way" (pathing PA115d1): PATHFIND_NORMAL | PATHFIND_NOT_USING_PATH, two points, with
        //   the FARFROMPOLY bits. A unit that is no bot gets it where the floor does not bind it: it can fly; or an
        //   end has no place and it swims with both ends in liquid, or falls to a lower end; or the caller states the
        //   place with forceDest (a script's point, a waypoint, an escort's path, home), and then the line ends at
        //   the stated point itself. What picks its own point (chase, follow, flee, confused, random) gets "no way"
        //   and orders nothing. A bot never gets the line: the module owns its swimming and flying (pathing PA115b).
        // - a bot in a liquid that hurts (lava), with no floor within the bound that is joined to the end's (pathing-2
        //   PB57c): the way leads over the liquid to the nearest shore from which the end can be reached, wherever the
        //   end lies, and from there on as any way; it never leads back in. A region's too: one round the bot itself is
        //   the way out alone. A limit or a bound of the caller's counts from the shore.
        // - a headless player with an end under water (Map::IsUnderWater: the head, in water or ocean) gets one list of
        //   points through the map's water boxes and over the floor (Acore::WaterWay, water-movement WM7b): the dive
        //   comes up, or goes down, where swim and walk together are cheapest; between two ends under water it stays
        //   there when the swim limits allow, else it leads over the surface. PATHFIND_NORMAL; the start and an end
        //   under water keep their own height, a forced end stays the dive's. CornerSearch::water tells the word.
        //   Refused with PATHFIND_NOPATH: Blocked (nothing joins the two) and Deep (they may be joined, but no way was
        //   found within the swim limits: near them that is no proof), DT_PARTIAL_RESULT; TooLong (a length, cost or
        //   search bound, which counts a yard swum as SWIM_PRICE) and Cut (the node limit) as any search's. NoWater:
        //   an end is in water without boxes, and the answer is what it is without this rule. A refusal can cost
        //   milliseconds and does not change from one moment to the next: do not ask it again each tick.
        //   A bot's way from its own place is answered the same way when one of its ends is afloat on a piece of
        //   surface that no floor joins to the other: over that surface, one dive, and over the floor (WM17a).
        //   Another way with neither end under water costs the look whether they are, and nothing else; also one that
        //   could only lead through a flooded tunnel. A start in a liquid that hurts, on the top of a floor that
        //   moved, over the search bound's range, the ray and the regions are answered as if there were no water boxes.
        // - the pieces of a way that are not walked on floor are named by GetStretches: the way out of such a liquid,
        //   each off-mesh connection, on a vessel's deck too, and each dive. A way on floor alone names none.
        // - water deeper than the bound: for a unit that is no bot, an end in liquid without a place stands on the
        //   liquid polygon of its floor under it. The way then leads along the bed to under the point, and from the
        //   water the line above goes on (before: the partial way to that polygon).
        // One search per CalculatePath (with SetWalls up to two), on the caller's thread, with no lock: the mesh and
        // its tables never change.
        struct CornerSearch
        {
            WorldObject const* source = nullptr;  // the unit asked for (valid during the hook's call)
            bool bot = false;                     // the unit is a bot (a headless player)
            uint8 status = 0;                     // Acore::CornerPath::Status as a number; 0: no search ran
            uint32 waterEntries = 0;
            uint64 nodes = 0;         // search nodes made
            uint32 microseconds = 0;  // the search alone; 0 while CornerSearchHook and CalculatePathTimeHook are unset
            uint64 nanoseconds = 0;   // the same time, unrounded
            float mapYards = 0.0f;    // the way's length on the map
            float cost = 0.0f;        // mapYards and the water entries' price
            bool region = false;      // CalculateRegionPath's search (Acore::CornerPath::FindRegion)
            float endFloor = 0.0f;    // a found way's end: the mesh's height there (the floor the search chose), before
                                      // the ground lookup puts the end on the ground (pathing PA155)
            Acore::CornerPath::Caller caller = Acore::CornerPath::Caller::Other;  // SetCaller's
            bool refused = false;  // over the bound's range: no search ran (status 0), the answer is no way (PA158)
            bool answer = false;   // refused: the caller ends its chase on it (SetRefusalIsAnswer)
            bool ignoredWalls = false;  // SetWalls left no way: this one may cross the walls (nodes: of all asks)
            // a region with listed points: the one the way ends on, as an index into PathRegion::points; its price is
            // in cost. None: no listed point was reached
            std::optional<std::size_t> listedPoint;
            // What the search through the water said (WaterWay.h); 0, NoDive: no end asked for a dive. A found or
            // refused one is the whole answer: nodes, mapYards (the yards swum too) and cost are of all its searches
            Acore::WaterWay::Word water{};
            float swimYards = 0.0f;  // under water, of mapYards
        };
        // A unit of the corner search: its world paths are corner searches. And whether the last CalculatePath's
        // answer is the world's: a vessel's deck answers by its own search, and a caller treats that answer as it
        // always did (before any CalculatePath: as IsCornerUnit).
        [[nodiscard]] bool IsCornerUnit() const { return _cornerTables != nullptr; }
        [[nodiscard]] bool IsCornerSearch() const { return _cornerTables != nullptr && !_vesselAnswer; }
        // What the last CalculatePath's corner search answered; status 0 when it ran none
        [[nodiscard]] CornerSearch const& GetCornerSearch() const { return _cornerSearch; }
        // Called, when set, after each corner search on the caller's thread (a module's performance monitor sets it
        // once at load, before the map threads run). Unset, no clock is read.
        static void (*CornerSearchHook)(CornerSearch const& search);

        // Whether the floor leads from the first of two points on the unit's map to the second, by the search's own
        // places (the polygon within CORNER_PATH_PLACE_YARDS, the unit's filter) and the map's pieces table: SAME, a
        // chain of links leads there; APART, no way does. Neither tells of the way back, which a drop has not. UNKNOWN
        // for a unit that is not of the corner search, a point without a place on the floor (also one on a steep
        // polygon) or a filter the table was not built for. Only on the unit's map thread: the places are found with
        // the map's query, which is not shared across threads.
        enum class Piece : uint8
        {
            UNKNOWN,
            SAME,
            APART
        };
        [[nodiscard]] static Piece SamePiece(WorldObject const* unit, G3D::Vector3 const& first,
                                             G3D::Vector3 const& second);

        // The straight line from a unit's place (awareness-2 AS.18, AS5a; StraightStep.h): how far a walk from `from`
        // toward the game angle `angle` stays on the floor of the unit's own filter (the one its path search walks),
        // for at most `yards` on the map, and where it ends, at the mesh's height. No search; walls, cliffs, polygons
        // the filter refuses and the mesh's border end it. FLOOR: yards and end tell how far; NO_FLOOR: the unit
        // stands on no polygon of its floor within Acore::Straight::PLACE_YARDS (also aboard a vessel or a lift);
        // UNKNOWN: a map without the corner search's mesh, or a line over more polygons than one call lists. Moving
        // floors as the ray's (IslandOf). Only on the unit's map thread: it uses the map's query.
        struct StraightLine
        {
            Acore::Straight::Ground ground = Acore::Straight::Ground::UNKNOWN;
            float yards = 0.0f;
            G3D::Vector3 end;  // FLOOR: where the line ends; else `from`
        };
        [[nodiscard]] static StraightLine StraightStep(WorldObject const* unit, G3D::Vector3 const& from, float angle,
                                                       float yards);

        // The polygon of the filter's floor at a world point by CalculatePath's place rule (CornerPlace), or
        // INVALID_POLYREF. Of the mesh alone: a moving floor's polygon lies where the floor rests. On the query's thread.
        [[nodiscard]] static dtPolyRef FloorPolygon(dtNavMeshQuery const& query, dtQueryFilter const& filter,
                                                    G3D::Vector3 const& at);
        // Of these kinds of floor those a search from the point walks: less the map's moving floors that are away from
        // their rest. Nothing for a point on a top that moved: its polygons lie where it rests. On the map's thread.
        [[nodiscard]] static std::optional<uint16> KindsAround(Map const& map, dtNavMeshQuery const& query,
                                                               uint16 kinds, G3D::Vector3 const& at);
        // A bot, or a walking creature that a bot owns or charms: the units that jump links and arcs are for
        [[nodiscard]] static bool IsBotOrItsCreature(Unit const* unit);
        // The kinds of floor the unit walks
        [[nodiscard]] dtQueryFilter const& GetFilter() const { return _filter; }

        // The ends a bot's walk from one point reaches first (pathing PA115b; PA.23 item 4: a route's end node is
        // picked by walked distance): one Acore::CornerPath::FindNearestEnds outward from `from` over the bots' floor
        // (MMAP::CORNER_FLOOR_*) of the map's whole mesh, to at most `most` of `ends`, the nearest first by the
        // search's cost: the nearest at any cost, the others only within `reachYards` of `from`. The places are
        // CalculatePath's (a polygon of the floor within CORNER_PATH_PLACE_YARDS; with steepStart also the steep
        // polygon under `from`); an end without one is left out.
        // backwards: the walks from the ends to `from` instead (a route's goal end): from which ends it is reached
        // first, each one-way link and each entry into water read as that walk meets it (CornerPath.h, rule 12).
        // `from` is then the place the walks end at and must be floor: steepStart is not asked.
        // known false: nothing is known (no map, no tables, no place for `from`, the node limit before any end).
        // known true without ends: none of them can be walked to. It asks no unit and finds the places with a query
        // of its own, so any thread may call it while the map lives (the mesh and its tables never change); neither
        // hook is called.
        struct WalkEnd
        {
            uint32 index = 0;       // into the caller's ends
            float mapYards = 0.0f;  // walked on the map
            float cost = 0.0f;      // mapYards and the water entries' price
        };
        struct WalkEnds
        {
            bool known = false;
            std::vector<WalkEnd> ends;
            uint64 nodes = 0;  // search nodes made
        };
        [[nodiscard]] static WalkEnds NearestByWalk(Map const* map, G3D::Vector3 const& from,
                                                    std::vector<G3D::Vector3> const& ends, std::size_t most,
                                                    float reachYards, bool steepStart, bool backwards = false);

        // A bot's region search from `from` (CalculateRegionPath's, pathing PA.40) with no unit: the bots' floor
        // (MMAP::CORNER_FLOOR_*), the places by CalculatePath's rule (with steepStart also the steep polygon under
        // `from`), the map's pieces and rims, a query of its own. For an offline check: any thread while the map
        // lives; neither hook is called. known false: no map, no tables, no place for `from`, or the search answered
        // neither a region point nor the nearest one (no way joins them, the node limit). end: the way's end on the
        // mesh's ground; shortOf: the region's nearest reachable point (PATHFIND_SHORT_OF_REGION).
        // backwards: from which point of the region `from` is reached at the lowest cost (CornerPath.h, rule 12), each
        // one-way link and each entry into water read as that walk meets it. `from` is then the place the walk ends at
        // and must be floor: steepStart is not asked. end is where the walk begins, and there are no points to walk:
        // the way itself is a search forwards from there. shortOf then says that no point of the region leads here.
        struct RegionWay
        {
            bool known = false;
            bool shortOf = false;
            G3D::Vector3 end;
            // points listed: the one that is the end, as an index into PathRegion::points; none with shortOf
            std::optional<std::size_t> listedPoint;
            float mapYards = 0.0f;
            float cost = 0.0f;  // mapYards, the water entries' price and what the end itself costs
            uint64 nodes = 0;
        };
        [[nodiscard]] static RegionWay FindRegionWay(Map const* map, G3D::Vector3 const& from, PathRegion const& region,
                                                     bool steepStart, bool backwards = false);
        // The region's floor as points `step` yards apart for PathRegion::points (pathing PA.55, Acore::FloorGrid):
        // the bots' floor (MMAP::CORNER_FLOOR_*) in the region's annulus and band, one point per cell and storey, on
        // its polygon's ground. offsetX, offsetY: the lattice's shift from the centre in world x and y, each in
        // [0, step); the same offset gives the same points. Built per call, nothing kept, a query of its own; on the
        // map's thread (the moving floors are read from its battleground). Empty without a map or a mesh, or for a bad
        // grid (FloorGrid::Points). Moving floors (IslandOf, the centre as the start): a centre on a top that moved
        // takes that top's points at its live height (the mesh's resting height plus the top's rise, which a region
        // search lowers again); a centre elsewhere leaves the tops that moved out.
        [[nodiscard]] static std::vector<PathRegion::Point> FloorPoints(Map const* map, PathRegion const& region,
                                                                       float step, float offsetX, float offsetY);

        // result getters
        [[nodiscard]] G3D::Vector3 const& GetStartPosition() const { return _startPosition; }
        [[nodiscard]] G3D::Vector3 const& GetEndPosition() const { return _endPosition; }
        [[nodiscard]] G3D::Vector3 const& GetActualEndPosition() const { return _actualEndPosition; }

        [[nodiscard]] Movement::PointsArray const& GetPath() const { return _pathPoints; }
        // The pieces of GetPath that are not walked on floor, in order and not overlapping; none for nearly every way.
        // What changes the points here keeps the list right (Acore::PathStretches): a stretch whose end is cut off or
        // moved (ShortenPathUntilDist, the slope check, a forced end) is gone, but a dive cut short ends at the cut.
        [[nodiscard]] Acore::PathStretches::Stretches const& GetStretches() const { return _stretches; }

        [[nodiscard]] PathType GetPathType() const { return _type; }
        // The status of the last CalculatePath's corner search in Detour's words (CornerSearch, above), 0 when it ran
        // none: DT_PARTIAL_RESULT no way joins the two, DT_OUT_OF_NODES the node limit, DT_BUFFER_TOO_SMALL no way
        // within the length limit, DT_SLOPE_TOO_STEEP the slope check, DT_INVALID_PARAM bad input.
        [[nodiscard]] dtStatus GetSearchStatus() const { return _searchStatus; }

        // shortens the path until the destination is the specified distance from the target point
        void ShortenPathUntilDist(G3D::Vector3 const& point, float dist);

        [[nodiscard]] float getPathLength() const
        {
            float len = 0.0f;
            float dx, dy, dz;
            uint32 size = _pathPoints.size();
            if (size)
            {
                dx = _pathPoints[0].x - _startPosition.x;
                dy = _pathPoints[0].y - _startPosition.y;
                dz = _pathPoints[0].z - _startPosition.z;
                len += std::sqrt( dx * dx + dy * dy + dz * dz );
            }
            else
            {
                return len;
            }

            for (uint32 i = 1; i < size; ++i)
            {
                dx = _pathPoints[i].x - _pathPoints[i - 1].x;
                dy = _pathPoints[i].y - _pathPoints[i - 1].y;
                dz = _pathPoints[i].z - _pathPoints[i - 1].z;
                len += std::sqrt( dx * dx + dy * dy + dz * dz );
            }
            return len;
        }

        void Clear()
        {
            _pathPoints.clear();
            _stretches.clear();
        }

    private:
        // a search on a vessel's mesh: no owner, hence no world to look at (FindVesselPath)
        PathGenerator(dtNavMesh const* navMesh, dtNavMeshQuery const* navMeshQuery, dtQueryFilterExt const& filter);
        [[nodiscard]] bool IsVesselSearch() const { return !_source; }

        Movement::PointsArray _pathPoints;  // our actual (x,y,z) path to the target
        Acore::PathStretches::Stretches _stretches;  // the pieces of it that are not walked on floor
        PathType _type;                     // tells what kind of path this is

        bool _useStraightPath;  // type of path will be generated (do not use it for movement paths)
        bool _forceDestination; // when set, we will always arrive at given point
        bool _slopeCheck;       // when set, it skips paths with too high slopes (doesn't work with _useStraightPath)
        bool _useRaycast;       // use raycast if true for a straight line path

        G3D::Vector3 _startPosition;        // {x, y, z} of current location
        G3D::Vector3 _endPosition;          // {x, y, z} of the destination
        G3D::Vector3 _actualEndPosition;    // {x, y, z} of the closest possible point to given destination

        WorldObject const* const _source;       // the object that is moving; none in a vessel search
        dtNavMesh const* _navMesh;              // the nav mesh
        dtNavMeshQuery const* _navMeshQuery;    // the nav mesh query used to find the path
        // map-chunks MC32: the query was given (SetNavMeshQuery, the mesh constructor), not taken from the map; a
        // query taken from the map is taken again at each calculation
        bool _queryGiven = false;
        dtStatus _searchStatus = 0;             // the last world search's status (GetSearchStatus)
        MMAP::MeshTables const* _cornerTables = nullptr;  // set for a unit of the corner search (IsCornerUnit)
        bool _cornerBot = false;                          // the unit is a bot: the steep start, never the line
        bool _vesselAnswer = false;                       // the last CalculatePath was a vessel's deck's
        CornerSearch _cornerSearch;                       // the last CalculatePath's (GetCornerSearch)
        // the running call's cost, and its clocks: these are read only while CalculatePathTimeHook is set
        PathCall _call;
        std::chrono::steady_clock::time_point _callBegan;
        std::chrono::steady_clock::time_point _heightsBegan;  // unset: no search
        float _lengthLimit = 0.0f;                        // SetPathLengthLimit's yards; 0: none
        float _costLimit = 0.0f;                          // SetPathCostLimit's cost; 0: none
        Acore::CornerPath::Caller _caller = Acore::CornerPath::Caller::Other;  // SetCaller's
        bool* _toldBound = nullptr;  // SetCaller's told mark; none: told every time (within the minute's budget)
        bool _refusalIsAnswer = false;  // SetRefusalIsAnswer's
        std::optional<SwimLimits> _swimLimits;  // SetSwimLimits'; none: SwimLimitsHook's
        float _ruleBound = 0.0f;     // the search bound's cost for this CalculatePath (SearchBound.h); 0: none

        dtQueryFilterExt _filter;  // use single filter for all movements, update it when needed
        std::function<bool(float x, float y, float z)> _walls;  // SetWalls'; empty: none

        void SetStartPosition(G3D::Vector3 const& point) { _startPosition = point; }
        void SetEndPosition(G3D::Vector3 const& point) { _actualEndPosition = point; _endPosition = point; }
        void SetActualEndPosition(G3D::Vector3 const& point) { _actualEndPosition = point; }
        void NormalizePath();

        [[nodiscard]] bool InRange(G3D::Vector3 const& p1, G3D::Vector3 const& p2, float r, float h) const;

        dtPolyRef GetPolyByLocation(float const* point, dtQueryFilter const& filter, float* distance) const;
        [[nodiscard]] bool HaveTile(G3D::Vector3 const& p) const;

        void AnswerNoCornerWay(bool haveStart, bool haveEnd, bool line);
        [[nodiscard]] bool KeepsLineOffFloor(G3D::Vector3 const& startPos, G3D::Vector3 const& endPos) const;
        [[nodiscard]] bool InLiquid(G3D::Vector3 const& point) const;

        bool CalculateVesselPath(G3D::Vector3 const& start, G3D::Vector3 const& dest);
        PathType BuildVesselPath(G3D::Vector3 const& start, G3D::Vector3 const& end, Movement::PointsArray& points);

        // Detour's ray (SetUseRaycast) as this path
        void BuildRayPath(G3D::Vector3 const& startPos, G3D::Vector3 const& endPos);
        void BuildShortcut();
        // The corner search's answer as this path (IsCornerSearch; what it gives is said at CornerSearch)
        // region: CalculateRegionPath's goal, endPos then its centre
        void BuildCornerPath(G3D::Vector3 const& startPos, G3D::Vector3 const& endPos,
                             PathRegion const* region = nullptr);
        // The way of a headless player with an end under water. False: not a question for it, nothing is changed but
        // CornerSearch::water, and the search over the floor answers
        // startAfloat, endAfloat: no end is under water, that one is on a piece of surface no floor joins to the other
        bool BuildWaterPath(G3D::Vector3 const& startPos, G3D::Vector3 const& endPos, bool startAfloat = false,
                            bool endAfloat = false);
        // The rest of a found way: its first onMesh points put on the ground, the slope check, the end and the type.
        // lift: how far they lie over the mesh, rise of it the moving floor's. keepsStart, keepsEnd: that end is under
        // water and stays at its height
        void FinishCornerPath(std::size_t onMesh, float lift, float rise, bool shortOf, bool keepsStart, bool keepsEnd);
        // A search the bound ended (SearchBound.h): told once per target of a caller it tells (TellsAtBound), within
        // the minute's budget. what: "refused at range" or "ended at cost bound"; bound: that range or cost in yards
        void TellBoundHit(char const* what, float bound, G3D::Vector3 const& startPos, G3D::Vector3 const& endPos);
        // The polygon of the filter's floor at a point by the search's two boxes (3 x 5 x 3 yd, then 3 x 50 x 3 yd)
        // and the point on it; false when none lies within CORNER_PATH_PLACE_YARDS
        bool CornerPlace(float const* point, dtQueryFilter const& filter, dtPolyRef& ref, float* onPoly) const;

        [[nodiscard]] NavTerrain GetNavTerrain(float x, float y, float z) const;
        void CreateFilter();
        void UpdateFilter();

        void AddFarFromPolyFlags(bool startFarFromPoly, bool endFarFromPoly);
};

#endif
