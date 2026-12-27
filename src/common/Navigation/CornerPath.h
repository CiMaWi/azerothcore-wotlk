/*
 * Copyright (C) 2016+     AzerothCore <www.azerothcore.org>, released under GNU GPL v2 license, you may redistribute it
 * and/or modify it under version 2 of the License, or (at your option), any later version.
 */

#ifndef _ACORE_CORNER_PATH_H
#define _ACORE_CORNER_PATH_H

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <span>
#include <vector>

#include "DetourNavMesh.h"
#include "DetourNavMeshQuery.h"

// A walk search over a Detour mesh that turns only at corners: the shortest way on the map from a point to a goal, or
// outward from a point to the nearest of several ends. This header is the search's contract. The rules below are held
// by the search and by the reference answer of its selftest alike (tests/corner-path-selftest.cpp), and each has a
// case there.
//
// The pair includes Detour and the standard library only. Any thread may call it for a mesh that nobody changes during
// the call. Between calls it keeps only each thread's working memory, up to about 50 MB, freed after a search of more
// than 120,000 nodes: no answer depends on it (Counters::bytes tells of it). What a caller may build once per mesh and
// hand to every call (Pieces, Rims) is only read by a call, so any number of threads may share one.
//
// This header is in the game's precompiled headers: a change here builds about 2,250 files again.
//
// Axes and lengths. Positions are Detour's: (x, y, z) = world (y, height, x). "On the map" means Detour (x, z). Every
// length here is measured on the map, in yards; heights never count. Lengths are doubles: world coordinates reach
// thousands of yards as floats, so the search does its arithmetic in a type or a frame that keeps 0.01 yd.
//
// The rules
//
//  1. Floor. A polygon is floor when the filter passes it (dtQueryFilter::passFilter; getCost is never called). Every
//     other polygon is a wall, like a missing one. A polygon without area is floor like any other: a way runs along
//     its line. One exception, for the start only: a polygon that Settings::startFilter passes may be named for the
//     start (steep ground under a unit). The way leaves it into floor and is never in it again: for every other
//     purpose it is a wall. An end is always floor.
//
//  2. A way is a row of floor polygons P0 .. Pn and a line of straight pieces drawn through them in that order. P0 is
//     the polygon named for the start, Pn the one named for the end. Pi+1 follows Pi only through a link of Pi that
//     names Pi+1: links, not dtPoly::neis, and never positions (floors lying over each other share places on the map
//     and nothing else; a link may lead one way only). The line passes from Pi to Pi+1 in a point of that link's
//     doorway (rule 3) and stays inside or on the border of the polygon it is in. A polygon may stand in the row more
//     than once, and with a single point of the line.
//
//  3. Doorways. The doorway of a link inside a tile is the whole edge, both vertices included. The doorway of a link
//     across a tile border is the part of this polygon's edge where the two polygons really meet on the map: the
//     edge, cut to the stretch of the border line that the other polygon covers with its edges facing this side
//     (neis == DT_EXT_LINK | the opposite side, on this edge's line within 0.01 yd, as Detour matches them). Both of
//     its ends are included. Such a doorway ends at a vertex of one of the two tiles, often one that only one of
//     them has and that lies inside the other's edge. dtLink::bmin and bmax are not used: they are cut to a byte (up
//     to 1/255 of the edge off) and differ between the two directions. Where both tiles have a vertex at the
//     doorway's end and hold it at two places (Detour links edges that lie up to 0.01 yd apart), these are two
//     vertices: a way that turns there behind the doorway turns at the vertex of the tile it has stepped into, and
//     its cost is the lowest within the distance between the two.
//
//  4. Passing a vertex. By rule 2 a way passes a vertex from one polygon into another only along a row of polygons
//     round that vertex, each linked to the next by an edge that ends there. Two polygons that touch in a vertex
//     only, with a wall or a filtered polygon on either side, are not joined there.
//
//  5. Off-mesh connections are walked. A connection is a polygon of the row with two vertices and must pass the
//     filter. The way steps onto it at one vertex, from the polygon that the connection's link at that vertex names,
//     hops to the other vertex and leaves into the polygon that the link there names. It may step on at vertex 0
//     always, at vertex 1 only when the connection is DT_OFFMESH_CON_BIDIR. The hop costs the distance on the map
//     between the two vertices as the tile holds them: nothing where one lies straight over the other, and they
//     are two vertices all the same. A connection whose end has no link is not walked.
//
//  6. Water. A polygon is water when (flags & Settings::waterFlags) != 0, whatever its depth. Each step of the row
//     from a polygon that is not water to one that is, is an entry and costs Settings::waterEntryPenalty yards. Water
//     to water and water to dry cost nothing. From this follows:
//     - a way that starts in water has not entered it; a goal in water is paid for;
//     - a start or an end on an edge or on a vertex is wet or dry as the polygon the caller names for it;
//     - a way along a shore edge is dry (it runs in the dry polygon), so the way round a pond costs no entry;
//     - a way through a shore vertex pays where its row round the vertex (rule 4) steps from dry to water: passing a
//       pond's corner on the dry side is free, and so is a straight line through it from dry to dry.
//     What an entry costs is Settings::waterRule's choice (WaterCost says each rule in a line). Under FLAT, the
//     default, every entry costs the penalty. The others are there to be tried on marsh walks, one at a time:
//     - AT_MOST: the first Settings::waterEntriesCounted entries of a way cost the penalty, every later one nothing.
//     - HALVING: each entry costs half the one before (the penalty, a half, a quarter ...), and from the 17th on
//       nothing (HALVING_ENTRIES; of 40 yd the 17th would be 0.0006 yd).
//     - GOAL_FREE: a way whose end lies in water (the polygon named for the end) has one entry free; a way to a dry
//       end pays every entry. So every way from dry floor to an end in water costs one penalty less, and none of
//       them gains on another: the rule changes the way only from a start in water, where leaving the water and
//       coming back in once costs no more than staying in. FindNearest holds the rule for each end by its own
//       polygon, and answers the end that is cheapest at its own price.
//     Under these three the price of an entry hangs on the entries before it, so the cheaper of two ways to a place
//     is no longer the better start for every way on. The search keeps such ways apart by the entries they have
//     made (CornerPath.cpp, "Entries that do not cost the same"); the flat rule's search is what it was.
//
//  7. Cost. cost = mapLength + what the way's entries cost by rule 6 (WaterCost; under the flat rule
//     waterEntryPenalty * entries). That is the one cost: no area cost, no slope and no height term. The search
//     answers a way of the lowest cost; of several ways (or ends) whose costs are equal, any. "Length" in the
//     selftest's invariant is this cost; mapLength is the yards walked, hops included.
//
//  8. The answer's points are the start, the turns and the end. A way of the lowest cost turns only at vertices: the
//     corners of a wall (a filtered polygon is a wall) and of a shore. The answer lists a vertex only where the way
//     changes direction there. It never lists a point inside an edge (where the line crosses an edge or a shore) and
//     never a point where the way goes straight on: none of its corners lies on the straight line between its
//     neighbours (within 0.001 yd). Both ends of a connection it walks are always listed. Start and end are listed
//     also when they are the same place. One point of an answer may lie inside an edge: where a tile's border edge
//     is linked to two floors that lie over each other (a fold), a way from one of them to the other touches that
//     edge and goes back, in a point both doorways hold. The answer lists it as PointKind::FOLD.
//
//  9. No connection. Status::NO_CONNECTION means that no way (rule 2) exists. It is answered from the pieces, before
//     any search, when the caller hands them in and they hold the end apart from the start (Pieces::Apart, by the
//     direction the links lead); else after the search has run dry.
//     For a start that is no floor (rule 1) the floor polygons its links name stand for it in the pieces.
//     There is no limit that answers "no connection": a search that gives up answers Status::LIMIT.
//
// 10. A cost bound. With Settings::maxCost above 0 the search answers only a way that costs no more. It stops once
//     the cheapest place it could go on from costs more than the bound together with its estimate, and that estimate
//     never exceeds what the rest of a way costs. So Status::TOO_LONG is exact: no way of that cost or less exists,
//     and a dearer one may. It is the bound of a caller that wants no longer way (a way of at most so many yards):
//     such a search costs what lies within the bound, not the whole piece of floor its two places lie on. Places the
//     pieces hold apart are NO_CONNECTION as without a bound.
//
// 11. Out of a lake that hurts. A start that is no floor may lie in a liquid that Settings::lakeFilter passes and the
//     filter does not (lava under a bot). Its way has two parts. The first is FindShore's: the shortest way over the
//     liquid's polygons to a floor polygon, wherever the goal lies; no water is priced on it. With pieces, floor that
//     they hold apart from the goal (from every end of a region) is no shore but a wall: a rock in the middle of the
//     lake would hold the bot for good. The second is the ordinary answer from that place on the shore, so the way
//     never goes back in, however short that would be. A region that no shore is joined to is answered SHORT from the
//     nearest shore of all; a goal that none is joined to is NO_CONNECTION. The answer
//     lists the shore's place (PointKind::SHORE) also where the way goes straight on, unless the way ends there. Its
//     lengths, its cost and its counters are the sums of both; a cost bound and maxNodes hold for each part by itself,
//     the bound for the second alone: leaving the liquid is not the walk that a caller bounds. A goal is always floor
//     (rule 1), and a start on floor never gets a way through the liquid. FindPath and FindRegion know the rule; for
//     the other questions such a start is no place.
//
// 12. Backwards. With Settings::backwards the questions to several ends (FindNearest, FindNearestEnds, FindRegion)
//     answer the ways that lead to the start: from which of the ends it is reached at the lowest cost, and at what
//     cost. The start is where such a way ends, and the end is where it begins. Every rule above holds in the direction
//     of the walk, from the end to the start: a connection is walked the way it leads, an entry is a step from dry
//     into water, and under GOAL_FREE the start's polygon says whether an entry is free. So each end's cost is the one
//     FindPath answers from it to the start (and what the end itself adds, Answer::endPrice). A region's SHORT is the
//     floor point nearest the centre that leads to the start.
//     - The pieces are required: a floor polygon has no link to a connection that only arrives on it, and the pieces
//       list those (Pieces::Arriving). Without pieces of the filter's flags the answer is BAD_INPUT, never one that
//       leaves such ways out. A connection of a tile loaded since they were built is not known.
//     - The start and the ends are floor. A way may begin on a place that Settings::startFilter or lakeFilter passes
//       (rules 1 and 11), but no such end is looked for here: it is no good place, and neither is such a start.
//     - The answer is written as it was searched, from the start to the end, against the walk: its points, its row and
//       the order of its entries. A CONNECTION_START is where the walk steps off. An entry is told as it is walked:
//       WaterEntry::from is the dry polygon.
//     - FindPath and FindShore with it are BAD_INPUT: a way between two places is asked the way it is walked.
//
// What the rules lean on: two things about the mesh, which Detour's own searches need as well.
//
// Every polygon is convex on the map. The search takes the straight line between two points of a polygon's border for
// a line inside it. In a polygon with a dent (a vertex that lies inside the line between its two neighbours) such a
// line may cross the dent, and with it an edge that is a wall: there a piece of the answer may leave its row, so the
// answer is not always a way (rule 2), and not always the shortest one.
//
// Across every link the two polygons lie on opposite sides of their shared edge on the map (rule 8 needs it). That
// holds when all polygons wind the same way (dtTriArea2D > 0), as Recast builds them. Where one winds the other way
// (a riser that leans back over the floor it rises from), the search takes it as it lies on the map: a straight piece
// crosses it against the order of its row and comes out nearer to where it started than it went in. That piece is no
// way by rule 2, and the answer then costs less than a way does: by about twice the polygon's width on the map where
// the piece crosses it, by more where it runs along it. The answer may also be longer than the answer to the same
// question asked backwards.
//
// The search's work stays bounded on a mesh that breaks either of the two: whatever lies over what on the map, every
// place to turn is searched once, and a doorway is passed again only where that reaches a point of it cheaper than
// before (CornerPath.cpp: the open list's order, and the windows of a doorway).
//
// The game's tiles break each of the two in about one floor polygon of 100,000. Those are faults of the mesh and are
// repaired there; the search does not look for them.
//
// Two floors that share an edge are linked both ways, as Detour links them; only a connection leads one way. The search
// takes floor all round a vertex for open ground, so round an edge that is linked one way only it may miss a way. The
// pieces lean on none of this: they take each link the way it leads.
//
// Two doorways on one edge of a polygon may share more than a point. Detour makes that at a tile border: it links an
// edge to every polygon of the next tile that is near it in height at either end, so an edge may get a floor at its
// foot and another at its head, one lying over the other (some hundred edges on each map of the game). The shortest
// way from one of those floors to the other touches the edge in a point that is no vertex: rule 8's FOLD point.
//
// The border between two tiles is one line of the mesh's grid (dtNavMeshParams: orig, tileWidth, tileHeight, and
// the tiles' x and y). Each tile holds its border vertices a rounding step beside that line, and the two tiles not
// the same step (about a quarter of the border vertices of real tiles lie up to 0.001 yd from their twin). The search
// takes every vertex that ends an edge on a tile's border, and lies within 0.01 yd of that border's line, on the
// line. Along the border a vertex stays where its tile holds it: two tiles that hold one corner at two places along
// their border have two vertices there (rule 3), and a way may turn at each. The answer names each vertex where its
// own tile holds it, and its lengths are those between its points (the selftest's twins, rings and random meshes
// with a tile off its place). A mesh whose tiles do not lie on the grid of its parameters is searched as it is.
namespace Acore::CornerPath
{
// How far outside its polygon (on the map, yards) a start or an end may lie and still count as lying in it.
inline constexpr double PLACE_SLACK = 0.01;
// WaterRule::HALVING: so many entries of a way cost something.
inline constexpr std::uint32_t HALVING_ENTRIES = 16;
// WaterRule::AT_MOST: the most that Settings::waterEntriesCounted may be.
inline constexpr std::uint32_t MOST_ENTRIES_COUNTED = 64;

enum class Status : std::uint8_t
{
    NOT_ANSWERED,   // nothing was searched (what a default Answer says)
    FOUND,          // a way of the lowest cost
    NO_CONNECTION,  // no way exists (rule 9)
    BAD_INPUT,      // no filter, a start or an end that is not a place on the floor, or settings out of range
    LIMIT,          // the search gave up at Settings::maxNodes; nothing is known
    TOO_LONG,       // no way costs Settings::maxCost or less (rule 10); a dearer one may exist
    SHORT           // FindRegion: no point of the region is reachable; the way to the reachable point nearest it
};

// A start or an end: a position and the polygon it lies in. The polygon is named, never looked up by position: two
// floors may lie over each other, and on an edge or a vertex it says which side the place is on (rule 6). A place is
// good when its polygon exists, passes the filter, is not an off-mesh connection, and holds the position on the map
// within PLACE_SLACK. A place in the slack outside its polygon is walked from the polygon's nearest point; the
// answer's first or last point is the place itself, and the lengths are those between the answer's points.
struct Place
{
    dtPolyRef ref = 0;
    float pos[3] = {0.0f, 0.0f, 0.0f};
};

// What the entries into water of one way cost (rule 6).
enum class WaterRule : std::uint8_t
{
    // every entry costs Settings::waterEntryPenalty
    FLAT,
    // the first Settings::waterEntriesCounted entries cost the penalty, every later one nothing
    AT_MOST,
    // each entry costs half the one before; the first the penalty, those after HALVING_ENTRIES nothing
    HALVING,
    // a way whose end lies in water has one entry free; else as FLAT
    GOAL_FREE
};

struct Settings
{
    // Which polygons are floor (rule 1). Required.
    dtQueryFilter const* filter = nullptr;
    // Optional: which polygons that are no floor may still be named for the start (rule 1). Null: only floor.
    dtQueryFilter const* startFilter = nullptr;
    // Optional: the liquid that hurts, which a start may lie in and which its way leaves first (rule 11). A polygon
    // that filter or startFilter passes is no such start.
    dtQueryFilter const* lakeFilter = nullptr;
    // The polygon flags that mean water (NAV_WATER of MapDefines.h; on generated tiles flags == area).
    unsigned short waterFlags = 0x08;
    // Yards per entry into water (rule 6): the price of every entry under the flat rule, and what the other rules
    // start from. Below 0 is 0 for them.
    double waterEntryPenalty = 40.0;
    // How the entries of one way are priced. One rule at a time: they do not combine.
    WaterRule waterRule = WaterRule::FLAT;
    // WaterRule::AT_MOST only: so many entries of a way are paid for. More than MOST_ENTRIES_COUNTED is BAD_INPUT.
    std::uint32_t waterEntriesCounted = 3;
    // 0: no limit. Else the search answers Status::LIMIT once it has made this many nodes without an answer.
    std::size_t maxNodes = 0;
    // 0: no bound. Else the search answers no way that costs more, and Status::TOO_LONG when there is none (rule 10).
    double maxCost = 0.0;
    // The ways that lead to the start instead of those that lead from it (rule 12): not for FindPath and FindShore.
    bool backwards = false;
};

enum class PointKind : std::uint8_t
{
    START,
    CORNER,            // a vertex of the mesh where the way turns
    CONNECTION_START,  // the vertex of an off-mesh connection where the way steps onto it
    CONNECTION_END,    // the vertex where it steps off
    END,
    FOLD,  // a point of an edge that the way touches from one floor and leaves into another (rule 8)
    SHORE  // where the way out of a lake that hurts comes to floor (rule 11)
};

struct PathPoint
{
    float pos[3] = {0.0f, 0.0f, 0.0f};
    PointKind kind = PointKind::START;
    // The vertex this point is: a polygon that has it and its index in dtPoly::verts. For a connection's end: the
    // connection and 0 or 1. For start and end: 0 and -1. For a fold: the polygon whose edge the way touches (it
    // stands in the row with this one point) and the edge's index.
    dtPolyRef vertexPoly = 0;
    int vertexIndex = -1;
    // Index into Answer::polys of the polygon in which the piece that leaves this point starts; that polygon holds
    // the point. For the last point: the last index.
    std::uint32_t firstPoly = 0;
};

struct WaterEntry
{
    // Where the line is when the row steps into water: on a shore edge, at a vertex, or at a connection's end.
    float pos[3] = {0.0f, 0.0f, 0.0f};
    // The piece it lies on: from points[segment] to points[segment + 1].
    std::uint32_t segment = 0;
    dtPolyRef from = 0;
    dtPolyRef into = 0;
};

// All 0 when no search ran: no connection by the pieces (rule 9), or a way that is a straight line (FindPath).
struct Counters
{
    // Search nodes made (each an interval on an edge with its root).
    std::uint64_t nodesMade = 0;
    // Polygons whose edges the search looked at, counted each time.
    std::uint64_t polysTouched = 0;
    // Bytes of the thread's working memory when the search ended. What the thread searched before is in it, so the same
    // question may answer another number.
    std::uint64_t bytes = 0;
};

struct Answer
{
    Status status = Status::NOT_ANSWERED;
    // Start, turns, end (rule 8). At least two when FOUND or SHORT, else empty.
    std::vector<PathPoint> points;
    // The row of rule 2, connections included: from the start's polygon to the end's, each linked to the next. The
    // piece from points[i] to points[i + 1] crosses polys[points[i].firstPoly] .. polys[points[i + 1].firstPoly]. A
    // polygon the way only passes in a vertex stands with either of the two pieces that meet there.
    std::vector<dtPolyRef> polys;
    // One per step of the walk from dry to water, in the order of the row (rule 6).
    std::vector<WaterEntry> waterEntries;
    // Yards walked on the map, hops included.
    double mapLength = 0.0;
    // mapLength + WaterCost(settings, waterEntries.size(), whether the end's polygon is water) (rule 7); under the
    // flat rule mapLength + waterEntryPenalty * waterEntries.size(). FindRegion adds endPrice.
    double cost = 0.0;
    // FindRegion: what the end adds to the cost, its height's price (Region::heightPrice) and a listed point's own
    // (Region::Point::price); 0 for every other answer.
    double endPrice = 0.0;
    // Which end was reached: its index in the caller's list (0 for FindPath and FindRegion). -1 unless FOUND or SHORT.
    int end = -1;
    // A search round walls (Walls): this way was found by asking again without them, so it may cross them. False
    // for every answer without a way.
    bool ignoredWalls = false;
    Counters counters;
};

// Which polygons no way can lead to from which others: the pieces of the floor under one filter, for the tiles the mesh
// held when they were built. The polygons of a piece all reach each other. Nearly every link leads both ways; the few
// that lead one way (down a ledge) join their pieces that way only, and a small table over the pieces such links touch
// holds which of them leads to which. So every question is a look-up, and a polygon has one number whatever the links.
// An explicit object of the caller, built once per mesh and filter (one table per polygon slot of the loaded
// tiles, a few bytes each); nothing here is global. It stays true for the tiles it was built with: a tile loaded
// since is not seen (its polygons are "not known apart"), but it may join two pieces that the table holds apart, so
// the caller rebuilds the table when the mesh gains or loses a tile. It refers to the mesh and must not outlive it.
class Pieces
{
public:
    // A link between two floor polygons without a link back.
    struct OneWayLink
    {
        dtPolyRef from = 0;
        dtPolyRef to = 0;
    };

    // True only when no way leads from the first polygon to the second; one may lead back. False means "not known to
    // be apart", also for a polygon this object has not seen. Two floor polygons are apart when no chain of links
    // leads from the first to the second.
    bool Apart(dtPolyRef from, dtPolyRef to) const;

    // True only when both are floor polygons this object holds and a chain of links leads from the first to the
    // second; none need lead back. Where this and Apart are both false, nothing is known of the two.
    bool Reaches(dtPolyRef from, dtPolyRef to) const;

    // True only when each of the two reaches the other: they lie on one piece.
    bool Same(dtPolyRef from, dtPolyRef to) const;

    // Every link that leads one way only, by its first polygon and then its second, each pair once; also those whose
    // two polygons another way joins back.
    std::vector<OneWayLink> const& OneWayLinks() const { return _oneWay; }

    // Those of the one-way links that lead from a connection to this floor polygon: the connections that arrive on it
    // and that it has no link to.
    std::span<OneWayLink const> Arriving(dtPolyRef to) const;

    // Whether a chain of links leads from the polygon to the map's main floor (MAIN_FLOOR_POLYGONS). False for a
    // polygon this object does not hold.
    bool ReachesMain(dtPolyRef from) const;

    // The floor polygons it holds.
    std::size_t PolygonCount() const { return _floor; }

    // Whether it was built under a filter of these include and exclude flags. A search uses the pieces only then, as
    // the floor of another filter is cut into other pieces.
    bool BuiltFor(dtQueryFilter const& filter) const;

    // The bytes its tables hold.
    std::size_t Bytes() const;

private:
    friend Pieces BuildPieces(dtNavMesh const& mesh, dtQueryFilter const& filter, std::size_t landPolygons);

    // Where a piece that one-way links touch stands in _reach: its row (none: no such link leads out of it) and its
    // column (none: none leads into it).
    struct Crossing
    {
        std::uint32_t row;
        std::uint32_t column;
    };

    // The polygon's place in _piece; NO_SLOT for one of a tile that was not loaded, or not this one, at the build.
    std::size_t Slot(dtPolyRef ref) const;

    // Both are floor polygons this object holds; then the pieces they lie on.
    bool Hold(dtPolyRef from, dtPolyRef to, std::uint32_t& first, std::uint32_t& second) const;

    // Whether the links lead from one piece to another, or the two are one.
    bool Leads(std::uint32_t from, std::uint32_t to) const;

    // After the links that lead both ways have made the pieces: sorts the one-way links, numbers the pieces they touch
    // and fills _crossings and _reach.
    void Direct();

    // Then the pieces of the main floor.
    void FindMain(std::size_t landPolygons);

    dtNavMesh const* _mesh = nullptr;
    unsigned short _include = 0;
    unsigned short _exclude = 0;
    std::vector<unsigned int> _salt;    // per tile slot of the mesh: the salt of the tile it held at the build
    std::vector<std::uint32_t> _first;  // per tile slot, and one more: where the slot's polygons start in _piece
    // per polygon: its piece, or NO_PIECE when it is no floor. A piece is the number of one of its polygons, or, when
    // one-way links touch it, ONE_WAY and its index in _crossings
    std::vector<std::uint32_t> _piece;
    std::vector<OneWayLink> _oneWay;
    std::vector<OneWayLink> _arriving;  // those of _oneWay that lead from a connection to a floor, by the floor
    std::vector<Crossing> _crossings;
    std::vector<std::uint64_t> _reach;  // a row of _words words: a bit per column, set where the row's piece leads
    std::size_t _words = 0;
    std::vector<std::uint32_t> _main;  // the main floor's pieces
    std::size_t _floor = 0;
};

// A map's main floor: its piece with the most polygons, and every other of at least so many, a land of its own (an
// isle no way leads to). Counted by polygons, not by area: the bare ground round and under an arena or a battleground,
// where nobody gets to, is many times wider than the field but has fewer polygons. On the maps of 2026-12 the lands
// have 37,000 polygons or more, the other wide pieces up to 36,000 are sea beds no unit lands on.
inline constexpr std::size_t MAIN_FLOOR_POLYGONS = 30000;

// Floods the floor once through its links. Every link is held against those of the polygon it leads to. landPolygons:
// for a selftest's small meshes.
Pieces BuildPieces(dtNavMesh const& mesh, dtQueryFilter const& filter, std::size_t landPolygons = MAIN_FLOOR_POLYGONS);

// The pieces of every floor of one mesh, each built when it is first asked for (pathing PA115d1). It rests on one
// property of the mesh: a polygon carries at most one flag bit, and that bit is one of `mask`, the polygon's kind.
// A filter then passes a polygon exactly when the polygon's bit is in include & ~exclude. So those bits are the
// filter's floor, two filters of the same bits walk the same floor, and a mask of n bits has 2^n floors at most.
// MixedPolygons counts what breaks the property: on such a polygon a filter and its floor's own filter can differ.
// A search that wants a floor's pieces is asked with the floor's own filter (SetFlags): the pieces are built for it.
// Like Pieces it is the caller's object for a mesh that changes no more, and must not outlive it. Any thread may
// call it: the first to ask for a floor floods the mesh once (BuildPieces) while others asking for that floor wait;
// afterwards the floor is read with no lock.
class Floors
{
public:
    // mask: the kinds' bits, all among the low eight.
    Floors(dtNavMesh const& mesh, unsigned short mask);
    Floors(Floors const&) = delete;
    Floors& operator=(Floors const&) = delete;

    // The filter's floor: the kinds it lets pass.
    unsigned short KindsOf(dtQueryFilter const& filter) const
    {
        return static_cast<unsigned short>(filter.getIncludeFlags() & ~filter.getExcludeFlags() & _mask);
    }

    // Makes filter the floor's own: it includes the kinds and excludes the mask's other bits. Nothing else of it
    // changes.
    void SetFlags(unsigned short kinds, dtQueryFilter& filter) const;

    // The floor's pieces, built now if no one has asked for them yet.
    Pieces const& Of(unsigned short kinds) const;

    // The floor's pieces if they are built, else null: it never builds.
    Pieces const* Built(unsigned short kinds) const;

    // True when a polygon of the mesh carries one of these kinds. Walks every polygon when none does.
    bool Holds(unsigned short kinds) const;

    // The polygons that carry several bits of the mask or a bit outside it. Walks every polygon of the mesh.
    std::size_t MixedPolygons() const;

private:
    struct Slot
    {
        std::once_flag once;
        std::atomic<bool> built{false};
        Pieces pieces;
    };

    dtNavMesh const* _mesh;
    unsigned short _mask;
    std::unique_ptr<Slot[]> _slots;  // one per set of kinds: mask + 1
};

// What every search reads of a tile before it walks its polygons, built once per mesh: which of the tile's vertices
// end an edge on its border, and on which border (the search takes such a vertex on the grid's line; the header's
// last paragraph above). The same for every filter. A tile loaded since, or in the place of one it was built with,
// is not held, and a search reads that tile itself; so a stale object costs time, never an answer. It refers to the
// mesh and must not outlive it.
class Rims
{
public:
    // Per vertex of the tile: the borders it ends an edge on, a bit each. Null for a tile this object does not hold.
    std::uint8_t const* Of(dtMeshTile const* tile) const;

    // The tiles it holds.
    std::size_t TileCount() const { return _tiles; }

private:
    friend Rims BuildRims(dtNavMesh const& mesh);

    dtNavMesh const* _mesh = nullptr;
    std::vector<unsigned int> _salt;    // per tile slot of the mesh: the salt of the tile it held at the build
    std::vector<std::uint32_t> _first;  // per tile slot, and one more: where the slot's vertices start in _sides
    std::vector<std::uint8_t> _sides;   // per vertex: the borders it ends an edge on
    std::size_t _tiles = 0;
};

// Reads every tile the mesh holds.
Rims BuildRims(dtNavMesh const& mesh);

// The way of the lowest cost from start to goal. The estimate is the straight distance on the map; when the goal lies
// in water, a place in a dry polygon adds what the next entry would cost it (every way on from there makes one). A way
// that is one straight line is mostly answered without a search, with every counter at 0.
// pieces: optional; they must have been built for this mesh, and are used when settings.filter has their flags.
// rims: optional; built for this mesh. Without them the search reads each tile it walks on itself.
Answer FindPath(dtNavMesh const& mesh, Settings const& settings, Place const& start, Place const& goal,
                Pieces const* pieces = nullptr, Rims const* rims = nullptr);

// The first part of rule 11: outward from a start in the liquid that settings.lakeFilter passes, over its polygons, to
// the nearest point of a floor polygon that is linked to them. The answer's END lies on that polygon's edge and names
// it. NO_CONNECTION when no floor is linked to that liquid, LIMIT as rule 9, BAD_INPUT for a start that is no place in
// it. Neither maxCost nor the water's price is asked. serves: which floor polygons are a shore, asked often; the others
// are walls. Empty: all.
Answer FindShore(dtNavMesh const& mesh, Settings const& settings, Place const& start, Rims const* rims = nullptr,
                 std::function<bool(dtPolyRef)> const& serves = {});

// Outward from start, with no estimate, to the end that is cheapest to reach; it stops at the first end it reaches.
// Ends that are not good places are left out. BAD_INPUT when the start is bad or no end is good; NO_CONNECTION when
// no good end can be reached. Several ends may lie in one polygon, also in the start's. Every water rule holds here
// as in FindPath; under GOAL_FREE each end is priced by its own polygon (an end in water has one entry free, a dry
// one none), and the ends may be of both kinds.
// With Settings::backwards the end from which the start is cheapest to reach (rule 12).
Answer FindNearest(dtNavMesh const& mesh, Settings const& settings, Place const& start, std::vector<Place> const& ends,
                   Pieces const* pieces = nullptr, Rims const* rims = nullptr);

// One end of FindNearestEnds' answer.
struct ReachedEnd
{
    // Its index in the caller's list.
    int end = -1;
    // Yards walked on the map to it, hops included.
    double mapLength = 0.0;
    // As Answer::cost.
    double cost = 0.0;
};

struct NearestEnds
{
    // FOUND with at least one end, also when the search gave up at Settings::maxNodes after it: the ends it holds are
    // right, further ones unknown. Without an end as FindNearest (LIMIT: it gave up before it reached any).
    Status status = Status::NOT_ANSWERED;
    // In the order of their cost, each end once.
    std::vector<ReachedEnd> ends;
    Counters counters;
};

// FindNearest's answer and on past the first end: the `most` cheapest ends in the order of their cost, each at the
// cost FindNearest answers for it alone. The cheapest end is given at any cost; for further ends the search goes on
// only while the cost stays within `reach` yards, so an end dearer than both the first and the reach is left out.
// It does not search outward: it aims at the nearest end still to come (its estimate is the straight distance to that
// end, which stays below every end's cost), so it opens what lies towards its ends and not all that lies as near.
// With pieces, an end that lies apart from the start is neither waited for nor aimed at: the search stops once every
// end it can reach is in. `most` 0 is BAD_INPUT.
NearestEnds FindNearestEnds(dtNavMesh const& mesh, Settings const& settings, Place const& start,
                            std::vector<Place> const& ends, std::size_t most, double reach,
                            Pieces const* pieces = nullptr, Rims const* rims = nullptr);

// A region round a target (pathing PA.40): a walk to a creature or an object ends anywhere in it, not on a point picked
// before the search. The floor points of the region are those
//   - whose distance on the map from the centre lies between least and greatest (both included; least == greatest is
//     a ring),
//   - whose floor height lies within the centre's height less `below` and plus `above` (both included): the height
//     of the polygon's ground at the point, on its detail mesh's triangles (MapHeights.h), so a floor over or under
//     the target's is no part of it,
//   - and that lie no nearer to an occupant on the map than its `apart` (a point at exactly that distance is free).
// The band says which floors may hold an end; the height price says which of them is meant (pathing PA155): an end
// costs `heightPrice` yards more per yard its ground lies above or below the centre's height, so a floor a storey off
// the target's loses to the target's own floor unless that is a much longer walk, while a target over its only floor
// (an auctioneer behind a raised counter) keeps the end it has without the price.
// The centre need not lie on the floor: an ore, a chest, an NPC behind a counter stand off the mesh. All distances
// are on the map, in yards; positions are Detour's.
// The greatest radius a region may have (yards; more is BAD_INPUT, pathing PA149): one map tile's width (533.33
// yards). The pieces' look-ups (the region's floor before the search, the nearest polygon of a SHORT answer) read
// every tile under the square round the centre, so a radius of a tile reads at most 3 x 3 tiles; a caller's slip of
// units (feet, a squared length) would read thousands or overflow the tile index. Regions stand round a target at
// a spell's or a melee range, far below it.
inline constexpr double REGION_GREATEST_MOST = 533.3333;

struct Region
{
    // A unit that stands or is headed there: no end lies nearer to it than `apart` on the map. The caller lists those
    // of the target's floor.
    struct Occupant
    {
        float pos[3] = {0.0f, 0.0f, 0.0f};
        double apart = 0.0;
    };

    // A place that may end the way, and what it costs to end there.
    struct Point : Place
    {
        Point() = default;
        Point(Place const& place, double extra = 0.0) : Place(place), price(extra) {}

        // Yards added to the cost of this end, never below 0; on the end only, as the height price.
        double price = 0.0;
    };

    float centre[3] = {0.0f, 0.0f, 0.0f};
    double least = 0.0;
    double greatest = 0.0;
    double below = 0.0;
    double above = 0.0;
    std::vector<Occupant> occupants;
    // Yards an end costs per yard of height between its ground and the centre (pathing PA155); on the end only: it
    // changes which end is taken, never the lengths of a way. 0: every floor in the band is alike.
    double heightPrice = 0.0;
    // The ends a caller lists (pathing PA.55), e.g. a floor grid's (FloorGrid.h) less the points that do not serve
    // it. Empty: every floor point of the region. Set: the region's ends are the listed points that are good places
    // (Place; one that is not is left out) and lie in the region, judged on their own position and height within a
    // millionth of a yard; a point's height should be its polygon's ground there, as a grid's is. So an empty list
    // cannot say that no point serves: a list of which no point passes answers as a region no point of which is
    // reachable (SHORT), and a caller that has no point left decides that case itself.
    std::vector<Point> points;
};

// The way of the lowest cost from start to any floor point of the region (pathing PA.40). The cost is FindPath's
// (rule 7) plus what the end itself costs (Answer::endPrice: its height price and a listed point's own price), and the
// way is a way by rules 1 to 8 to that point:
//   - Any point, not a sampled set. In each polygon the search reaches, the end is the cheapest point of the region
//     that the node's root sees there, worked out exactly: the polygon, cut to the root's wedge, to the band (on
//     each triangle of its ground where the polygon is not wholly in it), meets the annulus
//     and lies outside the occupants' discs; the cheapest point of such a piece lies at the root, on a straight
//     side, on a circle where it faces the root, or where two of those meet. A polygon whose ground is not wholly in
//     the band takes its ends on its triangles cut to the band.
//   - With a height price every polygon takes its ends on its triangles, each cut at the centre's height into the
//     part over it and the part under it, and a part's end is its cheapest point by way as above, priced at
//     its own height. On a level triangle the price is the same everywhere, so the end is the cheapest point exactly;
//     on a sloped one another point of the part may cost less by up to the price times the part's rise, never more:
//     every end's cost is that of a real point of the region. So an end on a floor a storey off the centre's (d
//     yards off it) wins over one on a floor within e yards of it only where its way is shorter by more than
//     heightPrice * (d - e).
//   - With Region::points set, the ends are those of the listed points that lie in the region (the annulus, the band
//     on the point's height, the occupants), each priced at its own height and at its own Point::price: in each
//     polygon the search reaches, the cheapest of its listed points that the node's root sees (a point search's end
//     rule). The way is the cheapest to any of them, never to a point not listed; its cost is never below the
//     region's without the list where no height is priced or the floor is level (else by up to the price times the
//     part's rise, as above). The estimate, SHORT and the bounds below are the same, and the pieces' look-up takes
//     the polygons of those points.
//   - The estimate is the straight distance to the centre less `greatest` (never below 0); when occupants cut the
//     region, the straight distance to its nearest point outside the occupants' discs (the band and the ends' prices
//     are not asked: they only take ends away or add to them, so the estimate stays below every end's cost), taken
//     through the node's interval. So a crowd on the start's side does not open every place as near as the rim. The
//     ends leave the list in the order of their cost, their prices included, and the first taken is the answer. A
//     start inside the region answers the start, at no length, when no other end's price is lower by more than the
//     way to it (with points set, only a start that is a listed point).
//   - A region no point of which is reachable answers Status::SHORT: the way to the reachable floor point nearest
//     the centre on the map (whatever its height), at no price. Without pieces the search finds it on its
//     way: it keeps the point of each polygon it opens that lies nearest the centre, and answers the nearest once it
//     has run dry. With pieces, a region whose polygons that hold a point of it all lie apart from the start (or
//     that holds none) is not searched: the polygon nearest the centre that the start reaches is looked up tile by
//     tile, and the answer is FindPath's way to its nearest point. Which polygons hold a point is the search's own end
//     test (the band's part of the triangles, the annulus, the occupants: one rule, so a region the search cannot end
//     in is never flooded, pathing PA115e). When every such polygon the start reaches lies in water, the estimate
//     counts the entry as FindPath's does for a wet end. A region whose every point an occupant takes is
//     not searched either with pieces (the occupants' discs are held against each floor polygon of the region
//     before the search); without pieces it is searched to the end of its piece like one that is not reachable.
//     Settings::maxNodes and maxCost bound it as FindPath.
//   - Limits as FindPath: LIMIT, TOO_LONG. BAD_INPUT for a bad start, a radius or band below 0, greatest below
//     least, greatest above REGION_GREATEST_MOST, an occupant's apart or a price below 0, or
//     a value that is not finite (a listed point's position and price too).
// Spread (PA.40 item 3) needs no chance here: the caller draws a radius per walk and passes it as least == greatest
// or as a narrow annulus, and the occupants keep the ends of several walks apart.
Answer FindRegion(dtNavMesh const& mesh, Settings const& settings, Place const& start, Region const& region,
                  Pieces const* pieces = nullptr, Rims const* rims = nullptr);

// Ground a caller wants its way to go round where another way leads (pathing-instances PI4).
struct Walls
{
    // Whether the polygon with this centre (the mean of its vertices, Detour's order) is a wall. Asked on the caller's
    // thread, for one polygon as often as the search meets it. Empty: no walls.
    std::function<bool(float const* centre)> wall;
};

// FindPath and FindRegion round walls. The question is asked a second time only where the first found no way:
//   1. a walled polygon is no floor (rule 1), also for the start and the ends;
//   2. without the walls, all of them: the only way is still a way, and so is one from or to a walled place.
// The first way found is the answer; ignoredWalls says that it is not the first ask's. Without one:
//   - the second ask's answer, except that a region's SHORT is given up for a FOUND only: it leads to the nearest point
//     that is reached round the walls;
//   - a search that gives up (LIMIT) ends the asking, as nothing is known then.
// Settings::maxNodes bounds each ask; the counters are the sum of both. pieces are those of the floor without walls:
// what they hold apart is apart with walls too, and neither they nor any question asked of them knows of walls.
Answer FindPath(dtNavMesh const& mesh, Settings const& settings, Walls const& walls, Place const& start,
                Place const& goal, Pieces const* pieces = nullptr, Rims const* rims = nullptr);
Answer FindRegion(dtNavMesh const& mesh, Settings const& settings, Walls const& walls, Place const& start,
                  Region const& region, Pieces const* pieces = nullptr, Rims const* rims = nullptr);

// Why the search does not take a place (Status::BAD_INPUT), for a caller's log.
enum class PlaceFault : std::uint8_t
{
    NONE,          // a good place
    NO_FILTER,     // the settings name no filter
    NO_POLYGON,    // the mesh holds no polygon of that reference
    CONNECTION,    // the polygon is an off-mesh connection
    NOT_FLOOR,     // the filter does not pass the polygon (nor, for a start, Settings::startFilter or lakeFilter)
    FEW_VERTICES,  // the polygon has fewer than three vertices
    OUTSIDE        // the position lies more than PLACE_SLACK outside the polygon on the map
};
// Judges one place as the search does. off, when given: how far outside its polygon the position lies on the map, in
// yards (0 inside). A polygon that winds the other way than the mesh's (the header's second property) holds no
// position: every point inside it is OUTSIDE.
PlaceFault JudgePlace(dtNavMesh const& mesh, Settings const& settings, Place const& place, bool start,
                      double* off = nullptr);
// What the entries into water of one way cost under the settings' rule (rule 6), in yards: `entries` of them, on a way
// whose end lies in water or not. An answer's cost is its mapLength plus this.
double WaterCost(Settings const& settings, std::size_t entries, bool endInWater);
// The polygon a point stands on, in a box of the given half extents (Detour's order), passed by the filter: Detour's
// findNearestPoly with two changes. Detour ranks every polygon straight under or over the point within its tile's climb
// alike and keeps the first it meets; here the nearest of them wins, so a point between two floors less than the climb
// apart takes its own. And a polygon within one cell (the tile's) of the point on the map and within the climb of it
// in height counts as under it, as a corner path's points lie on its polygons' edges (pathing PA155: a walk's point
// on its way's edge, on the ground 1 yd under its floor's mesh, took the water 2 yd under it, and its move found no
// way). A ledge beyond the climb is not the point's floor where only its edge is that near: it ranks by its distance
// (PA155: a bot on the floor beside a ledge 3 yd over it took the ledge). 0 when no polygon lies in the box; onPoly:
// the closest point on it.
dtPolyRef NearestPlace(dtNavMeshQuery const& query, float const* point, float const* extents,
                       dtQueryFilter const& filter, float* onPoly);

// A moving floor (pathing PA.42 item 4): the polygons of some kinds are the top of a thing that moves (a pillar),
// lying where it rests and joined to the floor round them by ordinary links. While it rests they are floor like any
// other; while it is away (rising, raised, lowering) each top is an island. FloorAt gives the floor that a search
// from `point` walks, for a unit whose floor is `kinds` while the kinds `away` are away:
// - a point over a polygon of a kind in kinds & away stands on that top: on the map inside the polygon or within one
//   cell (the tile's) of it, at most `reach` above it (the top's travel) and at most the climb below it. It walks that
//   kind alone, so only goals on its own top can be reached (the kind's other tops are other pieces). top: that
//   polygon; onTop: the point on it, at the top's resting height;
// - every other point walks kinds without away: the tops are walls that a way neither enters nor crosses.
// Asked with kinds == away == one kind, it tells whether a point lies on a top of that kind (top 0: it does not).
struct MovedFloor
{
    unsigned short kinds = 0;
    dtPolyRef top = 0;
    float onTop[3] = {0.0f, 0.0f, 0.0f};
};
MovedFloor FloorAt(dtNavMeshQuery const& query, float const* point, unsigned short kinds, unsigned short away,
                   float reach);
}  // namespace Acore::CornerPath

#endif  // _ACORE_CORNER_PATH_H
