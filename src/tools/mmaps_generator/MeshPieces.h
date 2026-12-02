/*
 * This file is part of the AzerothCore Project. See AUTHORS file for Copyright
 * information
 *
 * This program is free software; you can redistribute it and/or modify it
 * under the terms of the GNU General Public License as published by the
 * Free Software Foundation; either version 2 of the License, or (at your
 * option) any later version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT
 * ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
 * FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for
 * more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with this program. If not, see <http://www.gnu.org/licenses/>.
 */

#ifndef _MESH_PIECES_H
#define _MESH_PIECES_H

#include <array>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

#include "MeshClasses.h"
#include "MeshFaces.h"
#include "MeshStage.h"

// The stage `pieces` of the staged mesh build (pathing PA143, decisions PA.29
// and PA.31): the walkable faces of a tile's classes (floor and steep by the
// final class) merged into few large pieces that need not be convex, written as
// a stage file (stage "pieces": points, flags, pieces with an outer loop and
// holes) that stage 3 triangulates. Obstacles and what lies within a bot's height
// over a floor are cut out (8); a liquid's surface is a piece of its kind and
// the floor under it makes none (PA144 part c). No game types: the selftest is
// tests/mesh-pieces-selftest.cpp.
//
// What is read: the tile's face and classes files and those of the tiles round
// it; of them the faces whose box seen from above comes within params.guard of
// the tile's box. A mark is already in the final class.
// 1. Kinds. Final class floor is ground, steep is steep (params.steep: keep,
// floor or none), liquid is water, magma or slime by the face's surface. Floor with the face
//    file's flag "under a liquid" is hidden: no piece, but it joins and counts
//    in a group's area. A liquid's faces are neighbours of one another only; its open edges face nothing (no
//    gap or passage, 4 and 5). A face a floor mark makes floor whose slope is none (a
//    marked riser or threshold) is a connector only (4); a marked face whose
//    slope is steep is ground and a connector too.
// 2. Points. Every corner goes onto the lattice of half params.cell across and
// params.cellHeight up (stage 5's
//    grid); corners within params.snap in space are one, the smallest place
//    standing for them. A face with no area seen from above is dropped, as is
//    one with another's corners and one whose centre lies in an earlier face of
//    its kind at the same height (stacked duplicates; earlier: the face file's
//    order, tile by tile).
// 3. Neighbours. An edge is cut at every corner within the snap of it in space
// (a T-junction); faces of one kind
//    with a piece of edge in common are neighbours.
// 4. Connections, each also a site where the passage is made (5): a join row of
// the classes (both floors ground or
//    hidden; the row's stretch is never used, only the riser's place), a
//    cluster of connectors (touching faces) with every ground face within the
//    snap of it, a hillside face and a plain floor face that touch one face
//    that is no floor, a step apart at most, with no row (the classes pair no
//    hillside face), and a gap: two open edges of one kind facing each other at
//    most params.gap apart seen from above, within the step in height, with no
//    face of any class between them up to params.height above the lower.
// 5. Passages. At a site, an open edge of the lower floor that faces an open
// edge of the upper one (opposite
//    directions, overlapping along them) and lies at most params.gap before it
//    or at most params.margin under it has its corners moved onto the upper
//    edge's line seen from above (under it: the strip of lower floor under a
//    nosing is trimmed). A gap's edges of one height: the edge with the greater
//    smallest corner moves. A move that would turn a face over is refused and
//    counted. Open edges of two floors that face each other a step apart near
//    no site are counted (stepNoJoin): a join that may be missing.
// 6. Groups and small pieces (PA.31). Neighbours of any kind and connections
// make groups; a group whose faces all
//    lie inside the tile's box without touching it and whose area seen from
//    above is under params.realArea goes.
// 7. Regions. The faces of one kind in the tile's box grow into regions from
// the first face (file order) over
//    neighbours and connections; a face that would lie over the region
//    (overlapping seen from above deeper than params.overlap) is refused there
//    and starts a region later: a piece is a height field.
// 8. Loops. Each region's faces are clipped at the tile's box (a crossing from
// the edge's two corners alone, so
//    both tiles compute the same place), and a ground face is cut where a
//    ground face of another level lies over it within the step, at a join
//    only: the covering face within params.reach of a site of the two levels
//    (the neighbourhood a passage is made of, 5); a polygon the cut leaves
//    thinner than the snap at a place of its region (within the snap of two
//    of its edges, one of them a border of the cut: inside the face, no
//    polygon of the face across; under params.realArea) goes with the cover (of two that would go for each
//    other's corners, only the smaller: their holes would meet at a point), and so does the smallest cut part at a
//    place a hole of the region passes twice with no two wedges round it (a
//    round at a time); a part the cut leaves that
//    touches the rest of its region at points only (a part per polygon)
//    goes under params.realArea
//    inside the box (PA.31), else it is a region of its own. Corners of the
//    region within the snap
//    seen from above are one, at the lowest height (a stair's side is a line),
//    and so are corners of two regions within the step in height (a place on
//    the box keeps its own, in both welds): stage 5 joins polygons by shared
//    points only;
//    edges are cut at corners within the snap, a region's also at other
//    regions' corners (on the pieces its own corners leave, so both faces
//    of an inner edge cut it alike), an edge along the box only at corners
//    on the box (one inside would take it off the line in this tile alone:
//    an open border where the neighbour's floor goes on); edges two faces have in opposite
//    directions cancel. What is left is traced with the region on its left,
//    taking the next edge clockwise at a corner, into counter-clockwise outer
//    loops and clockwise holes; each outer loop with the holes inside it is a
//    piece (ground area 1, steep 16). A loop point goes where it lies on a
//    straight line: within the snap seen from above and params.lineHeight in
//    height, along each stretch with one thing across (open, the tile's box,
//    another piece), the same way from either side so that neighbours keep the
//    same points.
//    Obstacles (PA144 part a) are cut from the faces' polygons before the merge, with the cover's cut: a face
//    of class none that is no connector and that no connection passes takes the floor under it where it lies over
//    the floor by more than the snap and at most params.height, however low it is (PA.31: a top that leads to no
//    floor is no floor). A connection passes the face a hillside pair touches (4), the riser of a join row and the
//    faces of class none joined to it by edges, between the row's floors in height, that reach the row's stretch.
//    Seen from above the cut is the face's triangle or, of a face that is upright or runs less than twice the
//    snap within that height, a strip of twice the snap either side of its longest edge and past its ends (the
//    weld would close a narrower cut). A crossing is computed from an edge's two corners alone, so the faces
//    either side of an edge and the tiles either side of the box get the same point: pieces, shared borders, tile
//    edges and holes come out of the merge as without obstacles, and the floor ends at an obstacle as at any
//    open border; along a strip the margin (9) counts from the obstacle's line, so a wall gets the margin and no
//    more (two walls 1.2 yd apart keep a passage).
//    Head room (PA144 part b) is cut the same way: a floor, hidden or steep face of another level that shares no
//    corner with a floor face and lies over it by at most params.height takes the floor under it, seen from above
//    its triangle (a floor above, a stair, a building's floor over terrain; terrain over a model's floor: the upper
//    wins, counted), at joins too. Heights are compared on the two planes, so two faces that cross (a ramp rising
//    out of terrain) are both cut at the line where their heights are equal, and the weld joins them there: one
//    surface. Two faces within the snap of each other wherever they overlap cut nothing. A ceiling is not grown:
//    an open edge along its cut (both ends on it) gets no margin (9), unless it runs along an obstacle's cut too.
//    Water (PA144 part c) is cut the same way: a liquid's surface is a ceiling of any height over the floor faces
//    under it (a floor under the surface makes no piece; a step under water joins nothing, PA.17), and a terrain
//    face of any class over a liquid's surface is one of any height over the liquid (what lies under terrain is
//    in the ground). Both are cut from the line where their heights are equal, so a shore is one line the water
//    piece and the floor piece share (a border with another piece, no margin). A floor over the surface is ground
//    (PA118) and takes the liquid under it within params.height like any ceiling (a low pier; a higher one leaves
//    the water passing under, unjoined); obstacles cut the liquid as they cut a floor. The liquid joins a floor
//    where the floor passes through its surface, and a floor within the step over it at a shared edge (the first
//    dry tread of a stair into water) as two treads join.
// 9. Part b (params.finish). A chain of a loop between fixed points (a change of
//    what lies across, a tile corner, a place of three regions) is straightened
//    within params.straighten seen from above, or params.straightenSteep where
//    it parts steep from plain terrain, and params.lineHeight in height; an open
//    chain only outward, the floor growing by the snap at most (an obstacle's
//    outline loses its notches: a fence of poles is one rectangle; a thin hole
//    does not fold); a piece
//    whose straightened loops fail the check or fold keeps its chains within
//    the snap (a round at a time: a chain is shared, so its neighbour changes
//    alike). Then what lies within params.margin of an open border seen from
//    above goes, except within params.margin of a border with another piece or
//    the tile's box, where both sides keep their points (so neighbours and
//    tiles keep sharing them), and none along a ceiling's cut (8, head room:
//    not grown); a part narrower than twice the margin goes
//    whole. The cut is Clipper2's (deps/clipper2), on the lattice; a new corner
//    takes its height from the faces of its region; the margin's corners are
//    mitred up to twice the margin (a square pillar's hole has 4 points). A cut
//    that fails the check is tried a lattice step wider, then with the floor
//    within the margin of each fault left as it was (four rounds); a piece whose
//    cut still fails stays as it was. All counted. Points are shared by place,
//    but not by two pieces that both lie on the left of an edge from the point
//    to another both hold (a level folded over itself, a sliver at a corner:
//    stage 5 would hold it twice): the one with the shorter borders to other
//    pieces there takes a point of its own; the floor stays (counted, PA145).
// The header's field report counts what was dropped, joined, moved and cut, by
// cause (PA.13).
namespace MMAP::MeshPieces
{
    inline constexpr std::uint8_t STEEP_KEEP = 0;  // steep faces make pieces of their own (area 16)
    inline constexpr std::uint8_t STEEP_FLOOR = 1; // steep faces are ground
    inline constexpr std::uint8_t STEEP_NONE = 2;  // steep faces are left out

    // what lies across a loop's edge
    inline constexpr std::uint8_t SIDE_OPEN = 0;  // nothing of the region's kind: the floor ends
    inline constexpr std::uint8_t SIDE_PIECE = 1; // another piece (of the other kind, or parted in 7)
    inline constexpr std::uint8_t SIDE_TILE = 2;  // the tile's box

    struct Params
    {
        double snap = 0.05;             // yd: corners this close are one; a corner this near an
                                        // edge cuts it
        double gap = 0.3;               // yd, seen from above: a gap between open edges this wide is crossed
        double step = 1.07;             // yd: the height a join or a gap may cross
        double margin = 0.53;           // yd: what goes along an open border (part b), and how
                                        // deep a lower floor under a nosing is trimmed
        double realArea = 4.0;          // sq yd: a group that reaches nothing and is smaller goes
        double straighten = 0.21;       // yd: part b's straightening
        double straightenSteep = 1.0;   // yd: and between steep and plain terrain
        double lineHeight = 0.5;        // yd: a point on a straight line goes when its
                                        // height is this near the line's
        double height = 1.6;            // yd: the bot's height (the gap rule looks this far up)
        double reach = 1.5;             // yd: round a site, the open edges its passage is made of
        double overlap = 0.1;           // yd: seen from above, a face this deep in another lies over it
        double guard = 8.0;             // yd: the faces read round the tile's box
        double cell = 1.0 / 30.0;       // yd: the header's cell; points lie on half of it across
        double cellHeight = 1.0 / 30.0; // yd: and on this up
        std::uint8_t steep = STEEP_KEEP;
        bool finish = true; // part b: straighten and cut the margin (off: part a's loops, for its selftest)
    };

    // a parameter by its command-line name (snap, gap, step, margin, real-area,
    // straighten, straighten-steep, steep keep|floor|none) set from its text; false
    // with `error` set
    bool setParam(Params& params, std::string const& name, std::string const& value, std::string& error);

    struct Tile
    {
        MeshFaces::FaceFile const* faces = nullptr;
        MeshClasses::Classes const* classes = nullptr;
    };

    struct Input
    {
        Tile own;
        std::vector<Tile> around; // in any order
        Params params;
    };

    // A cluster of connectors whose smallest face is the tile's
    struct Cluster
    {
        int tileX = 0;
        int tileY = 0;
        std::uint32_t face = 0; // its first face in its file
        std::uint32_t faces = 0;
        std::uint32_t floors = 0; // ground faces it touches
        std::uint32_t sheets = 0; // groups those floors were in before it (under 2:
                                  // it reaches no second floor)
        std::uint32_t pieces = 0; // the tile's pieces those floors end in (1: joined)
    };

    // Counts of the window's faces and of what happens inside the tile's box
    struct Stats
    {
        std::uint64_t faces = 0; // read within the guard
        std::uint64_t facesGround = 0;
        std::uint64_t facesSteep = 0;
        std::uint64_t facesHidden = 0;    // floor under a liquid: no piece (PA144 part c)
        std::uint64_t facesLiquid = 0;    // a liquid's surface: pieces of its kind (PA144 part c)
        std::uint64_t facesConnector = 0; // marked risers
        std::uint64_t facesSteepLeft = 0; // steep left out (--steep none)
        double areaHidden = 0.0;          // sq yd seen from above, inside the box
        double areaLiquid = 0.0;
        std::uint64_t droppedDegenerate = 0; // no area seen from above on the lattice
        std::uint64_t droppedDuplicate = 0;  // another face's corners
        std::uint64_t droppedStacked = 0;    // its centre in an earlier face of its kind at the same height
        double areaDropped = 0.0;            // inside the box
        std::uint64_t welded = 0;            // corners welded onto another
        std::uint64_t splits = 0;            // corners cutting another's edge
        std::uint64_t rows = 0;              // the tile's join rows
        std::uint64_t rowsRead = 0;          // of them with both floors read as ground or hidden
        std::uint64_t rowsJoining = 0;       // and joining two groups not joined before
        std::uint64_t rowsOnePiece = 0;      // both floors in the box and in one piece at the end
        std::uint64_t rowsCut = 0;           // in two regions (7)
        std::uint64_t rowsTwoPieces = 0;     // in one region but two pieces: the passage was not made
        // the rows by what joins their two floors at the end (PA143 part a 3)
        std::uint64_t rowsSharedNear = 0;   // two pieces sharing a border within reach of the row
        std::uint64_t rowsSharedFar = 0;    // two pieces sharing a border elsewhere only
        std::uint64_t rowsApartTouch = 0;   // no shared border: their borders meet at the row, not point for point
        std::uint64_t rowsApartOverlap = 0; // no shared border: the two floor faces lie over each other
        std::uint64_t rowsApartGap = 0;     // no shared border: their borders do not meet at the row
        std::uint64_t rowsNoPiece = 0;      // a floor with a region, in no piece
        std::uint64_t rowsCovered = 0;      // a floor the cover cut left nothing of
        std::uint64_t rowsOtherTile = 0;    // a floor outside the box: the neighbour's stage judges it
        std::uint64_t rowsFloorSmall = 0;   // a floor in a small group (PA.31)
        std::uint64_t rowsFloorLiquid = 0;  // a floor under or of a liquid (PA144)
        std::uint64_t rowsFloorOther = 0;   // a floor not read, dropped, none or obstacle
        std::uint64_t clusters = 0;
        std::uint64_t clustersAlone = 0; // a cluster that reaches no second floor
        std::uint64_t hillsidePairs = 0;
        std::uint64_t gapPairs = 0;   // pairs of open edges a gap is crossed between
        std::uint64_t gapBlocked = 0; // pairs a face between them keeps apart
        std::uint64_t moves = 0;      // corners moved onto another floor's edge (5)
        std::uint64_t trims = 0;      // of them under a nosing
        std::uint64_t movesRefused = 0;
        std::uint64_t stepNoJoin = 0;  // open edges of two floors facing each other a
                                       // step apart, near no site
        std::uint64_t smallGroups = 0; // groups that went (PA.31)
        std::uint64_t smallFaces = 0;
        double smallArea = 0.0;
        std::uint64_t regions = 0;
        std::uint64_t overlapRefusals = 0; // links refused where a face would lie over its region
        std::uint64_t pieces = 0;
        std::uint64_t piecesGround = 0;
        std::uint64_t piecesSteep = 0;
        std::uint64_t piecesWater = 0; // a liquid's surface: water, magma or slime
        std::uint64_t loops = 0;
        std::uint64_t slits = 0;            // loops without area, or borders the walk cannot close, dropped
        double slitArea = 0.0;              // sq yd within the unclosed ones
        std::uint64_t orphanHoles = 0;      // holes inside no outer loop of their region, dropped
        double orphanHoleArea = 0.0;        // their sq yd
        std::uint64_t pinchSplits = 0;      // fans of faces parted into a region of their own at a pinch
        std::uint64_t pinches = 0;          // two loops of a piece through one point, left
        std::uint64_t pinchesOneWedge = 0;  // pinch places whose faces are one edge-joined fan (not parted)
        std::uint64_t pinchRoundsOut = 0;   // regions still pinched after the last round
        std::uint64_t unionSplits = 0;      // border points added where two edges of a region cross
        std::uint64_t unionInside = 0;      // border edges dropped: the region's faces lie on both sides
        std::uint64_t unionLeft = 0;        // crossings of border edges left after the splits
        std::uint64_t borderUnbalanced = 0; // places of a region's kept border with more edges in than out
        std::uint64_t tracedCrossings = 0;  // the traced loops checked as stage 3 would, before straight lines go
        std::uint64_t tracedOnSegment = 0;
        std::uint64_t tracedShared = 0;
        std::uint64_t tracedDouble = 0;
        std::uint64_t loopsFolded = 0; // loops whose straightened area turned over or vanished, dropped
        double areaFolded = 0.0;       // their area seen from above (outer loops lost, holes filled)
        std::uint64_t pointsTraced = 0;
        std::uint64_t points = 0;
        double areaGround = 0.0; // sq yd inside the box, of the pieces
        double areaSteep = 0.0;
        double areaWater = 0.0; // of the liquids' pieces
        std::vector<Cluster> clusterList;
        std::vector<std::string> traceList; // first places: unbalanced borders, pinches, refused cuts, parted joins
        std::uint64_t coverCuts = 0;        // faces cut where a floor they are joined to lies over them within the step
        double coverArea = 0.0;             // sq yd so given way (the lower floor's, and buried ends)
        std::uint64_t borderWelds = 0;      // places moved onto another's within the snap, heights within the step
        std::uint64_t borderCuts = 0;       // region edges cut at another region's place
        std::uint64_t coverParts = 0;       // what the cover cut left touching the rest at points only: a region
        std::uint64_t coverDropped = 0;     // such a part under params.realArea inside the box: gone (PA.31)
        double coverDroppedArea = 0.0;      // sq yd of them
        std::uint64_t coverSlivers = 0;     // polygons the cut left thinner than the snap at a place: gone
        double coverSliverArea = 0.0;       // sq yd of them
        double coverSliverMax = 0.0;        // sq yd, the largest of them
        std::uint64_t coverSliverPairs = 0; // two that went for each other's corners: the larger stayed
        std::uint64_t pinchCutParts = 0;    // cut parts at a one-fan pinch: gone with the cover
        double pinchCutArea = 0.0;          // sq yd of them
        // per riser face of the tile's join rows whose floors end in pieces, and per pair of such pieces: a way
        // over shared borders at the riser, elsewhere in the tile, or cut by touch, overlap, gap (0 to 4); wide:
        // risers 0.5 yd and wider, pairs whose risers span 2 x margin
        std::uint64_t risersBy[5] = { 0, 0, 0, 0, 0 };
        std::uint64_t risersWideBy[5] = { 0, 0, 0, 0, 0 };
        std::uint64_t pairsBy[5] = { 0, 0, 0, 0, 0 };
        std::uint64_t pairsWideBy[5] = { 0, 0, 0, 0, 0 };
        // wide cut pairs: overlap to the margin, deeper; gap to params.gap, to the margin, wider; touch
        std::uint64_t pairsWideCutBins[6] = { 0, 0, 0, 0, 0, 0 };
        std::vector<std::string> cutList; // the widest cut pairs
        // part b (9) and the areas by cause it reports
        double areaRule6 = 0.0;         // sq yd of class none by rule 6 ("no way up"), inside the box
        double areaSteepLeft = 0.0;     // steep left out (--steep none)
        std::uint64_t piecesBefore = 0; // pieces and points before the margin
        std::uint64_t pointsBefore = 0;
        std::uint64_t straightChains = 0; // chains straightened within params.straighten(Steep)
        std::uint64_t straightKept = 0;   // chains kept within the snap: their piece failed the check
        double straightLost = 0.0;        // sq yd the straightening took from loops
        double straightGained = 0.0;      // and gave to them
        std::uint64_t marginPieces = 0;   // pieces the margin cut
        std::uint64_t marginParts = 0;    // the pieces they became
        double marginArea = 0.0;          // sq yd within the margin of an open border, gone
        double marginKeptArea = 0.0;      // within it, but also within the margin of another piece or the box: kept
        std::uint64_t marginRefused = 0;  // pieces left uncut: the cut failed the check
        // of them by the first fault: a loop of no area, a shared point, a double place, a crossing, a point
        // on a segment, a hole outside its outer loop or inside another
        std::uint64_t marginRefusedBy[6] = { 0, 0, 0, 0, 0, 0 };
        double marginRefusedArea = 0.0;       // what their cut would have taken
        std::uint64_t narrowPieces = 0;       // pieces gone whole under the margin
        double narrowArea = 0.0;              // sq yd of parts narrower than twice the margin, gone
        std::uint64_t joinsBefore = 0;        // join rows whose floors were one piece or shared a border before it
        std::uint64_t joinsAfter = 0;         // of them, floors still joined after it
        std::uint64_t joinsGone = 0;          // of them, a floor's face holds nothing that stays
        std::uint64_t joinsSplit = 0;         // of them, both floors stay but apart
        std::uint64_t marginWider = 0;        // pieces cut a lattice step wider after a cut that failed the check
        std::uint64_t marginSpared = 0;       // pieces cut with the floor round a fault of the cut left as it was
        std::uint64_t marginSparedPlaces = 0; // the faults
        double marginSparedArea = 0.0;        // sq yd within the margin left there
        std::uint64_t obstacleFaces = 0;      // faces of class none that cut a floor face (8, PA144 part a)
        std::uint64_t obstacleFloors = 0;     // floor faces they cut
        std::uint64_t obstacleGone = 0;       // of them, nothing is left
        double obstacleArea = 0.0;            // sq yd of floor under them, gone
        std::uint64_t passedFaces = 0;        // faces of class none a connection passes: no obstacle
        std::uint64_t headFaces = 0;          // floor and steep faces that cut a floor under them (8, PA144 part b)
        std::uint64_t headFloors = 0;         // floor faces they cut
        std::uint64_t headGone = 0;           // of them, nothing is left
        std::uint64_t headCrossCuts = 0;      // cuts where floor and ceiling cross: from the line where they meet
        double headArea = 0.0;                // sq yd of floor under them, gone
        double headTerrainArea = 0.0;         // of it, a model's floor under terrain (the upper wins)
        std::uint64_t overlapPoints = 0;      // points the bound after 10 gave a piece of its own (PA145)
        double overlapArea = 0.0;             // sq yd the pieces of those points overlap seen from above, kept
        double overlapUnlinked = 0.0;         // yd of links lost between pieces (as stage-check counts them)
        std::uint64_t overlapLinksLost = 0;   // links lost: edges of two places whose sides name other points
        double overlapX = 0.0;                // the first such point: x,
        double overlapY = 0.0;                // y
        double overlapZ = 0.0;                // and height
        std::uint64_t ceilingEdges = 0;       // open edges along a ceiling's cut: no margin (10)
        std::uint64_t waterFloorFaces = 0;    // floor faces a liquid's surface lies over (8, PA144 part c)
        std::uint64_t waterCutFaces = 0;      // liquid faces terrain lies over
        std::uint64_t waterGone = 0;          // of the two, nothing is left
        double waterFloorArea = 0.0;          // sq yd of floor under a liquid's surface, gone
        double waterTerrainArea = 0.0;        // sq yd of a liquid's surface under terrain, gone
        double waterKeptArea = 0.0;           // sq yd the two would take where a face of another level lies between
        // a place of the water cuts: sq yd of a kind (0 floor under a surface, 1 a liquid under terrain, 2 kept
        // under a layer between) in a square of 32 yd, its middle by area and the highest rise of the upper face
        struct WaterPlace
        {
            int kind = 0;
            double area = 0.0;
            double x = 0.0;
            double y = 0.0;
            double z = 0.0;
            double rise = 0.0;
        };
        std::vector<WaterPlace> waterPlaces; // the tile's largest three of each kind
        std::uint64_t steepPoints = 0;       // loop points of steep pieces
        std::uint64_t steepPlainEdges = 0;   // loop edges of steep pieces with a ground piece across
        double steepPlainLength = 0.0;       // yd seen from above
        double gapArea = 0.0;                // sq yd seen from above between the open edges of bridged gaps (4)
        double joinArea = 0.0;        // sq yd of the riser stretches of the tile's join rows, both floors in pieces
        std::uint64_t edgePoints = 0; // points of the stage on the tile's edge
        std::uint64_t edgeAcross = 0; // of them, per side, those a neighbour holds floor across (the digest)

        std::string Json() const;
    };

    struct Result
    {
        MeshStage::Stage stage;
        // per piece, loop and edge (from its point k to k + 1): SIDE_*
        std::vector<std::vector<std::vector<std::uint8_t>>> sides;
        Stats stats;
    };

    // The tile's pieces. Writes the header's params and its field report.
    void build(Input const& in, Result& out);

    // What stage 3 needs of a stage's loops, checked from the stage alone on the
    // lattice of step `half` and on the stored float32 points, which stage 3 turns
    // exactly (orient2d): a point the lattice puts beside a long segment can lie on
    // it or across it once rounded. Across pieces: two pieces that share points p
    // and q do not both lie on the left of p to q (stage 5 would hold that edge
    // twice where both triangulations take it)
    struct Check
    {
        std::uint64_t crossings = 0;               // two segments of a piece cross
        std::uint64_t onSegment = 0;               // a point of a piece strictly inside another of its segments
        std::uint64_t sharedPoints = 0;            // two loops of a piece share a point, or a loop has one twice
        std::uint64_t doublePlaces = 0;            // a place seen from above holds two points of a piece
        std::uint64_t nested = 0;                  // a hole lies outside its outer loop or inside another hole
        std::uint64_t overlapping = 0;             // two pieces both hold an edge on its left (see checkLoops)
        std::string first;                         // the first fault in words
        std::vector<std::array<double, 2>> places; // where the faults lie, seen from above

        bool Ok() const
        {
            return !crossings && !onSegment && !sharedPoints && !doublePlaces && !nested && !overlapping;
        }
    };

    Check checkLoops(MeshStage::Stage const& stage, double half);

    // The bound of 9's sharing by place, after step 10 (PA145): where two pieces share points p and q and both lie
    // on the left of p to q (checkLoops' overlapping), one of the two takes a point of its own at p, with the
    // pieces linked to it there by a border held both ways, never the other: only the borders between the two
    // sides at p are not linked. Into stats' overlap fields; the junction flags are recounted when a point moved
    void separateOverlaps(MeshStage::Stage& stage, Stats& stats);

    // --stage pieces: per tile of the list (stage file names' x, y),
    // <set>/faces/<name>.mface and <set>/classes/<name>.mclass of the tile and of
    // the tiles round it become <set>/pieces/<name>.mstage. One printed line per
    // tile; false where a tile's files are missing, refused or stale, or its loops
    // fail the check. At the end <set>/pieces-report.txt: the sums. The files hold
    // no times: two runs write the same bytes.
    bool runStage(std::string const& set, int map, std::vector<std::pair<int, int>> const& tiles, Params const& params,
                  double (*peakMegabytes)());
} // namespace MMAP::MeshPieces

#endif
