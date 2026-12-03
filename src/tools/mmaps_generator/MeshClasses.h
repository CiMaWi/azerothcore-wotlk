/*
 * This file is part of the AzerothCore Project. See AUTHORS file for Copyright information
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

#ifndef _MESH_CLASSES_H
#define _MESH_CLASSES_H

#include <cstdint>
#include <string>
#include <utility>
#include <vector>
#include "MeshFaces.h"

// The classes a face's slope cannot give (pathing PA142, PA.29 item 2, PA.31): one question, where a bot may step
// up. The stage reads the face files (MeshFaces.h) of a map tile and of the eight tiles round it, with their marks
// tables, and writes <set>/classes/<MMMXXYY>.mclass: per face of the tile's face file, in its order, the class the
// rules give (rcls), the rule, the floor patch, the user's mark and the final class (cls: the mark's where one hits,
// else rcls), with accepted stair fronts classified as floor and no exported joins. Nothing is sampled or
// rasterized: the rules judge the faces' own corners. They name no place and no model; what they get wrong is the
// user's mark. Each pass collects its verdicts before any is written and reads the face file's classes and the
// passes before it only, so no class depends on the order of the faces or of the files.
//
// 0. Objects. A face of a placed M2 is an object's, unless the marks table of a loaded tile holds a floor mark of
//    scope placed or model on a face of that placement (a placement is a model's name and its placement id, in
//    whatever tile's file its faces lie): a model the user marks floor counts as a building.
// 1. Patches. The floors by the face file (class floor, solid) and the faces Hillside frees, joined where they
//    come within params.gap of each other in space (a shared edge, a touch, a crossing, a gap). An object's faces
//    make patches of their own, a placement at a time: they join neither another placement's nor any other floor.
//    The terrain's floor under a liquid's surface (the face file's flag) is floor here too: the ground runs on
//    under the water, and a rock it runs onto is held. Step and Hillside do not look at it, as built.
// 2. Step's pairing. A face that is steep or none by its slope (a stair's riser, a kerb, a threshold) is a riser
//    where
//    - two floor faces touch it or its run, the one above the other at the same place along the face (along its
//      level direction their stretches of contact overlap or end within the touch distance of each other, within
//      the face's own extent), the upper above the lower by no more than the step and by 0.02 yd at least. The
//      rise is measured between the two floors where they meet the face, not over the face: a riser that stands in
//      the ground is a step by what the ground leaves of it, and a floor that slopes along a wall's foot pairs
//      neither with itself nor with the floor it runs into;
//    - the face itself lies between the two floors at that place, a part of it above the lower one and a part
//      below the upper one (a wall's row far under a walk is no step of the walk's parapet, though its run
//      reaches up to it);
//    - and nothing higher than a step stands there: at one place at least of that stretch (looked at every 0.25 yd)
//      the surface the face belongs to (the face and the faces that look the same way and stand on it, one on
//      another) ends no higher than the step and the touch distance above the lower floor. Where it goes on higher
//      along the whole stretch the face is a wall's foot; a foot row under a door is a riser. A face of that
//      surface stands on what lies under it where it starts no more than a step above the height reached and within
//      0.1 yd of it across the face: an opening lower than a step is no way through.
//    A model's face of any height is judged, a terrain face only where it rises no more than the step along its
//    fall line. The run of a face: the faces that rise no more than the step along their fall line and touch it one
//    after another, each within the reach of it in plan view (a nosing's underside and front between a riser and
//    the tread above); a run face's floors count where it looks the same way as the judged face (within 60 degrees
//    in plan view). A face that looks down by more than params.down is never a riser: it only carries a run.
//    No step touches an object: an object's face is no riser, no face of a run and no floor to a riser; it only
//    stands on a step as a wall does. A face Hillside frees is no riser either. The result is rows (a riser, the
//    lower floor, the upper floor, the stretch along the riser where both meet it and their heights at its two
//    ends), used internally to recognize stairs; an accepted riser becomes floor (rule 5).
// 3. Real floors. A patch that is no object's, of params.realArea in plan view at least, with a place
//    params.realWidth wide: a face's incentre, a corner or the middle of an edge that lies half that width or more
//    from every border edge of the patch (an edge with no face of the patch across it), in plan view, among the
//    edges within a step of its height.
// 4. Held. A patch is held when it is a real floor, when it holds a face Hillside frees, or when a held patch
//    reaches it by a step down (a row of pass 2 from the held patch as the upper floor). An object's patch is held
//    only where a held floor that is no object's comes within params.gap of it in space (level, through it, across
//    the gap); it holds nothing else.
// 5. Classes. A floor patch that is not held is none (rule 6, "no way up"). Every other face keeps the face
//    file's class. A riser becomes floor where its upper patch is held. The exported join table stays empty.
// Hillside (rule 7), as built: a steep terrain face is floor where floor terrain lies across two of its three edges
//   (terrain triangles that alternate between floor and steep along a hillside, PA.2). The whole-slope reading
//   (PA.3's cut-back) is counted, not applied.
// Marks: a face a mark hits takes the mark's class as its final class (floor or none); rcls, the patches and the
//   joins stay the rules'.
//
// At a tile that is not loaded every bias keeps floor (PA.13). A riser within params.guard of it stays unjudged (a
// floor, a face of its run or a wall on the step may lie in that tile). A patch with a face within the guard, the
// reach and the touch distance of it (it may go on there, or the step that holds it may lie there), a floor of an
// unjudged riser and the patches of an object's placement within the guard (its mark may lie there) are held by the
// rim: they stay floor, hold what they reach, and their faces are counted unjudged, as are the risers whose joins
// hang on them. The risers of the files round the tile are judged where a patch that needs holding lies within
// their reach, so that a stair is held across a tile's edge. No game types: tests/mesh-classes-selftest.cpp
// compiles this with MeshFaces alone.
namespace MMAP::MeshClasses
{
    inline constexpr std::uint8_t RULE_UNCHANGED = 0; // the class is the face file's, and so is the rule
    inline constexpr std::uint8_t RULE_STEP = 5; // an accepted stair front is walkable
    inline constexpr std::uint8_t RULE_NO_WAY_UP = 6; // a floor patch that is not held
    inline constexpr std::uint8_t RULE_HILLSIDE = 7;

    inline constexpr std::uint16_t NO_MARK = 0xffffu;
    inline constexpr std::uint32_t NO_PATCH = 0xffffffffu;

    // a marks table's scopes (the hub's lib/face-marks.js SCOPES)
    inline constexpr std::uint8_t SCOPE_FACE = 0;
    inline constexpr std::uint8_t SCOPE_PATCH = 1;
    inline constexpr std::uint8_t SCOPE_PLACED = 2;
    inline constexpr std::uint8_t SCOPE_MODEL = 3;

    inline constexpr std::uint8_t HELD_NOT = 0;
    inline constexpr std::uint8_t HELD = 1;        // a real floor, or what one reaches
    inline constexpr std::uint8_t HELD_BY_RIM = 2; // only for a tile that is not loaded: unjudged

    struct Params
    {
        float step = 1.07f;  // yd: today's climb height (PA.29: changed only by the user)
        float reach = 1.5f;  // yd, plan view: how far from a face its run and its floors count (today: about 1.5 yd)
        float touch = 0.05f; // yd: two faces this close touch (a riser standing on a tread without a shared edge)
        float guard = 12.0f; // yd: a face this near a tile that is not loaded may miss a face touching its run
        float down = 110.0f; // degrees from straight up: a face that leans further looks down and is never a step
        float gap = 0.3f;    // yd, in space: floors this close are one patch; a floor this near an object's holds it
        float realArea = 4.0f;   // sq yd, plan view: a real floor is a patch of this size at least (PA.31)
        float realWidth = 1.06f; // yd: with a place this wide (a bot's two margins)
    };

    // A place where a step leads from one floor to another: the two floors meet the riser along the same stretch,
    // the upper within the step above the lower. A floor is named by its tile's face file
    // (MeshFaces::terrainOwner(XX, YY)) and its face there. The file's row, in this order (52 bytes).
    struct Join
    {
        std::uint32_t riser = 0; // the riser's face, in the tile's own file
        std::uint32_t lowerOwner = 0;
        std::uint32_t lowerFace = 0;
        std::uint32_t upperOwner = 0;
        std::uint32_t upperFace = 0;
        // the stretch's two ends along the riser (world yd, at the riser's top there), and the two floors' heights
        // at them. The stretch is where both floors meet the riser a step apart; it is not narrowed to where
        // nothing stands on the riser (one place of it at least is free)
        float x0 = 0.0f;
        float y0 = 0.0f;
        float x1 = 0.0f;
        float y1 = 0.0f;
        float lowerZ0 = 0.0f;
        float upperZ0 = 0.0f;
        float lowerZ1 = 0.0f;
        float upperZ1 = 0.0f;
    };

    // A classes file in memory: what the file holds, per face of the tile's face file
    struct Classes
    {
        int map = 0;
        int tileX = 0;
        int tileY = 0;
        std::uint32_t faceHash = 0; // faceHash of the face file the classes were made from
        // the header's fields after format, version, map and tile: ",\"name\":json,..." as written
        std::string fields;

        std::vector<std::uint8_t> cls;    // the final class (MeshFaces::CLASS_*)
        std::vector<std::uint8_t> rcls;   // the class the rules give
        std::vector<std::uint8_t> rule;   // RULE_*
        std::vector<std::uint16_t> mark;  // the winning mark's place in the tile's marks table, else NO_MARK
        std::vector<std::uint32_t> patch; // the face's patch in this file, else NO_PATCH
        // the kept joins of the tile's risers, sorted by riser, lower owner and face, upper owner and face, x0, y0
        std::vector<Join> joins;

        std::size_t Faces() const { return cls.size(); }
    };

    // A row of Step's pairing at one of the tile's own risers, and what the rules made of it
    struct Paired
    {
        Join join;
        std::uint32_t lowerPatch = NO_PATCH; // the two floors' patches: places in Stats::floorPatches
        std::uint32_t upperPatch = NO_PATCH;
        bool kept = false; // the upper patch is held: the row is one of Classes::joins
        bool rim = false;  // kept by a patch held by the rim only
    };

    // A floor patch (pass 1) of the loaded faces
    struct FloorPatch
    {
        double area = 0.0; // plan view, square yd, of its loaded faces
        std::uint32_t faces = 0;
        bool object = false;   // a placed M2's that the user did not mark floor
        bool hillside = false; // it holds a face Hillside frees: held ground
        bool cut = false;      // a face of it lies within the gap of a tile that is not loaded: it may go on there
        // held by the rim where nothing else holds it: cut, a face within the guard, the reach and the touch
        // distance of a tile that is not loaded, a floor of an unjudged riser, an object's whose placement lies
        // within the guard
        bool rim = false;
        // pass 3: of a real floor's size with a place of its width; an object's patch too (the report's listing
        // reads it as a building's)
        bool sized = false;
        bool real = false; // pass 3: sized and no object's
        std::uint8_t held = HELD_NOT; // pass 4: HELD_*
    };

    // A tile's marks table (<set>/marks/<MMMXXYY>.mmark of the hub's lib/face-marks.js) without its JSON trailer
    struct MarkTable
    {
        std::uint32_t faces = 0; // the face count and faceHash of the face file it was made from
        std::uint32_t hash = 0;
        std::vector<std::uint32_t> face; // rising
        std::vector<std::uint16_t> mark; // the winning mark's place in the trailer's list
        std::vector<std::uint8_t> cls;   // MeshFaces::CLASS_NONE or CLASS_FLOOR
        std::vector<std::uint8_t> scope; // SCOPE_*
    };

    // A placed M2 with steps the rules refuse because they touch it (its faces as risers or as floors) and that
    // would be steps were it a building's: the known risk of PA.31, for the stage's report. No class and no join
    // reads it.
    struct ObjectSteps
    {
        std::string name;        // the model
        std::uint32_t id = 0;    // the placement
        float place[3] = {};     // its origin (world yd)
        std::uint32_t risers = 0; // the faces with such a row
        std::uint32_t rows = 0;
        // the held floors those rows hang together with (floors one of which runs onto the other count once), in
        // the group of rows with the most of them, and the two largest of them (sq yd in plan view, of what is
        // loaded)
        std::uint32_t joined = 0;
        double heldArea[2] = {};
        double carried = 0.0; // sq yd of the placement's own floor that is none and that those rows lead to
    };

    // What Step found at one face it judged (Input::trace): for a diagnosis; no rule and no file reads it
    struct StepTrace
    {
        std::uint32_t face = 0;
        std::uint8_t verdict = 0; // 0 no riser, 1 a riser between two floors
        // not between two floors: 0 no two floors meet the face a step apart at one place, 1 they do but the face
        // does not lie between them there, 2 something higher than a step stands on it wherever they do
        std::uint8_t why = 0;
        bool applies = false; // it does not look down beyond params.down
        bool rim = false;     // unjudged for a tile that is not loaded
        // One place along the face (the first where it joins two floors, else the last where something stood on
        // it, else the last where it did not lie between two floors): the two floors' heights there, the face's
        // own top and bottom there, the height at which the surface ends there, the same with faces counted that
        // stand up to 0.5 yd back, and how far the face's highest corner lies over the lower floor of that place
        float along = 0.0f;
        float lowerZ = 0.0f;
        float upperZ = 0.0f;
        float top = 0.0f;
        float bottom = 0.0f;
        float end = 0.0f;
        float endWide = 0.0f;
        float over = 0.0f;
    };

    struct Stats
    {
        // the tile's faces by origin (terrain, WMO, M2), the face file's class and the rules' class, and their area
        // in plan view (square yd)
        std::uint64_t faces[3][4][4] = {};
        double area[3][4][4] = {};
        std::uint64_t ruleFaces[8] = {};
        double ruleArea[8] = {};

        std::uint64_t candidates = 0;   // the tile's faces Step judges: steep or none by slope, not looking down
        std::uint64_t stepCarriers = 0; // such faces that look down: never risers, they only carry a run
        std::uint64_t stepPair = 0;     // the tile's risers: faces with a row of the pairing
        std::uint64_t stepUnjudged = 0; // candidates left unjudged for a tile that is not loaded
        std::uint64_t stepRim = 0;      // of the unjudged: risers by what is loaded
        std::uint64_t stepSunk = 0;     // risers that rise more than the step themselves (standing in the ground)
        std::uint64_t stepFeet = 0;     // faces two floors meet as a riser's do, with something on them: walls' feet
        std::uint64_t stepAround = 0;   // risers of the files round the tile that were judged for what they hold
        // the faces between two floors by how far they lean from straight up: to 100, 110, 120 and 135 degrees
        // (params.down says which of them are risers), and their area in plan view
        std::uint64_t leanSteps[4] = {};
        double leanArea[4] = {};

        std::uint64_t steepTerrain[4] = {}; // the steep terrain faces by their floor edges (0 to 3)
        double steepTerrainArea[4] = {};
        std::uint64_t hillside = 0;
        std::uint64_t hillsideUnjudged = 0;
        std::uint64_t hillsidePatches = 0;
        std::uint64_t offLattice = 0; // terrain faces with a corner off the terrain's lattice: not judged
        // the hillside faces by the whole-slope reading: the slope rises no more than the step, more, or is cut by a
        // tile that is not loaded
        std::uint64_t slopeFaces[3] = {};
        double slopeArea[3] = {};

        std::uint64_t degenerate = 0; // faces without an area: never judged, never a floor to another face
        // per face: 1 where a tile that is not loaded left it as it is (a riser within the guard, a floor held by
        // the rim, a riser whose join hangs on such a floor)
        std::vector<std::uint8_t> unjudged;

        // the patches with a face in the tile's file: all, the real floors, those held (real ones too), those held
        // by the rim only, those not held (rule 6); and the objects' among the last three
        std::uint64_t patchesOwn = 0;
        std::uint64_t patchesReal = 0;
        std::uint64_t patchesHeld = 0;
        std::uint64_t patchesRim = 0;
        std::uint64_t patchesNone = 0;
        std::uint64_t objectsHeld = 0;
        std::uint64_t objectsRim = 0;
        std::uint64_t objectsNone = 0;
        std::uint64_t rimFaces = 0;     // the tile's floor faces held by the rim only (unjudged)
        std::uint64_t joinsKept = 0;    // rows of the pairing whose upper patch is held
        std::uint64_t joinsRefused = 0; // and whose upper patch is not: no step
        std::uint64_t joinsRim = 0;     // of the kept: by a patch held by the rim only
        std::uint64_t markedFaces = 0;  // the tile's faces a mark hits
        std::uint64_t markedFloor = 0;  // the loaded placements of M2s the user marks floor: buildings

        // the report's listing: the faces judged for it, the rows found that touch an object, those of them that
        // would be steps were the objects buildings', the placements with a face in the tile that have such rows
        // (by name and id), and the seconds it took
        std::uint64_t objectJudged = 0;
        std::uint64_t objectRows = 0;
        std::uint64_t objectRowsWould = 0;
        std::vector<ObjectSteps> objectSteps;
        double listSeconds = 0.0;

        std::vector<Paired> pairs; // every row of the pairing at the tile's risers, in the order of Classes::joins
        std::vector<std::uint32_t> floorPatch; // per face of the tile: its floor patch, else NO_PATCH
        std::vector<FloorPatch> floorPatches;  // the patches of everything loaded; the tile's own first
        std::vector<StepTrace> trace; // Input::trace: one per face of the tile Step judged
    };

    struct Input
    {
        MeshFaces::FaceFile const* own = nullptr;
        // the face files of the tiles round it, in any order; a tile without faces is a file without faces
        std::vector<MeshFaces::FaceFile const*> around;
        MarkTable const* marks = nullptr; // the tile's marks table, where it has one
        // the marks tables of the files in `around`, in its order (nullptr, or shorter: no table)
        std::vector<MarkTable const*> aroundMarks;
        bool whole = false; // nothing lies outside what is given (the selftest's reference)
        bool trace = false; // Stats::trace is filled
        Params params;
    };

    // The classes of in.own's faces. Writes faces, faceHash, classes, rules, params, loaded, marks, patches, joins
    // and run into the header's fields.
    void classify(Input const& in, Classes& out, Stats& stats);

    // 32-bit FNV-1a over the face file's class, rule and tris tables as stored (the hub's lib/face-marks.js faceHash)
    std::uint32_t faceHash(MeshFaces::FaceFile const& file);

    // <MMMXXYY>.mclass
    std::string fileName(int map, int tileX, int tileY);

    bool serialize(Classes const& file, std::vector<std::uint8_t>& bytes, std::string& error);

    // The file's bytes read back; false with `error` set, which begins with a code (truncated, trailing, bad-magic,
    // bad-version, bad-end, header, bad-class, bad-join: a riser that is no face of the file, a number that is none,
    // rows that do not rise by riser, lower floor, upper floor and place)
    bool parse(std::uint8_t const* data, std::size_t size, Classes& file, std::string& error);

    // Whether the classes were made from this face file: its face count, its hash and, where no rule set a class,
    // its class. `error` begins with "stale".
    bool matches(Classes const& file, MeshFaces::FaceFile const& faces, std::string& error);

    // A marks table's bytes (version 2: each entry names its mark's scope) read without the JSON trailer; false
    // with `error` set, which begins with the hub reader's code (truncated, trailing, bad-magic, bad-version,
    // bad-end, bad-order, bad-class). The generator never writes a mark.
    bool parseMarks(std::uint8_t const* data, std::size_t size, MarkTable& table, std::string& error);

    // Whether the table was made from this face file: its face count and its hash. `error` begins with "stale".
    bool marksMatch(MarkTable const& table, MeshFaces::FaceFile const& faces, std::string& error);

    // --stage classes: per tile of the list (stage file names' x, y), <set>/faces/<name>.mface and the face files
    // of the tiles round it, each with its marks table <set>/marks/<name>.mmark where the set holds one, become
    // <set>/classes/<name>.mclass. One printed line per tile; false where a tile's face file is missing or refused,
    // or a marks table it loads is refused or another face file's. At the end <set>/classes-report.txt: the counts,
    // per model what rule 6 takes, the placed objects whose refused steps would be steps were they buildings'.
    bool runStage(std::string const& set, int map, std::vector<std::pair<int, int>> const& tiles, Params const& params,
                  double (*peakMegabytes)());
}

#endif
