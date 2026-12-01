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

// The classes a face's slope cannot give (pathing PA142, PA.29 item 2): rules by what surrounds a face, each with a
// name, each face naming the rule that set its class. The stage reads the face files (MeshFaces.h) of a map tile and
// of the eight tiles round it and writes <set>/classes/<MMMXXYY>.mclass: per face of the tile's face file, in its
// order, the class the rules give (rcls), the rule, the patch, the user's mark (none until the marks table is read)
// and the final class (cls: the mark's where one hits, else rcls). Nothing is sampled or rasterized: the rules judge
// the faces' own corners. They name no place and no model; what they get wrong is the user's mark.
//
// The rules (each judges the face file's classes only, never another rule's result, so no face's class depends on
// the order of the faces or on the tile its neighbours are loaded in):
//
// Step (rule 5): a face that is steep or none by its slope (a stair's riser, a kerb, a threshold) joins two floors
//   that meet it at the same place. It becomes floor where
//   - two floor faces touch it or its run, the one above the other at the same place along the face (along its
//     level direction their stretches of contact overlap or end within the touch distance of each other, within
//     the face's own extent), the upper above the lower by no more than the step and by 0.02 yd at least. The
//     rise is measured between the two floors where they meet the face, not over the face: a riser that stands in
//     the ground is a step by what the ground leaves of it, and a floor that slopes along a wall's foot pairs
//     neither with itself nor with the floor it runs into;
//   - the face itself lies between the two floors at that place, a part of it above the lower one and a part
//     below the upper one (a wall's row far under a walk is no step of the walk's parapet, though its run
//     reaches up to it);
//   - and nothing higher than a step stands there: at one place at least of that stretch (looked at every 0.25 yd)
//     the surface the face belongs to (the face and the faces that look the same way and stand on it, one on
//     another) ends no higher than the step and the touch distance above the lower floor. Where it goes on higher
//     along the whole stretch the face is a wall's foot and stays as it is; a foot row under a door is a step.
//     A face of that surface (the faces that look the same way and touch one after another from the judged
//     face) stands on what lies under it where it starts no more than a step above the height reached and within
//     0.1 yd of it across the face: an opening lower than a step is no way through (a rail on posts over a kerb;
//     the wall's face beside a kerb, whose side edge leaves a rift under the wall).
//   A model's face of any height is judged, a terrain face only where it rises no more than the step along its
//   fall line (terrain is the hillside rule's). The run of a face: the faces that rise no more than the step along
//   their fall line and touch it one after another, each within the reach of it in plan view (a nosing's underside
//   and front between a riser and the tread above, the second row of a barrel's side); a run face's floors count
//   where it looks the same way as the judged face (within 60 degrees in plan view). Two faces touch where they
//   come within the touch distance of each other or cross. A face that looks down by more than params.down (from
//   straight up: an underside, an object's bottom) is never a step: it only carries a run. Today's second clause
//   holds for steep faces that rise no more than the step (a bump, a face at a drop): with floors at its foot
//   alone, at its top alone, or none, the face is a step where the lowest and the highest of its run and of the
//   floors within the reach (the one end's floor in place of that end) lie no more than the step apart.
// Hillside (rule 7): a steep terrain face is floor where floor terrain lies across two of its three edges (terrain
//   triangles that alternate between floor and steep along a hillside, PA.2). The whole-slope reading (PA.3's
//   cut-back) is counted, not applied: the connected steep terrain of the face, by the rise from the lowest to the
//   highest floor along its edges.
// Obstacle top (rule 6) comes with PA142b.
//
// A face too near a tile that is not loaded (params.guard) keeps its class and is counted unjudged: for Step every
// such face (a floor, a face of its run or a wall on the step may lie in that tile), for Hillside one with fewer
// than two floor edges. Beside the classes the stage keeps, for the rules that judge a floor by what leads to it
// (PA142b): every pair of floors a step joins with the two heights (Stats::joins), and the loaded floors as
// patches joined across shared edges (Stats::floorPatches). No game types: tests/mesh-classes-selftest.cpp
// compiles this with MeshFaces alone.
namespace MMAP::MeshClasses
{
    inline constexpr std::uint8_t RULE_UNCHANGED = 0;    // the class is the face file's, and so is the rule
    inline constexpr std::uint8_t RULE_STEP = 5;
    inline constexpr std::uint8_t RULE_OBSTACLE_TOP = 6; // PA142b
    inline constexpr std::uint8_t RULE_HILLSIDE = 7;

    inline constexpr std::uint16_t NO_MARK = 0xffffu;
    inline constexpr std::uint32_t NO_PATCH = 0xffffffffu;

    struct Params
    {
        float step = 1.07f;  // yd: today's climb height (PA.29: changed only by the user)
        float reach = 1.5f;  // yd, plan view: how far from a face its run and its floors count (today: about 1.5 yd)
        float touch = 0.05f; // yd: two faces this close touch (a riser standing on a tread without a shared edge)
        float guard = 12.0f; // yd: a face this near a tile that is not loaded may miss a face touching its run
        float down = 110.0f; // degrees from straight up: a face that leans further looks down and is never a step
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

        std::size_t Faces() const { return cls.size(); }
    };

    // Two floors a step joins: they meet the step face at the same place along it, the upper within the step above
    // the lower. A floor is named by its tile's face file (MeshFaces::terrainOwner(XX, YY)) and its face there.
    struct Join
    {
        std::uint32_t step = 0; // the step face, in the tile's own file
        std::uint32_t lowerTile = 0;
        std::uint32_t lowerFace = 0;
        std::uint32_t upperTile = 0;
        std::uint32_t upperFace = 0;
        std::uint32_t lowerPatch = NO_PATCH; // the two floors' patches: places in Stats::floorPatches
        std::uint32_t upperPatch = NO_PATCH;
        float lowerZ = 0.0f; // the two floors' heights at one place along the face where the step can be taken
        float upperZ = 0.0f;
    };

    // A floor patch: the loaded floor faces (floor by the face file) joined across shared edges
    struct FloorPatch
    {
        double area = 0.0; // plan view, square yd, of its loaded faces
        std::uint32_t faces = 0;
        bool cut = false; // it may go on in a tile that is not loaded
    };

    // What Step found at one face it judged (Input::trace): for a diagnosis; no rule and no file reads it
    struct StepTrace
    {
        std::uint32_t face = 0;
        std::uint8_t verdict = 0; // 0 not a step, 1 a step between two floors, 2 a step by the second clause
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

        std::uint64_t candidates = 0;   // faces Step judges: steep or none by slope, not looking down
        std::uint64_t stepCarriers = 0; // such faces that look down: never steps, they only carry a run
        std::uint64_t stepPair = 0;     // steps between two floors
        std::uint64_t stepBump = 0;     // steep faces by the second clause
        std::uint64_t stepNone = 0;     // steps that were none by slope
        std::uint64_t stepSteep = 0;    // and steep
        std::uint64_t stepUnjudged = 0; // candidates left as they are for a tile that is not loaded
        std::uint64_t stepPatches = 0;
        std::uint64_t stepRim = 0;      // of the unjudged: steps by what is loaded
        std::uint64_t stepSunk = 0;     // steps that rise more than the step themselves (risers standing in the ground)
        std::uint64_t stepFeet = 0;     // faces two floors meet as a step's do, left as they are: walls' feet
        // the faces between two floors by how far they lean from straight up: to 100, 110, 120 and 135 degrees
        // (params.down says which of them are steps), and their area in plan view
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
        std::vector<std::uint8_t> unjudged; // per face: 1 where a tile that is not loaded left it as it is

        std::vector<Join> joins;               // every pair of floors a step joins, in the order of the step faces
        std::vector<std::uint32_t> floorPatch; // per face of the tile: its floor patch, else NO_PATCH
        std::vector<FloorPatch> floorPatches;
        std::vector<StepTrace> trace; // Input::trace: one per face Step judged
    };

    struct Input
    {
        MeshFaces::FaceFile const* own = nullptr;
        // the face files of the tiles round it, in any order; a tile without faces is a file without faces
        std::vector<MeshFaces::FaceFile const*> around;
        bool whole = false; // nothing lies outside what is given (the selftest's reference)
        bool trace = false; // Stats::trace is filled
        Params params;
    };

    // The classes of in.own's faces. Writes faces, faceHash, classes, rules, params, loaded, marks and run into the
    // header's fields.
    void classify(Input const& in, Classes& out, Stats& stats);

    // 32-bit FNV-1a over the face file's class, rule and tris tables as stored (the hub's lib/face-marks.js faceHash)
    std::uint32_t faceHash(MeshFaces::FaceFile const& file);

    // <MMMXXYY>.mclass
    std::string fileName(int map, int tileX, int tileY);

    bool serialize(Classes const& file, std::vector<std::uint8_t>& bytes, std::string& error);

    // The file's bytes read back; false with `error` set, which begins with a code (truncated, trailing, bad-magic,
    // bad-version, bad-end, header, bad-class)
    bool parse(std::uint8_t const* data, std::size_t size, Classes& file, std::string& error);

    // Whether the classes were made from this face file: its face count, its hash and, where no rule set a class,
    // its class. `error` begins with "stale".
    bool matches(Classes const& file, MeshFaces::FaceFile const& faces, std::string& error);

    // --stage classes: per tile of the list (stage file names' x, y), <set>/faces/<name>.mface and the face files
    // of the tiles round it become <set>/classes/<name>.mclass. One printed line per tile; false where a tile's face
    // file is missing or refused.
    bool runStage(std::string const& set, int map, std::vector<std::pair<int, int>> const& tiles, Params const& params,
                  double (*peakMegabytes)());
}

#endif
