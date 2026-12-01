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
// Step (rule 5): a face that is steep or none by its slope and rises no more than the step along its fall line (a
//   stair's riser, a kerb, a threshold) joins the floors at its foot and at its top: it becomes floor where a floor
//   face in front of it (the side it looks at) touches it or its run at or below its top, another floor face behind
//   it touches at its top, and the upper one lies above the lower by no more than the step (and by 0.02 yd at
//   least). In front and behind are meant in plan view, past the face's own extent along the way it looks. Its run:
//   the faces of the same kind that touch it one after another, each within the reach of it in plan view (a nosing's
//   underside and front between a riser and the tread above). Two faces touch where they come within the touch
//   distance of each other or cross. A face that looks down by more than 10 degrees (an underside, an object's
//   bottom) is never a step: it only carries a run. Today's second clause holds for steep faces only (a bump, a face
//   at a drop): with a floor on one side alone, or none, the face is a step where the lowest and the highest of its
//   run and of the floors within the reach (the one side's floor in place of that end) lie no more than the step
//   apart.
// Hillside (rule 7): a steep terrain face is floor where floor terrain lies across two of its three edges (terrain
//   triangles that alternate between floor and steep along a hillside, PA.2). The whole-slope reading (PA.3's
//   cut-back) is counted, not applied: the connected steep terrain of the face, by the rise from the lowest to the
//   highest floor along its edges.
// Obstacle top (rule 6) comes with PA142b.
//
// A face too near a tile that is not loaded (params.guard) is judged only where more faces cannot change the result
// (a step between two floors, a hillside face with two floor edges); else it keeps its class and is counted
// unjudged. No game types: tests/mesh-classes-selftest.cpp compiles this with MeshFaces alone.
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

    struct Stats
    {
        // the tile's faces by origin (terrain, WMO, M2), the face file's class and the rules' class, and their area
        // in plan view (square yd)
        std::uint64_t faces[3][4][4] = {};
        double area[3][4][4] = {};
        std::uint64_t ruleFaces[8] = {};
        double ruleArea[8] = {};

        std::uint64_t candidates = 0;   // faces Step judges: steep or none by slope, rising no more than the step
        std::uint64_t stepCarriers = 0; // such faces that look down: never steps, they only carry a run
        std::uint64_t stepPair = 0;     // steps between two floors
        std::uint64_t stepBump = 0;     // steep faces by the second clause
        std::uint64_t stepNone = 0;     // steps that were none by slope
        std::uint64_t stepSteep = 0;    // and steep
        std::uint64_t stepUnjudged = 0; // candidates left as they are for a tile that is not loaded
        std::uint64_t stepPatches = 0;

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
    };

    struct Input
    {
        MeshFaces::FaceFile const* own = nullptr;
        // the face files of the tiles round it, in any order; a tile without faces is a file without faces
        std::vector<MeshFaces::FaceFile const*> around;
        bool whole = false; // nothing lies outside what is given (the selftest's reference)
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
