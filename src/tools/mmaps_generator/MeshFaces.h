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

#ifndef _MESH_FACES_H
#define _MESH_FACES_H

#include <cstdint>
#include <string>
#include <vector>
#include "MeshRules.h"

// The face file of a map tile (pathing PA140, PA.29): every source triangle the generator loads for the tile, with
// its corners, its origin (terrain; a placed WMO or M2 with its model's name, placement and group; a liquid with its
// kind), an identity that stays the same when the tile is generated again, its neighbours across its edges and its
// class by slope (floor, steep, none) or liquid. The later steps read it: marks by face, patch, placed model and
// model (PA141), classes by surroundings (PA142), faces merged into pieces (PA143), obstacles and shore lines
// (PA144). The format's description is the header comment of the hub's tools/nav/lib/mesh-face.js; this writer is
// built from it and refuses what that reader refuses (the reader's codes head each error). No game types: the
// loaders (TerrainBuilder.cpp) fill Source and Model, so tests/mesh-faces-selftest.cpp compiles this alone.
namespace MMAP::MeshFaces
{
    inline constexpr std::uint8_t ORIGIN_TERRAIN = 0;
    inline constexpr std::uint8_t ORIGIN_WMO = 1;
    inline constexpr std::uint8_t ORIGIN_M2 = 2;

    inline constexpr std::uint8_t CLASS_NONE = 0;
    inline constexpr std::uint8_t CLASS_STEEP = 1;
    inline constexpr std::uint8_t CLASS_FLOOR = 2;
    inline constexpr std::uint8_t CLASS_LIQUID = 3;

    inline constexpr std::uint8_t RULE_SLOPE = 0;
    inline constexpr std::uint8_t RULE_WALKABLE = 1; // a walkable marked area holds its centroid
    inline constexpr std::uint8_t RULE_PLAIN = 2;    // a plain marked area: steep became floor
    inline constexpr std::uint8_t RULE_BLOCKED = 3;  // a blocked marked area: none
    inline constexpr std::uint8_t RULE_LIQUID = 4;

    // a terrain face the loader drops because a liquid's surface lies above it: written for the shore line (PA144),
    // not in today's build
    inline constexpr std::uint8_t FLAG_UNDER_LIQUID = 1;

    inline constexpr std::uint16_t NO_MARK = 0xffffu;
    inline constexpr std::uint32_t EDGE_OPEN = 0xffffffffu;       // no face across the edge
    inline constexpr std::uint32_t EDGE_OTHER_TILE = 0xfffffffeu; // the face across it is in another tile's file
    inline constexpr std::uint32_t EDGE_SHARED = 0xfffffffdu;     // three or more faces share the edge
    // yd, along each axis: two faces join across an edge whose two ends lie this close (the points stay exact). The
    // terrain of two map tiles places a shared corner a float step apart (up to 0.002 yd at the map's far edge), so
    // exact points would leave every tile seam open; no real feature is this small.
    inline constexpr float EDGE_WELD = 0.005f;

    // Where a loaded triangle comes from (the loaders' MeshData holds one per triangle when it tracks them).
    // Terrain: owner = terrainOwner(XX, YY) of the map tile whose square it is, group = the chunk (0..255), index =
    // square * 4 + q for the solid (q in the loader's order TOP, RIGHT, LEFT, BOTTOM), square * 2 + j for the liquid
    // (j: TOP, BOTTOM). A model: owner = its place in the model table, group = the group's place in the model's
    // group list, index = the triangle's place in the group's collision triangles (or liquid triangles).
    struct Source
    {
        std::uint8_t origin = ORIGIN_TERRAIN;
        std::uint8_t surface = 0; // 0 solid, else the liquid's Detour id (water 8, magma 2, slime 4)
        std::uint32_t owner = 0;
        std::uint32_t group = 0;
        std::uint32_t index = 0;
    };

    inline std::uint32_t terrainOwner(int xx, int yy)
    {
        return (static_cast<std::uint32_t>(xx) << 8) | static_cast<std::uint32_t>(yy);
    }

    // A placed model
    struct Model
    {
        std::string name;
        std::uint32_t id = 0;    // the placement's id (ModelSpawn::ID)
        std::uint32_t adtId = 0;
        bool m2 = false;
        // world x, y, z of the placement's origin, its rotation x, y, z in degrees as spawned, its scale
        float place[7] = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f };
        std::vector<std::uint32_t> groupWmo;  // per group, in the model's order: the group's WMO id
        std::vector<std::uint32_t> groupMogp; // and its MOGP flags
    };

    // The squares and triangles the terrain loader drops for the tile itself, by cause (triangles)
    struct Drops
    {
        std::uint64_t holes = 0;              // terrain in a hole
        std::uint64_t darkWater = 0;          // terrain and liquid under dark water
        std::uint64_t underLiquid = 0;        // terrain under a liquid's surface (written, FLAG_UNDER_LIQUID)
        std::uint64_t liquidNoHeight = 0;     // liquid without a valid height
        std::uint64_t liquidUnderTerrain = 0; // liquid under the terrain
    };

    struct Params
    {
        float steepAngle = 50.0f; // degrees: steeper floor is steep (MeshRules::modAlmostUnwalkableTriangles)
        float noneAngle = 60.0f;  // degrees: steeper is none (rcClearUnwalkableTriangles), so is every face looking down
    };

    // The class and rule of each triangle of a solid list (Recast's frame: world y, z, x, as MeshData holds it), by
    // the calls today's build makes (rcClearUnwalkableTriangles, MeshRules::modAlmostUnwalkableTriangles,
    // MeshRules::walkableTriangles), then the last plain or blocked area holding the centroid (MeshRules::cellArea's
    // order): plain turns steep into floor, blocked makes none. mark: the area's place in `marked`, else NO_MARK.
    void classifySolid(float const* verts, int vertCount, int const* tris, int triCount,
                       std::vector<MeshRules::MarkedBox const*> const& marked, Params const& params, std::uint8_t* cls,
                       std::uint8_t* rule, std::uint16_t* mark);

    // A liquid list: liquid, or none where a blocked area holds the centroid
    void classifyLiquid(float const* verts, int const* tris, int triCount,
                        std::vector<MeshRules::MarkedBox const*> const& marked, std::uint8_t* cls, std::uint8_t* rule,
                        std::uint16_t* mark);

    // Today's areas of a solid list as stage 1 sets them before its cell rules (MeshBorders.cpp): AREA_GROUND,
    // AREA_STEEP or RC_NULL_AREA
    std::vector<unsigned char> todaysAreas(float const* verts, int vertCount, int const* tris, int triCount,
                                           std::vector<MeshRules::MarkedBox const*> const& marked,
                                           Params const& params);

    // The faces whose class does not follow from today's areas: rules slope and walkable the same class (floor is
    // ground), plain where today's is not steep, blocked never
    std::uint64_t differences(std::vector<unsigned char> const& areas, std::uint8_t const* cls, std::uint8_t const* rule,
                              int triCount);

    // A face file in memory: what the file holds
    struct FaceFile
    {
        int map = 0;
        int tileX = 0; // XX = floor(32 - world x / 533.33)
        int tileY = 0; // YY = floor(32 - world y / 533.33)
        // the header's fields after format, version, frame, winding, map and tile: ",\"name\":json,..." as written
        std::string fields;

        std::vector<float> points;        // world x, y, z per point, welded: one point per exact position
        std::vector<std::uint32_t> tris;  // three point indices per face
        std::vector<std::uint8_t> origin; // per face: ORIGIN_*
        std::vector<std::uint8_t> surface;
        std::vector<std::uint8_t> cls;
        std::vector<std::uint8_t> rule;
        std::vector<std::uint8_t> flags;
        std::vector<std::uint16_t> mark;
        std::vector<std::uint32_t> owner; // terrain: terrainOwner; a model: its place in `models`
        std::vector<std::uint32_t> group;
        std::vector<std::uint32_t> index;
        std::vector<std::uint32_t> neighbour; // per face and edge i (corner i to i + 1): a face or EDGE_*
        std::vector<Model> models;

        std::size_t Faces() const { return origin.size(); }
    };

    // One tile's input: the window's triangles (the tile and a margin round it) in Recast's frame, each list with its
    // sources. hidden: the terrain the loader drops under a liquid's surface.
    struct TileInput
    {
        int map = 0;
        int tileX = 0; // XX
        int tileY = 0; // YY
        float const* solidVerts = nullptr;
        int solidVertCount = 0;
        int const* solidTris = nullptr;
        int solidTriCount = 0;
        Source const* solidSource = nullptr;
        float const* hiddenVerts = nullptr;
        int hiddenVertCount = 0;
        int const* hiddenTris = nullptr;
        int hiddenTriCount = 0;
        Source const* hiddenSource = nullptr;
        float const* liquidVerts = nullptr;
        int const* liquidTris = nullptr;
        unsigned char const* liquidAreas = nullptr;
        int liquidTriCount = 0;
        Source const* liquidSource = nullptr;
        std::vector<Model> const* models = nullptr;
        std::vector<MeshRules::MarkedBox const*> marked; // in range of the window
        std::vector<std::string> markedPlace;            // per marked area: its place's name
        Params params;
        std::string runExtra; // the caller's members of the header's run: ",\"name\":json,..." or empty
    };

    struct TileStats
    {
        std::uint64_t faces[3][4] = {}; // by origin and class
        std::uint64_t hidden = 0;       // faces with FLAG_UNDER_LIQUID
        std::uint64_t differences = 0;  // the window's solid faces whose class is not today's (must be 0)
        std::uint64_t points = 0;
        std::uint64_t sharedEdges = 0;  // edges three or more faces share
    };

    // The tile's faces: those whose centroid (x, y) lies in the tile, so every face lies in exactly one tile; the
    // window's other faces are classified and joined as neighbours, then dropped. Writes params, marked and
    // run { window, faces, points, sharedEdges, check, then in.runExtra } into the header's fields.
    void buildTile(TileInput const& in, FaceFile& out, TileStats& stats);

    // <MMMXXYY>.mface
    std::string fileName(int map, int tileX, int tileY);

    bool serialize(FaceFile const& file, std::vector<std::uint8_t>& bytes, std::string& error);

    bool writeFile(std::string const& path, FaceFile const& file, std::string& error);

    // The file's bytes read back as the hub's reader reads them; false with `error` set, which begins with the
    // reader's code (truncated, trailing, bad-magic, bad-version, bad-end, header, bad-point, bad-index, bad-class);
    // of the header it checks the fixed fields and that its brackets close (the hub's reader parses the JSON)
    bool parse(std::uint8_t const* data, std::size_t size, FaceFile& file, std::string& error);
}

#endif
