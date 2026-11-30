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

#ifndef _MESH_RULES_H
#define _MESH_RULES_H

#include <cstdint>
#include <utility>
#include <vector>
#include "Recast.h"

// The generator's own rules for what is floor and of which kind, on Recast's heightfields: the steep tag, the order
// of the area ids while a tile is rasterized, the ledge filter and the marked areas. One copy for the sub-tile build
// (MapBuilder.cpp) and for stage 1 of the staged build (MeshBorders.cpp). No game types, so that the stages'
// selftest (tests/mesh-borders-selftest.cpp) compiles them alone.
namespace MMAP::MeshRules
{
    // Detour's area ids (NavTerrain in MapDefines.h; MapBuilder.cpp asserts that they agree)
    inline constexpr unsigned char AREA_GROUND = 0x01;
    inline constexpr unsigned char AREA_MAGMA = 0x02;
    inline constexpr unsigned char AREA_SLIME = 0x04;
    inline constexpr unsigned char AREA_WATER = 0x08;
    inline constexpr unsigned char AREA_STEEP = 0x10;

    // Recast's span merge (rcAddSpan) keeps the higher area id where two surfaces meet within the climb height, so a
    // steep face rising no more than one step would tag the plain ground it meets and a bot's search, which refuses
    // the steep tag, would refuse the step. While a tile is rasterized every id is shifted one bit up and the steep
    // tag takes id 1, below plain ground (TrinityCore's order, ddcbc01a65): where a steep face and plain ground
    // share a cell, the cell stays plain ground; a face rising above one step keeps its tag. Liquids keep their order
    // against plain ground and win against steep ground. navArea maps the ids back before they become polygon flags.
    inline unsigned char rasterArea(unsigned char area)
    {
        return area == AREA_STEEP ? 1 : static_cast<unsigned char>(area << 1);
    }

    inline unsigned char navArea(unsigned char area)
    {
        return area == 1 ? AREA_STEEP : static_cast<unsigned char>(area >> 1);
    }

    enum class MarkedKind : std::uint8_t
    {
        Walkable, // ground, also where the slope rule drops the triangle, tags it steep or the ledge filter cuts it
        Blocked,  // no mesh
        Plain     // ground instead of the steep tag; ground the slope rule dropped stays dropped
    };

    // A marked area's shape (the generator's config adds its place and map: Config::MarkedArea)
    struct MarkedBox
    {
        MarkedKind kind = MarkedKind::Walkable;
        // world coordinates; with an outline, x and y are its bounds
        float minX = 0.0f, maxX = 0.0f, minY = 0.0f, maxY = 0.0f, minZ = 0.0f, maxZ = 0.0f;
        std::vector<std::pair<float, float>> outline; // world (x, y) corners; empty: the box alone

        bool Contains(float x, float y, float z) const;
    };

    // Where a heightfield's cells lie in the world. Recast's frame is (world y, world z, world x): a cell's x runs
    // along world y, its z along world x.
    struct CellFrame
    {
        // The sub-tile build: the heightfield's own origin and cell, in float as its tiles were always built
        float bmin[3] = { 0.0f, 0.0f, 0.0f };
        float cs = 0.0f;
        float ch = 0.0f;

        // Stage 1: the heightfield is a window on the map's grid, whose cell k begins at k * cellSize (floor k at
        // k * cellHeight). x0, z0 and y0 are the grid indices of the heightfield's cell (0, 0) and floor 0, so a
        // cell has the same centre from every window and every map tile.
        bool onGrid = false;
        double cellSize = 0.0;
        double cellHeight = 0.0;
        std::int64_t x0 = 0;
        std::int64_t z0 = 0;
        std::int64_t y0 = 0;

        static CellFrame Of(float const* bmin, float cs, float ch);

        // The world position of the centre of cell (x, z) at floor height `top` (cells)
        void Centre(int x, int z, int top, float& worldX, float& worldY, float& worldZ) const;
    };

    // The steep tag (mod-playerbots: bots take no path over a slope beyond `playerSlopeAngle` degrees): every
    // triangle the slope rule kept that is steeper gets AREA_STEEP.
    void modAlmostUnwalkableTriangles(float playerSlopeAngle, float const* verts, int const* tris, int nt,
                                      unsigned char* areas);

    // The source triangles whose centroid lies in a walkable area: they become ground before they are rasterized, also
    // where the slope rule dropped them or tagged them steep (Recast's marking after rasterization reaches only the
    // ground the slope rule kept).
    std::vector<int> walkableTriangles(std::vector<MarkedBox const*> const& areas, float const* verts, int const* tris,
                                       int nt);

    // The area holding a heightfield cell's centre and a floor `top` cells high; the last one if several do
    MarkedBox const* cellArea(std::vector<MarkedBox const*> const& areas, CellFrame const& frame, int x, int z,
                              int top);

    // Recast's ledge filter drops a span whose reachable neighbours' floors spread more than walkableClimb: a ramp
    // steeper than atan(walkableClimb * ch / (2 * cs)), 63.4 degrees along a grid axis at climb 4 (70.5 diagonally).
    // On a finer grid walkableClimb keeps its yards (a step stays a step) while the neighbours come closer, so the
    // slope check compares the floors one reference cell away (ledgeReach cells, pathing PA116): the same ramp passes
    // at every resolution. The drop check stays one cell away, so a span at a drop is cut over one cell's width.
    // Inside a walkable area the spans keep their area, so the area carries a ramp until neighbouring floors part by
    // more than walkableClimb (76 degrees along an axis at the reference resolution, steeper on a finer grid), where
    // the compact heightfield joins them no more.
    void filterLedgeSpans(rcContext* ctx, std::vector<MarkedBox const*> const& walkable, CellFrame const& frame,
                          int walkableHeight, int walkableClimb, int ledgeReach, rcHeightfield& hf);

    // Blocked and plain, cell by cell on the compact heightfield before the erosion, so they end at the area's edge and
    // the erosion keeps a bot's radius off a blocked edge: blocked takes every span (liquid too), plain turns the steep
    // tag into ground.
    void markCells(std::vector<MarkedBox const*> const& areas, CellFrame const& frame, rcCompactHeightfield& chf);

    // A floor above a liquid's surface is ground (pathing PA118). Recast's span merge (rcAddSpan) raises the new
    // span's top to the top of every span it touches before it compares the two tops, so a liquid's span added onto
    // a column of solid (a quay's wall, a bank that reaches down into the water) gave the liquid's id to the solid's
    // top, whatever its height over the surface. Stage 1 adds a liquid's span here instead: it merges with the same
    // spans as in Recast, and the merged span takes the liquid's id where the liquid's top is the merged top (the
    // higher id where another span's top is the same); where a span's top lies above the liquid's, the merged span
    // keeps that span's kind, and ground where a filter or the slope rule had left that top no floor (Recast's merge
    // made it walkable; only its kind changes). The sub-tile build keeps Recast's merge.
    enum class LiquidMerge : std::uint8_t
    {
        Alone,        // the liquid's span touches no other
        Surface,      // the liquid's top is the merged top
        UnderFloor,   // a floor above the surface keeps its kind
        UnderRemoved  // a top that was no floor becomes ground
    };

    // `stock` receives the id Recast's merge gives the span (flagMergeThr as the generator's: walkableClimb)
    bool addLiquidSpan(rcContext* ctx, rcHeightfield& hf, int x, int z, unsigned short smin, unsigned short smax,
                       unsigned char area, int flagMergeThr, LiquidMerge& merge, unsigned char& stock);

    // PA.1 at every cell size (stage 1's own rule, pathing PA121c2): a steep face that rises no more than one step is
    // a step, ground for a bot; one that rises above one step keeps the steep tag. The span merge's order
    // (rasterArea) frees only the cells a face shares with plain ground, so on fine cells a strip of steep cells was
    // left across a face lower than one step, a piece of its own that the bots' filter refuses. Here each steep span
    // of the compact heightfield is judged by the floors round it: the floors of another kind (ground, a liquid's
    // surface) that border the steep spans within `reach` links of it and lie across the face from it (within 60
    // degrees of its way downhill or uphill, so a floor sloping along the face does not pair with itself). The span
    // is a step where such a floor below it and one above it lie no more than walkableClimb apart (a lip between two
    // floors, each face of a staircase); where one of the two is missing (a bump on the ground, a face at a drop),
    // where the lowest and the highest of the face's spans and floors within that reach lie no more than
    // walkableClimb apart. A face rising above one step shows it from every one of its spans: `reach`
    // (stepFaceReach) covers a face of one step at the steep angle along the grid's diagonal, so within it the face
    // rises beyond walkableClimb or both of its floors are met. A face is judged by the floor cells it meets, whose
    // tops hold part of the face, so it is judged to within one cell's rise. Each span is judged on the tags as the
    // span merge left them (one pass). Only the tag changes: the spans, their links and the steep angle stay. The
    // sub-tile build keeps the span merge's tag.
    int stepFaceReach(int walkableClimb, double cellSize, double cellHeight, float steepSlopeAngle);

    class StepFaces
    {
    public:
        StepFaces(int walkableClimb, int reach) : m_climb(walkableClimb), m_reach(reach) {}

        // One steep span (index i of cell (x, z)): true where it is a step. lower and upper: the heights (cells)
        // that decided it.
        bool IsStep(rcCompactHeightfield const& chf, int x, int z, int i, int& lower, int& upper);

        // Every steep span of the cells [x0, x1) x [z0, z1) that is a step becomes ground, judged on the tags as
        // they were: the number of them; `kept` receives the number that keep the tag.
        std::uint64_t Free(rcCompactHeightfield& chf, int x0, int z0, int x1, int z1, std::uint64_t& kept);

    private:
        struct Node
        {
            int x;
            int z;
            int i;
            int depth;
        };

        // per span of the heightfield Free judges: the links through steep spans to the nearest floor of another
        // kind, up to the reach and two (a span with none within its reach is judged by its face's heights alone,
        // which only spread as the search goes on, so its search ends once they spread beyond walkableClimb)
        void Distances(rcCompactHeightfield const& chf);

        int m_climb;
        int m_reach;
        std::uint32_t m_stamp = 0;
        std::vector<std::uint32_t> m_seen;
        std::vector<Node> m_queue;
        std::vector<std::uint8_t> m_distance;
    };
}

#endif
