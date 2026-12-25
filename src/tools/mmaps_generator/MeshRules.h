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

// The generator's own rules for what is floor and of which kind: the steep tag and the marked areas. No game types, so
// that the face stage's selftest (tests/mesh-faces-selftest.cpp) compiles them alone.
namespace MMAP::MeshRules
{
    // Detour's area ids (NavTerrain in MapDefines.h; MapBuilder.cpp asserts that they agree)
    inline constexpr unsigned char AREA_GROUND = 0x01;
    inline constexpr unsigned char AREA_MAGMA = 0x02;
    inline constexpr unsigned char AREA_SLIME = 0x04;
    inline constexpr unsigned char AREA_WATER = 0x08;
    inline constexpr unsigned char AREA_STEEP = 0x10;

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

    // The steep tag (mod-playerbots: bots take no path over a slope beyond `playerSlopeAngle` degrees): every
    // triangle the slope rule kept that is steeper gets AREA_STEEP.
    void modAlmostUnwalkableTriangles(float playerSlopeAngle, float const* verts, int const* tris, int nt,
                                      unsigned char* areas);

    // The source triangles whose centroid lies in a walkable area: they become ground before they are rasterized, also
    // where the slope rule dropped them or tagged them steep (Recast's marking after rasterization reaches only the
    // ground the slope rule kept).
    std::vector<int> walkableTriangles(std::vector<MarkedBox const*> const& areas, float const* verts, int const* tris,
                                       int nt);

    // How many links (cells) from a steep span a face one step high at the steep angle reaches, along the grid's
    // diagonal, with two links for the heights' rounding: the margin a tile's window needs.
    int stepFaceReach(int walkableClimb, double cellSize, double cellHeight, float steepSlopeAngle);
}

#endif
