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

#include "CornerGround.h"
#include "gtest/gtest.h"

using Acore::CornerGround::KeepsMesh;

namespace
{
bool Floor()
{
    return true;
}

bool NoFloor()
{
    return false;
}

bool NotAsked()
{
    ADD_FAILURE() << "the floor under the mesh was asked for";
    return true;
}
}

// pathing-4 PF18: the inn of Kharanos at (-5600.8, -534.0): the mesh over the counter at 401.37, the counter's goods at
// 400.88, the canopy's top at 403.81, which the lookup finds
TEST(CornerGroundTest, ACanopyOverTheMeshIsNotItsFloor)
{
    EXPECT_TRUE(KeepsMesh(403.81f - 401.37f, Floor));
}

// A basin whose mesh is a surface under the only floor
TEST(CornerGroundTest, TheOnlyFloorIsTakenFromAbove)
{
    EXPECT_FALSE(KeepsMesh(-10.4f + 12.57f, NoFloor));
}

TEST(CornerGroundTest, OrdinaryCorrectionsAreTaken)
{
    for (float const above : {-4.0f, -1.5f, -0.5f, 0.0f, 0.5f, 1.25f, 1.5f})
        EXPECT_FALSE(KeepsMesh(above, NotAsked)) << above;
}

// pathing PA152: a pier's edge, the seabed under it
TEST(CornerGroundTest, AFloorFarBelowTheMeshIsNotItsFloor)
{
    EXPECT_TRUE(KeepsMesh(-5.0f, NotAsked));
}
