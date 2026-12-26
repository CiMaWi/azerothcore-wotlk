/*
 * This file is part of the AzerothCore Project. See AUTHORS file for Copyright information
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT
 * ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS
 * FOR A PARTICULAR PURPOSE. See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with this program. If not, see <http://www.gnu.org/licenses/>.
 */

#include "DBCStores.h"
#include "IntegrationTestFixture.h"

// A pet is at most a person's height (times its scale), whatever its model says.
namespace
{
constexpr uint32 TALL_DISPLAY_ID = 990101;
constexpr uint32 SHORT_DISPLAY_ID = 990102;
constexpr float TALL_HEIGHT = 7.0f;
constexpr float SHORT_HEIGHT = 1.1f;

void SetModel(uint32 displayId, float height)
{
    auto* modelData = new CreatureModelDataEntry{};
    modelData->Id = displayId;
    modelData->Scale = 1.0f;
    modelData->CollisionWidth = 1.0f;
    modelData->CollisionHeight = height;
    sCreatureModelDataStore.SetEntry(displayId, modelData);

    auto* displayInfo = new CreatureDisplayInfoEntry{};
    displayInfo->Displayid = displayId;
    displayInfo->ModelId = displayId;
    displayInfo->scale = 1.0f;
    sCreatureDisplayInfoStore.SetEntry(displayId, displayInfo);
}

class PetCollisionHeightTest : public IntegrationTestFixture
{
protected:
    static void SetUpTestSuite()
    {
        SetModel(TALL_DISPLAY_ID, TALL_HEIGHT);
        SetModel(SHORT_DISPLAY_ID, SHORT_HEIGHT);
    }

    static void TearDownTestSuite()
    {
        for (uint32 displayId : { TALL_DISPLAY_ID, SHORT_DISPLAY_ID })
        {
            sCreatureDisplayInfoStore.SetEntry(displayId, nullptr);
            sCreatureModelDataStore.SetEntry(displayId, nullptr);
        }
    }

    TestCreature* CreateModelled(ObjectGuid::LowType guidLow, uint32 displayId, bool pet)
    {
        TestCreature* creature = CreateTestCreature(guidLow, 99001, TEST_FACTION_HOSTILE_TO_MONSTERS);
        creature->SetNativeDisplayId(displayId);
        if (pet)
            creature->AddUnitTypeMask(UNIT_MASK_PET);
        creature->SetObjectScale(1.0f); // the fixture's creature starts with no scale
        return creature;
    }
};

TEST_F(PetCollisionHeightTest, TallModelledPetIsNoTallerThanAPerson)
{
    TestCreature* pet = CreateModelled(1, TALL_DISPLAY_ID, true);
    EXPECT_FLOAT_EQ(pet->GetCollisionHeight(), DEFAULT_COLLISION_HEIGHT);

    pet->SetObjectScale(1.5f);
    EXPECT_FLOAT_EQ(pet->GetCollisionHeight(), 1.5f * DEFAULT_COLLISION_HEIGHT);
}

TEST_F(PetCollisionHeightTest, ShortModelledPetKeepsItsHeight)
{
    EXPECT_FLOAT_EQ(CreateModelled(1, SHORT_DISPLAY_ID, true)->GetCollisionHeight(), SHORT_HEIGHT);
}

TEST_F(PetCollisionHeightTest, CreatureThatIsNoPetKeepsItsModelHeight)
{
    EXPECT_FLOAT_EQ(CreateModelled(1, TALL_DISPLAY_ID, false)->GetCollisionHeight(), TALL_HEIGHT);
}
}
