/*
 * This file is part of the AzerothCore Project. See AUTHORS file for Copyright information
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT
 * ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
 * FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for
 * more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with this program. If not, see <http://www.gnu.org/licenses/>.
 */

#include "CreatureAIRegistry.h"
#include "IntegrationTestFixture.h"
#include "MotionMaster.h"
#include "PassiveAI.h"

namespace
{
    // Orders the next turn, in the slot being replaced, as soon as its turn is taken away
    class TurnAgainAI : public NullCreatureAI
    {
    public:
        explicit TurnAgainAI(Creature* creature) : NullCreatureAI(creature) { }

        void MovementInform(uint32 /*type*/, uint32 /*id*/) override
        {
            if (InnerOrder)
                return;

            me->GetMotionMaster()->MoveRotate(1000, ROTATE_DIRECTION_LEFT);
            InnerOrder = me->GetMotionMaster()->GetOrderNumber(MOTION_SLOT_ACTIVE);
        }

        uint32 InnerOrder = 0;
    };

    class MotionMasterOrderNumberTest : public IntegrationTestFixture
    {
    protected:
        void SetUp() override
        {
            IntegrationTestFixture::SetUp();

            static bool const registered = (AIRegistry::Initialize(), true);
            (void)registered;
        }
    };

    TEST_F(MotionMasterOrderNumberTest, EmptySlotsHaveNoNumber)
    {
        MotionMaster const& motion = *CreateTestPlayer()->GetMotionMaster();

        EXPECT_EQ(motion.GetOrderNumber(MOTION_SLOT_IDLE), 0u);
        EXPECT_EQ(motion.GetOrderNumber(MOTION_SLOT_ACTIVE), 0u);
        EXPECT_EQ(motion.GetOrderNumber(MOTION_SLOT_CONTROLLED), 0u);
        EXPECT_EQ(motion.GetRunningOrderNumber(), 0u);
    }

    TEST_F(MotionMasterOrderNumberTest, EachOrderHasItsOwnNumber)
    {
        MotionMaster& motion = *CreateTestPlayer()->GetMotionMaster();
        motion.Initialize();
        uint32 const idle = motion.GetOrderNumber(MOTION_SLOT_IDLE);
        EXPECT_NE(idle, 0u);
        EXPECT_EQ(motion.GetRunningOrderNumber(), idle);

        motion.MoveRotate(1000, ROTATE_DIRECTION_LEFT);
        uint32 const first = motion.GetOrderNumber(MOTION_SLOT_ACTIVE);
        EXPECT_NE(first, 0u);
        EXPECT_NE(first, idle);
        EXPECT_EQ(motion.GetRunningOrderNumber(), first);
        EXPECT_EQ(motion.GetOrderNumber(MOTION_SLOT_IDLE), idle);

        motion.ReinitializeMovement();
        EXPECT_EQ(motion.GetOrderNumber(MOTION_SLOT_ACTIVE), first);

        motion.MoveRotate(1000, ROTATE_DIRECTION_LEFT);
        EXPECT_NE(motion.GetOrderNumber(MOTION_SLOT_ACTIVE), first);
        EXPECT_NE(motion.GetOrderNumber(MOTION_SLOT_ACTIVE), idle);

        motion.MovementExpired();
        EXPECT_EQ(motion.GetOrderNumber(MOTION_SLOT_ACTIVE), 0u);
        EXPECT_EQ(motion.GetRunningOrderNumber(), idle);
    }

    TEST_F(MotionMasterOrderNumberTest, AWaitingOrderKeepsItsNumberUntilItRuns)
    {
        MotionMaster& motion = *CreateTestPlayer()->GetMotionMaster();
        motion.Initialize();
        motion.MoveDistract(1000);
        uint32 const distract = motion.GetRunningOrderNumber();
        EXPECT_EQ(motion.GetOrderNumber(MOTION_SLOT_CONTROLLED), distract);

        motion.MoveRotate(1000, ROTATE_DIRECTION_LEFT);
        uint32 const waiting = motion.GetOrderNumber(MOTION_SLOT_ACTIVE);
        EXPECT_NE(waiting, 0u);
        EXPECT_NE(waiting, distract);
        EXPECT_EQ(motion.GetRunningOrderNumber(), distract);

        motion.MovementExpired();
        EXPECT_EQ(motion.GetOrderNumber(MOTION_SLOT_CONTROLLED), 0u);
        EXPECT_EQ(motion.GetRunningOrderNumber(), waiting);
    }

    TEST_F(MotionMasterOrderNumberTest, UnitsSharingTheIdleGeneratorCountForThemselves)
    {
        MotionMaster& first = *CreateTestPlayer(1)->GetMotionMaster();
        MotionMaster& second = *CreateTestPlayer(2)->GetMotionMaster();
        first.Initialize();
        second.Initialize();
        ASSERT_EQ(first.GetMotionSlot(MOTION_SLOT_IDLE), second.GetMotionSlot(MOTION_SLOT_IDLE));

        uint32 const before = first.GetOrderNumber(MOTION_SLOT_IDLE);
        second.Initialize();
        EXPECT_NE(second.GetOrderNumber(MOTION_SLOT_IDLE), before);
        EXPECT_EQ(first.GetOrderNumber(MOTION_SLOT_IDLE), before);
    }

    TEST_F(MotionMasterOrderNumberTest, AnOrderGivenWhileReplacingIsOlderThanTheReplacement)
    {
        TestCreature* creature = CreateTestCreature(1, 90001, TEST_FACTION_HOSTILE_TO_ALL);
        TurnAgainAI* ai = new TurnAgainAI(creature);
        creature->SetAI(ai);

        MotionMaster& motion = *creature->GetMotionMaster();
        motion.Initialize();
        motion.MoveRotate(1000, ROTATE_DIRECTION_LEFT);
        motion.MoveRotate(1000, ROTATE_DIRECTION_LEFT);

        ASSERT_NE(ai->InnerOrder, 0u);
        EXPECT_GT(motion.GetOrderNumber(MOTION_SLOT_ACTIVE), ai->InnerOrder);
    }
}
