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
#include "JumpArc.h"
#include "MotionMaster.h"
#include "MoveSpline.h"
#include "PassiveAI.h"

namespace
{
    using namespace Acore::JumpArc;

    // Down 30 yards from the player's place and 7 forward, in one segment
    Trajectory Drop(Outcome outcome = Outcome::Landed)
    {
        Trajectory arc;
        arc.outcome = outcome;
        arc.takeoff = {0.0f, 0.0f, 30.0f};
        arc.landing = {7.0f, 0.0f, 0.0f};
        arc.segments.push_back({arc.takeoff, arc.landing, 1764, 0.0f, SegmentKind::Parabolic});
        return arc;
    }

    class MotionMasterArcTest : public IntegrationTestFixture
    {
    protected:
        void SetUp() override
        {
            IntegrationTestFixture::SetUp();

            static bool const registered = (AIRegistry::Initialize(), true);
            (void)registered;

            _player = CreateTestPlayer();
            _player->SetMaxHealth(1000);
            _player->SetHealth(1000);
            _player->Relocate(0.0f, 0.0f, 30.0f, 1.0f);
            Motion().Initialize();
        }

        MotionMaster& Motion() { return *_player->GetMotionMaster(); }

        // Unit::UpdateSplineMovement and UpdateMotion, without a map to move on
        void Fly(uint32 ms) { Fly(_player, ms); }

        static void Fly(Unit* unit, uint32 ms)
        {
            unit->movespline->updateState(ms);
            Movement::Location const place = unit->movespline->ComputePosition();
            unit->Relocate(place.x, place.y, place.z, place.orientation);
            unit->GetMotionMaster()->UpdateMotion(ms);
        }

        TestPlayer* _player = nullptr;
    };

    TEST_F(MotionMasterArcTest, FliesTheArcLandsOnceAndGoesOn)
    {
        Motion().MoveRotate(100000, ROTATE_DIRECTION_LEFT);
        uint32 const below = Motion().GetOrderNumber(MOTION_SLOT_ACTIVE);

        ASSERT_TRUE(Motion().MoveArc(Drop()));
        EXPECT_TRUE(Motion().IsArcInFlight());
        EXPECT_EQ(Motion().GetMotionSlotType(MOTION_SLOT_CONTROLLED), EFFECT_MOTION_TYPE);

        Fly(882);
        EXPECT_TRUE(Motion().IsArcInFlight());
        EXPECT_NEAR(_player->GetPositionZ(), 22.5f, 0.1f);
        EXPECT_FLOAT_EQ(_player->GetOrientation(), 1.0f);
        EXPECT_EQ(_player->GetHealth(), 1000u);

        // The bot's AI notes its height as it goes; the fall counts from the top all the same
        _player->SetFallInformation(0, _player->GetPositionZ());
        Fly(2000);
        EXPECT_FALSE(Motion().IsArcInFlight());
        EXPECT_NEAR(_player->GetPositionZ(), 0.0f, 0.01f);
        EXPECT_EQ(_player->GetHealth(), 1000u - uint32(FallDamageShare(30.0f) * 1000.0f));
        EXPECT_FALSE(_player->IsFalling());
        EXPECT_EQ(Motion().GetRunningOrderNumber(), below);

        uint32 const health = _player->GetHealth();
        Motion().UpdateMotion(50);
        EXPECT_EQ(_player->GetHealth(), health);
    }

    TEST_F(MotionMasterArcTest, WaterTakesTheFall)
    {
        ASSERT_TRUE(Motion().MoveArc(Drop(Outcome::Liquid)));
        Fly(2000);
        EXPECT_FALSE(Motion().IsArcInFlight());
        EXPECT_EQ(_player->GetHealth(), 1000u);
        EXPECT_FALSE(_player->IsFalling());
    }

    TEST_F(MotionMasterArcTest, ACreatureTakesNoFallDamage)
    {
        TestCreature* creature = CreateTestCreature(1, 90001, TEST_FACTION_HOSTILE_TO_ALL);
        creature->SetAI(new NullCreatureAI(creature));
        creature->Relocate(0.0f, 0.0f, 30.0f, 1.0f);
        MotionMaster& motion = *creature->GetMotionMaster();
        motion.Initialize();

        ASSERT_TRUE(motion.MoveArc(Drop()));
        Fly(creature, 2000);
        EXPECT_FALSE(motion.IsArcInFlight());
        EXPECT_EQ(motion.GetOrderNumber(MOTION_SLOT_CONTROLLED), 0u);
        EXPECT_NEAR(creature->GetPositionZ(), 0.0f, 0.01f);
        EXPECT_EQ(creature->GetHealth(), 10000u);
    }

    TEST_F(MotionMasterArcTest, FliesOneSegmentAfterTheOther)
    {
        Trajectory arc = Drop();
        arc.landing.z = -60.0f;
        arc.segments.push_back({arc.segments[0].end, arc.landing, 998, -TERMINAL_VELOCITY, SegmentKind::Linear});

        ASSERT_TRUE(Motion().MoveArc(arc));
        Fly(2000);
        EXPECT_TRUE(Motion().IsArcInFlight());
        EXPECT_FALSE(_player->movespline->Finalized());
        EXPECT_EQ(_player->GetHealth(), 1000u);

        // Launch caps the speed: a straight line still, only longer
        int32 const duration = _player->movespline->Duration();
        EXPECT_GT(duration, 998);
        Fly(duration / 2);
        EXPECT_NEAR(_player->GetPositionZ(), -30.0f, 0.1f);

        Fly(duration);
        EXPECT_FALSE(Motion().IsArcInFlight());
        EXPECT_NEAR(_player->GetPositionZ(), -60.0f, 0.01f);
    }

    TEST_F(MotionMasterArcTest, ACappedParabolaKeepsItsPath)
    {
        // 90 yards in 3055 ms: faster than Launch allows
        Trajectory arc = Drop();
        arc.landing = {7.0f, 0.0f, -60.0f};
        arc.segments = {{arc.takeoff, arc.landing, 3055, 0.0f, SegmentKind::Parabolic}};

        ASSERT_TRUE(Motion().MoveArc(arc));
        int32 const duration = _player->movespline->Duration();
        EXPECT_GT(duration, 3055);
        Fly(duration / 2);
        Point const middle = PositionAt(arc.segments[0], 3055 / 2);
        EXPECT_NEAR(_player->GetPositionX(), middle.x, 0.1f);
        EXPECT_NEAR(_player->GetPositionZ(), middle.z, 0.1f);
    }

    TEST_F(MotionMasterArcTest, ADeadlyLandingLeavesTheSlotsUsable)
    {
        _player->SetHealth(1);
        ASSERT_TRUE(Motion().MoveArc(Drop()));
        Fly(2000);
        EXPECT_FALSE(_player->IsAlive());
        EXPECT_FALSE(Motion().IsArcInFlight());
        EXPECT_EQ(Motion().GetMotionSlotType(MOTION_SLOT_CONTROLLED), NULL_MOTION_TYPE);
        Motion().UpdateMotion(50);
    }

    TEST_F(MotionMasterArcTest, IsRefusedWhereItMayNotStart)
    {
        for (UnitState state : {UNIT_STATE_ROOT, UNIT_STATE_STUNNED})
        {
            _player->AddUnitState(state);
            EXPECT_FALSE(Motion().MoveArc(Drop()));
            _player->ClearUnitState(state);
        }

        EXPECT_FALSE(Motion().MoveArc(Drop(Outcome::StepCap)));
        EXPECT_EQ(Motion().GetOrderNumber(MOTION_SLOT_CONTROLLED), 0u);

        // Another spell's move
        Motion().MoveJump(5.0f, 0.0f, 30.0f, 10.0f, 5.0f);
        uint32 const jump = Motion().GetOrderNumber(MOTION_SLOT_CONTROLLED);
        ASSERT_NE(jump, 0u);
        EXPECT_FALSE(Motion().MoveArc(Drop()));
        EXPECT_EQ(Motion().GetOrderNumber(MOTION_SLOT_CONTROLLED), jump);
        EXPECT_FALSE(Motion().IsArcInFlight());
    }

    TEST_F(MotionMasterArcTest, WhatTakesTheSlotEndsTheArc)
    {
        ASSERT_TRUE(Motion().MoveArc(Drop()));
        Motion().MoveJump(5.0f, 0.0f, 30.0f, 10.0f, 5.0f);
        EXPECT_FALSE(Motion().IsArcInFlight());
        Motion().MovementExpiredOnSlot(MOTION_SLOT_CONTROLLED);
        EXPECT_FALSE(Motion().IsArcInFlight());
    }
}
