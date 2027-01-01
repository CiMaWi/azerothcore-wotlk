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

// Before the fixture, whose testing names clash with the ones they use
#include "ScriptMgr.h"
#include "UnitScript.h"

#include "AreaDefines.h"
#include "CreatureAIRegistry.h"
#include "DBCStores.h"
#include "GridTerrainData.h"
#include "IntegrationTestFixture.h"
#include "JumpArc.h"
#include "JumpAsk.h"
#include "JumpFlight.h"
#include "MotionMaster.h"
#include "MoveSpline.h"
#include "MoveSplineInit.h"
#include "PassiveAI.h"
#include "PathGenerator.h"
#include <filesystem>
#include <fstream>
#include <functional>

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

    // Two yards to an edge and down 30 yards from there
    Trajectory RunOff()
    {
        Trajectory arc;
        arc.outcome = Outcome::Landed;
        arc.takeoff = {2.0f, 0.0f, 30.0f};
        arc.landing = {8.0f, 0.0f, 0.0f};
        arc.segments.push_back({{0.0f, 0.0f, 30.0f}, arc.takeoff, 286, 0.0f, SegmentKind::Linear});
        arc.segments.push_back({arc.takeoff, arc.landing, 1764, 0.0f, SegmentKind::Parabolic});
        return arc;
    }

    // Level floor at height 0 up to `edge`, and beyond it a pool at that height, or nothing down to the void
    struct LedgeProbe : CollisionProbe
    {
        explicit LedgeProbe(float edge, bool pool = false) : Edge(edge), Pool(pool) { }

        bool RayHit(Point const&, Point const&, Point&) const override { return false; }
        float TerrainZ(float, float) const override { return NO_HEIGHT; }
        float FloorZ(float x, float, float zFrom, float maxSearch) const override
        {
            float const floor = x <= Edge ? 0.0f : -20.0f;
            bool const found = (x <= Edge || Pool) && zFrom >= floor && zFrom - floor <= maxSearch;
            return found ? floor : NO_HEIGHT;
        }
        float LiquidZ(float x, float, float z) const override
        {
            return Pool && x > Edge && z <= 0.0f ? 0.0f : NO_HEIGHT;
        }
        float MinZ(float, float) const override { return -50.0f; }

        float Edge;
        bool Pool;
    };

    // 8 yards per second up and 10 forward: 8.3 yards on level floor
    Launch KnockForward()
    {
        Launch launch;
        launch.velocity = {10.0f, 0.0f, 8.0f};
        return launch;
    }

    struct ToldLanding
    {
        Unit* unit;
        FlightLanding landing;
        uint32 damage;
    };

    // What the landing hook told since the test began
    std::vector<ToldLanding> toldLandings;

    class LandingScript : public UnitScript
    {
    public:
        LandingScript() : UnitScript("MotionMasterArcTestLandingScript", true, {UNITHOOK_ON_ARC_LANDING}) { }

        void OnUnitArcLanding(Unit* unit, FlightLanding const& landing, uint32 damage) override
        {
            toldLandings.push_back({unit, landing, damage});
        }
    };

    // The flags line of the unit's spline
    std::string SplineFlags(Unit const* unit)
    {
        std::string const text = unit->movespline->ToString();
        std::size_t const start = text.find("flags: ");
        return text.substr(start, text.find('\n', start) - start);
    }

    class MotionMasterArcTest : public IntegrationTestFixture
    {
    protected:
        void SetUp() override
        {
            IntegrationTestFixture::SetUp();

            static bool const registered = (AIRegistry::Initialize(), true);
            (void)registered;
            static LandingScript* const script = new LandingScript();
            (void)script;
            toldLandings.clear();

            _player = CreateTestPlayer();
            _player->SetMaxHealth(1000);
            _player->SetHealth(1000);
            _player->Relocate(0.0f, 0.0f, 30.0f, 1.0f);
            GiveBody(_player);
            Motion().Initialize();
        }

        // A sweep asks for the body's height
        static void GiveBody(Unit* unit)
        {
            constexpr uint32 BODY = 90100;
            if (!sCreatureModelDataStore.LookupEntry(BODY))
            {
                CreatureModelDataEntry* model = new CreatureModelDataEntry{};
                model->Id = BODY;
                model->Scale = 1.0f;
                model->CollisionHeight = 2.03f;
                sCreatureModelDataStore.SetEntry(BODY, model);
            }

            if (!sCreatureDisplayInfoStore.LookupEntry(BODY))
            {
                CreatureDisplayInfoEntry* display = new CreatureDisplayInfoEntry{};
                display->Displayid = BODY;
                display->ModelId = BODY;
                display->scale = 1.0f;
                sCreatureDisplayInfoStore.SetEntry(BODY, display);
            }

            unit->SetNativeDisplayId(BODY);
        }

        // Flat ground at height 0 round the origin, for the grids the test's map has not loaded yet
        void GiveFloor()
        {
            static std::string const dataPath = WriteFloor();
            ON_CALL(*GetWorldMock(), GetDataPath()).WillByDefault(ReturnRef(dataPath));
        }

        static std::string WriteFloor()
        {
            std::filesystem::path const data = std::filesystem::temp_directory_path() / "ac-unit-tests-floor";
            std::filesystem::create_directories(data / "maps");

            map_fileheader header{};
            header.mapMagic = MapMagic.asUInt;
            header.versionMagic = MapVersionMagic;
            header.heightMapOffset = sizeof(header);
            header.heightMapSize = sizeof(map_heightHeader);
            map_heightHeader height{};
            height.fourcc = MapHeightMagic.asUInt;
            height.flags = MAP_HEIGHT_NO_HEIGHT;
            for (char const* grid : {"3131", "3132", "3231", "3232"})
            {
                std::ofstream file(data / "maps" / (std::string("000") + grid + ".map"), std::ios::binary);
                file.write(reinterpret_cast<char const*>(&header), sizeof(header));
                file.write(reinterpret_cast<char const*>(&height), sizeof(height));
            }

            return data.string() + "/";
        }

        MotionMaster& Motion() { return *_player->GetMotionMaster(); }

        // Unit::UpdateSplineMovement and UpdateMotion, without a map to move on
        void Fly(uint32 ms) { Fly(_player, ms); }

        static void Fly(Unit* unit, uint32 ms)
        {
            MoveOn(unit, ms);
            unit->GetMotionMaster()->UpdateMotion(ms);
        }

        static void MoveOn(Unit* unit, uint32 ms)
        {
            if (unit->movespline->Finalized())
                return;

            unit->movespline->updateState(ms);
            Movement::Location const place = unit->movespline->ComputePosition();
            if (unit->movespline->Finalized())
                unit->DisableSpline();

            unit->Relocate(place.x, place.y, place.z, place.orientation);
        }

        // The arc goes on and clients see no root
        void ExpectNoRootYet()
        {
            EXPECT_TRUE(Motion().IsArcInFlight());
            EXPECT_FALSE(_player->IsRooted());
        }

        // Its flag beside a moving flag would freeze every client that sees the unit
        static void ExpectRooted(Unit const* unit)
        {
            EXPECT_TRUE(unit->IsRooted());
            EXPECT_FALSE(unit->isMoving());
        }

        // The phases in which something can happen to a unit in the air, between two of its updates
        enum class Phase { TakenOff, OnTheWay, SplineEnded };

        static constexpr Phase PHASES[] = {Phase::TakenOff, Phase::OnTheWay, Phase::SplineEnded};

        // A creature on an arc from 30 yards up, in the phase
        TestCreature* FlyingCreature(Phase phase)
        {
            TestCreature* creature = CreateTestCreature(1 + uint32(phase), 90001, TEST_FACTION_HOSTILE_TO_ALL);
            creature->SetAI(new NullCreatureAI(creature));
            creature->Relocate(0.0f, 0.0f, 30.0f, 1.0f);
            GiveBody(creature);
            creature->GetMotionMaster()->Initialize();
            EXPECT_TRUE(creature->GetMotionMaster()->MoveArc(Drop()));
            if (phase != Phase::TakenOff)
                Fly(creature, 882);

            if (phase == Phase::SplineEnded)
                MoveOn(creature, 2000);

            return creature;
        }

        // An arc with an order waiting below it, in the phase
        void FlyTo(Phase phase)
        {
            Motion().Initialize();
            _player->SetHealth(1000);
            _player->Relocate(0.0f, 0.0f, 30.0f, 1.0f);
            _player->DisableSpline();
            Motion().MoveRotate(100000, ROTATE_DIRECTION_LEFT);
            ASSERT_TRUE(Motion().MoveArc(Drop()));
            if (phase != Phase::TakenOff)
                Fly(882);

            if (phase == Phase::SplineEnded)
                MoveOn(_player, 2000);
        }

        // An order that is no arc, in the arc's own slot
        void TakeTheSlot()
        {
            Motion().MovePoint(1, 5.0f, 0.0f, 30.0f, FORCED_MOVEMENT_NONE, 0.0f, 0.0f, false, true,
                MOTION_SLOT_CONTROLLED);
        }

        // On the walk to an edge, so many milliseconds in
        void WalkTo(uint32 ms)
        {
            Motion().Initialize();
            _player->SetHealth(1000);
            _player->Relocate(0.0f, 0.0f, 30.0f, 1.0f);
            _player->DisableSpline();
            ASSERT_TRUE(Motion().MoveArc(RunOff()));
            if (ms)
                Fly(ms);
        }

        // It stands where the walk had led it, for good
        void ExpectStoppedOnTheWalk(uint32 ms)
        {
            EXPECT_FALSE(Motion().IsArcInFlight());
            EXPECT_TRUE(_player->movespline->Finalized());
            Fly(500);
            EXPECT_EQ(Motion().GetMotionSlotType(MOTION_SLOT_CONTROLLED), NULL_MOTION_TYPE);
            EXPECT_TRUE(_player->movespline->Finalized());
            EXPECT_NEAR(_player->GetPositionX(), 2.0f * float(ms) / 286.0f, 0.05f);
            EXPECT_NEAR(_player->GetPositionZ(), 30.0f, 0.01f);
        }

        // Whatever was tried in the air: the arc flies to its end and costs what it costs
        void ExpectLands(MovementGeneratorType then = NULL_MOTION_TYPE)
        {
            Fly(2000);
            EXPECT_FALSE(Motion().IsArcInFlight());
            EXPECT_EQ(Motion().GetMotionSlotType(MOTION_SLOT_CONTROLLED), then);
            EXPECT_NEAR(_player->GetPositionX(), 7.0f, 0.01f);
            EXPECT_NEAR(_player->GetPositionZ(), 0.0f, 0.01f);
            EXPECT_EQ(_player->GetHealth(), 1000u - uint32(FallDamageShare(30.0f) * 1000.0f));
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

    // As clients see it: a spell's jump, but that it keeps its facing
    TEST_F(MotionMasterArcTest, AnArcsSplineHasTheFlagsOfAJump)
    {
        GiveFloor();
        ASSERT_TRUE(Motion().MoveArc(Drop()));
        std::string arc = SplineFlags(_player);
        std::string const fixed = " Knockback"; // the name table's word for OrientationFixed
        std::size_t const at = arc.find(fixed);
        ASSERT_NE(at, std::string::npos) << arc;
        arc.erase(at, fixed.size());
        EXPECT_NE(arc.find("Trajectory"), std::string::npos) << arc;

        Motion().Initialize();
        Motion().MoveJump(7.0f, 0.0f, 0.0f, 7.0f, 8.0f);
        EXPECT_EQ(arc, SplineFlags(_player));
    }

    TEST_F(MotionMasterArcTest, TheLandingIsTold)
    {
        uint32 const paid = uint32(FallDamageShare(30.0f) * 1000.0f);
        ASSERT_TRUE(Motion().MoveArc(RunOff()));
        Fly(300); // the walk to the edge
        Fly(1000);
        EXPECT_TRUE(toldLandings.empty());
        Fly(800);
        ASSERT_EQ(toldLandings.size(), 1u);
        EXPECT_EQ(toldLandings[0].unit, _player);
        EXPECT_EQ(toldLandings[0].landing.outcome, Outcome::Landed);
        EXPECT_EQ(toldLandings[0].landing.kind, FlightKind::RunOff);
        EXPECT_EQ(toldLandings[0].landing.airMs, 1800u);
        EXPECT_EQ(toldLandings[0].damage, paid);

        // What a deadly landing took is the health there was
        _player->SetHealth(10);
        _player->Relocate(0.0f, 0.0f, 30.0f, 1.0f);
        ASSERT_TRUE(Motion().MoveArc(Drop()));
        Fly(2000);
        ASSERT_EQ(toldLandings.size(), 2u);
        EXPECT_FALSE(_player->IsAlive());
        EXPECT_EQ(toldLandings[1].damage, 10u);
    }

    TEST_F(MotionMasterArcTest, AKnockInTheAirIsToldAsAFall)
    {
        GiveFloor();
        ASSERT_TRUE(Motion().MoveArc(Drop()));
        Fly(882);
        Motion().MoveKnockbackFrom(-10.0f, 0.0f, 10.0f, 8.0f, true);
        for (int update = 0; update < 100 && Motion().IsArcInFlight(); ++update)
            Fly(100);

        ASSERT_EQ(toldLandings.size(), 1u);
        EXPECT_EQ(toldLandings[0].landing.kind, FlightKind::Fall);
    }

    TEST_F(MotionMasterArcTest, AnArcATeleportEndsTellsNoLanding)
    {
        ASSERT_TRUE(Motion().MoveArc(Drop()));
        Fly(882);
        Motion().EndArc();
        Fly(2000);
        EXPECT_TRUE(toldLandings.empty());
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

        // Rooted without a state, as a dead player is
        _player->SendMoveRoot(true);
        EXPECT_FALSE(Motion().MoveArc(Drop()));
        _player->SendMoveRoot(false);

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

    TEST_F(MotionMasterArcTest, ClearSparesTheArc)
    {
        for (Phase phase : PHASES)
            for (bool reset : {false, true})
            {
                FlyTo(phase);
                uint32 const arc = Motion().GetOrderNumber(MOTION_SLOT_CONTROLLED);
                Motion().Clear(reset);
                EXPECT_TRUE(Motion().IsArcInFlight());
                EXPECT_EQ(Motion().GetRunningOrderNumber(), arc);
                EXPECT_EQ(Motion().GetOrderNumber(MOTION_SLOT_ACTIVE), 0u);

                // An order given in the air waits for the landing
                Motion().MoveRotate(100000, ROTATE_DIRECTION_LEFT);
                uint32 const waiting = Motion().GetOrderNumber(MOTION_SLOT_ACTIVE);
                EXPECT_NE(waiting, 0u);
                EXPECT_EQ(Motion().GetRunningOrderNumber(), arc);
                ExpectLands();
                EXPECT_EQ(Motion().GetRunningOrderNumber(), waiting);
            }

        // On the ground again it clears as ever
        Motion().Clear();
        EXPECT_EQ(Motion().size(), 1);
        Motion().MoveJump(5.0f, 0.0f, 0.0f, 10.0f, 5.0f);
        Motion().Clear();
        EXPECT_EQ(Motion().size(), 1);
    }

    TEST_F(MotionMasterArcTest, MovementExpiredSparesTheArc)
    {
        for (Phase phase : PHASES)
        {
            FlyTo(phase);
            uint32 const arc = Motion().GetOrderNumber(MOTION_SLOT_CONTROLLED);
            for (int again = 0; again < 2; ++again)
            {
                Motion().MovementExpired();
                EXPECT_TRUE(Motion().IsArcInFlight());
                EXPECT_EQ(Motion().GetRunningOrderNumber(), arc);
                EXPECT_EQ(Motion().GetOrderNumber(MOTION_SLOT_ACTIVE), 0u);
                EXPECT_NE(Motion().GetOrderNumber(MOTION_SLOT_IDLE), 0u);
            }

            ExpectLands();
        }

        // On the ground again it takes the top
        Motion().MoveJump(5.0f, 0.0f, 0.0f, 10.0f, 5.0f);
        Motion().MovementExpired();
        EXPECT_EQ(Motion().GetMotionSlotType(MOTION_SLOT_CONTROLLED), NULL_MOTION_TYPE);
    }

    TEST_F(MotionMasterArcTest, StopMovingSparesTheArc)
    {
        for (Phase phase : PHASES)
        {
            FlyTo(phase);
            uint32 const spline = _player->movespline->GetId();
            _player->StopMoving();
            EXPECT_EQ(_player->movespline->GetId(), spline);
            EXPECT_EQ(_player->movespline->Finalized(), phase == Phase::SplineEnded);
            ExpectLands();
        }

        // On the ground again it stops
        Motion().MoveJump(5.0f, 0.0f, 0.0f, 10.0f, 5.0f);
        ASSERT_FALSE(_player->movespline->Finalized());
        _player->StopMoving();
        EXPECT_TRUE(_player->movespline->Finalized());
    }

    TEST_F(MotionMasterArcTest, StopMovingOnCurrentPosSparesTheArc)
    {
        for (Phase phase : PHASES)
        {
            FlyTo(phase);
            uint32 const spline = _player->movespline->GetId();
            _player->StopMovingOnCurrentPos();
            EXPECT_EQ(_player->movespline->GetId(), spline);
            ExpectLands();
        }

        uint32 const spline = _player->movespline->GetId();
        _player->StopMovingOnCurrentPos();
        EXPECT_NE(_player->movespline->GetId(), spline);
    }

    TEST_F(MotionMasterArcTest, ATeleportOnTheMapEndsTheArcWithoutALanding)
    {
        for (Phase phase : PHASES)
        {
            FlyTo(phase);
            ASSERT_TRUE(_player->TeleportTo(0, 20.0f, 20.0f, 5.0f, 2.0f));
            EXPECT_FALSE(Motion().IsArcInFlight());

            uint32 const spline = _player->movespline->GetId();
            Motion().UpdateMotion(50);
            EXPECT_EQ(Motion().GetMotionSlotType(MOTION_SLOT_CONTROLLED), NULL_MOTION_TYPE);
            EXPECT_EQ(_player->movespline->GetId(), spline);
            EXPECT_EQ(_player->GetHealth(), 1000u);
            _player->SetSemaphoreTeleportNear(0);
        }
    }

    TEST_F(MotionMasterArcTest, ATeleportWaitsForTheEndOfTheUpdate)
    {
        for (Phase phase : {Phase::TakenOff, Phase::OnTheWay})
        {
            FlyTo(phase);
            uint32 const spline = _player->movespline->GetId();
            _player->SetMustDelayTeleport(true);
            ASSERT_TRUE(_player->TeleportTo(0, 20.0f, 20.0f, 5.0f, 2.0f));
            Fly(50);
            EXPECT_TRUE(Motion().IsArcInFlight());
            EXPECT_EQ(_player->movespline->GetId(), spline);

            _player->SetMustDelayTeleport(false);
            ASSERT_TRUE(_player->TeleportTo(0, 20.0f, 20.0f, 5.0f, 2.0f));
            EXPECT_FALSE(Motion().IsArcInFlight());
            Motion().UpdateMotion(50);
            EXPECT_EQ(Motion().GetMotionSlotType(MOTION_SLOT_CONTROLLED), NULL_MOTION_TYPE);
            EXPECT_EQ(_player->GetHealth(), 1000u);
            _player->SetSemaphoreTeleportNear(0);
        }
    }

    // It has disabled the spline by then, so the unit falls on from where it is
    TEST_F(MotionMasterArcTest, ARefusedTeleportEndsNothing)
    {
        // A death knight in Ebon Hold may not leave it before its quests are done
        _player->SetByteValue(UNIT_FIELD_BYTES_0, 1, CLASS_DEATH_KNIGHT);
        FlyTo(Phase::OnTheWay);
        _player->SetMapId(MAP_EBON_HOLD);
        uint32 const spline = _player->movespline->GetId();
        bool const teleported = _player->TeleportTo(0, 20.0f, 20.0f, 5.0f, 2.0f);
        _player->SetMapId(0);
        ASSERT_FALSE(teleported);
        EXPECT_TRUE(Motion().IsArcInFlight());
        EXPECT_TRUE(_player->movespline->Finalized());

        Fly(50);
        EXPECT_TRUE(Motion().IsArcInFlight());
        EXPECT_NE(_player->movespline->GetId(), spline);
        EXPECT_FALSE(_player->movespline->Finalized());
        EXPECT_LT(_player->movespline->FinalDestination().z, 22.0f);
    }

    TEST_F(MotionMasterArcTest, ACreaturesTeleportEndsTheArc)
    {
        for (Phase phase : PHASES)
        {
            TestCreature* creature = FlyingCreature(phase);
            MotionMaster& motion = *creature->GetMotionMaster();
            creature->NearTeleportTo(1.0f, 1.0f, 5.0f, 2.0f);
            EXPECT_FALSE(motion.IsArcInFlight());

            uint32 const spline = creature->movespline->GetId();
            motion.UpdateMotion(50);
            EXPECT_EQ(motion.GetMotionSlotType(MOTION_SLOT_CONTROLLED), NULL_MOTION_TYPE);
            EXPECT_EQ(creature->movespline->GetId(), spline);
        }
    }

    // Also the way of a teleport to another map (Map::RemovePlayerFromMap)
    TEST_F(MotionMasterArcTest, TheRemovalFromTheWorldEndsTheArc)
    {
        for (Phase phase : PHASES)
        {
            FlyTo(phase);
            for (Unit* unit : {static_cast<Unit*>(FlyingCreature(phase)), static_cast<Unit*>(_player)})
            {
                MotionMaster& motion = *unit->GetMotionMaster();
                ASSERT_TRUE(motion.IsArcInFlight());
                unit->Unit::RemoveFromWorld();
                EXPECT_FALSE(motion.IsArcInFlight());

                // Unit::CleanupBeforeRemoveFromMap
                motion.Clear(false);
                EXPECT_EQ(motion.GetMotionSlotType(MOTION_SLOT_CONTROLLED), NULL_MOTION_TYPE);
            }

            EXPECT_EQ(_player->GetHealth(), 1000u);
            _player->AddToWorld();
        }
    }

    TEST_F(MotionMasterArcTest, TheVoidKillsAPlayer)
    {
        ASSERT_TRUE(Motion().MoveArc(Drop(Outcome::Void)));
        Fly(882);
        EXPECT_TRUE(_player->IsAlive());
        Fly(2000);
        EXPECT_FALSE(_player->IsAlive());
        EXPECT_TRUE(_player->HasPlayerFlag(PLAYER_FLAGS_IS_OUT_OF_BOUNDS));
        EXPECT_FALSE(Motion().IsArcInFlight());
    }

    // The test's map has no floor, so every fall goes to the void
    TEST_F(MotionMasterArcTest, ALostSplineIsFollowedByAFall)
    {
        std::function<void()> const losses[] = {
            [this] { _player->DisableSpline(); },
            [this] { Movement::MoveSplineInit(_player).Stop(); },
            [this] { _player->MonsterMoveWithSpeed(-5.0f, 0.0f, 25.0f, 7.0f); }};

        for (std::function<void()> const& lose : losses)
            for (Phase phase : {Phase::TakenOff, Phase::OnTheWay})
            {
                FlyTo(phase);
                uint32 const arc = Motion().GetOrderNumber(MOTION_SLOT_CONTROLLED);
                lose();
                float const height = _player->GetPositionZ();
                Motion().UpdateMotion(50);
                EXPECT_TRUE(Motion().IsArcInFlight());
                EXPECT_EQ(Motion().GetRunningOrderNumber(), arc);
                EXPECT_FALSE(_player->movespline->Finalized());

                // It keeps its speed: 4 yards a second forward
                Fly(1000);
                EXPECT_LT(_player->GetPositionZ(), height - 7.0f);
                EXPECT_GT(_player->GetPositionX(), 3.0f);
            }
    }

    TEST_F(MotionMasterArcTest, NobodyIsHeldInTheAir)
    {
        // Straight down: the test's player is in no grid and may not change its cell
        Trajectory arc = Drop();
        arc.landing.x = arc.segments[0].end.x = 0.0f;
        ASSERT_TRUE(Motion().MoveArc(arc));
        for (int update = 0; update < 20 && Motion().IsArcInFlight(); ++update)
        {
            _player->DisableSpline();
            Motion().UpdateMotion(50);
        }

        EXPECT_FALSE(Motion().IsArcInFlight());
        EXPECT_LT(_player->GetPositionZ(), 0.0f);
        EXPECT_FALSE(_player->IsAlive());
    }

    TEST_F(MotionMasterArcTest, ARootInTheAirWaitsForTheLanding)
    {
        for (UnitState state : {UNIT_STATE_STUNNED, UNIT_STATE_ROOT})
            for (Phase phase : PHASES)
            {
                FlyTo(phase);
                uint32 const spline = _player->movespline->GetId();
                _player->SetControlled(true, state);
                EXPECT_TRUE(_player->HasUnitState(state));
                ExpectNoRootYet();
                if (phase != Phase::SplineEnded)
                    Fly(100);

                ExpectNoRootYet();
                EXPECT_EQ(_player->movespline->GetId(), spline);

                ExpectLands();
                ExpectRooted(_player);
                _player->SetControlled(false, state);
                EXPECT_FALSE(_player->IsRooted());
            }
    }

    TEST_F(MotionMasterArcTest, AnUnrootInTheAirTakesTheRootBack)
    {
        for (UnitState state : {UNIT_STATE_STUNNED, UNIT_STATE_ROOT})
            for (Phase phase : PHASES)
            {
                FlyTo(phase);
                _player->SetControlled(true, state);
                _player->SetControlled(false, state);
                ExpectNoRootYet();
                ExpectLands();
                EXPECT_FALSE(_player->IsRooted());
            }

        // Of two the other still holds
        FlyTo(Phase::OnTheWay);
        _player->SetControlled(true, UNIT_STATE_STUNNED);
        _player->SetControlled(true, UNIT_STATE_ROOT);
        _player->SetControlled(false, UNIT_STATE_STUNNED);
        ExpectNoRootYet();
        ExpectLands();
        ExpectRooted(_player);
    }

    // A player its own client moves, as a bot is: the flag follows from the packet, which is the core's part
    TEST_F(MotionMasterArcTest, AClientIsToldOfTheRootOnceAtTheLanding)
    {
        _player->SetUnitFlag(UNIT_FLAG_PLAYER_CONTROLLED);
        ASSERT_EQ(_player->GetClientControlling(), _player);
        for (Phase phase : PHASES)
        {
            FlyTo(phase);
            uint32 const sent = _player->GetSession()->GetOrderCounter();
            _player->SetControlled(true, UNIT_STATE_STUNNED);
            EXPECT_EQ(_player->GetSession()->GetOrderCounter(), sent);

            ExpectLands();
            EXPECT_EQ(_player->GetSession()->GetOrderCounter(), sent + 1);
            EXPECT_FALSE(_player->isMoving());
            Motion().UpdateMotion(50);
            EXPECT_EQ(_player->GetSession()->GetOrderCounter(), sent + 1);
            _player->SetControlled(false, UNIT_STATE_STUNNED);
        }
    }

    TEST_F(MotionMasterArcTest, ADeadBodyFallsOnAndLiesWhereItLands)
    {
        auto const die = [this]
        {
            _player->setDeathState(DeathState::JustDied);
            _player->KillPlayer();
        };
        auto const raise = [this]
        {
            _player->setDeathState(DeathState::Alive);
            _player->SendMoveRoot(false);
            _player->SetHealth(1000);
        };

        for (Phase phase : PHASES)
        {
            FlyTo(phase);
            uint32 const arc = Motion().GetOrderNumber(MOTION_SLOT_CONTROLLED);
            die();
            ExpectNoRootYet();
            EXPECT_EQ(Motion().GetRunningOrderNumber(), arc);
            if (phase != Phase::SplineEnded)
                Fly(100);

            ExpectNoRootYet();
            Fly(2000);
            EXPECT_FALSE(Motion().IsArcInFlight());
            EXPECT_FALSE(_player->IsAlive());
            EXPECT_NEAR(_player->GetPositionX(), 7.0f, 0.01f);
            EXPECT_NEAR(_player->GetPositionZ(), 0.0f, 0.01f);
            ExpectRooted(_player);
            raise();
        }

        // Raised before it lands, it lands free
        FlyTo(Phase::OnTheWay);
        die();
        raise();
        ExpectNoRootYet();
        ExpectLands();
        EXPECT_FALSE(_player->IsRooted());
    }

    // Above a floor a creature's death orders a fall of its own
    TEST_F(MotionMasterArcTest, ACreaturesBodyFallsOnAlongItsArc)
    {
        GiveFloor();
        for (Phase phase : PHASES)
        {
            TestCreature* creature = FlyingCreature(phase);
            creature->UpdatePositionData();
            ASSERT_NEAR(creature->GetFloorZ(), 0.0f, 0.01f);
            MotionMaster& motion = *creature->GetMotionMaster();
            uint32 const arc = motion.GetOrderNumber(MOTION_SLOT_CONTROLLED);
            creature->setDeathState(DeathState::JustDied);
            EXPECT_FALSE(creature->IsAlive());
            EXPECT_TRUE(motion.IsArcInFlight());
            EXPECT_EQ(motion.GetRunningOrderNumber(), arc);

            Fly(creature, 2000);
            EXPECT_FALSE(motion.IsArcInFlight());
            EXPECT_NEAR(creature->GetPositionX(), 7.0f, 0.01f);
            EXPECT_NEAR(creature->GetPositionZ(), 0.0f, 0.01f);
        }
    }

    TEST_F(MotionMasterArcTest, ARootOutlastsAnArcThatEndsWithoutALanding)
    {
        std::function<void()> const ends[] = {
            [this]
            {
                ASSERT_TRUE(_player->TeleportTo(0, 20.0f, 20.0f, 5.0f, 2.0f));
                _player->SetSemaphoreTeleportNear(0);
            },
            // To another map and in again there
            [this]
            {
                _player->DisableSpline();
                _player->Unit::RemoveFromWorld();
                _player->AddToWorld();
            }};

        for (std::function<void()> const& end : ends)
            for (Phase phase : PHASES)
                for (bool unroot : {false, true})
                {
                    FlyTo(phase);
                    _player->SetControlled(true, UNIT_STATE_STUNNED);
                    end();
                    EXPECT_FALSE(Motion().IsArcInFlight());
                    if (unroot)
                        _player->SetControlled(false, UNIT_STATE_STUNNED);

                    Motion().UpdateMotion(50);
                    EXPECT_EQ(_player->IsRooted(), !unroot);
                    EXPECT_FALSE(_player->isMoving());
                    _player->SetControlled(false, UNIT_STATE_STUNNED);
                }

        for (Phase phase : PHASES)
        {
            TestCreature* creature = FlyingCreature(phase);
            creature->SetControlled(true, UNIT_STATE_STUNNED);
            creature->NearTeleportTo(1.0f, 1.0f, 5.0f, 2.0f);
            creature->GetMotionMaster()->UpdateMotion(50);
            ExpectRooted(creature);
        }
    }

    TEST_F(MotionMasterArcTest, ARootWaitsForTheEndOfWhatTookTheArcsPlace)
    {
        FlyTo(Phase::OnTheWay);
        // Without a stun, under which the order would not start
        _player->SendMoveRoot(true);
        TakeTheSlot();
        ASSERT_FALSE(Motion().IsArcInFlight());
        Fly(50);
        EXPECT_FALSE(_player->movespline->Finalized());
        EXPECT_FALSE(_player->IsRooted());

        Fly(5000);
        ExpectRooted(_player);
    }

    // The last of them puts the unit at the arc's end, which clients would not hear of a rooted one
    TEST_F(MotionMasterArcTest, ARootWaitsOutLostSplines)
    {
        GiveFloor();
        Trajectory arc = Drop();
        arc.landing.x = arc.segments[0].end.x = 0.0f;
        ASSERT_TRUE(Motion().MoveArc(arc));
        _player->SetControlled(true, UNIT_STATE_STUNNED);
        uint32 updates = 0;
        for (; updates < 20 && Motion().IsArcInFlight(); ++updates)
        {
            ExpectNoRootYet();
            _player->DisableSpline();
            Motion().UpdateMotion(50);
        }

        EXPECT_EQ(updates, Flight::MAX_LOSSES + 1);
        EXPECT_NEAR(_player->GetPositionZ(), 0.0f, 0.1f);
        EXPECT_LT(_player->GetHealth(), 1000u);
        EXPECT_TRUE(_player->IsAlive());
        ExpectRooted(_player);
    }

    TEST_F(MotionMasterArcTest, WithoutAnArcARootStopsAtOnceAndAFallIsOrdered)
    {
        GiveFloor();
        Motion().MoveJump(5.0f, 0.0f, 30.0f, 10.0f, 5.0f);
        _player->SetControlled(true, UNIT_STATE_ROOT);
        EXPECT_TRUE(_player->movespline->Finalized());
        ExpectRooted(_player);
        _player->SetControlled(false, UNIT_STATE_ROOT);
        EXPECT_FALSE(_player->IsRooted());

        Motion().Clear();
        Motion().MoveFall();
        EXPECT_NE(Motion().GetOrderNumber(MOTION_SLOT_CONTROLLED), 0u);
        EXPECT_NEAR(_player->movespline->FinalDestination().z, 0.0f, 0.01f);
    }

    TEST_F(MotionMasterArcTest, AFearOrAConfusionStartsAtTheLanding)
    {
        GiveFloor();
        TestCreature* enemy = FlyingCreature(Phase::TakenOff);
        for (UnitState state : {UNIT_STATE_FLEEING, UNIT_STATE_CONFUSED})
            for (Phase phase : PHASES)
            {
                FlyTo(phase);
                uint32 const arc = Motion().GetOrderNumber(MOTION_SLOT_CONTROLLED);
                uint32 const spline = _player->movespline->GetId();
                _player->SetControlled(true, state, enemy);
                EXPECT_TRUE(Motion().IsArcInFlight());
                EXPECT_EQ(Motion().GetRunningOrderNumber(), arc);
                EXPECT_EQ(_player->movespline->GetId(), spline);

                ExpectLands(state == UNIT_STATE_FLEEING ? FLEEING_MOTION_TYPE : CONFUSED_MOTION_TYPE);
                EXPECT_TRUE(_player->HasUnitState(state));

                // It ends as one that began on the ground
                _player->SetControlled(false, state);
                EXPECT_EQ(Motion().GetMotionSlotType(MOTION_SLOT_CONTROLLED), NULL_MOTION_TYPE);
            }
    }

    TEST_F(MotionMasterArcTest, AFearDoesNotWaitForTheOrderBelowTheArc)
    {
        GiveFloor();
        TestCreature* enemy = FlyingCreature(Phase::TakenOff);
        FlyTo(Phase::OnTheWay);
        Motion().Clear();
        Motion().MovePoint(1, 20.0f, 0.0f, 0.0f, FORCED_MOVEMENT_NONE, 0.0f, 0.0f, false);
        _player->SetControlled(true, UNIT_STATE_FLEEING, enemy);
        ExpectLands(FLEEING_MOTION_TYPE);
        EXPECT_NE(Motion().GetOrderNumber(MOTION_SLOT_ACTIVE), 0u);
    }

    TEST_F(MotionMasterArcTest, AFearThatEndsInTheAirIsDropped)
    {
        TestCreature* enemy = FlyingCreature(Phase::TakenOff);
        for (UnitState state : {UNIT_STATE_FLEEING, UNIT_STATE_CONFUSED})
            for (Phase phase : PHASES)
            {
                FlyTo(phase);
                _player->SetControlled(true, state, enemy);
                _player->SetControlled(false, state);
                EXPECT_TRUE(Motion().IsArcInFlight());
                ExpectLands();
            }
    }

    TEST_F(MotionMasterArcTest, ABodyDoesNotFlee)
    {
        TestCreature* enemy = FlyingCreature(Phase::TakenOff);
        FlyTo(Phase::OnTheWay);
        _player->SetControlled(true, UNIT_STATE_FLEEING, enemy);
        _player->setDeathState(DeathState::JustDied);
        _player->AddUnitState(UNIT_STATE_FLEEING);
        Fly(2000);
        EXPECT_FALSE(Motion().IsArcInFlight());
        EXPECT_EQ(Motion().GetMotionSlotType(MOTION_SLOT_CONTROLLED), NULL_MOTION_TYPE);
    }

    // It counts from the knock's own highest point, as a client's fall begins anew there
    TEST_F(MotionMasterArcTest, AKnockInTheAirIsAnArcToTheFloor)
    {
        GiveFloor();
        for (bool rooted : {false, true})
            for (Phase phase : PHASES)
            {
                FlyTo(phase);
                uint32 const arc = Motion().GetOrderNumber(MOTION_SLOT_CONTROLLED);
                uint32 const below = Motion().GetOrderNumber(MOTION_SLOT_ACTIVE);
                float const x = _player->GetPositionX();
                float const z = _player->GetPositionZ();
                if (rooted)
                    _player->SetControlled(true, UNIT_STATE_STUNNED);

                Motion().MoveKnockbackFrom(x - 1.0f, 0.0f, 10.0f, 8.0f, true);
                EXPECT_TRUE(Motion().IsArcInFlight());
                EXPECT_NE(Motion().GetOrderNumber(MOTION_SLOT_CONTROLLED), arc);
                EXPECT_EQ(Motion().GetOrderNumber(MOTION_SLOT_ACTIVE), below);
                EXPECT_FALSE(_player->movespline->Finalized());

                Fly(100);
                EXPECT_GT(_player->GetPositionZ(), z + 0.5f);
                EXPECT_NEAR(_player->GetPositionX(), x + 1.0f, 0.1f);
                ExpectNoRootYet();

                for (int update = 0; update < 50 && Motion().IsArcInFlight(); ++update)
                    Fly(100);

                EXPECT_FALSE(Motion().IsArcInFlight());
                EXPECT_NEAR(_player->GetPositionZ(), 0.0f, 0.1f);
                EXPECT_GT(_player->GetPositionX(), x + 7.0f);
                float const fall = z + 8.0f * 8.0f / (2.0f * GRAVITY);
                EXPECT_NEAR(float(_player->GetHealth()), 1000.0f - FallDamageShare(fall) * 1000.0f, 3.0f);
                EXPECT_EQ(_player->IsRooted(), rooted);
                _player->SetControlled(false, UNIT_STATE_STUNNED);
            }
    }

    TEST_F(MotionMasterArcTest, AKnockWithoutAFlightLeavesTheArc)
    {
        GiveFloor();
        FlyTo(Phase::SplineEnded);
        uint32 const arc = Motion().GetOrderNumber(MOTION_SLOT_CONTROLLED);
        Motion().MoveKnockbackFrom(_player->GetPositionX() - 1.0f, 0.0f, 10.0f, 0.0f, true);
        EXPECT_EQ(Motion().GetOrderNumber(MOTION_SLOT_CONTROLLED), arc);
        ExpectLands();
    }

    // A pull, or a jump of the unit's own. Its fall counts from its end, as a client falls from there.
    TEST_F(MotionMasterArcTest, AJumpOrderedInTheAirGoesOnToTheFloor)
    {
        GiveFloor();
        for (float height : {20.0f, 5.0f, 0.0f})
            for (bool rooted : {false, true})
                for (Phase phase : PHASES)
                {
                    FlyTo(phase);
                    uint32 const arc = Motion().GetOrderNumber(MOTION_SLOT_CONTROLLED);
                    uint32 const below = Motion().GetOrderNumber(MOTION_SLOT_ACTIVE);
                    Position const start = _player->GetPosition();
                    if (rooted)
                        _player->SetControlled(true, UNIT_STATE_STUNNED);

                    Motion().MoveJump(start.GetPositionX(), -20.0f, height, 20.0f, 10.0f);
                    EXPECT_TRUE(Motion().IsArcInFlight());
                    EXPECT_NE(Motion().GetOrderNumber(MOTION_SLOT_CONTROLLED), arc);
                    EXPECT_EQ(Motion().GetOrderNumber(MOTION_SLOT_ACTIVE), below);
                    EXPECT_NEAR(_player->GetOrientation(), 1.5f * float(M_PI), 0.01f);

                    // The spell's own parabola: its speed along the line, its height over the middle
                    float const rise = height - start.GetPositionZ();
                    int32 const duration = _player->movespline->Duration();
                    EXPECT_NEAR(float(duration), std::hypot(20.0f, rise) / 20.0f * 1000.0f, 3.0f);
                    Fly(duration / 2);
                    EXPECT_NEAR(_player->GetPositionY(), -10.0f, 0.1f);
                    EXPECT_NEAR(_player->GetPositionZ(), start.GetPositionZ() + rise / 2.0f + ApexHeight(10.0f), 0.1f);
                    ExpectNoRootYet();

                    for (int update = 0; update < 100 && Motion().IsArcInFlight(); ++update)
                    {
                        EXPECT_FALSE(_player->IsRooted());
                        Fly(100);
                    }

                    EXPECT_FALSE(Motion().IsArcInFlight());
                    EXPECT_EQ(Motion().GetMotionSlotType(MOTION_SLOT_CONTROLLED), NULL_MOTION_TYPE);
                    EXPECT_NEAR(_player->GetPositionX(), start.GetPositionX(), 0.1f);
                    EXPECT_NEAR(_player->GetPositionY(), -20.0f, 0.1f);
                    EXPECT_NEAR(_player->GetPositionZ(), 0.0f, 0.1f);
                    EXPECT_NEAR(float(_player->GetHealth()), 1000.0f - FallDamageShare(height) * 1000.0f, 3.0f);
                    EXPECT_EQ(_player->IsRooted(), rooted);
                    _player->SetControlled(false, UNIT_STATE_STUNNED);
                }
    }

    TEST_F(MotionMasterArcTest, AJumpInTheAirThatLosesItsSplineFallsFromThere)
    {
        GiveFloor();
        FlyTo(Phase::OnTheWay);
        Motion().MoveJump(0.0f, 20.0f, 60.0f, 20.0f, 0.0f);
        Fly(100);
        float const y = _player->GetPositionY();
        float const z = _player->GetPositionZ();
        _player->DisableSpline();
        Fly(50);
        EXPECT_TRUE(Motion().IsArcInFlight());
        for (int update = 0; update < 100 && Motion().IsArcInFlight(); ++update)
            Fly(100);

        EXPECT_NEAR(_player->GetPositionY(), y, 0.1f);
        EXPECT_NEAR(_player->GetPositionZ(), 0.0f, 0.1f);
        EXPECT_NEAR(float(_player->GetHealth()), 1000.0f - FallDamageShare(z) * 1000.0f, 3.0f);
    }

    TEST_F(MotionMasterArcTest, AJumpInTheAirThatLeadsNowhereLeavesTheArc)
    {
        GiveFloor();
        FlyTo(Phase::OnTheWay);
        uint32 const arc = Motion().GetOrderNumber(MOTION_SLOT_CONTROLLED);
        uint32 const spline = _player->movespline->GetId();
        Motion().MoveJump(5.0f, 0.0f, 9000.0f, 20.0f, 5.0f);
        EXPECT_EQ(Motion().GetOrderNumber(MOTION_SLOT_CONTROLLED), arc);
        EXPECT_EQ(_player->movespline->GetId(), spline);
        ExpectLands();
    }

    // What its caller waits for or shows
    TEST_F(MotionMasterArcTest, AJumpInTheAirKeepsItsIdAndItsFacing)
    {
        struct ListeningAI : NullCreatureAI
        {
            using NullCreatureAI::NullCreatureAI;
            void MovementInform(uint32 type, uint32 id) override
            {
                if (type == EFFECT_MOTION_TYPE)
                    told.push_back(id);
            }

            std::vector<uint32> told;
        };

        GiveFloor();
        TestCreature* creature = FlyingCreature(Phase::OnTheWay);
        ListeningAI* ai = new ListeningAI(creature);
        creature->SetAI(ai);
        MotionMaster& motion = *creature->GetMotionMaster();
        motion.MoveJump(5.0f, 0.0f, 5.0f, 10.0f, 5.0f, 77, _player);
        EXPECT_NE(creature->movespline->ToString().find("facing target"), std::string::npos);
        EXPECT_EQ(ai->told, std::vector<uint32>{0}); // the arc it replaced

        Fly(creature, creature->movespline->Duration());
        EXPECT_TRUE(motion.IsArcInFlight());
        EXPECT_EQ(ai->told.size(), 1u);
        for (int update = 0; update < 100 && motion.IsArcInFlight(); ++update)
            Fly(creature, 100);

        EXPECT_EQ(ai->told, (std::vector<uint32>{0, 77}));
        EXPECT_NEAR(creature->GetPositionZ(), 0.0f, 0.1f);
    }

    TEST_F(MotionMasterArcTest, WithoutAnArcAJumpIsNoArc)
    {
        GiveFloor();
        Motion().MoveJump(5.0f, 0.0f, 5.0f, 10.0f, 5.0f);
        EXPECT_EQ(Motion().GetMotionSlotType(MOTION_SLOT_CONTROLLED), EFFECT_MOTION_TYPE);
        EXPECT_FALSE(Motion().IsArcInFlight());
        Fly(10000);
        EXPECT_NEAR(_player->GetPositionZ(), 5.0f, 0.1f);
        EXPECT_EQ(Motion().GetMotionSlotType(MOTION_SLOT_CONTROLLED), NULL_MOTION_TYPE);
    }

    TEST_F(MotionMasterArcTest, AKnockFromTheGroundIsAnArcToTheFloor)
    {
        GiveFloor();
        // Held all the way, or let go in the air
        for (bool letGo : {false, true})
            for (bool rooted : {false, true})
            {
                _player->Relocate(0.0f, 0.0f, 0.0f, 1.0f);
                _player->SetControlled(rooted, UNIT_STATE_ROOT);
                Motion().MoveKnockbackFrom(-1.0f, 0.0f, 10.0f, 8.0f, true);
                EXPECT_TRUE(Motion().IsArcInFlight());
                Fly(400);
                EXPECT_GT(_player->GetPositionZ(), 1.0f);
                ExpectNoRootYet();
                if (letGo)
                    _player->SetControlled(false, UNIT_STATE_ROOT);

                for (int update = 0; update < 50 && Motion().IsArcInFlight(); ++update)
                    Fly(100);

                EXPECT_EQ(Motion().GetMotionSlotType(MOTION_SLOT_CONTROLLED), NULL_MOTION_TYPE);
                EXPECT_NEAR(_player->GetPositionX(), 2.0f * 8.0f / GRAVITY * 10.0f, 0.3f);
                EXPECT_NEAR(_player->GetPositionZ(), 0.0f, 0.1f);
                EXPECT_EQ(_player->IsRooted(), rooted && !letGo);
                _player->SetControlled(false, UNIT_STATE_ROOT);
            }

        ASSERT_EQ(toldLandings.size(), 4u);
        EXPECT_EQ(toldLandings[0].landing.kind, FlightKind::Fall);
    }

    // The floor of the test's map ends at 533 yards
    TEST_F(MotionMasterArcTest, AKnockPastTheLastFloorGoesUpInPlace)
    {
        GiveFloor();
        _player->Relocate(530.0f, 0.0f, 0.0f, 1.0f);
        Motion().MoveKnockbackFrom(529.0f, 0.0f, 10.0f, 8.0f, true);
        ASSERT_TRUE(Motion().IsArcInFlight());
        Fly(400);
        EXPECT_GT(_player->GetPositionZ(), 1.0f);
        for (int update = 0; update < 50 && Motion().IsArcInFlight(); ++update)
            Fly(100);

        EXPECT_FALSE(Motion().IsArcInFlight());
        EXPECT_NEAR(_player->GetPositionX(), 530.0f, 0.01f);
        EXPECT_NEAR(_player->GetPositionZ(), 0.0f, 0.1f);
        EXPECT_TRUE(_player->IsAlive());
    }

    TEST_F(MotionMasterArcTest, AKnockThatDoesNotLiftMovesNobody)
    {
        GiveFloor();
        _player->Relocate(0.0f, 0.0f, 0.0f, 1.0f);
        _player->SetControlled(true, UNIT_STATE_ROOT);
        Motion().MoveKnockbackFrom(-1.0f, 0.0f, 10.0f, 0.0f, true);
        EXPECT_FALSE(Motion().IsArcInFlight());
        EXPECT_TRUE(_player->movespline->Finalized());
        EXPECT_TRUE(_player->IsRooted());
    }

    // An arc would drop the flier, and take the slot of the fleeing unit's own movement, which goes on after the knock
    TEST_F(MotionMasterArcTest, AFlyingOrFleeingUnitIsKnockedWithoutAnArc)
    {
        GiveFloor();
        _player->AddUnitMovementFlag(MOVEMENTFLAG_DISABLE_GRAVITY);
        Motion().MoveKnockbackFrom(-1.0f, 0.0f, 10.0f, 8.0f, true);
        EXPECT_EQ(Motion().GetMotionSlotType(MOTION_SLOT_CONTROLLED), EFFECT_MOTION_TYPE);
        EXPECT_FALSE(Motion().IsArcInFlight());

        _player->RemoveUnitMovementFlag(MOVEMENTFLAG_DISABLE_GRAVITY);
        Motion().Initialize();
        _player->Relocate(0.0f, 0.0f, 0.0f, 1.0f);
        _player->SetControlled(true, UNIT_STATE_FLEEING, _player);
        ASSERT_EQ(Motion().GetMotionSlotType(MOTION_SLOT_CONTROLLED), FLEEING_MOTION_TYPE);
        uint32 const order = Motion().GetOrderNumber(MOTION_SLOT_CONTROLLED);
        Motion().MoveKnockbackFrom(-1.0f, 0.0f, 10.0f, 8.0f, true);
        EXPECT_EQ(Motion().GetOrderNumber(MOTION_SLOT_CONTROLLED), order);
        EXPECT_FALSE(Motion().IsArcInFlight());
    }

    TEST(JumpArcKnockTest, GoesUpInPlaceWhereItCannotLeaveTheLanding)
    {
        for (bool leaves : {false, true})
        {
            int asked = 0;
            Knock const knock = ThrowOff(KnockForward(), LedgeProbe(100.0f), [&](Point const& landing)
            {
                ++asked;
                EXPECT_NEAR(landing.x, 8.3f, 0.3f);
                return leaves;
            });
            EXPECT_EQ(asked, 1);
            EXPECT_EQ(knock.inPlace, !leaves);
            EXPECT_EQ(knock.arc.outcome, Outcome::Landed);
            EXPECT_NEAR(knock.arc.landing.x, leaves ? 8.3f : 0.0f, 0.3f);
            EXPECT_NEAR(knock.arc.landing.z, 0.0f, 0.1f);
            EXPECT_NEAR(HighestPoint(knock.arc), 8.0f * 8.0f / (2.0f * GRAVITY), 0.1f);
        }
    }

    TEST(JumpArcKnockTest, AsksNothingOfAVoidOrALiquid)
    {
        auto const unasked = [](Point const&)
        {
            ADD_FAILURE();
            return true;
        };
        Knock const intoVoid = ThrowOff(KnockForward(), LedgeProbe(3.0f), unasked);
        EXPECT_TRUE(intoVoid.inPlace);
        EXPECT_EQ(intoVoid.arc.outcome, Outcome::Landed);
        EXPECT_NEAR(intoVoid.arc.landing.x, 0.0f, 0.01f);

        Knock const intoPool = ThrowOff(KnockForward(), LedgeProbe(3.0f, true), unasked);
        EXPECT_FALSE(intoPool.inPlace);
        EXPECT_EQ(intoPool.arc.outcome, Outcome::Liquid);
        EXPECT_GT(intoPool.arc.landing.x, 8.0f);
    }

    TEST(JumpArcKnockTest, LeavesAUnitAloneThatHasNoFloorInPlaceEither)
    {
        Knock const knock = ThrowOff(KnockForward(), LedgeProbe(-1.0f), [](Point const&) { return true; });
        EXPECT_TRUE(knock.arc.segments.empty());
    }

    TEST_F(MotionMasterArcTest, AChargeIsRefusedBeforeItLaunches)
    {
        PathGenerator path(_player);
        path.CalculatePath(5.0f, 0.0f, 30.0f);
        ASSERT_GE(path.GetPath().size(), 2u);
        auto const expectRefused = [&]
        {
            uint32 const order = Motion().GetOrderNumber(MOTION_SLOT_CONTROLLED);
            uint32 const spline = _player->movespline->GetId();
            Motion().MoveCharge(path);
            Motion().MoveCharge(5.0f, 0.0f, 30.0f);
            EXPECT_EQ(Motion().GetOrderNumber(MOTION_SLOT_CONTROLLED), order);
            EXPECT_EQ(_player->movespline->GetId(), spline);
        };

        for (Phase phase : PHASES)
        {
            FlyTo(phase);
            expectRefused();
            ExpectLands();
        }

        // Another spell's move, and a unit that may not move
        Motion().MoveJump(5.0f, 0.0f, 0.0f, 10.0f, 5.0f);
        expectRefused();
        Motion().Initialize();
        _player->SetUnitFlag(UNIT_FLAG_DISABLE_MOVE);
        expectRefused();
        _player->RemoveUnitFlag(UNIT_FLAG_DISABLE_MOVE);

        uint32 const spline = _player->movespline->GetId();
        Motion().MoveCharge(path);
        EXPECT_NE(Motion().GetOrderNumber(MOTION_SLOT_CONTROLLED), 0u);
        EXPECT_NE(_player->movespline->GetId(), spline);
    }

    TEST_F(MotionMasterArcTest, ATurnInTheAirLaunchesNothingAndStays)
    {
        // Straight down, as the unit's own update moves it here (NobodyIsHeldInTheAir)
        Trajectory arc = Drop();
        arc.landing.x = arc.segments[0].end.x = 0.0f;
        TestCreature* target = FlyingCreature(Phase::TakenOff);
        target->Relocate(0.0f, 10.0f, 30.0f, 0.0f);
        ASSERT_TRUE(Motion().MoveArc(arc));
        uint32 const spline = _player->movespline->GetId();

        _player->SetFacingTo(2.5f);
        EXPECT_FLOAT_EQ(_player->GetOrientation(), 2.5f);
        _player->Unit::Update(100);
        EXPECT_LT(_player->GetPositionZ(), 30.0f);
        EXPECT_FLOAT_EQ(_player->GetOrientation(), 2.5f);

        _player->SetFacingToObject(target);
        float const angle = _player->GetAngle(target);
        EXPECT_FLOAT_EQ(_player->GetOrientation(), angle);
        _player->Unit::Update(100);
        EXPECT_FLOAT_EQ(_player->GetOrientation(), angle);
        EXPECT_EQ(_player->movespline->GetId(), spline);
        EXPECT_TRUE(Motion().IsArcInFlight());

        // On the ground it is a spline
        Motion().Initialize();
        _player->DisableSpline();
        _player->SetFacingTo(2.5f);
        EXPECT_NE(_player->movespline->GetId(), spline);
    }

    TEST_F(MotionMasterArcTest, ARootOnTheWalkToTheEdgeStopsItThere)
    {
        for (UnitState state : {UNIT_STATE_STUNNED, UNIT_STATE_ROOT})
        {
            for (uint32 ms : {0u, 143u})
            {
                WalkTo(ms);
                _player->SetControlled(true, state);
                ExpectRooted(_player);
                ExpectStoppedOnTheWalk(ms);
                _player->SetControlled(false, state);
            }

            // Its last step is past the edge already, and so is the rest
            for (uint32 ms : {240u, 300u})
            {
                WalkTo(ms);
                _player->SetControlled(true, state);
                ExpectNoRootYet();
                Fly(300);
                Fly(2000);
                EXPECT_FALSE(Motion().IsArcInFlight());
                EXPECT_NEAR(_player->GetPositionX(), 8.0f, 0.01f);
                EXPECT_NEAR(_player->GetPositionZ(), 0.0f, 0.01f);
                ExpectRooted(_player);
                _player->SetControlled(false, state);
            }
        }

        // An unroot stops nobody
        WalkTo(143);
        _player->SendMoveRoot(false);
        EXPECT_TRUE(Motion().IsArcInFlight());
    }

    // As a bot is: the walk stops with the root, not when the packet is read
    TEST_F(MotionMasterArcTest, AClientsWalkToTheEdgeStopsWithItsRoot)
    {
        _player->SetUnitFlag(UNIT_FLAG_PLAYER_CONTROLLED);
        WalkTo(143);
        uint32 const sent = _player->GetSession()->GetOrderCounter();
        _player->SetControlled(true, UNIT_STATE_STUNNED);
        EXPECT_EQ(_player->GetSession()->GetOrderCounter(), sent + 1);
        ExpectStoppedOnTheWalk(143);
    }

    TEST_F(MotionMasterArcTest, ADeathOnTheWalkToTheEdgeStopsItThere)
    {
        WalkTo(143);
        _player->setDeathState(DeathState::JustDied);
        ExpectStoppedOnTheWalk(143);
    }

    TEST_F(MotionMasterArcTest, WhatTakesTheSlotEndsTheArc)
    {
        ASSERT_TRUE(Motion().MoveArc(Drop()));
        TakeTheSlot();
        EXPECT_FALSE(Motion().IsArcInFlight());
        Motion().MovementExpiredOnSlot(MOTION_SLOT_CONTROLLED);
        EXPECT_FALSE(Motion().IsArcInFlight());

        ASSERT_TRUE(Motion().MoveArc(Drop()));
        Motion().MovementExpiredOnSlot(MOTION_SLOT_CONTROLLED);
        EXPECT_FALSE(Motion().IsArcInFlight());

        ASSERT_TRUE(Motion().MoveArc(Drop()));
        Motion().Initialize();
        EXPECT_FALSE(Motion().IsArcInFlight());
    }
}
