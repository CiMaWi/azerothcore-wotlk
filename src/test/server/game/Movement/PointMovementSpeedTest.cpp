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

#include "CreatureAIRegistry.h"
#include "IntegrationTestFixture.h"
#include "MotionMaster.h"
#include "MoveSpline.h"
#include "PointMovementGenerator.h"

namespace
{
    using Movement::PointsArray;
    using Acore::PathStretches::Stretches;

    // Five points, every leg that long and at a right angle to the one before
    PointsArray Stairs(float leg)
    {
        return {{0.0f, 0.0f, 30.0f}, {leg, 0.0f, 30.0f}, {leg, leg, 30.0f}, {2.0f * leg, leg, 30.0f},
            {2.0f * leg, 2.0f * leg, 30.0f}};
    }

    class PointMovementSpeedTest : public IntegrationTestFixture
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
        void Walk(uint32 ms)
        {
            if (!_player->movespline->Finalized())
            {
                _player->movespline->updateState(ms);
                Movement::Location const place = _player->movespline->ComputePosition();
                if (_player->movespline->Finalized())
                    _player->DisableSpline();

                _player->Relocate(place.x, place.y, place.z, place.orientation);
            }

            Motion().UpdateMotion(ms);
        }

        // Until the unit is on the leg that starts at the way's point, so many yards past it
        void WalkPast(G3D::Vector3 const& point, G3D::Vector3 const& next, float yards)
        {
            G3D::Vector3 const place = point + (next - point).direction() * yards;
            for (uint32 step = 0; step < 100000 && (Place() - place).length() > 0.05f; ++step)
                Walk(1);

            ASSERT_LT((Place() - place).length(), 0.06f);
        }

        G3D::Vector3 Place() const
        {
            return {_player->GetPositionX(), _player->GetPositionY(), _player->GetPositionZ()};
        }

        void DoubleSpeed()
        {
            _player->SetSpeed(MOVE_RUN, 2.0f * _player->GetSpeedRate(MOVE_RUN), true);
            Motion().UpdateMotion(1);
        }

        // The way the order keeps, whole whatever piece of it is on the spline
        PointsArray const& Kept()
        {
            return static_cast<PointMovementGenerator<Player> const*>(Motion().GetMotionSlot(MOTION_SLOT_ACTIVE))->GetWay();
        }

        // The points the spline walks: every spline, a linear one too, holds a further one before and behind them
        PointsArray Ordered() const
        {
            auto const& spline = _player->movespline->_Spline();
            PointsArray points;
            for (int32 index = spline.first(); index <= spline.last(); ++index)
                points.push_back(spline.getPoint(index));

            return points;
        }

        static void ExpectPoint(G3D::Vector3 const& point, G3D::Vector3 const& expected)
        {
            EXPECT_LT((point - expected).length(), 0.1f) << point.toString() << " for " << expected.toString();
        }

        // The spline starts at the unit and goes on to the way's points from ahead up to last
        void ExpectOrdered(PointsArray const& way, std::size_t ahead, std::size_t last)
        {
            PointsArray const points = Ordered();
            ASSERT_EQ(points.size(), last - ahead + 2);
            ExpectPoint(points[0], Place());
            for (std::size_t index = ahead; index <= last; ++index)
                ExpectPoint(points[index - ahead + 1], way[index]);
        }

        void ExpectArrives(PointsArray const& way)
        {
            for (uint32 step = 0; step < 4000 && Motion().GetMotionSlotType(MOTION_SLOT_ACTIVE) != NULL_MOTION_TYPE;
                 ++step)
                Walk(100);

            EXPECT_EQ(Motion().GetMotionSlotType(MOTION_SLOT_ACTIVE), NULL_MOTION_TYPE);
            ExpectPoint(Place(), way.back());
        }

        TestPlayer* _player = nullptr;
    };

    TEST_F(PointMovementSpeedTest, GoesOnToThePointAhead)
    {
        PointsArray const way = Stairs(7.0f);
        Motion().MoveCornerWay(1, way, {}, FORCED_MOVEMENT_NONE);
        ExpectOrdered(way, 1, 4);
        WalkPast(way[1], way[2], 3.0f);

        DoubleSpeed();
        ExpectOrdered(way, 2, 4);
        ExpectArrives(way);
    }

    TEST_F(PointMovementSpeedTest, GoesOnFromTheWaysStart)
    {
        PointsArray const way = Stairs(7.0f);
        Motion().MoveCornerWay(1, way, {}, FORCED_MOVEMENT_NONE);

        DoubleSpeed();
        ExpectOrdered(way, 1, 4);
    }

    TEST_F(PointMovementSpeedTest, GoesOnFromAPointItStandsOn)
    {
        PointsArray const way = Stairs(7.0f);
        Motion().MoveCornerWay(1, way, {}, FORCED_MOVEMENT_NONE);
        auto const& spline = _player->movespline->_Spline();
        Walk(spline.length(spline.first() + 1));
        ExpectPoint(Place(), way[1]);
        ASSERT_EQ(_player->movespline->currentPathIdx(), 1);

        DoubleSpeed();
        ExpectOrdered(way, 2, 4);
    }

    TEST_F(PointMovementSpeedTest, GoesOnOverTheLastStretch)
    {
        PointsArray const way = Stairs(7.0f);
        Motion().MoveCornerWay(1, way, {}, FORCED_MOVEMENT_NONE);
        WalkPast(way[3], way[4], 3.0f);

        DoubleSpeed();
        ExpectOrdered(way, 4, 4);

        // Again on the same stretch, whose spline is two points long now
        Walk(100);
        DoubleSpeed();
        ExpectOrdered(way, 4, 4);
        ExpectArrives(way);
    }

    // One move packet carries about 250 yd each way
    TEST_F(PointMovementSpeedTest, GoesOnInAWayOfSeveralPieces)
    {
        PointsArray const way = Stairs(200.0f);
        Motion().MoveCornerWay(1, way, {}, FORCED_MOVEMENT_NONE);
        ExpectOrdered(way, 1, 2);
        EXPECT_EQ(Kept().size(), way.size());
        WalkPast(way[0], way[1], 50.0f);
        DoubleSpeed();
        ExpectOrdered(way, 1, 2);

        WalkPast(way[2], way[3], 50.0f);
        DoubleSpeed();
        ExpectOrdered(way, 3, 4);
        ASSERT_EQ(Kept().size(), 3u);
        ExpectPoint(Kept()[0], Place());
        ExpectPoint(Kept()[1], way[3]);
        ExpectPoint(Kept()[2], way[4]);
        ExpectArrives(way);
    }

    // A connection short enough to be walked, with a point between its ends: what is left of it still is the connection,
    // and none of its points is left out
    TEST_F(PointMovementSpeedTest, GoesOnOverAConnection)
    {
        PointsArray const way = {{0.0f, 0.0f, 30.0f}, {7.0f, 0.0f, 30.0f}, {7.75f, 0.0f, 30.0f}, {8.5f, 0.0f, 30.0f},
            {8.5f, 7.0f, 30.0f}};
        Stretches const stretches = {{1, 3, Acore::PathStretches::StretchKind::Connection}};
        Motion().MoveCornerWay(1, way, stretches, FORCED_MOVEMENT_NONE);
        WalkPast(way[1], way[2], 0.3f);

        DoubleSpeed();
        ExpectOrdered(way, 2, 4);
        Walk(10);
        DoubleSpeed();
        ExpectOrdered(way, 2, 4);
        ExpectArrives(way);
    }
}
