/*
 * This file is part of the mod-playerbots module for AzerothCore. See AUTHORS file for Copyright
 * information; released under GNU GPL v2 license, redistribute/modify under version 2 of the License,
 * or (at your option) any later version.
 */

// Offline selftest of the airborne arc (src/common/Navigation/JumpArc.h; jump movement JM1): the sweep against a fake
// world (cfraser's cases, mod-playerbots PR #3014), a player's numbers, the fall damage share, the height the core's
// spline formula gives, and how two ends are crossed. Run by the hub's tools/selftests.js (tests/selftests.json).

#include <algorithm>
#include <cmath>
#include <functional>
#include <iomanip>
#include <iostream>
#include <limits>
#include <optional>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include "JumpArc.h"

namespace
{
int passed = 0;
int failed = 0;

struct Message
{
    std::ostringstream text;

    template <class T>
    Message& operator<<(T const& value)
    {
        text << value;
        return *this;
    }
};

struct Failure
{
    int line;
    char const* what;

    void operator=(Message const& message) const
    {
        ++failed;
        std::cout << "FAIL line " << line << ": " << what << " " << message.text.str() << "\n";
    }
};

struct Case
{
    char const* name;
    void (*run)();
};

std::vector<Case>& Cases()
{
    static std::vector<Case> cases;
    return cases;
}

struct Register
{
    Register(char const* name, void (*run)()) { Cases().push_back({name, run}); }
};

bool Near(double a, double b, double tolerance)
{
    return std::fabs(a - b) <= tolerance;
}

// Equal within four units in the last place, as gtest compares floats.
bool FloatEqual(float a, float b)
{
    float const ulp = std::nextafter(std::fabs(b), std::numeric_limits<float>::infinity()) - std::fabs(b);
    return std::fabs(a - b) <= 4.0f * ulp;
}

// The forms of gtest the cases use: a failed ASSERT leaves its case, a failed EXPECT goes on.
#define TEST(suite, name)                                                                                              \
    void suite##_##name();                                                                                             \
    Register const register_##suite##_##name(#suite "." #name, &suite##_##name);                                       \
    void suite##_##name()
#define CHECK_THAT(condition, what)                                                                                    \
    if (condition)                                                                                                     \
        ++passed;                                                                                                      \
    else                                                                                                               \
        Failure{__LINE__, what} = Message()
#define ASSERT_THAT(condition, what)                                                                                   \
    if (condition)                                                                                                     \
        ++passed;                                                                                                      \
    else                                                                                                               \
        return Failure{__LINE__, what} = Message()
#define EXPECT_TRUE(a) CHECK_THAT((a), #a)
#define EXPECT_FALSE(a) CHECK_THAT(!(a), "not " #a)
#define EXPECT_EQ(a, b) CHECK_THAT((a) == (b), #a " == " #b)
#define EXPECT_LT(a, b) CHECK_THAT((a) < (b), #a " < " #b)
#define EXPECT_GT(a, b) CHECK_THAT((a) > (b), #a " > " #b)
#define EXPECT_GE(a, b) CHECK_THAT((a) >= (b), #a " >= " #b)
#define EXPECT_NEAR(a, b, tolerance) CHECK_THAT(Near((a), (b), (tolerance)), #a " near " #b)
#define EXPECT_FLOAT_EQ(a, b) CHECK_THAT(FloatEqual((a), (b)), #a " equals " #b)
#define ASSERT_EQ(a, b) ASSERT_THAT((a) == (b), #a " == " #b)
#define ASSERT_GE(a, b) ASSERT_THAT((a) >= (b), #a " >= " #b)
#define ASSERT_NEAR(a, b, tolerance) ASSERT_THAT(Near((a), (b), (tolerance)), #a " near " #b)

}  // namespace

using namespace Acore::JumpArc;

namespace
{
constexpr float RUN_SPEED = 7.0f;
constexpr float BACKOFF = 0.3f;

// Terrain from a height function, plus optional flat platforms, a wall plane at x = wallX, a ceiling plane and a
// liquid surface. Platforms are found only within the search distance, like VMAP floors; terrain is found from
// anywhere above it, like the heightmap.
struct FakeWorld : CollisionProbe
{
    struct Platform
    {
        float minX, maxX, z;
    };

    std::function<float(float, float)> terrain = [](float, float) { return 0.0f; };
    std::vector<Platform> platforms;
    float wallX = 1e9f;
    float ceilingZ = 1e9f;
    float liquidZ = NO_HEIGHT;
    float liquidFromX = -1e9f;
    float voidZ = -1e9f;
    float voidSlope = 0.0f;  // the map's lowest point rises this much per yard of x
    mutable uint32 rays = 0;

    bool RayHit(Point const& from, Point const& to, Point& hit) const override
    {
        ++rays;
        float best = 2.0f;
        if ((from.x - wallX) * (to.x - wallX) < 0.0f)
            best = (wallX - from.x) / (to.x - from.x);
        if ((from.z - ceilingZ) * (to.z - ceilingZ) < 0.0f)
            best = std::min(best, (ceilingZ - from.z) / (to.z - from.z));
        if (best > 1.0f)
            return false;

        float const length = std::hypot(to.x - from.x, to.y - from.y, to.z - from.z);
        float const pulled = std::max(0.0f, best - BACKOFF / length);
        hit = {from.x + (to.x - from.x) * pulled, from.y + (to.y - from.y) * pulled, from.z + (to.z - from.z) * pulled};
        return true;
    }

    float TerrainZ(float x, float y) const override { return terrain(x, y); }

    float FloorZ(float x, float y, float zFrom, float maxSearch) const override
    {
        float best = NO_HEIGHT;
        float const ground = terrain(x, y);
        if (ground > NO_HEIGHT && ground <= zFrom)
            best = ground;
        for (Platform const& platform : platforms)
            if (x >= platform.minX && x <= platform.maxX && platform.z <= zFrom && zFrom - platform.z <= maxSearch)
                best = std::max(best, platform.z);
        return best;
    }

    // Like the core, no water below the bed.
    float LiquidZ(float x, float y, float z) const override
    {
        return x >= liquidFromX && z <= liquidZ && z >= terrain(x, y) ? liquidZ : NO_HEIGHT;
    }

    float MinZ(float x, float) const override { return voidZ + voidSlope * x; }
};

Launch RunningJump(Point from)
{
    Launch launch;
    launch.position = from;
    launch.velocity.x = RUN_SPEED;
    launch.velocity.z = JUMP_VELOCITY;
    return launch;
}

uint32 TotalMs(Trajectory const& trajectory)
{
    uint32 total = 0;
    for (Segment const& segment : trajectory.segments)
        total += segment.durationMs;
    return total;
}

constexpr float FLAT_FLIGHT_SECONDS = 2.0f * JUMP_VELOCITY / GRAVITY;
}  // namespace

TEST(JumpArc, FlatJumpIsOneExactArc)
{
    FakeWorld world;
    Trajectory trajectory = Sweep(RunningJump({0.0f, 0.0f, 0.0f}), world);

    ASSERT_EQ(trajectory.outcome, Outcome::Landed);
    ASSERT_EQ(trajectory.segments.size(), 1u);
    EXPECT_NEAR(TotalMs(trajectory), FLAT_FLIGHT_SECONDS * 1000.0f, 2.0f);
    EXPECT_NEAR(trajectory.landing.x, RUN_SPEED * FLAT_FLIGHT_SECONDS, 0.02f);
    EXPECT_FLOAT_EQ(trajectory.landing.z, 0.0f);
    EXPECT_EQ(trajectory.segments[0].kind, SegmentKind::Parabolic);
}

TEST(JumpArc, InclineLandsEarly)
{
    FakeWorld world;
    world.terrain = [](float x, float) { return 0.3f * x; };
    Trajectory trajectory = Sweep(RunningJump({0.0f, 0.0f, 0.0f}), world);

    ASSERT_EQ(trajectory.outcome, Outcome::Landed);
    EXPECT_LT(trajectory.landing.x, RUN_SPEED * FLAT_FLIGHT_SECONDS - 0.5f);
    EXPECT_NEAR(trajectory.landing.z, 0.3f * trajectory.landing.x, 0.05f);
}

TEST(JumpArc, DeclineLandsLate)
{
    FakeWorld world;
    world.terrain = [](float x, float) { return -0.3f * x; };
    Trajectory trajectory = Sweep(RunningJump({0.0f, 0.0f, 0.0f}), world);

    ASSERT_EQ(trajectory.outcome, Outcome::Landed);
    EXPECT_GT(trajectory.landing.x, RUN_SPEED * FLAT_FLIGHT_SECONDS + 0.5f);
    EXPECT_NEAR(trajectory.landing.z, -0.3f * trajectory.landing.x, 0.05f);
}

TEST(JumpArc, WallStopsHorizontalTravelThenFallsStraightDown)
{
    FakeWorld world;
    world.platforms.push_back({-10.0f, 2.0f, 5.0f});
    world.wallX = 4.0f;
    Trajectory trajectory = Sweep(RunningJump({0.0f, 0.0f, 5.0f}), world);

    ASSERT_EQ(trajectory.outcome, Outcome::Landed);
    ASSERT_EQ(trajectory.segments.size(), 2u);
    Segment const& fall = trajectory.segments[1];
    EXPECT_FLOAT_EQ(fall.start.x, fall.end.x);
    EXPECT_LT(trajectory.landing.x, 4.0f);
    EXPECT_GT(trajectory.landing.x, 4.0f - 2.0f * BACKOFF);
    EXPECT_FLOAT_EQ(trajectory.landing.z, 0.0f);
}

TEST(JumpArc, CeilingBonkKillsLiftButKeepsMomentum)
{
    FakeWorld world;
    world.ceilingZ = 3.0f;
    Trajectory trajectory = Sweep(RunningJump({0.0f, 0.0f, 0.0f}), world);

    ASSERT_EQ(trajectory.outcome, Outcome::Landed);
    ASSERT_EQ(trajectory.segments.size(), 2u);
    EXPECT_FLOAT_EQ(trajectory.segments[1].startVz, 0.0f);
    EXPECT_LT(trajectory.segments[0].end.z + 2.03f, 3.0f);
    EXPECT_GT(trajectory.landing.x, trajectory.segments[0].end.x);
}

TEST(JumpArc, VerticalJumpSplitsAtTheApex)
{
    FakeWorld world;
    Launch launch;
    launch.velocity.z = JUMP_VELOCITY;
    Trajectory trajectory = Sweep(launch, world);

    ASSERT_EQ(trajectory.outcome, Outcome::Landed);
    ASSERT_EQ(trajectory.segments.size(), 2u);
    EXPECT_NEAR(trajectory.segments[0].end.z, JUMP_VELOCITY * JUMP_VELOCITY / (2.0f * GRAVITY), 0.01f);
    EXPECT_FLOAT_EQ(trajectory.landing.x, 0.0f);
    EXPECT_FLOAT_EQ(trajectory.landing.z, 0.0f);
}

TEST(JumpArc, FallFromTheGroundLandsInPlace)
{
    FakeWorld world;
    Launch launch;
    launch.position = {1.0f, 2.0f, -0.2f};
    Trajectory trajectory = Sweep(launch, world);

    ASSERT_EQ(trajectory.outcome, Outcome::Landed);
    EXPECT_TRUE(trajectory.segments.empty());
    EXPECT_FLOAT_EQ(trajectory.landing.z, 0.0f);
}

TEST(JumpArc, LiquidCatchesTheFall)
{
    FakeWorld world;
    world.terrain = [](float, float) { return -20.0f; };
    world.platforms.push_back({-10.0f, 1.0f, 10.0f});
    world.liquidZ = 0.0f;
    world.liquidFromX = 1.0f;
    Launch const launch = RunningJump({0.0f, 0.0f, 10.0f});
    Trajectory trajectory = Sweep(launch, world);

    // A client swims, and stops falling, once it sinks to swim depth.
    ASSERT_EQ(trajectory.outcome, Outcome::Liquid);
    EXPECT_FLOAT_EQ(trajectory.landing.z, -SWIM_DEPTH * launch.collisionHeight);
}

// Long falls take steps of many yards; one that passes the surface and ends below the bed still lands in the water.
TEST(JumpArc, LiquidCatchesALongFall)
{
    FakeWorld world;
    world.liquidZ = 5.0f;
    for (uint32 height = 60; height <= 250; ++height)
    {
        Launch launch;
        launch.position = {0.0f, 0.0f, static_cast<float>(height)};
        Trajectory trajectory = Sweep(launch, world);

        ASSERT_EQ(trajectory.outcome, Outcome::Liquid) << "falling from " << height;
        EXPECT_FLOAT_EQ(trajectory.landing.z, 5.0f - SWIM_DEPTH * launch.collisionHeight);
    }
}

// A client launched under the surface rises through the water and swims on from the apex.
TEST(JumpArc, LaunchUnderWaterSwimsOnFromTheApex)
{
    FakeWorld world;
    world.terrain = [](float, float) { return -50.0f; };
    world.liquidZ = 0.0f;
    Launch launch;
    launch.position = {0.0f, 0.0f, -10.0f};
    launch.velocity = {5.0f, 0.0f, 7.0f};
    Trajectory trajectory = Sweep(launch, world);

    float const apexTime = 7.0f / GRAVITY;
    ASSERT_EQ(trajectory.outcome, Outcome::Liquid);
    EXPECT_NEAR(trajectory.landing.x, 5.0f * apexTime, 0.001f);
    EXPECT_NEAR(trajectory.landing.z, -10.0f + 0.5f * 7.0f * apexTime, 0.001f);
}

// A fall that starts under the surface, such as a dismount while swimming, ends where it starts.
TEST(JumpArc, FallUnderWaterSwimsAtOnce)
{
    FakeWorld world;
    world.terrain = [](float, float) { return -50.0f; };
    world.liquidZ = 0.0f;
    Launch launch;
    launch.position = {0.0f, 0.0f, -10.0f};
    Trajectory trajectory = Sweep(launch, world);

    ASSERT_EQ(trajectory.outcome, Outcome::Liquid);
    EXPECT_TRUE(trajectory.segments.empty());
    EXPECT_FLOAT_EQ(trajectory.landing.z, -10.0f);
}

// Water too shallow to swim in does not catch a fall, short or long.
TEST(JumpArc, ShallowWaterLandsOnTheBed)
{
    FakeWorld world;
    world.liquidZ = 1.0f;
    for (uint32 height = 2; height <= 200; ++height)
    {
        Launch launch;
        launch.position = {0.0f, 0.0f, static_cast<float>(height)};
        Trajectory trajectory = Sweep(launch, world);

        ASSERT_EQ(trajectory.outcome, Outcome::Landed) << "falling from " << height;
        EXPECT_FLOAT_EQ(trajectory.landing.z, 0.0f);
    }
}

// Water under a floor does not catch a fall that lands on the floor.
TEST(JumpArc, FloorAboveTheWaterCatchesTheFall)
{
    FakeWorld world;
    world.terrain = [](float, float) { return -20.0f; };
    world.platforms.push_back({-10.0f, 10.0f, 3.0f});
    world.liquidZ = 0.0f;
    Launch launch;
    launch.position = {0.0f, 0.0f, 40.0f};
    Trajectory trajectory = Sweep(launch, world);

    ASSERT_EQ(trajectory.outcome, Outcome::Landed);
    EXPECT_FLOAT_EQ(trajectory.landing.z, 3.0f);
}

TEST(JumpArc, RefusesADropPastTheCap)
{
    FakeWorld world;
    world.platforms.push_back({-10.0f, 1.0f, 10.0f});
    Launch launch = RunningJump({0.0f, 0.0f, 10.0f});
    launch.minZ = 4.0f;

    EXPECT_EQ(Sweep(launch, world).outcome, Outcome::DropCap);
}

// The step that crosses the cap also reaches the floor: the floor is still too deep.
TEST(JumpArc, RefusesALandingJustPastTheCap)
{
    FakeWorld world;
    Launch launch;
    launch.position = {0.0f, 0.0f, 10.0f};
    launch.minZ = 4.0f;

    world.terrain = [](float, float) { return 3.9f; };
    EXPECT_EQ(Sweep(launch, world).outcome, Outcome::DropCap);

    world.terrain = [](float, float) { return 4.0f; };
    Trajectory const trajectory = Sweep(launch, world);
    ASSERT_EQ(trajectory.outcome, Outcome::Landed);
    EXPECT_FLOAT_EQ(trajectory.landing.z, 4.0f);
}

// Water takes no fall damage, so it catches a fall from far past the cap.
TEST(JumpArc, DeepWaterPastTheCapCatchesTheFall)
{
    FakeWorld world;
    world.liquidZ = 40.0f;
    Launch launch = RunningJump({0.0f, 0.0f, 400.0f});
    launch.minZ = 390.0f;
    Trajectory const trajectory = Sweep(launch, world);

    ASSERT_EQ(trajectory.outcome, Outcome::Liquid);
    EXPECT_FLOAT_EQ(trajectory.landing.z, 40.0f - SWIM_DEPTH * launch.collisionHeight);
}

TEST(JumpArc, NoSwimmingPastTheCapRefuses)
{
    Launch launch;
    launch.position = {0.0f, 0.0f, 400.0f};
    launch.minZ = 390.0f;

    // Too shallow to swim in.
    FakeWorld shallow;
    shallow.terrain = [](float, float) { return 39.5f; };
    shallow.liquidZ = 40.0f;
    EXPECT_EQ(Sweep(launch, shallow).outcome, Outcome::DropCap);

    // A ledge over the water comes first.
    FakeWorld ledge;
    ledge.liquidZ = 40.0f;
    ledge.platforms.push_back({-10.0f, 10.0f, 100.0f});
    EXPECT_EQ(Sweep(launch, ledge).outcome, Outcome::DropCap);

    // A water walker lands on the surface, as on a floor, and takes fall damage.
    FakeWorld deep;
    deep.liquidZ = 40.0f;
    launch.waterWalking = true;
    EXPECT_EQ(Sweep(launch, deep).outcome, Outcome::DropCap);
}

// The floor search finds terrain only from above it, so a step that ends under a hill's crest must not fall on through
// the hill into the void.
TEST(JumpArc, RandomHillsAlwaysLandOnTheGround)
{
    std::mt19937 random(1);
    std::uniform_real_distribution<float> unit(0.0f, 1.0f);
    for (uint32 i = 0; i < 2000; ++i)
    {
        float const heightX = unit(random) * 6.0f;
        float const frequencyX = 0.2f + unit(random) * 1.5f;
        float const phaseX = unit(random) * 6.0f;
        float const heightY = unit(random) * 6.0f;
        float const frequencyY = 0.2f + unit(random) * 1.5f;
        float const phaseY = unit(random) * 6.0f;
        float const ridge = unit(random) * 3.0f;
        float const ridgeFrequency = 0.3f + unit(random) * 0.7f;
        FakeWorld world;
        world.voidZ = -500.0f;
        world.terrain = [=](float x, float y)
        {
            return heightX * std::sin(frequencyX * x + phaseX) + heightY * std::sin(frequencyY * y + phaseY) +
                   ridge * std::abs(std::sin(ridgeFrequency * (x + y)));
        };

        Launch launch;
        launch.position = {unit(random) * 10.0f, unit(random) * 10.0f, 0.0f};
        launch.position.z = world.terrain(launch.position.x, launch.position.y) + unit(random) * 40.0f;
        float const heading = unit(random) * 6.2831853f;
        float const speed = unit(random) < 0.3f ? 0.0f : unit(random) * 25.0f;
        launch.velocity = {speed * std::cos(heading), speed * std::sin(heading), unit(random) * 20.0f - 5.0f};
        Trajectory const trajectory = Sweep(launch, world);

        ASSERT_EQ(trajectory.outcome, Outcome::Landed) << "launch " << i;
        ASSERT_NEAR(trajectory.landing.z, world.terrain(trajectory.landing.x, trajectory.landing.y), 0.05f)
            << "launch " << i;
    }
}

TEST(JumpArc, RefusesWhenThereIsNoFloor)
{
    FakeWorld world;
    world.terrain = [](float, float) { return NO_HEIGHT; };
    Launch launch = RunningJump({0.0f, 0.0f, 10.0f});
    launch.minZ = -500.0f;
    EXPECT_EQ(Sweep(launch, world).outcome, Outcome::DropCap);

    launch.minZ = NO_HEIGHT;
    EXPECT_EQ(Sweep(launch, world).outcome, Outcome::StepCap);
}

// A client falls on until it passes below the map, where the server kills it.
TEST(JumpArc, FallsIntoTheVoid)
{
    FakeWorld world;
    world.terrain = [](float, float) { return NO_HEIGHT; };
    world.voidZ = -500.0f;
    Trajectory trajectory = Sweep(RunningJump({0.0f, 0.0f, 10.0f}), world);

    ASSERT_EQ(trajectory.outcome, Outcome::Void);
    EXPECT_FALSE(trajectory.Landed());
    EXPECT_TRUE(trajectory.Ends());
    EXPECT_LT(trajectory.landing.z, -500.0f - VOID_DEPTH);
}

// Outland's lowest point can rise over a yard per yard, so the fall ends below it where the bot ends, not where it
// crossed.
TEST(JumpArc, VoidFallEndsBelowASlopingLowestPoint)
{
    FakeWorld world;
    world.terrain = [](float, float) { return NO_HEIGHT; };
    world.voidZ = -300.0f;
    world.voidSlope = 1.33f;
    Launch launch = RunningJump({0.0f, 0.0f, 10.0f});
    launch.velocity.x = 20.0f;
    Trajectory trajectory = Sweep(launch, world);

    ASSERT_EQ(trajectory.outcome, Outcome::Void);
    EXPECT_LT(trajectory.landing.z, world.MinZ(trajectory.landing.x, trajectory.landing.y) - VOID_DEPTH);
}

// A deliberate drop is refused at its cap before it reaches the void.
TEST(JumpArc, DropCapComesBeforeTheVoid)
{
    FakeWorld world;
    world.terrain = [](float, float) { return NO_HEIGHT; };
    world.voidZ = -500.0f;
    Launch launch = RunningJump({0.0f, 0.0f, 10.0f});
    launch.minZ = 4.0f;
    EXPECT_EQ(Sweep(launch, world).outcome, Outcome::DropCap);
}

// Floors and liquid above the map's lowest point still catch the fall.
TEST(JumpArc, FloorAboveTheVoidCatchesTheFall)
{
    FakeWorld world;
    world.voidZ = -1.0f;
    Trajectory trajectory = Sweep(RunningJump({0.0f, 0.0f, 10.0f}), world);
    ASSERT_EQ(trajectory.outcome, Outcome::Landed);
    EXPECT_FLOAT_EQ(trajectory.landing.z, 0.0f);

    world.terrain = [](float, float) { return -50.0f; };
    world.liquidZ = 0.0f;
    world.voidZ = -10.0f;
    EXPECT_EQ(Sweep(RunningJump({0.0f, 0.0f, 10.0f}), world).outcome, Outcome::Liquid);
}

TEST(JumpArc, LongFallReachesTerminalVelocityOnAStraightLine)
{
    FakeWorld world;
    Launch launch;
    launch.position = {0.0f, 0.0f, 300.0f};
    Trajectory trajectory = Sweep(launch, world);

    ASSERT_EQ(trajectory.outcome, Outcome::Landed);
    ASSERT_EQ(trajectory.segments.size(), 2u);
    EXPECT_EQ(trajectory.segments[0].kind, SegmentKind::Parabolic);
    EXPECT_EQ(trajectory.segments[1].kind, SegmentKind::Linear);
    EXPECT_NEAR(trajectory.segments[0].durationMs, TERMINAL_VELOCITY / GRAVITY * 1000.0f, 2.0f);
    float const terminalDrop = TERMINAL_VELOCITY * TERMINAL_VELOCITY / (2.0f * GRAVITY);
    float const expectedMs = (TERMINAL_VELOCITY / GRAVITY + (300.0f - terminalDrop) / TERMINAL_VELOCITY) * 1000.0f;
    EXPECT_NEAR(TotalMs(trajectory), expectedMs, 5.0f);
}

TEST(JumpArc, SlowFallGlidesFarWithFewRays)
{
    FakeWorld world;
    world.platforms.push_back({-10.0f, 1.0f, 40.0f});
    Launch launch = RunningJump({0.0f, 0.0f, 40.0f});
    launch.terminalVelocity = SAFE_FALL_TERMINAL_VELOCITY;
    Trajectory trajectory = Sweep(launch, world);

    ASSERT_EQ(trajectory.outcome, Outcome::Landed);
    EXPECT_GT(trajectory.landing.x, 40.0f);
    EXPECT_EQ(trajectory.segments.back().kind, SegmentKind::Linear);
    EXPECT_LT(world.rays, 85u);  // upstream's 60 and our low ray per chord
}

TEST(JumpArc, HoverLandsAboveTheFloor)
{
    FakeWorld world;
    Launch launch = RunningJump({0.0f, 0.0f, 1.0f});
    launch.landingOffset = 1.0f;
    Trajectory trajectory = Sweep(launch, world);

    ASSERT_EQ(trajectory.outcome, Outcome::Landed);
    EXPECT_FLOAT_EQ(trajectory.landing.z, 1.0f);
}

// A hop that reaches a ledge with its feet more than a step height below the top meets the ledge as a wall.
TEST(JumpArc, LedgeAboveTheStepHeightIsAWall)
{
    FakeWorld world;
    world.platforms.push_back({1.0f, 10.0f, 0.9f});
    Launch launch = RunningJump({0.0f, 0.0f, 0.0f});
    launch.velocity.z = 2.0f;
    Trajectory trajectory = Sweep(launch, world);

    ASSERT_EQ(trajectory.outcome, Outcome::Landed);
    EXPECT_LT(trajectory.landing.x, 1.0f);
    EXPECT_GT(trajectory.landing.x, 0.95f);
    EXPECT_FLOAT_EQ(trajectory.landing.z, 0.0f);
}

TEST(JumpArc, LedgeBelowTheStepHeightIsLandedOn)
{
    FakeWorld world;
    world.platforms.push_back({1.0f, 10.0f, 0.4f});
    Launch launch = RunningJump({0.0f, 0.0f, 0.0f});
    launch.velocity.z = 2.0f;
    Trajectory trajectory = Sweep(launch, world);

    ASSERT_EQ(trajectory.outcome, Outcome::Landed);
    EXPECT_GE(trajectory.landing.x, 1.0f);
    EXPECT_LT(trajectory.landing.x, 1.05f);
    EXPECT_FLOAT_EQ(trajectory.landing.z, 0.4f);
}

TEST(JumpArc, CeilingStopsAStandingJump)
{
    FakeWorld world;
    world.ceilingZ = 2.83f;
    Launch launch;
    launch.velocity.z = JUMP_VELOCITY;
    Trajectory trajectory = Sweep(launch, world);

    ASSERT_EQ(trajectory.outcome, Outcome::Landed);
    ASSERT_EQ(trajectory.segments.size(), 2u);
    float const headAtStop = trajectory.segments[0].end.z + launch.collisionHeight;
    EXPECT_LT(headAtStop, world.ceilingZ);
    EXPECT_GT(headAtStop, world.ceilingZ - 2.0f * BACKOFF);
    EXPECT_FLOAT_EQ(trajectory.segments[1].startVz, 0.0f);
    EXPECT_FLOAT_EQ(trajectory.landing.z, 0.0f);
}

// A knockup rises over a yard per chord, so the body's middle reaches the ceiling in the same chord as the head.
TEST(JumpArc, CeilingStopsAFastKnockup)
{
    FakeWorld world;
    world.ceilingZ = 4.8f;
    Launch launch;
    launch.velocity = {0.11f, 0.0f, std::sqrt(2.0f * GRAVITY * 20.0f)};  // a knockup's minimum drift
    Trajectory trajectory = Sweep(launch, world);

    ASSERT_EQ(trajectory.outcome, Outcome::Landed);
    ASSERT_EQ(trajectory.segments.size(), 2u);
    EXPECT_LT(trajectory.segments[0].end.z + launch.collisionHeight, world.ceilingZ);
    EXPECT_FLOAT_EQ(trajectory.segments[1].startVz, 0.0f);
    EXPECT_FLOAT_EQ(trajectory.landing.z, 0.0f);
}

// At terminal velocity a chord is half a second long; the stop still comes at the cliff, not at the chord's start.
TEST(JumpArc, CliffStopsAFastFallWhereItRises)
{
    FakeWorld world;
    world.terrain = [](float x, float) { return x < 5.0f ? 0.0f : 300.0f; };
    Launch launch;
    launch.position = {0.0f, 0.0f, 200.0f};
    launch.velocity = {RUN_SPEED, 0.0f, -TERMINAL_VELOCITY};
    Trajectory trajectory = Sweep(launch, world);

    ASSERT_EQ(trajectory.outcome, Outcome::Landed);
    EXPECT_LT(trajectory.landing.x, 5.0f);
    EXPECT_GT(trajectory.landing.x, 4.95f);
    EXPECT_FLOAT_EQ(trajectory.landing.z, 0.0f);
}

TEST(JumpArc, WaterWalkerLandsOnTheSurface)
{
    FakeWorld world;
    world.terrain = [](float, float) { return -20.0f; };
    world.platforms.push_back({-10.0f, 1.0f, 10.0f});
    world.liquidZ = 0.0f;
    world.liquidFromX = 1.0f;
    Launch launch = RunningJump({0.0f, 0.0f, 10.0f});
    launch.waterWalking = true;
    Trajectory trajectory = Sweep(launch, world);

    // A floor, so it takes fall damage.
    ASSERT_EQ(trajectory.outcome, Outcome::Landed);
    EXPECT_FLOAT_EQ(trajectory.landing.z, 0.0f);
}

TEST(JumpArc, WaterWalkerJumpsOffTheSurface)
{
    FakeWorld world;
    world.terrain = [](float, float) { return -20.0f; };
    world.liquidZ = 0.0f;
    Launch launch = RunningJump({0.0f, 0.0f, 0.0f});
    launch.waterWalking = true;
    Trajectory trajectory = Sweep(launch, world);

    ASSERT_EQ(trajectory.outcome, Outcome::Landed);
    EXPECT_NEAR(trajectory.landing.x, RUN_SPEED * FLAT_FLIGHT_SECONDS, 0.02f);
    EXPECT_FLOAT_EQ(trajectory.landing.z, 0.0f);

    // Standing on it, it does not fall in.
    launch.velocity = {};
    trajectory = Sweep(launch, world);
    ASSERT_EQ(trajectory.outcome, Outcome::Landed);
    EXPECT_TRUE(trajectory.segments.empty());
    EXPECT_FLOAT_EQ(trajectory.landing.z, 0.0f);
}

TEST(JumpArcSegment, AmplitudeAndVelocityMatchTheSplineMath)
{
    EXPECT_FLOAT_EQ(ParabolicAmplitude(1000), GRAVITY / 8.0f);
    EXPECT_FLOAT_EQ(ParabolicAmplitude(500), GRAVITY / 32.0f);

    Segment segment{{0.0f, 0.0f, 0.0f}, {3.0f, 4.0f, 0.0f}, 500, 0.0f, SegmentKind::Parabolic};
    EXPECT_FLOAT_EQ(SegmentVelocity(segment), 10.0f);
    segment.durationMs = 0;
    EXPECT_FLOAT_EQ(SegmentVelocity(segment), 0.0f);
}

TEST(JumpArcSegment, SplineFollowsGravityExactly)
{
    FakeWorld world;
    Trajectory trajectory = Sweep(RunningJump({0.0f, 0.0f, 0.0f}), world);
    ASSERT_EQ(trajectory.segments.size(), 1u);
    Segment const& segment = trajectory.segments[0];

    for (uint32 ms = 0; ms <= segment.durationMs; ms += 100)
    {
        float const t = ms / 1000.0f;
        EXPECT_NEAR(PositionAt(segment, ms).z, JUMP_VELOCITY * t - 0.5f * GRAVITY * t * t, 0.01f) << ms;
        EXPECT_NEAR(VerticalSpeedAt(segment, ms), JUMP_VELOCITY - GRAVITY * t, 0.02f) << ms;
    }
}

TEST(JumpArcSegment, MidArcRelaunchContinuesTheSameArc)
{
    Segment segment{{0.0f, 0.0f, 10.0f}, {6.0f, 2.0f, 4.0f}, 900, 3.0f, SegmentKind::Parabolic};
    for (uint32 cut : {0u, 150u, 450u, 899u})
    {
        Segment const rest = Remainder(segment, cut);
        EXPECT_EQ(rest.durationMs, segment.durationMs - cut);
        for (uint32 ms = 0; ms <= rest.durationMs; ms += 50)
        {
            Point const expected = PositionAt(segment, cut + ms);
            Point const actual = PositionAt(rest, ms);
            EXPECT_NEAR(actual.x, expected.x, 0.001f);
            EXPECT_NEAR(actual.y, expected.y, 0.001f);
            EXPECT_NEAR(actual.z, expected.z, 0.001f);
        }
    }
}

namespace
{
Launch Walk(Point from)
{
    Launch launch;
    launch.position = from;
    launch.velocity.x = RUN_SPEED;
    return launch;
}

constexpr float WALK_LIMIT = 10.0f;
}  // namespace

TEST(JumpArcWalkOff, WalksToTheEdgeThenFalls)
{
    FakeWorld world;
    world.platforms.push_back({-100.0f, 3.0f, 10.0f});
    Trajectory trajectory = WalkOff(Walk({0.0f, 0.0f, 10.0f}), world, WALK_LIMIT);

    ASSERT_EQ(trajectory.outcome, Outcome::Landed);
    ASSERT_GE(trajectory.segments.size(), 2u);
    Segment const& walk = trajectory.segments.front();
    EXPECT_EQ(walk.kind, SegmentKind::Linear);
    EXPECT_FLOAT_EQ(walk.end.x, 3.5f);
    EXPECT_FLOAT_EQ(walk.end.z, 10.0f);
    EXPECT_EQ(walk.durationMs, 500u);
    EXPECT_FLOAT_EQ(trajectory.takeoff.x, 3.5f);
    EXPECT_FLOAT_EQ(trajectory.takeoff.z, 10.0f);

    // Leaves the edge at run speed with no vertical speed.
    float const fallSeconds = std::sqrt(2.0f * 10.0f / GRAVITY);
    EXPECT_FLOAT_EQ(trajectory.landing.z, 0.0f);
    EXPECT_NEAR(trajectory.landing.x, 3.5f + RUN_SPEED * fallSeconds, 0.05f);
}

TEST(JumpArcWalkOff, FollowsStepsDownToTheEdge)
{
    FakeWorld world;
    world.platforms.push_back({-100.0f, 1.0f, 10.0f});
    world.platforms.push_back({1.0f, 2.0f, 9.6f});
    world.platforms.push_back({2.0f, 3.0f, 9.2f});
    Trajectory trajectory = WalkOff(Walk({0.0f, 0.0f, 10.0f}), world, WALK_LIMIT);

    ASSERT_EQ(trajectory.outcome, Outcome::Landed);
    EXPECT_FLOAT_EQ(trajectory.takeoff.x, 3.5f);
    EXPECT_FLOAT_EQ(trajectory.takeoff.z, 9.2f);
    EXPECT_FLOAT_EQ(trajectory.landing.z, 0.0f);
}

// The fall counts from the edge, above where the walk began.
TEST(JumpArcWalkOff, ClimbsToTheEdgeThenFalls)
{
    FakeWorld world;
    world.platforms.push_back({-100.0f, 1.0f, 10.0f});
    world.platforms.push_back({1.0f, 2.0f, 10.4f});
    world.platforms.push_back({2.0f, 3.0f, 10.8f});
    Trajectory trajectory = WalkOff(Walk({0.0f, 0.0f, 10.0f}), world, WALK_LIMIT);

    ASSERT_EQ(trajectory.outcome, Outcome::Landed);
    EXPECT_FLOAT_EQ(trajectory.takeoff.x, 3.5f);
    EXPECT_FLOAT_EQ(trajectory.takeoff.z, 10.8f);
    EXPECT_FLOAT_EQ(trajectory.landing.z, 0.0f);
}

TEST(JumpArcWalkOff, NoEdgeInReachRefuses)
{
    FakeWorld world;
    Trajectory trajectory = WalkOff(Walk({0.0f, 0.0f, 0.0f}), world, WALK_LIMIT);

    EXPECT_EQ(trajectory.outcome, Outcome::StepCap);
    EXPECT_TRUE(trajectory.segments.empty());
}

TEST(JumpArcWalkOff, WallBeforeTheEdgeRefuses)
{
    FakeWorld world;
    world.platforms.push_back({-100.0f, 3.0f, 10.0f});
    world.wallX = 2.2f;
    Trajectory trajectory = WalkOff(Walk({0.0f, 0.0f, 10.0f}), world, WALK_LIMIT);

    EXPECT_EQ(trajectory.outcome, Outcome::StepCap);
    EXPECT_TRUE(trajectory.segments.empty());
}

TEST(JumpArcWalkOff, StandingStillRefuses)
{
    FakeWorld world;
    Launch launch = Walk({0.0f, 0.0f, 10.0f});
    launch.velocity.x = 0.0f;
    world.platforms.push_back({-100.0f, 3.0f, 10.0f});

    EXPECT_EQ(WalkOff(launch, world, WALK_LIMIT).outcome, Outcome::StepCap);
}

namespace
{
// A player's numbers: the arc's height, the time in the air and the distance on level ground, running unmounted.
TEST(JumpArc, PlayerNumbers)
{
    EXPECT_NEAR(ApexHeight(JUMP_VELOCITY), 1.64f, 0.005f);
    std::optional<float> const level = AirTime(0.0f, JUMP_VELOCITY);
    ASSERT_THAT(level.has_value(), "a level jump has an air time");
    EXPECT_NEAR(*level, 0.825f, 0.005f);
    EXPECT_NEAR(RUN_SPEED * *level, 5.8f, 0.05f);

    // A 1.5 yd ledge is cleared from 2.0 yd on and landed on at 3.7 yd.
    float const clearTime =
        (JUMP_VELOCITY - std::sqrt(JUMP_VELOCITY * JUMP_VELOCITY - 2.0f * GRAVITY * 1.5f)) / GRAVITY;
    EXPECT_NEAR(RUN_SPEED * clearTime, 2.0f, 0.05f);
    std::optional<float> const ledge = AirTime(1.5f, JUMP_VELOCITY);
    ASSERT_THAT(ledge.has_value(), "a 1.5 yd ledge is under the apex");
    EXPECT_NEAR(RUN_SPEED * *ledge, 3.7f, 0.05f);

    EXPECT_TRUE(Reaches(5.7f, 0.0f, RUN_SPEED, JUMP_VELOCITY));
    EXPECT_FALSE(Reaches(5.9f, 0.0f, RUN_SPEED, JUMP_VELOCITY));
    EXPECT_FALSE(Reaches(0.1f, 1.7f, RUN_SPEED, JUMP_VELOCITY));
}

// The sweep and the closed numbers say the same, also past terminal velocity.
TEST(JumpArc, ClosedNumbersMatchTheSweep)
{
    FakeWorld world;
    for (float height : {0.0f, 5.0f, 40.0f, 300.0f})
    {
        world.terrain = [](float, float) { return 0.0f; };
        Launch const launch = RunningJump({0.0f, 0.0f, height});
        world.platforms = {{-10.0f, 0.5f, height}};
        Trajectory const trajectory = Sweep(launch, world);
        std::optional<float> const time = AirTime(-height, JUMP_VELOCITY);
        ASSERT_THAT(time.has_value(), "a drop has an air time");
        EXPECT_NEAR(TotalMs(trajectory), *time * 1000.0f, 5.0f) << height;
    }
}

TEST(JumpArc, FallDamageShare)
{
    EXPECT_EQ(FallDamageShare(13.4f), 0.0f);
    EXPECT_NEAR(FallDamageShare(20.0f), 0.117f, 0.0005f);
    EXPECT_EQ(FallDamageShare(20.0f, 7), 0.0f);
    EXPECT_NEAR(FallDamageShare(30.0f, 10), 0.018f * 20.0f - 0.2426f, 0.0001f);
}

// The core's spline gives a parabolic move this height (MoveSpline.cpp:68 computeParabolicElevation, with the
// acceleration init_spline sets at :189); the arc's segments must fly it.
TEST(JumpArc, SplineFormulaIsTheArc)
{
    for (float rise : {0.0f, 1.2f, -8.0f})
    {
        std::optional<float> const time = AirTime(rise, JUMP_VELOCITY);
        ASSERT_THAT(time.has_value(), "within the apex");
        uint32 const durationMs = static_cast<uint32>(std::lround(*time * 1000.0f));
        float const duration = durationMs / 1000.0f;
        float const acceleration = ParabolicAmplitude(durationMs) * 8.0f / (duration * duration);
        for (uint32 i = 1; i <= 10; ++i)
        {
            float const t = duration * i / 10.0f;
            float const spline = rise * t / duration + (duration - t) * 0.5f * acceleration * t;
            EXPECT_NEAR(spline, JUMP_VELOCITY * t - 0.5f * GRAVITY * t * t, 0.01f) << "rise " << rise << " at " << t;
        }
    }
}

// One row of the table of how two ends are crossed, and a changed rule under which it must not hold.
void Row(char const* name, float distance, float rise, bool fromWater, bool intoWater, Crossing how,
         CrossingRules const& mutant)
{
    CrossingPlan const plan = HowToCross(distance, rise, RUN_SPEED, fromWater, intoWater);
    CHECK_THAT(plan.how == how, name) << "answered " << static_cast<int>(plan.how);
    CHECK_THAT(plan.how != Crossing::Jump && plan.how != Crossing::RunOff || plan.speed <= RUN_SPEED, name)
        << "flies faster than the unit: " << plan.speed;
    CrossingPlan const changed = HowToCross(distance, rise, RUN_SPEED, fromWater, intoWater, mutant);
    CHECK_THAT(changed.how != how, name) << "the mutant still passes";
}

TEST(JumpArc, HowToCross)
{
    CrossingRules noStep, shortGap, longGap, noJumpOff, floating, low, high, fast, dry;
    noStep.walkRise = 0.5f;
    shortGap.walkGap = 1.0f;
    longGap.walkGap = 10.0f;
    noJumpOff.runOffUpSpeed = JUMP_VELOCITY;
    floating.walkRise = 6.0f;
    low.jumpUpSpeed = 7.0f;
    high.jumpUpSpeed = 9.0f;
    fast.jumpUpSpeed = 12.0f;
    dry.water = false;

    Row("a step up is walked", 2.0f, 1.07f, false, false, Crossing::Walk, noStep);
    Row("a step down is walked", 2.0f, -1.07f, false, false, Crossing::Walk, noStep);
    Row("close ends are walked", 1.5f, 0.0f, false, false, Crossing::Walk, shortGap);
    Row("a gap is jumped", 4.0f, 0.0f, false, false, Crossing::Jump, longGap);
    Row("a fall is run off", 3.0f, -5.0f, false, false, Crossing::RunOff, floating);
    Row("a run-off that falls short is jumped", 6.0f, -5.0f, false, false, Crossing::Jump, noJumpOff);
    Row("a rise within the arc is jumped", 3.0f, 1.5f, false, false, Crossing::Jump, low);
    Row("a rise above the arc has no arc", 3.0f, 1.7f, false, false, Crossing::NoArc, high);
    Row("too far for the speed waits", 8.0f, 0.0f, false, false, Crossing::TooSlow, fast);
    Row("into water is run off", 12.0f, -5.0f, false, true, Crossing::RunOff, dry);
    Row("a bank is climbed out of water", 3.0f, 1.5f, true, false, Crossing::Walk, dry);

    // A jump down to a fixed point flies at distance over air time; a snared unit waits.
    CrossingPlan const level = HowToCross(4.0f, 0.0f, RUN_SPEED);
    EXPECT_NEAR(level.speed * level.airTime, 4.0f, 0.001f);
    EXPECT_EQ(HowToCross(4.0f, 0.0f, 3.5f).how, Crossing::TooSlow);
}

// The closed numbers over a grid that crosses every edge, for a copy of them in another language (wow-bots,
// tools/nav/lib/jump-arc.js) to be held to: one line per input, floats with nine digits so they round-trip.
void PrintTable()
{
    float const rises[] = {-400.0f, -100.0f, -93.8f, -30.0f, -14.0f, -13.48f, -13.0f, -5.0f, -1.08f, -1.07f,
                           0.0f,    1.07f,   1.08f,  1.5f,   1.63f,  1.65f,   3.0f};
    float const distances[] = {0.0f, 1.5f, 2.0f, 2.01f, 3.0f, 4.0f, 5.7f, 5.8f, 6.0f, 8.0f, 12.0f, 40.0f};
    float const speeds[] = {3.5f, RUN_SPEED};
    float const falls[] = {0.0f, 13.0f, 13.47f, 13.48f, 13.5f, 20.0f, 30.0f, 50.0f, 70.0f, 100.0f, 400.0f};
    float const ups[] = {0.0f, JUMP_VELOCITY, 12.0f};
    bool const water[][2] = {{false, false}, {true, false}, {false, true}};

    std::cout << std::setprecision(9);
    for (float up : ups)
    {
        std::cout << "apex " << up << ' ' << ApexHeight(up) << '\n';
        for (float rise : rises)
        {
            std::optional<float> const time = AirTime(rise, up);
            std::cout << "air " << rise << ' ' << up << ' ' << (time ? *time : -1.0f) << '\n';
            for (float distance : distances)
                std::cout << "reach " << distance << ' ' << rise << ' ' << RUN_SPEED << ' ' << up << ' '
                          << Reaches(distance, rise, RUN_SPEED, up) << '\n';
        }
    }
    for (float fall : falls)
        for (int32 safeFall : {0, 17})
            std::cout << "fall " << fall << ' ' << safeFall << ' ' << FallDamageShare(fall, safeFall) << '\n';
    for (float distance : distances)
        for (float rise : rises)
            for (float speed : speeds)
                for (auto const& in : water)
                {
                    CrossingPlan const plan = HowToCross(distance, rise, speed, in[0], in[1]);
                    std::cout << "cross " << distance << ' ' << rise << ' ' << speed << ' ' << in[0] << ' ' << in[1]
                              << ' ' << static_cast<int>(plan.how) << ' ' << plan.speed << ' ' << plan.airTime
                              << '\n';
                }
}
}  // namespace

int main(int argc, char** argv)
{
    if (argc > 1 && std::string(argv[1]) == "--table")
    {
        PrintTable();
        return 0;
    }

    for (Case const& test : Cases())
        test.run();
    std::cout << "jump-arc: " << passed << " passed, " << failed << " failed\n";
    return failed ? 1 : 0;
}
