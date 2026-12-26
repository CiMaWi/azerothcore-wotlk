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

// Offline selftest of the question about one arc (src/server/game/Movement/JumpAsk.h; jump movement JM10): each
// landing and each block by its name, on worlds built of boxes. Run by the hub's tools/selftests.js
// (tests/selftests.json).

#include "JumpAsk.h"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <string>
#include <utility>
#include <vector>

using namespace Acore::JumpArc;

namespace
{
int passed = 0;
int failed = 0;

constexpr float RUN_SPEED = 7.0f;
constexpr float BACKOFF = 0.3f;
constexpr float HALF_PI = 1.57079633f;

struct Box
{
    float min[3];
    float max[3];

    bool Over(float x, float y) const { return x >= min[0] && x <= max[0] && y >= min[1] && y <= max[1]; }
};

// Solid boxes: rays meet their sides, feet their tops. No terrain. A pool's water fills everything under its surface
// over its box.
struct BoxWorld : CollisionProbe
{
    std::vector<Box> boxes;
    std::vector<Box> pools;
    float lowest = -1.0e9f;

    BoxWorld& Add(float minX, float maxX, float minZ, float maxZ)
    {
        boxes.push_back({{minX, -5.0f, minZ}, {maxX, 5.0f, maxZ}});
        return *this;
    }

    bool RayHit(Point const& from, Point const& to, Point& hit) const override
    {
        float const start[3] = {from.x, from.y, from.z};
        float const way[3] = {to.x - from.x, to.y - from.y, to.z - from.z};
        float nearest = 2.0f;
        for (Box const& box : boxes)
        {
            float enter = -1.0f;
            float leave = 2.0f;
            for (int axis = 0; axis < 3; ++axis)
            {
                if (std::fabs(way[axis]) < 1.0e-6f)
                {
                    if (start[axis] < box.min[axis] || start[axis] > box.max[axis])
                        enter = 3.0f;

                    continue;
                }

                float const a = (box.min[axis] - start[axis]) / way[axis];
                float const b = (box.max[axis] - start[axis]) / way[axis];
                enter = std::max(enter, std::min(a, b));
                leave = std::min(leave, std::max(a, b));
            }

            if (enter >= 0.0f && enter <= 1.0f && enter <= leave)
                nearest = std::min(nearest, enter);
        }

        if (nearest > 1.0f)
            return false;

        float const pulled = std::max(0.0f, nearest - BACKOFF / std::hypot(way[0], way[1], way[2]));
        hit = {start[0] + way[0] * pulled, start[1] + way[1] * pulled, start[2] + way[2] * pulled};
        return true;
    }

    float TerrainZ(float, float) const override { return NO_HEIGHT; }

    float FloorZ(float x, float y, float zFrom, float maxSearch) const override
    {
        float best = NO_HEIGHT;
        for (Box const& box : boxes)
            if (box.Over(x, y) && box.max[2] <= zFrom && zFrom - box.max[2] <= maxSearch)
                best = std::max(best, box.max[2]);

        return best;
    }

    float LiquidZ(float x, float y, float z) const override
    {
        for (Box const& pool : pools)
            if (pool.Over(x, y) && z >= pool.min[2] && z <= pool.max[2])
                return pool.max[2];

        return NO_HEIGHT;
    }

    float MinZ(float, float) const override { return lowest; }
};

// Polygon i + 1 covers part i on the map, within 7 yd of its top. Without parts the mesh is everywhere (polygon 99).
struct Mesh : FloorPlaces
{
    std::vector<Box> parts;

    uint64 PolygonAt(Point const& point) const override
    {
        for (std::size_t i = 0; i < parts.size(); ++i)
            if (parts[i].Over(point.x, point.y) && std::fabs(point.z - parts[i].max[2]) <= 7.0f)
                return i + 1;

        return parts.empty() ? 99 : 0;
    }
};

Mesh const EVERYWHERE;

Question Jump(float x)
{
    Question question;
    question.from = {x, 0.0f, 0.0f};
    question.speed = RUN_SPEED;
    question.damageLimit = 0.15f;
    return question;
}

Question RunOff(float x)
{
    Question question = Jump(x);
    question.how = Takeoff::RunOff;
    return question;
}

void Check(bool condition, std::string const& name, Answer const& answer)
{
    if (condition)
    {
        ++passed;
        return;
    }

    ++failed;
    std::cout << "FAIL " << name << ": " << BlockName(answer.block) << " at " << answer.arc.landing.x << " "
              << answer.arc.landing.y << " " << answer.arc.landing.z << ", polygon " << answer.polygon << ", air "
              << answer.airTime << " s, damage " << answer.damage << "\n";
}

void Blocked(std::string const& name, Answer const& answer, char const* block)
{
    Check(answer.block != Block::None && std::string(BlockName(answer.block)) == block, name, answer);
}

// The point and the time in the air by the closed formulas, not by the sweep's own numbers.
void Lands(std::string const& name, Answer const& answer, float takeoffX, float z, float upSpeed)
{
    float const time = AirTime(z, upSpeed).value_or(-1.0f);
    Point const& at = answer.arc.landing;
    Check(answer.block == Block::None && answer.polygon && answer.arc.outcome == Outcome::Landed &&
              std::fabs(at.x - takeoffX - RUN_SPEED * time) < 0.05f && std::fabs(at.y) < 0.01f &&
              std::fabs(at.z - z) < 0.01f && std::fabs(answer.airTime - time) < 0.005f,
          name, answer);
}

// The bank left of x = 0, at height 0.
BoxWorld Bank()
{
    BoxWorld world;
    world.Add(-20.0f, 0.0f, -50.0f, 0.0f);
    return world;
}

// The bank and the ground right of it, `depth` below.
BoxWorld Cliff(float depth)
{
    BoxWorld world = Bank();
    world.Add(0.0f, 60.0f, -200.0f, -depth);
    return world;
}

BoxWorld Flat()
{
    return Cliff(0.0f);
}

void Landings()
{
    // The walk goes on in steps of half a yard: from 0.6 yd before the edge it leaves the ground 0.4 yd past it.
    Lands("a drop is run off", Ask(RunOff(-0.6f), Cliff(5.0f), EVERYWHERE), 0.4f, -5.0f, 0.0f);
    Lands("a level jump", Ask(Jump(0.0f), Flat(), EVERYWHERE), 0.0f, 0.0f, JUMP_VELOCITY);

    BoxWorld ledge = Flat();
    ledge.Add(3.0f, 10.0f, 0.0f, 1.3f);
    Lands("a ledge 1.3 yd up is jumped onto", Ask(Jump(0.0f), ledge, EVERYWHERE), 0.0f, 1.3f, JUMP_VELOCITY);

    BoxWorld gap = Bank();
    gap.Add(4.0f, 20.0f, -50.0f, 0.0f);
    Lands("a gap of 4 yd is jumped", Ask(Jump(-0.2f), gap, EVERYWHERE), -0.2f, 0.0f, JUMP_VELOCITY);

    Question north = Jump(0.0f);
    north.angle = HALF_PI;
    north.from.x = 1.0f;
    BoxWorld field;
    field.boxes.push_back({{-20.0f, -20.0f, -1.0f}, {20.0f, 20.0f, 0.0f}});
    Answer const turned = Ask(north, field, EVERYWHERE);
    Check(turned.block == Block::None && std::fabs(turned.arc.landing.x - 1.0f) < 0.01f &&
              std::fabs(turned.arc.landing.y - RUN_SPEED * AirTime(0.0f, JUMP_VELOCITY).value_or(0.0f)) < 0.05f,
          "the angle is the game's: a quarter turn is y", turned);
}

void Blocks()
{
    BoxWorld high = Flat();
    high.Add(3.0f, 10.0f, 0.0f, 2.5f);
    Blocked("a ledge 2.5 yd up", Ask(Jump(0.0f), high, EVERYWHERE), "wall");

    // A jump carries 5.8 yd: it comes down against the far bank.
    BoxWorld gap = Bank();
    gap.Add(7.0f, 20.0f, -50.0f, 0.0f).Add(0.0f, 7.0f, -50.0f, -5.0f);
    Blocked("a gap of 7 yd", Ask(Jump(-0.2f), gap, EVERYWHERE), "wall");

    // The same gap without a far bank in reach: its ground takes the jump.
    Lands("a gap too wide lands on its ground", Ask(Jump(-0.2f), Cliff(5.0f), EVERYWHERE), -0.2f, -5.0f, JUMP_VELOCITY);

    BoxWorld railing = Flat();
    railing.Add(0.3f, 0.4f, 0.0f, 1.2f);
    Blocked("a railing at the take-off", Ask(Jump(0.0f), railing, EVERYWHERE), "wall");
    BoxWorld farther = Flat();
    farther.Add(3.0f, 3.1f, 0.0f, 1.2f);
    Lands("the same railing under the apex", Ask(Jump(0.0f), farther, EVERYWHERE), 0.0f, 0.0f, JUMP_VELOCITY);

    BoxWorld low = Flat();
    low.Add(-5.0f, 20.0f, 3.0f, 3.2f);
    Blocked("a low ceiling", Ask(Jump(0.0f), low, EVERYWHERE), "ceiling");

    BoxWorld wall = Flat();
    wall.Add(4.0f, 4.5f, 0.0f, 6.0f);
    Answer const walled = Ask(Jump(0.0f), wall, EVERYWHERE);
    Blocked("a wall before the landing", walled, "wall");
    // A wall behind the landing blocks nothing.
    BoxWorld behind = Flat();
    behind.Add(6.2f, 6.5f, 0.0f, 6.0f);
    Lands("a wall behind the landing", Ask(Jump(0.0f), behind, EVERYWHERE), 0.0f, 0.0f, JUMP_VELOCITY);
    BoxWorld fenced = Bank();
    fenced.Add(-0.3f, 0.0f, 0.0f, 3.0f);
    Blocked("a wall on the walk to the edge", Ask(RunOff(-1.5f), fenced, EVERYWHERE), "wall");

    Question fall = Jump(0.0f);
    fall.forced = true;
    Answer const slid = Ask(fall, wall, EVERYWHERE);
    Check(slid.block == Block::None && slid.polygon && slid.arc.landing.x < 4.0f && slid.arc.landing.x > 3.0f &&
              std::fabs(slid.arc.landing.z) < 0.01f,
          "a forced fall slides down the wall", slid);

    Blocked("no edge within the walk", Ask(RunOff(-5.0f), Cliff(5.0f), EVERYWHERE), "no_floor");
    Question endless = Jump(0.0f);
    endless.damageLimit = std::numeric_limits<float>::infinity();
    Blocked("a fall that never ends", Ask(endless, Bank(), EVERYWHERE), "no_floor");

    BoxWorld pit = Bank();
    pit.lowest = -10.0f;
    Blocked("nothing under the arc", Ask(Jump(0.0f), pit, EVERYWHERE), "void");
}

// Every thin rail that stands higher than the body's lower end where the arc passes blocks, and no lower one does,
// wherever the sweep's pieces end.
void Rails()
{
    float const step = Question().stepHeight;
    auto const feet = [](float x)
    {
        float const time = x / RUN_SPEED;
        return JUMP_VELOCITY * time - 0.5f * GRAVITY * time * time;
    };
    for (int height = 7; height <= 24; ++height)
        for (int i = 5; i < 283; ++i)
        {
            float const top = 0.1f * static_cast<float>(height);
            float const at = 0.02f * static_cast<float>(i);
            // Between its two edges the arc rises or sinks past the rail's top: either answer is right there.
            float const lower = std::min(feet(at), feet(at + 0.1f)) + step;
            float const upper = std::max(feet(at), feet(at + 0.1f)) + step;
            if (top > lower - 0.05f && top < upper + 0.05f)
                continue;

            BoxWorld world = Flat();
            world.Add(at, at + 0.1f, 0.0f, top);
            Question const question = Jump(0.0f);
            Answer const answer = Ask(question, world, EVERYWHERE);
            // One higher than the body can meet the head first.
            bool const blocked =
                answer.block == Block::Wall || (answer.block == Block::Ceiling && top > question.collisionHeight);
            Check(top > lower ? blocked : answer.block == Block::None,
                  "a rail " + std::to_string(top) + " high at " + std::to_string(at), answer);
        }

    // On a slope the way goes along the floor: no wall, up or down.
    for (float slope : {-1.0f, -0.5f, 0.5f, 1.0f})
        for (int start = 0; start < 20; ++start)
        {
            BoxWorld world;
            for (int i = -20; i < 400; ++i)
            {
                float const x = 0.05f * static_cast<float>(i);
                world.Add(x, x + 0.05f, -60.0f, slope * x);
            }

            Question question = Jump(0.017f * static_cast<float>(start));
            question.from.z = world.FloorZ(question.from.x, 0.0f, 10.0f, 100.0f);
            Answer const answer = Ask(question, world, EVERYWHERE);
            Check(answer.block == Block::None, "a jump on a slope of " + std::to_string(slope), answer);
        }

    BoxWorld edge = Bank();
    edge.Add(-0.4f, -0.3f, 0.0f, 0.9f);
    Blocked("a rail on the walk to the edge", Ask(RunOff(-0.6f), edge, EVERYWHERE), "wall");
    BoxWorld curb = Cliff(5.0f);
    curb.Add(-0.4f, -0.3f, 0.0f, 0.5f);
    Lands("a curb on the walk to the edge", Ask(RunOff(-0.6f), curb, EVERYWHERE), 0.4f, -5.0f, 0.0f);
}

void MeshAnswers()
{
    Mesh banks;
    banks.parts.push_back({{-20.0f, -5.0f, -1.0f}, {0.0f, 5.0f, 0.0f}});
    banks.parts.push_back({{8.0f, -5.0f, -1.0f}, {20.0f, 5.0f, 0.0f}});
    Answer const off = Ask(Jump(0.0f), Flat(), banks);
    Blocked("a landing off the floor", off, "off_mesh");
    Check(off.arc.Landed() && std::fabs(off.arc.landing.z) < 0.01f, "its point is told all the same", off);
    Answer const on = Ask(Jump(3.0f), Flat(), banks);
    Check(on.block == Block::None && on.polygon == 2, "a landing on the second polygon", on);

    // A platform in a gap 12 yd wide, asked again after each move.
    BoxWorld world = Bank();
    world.lowest = -10.0f;
    world.Add(12.0f, 20.0f, -50.0f, 0.0f).Add(4.0f, 8.0f, -1.0f, 0.0f);
    Mesh mesh;
    mesh.parts.push_back({{4.0f, -5.0f, -1.0f}, {8.0f, 5.0f, 0.0f}});
    auto const moveTo = [&world](float x, float top)
    {
        Box& platform = world.boxes.back();
        platform = {{x, -5.0f, top - 1.0f}, {x + 4.0f, 5.0f, top}};
    };
    Lands("the platform is there", Ask(Jump(0.0f), world, mesh), 0.0f, 0.0f, JUMP_VELOCITY);
    moveTo(4.0f, -1.5f);
    Lands("the platform sank 1.5 yd", Ask(Jump(0.0f), world, mesh), 0.0f, -1.5f, JUMP_VELOCITY);
    moveTo(4.0f, 3.0f);
    Blocked("the platform rose 3 yd", Ask(Jump(0.0f), world, mesh), "wall");
    moveTo(4.0f, 40.0f);
    Blocked("the platform is gone", Ask(Jump(0.0f), world, mesh), "void");
    moveTo(4.0f, 0.0f);
    Lands("the platform is back", Ask(Jump(0.0f), world, mesh), 0.0f, 0.0f, JUMP_VELOCITY);
}

void Damage()
{
    // Whatever the depth, the limit decides by the landing's cost alone, from the arc's highest point: the sweep's
    // early end never cuts a landing the limit allows.
    for (Takeoff how : {Takeoff::Jump, Takeoff::RunOff})
        for (float rate : {0.5f, 1.0f, 2.0f})
            for (int32 safeFall : {0, 17})
                for (float limit : {0.0f, 0.15f, 0.5f})
                    for (float depth = 10.0f; depth < 80.0f; depth += 0.7f)
                    {
                        Question question = how == Takeoff::Jump ? Jump(0.0f) : RunOff(-0.2f);
                        question.damageRate = rate;
                        question.safeFall = safeFall;
                        question.damageLimit = limit;
                        float const rise = how == Takeoff::Jump ? ApexHeight(JUMP_VELOCITY) : 0.0f;
                        float const share = FallDamageShare(depth + rise, safeFall) * rate;
                        if (std::fabs(share - limit) < 0.001f && limit > 0.0f)
                            continue;

                        Answer const answer = Ask(question, Cliff(depth), EVERYWHERE);
                        bool const right = share > limit ? answer.block == Block::TooDeep
                                                         : answer.block == Block::None &&
                                                               std::fabs(answer.damage - share) < 0.001f;
                        Check(right, "a fall of " + std::to_string(depth), answer);
                    }

    Question question = Jump(0.0f);
    Blocked("a fall over the limit", Ask(question, Cliff(25.0f), EVERYWHERE), "too_deep");
    question.harmlessFall = true;
    Answer const light = Ask(question, Cliff(150.0f), EVERYWHERE);
    Check(light.block == Block::None && light.damage == 0.0f, "feather fall costs nothing", light);
    question.harmlessFall = false;
    question.damageRate = 0.0f;
    Answer const free = Ask(question, Cliff(150.0f), EVERYWHERE);
    Check(free.block == Block::None && free.damage == 0.0f, "no fall damage on the server", free);

    // The steps down to the edge are walked, not fallen: 2.7 yd of them, then a fall of 21.5 yd within the limit.
    BoxWorld stairs = Bank();
    for (int step = 1; step <= 3; ++step)
        stairs.Add(0.5f * static_cast<float>(step - 1), 0.5f * static_cast<float>(step), -50.0f,
                   -0.9f * static_cast<float>(step));
    stairs.Add(1.5f, 60.0f, -200.0f, -24.2f);
    Answer const walked = Ask(RunOff(-0.2f), stairs, EVERYWHERE);
    Check(walked.block == Block::None && std::fabs(walked.damage - FallDamageShare(21.5f)) < 0.001f,
          "the walk down to the edge costs nothing", walked);

    // Water takes any fall, also far below the limit's depth; a water walker falls on it as on a floor.
    BoxWorld lake = Cliff(80.0f);
    lake.pools.push_back({{0.0f, -5.0f, -80.0f}, {60.0f, 5.0f, -60.0f}});
    Question dive = Jump(0.0f);
    Answer const wet = Ask(dive, lake, EVERYWHERE);
    Check(wet.block == Block::None && wet.arc.outcome == Outcome::Liquid && wet.damage == 0.0f && wet.polygon &&
              std::fabs(wet.arc.landing.z + 60.0f + SWIM_DEPTH * dive.collisionHeight) < 0.01f,
          "water takes the fall", wet);
    dive.waterWalking = true;
    Blocked("a water walker", Ask(dive, lake, EVERYWHERE), "too_deep");
    Mesh dry;
    dry.parts.push_back({{-20.0f, -5.0f, -1.0f}, {0.0f, 5.0f, 0.0f}});
    dive.waterWalking = false;
    Blocked("water without a polygon", Ask(dive, lake, dry), "off_mesh");
}
}  // namespace

int main()
{
    Landings();
    Blocks();
    Rails();
    MeshAnswers();
    Damage();
    std::cout << "jump-arc-ask: " << passed << " passed, " << failed << " failed\n";
    return failed ? 1 : 0;
}
