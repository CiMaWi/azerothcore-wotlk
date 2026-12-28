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

// Offline selftest of the near move (src/server/game/Movement/NearMove.h; jump movement JM11): on worlds of boxes with
// a Detour mesh over them, the choice is held against a brute-force one over every fifth degree round the unit and
// take-offs in steps of half a yard, a jump and a run-off at each. It may lose at most 1 yd of walking to it. Every
// world is asked from many places drawn from a logged seed. Run by the hub's tools/selftests.js
// (tests/selftests.json).
//
// Arguments: --seed N, --places N (asked per world).

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <random>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "CornerPath.h"
#include "DetourNavMeshBuilder.h"
#include "NearMoveFloor.h"
#include "StraightStep.h"
#include "jump-box-world.h"

using namespace Acore::JumpArc;
namespace JumpArc = Acore::JumpArc;
namespace Near = Acore::NearMove;
namespace Corner = Acore::CornerPath;

namespace
{
int passed = 0;
int failed = 0;

constexpr float RUN_SPEED = 7.0f;
constexpr float NOWHERE = std::numeric_limits<float>::infinity();
constexpr float PI = 3.14159265f;
constexpr float LOSS_ALLOWED = 1.0f;
constexpr unsigned short GROUND = 0x01;
constexpr unsigned short WATER = 0x08;
constexpr unsigned short STEEP = 0x10;  // walked off, not over, as a bot does

void Check(bool ok, std::string const& what)
{
    if (ok)
        ++passed;
    else if (++failed <= 40)
        std::cout << "FAIL " << what << "\n";
}

std::string Text(Point const& point)
{
    return std::to_string(point.x) + " " + std::to_string(point.y) + " " + std::to_string(point.z);
}

// ---------------------------------------------------------------------------------------------------------------
// Worlds: boxes for the arcs, patches of floor for the mesh, in quarter yards on the map
// ---------------------------------------------------------------------------------------------------------------

constexpr float CELL = 0.25f;
constexpr float CELL_HEIGHT = 0.05f;
constexpr float HALF_WIDTH = 64.0f;
constexpr float DEEPEST = 100.0f;

struct Patch
{
    float minX;
    float maxX;
    float minY;
    float maxY;
    float z;     // at minX
    float farZ;  // at maxX
    unsigned short kind;
};

struct World
{
    std::string name;
    BoxWorld boxes;
    std::vector<Patch> patches;

    void Solid(float minX, float maxX, float minY, float maxY, float minZ, float maxZ)
    {
        boxes.boxes.push_back({{minX, minY, minZ}, {maxX, maxY, maxZ}});
    }

    void Floor(float minX, float maxX, float minY, float maxY, float z, unsigned short kind = GROUND)
    {
        patches.push_back({minX, maxX, minY, maxY, z, z, kind});
    }

    // Floor and what carries it, as fine stairs
    void Ramp(float minX, float maxX, float minY, float maxY, float z, float farZ)
    {
        patches.push_back({minX, maxX, minY, maxY, z, farZ, GROUND});
        int const steps = static_cast<int>(std::lround((maxX - minX) / 0.1f));
        for (int i = 0; i < steps; ++i)
        {
            float const x = minX + 0.1f * static_cast<float>(i);
            float const top = z + (farZ - z) * (x + 0.05f - minX) / (maxX - minX);
            Solid(x, x + 0.1f, minY - 0.5f, maxY + 0.5f, top - 3.0f, top);
        }
    }

    // Level ground with a hole in its mesh
    void FloorRound(float minX, float maxX, float minY, float maxY, float z, Box const& hole)
    {
        Floor(minX, hole.min[0], minY, maxY, z);
        Floor(hole.max[0], maxX, minY, maxY, z);
        Floor(hole.min[0], hole.max[0], minY, hole.min[1], z);
        Floor(hole.min[0], hole.max[0], hole.max[1], maxY, z);
    }
};

struct MeshOf
{
    dtNavMesh nav;
    dtNavMeshQuery query;
    dtQueryFilter filter;
    dtQueryFilter startFilter;
    Corner::Settings settings;
    Corner::Pieces pieces;
    bool good = false;

    explicit MeshOf(World const& world)
    {
        filter.setIncludeFlags(GROUND | WATER);
        filter.setExcludeFlags(0);
        startFilter.setIncludeFlags(GROUND | WATER | STEEP);
        startFilter.setExcludeFlags(0);
        settings.filter = &filter;
        settings.startFilter = &startFilter;
        good = Build(world);
        if (good)
            pieces = Corner::BuildPieces(nav, filter);
    }

private:
    // Every patch is cut along all patches' borders, so neighbours share whole edges. Detour's axes: y, height, x.
    bool Build(World const& world)
    {
        std::set<float> cutsX;
        std::set<float> cutsY;
        for (Patch const& patch : world.patches)
        {
            cutsX.insert({patch.minX, patch.maxX});
            cutsY.insert({patch.minY, patch.maxY});
        }

        std::map<std::array<int, 3>, unsigned int> vertexOf;
        std::vector<unsigned short> verts;
        std::vector<std::array<unsigned int, 4>> quads;
        std::vector<unsigned short> flags;
        std::vector<unsigned char> areas;
        auto const vertex = [&](float x, float y, float z)
        {
            std::array<int, 3> const key = {static_cast<int>(std::lround((y + HALF_WIDTH) / CELL)),
                                            static_cast<int>(std::lround((z + DEEPEST) / CELL_HEIGHT)),
                                            static_cast<int>(std::lround((x + HALF_WIDTH) / CELL))};
            auto const [found, isNew] = vertexOf.emplace(key, static_cast<unsigned int>(verts.size() / 3));
            if (isNew)
                for (int value : key)
                    verts.push_back(static_cast<unsigned short>(value));

            return found->second;
        };
        for (Patch const& patch : world.patches)
            for (auto x = cutsX.find(patch.minX); *x < patch.maxX; ++x)
                for (auto y = cutsY.find(patch.minY); *y < patch.maxY; ++y)
                {
                    auto const height = [&](float at)
                    { return patch.z + (patch.farZ - patch.z) * (at - patch.minX) / (patch.maxX - patch.minX); };
                    float const x1 = *std::next(x);
                    float const y1 = *std::next(y);
                    quads.push_back({vertex(*x, *y, height(*x)), vertex(x1, *y, height(x1)), vertex(x1, y1, height(x1)),
                                     vertex(*x, y1, height(*x))});
                    flags.push_back(patch.kind);
                    areas.push_back(static_cast<unsigned char>(patch.kind));
                }

        constexpr std::size_t NVP = DT_VERTS_PER_POLYGON;
        std::map<std::pair<unsigned int, unsigned int>, unsigned int> owner;
        for (std::size_t i = 0; i < quads.size(); ++i)
            for (std::size_t k = 0; k < 4; ++k)
                owner[{quads[i][k], quads[i][(k + 1) % 4]}] = static_cast<unsigned int>(i);

        std::vector<unsigned int> polys(quads.size() * 2 * NVP, 0xffffffffu);
        for (std::size_t i = 0; i < quads.size(); ++i)
            for (std::size_t k = 0; k < 4; ++k)
            {
                polys[i * 2 * NVP + k] = quads[i][k];
                auto const other = owner.find({quads[i][(k + 1) % 4], quads[i][k]});
                if (other != owner.end())
                    polys[i * 2 * NVP + NVP + k] = other->second;
            }

        dtNavMeshCreateParams create;
        std::memset(&create, 0, sizeof(create));
        create.verts = verts.data();
        create.vertCount = static_cast<int>(verts.size() / 3);
        create.polys = polys.data();
        create.polyFlags = flags.data();
        create.polyAreas = areas.data();
        create.polyCount = static_cast<int>(quads.size());
        create.nvp = static_cast<int>(NVP);
        create.bmin[0] = create.bmin[2] = -HALF_WIDTH;
        create.bmax[0] = create.bmax[2] = HALF_WIDTH;
        create.bmin[1] = -DEEPEST;
        create.bmax[1] = DEEPEST;
        create.walkableHeight = 2.0f;
        create.walkableRadius = 0.5f;
        create.walkableClimb = 1.0f;
        create.cs = CELL;
        create.ch = CELL_HEIGHT;
        create.buildBvTree = true;

        unsigned char* data = nullptr;
        int size = 0;
        if (!dtCreateNavMeshData(&create, &data, &size))
            return false;

        return dtStatusSucceed(nav.init(data, size, DT_TILE_FREE_DATA)) && dtStatusSucceed(query.init(&nav, 2048));
    }
};

void ToMesh(Point const& point, float* out)
{
    out[0] = point.y;
    out[1] = point.z;
    out[2] = point.x;
}

// The polygon by the game's place rule: 3 yd to the side, 7 yd in all
struct Places : FloorPlaces
{
    MeshOf const& mesh;

    explicit Places(MeshOf const& built) : mesh(built) {}

    uint64 PolygonAt(Point const& point) const override
    {
        float at[3];
        ToMesh(point, at);
        float const extents[3] = {3.0f, 7.0f, 3.0f};
        float on[3];
        dtPolyRef const ref = Corner::NearestPlace(mesh.query, at, extents, mesh.filter, on);
        return ref && dtVdist(at, on) <= 7.0f ? ref : 0;
    }
};

// ---------------------------------------------------------------------------------------------------------------
// The near move's floor, by the searches the game uses
// ---------------------------------------------------------------------------------------------------------------

struct Counted : CollisionProbe
{
    BoxWorld const& world;
    mutable int asked = 0;

    explicit Counted(BoxWorld const& boxes) : world(boxes) {}

    bool RayHit(Point const& from, Point const& to, Point& hit) const override
    {
        ++asked;
        return world.RayHit(from, to, hit);
    }
    float TerrainZ(float x, float y) const override { return world.TerrainZ(x, y); }
    float FloorZ(float x, float y, float zFrom, float maxSearch) const override
    {
        ++asked;
        return world.FloorZ(x, y, zFrom, maxSearch);
    }
    float LiquidZ(float x, float y, float z) const override { return world.LiquidZ(x, y, z); }
    float MinZ(float x, float y) const override { return world.MinZ(x, y); }
};

// The game's own floor (NearMoveFloor.h), its questions counted, and the places the brute force searches between
struct Floor : Near::MeshFloor
{
    MeshOf const& mesh;
    Places places;
    Corner::Place start;  // ref 0: beside the floor
    Corner::Place goal;   // `end`: the point of the goal's region nearest to the unit
    int walks = 0;
    int lines = 0;
    int searches = 0;

    Floor(MeshOf const& built, Near::Question const& question, Point const& end)
        : Near::MeshFloor(built.nav, built.query, built.settings, built.pieces, nullptr, question),
          mesh(built),
          places(built)
    {
        float at[3];
        ToMesh(question.body.from, at);
        if (!Acore::Straight::PlaceOf(mesh.query, mesh.filter, at, start) || std::fabs(start.pos[1] - at[1]) > 1.07f)
            start.ref = 0;

        ToMesh(end, at);
        if (!Acore::Straight::PlaceOf(mesh.query, mesh.filter, at, goal))
            goal.ref = 0;
    }

    bool Wet(uint64 polygon) const
    {
        unsigned short flags = 0;
        mesh.nav.getPolyFlags(polygon, &flags);
        return (flags & WATER) != 0;
    }

    float Entry(uint64 polygon) const { return !Wet(start.ref) && Wet(polygon) ? 40.0f : 0.0f; }

    Near::Walk WalkToGoal() override
    {
        ++walks;
        return MeshFloor::WalkToGoal();
    }

    Near::Line LineFrom(float angle, float yards) override
    {
        ++lines;
        return MeshFloor::LineFrom(angle, yards);
    }

    std::vector<float> CostsToGoal(std::vector<Near::Place> const& landings, float most) override
    {
        ++searches;
        return MeshFloor::CostsToGoal(landings, most);
    }
};

// ---------------------------------------------------------------------------------------------------------------
// The brute-force choice
// ---------------------------------------------------------------------------------------------------------------

struct Best
{
    float yards = NOWHERE;  // with the jump's price; NOWHERE: no way
    bool jumps = false;
    bool toGoal = false;
    std::string how = "none";
};

// Every take-off by itself, and the walk on from its landing by a search of its own. None is left out but those that
// even a straight line on from the take-off makes no better than what is found.
Best BruteForce(Near::Question const& question, World const& world, Floor& floor)
{
    Best best;
    Near::Walk const walk = floor.WalkToGoal();
    if (walk.found)
        best = {walk.cost, false, true, "walk"};

    Point const& from = question.body.from;
    float const ahead = std::atan2(question.goal.y - from.y, question.goal.x - from.x);
    bool const cutOff = !walk.found && !(walk.polygon && floor.ReachesMainFloor(walk.polygon));
    Best off;
    for (int turn = 0; turn < 72; ++turn)
    {
        float const angle = ahead + PI / 36.0f * static_cast<float>(turn);
        for (float walked = 0.0f; walked <= 40.0f; walked += 0.5f)
        {
            Near::Line const line = walked > 0.0f ? floor.LineFrom(angle, walked) : Near::Line{0.0f, from, false};
            if (line.stopped)
                break;

            for (Takeoff how : {Takeoff::RunOff, Takeoff::Jump})
            {
                JumpArc::Question ask = question.body;
                ask.from = line.end;
                float const ground = world.boxes.FloorZ(ask.from.x, ask.from.y, ask.from.z + 1.0f, 2.0f);
                if (walked > 0.0f && ground > NO_HEIGHT)
                    ask.from.z = ground;

                float const least =
                    walked + question.price + std::hypot(question.goal.x - ask.from.x, question.goal.y - ask.from.y);
                if (least >= best.yards)
                    continue;

                ask.angle = angle;
                ask.how = how;
                ask.walk = floor.start.ref ? 2.0f : 8.0f;
                ask.damageLimit = question.damageOfHealth * question.health;
                JumpArc::Answer const arc = Ask(ask, world.boxes, floor.places);
                if (arc.block != Block::None)
                    continue;

                Point const& land = arc.arc.landing;
                Corner::Place place;
                place.ref = arc.polygon;
                ToMesh(floor.OnPolygon(arc.polygon, land), place.pos);
                float const rise = land.z - place.pos[1];
                bool const wet = arc.arc.outcome == Outcome::Liquid;
                if (std::hypot(land.x - place.pos[2], land.y - place.pos[0]) > 1.0f || rise > 1.07f ||
                    rise < (wet ? -2.0f : -1.07f))
                    continue;

                float yards = walked + question.price;
                for (Segment const& segment : arc.arc.segments)
                    yards += static_cast<float>(segment.durationMs) / 1000.0f * RUN_SPEED;

                std::string const told = std::string(how == Takeoff::Jump ? "jump" : "run-off") + " at " +
                                         Text(ask.from) + " turned " + std::to_string(turn * 5);
                if (floor.goal.ref)
                {
                    Corner::Answer const on =
                        Corner::FindPath(floor.mesh.nav, floor.mesh.settings, place, floor.goal, &floor.mesh.pieces);
                    float const cost = yards + static_cast<float>(on.cost) + floor.Entry(place.ref);
                    if (on.status == Corner::Status::FOUND && cost < best.yards)
                        best = {cost, true, true, told};
                }

                float const line2 = yards + std::hypot(question.goal.x - place.pos[2], question.goal.y - place.pos[0]);
                if (cutOff && floor.ReachesMainFloor(place.ref) && line2 < off.yards)
                    off = {line2, true, false, told};
            }
        }
    }

    return best.yards < NOWHERE ? best : off;
}

// ---------------------------------------------------------------------------------------------------------------
// The cases
// ---------------------------------------------------------------------------------------------------------------

std::mt19937 dice;
int placesPerWorld = 60;
float worstLoss = 0.0f;
uint64 allArcs = 0;
double allMicros = 0.0;
int allAsked = 0;

float Shift(float most) { return std::uniform_real_distribution<float>(-most, most)(dice); }

struct Case
{
    std::string name;
    Point from;
    Point goal;
    Near::Kind kind = Near::Kind::Jump;
    // Only some of the places have a jump that helps
    bool eitherKind = false;
    float mostLoss = LOSS_ALLOWED;
    // Moved by up to so much, each way
    float shiftFrom = 1.0f;
    float shiftGoal = 1.0f;
    float price = Near::PRICE_FIGHT;
    float health = 1.0f;
    float damageOfHealth = Near::DAMAGE_OF_HEALTH;
    bool toGoal = true;
    float radius = 0.0f;  // of the goal's region
    // The ways on are measured to where the walk comes into the region, not to its nearest point.
    bool toWalksEnd = false;
    // Seven directions: a run-off, nine jumps, and at most six to land at a goal it would fly over
    int mostArcs = 7 * 16;
    int mostSearches = 1;
    std::function<bool(Near::Answer const&)> also = nullptr;
};

void Run(World const& world, Case const& test)
{
    MeshOf const mesh(world);
    Check(mesh.good, test.name + ": no mesh");
    if (!mesh.good)
        return;

    float loss = 0.0f;
    uint32 most = 0;
    uint64 sum = 0;
    double micros = 0.0;
    double slowest = 0.0;
    for (int i = 0; i < placesPerWorld; ++i)
    {
        Near::Question question;
        question.goal = {test.goal.x + Shift(test.shiftGoal), test.goal.y + Shift(test.shiftGoal), test.goal.z};
        question.price = test.price;
        question.health = test.health;
        question.damageOfHealth = test.damageOfHealth;
        question.body.from = {test.from.x + Shift(test.shiftFrom), test.from.y + Shift(test.shiftFrom), test.from.z};
        question.body.speed = RUN_SPEED;

        // The walks end where the region is nearest to the unit.
        Point end = question.goal;
        Point const& from = question.body.from;
        float const share = test.radius / std::hypot(end.x - from.x, end.y - from.y);
        end.x += (from.x - end.x) * share;
        end.y += (from.y - end.y) * share;
        question.goalRadius = test.radius;

        Floor floor(mesh, question, end);
        Counted const probe(world.boxes);
        auto const began = std::chrono::steady_clock::now();
        Near::Answer const answer = Near::Choose(question, floor, probe, floor.places);
        double const took = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - began).count();
        micros += took;
        slowest = std::max(slowest, took);
        most = std::max(most, answer.arcs);
        sum += answer.arcs;

        std::string const where = test.name + " from " + Text(question.body.from) + " to " + Text(question.goal);
        Check(floor.walks == 1 && floor.searches <= test.mostSearches &&
                  static_cast<int>(answer.searches) == floor.searches &&
                  answer.arcs <= static_cast<uint32>(test.mostArcs),
              where + ": asked " + std::to_string(floor.walks) + " walks, " + std::to_string(floor.searches) +
                  " searches, " + std::to_string(answer.arcs) + " arcs");
        if (!test.mostArcs)
            Check(!floor.searches && !probe.asked && !floor.lines, where + ": looked at the world");

        Check(test.eitherKind || answer.kind == test.kind,
              where + ": kind " + std::to_string(static_cast<int>(answer.kind)));
        if (answer.kind == Near::Kind::Jump)
        {
            Check(answer.reachesGoal == test.toGoal, where + ": reaches the goal or not");
            Check(answer.arc.block == Block::None && answer.arc.damage <= test.health * test.damageOfHealth &&
                      answer.takeoff.speed <= RUN_SPEED,
                  where + ": an arc that is none, hurts or is too fast");
        }
        if (test.also)
            Check(test.also(answer), where + ": not as meant");

        Near::Question toEnd = question;
        toEnd.goal = end;
        Best const best = BruteForce(toEnd, world, floor);
        float const mine = answer.kind == Near::Kind::None
                               ? NOWHERE
                               : answer.seconds * RUN_SPEED + (answer.kind == Near::Kind::Jump ? test.price : 0.0f);
        if (answer.kind == Near::Kind::Jump)
        {
            // Its time, added up again from its parts
            Point const& land = answer.arc.arc.landing;
            Point const& leaves = answer.takeoff.from;
            float yards = std::hypot(leaves.x - from.x, leaves.y - from.y);
            for (Segment const& segment : answer.arc.arc.segments)
                yards += static_cast<float>(segment.durationMs) / 1000.0f * RUN_SPEED;

            Corner::Place on;
            on.ref = answer.arc.polygon;
            ToMesh(floor.OnPolygon(on.ref, land), on.pos);
            if (test.toGoal)
                yards += static_cast<float>(
                             Corner::FindPath(mesh.nav, floor.mesh.settings, on, floor.goal, &mesh.pieces).cost) +
                         floor.Entry(on.ref);
            else
                yards += std::hypot(question.goal.x - on.pos[2], question.goal.y - on.pos[0]);

            Check(test.toWalksEnd || std::fabs(yards - answer.seconds * RUN_SPEED) < 0.05f,
                  where + ": " + std::to_string(answer.seconds * RUN_SPEED) + " yd told, " + std::to_string(yards));
        }

        bool const none = answer.kind == Near::Kind::None;
        float const lost = none && best.yards == NOWHERE ? 0.0f : mine - best.yards;
        loss = std::max(loss, lost);
        // The other way round it would have found a way that brute force says does not exist.
        Check(lost <= test.mostLoss && (none || best.yards < NOWHERE),
              where + ": " + std::to_string(mine) + " yd (" +
                  (answer.takeoff.how == Takeoff::Jump ? "jump" : "run-off") + " at " + Text(answer.takeoff.from) +
                  " turned " +
                  std::to_string((answer.takeoff.angle - std::atan2(question.goal.y - question.body.from.y,
                                                                    question.goal.x - question.body.from.x)) *
                                 180.0f / PI) +
                  "), by brute force " + std::to_string(best.yards) + " (" + best.how + ")");
    }

    if (test.mostLoss <= LOSS_ALLOWED)
        worstLoss = std::max(worstLoss, loss);

    allArcs += sum;
    allMicros += micros;
    allAsked += placesPerWorld;
    std::printf("%-46s loses %5.2f yd at most, arcs %4.1f mean %2u most, %6.1f us mean %6.1f most\n", test.name.c_str(),
                loss, static_cast<double>(sum) / placesPerWorld, most, micros / placesPerWorld, slowest);
}

bool RunsOffOrJumpsDown(Near::Answer const& answer)
{
    return answer.arc.arc.landing.z < answer.arc.arc.takeoff.z - 1.0f;
}

bool Jumps(Near::Answer const& answer) { return answer.takeoff.how == Takeoff::Jump; }

World Flat()
{
    World world;
    world.Solid(-30.0f, 40.0f, -30.0f, 30.0f, -5.0f, 0.0f);
    return world;
}

World Crate(float length)
{
    World world = Flat();
    world.Solid(4.0f, 6.0f, -length, length, 0.0f, 1.2f);
    world.FloorRound(-20.0f, 30.0f, -25.0f, 25.0f, 0.0f, {{3.5f, -length - 0.5f, 0.0f}, {6.5f, length + 0.5f, 0.0f}});
    return world;
}

// High ground left of x = 2, its stairs far to the side
World Balcony(float height, float stairs = 16.0f)
{
    World world = Flat();
    world.Solid(-20.0f, 2.0f, -25.0f, stairs + 5.0f, 0.0f, height);
    world.Solid(-30.0f, 40.0f, 30.0f, stairs + 10.0f, -5.0f, 0.0f);
    world.Floor(-20.0f, 1.5f, -20.0f, stairs + 4.0f, height);
    world.Ramp(1.5f, 11.5f, stairs, stairs + 4.0f, height, 0.0f);
    world.Floor(2.5f, 11.5f, -20.0f, stairs - 0.5f, 0.0f);
    world.Floor(11.5f, 30.0f, -20.0f, stairs + 4.0f, 0.0f);
    return world;
}

World Ledge()
{
    World world = Flat();
    world.Solid(5.0f, 30.0f, -25.0f, 15.5f, 0.0f, 1.3f);
    world.Solid(9.5f, 30.0f, 15.5f, 25.0f, 0.0f, 1.3f);
    world.Floor(-20.0f, 4.5f, -20.0f, 20.0f, 0.0f);
    world.Ramp(4.5f, 9.5f, 16.0f, 20.0f, 0.0f, 1.3f);
    world.Floor(5.5f, 9.5f, -20.0f, 15.5f, 1.3f);
    world.Floor(9.5f, 30.0f, -20.0f, 20.0f, 1.3f);
    return world;
}

World Gap(float width)
{
    World world;
    world.boxes.lowest = -60.0f;
    world.Solid(-30.0f, 3.0f, -25.0f, 25.0f, -40.0f, 0.0f);
    world.Solid(3.0f + width, 40.0f, -25.0f, 25.0f, -40.0f, 0.0f);
    world.Solid(3.0f, 3.0f + width, 15.5f, 20.5f, -1.0f, 0.0f);
    world.Floor(-20.0f, 2.5f, -20.0f, 20.0f, 0.0f);
    world.Floor(2.5f, 3.5f + width, 16.0f, 20.0f, 0.0f);
    world.Floor(3.5f + width, 30.0f, -20.0f, 20.0f, 0.0f);
    return world;
}

// A tower 8 yd wide without a way down
World Tower(float height, bool withMesh = true)
{
    World world = Flat();
    world.Solid(-4.0f, 4.0f, -4.0f, 4.0f, 0.0f, height);
    if (withMesh)
        world.Floor(-3.5f, 3.5f, -3.5f, 3.5f, height);

    world.FloorRound(-25.0f, 30.0f, -25.0f, 25.0f, 0.0f, {{-4.5f, -4.5f, 0.0f}, {4.5f, 4.5f, 0.0f}});
    return world;
}

// The tower stands in a moat 8 yd wide and 5 yd deep, whose floor nothing leads out of
World Pit()
{
    World world;
    world.Solid(-30.0f, 40.0f, -40.0f, 40.0f, -9.0f, -5.0f);
    world.Solid(-4.0f, 4.0f, -4.0f, 4.0f, -5.0f, 0.0f);
    world.Solid(12.0f, 40.0f, -40.0f, 40.0f, -5.0f, 0.0f);
    world.Solid(-30.0f, -12.0f, -40.0f, 40.0f, -5.0f, 0.0f);
    world.Solid(-12.0f, 12.0f, 12.0f, 40.0f, -5.0f, 0.0f);
    world.Solid(-12.0f, 12.0f, -40.0f, -12.0f, -5.0f, 0.0f);
    world.Floor(-3.5f, 3.5f, -3.5f, 3.5f, 0.0f);
    world.FloorRound(-11.5f, 11.5f, -11.5f, 11.5f, -5.0f, {{-4.5f, -4.5f, 0.0f}, {4.5f, 4.5f, 0.0f}});
    world.FloorRound(-29.0f, 30.0f, -30.0f, 30.0f, 0.0f, {{-12.5f, -12.5f, 0.0f}, {12.5f, 12.5f, 0.0f}});
    return world;
}

void Worlds()
{
    World open = Flat();
    open.Floor(-25.0f, 30.0f, -25.0f, 25.0f, 0.0f);
    Case flat{"a free line", {0.0f, 0.0f, 0.0f}, {12.0f, 3.0f, 0.0f}, Near::Kind::Walk};
    flat.shiftFrom = flat.shiftGoal = 8.0f;
    flat.mostArcs = 0;
    Run(open, flat);

    // The way in costs an entry into water, and is straight all the same.
    World shore = Flat();
    shore.Floor(-25.0f, 4.0f, -25.0f, 25.0f, 0.0f);
    shore.Floor(4.0f, 30.0f, -25.0f, 25.0f, 0.0f, WATER);
    flat.name = "a free line into water";
    flat.shiftFrom = flat.shiftGoal = 3.0f;
    Run(shore, flat);

    // Off its polygons and level with them the unit walks all the same.
    World wall = Flat();
    wall.Floor(-2.0f, 30.0f, -25.0f, 25.0f, 0.0f);
    flat.name = "against a wall, beside the floor";
    flat.from.x = -4.0f;
    flat.shiftFrom = flat.shiftGoal = 0.9f;
    Run(wall, flat);
    wall.Floor(-20.0f, -2.0f, -25.0f, 25.0f, 0.0f, STEEP);
    flat.name = "from steep ground";
    flat.from.x = -9.0f;
    Run(wall, flat);

    Case stairs{"far stairs", {-4.0f, 0.0f, 5.0f}, {12.0f, 0.0f, 0.0f}};
    stairs.shiftFrom = stairs.shiftGoal = 3.0f;
    stairs.also = RunsOffOrJumpsDown;
    Run(Balcony(5.0f), stairs);
    stairs.name = "far stairs, out of combat";
    stairs.price = Near::PRICE_CALM;
    stairs.shiftFrom = stairs.shiftGoal = 1.0f;
    Run(Balcony(5.0f), stairs);

    Case crate{"a long crate crossed diagonally", {0.0f, -3.0f, 0.0f}, {10.0f, 5.0f, 0.0f}};
    crate.also = Jumps;
    Run(Crate(8.0f), crate);
    crate.name = "the same to 5 yd from the goal";
    crate.goal = {14.0f, 8.0f, 0.0f};
    crate.radius = 5.0f;
    Run(Crate(8.0f), crate);
    // The goal's own floor is a pillar's top, which nothing leads to; the region round it is reached.
    World pillar = Crate(8.0f);
    pillar.Solid(12.5f, 15.5f, 6.5f, 9.5f, 0.0f, 2.5f);
    pillar.Floor(12.5f, 15.5f, 6.5f, 9.5f, 2.5f);
    crate.name = "the same to 5 yd from a pillar";
    crate.goal.z = 2.5f;
    crate.toWalksEnd = crate.eitherKind = true;
    crate.also = nullptr;
    crate.mostLoss = 4.0f;
    Run(pillar, crate);
    Case detour{"a detour 1 yd longer", {0.0f, 0.0f, 0.0f}, {10.0f, 0.0f, 0.0f}, Near::Kind::Walk};
    detour.shiftFrom = detour.shiftGoal = 0.3f;
    detour.mostArcs = 0;
    Run(Crate(1.5f), detour);

    Case ledge{"a ledge 1.3 yd up", {0.0f, 0.0f, 0.0f}, {12.0f, 0.0f, 1.3f}};
    ledge.shiftFrom = ledge.shiftGoal = 3.0f;
    ledge.also = Jumps;
    Run(Ledge(), ledge);

    Case gap{"a gap of 4 yd", {-2.0f, 0.0f, 0.0f}, {14.0f, 0.0f, 0.0f}};
    gap.shiftFrom = gap.shiftGoal = 3.0f;
    gap.also = Jumps;
    Run(Gap(4.0f), gap);
    gap.name = "a gap of 7 yd";
    gap.kind = Near::Kind::Walk;
    gap.also = nullptr;
    // Too far from the bridge to jump onto it
    gap.from.y = gap.goal.y = -5.0f;
    Run(Gap(7.0f), gap);

    Case off{"no way: the drop off", {0.0f, 0.0f, 6.0f}, {14.0f, 3.0f, 0.0f}};
    off.shiftFrom = off.shiftGoal = 3.0f;
    Run(Tower(6.0f), off);
    off.name = "no way, from beside the floor";
    Run(Tower(6.0f, false), off);

    // The ground's polygon under a crate is not the floor of a unit on top of it.
    World onCrate = Flat();
    onCrate.Solid(-4.0f, 4.0f, -4.0f, 4.0f, 0.0f, 2.0f);
    onCrate.Floor(-25.0f, 30.0f, -25.0f, 25.0f, 0.0f);
    off.name = "on a crate over the floor";
    off.from.z = 2.0f;
    Run(onCrate, off);

    // The goal stands on a tower of its own: nothing leads there, but the unit gets off.
    World towers = Tower(6.0f);
    towers.Solid(14.0f, 18.0f, -2.0f, 2.0f, 0.0f, 30.0f);
    towers.Floor(14.5f, 17.5f, -1.5f, 1.5f, 30.0f);
    off.name = "no way to the goal at all: off";
    off.from.z = 6.0f;
    off.goal = {16.0f, 0.0f, 30.0f};
    off.shiftGoal = 1.0f;
    off.toGoal = false;
    Run(towers, off);
    // From the main floor there is nothing to get off.
    off.name = "no way to the goal from the main floor";
    off.from = {-20.0f, 0.0f, 0.0f};
    off.goal = {0.0f, 0.0f, 6.0f};
    off.kind = Near::Kind::None;
    off.mostSearches = 0;
    Run(towers, off);

    Case fall{"a fall of 18 yd at full health", {0.0f, 0.0f, 18.0f}, {14.0f, 3.0f, 0.0f}};
    fall.shiftFrom = fall.shiftGoal = 3.0f;
    Run(Tower(18.0f), fall);
    fall.name = "at half health";
    fall.health = 0.5f;
    fall.kind = Near::Kind::None;
    Run(Tower(18.0f), fall);
    fall.name = "at half health, stairs";
    fall.kind = Near::Kind::Walk;
    fall.from = {-4.0f, 0.0f, 18.0f};
    Run(Balcony(18.0f, 40.0f), fall);
    // The stairs' head is a jump away between the directions of 30 and 45 degrees: a landing narrower than the step
    // between two directions may be missed, and the walk or a jump farther along costs some 2.5 yd more.
    fall.name = "onto stairs 4 yd wide";
    fall.eitherKind = true;
    fall.mostLoss = 3.0f;
    Run(Balcony(18.0f), fall);
    fall.eitherKind = false;
    fall.mostLoss = LOSS_ALLOWED;
    fall.name = "at half health with a limit of 60 %";
    fall.from = {0.0f, 0.0f, 18.0f};
    fall.damageOfHealth = 0.6f;
    fall.kind = Near::Kind::Jump;
    Run(Tower(18.0f), fall);

    Case pit{"a pit without a way out", {0.0f, 0.0f, 0.0f}, {18.0f, 0.0f, 0.0f}, Near::Kind::None};
    pit.shiftFrom = pit.shiftGoal = 3.0f;
    Run(Pit(), pit);
    pit.name = "a goal in the pit";
    pit.goal = {8.0f, 0.0f, -5.0f};
    pit.kind = Near::Kind::Jump;
    Run(Pit(), pit);

    // A roof without a polygon, 3 yd over the ground whose polygon the place rule takes for it
    World roof = Balcony(5.0f);
    roof.Solid(2.0f, 30.0f, -25.0f, 15.0f, 2.9f, 3.0f);
    stairs.name = "a roof over the floor";
    stairs.kind = Near::Kind::Walk;
    stairs.price = Near::PRICE_FIGHT;
    stairs.also = nullptr;
    Run(roof, stairs);

    // A lake under a cliff of 40 yd takes the fall, and its entry is paid for.
    World lake;
    lake.Solid(-20.0f, 2.0f, -25.0f, 25.0f, -20.0f, 40.0f);
    lake.Solid(2.0f, 40.0f, -25.0f, 25.0f, -20.0f, -10.0f);
    lake.Solid(20.0f, 40.0f, -25.0f, 25.0f, -10.0f, 0.0f);
    lake.boxes.pools.push_back({{2.0f, -25.0f, -10.0f}, {20.0f, 25.0f, 0.0f}});
    lake.Floor(-20.0f, 1.5f, -20.0f, 20.0f, 40.0f);
    lake.Floor(2.5f, 20.0f, -20.0f, 20.0f, 0.0f, WATER);
    lake.Floor(20.0f, 35.0f, -20.0f, 20.0f, 0.0f);
    Case dive{"a lake under a high cliff", {-2.0f, 0.0f, 40.0f}, {23.0f, 0.0f, 0.0f}};
    dive.also = [](Near::Answer const& answer)
    { return answer.arc.arc.outcome == Outcome::Liquid && answer.seconds * RUN_SPEED > 60.0f; };
    Run(lake, dive);

    // A pond too wide to jump, its far bank 1.3 yd over the water: the way round it is shorter than an entry into
    // water, and no jump starts in the water as if the way there were dry.
    World pond;
    pond.Solid(-30.0f, 40.0f, -40.0f, 40.0f, -20.0f, -10.0f);
    pond.Solid(-30.0f, 2.0f, -40.0f, 40.0f, -10.0f, 0.0f);
    pond.Solid(2.0f, 40.0f, 10.0f, 40.0f, -10.0f, 0.0f);
    pond.Solid(16.0f, 40.0f, -40.0f, 10.0f, -10.0f, 1.3f);
    pond.boxes.pools.push_back({{2.0f, -40.0f, -10.0f}, {16.0f, 10.0f, 0.0f}});
    pond.Floor(-25.0f, 2.0f, -30.0f, 30.0f, 0.0f);
    pond.Floor(2.0f, 16.0f, 10.0f, 30.0f, 0.0f);
    pond.Floor(2.0f, 15.5f, -30.0f, 10.0f, 0.0f, WATER);
    pond.Ramp(16.0f, 21.0f, 10.5f, 30.0f, 0.0f, 1.3f);
    pond.Floor(21.0f, 35.0f, 10.5f, 30.0f, 1.3f);
    pond.Floor(16.5f, 35.0f, -30.0f, 10.5f, 1.3f);
    Case round{"round a pond with a high bank", {-3.0f, 0.0f, 0.0f}, {22.0f, 0.0f, 1.3f}, Near::Kind::Walk};
    Run(pond, round);
}
// At a connection's take-off (Question::way). A bridge stands for the connection: the mesh leads over it, whatever the
// way's price says.
void AtConnections()
{
    struct Row
    {
        std::string name;
        float gap;
        Point from;
        float way;
        Near::Kind kind;
        bool asked = true;
    };

    Row const rows[] = {
        {"nothing crosses it, a jump does", 4.0f, {2.2f, 0.0f, 0.0f}, NOWHERE, Near::Kind::Jump},
        {"nothing crosses it, nor does a jump", 7.0f, {2.2f, 0.0f, 0.0f}, NOWHERE, Near::Kind::None},
        // Jumps back along the edge land on floor that leads to the goal, over the bridge alone
        {"no hop on its own side", 7.0f, {2.2f, 16.2f, 0.0f}, NOWHERE, Near::Kind::None},
        {"a long way over it", 4.0f, {2.2f, 0.0f, 0.0f}, 30.0f, Near::Kind::Jump},
        {"its way is as good", 4.0f, {2.2f, 0.0f, 0.0f}, 11.5f, Near::Kind::Walk, false},
        {"a long way over it, and no jump", 7.0f, {2.2f, 0.0f, 0.0f}, 30.0f, Near::Kind::Walk},
    };
    for (Row const& row : rows)
    {
        World const world = Gap(row.gap);
        MeshOf const mesh(world);
        Near::Question question;
        question.body.from = row.from;
        question.body.speed = RUN_SPEED;
        question.goal = {12.0f, 0.0f, 0.0f};
        question.price = Near::PRICE_FIGHT;
        question.way = row.way;
        Floor floor(mesh, question, question.goal);
        Near::Answer const answer = Near::Choose(question, floor, Counted(world.boxes), floor.places);
        std::string const where = "at a connection, " + row.name;
        Check(answer.kind == row.kind, where + ": kind " + std::to_string(static_cast<int>(answer.kind)));
        Check(floor.walks == (row.asked ? 1 : 0) && !floor.lines && (answer.arcs > 0) == row.asked && answer.arcs <= 14,
              where + ": asked " + std::to_string(floor.walks) + " walks, " + std::to_string(answer.arcs) + " arcs");
        if (answer.kind == Near::Kind::Walk)
            Check(std::fabs(answer.seconds * RUN_SPEED - row.way) < 0.01f, where + ": its own way's time");

        if (answer.kind == Near::Kind::Jump)
        {
            Point const& leaves = answer.takeoff.from;
            Check(leaves.x == row.from.x && leaves.y == row.from.y && leaves.z == row.from.z && answer.reachesGoal,
                  where + ": leaves from where it stands and reaches the goal");
            Check(answer.arc.arc.landing.x > 3.0f + row.gap && answer.seconds * RUN_SPEED < 13.0f,
                  where + ": lands behind it, " + std::to_string(answer.seconds * RUN_SPEED) + " yd");
        }
    }
}

void AheadOnTheWay()
{
    using Acore::PathStretches::Stretch;
    using Acore::PathStretches::StretchKind;

    auto const check = [](std::string const& name, std::vector<Point> const& way, std::vector<Stretch> const& stretches,
                          Point const& goal, float yards)
    {
        Near::Ahead const ahead = Near::AheadOf(way, stretches);
        Check(std::fabs(ahead.goal.x - goal.x) + std::fabs(ahead.goal.y - goal.y) + std::fabs(ahead.goal.z - goal.z) <
                      0.01f &&
                  std::fabs(ahead.yards - yards) < 0.01f,
              "ahead on the way, " + name + ": " + Text(ahead.goal) + ", " + std::to_string(ahead.yards) + " yd");
    };
    std::vector<Point> const way = {{0.0f, 0.0f, 0.0f}, {5.0f, 0.0f, 2.0f}, {15.0f, 0.0f, 2.0f}, {15.0f, 40.0f, 6.0f}};
    Stretch const link{0, 1, StretchKind::Connection, true};
    check("30 yd", way, {link}, {15.0f, 20.0f, 4.0f}, 30.0f);
    check("up to the next connection", way, {link, {2, 3, StretchKind::Connection, true}}, {15.0f, 0.0f, 2.0f}, 10.0f);
    check("a connection right behind it", way, {link, {1, 2, StretchKind::Connection}}, {5.0f, 0.0f, 2.0f}, 0.0f);
    check("the way's end", {way[0], way[1], way[2]}, {link}, {15.0f, 0.0f, 2.0f}, 10.0f);
    check("nothing behind it", {way[0], way[1]}, {link}, {5.0f, 0.0f, 2.0f}, 0.0f);
}
}  // namespace

int main(int argc, char** argv)
{
    unsigned int seed = 20261227;
    for (int i = 1; i + 1 < argc; i += 2)
        if (!std::strcmp(argv[i], "--seed"))
            seed = static_cast<unsigned int>(std::strtoul(argv[i + 1], nullptr, 10));
        else if (!std::strcmp(argv[i], "--places"))
            placesPerWorld = std::max(1, std::atoi(argv[i + 1]));

    dice.seed(seed);
    std::cout << "seed " << seed << ", " << placesPerWorld << " places per world\n";
    Worlds();
    AtConnections();
    AheadOnTheWay();
    std::printf("all: loses %.2f yd at most (without the narrow landing), %.1f arcs and %.1f us per call\n", worstLoss,
                static_cast<double>(allArcs) / allAsked, allMicros / allAsked);
    std::cout << "near-move: " << passed << " passed, " << failed << " failed\n";
    return failed ? 1 : 0;
}
