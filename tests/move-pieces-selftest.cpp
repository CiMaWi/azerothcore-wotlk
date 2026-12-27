/*
 * Copyright (C) 2016+     AzerothCore <www.azerothcore.org>, released under GNU GPL v2 license, you may redistribute it
 * and/or modify it under version 2 of the License, or (at your option), any later version.
 */

// Offline selftest of the pieces of a way (src/server/game/Movement/Spline/MovePieces.h; pathing G505). A way that
// one move packet does not carry is ordered by pieces: MoveSplineInit::Launch cuts the first (CutFirstPiece) and
// Unit::UpdateSplineMovement launches the rest where a piece ends, cut again. The rule held here: the pieces, each
// starting where the last one ended, give back the way point for point and end at its end; every piece but a lone
// two-point one fits the packet's box; each piece takes the most points the box allows; the chain ends (a piece
// holds two points at least). Cases: a way within one box, the box's own size, a long straight way with a point
// every 4 yd (the corner search's spacing), a climb over more than the box's height, a lone line of 17,896 yd (the
// world DB's longest waypoint leg), and random ways from a logged seed.
// And of a way's connections (jump-movement JM8a): a piece ends at the take-off of each connection that is not walked
// (PieceReachOf), the arc over it is chosen by JumpCrossing.h in a world of boxes, and the way goes on from the landing
// (AfterArcOf, ReplaceFirstPoints) or is searched again. Without such a connection every piece is what it was before,
// bit for bit. The point move that puts these together with a unit is not here: it needs the game.
// Run by the hub's tools/selftests.js (tests/selftests.json). Arguments: --seed N, --ways N.

#include "JumpCrossing.h"
#include "MovePieces.h"
#include "jump-box-world.h"
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

namespace
{
namespace JA = Acore::JumpArc;
namespace PS = Acore::PathStretches;
using JA::Point;

using Way = std::vector<Point>;

int passed = 0;
int failed = 0;

void Check(bool ok, std::string const& what)
{
    if (ok)
        ++passed;
    else
    {
        ++failed;
        std::printf("FAIL %s\n", what.c_str());
    }
}

bool Same(Point const& a, Point const& b) { return a.x == b.x && a.y == b.y && a.z == b.z; }

bool Fits(Way const& piece, std::size_t first, std::size_t end)
{
    float lowX = piece[first].x, highX = lowX, lowY = piece[first].y, highY = lowY, lowZ = piece[first].z, highZ = lowZ;
    for (std::size_t i = first + 1; i < end; ++i)
    {
        lowX = std::min(lowX, piece[i].x);
        highX = std::max(highX, piece[i].x);
        lowY = std::min(lowY, piece[i].y);
        highY = std::max(highY, piece[i].y);
        lowZ = std::min(lowZ, piece[i].z);
        highZ = std::max(highZ, piece[i].z);
    }
    return highX - lowX <= Movement::PIECE_ACROSS && highY - lowY <= Movement::PIECE_ACROSS &&
           highZ - lowZ <= Movement::PIECE_HIGH;
}

// Orders the way as the server does (the first piece, then the rest cut again where each piece ends) and holds the
// pieces against the rule. Returns the number of pieces.
std::size_t Chain(Way const& way, std::string const& name)
{
    std::vector<Way> pieces;
    Way order = way;
    for (std::size_t guard = 0; guard <= way.size(); ++guard)
    {
        Way rest;
        bool const cut = Movement::CutFirstPiece(order, rest);
        pieces.push_back(order);
        if (!cut)
            break;

        Check(rest.size() >= 2, name + ": a rest of two points at least");
        Check(Same(rest.front(), order.back()), name + ": the rest starts where the piece ends");
        order = rest;
    }

    Check(pieces.size() < way.size() || way.size() < 2, name + ": the chain ends");
    Way joined;
    for (std::size_t p = 0; p < pieces.size(); ++p)
    {
        Way const& piece = pieces[p];
        Check(piece.size() >= 2, name + ": a piece of two points at least");
        bool const lone = piece.size() == 2;
        Check(lone || Fits(piece, 0, piece.size()), name + ": piece " + std::to_string(p) + " fits the box");
        // the most points: one more would leave the box (but for the last piece, which ends the way)
        if (p + 1 < pieces.size())
        {
            Way more = piece;
            more.push_back(pieces[p + 1][1]);
            Check(!Fits(more, 0, more.size()), name + ": piece " + std::to_string(p) + " takes all the box allows");
        }
        joined.insert(joined.end(), piece.begin() + (p ? 1 : 0), piece.end());
    }

    bool same = joined.size() == way.size();
    for (std::size_t i = 0; same && i < way.size(); ++i)
        same = Same(joined[i], way[i]);
    Check(same, name + ": the pieces give back the way");
    Check(Same(pieces.back().back(), way.back()), name + ": the last piece ends at the way's end");
    return pieces.size();
}

Way Line(Point from, Point to, float step)
{
    float const length = std::sqrt((to.x - from.x) * (to.x - from.x) + (to.y - from.y) * (to.y - from.y) +
                                   (to.z - from.z) * (to.z - from.z));
    std::size_t const steps = std::max<std::size_t>(1, std::size_t(std::ceil(length / step)));
    Way way;
    for (std::size_t i = 0; i <= steps; ++i)
    {
        float const t = float(i) / float(steps);
        way.push_back({from.x + (to.x - from.x) * t, from.y + (to.y - from.y) * t, from.z + (to.z - from.z) * t});
    }
    return way;
}

uint64_t state = 0;

uint32_t Next()
{
    state = state * 6364136223846793005ull + 1442695040888963407ull;
    return uint32_t(state >> 33);
}

float Uniform(float low, float high) { return low + (high - low) * float(Next() % 1000000) / 999999.0f; }

constexpr float RUN_SPEED = 7.0f;

PS::Stretch Join(std::uint32_t from) { return {from, from + 1, PS::StretchKind::Connection}; }
PS::Stretch Link(std::uint32_t from) { return {from, from + 1, PS::StretchKind::Connection, true}; }

JA::Connection Between(Point const& from, Point const& to, bool jumpLink = false)
{
    return {from, to, false, false, jumpLink};
}

JA::CrossingChoice Choose(JA::BoxWorld const& world, JA::Connection const& connection, float speed)
{
    return JA::ChooseCrossing(connection, speed, RUN_SPEED, [&](JA::Takeoff how, float asked)
    {
        Check(asked <= speed + 0.001f, "no arc is asked faster than the unit is");
        JA::Question question;
        question.from = connection.from;
        question.angle = std::atan2(connection.to.y - connection.from.y, connection.to.x - connection.from.x);
        question.speed = asked;
        question.how = how;
        return JA::Ask(question, world, JA::Mesh());
    });
}

// Goes a way as the point move does, by the same rules, and writes what it does: "walk N" (a piece of N points), "fly",
// "line" (the next piece leads over the connection), "wait", "refuse", "again" (searches again), "there". after moves
// the unit once its first arc is over.
std::string Go(Way way, PS::Stretches stretches, JA::BoxWorld const& world, float speed = RUN_SPEED,
               Point after = {0.0f, 0.0f, 0.0f})
{
    std::string log;
    auto const note = [&log](std::string const& what) { log += (log.empty() ? "" : ", ") + what; };
    bool onConnection = false;
    for (int guard = 0; guard < 20; ++guard)
    {
        std::size_t const reach = Movement::PieceReachOf(way, stretches, [&](PS::Stretch const& stretch)
        {
            if (!stretch.from && onConnection)
                return true;

            Point const& from = way[stretch.from];
            Point const& to = way[stretch.to];
            return JA::HowToCross(std::hypot(to.x - from.x, to.y - from.y), to.z - from.z, speed).how ==
                   JA::Crossing::Walk;
        });
        if (reach > 1)
        {
            note("walk " + std::to_string(reach));
            if (reach == way.size())
                return log + ", there";

            Movement::ReplaceFirstPoints(way, stretches, Point(way[reach - 1]), reach);
            onConnection = false;
            continue;
        }

        JA::CrossingChoice const choice =
            Choose(world, Between(way.front(), way[stretches.front().to], stretches.front().jumpLink), speed);
        if (choice.step == JA::CrossingStep::Wait)
            return log + (log.empty() ? "" : ", ") + "wait";

        if (choice.step == JA::CrossingStep::Refuse)
            return log + (log.empty() ? "" : ", ") + "refuse";

        if (choice.step == JA::CrossingStep::AsToday)
        {
            note("line");
            onConnection = true;
            continue;
        }

        note("fly");
        Point const landing = choice.answer.arc.landing;
        Point const place{landing.x + after.x, landing.y + after.y, landing.z + after.z};
        after = {0.0f, 0.0f, 0.0f};
        switch (Movement::AfterArcOf(way, stretches, place, landing))
        {
            case Movement::AfterArc::Arrived:
                return log + ", there";
            case Movement::AfterArc::Elsewhere:
                return log + ", again";
            case Movement::AfterArc::GoOn:
                Movement::ReplaceFirstPoints(way, stretches, place, stretches.front().to + 1);
                break;
        }
    }

    return log + ", without end";
}

// A chase or follow keeps the way from the take-off on while it stands there (WayCrossing), and takes it over the
// connection in a line when no arc is due. After an arc it searches again, so its way ends with "fly" here.
std::string Follow(Way way, PS::Stretches stretches, JA::BoxWorld const& world, float speed = RUN_SPEED)
{
    std::string log;
    auto const note = [&log](std::string const& what) { log += (log.empty() ? "" : ", ") + what; };
    bool line = false;
    for (int guard = 0; guard < 20; ++guard)
    {
        std::size_t const reach = Movement::PieceReachOf(way, stretches, [&](PS::Stretch const& stretch)
        {
            Point const& from = way[stretch.from];
            Point const& to = way[stretch.to];
            return (!stretch.from && line) ||
                   JA::HowToCross(std::hypot(to.x - from.x, to.y - from.y), to.z - from.z, speed).how ==
                       JA::Crossing::Walk;
        });
        if (reach > 1)
            note("walk " + std::to_string(reach));

        if (reach == way.size())
            return log + ", there";

        Point const takeoff = way[reach - 1];
        Movement::CutPassedPoints(way, stretches, reach - 1);
        Check(Same(way.front(), takeoff) && PS::StartsWithConnection(stretches), "the kept way starts at the take-off");
        JA::CrossingChoice const choice =
            Choose(world, Between(way.front(), way[stretches.front().to], stretches.front().jumpLink), speed);
        line = choice.step == JA::CrossingStep::AsToday;
        note(line ? "line" : choice.step == JA::CrossingStep::Fly ? "fly"
                         : choice.step == JA::CrossingStep::Wait  ? "wait"
                                                                  : "refuse");
        if (!line)
            return log;
    }

    return log + ", without end";
}

void Goes(std::string const& name, std::string const& log, std::string const& expected)
{
    Check(log == expected, name + ": " + log + " (expected " + expected + ")");
}

// Floor at height 0 with gaps of 4 yd: from 10 to 14 and from 24 to 28.
JA::BoxWorld Gaps()
{
    JA::BoxWorld world;
    world.Add(-20.0f, 10.0f, -50.0f, 0.0f).Add(14.0f, 24.0f, -50.0f, 0.0f).Add(28.0f, 60.0f, -50.0f, 0.0f);
    return world;
}

void Connections()
{
    JA::BoxWorld const gaps = Gaps();
    // Ends a little inside the edges, as the mesh has them
    Way const two = {{0, 0, 0}, {5, 0, 0}, {9.5f, 0, 0}, {14.5f, 0, 0}, {18, 0, 0}, {23.5f, 0, 0}, {28.5f, 0, 0},
                     {40, 0, 0}};

    Goes("none", Go({{0, 0, 0}, {5, 0, 0}, {9, 0, 0}}, {}, gaps), "walk 3, there");
    Goes("one", Go({two.begin(), two.begin() + 5}, {Join(2)}, gaps), "walk 3, fly, walk 2, there");
    Goes("two", Go(two, {Join(2), Link(5)}, gaps), "walk 3, fly, walk 3, fly, walk 2, there");
    Goes("at the first point", Go({two.begin() + 2, two.begin() + 5}, {Join(0)}, gaps), "fly, walk 2, there");
    Goes("at the last point", Go({two.begin(), two.begin() + 4}, {Join(2)}, gaps), "walk 3, fly, there");
    Goes("the connection alone", Go({two[2], two[3]}, {Link(0)}, gaps), "fly, there");

    // The far end of one is the take-off of the next
    JA::BoxWorld stones;
    stones.Add(-20.0f, 10.0f, -50.0f, 0.0f).Add(13.0f, 15.0f, -50.0f, 0.0f).Add(18.0f, 40.0f, -50.0f, 0.0f);
    Goes("two that share a point",
         Go({{0, 0, 0}, {9.5f, 0, 0}, {14, 0, 0}, {18.5f, 0, 0}, {30, 0, 0}}, {Join(1), Join(2)}, stones),
         "walk 2, fly, fly, walk 2, there");

    // Beside the landing, and on it
    Goes("moved after the landing", Go(two, {Join(2), Join(5)}, gaps, RUN_SPEED, {0.0f, 0.8f, 0.0f}),
         "walk 3, fly, again");
    Goes("fell after the landing", Go(two, {Join(2), Join(5)}, gaps, RUN_SPEED, {0.0f, 0.0f, -1.5f}),
         "walk 3, fly, again");
    Goes("a hair beside the landing", Go(two, {Join(2)}, gaps, RUN_SPEED, {0.1f, 0.3f, 0.0f}),
         "walk 3, fly, walk 5, there");

    // A rail across: an ordinary join is crossed in a line at once, a jump link is not crossed
    JA::BoxWorld rail = Gaps();
    rail.Add(12.0f, 12.1f, -1.0f, 5.0f);
    Goes("a rail across a join", Go(two, {Join(2)}, rail), "walk 3, line, walk 6, there");
    Goes("a rail across a link", Go(two, {Link(2)}, rail), "walk 3, refuse");
    // The line leads over the one connection only
    Goes("a rail, then a gap", Go(two, {Join(2), Join(5)}, rail), "walk 3, line, walk 4, fly, walk 2, there");

    // The same for a chase or follow
    Goes("follow, none", Follow({{0, 0, 0}, {5, 0, 0}, {9, 0, 0}}, {}, gaps), "walk 3, there");
    Goes("follow, two", Follow(two, {Join(2), Join(5)}, gaps), "walk 3, fly");
    Goes("follow, at the first point", Follow({two.begin() + 2, two.begin() + 5}, {Join(0)}, gaps), "fly");
    Goes("follow, slowed", Follow(two, {Join(2)}, gaps, 3.5f), "walk 3, wait");
    Goes("follow, a rail across a link", Follow(two, {Link(2)}, rail), "walk 3, refuse");
    Goes("follow, a rail across a join", Follow(two, {Join(2)}, rail), "walk 3, line, walk 6, there");
    Goes("follow, a rail, then a gap", Follow(two, {Join(2), Join(5)}, rail), "walk 3, line, walk 4, fly");

    // Slowed: waits. Too far at any speed: no wait.
    Goes("slowed", Go(two, {Join(2)}, gaps, 3.5f), "walk 3, wait");
    Goes("too far for a join", Go({{0, 0, 0}, {9.5f, 0, 0}, {28.5f, 0, 0}}, {Join(1)}, gaps),
         "walk 2, line, walk 2, there");
    Goes("too far for a link", Go({{0, 0, 0}, {9.5f, 0, 0}, {28.5f, 0, 0}}, {Link(1)}, gaps), "walk 2, refuse");

    // A step is walked in one piece with the way round it, and does not end it
    Goes("a small step", Go({{0, 0, 0}, {5, 0, 0}, {6, 0, 0.5f}, {9, 0, 0.5f}}, {Join(1)}, gaps), "walk 4, there");
}

// The arcs themselves: down a ledge, out of reach of its edge, into water, out of it.
void Arcs()
{
    JA::BoxWorld ledge;
    ledge.Add(-20.0f, 0.0f, -50.0f, 0.0f).Add(0.0f, 60.0f, -50.0f, -4.0f);
    // The walk to the edge is no part of the fall: at the speed for the whole gap it would land a yard too far
    JA::CrossingChoice const run = Choose(ledge, Between({-1.0f, 0, 0}, {2.0f, 0, -4.0f}), RUN_SPEED);
    Point const land = run.answer.arc.landing;
    Check(run.step == JA::CrossingStep::Fly && run.answer.arc.segments.front().startVz <= 0.0f &&
              std::fabs(land.x - 2.0f) <= 0.5f && std::fabs(land.z + 4.0f) < 0.01f,
          "a run-off lands at the far end, not a walk beyond it: " + std::to_string(land.x));

    // The edge is 2.6 yd away, more than a run-off walks; the fall alone would reach the far end
    JA::CrossingChoice const jump = Choose(ledge, Between({-2.6f, 0, 0}, {1.8f, 0, -4.0f}), RUN_SPEED);
    Check(jump.step == JA::CrossingStep::Fly && jump.answer.arc.segments.front().startVz > 0.0f,
          "a drop without an edge in reach is jumped");

    JA::Connection water = Between({-1.0f, 0, 0}, {3.0f, 0, -4.0f});
    water.intoWater = true;
    JA::BoxWorld lake;
    lake.Add(-20.0f, 0.0f, -50.0f, 0.0f).Add(0.0f, 60.0f, -50.0f, -20.0f);
    lake.pools.push_back({{0.0f, -5.0f, -20.0f}, {60.0f, 5.0f, -4.0f}});
    JA::CrossingChoice const dive = Choose(lake, water, RUN_SPEED);
    Check(dive.step == JA::CrossingStep::Fly && dive.answer.arc.outcome == JA::Outcome::Liquid, "a drop into water");
    water.to.z = -7.0f;
    Check(Choose(lake, water, RUN_SPEED).step == JA::CrossingStep::Fly, "the surface over a far end is a landing");

    JA::Connection bank = Between({3.0f, 0, -1.4f}, {-0.5f, 0, 0});
    bank.fromWater = true;
    JA::CrossingChoice const climb = Choose(lake, bank, RUN_SPEED);
    Check(climb.step == JA::CrossingStep::AsToday && std::string(climb.why) == "walk", "a bank is climbed");

    JA::CrossingChoice const high = Choose(ledge, Between({1.0f, 0, -4.0f}, {-1.0f, 0, 0}), RUN_SPEED);
    Check(high.step == JA::CrossingStep::AsToday && std::string(high.why) == "no_arc", "no jump gets 4 yd high");
}

// The pieces of a way whose connections are all walked, or that has none, are those of the packet rule alone.
void SamePieces(Way way, std::string const& name)
{
    PS::Stretches walked;
    for (std::uint32_t i = 0; i + 1 < way.size(); i += 1 + Next() % 7)
        walked.push_back(Join(i));

    PS::Stretches none;
    std::size_t const before = Movement::PacketReachOf(way);
    Check(Movement::PieceReachOf(way, none, [](PS::Stretch const&) { return false; }) == before,
          name + ": the same piece without a connection");
    Check(Movement::PieceReachOf(way, walked, [](PS::Stretch const&) { return true; }) == before,
          name + ": the same piece over walked connections");

    // and with one that is not walked, wherever it is: up to it, or as before
    std::uint32_t const at = Next() % std::uint32_t(way.size() - 1);
    Check(Movement::PieceReachOf(way, {Join(at)}, [](PS::Stretch const&) { return false; }) ==
              std::min<std::size_t>(before, at + 1),
          name + ": the piece ends at the take-off");

    Way rest = way;
    Movement::ReplaceFirstPoints(rest, none, Point(way[before - 1]), before);
    bool same = before == way.size() ? rest.size() == 2 : rest.size() == way.size() - before + 1;
    for (std::size_t i = 1; same && i < rest.size(); ++i)
        same = Same(rest[rest.size() - i], way[way.size() - i]);
    Check(same && none.empty(), name + ": the rest keeps the way's points");
}
}  // namespace

int main(int argc, char** argv)
{
    uint64_t seed = 20261130;
    int ways = 2000;
    for (int i = 1; i + 1 < argc; ++i)
    {
        if (!std::strcmp(argv[i], "--seed"))
            seed = std::strtoull(argv[++i], nullptr, 10);
        else if (!std::strcmp(argv[i], "--ways"))
            ways = std::atoi(argv[++i]);
    }
    std::printf("move-pieces: seed %llu, %d random ways\n", (unsigned long long)seed, ways);

    // within one box: one piece, nothing cut
    Way near = Line({0, 0, 0}, {120, 80, 10}, 4.0f);
    Way rest;
    Way order = near;
    Check(!Movement::CutFirstPiece(order, rest) && rest.empty() && order.size() == near.size(), "near: not cut");
    Check(Chain(near, "near") == 1, "near: one piece");

    // the box's own size is carried; a hair more is cut
    Check(Chain(Line({0, 0, 0}, {250, 250, 124}, 4.0f), "box") == 1, "box: one piece");
    Check(Chain(Line({0, 0, 0}, {250.5f, 0, 0}, 4.0f), "box and more") == 2, "box and more: two pieces");

    // a long way with a point every 4 yd: about one piece per 250 yd
    std::size_t const longPieces = Chain(Line({-9180, 317, 80}, {-9180 - 1000, 317 + 300, 60}, 4.0f), "long");
    Check(longPieces >= 4 && longPieces <= 6, "long: " + std::to_string(longPieces) + " pieces for 1000 yd");

    // a climb over more than the box's height within its width
    std::size_t const climbPieces = Chain(Line({0, 0, 0}, {100, 0, 300}, 4.0f), "climb");
    Check(climbPieces >= 3, "climb: " + std::to_string(climbPieces) + " pieces for 300 yd up");

    // a lone line (two points, a unit that flies or a stated place without a way): one piece, as before
    Way const lone = {{0, 0, 0}, {17896, 0, 0}};
    Check(Chain(lone, "lone") == 1, "lone: one piece");

    // corners: a way that goes out and comes back within the box is one piece; out farther, several
    Way back = Line({0, 0, 0}, {200, 0, 0}, 4.0f);
    Way home = Line({200, 0, 0}, {0, 10, 0}, 4.0f);
    back.insert(back.end(), home.begin() + 1, home.end());
    Check(Chain(back, "back") == 1, "back: one piece");

    state = seed;
    for (int w = 0; w < ways; ++w)
    {
        Way way;
        Point at = {Uniform(-10000, 10000), Uniform(-10000, 10000), Uniform(-500, 500)};
        way.push_back(at);
        int const points = 2 + int(Next() % 400);
        float const step = Uniform(0.5f, 120.0f);
        float const climb = Uniform(0.0f, 1.0f) < 0.2f ? 60.0f : 4.0f;
        for (int i = 1; i < points; ++i)
        {
            at = {at.x + Uniform(-step, step), at.y + Uniform(-step, step), at.z + Uniform(-climb, climb)};
            way.push_back(at);
        }
        Chain(way, "random " + std::to_string(w));
        SamePieces(way, "random " + std::to_string(w));
    }

    Connections();
    Arcs();

    std::printf("move-pieces: %d passed, %d failed\n", passed, failed);
    return failed ? 1 : 0;
}
