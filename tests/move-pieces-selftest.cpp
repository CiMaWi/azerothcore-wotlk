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
// Run by the hub's tools/selftests.js (tests/selftests.json). Arguments: --seed N, --ways N.

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "MovePieces.h"

namespace
{
struct Point
{
    float x;
    float y;
    float z;
};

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
    }

    std::printf("move-pieces: %d passed, %d failed\n", passed, failed);
    return failed ? 1 : 0;
}
