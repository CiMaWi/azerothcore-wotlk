/*
 * Copyright (C) 2016+     AzerothCore <www.azerothcore.org>, released under GNU GPL v2 license, you may redistribute it
 * and/or modify it under version 2 of the License, or (at your option), any later version.
 */

// Offline selftest of a map's water boxes (src/common/Navigation/WaterBoxes.h; water-movement WM4a). Random worlds of
// open cells over one to four tiles are cut into boxes, written as files and read back through the real reader. Every
// answer is held against the cells themselves: which box a place is in, which boxes touch (over borders too), which
// hang together, how far air is, the nearest cell, and whether a line stays in the water. Each of these must also
// refuse a wrong rule. With --folder DIR the files of a folder are read too, and their air worked out again.
// Run by the hub's tools/selftests.js (tests/selftests.json).

#include <algorithm>
#include <array>
#include <bit>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <random>
#include <set>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include "WaterBoxes.h"

namespace
{
namespace WB = Acore::WaterBoxes;
using WB::Box;
using WB::Cell;
using WB::NONE;
using WB::Point;
using Rng = std::mt19937;
using Bytes = std::vector<std::uint8_t>;
using Spot = std::array<double, 3>;
using Links = std::vector<std::vector<std::uint32_t>>;

constexpr std::uint32_t MAP = 7;
constexpr float INF = std::numeric_limits<float>::infinity();
constexpr double TILE_YARDS = 1600.0 / 3.0;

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

int Roll(Rng& rng, int low, int high) { return std::uniform_int_distribution<int>(low, high)(rng); }
double Roll(Rng& rng, double low, double high) { return std::uniform_real_distribution<double>(low, high)(rng); }

// The middle, the 95th of 100 and the most
std::string Spread(std::vector<double> values)
{
    if (values.empty())
        return "none";

    std::sort(values.begin(), values.end());
    char text[80];
    std::snprintf(text, sizeof(text), "%.3f / %.3f / %.3f", values[values.size() / 2], values[values.size() * 95 / 100],
        values.back());
    return text;
}

// ---- the files -----------------------------------------------------------------------------------------------------

void Put(Bytes& out, std::uint32_t value, int count)
{
    for (int i = 0; i < count; ++i)
        out.push_back(static_cast<std::uint8_t>(value >> (8 * i)));
}

Bytes Write(WB::TileFile const& file)
{
    Bytes out;
    std::string const header = "{\"format\":\"water-boxes\"}";
    Put(out, 0x5254574d, 4);
    Put(out, 1, 4);
    Put(out, static_cast<std::uint32_t>(header.size()), 4);
    out.insert(out.end(), header.begin(), header.end());
    while (out.size() % 4)
        out.push_back(0);

    for (std::uint32_t const value : {file.Map, file.TileX, file.TileY, file.Cells})
        Put(out, value, 4);

    Put(out, std::bit_cast<std::uint32_t>(file.Height), 4);
    Put(out, static_cast<std::uint32_t>(file.Boxes.size()), 4);
    Put(out, static_cast<std::uint32_t>(file.Links.size()), 4);
    for (Box const& box : file.Boxes)
    {
        for (std::int32_t const value : {box.Min[0], box.Min[1], box.Max[0], box.Max[1], box.Min[2], box.Max[2]})
            Put(out, static_cast<std::uint32_t>(value), 2);

        Put(out, box.Surface, 2);
        Put(out, box.AirX, 1);
        Put(out, box.AirY, 1);
        Put(out, std::bit_cast<std::uint32_t>(box.Air), 4);
        Put(out, box.Toward, 4);
    }

    for (std::uint32_t const value : file.First)
        Put(out, value, 4);

    for (std::uint32_t const value : file.Links)
        Put(out, value, 4);

    Put(out, 0x444e574d, 4);
    return out;
}

// ---- the header's rule for air, worked out from nothing -------------------------------------------------------------

struct Scale
{
    double Side;
    double Height;
};

double Yards(Scale const& scale, Spot const& a, Spot const& b)
{
    return std::hypot((a[0] - b[0]) * scale.Side, (a[1] - b[1]) * scale.Side, (a[2] - b[2]) * scale.Height);
}

double UpFrom(Scale const& scale, Box const& box, Spot const& from)
{
    Spot to{from[0], from[1], box.Max[2] - 0.5};
    if (box.Surface < (box.Max[0] - box.Min[0]) * (box.Max[1] - box.Min[1]))
    {
        to[0] = box.Min[0] + box.AirX + 0.5;
        to[1] = box.Min[1] + box.AirY + 0.5;
    }

    return Yards(scale, from, to);
}

Spot Middle(Box const& box)
{
    return {(box.Min[0] + box.Max[0]) * 0.5, (box.Min[1] + box.Max[1]) * 0.5, (box.Min[2] + box.Max[2]) * 0.5};
}

double AirOver(Scale const& scale, Box const& from, Box const& by, double airOfBy)
{
    Spot const middle = Middle(from);
    Spot door;
    for (std::size_t k = 0; k < 3; ++k)
    {
        double const low = std::max(from.Min[k], by.Min[k]), high = std::min(from.Max[k], by.Max[k]);
        door[k] = middle[k] < low ? low : middle[k] > high ? high : middle[k];
    }

    return Yards(scale, middle, door) +
        (by.Surface ? UpFrom(scale, by, door) : Yards(scale, door, Middle(by)) + airOfBy);
}

// Again and again over all boxes until nothing changes
std::pair<std::vector<float>, std::vector<std::uint32_t>> FindAir(Scale const& scale, std::vector<Box> const& boxes,
    Links const& links)
{
    std::vector<float> air(boxes.size(), INF);
    std::vector<std::uint32_t> toward(boxes.size(), NONE);
    for (std::size_t i = 0; i < boxes.size(); ++i)
        if (boxes[i].Surface)
            air[i] = static_cast<float>(UpFrom(scale, boxes[i], Middle(boxes[i])));

    for (bool changed = true; changed;)
    {
        changed = false;
        for (std::size_t i = 0; i < boxes.size(); ++i)
        {
            if (boxes[i].Surface)
                continue;

            for (std::uint32_t const j : links[i])
            {
                if (air[j] == INF)
                    continue;

                float const yards = static_cast<float>(AirOver(scale, boxes[i], boxes[j], air[j]));
                if (yards < air[i])
                {
                    air[i] = yards;
                    toward[i] = j;
                    changed = true;
                }
            }
        }
    }

    return {air, toward};
}

bool Same(float a, float b)
{
    return a == b || std::abs(a - b) <= 1e-5f * std::max(1.0f, std::abs(a));
}

// Is the way to air a box names one of the way's length by the rule?
bool TowardHolds(Scale const& scale, std::span<Box const> boxes, std::uint32_t i, std::span<std::uint32_t const> links)
{
    Box const& box = boxes[i];
    if (box.Surface || box.Air == INF)
        return box.Toward == NONE;

    return std::find(links.begin(), links.end(), box.Toward) != links.end() &&
        Same(box.Air, static_cast<float>(AirOver(scale, box, boxes[box.Toward], boxes[box.Toward].Air)));
}

// ---- random worlds --------------------------------------------------------------------------------------------------

struct World
{
    int Cells = 0;  // on a tile's side
    float Height = 0.0f;
    Cell Min{};  // of the block of cells, in the map's cells
    Cell Size{};
    std::vector<std::uint8_t> Open;     // by cell
    std::vector<std::uint8_t> Surface;  // by cell
    std::vector<std::uint32_t> BoxOf;   // by cell, number in Boxes
    std::vector<Box> Boxes;             // in the map's cells, tile by tile; Air and Toward as in the files
    Links InTile;
    Links All;
    std::vector<WB::TileFile> Files;

    Scale GetScale() const { return {TILE_YARDS / Cells, Height}; }

    int At(Cell const& cell) const
    {
        Cell local;
        for (std::size_t k = 0; k < 3; ++k)
        {
            local[k] = cell[k] - Min[k];
            if (local[k] < 0 || local[k] >= Size[k])
                return -1;
        }

        return (local[0] * Size[1] + local[1]) * Size[2] + local[2];
    }

    bool IsOpen(Cell const& cell) const
    {
        int const at = At(cell);
        return at >= 0 && Open[at];
    }

    Point ToWorld(Spot const& spot) const
    {
        Scale const scale = GetScale();
        return {spot[0] * scale.Side, spot[1] * scale.Side, spot[2] * scale.Height};
    }

    Spot ToSpot(Point const& place) const
    {
        Scale const scale = GetScale();
        return {place.X / scale.Side, place.Y / scale.Side, place.Z / scale.Height};
    }

    template <typename Visit>
    void ForEachCell(Visit&& visit) const
    {
        for (int x = Min[0]; x < Min[0] + Size[0]; ++x)
            for (int y = Min[1]; y < Min[1] + Size[1]; ++y)
                for (int z = Min[2]; z < Min[2] + Size[2]; ++z)
                    visit(Cell{x, y, z});
    }
};

// The tiles lie around the middle of the map, so cells below and above 0 come up on both axes
World MakeWorld(Rng& rng)
{
    static constexpr std::array<std::array<int, 2>, 5> SHAPES{{{2, 1}, {1, 2}, {2, 2}, {3, 1}, {1, 4}}};
    World world;
    world.Cells = Roll(rng, 3, 9);
    if (Roll(rng, 0, 9) == 0)
        world.Cells = Roll(rng, 17, 20);  // more columns than the index has squares

    world.Height = std::array{1.0f, 20.0f, 60.0f}[Roll(rng, 0, 2)];
    std::array<int, 2> const shape = SHAPES[Roll(rng, 0, int(SHAPES.size()) - 1)];
    std::array<int, 2> const corner{Roll(rng, -2, 1), Roll(rng, -2, 1)};
    world.Min = {corner[0] * world.Cells, corner[1] * world.Cells, Roll(rng, -9, 2)};
    world.Size = {shape[0] * world.Cells, shape[1] * world.Cells, Roll(rng, 2, 7)};

    std::size_t const count = std::size_t(world.Size[0]) * world.Size[1] * world.Size[2];
    double const rock = Roll(rng, 0.02, 0.6);
    world.Open.assign(count, 0);
    world.Surface.assign(count, 0);
    world.BoxOf.assign(count, NONE);
    for (std::uint8_t& open : world.Open)
        open = Roll(rng, 0.0, 1.0) >= rock;

    // A tile without a file is no water at all
    int const tiles = shape[0] * shape[1];
    int const missing = tiles > 2 && Roll(rng, 0, 3) == 0 ? Roll(rng, 0, tiles - 1) : -1;
    auto const tileOf = [&](Cell const& cell)
    {
        return (cell[0] - world.Min[0]) / world.Cells * shape[1] + (cell[1] - world.Min[1]) / world.Cells;
    };

    // Air over few or many columns
    double const roofed = std::array{0.0, 0.5, 0.9, 0.98}[Roll(rng, 0, 3)];
    world.ForEachCell([&](Cell const& cell)
    {
        if (tileOf(cell) == missing)
            world.Open[world.At(cell)] = 0;
    });
    world.ForEachCell([&](Cell const& cell)
    {
        if (world.IsOpen(cell) && !world.IsOpen({cell[0], cell[1], cell[2] + 1}))
            world.Surface[world.At(cell)] = Roll(rng, 0.0, 1.0) >= roofed;
    });

    Scale const scale = world.GetScale();
    int const longest = Roll(rng, 1, 8);
    for (int tile = 0; tile < tiles; ++tile)
    {
        if (tile == missing)
            continue;

        std::uint32_t const base = static_cast<std::uint32_t>(world.Boxes.size());
        world.ForEachCell([&](Cell const& cell)
        {
            int const at = world.At(cell);
            if (tileOf(cell) != tile || !world.Open[at] || world.BoxOf[at] != NONE)
                return;

            // It grows side by side in a random order while all the new cells are open, free and of the tile
            Box box;
            box.Min = cell;
            box.Max = {cell[0] + 1, cell[1] + 1, cell[2] + 1};
            std::array<std::size_t, 3> axes{0, 1, 2};
            std::shuffle(axes.begin(), axes.end(), rng);
            auto const forEach = [](Box const& of, auto&& visit)
            {
                for (int x = of.Min[0]; x < of.Max[0]; ++x)
                    for (int y = of.Min[1]; y < of.Max[1]; ++y)
                        for (int z = of.Min[2]; z < of.Max[2]; ++z)
                            visit(Cell{x, y, z});
            };
            for (std::size_t const axis : axes)
                while (box.Max[axis] - box.Min[axis] < longest)
                {
                    Box more = box;
                    more.Min[axis] = box.Max[axis];
                    ++more.Max[axis];
                    bool free = true;
                    forEach(more, [&](Cell const& c)
                    {
                        free = free && world.IsOpen(c) && tileOf(c) == tile && world.BoxOf[world.At(c)] == NONE;
                    });
                    if (!free)
                        break;

                    ++box.Max[axis];
                }

            double nearest = std::numeric_limits<double>::infinity();
            forEach(box, [&](Cell const& c)
            {
                world.BoxOf[world.At(c)] = static_cast<std::uint32_t>(world.Boxes.size());
                if (!world.Surface[world.At(c)])
                    return;

                ++box.Surface;
                Spot const middle = Middle(box);
                double const yards = std::hypot(c[0] + 0.5 - middle[0], c[1] + 0.5 - middle[1]);
                if (yards < nearest)
                {
                    nearest = yards;
                    box.AirX = static_cast<std::uint8_t>(c[0] - box.Min[0]);
                    box.AirY = static_cast<std::uint8_t>(c[1] - box.Min[1]);
                }
            });
            world.Boxes.push_back(box);
        });

        WB::TileFile file;
        file.Map = MAP;
        file.TileX = static_cast<std::uint32_t>(31 - (corner[0] + tile / shape[1]));
        file.TileY = static_cast<std::uint32_t>(31 - (corner[1] + tile % shape[1]));
        file.Cells = static_cast<std::uint32_t>(world.Cells);
        file.Height = world.Height;
        file.Boxes.assign(world.Boxes.begin() + base, world.Boxes.end());
        world.Files.push_back(std::move(file));
    }

    // Two boxes touch where two open cells of theirs share a face
    std::vector<std::set<std::uint32_t>> inTile(world.Boxes.size()), all(world.Boxes.size());
    world.ForEachCell([&](Cell const& cell)
    {
        if (!world.IsOpen(cell))
            return;

        for (std::size_t axis = 0; axis < 3; ++axis)
        {
            Cell next = cell;
            ++next[axis];
            if (!world.IsOpen(next))
                continue;

            std::uint32_t const a = world.BoxOf[world.At(cell)], b = world.BoxOf[world.At(next)];
            if (a == b)
                continue;

            all[a].insert(b);
            all[b].insert(a);
            if (tileOf(cell) == tileOf(next))
            {
                inTile[a].insert(b);
                inTile[b].insert(a);
            }
        }
    });
    for (std::size_t i = 0; i < world.Boxes.size(); ++i)
    {
        world.InTile.emplace_back(inTile[i].begin(), inTile[i].end());
        world.All.emplace_back(all[i].begin(), all[i].end());
    }

    auto const [air, toward] = FindAir(scale, world.Boxes, world.InTile);
    std::uint32_t base = 0;
    for (WB::TileFile& file : world.Files)
    {
        std::int32_t const x = (31 - std::int32_t(file.TileX)) * world.Cells;
        std::int32_t const y = (31 - std::int32_t(file.TileY)) * world.Cells;
        file.First.push_back(0);
        for (std::uint32_t i = 0; i < file.Boxes.size(); ++i)
        {
            Box& box = file.Boxes[i];
            box.Air = world.Boxes[base + i].Air = air[base + i];
            box.Toward = toward[base + i] == NONE ? NONE : toward[base + i] - base;
            box.Min[0] -= x;
            box.Max[0] -= x;
            box.Min[1] -= y;
            box.Max[1] -= y;
            for (std::uint32_t const j : world.InTile[base + i])
                file.Links.push_back(j - base);

            file.First.push_back(static_cast<std::uint32_t>(file.Links.size()));
        }

        base += static_cast<std::uint32_t>(file.Boxes.size());
    }

    return world;
}

// ---- the answers against the cells ----------------------------------------------------------------------------------

// A wrong rule in place of one answer. None: the answers as they are.
enum Wrong : std::size_t
{
    RIGHT,
    TILES_APART,      // no joins over a border
    EDGE_JOINS,       // boxes that share an edge hang together
    AIR_OF_THE_TILE,  // air as the files have it
    ENDS_ONLY,        // a line is clear when its ends are
    SLIPS_THROUGH,    // a line passes where only cells beside it are open
    NEAR_IN_CELLS,    // the nearest counted in cells, not in yards
    THROUGH_ROCK,     // a way is the straight line
    ALWAYS_DEEP,      // boxes that do not join are called deep
    NO_LIMIT,         // a way is found whatever its length
    AIR_NOT_REACHED,  // the way to air stops one point early
    EXIT_ANYWHERE,    // an exit in the middle of its box
    EXIT_MISSED,      // the last exit left out
    WRONGS
};

constexpr std::array<char const*, WRONGS> NAMES{"right", "tiles apart", "edge joins", "air of the tile", "ends only",
    "slips through", "near in cells", "through rock", "always deep", "no limit", "air not reached", "exit anywhere",
    "exit missed"};

// The number of answers that differ from the cells
struct Faults
{
    int Boxes = 0;   // which box a place is in
    int Links = 0;   // which boxes touch
    int Pieces = 0;  // which hang together
    int Air = 0;
    int Toward = 0;
    int Line = 0;
    int Near = 0;
    int Word = 0;   // found, blocked or no water against the cells
    int Leg = 0;    // a piece of a way outside open water
    int Yards = 0;  // a length that is not the way's, or over the limit
    int AirWay = 0;
    int Exits = 0;

    int Sum() const
    {
        return Boxes + Links + Pieces + Air + Toward + Line + Near + Word + Leg + Yards + AirWay + Exits;
    }
};

struct Seen
{
    std::size_t Boxes = 0;
    std::size_t BorderJoins = 0;
    std::size_t AirGained = 0;   // none in its tile, some over the border
    std::size_t AirNearer = 0;   // nearer over the border
    std::size_t NoAir = 0;
    std::size_t Clear = 0;
    std::size_t Blocked = 0;
    std::size_t Corners = 0;     // lines through edges and corners of cells
    std::size_t Found = 0;
    std::size_t Nothing = 0;
    std::array<std::size_t, 4> Words{};  // by answer
    std::size_t Bent = 0;                // ways that are no straight line
    std::size_t DeepThoughFits = 0;      // refused for the limit though the cells know a way within it
    std::size_t AirWays = 0;
    std::size_t Exits = 0;
    std::vector<double> Ratio;  // a bent way's length to the best one's over the cells
    std::vector<double> ExitRatio;
};

std::vector<std::uint32_t> Flood(Links const& links)
{
    std::vector<std::uint32_t> piece(links.size(), NONE);
    for (std::uint32_t i = 0; i < links.size(); ++i)
    {
        if (piece[i] != NONE)
            continue;

        std::vector<std::uint32_t> open{i};
        piece[i] = i;
        while (!open.empty())
        {
            std::uint32_t const at = open.back();
            open.pop_back();
            for (std::uint32_t const next : links[at])
                if (piece[next] == NONE)
                {
                    piece[next] = i;
                    open.push_back(next);
                }
        }
    }

    return piece;
}

// Do two ways of numbering the pieces part the boxes alike?
int CompareParts(std::vector<std::uint32_t> const& a, std::vector<std::uint32_t> const& b)
{
    std::map<std::uint32_t, std::uint32_t> there, back;
    int faults = 0;
    for (std::size_t i = 0; i < a.size(); ++i)
        faults += there.emplace(a[i], b[i]).first->second != b[i] || back.emplace(b[i], a[i]).first->second != a[i];

    return faults;
}

enum class Passes : std::uint8_t
{
    Water,
    Rock,
    Corner  // all it passes is water, but it runs through an edge or a corner
};

// Each cell the line passes, by the part of the line inside it
Passes PassedBy(World const& world, Spot const& from, Spot const& to)
{
    Cell low, high;
    for (std::size_t k = 0; k < 3; ++k)
    {
        low[k] = static_cast<std::int32_t>(std::floor(std::min(from[k], to[k])));
        high[k] = static_cast<std::int32_t>(std::floor(std::max(from[k], to[k])));
    }

    bool corner = false;
    for (int x = low[0]; x <= high[0]; ++x)
        for (int y = low[1]; y <= high[1]; ++y)
            for (int z = low[2]; z <= high[2]; ++z)
            {
                Cell const cell{x, y, z};
                double enter = 0.0, leave = 1.0;
                for (std::size_t k = 0; k < 3; ++k)
                {
                    double const d = to[k] - from[k];
                    if (d == 0.0)
                        continue;

                    double const a = (cell[k] - from[k]) / d, b = (cell[k] + 1 - from[k]) / d;
                    enter = std::max(enter, std::min(a, b));
                    leave = std::min(leave, std::max(a, b));
                }

                if (leave - enter > 1e-9)
                {
                    if (!world.IsOpen(cell))
                        return Passes::Rock;
                }
                else if (leave - enter > -1e-9)
                    corner = true;
            }

    return corner ? Passes::Corner : Passes::Water;
}

// Are two cells joined by open cells of the block between them?
bool JoinInBlock(World const& world, Cell const& from, Cell const& to)
{
    std::set<Cell> seen{from};
    std::vector<Cell> open{from};
    while (!open.empty())
    {
        Cell const at = open.back();
        open.pop_back();
        for (std::size_t k = 0; k < 3; ++k)
            for (int const step : {-1, 1})
            {
                Cell next = at;
                next[k] += step;
                if (next[k] >= std::min(from[k], to[k]) && next[k] <= std::max(from[k], to[k]) &&
                    world.IsOpen(next) && seen.insert(next).second)
                    open.push_back(next);
            }
    }

    return seen.contains(to);
}

Cell AnyCell(Rng& rng, World const& world, int past)
{
    Cell cell;
    for (std::size_t k = 0; k < 3; ++k)
        cell[k] = Roll(rng, world.Min[k] - past, world.Min[k] + world.Size[k] - 1 + past);

    return cell;
}

Cell CellOf(Spot const& spot)
{
    return {static_cast<std::int32_t>(std::floor(spot[0])), static_cast<std::int32_t>(std::floor(spot[1])),
        static_cast<std::int32_t>(std::floor(spot[2]))};
}

// All it takes of a line to swim it
bool Swims(World const& world, Spot const& from, Spot const& to)
{
    Passes const passes = PassedBy(world, from, to);
    return passes == Passes::Water ||
        (passes == Passes::Corner && JoinInBlock(world, CellOf(from), CellOf(to)));
}

// The best way over the middles of the open cells, pulled straight where that shortens it; infinite when there is none
double BestOverCells(World const& world, Spot const& from, Spot const& to)
{
    Scale const scale = world.GetScale();
    auto const middle = [](Cell const& cell) { return Spot{cell[0] + 0.5, cell[1] + 0.5, cell[2] + 0.5}; };
    std::vector<double> cost(world.Open.size(), std::numeric_limits<double>::infinity());
    std::map<Cell, Cell> before;
    std::set<std::pair<double, Cell>> open{{0.0, CellOf(from)}};
    cost[world.At(CellOf(from))] = 0.0;
    Cell const goal = CellOf(to);
    while (!open.empty() && open.begin()->second != goal)
    {
        auto const [yards, at] = *open.begin();
        open.erase(open.begin());
        for (int i = 0; i < 27; ++i)
        {
            Cell const next{at[0] + i % 3 - 1, at[1] + i / 3 % 3 - 1, at[2] + i / 9 - 1};
            if (!world.IsOpen(next) || !JoinInBlock(world, at, next))
                continue;

            double const more = yards + Yards(scale, middle(at), middle(next));
            double& known = cost[world.At(next)];
            if (more < known)
            {
                open.erase({known, next});
                known = more;
                before[next] = at;
                open.insert({more, next});
            }
        }
    }

    if (open.empty())
        return std::numeric_limits<double>::infinity();

    std::vector<Spot> points{to, middle(goal)};
    for (Cell at = goal; at != CellOf(from);)
    {
        at = before[at];
        points.push_back(middle(at));
    }

    points.push_back(from);
    std::vector<double> least(points.size(), std::numeric_limits<double>::infinity());
    least[0] = 0.0;
    for (std::size_t i = 1; i < points.size(); ++i)
        for (std::size_t j = 0; j < i; ++j)
            if (double const yards = least[j] + Yards(scale, points[i], points[j]);
                yards < least[i] && Swims(world, points[i], points[j]))
                least[i] = yards;

    return least.back();
}

// The faults of a found way: its ends, its legs, its length
void CheckWay(World const& world, WB::Way const& way, Point const& from, Faults& faults)
{
    if (way.Points.size() < 2 || std::memcmp(&way.Points.front(), &from, sizeof(Point)))
    {
        ++faults.Word;
        return;
    }

    double yards = 0.0;
    for (std::size_t i = 1; i < way.Points.size(); ++i)
    {
        Spot const a = world.ToSpot(way.Points[i - 1]), b = world.ToSpot(way.Points[i]);
        faults.Leg += !world.IsOpen(CellOf(a)) || !world.IsOpen(CellOf(b)) || !Swims(world, a, b);
        yards += Yards(world.GetScale(), a, b);
    }

    faults.Yards += std::abs(yards - way.Yards) > 1e-6;
}

void CompareWays(World const& world, WB::Water const& water, Rng& rng, Wrong wrong, Seen* seen, Faults& faults)
{
    constexpr double NO_END = std::numeric_limits<double>::infinity();
    Scale const scale = world.GetScale();
    std::vector<std::uint32_t> const pieces = Flood(world.All);
    std::vector<float> const air = FindAir(scale, world.Boxes, world.All).first;
    auto const spotIn = [&](Cell const& cell)
    {
        return Spot{cell[0] + Roll(rng, 0.01, 0.99), cell[1] + Roll(rng, 0.01, 0.99), cell[2] + Roll(rng, 0.01, 0.99)};
    };
    auto const boxOf = [&](Cell const& cell) { return world.IsOpen(cell) ? world.BoxOf[world.At(cell)] : NONE; };
    auto const openCell = [&]
    {
        // Now and then rock
        Cell cell = AnyCell(rng, world, 0);
        for (int i = Roll(rng, 0, 20); i > 0 && !world.IsOpen(cell); --i)
            cell = AnyCell(rng, world, 0);

        return cell;
    };

    for (int i = 0; i < 8; ++i)
    {
        Cell const a = openCell();
        Spot const start = spotIn(a);
        Point const from = world.ToWorld(start);
        std::uint32_t const boxA = boxOf(a);
        for (int k = 0; k < 3; ++k)
        {
            Cell const b = openCell();
            Spot const end = spotIn(b);
            Point const to = world.ToWorld(end);
            std::uint32_t const boxB = boxOf(b);
            WB::Answer const expected = boxA == NONE || boxB == NONE ? WB::Answer::NoWater :
                pieces[boxA] != pieces[boxB] ? WB::Answer::Blocked : WB::Answer::Found;

            WB::Way way = water.Between(from, to, NO_END);
            if (wrong == ALWAYS_DEEP && way.Is == WB::Answer::Blocked)
                way.Is = WB::Answer::Deep;

            if (wrong == THROUGH_ROCK && way.Is == WB::Answer::Found)
                way.Points = {from, to};

            faults.Word += way.Is != expected;
            if (seen)
                ++seen->Words[std::size_t(way.Is)];

            if (way.Is != WB::Answer::Found)
            {
                faults.Word += !way.Points.empty();
                continue;
            }

            CheckWay(world, way, from, faults);
            faults.Word += std::memcmp(&way.Points.back(), &to, sizeof(Point)) != 0;

            // The same under a limit around its length
            double const limit = way.Yards * Roll(rng, 0.5, 1.5);
            WB::Way const under = water.Between(from, to, wrong == NO_LIMIT ? NO_END : limit);
            if (under.Is == WB::Answer::Found)
            {
                CheckWay(world, under, from, faults);
                faults.Yards += under.Yards > limit;
            }
            else
                faults.Word += under.Is != WB::Answer::Deep;

            if (seen)
            {
                ++seen->Words[std::size_t(under.Is)];
                seen->Bent += way.Points.size() > 2;
                if (k == 0 && way.Points.size() > 2)
                {
                    double const best = BestOverCells(world, start, end);
                    faults.Word += best == NO_END;
                    seen->Ratio.push_back(way.Yards / best);
                    seen->DeepThoughFits += under.Is == WB::Answer::Deep && best <= limit;
                }
            }
        }

        WB::Way up = water.ToAir(from);
        WB::Answer const expected = boxA == NONE ? WB::Answer::NoWater : air[boxA] == INF ? WB::Answer::Blocked :
            WB::Answer::Found;
        faults.AirWay += up.Is != expected;
        if (up.Is == WB::Answer::Found)
        {
            if (wrong == AIR_NOT_REACHED)
                up.Points.back() = up.Points[up.Points.size() - 2];
            else
                CheckWay(world, up, from, faults);

            Spot const top = world.ToSpot(up.Points.back());
            int const at = world.At(CellOf(top));
            faults.AirWay += at < 0 || !world.Surface[at] || std::abs(top[2] - std::floor(top[2]) - 0.5) > 1e-6;
            if (seen)
                ++seen->AirWays;
        }

        for (double const limit : {NO_END, Roll(rng, 0.5, 8.0) * scale.Side})
        {
            std::vector<WB::Exit> exits = water.Exits(from, limit);
            if (wrong == EXIT_MISSED && !exits.empty())
                exits.pop_back();

            if (limit == NO_END)
            {
                std::size_t surfaces = 0;
                for (std::uint32_t box = 0; boxA != NONE && box < world.Boxes.size(); ++box)
                    surfaces += world.Boxes[box].Surface && pieces[box] == pieces[boxA];

                faults.Exits += exits.size() != surfaces;
            }

            std::set<std::uint32_t> boxes;
            double before = 0.0;
            for (WB::Exit& exit : exits)
            {
                if (wrong == EXIT_ANYWHERE)
                    exit.Place = world.ToWorld(Middle(world.Boxes[exit.Box]));

                Spot const spot = world.ToSpot(exit.Place);
                int const at = world.At(CellOf(spot));
                double const straight = Yards(scale, start, spot);
                faults.Exits += !boxes.insert(exit.Box).second || exit.Yards < before || exit.Yards > limit ||
                    exit.Yards < straight - 1e-6 || at < 0 || !world.Surface[at] || world.BoxOf[at] != exit.Box ||
                    std::abs(spot[2] - std::floor(spot[2]) - 0.5) > 1e-6;
                before = exit.Yards;
            }

            if (seen && limit < NO_END)
            {
                seen->Exits += exits.size();
                if (!exits.empty())
                {
                    WB::Exit const& exit = exits[Roll(rng, 0, int(exits.size()) - 1)];
                    double const best = BestOverCells(world, start, world.ToSpot(exit.Place));
                    faults.Exits += best == NO_END;
                    if (exit.Yards > Yards(scale, start, world.ToSpot(exit.Place)) + 1e-6)
                        seen->ExitRatio.push_back(exit.Yards / best);
                }
            }
        }
    }
}

Faults Compare(World const& world, WB::Water const& water, Rng& rng, Wrong wrong, Seen* seen)
{
    Faults faults;
    Scale const scale = world.GetScale();
    std::span<Box const> const boxes = water.GetBoxes();
    if (boxes.size() != world.Boxes.size())
        return {.Boxes = 1};

    auto const inside = [&rng](Cell const& cell)
    {
        return Spot{cell[0] + Roll(rng, 0.01, 0.99), cell[1] + Roll(rng, 0.01, 0.99), cell[2] + Roll(rng, 0.01, 0.99)};
    };

    // The box of every cell, and of the cells around the world
    for (int x = world.Min[0] - 1; x <= world.Min[0] + world.Size[0]; ++x)
        for (int y = world.Min[1] - 1; y <= world.Min[1] + world.Size[1]; ++y)
            for (int z = world.Min[2] - 1; z <= world.Min[2] + world.Size[2]; ++z)
            {
                Cell const cell{x, y, z};
                int const at = world.At(cell);
                faults.Boxes += water.BoxAt(world.ToWorld(inside(cell))) != (at < 0 ? NONE : world.BoxOf[at]);
            }

    Links given;
    for (std::uint32_t i = 0; i < boxes.size(); ++i)
    {
        std::span<std::uint32_t const> const links = water.GetLinks(i);
        given.emplace_back(links.begin(), links.end());
        if (wrong == TILES_APART)
            given[i] = world.InTile[i];

        faults.Links += given[i] != world.All[i];
    }

    std::vector<std::uint32_t> pieces;
    for (Box const& box : boxes)
        pieces.push_back(box.Piece);

    if (wrong == TILES_APART)
        pieces = Flood(world.InTile);

    if (wrong == EDGE_JOINS)
    {
        Links loose = world.All;
        for (std::uint32_t i = 0; i < boxes.size(); ++i)
            for (std::uint32_t j = 0; j < boxes.size(); ++j)
            {
                int apart = 0;
                for (std::size_t k = 0; k < 3; ++k)
                    apart += std::max(boxes[i].Min[k], boxes[j].Min[k]) > std::min(boxes[i].Max[k], boxes[j].Max[k]);

                if (i != j && !apart)
                    loose[i].push_back(j);
            }

        pieces = Flood(loose);
    }

    faults.Pieces = CompareParts(pieces, Flood(world.All));

    std::vector<float> const air = FindAir(scale, world.Boxes, world.All).first;
    for (std::uint32_t i = 0; i < boxes.size(); ++i)
    {
        float const own = world.Boxes[i].Air;
        faults.Air += !Same(wrong == AIR_OF_THE_TILE ? own : boxes[i].Air, air[i]);
        faults.Toward += !TowardHolds(scale, boxes, i, water.GetLinks(i));
        if (seen)
        {
            seen->BorderJoins += world.All[i].size() - world.InTile[i].size();
            seen->AirGained += own == INF && air[i] < INF;
            seen->AirNearer += own < INF && air[i] < own;
            seen->NoAir += air[i] == INF;
        }
    }

    for (int i = 0; i < 60; ++i)
    {
        // Every second line runs between middles and corners of cells, where it meets edges
        bool const loose = i % 2 == 0;
        Cell const a = AnyCell(rng, world, 0);
        Cell b;
        int const longest = Roll(rng, 1, 6);
        for (std::size_t k = 0; k < 3; ++k)
            b[k] = a[k] + Roll(rng, -longest, longest);

        Spot from, to;
        if (loose)
        {
            from = inside(a);
            to = inside(b);
        }
        else
            for (std::size_t k = 0; k < 3; ++k)
            {
                from[k] = a[k] + 0.5;
                to[k] = b[k] + 0.5;
            }

        Passes const passes = PassedBy(world, from, to);
        bool const ends = world.IsOpen(a) && world.IsOpen(b);
        bool clear = water.IsClear(world.ToWorld(from), world.ToWorld(to));
        if (wrong == ENDS_ONLY)
            clear = ends;

        if (wrong == SLIPS_THROUGH)
            clear = passes != Passes::Rock;

        if (passes == Passes::Corner)
            faults.Line += clear && !JoinInBlock(world, a, b);
        else
            faults.Line += clear != (passes == Passes::Water);

        if (seen)
        {
            seen->Clear += clear;
            seen->Blocked += !clear;
            seen->Corners += passes == Passes::Corner;
        }
    }

    for (int i = 0; i < 20; ++i)
    {
        Spot const from = inside(AnyCell(rng, world, 3));
        double const reach = Roll(rng, 0.1, 4.0) * (Roll(rng, 0, 1) ? scale.Side : scale.Height);
        double least = std::numeric_limits<double>::infinity();
        double leastCells = least;
        Spot nearestCells{};
        world.ForEachCell([&](Cell const& cell)
        {
            if (!world.IsOpen(cell))
                return;

            Spot const middle{cell[0] + 0.5, cell[1] + 0.5, cell[2] + 0.5};
            least = std::min(least, Yards(scale, from, middle));
            if (double const cells = Yards({1.0, 1.0}, from, middle); cells < leastCells)
            {
                leastCells = cells;
                nearestCells = middle;
            }
        });

        std::optional<Point> found = water.Near(world.ToWorld(from), reach);
        if (wrong == NEAR_IN_CELLS)
            found = leastCells < std::numeric_limits<double>::infinity() &&
                Yards(scale, from, nearestCells) < reach ? std::optional(world.ToWorld(nearestCells)) : std::nullopt;

        bool ok = found.has_value() == (least < reach);
        if (found)
        {
            Spot const spot{found->X / scale.Side, found->Y / scale.Side, found->Z / scale.Height};
            ok = ok && world.IsOpen(CellOf(spot)) && std::abs(Yards(scale, from, spot) - least) < 1e-6;
        }

        faults.Near += !ok;
        if (seen)
            ++(found ? seen->Found : seen->Nothing);
    }

    CompareWays(world, water, rng, wrong, seen, faults);
    return faults;
}

std::shared_ptr<WB::Water const> LoadWorld(World const& world, std::vector<std::string>& refusals)
{
    std::vector<WB::TileFile> files;
    for (WB::TileFile const& file : world.Files)
    {
        std::string refusal;
        std::optional<WB::TileFile> read = WB::Read(Write(file), refusal);
        if (read)
            files.push_back(std::move(*read));
        else
            refusals.push_back(refusal);
    }

    return WB::Water::Make(files, refusals);
}

void TestWorlds(int count)
{
    Faults sum;
    Seen seen;
    std::array<int, WRONGS> caught{};
    int refused = 0;
    for (int i = 0; i < count; ++i)
    {
        Rng rng(1000 + i);
        World const world = MakeWorld(rng);
        std::vector<std::string> refusals;
        std::shared_ptr<WB::Water const> const water = LoadWorld(world, refusals);
        if (!water || !refusals.empty())
        {
            if (!refused++)
                std::printf("world %d: %s\n", i, refusals.empty() ? "nothing" : refusals.front().c_str());

            continue;
        }

        Faults const faults = Compare(world, *water, rng, RIGHT, &seen);
        seen.Boxes += world.Boxes.size();
        if (faults.Sum() && !sum.Sum())
            std::printf("world %d is the first with a fault\n", i);

        sum.Boxes += faults.Boxes;
        sum.Links += faults.Links;
        sum.Pieces += faults.Pieces;
        sum.Air += faults.Air;
        sum.Toward += faults.Toward;
        sum.Line += faults.Line;
        sum.Near += faults.Near;
        sum.Word += faults.Word;
        sum.Leg += faults.Leg;
        sum.Yards += faults.Yards;
        sum.AirWay += faults.AirWay;
        sum.Exits += faults.Exits;

        // A wrong rule needs few worlds to show
        if (i < 100)
            for (std::size_t wrong = RIGHT + 1; wrong < WRONGS; ++wrong)
                caught[wrong] += Compare(world, *water, rng, Wrong(wrong), nullptr).Sum() > 0;
    }

    std::printf("%d worlds, %zu boxes, %zu joins over borders; air: %zu boxes only over a border, %zu nearer over one, "
        "%zu none; lines: %zu clear, %zu not, %zu through corners; near: %zu found, %zu not\n", count, seen.Boxes,
        seen.BorderJoins / 2, seen.AirGained, seen.AirNearer, seen.NoAir, seen.Clear, seen.Blocked, seen.Corners,
        seen.Found, seen.Nothing);
    std::printf("ways: %zu found (%zu bent), %zu blocked, %zu deep (%zu though the cells fit one), %zu in no water; "
        "%zu to air; %zu exits\n", seen.Words[0], seen.Bent, seen.Words[1], seen.Words[2], seen.DeepThoughFits,
        seen.Words[3], seen.AirWays, seen.Exits);
    std::printf("length against the best over the cells: ways %s; exits %s\n", Spread(seen.Ratio).c_str(),
        Spread(seen.ExitRatio).c_str());

    Check(!refused, "every written file is read, " + std::to_string(refused) + " worlds refused");
    Check(!sum.Boxes, "a place is in the box of its cell, " + std::to_string(sum.Boxes) + " are not");
    Check(!sum.Links, "boxes are linked exactly where they share a face, " + std::to_string(sum.Links) + " are not");
    Check(!sum.Pieces, "pieces are what hangs together, " + std::to_string(sum.Pieces) + " differ");
    Check(!sum.Air, "air is that of the whole water worked out anew, " + std::to_string(sum.Air) + " differ");
    Check(!sum.Toward, "toward leads to that air, " + std::to_string(sum.Toward) + " do not");
    Check(!sum.Line, "a line is clear exactly in open water, " + std::to_string(sum.Line) + " are not");
    Check(!sum.Near, "near is the nearest cell in reach, " + std::to_string(sum.Near) + " are not");
    Check(!sum.Word, "a way is found exactly when the cells join, " + std::to_string(sum.Word) + " answers differ");
    Check(!sum.Leg, "every piece of every way is open water, " + std::to_string(sum.Leg) + " are not");
    Check(!sum.Yards, "a way has its length and keeps the limit, " + std::to_string(sum.Yards) + " do not");
    Check(!sum.AirWay, "the way to air ends at air, " + std::to_string(sum.AirWay) + " do not");
    Check(!sum.Exits, "exits are the surfaces in reach, " + std::to_string(sum.Exits) + " are not");
    Check(seen.Words[0] && seen.Words[1] && seen.Words[2] && seen.Words[3] && seen.Bent && seen.AirWays && seen.Exits,
        "the worlds hold every kind of way");
    Check(seen.AirGained && seen.AirNearer && seen.NoAir && seen.Clear && seen.Blocked && seen.Corners && seen.Found &&
        seen.Nothing, "the worlds hold every kind of answer");
    for (std::size_t wrong = RIGHT + 1; wrong < WRONGS; ++wrong)
        Check(caught[wrong] > 0, std::string("refused: ") + NAMES[wrong]);
}

// ---- files that are not sound ---------------------------------------------------------------------------------------

// Two boxes side by side, the first with air over it, and a third apart from them
WB::TileFile SmallFile()
{
    WB::TileFile file;
    file.Map = MAP;
    file.TileX = 31;
    file.TileY = 31;
    file.Cells = 512;
    file.Height = 1.0f;
    file.Boxes.resize(3);
    file.Boxes[0] = {.Min = {0, 0, -4}, .Max = {4, 4, 0}, .Air = 1.5f, .Surface = 16, .AirX = 1, .AirY = 1};
    file.Boxes[1] = {.Min = {4, 0, -4}, .Max = {8, 4, 0}, .Air = 5.0f, .Toward = 0};
    file.Boxes[2] = {.Min = {20, 20, -4}, .Max = {24, 24, 0}};
    file.First = {0, 1, 2, 2};
    file.Links = {1, 0};
    return file;
}

void TestRefusals()
{
    std::string refusal;
    Bytes const sound = Write(SmallFile());
    Check(WB::Read(sound, refusal).has_value(), "the sound file is read: " + refusal);

    auto const expect = [](Bytes const& bytes, std::string const& name, std::string const& what)
    {
        std::string said;
        bool const read = WB::Read(bytes, said).has_value();
        Check(!read && said.starts_with(name + ":"), what + " is " + name + ", not " + (read ? "sound" : said));
    };
    auto const bytes = [&](std::string const& name, std::string const& what, auto&& change)
    {
        Bytes changed = sound;
        change(changed);
        expect(changed, name, what);
    };
    auto const file = [&](std::string const& name, std::string const& what, auto&& change)
    {
        WB::TileFile changed = SmallFile();
        change(changed);
        expect(Write(changed), name, what);
    };

    bool cut = true;
    for (std::size_t size = 0; size < sound.size(); ++size)
    {
        std::string said;
        cut = cut && !WB::Read(std::span(sound).first(size), said) && said.starts_with("truncated:");
    }

    Check(cut, "a file cut anywhere is truncated");
    bytes("bad-magic", "another first byte", [](Bytes& b) { b[0] ^= 1; });
    bytes("bad-version", "version 2", [](Bytes& b) { b[4] = 2; });
    bytes("truncated", "a header longer than the file", [](Bytes& b) { b[11] = 0xff; });
    bytes("truncated", "a header of nearly 4 GB", [](Bytes& b) { b[8] = b[9] = b[10] = b[11] = 0xff; });
    bytes("bad-end", "another last byte", [](Bytes& b) { b.back() ^= 1; });
    bytes("trailing", "a byte more", [](Bytes& b) { b.push_back(0); });

    float const nan = std::numeric_limits<float>::quiet_NaN();
    file("bad-tile", "tile 64", [](WB::TileFile& f) { f.TileX = 64; });
    file("bad-tile", "no cells", [](WB::TileFile& f) { f.Cells = 0; });
    file("bad-tile", "a height that is no number", [nan](WB::TileFile& f) { f.Height = nan; });
    file("bad-box", "an empty box", [](WB::TileFile& f) { f.Boxes[2].Max[2] = -4; });
    file("bad-box", "a box outside the tile", [](WB::TileFile& f) { f.Cells = 23; });
    file("bad-box", "a box of 256 cells", [](WB::TileFile& f) { f.Boxes[2].Max[1] = 20 + 256; });
    file("bad-box", "more surface than top", [](WB::TileFile& f) { f.Boxes[0].Surface = 17; });
    file("bad-box", "an air column outside", [](WB::TileFile& f) { f.Boxes[0].AirY = 4; });
    file("bad-box", "an air column without a surface", [](WB::TileFile& f) { f.Boxes[2].AirX = 1; });
    file("bad-index", "a prefix table that falls", [](WB::TileFile& f) { f.First = {0, 2, 1, 2}; });
    file("bad-index", "a prefix table that ends early", [](WB::TileFile& f) { f.First = {0, 1, 1, 1}; });
    file("bad-index", "a link out of range", [](WB::TileFile& f) { f.Links = {3, 0}; });
    file("bad-index", "a link to itself", [](WB::TileFile& f) { f.Links = {0, 0}; });
    file("bad-index", "links that do not rise", [](WB::TileFile& f)
    {
        f.First = {0, 2, 3, 4};
        f.Links = {2, 1, 0, 0};
    });
    file("bad-index", "a link one way", [](WB::TileFile& f) { f.Links = {2, 0}; });
    file("bad-index", "toward out of range", [](WB::TileFile& f) { f.Boxes[1].Toward = 3; });
    file("bad-air", "air that is no number", [nan](WB::TileFile& f) { f.Boxes[1].Air = nan; });
    file("bad-air", "air below 0", [](WB::TileFile& f) { f.Boxes[0].Air = -1.0f; });
    file("bad-air", "a surface without air", [](WB::TileFile& f) { f.Boxes[0].Air = INF; });
    file("bad-air", "a surface that leads on", [](WB::TileFile& f) { f.Boxes[0].Toward = 1; });
    file("bad-air", "air without a way", [](WB::TileFile& f) { f.Boxes[2].Air = 3.0f; });
    file("bad-air", "a way without air", [](WB::TileFile& f) { f.Boxes[1].Air = INF; });
    file("bad-air", "toward a box not linked", [](WB::TileFile& f)
    {
        f.Boxes[2].Air = 9.0f;
        f.Boxes[2].Toward = 0;
    });
    file("bad-air", "air that does not fall", [](WB::TileFile& f)
    {
        f.First = {0, 1, 3, 4};
        f.Links = {1, 0, 2, 1};
        f.Boxes[2].Air = 5.0f;
        f.Boxes[2].Toward = 1;
    });

    // Whatever the bytes are, reading them ends in an answer or a name, and what is read can be asked
    Rng rng(5);
    int read = 0, unnamed = 0;
    for (int i = 0; i < 20000; ++i)
    {
        Bytes changed = sound;
        for (int k = Roll(rng, 1, 3); k > 0; --k)
            changed[Roll(rng, 0, int(changed.size()) - 1)] = static_cast<std::uint8_t>(Roll(rng, 0, 255));

        std::string said;
        std::optional<WB::TileFile> const file = WB::Read(changed, said);
        unnamed += !file && said.find(':') == std::string::npos;
        if (!file)
            continue;

        ++read;
        std::vector<std::string> refusals;
        std::shared_ptr<WB::Water const> const water = WB::Water::Make({*file}, refusals);
        water->IsClear({1.0, 1.0, -1.0}, {7.0, 3.0, -2.0});
        water->Near({1.0, 1.0, 3.0}, 9.0);
    }

    Check(read > 0 && !unnamed, "20,000 spoilt files: each is refused by name or can be asked");
}

void TestMap()
{
    std::vector<std::string> refusals;
    Check(!WB::Water::Make({}, refusals) && refusals.empty(), "no files, no water, no refusal");

    WB::TileFile const first = SmallFile();
    WB::TileFile coarse = SmallFile(), north = SmallFile();
    north.TileX = 30;
    coarse.TileY = 30;
    coarse.Cells = 256;
    std::shared_ptr<WB::Water const> water = WB::Water::Make({first, coarse, first, north}, refusals);
    Check(water && water->GetBoxes().size() == 6 && refusals.size() == 2,
        "a tile of other cells and one that comes twice are left out, the rest is there");

    double const nan = std::numeric_limits<double>::quiet_NaN();
    bool none = true;
    for (Point const& place : {Point{nan, 1.0, -1.0}, Point{1e300, 1.0, -1.0}, Point{1.0, -1e300, -1.0},
        Point{1.0, 1.0, std::numeric_limits<double>::infinity()}, Point{40000.0, 1.0, -1.0}})
        none = none && water->BoxAt(place) == NONE && !water->Near(place, 50.0) &&
            !water->IsClear({1.0, 1.0, -1.0}, place) && !water->IsClear(place, {1.0, 1.0, -1.0});

    Check(none, "a place off the map or of no numbers is in no water");
    Check(water->Near({1.0, 1.0, 0.4}, 1e12).has_value() && !water->Near({1.0, 1.0, 0.4}, nan) &&
        !water->Near({1.0, 1.0, 0.4}, 0.0), "any reach has an answer");
    std::optional<Point> const under = water->Near({1.0, 1.0, 0.4}, 2.0);
    Check(water->BoxAt({1.0, 1.0, 0.4}) == NONE && under && std::abs(under->Z + 0.5) < 1e-9,
        "over the top cell the box is near, not at");
}

void TestFolder()
{
    namespace fs = std::filesystem;
    std::uint64_t const stamp = std::chrono::steady_clock::now().time_since_epoch().count();
    fs::path const folder = fs::temp_directory_path() / ("water-boxes-selftest-" + std::to_string(stamp));
    std::vector<std::string> refusals;
    Check(!WB::Water::Load(folder.string(), MAP, refusals) && refusals.empty(), "a folder that is not there is silent");

    fs::create_directories(folder);
    auto const write = [&folder](std::string const& name, Bytes const& bytes)
    {
        std::ofstream(folder / name, std::ios::binary).write(reinterpret_cast<char const*>(bytes.data()),
            static_cast<std::streamsize>(bytes.size()));
    };
    Bytes const sound = Write(SmallFile());
    WB::TileFile north = SmallFile();
    north.TileX = 30;
    write("0073131.mwater", sound);
    write("0073031.mwater", Write(north));
    write("0073032.mwater", sound);                                  // names another tile
    write("0073033.mwater", Bytes(sound.begin(), sound.end() - 5));  // cut
    write("0073034.mwater", {});
    write("0083131.mwater", sound);  // another map's
    write("0073131.mmtile", sound);
    write("007x131.mwater", sound);
    std::string const doors = "map\ttile\tx\ty\tz\tcells\n"
        "7\t0073131\t8.9\t1.6\t-2.5\t3\n"     // east of the second box
        "7\t0073131\t60.0\t1.6\t-2.5\t3\n"    // beside no water
        "7\t0073131\t1.6\t1.6\t-2.5\t3\n"     // in the water
        "8\t0083131\t8.9\t1.6\t-2.5\t3\n"     // another map's
        "7\t0073131\tnowhere\n";
    write(WB::DOOR_FILE, Bytes(doors.begin(), doors.end()));
    std::shared_ptr<WB::Water const> const water = WB::Water::Load(folder.string(), MAP, refusals);
    Check(water && water->GetBoxes().size() == 6, "the sound files of the map are loaded");
    std::span<WB::RoomDoor const> const list = water->GetDoors();
    Check(list.size() == 1 && water->BoxAt(list[0].Wet) == list[0].Box && water->BoxAt(list[0].Room) == NONE,
        "the map's one sound door is there");
    std::vector<WB::Exit> const exits = water->Exits({6.0, 1.6, -2.5}, 20.0);
    Check(exits.size() == 2 && exits[0].Door == 0 && exits[0].Yards < 3.0 &&
        exits[1].Door == NONE && water->AllExits(water->BoxAt({6.0, 1.6, -2.5})).size() == 2,
        "a door is a place to leave the water, like the surface");
    Check(refusals.size() == 6 && std::count_if(refusals.begin(), refusals.end(),
        [](std::string const& r) { return r.starts_with("bad-door:"); }) == 3, "the doors that are none are named");
    Check(refusals.size() >= 3 && refusals[0].starts_with("0073032.mwater: bad-tile:") &&
        refusals[1].starts_with("0073033.mwater: truncated:") && refusals[2].starts_with("0073034.mwater: truncated:"),
        "the others are named");
    std::error_code error;
    fs::remove_all(folder, error);
}

// The three places the plan names; the prototype's yards beside them. Without an end: to air.
struct RealWay
{
    std::uint32_t Map;
    char const* Name;
    Point From;
    std::optional<Point> To;
    double Prototype;
};

RealWay const REAL_WAYS[]{
    {1, "wreck, first box", {7075.8, 437.3, -21.3}, {}, 76},
    {1, "wreck, second box", {7134.3, 345.9, -42.0}, {}, 75},
    {48, "the pool", {-746.744, -169.427, -50.62}, {}, 51},
    {0, "stairs to hall, near", {-10406.0, -3834.0, -42.0}, Point{-10360.0, -3850.0, -50.0}, 50},
    {0, "stairs to hall, far", {-10406.0, -3834.0, -42.0}, Point{-10340.0, -3830.0, -43.0}, 69}};

void TestRealWays(std::uint32_t map, WB::Water const& water)
{
    using Clock = std::chrono::steady_clock;
    auto const since = [](Clock::time_point start)
        { return std::chrono::duration<double, std::milli>(Clock::now() - start).count(); };
    for (RealWay const& real : REAL_WAYS)
    {
        std::optional<Point> const from = water.Near(real.From, 8.0);
        std::optional<Point> to = real.To ? water.Near(*real.To, 8.0) : std::nullopt;
        if (real.Map != map || !from)
            continue;

        WB::Way const air = water.ToAir(*from);
        WB::Way const way = to ? water.Between(*from, *to, 1000.0) : air;
        Check(way.Is == WB::Answer::Found, std::string(real.Name) + ": a way is found");
        if (way.Is != WB::Answer::Found)
            continue;

        // Without an end the search goes to where the way to air ends
        if (!to)
            to = air.Points.back();

        WB::Way const search = water.Between(*from, *to, 1000.0);
        std::printf("%s: %.1f yd (prototype %.0f), search %.1f yd over %u boxes, %zu points; to air %.1f yd\n",
            real.Name, way.Yards, real.Prototype, search.Yards, search.Opened, search.Points.size(), air.Yards);

        // From anywhere in the box's piece around the place, to the same end
        Rng rng(1);
        std::uint32_t const piece = water.GetBoxes()[water.BoxAt(*from)].Piece;
        for (double const limit : {1000.0, 150.0, 60.0})
        {
            std::vector<double> ms, opened, exitMs, exits, airMs;
            int found = 0, straight = 0, bad = 0;
            for (int i = 0; i < 200000 && ms.size() < 2000; ++i)
            {
                Point const start{from->X + Roll(rng, -100.0, 100.0), from->Y + Roll(rng, -100.0, 100.0),
                    from->Z + Roll(rng, -60.0, 60.0)};
                std::uint32_t const box = water.BoxAt(start);
                if (box == NONE || water.GetBoxes()[box].Piece != piece)
                    continue;

                Clock::time_point clock = Clock::now();
                WB::Way const one = water.Between(start, *to, limit);
                ms.push_back(since(clock));
                opened.push_back(one.Opened);
                found += one.Is == WB::Answer::Found;
                straight += one.Points.size() == 2;
                for (std::size_t k = 1; k < one.Points.size(); ++k)
                    bad += !water.IsClear(one.Points[k - 1], one.Points[k]);

                bad += one.Yards > limit || (limit == 1000.0 && one.Is != WB::Answer::Found);
                clock = Clock::now();
                WB::Way const up = water.ToAir(start);
                airMs.push_back(since(clock));
                bad += up.Is != WB::Answer::Found;
                if (limit < 1000.0 || ms.size() <= 200)
                {
                    clock = Clock::now();
                    std::vector<WB::Exit> const reached = water.Exits(start, limit);
                    exitMs.push_back(since(clock));
                    exits.push_back(double(reached.size()));
                    bad += up.Yards < limit * 0.5 && reached.empty();
                }
            }

            std::printf("  limit %.0f: %zu starts, %d found (%d straight); search %s ms, boxes %s; to air %s ms; exits "
                "%s ms, number %s\n", limit, ms.size(), found, straight, Spread(ms).c_str(), Spread(opened).c_str(),
                Spread(airMs).c_str(), Spread(exitMs).c_str(), Spread(exits).c_str());
            Check(!bad, std::string(real.Name) + ": the ways around it hold, " + std::to_string(bad) + " do not");
        }
    }
}

// The files of a real folder: the air inside each tile against the builder's, and over the borders worked out anew
void TestReal(std::string const& folder)
{
    std::set<std::uint32_t> maps;
    for (std::filesystem::directory_entry const& entry : std::filesystem::directory_iterator(folder))
        if (entry.path().extension() == ".mwater")
            maps.insert(std::stoul(entry.path().filename().string().substr(0, 3)));

    auto const linksOf = [](WB::Water const& water)
    {
        Links links;
        for (std::uint32_t i = 0; i < water.GetBoxes().size(); ++i)
            links.emplace_back(water.GetLinks(i).begin(), water.GetLinks(i).end());

        return links;
    };
    for (std::uint32_t const map : maps)
    {
        std::vector<std::string> refusals;
        auto const start = std::chrono::steady_clock::now();
        std::shared_ptr<WB::Water const> const water = WB::Water::Load(folder, map, refusals);
        double const ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
        Check(water && refusals.empty(), "map " + std::to_string(map) + " loads" +
            (refusals.empty() ? "" : ": " + refusals.front()));
        if (!water)
            continue;

        std::vector<Box> const boxes(water->GetBoxes().begin(), water->GetBoxes().end());
        Scale const scale{TILE_YARDS / 512, 1.0};
        std::vector<float> const air = FindAir(scale, boxes, linksOf(*water)).first;
        int differ = 0;
        std::size_t none = 0;
        for (std::uint32_t i = 0; i < boxes.size(); ++i)
        {
            differ += !Same(air[i], boxes[i].Air) || !TowardHolds(scale, boxes, i, water->GetLinks(i));
            none += boxes[i].Air == INF;
        }

        // The same tiles one by one: what the borders changed
        std::size_t at = 0, joins = water->GetLinks(0).size(), gained = 0, nearer = 0, tiles = 0;
        for (std::uint32_t i = 1; i < boxes.size(); ++i)
            joins += water->GetLinks(i).size();

        std::set<std::string> names;
        for (std::filesystem::directory_entry const& entry : std::filesystem::directory_iterator(folder))
            if (std::string const name = entry.path().filename().string();
                name.ends_with(".mwater") && std::stoul(name.substr(0, 3)) == map)
                names.insert(name);

        for (std::string const& name : names)
        {
            std::ifstream stream(std::filesystem::path(folder) / name, std::ios::binary);
            std::string const text{std::istreambuf_iterator<char>(stream), std::istreambuf_iterator<char>()};
            std::string refusal;
            std::optional<WB::TileFile> const file =
                WB::Read(std::span(reinterpret_cast<std::uint8_t const*>(text.data()), text.size()), refusal);
            if (!file)
                continue;

            ++tiles;
            joins -= file->Links.size();
            for (Box const& box : file->Boxes)
            {
                float const joined = boxes[at++].Air;
                gained += box.Air == INF && joined < INF;
                nearer += box.Air < INF && joined < box.Air;
                differ += joined > box.Air;
            }
        }

        std::printf("map %u: %zu tiles, %zu boxes in %.1f ms, %zu joins over borders; air: %zu only over a border, "
            "%zu nearer over one, %zu none\n", map, tiles, boxes.size(), ms, joins / 2, gained, nearer, none);
        Check(!differ, "map " + std::to_string(map) + ": air worked out anew, " + std::to_string(differ) + " differ");
        TestRealWays(map, *water);
    }
}
}

int main(int argc, char** argv)
{
    int worlds = 600;
    std::string folder;
    for (int i = 1; i + 1 < argc; i += 2)
    {
        if (!std::strcmp(argv[i], "--worlds"))
            worlds = std::atoi(argv[i + 1]);

        if (!std::strcmp(argv[i], "--folder"))
            folder = argv[i + 1];
    }

    TestRefusals();
    TestMap();
    TestFolder();
    TestWorlds(worlds);
    if (!folder.empty())
        TestReal(folder);

    std::printf("water-boxes: %d passed, %d failed\n", passed, failed);
    return failed ? 1 : 0;
}
