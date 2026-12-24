/*
 * Copyright (C) 2016+     AzerothCore <www.azerothcore.org>, released under GNU GPL v2 license, you may redistribute it
 * and/or modify it under version 2 of the License, or (at your option), any later version.
 */

// Offline selftest of the chunk grid (src/server/game/Maps/ChunkGrid.h; map-chunks MC9a, MC.7, MC.10): for every
// offset, each cell has exactly one chunk, two chunks of one phase have a whole chunk between them, their widened
// areas share no cell, a chunk's eight neighbours are in other phases, the widened area and the reach agree; the
// offset chooser finds the best offset of a crowd on a chunk corner and keeps the current one on a tie. A grid
// search's cells: the octagon's shape, and clipped to a task's area exactly those of the whole search inside it.
// Reach 8 (side 18, 324 offsets) and the fallback reach 6 (side 14, 196 offsets). Run by the hub's
// tools/selftests.js (tests/selftests.json).

#include <algorithm>
#include <array>
#include <cstdint>
#include <iostream>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include "ChunkGrid.h"

namespace
{
int passed = 0;
int failed = 0;

void Check(bool ok, std::string const& what)
{
    if (ok)
        ++passed;
    else
    {
        ++failed;
        if (failed <= 40)
            std::cout << "FAIL " << what << "\n";
    }
}

std::string Name(std::string const& grid, ChunkGrid::Offset offset)
{
    return grid + " offset " + std::to_string(offset.x) + "," + std::to_string(offset.y);
}

// One axis, every offset: each cell in exactly one span (the one IndexOf names), same-parity spans a whole chunk
// apart with widened spans that share no cell (and touch across one chunk), the widened span exactly the chunk plus
// Margin cells clipped to the map
template <class G>
void Axis(std::string const& grid)
{
    using ChunkGrid::MapCells;
    for (int offset = 0; offset < G::Side; ++offset)
    {
        std::string const name = grid + " axis offset " + std::to_string(offset);
        int const count = G::ChunksPerAxis(offset);
        Check(count <= G::MaxChunksPerAxis && G::ChunkSpan(count, offset).Size() == 0,
              name + ": chunks per axis within the maximum, none past the last");

        bool one = true;
        for (int cell = 0; cell < MapCells; ++cell)
        {
            int holders = 0;
            int holder = -1;
            for (int index = 0; index < G::MaxChunksPerAxis + 1; ++index)
                if (G::ChunkSpan(index, offset).Contains(cell))
                {
                    ++holders;
                    holder = index;
                }

            one = one && holders == 1 && holder == G::IndexOf(cell, offset);
        }
        Check(one, name + ": each cell in exactly one chunk, the one IndexOf names");

        bool sizes = true;
        for (int index = 0; index < count; ++index)
        {
            int const size = G::ChunkSpan(index, offset).Size();
            bool const edge = index == 0 || index == count - 1;
            sizes = sizes && size >= 1 && (edge ? size <= G::Side : size == G::Side);
        }
        Check(sizes, name + ": inner chunks Side cells, edge chunks clipped but not empty");

        bool apart = true;
        bool disjoint = true;
        bool touch = true;
        for (int i = 0; i < count; ++i)
            for (int j = i + 2; j < count; j += 2)
            {
                // at least Side whole cells between: index difference at least Side + 1
                apart = apart && G::ChunkSpan(j, offset).lo - G::ChunkSpan(i, offset).hi >= G::Side + 1;
                disjoint = disjoint && G::WidenedSpan(i, offset).hi < G::WidenedSpan(j, offset).lo;
                if (j == i + 2)
                    touch = touch && G::WidenedSpan(i, offset).hi + 1 == G::WidenedSpan(j, offset).lo;
            }
        Check(apart, name + ": same-parity chunks have a whole chunk between them");
        Check(disjoint, name + ": same-parity widened areas share no cell");
        Check(touch, name + ": widened areas across one chunk touch");

        bool widened = true;
        bool reach = true;
        for (int index = 0; index < count; ++index)
        {
            ChunkGrid::Span const chunk = G::ChunkSpan(index, offset);
            ChunkGrid::Span const wide = G::WidenedSpan(index, offset);
            widened = widened && wide.lo == std::max(0, chunk.lo - G::Margin) &&
                      wide.hi == std::min(MapCells - 1, chunk.hi + G::Margin);
            // every cell within Reach + the movement cell of a chunk cell is in the widened area
            for (int cell = chunk.lo; cell <= chunk.hi; ++cell)
                for (int d = -G::Margin; d <= G::Margin; ++d)
                    if (cell + d >= 0 && cell + d < MapCells)
                        reach = reach && wide.Contains(cell + d);
        }
        Check(widened, name + ": widened area is the chunk plus Margin cells, clipped");
        Check(reach, name + ": a cell within Reach + 1 of a chunk cell is in its widened area");
    }
}

// Both axes, every offset pair: the areas sum to the map, neighbours in other phases, same-phase chunks two apart
// a whole chunk apart with disjoint widened areas, and the cell tests at the widened area's edge
template <class G>
int Plane(std::string const& grid)
{
    using ChunkGrid::Chunk;
    using ChunkGrid::MapCells;
    using ChunkGrid::Offset;
    int offsets = 0;
    for (int oy = 0; oy < G::Side; ++oy)
        for (int ox = 0; ox < G::Side; ++ox)
        {
            Offset const offset{ox, oy};
            std::string const name = Name(grid, offset);
            int const columns = G::ChunksPerAxis(ox);
            int const rows = G::ChunksPerAxis(oy);
            ++offsets;

            long long area = 0;
            bool neighbours = true;
            bool samePhase = true;
            bool own = true;
            bool edges = true;
            for (int row = 0; row < rows; ++row)
                for (int column = 0; column < columns; ++column)
                {
                    Chunk const chunk{column, row};
                    ChunkGrid::Span const xs = G::ChunkSpan(column, ox);
                    ChunkGrid::Span const ys = G::ChunkSpan(row, oy);
                    area += static_cast<long long>(xs.Size()) * ys.Size();
                    own =
                        own && G::ChunkOf(xs.lo, ys.lo, offset) == chunk && G::ChunkOf(xs.hi, ys.hi, offset) == chunk &&
                        G::CellsOutside(xs.lo, ys.hi, chunk, offset) == 0 && G::InWidened(xs.hi, ys.lo, chunk, offset);

                    for (int dr = -2; dr <= 2; ++dr)
                        for (int dc = -2; dc <= 2; ++dc)
                        {
                            Chunk const other{column + dc, row + dr};
                            if ((dc == 0 && dr == 0) || other.column < 0 || other.row < 0 || other.column >= columns ||
                                other.row >= rows)
                                continue;

                            bool const same = G::PhaseOf(other) == G::PhaseOf(chunk);
                            if (dc >= -1 && dc <= 1 && dr >= -1 && dr <= 1)
                                neighbours = neighbours && !same;
                            if ((dc & 1) || (dr & 1))
                                continue;

                            // two apart in x or y (or both): same phase, a whole chunk between, widened areas apart
                            ChunkGrid::Span const oxs = G::ChunkSpan(other.column, ox);
                            ChunkGrid::Span const oys = G::ChunkSpan(other.row, oy);
                            int const gapX = std::max(oxs.lo - xs.hi, xs.lo - oxs.hi) - 1;
                            int const gapY = std::max(oys.lo - ys.hi, ys.lo - oys.hi) - 1;
                            ChunkGrid::Span const wx = G::WidenedSpan(column, ox);
                            ChunkGrid::Span const wy = G::WidenedSpan(row, oy);
                            ChunkGrid::Span const owx = G::WidenedSpan(other.column, ox);
                            ChunkGrid::Span const owy = G::WidenedSpan(other.row, oy);
                            bool const shareX = wx.lo <= owx.hi && owx.lo <= wx.hi;
                            bool const shareY = wy.lo <= owy.hi && owy.lo <= wy.hi;
                            samePhase = samePhase && same && std::max(gapX, gapY) >= G::Side && !(shareX && shareY);
                        }

                    // the cell tests at the edge of the widened area, from the chunk's last cell
                    for (int d = G::Reach - 1; d <= G::Margin + 1; ++d)
                    {
                        int const x = xs.hi + d;
                        if (x >= MapCells)
                            break;

                        edges = edges && G::CellsOutside(x, ys.hi, chunk, offset) == d &&
                                G::InWidened(x, ys.hi, chunk, offset) == (d <= G::Margin) &&
                                G::AtMostOutside(x, ys.lo, chunk, offset, G::Reach) == (d <= G::Reach) &&
                                G::Far(xs.hi, ys.hi, x, ys.hi) == (d > G::Reach);
                        int const y = ys.lo - d;
                        if (y >= 0)
                            edges = edges && G::CellsOutside(xs.lo, y, chunk, offset) == d &&
                                    G::InWidened(xs.lo, y, chunk, offset) == (d <= G::Margin);
                    }
                }

            Check(area == static_cast<long long>(MapCells) * MapCells, name + ": the chunks' areas sum to the map");
            Check(own, name + ": a chunk's corner cells are in it");
            Check(neighbours, name + ": a chunk's eight neighbours are in other phases");
            Check(samePhase, name + ": same-phase chunks a whole chunk apart, widened areas share no cell");
            Check(edges, name + ": cells outside, widened area and reach agree at the widened edge");
        }

    return offsets;
}

template <class G>
void Reach(std::string const& grid)
{
    int const r = G::Reach;
    Check(!G::Far(100, 100, 100 + r, 100) && !G::Far(100, 100, 100, 100 - r), grid + ": Reach cells apart is near");
    Check(G::Far(100, 100, 100 + r + 1, 100) && G::Far(100, 100, 100, 100 - r - 1), grid + ": Reach + 1 apart is far");
    Check(!G::Far(100, 100, 100 + r, 100 + r), grid + ": reach counts per axis, a diagonal of Reach is near");
    Check(G::Far(100, 100, 100 + r + 1, 100 + 1), grid + ": one axis over the reach is far");
}

// The score by a separate route: chunks found by searching the spans, a map of chunk totals
template <class G>
std::uint64_t ReferenceScore(std::vector<ChunkGrid::CellLoad> const& cells, ChunkGrid::Offset offset)
{
    std::map<std::pair<int, int>, std::uint64_t> totals;
    for (ChunkGrid::CellLoad const& cell : cells)
    {
        int column = -1;
        int row = -1;
        for (int index = 0; index < G::MaxChunksPerAxis; ++index)
        {
            if (G::ChunkSpan(index, offset.x).Contains(cell.x))
                column = index;
            if (G::ChunkSpan(index, offset.y).Contains(cell.y))
                row = index;
        }
        totals[{column, row}] += cell.players;
    }

    std::uint64_t largest[ChunkGrid::PhaseCount] = {};
    for (auto const& [chunk, total] : totals)
    {
        int const phase = (chunk.first % 2) + 2 * (chunk.second % 2);
        largest[phase] = std::max(largest[phase], total);
    }

    return largest[0] + largest[1] + largest[2] + largest[3];
}

ChunkGrid::CellLoad Cell(int x, int y, std::uint32_t players)
{
    return {static_cast<std::uint16_t>(x), static_cast<std::uint16_t>(y), players};
}

template <class G>
void Chooser(std::string const& grid)
{
    using ChunkGrid::Offset;
    int const s = G::Side;
    // Crowd A: four cells of 15 on the corners of a Side x Side block from cell 10; at offset 0 the block straddles
    // the corner of chunks (0, 0) to (1, 1). Only at offset (best, best) it lies in one chunk, and then a crowd of 60
    // in one cell (B) sits two chunks further in x and y, in the same phase: score 60, every other offset more.
    int const best = (s - 10 % s) % s;
    int const b = 3 * s - best + 2;
    std::vector<ChunkGrid::CellLoad> const crowd{Cell(10, 10, 15), Cell(10 + s - 1, 10, 15), Cell(10, 10 + s - 1, 15),
                                                 Cell(10 + s - 1, 10 + s - 1, 15), Cell(b, b, 60)};
    Check(G::ChunkOf(10, 10, {}) == ChunkGrid::Chunk{0, 0} &&
              G::ChunkOf(10 + s - 1, 10 + s - 1, {}) == ChunkGrid::Chunk{1, 1},
          grid + ": the crowd sits on a chunk corner at offset 0");

    std::array<std::uint32_t, G::MaxChunks> loads{};
    std::uint64_t minimum = UINT64_MAX;
    int atMinimum = 0;
    bool same = true;
    for (int y = 0; y < s; ++y)
        for (int x = 0; x < s; ++x)
        {
            std::uint64_t const score = G::Score(crowd, {x, y}, loads);
            same = same && score == ReferenceScore<G>(crowd, {x, y});
            if (score < minimum)
            {
                minimum = score;
                atMinimum = 0;
            }

            if (score == minimum)
                ++atMinimum;
        }

    bool clean = true;
    for (std::uint32_t const load : loads)
        clean = clean && load == 0;
    Check(same, grid + ": the score matches the reference at every offset");
    Check(clean, grid + ": the score leaves its scratch zeroed");
    Check(minimum == 60 && atMinimum == 1, grid + ": the crowd has one best offset, score 60");
    Check(G::Score(crowd, {}, loads) > 60, grid + ": the corner at offset 0 scores worse");

    ChunkGrid::Choice const choice = G::Choose(crowd, {});
    Check(choice.offset == Offset{best, best} && choice.score == 60,
          grid + ": the chooser moves from 0, 0 to " + std::to_string(best) + "," + std::to_string(best) + " (got " +
              std::to_string(choice.offset.x) + "," + std::to_string(choice.offset.y) + ")");
    Check(G::Choose(crowd, {best, best}).offset == Offset{best, best}, grid + ": the best offset stays");

    // ties keep the current offset: one cell scores the same everywhere, an empty map scores 0 everywhere
    std::vector<ChunkGrid::CellLoad> const single{Cell(200, 300, 7)};
    Offset const current{5, 11};
    ChunkGrid::Choice const kept = G::Choose(single, current);
    Check(kept.offset == current && kept.score == 7, grid + ": a tie everywhere keeps the current offset");
    Check(G::Choose({}, current).offset == current, grid + ": no players keeps the current offset");
    // a tie between the current and another best: crowd A alone fits one chunk only at (best, best), but split it
    // scores the same (its pieces only add up over the phases), so every offset ties and the current one stays
    std::vector<ChunkGrid::CellLoad> const alone(crowd.begin(), crowd.end() - 1);
    Check(G::Choose(alone, current).offset == current, grid + ": a crowd alone ties and keeps the current offset");

    // a made-up spread crowd: the chooser's score is the smallest of all offsets, matching the reference
    std::vector<ChunkGrid::CellLoad> spread;
    std::uint32_t seed = 12345;
    for (int i = 0; i < 300; ++i)
    {
        seed = seed * 1103515245u + 12345u;
        int const x = static_cast<int>((seed >> 8) % 160) + 150;
        seed = seed * 1103515245u + 12345u;
        int const y = static_cast<int>((seed >> 8) % 160) + 200;
        spread.push_back(Cell(x, y, 1 + (seed >> 20) % 9));
    }

    ChunkGrid::Choice const spreadChoice = G::Choose(spread, {});
    std::uint64_t spreadMinimum = UINT64_MAX;
    for (int y = 0; y < s; ++y)
        for (int x = 0; x < s; ++x)
            spreadMinimum = std::min(spreadMinimum, ReferenceScore<G>(spread, {x, y}));
    Check(spreadChoice.score == spreadMinimum && spreadChoice.score == ReferenceScore<G>(spread, spreadChoice.offset),
          grid + ": a spread crowd gets the smallest score of all offsets");
}

using Cells = std::vector<int>;

int CellId(int x, int y) { return y * ChunkGrid::MapCells + x; }

void SearchCells(ChunkGrid::Area const& search, ChunkGrid::Area const* limit, Cells& cells)
{
    cells.clear();
    ChunkGrid::ForEachSearchCell(search, limit, [&cells](int x, int y) { cells.push_back(CellId(x, y)); });
}

// The whole search: no cell twice, none outside its rectangle, all of it up to 5 cells wide, and beyond that less a
// corner of each side: 1 column wide at 6 cells, 5 at 17 (8 cells of radius)
void SearchShape()
{
    struct Shape
    {
        int side;
        int corner;
    };
    for (Shape const& shape : {Shape{1, 0}, {2, 0}, {3, 0}, {5, 0}, {6, 1}, {7, 2}, {9, 2}, {17, 5}})
    {
        ChunkGrid::Area const search{{100, 99 + shape.side}, {200, 199 + shape.side}};
        Cells cells;
        SearchCells(search, nullptr, cells);

        Cells expected;
        for (int y = 0; y < shape.side; ++y)
            for (int x = 0; x < shape.side; ++x)
            {
                // 0 in the columns of full height, 1 in the first cut one, corner in the outermost
                int const cut = std::max({0, shape.corner - x, x - (shape.side - 1 - shape.corner)});
                if (y >= cut && y <= shape.side - 1 - cut)
                    expected.push_back(CellId(100 + x, 200 + y));
            }

        std::sort(cells.begin(), cells.end());
        Check(cells == expected, "a search " + std::to_string(shape.side) + " cells wide reads its octagon once");
    }
}

// Every offset, chunks at the map's edges and inside, centres in the chunk and 1 to 12 cells outside it, radii of 0
// to 8 cells (both an odd and an even width, as a centre near its cell's border gives): the clipped search reads the
// whole search's cells inside the widened area, all of them, in its order, and none outside
template <class G>
void SearchClip(std::string const& grid)
{
    using ChunkGrid::MapCells;
    constexpr int CentreOutside = 12;
    constexpr int MaxRadius = 8;
    auto const centres = [](ChunkGrid::Span chunk)
    {
        std::vector<int> cells{chunk.lo, (chunk.lo + chunk.hi) / 2, chunk.hi};
        for (int outside = 1; outside <= CentreOutside; ++outside)
        {
            cells.push_back(chunk.lo - outside);
            cells.push_back(chunk.hi + outside);
        }
        std::erase_if(cells, [](int cell) { return cell < 0 || cell >= MapCells; });
        return cells;
    };

    std::uint64_t searches = 0;
    std::uint64_t clipped = 0;
    std::uint64_t empty = 0;
    Cells whole;
    Cells inside;
    Cells read;
    for (int oy = 0; oy < G::Side; ++oy)
        for (int ox = 0; ox < G::Side; ++ox)
        {
            int const lastColumn = G::ChunksPerAxis(ox) - 1;
            int const lastRow = G::ChunksPerAxis(oy) - 1;
            bool same = true;
            for (ChunkGrid::Chunk const chunk :
                 {ChunkGrid::Chunk{0, lastRow}, {lastColumn / 2, lastRow / 2}, {lastColumn, 0}})
            {
                ChunkGrid::Area const area{G::WidenedSpan(chunk.column, ox), G::WidenedSpan(chunk.row, oy)};
                std::vector<int> const xs = centres(G::ChunkSpan(chunk.column, ox));
                std::vector<int> const ys = centres(G::ChunkSpan(chunk.row, oy));
                for (int const y : ys)
                    for (int const x : xs)
                        for (int radius = 0; radius <= MaxRadius; ++radius)
                            for (int even = 0; even <= (radius ? 1 : 0); ++even)
                            {
                                ChunkGrid::Area const search{G::Clip({x - radius, x + radius - even}),
                                                             G::Clip({y - radius, y + radius - even})};
                                SearchCells(search, nullptr, whole);
                                SearchCells(search, &area, read);
                                inside.clear();
                                for (int const cell : whole)
                                    if (area.Contains(cell % MapCells, cell / MapCells))
                                        inside.push_back(cell);

                                same = same && read == inside;
                                ++searches;
                                clipped += read.size() < whole.size();
                                empty += read.empty();
                            }
            }
            Check(same, Name(grid, {ox, oy}) + ": a clipped search reads the search's cells inside the area, no other");
        }

    Check(clipped && clipped < searches && empty, grid + ": searches whole, clipped and with no cell left all occur");
    std::cout << "chunk-grid: " << grid << ": " << searches << " searches, " << clipped << " clipped, " << empty
              << " with no cell left\n";
}

template <class G>
void Run(std::string const& grid)
{
    Axis<G>(grid);
    int const offsets = Plane<G>(grid);
    Reach<G>(grid);
    Chooser<G>(grid);
    SearchClip<G>(grid);
    std::cout << "chunk-grid: " << grid << " (reach " << G::Reach << ", side " << G::Side << "): " << offsets
              << " offsets checked\n";
}
}  // namespace

int main()
{
    SearchShape();
    Run<ChunkGrid::Default>("default");
    Run<ChunkGrid::Fallback>("fallback");
    std::cout << "chunk-grid: " << passed << " passed, " << failed << " failed\n";
    return failed ? 1 : 0;
}
