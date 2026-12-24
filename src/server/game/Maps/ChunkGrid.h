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

#ifndef AZEROTHCORE_CHUNK_GRID_H
#define AZEROTHCORE_CHUNK_GRID_H

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

// The chunk grid of a continent's update (map-chunks MC9a; MC.7, MC.10). Plain integers on search cells
// (GridDefines.h: 512 per axis; which way world x and y run does not matter here). A chunk is Side x Side cells,
// Side = 2 x (Reach + MovementCells). One fixed grid per map, shifted by an offset (x, y), each 0 to Side - 1, that
// the server chooses from where the players stand. Chunks at the map's edge are clipped (column 0 can be one cell
// wide). Phase = column parity + 2 x row parity: the four phases run one after the other, the chunks of one phase
// may run side by side. A task reads and writes at most Reach + MovementCells cells beyond its chunk (its widened
// area); two chunks of one phase have a whole chunk between them, so their widened areas touch but share no cell.
namespace ChunkGrid
{
constexpr int MapCells = 512;     // TOTAL_NUMBER_OF_CELLS_PER_MAP
constexpr int MovementCells = 1;  // how far a subject may move in one pass
constexpr int PhaseCount = 4;

// An inclusive cell range on one axis; empty when lo > hi
struct Span
{
    int lo;
    int hi;

    constexpr bool Contains(int cell) const { return cell >= lo && cell <= hi; }
    constexpr int Size() const { return hi < lo ? 0 : hi - lo + 1; }
};

// A rectangle of cells; empty when one of its spans is
struct Area
{
    Span x;
    Span y;

    constexpr bool Contains(int cellX, int cellY) const { return x.Contains(cellX) && y.Contains(cellY); }
};

// The cells a grid search reads (Cell::Visit), in its order: the whole rectangle of the search, or its octagon when
// both sides are longer than 5 cells. limit (none: null) skips the cells outside it: inside a chunk task the first
// cell beyond the task's widened area belongs to another running task. The octagon is that of the whole search:
// clipping the rectangle first would move its cut corners inside the limit and lose cells there.
template <class Visitor>
void ForEachSearchCell(Area const& search, Area const* limit, Visitor&& visit)
{
    auto const visitInside = [limit, &visit](int x, int y)
    {
        if (!limit || limit->Contains(x, y))
            visit(x, y);
    };

    bool const octagon = search.x.hi > search.x.lo + 4 && search.y.hi > search.y.lo + 4;
    // How many columns on each side lose cells at both ends, one more with each column outwards
    int const cut =
        octagon ? static_cast<int>(std::ceil(static_cast<float>(search.x.hi - search.x.lo) * 0.3f - 0.5f)) : 0;
    int const firstFull = search.x.lo + cut;
    int const lastFull = search.x.hi - cut;
    for (int x = firstFull; x <= lastFull; ++x)
        for (int y = search.y.lo; y <= search.y.hi; ++y)
            visitInside(x, y);

    for (int step = 1; step <= cut; ++step)
        for (int y = search.y.hi - step; y >= search.y.lo + step; --y)
        {
            visitInside(firstFull - step, y);
            visitInside(lastFull + step, y);
        }
}

// The grid's shift in cells, each 0 to Side - 1
struct Offset
{
    int x = 0;
    int y = 0;

    constexpr bool operator==(Offset const&) const = default;
};

struct Chunk
{
    int column = 0;
    int row = 0;

    constexpr bool operator==(Chunk const&) const = default;
};

// The players standing in one occupied search cell
struct CellLoad
{
    std::uint16_t x = 0;
    std::uint16_t y = 0;
    std::uint32_t players = 0;
};

// The offset chooser's answer and its score (the sum over the phases of the largest player count in one chunk)
struct Choice
{
    Offset offset;
    std::uint64_t score = 0;
};

// The grid for a reach in cells: two cells are out of reach when they are more than ReachCells apart in x or in y
template <int ReachCells>
struct Grid
{
    static_assert(ReachCells > 0);

    static constexpr int Reach = ReachCells;
    // How far a task may touch beyond its chunk; also half the chunk's side
    static constexpr int Margin = Reach + MovementCells;
    static constexpr int Side = 2 * Margin;
    static constexpr int OffsetCount = Side * Side;
    static constexpr int MaxChunksPerAxis = (MapCells - 1 + Side - 1) / Side + 1;
    static constexpr int MaxChunks = MaxChunksPerAxis * MaxChunksPerAxis;

    static constexpr bool ValidOffset(Offset offset)
    {
        return offset.x >= 0 && offset.x < Side && offset.y >= 0 && offset.y < Side;
    }

    // The chunk index of a cell on one axis
    static constexpr int IndexOf(int cell, int offset) { return (cell + offset) / Side; }
    static constexpr int ChunksPerAxis(int offset) { return IndexOf(MapCells - 1, offset) + 1; }

    static constexpr Span Clip(Span span) { return {std::max(span.lo, 0), std::min(span.hi, MapCells - 1)}; }

    // A chunk's cells on one axis, clipped to the map
    static constexpr Span ChunkSpan(int index, int offset)
    {
        return Clip({index * Side - offset, (index + 1) * Side - offset - 1});
    }

    // A chunk's widened area on one axis: the chunk plus Margin cells each side, clipped to the map
    static constexpr Span WidenedSpan(int index, int offset)
    {
        return Clip({index * Side - offset - Margin, (index + 1) * Side - offset - 1 + Margin});
    }

    static constexpr Chunk ChunkOf(int x, int y, Offset offset) { return {IndexOf(x, offset.x), IndexOf(y, offset.y)}; }
    static constexpr int PhaseOf(Chunk chunk) { return (chunk.column & 1) + 2 * (chunk.row & 1); }

    // This cell lies in that chunk's widened area
    static constexpr bool InWidened(int x, int y, Chunk chunk, Offset offset)
    {
        return WidenedSpan(chunk.column, offset.x).Contains(x) && WidenedSpan(chunk.row, offset.y).Contains(y);
    }

    // How many cells this cell lies outside that chunk (the larger of x and y; 0 inside)
    static constexpr int CellsOutside(int x, int y, Chunk chunk, Offset offset)
    {
        return std::max(AxisOutside(x, ChunkSpan(chunk.column, offset.x)),
                        AxisOutside(y, ChunkSpan(chunk.row, offset.y)));
    }

    static constexpr bool AtMostOutside(int x, int y, Chunk chunk, Offset offset, int cells)
    {
        return CellsOutside(x, y, chunk, offset) <= cells;
    }

    // Out of reach: more than Reach cells apart in x or in y (ReachCounter::Far's rule on cells)
    static constexpr bool Far(int ax, int ay, int bx, int by)
    {
        return ax - bx > Reach || bx - ax > Reach || ay - by > Reach || by - ay > Reach;
    }

    // The offset's score for the players per occupied cell: the sum over the four phases of the largest player
    // count in one chunk. loads is all zero on entry and left so; cells outside the map are ignored.
    static std::uint64_t Score(std::vector<CellLoad> const& cells, Offset offset,
                               std::array<std::uint32_t, MaxChunks>& loads)
    {
        for (CellLoad const& cell : cells)
            if (cell.x < MapCells && cell.y < MapCells)
                loads[LoadIndex(cell, offset)] += cell.players;

        std::array<std::uint32_t, PhaseCount> largest{};
        for (CellLoad const& cell : cells)
        {
            if (cell.x >= MapCells || cell.y >= MapCells)
                continue;

            std::size_t const index = LoadIndex(cell, offset);
            int const phase = PhaseOf(ChunkOf(cell.x, cell.y, offset));
            largest[phase] = std::max(largest[phase], loads[index]);
            loads[index] = 0;
        }

        std::uint64_t sum = 0;
        for (std::uint32_t const phaseLargest : largest)
            sum += phaseLargest;

        return sum;
    }

    // Of the Side x Side offsets, the one with the smallest score; a tie keeps the current offset (an invalid
    // current one counts as 0, 0), a tie between two others keeps the first in the order y, then x.
    static Choice Choose(std::vector<CellLoad> const& cells, Offset current)
    {
        std::array<std::uint32_t, MaxChunks> loads{};
        if (!ValidOffset(current))
            current = {};

        Choice best{current, Score(cells, current, loads)};
        for (int y = 0; y < Side; ++y)
            for (int x = 0; x < Side; ++x)
            {
                Offset const offset{x, y};
                if (offset == current)
                    continue;

                std::uint64_t const score = Score(cells, offset, loads);
                if (score < best.score)
                    best = {offset, score};
            }

        return best;
    }

private:
    static constexpr int AxisOutside(int cell, Span span)
    {
        return cell < span.lo ? span.lo - cell : (cell > span.hi ? cell - span.hi : 0);
    }

    static constexpr std::size_t LoadIndex(CellLoad const& cell, Offset offset)
    {
        Chunk const chunk = ChunkOf(cell.x, cell.y, offset);
        return static_cast<std::size_t>(chunk.row * MaxChunksPerAxis + chunk.column);
    }
};

// MC.10: reach 8 cells, side 18 (at most 30 x 30 chunks); the fallback reach 6, side 14
using Default = Grid<8>;
using Fallback = Grid<6>;

static_assert(Default::Side == 18 && Default::MaxChunksPerAxis == 30 && Default::OffsetCount == 324);
static_assert(Fallback::Side == 14 && Fallback::OffsetCount == 196);
}  // namespace ChunkGrid

#endif
