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

#ifndef AZEROTHCORE_CHUNK_PASS_H
#define AZEROTHCORE_CHUNK_PASS_H

#include "ChunkGrid.h"
#include "Define.h"
#include <array>
#include <cstddef>
#include <string>
#include <unordered_set>
#include <vector>

class Player;
class Unit;
class WorldObject;

// A continent's pass in chunk order (map-chunks batch C; MapUpdate.Chunks not 0 on maps 0, 1, 530, 571): Map holds
// one per continent from its first chunked pass and Map::UpdateChunked (ChunkPass.cpp) runs it. Included by Map.cpp
// and ChunkPass.cpp only. Every pass the assign puts each subject in the world in one place: a bot player and a
// listed object in the slice of its position's chunk, a listed transport in the serial slice (MC.8); a real
// client's player is only counted, it updates in the head. The phases run the slices and empty them: of a pass
// only its counts and the offset are kept.
class ChunkPass
{
public:
    using Grid = ChunkGrid::Default;

    // One chunk's subjects in list order, for one pass; the vectors keep their capacity from pass to pass
    struct Slice
    {
        std::vector<Player*> players;
        std::vector<WorldObject*> objects;
    };

    ChunkPass() : _slices(Grid::MaxChunks) {}
    ChunkPass(ChunkPass const&) = delete;
    ChunkPass& operator=(ChunkPass const&) = delete;

    // The recheck pass, before the assign: every player's cell, then the offset whose phases carry the fewest
    // players in their fullest chunk (MC.7; a tie keeps the offset)
    void AddPlayerCell(WorldObject const& player);
    void ChooseOffset();

    // The assign: each player and each listed object in the world, once
    void BeginAssign();
    void AddPlayer(Player* player);
    void AddObject(WorldObject* object);

    // Phases 0 to 3, inside a phase by chunk row, then column: the task runs once for each chunk with a subject,
    // whose slice is then emptied
    template <class Task>
    void RunPhases(Task&& task);

    [[nodiscard]] std::vector<WorldObject*> const& SerialSlice() const { return _serial; }
    // After the serial slice: the count check (a mismatch is logged and counted in count_chunk_mismatch); the
    // serial slice is emptied
    void EndPass(uint32 mapId);

    // ".debug chunks status": the offset, the last pass's counts, the mismatches so far
    [[nodiscard]] std::string Status() const;

private:
    // One pass's counts: the subjects the tasks, the serial slice and the head updated add up to those in the world
    struct Counts
    {
        std::array<uint32, ChunkGrid::PhaseCount> phaseChunks{};  // chunks with a subject per phase
        uint32 world = 0;                                         // players and listed objects in the world
        uint32 tasks = 0;                                         // subjects in the slices the phases ran
        uint32 serial = 0;                                        // the serial slice
        uint32 real = 0;                                          // real clients' players
    };

    static std::size_t IndexOf(ChunkGrid::Chunk chunk)
    {
        return static_cast<std::size_t>(chunk.row * Grid::MaxChunksPerAxis + chunk.column);
    }

    Slice& SliceOf(WorldObject const& subject);

    std::vector<Slice> _slices;
    std::vector<WorldObject*> _serial;
    std::vector<ChunkGrid::CellLoad> _playerCells;
    ChunkGrid::Offset _offset;
    uint64 _offsetScore = 0;
    uint32 _offsetChoices = 0;
    uint32 _offsetChanges = 0;
    Counts _counts;
    uint64 _passes = 0;
    uint64 _mismatches = 0;
};

template <class Task>
void ChunkPass::RunPhases(Task&& task)
{
    int const columns = Grid::ChunksPerAxis(_offset.x);
    int const rows = Grid::ChunksPerAxis(_offset.y);
    for (int phase = 0; phase < ChunkGrid::PhaseCount; ++phase)
    {
        uint32 chunks = 0;
        // Grid::PhaseOf: column parity + 2 x row parity
        for (int row = phase / 2; row < rows; row += 2)
        {
            for (int column = phase % 2; column < columns; column += 2)
            {
                Slice& slice = _slices[IndexOf({column, row})];
                if (slice.players.empty() && slice.objects.empty())
                    continue;

                ++chunks;
                _counts.tasks += static_cast<uint32>(slice.players.size() + slice.objects.size());
                task(slice);
                slice.players.clear();
                slice.objects.clear();
            }
        }

        _counts.phaseChunks[phase] = chunks;
    }
}

// Map.cpp's pass helpers that the chunk order shares with the list order
void SendMapSectionStats(uint32 mapId, uint32 players, bool chunked);
void SampleDelayedVisibility(std::unordered_set<Unit*>& movers);

#endif
