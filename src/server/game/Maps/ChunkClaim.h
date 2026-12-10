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

#ifndef AZEROTHCORE_CHUNK_CLAIM_H
#define AZEROTHCORE_CHUNK_CLAIM_H

#include <algorithm>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <vector>

// The claims of a chunked pass's phase (map-chunks MC15a, MC.24, design 5): how many threads run its tasks, in which
// order they are taken, and how a thread takes the next one. No game types: tests/chunk-claim-selftest.cpp runs it
// offline
namespace ChunkClaim
{
// MapUpdate.Chunks to the threads one phase of a map may use: 0 and 1 give one (the map's own thread), N at most N,
// never more than maxSlots (each thread runs its tasks in a slot of its own)
inline std::size_t Threads(std::uint32_t chunks, std::size_t maxSlots)
{
    return chunks < 2 ? 1 : std::min<std::size_t>(chunks, maxSlots);
}

// The help tickets a phase of tasks pushes: one per thread beyond the map's own, none beyond the tasks
inline std::size_t Tickets(std::size_t tasks, std::size_t threads)
{
    return tasks ? std::min(tasks, threads) - 1 : 0;
}

// MC.24, a task's claim key (ns): its chunk's time in the previous pass; for a chunk that had no task then, its
// subjects times the map's mean time per subject (0 before the first mean)
inline std::uint64_t Key(std::uint32_t previousUs, std::uint32_t previousSubjects, std::uint32_t subjects,
                         double nsPerSubject)
{
    if (previousSubjects)
        return static_cast<std::uint64_t>(previousUs) * 1000;

    return static_cast<std::uint64_t>(subjects * nsPerSubject + 0.5);
}

struct Task
{
    std::uint64_t key = 0;
    std::size_t index = 0;  // the chunk's index in the pass
};

// Largest key first; equal keys keep the order they came in (the list order: by chunk row, then column)
inline void Sort(std::vector<Task>& tasks)
{
    std::stable_sort(tasks.begin(), tasks.end(), [](Task const& a, Task const& b) { return a.key > b.key; });
}

// One phase at a time. The map's thread publishes the phase's tasks under a new sequence number; a claim names the
// sequence it serves and takes the next position, none once every task is claimed or for another sequence (a ticket
// that comes after its phase). Each claimed task ends with Finish; Wait returns once every published task has ended,
// and what a task wrote before its Finish is then visible. The mutex is a leaf: only the counters run under it
class Phase
{
public:
    std::uint64_t Publish(std::size_t tasks)
    {
        std::lock_guard<std::mutex> const guard(_mutex);
        _tasks = tasks;
        _next = 0;
        _unfinished = tasks;
        return ++_sequence;
    }

    bool Claim(std::uint64_t sequence, std::size_t& position)
    {
        std::lock_guard<std::mutex> const guard(_mutex);
        if (sequence != _sequence || _next >= _tasks)
            return false;

        position = _next++;
        return true;
    }

    void Finish()
    {
        std::lock_guard<std::mutex> const guard(_mutex);
        if (!--_unfinished)
            _done.notify_all();
    }

    void Wait()
    {
        std::unique_lock<std::mutex> lock(_mutex);
        _done.wait(lock, [this] { return !_unfinished; });
    }

private:
    std::mutex _mutex;
    std::condition_variable _done;
    std::uint64_t _sequence = 0;
    std::size_t _tasks = 0;
    std::size_t _next = 0;
    std::size_t _unfinished = 0;
};
}  // namespace ChunkClaim

#endif
