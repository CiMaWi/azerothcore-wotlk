/*
 * Copyright (C) 2016+     AzerothCore <www.azerothcore.org>, released under GNU GPL v2 license, you may redistribute it
 * and/or modify it under version 2 of the License, or (at your option), any later version.
 */

// Offline selftest of a chunked phase's claims (src/server/game/Maps/ChunkClaim.h; map-chunks MC15a, MC.24): the
// claim key and order, the threads and help tickets the switch gives, the sequence rule (a ticket that comes after its
// phase claims nothing, a claim after the phase's last task returns none) and, on real threads, every task claimed
// exactly once with the barrier released only after the last one ended; the counted lock (MC15b) times a contended
// take only. Run by the hub's tools/selftests.js
// (tests/selftests.json).

#include <atomic>
#include <chrono>
#include <cstdint>
#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "ChunkClaim.h"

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

void Keys()
{
    Check(ChunkClaim::Key(120, 4, 9, 50.0) == 120000, "key: the previous pass's time when the chunk had a task then");
    Check(ChunkClaim::Key(0, 3, 9, 50.0) == 0, "key: a previous task under a microsecond keeps its time, not the estimate");
    Check(ChunkClaim::Key(0, 0, 9, 50.0) == 450, "key: no task then, the subjects times the mean");
    Check(ChunkClaim::Key(0, 0, 9, 0.0) == 0, "key: no mean yet (the first pass), the estimate is 0");
    Check(ChunkClaim::Key(0, 0, 3, 33.4) == 100, "key: the estimate rounds to the nearest ns");
}

void Order()
{
    // Keys 5, 9, 5, 0, 9, 7 at chunks 0 to 5 in list order: 9s first in list order, then 7, the 5s in list order, 0
    std::vector<ChunkClaim::Task> tasks{{5, 0}, {9, 1}, {5, 2}, {0, 3}, {9, 4}, {7, 5}};
    ChunkClaim::Sort(tasks);
    std::vector<std::size_t> const expected{1, 4, 5, 0, 2, 3};
    bool same = tasks.size() == expected.size();
    for (std::size_t i = 0; same && i < tasks.size(); ++i)
        same = tasks[i].index == expected[i];
    Check(same, "order: largest key first, equal keys in list order");

    // All keys 0 (one thread computes none): the list order stays
    std::vector<ChunkClaim::Task> flat{{0, 7}, {0, 3}, {0, 9}};
    ChunkClaim::Sort(flat);
    Check(flat[0].index == 7 && flat[1].index == 3 && flat[2].index == 9, "order: equal keys keep the list order");
}

void Counts()
{
    Check(ChunkClaim::Threads(0, 16) == 1 && ChunkClaim::Threads(1, 16) == 1, "threads: switch 0 and 1 give one");
    Check(ChunkClaim::Threads(2, 16) == 2 && ChunkClaim::Threads(4, 16) == 4, "threads: switch N gives N");
    Check(ChunkClaim::Threads(40, 16) == 16, "threads: never more than the slots");
    Check(ChunkClaim::Tickets(0, 4) == 0, "tickets: a phase without a task pushes none");
    Check(ChunkClaim::Tickets(1, 4) == 0, "tickets: one task, the map's thread runs it");
    Check(ChunkClaim::Tickets(3, 4) == 2, "tickets: none beyond the tasks");
    Check(ChunkClaim::Tickets(9, 4) == 3, "tickets: one per thread beyond the map's");
    Check(ChunkClaim::Tickets(9, 1) == 0, "tickets: one thread pushes none");
}

void Sequence()
{
    ChunkClaim::Phase phase;
    std::uint64_t const first = phase.Publish(3);
    std::size_t position = 99;
    bool inOrder = true;
    for (std::size_t expected = 0; expected < 3; ++expected)
        inOrder = inOrder && phase.Claim(first, position) && position == expected;
    Check(inOrder, "sequence: the claims take positions 0, 1, 2 in turn");
    Check(!phase.Claim(first, position), "sequence: a claim after the phase's last task returns none");
    for (int i = 0; i < 3; ++i)
        phase.Finish();
    phase.Wait();
    Check(true, "sequence: the barrier opens once every task finished");

    std::uint64_t const second = phase.Publish(2);
    Check(second != first, "sequence: each phase has a new number");
    Check(!phase.Claim(first, position), "sequence: a late ticket of the previous phase claims nothing");
    Check(phase.Claim(second, position) && position == 0, "sequence: the new phase's first claim takes position 0");
    phase.Finish();
    Check(phase.Claim(second, position) && position == 1, "sequence: ... and its second position 1");
    phase.Finish();
    phase.Wait();

    std::uint64_t const empty = phase.Publish(0);
    Check(!phase.Claim(empty, position), "sequence: a phase without a task gives no claim");
    phase.Wait();
    Check(true, "sequence: the barrier of a phase without a task opens at once");
}

// The map's thread and helpers on real threads, phase after phase: every task runs exactly once, the barrier opens
// only after every task ended, and a ticket of the previous phase claims nothing
void Threads()
{
    constexpr int Phases = 300;
    constexpr int Helpers = 7;
    ChunkClaim::Phase phase;
    std::uint64_t previous = 0;
    int twice = 0;
    int missed = 0;
    int early = 0;
    std::atomic<int> lateClaims{0};
    for (int round = 0; round < Phases; ++round)
    {
        std::size_t const tasks = static_cast<std::size_t>(round % 41);
        std::unique_ptr<std::atomic<int>[]> const runs(new std::atomic<int>[tasks + 1]);
        for (std::size_t i = 0; i <= tasks; ++i)
            runs[i].store(0);
        std::atomic<std::size_t> ended{0};
        std::uint64_t const sequence = phase.Publish(tasks);
        auto const work = [&](std::uint64_t serves)
        {
            std::size_t position = 0;
            while (phase.Claim(serves, position))
            {
                runs[position].fetch_add(1);
                // A task of uneven length, so the threads interleave
                volatile std::uint64_t spin = 0;
                for (std::size_t i = 0; i < (position % 7) * 200; ++i)
                    spin = spin + i;
                ended.fetch_add(1);
                phase.Finish();
            }
        };

        std::vector<std::thread> helpers;
        for (int helper = 0; helper < Helpers; ++helper)
            helpers.emplace_back(work, sequence);
        std::thread late([&]()
        {
            std::size_t position = 0;
            if (round && phase.Claim(previous, position))
                lateClaims.fetch_add(1);
        });

        work(sequence);
        phase.Wait();
        if (ended.load() != tasks)
            ++early;

        for (std::thread& helper : helpers)
            helper.join();
        late.join();
        for (std::size_t i = 0; i < tasks; ++i)
        {
            int const count = runs[i].load();
            if (count > 1)
                ++twice;
            else if (!count)
                ++missed;
        }

        previous = sequence;
    }

    Check(!twice, "threads: no task ran twice (" + std::to_string(twice) + ")");
    Check(!missed, "threads: no task was left (" + std::to_string(missed) + ")");
    Check(!early, "threads: the barrier opened only after every task ended (" + std::to_string(early) + " early)");
    Check(!lateClaims.load(), "threads: a ticket of the previous phase claimed nothing");
    std::cout << "chunk-claim: " << Phases << " phases on " << Helpers + 1 << " threads\n";
}
// MC15b: a free take is not counted; a take the other thread holds for 20 ms is one wait of about that long; a drain
// empties the count; no count given: still locked, nothing counted
void Waits()
{
    std::mutex mutex;
    ChunkClaim::WaitCount waits;
    ChunkClaim::LockCounted(mutex, &waits);
    mutex.unlock();
    std::uint64_t calls = 0;
    std::uint64_t total = 0;
    std::uint64_t maximum = 0;
    waits.Drain(calls, total, maximum);
    Check(!calls && !total && !maximum, "waits: a free take is not counted");

    std::atomic<bool> held{false};
    std::thread holder([&]()
    {
        mutex.lock();
        held.store(true);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        mutex.unlock();
    });
    while (!held.load())
        std::this_thread::yield();
    ChunkClaim::LockCounted(mutex, &waits);
    mutex.unlock();
    holder.join();
    waits.Drain(calls, total, maximum);
    Check(calls == 1, "waits: a held take is one wait (" + std::to_string(calls) + ")");
    Check(total >= 5000000 && maximum == total, "waits: the wait's time (" + std::to_string(total) + " ns)");
    waits.Drain(calls, total, maximum);
    Check(!calls && !total && !maximum, "waits: a drain empties the count");

    ChunkClaim::LockCounted(mutex, nullptr);
    bool taken = false;
    std::thread probe([&]()
    {
        taken = !mutex.try_lock();
        if (!taken)
            mutex.unlock();
    });
    probe.join();
    mutex.unlock();
    Check(taken, "waits: without a count the mutex is still taken");
}
}  // namespace

int main()
{
    Keys();
    Order();
    Counts();
    Sequence();
    Threads();
    Waits();
    std::cout << "chunk-claim: " << passed << " passed, " << failed << " failed\n";
    return failed ? 1 : 0;
}
