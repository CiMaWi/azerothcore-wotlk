/*
 * Copyright (C) 2016+     AzerothCore <www.azerothcore.org>, released under GNU GPL v2 license, you may redistribute it
 * and/or modify it under version 2 of the License, or (at your option), any later version.
 */

// Offline selftest of the clock that ends a combat reference between a unit controlled by a player and a creature
// (src/server/game/Combat/CombatReferenceClock.h; combat foundation CF.71-CF.73). The named cases prove the rule's
// invariants R1-R6; the search drives random orders of acts, hold changes and updates against an oracle written from
// the rule, not from the header. Run by the hub's tools/selftests.js (tests/selftests.json); an optional argument
// gives the search's seed.

#include "CombatReferenceClock.h"

#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <random>
#include <string>

namespace
{
using Acore::CombatClock::Covers;
using Acore::CombatClock::EndReason;
using Acore::CombatClock::HoldInputs;
using Acore::CombatClock::Judgement;
using Acore::CombatClock::ReferenceClock;
using Acore::CombatClock::Verdict;
using Acore::CombatClock::Victim;

int passed = 0;
int failed = 0;

void Check(bool ok, std::string const& what)
{
    if (ok)
        ++passed;
    else
    {
        ++failed;
        std::cout << "FAIL " << what << "\n";
    }
}

char const* Name(EndReason reason)
{
    switch (reason)
    {
        case EndReason::None:
            return "none";
        case EndReason::Far:
            return "far";
        case EndReason::NoThreatList:
            return "no_threat_list";
        case EndReason::NoVictim:
            return "no_victim";
        case EndReason::OtherSide:
            return "other_side";
        case EndReason::Unreachable:
            return "unreachable";
        case EndReason::Unavailable:
            return "unavailable";
    }
    return "?";
}

// A reference as the owner's combat manager drives it: a pass reads the hold only when a read is due
struct Reference
{
    ReferenceClock Clock;
    bool Covered;
    bool Ended = false;
    uint32_t EndedAt = 0;
    EndReason Reason = EndReason::None;
    bool LastPassRead = false;

    Reference(uint32_t now, bool covered) : Clock(now), Covered(covered) { }

    void Pass(uint32_t now, HoldInputs const& hold)
    {
        LastPassRead = false;
        if (Ended || !Covered || !Clock.IsReadDue(now))
            return;

        LastPassRead = true;
        Judgement const judgement = Clock.Read(now, hold);
        if (judgement.Outcome != Verdict::End)
            return;

        Ended = true;
        EndedAt = now;
        Reason = judgement.Reason;
    }
};

HoldInputs Held()
{
    HoldInputs hold;
    hold.InRange = true;
    hold.HasThreatList = true;
    hold.CreatureVictim = Victim::OwnSide;
    hold.EntryAvailable = true;
    return hold;
}

// The oracle, from the rule's text: held while in range, with a threat list, the victim on the unit's side or none
// because the creature is polymorphed, its reach mark not on the unit (CF.101), and the unit's entry available or the
// creature evading
bool OracleHeld(HoldInputs const& h)
{
    bool const victim = h.CreatureVictim == Victim::OwnSide || (h.CreatureVictim == Victim::None && h.Polymorphed);
    return h.InRange && h.HasThreatList && victim && !h.MarkOnUnit && (h.EntryAvailable || h.Evading);
}

EndReason OracleReason(HoldInputs const& h)
{
    if (!h.InRange)
        return EndReason::Far;

    if (!h.HasThreatList)
        return EndReason::NoThreatList;

    if (h.CreatureVictim == Victim::Other)
        return EndReason::OtherSide;

    if (h.CreatureVictim == Victim::None && !h.Polymorphed)
        return EndReason::NoVictim;

    if (h.MarkOnUnit)
        return EndReason::Unreachable;

    if (!h.EntryAvailable && !h.Evading)
        return EndReason::Unavailable;

    return EndReason::None;
}

uint32_t const Start = 1000000;
uint32_t const Minute = 60000;

// Passes every step ms from after `from` up to `to`, with the hold the function gives for the time since Start
template <typename HoldAt>
void Passes(Reference& ref, uint32_t from, uint32_t to, uint32_t step, HoldAt holdAt)
{
    for (uint32_t t = from + step; t <= to && !ref.Ended; t += step)
        ref.Pass(t, holdAt(t - Start));
}

// R1: a held reference is never ended
void HeldIdle()
{
    Reference ref(Start, Covers(true, false, false));
    Passes(ref, Start, Start + 30 * Minute, 100, [](uint32_t) { return Held(); });
    Check(!ref.Ended, "held-idle: held 30 min, not ended");

    HoldInputs polymorphed = Held();
    polymorphed.CreatureVictim = Victim::None;
    polymorphed.Polymorphed = true;
    Reference poly(Start, Covers(true, false, false));
    Passes(poly, Start, Start + 30 * Minute, 100, [&](uint32_t) { return polymorphed; });
    Check(!poly.Ended, "polymorphed: no victim while polymorphed, 30 min, not ended");
}

// R2: none ended within PVE_COMBAT_TIMEOUT of its last act
void ActWithinClock()
{
    HoldInputs passive = Held();
    passive.CreatureVictim = Victim::None;
    Reference ref(Start, Covers(true, false, false));
    uint32_t act = Start;
    for (int i = 0; i < 10; ++i)
    {
        Passes(ref, act, act + 4900, 100, [&](uint32_t) { return passive; });
        ref.Pass(act + 4999, passive);
        Check(!ref.Ended, "act-within-clock: not ended 4.999 s after act " + std::to_string(i));
        act += 4999;
        ref.Clock.Act(act);
    }

    ref.Pass(act + 5000, passive);
    Check(ref.Ended && ref.EndedAt == act + 5000, "act-within-clock: ended 5.000 s after the last act");
}

// R3: a reference not held ends at the first pass PVE_COMBAT_TIMEOUT after its stamp, with its first failing term
void EndsAtClock(std::string const& name, HoldInputs const& hold, EndReason reason)
{
    Reference ref(Start, Covers(true, false, false));
    Passes(ref, Start, Start + 4900, 100, [&](uint32_t) { return hold; });
    Check(!ref.Ended, name + ": not ended at 4.9 s");
    ref.Pass(Start + 5000, hold);
    Check(ref.Ended && ref.EndedAt == Start + 5000, name + ": ended at 5.000 s");
    Check(ref.Reason == reason, name + ": reason " + Name(ref.Reason) + ", want " + Name(reason));
}

void NotHeld()
{
    HoldInputs passive = Held();
    passive.CreatureVictim = Victim::None;
    EndsAtClock("passive", passive, EndReason::NoVictim);

    HoldInputs otherSide = Held();
    otherSide.CreatureVictim = Victim::Other;
    EndsAtClock("other-side", otherSide, EndReason::OtherSide);

    HoldInputs unavailable = Held();
    unavailable.EntryAvailable = false;
    EndsAtClock("unavailable", unavailable, EndReason::Unavailable);

    HoldInputs noThreatList = Held();
    noThreatList.HasThreatList = false;
    EndsAtClock("no-threat-list", noThreatList, EndReason::NoThreatList);

    HoldInputs outOfRange = Held();
    outOfRange.InRange = false;
    EndsAtClock("far", outOfRange, EndReason::Far);

    // The terms are tested in their order: far before all, the victim before the entry
    HoldInputs all;
    EndsAtClock("order: nothing met", all, EndReason::Far);
    HoldInputs victimAndEntry = Held();
    victimAndEntry.CreatureVictim = Victim::Other;
    victimAndEntry.EntryAvailable = false;
    EndsAtClock("order: victim before entry", victimAndEntry, EndReason::OtherSide);
}

// R4: lapses of the hold shorter than the bound end nothing when the hold was met before them
void HoldFlicker()
{
    // Held for 1 s after each stamp, then not held from 1 s to 4.8 s after it, over 10 min of passes every 100 ms
    Reference ref(Start, Covers(true, false, false));
    HoldInputs passive = Held();
    passive.CreatureVictim = Victim::None;
    Passes(ref, Start, Start + 10 * Minute, 100, [&](uint32_t since)
    {
        uint32_t const phase = since % 5000;
        return phase >= 1000 && phase <= 4800 ? passive : Held();
    });
    Check(!ref.Ended, "hold-flicker: not held from 1 s to 4.8 s after each stamp, not ended");

    // Held until 4.9 s after the act, not held only at the pass at 5.0 s
    Reference once(Start, Covers(true, false, false));
    Passes(once, Start, Start + Minute, 100, [&](uint32_t since) { return since == 5000 ? passive : Held(); });
    Check(!once.Ended, "hold-flicker: held until 4.9 s, not held at 5.0 s, not ended");
}

// R5 (narrowed by CF.101): while the creature evades with its victim on the unit's side and its reach mark on another
// unit of that side, held with the unit's entry offline
void Reach()
{
    HoldInputs reach = Held();
    reach.EntryAvailable = false;
    reach.Evading = true;
    reach.MarkOnUnit = false;
    Reference ref(Start, Covers(true, false, false));
    Passes(ref, Start, Start + 30 * Minute, 100, [&](uint32_t) { return reach; });
    Check(!ref.Ended, "reach: evading, entry offline, mark on another unit of the unit's side, not ended");

    HoldInputs reachOther = reach;
    reachOther.CreatureVictim = Victim::Other;
    EndsAtClock("reach, victim on another side", reachOther, EndReason::OtherSide);

    HoldInputs reachUnit = reach;
    reachUnit.MarkOnUnit = true;
    EndsAtClock("reach, mark on the unit", reachUnit, EndReason::Unreachable);
}

// R8 (CF.101): a creature whose reach mark names the unit holds it only by acts: ended 5.000 s after the last act,
// kept by acts every 4 s (R2), the mark tested after the victim terms
void Unreachable()
{
    HoldInputs marked = Held();
    marked.MarkOnUnit = true;
    EndsAtClock("unreachable", marked, EndReason::Unreachable);

    HoldInputs markedEvading = marked;
    markedEvading.Evading = true;
    EndsAtClock("unreachable, evading", markedEvading, EndReason::Unreachable);

    Reference ref(Start, Covers(true, false, false));
    uint32_t act = Start;
    for (int i = 0; i < 10; ++i)
    {
        Passes(ref, act, act + 4000, 100, [&](uint32_t) { return marked; });
        act += 4000;
        ref.Clock.Act(act);
    }
    Check(!ref.Ended, "unreachable: acts every 4 s keep it");
    Passes(ref, act, act + 4900, 100, [&](uint32_t) { return marked; });
    Check(!ref.Ended, "unreachable: not ended 4.9 s after the last act");
    ref.Pass(act + 5000, marked);
    Check(ref.Ended && ref.EndedAt == act + 5000 && ref.Reason == EndReason::Unreachable,
          "unreachable: ended 5.000 s after the last act");

    HoldInputs markedOther = marked;
    markedOther.CreatureVictim = Victim::Other;
    EndsAtClock("order: victim before mark", markedOther, EndReason::OtherSide);

    HoldInputs markedUnavailable = marked;
    markedUnavailable.EntryAvailable = false;
    EndsAtClock("order: mark before entry", markedUnavailable, EndReason::Unreachable);
}

// R6: nothing ended on a dungeon or raid map, between two creatures or between two units controlled by players
void Uncovered()
{
    HoldInputs passive = Held();
    passive.CreatureVictim = Victim::None;
    struct Case
    {
        char const* Name;
        bool OwnerPlayer;
        bool OtherPlayer;
        bool Dungeon;
    };

    Case const cases[] = {{"dungeon", true, false, true},
                          {"creature-pair", false, false, false},
                          {"player-pair", true, true, false}};
    for (Case const& c : cases)
    {
        Reference ref(Start, Covers(c.OwnerPlayer, c.OtherPlayer, c.Dungeon));
        Passes(ref, Start, Start + 10 * Minute, 100, [&](uint32_t) { return passive; });
        Check(!ref.Ended, std::string(c.Name) + ": not held 10 min, not ended");
    }

    Check(Covers(true, false, false), "open world, unit and creature: covered");
}

// Every order of acts, hold changes and passes with updates up to 500 ms apart over 10 min of game time
void Search(uint32_t seed)
{
    std::mt19937 rng(seed);
    auto uniform = [&](uint64_t lo, uint64_t hi) { return std::uniform_int_distribution<uint64_t>(lo, hi)(rng); };
    auto chance = [&](double p) { return std::uniform_real_distribution<double>(0.0, 1.0)(rng) < p; };
    double const flipChances[] = {0.002, 0.01, 0.05, 0.2};
    double const actChances[] = {0.0, 0.001, 0.01, 0.05};

    int const runs = 300;
    for (int run = 0; run < runs; ++run)
    {
        // Some runs start just before game time wraps
        uint64_t t = run % 4 == 0 ? 0xFFFFFFFFull - uniform(0, 120000) : uniform(0, 1000000000);
        uint64_t const end = t + 10 * Minute;
        uint64_t const maxTick = uniform(20, 500);
        uint64_t const grid = run % 3 == 1 ? 50 : 1; // updates on a grid meet the clock's bounds exactly
        double const flipChance = flipChances[uniform(0, 3)];
        double const actChance = actChances[uniform(0, 3)];
        HoldInputs hold = chance(0.5) ? Held() : HoldInputs();

        Reference ref(uint32_t(t), true);
        bool alive = true;
        // The oracle: the later of the last act and the last read that found the hold met, the last read, the first
        // pass of the run of held passes and of the lapse (the run of passes not held) the reference is in
        uint64_t stamp = t;
        uint64_t lastRead = t;
        bool heldRun = false;
        uint64_t heldRunStart = 0;
        bool inLapse = false;
        uint64_t lapseStart = 0;
        uint64_t heldBeforeLapse = 0;
        std::string violation;

        while (t < end && violation.empty())
        {
            uint64_t const prev = t;
            uint64_t tick = uniform(1, maxTick);
            if (grid > 1)
                tick = (tick / grid + 1) * grid > maxTick ? maxTick : (tick / grid + 1) * grid;

            t += tick;

            if (chance(actChance))
            {
                uint64_t const at = uniform(prev + 1, t);
                if (alive)
                {
                    ref.Clock.Act(uint32_t(at));
                    stamp = at;
                }
                else
                {
                    ref = Reference(uint32_t(at), true);
                    alive = true;
                    stamp = at;
                    lastRead = at;
                    heldRun = false;
                    inLapse = false;
                }
            }

            if (chance(flipChance))
            {
                switch (uniform(0, 8))
                {
                    case 0:
                        hold.InRange = !hold.InRange;
                        break;
                    case 1:
                        hold.HasThreatList = !hold.HasThreatList;
                        break;
                    case 2:
                        hold.CreatureVictim = Victim(uniform(0, 2));
                        break;
                    case 3:
                        hold.Polymorphed = !hold.Polymorphed;
                        break;
                    case 4:
                        hold.EntryAvailable = !hold.EntryAvailable;
                        break;
                    case 5:
                        hold.Evading = !hold.Evading;
                        break;
                    case 6:
                        hold.MarkOnUnit = !hold.MarkOnUnit;
                        break;
                    default:
                        hold = Held();
                        hold.Evading = chance(0.2);
                        if (chance(0.2))
                        {
                            hold.CreatureVictim = Victim::None;
                            hold.Polymorphed = true;
                        }
                        break;
                }
            }

            if (!alive)
                continue;

            bool const held = OracleHeld(hold);
            bool const expectRead = t - stamp >= 5000 || (t - stamp >= 1000 && t - lastRead >= 1000);
            ref.Pass(uint32_t(t), hold);
            auto at = [&]() { return " at " + std::to_string(t - (end - 10 * Minute)) + " ms"; };
            if (ref.LastPassRead != expectRead)
                violation = std::string(expectRead ? "no read" : "a read not due") + at();

            if (ref.LastPassRead)
            {
                lastRead = t;
                if (held)
                    stamp = t;
            }

            if (held)
            {
                if (!heldRun)
                    heldRunStart = t;

                heldRun = true;
                inLapse = false;
            }
            else if (!inLapse)
            {
                inLapse = true;
                lapseStart = t;
                heldBeforeLapse = heldRun ? t - heldRunStart : 0;
                heldRun = false;
            }

            if (!ref.Ended)
            {
                if (!held && t - stamp >= 5000)
                    violation = "not held, outlived its clock by " + std::to_string(t - stamp - 5000) + " ms" + at();

                continue;
            }

            alive = false;
            if (held)
                violation = "a held reference ended" + at();
            else if (t - stamp < 5000)
                violation = "ended " + std::to_string(t - stamp) + " ms after its stamp" + at();
            else if (ref.Reason != OracleReason(hold))
                violation = std::string("reason ") + Name(ref.Reason) + ", want " + Name(OracleReason(hold)) + at();
            else if (heldBeforeLapse >= 1000 + maxTick && t - lapseStart < 4000 - maxTick)
                violation = "ended " + std::to_string(t - lapseStart) + " ms into a lapse after " +
                            std::to_string(heldBeforeLapse) + " ms held" + at();
        }

        Check(violation.empty(), "search seed " + std::to_string(seed) + " run " + std::to_string(run) + " (tick " +
                                     std::to_string(maxTick) + " ms): " + violation);
    }
}
}

int main(int argc, char* argv[])
{
    uint32_t const seed = argc > 1 ? uint32_t(std::strtoul(argv[1], nullptr, 10)) : std::random_device()();
    std::cout << "combat-reference: search seed " << seed << "\n";
    HeldIdle();
    ActWithinClock();
    NotHeld();
    HoldFlicker();
    Reach();
    Unreachable();
    Uncovered();
    Search(seed);
    std::cout << "combat-reference: " << passed << " passed, " << failed << " failed\n";
    return failed ? 1 : 0;
}
