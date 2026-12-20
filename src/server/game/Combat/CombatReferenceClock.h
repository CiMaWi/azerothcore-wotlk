/*
 * This file is part of the AzerothCore Project. See AUTHORS file for Copyright information
 *
 * This program is free software; you can redistribute it and/or modify it
 * under the terms of the GNU General Public License as published by the
 * Free Software Foundation; either version 2 of the License, or (at your
 * option) any later version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT
 * ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
 * FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for
 * more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with this program. If not, see <http://www.gnu.org/licenses/>.
 */

#ifndef ACORE_COMBATREFERENCECLOCK_H
#define ACORE_COMBATREFERENCECLOCK_H

#include <cstdint>

// The clock that ends a combat reference between a unit controlled by a player and a creature once the fight is over.
// It holds no engine types, so tests/combat-reference-selftest.cpp proves it offline; CombatManager gathers the inputs.
//
// The clock runs from the later of the last act on the pair (any SetInCombatWith) and the last read that found the
// reference held. A read is made once the clock has run READ_INTERVAL, at most once per READ_INTERVAL, and always
// once it has run PVE_COMBAT_TIMEOUT. A read that finds the reference held restarts the clock; one made at
// PVE_COMBAT_TIMEOUT that does not ends the reference. Two reads are at most READ_INTERVAL and one update apart, so a
// lapse of the hold shorter than PVE_COMBAT_TIMEOUT - READ_INTERVAL less one update ends nothing once the hold was
// met for READ_INTERVAL and one update before it.
namespace Acore::CombatClock
{
    constexpr uint32_t PVE_COMBAT_TIMEOUT = 5000;
    constexpr uint32_t READ_INTERVAL = 1000;

    // Whom the creature attacks: nobody, the unit's own side (the unit, a unit of its player or of a member of that
    // player's group or raid) or anyone else
    enum class Victim : uint8_t
    {
        None,
        OwnSide,
        Other
    };

    // The first term of the hold that failed, in the order they are tested
    enum class EndReason : uint8_t
    {
        None,
        Far,          // the two are not within the map's visibility range
        NoThreatList, // the creature has no threat list
        NoVictim,     // the creature attacks nobody and is not polymorphed
        OtherSide,    // the creature attacks someone not on the unit's side
        Unreachable,  // the creature's reach mark names the unit: it cannot get to it (CF.101)
        Unavailable   // the unit's entry on the creature's threat list is offline and the creature is not evading
    };

    enum class Verdict : uint8_t
    {
        Keep,  // no read due, or not held before the clock has run out
        Stamp, // held: the clock starts again
        End    // not held when the clock has run out
    };

    struct HoldInputs
    {
        bool InRange = false;
        bool HasThreatList = false;
        Victim CreatureVictim = Victim::None;
        bool Polymorphed = false;
        bool EntryAvailable = false; // the unit's entry on the creature's threat list, online or suppressed
        bool Evading = false;        // the creature's evade timer runs
        bool MarkOnUnit = false;     // the creature's reach mark (Creature::GetCannotReachTarget) names the unit
    };

    struct Judgement
    {
        Verdict Outcome = Verdict::Keep;
        EndReason Reason = EndReason::None;
    };

    // Whether the clock covers a reference seen from its owner's manager: an owner controlled by a player, an other
    // that is not (two such units keep the PvP timer), on a map that is not a dungeon or raid
    inline bool Covers(bool ownerControlledByPlayer, bool otherControlledByPlayer, bool dungeonOrRaid)
    {
        return ownerControlledByPlayer && !otherControlledByPlayer && !dungeonOrRaid;
    }

    inline bool RunOut(uint32_t sinceStamp)
    {
        return sinceStamp >= PVE_COMBAT_TIMEOUT;
    }

    inline bool ReadDue(uint32_t sinceStamp, uint32_t sinceRead)
    {
        if (RunOut(sinceStamp))
            return true;

        return sinceStamp >= READ_INTERVAL && sinceRead >= READ_INTERVAL;
    }

    inline EndReason FirstFailingTerm(HoldInputs const& hold)
    {
        if (!hold.InRange)
            return EndReason::Far;

        if (!hold.HasThreatList)
            return EndReason::NoThreatList;

        if (hold.CreatureVictim == Victim::None && !hold.Polymorphed)
            return EndReason::NoVictim;

        if (hold.CreatureVictim == Victim::Other)
            return EndReason::OtherSide;

        // A creature that cannot get to the unit holds it only by acts; one that cannot reach another unit of the
        // unit's side holds it as before, its evade timer included
        if (hold.MarkOnUnit)
            return EndReason::Unreachable;

        if (!hold.EntryAvailable && !hold.Evading)
            return EndReason::Unavailable;

        return EndReason::None;
    }

    // The verdict of a read; sinceStamp is the time the clock has run
    inline Judgement Judge(uint32_t sinceStamp, HoldInputs const& hold)
    {
        Judgement judgement;
        judgement.Reason = FirstFailingTerm(hold);
        if (judgement.Reason == EndReason::None)
            judgement.Outcome = Verdict::Stamp;
        else if (RunOut(sinceStamp))
            judgement.Outcome = Verdict::End;

        return judgement;
    }

    // A reference's clock in game time (milliseconds); the differences are taken unsigned, so the time may wrap
    class ReferenceClock
    {
    public:
        explicit ReferenceClock(uint32_t now) : _stamp(now), _read(now) { }

        void Act(uint32_t now) { _stamp = now; }

        [[nodiscard]] bool IsReadDue(uint32_t now) const { return ReadDue(now - _stamp, now - _read); }

        // A read made at now with the hold's inputs gathered then; call only when IsReadDue(now)
        Judgement Read(uint32_t now, HoldInputs const& hold)
        {
            Judgement const judgement = Judge(now - _stamp, hold);
            _read = now;
            if (judgement.Outcome == Verdict::Stamp)
                _stamp = now;

            return judgement;
        }

    private:
        uint32_t _stamp; // the later of the last act and the last read that found the reference held
        uint32_t _read;  // the last read
    };
}

#endif
