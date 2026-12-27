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

#ifndef EVENTCALENDAR_H
#define EVENTCALENDAR_H

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>

// The event calendar: the Darkmoon Faire goes round its three sites, and every other event it governs stays off. Which
// site is running is a place in a fixed list of phases, not a real date. The place moves by at most one phase per server
// start, and nothing changes while the server runs. Elapsed time is the game time since the phase's stored start; a
// server whose stored times are moved over its downtime therefore counts running time only.
// Pure rules only, so a standalone harness can include this header.
namespace Acore::EventCalendar
{
    struct Phase
    {
        std::uint32_t Id;           // stored in the characters DB: never reuse or renumber one
        char const* Name;
        std::uint32_t Minutes;
        std::uint8_t Event;         // the game_event entry that runs in the phase
        std::uint8_t MinLevelCap;   // the phase is left out while the server's level cap is lower
    };

    constexpr std::array<Phase, 3> Phases =
    {{
        { 3,  "Darkmoon Faire in Elwynn Forest",    480, 4, 0  },
        { 7,  "Darkmoon Faire in Mulgore",          480, 5, 0  },
        { 11, "Darkmoon Faire in Terokkar Forest",  480, 3, 70 }
    }};

    // Governed and in no phase: these never run, whatever their own dates say
    constexpr std::array<std::uint8_t, 45> OffEvents =
    {
        1, 2, 7, 8, 9, 10, 11, 12, 24, 26, 52,                  // holidays
        6, 50, 51, 72,                                          // small days
        23, 70, 71, 77, 91,                                     // building stages
        34, 35, 36, 37, 38, 39, 40, 41, 42, 43, 44, 45,         // brew of the month club
        14, 15, 62, 63, 64, 90,                                 // fishing contests
        18, 19, 20, 21, 53, 54,                                 // battleground weekends
        31                                                      // arena tournament
    };

    // A phase gives way at the first start at which it has had this share of its length: a session that ends just short
    // of it would otherwise cost a whole further one
    constexpr std::int64_t EndPercent = 75;

    struct State
    {
        std::uint32_t PhaseId{0};   // 0: nothing stored
        std::int64_t Start{0};      // game time at which the phase began

        bool operator==(State const&) const = default;
    };

    constexpr Phase const* Find(std::uint32_t id)
    {
        for (Phase const& phase : Phases)
            if (phase.Id == id)
                return &phase;

        return nullptr;
    }

    constexpr bool Runs(Phase const& phase, std::uint32_t eventId)
    {
        return eventId && eventId == phase.Event;
    }

    // Whether the calendar, not the event's own dates, says when the event runs
    constexpr bool IsGoverned(std::uint32_t eventId)
    {
        for (Phase const& phase : Phases)
            if (Runs(phase, eventId))
                return true;

        return std::find(OffEvents.begin(), OffEvents.end(), eventId) != OffEvents.end();
    }

    // The phase after this one that the level cap allows, around the end of the list
    constexpr Phase const& Next(Phase const& phase, std::uint32_t levelCap)
    {
        std::size_t index = 0;
        while (Phases[index].Id != phase.Id)
            ++index;

        do
            index = (index + 1) % Phases.size();
        while (Phases[index].MinLevelCap > levelCap);

        return Phases[index];
    }

    constexpr std::int64_t NeededSeconds(Phase const& phase)
    {
        return std::int64_t(phase.Minutes) * 60 * EndPercent / 100;
    }

    // The state a server start goes on with. Nothing stored, or a phase the list no longer has, begins the list's first
    // phase; a phase the level cap no longer allows gives way at once
    constexpr State Advance(State state, std::int64_t now, std::uint32_t levelCap)
    {
        Phase const* phase = Find(state.PhaseId);
        if (!phase)
            return { Phases[0].Id, now };

        if (phase->MinLevelCap > levelCap || now - state.Start >= NeededSeconds(*phase))
            return { Next(*phase, levelCap).Id, now };

        // the clock was set back: the phase would otherwise last until its start is reached again
        if (state.Start > now)
            state.Start = now;

        return state;
    }
}

#endif
