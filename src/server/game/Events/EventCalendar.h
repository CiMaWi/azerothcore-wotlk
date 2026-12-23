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

// The holiday rotation: which holidays run is a place in a fixed list of phases, not a real date. The place moves by at
// most one phase per server start, and nothing changes while the server runs. Elapsed time is the game time since the
// phase's stored start; a server whose stored times are moved over its downtime therefore counts running time only.
// Pure rules only, so a standalone harness can include this header.
namespace Acore::EventCalendar
{
    struct Phase
    {
        std::uint32_t Id;                   // stored in the characters DB: never reuse or renumber one
        char const* Name;
        std::uint32_t Minutes;
        std::array<std::uint8_t, 3> Events; // game_event entries that run in the phase, 0: none
        std::uint8_t Brew;                  // the brew club's event of the phase (34 October ... 45 September)
        std::uint8_t MinLevelCap;           // the phase is left out while the server's level cap is lower
    };

    // A quiet phase has the id of the event phase it leads to plus QuietIdOffset; building stages run in it. The
    // Orgrimmar part of Brewfest's (91) hides spawns that Brewfest and Pilgrim's Bounty show: never beside 24 or 26.
    constexpr std::uint32_t QuietIdOffset = 100;
    constexpr std::uint32_t QuietMinutes = 120;

    constexpr std::array<Phase, 27> Phases =
    {{
        { 101, "quiet, before the Lunar Festival",                   QuietMinutes, {},          36, 0  },
        { 1,   "Lunar Festival",                                     480,          {7},         37, 0  },
        { 102, "quiet, before Love is in the Air",                   QuietMinutes, {},          37, 0  },
        { 2,   "Love is in the Air",                                 480,          {8},         38, 0  },
        { 103, "quiet, before the Darkmoon Faire in Elwynn Forest",  QuietMinutes, {23},        38, 0  },
        { 3,   "Darkmoon Faire in Elwynn Forest",                    480,          {4},         39, 0  },
        { 104, "quiet, before Noblegarden",                          QuietMinutes, {},          39, 0  },
        { 4,   "Noblegarden",                                        240,          {9},         40, 0  },
        { 105, "quiet, before Children's Week",                      QuietMinutes, {},          40, 0  },
        { 5,   "Children's Week",                                    240,          {10},        41, 0  },
        { 106, "quiet, before the Midsummer Fire Festival",          QuietMinutes, {},          41, 0  },
        { 6,   "Midsummer Fire Festival",                            480,          {1, 72},     42, 0  },
        { 107, "quiet, before the Darkmoon Faire in Mulgore",        QuietMinutes, {71},        42, 0  },
        { 7,   "Darkmoon Faire in Mulgore",                          480,          {5},         43, 0  },
        { 108, "quiet, before the Harvest Festival",                 QuietMinutes, {},          43, 0  },
        { 8,   "Harvest Festival",                                   240,          {11},        44, 0  },
        { 109, "quiet, before Brewfest",                             QuietMinutes, {70, 91},    44, 0  },
        { 9,   "Brewfest",                                           480,          {24, 50},    45, 0  },
        { 110, "quiet, before Hallow's End",                         QuietMinutes, {},          45, 0  },
        { 10,  "Hallow's End",                                       480,          {12, 51},    34, 0  },
        { 111, "quiet, before the Darkmoon Faire in Terokkar Forest", QuietMinutes, {77},       34, 70 },
        { 11,  "Darkmoon Faire in Terokkar Forest",                  480,          {3},         34, 70 },
        { 112, "quiet, before Pilgrim's Bounty",                     QuietMinutes, {},          34, 0  },
        { 12,  "Pilgrim's Bounty",                                   240,          {26},        35, 0  },
        { 113, "quiet, before Winter Veil",                          QuietMinutes, {},          35, 0  },
        { 13,  "Winter Veil",                                        240,          {2},         36, 0  },
        { 14,  "Winter Veil with its gifts",                         240,          {2, 52, 6},  36, 0  }
    }};

    // The fishing contests are governed too, and in no phase yet: they stay off
    constexpr std::array<std::uint8_t, 6> OffEvents = {14, 15, 62, 90, 63, 64};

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

    constexpr bool IsQuiet(Phase const& phase)
    {
        return phase.Id > QuietIdOffset;
    }

    constexpr bool Runs(Phase const& phase, std::uint32_t eventId)
    {
        return eventId && (eventId == phase.Brew ||
            std::find(phase.Events.begin(), phase.Events.end(), eventId) != phase.Events.end());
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
    // quiet phase; a phase the level cap no longer allows gives way at once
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
