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

#ifndef _EVENT_TILE_SETS_H
#define _EVENT_TILE_SETS_H

#include <algorithm>
#include <charconv>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

// A dataset holds a tile's version with some game events' objects as obstacles in mmaps/events/<set>/, where <set> is
// their ids, ascending, joined by '+' ("5", "5+17"). Which of these folders a start reads is decided here.
namespace Acore::EventTiles
{
    // The event ids a folder's name holds; empty for a name that is no set
    inline std::vector<std::uint32_t> ParseSet(std::string const& name)
    {
        std::vector<std::uint32_t> ids;
        char const* at = name.data();
        char const* const end = at + name.size();
        while (at != end)
        {
            std::uint32_t id = 0;
            auto const [next, error] = std::from_chars(at, end, id);
            if (error != std::errc() || *at == '0' || (!ids.empty() && id <= ids.back()))
                return {};

            ids.push_back(id);
            if (next == end)
                return ids;

            if (*next != '+')
                return {};

            at = next + 1;
        }

        return {};
    }

    // The folders whose events all run, largest set first: a tile is read from the first of them that holds it. The
    // dataset has the version of both sets for a tile two of them share, so the order among equal sizes decides
    // nothing; it is by ids to be the same every start.
    inline std::vector<std::string> RunningSets(std::vector<std::string> const& folders,
        std::vector<std::uint32_t> const& running)
    {
        std::vector<std::pair<std::vector<std::uint32_t>, std::string>> kept;
        for (std::string const& folder : folders)
        {
            std::vector<std::uint32_t> ids = ParseSet(folder);
            bool const runs = std::all_of(ids.begin(), ids.end(), [&running](std::uint32_t id)
                { return std::find(running.begin(), running.end(), id) != running.end(); });
            if (!ids.empty() && runs)
                kept.emplace_back(std::move(ids), folder);
        }

        std::sort(kept.begin(), kept.end(), [](auto const& a, auto const& b)
            { return a.first.size() != b.first.size() ? a.first.size() > b.first.size() : a.first < b.first; });

        std::vector<std::string> sets;
        for (auto& [ids, folder] : kept)
            sets.push_back(std::move(folder));

        return sets;
    }
}

#endif
