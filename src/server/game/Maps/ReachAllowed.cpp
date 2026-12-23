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

#include "ReachAllowed.h"

#include <cctype>

namespace ReachCheck
{
namespace
{
constexpr char const* Any = "*";
constexpr char const* TestedFirst = "the player found is tested against the reach before any use (MC21)";
constexpr char const* MapWide =
    "MC12b U5: the walk reads a copy of the list; a far player gives a word its own task "
    "writes (zone, area, flags) and gets a packet (packet_far, MC34)";
constexpr char const* IdStore = "an id is not a pointer: a read inside a task finds the far object absent (LookupCut)";
constexpr char const* BotIdStore =
    "a bot's value keeps a guid, resolved inside the bot's task, where the far object "
    "is absent (LookupCut); the census resolves it after the task";

// The allowed places, one line each; MC28's list (scratchpad/map-chunks/mc28/mc28-list.md) holds the reasons at length.
// A global player lookup (MC.35) is allowed per caller (MC29): a new caller prints as unlisted until it is judged
constexpr Allowed AllowedPlaces[] = {
    {"uncut_lookup:find_player", "ReachRule::GroupLeaderAnyReach",
     "who the leader is (this bot, a bot, a real player); its state is read through ReachRule::InReach", "MC24"},
    {"uncut_lookup:find_player", "ai::blessing::scanBlessingAuras",
     "IsHumanPaladin: the aura caster's class and whether it is a bot, both fixed at login", "MC29"},
    {"uncut_lookup:find_player", "Unit::Kill", TestedFirst, "MC21"},
    {"uncut_lookup:find_connected_player", "Unit::Kill", TestedFirst, "MC21"},
    {"uncut_lookup:find_connected_player", "Group::SendUpdateToPlayer",
     "the group list: each member's name and online flag (its session, set on the world thread) as a packet", "MC34"},
    {"uncut_lookup:find_connected_player", "AchievementMgr::SendAchievementEarned",
     "the earned packet to the guild's members: a packet only (packet_far)", "MC34b"},
    {"uncut_lookup:find_connected_player", "Player::SendLoot",
     "the tapper's identity only: whether it is online and whether it is the looter", "MC29"},
    {"uncut_lookup:find_connected_player", "`anonymous namespace'::SocialOf",
     "the dungeon board's roster: a member beyond the reach gives its class only (DungeonAsk::SeatSeenBy)", "MC29"},
    {"uncut_lookup:transport", Any, "MC.35: a transport is never cut, its passengers ride it at any distance", "MC16"},
    {"outside:search_outside", "Awareness::`anonymous namespace'::Build",
     "a bot's picture (100 yd) once 1 cell beyond the widened area in an hour (MCL6 long run): the bot stood about 7 "
     "cells out of its task's chunk; the move that put it there is not found yet",
     "MCL6 follow-up"},
    {"outside:search_outside", "Map::SummonCreature|WorldObject::SummonCreature",
     "a summon's creation search once 1 cell beyond the widened area in an hour (MCL6 long run, one scripted summon); "
     "its cell write stayed inside the area; the search is centred on a unit beyond its chunk's 1-cell margin (one "
     "acting in another subject's task, or moved there), as in the rows around it. A summon whose own cell lies "
     "outside the area searches in the serial step, so a hit many cells out is a fault",
     "MCL6 follow-up"},
    {"outside:search_outside", "WorldObject::UpdateObjectVisibility|`anonymous namespace'::ShowOnCreate<Creature>",
     "the same summon's first visibility search (MCL6 long run): 1 cell beyond the widened area, a cell of the idle "
     "chunk between two running ones; same cause as the rows around it",
     "MCL6 follow-up"},
    {"outside:search_outside",
     "Spell::SearchTargets<Acore::WorldObjectLastSearcher<Acore::WorldObjectSpellNearbyTargetCheck> >|"
     "Spell::SearchNearbyTarget",
     "a cast's nearest-target search 3 times 1 cell beyond the widened area in the final hour (MCL6, a scripted "
     "dummy that casts when hit, so in the hitter's task): centred on a unit other than the task's subject",
     "MCL6 follow-up"},
    {"uncut_lookup:map_wide", "CreatureTextMgr::", MapWide, "MC12b"},
    {"uncut_lookup:map_wide", "SmartScript::ProcessAction", MapWide, "MC12b"},
    {"uncut_lookup:map_wide", "ScriptedAI::DoPlayMusic", MapWide, "MC12b"},
    {"uncut_lookup:map_wide", "Map::SendZoneMessage", MapWide, "MC12b"},
    {"uncut_lookup:map_wide", "Map::PlayDirectSoundToMap", MapWide, "MC12b"},
    {"uncut_lookup:map_wide", "Map::SendToPlayers", MapWide, "MC12b"},
    {"uncut_lookup:map_wide", "Map::GetPlayersCountExceptGMs", MapWide, "MC12b"},
    {"uncut_lookup:map_wide", "ScriptedAI::DoRewardPlayersInArea",
     "the area credit: a far player's area is read, its credit written in the serial step (WritePlayerSerial)", "MC20"},
    {"uncut_lookup:map_wide", "npc_minigob_manabonk::UpdateAI",
     "picks a player of its city: one out of the task is skipped (PlayerOutOfTask), the pick by GetPlayer", "MC29"},
    {"uncut_lookup:map_wide", "ScriptedAI::SelectTargetFromPlayerList",
     "the distance is tested first: only players within maxdist are taken", "MC29"},
    {"unexplained_link:link_aura_caster", Any, IdStore, "MC18"},
    {"unexplained_link:link_selection", Any, IdStore, "MC27b"},
    {"unexplained_link:link_summoner", Any, IdStore, "MC27b"},
    {"unexplained_link:link_gameobj", Any, IdStore, "MC29"},
    {"unexplained_link:link_formation", Any,
     "a formation holds its members by pointer; its walks skip a far one in a task (ReachableMembers)", "MC18"},
    {"unexplained_link:link_group_member", Any,
     "MC.35: a group spans any distance; far members are read from the world thread's list", "MC35"},
    {"unexplained_link:botlink_current_target", Any, BotIdStore, "MC27b"},
    {"unexplained_link:botlink_loot_target", Any, BotIdStore, "MC27b"},
    {"unexplained_link:botlink_rpg_npc", Any, BotIdStore, "MC27b"},
};

bool StartsWith(std::string_view text, std::string_view prefix) { return text.substr(0, prefix.size()) == prefix; }

bool EndsWith(std::string_view text, std::string_view suffix)
{
    return text.size() >= suffix.size() && text.substr(text.size() - suffix.size()) == suffix;
}

// kind:site, the part before the second colon (kinds, sites and families hold none)
std::string_view PlaceOf(std::string_view key)
{
    std::size_t const first = key.find(':');
    if (first == std::string_view::npos)
        return key;

    std::size_t const second = key.find(':', first + 1);
    return second == std::string_view::npos ? key : key.substr(0, second);
}
}  // namespace

Table Places() { return Table(AllowedPlaces); }

std::string FunctionOf(std::string_view frame)
{
    // " (file:line)" at the end, as the resolver writes it
    std::size_t const open = frame.rfind(" (");
    if (open != std::string_view::npos && EndsWith(frame, ")"))
    {
        std::string_view const location = frame.substr(open + 2, frame.size() - open - 3);
        std::size_t const colon = location.rfind(':');
        bool lineNumber = colon != std::string_view::npos && colon + 1 < location.size();
        for (std::size_t i = colon + 1; lineNumber && i < location.size(); ++i)
            lineNumber = std::isdigit(static_cast<unsigned char>(location[i])) != 0;
        if (lineNumber)
            frame = frame.substr(0, open);
    }

    // MSVC names a lambda by a hash (<lambda_1f3a...>) that changes with the build
    std::string function;
    function.reserve(frame.size());
    constexpr std::string_view Lambda = "<lambda_";
    for (std::size_t i = 0; i < frame.size();)
    {
        if (StartsWith(frame.substr(i), Lambda))
        {
            std::size_t end = i + Lambda.size();
            while (end < frame.size() && std::isxdigit(static_cast<unsigned char>(frame[end])))
                ++end;
            if (end < frame.size() && frame[end] == '>')
            {
                function += "<lambda>";
                i = end + 1;
                continue;
            }
        }
        function += frame[i++];
    }
    return function;
}

bool IsWrapper(std::string_view function)
{
    static constexpr std::string_view Prefixes[] = {
        "ReachCounter::",       "ReachCheck::",       "ObjectAccessor::Get",
        "ObjectAccessor::Find", "Map::ForEachPlayer", "Map::DoForAllPlayers"};
    static constexpr std::string_view Leaves[] = {
        "Map::GetCreature",         "Map::GetGameObject",       "Map::GetPet",
        "Map::GetCorpse",           "Map::GetDynamicObject",    "Map::GetTransport",
        "WorldSession::SendPacket", "Player::SendDirectMessage"};
    for (std::string_view prefix : Prefixes)
        if (StartsWith(function, prefix))
            return true;
    for (std::string_view leaf : Leaves)
        if (function == leaf)
            return true;
    return false;
}

bool IsGridFrame(std::string_view function)
{
    // Cell::Visit and its callers Cell::VisitObjects and the like hold the area check; a cell write's check is
    // Map.cpp's CheckCell, inlined or not
    return StartsWith(function, "Cell::") || EndsWith(function, "::CheckCell");
}

std::string Key(std::string_view kind, std::string_view site, std::vector<std::string> const& functions)
{
    std::string key;
    key.append(kind).append(":").append(site).append(":");
    bool const outside = kind == KindOutside;
    std::size_t taken = 0;
    for (std::string const& function : functions)
    {
        if (function.empty() || IsWrapper(function) || (outside && IsGridFrame(function)))
            continue;

        if (taken)
            key += '|';
        key += function;
        if (++taken == 2)
            break;
    }

    if (!taken)
        key += '-';
    return key;
}

int Match(Table table, std::string_view key)
{
    std::string_view const place = PlaceOf(key);
    std::string_view const function = place.size() < key.size() ? key.substr(place.size() + 1) : std::string_view();
    for (std::size_t i = 0; i < table.size(); ++i)
    {
        Allowed const& entry = table[i];
        if (place == entry.place && (std::string_view(entry.function) == Any || StartsWith(function, entry.function)))
            return static_cast<int>(i);
    }
    return -1;
}

bool AllowsAll(Table table, std::string_view place)
{
    for (Allowed const& entry : table)
        if (place == entry.place && std::string_view(entry.function) == Any)
            return true;
    return false;
}

Classified Classify(Table table, std::vector<std::pair<std::string, std::uint64_t>> const& keys)
{
    Classified result;
    result.match.reserve(keys.size());
    result.used.assign(table.size(), 0);
    for (auto const& [key, count] : keys)
    {
        int const entry = Match(table, key);
        result.match.push_back(entry);
        if (entry >= 0)
            result.used[entry] += count;
    }
    return result;
}
}  // namespace ReachCheck
