/*
 * Copyright (C) 2016+     AzerothCore <www.azerothcore.org>, released under GNU GPL v2 license, you may redistribute it
 * and/or modify it under version 2 of the License, or (at your option), any later version.
 */

// Offline selftest of the checker's keys and table (src/server/game/Maps/ReachAllowed.h; map-chunks MC28): a resolved
// frame loses its file and line and its lambda hash, a key names the first two functions above the lookups (and, for
// an outside search, above the grid machinery), the matcher takes a place and a function prefix or "*", a table entry
// no hit used shows as unused, and every entry of the real table is well formed. The three seeds' keys print ALLOWED
// once a test-only table lists them. Run by the hub's tools/selftests.js (tests/selftests.json).

#include <iostream>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "ReachAllowed.h"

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
        std::cout << "FAIL " << what << "\n";
    }
}

void Same(std::string const& got, std::string const& expected, std::string const& what)
{
    Check(got == expected, what + ": got '" + got + "', expected '" + expected + "'");
}

void Functions()
{
    using ReachCheck::FunctionOf;
    Same(FunctionOf("Map::GetCreature (Map.cpp:3366)"), "Map::GetCreature", "file and line dropped");
    Same(FunctionOf("Map::GetCreature"), "Map::GetCreature", "a name without location stays");
    Same(FunctionOf("0x7ff6a1b2c3d4"), "0x7ff6a1b2c3d4", "an unresolved address stays");
    Same(FunctionOf("Foo::<lambda_1f3a9c>::operator() (Foo.cpp:12)"), "Foo::<lambda>::operator()",
         "a lambda's hash and the location dropped");
    Same(FunctionOf("A::<lambda_2>::operator()"), "A::<lambda>::operator()", "a lambda without location");
    Same(FunctionOf("Cell::Visit<Acore::X<Y> > (CellImpl.h:85)"), "Cell::Visit<Acore::X<Y> >",
         "template arguments kept");
    Same(FunctionOf("Weird::Name (not a location)"), "Weird::Name (not a location)",
         "parentheses without a line number stay");
    Same(FunctionOf("A::<lambda_zz>::b"), "A::<lambda_zz>::b", "a lambda name that is not a hash stays");
}

void Keys()
{
    using ReachCheck::Key;
    Same(Key("uncut_lookup", "creature",
             {"Map::GetCreature", "ObjectAccessor::GetCreature", "ObjectAccessor::GetUnit", "ChunkPass::PlantLookup",
              "ChunkPass::PlantSeed", "Map::UpdateChunked"}),
         "uncut_lookup:creature:ChunkPass::PlantLookup|ChunkPass::PlantSeed", "lookup wrappers dropped");
    Same(Key("uncut_lookup", "find_player", {"ReachCounter::Record", "ObjectAccessor::FindPlayer", "PlayerbotAI::A"}),
         "uncut_lookup:find_player:PlayerbotAI::A", "one function left");
    Same(Key("uncut_lookup", "map_wide",
             {"ReachCounter::RecordMapWide", "Map::ForEachPlayer<F>", "Map::DoForAllPlayers", "Map::SendZoneMessage",
              "CreatureTextMgr::SendChatPacket<B>"}),
         "uncut_lookup:map_wide:Map::SendZoneMessage|CreatureTextMgr::SendChatPacket<B>", "map-wide walk wrappers");
    Same(Key("uncut_lookup", "creature", {"Map::GetCreature"}), "uncut_lookup:creature:-", "no function left");
    Same(Key("outside", "search_outside",
             {"Cell::Visit<V>", "Cell::VisitObjects<V>", "WorldObject::FindNearestGameObject", "Condition::Meets",
              "ConditionMgr::IsObjectMeetToConditions"}),
         "outside:search_outside:WorldObject::FindNearestGameObject|Condition::Meets", "grid frames dropped outside");
    Same(Key("outside", "cell_write_outside",
             {"`anonymous namespace'::CheckCell", "Map::AddToGrid<Creature>", "ChunkPass::LinkSeedFar"}),
         "outside:cell_write_outside:Map::AddToGrid<Creature>|ChunkPass::LinkSeedFar", "the cell check dropped");
    Same(Key("uncut_lookup", "creature", {"Cell::Visit<V>", "A::B"}), "uncut_lookup:creature:Cell::Visit<V>|A::B",
         "grid frames kept for a lookup");
    Same(Key("unexplained_link", "link_combo", {"creature"}), "unexplained_link:link_combo:creature", "a link key");
    Same(Key("uncut_lookup", "creature", {"", "A::B"}), "uncut_lookup:creature:A::B", "an empty frame skipped");
}

void Matcher()
{
    using namespace ReachCheck;
    static constexpr Allowed Test[] = {
        {"uncut_lookup:creature", "ChunkPass::PlantLook", "seed", "MC28"},
        {"outside:search_outside", "ChunkPass::PlantFarSearch", "seed", "MC28"},
        {"outside:cell_write_outside", "*", "seed", "MC28"},
        {"unexplained_link:link_combo", "creature", "seed", "MC28"},
        {"uncut_lookup:pet", "*", "never hit", "MC28"},
        {"uncut_lookup:creature", "A::B|C::D", "a pair", "MC28"},
    };
    Table const table(Test);
    Check(Match(table, "uncut_lookup:creature:ChunkPass::PlantLookup|ChunkPass::PlantSeed") == 0,
          "uncut seed allowed by its prefix");
    Check(Match(table, "outside:search_outside:ChunkPass::PlantFarSearch|ChunkPass::PlantSeed") == 1,
          "farsearch seed allowed");
    Check(Match(table, "outside:cell_write_outside:Map::AddToGrid<Creature>|ChunkPass::LinkSeedFar") == 2,
          "farlink seed allowed by *");
    Check(Match(table, "unexplained_link:link_combo:creature") == 3, "link seed allowed");
    Check(Match(table, "unexplained_link:link_combo:player") == -1, "another subject type is not");
    Check(Match(table, "uncut_lookup:gameobject:ChunkPass::PlantLookup|X") == -1, "another site is not");
    Check(Match(table, "uncut_lookup:creature:Other::Place|X") == -1, "another function is not");
    Check(Match(table, "uncut_lookup:creature:A::B|C::D::E") == 5, "a pair prefix");
    Check(Match(table, "uncut_lookup:creature:A::B|X") == -1, "a pair prefix needs both");
    Check(Match(table, "uncut_lookup:creature") == -1, "a key without function part");
    Check(AllowsAll(table, "outside:cell_write_outside"), "a place allowed whole");
    Check(!AllowsAll(table, "unexplained_link:link_combo"), "a place allowed for one function only");

    Classified const classified = Classify(table, {{"uncut_lookup:creature:ChunkPass::PlantLookup|P", 3},
                                                   {"unexplained_link:link_combo:creature", 2},
                                                   {"uncut_lookup:creature:Z::Z|-", 7}});
    Check(classified.match.size() == 3 && classified.match[0] == 0 && classified.match[1] == 3 &&
              classified.match[2] == -1,
          "classify: allowed, allowed, unlisted");
    Check(classified.used.size() == table.size() && classified.used[0] == 3 && classified.used[3] == 2,
          "classify: used counts");
    Check(classified.used[4] == 0 && classified.used[1] == 0, "classify: entries never hit are unused");
}

void RealTable()
{
    using namespace ReachCheck;
    Table const table = Places();
    Check(!table.empty(), "the table has entries");
    std::set<std::pair<std::string, std::string>> seen;
    for (Allowed const& entry : table)
    {
        std::string const place = entry.place;
        std::size_t const colon = place.find(':');
        std::string const kind = place.substr(0, colon);
        Check(colon != std::string::npos && place.find(':', colon + 1) == std::string::npos && colon + 1 < place.size(),
              "kind:site " + place);
        Check(kind == KindUncut || kind == KindLink || kind == KindOutside, "a known kind " + place);
        Check(entry.function && *entry.function, "a function or * " + place);
        Check(entry.reason && *entry.reason && entry.owner && *entry.owner, "a reason and an owner " + place);
        Check(seen.emplace(place, entry.function).second, "no duplicate " + place);
    }

    Check(Match(table, "uncut_lookup:find_player:ReachRule::GroupLeaderAnyReach|PlayerbotAI::GetMaster") >= 0,
          "the leader's identity allowed");
    Check(Match(table, "uncut_lookup:find_player:PlayerbotAI::GetMaster|X") == -1,
          "a global player lookup is allowed per caller (MC29)");
    Check(Match(table, "uncut_lookup:find_player_by_name:A::B|C") == -1, "the unused name lookup entry is gone");
    Check(Match(table, "uncut_lookup:map_wide:CreatureTextMgr::SendChatPacket<B>|C::D") >= 0, "a zone text allowed");
    Check(Match(table, "uncut_lookup:map_wide:WorldState::BuffTeam|X") == -1, "another map-wide walk is unlisted");
    Check(Match(table, "uncut_lookup:transport:Unit::Foo|-") >= 0, "a transport allowed");
    // MC29's run 2 (lab7-20261219-221851, Chunks 16): its one unlisted key, judged after the run
    Check(Match(table, "uncut_lookup:find_connected_player:Player::SendLoot|Spell::EffectSkinning") >= 0,
          "the looter's tapper test allowed");
    Check(AllowsAll(table, "unexplained_link:botlink_loot_target"), "a bot id store allowed whole");
    Check(AllowsAll(table, "unexplained_link:link_aura_caster"), "the aura caster id allowed whole");
    Check(!AllowsAll(table, "unexplained_link:link_combo"), "the combo link is checked");
    Check(Match(table, "uncut_lookup:creature:ChunkPass::PlantLookup|ChunkPass::PlantSeed") == -1,
          "the uncut seed is unlisted");
    Check(ReachCheck::SmallClip == 2 && AllowsAll(table, "outside:search_clip"),
          "a search clipped by up to 2 cells is allowed anywhere");
    Check(Match(table, "outside:search_clip:Map::SummonCreature|WorldObject::SummonCreature") >= 0,
          "a summon's search clipped by up to 2 cells allowed");
    Check(Match(table, "outside:search_outside:Map::SummonCreature|WorldObject::SummonCreature") == -1,
          "the same search clipped by more is unlisted");
    Check(Match(table, "outside:cell_write_outside:Map::AddToGrid<Creature>|X") == -1,
          "a cell write outside the area is unlisted");
    Check(Match(table, "outside:search_outside:WorldObject::FindNearestGameObject|Condition::Meets") == -1,
          "the loot condition search is unlisted (MC29)");
    Check(Match(table, "unexplained_link:link_combo:creature") == -1, "the link seed is unlisted");
}
}  // namespace

int main()
{
    Functions();
    Keys();
    Matcher();
    RealTable();
    std::cout << "reach-allowed: " << passed << " passed, " << failed << " failed\n";
    return failed ? 1 : 0;
}
