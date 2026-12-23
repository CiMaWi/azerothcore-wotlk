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

#ifndef AZEROTHCORE_REACH_CUT_H
#define AZEROTHCORE_REACH_CUT_H

#include "ReachLimit.h"
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <vector>

class Unit;
class WorldObject;

// The stored links between objects: their census and the cut of those beyond the reach (ReachLimit.h)
namespace ReachCounter
{
// The census of stored links: what a unit keeps of other objects (pointers and ids), by family. It walks the
// families the map-change cleanup tears down (Unit::RemoveFromWorld, CleanupBeforeRemoveFromMap); batch E turns
// the same walk into the cut of far links.
enum class LinkAction : std::uint8_t
{
    Count,
    // MC17a: ends the far links of the fights (victim, attackers, combat references, threat), of the chases and
    // follows and of the combo points; MC17b the controlled units; MC18 the duel, the trade, the single-target and
    // area auras and the dynamic objects. The other families are only walked; the modules' walkers count into a
    // tally of their own
    Cut
};

// Core families; the printed row is count_link_<name> (LinkFamilyName)
enum LinkFamily : std::size_t
{
    LinkVictim,       // Unit::GetVictim
    LinkAttacker,     // Unit::getAttackers
    LinkCombatPvE,    // CombatManager PvE references
    LinkCombatPvP,    // CombatManager PvP references
    LinkThreat,       // own threat list victims and the threat lists this unit is on
    LinkOwner,        // UNIT_FIELD_SUMMONEDBY
    LinkCharmer,      // UNIT_FIELD_CHARMEDBY
    LinkCharmed,      // UNIT_FIELD_CHARM
    LinkControlled,   // m_Controlled entries that are neither pet, totem nor guardian (charmed units)
    LinkPet,          // summon slot pet
    LinkTotem,        // the other summon slots (totems, mini-pet, quest summon)
    LinkGuardian,     // m_Controlled guardians and minions other than pets and totems
    LinkVehicle,      // the vehicle base ridden and the passengers of the own vehicle kit
    LinkSingleAura,   // single-target auras this unit cast (the unit the aura is on) and those on it (their caster)
    LinkAuraCaster,   // the caster of each other aura this unit owns (an aura's ordinary caster, kept by id)
    LinkDynObj,       // own dynamic objects
    LinkGameObj,      // own game objects
    LinkFollow,       // the target of the current follow movement
    LinkFormation,    // the other members of the creature's formation
    LinkCombo,        // combo target and the units holding combo points on this one
    LinkSummoner,     // TempSummon summoner
    LinkGroupMember,  // player: every other member of the group
    LinkSelection,    // player: the selected unit
    LinkViewpoint,    // player: the seer when it is not the player
    LinkAreaAura,     // the units holding an application of an aura this unit owns, the owners of those it holds
    LinkDuel,         // player: the duel opponent
    LinkTrade,        // player: the trader
    LinkFamilyCoreCount
};

// Core families and those modules register; LightweightPerf::LinkFamilyCount rows
constexpr std::size_t LinkFamilyMax = 40;

struct LinkTally
{
    std::array<std::uint32_t, LinkFamilyMax> seen{};
    std::array<std::uint32_t, LinkFamilyMax> distant{};
    std::array<float, LinkFamilyMax> farthest{}; // flat yd of the farthest far link
    // Cut: distant holds the far links ended; kept the far ends this thread may not write (outside the running
    // task's widened area, ChunkPass::CutsInTask), left for the tail
    std::uint32_t kept = 0;
};

// The last cuts (a ring of 256 since the start), for a test's check (.debug reach cutcheck): raw guids
struct CutRecord
{
    std::uint64_t unit = 0;
    std::uint64_t other = 0;
    std::size_t family = 0;
    float yards = 0.0f;
};
// The cuts with this raw guid at either end, oldest first
std::vector<CutRecord> CutsNaming(std::uint64_t guid);

// Walks every stored link of the unit once. A link counts when its other end exists and is on the unit's map (one
// to another map is no reach); it is far when out of reach (Far). Reads only; its lookups are never counted
// as such. Works on any map: from a map task, or from the world thread for the console.
void Census(Unit& unit, LinkAction action, LinkTally& tally);
// One link of a walker outside Census's own list (a module)
void CountLink(LinkTally& tally, std::size_t family, WorldObject const& subject, WorldObject const* other);
// Module init, before the first map update: the row name without "count_" (e.g. "botlink_master"); full:
// LinkFamilyMax
std::size_t RegisterLinkFamily(char const* name);
// The row name without "count_" ("link_victim"); a free slot: nullptr
char const* LinkFamilyName(std::size_t family);
using LinkWalker = void (*)(Unit&, LinkAction, LinkTally&);
// Module init: Census calls each walker after its own list
void RegisterLinkWalker(LinkWalker walker);

// The console switch: while on, every pass on a continent takes the census, not only the sampled one
extern std::atomic<bool> censusOn;
void SetCensus(bool on);

inline bool CensusDue(bool sampledPass)
{
    return Enabled() && (sampledPass || censusOn.load(std::memory_order_relaxed));
}
}  // namespace ReachCounter

#endif
