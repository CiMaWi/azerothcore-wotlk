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

#include "ReachCounter.h"

#include "AbstractFollower.h"
#include "ChunkPass.h"
#include "CombatManager.h"
#include "Creature.h"
#include "CreatureGroups.h"
#include "DBCStructure.h"
#include "DynamicObject.h"
#include "GameObject.h"
#include "Group.h"
#include "GroupReference.h"
#include "LightweightPerf.h"
#include "Map.h"
#include "MotionMaster.h"
#include "MovementGenerator.h"
#include "Object.h"
#include "ObjectAccessor.h"
#include "Pet.h"
#include "Player.h"
#include "SpellAuras.h"
#include "SpellInfo.h"
#include "TemporarySummon.h"
#include "ThreatManager.h"
#include "Unit.h"
#include "Vehicle.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

namespace ReachCounter
{
namespace
{
static_assert(LinkFamilyMax == LightweightPerf::LinkFamilyCount);

constexpr char const* CoreLinkNames[] = {
    "link_victim",    "link_attacker",    "link_combat_pve",  "link_combat_pvp",   "link_threat",    "link_owner",
    "link_charmer",   "link_charmed",     "link_controlled",  "link_pet",          "link_totem",     "link_guardian",
    "link_vehicle",   "link_single_aura", "link_aura_caster", "link_dynobj",       "link_gameobj",   "link_follow",
    "link_formation", "link_combo",       "link_summoner",    "link_group_member", "link_selection", "link_viewpoint",
    "link_area_aura", "link_duel",        "link_trade",
};
static_assert(std::size(CoreLinkNames) == LinkFamilyCoreCount);
static_assert(LinkFamilyCoreCount <= LinkFamilyMax);

constexpr std::size_t MaxLinkWalkers = 8;

// Module families and walkers: written at module init before the first map update, published by the counts; read
// by the census and the snapshot
std::mutex registryMutex;
std::array<std::string, LinkFamilyMax - LinkFamilyCoreCount> moduleLinkNames;
std::atomic<std::size_t> linkFamilies{LinkFamilyCoreCount};
std::array<LinkWalker, MaxLinkWalkers> linkWalkers{};
std::atomic<std::size_t> linkWalkerCount{0};

std::mutex cutLogMutex;
std::array<CutRecord, 256> cutLog{};
std::size_t cutLogCount = 0;  // cuts logged since the start; the ring holds the last cutLog.size()

void LogCut(Unit const& unit, WorldObject const& other, std::size_t family)
{
    float const dx = other.GetPositionX() - unit.GetPositionX();
    float const dy = other.GetPositionY() - unit.GetPositionY();
    std::lock_guard<std::mutex> guard(cutLogMutex);
    cutLog[cutLogCount % cutLog.size()] = {unit.GetGUID().GetRawValue(), other.GetGUID().GetRawValue(), family,
                                           std::sqrt(dx * dx + dy * dy)};
    ++cutLogCount;
}

// MC17b: the controlled units the cut leaves with their far controller, each with its follow (MC17a review NOTE 2):
// (1) a unit a real player looks through or steers (possessed, or the player's far sight): the client moves it, so its
// link stays, its update runs in the serial slice (MC21); a bot's session is headless, its charm is cut. (2) a
// companion (SummonProperties type MINIPET): harmless, held as the owner's critter, and the one summon at a fixed far
// point (spell 46233, a calf 544 yd off) has to follow its owner over that distance. A temporary summon that only
// names its summoner (no owner, not in m_Controlled) is no controlled unit: it keeps its life, the summoner is absent
bool KeptControlled(Unit const& controller, Unit const& controlled)
{
    ObjectGuid const guid = controller.GetGUID();
    if (controlled.GetCharmerGUID() != guid && controlled.GetOwnerGUID() != guid)
        return false;

    if (Player const* player = controller.ToPlayer())
        if (!player->GetSession()->IsHeadless() &&
            (controlled.isPossessed() || player->GetGuidValue(PLAYER_FARSIGHT) == controlled.GetGUID()))
            return true;

    TempSummon const* summon = controlled.ToTempSummon();
    return summon && summon->m_Properties && summon->m_Properties->Type == SUMMON_TYPE_MINIPET;
}

bool KeptPair(Unit const& unit, Unit const* other)
{
    return other && (KeptControlled(unit, *other) || KeptControlled(*other, unit));
}

LinkFamily ControlledFamily(Unit const& controller, Unit const& controlled)
{
    if (controlled.GetCharmerGUID() == controller.GetGUID())
        return LinkCharmed;
    if (controlled.IsPet())
        return LinkPet;
    if (controlled.IsTotem())
        return LinkTotem;
    return controlled.HasUnitTypeMask(UNIT_MASK_GUARDIAN | UNIT_MASK_MINION) ? LinkGuardian : LinkControlled;
}

// One controlled unit's end, as Unit::RemoveAllControlled makes it at a map change: a charm by its auras (the set
// entry goes first, unless the controller also owns the unit), then an owned summon: a player's pet by
// Player::RemovePet as Player::Update's rule for a pet beyond sight (saved out of the slot: it can be called again),
// any other pet, guardian or totem by its unsummon
void EndControlled(Unit& controller, Unit& controlled)
{
    bool const owned = controlled.GetOwnerGUID() == controller.GetGUID() && controlled.IsSummon();
    if (controlled.GetCharmerGUID() == controller.GetGUID())
    {
        if (!owned)
            controller.m_Controlled.erase(&controlled);
        controlled.RemoveCharmAuras();
    }

    if (!owned)
    {
        controller.m_Controlled.erase(&controlled);
        return;
    }

    if (!controlled.IsInWorld())
        return;

    if (Pet* pet = controlled.ToPet())
        if (Player* player = controller.ToPlayer())
        {
            player->RemovePet(pet, PET_SAVE_NOT_IN_SLOT, true);
            return;
        }

    controlled.ToTempSummon()->UnSummon();
}

// Census with LinkAction::Cut. The far ends are collected first, then ended with the calls a map change makes
// (Unit::CleanupBeforeRemoveFromMap: CombatStop's AttackStop, attackers, combat references and threat;
// RemoveAllFollowers' SetTarget(nullptr); ClearComboPoints). The follows and chases end first: they only drop a
// pointer, while a fight's end may make a creature evade and replace its movement. A far end this thread may not
// write is left (tally.kept)
void Cut(Unit& unit, Map const* map, LinkTally& tally)
{
    auto const farEnd = [&](LinkFamily family, WorldObject const* other)
    {
        if (!other || other == &unit || other->FindMap() != map)
            return false;

        ++tally.seen[family];
        if (!Far(unit, *other))
            return false;

        if (!ChunkPass::CutsInTask(*other))
        {
            ++tally.kept;
            NoteFarLink(unit, family, *other, unit.GetExactDist2d(other));
            return false;
        }

        ++tally.distant[family];
        LogCut(unit, *other, family);
        return true;
    };

    // The own follow or chase whose target is far, and the follows and chases of this unit whose owner is; a pair the
    // controlled cut keeps (KeptControlled) keeps its follow too
    auto const farFollow = [&](Unit const* other) { return !KeptPair(unit, other) && farEnd(LinkFollow, other); };
    AbstractFollower* own = nullptr;
    MotionMaster* const motion = unit.GetMotionMaster();
    MovementGeneratorType const type = motion->GetCurrentMovementGeneratorType();
    if (type == FOLLOW_MOTION_TYPE || type == CHASE_MOTION_TYPE)
        if (auto* const follower = dynamic_cast<AbstractFollower*>(motion->top()))
            if (farFollow(follower->GetTarget()))
                own = follower;

    std::vector<AbstractFollower*> followers;
    for (AbstractFollower* follower : unit.GetFollowers())
        if (farFollow(follower->GetFollower()))
            followers.push_back(follower);

    bool const comboTarget = farEnd(LinkCombo, unit.GetComboTarget());
    std::vector<Unit*> comboHolders;
    for (Unit* holder : unit.GetComboPointHolders())
        if (farEnd(LinkCombo, holder))
            comboHolders.push_back(holder);

    Unit* const victim = unit.GetVictim();
    bool const victimFar = farEnd(LinkVictim, victim);
    std::vector<Unit*> attackers;
    for (Unit* attacker : unit.getAttackers())
        if (farEnd(LinkAttacker, attacker))
            attackers.push_back(attacker);

    CombatManager& combat = unit.GetCombatManager();
    std::vector<ObjectGuid> pve;
    for (auto const& [guid, reference] : combat.GetPvECombatRefs())
        if (farEnd(LinkCombatPvE, reference->GetOther(&unit)))
            pve.push_back(guid);
    std::vector<ObjectGuid> pvp;
    for (auto const& [guid, reference] : combat.GetPvPCombatRefs())
        if (farEnd(LinkCombatPvP, reference->GetOther(&unit)))
            pvp.push_back(guid);

    ThreatManager& threat = unit.GetThreatMgr();
    std::vector<Unit*> threatVictims;
    if (threat.GetThreatListSize())
        for (ThreatReference const* reference : threat.GetUnsortedThreatList())
            if (farEnd(LinkThreat, reference->GetVictim()))
                threatVictims.push_back(reference->GetVictim());
    std::vector<Unit*> threatOwners;
    for (auto const& [guid, reference] : threat.GetThreatenedByMeList())
        if (farEnd(LinkThreat, reference->GetOwner()))
            threatOwners.push_back(reference->GetOwner());

    if (own && own->GetTarget())
        own->SetTarget(nullptr);
    for (AbstractFollower* follower : followers)
        follower->SetTarget(nullptr);

    if (comboTarget)
        unit.ClearComboPoints();
    for (Unit* holder : comboHolders)
        if (holder->GetComboTarget() == &unit)
            holder->ClearComboPoints();

    if (victimFar && unit.GetVictim() == victim)
        unit.AttackStop();
    for (Unit* attacker : attackers)
        if (attacker->GetVictim() == &unit)
            attacker->AttackStop();

    // A reference ended once is gone from the list: each is found again by the other end's guid
    for (ObjectGuid const& guid : pve)
    {
        auto const& references = combat.GetPvECombatRefs();
        if (auto const found = references.find(guid); found != references.end())
            found->second->EndCombat();
    }
    for (ObjectGuid const& guid : pvp)
    {
        auto const& references = combat.GetPvPCombatRefs();
        if (auto const found = references.find(guid); found != references.end())
            found->second->EndCombat();
    }

    // ClearThreat does nothing for an entry a combat end has removed
    for (Unit* threatVictim : threatVictims)
        threat.ClearThreat(threatVictim);
    for (Unit* owner : threatOwners)
        owner->GetThreatMgr().ClearThreat(&unit);

    // MC17b: the controlled units, from both ends (the unit's set, then the unit's own charmer or owner), ended by
    // EndControlled. Those ends write beyond the two units (a pet's save and its owner's group, a totem's auras on
    // group members anywhere on the map, a charm's AI and client control), so they are made outside the tasks only:
    // inside one a far end is kept and the unit is cut again in the pass's tail (R3, R6), as Totem::Update's own
    // distance rule waits for it (MC.33). Stored links first (MC.34): the set is read before any end, each entry is
    // checked again before its end, and the controller is looked up by guid last
    bool const inTask = ChunkPass::TaskOn(*map) != nullptr;
    auto const farControlled = [&](LinkFamily family, WorldObject const* other)
    {
        if (!inTask)
            return farEnd(family, other);

        if (other && other != &unit && other->FindMap() == map)
        {
            ++tally.seen[family];
            if (Far(unit, *other))
                ++tally.kept;
        }
        return false;
    };

    std::vector<Unit*> controlled;
    for (Unit* member : unit.m_Controlled)
        if (!KeptControlled(unit, *member) && farControlled(ControlledFamily(unit, *member), member))
            controlled.push_back(member);
    for (Unit* member : controlled)
        if (unit.m_Controlled.contains(member))
            EndControlled(unit, *member);

    // Inside a task the far controller's set is not read: a charmed unit or a minion stands in it
    ObjectGuid const controllerGuid = unit.GetCharmerOrOwnerGUID();
    Unit* const controller = controllerGuid ? ObjectAccessor::GetUnit(unit, controllerGuid) : nullptr;
    bool const linked = controller && (inTask ? unit.GetCharmerGUID() || unit.HasUnitTypeMask(UNIT_MASK_MINION)
                                              : controller->m_Controlled.contains(&unit));
    if (linked && !KeptControlled(*controller, unit) &&
        farControlled(unit.GetCharmerGUID() ? LinkCharmer : LinkOwner, controller))
        EndControlled(*controller, unit);

    // MC18: the duel, the trade, the single-target auras, the area auras' applications and the dynamic objects, from
    // both ends, ended as a map change ends them (Player::DuelComplete as CheckDuelDistance's flight, TradeCancel,
    // Unit::RemoveNotOwnSingleTargetAuras, RemoveAreaAurasDueToLeaveWorld for the far ones only, the dynamic object's
    // Remove, whose Update asserts on its caster). Their ends run aura handlers and send packets beyond the two ends,
    // so they are made outside the tasks only, as the controlled units' (farControlled). Stored pointers first, each
    // checked again before its end (an end's handlers may end another: review NOTE 5); the caster of a single-target
    // aura on this unit is looked up by guid last (MC.34). An aura's ordinary caster (a damage over time on a far
    // target) is a link by id: its aura stays and ticks (MC16)
    if (Player* const player = unit.ToPlayer())
    {
        if (player->duel && farControlled(LinkDuel, player->duel->Opponent))
            player->DuelComplete(DUEL_FLED);
        if (farControlled(LinkTrade, player->GetTrader()))
            player->TradeCancel(true);
    }

    std::vector<Aura*> singleCast;
    for (Aura* aura : unit.GetSingleCastAuras())
        if (aura->GetType() == UNIT_AURA_TYPE && farControlled(LinkSingleAura, aura->GetOwner()))
            singleCast.push_back(aura);
    for (Aura* aura : singleCast)
        if (std::ranges::find(unit.GetSingleCastAuras(), aura) != unit.GetSingleCastAuras().end())
            aura->Remove();

    // An aura this unit owns, found again by its spell id (a removed aura is deleted only by the owner's update)
    auto const owns = [&](std::uint32_t spellId, Aura const* aura)
    {
        auto const [first, last] = unit.GetOwnedAuras().equal_range(spellId);
        return std::any_of(first, last, [aura](auto const& owned) { return owned.second == aura; }) &&
               !aura->IsRemoved();
    };

    struct FarApplication
    {
        std::uint32_t spellId;
        Aura* aura;
        ObjectGuid target;
    };
    std::vector<FarApplication> applications;
    for (auto const& [spellId, aura] : unit.GetOwnedAuras())
        for (auto const& [guid, application] : aura->GetApplicationMap())
            if (application->GetTarget() != &unit && farControlled(LinkAreaAura, application->GetTarget()))
                applications.push_back({spellId, aura, guid});
    for (FarApplication const& entry : applications)
        if (owns(entry.spellId, entry.aura))
            if (AuraApplication* const application = entry.aura->GetApplicationOfTarget(entry.target))
                application->GetTarget()->RemoveAura(application);

    std::vector<std::pair<std::uint32_t, AuraApplication*>> held;
    for (auto const& [spellId, application] : unit.GetAppliedAuras())
        if (application->GetBase()->GetOwner() != &unit &&
            farControlled(LinkAreaAura, application->GetBase()->GetOwner()))
            held.emplace_back(spellId, application);
    for (auto const& [spellId, application] : held)
    {
        auto const [first, last] = unit.GetAppliedAuras().equal_range(spellId);
        if (std::any_of(first, last, [application](auto const& applied) { return applied.second == application; }))
            unit.RemoveAura(application);
    }

    // A real player's far sight stays with its far player; it updates in the serial slice (MC21)
    Player const* const looker = unit.ToPlayer();
    std::vector<DynamicObject*> dynObjects;
    for (DynamicObject* dynObject : unit.GetDynObjects())
        if (!(looker && !looker->GetSession()->IsHeadless() &&
              looker->GetGuidValue(PLAYER_FARSIGHT) == dynObject->GetGUID()) &&
            farControlled(LinkDynObj, dynObject))
            dynObjects.push_back(dynObject);
    for (DynamicObject* dynObject : dynObjects)
        if (std::ranges::find(unit.GetDynObjects(), dynObject) != unit.GetDynObjects().end())
            dynObject->Remove();

    std::vector<std::pair<std::uint32_t, Aura*>> singleHeld;
    for (auto const& [spellId, aura] : unit.GetOwnedAuras())
        if (aura->IsSingleTarget() && aura->GetCasterGUID() != unit.GetGUID())
            singleHeld.emplace_back(spellId, aura);
    for (auto const& [spellId, aura] : singleHeld)
        if (owns(spellId, aura) && farControlled(LinkSingleAura, ObjectAccessor::GetUnit(unit, aura->GetCasterGUID())))
            unit.RemoveOwnedAura(aura);
}
}  // namespace

std::atomic<bool> censusOn{false};

void SetCensus(bool on) { censusOn.store(on, std::memory_order_relaxed); }

std::size_t RegisterLinkFamily(char const* name)
{
    std::lock_guard<std::mutex> guard(registryMutex);
    std::size_t const family = linkFamilies.load(std::memory_order_relaxed);
    if (!name || family >= LinkFamilyMax)
        return LinkFamilyMax;

    moduleLinkNames[family - LinkFamilyCoreCount] = name;
    linkFamilies.store(family + 1, std::memory_order_release);
    return family;
}

char const* LinkFamilyName(std::size_t family)
{
    if (family < LinkFamilyCoreCount)
        return CoreLinkNames[family];
    if (family < linkFamilies.load(std::memory_order_acquire))
        return moduleLinkNames[family - LinkFamilyCoreCount].c_str();
    return nullptr;
}

void RegisterLinkWalker(LinkWalker walker)
{
    std::lock_guard<std::mutex> guard(registryMutex);
    std::size_t const count = linkWalkerCount.load(std::memory_order_relaxed);
    if (!walker || count >= MaxLinkWalkers)
        return;

    linkWalkers[count] = walker;
    linkWalkerCount.store(count + 1, std::memory_order_release);
}

void CountLink(LinkTally& tally, std::size_t family, WorldObject const& subject, WorldObject const* other)
{
    if (!other || other == &subject || family >= LinkFamilyMax)
        return;

    // A link to another map is no reach; only an end on the subject's own map is read further
    Map const* const map = subject.FindMap();
    if (!map || other->FindMap() != map)
        return;

    ++tally.seen[family];
    if (!Far(subject, *other))
        return;

    ++tally.distant[family];
    float const dx = other->GetPositionX() - subject.GetPositionX();
    float const dy = other->GetPositionY() - subject.GetPositionY();
    float const yards = std::sqrt(dx * dx + dy * dy);
    tally.farthest[family] = std::max(tally.farthest[family], yards);
    NoteFarLink(subject, family, *other, yards);
}

std::vector<CutRecord> CutsNaming(std::uint64_t guid)
{
    std::vector<CutRecord> cuts;
    std::lock_guard<std::mutex> guard(cutLogMutex);
    std::size_t const held = std::min(cutLogCount, cutLog.size());
    for (std::size_t i = cutLogCount - held; i < cutLogCount; ++i)
    {
        CutRecord const& record = cutLog[i % cutLog.size()];
        if (record.unit == guid || record.other == guid)
            cuts.push_back(record);
    }
    return cuts;
}

void Census(Unit& unit, LinkAction action, LinkTally& tally)
{
    if (!unit.IsInWorld())
        return;

    Map* const map = unit.FindMap();
    if (!map)
        return;

    // The census's own lookups are not the subject's: a null subject leaves them uncounted
    Scope quiet(nullptr);
    if (action == LinkAction::Cut)
    {
        Cut(unit, map, tally);
        // The modules' walkers count only (bot links: batch G), into a tally of their own
        LinkTally walked;
        std::size_t const cutWalkers = linkWalkerCount.load(std::memory_order_acquire);
        for (std::size_t i = 0; i < cutWalkers; ++i)
            linkWalkers[i](unit, action, walked);
        return;
    }

    auto const link = [&](LinkFamily family, WorldObject const* other) { CountLink(tally, family, unit, other); };
    auto const linkUnit = [&](LinkFamily family, ObjectGuid const& guid)
    {
        if (guid)
            link(family, ObjectAccessor::GetUnit(unit, guid));
    };
    auto const linkObject = [&](LinkFamily family, ObjectGuid const& guid)
    {
        if (guid)
            link(family, ObjectAccessor::GetWorldObject(unit, guid));
    };

    link(LinkVictim, unit.GetVictim());
    for (Unit const* attacker : unit.getAttackers())
        link(LinkAttacker, attacker);

    CombatManager const& combat = unit.GetCombatManager();
    for (auto const& [guid, reference] : combat.GetPvECombatRefs())
        link(LinkCombatPvE, reference->GetOther(&unit));
    for (auto const& [guid, reference] : combat.GetPvPCombatRefs())
        link(LinkCombatPvP, reference->GetOther(&unit));

    ThreatManager const& threat = unit.GetThreatMgr();
    if (threat.GetThreatListSize())
        for (ThreatReference const* reference : threat.GetUnsortedThreatList())
            link(LinkThreat, reference->GetVictim());
    for (auto const& [guid, reference] : threat.GetThreatenedByMeList())
        link(LinkThreat, reference->GetOwner());

    linkUnit(LinkOwner, unit.GetOwnerGUID());
    linkUnit(LinkCharmer, unit.GetCharmerGUID());
    linkUnit(LinkCharmed, unit.GetCharmGUID());
    for (Unit const* controlled : unit.m_Controlled)
    {
        if (controlled->IsPet() || controlled->IsTotem())
            continue;
        link(controlled->HasUnitTypeMask(UNIT_MASK_GUARDIAN | UNIT_MASK_MINION) ? LinkGuardian : LinkControlled,
             controlled);
    }

    linkUnit(LinkPet, unit.GetPetGUID());
    for (std::size_t slot = SUMMON_SLOT_TOTEM_FIRE; slot < MAX_SUMMON_SLOT; ++slot)
        linkUnit(LinkTotem, unit.m_SummonSlot[slot]);

    link(LinkVehicle, unit.GetVehicleBase());
    if (Vehicle const* kit = unit.GetVehicleKit())
        for (auto const& [seatId, seat] : kit->Seats)
            linkUnit(LinkVehicle, seat.Passenger.Guid);

    // MC18: an applied aura another object owns is an area aura's application (a unit's or a dynamic object's); one
    // this unit owns names its caster, single-target or ordinary
    for (Aura const* aura : unit.GetSingleCastAuras())
        link(LinkSingleAura, aura->GetOwner());
    for (auto const& [spellId, aura] : unit.GetOwnedAuras())
        for (auto const& [guid, application] : aura->GetApplicationMap())
            link(LinkAreaAura, application->GetTarget());
    for (auto const& [spellId, application] : unit.GetAppliedAuras())
    {
        Aura const* const aura = application->GetBase();
        if (aura->GetOwner() != &unit)
            link(LinkAreaAura, aura->GetOwner());
        else if (aura->GetCasterGUID() != unit.GetGUID())
            linkObject(aura->IsSingleTarget() ? LinkSingleAura : LinkAuraCaster, aura->GetCasterGUID());
    }

    for (DynamicObject const* dynObject : unit.GetDynObjects())
        link(LinkDynObj, dynObject);
    for (ObjectGuid const& guid : unit.GetGameObjects())
        link(LinkGameObj, map->GetGameObject(guid));

    MotionMaster const* motion = unit.GetMotionMaster();
    if (motion->GetCurrentMovementGeneratorType() == FOLLOW_MOTION_TYPE)
        if (auto const* follower = dynamic_cast<AbstractFollower const*>(motion->top()))
            link(LinkFollow, follower->GetTarget());
    for (AbstractFollower const* follower : unit.GetFollowers())
        link(LinkFollow, follower->GetFollower());

    if (Creature const* creature = unit.ToCreature())
        if (CreatureGroup const* formation = creature->GetFormation())
            for (auto const& [member, info] : formation->GetMembers())
                link(LinkFormation, member);

    link(LinkCombo, unit.GetComboTarget());
    for (Unit const* holder : unit.GetComboPointHolders())
        link(LinkCombo, holder);

    if (TempSummon const* summon = unit.ToTempSummon())
        linkObject(LinkSummoner, summon->GetSummonerGUID());

    if (Player const* player = unit.ToPlayer())
    {
        if (::Group const* group = player->GetGroup())
            for (GroupReference const* member = group->GetFirstMember(); member; member = member->next())
                link(LinkGroupMember, member->GetSource());
        linkUnit(LinkSelection, player->GetTarget());
        link(LinkViewpoint, player->GetSeer());
        if (player->duel)
            link(LinkDuel, player->duel->Opponent);
        link(LinkTrade, player->GetTrader());
    }

    std::size_t const walkers = linkWalkerCount.load(std::memory_order_acquire);
    for (std::size_t i = 0; i < walkers; ++i)
        linkWalkers[i](unit, action, tally);
}
}  // namespace ReachCounter
