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

/*
 * Ported from TrinityCore with modifications for AzerothCore
 * Original authors:
 *   Treeston <treeston.mmoc@gmail.com> - Combat/Threat system rewrite (PR #19930)
 *   Shauren <shauren.trinity@gmail.com>
 *   Spp <spp@jorge.gr>
 */

#include "CombatManager.h"
#include "ChunkPass.h"
#include "Containers.h"
#include "Creature.h"
#include "CreatureAI.h"
#include "GameTime.h"
#include "LightweightPerf.h"
#include "Map.h"
#include "Player.h"
#include "ScriptMgr.h"
#include "ThreatManager.h"
#include "Unit.h"
#include "UnitAI.h"

/*static*/ bool CombatManager::CanBeginCombat(Unit const* a, Unit const* b)
{
    // Checks combat validity before initial reference creation.
    // For the combat to be valid...
    // ...the two units need to be different
    if (a == b)
        return false;
    // ...the two units need to be in the world
    if (!a->IsInWorld() || !b->IsInWorld())
        return false;
    // ...the two units need to both be alive
    if (!a->IsAlive() || !b->IsAlive())
        return false;
    // ...the two units need to be on the same map
    if (a->GetMap() != b->GetMap())
        return false;
    // ...the two units need to be in the same phase
    if (!a->InSamePhase(b))
        return false;
    if (a->HasUnitState(UNIT_STATE_EVADE) || b->HasUnitState(UNIT_STATE_EVADE))
        return false;
    if (a->HasUnitState(UNIT_STATE_IN_FLIGHT) || b->HasUnitState(UNIT_STATE_IN_FLIGHT))
        return false;
    // ... both units must be allowed to enter combat
    if (a->IsCombatDisallowed() || b->IsCombatDisallowed())
        return false;
    // ...not friendly, unless one side is hostile (asymmetric aggressor wins)
    if ((a->IsFriendlyTo(b) || b->IsFriendlyTo(a)) && !a->IsHostileTo(b) && !b->IsHostileTo(a))
        return false;
    Player const* playerA = a->GetCharmerOrOwnerPlayerOrPlayerItself();
    Player const* playerB = b->GetCharmerOrOwnerPlayerOrPlayerItself();
    // ...neither of the two units must be (owned by) a player with .gm on
    if ((playerA && playerA->IsGameMaster()) || (playerB && playerB->IsGameMaster()))
        return false;
    return true;
}

namespace
{
    uint32 GameTimeMs()
    {
        return uint32(GameTime::GetGameTimeMS().count());
    }

    // Whom a creature attacks, seen from a unit controlled by a player: the unit itself, a unit of the same player or
    // of a member of that player's group or raid counts as the unit's side
    Acore::CombatClock::Victim VictimSide(Unit const* owner, Unit const* victim)
    {
        if (!victim)
            return Acore::CombatClock::Victim::None;

        if (victim == owner)
            return Acore::CombatClock::Victim::OwnSide;

        Player const* ownerPlayer = owner->GetCharmerOrOwnerPlayerOrPlayerItself();
        Player const* victimPlayer = victim->GetCharmerOrOwnerPlayerOrPlayerItself();
        if (ownerPlayer && victimPlayer && ownerPlayer->IsInSameRaidWith(victimPlayer))
            return Acore::CombatClock::Victim::OwnSide;

        return Acore::CombatClock::Victim::Other;
    }

    // The hold's terms between a unit controlled by a player and the creature of one of its references
    Acore::CombatClock::HoldInputs ReadHold(Unit* owner, Unit* creature)
    {
        ThreatManager const& threat = creature->GetThreatMgr();
        Acore::CombatClock::HoldInputs hold;
        hold.InRange = owner->IsWithinDistInMap(creature, owner->GetMap()->GetVisibilityRange());
        hold.HasThreatList = threat.CanHaveThreatList();
        hold.CreatureVictim = VictimSide(owner, creature->GetVictim());
        hold.Polymorphed = creature->IsPolymorphed();
        hold.EntryAvailable = threat.IsThreatenedBy(owner, false);
        hold.Evading = creature->GetCombatManager().IsInEvadeMode();
        Creature const* reacher = creature->ToCreature();
        hold.MarkOnUnit = reacher && reacher->GetCannotReachTarget() == owner->GetGUID();
        return hold;
    }

    // MCL6: owner's references across the reach (ChunkPass::FarFight) go to the serial step's cut; true when one did
    template <class Refs>
    bool CutFarFightsInTail(Unit* owner, Refs const& refs)
    {
        bool found = false;
        for (auto const& [guid, ref] : refs)
            if (Unit const* const other = ref->GetOther(owner); ChunkPass::FarFight(*owner, *other))
            {
                ChunkPass::CutFarFightInTail(*owner, *other, "update");
                found = true;
            }

        return found;
    }
}

CombatReference::CombatReference(Unit* a, Unit* b, bool pvp) :
    first(a), second(b), _isPvP(pvp), _start(GameTimeMs()), _clock(_start) { }

void CombatReference::EndCombat()
{
    // MCL6: in a chunk task both ends lie in its widened area (count_chunk_far_fight_write, expected 0)
    ChunkPass::NoteFightWrite(*first, *second, "end");

    // sequencing matters here - AI might do nasty stuff, so make sure refs are in a consistent state before you hand off!

    // first, get rid of any threat that still exists...
    first->GetThreatMgr().ClearThreat(second);
    second->GetThreatMgr().ClearThreat(first);

    // ...then, remove the references from both managers...
    first->GetCombatManager().PurgeReference(second->GetGUID(), _isPvP);
    second->GetCombatManager().PurgeReference(first->GetGUID(), _isPvP);

    // ...update the combat state, which will potentially remove IN_COMBAT...
    bool const needFirstAI = first->GetCombatManager().UpdateOwnerCombatState();
    bool const needSecondAI = second->GetCombatManager().UpdateOwnerCombatState();

    // ...and if that happened, also notify the AI of it...
    if (needFirstAI)
        if (UnitAI* firstAI = first->GetAI())
            firstAI->JustExitedCombat();
    if (needSecondAI)
        if (UnitAI* secondAI = second->GetAI())
            secondAI->JustExitedCombat();

    // ...and finally clean up the reference object
    // CombatReference has no virtual destructor, so a PvP ref must be deleted as its real type
    if (_isPvP)
        delete static_cast<PvPCombatReference*>(this);
    else
        delete this;
}

void CombatReference::Refresh()
{
    bool needFirstAI = false, needSecondAI = false;
    if (_suppressFirst)
    {
        _suppressFirst = false;
        needFirstAI = first->GetCombatManager().UpdateOwnerCombatState();
    }
    if (_suppressSecond)
    {
        _suppressSecond = false;
        needSecondAI = second->GetCombatManager().UpdateOwnerCombatState();
    }

    if (needFirstAI)
        CombatManager::NotifyAICombat(first, second);
    if (needSecondAI)
        CombatManager::NotifyAICombat(second, first);
}

void CombatReference::SuppressFor(Unit* who)
{
    Suppress(who);
    if (who->GetCombatManager().UpdateOwnerCombatState())
        if (UnitAI* ai = who->GetAI())
            ai->JustExitedCombat();
}

bool PvPCombatReference::Update(uint32 tdiff)
{
    if (_combatTimer <= tdiff)
        return false;
    _combatTimer -= tdiff;
    return true;
}

void PvPCombatReference::RefreshTimer()
{
    _combatTimer = PVP_COMBAT_TIMEOUT;
}

CombatManager::~CombatManager()
{
    ASSERT(_pveRefs.empty(), "CombatManager::~CombatManager - %s: we still have %zu PvE combat references, one of them is with %s", _owner->GetGUID().ToString().c_str(), _pveRefs.size(), _pveRefs.begin()->first.ToString().c_str());
    ASSERT(_pvpRefs.empty(), "CombatManager::~CombatManager - %s: we still have %zu PvP combat references, one of them is with %s", _owner->GetGUID().ToString().c_str(), _pvpRefs.size(), _pvpRefs.begin()->first.ToString().c_str());
}

void CombatManager::Update(uint32 tdiff)
{
    // MCL6: on a chunked map a reference across the reach that no cut ended goes to the serial step's cut, and this
    // pass times out and ends none of the owner's fights here, where the far unit may be another task's
    if (Map const* const map = _owner->FindMap();
        map && map->GetChunksSwitch() && (!_pveRefs.empty() || !_pvpRefs.empty()))
    {
        bool const farPvE = CutFarFightsInTail(_owner, _pveRefs);
        bool const farPvP = CutFarFightsInTail(_owner, _pvpRefs);
        if (farPvE || farPvP)
            return;
    }

    // Update evade timer
    if (_evadeTimer)
    {
        if (_evadeTimer <= tdiff)
        {
            _evadeTimer = 0;
            // Timer expired - trigger evade check via AI
            if (UnitAI* ai = _owner->GetAI())
                ai->EvadeTimerExpired();
        }
        else
            _evadeTimer -= tdiff;
    }

    auto it = _pvpRefs.begin(), end = _pvpRefs.end();
    while (it != end)
    {
        PvPCombatReference* const ref = it->second;
        if (ref->first == _owner && !ref->Update(tdiff)) // only update if we're the first unit involved (otherwise double decrement)
        {
            it = _pvpRefs.erase(it), end = _pvpRefs.end(); // remove it from our refs first to prevent invalidation
            ref->EndCombat(); // this will remove it from the other side
        }
        else
            ++it;
    }

    UpdateCreatureClocks();
}

void CombatManager::UpdateCreatureClocks()
{
    // a creature can be in combat with many units, so only the unit controlled by a player walks the pair's clock
    if (_pveRefs.empty() || !_owner->IsControlledByPlayer())
        return;

    bool const dungeonOrRaid = _owner->GetMap()->IsDungeon();
    if (dungeonOrRaid)
        return;

    LightweightPerf::UnitLap(LightweightPerf::PhaseCombat);
    uint32 const now = GameTimeMs();
    std::vector<ObjectGuid> ended; // allocates only when a clock ends a reference
    for (auto const& [guid, ref] : _pveRefs)
    {
        if (!ref->_clock.IsReadDue(now))
            continue;

        // a charm can leave a reference between two units controlled by players here; the PvP timer is theirs
        Unit* const other = ref->GetOther(_owner);
        if (!Acore::CombatClock::Covers(true, other->IsControlledByPlayer(), dungeonOrRaid))
            continue;

        if (ref->_clock.Read(now, ReadHold(_owner, other)).Outcome == Acore::CombatClock::Verdict::End)
            ended.push_back(guid);
    }

    // EndCombat's combat-exit handling (AI, scripts) can end, refresh or create more of our refs, so no iterator or
    // pointer is held across it: look each one up again and read it again (a refreshed one is no longer due)
    for (ObjectGuid const& guid : ended)
    {
        CombatReference* const ref = Acore::Containers::MapGetValuePtr(_pveRefs, guid);
        if (!ref || !ref->_clock.IsReadDue(now))
            continue;

        Unit* const other = ref->GetOther(_owner);
        Acore::CombatClock::Judgement const judgement = ref->_clock.Read(now, ReadHold(_owner, other));
        if (judgement.Outcome != Acore::CombatClock::Verdict::End)
            continue;

        // set before EndCombat: the owner's leave-combat hooks run inside it and may read the record
        if (_owner->IsInCombat())
            _clockEnd = ClockEnd{judgement.Reason, other->GetEntry(), now - ref->_start, now};

        ref->EndCombat();
        if (_owner->IsInCombat())
            _clockEnd.reset();
    }

    LightweightPerf::UnitLap(LightweightPerf::PhaseCombatClock);
}

bool CombatManager::HasPvECombat() const
{
    for (auto const& [guid, ref] : _pveRefs)
        if (!ref->IsSuppressedFor(_owner))
            return true;
    return false;
}

bool CombatManager::HasPvECombatWithPlayers() const
{
    for (std::pair<ObjectGuid const, CombatReference*> const& reference : _pveRefs)
        if (!reference.second->IsSuppressedFor(_owner) && reference.second->GetOther(_owner)->IsPlayer())
            return true;

    return false;
}

bool CombatManager::HasPvPCombat() const
{
    for (auto const& pair : _pvpRefs)
        if (!pair.second->IsSuppressedFor(_owner))
            return true;
    return false;
}

Unit* CombatManager::GetAnyTarget() const
{
    for (auto const& pair : _pveRefs)
        if (!pair.second->IsSuppressedFor(_owner))
            return pair.second->GetOther(_owner);
    for (auto const& pair : _pvpRefs)
        if (!pair.second->IsSuppressedFor(_owner))
            return pair.second->GetOther(_owner);
    return nullptr;
}

bool CombatManager::SetInCombatWith(Unit* who, bool addSecondUnitSuppressed)
{
    // MCL6: on a chunked map no fight starts or goes on across the reach (MC.4), where the far unit may be another
    // task's: a reference there goes to the serial step's cut, and none is made
    if (ChunkPass::FarFight(*_owner, *who))
    {
        if (IsInCombatWith(who))
            ChunkPass::CutFarFightInTail(*_owner, *who, "act");
        else
            ChunkPass::NoteFarFightRefused(*_owner, *who, "start");
        return false;
    }

    // Are we already in combat? If yes, refresh pvp combat
    if (PvPCombatReference* existingPvpRef = Acore::Containers::MapGetValuePtr(_pvpRefs, who->GetGUID()))
    {
        // a ref kept alive past a death runs out on its own - don't extend it or pull the corpse back into combat
        if (!_owner->IsAlive() || !who->IsAlive())
            return true;
        existingPvpRef->RefreshTimer();
        existingPvpRef->Refresh();
        return true;
    }
    if (CombatReference* existingPveRef = Acore::Containers::MapGetValuePtr(_pveRefs, who->GetGUID()))
    {
        existingPveRef->_clock.Act(GameTimeMs());
        existingPveRef->Refresh();
        return true;
    }

    // Otherwise, check validity...
    if (!CombatManager::CanBeginCombat(_owner, who))
        return false;

    // ...then create new reference
    CombatReference* ref;
    if (_owner->IsControlledByPlayer() && who->IsControlledByPlayer())
        ref = new PvPCombatReference(_owner, who);
    else
        ref = new CombatReference(_owner, who);

    if (addSecondUnitSuppressed)
        ref->Suppress(who);

    // ...and insert it into both managers (MCL6: in a chunk task both lie in its widened area, as EndCombat counts)
    ChunkPass::NoteFightWrite(*_owner, *who, "start");
    PutReference(who->GetGUID(), ref);
    who->GetCombatManager().PutReference(_owner->GetGUID(), ref);

    // now, sequencing is important - first we update the combat state, which will set both units in combat and do non-AI combat start stuff
    bool const needSelfAI  = UpdateOwnerCombatState();
    bool const needOtherAI = who->GetCombatManager().UpdateOwnerCombatState();

    // then, we finally notify the AI (if necessary) and let it safely do whatever it feels like
    if (needSelfAI)
        NotifyAICombat(_owner, who);
    if (needOtherAI)
        NotifyAICombat(who, _owner);

    return IsInCombatWith(who);
}

bool CombatManager::IsInCombatWith(ObjectGuid const& guid) const
{
    return (_pveRefs.find(guid) != _pveRefs.end()) || (_pvpRefs.find(guid) != _pvpRefs.end());
}

bool CombatManager::IsInCombatWith(Unit const* who) const
{
    return IsInCombatWith(who->GetGUID());
}

void CombatManager::InheritCombatStatesFrom(Unit const* who)
{
    CombatManager const& mgr = who->GetCombatManager();
    for (auto& ref : mgr._pveRefs)
    {
        if (!IsInCombatWith(ref.first))
        {
            Unit* target = ref.second->GetOther(who);
            if ((_owner->IsImmuneToPC() && target->HasUnitFlag(UNIT_FLAG_PLAYER_CONTROLLED)) ||
                (_owner->IsImmuneToNPC() && !target->HasUnitFlag(UNIT_FLAG_PLAYER_CONTROLLED)))
                continue;
            SetInCombatWith(target);
        }
    }
    for (auto& ref : mgr._pvpRefs)
    {
        Unit* target = ref.second->GetOther(who);
        if ((_owner->IsImmuneToPC() && target->HasUnitFlag(UNIT_FLAG_PLAYER_CONTROLLED)) ||
            (_owner->IsImmuneToNPC() && !target->HasUnitFlag(UNIT_FLAG_PLAYER_CONTROLLED)))
            continue;
        SetInCombatWith(target);
    }
}

void CombatManager::SuppressPvPCombat()
{
    for (auto const& pair : _pvpRefs)
        pair.second->Suppress(_owner);
    if (UpdateOwnerCombatState())
        if (UnitAI* ownerAI = _owner->GetAI())
            ownerAI->JustExitedCombat();
}

void CombatManager::RestartPvPCombatTimers()
{
    for (auto const& pair : _pvpRefs)
        pair.second->RefreshTimer();
}

void CombatManager::EndAllPvECombat()
{
    // cannot have threat without combat
    _owner->GetThreatMgr().RemoveMeFromThreatLists();
    _owner->GetThreatMgr().ClearAllThreat();
    while (!_pveRefs.empty())
        _pveRefs.begin()->second->EndCombat();
}

void CombatManager::RevalidateCombat()
{
    // EndCombat's combat-exit handling (AI, scripts, aura removal) can end or create more of our refs, so no
    // iterator may be held across it: collect the invalid guids first, then look each one up again
    auto endInvalidCombat = [this](auto& refs)
    {
        std::vector<ObjectGuid> invalid;
        for (auto const& [guid, ref] : refs)
        {
            // MCL6: one across the reach is ended by the serial step's cut, never from here
            Unit const* const other = ref->GetOther(_owner);
            if (ChunkPass::FarFight(*_owner, *other))
                ChunkPass::CutFarFightInTail(*_owner, *other, "revalidate");
            else if (!CanBeginCombat(_owner, other))
                invalid.push_back(guid);
        }

        for (ObjectGuid const& guid : invalid)
            if (auto* ref = Acore::Containers::MapGetValuePtr(refs, guid))
                if (!CanBeginCombat(_owner, ref->GetOther(_owner)))
                    ref->EndCombat();
    };

    endInvalidCombat(_pveRefs);
    endInvalidCombat(_pvpRefs);
}

void CombatManager::EndAllPvPCombat()
{
    while (!_pvpRefs.empty())
        _pvpRefs.begin()->second->EndCombat();
}

/*static*/ void CombatManager::NotifyAICombat(Unit* me, Unit* other)
{
    if (UnitAI* ai = me->GetAI())
        ai->JustEnteredCombat(other);
}

void CombatManager::PutReference(ObjectGuid const& guid, CombatReference* ref)
{
    if (ref->_isPvP)
    {
        auto& inMap = _pvpRefs[guid];
        ASSERT(!inMap, "Duplicate combat state at %p being inserted for %s vs %s - memory leak!", (void*)ref, _owner->GetGUID().ToString().c_str(), guid.ToString().c_str());
        inMap = static_cast<PvPCombatReference*>(ref);
    }
    else
    {
        auto& inMap = _pveRefs[guid];
        ASSERT(!inMap, "Duplicate combat state at %p being inserted for %s vs %s - memory leak!", (void*)ref, _owner->GetGUID().ToString().c_str(), guid.ToString().c_str());
        inMap = ref;
    }
}

void CombatManager::PurgeReference(ObjectGuid const& guid, bool pvp)
{
    if (pvp)
        _pvpRefs.erase(guid);
    else
        _pveRefs.erase(guid);
}

bool CombatManager::UpdateOwnerCombatState()
{
    bool const combatState = HasCombat();
    if (combatState == _owner->IsInCombat())
        return false;

    if (combatState)
    {
        _clockEnd.reset();
        _owner->SetUnitFlag(UNIT_FLAG_IN_COMBAT);
        _owner->AtEnterCombat();
        if (!_owner->IsCreature())
            _owner->AtEngage(GetAnyTarget());

        if (Player* player = _owner->ToPlayer())
            sScriptMgr->OnPlayerEnterCombat(player, GetAnyTarget());
    }
    else
    {
        _owner->RemoveUnitFlag(UNIT_FLAG_IN_COMBAT);
        _owner->AtExitCombat();
        if (!_owner->IsCreature())
            _owner->AtDisengage();

        if (Player* player = _owner->ToPlayer())
            sScriptMgr->OnPlayerLeaveCombat(player);
    }

    if (Unit* master = _owner->GetCharmerOrOwner())
        master->UpdatePetCombatState();

    return true;
}

void CombatManager::SetEvadeState(EvadeState state)
{
    if (_evadeState == state)
        return;

    if (state == EVADE_STATE_NONE)
        _evadeTimer = 0;

    _evadeState = state;

    // Propagate evade state to controlled units (pets, guardians, etc.)
    if (!_owner->HasUnitFlag(UNIT_FLAG_PLAYER_CONTROLLED))
    {
        for (Unit* controlled : _owner->m_Controlled)
            controlled->GetCombatManager().SetEvadeState(state);
    }
}

void CombatManager::StopEvade()
{
    _evadeTimer = 0;
    SetEvadeState(EVADE_STATE_NONE);
}
