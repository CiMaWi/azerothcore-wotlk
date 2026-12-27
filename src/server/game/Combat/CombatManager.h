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

#ifndef ACORE_COMBATMANAGER_H
#define ACORE_COMBATMANAGER_H

#include "CombatReferenceClock.h"
#include "Common.h"
#include "ObjectGuid.h"
#include "Position.h"
#include <optional>
#include <unordered_map>

class Unit;

enum EvadeState : uint8
{
    EVADE_STATE_NONE   = 0, // Not evading
    EVADE_STATE_COMBAT = 1, // In combat evade (target unreachable in dungeon)
    EVADE_STATE_HOME   = 2, // Running home after combat ends
};

/********************************************************************************************************************************************************\
 *                                                           DEV DOCUMENTATION: COMBAT SYSTEM                                                           *
 *                                            (future devs: please keep this up-to-date if you change the system)                                       *
 * CombatManager maintains a list of dynamically allocated CombatReference entries. Each entry represents a combat state between two distinct units.    *
 * A unit is "in combat" iff it has one or more non-suppressed CombatReference entries in its CombatManager. No exceptions.                             *
 *                                                                                                                                                      *
 * A CombatReference object carries the following implicit guarantees by existing:                                                                      *
 *  - Both CombatReference.first and CombatReference.second are valid Units, distinct, not nullptr and currently in the world.                          *
 *  - If the CombatReference was retrieved from the CombatManager of Unit* A, then exactly one of .first and .second is equal to A.                     *
 *    - Note: Use CombatReference::GetOther to quickly get the other unit for a given reference.                                                        *
 *  - Both .first and .second are currently in combat (IsInCombat will always be true) if either of the following hold:                                 *
 *    - IsSuppressedFor returns false for the respective unit                                                                                           *
 *                                                                                                                                                      *
 * To end combat between two units, find their CombatReference and call EndCombat.                                                                      *
 *  - Keep in mind that this modifies the CombatRefs maps on both ends, which may cause iterators to be invalidated.                                    *
 *                                                                                                                                                      *
 * To put two units in combat with each other, call SetInCombatWith. Note that this is not guaranteed to succeed.                                       *
 *  - The return value of SetInCombatWith is the new combat state between the units (identical to calling IsInCombatWith at that time).                 *
 *                                                                                                                                                      *
 * PvP combat references time out PVP_COMBAT_TIMEOUT after the last PvP interaction between the two units.                                              *
 *  - When a unit dies, its PvP references are suppressed on its own side and their timers restarted (RestartPvPCombatTimers),                          *
 *    so its enemies leave combat a full PVP_COMBAT_TIMEOUT after the death - or earlier, when the dead unit leaves the world                           *
 *    (e.g. a non-hunter pet is removed right after dying), since references never outlive a unit in the world.                                         *
 *  - SetInCombatWith never refreshes a PvP reference while either unit is dead.                                                                        *
 *                                                                                                                                                      *
 * A PvE reference between a unit controlled by a player and a creature, outside dungeons and raids, ends PVE_COMBAT_TIMEOUT after the                  *
 * later of the last SetInCombatWith on the pair and the last read that found it held: the creature has a threat list and is within the                 *
 * visibility range, its victim is on the unit's side (or it has none while polymorphed), and the unit's threat entry is available or                   *
 * the creature's evade timer runs (CombatReferenceClock.h; read at most once a second, always when the clock has run out).                             *
 *  - Only the unit controlled by a player walks these clocks, in its CombatManager::Update; a creature never walks its references.                     *
 *  - GetClockEnd keeps the end by this clock that made the owner's combat flag fall, until the flag rises again.                                       *
 *                                                                                                                                                      *
 * Note that (threat => combat) is a strong guarantee provided in conjunction with ThreatManager. Thus:                                                 *
 *  - Ending combat between two units will also delete any threat references that may exist between them.                                               *
 *  - Adding threat will also create a combat reference between the units if one doesn't exist yet.                                                     *
\********************************************************************************************************************************************************/

struct AC_GAME_API CombatReference
{
    Unit* const first;
    Unit* const second;
    bool const _isPvP;
    Unit* GetOther(Unit const* me) const { return (first == me) ? second : first; }

    void EndCombat();

    // suppressed combat refs do not generate a combat state for one side of the relation
    // (used by: vanish, feign death and launched out of combat but not yet landed spell missiles)
    void SuppressFor(Unit* who);
    bool IsSuppressedFor(Unit const* who) const { return (who == first) ? _suppressFirst : _suppressSecond; }

    CombatReference(CombatReference const&) = delete;
    CombatReference& operator=(CombatReference const&) = delete;

protected:
    CombatReference(Unit* a, Unit* b, bool pvp = false);

    void Refresh();
    void Suppress(Unit* who) { (who == first ? _suppressFirst : _suppressSecond) = true; }

    bool _suppressFirst = false;
    bool _suppressSecond = false;
    uint32 _start; // game time (ms) the reference began
    // ends a PvE reference between a unit controlled by a player and a creature once the fight is over
    Acore::CombatClock::ReferenceClock _clock;

    friend class CombatManager;
};

struct AC_GAME_API PvPCombatReference : public CombatReference
{
    static const uint32 PVP_COMBAT_TIMEOUT = 5 * IN_MILLISECONDS;

private:
    PvPCombatReference(Unit* first, Unit* second) : CombatReference(first, second, true) { }

    bool Update(uint32 tdiff);
    void RefreshTimer();

    uint32 _combatTimer = PVP_COMBAT_TIMEOUT;

    friend class CombatManager;
};

class AC_GAME_API CombatManager
{
public:
    static bool CanBeginCombat(Unit const* a, Unit const* b);

    static constexpr uint32 EVADE_TIMER_DURATION = 10 * IN_MILLISECONDS;
    static constexpr uint32 EVADE_REGEN_DELAY = 5 * IN_MILLISECONDS;

    CombatManager(Unit* owner) : _owner(owner), _evadeState(EVADE_STATE_NONE), _evadeTimer(0) { }
    ~CombatManager();
    void Update(uint32 tdiff); // called from Unit::Update

    Unit* GetOwner() const { return _owner; }

    // Evade state handling
    EvadeState GetEvadeState() const { return _evadeState; }
    void SetEvadeState(EvadeState state);
    bool IsEvadingHome() const { return _evadeState == EVADE_STATE_HOME; }
    bool IsInEvadeMode() const { return _evadeTimer > 0 || _evadeState != EVADE_STATE_NONE; }
    bool IsEvadeRegen() const { return (_evadeTimer > 0 && _evadeTimer <= EVADE_REGEN_DELAY) || _evadeState != EVADE_STATE_NONE; }
    void StartEvadeTimer() { _evadeTimer = EVADE_TIMER_DURATION; }
    // The timer ends at the owner's next update, with all its branches (UnitAI::EvadeTimerExpired)
    void ExpireEvadeTimer() { _evadeTimer = 1; }
    void ContinueEvadeRegen() { _evadeTimer = EVADE_REGEN_DELAY; }
    void StopEvade();

    bool HasCombat() const { return HasPvECombat() || HasPvPCombat(); }
    bool HasPvECombat() const;
    bool HasPvECombatWithPlayers() const;
    std::unordered_map<ObjectGuid, CombatReference*> const& GetPvECombatRefs() const { return _pveRefs; }
    bool HasPvPCombat() const;
    std::unordered_map<ObjectGuid, PvPCombatReference*> const& GetPvPCombatRefs() const { return _pvpRefs; }
    // If the Unit is in combat, returns an arbitrary Unit that it's in combat with. Otherwise, returns nullptr.
    Unit* GetAnyTarget() const;

    // The end of a PvE reference by its clock that made the owner's combat flag fall; cleared when the flag rises
    struct ClockEnd
    {
        // the first term of the hold that failed
        Acore::CombatClock::EndReason Reason = Acore::CombatClock::EndReason::None;
        uint32 Entry = 0; // the creature's entry
        uint32 AgeMs = 0; // how long the reference had lasted
        uint32 GameTimeMs = 0;
    };
    std::optional<ClockEnd> const& GetClockEnd() const { return _clockEnd; }

    // return value is the same as calling IsInCombatWith immediately after this returns
    bool SetInCombatWith(Unit* who, bool addSecondUnitSuppressed = false);
    bool IsInCombatWith(ObjectGuid const& who) const;
    bool IsInCombatWith(Unit const* who) const;
    void InheritCombatStatesFrom(Unit const* who);
    // flags any pvp refs for suppression on owner's side - these refs will not generate combat until refreshed
    void SuppressPvPCombat();
    // gives every unit in pvp combat with the owner a full PVP_COMBAT_TIMEOUT from now (used when the owner dies)
    void RestartPvPCombatTimers();
    void EndAllPvECombat();
    void RevalidateCombat();
    void EndAllPvPCombat();
    void EndAllCombat() { EndAllPvECombat(); EndAllPvPCombat(); }

    CombatManager(CombatManager const&) = delete;
    CombatManager& operator=(CombatManager const&) = delete;

private:
    static void NotifyAICombat(Unit* me, Unit* other);
    void PutReference(ObjectGuid const& guid, CombatReference* ref);
    void PurgeReference(ObjectGuid const& guid, bool pvp);
    bool UpdateOwnerCombatState();
    void UpdateCreatureClocks();
    Unit* const _owner;
    EvadeState _evadeState;
    uint32 _evadeTimer;
    std::unordered_map<ObjectGuid, CombatReference*> _pveRefs;
    std::unordered_map<ObjectGuid, PvPCombatReference*> _pvpRefs;
    std::optional<ClockEnd> _clockEnd;

    friend struct CombatReference;
    friend struct PvPCombatReference;
};

#endif
