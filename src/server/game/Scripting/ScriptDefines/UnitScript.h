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

#ifndef SCRIPT_OBJECT_UNIT_SCRIPT_H_
#define SCRIPT_OBJECT_UNIT_SCRIPT_H_

#include "ScriptObject.h"
#include "SharedDefines.h"
#include <vector>

enum UnitHook
{
    UNITHOOK_ON_HEAL,
    UNITHOOK_ON_DAMAGE,
    UNITHOOK_MODIFY_PERIODIC_DAMAGE_AURAS_TICK,
    UNITHOOK_MODIFY_MELEE_DAMAGE,
    UNITHOOK_MODIFY_SPELL_DAMAGE_TAKEN,
    UNITHOOK_MODIFY_HEAL_RECEIVED,
    UNITHOOK_ON_BEFORE_ROLL_MELEE_OUTCOME_AGAINST,
    UNITHOOK_ON_AURA_APPLY,
    UNITHOOK_ON_AURA_REMOVE,
    UNITHOOK_IF_NORMAL_REACTION,
    UNITHOOK_CAN_SET_PHASE_MASK,
    UNITHOOK_IS_CUSTOM_BUILD_VALUES_UPDATE,
    UNITHOOK_SHOULD_TRACK_VALUES_UPDATE_POS_BY_INDEX,
    UNITHOOK_ON_PATCH_VALUES_UPDATE,
    UNITHOOK_ON_UNIT_UPDATE,
    UNITHOOK_ON_DISPLAYID_CHANGE,
    UNITHOOK_ON_UNIT_ENTER_EVADE_MODE,
    UNITHOOK_ON_UNIT_ENTER_COMBAT,
    UNITHOOK_ON_UNIT_EXIT_COMBAT,
    UNITHOOK_ON_UNIT_DEATH,
    UNITHOOK_ON_UNIT_SET_SHAPESHIFT_FORM,
    UNITHOOK_ON_DAMAGE_TAKEN,
    UNITHOOK_ON_ARC_LANDING,
    UNITHOOK_ON_ARC_TAKEOFF,
    UNITHOOK_ON_GLIDE,
    UNITHOOK_END
};

enum ReputationRank : uint8;
class ByteBuffer;
struct BuildValuesCachePosPointers;

namespace Acore::JumpArc
{
struct Answer;
struct FlightLanding;
struct Point;
}

class UnitScript : public ScriptObject
{
protected:
    UnitScript(char const* name, bool addToScripts = true, std::vector<uint16> enabledHooks = std::vector<uint16>());

public:
    // Called when a unit deals healing to another unit
    virtual void OnHeal(Unit* /*healer*/, Unit* /*reciever*/, uint32& /*gain*/) { }

    // Called when a unit deals damage to another unit
    virtual void OnDamage(Unit* /*attacker*/, Unit* /*victim*/, uint32& /*damage*/) { }

    // Called when DoT's Tick Damage is being Dealt
    // Attacker can be nullptr if he is despawned while the aura still exists on target
    virtual void ModifyPeriodicDamageAurasTick(Unit* /*target*/, Unit* /*attacker*/, uint32& /*damage*/, SpellInfo const* /*spellInfo*/) { }

    // Called when Melee Damage is being Dealt
    virtual void ModifyMeleeDamage(Unit* /*target*/, Unit* /*attacker*/, uint32& /*damage*/) { }

    // Called when Spell Damage is being Dealt
    virtual void ModifySpellDamageTaken(Unit* /*target*/, Unit* /*attacker*/, int32& /*damage*/, SpellInfo const* /*spellInfo*/) { }

    // Called when Heal is Recieved
    virtual void ModifyHealReceived(Unit* /*target*/, Unit* /*healer*/, uint32& /*heal*/, SpellInfo const* /*spellInfo*/) { }

    //Called when Damage is Dealt
    virtual uint32 DealDamage(Unit* /*AttackerUnit*/, Unit* /*pVictim*/, uint32 damage, DamageEffectType /*damagetype*/) { return damage; }

    virtual void OnBeforeRollMeleeOutcomeAgainst(Unit const* /*attacker*/, Unit const* /*victim*/, WeaponAttackType /*attType*/, int32& /*attackerMaxSkillValueForLevel*/, int32& /*victimMaxSkillValueForLevel*/, int32& /*attackerWeaponSkill*/, int32& /*victimDefenseSkill*/, int32& /*crit_chance*/, int32& /*miss_chance*/, int32& /*dodge_chance*/, int32& /*parry_chance*/, int32& /*block_chance*/ ) {   };

    virtual void OnAuraApply(Unit* /*unit*/, Aura* /*aura*/) { }

    virtual void OnAuraRemove(Unit* /*unit*/, AuraApplication* /*aurApp*/, AuraRemoveMode /*mode*/) { }

    [[nodiscard]] virtual bool IfNormalReaction(Unit const* /*unit*/, Unit const* /*target*/, ReputationRank& /*repRank*/) { return true; }

    [[nodiscard]] virtual bool CanSetPhaseMask(Unit const* /*unit*/, uint32 /*newPhaseMask*/, bool /*update*/) { return true; }

    [[nodiscard]] virtual bool IsCustomBuildValuesUpdate(Unit const* /*unit*/, uint8 /*updateType*/, ByteBuffer& /*fieldBuffer*/, Player const* /*target*/, uint16 /*index*/) { return false; }

    [[nodiscard]] virtual bool ShouldTrackValuesUpdatePosByIndex(Unit const* /*unit*/, uint8 /*updateType*/, uint16 /*index*/) { return false; }

    virtual void OnPatchValuesUpdate(Unit const* /*unit*/, ByteBuffer& /*valuesUpdateBuf*/, BuildValuesCachePosPointers& /*posPointers*/, Player* /*target*/) { }

    /**
     * @brief This hook runs in Unit::Update
     *
     * @param unit Contains information about the Unit
     * @param diff Contains information about the diff time
     */
    virtual void OnUnitUpdate(Unit* /*unit*/, uint32 /*diff*/) { }

    virtual void OnDisplayIdChange(Unit* /*unit*/, uint32 /*displayId*/) { }

    virtual void OnUnitEnterEvadeMode(Unit* /*unit*/, uint8 /*evadeReason*/) { }
    virtual void OnUnitEnterCombat(Unit* /*unit*/, Unit* /*victim*/) { }
    virtual void OnUnitExitCombat(Unit* /*unit*/) { }
    virtual void OnUnitDeath(Unit* /*unit*/, Unit* /*killer*/) { }
    virtual void OnUnitSetShapeshiftForm(Unit* /*unit*/, uint8 /*form*/) { }

    /**
     * @brief This hook runs in Unit::DealDamage after OnDamage, also when an absorb took the whole hit
     *
     * @param attacker Can be nullptr
     * @param victim The unit that takes the damage; its health is the health before it
     * @param damage The damage after OnDamage, without the absorbed part
     * @param absorbed The part of the hit the victim's absorbs took
     * @param schoolMask The hit's schools
     * @param damageType The hit's type
     */
    virtual void OnDamageTaken(Unit* /*attacker*/, Unit* /*victim*/, uint32 /*damage*/, uint32 /*absorbed*/, SpellSchoolMask /*schoolMask*/, DamageEffectType /*damageType*/) { }

    /**
     * @brief This hook runs when a unit's airborne move (MotionMaster::MoveArc) ends on floor, in water or in the void,
     * after the fall was paid. Not when a teleport or another move takes its place
     *
     * @param unit It may be dead, and is where it landed
     * @param landing Where it ended, the kind of flight and its time in the air (JumpFlight.h)
     * @param damage The health the landing took
     */
    virtual void OnUnitArcLanding(Unit* /*unit*/, Acore::JumpArc::FlightLanding const& /*landing*/, uint32 /*damage*/) { }

    /**
     * @brief This hook runs when a unit on its way leaves for an arc: over an off-mesh connection, or the near move's.
     * Not for an arc that something else orders with MotionMaster::MoveArc. It must not move the unit
     *
     * @param unit It still stands at the take-off
     * @param answer The arc, its time in the air and the damage it foretells (JumpAsk.h)
     * @param asker Who wanted it: "connection" or "near" (JumpProbe.h)
     */
    virtual void OnUnitArcTakeoff(Unit* /*unit*/, Acore::JumpArc::Answer const& /*answer*/, char const* /*asker*/) { }

    /**
     * @brief This hook runs when a bot, or a creature of a bot, is ordered over an off-mesh connection in a straight
     * line through the air, where an arc would belong. An order repeated before the connection tells it again. It must
     * not move the unit
     *
     * @param unit It may still be on its way to the connection
     * @param from The connection's start
     * @param to Its far end
     * @param why Why no arc is flown: no_arc, elsewhere or what blocks it (JumpCrossing.h), or the move that never
     * flies one: own_search (MoveSplineInit::MoveTo), controlled, fear, charge
     */
    virtual void OnUnitGlide(Unit* /*unit*/, Acore::JumpArc::Point const& /*from*/,
        Acore::JumpArc::Point const& /*to*/, char const* /*why*/) { }
};

#endif
