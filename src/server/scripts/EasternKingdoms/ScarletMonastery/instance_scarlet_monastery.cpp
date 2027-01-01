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

#include "CombatManager.h"
#include "InstanceMapScript.h"
#include "Log.h"
#include "MotionMaster.h"
#include "Player.h"
#include "scarletmonastery.h"
#include "ScriptedCreature.h"
#include "SmartAI.h"
#include "SpellMgr.h"
#include "SpellScript.h"
#include "SpellScriptLoader.h"

enum AshbringerEventMisc
{
    NPC_COMMANDER_MOGRAINE         = 3976,
    NPC_INQUISITOR_WHITEMANE       = 3977,
    NPC_SCARLET_SORCERER           = 4294,
    NPC_SCARLET_MYRIDON            = 4295,
    NPC_SCARLET_DEFENDER           = 4298,
    NPC_SCARLET_CHAPLAIN           = 4299,
    NPC_SCARLET_WIZARD             = 4300,
    NPC_SCARLET_CENTURION          = 4301,
    NPC_SCARLET_CHAMPION           = 4302,
    NPC_SCARLET_ABBOT              = 4303,
    NPC_SCARLET_MONK               = 4540,
    NPC_FAIRBANKS                  = 4542,
    NPC_HIGHLORD_MOGRAINE          = 16062,

    GO_CHAPEL_DOOR                 = 104591,
    GO_HIGH_INQUISITOR_DOOR        = 104600
};

enum AshbringerEventUnrelated
{
    //church
    NPC_RABBIT = 721,

    //cemetery
    NPC_INTERROGATOR_VISHAS = 3983,
    NPC_RAT = 4075,
    NPC_SCARLET_SENTRY = 4283,
    NPC_SCARLET_SCRYER = 4293,
    NPC_UNFETTERED_SPIRIT = 4308,
    NPC_SCARLET_TORTURER = 4306,
    NPC_ANGUISHED_DEAD = 6426,
    NPC_HAUNTING_PHANTASM = 6427,
    NPC_FALLON_CHAMPION = 6488,
    NPC_BLOODMAGE_THALNOS = 4543,
    NPC_SUFFERING_VICTIM = 6547,
};

enum DataTypes
{
    TYPE_MOGRAINE_AND_WHITE_EVENT = 1,
    TYPE_ASHBRINGER_EVENT         = 2,

    DATA_MOGRAINE                 = 3,
    DATA_WHITEMANE                = 4,
    DATA_DOOR_WHITEMANE           = 5,
    DATA_HORSEMAN_EVENT           = 6,
    DATA_VORREL                   = 7,
    DATA_ARCANIST_DOAN            = 8,
    DATA_DOOR_CHAPEL              = 9,

    GAMEOBJECT_PUMPKIN_SHRINE     = 10
};

enum MograineAndWhitemane
{
    SPELL_SCARLET_RESURRECTION    = 9232,

    POINT_MOGRAINE_AT_WHITEMANE   = 1   // the point id of Mograine's walk in his smart_scripts list 397601
};

float constexpr CATHEDRAL_PULL_RANGE = 80.0f; // Distance from the Cathedral doors to where Mograine is standing

class instance_scarlet_monastery : public InstanceMapScript
{
public:
    instance_scarlet_monastery() : InstanceMapScript("instance_scarlet_monastery", MAP_SCARLET_MONASTERY) {}

    InstanceScript* GetInstanceScript(InstanceMap* map) const override
    {
        return new instance_scarlet_monastery_InstanceMapScript(map);
    }

    struct instance_scarlet_monastery_InstanceMapScript : public InstanceScript
    {
        instance_scarlet_monastery_InstanceMapScript(Map* map) : InstanceScript(map)
        {
            SetHeaders(DataHeader);
        }

        void OnGameObjectCreate(GameObject* go) override
        {
            switch (go->GetEntry())
            {
                // case ENTRY_PUMPKIN_SHRINE: PumpkinShrineGUID = go->GetGUID(); break;
                case GO_HIGH_INQUISITOR_DOOR:
                    _doorHighInquisitorGUID = go->GetGUID();
                    break;
                case GO_CHAPEL_DOOR:
                    _doorChapelGUID = go->GetGUID();
                    break;
                default:
                    break;
            }
        }

        void OnCreatureCreate(Creature* creature) override
        {
            switch (creature->GetEntry())
            {
                //church
                case NPC_RABBIT:

                //cemetery
                case NPC_INTERROGATOR_VISHAS:
                case NPC_RAT:
                case NPC_SCARLET_SENTRY:
                case NPC_SCARLET_SCRYER:
                case NPC_UNFETTERED_SPIRIT:
                case NPC_SCARLET_TORTURER:
                case NPC_ANGUISHED_DEAD:
                case NPC_HAUNTING_PHANTASM:
                case NPC_FALLON_CHAMPION:
                case NPC_BLOODMAGE_THALNOS:
                case NPC_SUFFERING_VICTIM:
                    return;
                case NPC_COMMANDER_MOGRAINE:
                    _mograineGUID = creature->GetGUID();
                    break;
                case NPC_INQUISITOR_WHITEMANE:
                    _whitemaneGUID = creature->GetGUID();
                    break;
                default:
                    break;
            }

            _ashbringerNpcGUID.emplace(creature->GetGUID());
        }

        void SetData(uint32 type, uint32 data) override
        {
            switch (type)
            {
                case TYPE_MOGRAINE_AND_WHITE_EVENT:
                    if (data == IN_PROGRESS)
                    {
                        if (Creature* mograine = instance->GetCreature(_mograineGUID))
                        {
                            std::list<Creature*> creatureList;
                            GetCreatureListWithEntryInGrid(creatureList, mograine, NPC_SCARLET_MONK, CATHEDRAL_PULL_RANGE);
                            GetCreatureListWithEntryInGrid(creatureList, mograine, NPC_SCARLET_ABBOT, CATHEDRAL_PULL_RANGE);
                            GetCreatureListWithEntryInGrid(creatureList, mograine, NPC_SCARLET_CHAMPION, CATHEDRAL_PULL_RANGE);
                            GetCreatureListWithEntryInGrid(creatureList, mograine, NPC_SCARLET_CENTURION, CATHEDRAL_PULL_RANGE);
                            GetCreatureListWithEntryInGrid(creatureList, mograine, NPC_SCARLET_WIZARD, CATHEDRAL_PULL_RANGE);
                            GetCreatureListWithEntryInGrid(creatureList, mograine, NPC_SCARLET_CHAPLAIN, CATHEDRAL_PULL_RANGE);
                            for (std::list<Creature*>::iterator itr = creatureList.begin(); itr != creatureList.end(); ++itr)
                            {
                                if (Creature* creature = *itr)
                                    creature->AI()->AttackStart(mograine->GetVictim());
                            }
                        }
                        _encounter = IN_PROGRESS;
                    }
                    if (data == FAIL)
                    {
                        // Both may leave the map here and come back as new creatures: their next fight starts afresh
                        ResetRaise();

                        Creature* whitemane = instance->GetCreature(_whitemaneGUID);
                        if (!whitemane)
                            return;

                        Creature* mograine = instance->GetCreature(_mograineGUID);
                        if (!mograine)
                            return;

                        if (whitemane->IsAlive() && mograine->IsAlive())
                        {
                            // When Whitemane emerges from the main gate, Whitemane will stand next to Mograine's corpse and will not reset Whitemane
                            if (whitemane->IsEngaged()||whitemane->IsInEvadeMode())
                                whitemane->DespawnOnEvade(20s);

                            mograine->DespawnOnEvade(20s);
                            _encounter = NOT_STARTED;
                            return;
                        }

                        // Whitemane will not be able to fight Mograine again when he dies
                        if (!whitemane->IsAlive())
                        {
                            mograine->DespawnOrUnsummon();
                            _encounter = data;
                            return;
                        }

                        if (whitemane->IsAlive() && !mograine->IsAlive())
                        {
                            whitemane->DespawnOnEvade(20s);
                            _encounter = data;
                            return;
                        }

                        _encounter = data;
                    }
                    if (data == DONE)
                        _encounter = DONE;
                    break;
                case TYPE_ASHBRINGER_EVENT:
                    if (data == IN_PROGRESS)
                    {
                        // the ashbringer incident did not sniff out any data from whitemane
                        if (Creature* whitemane = instance->GetCreature(_whitemaneGUID))
                            if (whitemane->IsAlive() && !whitemane->IsEngaged())
                                whitemane->DespawnOrUnsummon();

                        if (GameObject* go = instance->GetGameObject(_doorChapelGUID))
                        {
                            go->SetGoState(GO_STATE_ACTIVE);
                            go->SetLootState(GO_ACTIVATED);
                            go->SetGameObjectFlag(GO_FLAG_IN_USE);
                        }

                        for (auto const& scarletCathedralNpcGuid : _ashbringerNpcGUID)
                            if (Creature* scarletNpc = instance->GetCreature(scarletCathedralNpcGuid))
                                if (scarletNpc->IsAlive() && !scarletNpc->IsEngaged())
                                    scarletNpc->SetFaction(FACTION_FRIENDLY);
                    }
                    _ashencounter = data;
                    break;
                case DATA_HORSEMAN_EVENT:
                    _encounter = data;
                    break;
                default:
                    break;
            }
        }

        // The smart_scripts of the two hand the fight over in timed lists with their evades disabled. The lists stop
        // where a cast is broken off or the combat ends, so what they should have brought about is made up for here.
        void Update(uint32 diff) override
        {
            InstanceScript::Update(diff);

            // Every update only until the raise is over: a cast can be broken off within a second
            _pairTimer += diff;
            if (_pairTimer < 1000 && (!_raiseStarted || _raiseOver))
                return;

            uint32 const elapsed = _pairTimer;
            _pairTimer = 0;

            Creature* mograine = instance->GetCreature(_mograineGUID);
            Creature* whitemane = instance->GetCreature(_whitemaneGUID);
            if (mograine && whitemane)
                UpdatePair(mograine, whitemane, elapsed);
        }

        ObjectGuid GetGuidData(uint32 type) const override
        {
            switch (type)
            {
                case DATA_MOGRAINE:
                    return _mograineGUID;
                case DATA_WHITEMANE:
                    return _whitemaneGUID;
                case DATA_DOOR_WHITEMANE:
                    return _doorHighInquisitorGUID;
                case DATA_DOOR_CHAPEL:
                    return _doorChapelGUID;
                default:
                    return ObjectGuid::Empty;
                    break;
            }
        }

        uint32 GetData(uint32 type) const override
        {
            switch (type)
            {
                case TYPE_MOGRAINE_AND_WHITE_EVENT:
                    return _encounter;
                    break;
                case DATA_HORSEMAN_EVENT:
                    return _encounter;
                    break;
                case TYPE_ASHBRINGER_EVENT:
                    return _ashencounter;
                    break;
                default:
                    return 0;
                    break;
            }
        }
    private:
        void UpdatePair(Creature* mograine, Creature* whitemane, uint32 elapsed)
        {
            // Not selectable from his fall until he has walked to her; the dead stand state ends when he is raised
            bool const down = mograine->IsAlive() && mograine->HasUnitFlag(UNIT_FLAG_NOT_SELECTABLE);
            bool const lies = down && mograine->getStandState() == UNIT_STAND_STATE_DEAD;

            if (!whitemane->IsAlive())
            {
                ResetRaise();
                if (lies)
                {
                    LogPair("she died while he lay, he dies too", mograine, whitemane);
                    mograine->RemoveUnitFlag(UNIT_FLAG_NOT_SELECTABLE);
                    Unit* killer = mograine->GetLootRecipient();
                    Unit::Kill(killer ? killer : mograine, mograine);
                    return;
                }
            }
            else if (whitemane->HealthBelowPct(51)) // her raise starts at 50, in whole percents
                _raiseStarted = true;

            bool const fought = mograine->GetCombatManager().HasPvECombatWithPlayers() ||
                whitemane->GetCombatManager().HasPvECombatWithPlayers();
            _unfoughtTimer = (down || _raiseStarted) && !fought ? _unfoughtTimer + elapsed : 0;
            if (_unfoughtTimer >= 3000)
            {
                LogPair("nobody fights them, reset", mograine, whitemane);
                ResetPair(mograine, whitemane);
                return;
            }

            _riseTimer = down && !lies ? _riseTimer + elapsed : 0;
            if (_riseTimer >= 15000)
            {
                LogPair("he stands but never reached her, his walk ends", mograine, whitemane);
                _riseTimer = 0;
                mograine->AI()->MovementInform(POINT_MOTION_TYPE, POINT_MOGRAINE_AT_WHITEMANE);
            }

            if (_raiseStarted)
                UpdateRaise(mograine, whitemane, lies, elapsed);
        }

        void UpdateRaise(Creature* mograine, Creature* whitemane, bool lies, uint32 elapsed)
        {
            _raiseTimer += elapsed;
            if (!_raiseOver)
            {
                if (whitemane->FindCurrentSpellBySpellId(SPELL_SCARLET_RESURRECTION))
                {
                    _raiseCastSeen = true;
                    return;
                }

                // Her list casts about 5 seconds after its start
                if (!_raiseCastSeen && _raiseTimer < 15000)
                    return;

                _raiseOver = true;
                _raiseTimer = 0;
            }

            // Raised by her spell he stands up after 1.5 seconds
            _lieTimer = lies ? _lieTimer + elapsed : 0;
            if (_lieTimer >= 3000)
            {
                LogPair("her raise is over and he lies, he rises", mograine, whitemane);
                _lieTimer = 0;
                mograine->SetFullHealth();
                mograine->AI()->SpellHit(whitemane, sSpellMgr->AssertSpellInfo(SPELL_SCARLET_RESURRECTION));
            }

            // Her own list ends her locks about 3 seconds after the cast
            if (_locksOff || _raiseTimer < 6000)
                return;

            _locksOff = true;
            if (SmartAI* ai = CAST_AI(SmartAI, whitemane->AI()))
            {
                ai->SetInvincibilityHpLevel(0);
                ai->SetEvadeDisabled(false);
            }

            if (_raiseCastSeen && !whitemane->HasReactState(REACT_PASSIVE))
                return;

            LogPair("her raise is over and she is still locked, she fights", mograine, whitemane);
            whitemane->SetReactState(REACT_AGGRESSIVE);
            if (Unit* target = whitemane->GetThreatMgr().GetAnyTarget())
                whitemane->AI()->AttackStart(target);
        }

        void ResetPair(Creature* mograine, Creature* whitemane)
        {
            ResetRaise();
            _unfoughtTimer = 0;
            if (!mograine->IsAlive() || !whitemane->IsAlive())
            {
                SetData(TYPE_MOGRAINE_AND_WHITE_EVENT, FAIL);
                return;
            }

            // FAIL leaves her standing when she is not engaged, and here her evade may be disabled
            whitemane->DespawnOnEvade(20s);
            mograine->DespawnOnEvade(20s);
            _encounter = NOT_STARTED;
        }

        void ResetRaise()
        {
            _raiseTimer = 0;
            _lieTimer = 0;
            _raiseStarted = false;
            _raiseCastSeen = false;
            _raiseOver = false;
            _locksOff = false;
        }

        void LogPair(char const* act, Creature* mograine, Creature* whitemane) const
        {
            LOG_INFO("scripts.scarletmonastery", "[sm-pair] instance {}: {} (he: alive {}, health {:.0f}%, stand "
                "state {}, fought {}; she: alive {}, health {:.0f}%, engaged {}, react state {}, fought {}; raise: started {}, "
                "cast seen {}, over {})", instance->GetInstanceId(), act, mograine->IsAlive(), mograine->GetHealthPct(),
                mograine->getStandState(), mograine->GetCombatManager().HasPvECombatWithPlayers(),
                whitemane->IsAlive(), whitemane->GetHealthPct(), whitemane->IsEngaged(),
                static_cast<uint32>(whitemane->GetReactState()),
                whitemane->GetCombatManager().HasPvECombatWithPlayers(), _raiseStarted, _raiseCastSeen, _raiseOver);
        }

        ObjectGuid _doorHighInquisitorGUID;
        ObjectGuid _doorChapelGUID;
        ObjectGuid _mograineGUID;
        ObjectGuid _whitemaneGUID;
        uint32 _encounter{};
        uint32 _ashencounter{};
        uint32 _pairTimer{};
        uint32 _unfoughtTimer{};
        uint32 _riseTimer{};
        uint32 _raiseTimer{};
        uint32 _lieTimer{};
        bool _raiseStarted{};
        bool _raiseCastSeen{};
        bool _raiseOver{};
        bool _locksOff{};
        GuidSet _ashbringerNpcGUID;
    };
};

enum AshbringerSpell
{
    SPELL_FORGIVENESS = 28697,
    SPELL_FORGIVENESS_IMPACTKIT = 317,
    SPELL_TRANSFORM_GHOST = 28443,
    SPELL_TRANSFORM_IMPACTKIT=500
};

// SPELL_FORGIVENESS               = 28697
class spell_forgiveness_dummy_visual : public SpellScript
{
    PrepareSpellScript(spell_forgiveness_dummy_visual);

    void HandleDummy(SpellEffIndex /*effIndex*/)
    {
        Unit* target = GetHitUnit();
        if (!target)
            return;

        target->SendPlaySpellVisual(SPELL_FORGIVENESS_IMPACTKIT);//SPELL_FORGIVENESS IMPACTKIT 317 SpellVisualEntry.ImpactKit can't be used

        //Delay death to prevent the death of the creature from interrupting the animation display
        target->m_Events.AddEventAtOffset([target]() -> void
            {
                target->KillSelf();
            }, 500ms);
    }

    void Register() override
    {
        OnEffectHitTarget += SpellEffectFn(spell_forgiveness_dummy_visual::HandleDummy, EFFECT_0, SPELL_EFFECT_DUMMY);
    }
};

// SPELL_TRANSFORM_GHOST           = 28443
class spell_transform_ghost_visual: public SpellScript
{
    PrepareSpellScript(spell_transform_ghost_visual);

    void HandleAfterHit()
    {
        Unit* target = GetHitUnit();
        if (!target)
            return;

        target->SendPlaySpellVisual(SPELL_TRANSFORM_IMPACTKIT); //SPELL_TRANSFORM_GHOST IMPACTKIT 500
    }

    void Register() override
    {
       AfterHit += SpellHitFn(spell_transform_ghost_visual::HandleAfterHit);
    }
};

void AddSC_instance_scarlet_monastery()
{
    new instance_scarlet_monastery();
    RegisterSpellScript(spell_forgiveness_dummy_visual);
    RegisterSpellScript(spell_transform_ghost_visual);
}
