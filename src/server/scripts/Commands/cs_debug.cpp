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

#include "ArenaTeamMgr.h"
#include "AuctionHouseMgr.h"
#include "Bag.h"
#include "BattlegroundMgr.h"
#include "CellImpl.h"
#include "Channel.h"
#include "ChannelMgr.h"
#include "CharacterCache.h"
#include "DatabaseEnv.h"
#include "Chat.h"
#include "ChunkPass.h"
#include "CommandScript.h"
#include "Corpse.h"
#include "DynamicObject.h"
#include "GameEventMgr.h"
#include "GameTime.h"
#include "GridNotifiersImpl.h"
#include "Group.h"
#include "GuildMgr.h"
#include "ItemTemplate.h"
#include "LFGMgr.h"
#include "Language.h"
#include "Log.h"
#include "LootMgr.h"
#include "M2Stores.h"
#include "MapMgr.h"
#include "ObjectAccessor.h"
#include "ObjectMgr.h"
#include "OutdoorPvP.h"
#include "OutdoorPvPMgr.h"
#include "Pet.h"
#include "PoolMgr.h"
#include "RBAC.h"
#include "RaceMgr.h"
#include "ReachAllowed.h"
#include "ReachCounter.h"
#include "ScriptMgr.h"
#include "ScriptedEscortAI.h"
#include "Spell.h"
#include "SpellAuraEffects.h"
#include "SpellAuras.h"
#include "SpellMgr.h"
#include "Transport.h"
#include "Warden.h"
#include "WorldPacket.h"
#include "WorldSession.h"
#include "WorldState.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <fstream>
#include <map>
#include <mutex>
#include <set>
#include <unordered_map>

using namespace Acore::ChatCommands;

// MC29: defined in ChunkPass.cpp; declared here alone so that ChunkPass.h stays as it is
namespace ChunkCrossMap
{
uint32 Total();
}

namespace
{
// MC19: what `debug reach creaturetele` started, by the player's raw guid, for `debug reach creaturecheck`. The
// creature's event fills it in on a map thread, so it is locked
struct CreatureTeleRecord
{
    ObjectGuid creature;
    float x = 0.0f;
    float y = 0.0f;
    std::array<uint32, 3> before{};  // ChunkPass::OutsideTotals before the event's call
    bool ran = false;                // the event ran
    bool inTask = false;             // ... inside a chunk task of the creature's map
    bool movedInTask = false;        // ... and the creature stood at the point when its call returned
    float arrived = -1.0f;           // its distance to the point at its next update (the serial step ran between)
};

std::mutex creatureTeleLock;
std::unordered_map<std::uint64_t, CreatureTeleRecord> creatureTeles;

// MC16: what `debug reach objectown` started, by the player's raw guid, for `debug reach objectcheck`. The creature's
// event fills it in on a map thread, so it is locked
struct ObjectOwnRecord
{
    ObjectGuid creature;
    ObjectGuid object;               // the game object the creature owns, placed beyond its reach
    std::array<uint32, 2> before{};  // ChunkPass::LookupTotals before the despawn
    bool ran = false;                // the event ran
    bool inTask = false;             // ... inside a chunk task of the creature's map
};

std::mutex objectOwnLock;
std::unordered_map<std::uint64_t, ObjectOwnRecord> objectOwns;

// MC16: ChunkPass::LookupTotals at the player's last `debug reach cutcheck <player> clear` (world thread only)
std::unordered_map<std::uint64_t, std::array<uint32, 2>> lookupsAtClear;

// MC16, objectown's game object: a scriptless spell focus (a forge), no encounter object
constexpr uint32 ObjectOwnEntry = 1685;

// MC23: what `debug reach zonesummon` started, by the player's raw guid, for `debug reach zonecheck`. The creature's
// event fills it in on a map thread, so it is locked
struct ZoneSummonRecord
{
    ObjectGuid creature;
    std::vector<ObjectGuid> summons;  // the creatures the event summoned beside it
    bool ran = false;                 // the event ran
    bool inTask = false;              // ... inside a chunk task of the creature's map
    int phase = -1;                   // ... of this phase
    uint8 slot = 0;                   // ... in this slot
};

std::mutex zoneSummonLock;
std::unordered_map<std::uint64_t, ZoneSummonRecord> zoneSummons;

// MC23, zonesummon's creatures: an invisible trigger (the chunk seeds' creature), no script of its own
constexpr uint32 ZoneSummonEntry = 12999;
constexpr uint32 ZoneSummonCount = 2;

// MC23: ChunkPass::EventSerialTotal at the player's last `debug reach eventclear` (world thread only)
std::unordered_map<std::uint64_t, uint32> eventSerialAtClear;

// MC20: by the target's raw guid, ChunkPass::FarOfferTotals at its `debug reach offerclear` and what the event of
// `faroffer`, `escortfail` or `worldevent` aimed at it did. The event fills it in on a map thread, so it is locked
struct FarOfferRecord
{
    std::array<uint32, 2> atClear{};  // the writes queued for the serial step, the far writes made in a task
    uint32 crossMapAtClear = 0;       // MC29: the writes handed to the world thread (ChunkCrossMap::Total)
    bool crossMap = false;            // MC29: faroffer's caster and target were on two maps
    bool ran = false;                 // the event ran
    bool inTask = false;              // ... inside a chunk task of its map
    int result = -1;                  // ... and its cast's SpellCastResult (escortfail: 0)
};

std::mutex farOfferLock;
std::unordered_map<std::uint64_t, FarOfferRecord> farOffers;

// MC20, faroffer's spells: Resurrection (rank 1, SPELL_EFFECT_RESURRECT) at the target's corpse and the summon a
// summoning portal casts, Ritual of Summoning 7720 (SPELL_EFFECT_SUMMON_PLAYER, the caster's selection). The meeting
// stone's 23598 has no summon effect: it only opens such a portal (TRIGGER_SPELL_2 to 59782, TRANS_DOOR). far-offers'
// gating summon case uses summoneffect, a test hook: the summon's own effect handler (Spell::HandleEffects, so
// Spell::EffectSummonPlayer and its far branch) called for the target without the spell's target selection
constexpr uint32 FarOfferResurrect = 2006;
constexpr uint32 FarOfferSummon = 7720;

void NoteFarOfferEvent(std::uint64_t target, bool inTask, int result)
{
    std::lock_guard<std::mutex> const guard(farOfferLock);
    FarOfferRecord& record = farOffers[target];
    record.ran = true;
    record.inTask = inTask;
    record.result = result;
}

// MC21: by the member's raw guid, what the kill of `debug reach farkill` left it. The kill's event fills it in on a
// map thread, so it is locked; so are the rewards the hook counts per player once a farkill has run
struct FarKillRecord
{
    bool ran = false;     // the event killed the creature
    bool inTask = false;  // ... inside a chunk task of its map
    uint32 rewards = 0;   // the KillRewarder rewards the member got from that kill (xp, reputation, kill credit)
    bool tap = false;     // the creature's loot recipient after the kill is the member
    float yards = -1.0f;  // the member's distance to the creature at the command (-1: off its map)
    std::string killer;   // the killer's name
};

std::mutex farKillLock;
std::unordered_map<std::uint64_t, FarKillRecord> farKills;
std::unordered_map<std::uint64_t, uint32> killRewards;
std::atomic<bool> killRewardsOn{false};

// MC21, the far-sight objects of `farkill`'s companion verbs: Far Sight's (DYNAMIC_OBJECT_FARSIGHT_FOCUS)
constexpr uint32 ViewpointSpell = 6196;

// MC21: counts each KillRewarder reward per player once a farkill test has run (one flag read otherwise)
class debug_kill_reward_playerscript : public PlayerScript
{
public:
    debug_kill_reward_playerscript()
        : PlayerScript("debug_kill_reward_playerscript", {PLAYERHOOK_ON_REWARD_KILL_REWARDER})
    {
    }

    void OnPlayerRewardKillRewarder(Player* player, KillRewarder* /*rewarder*/, bool /*isDungeon*/,
                                    float& /*rate*/) override
    {
        if (!killRewardsOn.load(std::memory_order_relaxed))
            return;

        std::lock_guard<std::mutex> const guard(farKillLock);
        ++killRewards[player->GetGUID().GetRawValue()];
    }
};

// MC23: the creature fighting the player: its victim, else the first creature attacking it
Creature* FightingCreature(Player* player)
{
    if (Creature* const victim = player->GetVictim() ? player->GetVictim()->ToCreature() : nullptr)
        return victim;
    for (Unit* const attacker : player->getAttackers())
        if (Creature* const attacking = attacker->ToCreature())
            return attacking;
    return nullptr;
}

// MC23 (review findings 1 and 2): `debug reach zonelocks`. For ZoneLocksSpan each update of the player, inside its
// task, makes ZoneLocksCalls rounds of the calls that once took two outdoor PvP locks in opposite orders: an area
// trigger and a dropped flag under the script's lock (the hand-in, a battle standard taken: every script's
// HandleDropFlag), then a leave and an enter of its zone (the manager's lock first). What each player's run did, by
// raw guid, filled on map threads
struct ZoneLocksRecord
{
    uint32 updates = 0;     // updates that ran rounds
    uint32 inTask = 0;      // ... inside a chunk task of the player's map
    uint32 overlapped = 0;  // ... while another player's update ran rounds (any map)
    bool done = false;
};

std::mutex zoneLocksLock;
std::unordered_map<std::uint64_t, ZoneLocksRecord> zoneLocks;
std::atomic<uint32> zoneLocksActive{0};
constexpr uint32 ZoneLocksCalls = 10;
constexpr std::chrono::seconds ZoneLocksSpan{6};

void ZoneLocksUpdate(Player* player, std::chrono::steady_clock::time_point end)
{
    OutdoorPvP* const script = player->GetOutdoorPvP();
    uint32 const zone = player->GetZoneId();
    bool const inTask = ChunkPass::TaskOn(*player->GetMap()) != nullptr;
    bool overlapped = zoneLocksActive.fetch_add(1) > 0;
    if (script)
        for (uint32 call = 0; call < ZoneLocksCalls; ++call)
        {
            {
                ZoneScriptGuard const scriptGuard(script);
                script->HandleAreaTrigger(player, 0);
                sOutdoorPvPMgr->HandleDropFlag(player, 0);
            }
            sOutdoorPvPMgr->HandlePlayerLeaveZone(player, zone);
            sOutdoorPvPMgr->HandlePlayerEnterZone(player, zone);
        }
    overlapped = zoneLocksActive.fetch_sub(1) > 1 || overlapped;

    bool const more = script && std::chrono::steady_clock::now() < end;
    {
        std::lock_guard<std::mutex> const guard(zoneLocksLock);
        ZoneLocksRecord& record = zoneLocks[player->GetGUID().GetRawValue()];
        ++record.updates;
        record.inTask += inTask ? 1 : 0;
        record.overlapped += overlapped ? 1 : 0;
        record.done = !more;
    }
    // The event belongs to the player and goes with it, so it may hold the player
    if (more)
        player->m_Events.AddEventAtOffset([player, end]() { ZoneLocksUpdate(player, end); }, Milliseconds(1));
}

// MC33: `debug reach chanlocks`. For ChanLocksSpan each update of the player, inside its task, makes ChanLocksCalls
// rounds on one custom channel all runs share: join, speak, leave; a member after the join and none after the leave,
// else the round counts wrong. A grouped player also sets a raid icon on itself, moves the group's looter to itself
// and takes a snapshot of its rolls (the group's roll lock). Before MC33 the channel's member map and the manager's
// channel map were written by several threads at once. What each player's run did, by raw guid, filled on map threads
struct ChanLocksRecord
{
    uint32 updates = 0;     // updates that ran rounds
    uint32 inTask = 0;      // ... inside a chunk task of the player's map
    uint32 overlapped = 0;  // ... while another player's update ran rounds (any map)
    uint32 wrong = 0;       // rounds whose member check failed
    bool grouped = false;
    bool done = false;
};

std::mutex chanLocksLock;
std::unordered_map<std::uint64_t, ChanLocksRecord> chanLocks;
std::atomic<uint32> chanLocksActive{0};
constexpr uint32 ChanLocksCalls = 10;
constexpr std::chrono::seconds ChanLocksSpan{6};
constexpr char const* ChanLocksChannel = "mc33locks";

void ChanLocksUpdate(Player* player, std::chrono::steady_clock::time_point end)
{
    bool const inTask = ChunkPass::TaskOn(*player->GetMap()) != nullptr;
    bool overlapped = chanLocksActive.fetch_add(1) > 0;
    ChannelMgr* const mgr = ChannelMgr::forTeam(player->GetTeamId());
    Channel* const channel = mgr ? mgr->GetJoinChannel(ChanLocksChannel, 0) : nullptr;
    Group* const group = player->GetGroup();
    ObjectGuid const me = player->GetGUID();
    uint32 wrong = 0;
    if (channel)
        for (uint32 call = 0; call < ChanLocksCalls; ++call)
        {
            channel->JoinChannel(player, "");
            wrong += channel->HasMember(me) ? 0 : 1;
            channel->Say(me, "mc33", LANG_UNIVERSAL);
            channel->LeaveChannel(player, true);
            wrong += channel->HasMember(me) ? 1 : 0;
            if (group)
            {
                group->SetTargetIcon(static_cast<uint8>(call % TARGETICONCOUNT), me, me);
                group->SetLooterGuid(me);
                wrong += group->GetLooterGuid() ? 0 : 1;
                [[maybe_unused]] std::vector<Group::RollSnapshot> const rolls = group->GetRollSnapshots();
            }
        }
    overlapped = chanLocksActive.fetch_sub(1) > 1 || overlapped;

    bool const more = channel && std::chrono::steady_clock::now() < end;
    {
        std::lock_guard<std::mutex> const guard(chanLocksLock);
        ChanLocksRecord& record = chanLocks[me.GetRawValue()];
        ++record.updates;
        record.inTask += inTask ? 1 : 0;
        record.overlapped += overlapped ? 1 : 0;
        record.wrong += wrong;
        record.grouped = group != nullptr;
        record.done = !more;
    }
    // The event belongs to the player and goes with it, so it may hold the player
    if (more)
        player->m_Events.AddEventAtOffset([player, end]() { ChanLocksUpdate(player, end); }, Milliseconds(1));
}

// MC34c: `debug reach rollseed`/`rollcheck`. The roll a seed opened on its player's group, by the player's raw guid.
// Console commands run on the world thread, the only one that reads or writes this map.
constexpr uint32 RollSeedCreature = 721;  // Rabbit: no loot of its own
constexpr std::chrono::seconds RollSeedTimer{55};  // a roll gone sooner was closed by votes, not by its 60 s timer
struct RollSeedRecord
{
    ObjectGuid item;
    std::chrono::steady_clock::time_point seeded;
};
std::unordered_map<uint64, RollSeedRecord> rollSeeds;
}  // namespace

class debug_commandscript : public CommandScript
{
public:
    debug_commandscript() : CommandScript("debug_commandscript") { }

    ChatCommandTable GetCommands() const override
    {
        static ChatCommandTable debugPlayCommandTable =
        {
            { "cinematic",      HandleDebugPlayCinematicCommand,       rbac::RBAC_PERM_COMMAND_DEBUG_COSMETIC, Console::No },
            { "movie",          HandleDebugPlayMovieCommand,           rbac::RBAC_PERM_COMMAND_DEBUG_COSMETIC, Console::No },
            { "sound",          HandleDebugPlaySoundCommand,           rbac::RBAC_PERM_COMMAND_DEBUG_COSMETIC, Console::No },
            { "music",          HandleDebugPlayMusicCommand,           rbac::RBAC_PERM_COMMAND_DEBUG_COSMETIC, Console::No },
            { "visual",         HandleDebugVisualCommand,              rbac::RBAC_PERM_COMMAND_DEBUG_COSMETIC, Console::No }
        };
        static ChatCommandTable debugSendCommandTable =
        {
            { "buyerror",       HandleDebugSendBuyErrorCommand,        rbac::RBAC_PERM_COMMAND_DEBUG_COSMETIC, Console::No },
            { "channelnotify",  HandleDebugSendChannelNotifyCommand,   rbac::RBAC_PERM_COMMAND_DEBUG_COSMETIC, Console::No },
            { "chatmessage",    HandleDebugSendChatMsgCommand,         rbac::RBAC_PERM_COMMAND_DEBUG_COSMETIC, Console::No },
            { "equiperror",     HandleDebugSendEquipErrorCommand,      rbac::RBAC_PERM_COMMAND_DEBUG_COSMETIC, Console::No },
            { "largepacket",    HandleDebugSendLargePacketCommand,     rbac::RBAC_PERM_COMMAND_DEBUG_COSMETIC, Console::No },
            { "opcode",         HandleDebugSendOpcodeCommand,          rbac::RBAC_PERM_COMMAND_DEBUG,          Console::No },
            { "qpartymsg",      HandleDebugSendQuestPartyMsgCommand,   rbac::RBAC_PERM_COMMAND_DEBUG_COSMETIC, Console::No },
            { "qinvalidmsg",    HandleDebugSendQuestInvalidMsgCommand, rbac::RBAC_PERM_COMMAND_DEBUG_COSMETIC, Console::No },
            { "sellerror",      HandleDebugSendSellErrorCommand,       rbac::RBAC_PERM_COMMAND_DEBUG_COSMETIC, Console::No },
            { "setphaseshift",  HandleDebugSendSetPhaseShiftCommand,   rbac::RBAC_PERM_COMMAND_DEBUG,          Console::No },
            { "spellfail",      HandleDebugSendSpellFailCommand,       rbac::RBAC_PERM_COMMAND_DEBUG_COSMETIC, Console::No }
        };
        static ChatCommandTable debugReachCellsCommandTable =
        {
            { "on",             HandleDebugReachCellsOnCommand,        rbac::RBAC_PERM_COMMAND_DEBUG,          Console::Yes},
            { "off",            HandleDebugReachCellsOffCommand,       rbac::RBAC_PERM_COMMAND_DEBUG,          Console::Yes}
        };
        static ChatCommandTable debugReachCensusCommandTable =
        {
            { "on",             HandleDebugReachCensusOnCommand,       rbac::RBAC_PERM_COMMAND_DEBUG,          Console::Yes},
            { "off",            HandleDebugReachCensusOffCommand,      rbac::RBAC_PERM_COMMAND_DEBUG,          Console::Yes},
            { "once",           HandleDebugReachCensusOnceCommand,     rbac::RBAC_PERM_COMMAND_DEBUG,          Console::Yes}
        };
        static ChatCommandTable debugReachCommandTable =
        {
            { "callers",        HandleDebugReachCallersCommand,        rbac::RBAC_PERM_COMMAND_DEBUG_INFO,     Console::Yes},
            { "cells",          debugReachCellsCommandTable },
            { "census",         debugReachCensusCommandTable },
            { "check",          HandleDebugReachCheckCommand,          rbac::RBAC_PERM_COMMAND_DEBUG_INFO,     Console::Yes},
            { "creaturecheck",  HandleDebugReachCreatureCheckCommand,  rbac::RBAC_PERM_COMMAND_DEBUG,          Console::Yes},
            { "creaturetele",   HandleDebugReachCreatureTeleCommand,   rbac::RBAC_PERM_COMMAND_DEBUG,          Console::Yes},
            { "cutcheck",       HandleDebugReachCutCheckCommand,       rbac::RBAC_PERM_COMMAND_DEBUG,          Console::Yes},
            { "dot",            HandleDebugReachDotCommand,            rbac::RBAC_PERM_COMMAND_DEBUG,          Console::Yes},
            { "duel",           HandleDebugReachDuelCommand,           rbac::RBAC_PERM_COMMAND_DEBUG,          Console::Yes},
            { "eventcheck",     HandleDebugReachEventCheckCommand,     rbac::RBAC_PERM_COMMAND_DEBUG,          Console::Yes},
            { "offerclear",     HandleDebugReachOfferClearCommand,     rbac::RBAC_PERM_COMMAND_DEBUG,          Console::Yes},
            { "faroffer",       HandleDebugReachFarOfferCommand,       rbac::RBAC_PERM_COMMAND_DEBUG,          Console::Yes},
            { "escortfail",     HandleDebugReachEscortFailCommand,     rbac::RBAC_PERM_COMMAND_DEBUG,          Console::Yes},
            { "offercheck",     HandleDebugReachOfferCheckCommand,     rbac::RBAC_PERM_COMMAND_DEBUG,          Console::Yes},
            { "worldevent",     HandleDebugReachWorldEventCommand,     rbac::RBAC_PERM_COMMAND_DEBUG,          Console::Yes},
            { "release",        HandleDebugReachReleaseCommand,        rbac::RBAC_PERM_COMMAND_DEBUG,          Console::Yes},
            { "eventclear",     HandleDebugReachEventClearCommand,     rbac::RBAC_PERM_COMMAND_DEBUG,          Console::Yes},
            { "ground",         HandleDebugReachGroundCommand,         rbac::RBAC_PERM_COMMAND_DEBUG,          Console::Yes},
            { "lookups",        HandleDebugReachLookupsCommand,        rbac::RBAC_PERM_COMMAND_DEBUG,          Console::Yes},
            { "objectcheck",    HandleDebugReachObjectCheckCommand,    rbac::RBAC_PERM_COMMAND_DEBUG,          Console::Yes},
            { "objectown",      HandleDebugReachObjectOwnCommand,      rbac::RBAC_PERM_COMMAND_DEBUG,          Console::Yes},
            { "reset",          HandleDebugReachResetCommand,          rbac::RBAC_PERM_COMMAND_DEBUG,          Console::Yes},
            { "seedlink",       HandleDebugReachSeedLinkCommand,       rbac::RBAC_PERM_COMMAND_DEBUG,          Console::Yes},
            { "shared",         HandleDebugReachSharedCommand,         rbac::RBAC_PERM_COMMAND_DEBUG,          Console::Yes},
            { "shift",          HandleDebugReachShiftCommand,          rbac::RBAC_PERM_COMMAND_DEBUG,          Console::Yes},
            { "test",           HandleDebugReachTestCommand,           rbac::RBAC_PERM_COMMAND_DEBUG,          Console::Yes},
            { "ticks",          HandleDebugReachTicksCommand,          rbac::RBAC_PERM_COMMAND_DEBUG,          Console::Yes},
            { "trade",          HandleDebugReachTradeCommand,          rbac::RBAC_PERM_COMMAND_DEBUG,          Console::Yes},
            { "zonecheck",      HandleDebugReachZoneCheckCommand,      rbac::RBAC_PERM_COMMAND_DEBUG,          Console::Yes},
            { "zonelocks",      HandleDebugReachZoneLocksCommand,      rbac::RBAC_PERM_COMMAND_DEBUG,          Console::Yes},
            { "chanlocks",      HandleDebugReachChanLocksCommand,      rbac::RBAC_PERM_COMMAND_DEBUG,          Console::Yes},
            { "rollseed",       HandleDebugReachRollSeedCommand,       rbac::RBAC_PERM_COMMAND_DEBUG,          Console::Yes},
            { "rollcheck",      HandleDebugReachRollCheckCommand,      rbac::RBAC_PERM_COMMAND_DEBUG,          Console::Yes},
            { "zonesummon",     HandleDebugReachZoneSummonCommand,     rbac::RBAC_PERM_COMMAND_DEBUG,          Console::Yes},
            { "farkill",        HandleDebugReachFarKillCommand,        rbac::RBAC_PERM_COMMAND_DEBUG,          Console::Yes},
            { "rewardcheck",    HandleDebugReachRewardCheckCommand,    rbac::RBAC_PERM_COMMAND_DEBUG,          Console::Yes},
            { "viewpoint",      HandleDebugReachViewpointCommand,      rbac::RBAC_PERM_COMMAND_DEBUG,          Console::Yes},
            { "seedcheck",      HandleDebugReachSeedCheckCommand,      rbac::RBAC_PERM_COMMAND_DEBUG,          Console::Yes}
        };
        static ChatCommandTable debugChunksTaskLogCommandTable =
        {
            { "on",             HandleDebugChunksTaskLogOnCommand,     rbac::RBAC_PERM_COMMAND_DEBUG,          Console::Yes},
            { "off",            HandleDebugChunksTaskLogOffCommand,    rbac::RBAC_PERM_COMMAND_DEBUG,          Console::Yes}
        };
        static ChatCommandTable debugChunksCommandTable =
        {
            { "status",         HandleDebugChunksStatusCommand,        rbac::RBAC_PERM_COMMAND_DEBUG_INFO,     Console::Yes},
            { "tasks",          HandleDebugChunksTasksCommand,         rbac::RBAC_PERM_COMMAND_DEBUG_INFO,     Console::Yes},
            { "handover",       HandleDebugChunksHandoverCommand,      rbac::RBAC_PERM_COMMAND_DEBUG,          Console::Yes},
            { "slots",          HandleDebugChunksSlotsCommand,         rbac::RBAC_PERM_COMMAND_DEBUG,          Console::Yes},
            { "seed",           HandleDebugChunksSeedCommand,          rbac::RBAC_PERM_COMMAND_DEBUG,          Console::Yes},
            { "tasklog",        debugChunksTaskLogCommandTable }
        };
        static ChatCommandTable debugCommandTable =
        {
            { "setbit",         HandleDebugSet32BitCommand,            rbac::RBAC_PERM_COMMAND_DEBUG,          Console::No },
            { "threat",         HandleDebugThreatListCommand,          rbac::RBAC_PERM_COMMAND_DEBUG_INFO,     Console::No },
            { "threatinfo",     HandleDebugThreatInfoCommand,          rbac::RBAC_PERM_COMMAND_DEBUG_INFO,     Console::No },
            { "combat",         HandleDebugCombatListCommand,          rbac::RBAC_PERM_COMMAND_DEBUG_INFO,     Console::No },
            { "hostile",        HandleDebugHostileRefListCommand,      rbac::RBAC_PERM_COMMAND_DEBUG_INFO,     Console::No },
            { "anim",           HandleDebugAnimCommand,                rbac::RBAC_PERM_COMMAND_DEBUG_COSMETIC, Console::No },
            { "arena",          HandleDebugArenaCommand,               rbac::RBAC_PERM_COMMAND_DEBUG,          Console::No },
            { "bg",             HandleDebugBattlegroundCommand,        rbac::RBAC_PERM_COMMAND_DEBUG,          Console::Yes},
            { "chunks",         debugChunksCommandTable },
            { "cooldown",       HandleDebugCooldownCommand,            rbac::RBAC_PERM_COMMAND_DEBUG,          Console::No },
            { "getitemstate",   HandleDebugGetItemStateCommand,        rbac::RBAC_PERM_COMMAND_DEBUG_INFO,     Console::No },
            { "lootrecipient",  HandleDebugGetLootRecipientCommand,    rbac::RBAC_PERM_COMMAND_DEBUG_INFO,     Console::No },
            { "getvalue",       HandleDebugGetValueCommand,            rbac::RBAC_PERM_COMMAND_DEBUG_INFO,     Console::No },
            { "getitemvalue",   HandleDebugGetItemValueCommand,        rbac::RBAC_PERM_COMMAND_DEBUG_INFO,     Console::No },
            { "Mod32Value",     HandleDebugMod32ValueCommand,          rbac::RBAC_PERM_COMMAND_DEBUG,          Console::No },
            { "play",           debugPlayCommandTable },
            { "reach",          debugReachCommandTable },
            { "send",           debugSendCommandTable },
            { "setaurastate",   HandleDebugSetAuraStateCommand,        rbac::RBAC_PERM_COMMAND_DEBUG,          Console::No },
            { "setitemvalue",   HandleDebugSetItemValueCommand,        rbac::RBAC_PERM_COMMAND_DEBUG,          Console::No },
            { "setvalue",       HandleDebugSetValueCommand,            rbac::RBAC_PERM_COMMAND_DEBUG,          Console::No },
            { "spawnvehicle",   HandleDebugSpawnVehicleCommand,        rbac::RBAC_PERM_COMMAND_DEBUG,          Console::No },
            { "setvid",         HandleDebugSetVehicleIdCommand,        rbac::RBAC_PERM_COMMAND_DEBUG,          Console::No },
            { "entervehicle",   HandleDebugEnterVehicleCommand,        rbac::RBAC_PERM_COMMAND_DEBUG,          Console::No },
            { "uws",            HandleDebugUpdateWorldStateCommand,    rbac::RBAC_PERM_COMMAND_DEBUG,          Console::No },
            { "update",         HandleDebugUpdateCommand,              rbac::RBAC_PERM_COMMAND_DEBUG,          Console::No },
            { "itemexpire",     HandleDebugItemExpireCommand,          rbac::RBAC_PERM_COMMAND_DEBUG,          Console::No },
            { "areatriggers",   HandleDebugAreaTriggersCommand,        rbac::RBAC_PERM_COMMAND_DEBUG_INFO,     Console::No },
            { "lfg",            HandleDebugDungeonFinderCommand,       rbac::RBAC_PERM_COMMAND_DEBUG,          Console::Yes},
            { "loot",           HandleDebugLootCommand,                rbac::RBAC_PERM_COMMAND_DEBUG_INFO,     Console::Yes},
            { "los",            HandleDebugLoSCommand,                 rbac::RBAC_PERM_COMMAND_DEBUG_INFO,     Console::No },
            { "moveflags",      HandleDebugMoveflagsCommand,           rbac::RBAC_PERM_COMMAND_DEBUG,          Console::No },
            { "unitstate",      HandleDebugUnitStateCommand,           rbac::RBAC_PERM_COMMAND_DEBUG,          Console::No },
            { "objectcount",    HandleDebugObjectCountCommand,         rbac::RBAC_PERM_COMMAND_DEBUG_INFO,     Console::Yes},
            { "dummy",          HandleDebugDummyCommand,               rbac::RBAC_PERM_COMMAND_DEBUG,          Console::No },
            { "mapdata",        HandleDebugMapDataCommand,             rbac::RBAC_PERM_COMMAND_DEBUG_INFO,     Console::No },
            { "boundary",       HandleDebugBoundaryCommand,            rbac::RBAC_PERM_COMMAND_DEBUG_COSMETIC, Console::No },
            { "visibilitydata", HandleDebugVisibilityDataCommand,      rbac::RBAC_PERM_COMMAND_DEBUG_INFO,     Console::No },
            { "factionchange",  HandleDebugFactionChangeCommand,       rbac::RBAC_PERM_COMMAND_DEBUG_INFO,     Console::Yes},
            { "zonestats",      HandleDebugZoneStatsCommand,           rbac::RBAC_PERM_COMMAND_DEBUG_INFO,     Console::Yes}
        };
        static ChatCommandTable commandTable =
        {
            { "debug", debugCommandTable },
            { "wpgps", HandleWPGPSCommand, rbac::RBAC_PERM_COMMAND_DEBUG_COSMETIC, Console::No }
        };
        return commandTable;
    }

    // cinematicId - ID from CinematicSequences.dbc
    static bool HandleDebugPlayCinematicCommand(ChatHandler* handler, uint32 cinematicId)
    {
        CinematicSequencesEntry const* cineSeq = sCinematicSequencesStore.LookupEntry(cinematicId);
        if (!cineSeq)
        {
            handler->SendErrorMessage(LANG_CINEMATIC_NOT_EXIST, cinematicId);
            return false;
        }

        // Dump camera locations
        if (std::vector<FlyByCamera> const* flyByCameras = GetFlyByCameras(cineSeq->cinematicCamera))
        {
            handler->PSendSysMessage("Waypoints for sequence {}, camera {}", cinematicId, cineSeq->cinematicCamera);
            uint32 count = 1;
            for (FlyByCamera const& cam : *flyByCameras)
            {
                handler->PSendSysMessage("{} - {}ms [{} ({} degrees)]", count, cam.timeStamp, cam.locations.ToString(), cam.locations.GetOrientation() * (180 / M_PI));
                ++count;
            }
            handler->PSendSysMessage("{} waypoints dumped", flyByCameras->size());
        }

        handler->GetPlayer()->GetCinematicMgr().StartCinematic(cinematicId);
        return true;
    }

    // movieId - ID from Movie.dbc
    static bool HandleDebugPlayMovieCommand(ChatHandler* handler, uint32 movieId)
    {
        if (!sMovieStore.LookupEntry(movieId))
        {
            handler->SendErrorMessage(LANG_MOVIE_NOT_EXIST, movieId);
            return false;
        }

        handler->GetPlayer()->SendMovieStart(movieId);
        return true;
    }

    // soundId - ID from SoundEntries.dbc
    static bool HandleDebugPlaySoundCommand(ChatHandler* handler, uint32 soundId)
    {
        if (!sSoundEntriesStore.LookupEntry(soundId))
        {
            handler->SendErrorMessage(LANG_SOUND_NOT_EXIST, soundId);
            return false;
        }

        Player* player = handler->GetPlayer();

        Unit* unit = handler->getSelectedUnit();
        if (!unit)
        {
            handler->SendErrorMessage(LANG_SELECT_CHAR_OR_CREATURE);
            return false;
        }

        if (player->GetTarget())
            unit->PlayDistanceSound(soundId, player);
        else
            unit->PlayDirectSound(soundId, player);

        handler->PSendSysMessage(LANG_YOU_HEAR_SOUND, soundId);
        return true;
    }

    // musicId - ID from SoundEntries.dbc
    static bool HandleDebugPlayMusicCommand(ChatHandler* handler, uint32 musicId)
    {
        if (!sSoundEntriesStore.LookupEntry(musicId))
        {
            handler->SendErrorMessage(LANG_SOUND_NOT_EXIST, musicId);
            return false;
        }

        Player* player = handler->GetPlayer();

        player->PlayDirectMusic(musicId, player);

        handler->PSendSysMessage(LANG_YOU_HEAR_SOUND, musicId);
        return true;
    }

    static bool HandleDebugVisualCommand(ChatHandler* handler, uint32 visualId)
    {
        if (!visualId)
        {
            handler->SendErrorMessage(LANG_BAD_VALUE);
            return false;
        }

        Player* player = handler->GetPlayer();
        Unit* target = handler->getSelectedUnit();

        if (!target)
        {
            player->SendPlaySpellVisual(visualId);
            return true;
        }

        player->SendPlaySpellImpact(target->GetGUID(), visualId);
        return true;
    }

    static bool HandleDebugSendSpellFailCommand(ChatHandler* handler, SpellCastResult result, Optional<uint32> failArg1, Optional<uint32> failArg2)
    {
        WorldPacket data(SMSG_CAST_FAILED, 5);
        data << uint8(0);
        data << uint32(133); // Spell "Fireball"
        data << uint8(result);

        if (failArg1 || failArg2)
        {
            data << uint32(failArg1.value_or(0));
        }

        if (failArg2)
        {
            data << uint32(*failArg2);
        }

        handler->GetSession()->SendPacket(&data);
        return true;
    }

    static bool HandleDebugSendEquipErrorCommand(ChatHandler* handler, InventoryResult error)
    {
        handler->GetPlayer()->SendEquipError(InventoryResult(error), nullptr, nullptr);
        return true;
    }

    static bool HandleDebugSendSellErrorCommand(ChatHandler* handler, SellResult error)
    {
        handler->GetPlayer()->SendSellError(SellResult(error), nullptr, ObjectGuid::Empty, 0);
        return true;
    }

    static bool HandleDebugSendBuyErrorCommand(ChatHandler* handler, BuyResult error)
    {
        handler->GetPlayer()->SendBuyError(BuyResult(error), nullptr, 0, 0);
        return true;
    }

    static bool HandleDebugSendOpcodeCommand(ChatHandler* handler)
    {
        Unit* unit = handler->getSelectedUnit();
        Player* player = nullptr;

        if (!unit || (!unit->IsPlayer()))
        {
            player = handler->GetSession()->GetPlayer();
        }
        else
        {
            player = unit->ToPlayer();
        }

        if (!unit)
        {
            unit = player;
        }

        std::ifstream ifs("opcode.txt");
        if (!ifs.is_open())
        {
            handler->SendErrorMessage(LANG_DEBUG_OPCODE_FILE_MISSING);
            return false;
        }

        // remove comments from file
        std::stringstream parsedStream;
        while (!ifs.eof())
        {
            char commentToken[2];
            ifs.get(commentToken[0]);
            if (commentToken[0] == '/' && !ifs.eof())
            {
                ifs.get(commentToken[1]);
                // /* comment
                if (commentToken[1] == '*')
                {
                    while (!ifs.eof())
                    {
                        ifs.get(commentToken[0]);
                        if (commentToken[0] == '*' && !ifs.eof())
                        {
                            ifs.get(commentToken[1]);
                            if (commentToken[1] == '/')
                                break;
                            else
                                ifs.putback(commentToken[1]);
                        }
                    }
                    continue;
                }
                // line comment
                else if (commentToken[1] == '/')
                {
                    std::string str;
                    getline(ifs, str);
                    continue;
                }
                // regular data
                else
                {
                    ifs.putback(commentToken[1]);
                }
            }

            parsedStream.put(commentToken[0]);
        }

        ifs.close();

        uint32 opcode;
        parsedStream >> opcode;

        WorldPacket data(opcode, 0);

        while (!parsedStream.eof())
        {
            std::string type;
            parsedStream >> type;

            if (type.empty())
                break;

            if (type == "uint8")
            {
                uint16 val1;
                parsedStream >> val1;
                data << uint8(val1);
            }
            else if (type == "uint16")
            {
                uint16 val2;
                parsedStream >> val2;
                data << val2;
            }
            else if (type == "uint32")
            {
                uint32 val3;
                parsedStream >> val3;
                data << val3;
            }
            else if (type == "uint64")
            {
                uint64 val4;
                parsedStream >> val4;
                data << val4;
            }
            else if (type == "float")
            {
                float val5;
                parsedStream >> val5;
                data << val5;
            }
            else if (type == "string")
            {
                std::string val6;
                parsedStream >> val6;
                data << val6;
            }
            else if (type == "appitsguid")
            {
                data << unit->GetPackGUID();
            }
            else if (type == "appmyguid")
            {
                data << player->GetPackGUID();
            }
            else if (type == "appgoguid")
            {
                GameObject* obj = handler->GetNearbyGameObject();
                if (!obj)
                {
                    handler->SendErrorMessage(LANG_COMMAND_OBJNOTFOUND, 0);
                    ifs.close();
                    return false;
                }
                data << obj->GetPackGUID();
            }
            else if (type == "goguid")
            {
                GameObject* obj = handler->GetNearbyGameObject();
                if (!obj)
                {
                    handler->SendErrorMessage(LANG_COMMAND_OBJNOTFOUND, 0);
                    ifs.close();
                    return false;
                }
                data << obj->GetGUID();
            }
            else if (type == "myguid")
            {
                data << player->GetGUID();
            }
            else if (type == "itsguid")
            {
                data << unit->GetGUID();
            }
            else if (type == "itspos")
            {
                data << unit->GetPositionX();
                data << unit->GetPositionY();
                data << unit->GetPositionZ();
            }
            else if (type == "mypos")
            {
                data << player->GetPositionX();
                data << player->GetPositionY();
                data << player->GetPositionZ();
            }
            else
            {
                LOG_ERROR("network.opcode", "Sending opcode that has unknown type '{}'", type);
                break;
            }
        }

        data.hexlike();
        player->SendDirectMessage(&data);
        handler->PSendSysMessage(LANG_COMMAND_OPCODESENT, data.GetOpcode(), unit->GetName());
        return true;
    }

    static bool HandleDebugUpdateWorldStateCommand(ChatHandler* handler, uint32 variable, uint32 value)
    {
        handler->GetPlayer()->SendUpdateWorldState(variable, value);
        return true;
    }

    static bool HandleDebugAreaTriggersCommand(ChatHandler* handler)
    {
        Player* player = handler->GetSession()->GetPlayer();
        if (!player->isDebugAreaTriggers)
        {
            handler->PSendSysMessage(LANG_DEBUG_AREATRIGGER_ON);
            player->isDebugAreaTriggers = true;
        }
        else
        {
            handler->PSendSysMessage(LANG_DEBUG_AREATRIGGER_OFF);
            player->isDebugAreaTriggers = false;
        }

        return true;
    }

    static bool HandleDebugSendChannelNotifyCommand(ChatHandler* handler, ChatNotify type)
    {
        WorldPacket data(SMSG_CHANNEL_NOTIFY, (1 + 10));
        data << type;
        data << "test";
        data << uint32(0);
        data << uint32(0);
        handler->GetSession()->SendPacket(&data);
        return true;
    }

    static bool HandleDebugSendChatMsgCommand(ChatHandler* handler, ChatMsg type)
    {
        WorldPacket data;
        ChatHandler::BuildChatPacket(data, type, LANG_UNIVERSAL, handler->GetPlayer(), handler->GetPlayer(), "testtest", 0, "chan");
        handler->GetSession()->SendPacket(&data);
        return true;
    }

    static bool HandleDebugSendQuestPartyMsgCommand(ChatHandler* handler, QuestShareMessages msg)
    {
        handler->GetPlayer()->SendPushToPartyResponse(handler->GetPlayer(), msg);
        return true;
    }

    static bool HandleDebugGetLootRecipientCommand(ChatHandler* handler)
    {
        Creature* target = handler->getSelectedCreature();
        if (!target)
            return false;

        handler->PSendSysMessage("Loot recipient for creature {} (GUID {}, SpawnID {}) is {}",
            target->GetName(), target->GetGUID().ToString(), target->GetSpawnId(),
            target->hasLootRecipient() ? (target->GetLootRecipient() ? target->GetLootRecipient()->GetName() : "offline") : "no loot recipient");
        return true;
    }

    static bool HandleDebugSendQuestInvalidMsgCommand(ChatHandler* handler, QuestFailedReason msg)
    {
        handler->GetPlayer()->SendCanTakeQuestResponse(msg);
        return true;
    }

    static bool HandleDebugGetItemStateCommand(ChatHandler* handler, std::string itemState)
    {
        ItemUpdateState state = ITEM_UNCHANGED;
        bool listQueue = false;
        bool checkAll = false;

        if (itemState == "unchanged")
            state = ITEM_UNCHANGED;
        else if (itemState == "changed")
            state = ITEM_CHANGED;
        else if (itemState == "new")
            state = ITEM_NEW;
        else if (itemState == "removed")
            state = ITEM_REMOVED;
        else if (itemState == "queue")
            listQueue = true;
        else if (itemState == "check_all")
            checkAll = true;
        else
            return false;

        Player* player = handler->getSelectedPlayer();
        if (!player)
            player = handler->GetPlayer();

        if (!listQueue && !checkAll)
        {
            itemState = "The player has the following " + itemState + " items: ";
            handler->SendSysMessage(itemState.c_str());
            for (uint8 i = PLAYER_SLOT_START; i < PLAYER_SLOT_END; ++i)
            {
                if (i >= BUYBACK_SLOT_START && i < BUYBACK_SLOT_END)
                    continue;

                if (Item* item = player->GetItemByPos(INVENTORY_SLOT_BAG_0, i))
                {
                    if (Bag* bag = item->ToBag())
                    {
                        for (uint8 j = 0; j < bag->GetBagSize(); ++j)
                            if (Item* item2 = bag->GetItemByPos(j))
                                if (item2->GetState() == state)
                                    handler->PSendSysMessage("bag: 255 slot: {} {} owner: {}", item2->GetSlot(), item2->GetGUID().ToString(), item2->GetOwnerGUID().ToString());
                    }
                    else if (item->GetState() == state)
                        handler->PSendSysMessage("bag: 255 slot: {} {} owner: {}", item->GetSlot(), item->GetGUID().ToString(), item->GetOwnerGUID().ToString());
                }
            }
        }

        if (listQueue)
        {
            auto const& updateQueue = player->GetItemUpdateQueue();

            for (auto const& item : updateQueue)
            {
                Bag* container = item->GetContainer();
                uint8 bagSlot = container ? container->GetSlot() : uint8(INVENTORY_SLOT_BAG_0);

                std::string st;
                switch (item->GetState())
                {
                case ITEM_UNCHANGED:
                    st = "unchanged";
                    break;
                case ITEM_CHANGED:
                    st = "changed";
                    break;
                case ITEM_NEW:
                    st = "new";
                    break;
                case ITEM_REMOVED:
                    st = "removed";
                    break;
                }

                handler->PSendSysMessage("bag: {} slot: {} guid: {} - state: {}", bagSlot, item->GetSlot(), item->GetGUID().ToString(), st);
            }

            if (updateQueue.empty())
                handler->PSendSysMessage("The player's updatequeue is empty");
        }

        if (checkAll)
        {
            bool error = false;
            auto const& updateQueue = player->GetItemUpdateQueue();
            for (uint8 i = PLAYER_SLOT_START; i < PLAYER_SLOT_END; ++i)
            {
                if (i >= BUYBACK_SLOT_START && i < BUYBACK_SLOT_END)
                    continue;

                Item* item = player->GetItemByPos(INVENTORY_SLOT_BAG_0, i);
                if (!item)
                    continue;

                if (item->GetSlot() != i)
                {
                    handler->PSendSysMessage("Item with slot {} and guid {} has an incorrect slot value: {}", i, item->GetGUID().ToString(), item->GetSlot());
                    error = true;
                    continue;
                }

                if (item->GetOwnerGUID() != player->GetGUID())
                {
                    handler->PSendSysMessage("The item with slot {} {} does have non-matching owner guid {} and {}!", item->GetSlot(), item->GetGUID().ToString(), item->GetOwnerGUID().ToString(), player->GetGUID().ToString());
                    error = true;
                    continue;
                }

                if (Bag* container = item->GetContainer())
                {
                    handler->PSendSysMessage("The item with slot {} {} has a container (slot: {}, {}) but shouldn't!", item->GetSlot(), item->GetGUID().ToString(), container->GetSlot(), container->GetGUID().ToString());
                    error = true;
                    continue;
                }

                if (item->IsInUpdateQueue())
                {
                    uint16 qp = item->GetQueuePos();
                    if (qp > updateQueue.size())
                    {
                        handler->PSendSysMessage("The item with slot {} and guid {} has its queuepos ({}) larger than the update queue size! ", item->GetSlot(), item->GetGUID().ToString(), qp);
                        error = true;
                        continue;
                    }

                    if (!updateQueue[qp])
                    {
                        handler->PSendSysMessage("The item with slot {} and guid {} has its queuepos ({}) pointing to NULL in the queue!", item->GetSlot(), item->GetGUID().ToString(), qp);
                        error = true;
                        continue;
                    }

                    if (updateQueue[qp] != item)
                    {
                        handler->PSendSysMessage("The item with slot {} and guid {} has a queuepos ({}) that points to another item in the queue (bag: {}, slot: {}, guid: {})", item->GetSlot(), item->GetGUID().ToString(), qp, updateQueue[qp]->GetBagSlot(), updateQueue[qp]->GetSlot(), updateQueue[qp]->GetGUID().ToString());
                        error = true;
                        continue;
                    }
                }
                else if (item->GetState() != ITEM_UNCHANGED)
                {
                    handler->PSendSysMessage("The item with slot {} and guid {} is not in queue but should be (state: {})!", item->GetSlot(), item->GetGUID().ToString(), item->GetState());
                    error = true;
                    continue;
                }

                if (Bag* bag = item->ToBag())
                {
                    for (uint8 j = 0; j < bag->GetBagSize(); ++j)
                    {
                        Item* item2 = bag->GetItemByPos(j);
                        if (!item2)
                            continue;

                        if (item2->GetSlot() != j)
                        {
                            handler->PSendSysMessage("The item in bag {} and slot {} (guid: {}) has an incorrect slot value: {}", bag->GetSlot(), j, item2->GetGUID().ToString(), item2->GetSlot());
                            error = true;
                            continue;
                        }

                        if (item2->GetOwnerGUID() != player->GetGUID())
                        {
                            handler->PSendSysMessage("The item in bag {} at slot {} and {}, the owner ({}) and the player ({}) don't match!", bag->GetSlot(), item2->GetSlot(), item2->GetGUID().ToString(), item2->GetOwnerGUID().ToString(), player->GetGUID().ToString());
                            error = true;
                            continue;
                        }

                        Bag* container = item2->GetContainer();
                        if (!container)
                        {
                            handler->PSendSysMessage("The item in bag {} at slot {} {} has no container!", bag->GetSlot(), item2->GetSlot(), item2->GetGUID().ToString());
                            error = true;
                            continue;
                        }

                        if (container != bag)
                        {
                            handler->PSendSysMessage("The item in bag {} at slot {} {} has a different container(slot {} {})!", bag->GetSlot(), item2->GetSlot(), item2->GetGUID().ToString(), container->GetSlot(), container->GetGUID().ToString());
                            error = true;
                            continue;
                        }

                        if (item2->IsInUpdateQueue())
                        {
                            uint16 qp = item2->GetQueuePos();
                            if (qp > updateQueue.size())
                            {
                                handler->PSendSysMessage("The item in bag {} at slot {} having guid {} has a queuepos ({}) larger than the update queue size! ", bag->GetSlot(), item2->GetSlot(), item2->GetGUID().ToString(), qp);
                                error = true;
                                continue;
                            }

                            if (!updateQueue[qp])
                            {
                                handler->PSendSysMessage("The item in bag {} at slot {} having guid {} has a queuepos ({}) that points to NULL in the queue!", bag->GetSlot(), item2->GetSlot(), item2->GetGUID().ToString(), qp);
                                error = true;
                                continue;
                            }

                            if (updateQueue[qp] != item2)
                            {
                                handler->PSendSysMessage("The item in bag {} at slot {} having guid {} has a queuepos ({}) that points to another item in the queue (bag: {}, slot: {}, guid: {})", bag->GetSlot(), item2->GetSlot(), item2->GetGUID().ToString(), qp, updateQueue[qp]->GetBagSlot(), updateQueue[qp]->GetSlot(), updateQueue[qp]->GetGUID().ToString());
                                error = true;
                                continue;
                            }
                        }
                        else if (item2->GetState() != ITEM_UNCHANGED)
                        {
                            handler->PSendSysMessage("The item in bag {} at slot {} having guid {} is not in queue but should be (state: {})!", bag->GetSlot(), item2->GetSlot(), item2->GetGUID().ToString(), item2->GetState());
                            error = true;
                            continue;
                        }
                    }
                }
            }

            uint32 index = 0;

            for (auto const& item : updateQueue)
            {
                index++;

                if (item->GetOwnerGUID() != player->GetGUID())
                {
                    handler->SendSysMessage(Acore::StringFormat("queue({}): For the item {}, the owner ({}) and the player ({}) don't match!", index, item->GetGUID().ToString(), item->GetOwnerGUID().ToString(), player->GetGUID().ToString()));
                    error = true;
                    continue;
                }

                if (item->GetQueuePos() != index)
                {
                    handler->SendSysMessage(Acore::StringFormat("queue({}): For the item {}, the queuepos doesn't match it's position in the queue!", index, item->GetGUID().ToString()));
                    error = true;
                    continue;
                }

                if (item->GetState() == ITEM_REMOVED)
                    continue;

                Item* test = player->GetItemByPos(item->GetBagSlot(), item->GetSlot());

                if (!test)
                {
                    handler->SendSysMessage(Acore::StringFormat("queue({}): The bag({}) and slot({}) values for {} are incorrect, the player doesn't have any item at that position!", index, item->GetBagSlot(), item->GetSlot(), item->GetGUID().ToString()));
                    error = true;
                    continue;
                }

                if (test != item)
                {
                    handler->SendSysMessage(Acore::StringFormat("queue({}): The bag({}) and slot({}) values for the {} are incorrect, {} is there instead!", index, item->GetBagSlot(), item->GetSlot(), item->GetGUID().ToString(), test->GetGUID().ToString()));
                    error = true;
                    continue;
                }
            }

            if (!error)
                handler->SendSysMessage("All OK!");
        }

        return true;
    }

    static bool HandleDebugDungeonFinderCommand(ChatHandler* /*handler*/)
    {
        sLFGMgr->ToggleTesting();
        return true;
    }

    static bool HandleDebugBattlegroundCommand(ChatHandler* /*handler*/)
    {
        sBattlegroundMgr->ToggleTesting();
        return true;
    }

    static bool HandleDebugCooldownCommand(ChatHandler* handler, uint32 spell_id, uint32 end_time, Optional<uint32> item_id)
    {
        Player* player = handler->GetPlayer();

        if (!player || !spell_id || !end_time)
            return false;

        if (!sSpellMgr->GetSpellInfo(spell_id))
            return false;

        if (!item_id)
            item_id = 0;
        else if (!sItemStore.LookupEntry(*item_id))
            return false;

        if (end_time < player->GetSpellCooldownDelay(spell_id))
            player->RemoveSpellCooldown(spell_id, true);

        player->AddSpellCooldown(spell_id, *item_id, end_time, true, false);

        WorldPacket data;
        player->BuildCooldownPacket(data, SPELL_COOLDOWN_FLAG_NONE, spell_id, end_time);
        player->SendDirectMessage(&data);

        return true;
    }

    static bool HandleDebugArenaCommand(ChatHandler* /*handler*/)
    {
        sBattlegroundMgr->ToggleArenaTesting();
        return true;
    }

    static bool HandleDebugThreatListCommand(ChatHandler* handler)
    {
        Unit* target = handler->getSelectedUnit();
        if (!target)
            target = handler->GetPlayer();

        ThreatManager& mgr = target->GetThreatMgr();
        if (!target->IsAlive())
        {
            handler->PSendSysMessage("{} ({}) is not alive.{}", target->GetName(), target->GetGUID().ToString(), target->IsEngaged() ? " (It is, however, engaged. Huh?)" : "");
            return true;
        }

        uint32 count = 0;
        auto const& threatenedByMe = target->GetThreatMgr().GetThreatenedByMeList();
        if (threatenedByMe.empty())
            handler->PSendSysMessage("{} ({}) does not threaten any units.", target->GetName(), target->GetGUID().ToString());
        else
        {
            handler->PSendSysMessage("List of units threatened by {} ({})", target->GetName(), target->GetGUID().ToString());
            for (auto const& pair : threatenedByMe)
            {
                Unit* unit = pair.second->GetOwner();
                handler->PSendSysMessage("   {}.   {}   ({}, SpawnID {})  - threat {}", ++count, unit->GetName(), unit->GetGUID().ToString(), unit->IsCreature() ? unit->ToCreature()->GetSpawnId() : 0, pair.second->GetThreat());
            }
            handler->SendSysMessage("End of threatened-by-me list.");
        }

        if (mgr.CanHaveThreatList())
        {
            if (!mgr.IsThreatListEmpty(true))
            {
                if (target->IsEngaged())
                    handler->PSendSysMessage("Threat list of {} ({}, SpawnID {}):", target->GetName(), target->GetGUID().ToString(), target->IsCreature() ? target->ToCreature()->GetSpawnId() : 0);
                else
                    handler->PSendSysMessage("{} ({}, SpawnID {}) is not engaged, but still has a threat list? Well, here it is:", target->GetName(), target->GetGUID().ToString(), target->IsCreature() ? target->ToCreature()->GetSpawnId() : 0);

                count = 0;
                Unit* fixateVictim = mgr.GetFixateTarget();
                for (ThreatReference const* ref : mgr.GetSortedThreatList())
                {
                    Unit* unit = ref->GetVictim();
                    char const* onlineStr;
                    switch (ref->GetOnlineState())
                    {
                        case ThreatReference::ONLINE_STATE_SUPPRESSED:
                            onlineStr = " [SUPPRESSED]";
                            break;
                        case ThreatReference::ONLINE_STATE_OFFLINE:
                            onlineStr = " [OFFLINE]";
                            break;
                        default:
                            onlineStr = "";
                    }
                    char const* tauntStr;
                    if (unit == fixateVictim)
                        tauntStr = " [FIXATE]";
                    else
                        switch (ref->GetTauntState())
                        {
                            case ThreatReference::TAUNT_STATE_TAUNT:
                                tauntStr = " [TAUNT]";
                                break;
                            case ThreatReference::TAUNT_STATE_DETAUNT:
                                tauntStr = " [DETAUNT]";
                                break;
                            default:
                                tauntStr = "";
                        }
                    handler->PSendSysMessage("   {}.   {}   ({})  - threat {}{}{}", ++count, unit->GetName(), unit->GetGUID().ToString(), ref->GetThreat(), tauntStr, onlineStr);
                }
                handler->SendSysMessage("End of threat list.");
            }
            else if (!target->IsEngaged())
                handler->PSendSysMessage("{} ({}, SpawnID {}) is not currently engaged.", target->GetName(), target->GetGUID().ToString(), target->IsCreature() ? target->ToCreature()->GetSpawnId() : 0);
            else
                handler->PSendSysMessage("{} ({}, SpawnID {}) seems to be engaged, but does not have a threat list??", target->GetName(), target->GetGUID().ToString(), target->IsCreature() ? target->ToCreature()->GetSpawnId() : 0);
        }
        else if (target->IsEngaged())
            handler->PSendSysMessage("{} ({}) is currently engaged. (This unit cannot have a threat list.)", target->GetName(), target->GetGUID().ToString());
        else
            handler->PSendSysMessage("{} ({}) is not currently engaged. (This unit cannot have a threat list.)", target->GetName(), target->GetGUID().ToString());

        return true;
    }

    static bool HandleDebugThreatInfoCommand(ChatHandler* handler)
    {
        Unit* target = handler->getSelectedUnit();
        if (!target)
        {
            handler->SendSysMessage(LANG_SELECT_CHAR_OR_CREATURE);
            handler->SetSentErrorMessage(true);
            return false;
        }

        handler->PSendSysMessage("Threat info for {} ({}):", target->GetName(), target->GetGUID().ToString());

        ThreatManager const& mgr = target->GetThreatMgr();

        // _singleSchoolModifiers
        {
            auto& mods = mgr._singleSchoolModifiers;
            handler->SendSysMessage(" - Single-school threat modifiers:");
            handler->PSendSysMessage(" |-- Physical: {:.2f}%", mods[SPELL_SCHOOL_NORMAL] * 100.0f);
            handler->PSendSysMessage(" |-- Holy    : {:.2f}%", mods[SPELL_SCHOOL_HOLY] * 100.0f);
            handler->PSendSysMessage(" |-- Fire    : {:.2f}%", mods[SPELL_SCHOOL_FIRE] * 100.0f);
            handler->PSendSysMessage(" |-- Nature  : {:.2f}%", mods[SPELL_SCHOOL_NATURE] * 100.0f);
            handler->PSendSysMessage(" |-- Frost   : {:.2f}%", mods[SPELL_SCHOOL_FROST] * 100.0f);
            handler->PSendSysMessage(" |-- Shadow  : {:.2f}%", mods[SPELL_SCHOOL_SHADOW] * 100.0f);
            handler->PSendSysMessage(" |-- Arcane  : {:.2f}%", mods[SPELL_SCHOOL_ARCANE] * 100.0f);
        }

        // _multiSchoolModifiers
        {
            auto& mods = mgr._multiSchoolModifiers;
            handler->PSendSysMessage(" - Multi-school threat modifiers ({} entries):", mods.size());
            for (auto const& pair : mods)
                handler->PSendSysMessage(" |-- Mask 0x{:x}: {:.2f}%", uint32(pair.first), pair.second * 100.0f);
        }

        // _redirectInfo
        {
            auto const& redirectInfo = mgr._redirectInfo;
            if (redirectInfo.empty())
                handler->SendSysMessage(" - No redirects being applied");
            else
            {
                handler->PSendSysMessage(" - {:02} redirects being applied:", redirectInfo.size());
                for (auto const& pair : redirectInfo)
                {
                    Unit* unit = ObjectAccessor::GetUnit(*target, pair.first);
                    handler->PSendSysMessage(" |-- {:02}% to {}", pair.second, unit ? unit->GetName() : pair.first.ToString());
                }
            }
        }

        // _redirectRegistry
        {
            auto const& redirectRegistry = mgr._redirectRegistry;
            if (redirectRegistry.empty())
                handler->SendSysMessage(" - No redirects are registered");
            else
            {
                handler->PSendSysMessage(" - {:02} spells may have redirects registered", redirectRegistry.size());
                for (auto const& outerPair : redirectRegistry)
                {
                    SpellInfo const* const spell = sSpellMgr->GetSpellInfo(outerPair.first);
                    handler->PSendSysMessage(" |-- #{:06} {} ({} entries):", outerPair.first, spell ? spell->SpellName[0] : "<unknown>", outerPair.second.size());
                    for (auto const& innerPair : outerPair.second)
                    {
                        Unit* unit = ObjectAccessor::GetUnit(*target, innerPair.first);
                        handler->PSendSysMessage("   |-- {:02}% to {}", innerPair.second, unit ? unit->GetName() : innerPair.first.ToString());
                    }
                }
            }
        }

        return true;
    }

    static bool HandleDebugCombatListCommand(ChatHandler* handler)
    {
        Unit* target = handler->getSelectedUnit();
        if (!target)
            target = handler->GetPlayer();

        handler->PSendSysMessage("Combat refs: (Combat state: {} | Manager state: {})", target->IsInCombat(), target->GetCombatManager().HasCombat());
        for (auto const& ref : target->GetCombatManager().GetPvPCombatRefs())
        {
            Unit* unit = ref.second->GetOther(target);
            handler->PSendSysMessage("[PvP] {} (SpawnID {})", unit->GetName(), unit->IsCreature() ? unit->ToCreature()->GetSpawnId() : 0);
        }
        for (auto const& ref : target->GetCombatManager().GetPvECombatRefs())
        {
            Unit* unit = ref.second->GetOther(target);
            handler->PSendSysMessage("[PvE] {} (SpawnID {})", unit->GetName(), unit->IsCreature() ? unit->ToCreature()->GetSpawnId() : 0);
        }
        return true;
    }

    static bool HandleDebugHostileRefListCommand(ChatHandler* handler)
    {
        Unit* target = handler->getSelectedUnit();
        if (!target)
            target = handler->GetSession()->GetPlayer();

        uint32 count = 0;

        handler->PSendSysMessage("Threatened by me list of {} ({})", target->GetName(), target->GetGUID().ToString());

        for (auto const& pair : target->GetThreatMgr().GetThreatenedByMeList())
        {
            ThreatReference const* ref = pair.second;
            Creature* owner = ref->GetOwner();
            if (owner)
            {
                std::string stateStr = "";
                if (ref->IsOffline())
                    stateStr = "[offline] ";
                else if (ref->IsSuppressed())
                    stateStr = "[suppressed] ";

                handler->PSendSysMessage("   {}.   {}{}   ({})  - threat {}", ++count, stateStr,
                    owner->GetName(), owner->GetGUID().ToString(), ref->GetThreat());
            }
            else
            {
                handler->PSendSysMessage("   {}.   No Owner  - threat {}", ++count, ref->GetThreat());
            }
        }

        handler->SendSysMessage("End of threatened by me list.");

        // Also show combat refs that may not appear in the threat list
        // (e.g. creatures without threat lists like triggers/environmental hazards)
        handler->PSendSysMessage("Combat refs (InCombat: {} | HasCombat: {})", target->IsInCombat(), target->GetCombatManager().HasCombat());
        for (auto const& ref : target->GetCombatManager().GetPvECombatRefs())
        {
            Unit* unit = ref.second->GetOther(target);
            handler->PSendSysMessage("   [PvE] {} ({}) Entry: {}", unit->GetName(), unit->GetGUID().ToString(),
                unit->IsCreature() ? unit->ToCreature()->GetEntry() : 0);
        }
        for (auto const& ref : target->GetCombatManager().GetPvPCombatRefs())
        {
            Unit* unit = ref.second->GetOther(target);
            handler->PSendSysMessage("   [PvP] {} ({})", unit->GetName(), unit->GetGUID().ToString());
        }

        return true;
    }

    static bool HandleDebugSetVehicleIdCommand(ChatHandler* handler, uint32 id)
    {
        Unit* target = handler->getSelectedUnit();
        if (!target || target->IsVehicle())
            return false;

        //target->SetVehicleId(id);
        handler->PSendSysMessage("Vehicle id set to {}", id);
        return true;
    }

    static bool HandleDebugEnterVehicleCommand(ChatHandler* handler, uint32 entry, Optional<int8> seatId)
    {
        Unit* target = handler->getSelectedUnit();
        if (!target || !target->IsVehicle())
            return false;

        if (!seatId)
            seatId = -1;

        if (!entry)
            handler->GetPlayer()->EnterVehicle(target, *seatId);
        else
        {
            Creature* passenger = nullptr;
            Acore::AllCreaturesOfEntryInRange check(handler->GetPlayer(), entry, 20.0f);
            Acore::CreatureSearcher<Acore::AllCreaturesOfEntryInRange> searcher(handler->GetPlayer(), passenger, check);
            Cell::VisitObjects(handler->GetPlayer(), searcher, 30.0f);

            if (!passenger || passenger == target)
                return false;

            passenger->EnterVehicle(target, *seatId);
        }

        handler->PSendSysMessage("Unit {} entered vehicle {:d}", entry, *seatId);
        return true;
    }

    static bool HandleDebugSpawnVehicleCommand(ChatHandler* handler, uint32 entry, Optional<uint32> id)
    {
        float x, y, z, o = handler->GetPlayer()->GetOrientation();
        handler->GetPlayer()->GetClosePoint(x, y, z, handler->GetPlayer()->GetCombatReach());

        if (!id)
            return handler->GetPlayer()->SummonCreature(entry, x, y, z, o) != nullptr;

        CreatureTemplate const* ci = sObjectMgr->GetCreatureTemplate(entry);

        if (!ci)
            return false;

        VehicleEntry const* ve = sVehicleStore.LookupEntry(*id);

        if (!ve)
            return false;

        Creature* v = new Creature();

        Map* map = handler->GetPlayer()->GetMap();

        if (!v->Create(map->GenerateLowGuid<HighGuid::Vehicle>(), map, handler->GetSession()->GetPlayer()->GetPhaseMask(), entry, *id, x, y, z, o))
        {
            delete v;
            return false;
        }

        map->AddToMap(v->ToCreature());

        return true;
    }

    static bool HandleDebugSendLargePacketCommand(ChatHandler* handler)
    {
        std::ostringstream ss;

        while (ss.str().size() < 128000)
            ss << "This is a dummy string to push the packet's size beyond 128000 bytes. ";

        handler->SendSysMessage(ss.str().c_str());
        return true;
    }

    static bool HandleDebugSendSetPhaseShiftCommand(ChatHandler* handler, uint32 phaseShift)
    {
        handler->GetSession()->SendSetPhaseShift(phaseShift);
        return true;
    }

    static bool HandleDebugGetItemValueCommand(ChatHandler* handler, ObjectGuid::LowType guid, uint32 index)
    {
        Item* i = handler->GetPlayer()->GetItemByGuid(ObjectGuid(HighGuid::Item, 0, guid));

        if (!i)
            return false;

        if (index >= i->GetValuesCount())
            return false;

        uint32 value = i->GetUInt32Value(index);

        handler->PSendSysMessage("Item {}: value at {} is {}", guid, index, value);

        return true;
    }

    static bool HandleDebugSetItemValueCommand(ChatHandler* handler, ObjectGuid::LowType guid, uint32 index, uint32 value)
    {
        Item* i = handler->GetPlayer()->GetItemByGuid(ObjectGuid(HighGuid::Item, 0, guid));

        if (!i)
            return false;

        if (index >= i->GetValuesCount())
            return false;

        i->SetUInt32Value(index, value);

        return true;
    }

    static bool HandleDebugItemExpireCommand(ChatHandler* handler, ObjectGuid::LowType guid)
    {
        Item* i = handler->GetPlayer()->GetItemByGuid(ObjectGuid(HighGuid::Item, guid));

        if (!i)
            return false;

        handler->GetPlayer()->DestroyItem(i->GetBagSlot(), i->GetSlot(), true);
        sScriptMgr->OnItemExpire(handler->GetPlayer(), i->GetTemplate());

        return true;
    }

    // Play emote animation
    static bool HandleDebugAnimCommand(ChatHandler* handler, Emote emote)
    {
        if (Unit* unit = handler->getSelectedUnit())
            unit->HandleEmoteCommand(emote);

        handler->PSendSysMessage("Playing emote {}", EnumUtils::ToConstant(emote));

        return true;
    }

    // Per continent (maps 0, 1, 530, 571) the MapUpdate.Chunks value its last pass read; other maps keep the list
    // order. A continent not loaded has no line
    static bool HandleDebugChunksStatusCommand(ChatHandler* handler)
    {
        std::vector<std::pair<uint32, std::string>> lines;
        sMapMgr->DoForAllMaps([&lines](Map* map)
        {
            if (ReachCounter::CountsMap(map))
                lines.emplace_back(map->GetId(), map->GetChunkStatus());
        });
        if (lines.empty())
        {
            handler->SendSysMessage("chunks status: no continent loaded");
            return true;
        }

        std::sort(lines.begin(), lines.end());
        for (std::pair<uint32, std::string> const& line : lines)
            handler->PSendSysMessage("chunks status: {}", line.second);
        return true;
    }

    // Per continent that has run in chunk order (maps 0, 1, 530, 571): its last chunked pass's tasks (MC.24), a total
    // line, then per chunk row "column:subjects/bot players/us"
    static bool HandleDebugChunksTasksCommand(ChatHandler* handler)
    {
        std::vector<std::pair<uint32, std::vector<std::string>>> maps;
        sMapMgr->DoForAllMaps(
            [&maps](Map* map)
            {
                if (ChunkPass const* pass = ReachCounter::CountsMap(map) ? ChunkPass::Of(*map) : nullptr)
                {
                    maps.emplace_back(map->GetId(), std::vector<std::string>());
                    pass->TaskLines(map->GetId(), maps.back().second);
                }
            });
        if (maps.empty())
        {
            handler->SendSysMessage("chunks tasks: no continent has run in chunk order");
            return true;
        }

        std::sort(maps.begin(), maps.end());
        for (std::pair<uint32, std::vector<std::string>> const& map : maps)
            for (std::string const& line : map.second)
                handler->PSendSysMessage("chunks tasks: {}", line);
        return true;
    }

    // Test only: "all" hands every relink and visibility refresh of a chunk task to the tail (L5), so the hand-over
    // runs on ordinary traffic; "area" is the rule (P-d, P-e). Not saved: a start is "area"
    static bool HandleDebugChunksHandoverCommand(ChatHandler* handler, std::string mode)
    {
        if (mode != "all" && mode != "area")
        {
            handler->SendSysMessage("chunks handover: all|area");
            return false;
        }

        ChunkPass::SetHandOverAll(mode == "all");
        handler->PSendSysMessage("chunks handover: {}", mode);
        return true;
    }

    // MC15b: while on, each continent appends the 20 chunked passes from each recheck pass on (every 30 s), one line
    // per task, to chunk-tasks.csv in the logs folder; the process's first write makes the file anew. Off, the start,
    // the file is not opened
    static bool HandleDebugChunksTaskLogOnCommand(ChatHandler* handler)
    {
        ChunkPass::SetTaskLog(true);
        handler->SendSysMessage("chunks tasklog: on");
        return true;
    }

    static bool HandleDebugChunksTaskLogOffCommand(ChatHandler* handler)
    {
        ChunkPass::SetTaskLog(false);
        handler->SendSysMessage("chunks tasklog: off");
        return true;
    }

    // Test only (MC12c): "slots N" (1 to 16) lets a phase's chunk tasks take the slots 0 to N - 1 in turn on one
    // thread, over MapUpdate.ChunkSlots; "slots 0" gives the choice back to the key. Each map reads it at its next
    // assign; ".debug chunks status" prints the slots of a continent's last pass. Not saved: a start is the key's
    static bool HandleDebugChunksSlotsCommand(ChatHandler* handler, Optional<uint32> slots)
    {
        if (slots)
        {
            if (*slots > Map::MaxChunkSlots)
            {
                handler->PSendSysMessage("chunks slots: 0 (the key) or 1 to {}", Map::MaxChunkSlots);
                return false;
            }

            ChunkPass::SetSlots(*slots);
        }

        uint32 const seam = ChunkPass::SlotsSeam();
        if (seam)
            handler->PSendSysMessage("chunks slots: {}", seam);
        else
            handler->SendSysMessage("chunks slots: MapUpdate.ChunkSlots");
        return true;
    }

    // Test only (MC10a, MC10b): "gridload <map> <gridX> <gridY>" (the grid as .gps prints it), "script <map>", "pool
    // <map>" or "spawn <map>" arms one action that the first task of the map's next chunk-order pass performs: it asks
    // for the grid, starts an immediate script, steps a pool or summons a creature beyond its widened area, which must
    // wait for the tail. Without arguments the last result, e.g. "gridload map 0 grid 30,40: queued in phase 1, applied
    // in the tail (task 3,2; grid loaded)"; until a pass reports, "armed ...". "store <map>" (MC12d) summons as spawn
    // does and reports whether the summoning task found it by guid, whether the store held it before the barrier and
    // after, and whether the phase's next task of another slot found it. "model <map>" (MC12g) replaces a game
    // object's collision model in a task and reports whether the tail freed the old one. "farlink <map>" (MC12h) links
    // a creature into a cell outside the task's widened area, "farsearch <map>" runs a grid search centred there; the
    // reach counter counts each once (count_chunk_cell_write_outside, count_chunk_search_outside). "navquery <map>"
    // (MC32) asks the nav query accessor twice in a task: one pointer, the thread's own, not the map's; "navshared
    // <map>" calculates a path made in the head while the accessor hands out the map's own query, which counts each
    // ask (count_chunk_phase_shared_nav_query): the path's re-take, then one ask. "farsight <map>" (MC21) puts a
    // far-sight object beside a task's first player and reports whether a later head listed it in the serial slice
    static bool HandleDebugChunksSeedCommand(ChatHandler* handler, Optional<std::string> kind, Optional<uint32> mapId,
                                             Optional<uint32> gridX, Optional<uint32> gridY)
    {
        if (!kind)
        {
            handler->PSendSysMessage("chunks seed: {}", ChunkPass::SeedResult());
            return true;
        }

        bool const gridLoad = *kind == "gridload";
        if (!mapId || (gridLoad && (!gridX || !gridY)) ||
            !ChunkPass::ArmSeed(*kind, *mapId, gridX.value_or(0), gridY.value_or(0)))
        {
            handler->SendSysMessage(
                "chunks seed: gridload <map> <gridX> <gridY> | script <map> | pool <map> | spawn <map> | "
                "bones <map> | store <map> | model <map> | farlink <map> | farsearch <map> | navquery <map> | "
                "navshared <map> | lookup <map> | farsight <map> | listlock <map>");
            return false;
        }

        handler->PSendSysMessage("chunks seed: {}", ChunkPass::SeedResult());
        return true;
    }

    // The far lookups counted under MapUpdate.ReachCounter, ranked by count; the whole table goes to the logs folder
    static bool HandleDebugReachCallersCommand(ChatHandler* handler)
    {
        for (std::string const& line : ReachCounter::Report(30, sLog->GetLogsDir() + "reach-callers.tsv"))
            handler->SendSysMessage(line);
        return true;
    }

    // MC28, the checker: the phases' far reaches under their keys, classified by the table of allowed places
    // (ReachAllowed.cpp); the whole list goes to logs/reach-check.tsv, the last line counts the unlisted keys
    static bool HandleDebugReachCheckCommand(ChatHandler* handler)
    {
        for (std::string const& line : ReachCounter::CheckReport(sLog->GetLogsDir() + "reach-check.tsv"))
            handler->SendSysMessage(line);
        return true;
    }

    // MC28's seed of an unexplained far link: two summons beside two players at least 12 search cells apart, the
    // first holding a combo point on the second. Neither moves, so no cell change explains the far link and no drain
    // cuts it: the next census in a phase notes it and the recheck files unexplained_link:link_combo:creature. Only
    // at MapUpdate.Chunks 1 (one thread: the far link is a planted hazard). Called again: the link ends, the summons
    // go. With "fight" (MCL6) the first summon, made hostile, is put in combat with the far player past the far fight's
    // refusal (ChunkPass::SeedFarFight), and the second, hostile too, tries a fight with the near player unseeded:
    // that one is refused, and the planted one is cut in the serial step of the next pass (count_chunk_far_fight).
    // Called again it says whether the planted fight still stands
    static bool HandleDebugReachSeedLinkCommand(ChatHandler* handler, uint32 mapId, Optional<std::string> mode)
    {
        static ObjectGuid foe;
        static std::array<uint32, 2> fightsBefore{};
        // The chunk seeds' trigger creature (ChunkPass.cpp SeedCreature)
        static constexpr uint32 Trigger = 12999;
        static constexpr int Cells = 12;
        static constexpr uint32 Lasts = 10 * MINUTE * IN_MILLISECONDS;
        static ObjectGuid holder;
        static ObjectGuid target;
        static uint32 seededMap = 0;
        if (!holder.IsEmpty())
        {
            if (Map* const map = sMapMgr->FindBaseNonInstanceMap(seededMap))
            {
                if (!foe.IsEmpty())
                {
                    Creature const* const first = map->GetCreature(holder);
                    std::array<uint32, 2> const fights = ChunkPass::FarFightTotals();
                    handler->PSendSysMessage(
                        "reach seedlink fight: the planted fight {}; far fights +{}, written in a "
                        "task +{}",
                        first && first->GetCombatManager().IsInCombatWith(foe) ? "still stands" : "is gone",
                        fights[0] - fightsBefore[0], fights[1] - fightsBefore[1]);
                    foe.Clear();
                }
                if (Creature* const first = map->GetCreature(holder))
                {
                    first->ClearComboPoints();
                    first->DespawnOrUnsummon();
                }
                if (Creature* const second = map->GetCreature(target))
                    second->DespawnOrUnsummon();
            }
            handler->PSendSysMessage("reach seedlink: map {} cleared", seededMap);
            holder.Clear();
            target.Clear();
            return true;
        }

        Map* const map = sMapMgr->FindBaseNonInstanceMap(mapId);
        if (!map || !ReachCounter::CountsMap(map) || sWorld->getIntConfig(CONFIG_MAP_UPDATE_CHUNKS) != 1)
        {
            handler->SendErrorMessage("reach seedlink: a continent's map id, at MapUpdate.Chunks 1");
            return false;
        }

        auto const cellOf = [](WorldObject const* object)
        { return Acore::ComputeCellCoord(object->GetPositionX(), object->GetPositionY()); };
        Player* here = nullptr;
        Player* there = nullptr;
        for (auto const& reference : map->GetPlayers())
        {
            Player* const player = reference.GetSource();
            if (!player || !player->IsInWorld() || player->FindMap() != map || !player->IsAlive() ||
                player->IsInFlight() || player->GetTransport())
                continue;

            if (!here)
            {
                here = player;
                continue;
            }

            CellCoord const a = cellOf(here);
            CellCoord const b = cellOf(player);
            int const apart = std::max(std::abs(static_cast<int>(a.x_coord) - static_cast<int>(b.x_coord)),
                                       std::abs(static_cast<int>(a.y_coord) - static_cast<int>(b.y_coord)));
            if (apart >= Cells)
            {
                there = player;
                break;
            }
        }

        if (!there)
        {
            handler->SendErrorMessage("reach seedlink: no two players {} cells apart on map {}", Cells, mapId);
            return false;
        }

        auto const summon = [map](Player const* player)
        {
            return map->SummonCreature(
                Trigger, Position(player->GetPositionX() + 3.0f, player->GetPositionY(), player->GetPositionZ(), 0.0f),
                nullptr, Lasts);
        };
        TempSummon* const first = summon(here);
        TempSummon* const second = first ? summon(there) : nullptr;
        if (!second)
        {
            if (first)
                first->DespawnOrUnsummon();
            handler->SendErrorMessage("reach seedlink: the summons failed");
            return false;
        }

        holder = first->GetGUID();
        target = second->GetGUID();
        seededMap = mapId;
        if (mode && *mode == "fight")
        {
            fightsBefore = ChunkPass::FarFightTotals();
            first->SetFaction(FACTION_MONSTER);
            second->SetFaction(FACTION_MONSTER);
            ChunkPass::SeedFarFight(true);
            bool const planted = first->GetCombatManager().SetInCombatWith(there);
            ChunkPass::SeedFarFight(false);
            bool const refused = !second->GetCombatManager().SetInCombatWith(here);
            foe = planted ? there->GetGUID() : ObjectGuid::Empty;
            handler->PSendSysMessage(
                "reach seedlink fight map {}: {} in combat with {} at {:.0f} yd: {}; a new fight "
                "of {} with {} at {:.0f} yd refused: {}; expect the planted one gone after a pass",
                mapId, holder.ToString(), there->GetGUID().ToString(), first->GetExactDist2d(there),
                planted ? "planted" : "NOT planted", target.ToString(), here->GetGUID().ToString(),
                second->GetExactDist2d(here), refused ? "yes" : "NO");
            return planted && refused;
        }

        first->AddComboPoints(second, 1);
        CellCoord const a = cellOf(first);
        CellCoord const b = cellOf(second);
        handler->PSendSysMessage(
            "reach seedlink map {}: {} (cell {},{}) holds a combo point on {} (cell {},{}), {:.0f} "
            "yd; expect unexplained_link:link_combo:creature after a census in a phase",
            mapId, holder.ToString(), a.x_coord, a.y_coord, target.ToString(), b.x_coord, b.y_coord,
            first->GetExactDist2d(second));
        return true;
    }

    static bool HandleDebugReachResetCommand(ChatHandler* handler)
    {
        ReachCounter::Reset();
        handler->SendSysMessage("reach: table cleared");
        return true;
    }

    // One lookup of the target by the subject as its update would make it: on a continent the counter files it as
    // a far hit when both are on the same map, their search cells more than ReachCells apart in x or in y, and
    // MapUpdate.ReachCounter is on
    static bool HandleDebugReachTestCommand(ChatHandler* handler, PlayerIdentifier subjectId, PlayerIdentifier targetId)
    {
        Player* subject = subjectId.GetConnectedPlayer();
        Player* target = targetId.GetConnectedPlayer();
        if (!subject || !target || !subject->IsInWorld() || !target->IsInWorld())
        {
            handler->SendErrorMessage("reach test: both players must be online and in the world");
            return false;
        }

        Map const* map = subject->GetMap();
        bool const sameMap = target->FindMap() == map;
        float const distance = std::hypot(target->GetPositionX() - subject->GetPositionX(),
                                          target->GetPositionY() - subject->GetPositionY());
        CellCoord const from = Acore::ComputeCellCoord(subject->GetPositionX(), subject->GetPositionY());
        CellCoord const to = Acore::ComputeCellCoord(target->GetPositionX(), target->GetPositionY());
        bool const expected = ReachCounter::Enabled() && ReachCounter::CountsMap(map) && sameMap &&
                              ReachCounter::Far(*subject, *target);
        std::uint64_t counted = 0;
        {
            ReachCounter::TaskScope task(map);
            ReachCounter::Scope scope(subject);
            ObjectAccessor::GetPlayer(*subject, target->GetGUID());
            counted = ReachCounter::TaskFarHits();
        }
        handler->PSendSysMessage("reach test: {} -> {} map {} same map {} flat {:.1f} yd cells {},{} -> {},{} "
                                 "counter {} expected +{} counted +{}", subject->GetName(), target->GetName(),
                                 map->GetId(), sameMap, distance, from.x_coord, from.y_coord, to.x_coord, to.y_coord,
                                 ReachCounter::Enabled() ? "on" : "off", expected ? 1 : 0, counted);
        return true;
    }

    // One low guid taken from the subject's map and one packet sent to the target, as the subject's update would:
    // on a continent shared_guid counts +1 (in scope too) and packet_far +1, far when both are on the same map with
    // their search cells more than ReachCells apart in x or in y; with MapUpdate.ReachCounter off nothing counts.
    // Burns one guid.
    static bool HandleDebugReachSharedCommand(ChatHandler* handler, PlayerIdentifier subjectId,
                                              PlayerIdentifier targetId)
    {
        Player* subject = subjectId.GetConnectedPlayer();
        Player* target = targetId.GetConnectedPlayer();
        if (!subject || !target || subject == target || !subject->IsInWorld() || !target->IsInWorld())
        {
            handler->SendErrorMessage("reach shared: two different players must be online and in the world");
            return false;
        }

        Map* map = subject->GetMap();
        bool const sameMap = target->FindMap() == map;
        float const distance = std::hypot(target->GetPositionX() - subject->GetPositionX(),
                                          target->GetPositionY() - subject->GetPositionY());
        CellCoord const from = Acore::ComputeCellCoord(subject->GetPositionX(), subject->GetPositionY());
        CellCoord const to = Acore::ComputeCellCoord(target->GetPositionX(), target->GetPositionY());
        bool const counts = ReachCounter::Enabled() && ReachCounter::CountsMap(map);
        bool const distant = counts && sameMap && ReachCounter::Far(*subject, *target);
        std::uint64_t guids = 0;
        std::uint64_t guidsInScope = 0;
        std::uint64_t packets = 0;
        std::uint64_t packetsFar = 0;
        {
            ReachCounter::TaskScope task(map);
            ReachCounter::Scope scope(subject);
            map->GenerateLowGuid<HighGuid::Unit>();
            // The client only refreshes its server time from it; bots ignore it
            WorldPacket data(SMSG_QUERY_TIME_RESPONSE, 4 + 4);
            data << uint32(GameTime::GetGameTime().count());
            data << uint32(0);
            target->GetSession()->SendPacket(&data);
            guids = ReachCounter::TaskShared(ReachCounter::SharedGuid, false);
            guidsInScope = ReachCounter::TaskShared(ReachCounter::SharedGuid, true);
            packets = ReachCounter::TaskPackets(false);
            packetsFar = ReachCounter::TaskPackets(true);
        }
        handler->PSendSysMessage("reach shared: {} -> {} map {} same map {} flat {:.1f} yd counter {} expected guid "
                                 "+{} in scope +{} packet +{} far +{} counted guid +{} in scope +{} packet +{} far +{} "
                                 "cells {},{} -> {},{}",
                                 subject->GetName(), target->GetName(), map->GetId(), sameMap, distance,
                                 ReachCounter::Enabled() ? "on" : "off", counts ? 1 : 0, counts ? 1 : 0, counts ? 1 : 0,
                                 distant ? 1 : 0, guids, guidsInScope, packets, packetsFar, from.x_coord, from.y_coord,
                                 to.x_coord, to.y_coord);
        return true;
    }

    // While on, each continent's sampled pass is timed per search cell and appended to chunk-times.csv in the logs
    // folder (it also needs MapUpdate.ReachCounter and the lightweight perf sample); off, the start, no time per
    // cell is taken and the file is not opened
    static bool HandleDebugReachCellsOnCommand(ChatHandler* handler)
    {
        ReachCounter::SetCells(true);
        handler->PSendSysMessage("reach cells: sample on (counter {})", ReachCounter::Enabled() ? "on" : "off");
        return true;
    }

    static bool HandleDebugReachCellsOffCommand(ChatHandler* handler)
    {
        ReachCounter::SetCells(false);
        handler->SendSysMessage("reach cells: sample off");
        return true;
    }

    // While on, every map pass on a continent takes the census of stored links, not only the sampled one
    static bool HandleDebugReachCensusOnCommand(ChatHandler* handler)
    {
        ReachCounter::SetCensus(true);
        handler->PSendSysMessage("reach census: every pass (counter {})", ReachCounter::Enabled() ? "on" : "off");
        return true;
    }

    static bool HandleDebugReachCensusOffCommand(ChatHandler* handler)
    {
        ReachCounter::SetCensus(false);
        handler->SendSysMessage("reach census: sampled pass only");
        return true;
    }

    // The census of each named player's stored links, now: one line per family seen, then the totals
    static bool HandleDebugReachCensusOnceCommand(ChatHandler* handler, PlayerIdentifier firstId,
                                                  Optional<PlayerIdentifier> secondId)
    {
        std::array<Player*, 2> const players = {firstId.GetConnectedPlayer(),
                                                secondId ? secondId->GetConnectedPlayer() : nullptr};
        if (!players[0] || !players[0]->IsInWorld() || (secondId && (!players[1] || !players[1]->IsInWorld())))
        {
            handler->SendErrorMessage("reach census: every named player must be online and in the world");
            return false;
        }

        for (Player* player : players)
        {
            if (!player)
                continue;

            ReachCounter::LinkTally tally;
            ReachCounter::Census(*player, ReachCounter::LinkAction::Count, tally);
            std::uint64_t seen = 0;
            std::uint64_t distant = 0;
            for (std::size_t family = 0; family < ReachCounter::LinkFamilyMax; ++family)
            {
                if (!tally.seen[family])
                    continue;
                char const* name = ReachCounter::LinkFamilyName(family);
                handler->PSendSysMessage("reach census: {} {} seen {} far {} farthest {:.1f} yd", player->GetName(),
                                         name ? name : "unnamed", tally.seen[family], tally.distant[family],
                                         tally.farthest[family]);
                seen += tally.seen[family];
                distant += tally.distant[family];
            }
            handler->PSendSysMessage("reach census: {} total map {} seen {} far {}", player->GetName(),
                                     player->GetMapId(), seen, distant);
        }
        return true;
    }

    // MC17a, a test's move for the cut of far links: a near teleport of the player on its map that keeps its fights
    // (TELE_TO_NOT_LEAVE_COMBAT, as a spell's teleport does) and its pet. MC19: with "leave" it leaves its fights as
    // a teleport without that flag does (Player::TeleportTo's CombatStop, its staying pet's too) and keeps its pet
    static bool HandleDebugReachShiftCommand(ChatHandler* handler, PlayerIdentifier id, float x, float y, float z,
                                             Optional<std::string> leave)
    {
        Player* player = id.GetConnectedPlayer();
        if (!player || !player->IsInWorld() || (leave && *leave != "leave"))
        {
            handler->SendErrorMessage("reach shift: an online player, x y z, then optionally leave");
            return false;
        }

        float const yards = player->GetExactDist2d(x, y);
        if (!player->TeleportTo(player->GetMapId(), x, y, z, player->GetOrientation(),
                                (leave ? 0 : TELE_TO_NOT_LEAVE_COMBAT) | TELE_TO_NOT_UNSUMMON_PET))
        {
            handler->SendErrorMessage("REACH shift {}: error, refused", player->GetName());
            return false;
        }

        handler->PSendSysMessage("REACH shift {}: ok, {:.0f} yd on map {}{}", player->GetName(), yards,
                                 player->GetMapId(), leave ? ", fights left" : "");
        return true;
    }

    // MC19, a test's teleport of a creature from inside a chunk task: the creature the player fights (its victim, else
    // a creature attacking it) gets an event in its own queue, which Creature::Update runs inside the creature's task,
    // calling NearTeleportTo to the point (a far point moves it in the pass's serial step). The event keeps the outside
    // totals before its call (ChunkPass::OutsideTotals) and whether it ran in a task and the creature moved there; a
    // second event at the creature's next update keeps its distance to the point then. The reach counter is switched
    // on for the outside counts. Reply "REACH creaturetele <name>: ok, <guid low>, <yd> yd"
    static bool HandleDebugReachCreatureTeleCommand(ChatHandler* handler, PlayerIdentifier id, float x, float y,
                                                    float z)
    {
        Player* player = id.GetConnectedPlayer();
        if (!player || !player->IsInWorld())
        {
            handler->SendErrorMessage("reach creaturetele: an online player, then x y z");
            return false;
        }

        Creature* creature = player->GetVictim() ? player->GetVictim()->ToCreature() : nullptr;
        if (!creature)
            for (Unit* const attacker : player->getAttackers())
                if (Creature* const attacking = attacker->ToCreature())
                {
                    creature = attacking;
                    break;
                }
        if (!creature || !creature->IsInWorld() || creature->GetMap() != player->GetMap())
        {
            handler->SendErrorMessage("REACH creaturetele {}: error, no creature fights it", player->GetName());
            return false;
        }

        if (!ReachCounter::Enabled())
            ReachCounter::Configure(true);

        std::uint64_t const raw = player->GetGUID().GetRawValue();
        ObjectGuid const creatureGuid = creature->GetGUID();
        {
            std::lock_guard<std::mutex> const guard(creatureTeleLock);
            CreatureTeleRecord& record = creatureTeles[raw];
            record = CreatureTeleRecord();
            record.creature = creatureGuid;
            record.x = x;
            record.y = y;
        }

        // The event belongs to the creature and goes with it, so it may hold the creature
        creature->m_Events.AddEventAtOffset(
            [creature, creatureGuid, raw, x, y, z]()
            {
                std::array<uint32, 3> const before = ChunkPass::OutsideTotals();
                bool const inTask = ChunkPass::TaskOn(*creature->GetMap()) != nullptr;
                creature->NearTeleportTo(x, y, z, creature->GetOrientation());
                bool const moved = creature->GetExactDist2d(x, y) < 1.0f;
                {
                    std::lock_guard<std::mutex> const guard(creatureTeleLock);
                    auto const found = creatureTeles.find(raw);
                    if (found == creatureTeles.end() || found->second.creature != creatureGuid)
                        return;

                    found->second.before = before;
                    found->second.ran = true;
                    found->second.inTask = inTask;
                    found->second.movedInTask = moved;
                }
                creature->m_Events.AddEventAtOffset(
                    [creature, creatureGuid, raw, x, y]()
                    {
                        std::lock_guard<std::mutex> const guard(creatureTeleLock);
                        auto const found = creatureTeles.find(raw);
                        if (found != creatureTeles.end() && found->second.creature == creatureGuid)
                            found->second.arrived = creature->GetExactDist2d(x, y);
                    },
                    Milliseconds(1));
            },
            Milliseconds(100));

        handler->PSendSysMessage("REACH creaturetele {}: ok, {}, {:.0f} yd", player->GetName(),
                                 creatureGuid.GetCounter(), creature->GetExactDist2d(x, y));
        return true;
    }

    // MC19, the check of creaturetele: ok when its event ran, the creature stood within 5 yd of the point at its next
    // update (it walks home once the cut ends its fight, so its place now tells little) and no far relocation, cell
    // write or grid search outside a task's widened area was counted since the event's call. Reply "FIXTURE check
    // <name>: ok|gap, arrived <yd> yd, in task <0|1>, moved in task <0|1>, far reloc <n>, search_outside <n>,
    // cell_write_outside <n>, now <yd> yd" (arrived -1: not updated since)
    static bool HandleDebugReachCreatureCheckCommand(ChatHandler* handler, PlayerIdentifier id)
    {
        Player* player = id.GetConnectedPlayer();
        if (!player || !player->IsInWorld())
        {
            handler->SendErrorMessage("reach creaturecheck: an online player");
            return false;
        }

        CreatureTeleRecord record;
        {
            std::lock_guard<std::mutex> const guard(creatureTeleLock);
            auto const found = creatureTeles.find(player->GetGUID().GetRawValue());
            if (found == creatureTeles.end())
            {
                handler->SendErrorMessage("REACH creaturecheck {}: error, no creaturetele", player->GetName());
                return false;
            }
            record = found->second;
        }

        std::array<uint32, 3> const now = ChunkPass::OutsideTotals();
        uint32 const writes = record.ran ? now[0] - record.before[0] : 0;
        uint32 const searches = record.ran ? now[1] - record.before[1] : 0;
        uint32 const farMoves = record.ran ? now[2] - record.before[2] : 0;
        Creature const* const creature = player->GetMap()->GetCreature(record.creature);
        float const yards = creature ? creature->GetExactDist2d(record.x, record.y) : -1.0f;
        bool const arrived = record.arrived >= 0.0f && record.arrived <= 5.0f;
        bool const ok = record.ran && arrived && !farMoves && !searches && !writes;
        handler->PSendSysMessage(
            "FIXTURE check {}: {}, arrived {:.1f} yd, in task {}, moved in task {}, far reloc {}, "
            "search_outside {}, cell_write_outside {}, now {:.1f} yd",
            player->GetName(), ok ? "ok" : "gap", record.arrived, record.inTask ? 1 : 0, record.movedInTask ? 1 : 0,
            farMoves, searches, writes, yards);
        return true;
    }

    // MC23: an event in the queue of the creature fighting the player, run by Creature::Update inside its task, summons
    // two creatures beside it; each enters the world through Creature::AddToWorld, which calls the zone's script
    // (OutdoorPvP::OnCreatureCreate) under the script's lock. Reply "REACH zonesummon <name>: ok, ..."
    static bool HandleDebugReachZoneSummonCommand(ChatHandler* handler, PlayerIdentifier id)
    {
        Player* player = id.GetConnectedPlayer();
        if (!player || !player->IsInWorld())
        {
            handler->SendErrorMessage("reach zonesummon: an online player");
            return false;
        }

        Creature* const creature = FightingCreature(player);
        if (!creature || !creature->IsInWorld() || creature->GetMap() != player->GetMap())
        {
            handler->SendErrorMessage("REACH zonesummon {}: error, no creature fights it", player->GetName());
            return false;
        }

        std::uint64_t const raw = player->GetGUID().GetRawValue();
        ObjectGuid const creatureGuid = creature->GetGUID();
        {
            std::lock_guard<std::mutex> const guard(zoneSummonLock);
            ZoneSummonRecord& record = zoneSummons[raw];
            record = ZoneSummonRecord();
            record.creature = creatureGuid;
        }

        // The event belongs to the creature and goes with it, so it may hold the creature
        creature->m_Events.AddEventAtOffset(
            [creature, creatureGuid, raw]()
            {
                Map* const map = creature->GetMap();
                auto const* const task = ChunkPass::TaskOn(*map);
                std::vector<ObjectGuid> made;
                for (uint32 index = 0; index < ZoneSummonCount; ++index)
                {
                    float const offset = 2.0f * (index + 1);
                    if (TempSummon* const summon = creature->SummonCreature(
                            ZoneSummonEntry, creature->GetPositionX() + offset, creature->GetPositionY(),
                            creature->GetPositionZ(), 0.0f, TEMPSUMMON_TIMED_DESPAWN, 60 * IN_MILLISECONDS))
                        made.push_back(summon->GetGUID());
                }

                std::lock_guard<std::mutex> const guard(zoneSummonLock);
                auto const found = zoneSummons.find(raw);
                if (found == zoneSummons.end() || found->second.creature != creatureGuid)
                    return;

                found->second.summons = std::move(made);
                found->second.ran = true;
                found->second.inTask = task != nullptr;
                found->second.phase = task ? task->phase : -1;
                found->second.slot = task ? task->slot : 0;
            },
            Milliseconds(100));

        handler->PSendSysMessage("REACH zonesummon {}: ok, creature {}, zone {}", player->GetName(),
                                 creatureGuid.GetCounter(), player->GetZoneId());
        return true;
    }

    // MC23, the check of zonesummon: ok when its event ran in a task and the script of the player's zone holds each
    // summoned creature in its store (read under the script's lock); then the creatures are despawned. With gone: ok
    // when the store holds none of them any more (Creature::RemoveFromWorld took them out under the lock). Reply
    // "FIXTURE check <name>: ok|gap, ..."
    static bool HandleDebugReachZoneCheckCommand(ChatHandler* handler, PlayerIdentifier id, Optional<std::string> mode)
    {
        Player* player = id.GetConnectedPlayer();
        if (!player || !player->IsInWorld() || (mode && *mode != "gone"))
        {
            handler->SendErrorMessage("reach zonecheck: an online player, then optionally gone");
            return false;
        }

        ZoneSummonRecord record;
        {
            std::lock_guard<std::mutex> const guard(zoneSummonLock);
            auto const found = zoneSummons.find(player->GetGUID().GetRawValue());
            if (found == zoneSummons.end())
            {
                handler->SendErrorMessage("REACH zonecheck {}: error, no zonesummon", player->GetName());
                return false;
            }
            record = found->second;
        }

        OutdoorPvP* const script = sOutdoorPvPMgr->GetOutdoorPvPToZoneId(player->GetZoneId());
        uint32 held = 0;
        if (script)
        {
            ZoneScriptGuard const scriptGuard(script);
            for (ObjectGuid const& summon : record.summons)
                if (script->HoldsScriptCreature(summon.GetCounter()))
                    ++held;
        }

        bool const gone = mode.has_value();
        uint32 const made = static_cast<uint32>(record.summons.size());
        bool const ok =
            record.ran && script && made == ZoneSummonCount && (gone ? held == 0 : (record.inTask && held == made));
        if (!gone)
            for (ObjectGuid const& summon : record.summons)
                if (Creature* const creature = player->GetMap()->GetCreature(summon))
                    creature->DespawnOrUnsummon();

        handler->PSendSysMessage(
            "FIXTURE check {}: {}, {}, zone {} script {}, summoned {}, held {}, in task {}, phase {}, slot {}",
            player->GetName(), ok ? "ok" : "gap", gone ? "gone" : "made", player->GetZoneId(), script ? "yes" : "no",
            made, held, record.inTask ? 1 : 0, record.phase, record.slot);
        return true;
    }

    // MC23 (review findings 1 and 2), the lock order of the outdoor PvP scripts under load: starts ZoneLocksUpdate on
    // the player, in an outdoor PvP zone, for ZoneLocksSpan. Tasks of one phase and other maps' threads make the calls
    // at once; before the one outdoor PvP lock they could deadlock. With check: ok when the run ended and every
    // update ran inside a task; overlapped (updates that ran while another player's did) is told. Reply "REACH
    // zonelocks <name>: ok, ..." or "FIXTURE check <name>: ok|gap, ..."
    static bool HandleDebugReachZoneLocksCommand(ChatHandler* handler, PlayerIdentifier id, Optional<std::string> mode)
    {
        Player* player = id.GetConnectedPlayer();
        if (!player || !player->IsInWorld() || (mode && *mode != "check"))
        {
            handler->SendErrorMessage("reach zonelocks: an online player, then optionally check");
            return false;
        }

        std::uint64_t const raw = player->GetGUID().GetRawValue();
        if (mode)
        {
            ZoneLocksRecord record;
            {
                std::lock_guard<std::mutex> const guard(zoneLocksLock);
                auto const found = zoneLocks.find(raw);
                if (found != zoneLocks.end())
                    record = found->second;
            }
            bool const ok = record.done && record.updates > 0 && record.inTask == record.updates;
            handler->PSendSysMessage("FIXTURE check {}: {}, {}, updates {}, in task {}, overlapped {}",
                                     player->GetName(), ok ? "ok" : "gap", record.done ? "ended" : "running",
                                     record.updates, record.inTask, record.overlapped);
            return true;
        }

        if (!player->GetOutdoorPvP())
        {
            handler->SendErrorMessage("REACH zonelocks {}: error, zone {} has no outdoor PvP script", player->GetName(),
                                      player->GetZoneId());
            return false;
        }

        {
            std::lock_guard<std::mutex> const guard(zoneLocksLock);
            zoneLocks[raw] = ZoneLocksRecord();
        }
        std::chrono::steady_clock::time_point const end = std::chrono::steady_clock::now() + ZoneLocksSpan;
        player->m_Events.AddEventAtOffset([player, end]() { ZoneLocksUpdate(player, end); }, Milliseconds(1));
        handler->PSendSysMessage("REACH zonelocks {}: ok, zone {}, {} s", player->GetName(), player->GetZoneId(),
                                 ZoneLocksSpan.count());
        return true;
    }

    // MC33, the channel's and the group's locks under load: starts ChanLocksUpdate on the player and, when it is in a
    // group, on each member in the world on its map, for ChanLocksSpan. Tasks of one phase and other maps' threads
    // make the calls at once. With check: ok when the player's run ended, every update ran inside a task and no round
    // was wrong; overlapped and the channel's members now are told. Reply "REACH chanlocks <name>: ok, ..." or
    // "FIXTURE check <name>: ok|gap, ..."
    static bool HandleDebugReachChanLocksCommand(ChatHandler* handler, PlayerIdentifier id, Optional<std::string> mode)
    {
        Player* player = id.GetConnectedPlayer();
        if (!player || !player->IsInWorld() || (mode && *mode != "check"))
        {
            handler->SendErrorMessage("reach chanlocks: an online player, then optionally check");
            return false;
        }

        if (mode)
        {
            ChanLocksRecord record;
            {
                std::lock_guard<std::mutex> const guard(chanLocksLock);
                auto const found = chanLocks.find(player->GetGUID().GetRawValue());
                if (found != chanLocks.end())
                    record = found->second;
            }
            ChannelMgr* const mgr = ChannelMgr::forTeam(player->GetTeamId());
            Channel* const channel = mgr ? mgr->GetChannel(ChanLocksChannel, player, false) : nullptr;
            bool const ok = record.done && record.updates > 0 && record.inTask == record.updates && !record.wrong;
            handler->PSendSysMessage("FIXTURE check {}: {}, {}, updates {}, in task {}, overlapped {}, wrong {}, "
                                     "grouped {}, members now {}",
                                     player->GetName(), ok ? "ok" : "gap", record.done ? "ended" : "running",
                                     record.updates, record.inTask, record.overlapped, record.wrong,
                                     record.grouped ? "yes" : "no", channel ? channel->GetNumPlayers() : 0);
            return true;
        }

        std::vector<Player*> runners{player};
        if (Group* const group = player->GetGroup())
            for (GroupReference* ref = group->GetFirstMember(); ref; ref = ref->next())
                if (Player* const member = ref->GetSource();
                    member && member != player && member->IsInWorld() && member->GetMap() == player->GetMap())
                    runners.push_back(member);

        std::chrono::steady_clock::time_point const end = std::chrono::steady_clock::now() + ChanLocksSpan;
        for (Player* const runner : runners)
        {
            {
                std::lock_guard<std::mutex> const guard(chanLocksLock);
                chanLocks[runner->GetGUID().GetRawValue()] = ChanLocksRecord();
            }
            runner->m_Events.AddEventAtOffset([runner, end]() { ChanLocksUpdate(runner, end); }, Milliseconds(1));
        }

        handler->PSendSysMessage("REACH chanlocks {}: ok, {} runner(s), {} s", player->GetName(), runners.size(),
                                 ChanLocksSpan.count());
        return true;
    }

    // MC34c, a group's roll read by value: a rabbit killed by the player carries one item of the entry, and the
    // player's group (group loot, uncommon threshold) opens a roll on it for the members at loot distance; the bots'
    // own loot roll action votes. Reply "REACH rollseed <name>: ok, ..." or "REACH rollseed <name>: none, ..."
    static bool HandleDebugReachRollSeedCommand(ChatHandler* handler, PlayerIdentifier id, uint32 itemId)
    {
        Player* player = id.GetConnectedPlayer();
        Group* group = player ? player->GetGroup() : nullptr;
        if (!player || !player->IsInWorld() || !group || !sObjectMgr->GetItemTemplate(itemId))
        {
            handler->SendErrorMessage("reach rollseed: an online grouped player, then an item entry");
            return false;
        }

        TempSummon* const rabbit = player->SummonCreature(RollSeedCreature, player->GetPositionX() + 2.0f,
                                                          player->GetPositionY(), player->GetPositionZ(), 0.0f,
                                                          TEMPSUMMON_TIMED_DESPAWN, 120000);
        if (!rabbit)
        {
            handler->SendErrorMessage("reach rollseed: no rabbit");
            return false;
        }

        Unit::Kill(player, rabbit);
        group->SetLootMethod(GROUP_LOOT);
        group->SetLootThreshold(ITEM_QUALITY_UNCOMMON);
        rabbit->loot.clear();
        rabbit->loot.loot_type = LOOT_CORPSE;
        rabbit->loot.sourceWorldObjectGUID = rabbit->GetGUID();
        rabbit->loot.AddItem(LootStoreItem(itemId, 0, 100.0f, false, LOOT_MODE_DEFAULT, 0, 1, 1));

        std::vector<Group::RollSnapshot> const before = group->GetRollSnapshots();
        group->GroupLoot(&rabbit->loot, rabbit);
        RollSeedRecord record;
        uint32 voters = 0;
        auto const isNew = [&before](Group::RollSnapshot const& roll)
        {
            return std::none_of(before.begin(), before.end(),
                                [&roll](Group::RollSnapshot const& old) { return old.ItemGuid == roll.ItemGuid; });
        };
        for (Group::RollSnapshot const& roll : group->GetRollSnapshots())
            if (roll.ItemId == itemId && isNew(roll))
            {
                record.item = roll.ItemGuid;
                voters = static_cast<uint32>(roll.PlayerVote.size());
            }

        record.seeded = std::chrono::steady_clock::now();
        rollSeeds[player->GetGUID().GetRawValue()] = record;
        handler->PSendSysMessage("REACH rollseed {}: {}, item {}, {} voter(s)", player->GetName(),
                                 record.item ? "ok" : "none", itemId, voters);
        return true;
    }

    // MC34c: ok when the seeded roll is gone from the group's rolls before its 60 s timer, so every voter voted; gap
    // while it is open (the votes still missing are told) or when no roll was seeded. Reply "FIXTURE check <name>: ..."
    static bool HandleDebugReachRollCheckCommand(ChatHandler* handler, PlayerIdentifier id)
    {
        Player* player = id.GetConnectedPlayer();
        if (!player || !player->IsInWorld())
        {
            handler->SendErrorMessage("reach rollcheck: an online player");
            return false;
        }

        auto const found = rollSeeds.find(player->GetGUID().GetRawValue());
        RollSeedRecord const record = found != rollSeeds.end() ? found->second : RollSeedRecord();
        bool open = false;
        uint32 missing = 0;
        if (Group* const group = player->GetGroup())
            for (Group::RollSnapshot const& roll : group->GetRollSnapshots())
                if (record.item && roll.ItemGuid == record.item)
                {
                    open = true;
                    for (auto const& [voter, vote] : roll.PlayerVote)
                        missing += vote == NOT_EMITED_YET ? 1 : 0;
                }

        auto const after =
            std::chrono::duration_cast<std::chrono::seconds>(std::chrono::steady_clock::now() - record.seeded);
        bool const ok = record.item && !open && after < RollSeedTimer;
        handler->PSendSysMessage("FIXTURE check {}: {}, {}, after {} s, votes missing {}", player->GetName(),
                                 ok ? "ok" : "gap", !record.item ? "unseeded" : open ? "open" : "closed",
                                 record.item ? after.count() : 0, missing);
        return true;
    }

    // MC23: the game event is stopped when it runs (world thread) and the count of game events tasks queued for the
    // serial step is noted, for eventcheck. Reply "REACH eventclear <name>: ok, ..."
    static bool HandleDebugReachEventClearCommand(ChatHandler* handler, PlayerIdentifier id, uint32 eventId)
    {
        Player* player = id.GetConnectedPlayer();
        if (!player || !player->IsInWorld())
        {
            handler->SendErrorMessage("reach eventclear: an online player, then a game event id");
            return false;
        }

        bool const wasActive = sGameEventMgr->IsActiveEvent(static_cast<uint16>(eventId));
        if (wasActive)
            sGameEventMgr->StopEvent(static_cast<uint16>(eventId), true);

        eventSerialAtClear[player->GetGUID().GetRawValue()] = ChunkPass::EventSerialTotal();
        handler->PSendSysMessage("REACH eventclear {}: ok, event {} {}", player->GetName(), eventId,
                                 wasActive ? "stopped" : "not running");
        return true;
    }

    // MC23, the check of a SmartScript's game event start (SMART_ACTION_GAME_EVENT_START) in a task: ok when the event
    // runs and a task queued a game event for the serial step since the player's eventclear (the count is every
    // map's; the scenario sends it on its bot's own foe's attack). Reply "FIXTURE check <name>: ok|gap, ..."
    static bool HandleDebugReachEventCheckCommand(ChatHandler* handler, PlayerIdentifier id, uint32 eventId)
    {
        Player* player = id.GetConnectedPlayer();
        if (!player || !player->IsInWorld())
        {
            handler->SendErrorMessage("reach eventcheck: an online player, then a game event id");
            return false;
        }

        auto const found = eventSerialAtClear.find(player->GetGUID().GetRawValue());
        if (found == eventSerialAtClear.end())
        {
            handler->SendErrorMessage("REACH eventcheck {}: error, no eventclear", player->GetName());
            return false;
        }

        Creature* const foe = FightingCreature(player);
        bool const active = sGameEventMgr->IsActiveEvent(static_cast<uint16>(eventId));
        uint32 const queued = ChunkPass::EventSerialTotal() - found->second;
        bool const ok = active && queued > 0;
        handler->PSendSysMessage("FIXTURE check {}: {}, foe {}, event {} {}, queued for the serial step +{} since clear",
                                 player->GetName(), ok ? "ok" : "gap", foe ? foe->GetEntry() : 0, eventId,
                                 active ? "running" : "not running", queued);
        return true;
    }

    // MC20: the target's FarOfferTotals are noted for offercheck, and what an earlier event did is forgotten. Reply
    // "REACH offerclear <name>: ok"
    static bool HandleDebugReachOfferClearCommand(ChatHandler* handler, PlayerIdentifier id)
    {
        Player* player = id.GetConnectedPlayer();
        if (!player || !player->IsInWorld())
        {
            handler->SendErrorMessage("reach offerclear: an online player");
            return false;
        }

        {
            std::lock_guard<std::mutex> const guard(farOfferLock);
            FarOfferRecord& record = farOffers[player->GetGUID().GetRawValue()];
            record = FarOfferRecord();
            record.atClear = ChunkPass::FarOfferTotals();
            record.crossMapAtClear = ChunkCrossMap::Total();
        }
        handler->PSendSysMessage("REACH offerclear {}: ok", player->GetName());
        return true;
    }

    // MC20: a dead player releases its spirit at once, as its client's release does (CMSG_REPOP_REQUEST: the corpse
    // where it lies, the ghost at the graveyard); a test's release in place of a bot's own, which comes at a random
    // later tick. Reply "REACH release <name>: ok, a ghost, corpse yes|no"
    static bool HandleDebugReachReleaseCommand(ChatHandler* handler, PlayerIdentifier id)
    {
        Player* player = id.GetConnectedPlayer();
        if (!player || !player->IsInWorld() || player->IsAlive())
        {
            handler->SendErrorMessage("reach release: an online dead player");
            return false;
        }

        if (!player->HasPlayerFlag(PLAYER_FLAGS_GHOST))
        {
            WorldPacket packet(CMSG_REPOP_REQUEST, 1);
            packet << uint8(0);
            player->GetSession()->HandleRepopRequestOpcode(packet);
        }

        bool const ghost = player->HasPlayerFlag(PLAYER_FLAGS_GHOST);
        handler->PSendSysMessage("REACH release {}: {}, {}, corpse {}", player->GetName(), ghost ? "ok" : "error",
                                 ghost ? "a ghost" : "not released", player->GetCorpse() ? "yes" : "no");
        return ghost;
    }

    // MC20, an offer the caster makes from its own update (inside its chunk task at MapUpdate.Chunks 1 or more) to a
    // target on its map: res, Resurrection at the target's corpse (the target a ghost); summon, a summoning portal's
    // summon of the caster's selection, set to the target; summoneffect, that summon's effect handler run for the
    // target with no target selection (see FarOfferSummon); MC29: summoneffect may aim at a target on another map,
    // whom the world thread writes (ChunkCrossMap). Reply "REACH faroffer <caster>: ok, .."
    static bool HandleDebugReachFarOfferCommand(ChatHandler* handler, PlayerIdentifier casterId,
                                                PlayerIdentifier targetId, std::string kind)
    {
        Player* caster = casterId.GetConnectedPlayer();
        Player* target = targetId.GetConnectedPlayer();
        bool const res = kind == "res";
        bool const effect = kind == "summoneffect";
        if (!caster || !target || !caster->IsInWorld() || !target->IsInWorld() || caster == target ||
            (!res && !effect && kind != "summon"))
        {
            handler->SendErrorMessage(
                "reach faroffer: an online caster, an online target, then res, summon or summoneffect");
            return false;
        }

        bool const crossMap = caster->GetMap() != target->GetMap();
        if (crossMap && !effect)
        {
            handler->SendErrorMessage("REACH faroffer {}: error, {} is on another map", caster->GetName(),
                                      target->GetName());
            return false;
        }

        ObjectGuid corpseGuid;
        if (res)
        {
            Corpse* const corpse = target->GetCorpse();
            if (target->IsAlive() || !corpse)
            {
                handler->SendErrorMessage("REACH faroffer {}: error, {} has no corpse", caster->GetName(),
                                          target->GetName());
                return false;
            }
            corpseGuid = corpse->GetGUID();
        }

        ObjectGuid const targetGuid = target->GetGUID();
        std::uint64_t const raw = targetGuid.GetRawValue();
        if (crossMap)
        {
            std::lock_guard<std::mutex> const guard(farOfferLock);
            auto const found = farOffers.find(raw);
            if (found != farOffers.end())
                found->second.crossMap = true;
        }

        // The event belongs to the caster and goes with it, so it may hold the caster
        caster->m_Events.AddEventAtOffset(
            [caster, res, effect, corpseGuid, targetGuid, raw]()
            {
                bool const inTask = ChunkPass::TaskOn(*caster->GetMap()) != nullptr;
                SpellCastResult result = SPELL_FAILED_BAD_TARGETS;
                if (res)
                {
                    if (Corpse* const corpse = ObjectAccessor::GetCorpse(*caster, corpseGuid))
                    {
                        SpellCastTargets targets;
                        targets.SetCorpseTarget(corpse);
                        result = caster->CastSpell(targets, sSpellMgr->GetSpellInfo(FarOfferResurrect), nullptr,
                                                   TRIGGERED_FULL_MASK);
                    }
                }
                else if (effect)
                {
                    // The target is found as the summon's own selection finds it (FindPlayer, not cut in a task)
                    SpellInfo const* const info = sSpellMgr->GetSpellInfo(FarOfferSummon);
                    Player* const player = ObjectAccessor::FindPlayer(targetGuid);
                    if (info && player)
                    {
                        Spell spell(caster, info, TRIGGERED_FULL_MASK);
                        for (uint8 i = 0; i < MAX_SPELL_EFFECTS; ++i)
                        {
                            if (info->Effects[i].Effect != SPELL_EFFECT_SUMMON_PLAYER)
                                continue;
                            spell.HandleEffects(player, nullptr, nullptr, i, SPELL_EFFECT_HANDLE_HIT_TARGET);
                            result = SPELL_CAST_OK;
                        }
                    }
                }
                else
                {
                    caster->SetSelection(targetGuid);
                    result = caster->CastSpell(caster, FarOfferSummon, true);
                }
                NoteFarOfferEvent(raw, inTask, result);
            },
            Milliseconds(1));

        if (crossMap)
            handler->PSendSysMessage("REACH faroffer {}: ok, {} to {} on map {}, from the caster's events",
                                     caster->GetName(), kind, target->GetName(), target->GetMapId());
        else
            handler->PSendSysMessage("REACH faroffer {}: ok, {} to {} {:.0f} yd away, from the caster's events",
                                     caster->GetName(), kind, target->GetName(), caster->GetExactDist2d(target));
        return true;
    }

    // MC29, a world-state event from inside a chunk task: the player's own event (inside its task at
    // MapUpdate.Chunks 1 or more) raises the Magtheridon head for the player's team, as the head's object does when a
    // quest turn-in summons it; its buff walks the players of Outland and of its instances on the world thread. The
    // event is noted in other's record (offerclear <other> first; offercheck <other> aura reads the buff). The head
    // stays raised until the server stops. Reply "REACH worldevent <player>: ok, .."
    static bool HandleDebugReachWorldEventCommand(ChatHandler* handler, PlayerIdentifier id, PlayerIdentifier otherId)
    {
        Player* player = id.GetConnectedPlayer();
        Player* other = otherId.GetConnectedPlayer();
        if (!player || !other || !player->IsInWorld() || !other->IsInWorld())
        {
            handler->SendErrorMessage("reach worldevent: an online player, then an online other");
            return false;
        }

        uint32 const team = player->GetTeamId();
        std::uint64_t const raw = other->GetGUID().GetRawValue();
        // The event belongs to the player and goes with it, so it may hold the player
        player->m_Events.AddEventAtOffset(
            [player, team, raw]()
            {
                bool const inTask = ChunkPass::TaskOn(*player->GetMap()) != nullptr;
                sWorldState->HandleExternalEvent(WORLD_STATE_CUSTOM_EVENT_ON_MAGTHERIDON_HEAD_SPAWN, team);
                NoteFarOfferEvent(raw, inTask, 0);
            },
            Milliseconds(1));

        handler->PSendSysMessage("REACH worldevent {}: ok, the head for team {}, {} {:.0f} yd away, from its events",
                                 player->GetName(), team, other->GetName(), player->GetExactDist2d(other));
        return true;
    }

    // MC20, an escort that dies for its group: a creature of the entry (an npc_escortAI script) beside the leader
    // starts its escort for the leader with the quest, and its own event kills it inside its chunk task, so its
    // JustDied fails the quest for the leader's group (the member out of the task in the serial step). The member's
    // record notes the event. Reply "REACH escortfail <leader>: ok, .."
    static bool HandleDebugReachEscortFailCommand(ChatHandler* handler, PlayerIdentifier leaderId,
                                                  PlayerIdentifier memberId, uint32 entry, uint32 questId)
    {
        Player* leader = leaderId.GetConnectedPlayer();
        Player* member = memberId.GetConnectedPlayer();
        Quest const* quest = sObjectMgr->GetQuestTemplate(questId);
        if (!leader || !member || !leader->IsInWorld() || !quest)
        {
            handler->SendErrorMessage("reach escortfail: an online leader, an online member, an escort entry, a quest");
            return false;
        }

        Creature* const creature =
            leader->SummonCreature(entry, leader->GetPositionX() + 3.0f, leader->GetPositionY(), leader->GetPositionZ(),
                                   0.0f, TEMPSUMMON_TIMED_DESPAWN, 60 * IN_MILLISECONDS);
        npc_escortAI* const escort = creature ? dynamic_cast<npc_escortAI*>(creature->AI()) : nullptr;
        if (!escort)
        {
            if (creature)
                creature->DespawnOrUnsummon();
            handler->SendErrorMessage("REACH escortfail {}: error, {} is no escort", leader->GetName(), entry);
            return false;
        }

        escort->Start(false, leader->GetGUID(), quest);
        if (!escort->HasEscortState(STATE_ESCORT_ESCORTING))
        {
            creature->DespawnOrUnsummon();
            handler->SendErrorMessage("REACH escortfail {}: error, the escort did not start", leader->GetName());
            return false;
        }

        std::uint64_t const raw = member->GetGUID().GetRawValue();
        // The event belongs to the creature and goes with it, so it may hold the creature
        creature->m_Events.AddEventAtOffset(
            [creature, raw]()
            {
                NoteFarOfferEvent(raw, ChunkPass::TaskOn(*creature->GetMap()) != nullptr, 0);
                creature->KillSelf();
            },
            Milliseconds(1000));

        handler->PSendSysMessage("REACH escortfail {}: ok, {} escorts for quest {}, member {} {:.0f} yd away",
                                 leader->GetName(), entry, questId, member->GetName(), leader->GetExactDist2d(member));
        return true;
    }

    // MC20, the check of an offer or a result for a player out of the task: alive (raised by the resurrect), accept
    // (the summon offer is accepted, as a client's answer does; then near), near <player> <yd> (within yd of that
    // player on its map) or failed <quest>. ok also needs, since the player's offerclear, a write queued for the
    // serial step, none made in a task to a player out of it (every map's counts) and the event run inside a task;
    // near reads the place only. Reply "FIXTURE check <name>: ok|gap, .."
    static bool HandleDebugReachOfferCheckCommand(ChatHandler* handler, PlayerIdentifier id, std::string mode,
                                                  Optional<std::string> first, Optional<std::string> second)
    {
        Player* player = id.GetConnectedPlayer();
        bool const nearMode = mode == "near";
        bool const failedMode = mode == "failed";
        bool const auraMode = mode == "aura";
        if (!player || !player->IsInWorld() ||
            (mode != "alive" && mode != "accept" && !nearMode && !failedMode && !auraMode) ||
            ((nearMode || failedMode) && !first) || (nearMode && !second))
        {
            handler->SendErrorMessage(
                "reach offercheck: an online player, then alive, accept, aura, near <player> <yd> or failed <quest>");
            return false;
        }

        FarOfferRecord record;
        {
            std::lock_guard<std::mutex> const guard(farOfferLock);
            auto const found = farOffers.find(player->GetGUID().GetRawValue());
            if (found == farOffers.end())
            {
                handler->SendErrorMessage("REACH offercheck {}: error, no offerclear", player->GetName());
                return false;
            }
            record = found->second;
        }

        std::array<uint32, 2> const totals = ChunkPass::FarOfferTotals();
        uint32 const queued = totals[0] - record.atClear[0];
        uint32 const farWrites = totals[1] - record.atClear[1];
        bool const serial = queued > 0 && farWrites == 0 && record.ran && record.inTask;

        bool ok = false;
        std::string state;
        if (mode == "alive")
        {
            ok = serial && player->IsAlive();
            state = player->IsAlive()                ? "alive"
                    : player->isResurrectRequested() ? "dead, request open"
                                                     : "dead, no request";
        }
        else if (mode == "accept")
        {
            bool const pending = player->GetSummonExpireTimer() > GameTime::GetGameTime().count();
            // MC29: an offer to a target on another map is written by the world thread
            uint32 const handed = ChunkCrossMap::Total() - record.crossMapAtClear;
            ok = serial && pending && (!record.crossMap || handed > 0);
            state = Acore::StringFormat("{}, to the world thread +{}",
                                        pending ? "summon pending, accepted" : "no summon pending", handed);
            player->SummonIfPossible(true, ObjectGuid::Empty);
        }
        else if (auraMode)
        {
            // MC29: the buff of the Magtheridon head worldevent raised for the player's team
            uint32 const buff = player->GetTeamId() == TEAM_ALLIANCE ? SPELL_TROLLBANES_COMMAND : SPELL_NAZGRELS_FAVOR;
            bool const has = player->HasAura(buff);
            ok = record.ran && record.inTask && has;
            state = has ? "the head's buff" : "no head's buff";
        }
        else if (nearMode)
        {
            Player* const other = ObjectAccessor::FindPlayerByName(*first);
            float const yards = Acore::StringTo<float>(*second).value_or(0.0f);
            float const distance = other && other->GetMap() == player->GetMap() ? player->GetExactDist2d(other) : -1.0f;
            ok = distance >= 0.0f && distance <= yards;
            handler->PSendSysMessage("FIXTURE check {}: {}, {:.1f} yd from {} (within {:.0f})", player->GetName(),
                                     ok ? "ok" : "gap", distance, *first, yards);
            return true;
        }
        else
        {
            uint32 const questId = Acore::StringTo<uint32>(*first).value_or(0);
            QuestStatus const status = player->GetQuestStatus(questId);
            ok = serial && status == QUEST_STATUS_FAILED;
            state = Acore::StringFormat("quest {} status {}", questId, uint32(status));
        }

        handler->PSendSysMessage(
            "FIXTURE check {}: {}, {}, queued for the serial step +{}, far writes in a task +{}, event ran {} in a "
            "task {} (result {})",
            player->GetName(), ok ? "ok" : "gap", state, queued, farWrites, record.ran ? "yes" : "no",
            record.inTask ? "yes" : "no", record.result);
        return true;
    }

    // MC16, the lookups by id a chunk task's subject made of an object beyond its reach (cut: they found nothing) and
    // the far finds while an object signed off (found), on every map, since the player's last `cutcheck <player>
    // clear` (since the start without one). Default: ok when a lookup was cut; none: ok when none was (MapUpdate.Chunks
    // 0). The far finds while signing off are told, not judged: another case's sign-off counts here too. Reply
    // "FIXTURE check <name>: ok|gap, lookup cuts +<n> since clear, cleanup far +<n>"
    // MC21, a kill a group member makes from its own update (inside its chunk task at MapUpdate.Chunks 1 or more): a
    // creature of the entry 3 yd from the killer, tapped by first (default: the killer), dies by Unit::Kill in the
    // killer's event 1 s later. Each member of the killer's group gets a record: the KillRewarder rewards it got
    // (OnPlayerRewardKillRewarder), whether the creature's tap is its own after the kill, its distance now. Reply
    // "REACH farkill <killer>: ok, .."
    static bool HandleDebugReachFarKillCommand(ChatHandler* handler, PlayerIdentifier killerId, uint32 entry,
                                               Optional<PlayerIdentifier> firstId)
    {
        Player* const killer = killerId.GetConnectedPlayer();
        Player* const first = firstId ? firstId->GetConnectedPlayer() : killer;
        Group* const group = killer ? killer->GetGroup() : nullptr;
        if (!killer || !first || !killer->IsInWorld() || !killer->IsAlive() || !group || !first->IsInWorld() ||
            first->GetMap() != killer->GetMap())
        {
            handler->SendErrorMessage(
                "reach farkill: an online living killer in a group, a creature entry, then "
                "optionally the first attacker on its map");
            return false;
        }

        TempSummon* const creature =
            killer->SummonCreature(entry, killer->GetPositionX() + 3.0f, killer->GetPositionY(), killer->GetPositionZ(),
                                   0.0f, TEMPSUMMON_TIMED_DESPAWN, 120 * IN_MILLISECONDS);
        if (!creature)
        {
            handler->SendErrorMessage("REACH farkill {}: error, no creature {}", killer->GetName(), entry);
            return false;
        }

        creature->SetLootRecipient(first);
        creature->LowerPlayerDamageReq(creature->GetMaxHealth());
        std::vector<std::uint64_t> members;
        {
            std::lock_guard<std::mutex> const guard(farKillLock);
            for (GroupReference* itr = group->GetFirstMember(); itr; itr = itr->next())
                if (Player* const member = itr->GetSource())
                {
                    std::uint64_t const raw = member->GetGUID().GetRawValue();
                    FarKillRecord& record = farKills[raw];
                    record = FarKillRecord();
                    record.killer = killer->GetName();
                    record.yards = member->GetMap() == creature->GetMap() ? member->GetExactDist2d(creature) : -1.0f;
                    members.push_back(raw);
                }
        }
        killRewardsOn.store(true, std::memory_order_relaxed);

        ObjectGuid const victimGuid = creature->GetGUID();
        // The event belongs to the killer and goes with it, so it may hold the killer
        killer->m_Events.AddEventAtOffset(
            [killer, victimGuid, members]()
            {
                Creature* const victim = killer->GetMap()->GetCreature(victimGuid);
                if (!victim || !victim->IsAlive() || !killer->IsAlive())
                    return;

                bool const inTask = ChunkPass::TaskOn(*killer->GetMap()) != nullptr;
                std::vector<uint32> before;
                {
                    std::lock_guard<std::mutex> const guard(farKillLock);
                    for (std::uint64_t const raw : members)
                        before.push_back(killRewards[raw]);
                }

                Unit::Kill(killer, victim);
                std::uint64_t const tap = victim->GetLootRecipientGUID().GetRawValue();
                std::lock_guard<std::mutex> const guard(farKillLock);
                for (std::size_t i = 0; i < members.size(); ++i)
                {
                    FarKillRecord& record = farKills[members[i]];
                    record.ran = true;
                    record.inTask = inTask;
                    record.rewards = killRewards[members[i]] - before[i];
                    record.tap = tap == members[i];
                }
            },
            Milliseconds(1000));

        handler->PSendSysMessage("REACH farkill {}: ok, {} tapped by {}, {} member(s)", killer->GetName(), entry,
                                 first->GetName(), members.size());
        return true;
    }

    // MC21, a member's share of its group's last farkill: got (KillRewarder rewarded it) or none (no reward, and the
    // creature's tap is not its own). ok also needs the kill run inside a chunk task. Reply "FIXTURE check <name>:
    // ok|gap, rewards +N, tap own|other, D yd from the kill, by <killer>, event ran yes|no in a task yes|no"
    static bool HandleDebugReachRewardCheckCommand(ChatHandler* handler, PlayerIdentifier id, std::string mode)
    {
        Player* const player = id.GetConnectedPlayer();
        if (!player || (mode != "got" && mode != "none"))
        {
            handler->SendErrorMessage("reach rewardcheck: an online player, then got or none");
            return false;
        }

        FarKillRecord record;
        {
            std::lock_guard<std::mutex> const guard(farKillLock);
            auto const found = farKills.find(player->GetGUID().GetRawValue());
            if (found == farKills.end())
            {
                handler->SendErrorMessage("REACH rewardcheck {}: error, no farkill of its group", player->GetName());
                return false;
            }
            record = found->second;
        }

        bool const share = mode == "got" ? record.rewards > 0 : record.rewards == 0 && !record.tap;
        bool const ok = share && record.ran && record.inTask;
        handler->PSendSysMessage(
            "FIXTURE check {}: {}, rewards +{}, tap {}, {:.0f} yd from the kill, by {}, event ran {} in a task {}",
            player->GetName(), ok ? "ok" : "gap", record.rewards, record.tap ? "own" : "other", record.yards,
            record.killer, record.ran ? "yes" : "no", record.inTask ? "yes" : "no");
        return true;
    }

    // MC21 (MC.9), a far-sight object yards before the player, its caster, takes the player's view as Far Sight does
    // (DynamicObject::SetCasterViewpoint) and goes again; taken|kept is the outcome the case expects (kept: the view
    // stays on the player; the runner fails a reply saying "refused"). A bot keeps its view from one beyond its reach
    // (533 yd); a real client's player would take it (no client here). Reply "FIXTURE check <name>: ok|gap, viewpoint
    // taken|kept at D yd"
    static bool HandleDebugReachViewpointCommand(ChatHandler* handler, PlayerIdentifier id, float yards,
                                                 std::string expect)
    {
        Player* const player = id.GetConnectedPlayer();
        if (!player || !player->IsInWorld() || (expect != "taken" && expect != "kept"))
        {
            handler->SendErrorMessage("reach viewpoint: an online player, yards, then taken or kept");
            return false;
        }

        Position const at(player->GetPositionX() + yards * std::cos(player->GetOrientation()),
                          player->GetPositionY() + yards * std::sin(player->GetOrientation()), player->GetPositionZ());
        DynamicObject* const dynObject = new DynamicObject();
        if (!dynObject->CreateDynamicObject(player->GetMap()->GenerateLowGuid<HighGuid::DynamicObject>(), player,
                                            ViewpointSpell, at, 0.0f, DYNAMIC_OBJECT_FARSIGHT_FOCUS))
        {
            delete dynObject;
            handler->SendErrorMessage("REACH viewpoint {}: error, no far-sight object there", player->GetName());
            return false;
        }

        dynObject->SetDuration(5 * IN_MILLISECONDS);
        dynObject->SetCasterViewpoint(false);
        bool const taken = player->GetGuidValue(PLAYER_FARSIGHT) == dynObject->GetGUID();
        float const distance = player->GetExactDist2d(dynObject);
        dynObject->Remove();
        bool const ok = taken == (expect == "taken") && player->GetGuidValue(PLAYER_FARSIGHT).IsEmpty();
        handler->PSendSysMessage("FIXTURE check {}: {}, viewpoint {} at {:.0f} yd", player->GetName(),
                                 ok ? "ok" : "gap", taken ? "taken" : "kept", distance);
        return true;
    }

    // MC21, a seed's last result as a check: ok when it is the kind's ("<kind> map ..: ok, ..") and passed. Reply
    // "FIXTURE check <name>: ok|gap, <result>"
    static bool HandleDebugReachSeedCheckCommand(ChatHandler* handler, PlayerIdentifier id, std::string kind)
    {
        Player* const player = id.GetConnectedPlayer();
        if (!player)
        {
            handler->SendErrorMessage("reach seedcheck: an online player, then a seed kind");
            return false;
        }

        std::string const result = ChunkPass::SeedResult();
        bool const ok = result.starts_with(kind + " map ") && result.find(": ok, ") != std::string::npos;
        handler->PSendSysMessage("FIXTURE check {}: {}, {}", player->GetName(), ok ? "ok" : "gap", result);
        return true;
    }

    static bool HandleDebugReachLookupsCommand(ChatHandler* handler, PlayerIdentifier id, Optional<std::string> mode)
    {
        Player* player = id.GetConnectedPlayer();
        if (!player || !player->IsInWorld() || (mode && *mode != "none"))
        {
            handler->SendErrorMessage("reach lookups: an online player, then optionally none");
            return false;
        }

        std::array<uint32, 2> const now = ChunkPass::LookupTotals();
        std::array<uint32, 2> earlier{};
        if (auto const found = lookupsAtClear.find(player->GetGUID().GetRawValue()); found != lookupsAtClear.end())
            earlier = found->second;
        uint32 const cuts = now[0] - earlier[0];
        uint32 const cleanupFar = now[1] - earlier[1];
        bool const ok = mode ? !cuts : cuts > 0;
        handler->PSendSysMessage("FIXTURE check {}: {}, lookup cuts +{} since clear, cleanup far +{}",
                                 player->GetName(), ok ? "ok" : "gap", cuts, cleanupFar);
        return true;
    }

    // MC16, a test's despawn of a creature that owns a game object beyond its reach: a creature of the entry (default
    // the chunk seeds' 12999), summoned 3 yd beside the player for 60 s, summons here (the world thread) a scriptless
    // spell focus (ObjectOwnEntry) 650 yd away, its own (Unit::AddGameObject); an event in the creature's own queue,
    // run by Creature::Update in its task, despawns it, and its sign-off deletes the far object it owns by guid
    // (Unit::RemoveAllGameObjects) under the removal guard (count_chunk_cleanup_far +1 in a task). Its own creature,
    // so bots side by side never share one. Reply "REACH objectown <name>: ok, object far <yd> yd"
    static bool HandleDebugReachObjectOwnCommand(ChatHandler* handler, PlayerIdentifier id, Optional<uint32> entry)
    {
        Player* player = id.GetConnectedPlayer();
        if (!player || !player->IsInWorld())
        {
            handler->SendErrorMessage("reach objectown: an online player, then optionally a creature entry");
            return false;
        }

        Creature* const creature =
            player->SummonCreature(entry.value_or(12999), player->GetPositionX() + 3.0f, player->GetPositionY(),
                                   player->GetPositionZ(), 0.0f, TEMPSUMMON_TIMED_DESPAWN, 60 * IN_MILLISECONDS);
        if (!creature)
        {
            handler->SendErrorMessage("REACH objectown {}: error, no creature", player->GetName());
            return false;
        }

        // 650 yd towards the map's middle: beyond the reach (8 search cells, 533 yd)
        float const x = creature->GetPositionX() + (creature->GetPositionX() > 0.0f ? -650.0f : 650.0f);
        float const y = creature->GetPositionY();
        float z = creature->GetMap()->GetHeight(creature->GetPhaseMask(), x, y, MAX_HEIGHT);
        if (z <= INVALID_HEIGHT)
            z = creature->GetPositionZ();

        GameObject* const object =
            creature->SummonGameObject(ObjectOwnEntry, x, y, z, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0, false);
        if (!object)
        {
            handler->SendErrorMessage("REACH objectown {}: error, no object", player->GetName());
            return false;
        }

        std::uint64_t const raw = player->GetGUID().GetRawValue();
        ObjectGuid const creatureGuid = creature->GetGUID();
        {
            std::lock_guard<std::mutex> const guard(objectOwnLock);
            ObjectOwnRecord& record = objectOwns[raw];
            record = ObjectOwnRecord();
            record.creature = creatureGuid;
            record.object = object->GetGUID();
        }

        // The event belongs to the creature and goes with it, so it may hold the creature
        creature->m_Events.AddEventAtOffset(
            [creature, creatureGuid, raw]()
            {
                std::array<uint32, 2> const before = ChunkPass::LookupTotals();
                bool const inTask = ChunkPass::TaskOn(*creature->GetMap()) != nullptr;
                {
                    std::lock_guard<std::mutex> const guard(objectOwnLock);
                    auto const found = objectOwns.find(raw);
                    if (found == objectOwns.end() || found->second.creature != creatureGuid)
                        return;

                    found->second.before = before;
                    found->second.ran = true;
                    found->second.inTask = inTask;
                }
                creature->DespawnOrUnsummon();
            },
            Milliseconds(100));

        handler->PSendSysMessage("REACH objectown {}: ok, object far {:.0f} yd", player->GetName(),
                                 creature->GetExactDist2d(object));
        return true;
    }

    // MC16, the check of objectown: ok when its event ran and the far object is gone from the map. Reply "FIXTURE check
    // <name>: ok|gap, object gone <0|1>, in task <0|1>, cleanup far +<n>" (the far finds while signing off since the
    // despawn, on every map: 1 when it ran in a task, MapUpdate.Chunks >= 1, and no other sign-off found a far one)
    static bool HandleDebugReachObjectCheckCommand(ChatHandler* handler, PlayerIdentifier id)
    {
        Player* player = id.GetConnectedPlayer();
        if (!player || !player->IsInWorld())
        {
            handler->SendErrorMessage("reach objectcheck: an online player");
            return false;
        }

        ObjectOwnRecord record;
        {
            std::lock_guard<std::mutex> const guard(objectOwnLock);
            auto const found = objectOwns.find(player->GetGUID().GetRawValue());
            if (found == objectOwns.end())
            {
                handler->SendErrorMessage("REACH objectcheck {}: error, no objectown", player->GetName());
                return false;
            }
            record = found->second;
        }

        bool const gone = !player->GetMap()->GetGameObject(record.object);
        uint32 const cleanupFar = record.ran ? ChunkPass::LookupTotals()[1] - record.before[1] : 0;
        bool const ok = record.ran && gone;
        handler->PSendSysMessage("FIXTURE check {}: {}, object gone {}, in task {}, cleanup far +{}", player->GetName(),
                                 ok ? "ok" : "gap", gone ? 1 : 0, record.inTask ? 1 : 0, cleanupFar);
        return true;
    }

    // MC17a, a test's check of the cut: the player's far links of the families the cut ends (the census) and the
    // cuts naming it since the start. cut: ok when none is far and a cut names it; kept: ok when none is far and no
    // cut names it; far: ok when none is far (a follower's own trip may end its follow before a cut). MC17b: held is
    // the player's controlled units near or far (pet, totems, guardians, charm); gone: ok when none is far and it
    // holds none (a pet beyond sight or a totem left behind may go by their own rules before a cut); holds: ok when
    // none is far, it holds one and no cut names it. MC18: held and far also count the single-target and area auras,
    // the dynamic objects, the duel and the trade (far: and the formation); cut with a family (single_aura, area_aura,
    // dynobj, duel, trade, ..) needs a cut of that family. Reply "FIXTURE check <name>: ok|gap, far <n>[ [<family>
    // <n>, ..]], held <n>[ [<family> <n>, ..]], cuts <n>[ (<family> <yd> yd, ..)]". clear sets the cuts naming the
    // player so far aside for the later checks (a case's start teleport cuts what the bot left behind), reply
    // "REACH cutcheck <name>: ok, <n> earlier cuts set aside". MC19: petidle is ok when the player has a pet with no
    // victim, no attacker and no fight, petfights when its pet has one of them, reply "FIXTURE check <name>: ok|gap,
    // <mode> pet <0|1>, victim <0|1>, attackers <n>, in combat <0|1>"
    static bool HandleDebugReachCutCheckCommand(ChatHandler* handler, PlayerIdentifier id, std::string mode,
                                                Optional<std::string> family)
    {
        Player* player = id.GetConnectedPlayer();
        if (!player || !player->IsInWorld() ||
            (mode != "cut" && mode != "kept" && mode != "far" && mode != "gone" && mode != "holds" && mode != "clear" &&
             mode != "petidle" && mode != "petfights"))
        {
            handler->SendErrorMessage(
                "reach cutcheck: an online player, then cut, kept, far, gone, holds, petidle, petfights or clear");
            return false;
        }

        if (mode == "petidle" || mode == "petfights")
        {
            Pet const* const pet = player->GetPet();
            bool const victim = pet && pet->GetVictim();
            std::size_t const attackers = pet ? pet->getAttackers().size() : 0;
            bool const fighting = pet && pet->IsInCombat();
            bool const idle = !victim && !attackers && !fighting;
            bool const ok = pet && (mode == "petidle" ? idle : !idle);
            handler->PSendSysMessage("FIXTURE check {}: {}, {} pet {}, victim {}, attackers {}, in combat {}",
                                     player->GetName(), ok ? "ok" : "gap", mode, pet ? 1 : 0, victim ? 1 : 0, attackers,
                                     fighting ? 1 : 0);
            return true;
        }

        // The command runs on the world thread only, so the cuts set aside need no lock
        static std::unordered_map<std::uint64_t, std::vector<ReachCounter::CutRecord>> setAside;
        std::uint64_t const raw = player->GetGUID().GetRawValue();
        std::vector<ReachCounter::CutRecord> cuts = ReachCounter::CutsNaming(raw);
        if (mode == "clear")
        {
            setAside[raw] = cuts;
            lookupsAtClear[raw] = ChunkPass::LookupTotals();
            handler->PSendSysMessage("REACH cutcheck {}: ok, {} earlier cuts set aside", player->GetName(),
                                     cuts.size());
            return true;
        }
        if (auto const found = setAside.find(raw); found != setAside.end())
            for (ReachCounter::CutRecord const& earlier : found->second)
            {
                auto const same = std::find_if(cuts.begin(), cuts.end(),
                                               [&earlier](ReachCounter::CutRecord const& cut)
                                               {
                                                   return cut.unit == earlier.unit && cut.other == earlier.other &&
                                                          cut.family == earlier.family && cut.yards == earlier.yards;
                                               });
                if (same != cuts.end())
                    cuts.erase(same);
            }

        ReachCounter::LinkTally tally;
        ReachCounter::Census(*player, ReachCounter::LinkAction::Count, tally);
        std::uint32_t farLinks = 0;
        for (std::size_t family :
             {ReachCounter::LinkVictim, ReachCounter::LinkAttacker, ReachCounter::LinkCombatPvE,
              ReachCounter::LinkCombatPvP, ReachCounter::LinkThreat, ReachCounter::LinkFollow, ReachCounter::LinkCombo,
              ReachCounter::LinkPet, ReachCounter::LinkTotem, ReachCounter::LinkGuardian, ReachCounter::LinkControlled,
              ReachCounter::LinkCharmed, ReachCounter::LinkCharmer, ReachCounter::LinkSingleAura,
              ReachCounter::LinkAreaAura, ReachCounter::LinkDynObj, ReachCounter::LinkDuel, ReachCounter::LinkTrade,
              ReachCounter::LinkFormation})
            farLinks += tally.distant[family];
        std::uint32_t held = 0;
        std::string heldNamed;
        for (std::size_t family :
             {ReachCounter::LinkPet, ReachCounter::LinkTotem, ReachCounter::LinkGuardian, ReachCounter::LinkControlled,
              ReachCounter::LinkCharmed, ReachCounter::LinkSingleAura, ReachCounter::LinkAreaAura,
              ReachCounter::LinkDynObj, ReachCounter::LinkDuel, ReachCounter::LinkTrade})
            if (tally.seen[family])
            {
                held += tally.seen[family];
                char const* name = ReachCounter::LinkFamilyName(family);
                heldNamed += Acore::StringFormat("{}{} {}", heldNamed.empty() ? " [" : ", ", name ? name : "?",
                                                 tally.seen[family]);
            }
        if (!heldNamed.empty())
            heldNamed += "]";
        // Every family with a far end, these and the others (auras, objects: later steps), for the diagnosis
        std::string farNamed;
        for (std::size_t family = 0; family < ReachCounter::LinkFamilyMax; ++family)
            if (tally.distant[family])
            {
                char const* name = ReachCounter::LinkFamilyName(family);
                farNamed += Acore::StringFormat("{}{} {}", farNamed.empty() ? " [" : ", ", name ? name : "?",
                                                tally.distant[family]);
            }
        if (!farNamed.empty())
            farNamed += "]";

        std::string named;
        bool familyCut = !family;
        for (ReachCounter::CutRecord const& cut : cuts)
        {
            char const* name = ReachCounter::LinkFamilyName(cut.family);
            named += Acore::StringFormat("{}{} {:.0f} yd", named.empty() ? " (" : ", ", name ? name : "?", cut.yards);
            if (family && name && (*family == name || "link_" + *family == name))
                familyCut = true;
        }
        if (!named.empty())
            named += ")";

        bool ok = !farLinks;
        if (mode == "cut")
            ok = ok && !cuts.empty() && familyCut;
        else if (mode == "kept")
            ok = ok && cuts.empty();
        else if (mode == "gone")
            ok = ok && !held;
        else if (mode == "holds")
            ok = ok && held && cuts.empty();
        handler->PSendSysMessage("FIXTURE check {}: {}, far {}{}, held {}{}, cuts {}{}", player->GetName(),
                                 ok ? "ok" : "gap", farLinks, farNamed, held, heldNamed, cuts.size(), named);
        return true;
    }

    // MC18, a test's duel for the cut: the two players in a duel as the duel spell leaves it once both have accepted
    // (DuelInfo on both, in progress), without the arbiter's flag and the duel team: no out-of-bounds rule ends it
    // (Player::CheckDuelDistance needs the flag) and no fight follows. Reply "REACH duel <a>: ok, with <b>, <yd> yd"
    static bool HandleDebugReachDuelCommand(ChatHandler* handler, PlayerIdentifier firstId, PlayerIdentifier secondId)
    {
        Player* first = firstId.GetConnectedPlayer();
        Player* second = secondId.GetConnectedPlayer();
        if (!first || !second || first == second || !first->IsInWorld() || !second->IsInWorld() ||
            first->GetMap() != second->GetMap())
        {
            handler->SendErrorMessage("reach duel: two online players on one map");
            return false;
        }

        if (first->duel || second->duel)
        {
            handler->SendErrorMessage("REACH duel {}: error, a duel is open already", first->GetName());
            return false;
        }

        time_t const now = GameTime::GetGameTime().count();
        first->duel = std::make_unique<DuelInfo>(second, first, false);
        second->duel = std::make_unique<DuelInfo>(first, first, false);
        for (Player* player : {first, second})
        {
            player->duel->State = DUEL_STATE_IN_PROGRESS;
            player->duel->StartTime = now;
        }

        handler->PSendSysMessage("REACH duel {}: ok, with {}, {:.0f} yd", first->GetName(), second->GetName(),
                                 first->GetExactDist2d(second));
        return true;
    }

    // MC18, a test's open trade for the cut: the first player asks the second to trade as a client does
    // (WorldSession::HandleInitiateTradeOpcode with its checks: same side, 11 yd, both free), so both hold their trade
    // data. Reply "REACH trade <a>: ok, with <b>, <yd> yd"
    static bool HandleDebugReachTradeCommand(ChatHandler* handler, PlayerIdentifier firstId, PlayerIdentifier secondId)
    {
        Player* first = firstId.GetConnectedPlayer();
        Player* second = secondId.GetConnectedPlayer();
        if (!first || !second || first == second || !first->IsInWorld() || !second->IsInWorld())
        {
            handler->SendErrorMessage("reach trade: two online players");
            return false;
        }

        if (first->GetTrader() || second->GetTrader())
        {
            handler->SendErrorMessage("REACH trade {}: error, a trade is open already", first->GetName());
            return false;
        }

        WorldPacket request(CMSG_INITIATE_TRADE, 8);
        request << second->GetGUID();
        first->GetSession()->HandleInitiateTradeOpcode(request);
        if (first->GetTrader() != second || second->GetTrader() != first)
        {
            handler->SendErrorMessage("REACH trade {}: error, refused with {} at {:.0f} yd", first->GetName(),
                                      second->GetName(), first->GetExactDist2d(second));
            return false;
        }

        handler->PSendSysMessage("REACH trade {}: ok, with {}, {:.0f} yd", first->GetName(), second->GetName(),
                                 first->GetExactDist2d(second));
        return true;
    }

    // MC18, a test's ground effect for the cut: the player casts the spell (triggered) where it stands, and the dynamic
    // objects it made last the seconds given, so only the cut or that time ends them. Reply "REACH ground <name>: ok,
    // <n> dynamic objects of <spell> for <s> s"
    static bool HandleDebugReachGroundCommand(ChatHandler* handler, PlayerIdentifier id, uint32 spellId, uint32 seconds)
    {
        Player* player = id.GetConnectedPlayer();
        if (!player || !player->IsInWorld() || !sSpellMgr->GetSpellInfo(spellId) || !seconds)
        {
            handler->SendErrorMessage("reach ground: an online player, a spell id and seconds");
            return false;
        }

        std::list<DynamicObject*> const before = player->GetDynObjects();
        player->CastSpell(player, spellId, true);
        uint32 made = 0;
        for (DynamicObject* dynObject : player->GetDynObjects())
            if (std::ranges::find(before, dynObject) == before.end())
            {
                dynObject->SetDuration(int32(seconds * IN_MILLISECONDS));
                ++made;
            }

        if (!made)
        {
            handler->SendErrorMessage("REACH ground {}: error, {} made no dynamic object", player->GetName(), spellId);
            return false;
        }

        handler->PSendSysMessage("REACH ground {}: ok, {} dynamic objects of {} for {} s", player->GetName(), made,
                                 spellId, seconds);
        return true;
    }

    // MC18, a test's damage over time: the caster's aura of the spell on the target (Unit::AddAura), lasting the
    // seconds given. The target owns it; its caster is a link by id (MC16), which the cut leaves. Reply "REACH dot
    // <caster>: ok, <spell> on <target> for <s> s"
    static bool HandleDebugReachDotCommand(ChatHandler* handler, PlayerIdentifier casterId, PlayerIdentifier targetId,
                                           uint32 spellId, uint32 seconds)
    {
        Player* caster = casterId.GetConnectedPlayer();
        Player* target = targetId.GetConnectedPlayer();
        if (!caster || !target || caster == target || !caster->IsInWorld() || !target->IsInWorld() || !seconds)
        {
            handler->SendErrorMessage("reach dot: two online players, a spell id and seconds");
            return false;
        }

        Aura* aura = caster->AddAura(spellId, target);
        if (!aura)
        {
            handler->SendErrorMessage("REACH dot {}: error, {} not put on {}", caster->GetName(), spellId,
                                      target->GetName());
            return false;
        }

        aura->SetMaxDuration(int32(seconds * IN_MILLISECONDS));
        aura->SetDuration(int32(seconds * IN_MILLISECONDS));
        handler->PSendSysMessage("REACH dot {}: ok, {} on {} for {} s", caster->GetName(), spellId, target->GetName(),
                                 seconds);
        return true;
    }

    // MC18, a test's check that a damage over time on a far target still ticks: ok when the player holds the spell's
    // aura of another caster, that caster is out of reach (ReachCounter::Far) and a periodic effect of it has ticked at
    // least min times; MC16, near: the caster within reach instead (a control). Reply "FIXTURE check <name>: ok|gap,
    // aura <spell> 0|1, ticks <n>, caster <name|none> <yd> yd, far 0|1, hp <hp>/<max>"
    static bool HandleDebugReachTicksCommand(ChatHandler* handler, PlayerIdentifier id, uint32 spellId, uint32 min,
                                             Optional<std::string> mode)
    {
        Player* player = id.GetConnectedPlayer();
        if (!player || !player->IsInWorld() || (mode && *mode != "near"))
        {
            handler->SendErrorMessage("reach ticks: an online player, a spell id and a tick count");
            return false;
        }

        Aura* found = nullptr;
        auto const [first, last] = player->GetOwnedAuras().equal_range(spellId);
        for (auto owned = first; owned != last && !found; ++owned)
            if (owned->second->GetCasterGUID() != player->GetGUID())
                found = owned->second;

        uint32 ticks = 0;
        Unit* caster = nullptr;
        if (found)
        {
            for (uint8 i = 0; i < MAX_SPELL_EFFECTS; ++i)
                if (AuraEffect const* effect = found->GetEffect(i); effect && effect->IsPeriodic())
                    ticks = std::max(ticks, effect->GetTickNumber());
            caster = found->GetCaster();
        }

        bool const isFar = caster && ReachCounter::Far(*player, *caster);
        bool const ok = found && (mode ? caster && !isFar : isFar) && ticks >= min;
        handler->PSendSysMessage("FIXTURE check {}: {}, aura {} {}, ticks {}, caster {} {:.0f} yd, far {}, hp {}/{}",
                                 player->GetName(), ok ? "ok" : "gap", spellId, found ? 1 : 0, ticks,
                                 caster ? caster->GetName() : "none", caster ? player->GetExactDist2d(caster) : 0.0f,
                                 isFar ? 1 : 0, player->GetHealth(), player->GetMaxHealth());
        return true;
    }

    static bool HandleDebugLoSCommand(ChatHandler* handler)
    {
        if (Unit* unit = handler->getSelectedUnit())
        {
            Player* player = handler->GetSession()->GetPlayer();
            handler->PSendSysMessage("Checking LoS {} -> {}:", player->GetName(), unit->GetName());
            handler->PSendSysMessage("    VMAP LoS: {}", player->IsWithinLOSInMap(unit, VMAP::ModelIgnoreFlags::Nothing, LINEOFSIGHT_CHECK_VMAP) ? "clear" : "obstructed");
            handler->PSendSysMessage("    GObj LoS: {}", player->IsWithinLOSInMap(unit, VMAP::ModelIgnoreFlags::Nothing, LINEOFSIGHT_CHECK_GOBJECT_ALL) ? "clear" : "obstructed");
            handler->PSendSysMessage("{} is {}in line of sight of {}.", unit->GetName(), (player->IsWithinLOSInMap(unit) ? "" : "not "), player->GetName());
            return true;
        }

        return false;
    }

    static bool HandleDebugSetAuraStateCommand(ChatHandler* handler, Optional<AuraStateType> state, bool apply)
    {
        Unit* unit = handler->getSelectedUnit();
        if (!unit)
        {
            handler->SendErrorMessage(LANG_SELECT_CHAR_OR_CREATURE);
            return false;
        }

        if (!state)
        {
            // reset all states
            for (AuraStateType s : EnumUtils::Iterate<AuraStateType>())
                unit->ModifyAuraState(s, false);
            return true;
        }

        unit->ModifyAuraState(*state, apply);
        return true;
    }

    static bool HandleDebugSetValueCommand(ChatHandler* handler, uint32 index, Variant<uint32, float> value)
    {
        WorldObject* target = handler->getSelectedObject();
        if (!target)
        {
            handler->SendErrorMessage(LANG_SELECT_CHAR_OR_CREATURE);
            return false;
        }

        if (index >= target->GetValuesCount())
        {
            handler->PSendSysMessage(LANG_TOO_BIG_INDEX, index, target->GetGUID().ToString(), target->GetValuesCount());
            return false;
        }

        if (value.holds_alternative<uint32>())
        {
            target->SetUInt32Value(index, value.get<uint32>());
            handler->PSendSysMessage(LANG_SET_UINT_FIELD, target->GetGUID().ToString(), uint32(index), uint32(value));
        }
        else if (value.holds_alternative<float>())
        {
            target->SetFloatValue(index, value.get<float>());
            handler->PSendSysMessage(LANG_SET_FLOAT_FIELD, target->GetGUID().ToString(), static_cast<float>(index), uint32(value));
        }

        return true;
    }

    static bool HandleDebugGetValueCommand(ChatHandler* handler, uint32 index, bool isInt)
    {
        Unit* target = handler->getSelectedUnit();
        if (!target)
        {
            handler->SendErrorMessage(LANG_SELECT_CHAR_OR_CREATURE);
            return false;
        }

        ObjectGuid guid = target->GetGUID();

        if (index >= target->GetValuesCount())
        {
            handler->PSendSysMessage(LANG_TOO_BIG_INDEX, index, guid.ToString(), target->GetValuesCount());
            return false;
        }

        if (isInt)
        {
            uint32 value = target->GetUInt32Value(index);
            handler->PSendSysMessage(LANG_GET_UINT_FIELD, guid.ToString(), index, value);
        }
        else
        {
            float value = target->GetFloatValue(index);
            handler->PSendSysMessage(LANG_GET_FLOAT_FIELD, guid.ToString(), index, value);
        }

        return true;
    }

    static bool HandleDebugMod32ValueCommand(ChatHandler* handler, uint32 index, uint32 value)
    {
        if (index >= handler->GetPlayer()->GetValuesCount())
        {
            handler->PSendSysMessage(LANG_TOO_BIG_INDEX, index, handler->GetPlayer()->GetGUID().ToString(), handler->GetPlayer()->GetValuesCount());
            return false;
        }

        uint32 currentValue = handler->GetPlayer()->GetUInt32Value(index);

        currentValue += value;
        handler->GetPlayer()->SetUInt32Value(index, currentValue);

        handler->PSendSysMessage(LANG_CHANGE_32BIT_FIELD, index, currentValue);

        return true;
    }

    static bool HandleDebugUpdateCommand(ChatHandler* handler, uint32 index, Optional<uint32> value)
    {
        Unit* unit = handler->getSelectedUnit();
        if (!unit)
        {
            handler->SendErrorMessage(LANG_SELECT_CHAR_OR_CREATURE);
            return false;
        }

        if (!index)
            return true;

        // check index
        if (unit->IsPlayer())
        {
            if (index >= PLAYER_END)
                return true;
        }
        else if (index >= UNIT_END)
            return true;

        if (!value)
        {
            value = unit->GetUInt32Value(index);

            handler->PSendSysMessage(LANG_UPDATE, unit->GetGUID().ToString(), index, *value);
            return true;
        }

        unit->SetUInt32Value(index, *value);

        handler->PSendSysMessage(LANG_UPDATE_CHANGE, unit->GetGUID().ToString(), index, *value);
        return true;
    }

    static bool HandleDebugSet32BitCommand(ChatHandler* handler, uint32 index, uint8 bit)
    {
        WorldObject* target = handler->getSelectedObject();
        if (!target)
        {
            handler->SendErrorMessage(LANG_SELECT_CHAR_OR_CREATURE);
            return false;
        }

        if (bit > 32) // uint32 = 32 bits
            return false;

        uint32 value = bit ? 1 << (bit - 1) : 0;
        target->SetUInt32Value(index, value);

        handler->PSendSysMessage(LANG_SET_32BIT_FIELD, index, value);
        return true;
    }

    static bool HandleDebugMoveflagsCommand(ChatHandler* handler, Optional<uint32> moveFlags, Optional<uint32> moveFlagsExtra)
    {
        Unit* target = handler->getSelectedUnit();
        if (!target)
            target = handler->GetPlayer();

        if (!moveFlags)
        {
            //! Display case
            handler->PSendSysMessage(LANG_MOVEFLAGS_GET, target->GetUnitMovementFlags(), target->GetExtraUnitMovementFlags());
        }
        else
        {
            static uint32 const FlagsWithHandlers = MOVEMENTFLAG_MASK_HAS_PLAYER_STATUS_OPCODE |
                MOVEMENTFLAG_WALKING | MOVEMENTFLAG_SWIMMING |
                MOVEMENTFLAG_SPLINE_ENABLED;

            bool unhandledFlag = ((*moveFlags ^ target->GetUnitMovementFlags()) & ~FlagsWithHandlers) != 0;

            target->SetWalk((*moveFlags & MOVEMENTFLAG_WALKING) != 0);
            target->SetDisableGravity((*moveFlags & MOVEMENTFLAG_DISABLE_GRAVITY) != 0);
            target->SetSwim((*moveFlags & MOVEMENTFLAG_SWIMMING) != 0);
            target->SetCanFly((*moveFlags & MOVEMENTFLAG_CAN_FLY) != 0);
            target->SetWaterWalking((*moveFlags & MOVEMENTFLAG_WATERWALKING) != 0);
            target->SetFeatherFall((*moveFlags & MOVEMENTFLAG_FALLING_SLOW) != 0);
            target->SetHover((*moveFlags & MOVEMENTFLAG_HOVER) != 0);

            if (*moveFlags & (MOVEMENTFLAG_DISABLE_GRAVITY | MOVEMENTFLAG_CAN_FLY))
                *moveFlags &= ~MOVEMENTFLAG_FALLING;

            if (*moveFlags & MOVEMENTFLAG_ROOT)
            {
                target->SetControlled(true, UNIT_STATE_ROOT);
                *moveFlags &= ~MOVEMENTFLAG_MASK_MOVING;
            }

            if (target->HasUnitMovementFlag(MOVEMENTFLAG_SPLINE_ENABLED) && !(*moveFlags & MOVEMENTFLAG_SPLINE_ENABLED))
                target->StopMoving();

            if (unhandledFlag)
                target->SetUnitMovementFlags(*moveFlags);

            if (moveFlagsExtra)
            {
                target->SetExtraUnitMovementFlags(*moveFlagsExtra);
            }

            if (moveFlagsExtra || unhandledFlag)
                target->SendMovementFlagUpdate();

            handler->PSendSysMessage(LANG_MOVEFLAGS_SET, target->GetUnitMovementFlags(), target->GetExtraUnitMovementFlags());
        }

        return true;
    }

    static bool HandleDebugUnitStateCommand(ChatHandler* handler, uint32 unitState)
    {
        Unit* target = handler->getSelectedUnit();
        if (!target)
            target = handler->GetSession()->GetPlayer();

        target->ClearUnitState(target->GetUnitState());
        target->AddUnitState(unitState);

        return true;
    }

    static bool HandleWPGPSCommand(ChatHandler* handler, Optional<std::string> type)
    {
        Player* player = handler->GetSession()->GetPlayer();

        if (!type)
        {
            // waypoint_data - id, point, X, Y, Z, O, delay, move_type, action, action_chance, wpguid
            LOG_INFO("sql.dev", "(@PATH, XX, {:.3f}, {:.3f}, {:.5f}, {:.5f}, 0, 0, 0, 100, 0),", player->GetPositionX(), player->GetPositionY(), player->GetPositionZ(), player->GetOrientation());
        }

        if (type == "sai")
        {
            // waypoint (SAI) - entry, pointid, X, Y, Z, O, delay
            LOG_INFO("sql.dev", "(@PATH, XX, {:.3f}, {:.3f}, {:.5f}, {:.5f}, 0),", player->GetPositionX(), player->GetPositionY(), player->GetPositionZ(), player->GetOrientation());
        }

        handler->PSendSysMessage("Waypoint SQL written to SQL Developer log");
        return true;
    }

    static bool HandleDebugObjectCountCommand(ChatHandler* handler, Optional<uint32> mapId)
    {
        if (mapId)
        {
            sMapMgr->DoForAllMapsWithMapId(mapId.value(),
               [handler](Map* map) -> void
                {
                   HandleDebugObjectCountMap(handler, map);
                }
            );
        }
        else
        {
            sMapMgr->DoForAllMaps(
                [handler](Map* map) -> void
                {
                    HandleDebugObjectCountMap(handler, map);
                }
            );
        }

        return true;
    }

    class CreatureCountWorker
    {
    public:
        CreatureCountWorker() { }

        void Visit(std::unordered_map<ObjectGuid, Creature*>& creatureMap)
        {
            for (auto const& p : creatureMap)
            {
                uint32& count = creatureIds[p.second->GetEntry()];
                ++count;
            }
        }

        template<class T>
        void Visit(std::unordered_map<ObjectGuid, T*>&) { }

        std::vector<std::pair<uint32, uint32>> GetTopCreatureCount(uint32 count)
        {
            auto comp = [](std::pair<uint32, uint32> const& a, std::pair<uint32, uint32> const& b)
            {
                return a.second > b.second;
            };
            std::set<std::pair<uint32, uint32>, decltype(comp)> set(creatureIds.begin(), creatureIds.end(), comp);

            count = std::min(count, uint32(set.size()));
            std::vector<std::pair<uint32, uint32>> result(count);
            std::copy_n(set.begin(), count, result.begin());

            return result;
        }

    private:
        std::unordered_map<uint32, uint32> creatureIds;
    };

    static void HandleDebugObjectCountMap(ChatHandler* handler, Map* map)
    {
        handler->PSendSysMessage("Map Id: {} Name: '{}' Instance Id: {} Creatures: {} GameObjects: {} Update Objects: {}",
                map->GetId(), map->GetMapName(), map->GetInstanceId(),
                uint64(map->GetObjectsStore().Size<Creature>()),
                uint64(map->GetObjectsStore().Size<GameObject>()),
                uint64(map->GetUpdatableObjectsCount()));

        CreatureCountWorker worker;
        TypeContainerVisitor<CreatureCountWorker, MapStoredObjectTypesContainer> visitor(worker);
        visitor.Visit(map->GetObjectsStore());

        handler->PSendSysMessage("Top Creatures count:");

        for (auto&& p : worker.GetTopCreatureCount(5))
            handler->PSendSysMessage("Entry: {} Count: {}", p.first, p.second);
    }

    static bool HandleDebugDummyCommand(ChatHandler* handler)
    {
        handler->SendSysMessage("This command does nothing right now. Edit your local core (cs_debug.cpp) to make it do whatever you need for testing.");
        return true;
    }

    static bool HandleDebugMapDataCommand(ChatHandler* handler)
    {
        Cell cell(handler->GetPlayer()->GetPositionX(), handler->GetPlayer()->GetPositionY());
        Map* map = handler->GetPlayer()->GetMap();

        handler->PSendSysMessage("GridX {} GridY {}", cell.GridX(), cell.GridY());
        handler->PSendSysMessage("CellX {} CellY {}", cell.CellX(), cell.CellY());
        handler->PSendSysMessage("Created Grids: {} / {}", map->GetCreatedGridsCount(), MAX_NUMBER_OF_GRIDS * MAX_NUMBER_OF_GRIDS);
        handler->PSendSysMessage("Loaded Grids: {} / {}", map->GetLoadedGridsCount(), MAX_NUMBER_OF_GRIDS * MAX_NUMBER_OF_GRIDS);
        handler->PSendSysMessage("Created Cells In Grid: {} / {}", map->GetCreatedCellsInGridCount(cell.GridX(), cell.GridY()), MAX_NUMBER_OF_CELLS * MAX_NUMBER_OF_CELLS);
        handler->PSendSysMessage("Created Cells In Map: {} / {}", map->GetCreatedCellsInMapCount(), TOTAL_NUMBER_OF_CELLS_PER_MAP * TOTAL_NUMBER_OF_CELLS_PER_MAP);
        return true;
    }

    static bool HandleDebugBoundaryCommand(ChatHandler* handler, Optional<uint32> durationArg, Optional<EXACT_SEQUENCE("fill")> fill, Optional<EXACT_SEQUENCE("z")> checkZ)
    {
        Player* player = handler->GetPlayer();
        if (!player)
            return false;

        Creature* target = handler->getSelectedCreature();
        if (!target || !target->IsAIEnabled)
            return false;

        uint32 duration = durationArg.value_or(5 * IN_MILLISECONDS);
        if (duration > 180 * IN_MILLISECONDS) // arbitrary upper limit
            duration = 180 * IN_MILLISECONDS;

        int32 errMsg = target->AI()->VisualizeBoundary(duration, player, fill.has_value(), checkZ.has_value());
        if (errMsg > 0)
            handler->PSendSysMessage(errMsg);

        return true;
    }

    static bool HandleDebugVisibilityDataCommand(ChatHandler* handler)
    {
        Player* player = handler->GetPlayer();
        if (!player)
            return false;

        std::array<uint32, NUM_CLIENT_OBJECT_TYPES> objectByTypeCount = {};

        ObjectVisibilityContainer const& objectVisibilityContainer = player->GetObjectVisibilityContainer();
        for (auto const& kvPair : *objectVisibilityContainer.GetVisibleWorldObjectsMap())
        {
            WorldObject const* obj = kvPair.second;
            ++objectByTypeCount[obj->GetTypeId()];
        }

        uint32 zoneWideVisibleObjectsInZone = 0;
        if (ZoneWideVisibleWorldObjectsSet const* farVisibleSet = player->GetMap()->GetZoneWideVisibleWorldObjectsForZone(player->GetZoneId()))
            zoneWideVisibleObjectsInZone = farVisibleSet->size();

        handler->PSendSysMessage("Visibility Range: {}", player->GetVisibilityRange());
        handler->PSendSysMessage("Visible Creatures: {}", objectByTypeCount[TYPEID_UNIT]);
        handler->PSendSysMessage("Visible Players: {}", objectByTypeCount[TYPEID_PLAYER]);
        handler->PSendSysMessage("Visible GameObjects: {}", objectByTypeCount[TYPEID_GAMEOBJECT]);
        handler->PSendSysMessage("Visible DynamicObjects: {}", objectByTypeCount[TYPEID_DYNAMICOBJECT]);
        handler->PSendSysMessage("Visible Corpses: {}", objectByTypeCount[TYPEID_CORPSE]);
        handler->PSendSysMessage("Players we are visible to: {}", objectVisibilityContainer.GetVisiblePlayersMap().size());
        handler->PSendSysMessage("Zone wide visible objects in zone: {}", zoneWideVisibleObjectsInZone);
        return true;
    }

    static bool HandleDebugZoneStatsCommand(ChatHandler* handler, Optional<PlayerIdentifier> playerTarget)
    {
        if (!playerTarget)
            playerTarget = PlayerIdentifier::FromTargetOrSelf(handler);

        if (!playerTarget)
        {
            handler->SendErrorMessage(LANG_PLAYER_NOT_FOUND);
            return false;
        }

        Player* player = playerTarget->GetConnectedPlayer();

        if (!player)
        {
            handler->SendErrorMessage(LANG_PLAYER_NOT_FOUND);
            return false;
        }

        uint32 zoneId = player->GetZoneId();
        AreaTableEntry const* zoneEntry = sAreaTableStore.LookupEntry(zoneId);
        handler->PSendSysMessage("Player count in zone {} ({}): {}.", zoneId, (zoneEntry ? zoneEntry->area_name[LOCALE_enUS] : "<unknown>"), player->GetMap()->GetPlayerCountInZone(zoneId));
        return true;
    }

    static std::string GetLootSourceName(std::string const& type, uint32 lootId)
    {
        if (type == "creature" || type == "skinning" || type == "pickpocketing")
        {
            if (CreatureTemplate const* ct = sObjectMgr->GetCreatureTemplate(lootId))
                return ct->Name;
        }
        else if (type == "gameobject")
        {
            if (GameObjectTemplate const* gt = sObjectMgr->GetGameObjectTemplate(lootId))
                return gt->name;
        }
        else if (type == "item" || type == "disenchant" || type == "prospecting" || type == "milling")
        {
            if (ItemTemplate const* it = sObjectMgr->GetItemTemplate(lootId))
                return it->Name1;
        }
        else if (type == "fishing")
        {
            if (AreaTableEntry const* area = sAreaTableStore.LookupEntry(lootId))
                return area->area_name[LOCALE_enUS];
        }

        return "";
    }

    static char const* GetItemQualityName(uint32 quality)
    {
        static char const* const qualityNames[MAX_ITEM_QUALITY] =
        {
            "Poor", "Normal", "Uncommon", "Rare",
            "Epic", "Legendary", "Artifact", "Heirloom"
        };

        if (quality < MAX_ITEM_QUALITY)
            return qualityNames[quality];
        return "Unknown";
    }

    static void GenerateLoot(Loot& loot, LootTemplate const* tab,
        LootStore const& store, Player* player, std::string const& type, uint32 lootId)
    {
        loot.clear();
        loot.items.reserve(MAX_NR_LOOT_ITEMS);
        loot.quest_items.reserve(MAX_NR_QUEST_ITEMS);
        tab->Process(loot, store, LOOT_MODE_DEFAULT, player);

        if (type == "creature")
        {
            if (CreatureTemplate const* ct = sObjectMgr->GetCreatureTemplate(lootId))
                loot.generateMoneyLoot(ct->mingold, ct->maxgold);
        }
        else if (type == "gameobject")
        {
            if (GameObjectTemplateAddon const* addon = sObjectMgr->GetGameObjectTemplateAddon(lootId))
                loot.generateMoneyLoot(addon->mingold, addon->maxgold);
        }
        else if (type == "item")
        {
            if (ItemTemplate const* it = sObjectMgr->GetItemTemplate(lootId))
                loot.generateMoneyLoot(it->MinMoneyLoot, it->MaxMoneyLoot);
        }
    }

    static bool HandleDebugLootCommand(ChatHandler* handler, std::string type, uint32 lootId, Optional<uint32> count)
    {
        static std::unordered_map<std::string, LootStore*> const lootStoreMap =
        {
            { "creature",       &LootTemplates_Creature },
            { "gameobject",     &LootTemplates_Gameobject },
            { "fishing",        &LootTemplates_Fishing },
            { "item",           &LootTemplates_Item },
            { "pickpocketing",  &LootTemplates_Pickpocketing },
            { "skinning",       &LootTemplates_Skinning },
            { "disenchant",     &LootTemplates_Disenchant },
            { "prospecting",    &LootTemplates_Prospecting },
            { "milling",        &LootTemplates_Milling },
            { "spell",          &LootTemplates_Spell },
            { "reference",      &LootTemplates_Reference },
            { "mail",           &LootTemplates_Mail },
            { "player",         &LootTemplates_Player }
        };

        // Lowercase the type for case-insensitive matching
        std::transform(type.begin(), type.end(), type.begin(), ::tolower);

        auto itr = lootStoreMap.find(type);
        if (itr == lootStoreMap.end())
        {
            handler->SendErrorMessage(LANG_DEBUG_LOOT_INVALID_TYPE, type);
            return false;
        }

        LootStore const* store = itr->second;

        LootTemplate const* tab = store->GetLootFor(lootId);
        if (!tab)
        {
            handler->SendErrorMessage(LANG_DEBUG_LOOT_NO_TEMPLATE, type, lootId);
            return false;
        }

        uint32 iterations = std::min(count.value_or(1), uint32(100));
        if (iterations == 0)
            iterations = 1;

        Player* player = handler->GetPlayer();
        std::string sourceName = GetLootSourceName(type, lootId);

        // Single iteration - original behavior
        if (iterations == 1)
        {
            Loot loot;
            GenerateLoot(loot, tab, *store, player, type, lootId);

            handler->PSendSysMessage(LANG_DEBUG_LOOT_HEADER, type, sourceName, lootId);

            if (loot.items.empty() && loot.quest_items.empty() && loot.gold == 0)
            {
                handler->PSendSysMessage(LANG_DEBUG_LOOT_EMPTY);
                return true;
            }

            for (LootItem const& li : loot.items)
            {
                ItemTemplate const* proto = sObjectMgr->GetItemTemplate(li.itemid);
                std::string name = proto ? proto->Name1 : "Unknown";
                char const* qualityName = GetItemQualityName(proto ? proto->Quality : 0);
                handler->PSendSysMessage(LANG_DEBUG_LOOT_ITEM,
                    li.itemid, uint32(li.count), name, qualityName,
                    li.randomPropertyId, li.randomSuffix);
            }

            for (LootItem const& li : loot.quest_items)
            {
                ItemTemplate const* proto = sObjectMgr->GetItemTemplate(li.itemid);
                std::string name = proto ? proto->Name1 : "Unknown";
                char const* qualityName = GetItemQualityName(proto ? proto->Quality : 0);
                handler->PSendSysMessage(LANG_DEBUG_LOOT_ITEM_QUEST,
                    li.itemid, uint32(li.count), name, qualityName);
            }

            if (loot.gold > 0)
            {
                uint32 gold = loot.gold / 10000;
                uint32 silver = (loot.gold % 10000) / 100;
                uint32 copper = loot.gold % 100;
                handler->PSendSysMessage(LANG_DEBUG_LOOT_GOLD,
                    loot.gold, gold, silver, copper);
            }

            return true;
        }

        // Multi iteration - aggregate results
        struct ItemStats
        {
            uint32 totalCount = 0;
            uint32 timesDropped = 0;
            bool questItem = false;
        };

        std::map<uint32, ItemStats> itemStats;
        uint64 totalGold = 0;

        for (uint32 i = 0; i < iterations; ++i)
        {
            Loot loot;
            GenerateLoot(loot, tab, *store, player, type, lootId);

            std::set<uint32> seenThisRun;

            for (LootItem const& li : loot.items)
            {
                itemStats[li.itemid].totalCount += li.count;
                if (seenThisRun.insert(li.itemid).second)
                    itemStats[li.itemid].timesDropped++;
            }

            for (LootItem const& li : loot.quest_items)
            {
                itemStats[li.itemid].totalCount += li.count;
                itemStats[li.itemid].questItem = true;
                if (seenThisRun.insert(li.itemid).second)
                    itemStats[li.itemid].timesDropped++;
            }

            totalGold += loot.gold;
        }

        handler->PSendSysMessage(LANG_DEBUG_LOOT_HEADER_MULTI,
            type, sourceName, lootId, iterations);

        if (itemStats.empty() && totalGold == 0)
        {
            handler->PSendSysMessage(LANG_DEBUG_LOOT_EMPTY);
            return true;
        }

        for (auto const& [itemId, stats] : itemStats)
        {
            ItemTemplate const* proto = sObjectMgr->GetItemTemplate(itemId);
            std::string name = proto ? proto->Name1 : "Unknown";
            char const* qualityName = GetItemQualityName(proto ? proto->Quality : 0);
            uint32 dropPct = (stats.timesDropped * 10000) / iterations;

            if (stats.questItem)
                handler->PSendSysMessage(LANG_DEBUG_LOOT_ITEM_QUEST_MULTI,
                    itemId, stats.totalCount, name, qualityName,
                    stats.timesDropped, iterations, dropPct / 100, dropPct % 100);
            else
                handler->PSendSysMessage(LANG_DEBUG_LOOT_ITEM_MULTI,
                    itemId, stats.totalCount, name, qualityName,
                    stats.timesDropped, iterations, dropPct / 100, dropPct % 100);
        }

        if (totalGold > 0)
        {
            uint32 avgGold = static_cast<uint32>(totalGold / iterations);
            uint32 gold = avgGold / 10000;
            uint32 silver = (avgGold % 10000) / 100;
            uint32 copper = avgGold % 100;
            handler->PSendSysMessage(LANG_DEBUG_LOOT_GOLD_MULTI,
                avgGold, gold, silver, copper, iterations);
        }

        return true;
    }

    static bool HandleDebugFactionChangeCommand(ChatHandler* handler, Optional<PlayerIdentifier> playerTarget)
    {
        if (!playerTarget)
            playerTarget = PlayerIdentifier::FromTarget(handler);

        if (!playerTarget)
        {
            handler->SendErrorMessage(LANG_PLAYER_NOT_FOUND);
            return false;
        }

        ObjectGuid guid = playerTarget->GetGUID();
        std::string name = playerTarget->GetName();

        CharacterCacheEntry const* playerData = sCharacterCache->GetCharacterCacheByGuid(guid);
        if (!playerData)
        {
            handler->SendErrorMessage(LANG_PLAYER_NOT_FOUND);
            return false;
        }

        // Query at_login flags and money from the database (synchronous)
        CharacterDatabasePreparedStatement* stmt = CharacterDatabase.GetPreparedStatement(CHAR_SEL_CHAR_AT_LOGIN_TITLES_MONEY);
        stmt->SetData(0, guid.GetCounter());
        PreparedQueryResult result = CharacterDatabase.Query(stmt);

        if (!result)
        {
            handler->SendErrorMessage(LANG_PLAYER_NOT_FOUND);
            return false;
        }

        Field* fields = result->Fetch();
        uint32 atLoginFlags = fields[0].Get<uint16>();
        uint32 money = fields[2].Get<uint32>();

        // Header
        handler->PSendSysMessage(LANG_DEBUG_FACTIONCHANGE_HEADER, name, guid.GetCounter());

        // AT_LOGIN flags
        bool hasFactionFlag = (atLoginFlags & AT_LOGIN_CHANGE_FACTION) != 0;
        bool hasRaceFlag = (atLoginFlags & AT_LOGIN_CHANGE_RACE) != 0;

        if (hasFactionFlag)
            handler->PSendSysMessage(LANG_DEBUG_FACTIONCHANGE_FLAG_FACTION);
        if (hasRaceFlag)
            handler->PSendSysMessage(LANG_DEBUG_FACTIONCHANGE_FLAG_RACE);
        if (!hasFactionFlag && !hasRaceFlag)
            handler->PSendSysMessage(LANG_DEBUG_FACTIONCHANGE_FLAG_NONE);

        // Faction-change-only checks (guild, arena captain, mail, auctions)
        if (hasFactionFlag)
        {
            // Guild check
            if (playerData->GuildId && !sWorld->getBoolConfig(CONFIG_ALLOW_TWO_SIDE_INTERACTION_GUILD))
            {
                std::string guildName = sGuildMgr->GetGuildNameById(playerData->GuildId);
                handler->PSendSysMessage(LANG_DEBUG_FACTIONCHANGE_GUILD_FAIL, guildName);
            }
            else
                handler->PSendSysMessage(LANG_DEBUG_FACTIONCHANGE_GUILD_OK);

            // Arena team captain check
            if (sArenaTeamMgr->GetArenaTeamByCaptain(guid))
                handler->PSendSysMessage(LANG_DEBUG_FACTIONCHANGE_ARENA_CAPTAIN_FAIL);
            else
                handler->PSendSysMessage(LANG_DEBUG_FACTIONCHANGE_ARENA_CAPTAIN_OK);

            // Mail check
            if (playerData->MailCount)
                handler->PSendSysMessage(LANG_DEBUG_FACTIONCHANGE_MAIL_FAIL, playerData->MailCount);
            else
                handler->PSendSysMessage(LANG_DEBUG_FACTIONCHANGE_MAIL_OK);

            // Auction check - mirrors CharacterHandler.cpp logic
            // AH faction IDs: 0 = neutral, 12 = alliance, 29 = horde
            bool hasAuctions = false;
            for (uint8 i = 0; i < 2; ++i)
            {
                AuctionHouseObject* auctionHouse = sAuctionMgr->GetAuctionsMap(
                    i == 0 ? 0 : (((1 << (playerData->Race - 1)) & sRaceMgr->GetAllianceRaceMask()) ? 12 : 29));

                for (auto const& [auID, Aentry] : auctionHouse->GetAuctions())
                {
                    if (Aentry && (Aentry->owner == guid || Aentry->bidder == guid))
                    {
                        hasAuctions = true;
                        break;
                    }
                }

                if (hasAuctions)
                    break;
            }

            if (hasAuctions)
                handler->PSendSysMessage(LANG_DEBUG_FACTIONCHANGE_AUCTION_FAIL);
            else
                handler->PSendSysMessage(LANG_DEBUG_FACTIONCHANGE_AUCTION_OK);
        }
        else
        {
            handler->PSendSysMessage(LANG_DEBUG_FACTIONCHANGE_NA);
        }

        // Gold limit check
        uint32 maxMoney = sWorld->getIntConfig(CONFIG_CHANGE_FACTION_MAX_MONEY);
        if (maxMoney && money > maxMoney)
            handler->PSendSysMessage(LANG_DEBUG_FACTIONCHANGE_GOLD_FAIL, money, maxMoney);
        else if (maxMoney)
            handler->PSendSysMessage(LANG_DEBUG_FACTIONCHANGE_GOLD_OK, money, maxMoney);
        else
            handler->PSendSysMessage(LANG_DEBUG_FACTIONCHANGE_GOLD_NOLIMIT, money);

        return true;
    }
};

void AddSC_debug_commandscript()
{
    new debug_commandscript();
    new debug_kill_reward_playerscript();
}
