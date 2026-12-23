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

#include "CreatureGroups.h"
#include "ChunkPass.h"
#include "Creature.h"
#include "CreatureAI.h"
#include "GameTime.h"
#include "Log.h"
#include "Map.h"
#include "MoveSplineInit.h"
#include "ObjectMgr.h"
#include "QueryResult.h"
#include "ReachCounter.h"
#include "Timer.h"
#include "WaypointMgr.h"
#include <algorithm>

namespace
{
// Map chunks MC18: the members a walk reads, copied under the map's list lock (a member that leaves the world in
// another chunk task erases itself, CreatureGroup::RemoveMember); inside a chunk task a member out of the acting
// creature's reach is skipped, as a far unit is absent (R1). The head, the tail and the world thread see them all. No
// acting creature (a formation without its leader): the members as they are
CreatureGroup::CreatureGroupMemberType ReachableMembers(CreatureGroup::CreatureGroupMemberType const& members,
                                                        Creature const* actor)
{
    Map const* const map = actor ? actor->FindMap() : nullptr;
    if (!map)
        return members;

    CreatureGroup::CreatureGroupMemberType reachable;
    {
        Map::ListGuard const guard(*map);
        reachable = members;
    }

    if (ChunkPass::TaskOn(*map))
        std::erase_if(reachable, [actor](auto const& member)
                      { return member.first && member.first != actor && ReachCounter::Far(*actor, *member.first); });
    return reachable;
}

// A write of the member list (and the leader) under the map's list lock: it is the formation's shared list
template <typename Write>
void UnderListLock(Creature const* member, Write&& write)
{
    if (Map const* const map = member->FindMap())
    {
        Map::ListGuard const guard(*map);
        write();
    }
    else
        write();
}
}  // namespace

FormationMgr::~FormationMgr()
{
}

FormationMgr* FormationMgr::instance()
{
    static FormationMgr instance;
    return &instance;
}

void FormationMgr::AddCreatureToGroup(uint32 groupId, Creature* member)
{
    Map* map = member->FindMap();
    if (!map)
    {
        return;
    }

    // The find and the insert of a new group in one block under the map's list lock (map-chunks MC12a)
    CreatureGroup* group = nullptr;
    bool created = false;
    {
        Map::ListGuard const guard(*map);
        CreatureGroupHolderType::iterator itr = map->CreatureGroupHolder.find(groupId);
        if (itr != map->CreatureGroupHolder.end())
            group = itr->second;
        else
        {
            group = new CreatureGroup(groupId);
            map->CreatureGroupHolder[groupId] = group;
            created = true;
        }
    }

    if (created)
        LOG_DEBUG("entities.unit", "Group not found: {}. Creating new group.", groupId);
    else
        LOG_DEBUG("entities.unit", "Group found: {}, inserting creature {}, Group InstanceID {}", groupId,
                  member->GetGUID().ToString(), member->GetInstanceId());

    group->AddMember(member);
}

void FormationMgr::RemoveCreatureFromGroup(CreatureGroup* group, Creature* member)
{
    LOG_DEBUG("entities.unit", "Deleting member pointer to spawnId: {} from group {}", member->GetSpawnId(), group->GetId());
    group->RemoveMember(member);

    if (group->IsEmpty())
    {
        Map* map = member->FindMap();
        if (!map)
        {
            return;
        }

        LOG_DEBUG("entities.unit", "Deleting group with InstanceID {}", member->GetInstanceId());
        {
            Map::ListGuard const guard(*map);
            map->CreatureGroupHolder.erase(group->GetId());
        }
        delete group;
    }
}

void FormationMgr::LoadCreatureFormations()
{
    uint32 const oldMSTime = getMSTime();
    CreatureGroupMap.clear();
    CreatureGroupMembers.clear();

    //Get group data
    QueryResult result = WorldDatabase.Query("SELECT leaderGUID, memberGUID, dist, angle, groupAI, point_1, point_2 FROM creature_formations ORDER BY leaderGUID");
    if (!result)
    {
        LOG_WARN("server.loading", ">> Loaded 0 creatures in formations. DB table `creature_formations` is empty!");
        LOG_INFO("server.loading", " ");
        return;
    }

    uint32 count = 0;
    do
    {
        Field const* fields = result->Fetch();

        //Load group member data
        FormationInfo group_member;
        group_member.leaderGUID            = fields[0].Get<uint32>();
        ObjectGuid::LowType const memberGUID = fields[1].Get<uint32>();
        float const follow_dist             = fields[2].Get<float>();
        float const follow_angle            = fields[3].Get<float>() * (static_cast<float>(M_PI) / 180);
        group_member.groupAI               = fields[4].Get<uint16>();
        group_member.point_1               = fields[5].Get<uint16>();
        group_member.point_2               = fields[6].Get<uint16>();

        //If creature is group leader we may skip loading of dist/angle
        if (group_member.leaderGUID != memberGUID)
        {
            // Members can have 0 AI flags, same as the leader: the creature is then only grouped,
            // without any of the shared assist, evade or follow behaviour
            if (group_member.groupAI &&
                !group_member.HasGroupFlag(std::underlying_type_t<GroupAIFlags>(GroupAIFlags::GROUP_AI_FLAG_SUPPORTED)))
            {
                LOG_ERROR("sql.sql", "creature_formations table leader guid {} and member guid {} has unsupported GroupAI flag value ({}). Skipped", group_member.leaderGUID, memberGUID, group_member.groupAI);
                continue;
            }

            if (!group_member.HasGroupFlag(std::underlying_type_t<GroupAIFlags>(GroupAIFlags::GROUP_AI_FLAG_FOLLOW_LEADER)) && (follow_dist > 0.0f || follow_angle > 0.0f))
            {
                LOG_ERROR("sql.sql", "creature_formations table member guid {} and leader guid {} cannot have follow distance or follow angle because don't have GROUP_AI_FLAG_FOLLOW_LEADER flag. Values are not gonna be used", memberGUID, group_member.leaderGUID);
                group_member.follow_dist       = 0.0f;
                group_member.follow_angle      = 0.0f;
            }
            else
            {
                group_member.follow_dist       = follow_dist;
                group_member.follow_angle      = follow_angle;
            }
        }
        else
        {
            // Leader can have 0 AI flags - its allowed
            if (group_member.groupAI && !group_member.HasGroupFlag(std::underlying_type_t<GroupAIFlags>(GroupAIFlags::GROUP_AI_FLAG_SUPPORTED)))
            {
                LOG_ERROR("sql.sql", "creature_formations table leader guid {} and member guid {} has unsupported GroupAI flag value ({}). Skipped", group_member.leaderGUID, memberGUID, group_member.groupAI);
                continue;
            }

            group_member.follow_dist       = 0.0f;
            group_member.follow_angle      = 0.0f;
            if (follow_dist > 0.0f || follow_angle > 0.0f)
            {
                LOG_ERROR("sql.sql", "creature_formations table member guid {} and leader guid {} cannot have follow distance or follow angle. Values are not gonna be used", memberGUID, group_member.leaderGUID);
            }
        }

        if (!sObjectMgr->GetCreatureData(group_member.leaderGUID))
        {
            LOG_ERROR("sql.sql", "creature_formations table leader guid {} incorrect (does not exist). Skipped", group_member.leaderGUID);
            continue;
        }

        if (!sObjectMgr->GetCreatureData(memberGUID))
        {
            LOG_ERROR("sql.sql", "creature_formations table member guid {} incorrect (does not exist). Skipped", memberGUID);
            continue;
        }

        CreatureGroupMap[memberGUID] = group_member;
        CreatureGroupMembers[group_member.leaderGUID].push_back(memberGUID);
        ++count;
    } while (result->NextRow());

    LOG_INFO("server.loading", ">> Loaded {} Creatures In Formations in {} ms", count, GetMSTimeDiffToNow(oldMSTime));
    LOG_INFO("server.loading", " ");
}

void CreatureGroup::AddMember(Creature* member)
{
    LOG_DEBUG("entities.unit", "CreatureGroup::AddMember: Adding unit {}.", member->GetGUID().ToString());

    //Check if it is a leader
    bool const leader = member->GetSpawnId() == m_groupID;
    if (leader)
        LOG_DEBUG("entities.unit", "Unit {} is formation leader. Adding group.", member->GetGUID().ToString());

    FormationInfo const& info = sFormationMgr->CreatureGroupMap.find(member->GetSpawnId())->second;
    UnderListLock(member,
                  [&]
                  {
                      if (leader)
                          m_leader = member;
                      m_members[member] = info;
                  });
    member->SetFormation(this);
}

void CreatureGroup::RemoveMember(Creature* member)
{
    bool const leader = m_leader == member;
    if (leader)
        RemoveFormationMovement();

    UnderListLock(member,
                  [&]
                  {
                      if (leader)
                          m_leader = nullptr;
                      m_members.erase(member);
                  });
    member->SetFormation(nullptr);
}

void CreatureGroup::MemberEngagingTarget(Creature* member, Unit* target)
{
    uint8 const groupAI = sFormationMgr->CreatureGroupMap[member->GetSpawnId()].groupAI;
    if (member == m_leader)
    {
        if (!(groupAI & std::underlying_type_t<GroupAIFlags>(GroupAIFlags::GROUP_AI_FLAG_MEMBER_ASSIST_LEADER)))
        {
            return;
        }
    }
    else if (!(groupAI & std::underlying_type_t<GroupAIFlags>(GroupAIFlags::GROUP_AI_FLAG_LEADER_ASSIST_MEMBER)))
    {
        return;
    }

    for (auto const& itr : ReachableMembers(m_members, member))
    {
        Creature* pMember = itr.first;
        if (!pMember)
        {
            continue;
        }

        if (pMember == member || !pMember->IsAlive() || pMember->GetVictim())
        {
            continue;
        }

        if (pMember == m_leader && !(groupAI & std::underlying_type_t<GroupAIFlags>(GroupAIFlags::GROUP_AI_FLAG_LEADER_ASSIST_MEMBER)))
        {
            continue;
        }

        if (pMember->IsValidAttackTarget(target))
        {
            pMember->EngageWithTarget(target);
        }
    }
}

Unit* CreatureGroup::GetNewTargetForMember(Creature* member)
{
    uint8 const groupAI = sFormationMgr->CreatureGroupMap[member->GetSpawnId()].groupAI;
    if (!(groupAI & std::underlying_type_t<GroupAIFlags>(GroupAIFlags::GROUP_AI_FLAG_ACQUIRE_NEW_TARGET_ON_EVADE)))
    {
        return nullptr;
    }

    if (member == m_leader)
    {
        if (!(groupAI & std::underlying_type_t<GroupAIFlags>(GroupAIFlags::GROUP_AI_FLAG_MEMBER_ASSIST_LEADER)))
        {
            return nullptr;
        }
    }
    else if (!(groupAI & std::underlying_type_t<GroupAIFlags>(GroupAIFlags::GROUP_AI_FLAG_LEADER_ASSIST_MEMBER)))
    {
        return nullptr;
    }

    for (auto const& itr : ReachableMembers(m_members, member))
    {
        Creature* pMember = itr.first;
        if (!pMember)
        {
            continue;
        }

        if (pMember == member || !pMember->IsAlive() || !pMember->GetVictim())
        {
            continue;
        }

        if (pMember == m_leader && !(groupAI & std::underlying_type_t<GroupAIFlags>(GroupAIFlags::GROUP_AI_FLAG_MEMBER_ASSIST_LEADER)))
        {
            continue;
        }

        if (member->IsValidAttackTarget(pMember->GetVictim()))
        {
            return pMember->GetVictim();
        }
    }

    return nullptr;
}

void CreatureGroup::MemberEvaded(Creature* member)
{
    uint8 const groupAI = sFormationMgr->CreatureGroupMap[member->GetSpawnId()].groupAI;
    if (!(groupAI & std::underlying_type_t<GroupAIFlags>(GroupAIFlags::GROUP_AI_FLAG_EVADE_MASK)))
    {
        return;
    }

    // Copy the member list first: Respawn() below takes the member out of the
    // world, which erases it from m_members and would invalidate this loop.
    CreatureGroupMemberType members = ReachableMembers(m_members, member);

    for (auto const& itr : members)
    {
        Creature* pMember = itr.first;
        // This should never happen
        if (!pMember)
            continue;

        // A previous member's Respawn() or EnterEvadeMode() may have removed
        // this one from the group already.
        if (pMember->GetFormation() != this)
            continue;

        if (pMember == member || pMember->IsInEvadeMode() || !itr.second.HasGroupFlag(std::underlying_type_t<GroupAIFlags>(GroupAIFlags::GROUP_AI_FLAG_EVADE_MASK)))
            continue;

        // EVADE_TOGETHER and RESPAWN_ON_EVADE are independent: living members evade, dead members respawn.
        if (pMember->IsAlive())
        {
            if (!itr.second.HasGroupFlag(
                    std::underlying_type_t<GroupAIFlags>(GroupAIFlags::GROUP_AI_FLAG_EVADE_TOGETHER)))
                continue;

            if (!pMember->IsInCombat())
                continue;

            if (pMember->IsAIEnabled)
                if (CreatureAI* pMemberAI = pMember->AI())
                    pMemberAI->EnterEvadeMode();
        }
        else
        {
            if (!itr.second.HasGroupFlag(
                    std::underlying_type_t<GroupAIFlags>(GroupAIFlags::GROUP_AI_FLAG_RESPAWN_ON_EVADE)))
                continue;

            if (itr.second.HasGroupFlag(std::underlying_type_t<GroupAIFlags>(GroupAIFlags::GROUP_AI_FLAG_DONT_RESPAWN_LEADER_ON_EVADE)) && pMember == m_leader)
                continue;

            pMember->Respawn();
        }
    }

    RespawnRemovedMembers(member->GetMap());
}

// In dynamic respawn mode a creature is removed from the world once its corpse decays, and RemoveFromWorld drops it
// from this group, so members waiting in the map's respawn store are no longer in m_members. Move their stored
// respawn time to now: ProcessRespawns() recreates them on its next check and they rejoin the group when loaded.
void CreatureGroup::RespawnRemovedMembers(Map* map)
{
    auto const membersItr = sFormationMgr->CreatureGroupMembers.find(m_groupID);
    if (membersItr == sFormationMgr->CreatureGroupMembers.end())
        return;

    time_t now = GameTime::GetGameTime().count();
    for (ObjectGuid::LowType spawnId : membersItr->second)
    {
        bool const inWorld = std::any_of(m_members.begin(), m_members.end(), [spawnId](auto const& itr)
        {
            return itr.first->GetSpawnId() == spawnId;
        });
        if (inWorld)
            continue;

        auto const infoItr = sFormationMgr->CreatureGroupMap.find(spawnId);
        if (infoItr == sFormationMgr->CreatureGroupMap.end())
            continue;

        FormationInfo const& info = infoItr->second;
        if (!info.HasGroupFlag(std::underlying_type_t<GroupAIFlags>(GroupAIFlags::GROUP_AI_FLAG_RESPAWN_ON_EVADE)))
            continue;

        if (spawnId == m_groupID && info.HasGroupFlag(
                std::underlying_type_t<GroupAIFlags>(GroupAIFlags::GROUP_AI_FLAG_DONT_RESPAWN_LEADER_ON_EVADE)))
            continue;

        // Only creatures with a respawn still pending on this map: one without a stored time (alive, never loaded)
        // is left alone, one already due (evade cascade of the same tick) is left to ProcessRespawns().
        if (map->GetCreatureRespawnTime(spawnId) <= now)
            continue;

        map->SaveCreatureRespawnTime(spawnId, now);
    }
}

void CreatureGroup::FormationReset(bool dismiss, bool initMotionMaster)
{
    CreatureGroupMemberType const members = ReachableMembers(m_members, m_leader);
    if (members.size() && !(members.begin()->second.HasGroupFlag(
                              std::underlying_type_t<GroupAIFlags>(GroupAIFlags::GROUP_AI_FLAG_FOLLOW_LEADER))))
        return;

    for (auto const& itr : members)
    {
        Creature* member = itr.first;
        if (member && member != m_leader && member->IsAlive())
        {
            if (initMotionMaster)
            {
                if (dismiss)
                    member->GetMotionMaster()->MovementExpiredOnSlot(MOTION_SLOT_IDLE, false);
                else
                    member->GetMotionMaster()->MoveIdle();

                LOG_DEBUG("entities.unit", "Set {} movement for member {}", dismiss ? "default" : "idle", member->GetGUID().ToString());
            }
        }
    }
    m_Formed = !dismiss;
}

void CreatureGroup::LeaderStartedMoving()
{
    if (!m_leader)
        return;

    for (auto const& itr : ReachableMembers(m_members, m_leader))
    {
        Creature* member = itr.first;
        FormationInfo const& pFormationInfo = itr.second;
        if (member == m_leader || !member->IsAlive() || member->GetVictim() || !pFormationInfo.HasGroupFlag(std::underlying_type_t<GroupAIFlags>(GroupAIFlags::GROUP_AI_FLAG_FOLLOW_LEADER)))
            continue;

        if (member->HasUnitState(UNIT_STATE_NOT_MOVE) || member->isPossessed() || member->HasUnitFlag(UNIT_FLAG_PLAYER_CONTROLLED))
            continue;

        float const followAngle = pFormationInfo.follow_angle;
        float const followDist = pFormationInfo.follow_dist;

        if (!member->HasUnitState(UNIT_STATE_FOLLOW_MOVE))
            member->GetMotionMaster()->MoveFormation(m_leader, followDist, followAngle, pFormationInfo.point_1, pFormationInfo.point_2);
    }
}

bool CreatureGroup::CanLeaderStartMoving() const
{
    for (auto const& itr : ReachableMembers(m_members, m_leader))
    {
        // Only a member that follows the leader can hold it back. One that walks its own path or
        // holds a spawn never rejoins the formation, so waiting on it just stalls the leader for
        // as long as that member is fighting.
        if (!itr.second.HasGroupFlag(std::underlying_type_t<GroupAIFlags>(GroupAIFlags::GROUP_AI_FLAG_FOLLOW_LEADER)))
            continue;

        if (itr.first && itr.first != m_leader && itr.first->IsAlive())
            if (itr.first->IsEngaged() || itr.first->IsInEvadeMode())
                return false;
    }

    return true;
}

void CreatureGroup::RemoveFormationMovement()
{
    for (auto const& itr : ReachableMembers(m_members, m_leader))
    {
        Creature* member = itr.first;
        if (!member || member == m_leader)
            continue;

        if (member->GetMotionMaster()->GetMotionSlotType(MOTION_SLOT_IDLE) == FORMATION_MOTION_TYPE)
            member->GetMotionMaster()->MovementExpiredOnSlot(MOTION_SLOT_IDLE, false);
    }
}

void CreatureGroup::DespawnFormation(Milliseconds timeToDespawn /*=0ms*/, Seconds forcedRespawnTimer /*=0s*/)
{
    // Copy the member list first: DespawnOrUnsummon() takes the member out of
    // the world, which erases it from m_members and would invalidate this loop.
    CreatureGroupMemberType members = ReachableMembers(m_members, m_leader);

    for (auto const& itr : members)
    {
        if (itr.first && itr.first->GetFormation() == this)
            itr.first->DespawnOrUnsummon(timeToDespawn, forcedRespawnTimer);
    }
}

void CreatureGroup::RespawnFormation(bool force)
{
    // Copy the member list first: Respawn() takes the member out of the world,
    // which erases it from m_members and would invalidate this loop.
    CreatureGroupMemberType members = ReachableMembers(m_members, m_leader);

    for (auto const& itr : members)
    {
        if (itr.first && itr.first->GetFormation() == this && !itr.first->IsAlive())
        {
            itr.first->Respawn(force);
        }
    }
}

bool CreatureGroup::IsFormationInCombat()
{
    for (auto const& itr : ReachableMembers(m_members, m_leader))
    {
        if (itr.first && itr.first->IsInCombat())
        {
            return true;
        }
    }

    return false;
}

bool CreatureGroup::IsAnyMemberAlive(bool ignoreLeader /*= false*/)
{
    for (auto const& itr : ReachableMembers(m_members, m_leader))
    {
        if (itr.first && itr.first->IsAlive())
        {
            if (!ignoreLeader || itr.first != m_leader)
            {
                return true;
            }
        }
    }

    return false;
}
