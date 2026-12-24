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

#ifndef ZONE_SCRIPT_H_
#define ZONE_SCRIPT_H_

#include "Creature.h"
#include <mutex>

class GameObject;

class ZoneScript
{
public:
    ZoneScript() {}
    virtual ~ZoneScript() {}

    virtual uint32 GetCreatureEntry(ObjectGuid::LowType /*guidlow*/, CreatureData const* data) { return data->id; }
    virtual uint32 GetGameObjectEntry(ObjectGuid::LowType /*guidlow*/, uint32 entry) { return entry; }

    // map-chunks-2 MD9: how the core calls into a script. Each takes the script's lock (GetScriptLock) and calls the
    // script's own function of that name, which is protected, so a caller cannot leave the lock out
    void CallOnCreatureCreate(Creature* creature);
    void CallOnCreatureRemove(Creature* creature);
    void CallOnGameObjectCreate(GameObject* go);
    void CallOnGameObjectRemove(GameObject* go);
    void CallOnUnitDeath(Unit* unit);
    void CallOnCreatureEvade(Creature* creature);
    void CallProcessEvent(WorldObject* obj, uint32 eventId);

    //All-purpose data storage 64 bit
    virtual ObjectGuid GetGuidData(uint32 /*DataId*/) const { return ObjectGuid::Empty; }
    virtual void SetGuidData(uint32 /*DataId*/, ObjectGuid /*Value*/) {}

    virtual uint64 GetData64(uint32 /*DataId*/) const { return 0; }
    virtual void SetData64(uint32 /*DataId*/, uint64 /*Value*/) {}

    //All-purpose data storage 32 bit
    virtual uint32 GetData(uint32 /*DataId*/) const { return 0; }
    virtual void SetData(uint32 /*DataId*/, uint32 /*Value*/) {}

    // map-chunks MC23: the lock a script holds while the core calls it, so tasks of one map can call it at once
    // (outdoor PvP and the battlefield: their stores and player sets are shared); none by default. It is recursive,
    // since a callback may summon and so call the script again. Every outdoor PvP script returns one lock
    // (OutdoorPvPMgr::_lock), the battlefield its own. Order: the battlefield's lock, then the outdoor PvP lock (a flag
    // aura removed in the battlefield calls OutdoorPvPMgr::HandleDropFlag), then the map's list lock
    virtual std::recursive_mutex* GetScriptLock() { return nullptr; }

protected:
    virtual void OnCreatureCreate(Creature*) { }
    virtual void OnCreatureRemove(Creature*) { }

    virtual void OnGameObjectCreate(GameObject*) { }
    virtual void OnGameObjectRemove(GameObject*) { }

    virtual void OnUnitDeath(Unit*) { }
    virtual void OnCreatureEvade(Creature*) { }

    virtual void ProcessEvent(WorldObject* /*obj*/, uint32 /*eventId*/) {}
};

// map-chunks MC23: holds a zone script's lock (ZoneScript::GetScriptLock); a null script or one without a lock is not
// locked. One call needs none: the script's functions take the lock themselves. It is for a sequence that must hold the
// lock over several calls, and these are all of them:
// - BattlefieldMgr::HandlePlayerEnterZone and HandlePlayerLeaveZone: is the player in the zone's list, then the change
// - zone_wintergrasp.cpp, npc_wg_queue's gossip: is it war time, then the invite that fits
// - cs_chunks.cpp, `debug reach zonelocks` (two scripts' calls nested) and `debug reach zonecheck` (reads the store)
class ZoneScriptGuard
{
public:
    explicit ZoneScriptGuard(ZoneScript* script) : _lock(script ? script->GetScriptLock() : nullptr)
    {
        if (_lock)
            _lock->lock();
    }

    ~ZoneScriptGuard()
    {
        if (_lock)
            _lock->unlock();
    }

    ZoneScriptGuard(ZoneScriptGuard const&) = delete;
    ZoneScriptGuard& operator=(ZoneScriptGuard const&) = delete;

private:
    std::recursive_mutex* _lock;
};

inline void ZoneScript::CallOnCreatureCreate(Creature* creature)
{
    ZoneScriptGuard const scriptGuard(this);
    OnCreatureCreate(creature);
}

inline void ZoneScript::CallOnCreatureRemove(Creature* creature)
{
    ZoneScriptGuard const scriptGuard(this);
    OnCreatureRemove(creature);
}

inline void ZoneScript::CallOnGameObjectCreate(GameObject* go)
{
    ZoneScriptGuard const scriptGuard(this);
    OnGameObjectCreate(go);
}

inline void ZoneScript::CallOnGameObjectRemove(GameObject* go)
{
    ZoneScriptGuard const scriptGuard(this);
    OnGameObjectRemove(go);
}

inline void ZoneScript::CallOnUnitDeath(Unit* unit)
{
    ZoneScriptGuard const scriptGuard(this);
    OnUnitDeath(unit);
}

inline void ZoneScript::CallOnCreatureEvade(Creature* creature)
{
    ZoneScriptGuard const scriptGuard(this);
    OnCreatureEvade(creature);
}

inline void ZoneScript::CallProcessEvent(WorldObject* obj, uint32 eventId)
{
    ZoneScriptGuard const scriptGuard(this);
    ProcessEvent(obj, eventId);
}

#endif
