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

#include "Chat.h"
#include "CommandScript.h"
#include "GameEventMgr.h"
#include "GameTime.h"
#include "Language.h"
#include "RBAC.h"
#include "Timer.h"
#include "World.h"

using namespace Acore::ChatCommands;

using EventEntry = Variant<Hyperlink<gameevent>, uint16>;

class event_commandscript : public CommandScript
{
public:
    event_commandscript() : CommandScript("event_commandscript") { }

    ChatCommandTable GetCommands() const override
    {
        static ChatCommandTable eventCalendarCommandTable =
        {
            { "set",        HandleEventCalendarSetCommand, rbac::RBAC_PERM_COMMAND_EVENT_START,     Console::Yes },
            { "",           HandleEventCalendarCommand,   rbac::RBAC_PERM_COMMAND_EVENT_ACTIVELIST, Console::Yes }
        };
        static ChatCommandTable eventCommandTable =
        {
            { "calendar",   eventCalendarCommandTable },
            { "activelist", HandleEventActiveListCommand, rbac::RBAC_PERM_COMMAND_EVENT_ACTIVELIST, Console::Yes },
            { "start",      HandleEventStartCommand,      rbac::RBAC_PERM_COMMAND_EVENT_START,      Console::Yes },
            { "stop",       HandleEventStopCommand,       rbac::RBAC_PERM_COMMAND_EVENT_STOP,       Console::Yes },
            { "info",       HandleEventInfoCommand,       rbac::RBAC_PERM_COMMAND_EVENT_INFO,       Console::Yes }
        };
        static ChatCommandTable commandTable =
        {
            { "event", eventCommandTable }
        };
        return commandTable;
    }

    static bool HandleEventActiveListCommand(ChatHandler* handler)
    {
        uint32 counter = 0;

        GameEventMgr::GameEventDataMap const& events = sGameEventMgr->GetEventMap();
        GameEventMgr::ActiveEvents const& activeEvents = sGameEventMgr->GetActiveEventList();

        std::string active = handler->GetAcoreString(LANG_ACTIVE);

        for (uint16 eventId : activeEvents)
        {
            GameEventData const& eventData = events[eventId];

            if (handler->GetSession())
                handler->PSendSysMessage(LANG_EVENT_ENTRY_LIST_CHAT, eventId, eventId, eventData.Description, active);
            else
                handler->PSendSysMessage(LANG_EVENT_ENTRY_LIST_CONSOLE, eventId, eventData.Description, active);

            ++counter;
        }

        if (counter == 0)
            handler->SendSysMessage(LANG_NOEVENTFOUND);

        return true;
    }

    // The running phase, its time, its events and the phase after it
    static bool HandleEventCalendarCommand(ChatHandler* handler)
    {
        Acore::EventCalendar::Phase const* phase = sGameEventMgr->GetCalendarPhase();
        if (!phase)
            return false;

        std::string events;
        for (uint16 eventId : sGameEventMgr->GetActiveEventList())
            if (Acore::EventCalendar::IsGoverned(eventId))
                events += (events.empty() ? "" : " ") + std::to_string(eventId);

        int64 const elapsed = GameTime::GetGameTime().count() - sGameEventMgr->GetCalendarState().Start;
        Acore::EventCalendar::Phase const& next = Acore::EventCalendar::Next(*phase,
            sWorld->getIntConfig(CONFIG_MAX_PLAYER_LEVEL));
        handler->PSendSysMessage("calendar phase={} elapsed_s={} ends_after_s={} length_s={} events={} next={}", phase->Id,
            elapsed, Acore::EventCalendar::NeededSeconds(*phase), phase->Minutes * MINUTE,
            events.empty() ? "none" : events, next.Id);
        handler->PSendSysMessage("Now: {}. Next, at a server start: {}.", phase->Name, next.Name);
        return true;
    }

    // For tests: the phase the next server start goes on with, elapsed for so many minutes
    static bool HandleEventCalendarSetCommand(ChatHandler* handler, uint32 phaseId, Optional<uint32> elapsedMinutes)
    {
        Acore::EventCalendar::Phase const* phase = Acore::EventCalendar::Find(phaseId);
        if (!phase)
        {
            for (Acore::EventCalendar::Phase const& known : Acore::EventCalendar::Phases)
                handler->PSendSysMessage("{}: {}", known.Id, known.Name);

            handler->SendErrorMessage(LANG_EVENT_NOT_EXIST);
            return false;
        }

        sGameEventMgr->SetNextCalendarState(phaseId, elapsedMinutes.value_or(0) * MINUTE);
        handler->PSendSysMessage("calendar next start phase={} elapsed_min={} ({})", phaseId, elapsedMinutes.value_or(0),
            phase->Name);
        return true;
    }

    static bool HandleEventInfoCommand(ChatHandler* handler, EventEntry const eventId)
    {
        GameEventMgr::GameEventDataMap const& events = sGameEventMgr->GetEventMap();

        if (std::size_t(eventId) >= events.size())
        {
            handler->SendErrorMessage(LANG_EVENT_NOT_EXIST);
            return false;
        }

        GameEventData const& eventData = events[eventId];
        if (!eventData.isValid())
        {
            handler->SendErrorMessage(LANG_EVENT_NOT_EXIST);
            return false;
        }

        GameEventMgr::ActiveEvents const& activeEvents = sGameEventMgr->GetActiveEventList();
        bool active = activeEvents.find(eventId) != activeEvents.end();
        std::string activeStr = active ? handler->GetAcoreString(LANG_ACTIVE) : "";

        std::string startTimeStr = Acore::Time::TimeToTimestampStr(Seconds(eventData.Start));
        std::string endTimeStr = Acore::Time::TimeToTimestampStr(Seconds(eventData.End));

        uint32 delay = sGameEventMgr->NextCheck(eventId);
        time_t nextTime = GameTime::GetGameTime().count() + delay;
        std::string nextStr = nextTime >= eventData.Start && nextTime < eventData.End ? Acore::Time::TimeToTimestampStr(Seconds(nextTime)) : "-";

        std::string occurenceStr = secsToTimeString(eventData.Occurence * MINUTE, true);
        std::string lengthStr = secsToTimeString(eventData.Length * MINUTE, true);

        handler->PSendSysMessage(LANG_EVENT_INFO, uint16(eventId), eventData.Description, activeStr,
            startTimeStr, endTimeStr, occurenceStr, lengthStr,
            nextStr);

        return true;
    }

    static bool HandleEventStartCommand(ChatHandler* handler, EventEntry const eventId)
    {
        GameEventMgr::GameEventDataMap const& events = sGameEventMgr->GetEventMap();

        if (*eventId < 1 || *eventId >= events.size())
        {
            handler->SendErrorMessage(LANG_EVENT_NOT_EXIST);
            return false;
        }

        GameEventData const& eventData = events[eventId];
        if (!eventData.isValid())
        {
            handler->SendErrorMessage(LANG_EVENT_NOT_EXIST);
            return false;
        }

        GameEventMgr::ActiveEvents const& activeEvents = sGameEventMgr->GetActiveEventList();
        if (activeEvents.find(eventId) != activeEvents.end())
        {
            handler->SendErrorMessage(LANG_EVENT_ALREADY_ACTIVE, uint16(eventId), eventData.Description);
            return false;
        }

        handler->PSendSysMessage(LANG_EVENT_STARTED, uint16(eventId), eventData.Description);
        sGameEventMgr->StartEvent(eventId, true);
        return true;
    }

    static bool HandleEventStopCommand(ChatHandler* handler, EventEntry const eventId)
    {
        GameEventMgr::GameEventDataMap const& events = sGameEventMgr->GetEventMap();

        if (*eventId < 1 || *eventId >= events.size())
        {
            handler->SendErrorMessage(LANG_EVENT_NOT_EXIST);
            return false;
        }

        GameEventData const& eventData = events[eventId];
        if (!eventData.isValid())
        {
            handler->SendErrorMessage(LANG_EVENT_NOT_EXIST);
            return false;
        }

        GameEventMgr::ActiveEvents const& activeEvents = sGameEventMgr->GetActiveEventList();

        if (activeEvents.find(eventId) == activeEvents.end())
        {
            handler->SendErrorMessage(LANG_EVENT_NOT_ACTIVE, uint16(eventId), eventData.Description);
            return false;
        }

        handler->PSendSysMessage(LANG_EVENT_STOPPED, uint16(eventId), eventData.Description);
        sGameEventMgr->StopEvent(eventId, true);
        return true;
    }
};

void AddSC_event_commandscript()
{
    new event_commandscript();
}
