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

#include "RefusedMove.h"
#include "GameTime.h"
#include "Log.h"
#include "MotionMaster.h"
#include "Player.h"
#include "Spell.h"
#include "SpellInfo.h"
#include <array>
#include <mutex>
#include <unordered_set>

void (*RefusedMove::Hook)(Kind kind, Unit& unit, uint32 spellId) = nullptr;

namespace
{
    constexpr std::array<char const*, 3> KIND_WORDS = {"far", "speed", "floor"};

    // True for a unit's first line of a kind in a minute; map and chunk threads call it
    bool Tell(RefusedMove::Kind kind, ObjectGuid guid)
    {
        static std::mutex lock;
        static int64 minute = -1;
        static std::array<std::unordered_set<uint64>, KIND_WORDS.size()> told;

        std::lock_guard<std::mutex> const guard(lock);
        int64 const now = int64(GameTime::GetGameTime().count() / 60);
        if (now != minute)
        {
            minute = now;
            for (std::unordered_set<uint64>& units : told)
                units.clear();
        }

        return told[std::size_t(kind)].insert(guid.GetRawValue()).second;
    }

    uint32 CurrentSpellId(Unit const& unit, CurrentSpellTypes type)
    {
        Spell const* const spell = unit.GetCurrentSpell(type);
        return spell ? spell->GetSpellInfo()->Id : 0;
    }
}

bool RefusedMove::HasNoSpeed(Unit const& unit)
{
    return unit.GetSpeed(MOVE_RUN) <= 0.01f && unit.GetSpeed(MOVE_WALK) <= 0.01f;
}

void RefusedMove::Note(Kind kind, Unit& unit, std::string_view to, std::string_view what)
{
    uint32 const spell = CurrentSpellId(unit, CURRENT_GENERIC_SPELL);
    uint32 const channel = CurrentSpellId(unit, CURRENT_CHANNELED_SPELL);
    if (Hook)
        Hook(kind, unit, spell ? spell : channel);

    if (!Tell(kind, unit.GetGUID()))
        return;

    LOG_ERROR("entities.unit", "Refused move: {} | {} entry {} owner {} map {} from ({:.1f} {:.1f} {:.1f}) to {} "
              "generator {} spell {} channel {} {}", KIND_WORDS[std::size_t(kind)], unit.GetGUID().ToString(),
              unit.GetEntry(), unit.GetOwnerGUID().ToString(), unit.GetMapId(), unit.GetPositionX(),
              unit.GetPositionY(), unit.GetPositionZ(), to,
              uint32(unit.GetMotionMaster()->GetCurrentMovementGeneratorType()), spell, channel, what);
}
