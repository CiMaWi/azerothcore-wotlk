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

#ifndef ACORE_REACH_TRACE_H
#define ACORE_REACH_TRACE_H

#include "ReachCounter.h"

class Spell;
struct Position;

// Map-chunks MC15e: what a grid search outside its chunk task's widened area was started for. A mark names the spell
// or the object whose search follows; ReachCounter files it with each outside search (logs/reach-outside.tsv). Only
// included where a mark is set, so ReachCounter.h (in Map.h) stays unchanged. Off, or off a chunk phase, a mark costs
// one flag test and sets nothing
namespace ReachTrace
{
enum class Kind : std::uint8_t
{
    SpellArea = 1,
    Visibility = 2
};

struct Note
{
    Kind kind;
    // The spell (SpellArea): its id, the aura spell that triggered it, the reference type and search reason passed to
    // the search, TargetA/TargetB of its three effects, whether it is triggered, the target mask and positions
    std::uint32_t spellId;
    std::uint32_t auraSpellId;
    std::uint8_t referenceType;
    std::uint8_t searchReason;
    std::uint8_t triggered;
    std::uint32_t targetMask;
    std::uint8_t targets[6];
    bool hasSrc;
    bool hasDst;
    float srcX, srcY, dstX, dstY;
    std::uint64_t unitTarget;
    std::uint64_t originalCaster;
    // The caster (SpellArea) or the object whose visibility is updated (Visibility): type, entry, guid, position,
    // owner (a unit's owner guid, else 0)
    std::uint8_t objectType;
    std::uint32_t objectEntry;
    std::uint64_t objectGuid;
    float objectX, objectY;
    std::uint64_t owner;
    // The search's centre and radius in yards
    float centreX, centreY, radius;
};

// The innermost open mark of this thread, none outside one
extern thread_local Note const* current;

class Mark
{
public:
    Mark(Spell const& spell, Position const* centre, float radius, std::uint8_t searchReason,
         std::uint8_t referenceType)
    {
        if (ReachCounter::Enabled() && ReachCounter::PhaseOpen())
            _on = BeginSpell(spell, centre, radius, searchReason, referenceType);
    }
    Mark(WorldObject const& object, float radius)
    {
        if (ReachCounter::Enabled() && ReachCounter::PhaseOpen())
            _on = BeginObject(object, radius);
    }
    ~Mark()
    {
        if (_on)
            current = _previous;
    }
    Mark(Mark const&) = delete;
    Mark& operator=(Mark const&) = delete;

private:
    bool BeginSpell(Spell const& spell, Position const* centre, float radius, std::uint8_t searchReason,
                    std::uint8_t referenceType);
    bool BeginObject(WorldObject const& object, float radius);

    Note _note;
    Note const* _previous = nullptr;
    bool _on = false;
};
}  // namespace ReachTrace

#endif
