/*
 * Copyright (C) 2016+     AzerothCore <www.azerothcore.org>, released under GNU GPL v2 license, you may redistribute it
 * and/or modify it under version 2 of the License, or (at your option), any later version.
 */

#ifndef _ACORE_SEARCH_BOUND_H
#define _ACORE_SEARCH_BOUND_H

#include <algorithm>
#include <cstddef>
#include <cstdint>

// The search bound (pathing PA158, PA.46 item 3): the searches that close on a unit nearby (a chase, a follow, a bot's
// approach to its fight and its line of sight) take no way dearer than FIGHT_COST_BOUND_YARDS (twice the range: the
// fight is local by its range, so its bound needs no stretch), and none starts beyond SEARCH_RANGE_YARDS straight:
// such a way is a trip's, and one search over it would hold a map thread. The travel code's walk has its own bound,
// CostBound (APPROACH_STRETCH times the straight distance, at least APPROACH_FLOOR_YARDS). A follow meets the bound
// in ordinary play (a follower far behind); a chase or a fight that starts beyond the range is a fault, told and
// counted. Every other caller has no bound here (a script's far walk; its own limits stand). Standard library only:
// the core's and the module's selftests compile it.
namespace Acore::CornerPath
{
// Tuning values, read from the nights
inline constexpr float APPROACH_STRETCH = 4.0f;
inline constexpr float APPROACH_FLOOR_YARDS = 100.0f;
inline constexpr float SEARCH_RANGE_YARDS = 200.0f;
inline constexpr float FIGHT_COST_BOUND_YARDS = 2.0f * SEARCH_RANGE_YARDS;

// Who asks for a search (PathGenerator::SetCaller); an unmarked caller is Other
enum class Caller : std::uint8_t
{
    Other,
    Chase,
    Follow,
    FightApproach,
    LineOfSight,
    TravelWalk,
    StuckCheck,
    Flee,
    Charge,
    RandomWalk,
    PointOrder,  // an order to a point (PointMovementGenerator)
    MoveTo,      // a bot's MoveTo (SearchForBestPath)
    Corpse,      // a bot's walk back to its corpse
    Loot         // a bot's walk to its loot
};
inline constexpr std::size_t CALLER_COUNT = std::size_t(Caller::Loot) + 1;

// The dearest way a travel walk's search takes, in yards of cost, for a straight distance in yards (not the fight's:
// that is FIGHT_COST_BOUND_YARDS, flat)
constexpr float CostBound(float straightYards)
{
    return std::max(APPROACH_FLOOR_YARDS, APPROACH_STRETCH * straightYards);
}

// True when a bounded caller starts no search for this straight distance
constexpr bool OverRange(float straightYards)
{
    return straightYards > SEARCH_RANGE_YARDS;
}

// The callers that take the bound and the range
constexpr bool TakesRange(Caller caller)
{
    return caller == Caller::Chase || caller == Caller::Follow || caller == Caller::FightApproach ||
           caller == Caller::LineOfSight;
}

// The callers whose search at the bound or the range is a fault, told once per unit and target (a follow's is only
// counted)
constexpr bool TellsAtBound(Caller caller)
{
    return TakesRange(caller) && caller != Caller::Follow;
}

// The caller's word in the told rows and the count rows
constexpr char const* CallerWord(Caller caller)
{
    switch (caller)
    {
        case Caller::Other:
            return "other";
        case Caller::Chase:
            return "chase";
        case Caller::Follow:
            return "follow";
        case Caller::FightApproach:
            return "fight approach";
        case Caller::LineOfSight:
            return "line of sight";
        case Caller::TravelWalk:
            return "travel walk";
        case Caller::StuckCheck:
            return "stuck check";
        case Caller::Flee:
            return "flee";
        case Caller::Charge:
            return "charge";
        case Caller::RandomWalk:
            return "random walk";
        case Caller::PointOrder:
            return "point order";
        case Caller::MoveTo:
            return "move to";
        case Caller::Corpse:
            return "corpse";
        case Caller::Loot:
            return "loot";
    }

    return "unknown";
}

// What the bound asks of one search: refused (no search, no way) or the cost bound to search within (0: none)
struct BoundRule
{
    bool refused = false;
    float costBound = 0.0f;
};

// The rule for one search of a caller at a straight distance in yards (refused over the range, else a flat cost
// bound of FIGHT_COST_BOUND_YARDS); ownLimit: the caller states its own length or
// cost limit, which stands before the cost bound (the range holds still)
constexpr BoundRule RuleFor(Caller caller, float straightYards, bool ownLimit)
{
    if (!TakesRange(caller))
        return {};

    if (OverRange(straightYards))
        return {true, 0.0f};

    return {false, ownLimit ? 0.0f : FIGHT_COST_BOUND_YARDS};
}

// A creature's chase refused at the range (pathing-2 PB47a). Its first refusal is the chase's answer: outside an
// instance the engine's evade follows at the creature's next update, in an instance after the engine's own
// unreachable timer. Only a refusal after that is a fault, told and counted. A refused chase asks again after a pause
// and not each tick.
class RangeRefusal
{
public:
    static constexpr std::uint32_t PAUSE_MS = 400;             // the chase's own recheck interval
    static constexpr std::uint32_t INSTANCE_ANSWER_MS = 10000;  // CombatManager::EVADE_TIMER_DURATION

    constexpr void Update(std::uint32_t diffMs)
    {
        if (!_refused)
            return;

        _sinceFirstMs = Add(_sinceFirstMs, diffMs);
        _sinceLastMs = Add(_sinceLastMs, diffMs);
    }

    // False while the pause after a refusal lasts
    [[nodiscard]] constexpr bool MayAsk() const { return !_refused || _sinceLastMs >= PAUSE_MS; }

    // Whether a refusal now would be the chase's answer, not a fault
    [[nodiscard]] constexpr bool IsAnswer(bool instance) const
    {
        return !_refused || (instance && _sinceFirstMs < INSTANCE_ANSWER_MS);
    }

    constexpr void Refuse()
    {
        _refused = true;
        _sinceLastMs = 0;
    }

    constexpr void Clear() { *this = RangeRefusal(); }

private:
    static constexpr std::uint32_t Add(std::uint32_t ms, std::uint32_t diffMs)
    {
        return ms >= INSTANCE_ANSWER_MS ? ms : ms + diffMs;
    }

    bool _refused = false;
    std::uint32_t _sinceFirstMs = 0;
    std::uint32_t _sinceLastMs = 0;
};
}  // namespace Acore::CornerPath

#endif
