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

#ifndef ACORE_WAYCROSSING_H
#define ACORE_WAYCROSSING_H

#include "Define.h"
#include "JumpAsk.h"
#include "MoveSplineInitArgs.h"
#include "PathStretches.h"
#include <cstddef>
#include <optional>
#include <utility>

class PathGenerator;
class Unit;

namespace Acore::NearMove
{
struct JumpWay;
}

namespace Movement
{
class MoveSplineInit;
}

// How a chase or a follow gets over the connections of its ways, for a unit that flies arcs
// (Acore::JumpArc::CrossesByArc): a piece ends at the take-off, and there it flies, waits, takes the line or gives up.
// After an arc the generator is reset and searches from the landing, so no rest of the way is kept for that.
class WayCrossing
{
public:
    enum class Step : uint8
    {
        None,   // no take-off
        Fly,    // the arc lies on top of the generator, whose update must not end it now
        Line,   // the way leads on over the connection (OrderLine)
        Wait,   // slowed too much for the arc
        End,    // no way over it
        Moved   // the unit is no longer there: search again
    };

    // The path's first piece to the spline: of a corner search's way what one move packet carries, and at most up to
    // the next connection an arc has to cross; the rest is searched where the piece ends. Any other path whole. When
    // the unit stands at that take-off already it stops, and nothing is ordered.
    void Order(Unit& unit, Movement::MoveSplineInit& init, PathGenerator const& path);
    // The way over the connection in a line, after Step::Line
    void OrderLine(Unit& unit, Movement::MoveSplineInit& init);
    // The first piece of a way over a near move's jump, as Order; the take-off's own arc is asked again there
    void OrderJump(Unit& unit, Movement::MoveSplineInit& init, Acore::NearMove::JumpWay way,
                   Acore::JumpArc::Question const& takeoff);
    // Where the last ordered piece has ended
    Step Cross(Unit& unit, uint32 diff);
    // Whether the unit is on a connection it crosses in a line: it can neither stop there nor search from there
    [[nodiscard]] bool IsOnLine(Unit const& unit) const;
    [[nodiscard]] bool IsAtTakeoff() const { return _atTakeoff; }
    // The generator starts anew. True: it had left on an arc
    bool Reset() { return std::exchange(*this, {})._inAir; }

private:
    void OrderPiece(Unit& unit, Movement::MoveSplineInit& init, Movement::PointsArray way,
                    Acore::PathStretches::Stretches stretches, bool line);

    // The way from the take-off on, while the unit goes or stands there
    Movement::PointsArray _way;
    Acore::PathStretches::Stretches _stretches;
    std::optional<Acore::JumpArc::Question> _takeoff;  // the way is OrderJump's
    bool _atTakeoff{};      // the ordered piece ends at a take-off, or the unit stands there
    bool _inAir{};
    std::size_t _lineEnd{}; // the ordered way starts with a connection crossed in a line, up to this point of it
    uint32 _waited{};       // ms at the take-off, over the ways searched meanwhile
};

#endif
