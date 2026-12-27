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

#include "WayCrossing.h"
#include "JumpProbe.h"
#include "MovePieces.h"
#include "MoveSpline.h"
#include "MoveSplineInit.h"
#include "NearMoveProbe.h"
#include "PathGenerator.h"
#include "Unit.h"
#include <cmath>

// Whether the unit stands at the point, which lies on the ground lookup's height and not quite on the unit's own
static bool StandsAt(Unit const& unit, G3D::Vector3 const& point)
{
    return unit.GetExactDist2dSq(point.x, point.y) < 0.01f && std::fabs(unit.GetPositionZ() - point.z) < 1.0f;
}

void WayCrossing::Order(Unit& unit, Movement::MoveSplineInit& init, PathGenerator const& path)
{
    _atTakeoff = false;
    _takeoff.reset();
    _lineEnd = 0;
    if (path.IsCornerSearch() && !path.GetStretches().empty() && Acore::JumpArc::CrossesByArc(unit))
    {
        OrderPiece(unit, init, path.GetPath(), path.GetStretches(), false);
        return;
    }

    _waited = 0;
    Movement::PointsArray const& points = path.GetPath();
    std::size_t const reach = path.IsCornerSearch() ? Movement::MoveSplineInit::PacketReach(points) : points.size();
    if (reach < points.size())
        init.MovebyPath(Movement::PointsArray(points.begin(), points.begin() + reach));
    else
        init.MovebyPath(points);
}

void WayCrossing::OrderLine(Unit& unit, Movement::MoveSplineInit& init)
{
    _atTakeoff = false;
    _lineEnd = _stretches.front().to;
    OrderPiece(unit, init, std::move(_way), std::move(_stretches), true);
}

void WayCrossing::OrderJump(Unit& unit, Movement::MoveSplineInit& init, Acore::NearMove::JumpWay way,
                            Acore::JumpArc::Question const& takeoff)
{
    _lineEnd = 0;
    _takeoff = takeoff;
    OrderPiece(unit, init, std::move(way.points), std::move(way.stretches), false);
}

void WayCrossing::OrderPiece(Unit& unit, Movement::MoveSplineInit& init, Movement::PointsArray way,
                             Acore::PathStretches::Stretches stretches, bool line)
{
    std::size_t const reach =
        Movement::PieceReachOf(way, stretches, [&](Acore::PathStretches::Stretch const& stretch)
        {
            if (!stretch.from && line)
                return true;

            if (_takeoff)
                return false;

            G3D::Vector3 const& from = way[stretch.from];
            G3D::Vector3 const& to = way[stretch.to];
            return Acore::JumpArc::IsWalkedOver(unit, {from.x, from.y, from.z}, {to.x, to.y, to.z});
        });

    _atTakeoff = reach < Movement::MoveSplineInit::PacketReach(way);
    // A way searched at the take-off may start with a step of no length to it
    bool const there = _atTakeoff && (reach == 1 || (reach == 2 && !line && StandsAt(unit, way[1])));
    if (there)
    {
        if (!unit.movespline->Finalized())
            unit.StopMoving();
    }
    else
    {
        _waited = 0;
        init.MovebyPath(Movement::PointsArray(way.begin(), way.begin() + reach));
    }

    if (_atTakeoff)
    {
        Movement::CutPassedPoints(way, stretches, reach - 1);
        _way = std::move(way);
        _stretches = std::move(stretches);
    }
}

WayCrossing::Step WayCrossing::Cross(Unit& unit, uint32 diff)
{
    if (!_atTakeoff)
        return Step::None;

    if (!StandsAt(unit, _way.front()))
    {
        _atTakeoff = false;
        return Step::Moved;
    }

    G3D::Vector3 const& end = _way[_stretches.front().to];
    Acore::JumpArc::Point const to{end.x, end.y, end.z};
    auto const [choice, leavesWay] =
        _takeoff ? Acore::NearMove::WayCrossingChoice{Acore::JumpArc::Cross(unit, to, *_takeoff), true}
                 : Acore::NearMove::CrossWay(unit, _way, _stretches, !_waited);
    switch (choice.step)
    {
        case Acore::JumpArc::CrossingStep::AsToday:
            Acore::JumpArc::NoteGlide(unit, to, choice);
            return Step::Line;
        case Acore::JumpArc::CrossingStep::Refuse:
            _atTakeoff = false;
            return Step::End;
        case Acore::JumpArc::CrossingStep::Fly:
            if (Acore::JumpArc::TakeOff(unit, choice,
                                        leavesWay ? Acore::JumpArc::ASKER_NEAR : Acore::JumpArc::ASKER_CONNECTION))
            {
                _atTakeoff = false;
                _inAir = true;
                return Step::Fly;
            }

            break;
        case Acore::JumpArc::CrossingStep::Wait:
            break;
    }

    _waited += diff;
    if (_waited < Acore::JumpArc::TAKEOFF_WAIT)
        return Step::Wait;

    _atTakeoff = false;
    return Step::End;
}

bool WayCrossing::IsOnLine(Unit const& unit) const
{
    return _lineEnd && !unit.movespline->Finalized() &&
           unit.movespline->currentPathIdx() < static_cast<int32>(_lineEnd);
}
