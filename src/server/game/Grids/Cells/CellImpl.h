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

#ifndef ACORE_CELLIMPL_H
#define ACORE_CELLIMPL_H

#include "Cell.h"
#include "Map.h"
#include "Object.h"

inline Cell::Cell(CellCoord const& p)
{
    data.Part.grid_x = p.x_coord / MAX_NUMBER_OF_CELLS;
    data.Part.grid_y = p.y_coord / MAX_NUMBER_OF_CELLS;
    data.Part.cell_x = p.x_coord % MAX_NUMBER_OF_CELLS;
    data.Part.cell_y = p.y_coord % MAX_NUMBER_OF_CELLS;
}

inline Cell::Cell(float x, float y)
{
    CellCoord p = Acore::ComputeCellCoord(x, y);
    data.Part.grid_x = p.x_coord / MAX_NUMBER_OF_CELLS;
    data.Part.grid_y = p.y_coord / MAX_NUMBER_OF_CELLS;
    data.Part.cell_x = p.x_coord % MAX_NUMBER_OF_CELLS;
    data.Part.cell_y = p.y_coord % MAX_NUMBER_OF_CELLS;
}

inline CellArea Cell::CalculateCellArea(float x, float y, float radius)
{
    if (radius <= 0.0f)
    {
        CellCoord center = Acore::ComputeCellCoord(x, y).normalize();
        return CellArea(center, center);
    }

    CellCoord centerX = Acore::ComputeCellCoord(x + radius, y + radius).normalize();
    CellCoord centerY = Acore::ComputeCellCoord(x - radius, y - radius).normalize();

    return CellArea(centerX, centerY);
}

template<class T, class CONTAINER>
inline void Cell::Visit(CellCoord const& standing_cell, TypeContainerVisitor<T, CONTAINER>& visitor, Map& map, WorldObject const& obj, float radius) const
{
    //we should increase search radius by object's radius, otherwise
    //we could have problems with huge creatures, which won't attack nearest players etc
    Visit(standing_cell, visitor, map, obj.GetPositionX(), obj.GetPositionY(), radius + obj.GetCombatReach());
}

template<class T, class CONTAINER>
inline void Cell::Visit(CellCoord const& standing_cell, TypeContainerVisitor<T, CONTAINER>& visitor, Map& map, float x_off, float y_off, float radius) const
{
    if (!standing_cell.IsCoordValid())
        return;

    //lets limit the upper value for search radius
    if (radius > SIZE_OF_GRIDS)
        radius = SIZE_OF_GRIDS;

    // Without a radius (some DynamicObjects pass 0.0f, DB issue?) the search is this cell alone
    CellArea area(GetCellCoord(), GetCellCoord());
    if (radius > 0.0f)
        area = Cell::CalculateCellArea(x_off, y_off, radius);

    // Inside a chunk phase the search reads only cells of the task's widened area (map-chunks-2 MD1)
    ChunkGrid::Area limit;
    bool const clipped = ReachCounter::ClipSearch(map, area, limit);

    ChunkGrid::Area const search{{static_cast<int>(area.low_bound.x_coord), static_cast<int>(area.high_bound.x_coord)},
                                 {static_cast<int>(area.low_bound.y_coord), static_cast<int>(area.high_bound.y_coord)}};
    ChunkGrid::ForEachSearchCell(search, clipped ? &limit : nullptr, [&map, &visitor](int x, int y)
    {
        map.Visit(Cell(CellCoord(static_cast<uint32>(x), static_cast<uint32>(y))), visitor);
    });
}

template<class T>
inline void Cell::VisitObjects(WorldObject const* center_obj, T& visitor, float radius)
{
    VisitObjects(center_obj->GetPositionX(), center_obj->GetPositionY(), center_obj->GetMap(), visitor, radius);
}

template<class T>
inline void Cell::VisitObjects(float x, float y, Map* map, T& visitor, float radius)
{
    CellCoord p(Acore::ComputeCellCoord(x, y));
    Cell cell(p);

    TypeContainerVisitor<T, GridTypeMapContainer> gnotifier(visitor);
    cell.Visit(p, gnotifier, *map, x, y, radius);
}

template<class T>
inline void Cell::VisitFarVisibleObjects(WorldObject const* center_obj, T& visitor, float radius)
{
    VisitFarVisibleObjects(center_obj->GetPositionX(), center_obj->GetPositionY(), center_obj->GetMap(), visitor, radius);
}

template<class T>
inline void Cell::VisitFarVisibleObjects(float x, float y, Map* map, T& visitor, float radius)
{
    CellCoord p(Acore::ComputeCellCoord(x, y));
    Cell cell(p);

    TypeContainerVisitor<T, FarVisibleGridContainer> gnotifier(visitor);
    cell.Visit(p, gnotifier, *map, x, y, radius);
}

#endif
