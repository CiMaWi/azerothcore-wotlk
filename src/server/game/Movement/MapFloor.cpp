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

#include "MapFloor.h"

#include "Map.h"
#include "PathGenerator.h"

namespace Acore::NearMove
{
static_assert(PLACE_REACH == CORNER_PATH_PLACE_YARDS);

MapFloor::MapFloor(Map const& map, dtNavMeshQuery const& query, dtQueryFilter const& filter, Question const& question)
    : _filter(filter), _startFilter(filter)
{
    MMAP::MeshTables const* tables = map.GetMapCollisionData().GetMMapData().GetMeshTables();
    if (!tables)
        return;

    Point const& from = question.body.from;
    uint16 const all = tables->floors.KindsOf(filter);
    std::optional<uint16> kinds = PathGenerator::KindsAround(map, query, all, {from.x, from.y, from.z});
    // From a top that moved only a jump leads down: its own polygons lie elsewhere, so the floor is the goal's.
    if (!kinds)
        kinds = PathGenerator::KindsAround(map, query, all, {question.goal.x, question.goal.y, question.goal.z});

    if (!kinds)
        return;

    tables->floors.SetFlags(*kinds, _filter);
    // A bot may stand on steep ground and walks off it.
    tables->floors.SetFlags(*kinds | NAV_GROUND_STEEP, _startFilter);

    _settings.filter = &_filter;
    _settings.startFilter = &_startFilter;
    _settings.waterFlags = NAV_WATER;
    _settings.waterEntryPenalty = CORNER_PATH_WATER_ENTRY_YARDS;
    _settings.maxNodes = CORNER_PATH_MAX_NODES;
    _floor.emplace(*query.getAttachedNavMesh(), query, _settings, tables->Floor(*kinds), &tables->rims, question);
}
}  // namespace Acore::NearMove
