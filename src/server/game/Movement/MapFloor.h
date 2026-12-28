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

#ifndef ACORE_MAPFLOOR_H
#define ACORE_MAPFLOOR_H

#include <optional>

#include "CornerPath.h"
#include "NearMoveFloor.h"

class Map;

// The floor a unit's jumps are judged on (NearMoveFloor.h), made for one place on a map
namespace Acore::NearMove
{
// The mesh's floor of the filter's kinds, less the map's moving floors that are away from their rest. It refers to the
// map's mesh and serves one question. On the map's thread; on another one as MapProbe says (JumpProbe.h).
class MapFloor
{
public:
    MapFloor(Map const& map, dtNavMeshQuery const& query, dtQueryFilter const& filter, Question const& question);

    MapFloor(MapFloor const&) = delete;
    MapFloor& operator=(MapFloor const&) = delete;

    // False, and there is no floor to get: on a map without a mesh; for a unit on a moved floor whose goal lies on one
    bool Known() const { return _floor.has_value(); }
    MeshFloor& Get() { return *_floor; }
    dtQueryFilter const& Filter() const { return _filter; }

private:
    dtQueryFilter _filter;
    dtQueryFilter _startFilter;
    CornerPath::Settings _settings;
    std::optional<MeshFloor> _floor;
};
}  // namespace Acore::NearMove

#endif
