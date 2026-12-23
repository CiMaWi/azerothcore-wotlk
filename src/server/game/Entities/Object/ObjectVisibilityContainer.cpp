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

#include "ObjectVisibilityContainer.h"
#include "ChunkPass.h"
#include "Corpse.h"
#include "Map.h"
#include "Object.h"
#include "Player.h"

/*
* Some implementation notes:
* Non-player worldobjects do not have any concept of 'visibility', thus,
* the most important and mainly used map is 'VisibleWorldObjectsMap'
* which is only accessible for player objects. The 'VisiblePlayersMap'
* map is simply for managing the references so we can use direct pointers.
*
* Inside a chunk task (map-chunks) the two ends of a link can lie in different tasks' areas: an object visible in its
* whole zone is seen from any distance. The own end changes at once, the other end's map only where the running task
* may write it, else in the pass's serial step: other tasks change or walk that map meanwhile.
* A later phase or the serial slice can change the same link directly before that step runs, so a queued change is not
* replayed: it brings the other end in line with what the own end holds by then. Else one end would keep a pointer
* that the other's cleaning does not know.
*/

namespace
{
// Whether an object that a queued change names is still there. The serial step itself deletes a corpse that turns to
// bones, which keep its guid, so the address is compared; every other object outlives the pass
bool OutlivesQueue(Map* map, WorldObject const* object, ObjectGuid const& guid)
{
    return !guid.IsCorpse() || map->GetCorpse(guid) == object;
}

// Whether the player's map of what it sees holds this very object. The object is compared, not read
bool Sees(Player* player, WorldObject const* object, ObjectGuid const& guid)
{
    VisibleWorldObjectsMap const* const seen = player->GetObjectVisibilityContainer().GetVisibleWorldObjectsMap();
    auto const itr = seen->find(guid);
    return itr != seen->end() && itr->second == object;
}
}  // namespace

ObjectVisibilityContainer::ObjectVisibilityContainer(WorldObject* selfObject) :
    _selfObject(selfObject)
{
}

ObjectVisibilityContainer::~ObjectVisibilityContainer()
{
    ASSERT(_visiblePlayersMap.empty());
    if (_visibleWorldObjectsMap)
        ASSERT((*_visibleWorldObjectsMap).empty());
}

void ObjectVisibilityContainer::InitForPlayer()
{
    _visibleWorldObjectsMap = std::make_unique<VisibleWorldObjectsMap>();
}

void ObjectVisibilityContainer::CleanVisibilityReferences()
{
    for (auto const& kvPair : _visiblePlayersMap)
        RemoveFromPlayer(kvPair.second);

    if (_visibleWorldObjectsMap)
    {
        for (auto const& kvPair : *_visibleWorldObjectsMap)
            RemoveFromWorldObject(kvPair.second);

        (*_visibleWorldObjectsMap).clear();
    }

    _visiblePlayersMap.clear();
}

void ObjectVisibilityContainer::LinkWorldObjectVisibility(WorldObject* worldObject)
{
    // Do not link self
    if (worldObject == _selfObject)
        return;

    // Transports are special and should not be added to our visibility map
    if (worldObject->IsGameObject() && worldObject->ToGameObject()->IsTransport())
        return;

    // Only players can link visibility
    if (!_visibleWorldObjectsMap)
        return;

    (*_visibleWorldObjectsMap).insert(std::make_pair(worldObject->GetGUID(), worldObject));

    Player* const player = _selfObject->ToPlayer();
    if (ChunkPass::CutsInTask(*worldObject))
    {
        worldObject->GetObjectVisibilityContainer().DirectInsertVisiblePlayerReference(player);
        return;
    }

    Map* const map = worldObject->GetMap();
    map->RunSerial([map, player, worldObject, guid = worldObject->GetGUID()]()
    {
        // The player left the world or lost sight of the object since. The object left it: its own cleaning did not
        // know this player yet
        if (!player->IsInWorld() || !Sees(player, worldObject, guid))
            return;

        if (OutlivesQueue(map, worldObject, guid) && worldObject->IsInWorld())
            worldObject->GetObjectVisibilityContainer().DirectInsertVisiblePlayerReference(player);
        else
            player->GetObjectVisibilityContainer().DirectRemoveVisibilityReference(guid);
    });
}

void ObjectVisibilityContainer::UnlinkWorldObjectVisibility(WorldObject* worldObject)
{
    // Only players can unlink visibility
    if (!_visibleWorldObjectsMap)
        return;

    RemoveFromWorldObject(worldObject);
    (*_visibleWorldObjectsMap).erase(worldObject->GetGUID());
}

VisibleWorldObjectsMap::iterator ObjectVisibilityContainer::UnlinkVisibilityFromPlayer(WorldObject* worldObject, VisibleWorldObjectsMap::iterator itr)
{
    ASSERT(_visibleWorldObjectsMap); // Ensure we aren't for some reason calling this as a non-player object
    RemoveFromWorldObject(worldObject);
    return (*_visibleWorldObjectsMap).erase(itr);
}

VisiblePlayersMap::iterator ObjectVisibilityContainer::UnlinkVisibilityFromWorldObject(Player* player, VisiblePlayersMap::iterator itr)
{
    RemoveFromPlayer(player);
    return _visiblePlayersMap.erase(itr);
}

void ObjectVisibilityContainer::RemoveFromPlayer(Player* player) const
{
    if (ChunkPass::CutsInTask(*player))
    {
        player->GetObjectVisibilityContainer().DirectRemoveVisibilityReference(_selfObject->GetGUID());
        return;
    }

    Map* const map = player->GetMap();
    map->RunSerial([map, player, self = _selfObject, guid = _selfObject->GetGUID()]()
    {
        if (!Sees(player, self, guid))
            return;

        // Linked again since: both ends hold it
        if (OutlivesQueue(map, self, guid) &&
            self->GetObjectVisibilityContainer().GetVisiblePlayersMap().contains(player->GetGUID()))
            return;

        player->GetObjectVisibilityContainer().DirectRemoveVisibilityReference(guid);
    });
}

void ObjectVisibilityContainer::RemoveFromWorldObject(WorldObject* worldObject) const
{
    if (ChunkPass::CutsInTask(*worldObject))
    {
        worldObject->GetObjectVisibilityContainer().DirectRemoveVisiblePlayerReference(_selfObject->GetGUID());
        return;
    }

    Map* const map = worldObject->GetMap();
    map->RunSerial([map, player = _selfObject->ToPlayer(), worldObject, guid = worldObject->GetGUID()]()
    {
        // Seen again since: both ends hold it, or its own queued insert follows
        if (OutlivesQueue(map, worldObject, guid) && !Sees(player, worldObject, guid))
            worldObject->GetObjectVisibilityContainer().DirectRemoveVisiblePlayerReference(player->GetGUID());
    });
}

void ObjectVisibilityContainer::DirectRemoveVisibilityReference(ObjectGuid guid)
{
    ASSERT(_visibleWorldObjectsMap);
    (*_visibleWorldObjectsMap).erase(guid);
}

void ObjectVisibilityContainer::DirectInsertVisiblePlayerReference(Player* player)
{
    _visiblePlayersMap.insert(std::make_pair(player->GetGUID(), player));
}

void ObjectVisibilityContainer::DirectRemoveVisiblePlayerReference(ObjectGuid guid)
{
    _visiblePlayersMap.erase(guid);
}
