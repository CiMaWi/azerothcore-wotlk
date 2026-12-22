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
*/

namespace
{
// Changes the map of a link's other end: now, or in the serial step when it lies outside the running task's area.
// Both ends outlive the pass, so what is queued may hold pointers
template <typename Change>
void ChangeOtherEnd(WorldObject* other, Change&& change)
{
    if (ChunkPass::CutsInTask(*other))
        change();
    else
        other->GetMap()->RunSerial(std::forward<Change>(change));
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

    worldObject->GetMap()->RunSerial([player, worldObject]()
    {
        // The player left the world since: its removal follows in the queue. The object did: its own cleaning did not
        // know this player yet
        if (!player->IsInWorld())
            return;

        if (worldObject->IsInWorld())
            worldObject->GetObjectVisibilityContainer().DirectInsertVisiblePlayerReference(player);
        else
            player->GetObjectVisibilityContainer().DirectRemoveVisibilityReference(worldObject->GetGUID());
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
    ChangeOtherEnd(player, [player, guid = _selfObject->GetGUID()]()
        { player->GetObjectVisibilityContainer().DirectRemoveVisibilityReference(guid); });
}

void ObjectVisibilityContainer::RemoveFromWorldObject(WorldObject* worldObject) const
{
    ChangeOtherEnd(worldObject, [worldObject, guid = _selfObject->GetGUID()]()
        { worldObject->GetObjectVisibilityContainer().DirectRemoveVisiblePlayerReference(guid); });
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
