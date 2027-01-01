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

#ifndef ACORE_JUMPPROBE_H
#define ACORE_JUMPPROBE_H

#include "DetourNavMeshQuery.h"
#include "JumpAsk.h"
#include "JumpCrossing.h"
#include "PathStretches.h"
#include <chrono>
#include <vector>

class Map;
class Unit;

namespace G3D
{
class Vector3;
}

// The arc's question (JumpAsk.h) asked of a map. The objects below look at the map while they live and must not
// outlive the call they are made for.
namespace Acore::JumpArc
{
// Who sent a unit onto an arc, for OnUnitArcTakeoff
inline constexpr char const* ASKER_CONNECTION = "connection";
inline constexpr char const* ASKER_NEAR = "near";
inline constexpr char const* ASKER_STEER = "steer";  // the bots' steering layer (mod-playerbots)

// Told what each choice of an arc took: "jump arc" (Cross) or "jump near" (NearMove::Ask of a unit), on the caller's
// thread. Set once at the start; without it no clock is read.
extern void (*AskTimeHook)(char const* what, uint64 nanoseconds);

// Times one such choice for the hook while it lives
class AskTimer
{
public:
    explicit AskTimer(char const* what);
    ~AskTimer();

    AskTimer(AskTimer const&) = delete;
    AskTimer& operator=(AskTimer const&) = delete;

private:
    char const* _what;
    std::chrono::steady_clock::time_point _began;
};

// The sweep's five questions, from the terrain, the static models and the map's spawned objects (doors, lifts,
// transports) where they are now. On the map's thread; on another one only while the map stands still, its grids round
// the arc are loaded and its objects' tree is balanced (Map::Balance).
class MapProbe : public CollisionProbe
{
public:
    MapProbe(Map& map, uint32 phaseMask, float collisionHeight)
        : _map(map), _phaseMask(phaseMask), _collisionHeight(collisionHeight)
    {
    }

    bool RayHit(Point const& from, Point const& to, Point& hit) const override;
    float TerrainZ(float x, float y) const override;
    float FloorZ(float x, float y, float zFrom, float maxSearch) const override;
    float LiquidZ(float x, float y, float z) const override;
    float MinZ(float x, float y) const override;
    // Lava or slime at the point
    bool Burns(Point const& point) const;

private:
    Map& _map;
    uint32 _phaseMask;
    float _collisionHeight;
};

// The polygon by the place rule CalculatePath uses (PathGenerator::FloorPolygon): 3 yd to the side and within 7 yd in
// all. None in lava or slime, whose bank may lie that near, unless the filter takes them. A moving floor's polygon lies
// where the floor rests, so on one that moved farther the landing has none. No query (a map without a mesh): no polygon
// anywhere. On the query's thread.
class MeshPlaces : public FloorPlaces
{
public:
    MeshPlaces(MapProbe const& probe, dtNavMeshQuery const* query, dtQueryFilter const& filter)
        : _probe(probe), _query(query), _filter(filter)
    {
    }

    uint64 PolygonAt(Point const& point) const override;

private:
    MapProbe const& _probe;
    dtNavMeshQuery const* _query;
    dtQueryFilter const& _filter;
};

// The question with the unit's body, its auras and the server's fall damage; the caller may change it before it asks.
Question QuestionOf(Unit const& unit, Point const& from, float angle, float speed, Takeoff how, float damageLimit);
// The question asked of the unit's map, in its phase and by its own path filter. On the unit's map thread. The world's
// coordinates and the world's mesh: not for a unit aboard a transport.
Answer Ask(Unit const& unit, Question const& question);
// The fall of a unit that is in the air at this speed (z up positive): down walls to floor, water or the void, whatever
// it costs. Asks no mesh; the unit's map thread and no transport, as above.
Trajectory FallFrom(Unit const& unit, Point const& velocity);
// The same from another place, where something is about to take the unit
Trajectory FallFrom(Unit const& unit, Point const& from, Point const& velocity);

// Whether a knock sends the unit from the ground onto an arc. Not a unit aboard, which the sweep does not know; not one
// that flies, which would drop; not a fleeing or confused one, whose own movement holds the slot an arc takes.
bool IsKnockedOntoArc(Unit const& unit);
// The flight of a unit that is knocked off the ground at this speed (z up positive). It leaves the floor for a landing
// it can walk away from: near a polygon of its own floor, and, for a unit of the corner search, one from which a way
// leads back to where it stood or to the map's main floor. Else up and down in place. On a map without a mesh any floor
// will do. On the unit's map thread, and only where IsKnockedOntoArc.
Knock KnockFrom(Unit const& unit, Point const& velocity);

// Whether the unit's ways are cut at their connections and arcs lead over them: a bot, or a creature of a bot, that
// goes on foot by an order below the controlled slot, which an arc takes. Every other move crosses in a line.
bool CrossesByArc(Unit const& unit);
// Whether a connection between the two points is walked: too small a step or gap for an arc, or a climb out of water.
// On the unit's map thread.
bool IsWalkedOver(Unit const& unit, Point const& from, Point const& to);
// How the unit gets from where it stands over the connection to its far end. On the unit's map thread.
CrossingChoice Cross(Unit const& unit, Point const& to, bool jumpLink);
// The same over a gap whose take-off is known: the take-off's own arc, asked again from where the unit stands and at
// most at its speed now, when it still lands at the far end.
CrossingChoice Cross(Unit const& unit, Point const& to, Question const& takeoff);
// Sends the unit onto the choice's arc and tells the scripts (OnUnitArcTakeoff). False: it cannot leave now.
bool TakeOff(Unit& unit, CrossingChoice const& choice, char const* asker = ASKER_CONNECTION);
// Tells the scripts that the unit goes from where it stands to the connection's far end in a line (OnUnitGlide). A
// connection that is walked is none.
void NoteGlide(Unit& unit, Point const& to, CrossingChoice const& choice);
// The same for a way that is ordered over its connections, its first count points: one glide for each that is not
// walked. Only of a bot, or a creature of a bot, on foot.
void NoteGlides(Unit& unit, std::vector<G3D::Vector3> const& way, PathStretches::Stretches const& stretches,
                std::size_t count, char const* why);
}  // namespace Acore::JumpArc

#endif
