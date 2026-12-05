/*
 * Copyright (C) 2016+     AzerothCore <www.azerothcore.org>, released under GNU GPL v2 license, you may redistribute it
 * and/or modify it under version 2 of the License, or (at your option), any later version.
 */

#include "CornerPath.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <memory>
#include <mutex>

// The search of CornerPath.h (pathing PA104). How it holds the header's rules:
//
//   - A tile's border is one line for the two tiles that meet there (Spot). Each tile holds its border vertices a
//     rounding step beside the grid's line; taken as they are, the two tiles would overlap in a strip or leave one
//     open between them, and a wedge that runs along the border would go round in the one for ever and be lost in
//     the other.
//   - The fan of a vertex is the row of floor polygons round it (rule 4), each joined to the next by a doorway that
//     ends there. A way of the lowest cost bends at a vertex only round something: so a way may turn at a vertex only
//     where its fan spans more than a half turn, or goes all round it and holds water and dry floor that do not
//     part along one straight line. No turn is made at a vertex on a straight wall, in a room's corner, on a
//     straight shore or on a tile's border with floor all round (Fan).
//   - A root is a place where the way has turned: the start, a vertex, the far end of a connection. It is known by
//     its place on the map and by its run: the polygons of one kind (water or dry) that follow each other in the
//     vertex's fan, so two floors, and the wet and the dry side of a shore vertex, are roots of their own, and a
//     vertex seen through several doorways is one. A root keeps the lowest cost it was reached with; a dearer
//     arrival at the same root is dropped.
//   - A node is a root, a polygon the way has stepped into, and the wedge of directions in which the root sees that
//     polygon through the doorways passed so far. The wedge's sides run through doorway ends, never through a point
//     that was computed. A wedge without width is a ray: a way along an edge, or one that touches a vertex.
//   - A node at its root (the root lies in the polygon) steps through the doorways that hold the root without
//     moving: that is rule 4, the row of polygons round a vertex. A root that turned left goes on round its vertex
//     to the left only, one that turned right to the right: the polygons on the other hand lie in the half plane it
//     has come from, where every way through it could be pulled straight.
//   - A ring is a fan that goes once round its vertex with floor all round. A way turns at its vertex only to save
//     entries into water: it comes in through one polygon, goes round the vertex on one hand and leaves in another,
//     and it could cut the bend short on the other hand, through the polygons that lie there. That is shorter, so
//     the turn is worth it only while the row on the other hand makes more entries. The entries round the hand it
//     turns to only grow from polygon to polygon and those round the other hand only fall, so a root that turns at
//     a ring goes on round it up to one last polygon (Reach), and is not made where the first step is not worth it.
//     On open ground beside a shore that bends a little at every vertex, nearly no vertex is a root then.
//   - A fold: an edge on a tile's border may be linked to two floors that lie over each other. A way from one of
//     them to the other touches that edge in a point both doorways hold and goes back; the point is no vertex. Seen
//     from the mirror image of its root across the edge, that way is a straight line through the second doorway: so
//     a node that has come into a polygon through an edge leaves it through another doorway of the same edge with
//     its root mirrored (Fold), and the answer lists the point where it touched.
//   - A straight piece crosses a polygon once (Crossed). The polygon is convex, so from where the line was in it to
//     where it would come back, the piece inside the polygon is no longer and makes no entry. On a mesh that lies
//     flat on the map no line comes back; where polygons overlap on the map (polygons without area that go round a
//     vertex, as a riser cut into tile polygons holds them, or a polygon wound the other way) a line could go round
//     them for ever at no cost.
//   - A window is opened only where it brings something new to its doorway (Reached). The windows opened through a
//     doorway are kept with it, both ways. A window of which every point was reached before, in the same polygon and
//     layer and at no higher cost, lies on no way that is cheaper than every other: it is dropped, and the way may
//     still turn at the doorway's ends. So the roots that see one stretch of floor do not each cross it. Where
//     polygons without area go round a vertex (a riser's pieces) every polygon is a run of its own and the vertex a
//     root in each; the search once crossed a flight of stairs from every one of them.
//   - The open list's order never goes back (_floor, Floored). A node stands in the list no lower than the node it was
//     made from, and a root costs no less than that order allows. On a mesh that lies flat on the map this changes
//     nothing: along a way the cost and its estimate only grow. Where floor lies over itself on the map (a polygon
//     wound the other way) a straight piece may come out nearer to its root than it went in, and its estimate
//     falls; a root made there costs what the order says. So no root is reached cheaper after its state was opened,
//     and no state is opened twice, on any mesh.
//   - Opening a node cuts each doorway of its polygon to the wedge. Where the cut keeps a doorway's own end, the way
//     may turn there: a new root behind the doorway, which sees the half plane on that end's side.
//   - The open list is ordered by the cost so far plus the straight distance through the node's interval to the goal.
//     An end is a node of its own with its full cost, and the search stops when one is taken from the list. With the
//     goal in water a node in a dry polygon adds the price of the entry that every way on from it makes (Toll): the
//     estimate stays below what the rest costs, and a step into water lowers it by what the step costs. Without it
//     every dry place nearer than one entry's price to the way's ellipse would be opened in vain.
//   - A start that is floor by Settings::startFilter only (rule 1) is opened like floor, and nothing leads back into
//     it: every doorway into it fails the filter. A way that left a convex polygon never gains by coming back into it,
//     so the answer is the one over a mesh where that polygon were floor.
//   - The outward form has no goal to aim at. Its list is ordered by the cost so far plus the distance from the root
//     to the node's interval: no way through the node costs less, and no node behind it lies below it. So the nodes
//     leave the list in the order of their cost, and the first end taken from it is the cheapest of all ends.
//   - To several ends at once (FindNearestEnds) the estimate is the straight distance through the node's interval to
//     the nearest end that is still to come and that no table holds apart from the start. It stays below what the
//     way to any such end costs, so the ends still leave the list in the order of their cost, and the search opens
//     what lies towards its ends instead of all that lies as near as they do. An end taken leaves the estimate.
//   - Entries that do not cost the same (every water rule but the flat one). What an entry costs then hangs on how
//     many the way has made, so a cheap arrival at a root does not stand for a dearer one that has made more
//     entries, or fewer: the dearer one may go on cheaper. A root is therefore also known by its layer: the entries
//     of the way up to it, counted up to the number from which every further entry costs the same. The rule is a
//     list of prices, one for each layer (_price); the flat rule's list has one price and one layer, and its search
//     is the one it was. Each layer of a root keeps its own lowest cost. An arrival is dropped for another layer's
//     only when that one is cheaper by more than its way on can ever cost more: the most by which the two layers'
//     prices differ over any number of further entries, the end's price included (_worse). So no way through a
//     dropped arrival is of the lowest cost. A node's cost is its root's plus the price of its entries since, read
//     from the root's layer. Within one root fewer entries to one place are never dearer, under any list of prices
//     that are not below 0: the tables that keep the fewest entries per root stay as they are.
//   - GOAL_FREE is such a list too: the first entry costs nothing and each later one the penalty; a way that has
//     made an entry pays the penalty at a dry end. The outward form may hold ends of both kinds.
//   - The pieces are flooded over every link between two floor polygons, both ways, also over a link the search does
//     not walk. So two polygons of different pieces are joined by no way, whichever way the links lead.
//
// Everything is measured in doubles on the map (Detour x and z). A float holds a vertex exactly as a double, so no
// frame is needed.
namespace Acore::CornerPath
{
namespace
{
// How near counts as "at", in yards: a root in a doorway, a doorway's end on a wedge's side, a place on a ray.
constexpr double AT = 1e-7;
// Two costs nearer than this are one cost.
constexpr double SAME_COST = 1e-9;
// A wedge narrower than this (the sine of its angle) is a ray.
constexpr double RAY = 1e-9;
// How near to an edge of its polygon, in yards, a window's two ends lie when it has come in by that edge.
constexpr double ON_EDGE = 1e-6;
constexpr double FULL_TURN = 6.283185307179586;
constexpr double HALF_TURN = 3.141592653589793;
// A border vertex nearer than this to its border's line of the grid is taken on the line (Detour's own slack for
// the edges of two tiles that it links).
constexpr double WELD = 0.01;
// More polygons round one vertex than this are not followed.
constexpr std::size_t FAN_MOST = 32;
// So often the windows of a doorway are gone through for one that asks whether they cover it (Reached).
constexpr int REACHED_PASSES = 4;
constexpr std::uint32_t NONE = 0xffffffffu;

// What the one table keeps apart: the first part of a key.
constexpr std::uint64_t KEY_STATE = 1ull << 56;
constexpr std::uint64_t KEY_AT_ROOT = 2ull << 56;
constexpr std::uint64_t KEY_NARROW = 3ull << 56;
constexpr std::uint64_t KEY_RAY = 4ull << 56;
constexpr std::uint64_t KEY_FAN = 5ull << 56;
constexpr std::uint64_t KEY_RING = 6ull << 56;
constexpr std::uint64_t KEY_MIRROR = 7ull << 56;
constexpr std::uint64_t KEY_CROSSED = 8ull << 56;
constexpr std::uint64_t KEY_DOOR = 9ull << 56;

struct Vec
{
    double x = 0.0;
    double z = 0.0;
};

Vec operator-(Vec l, Vec r) { return {l.x - r.x, l.z - r.z}; }
double Cross(Vec l, Vec r) { return l.x * r.z - l.z * r.x; }
double Dot(Vec l, Vec r) { return l.x * r.x + l.z * r.z; }
double Length(Vec v) { return std::sqrt(Dot(v, v)); }
double Dist(Vec l, Vec r) { return Length(l - r); }
Vec Back(Vec v) { return {-v.x, -v.z}; }
Vec MapOf(float const* pos) { return {static_cast<double>(pos[0]), static_cast<double>(pos[2])}; }

Vec Unit(Vec v)
{
    double const length = Length(v);
    return length > 0.0 ? Vec{v.x / length, v.z / length} : Vec();
}

Vec Along(Vec from, Vec to, double part) { return {from.x + (to.x - from.x) * part, from.z + (to.z - from.z) * part}; }

// The mirror image of p across the line through a and b.
Vec Mirror(Vec p, Vec a, Vec b)
{
    Vec const e = b - a;
    double const sq = Dot(e, e);
    if (sq <= 0.0)
        return p;
    Vec const foot = Along(a, b, Dot(p - a, e) / sq);
    return {2.0 * foot.x - p.x, 2.0 * foot.z - p.z};
}

double DistToSegment(Vec p, Vec a, Vec b)
{
    Vec const e = b - a;
    double const sq = Dot(e, e);
    return Dist(p, Along(a, b, sq > 0.0 ? std::clamp(Dot(p - a, e) / sq, 0.0, 1.0) : 0.0));
}

std::uint64_t Bits(double value)
{
    value += 0.0;  // one zero
    std::uint64_t bits = 0;
    std::memcpy(&bits, &value, sizeof(bits));
    return bits;
}

// The shortest way from the root through the interval to the goal, as if nothing stood behind the interval: a
// lower bound for every way that passes it.
double Through(Vec root, Vec a, Vec b, Vec goal)
{
    Vec const e = b - a;
    double const sq = Dot(e, e);
    double const viaA = Dist(root, a) + Dist(a, goal);
    if (sq <= 0.0)
        return viaA;
    double const viaB = Dist(root, b) + Dist(b, goal);
    double const sideGoal = Cross(e, goal - a);
    Vec mirrored = goal;
    if (Cross(e, root - a) * sideGoal > 0.0)
    {
        double const k = 2.0 * sideGoal / sq;
        mirrored = {goal.x + k * e.z, goal.z - k * e.x};
    }
    double const c1 = Cross(a - root, mirrored - root);
    double const c2 = Cross(b - root, mirrored - root);
    if ((c1 <= 0.0 && c2 >= 0.0) || (c1 >= 0.0 && c2 <= 0.0))
        return std::min({Dist(root, mirrored), viaA, viaB});
    return std::min(viaA, viaB);
}

// Where the straight piece meets the doorway's interval; for a piece along it, the interval's nearer end.
Vec Meet(Vec from, Vec to, Vec a, Vec b)
{
    Vec const d = to - from;
    Vec const e = b - a;
    double const den = Cross(d, e);
    if (std::fabs(den) <= 1e-12 * Length(d) * Length(e))
        return Dist(from, a) <= Dist(from, b) ? a : b;
    return Along(a, b, std::clamp(Cross(a - from, d) / den, 0.0, 1.0));
}

// By how much, at most, a point of the stretch from a to b lies farther from `away` than from `close`. (Not `far`
// and `near`: Windows' headers define both as empty macros.)
double MostFarther(Vec away, Vec close, Vec a, Vec b)
{
    auto const farther = [away, close](Vec p) { return Dist(away, p) - Dist(close, p); };
    double most = std::max(farther(a), farther(b));
    // Between its ends the difference turns only where both see the point under one angle to the stretch: on the
    // line through the two, or through one and the other's mirror image.
    Vec const e = b - a;
    for (Vec const& second : {close, Mirror(close, a, b)})
    {
        Vec const d = second - away;
        double const den = Cross(e, d);
        if (std::fabs(den) <= 1e-12 * Length(e) * Length(d))
            continue;
        double const t = Cross(away - a, d) / den;
        if (t > 0.0 && t < 1.0)
            most = std::max(most, farther(Along(a, b, t)));
    }
    return most;
}

// The directions in which a root sees a polygon: from `right` counter-clockwise to `left` (unit vectors, at most a
// half turn apart), every direction, or one ray. A ray also says how far along it the polygon is entered.
struct Wedge
{
    Vec left;
    Vec right;
    double from = 0.0;
    bool full = false;
    bool ray = false;
};

bool Holds(Wedge const& wedge, Vec root, Vec p)
{
    if (wedge.full)
        return true;
    Vec const d = p - root;
    if (Cross(d, wedge.left) < -AT || Cross(wedge.right, d) < -AT)
        return false;
    if (wedge.ray)
        return Dot(d, wedge.right) >= wedge.from - AT;
    return Dot(wedge.left, wedge.right) <= 0.0 || Dot(d, wedge.right) >= -AT;
}

// A doorway cut to a wedge: what is left of it, the wedge behind it, and whether each end is the doorway's own.
struct Cut
{
    Vec a;
    Vec b;
    Wedge wedge;
    bool ownA = false;
    bool ownB = false;
};

// pa is the doorway's end on the left as the root sees it, pb the one on the right. False when the wedge misses it,
// or when all that is left of it is the root's own place: a ray needs a direction.
bool Clip(Vec pa, Vec pb, Vec root, Wedge const& wedge, Cut& cut)
{
    double t0 = 0.0;
    double t1 = 1.0;
    int by0 = 0;
    int by1 = 0;
    Vec const da = pa - root;
    Vec const db = pb - root;
    if (!wedge.full)
    {
        double const sides[3][2] = {{Cross(da, wedge.left), Cross(db, wedge.left)},
                                    {Cross(wedge.right, da), Cross(wedge.right, db)},
                                    {Dot(da, wedge.right) - wedge.from, Dot(db, wedge.right) - wedge.from}};
        int const rules = wedge.ray || Dot(wedge.left, wedge.right) > 0.0 ? 3 : 2;
        for (int i = 0; i < rules; ++i)
        {
            double const s0 = sides[i][0];
            double const s1 = sides[i][1];
            if (s0 < -AT && s1 < -AT)
                return false;
            if (s0 < -AT)
            {
                double const t = std::min(1.0, s0 / (s0 - s1));
                if (t > t0)
                {
                    t0 = t;
                    by0 = i + 1;
                }
            }
            else if (s1 < -AT)
            {
                double const t = std::max(0.0, s0 / (s0 - s1));
                if (t < t1)
                {
                    t1 = t;
                    by1 = i + 1;
                }
            }
        }
        if ((t0 - t1) * Dist(pa, pb) > AT)
            return false;
        if (t0 > t1)
            t0 = t1 = 0.5 * (t0 + t1);
    }
    cut.ownA = by0 == 0;
    cut.ownB = by1 == 0;
    cut.a = t0 <= 0.0 ? pa : t0 >= 1.0 ? pb : Along(pa, pb, t0);
    cut.b = t1 >= 1.0 ? pb : t1 <= 0.0 ? pa : Along(pa, pb, t1);
    bool const point = Dist(cut.a, cut.b) <= AT;
    if (point && cut.ownA)
        cut.b = cut.a = pa;
    else if (point && cut.ownB)
        cut.a = cut.b = pb;
    Vec const toA = cut.a - root;
    Vec const toB = cut.b - root;
    if (wedge.ray)
    {
        cut.wedge = wedge;
        cut.wedge.from = std::max(wedge.from, std::min(Dot(toA, wedge.right), Dot(toB, wedge.right)));
        return true;
    }
    cut.wedge = Wedge();
    cut.wedge.left = by0 == 1 ? wedge.left : Unit(toA);
    cut.wedge.right = by1 == 2 ? wedge.right : Unit(toB);
    if (point || Cross(cut.wedge.right, cut.wedge.left) <= RAY)
    {
        Vec const first = Dot(toA, toA) <= Dot(toB, toB) ? toA : toB;
        if (Length(first) <= AT)
            return false;
        cut.wedge.left = cut.wedge.right = Unit(first);
        cut.wedge.from = Length(first);
        cut.wedge.ray = true;
    }
    return true;
}

struct Key
{
    std::uint64_t part[4];
};

// Keys to small numbers, in one flat table: no allocation per entry.
class Table
{
public:
    // The number kept for the key. `fresh` says that the key was new and now holds `init`.
    std::uint32_t& At(Key const& key, std::uint32_t init, bool& fresh)
    {
        if ((_used + 1) * 4 > _slots.size() * 3)
            Grow();
        std::size_t const mask = _slots.size() - 1;
        std::size_t i = Hash(key) & mask;
        while (_slots[i].used && std::memcmp(&_slots[i].key, &key, sizeof(Key)) != 0)
            i = (i + 1) & mask;
        fresh = !_slots[i].used;
        if (fresh)
        {
            _slots[i].key = key;
            _slots[i].value = init;
            _slots[i].used = true;
            ++_used;
        }
        return _slots[i].value;
    }

    // The number kept for the key, or none. Nothing is put in.
    std::uint32_t const* Find(Key const& key) const
    {
        if (_slots.empty())
            return nullptr;
        std::size_t const mask = _slots.size() - 1;
        std::size_t i = Hash(key) & mask;
        while (_slots[i].used && std::memcmp(&_slots[i].key, &key, sizeof(Key)) != 0)
            i = (i + 1) & mask;
        return _slots[i].used ? &_slots[i].value : nullptr;
    }

    std::size_t Bytes() const { return _slots.capacity() * sizeof(Slot); }

private:
    struct Slot
    {
        Key key = {};
        std::uint32_t value = 0;
        bool used = false;
    };

    static std::size_t Hash(Key const& key)
    {
        std::uint64_t h = 0x9e3779b97f4a7c15ull;
        for (std::uint64_t part : key.part)
        {
            h = (h ^ part) * 0xff51afd7ed558ccdull;
            h ^= h >> 32;
        }
        return static_cast<std::size_t>(h);
    }

    void Grow()
    {
        std::vector<Slot> old;
        old.swap(_slots);
        _slots.assign(old.empty() ? 256 : old.size() * 2, Slot());
        _used = 0;
        bool fresh = false;
        for (Slot const& slot : old)
            if (slot.used)
                At(slot.key, slot.value, fresh);
    }

    std::vector<Slot> _slots;
    std::size_t _used = 0;
};

// A doorway's end: where it is, and which vertex of the mesh it is.
struct End
{
    Vec at;
    float const* vert = nullptr;
    dtPolyRef poly = 0;
    int index = -1;
};

// A doorway of the polygon that is being opened (rule 3). `a` is the end towards the edge's first vertex: the left
// one, seen from inside. This polygon's vertex at an end of a border doorway may have a twin: the vertex of the polygon
// behind the doorway that is the same corner, held by the other tile (up to 0.01 yd away, as Detour links). The
// doorway ends at whichever of the two cuts it shorter.
struct Door
{
    End a;
    End b;
    End twinA;
    End twinB;
    dtPolyRef to = 0;
    int edge = 0;
    bool wet = false;
    bool border = false;
};

// A connection the way may step onto from the polygon that is being opened (rule 5).
struct Hop
{
    End on;
    End off;
    dtPolyRef con = 0;
    dtPolyRef land = 0;
    bool conWet = false;
    bool landWet = false;
};

struct View
{
    dtPolyRef ref = 0;
    dtMeshTile const* tile = nullptr;
    dtPoly const* poly = nullptr;
    int count = 0;
    bool wet = false;
    Vec v[DT_VERTS_PER_POLYGON];
};

// A polygon that has a vertex, and what it shows of the floor round it.
struct Spoke
{
    dtPolyRef ref = 0;
    dtMeshTile const* tile = nullptr;
    dtPoly const* poly = nullptr;
    int index = 0;
    Vec before;  // from the vertex along the polygon's edge that ends there
    Vec after;   // and along the edge that starts there
    bool wet = false;
};

// One step of the row round a vertex.
enum class Round : std::uint8_t
{
    ON,     // into the next polygon, which leads back the same way
    WALL,   // nothing leads on at the vertex
    UNSURE  // something does, but not plainly
};

// A run of a fan: the polygons of one kind that follow each other round the vertex.
struct Sector
{
    dtPolyRef first = 0;  // the polygon that stands for the run
    bool corner = false;  // a way may turn at the vertex (the same for every run of the fan)
};

// A polygon's place in a ring: a fan that goes once round its vertex, with floor all round, and holds a shore at which
// a way may turn. The polygons of one ring stand in a row, each the next to the right of the one before it, and the
// first of the last.
struct Seat
{
    dtPolyRef ref = 0;
    std::uint32_t first = 0;  // the ring's first seat
    std::uint16_t count = 0;  // how many seats it has
    std::uint16_t at = 0;     // which of them this one is
    bool wet = false;
};

// The vertices of a tile that lie on its border.
struct Rim
{
    dtMeshTile const* tile = nullptr;
    std::vector<std::uint8_t> sides;  // per vertex of the tile: the borders it ends an edge on, a bit each
};

// Per vertex of the tile (sides holds one byte for each, all 0): the borders of the tile it ends an edge on.
void ReadRim(dtMeshTile const* tile, std::uint8_t* sides)
{
    for (int p = 0; p < tile->header->polyCount; ++p)
    {
        dtPoly const& poly = tile->polys[p];
        if (poly.getType() == DT_POLYTYPE_OFFMESH_CONNECTION)
            continue;
        for (int j = 0; j < poly.vertCount; ++j)
        {
            if (!(poly.neis[j] & DT_EXT_LINK))
                continue;
            for (unsigned int vertex : {poly.verts[j], poly.verts[(j + 1) % poly.vertCount]})
                sides[vertex] |= static_cast<std::uint8_t>(1u << ((poly.neis[j] & 7) / 2));
        }
    }
}

// The slot of a tile in its mesh, or -1 when the mesh does not hold it there.
int SlotOf(dtNavMesh const& mesh, dtMeshTile const* tile)
{
    if (!tile || !tile->header || mesh.getMaxTiles() <= 0)
        return -1;
    std::ptrdiff_t const slot = tile - mesh.getTile(0);
    return slot >= 0 && slot < mesh.getMaxTiles() ? static_cast<int>(slot) : -1;
}

enum class Side : std::uint8_t
{
    ALL,
    LEFT,
    RIGHT
};

struct Root
{
    Vec at;
    double cost = 0.0;            // from the start to here, entries included
    Vec dir;                      // the direction it was come to in; none for Side::ALL
    float const* vert = nullptr;  // the vertex in its tile; none for the start
    dtPolyRef vertexPoly = 0;
    int vertexIndex = -1;
    std::uint32_t state = NONE;
    std::uint32_t next = NONE;  // the next root of the same state and cost
    std::uint32_t on = NONE;    // a connection's far end: the root where the way stepped onto it
    std::uint32_t had = 0;      // its layer: the entries into water of the way up to here, counted up to _most
    Side side = Side::ALL;
    // A root that has turned at a ring's vertex: the last polygon round the vertex in which the way may leave it
    // (Reach). 0: none.
    dtPolyRef last = 0;
    // The image of a root across an edge the way has touched (Fold): no place of the mesh. vertexPoly and vertexIndex
    // then name that polygon and its edge.
    bool mirror = false;
};

// A polygon and a place in it: what a root is known by, with the lowest cost it was reached with.
struct State
{
    double best = 0.0;
    std::uint32_t first = NONE;
};

enum class Step : std::uint8_t
{
    START,
    DOOR,  // through a doorway into the next polygon
    FOLD,  // through a doorway of the edge the way came in by, back to the side it came from
    TURN,  // a new root in the polygon of the node before
    HOP,   // onto a connection, along it and off into the polygon
    END
};

struct Node
{
    Wedge wedge;
    Vec a;  // the interval on the doorway it came through; at its root: the root
    Vec b;
    dtPolyRef poly = 0;
    std::uint32_t parent = NONE;
    std::uint32_t root = 0;
    std::uint32_t pens = 0;  // entries into water since the root; for Step::END: which end
    Step step = Step::START;
    bool atRoot = false;
    bool entry = false;     // the step was an entry into water
    bool entryOff = false;  // a hop: stepping off the connection was one
};

struct Open
{
    double key = 0.0;
    std::uint32_t node = 0;
};

// A window that has been opened, in the row of those that came through the same doorway (Reached).
struct Seen
{
    std::uint32_t node = 0;
    std::uint32_t next = NONE;
};

// What a window's way has cost up to its root's side of the doorway and behind it, and its layer on either side.
struct Spent
{
    double before = 0.0;
    double after = 0.0;
    std::uint32_t hadBefore = 0;
    std::uint32_t hadAfter = 0;
};

bool Later(Open const& l, Open const& r) { return l.key > r.key || (l.key == r.key && l.node > r.node); }

struct Target
{
    dtPolyRef ref = 0;
    Vec at;
    std::uint32_t index = 0;
    bool wet = false;
};

// A point of the answer while it is written.
struct Raw
{
    Vec at;
    float const* pos = nullptr;
    PointKind kind = PointKind::START;
    dtPolyRef vertexPoly = 0;
    int vertexIndex = -1;
    std::uint32_t firstPoly = 0;
    std::uint32_t fold = NONE;  // the node that touched an edge here
    float own[3] = {0.0f, 0.0f, 0.0f};
};

float const* PosOf(Raw const& raw) { return raw.pos ? raw.pos : raw.own; }

// An entry into water while the answer is written: the row's index of the water polygon, and where it happens.
struct Soak
{
    std::uint32_t into = 0;
    std::uint32_t node = 0;
    bool atPoint = false;
    Vec at;
};

class Search
{
public:
    Search(dtNavMesh const& mesh, Settings const& settings, Rims const* rims)
        : _mesh(mesh), _settings(settings), _known(rims)
    {
    }

    // To the cheapest of the ends. With `estimate` the open list is ordered towards the nearest of them; else outward.
    // With `several` (FindNearestEnds): on past the first end to the `most` cheapest, each written there as it leaves
    // the list: the first at any cost, the others while the cost stays within `reach`.
    Answer Run(Place const& start, Place const* ends, std::size_t count, bool estimate, Pieces const* pieces,
               NearestEnds* several = nullptr, std::size_t most = 1, double reach = 0.0)
    {
        Answer answer;
        View view;
        bool const counted =
            _settings.waterRule != WaterRule::AT_MOST || _settings.waterEntriesCounted <= MOST_ENTRIES_COUNTED;
        if (!_settings.filter || !counted || !Good(start, view, true))
        {
            answer.status = Status::BAD_INPUT;
            return answer;
        }
        Vec const from = Into(view, MapOf(start.pos));
        for (std::size_t i = 0; i < count; ++i)
        {
            View there;
            if (Good(ends[i], there, false))
                _ends.push_back(
                    {ends[i].ref, Into(there, MapOf(ends[i].pos)), static_cast<std::uint32_t>(i), there.wet});
        }
        if (_ends.empty())
        {
            answer.status = Status::BAD_INPUT;
            return answer;
        }
        // The ends no table holds apart from the start: the search waits for these alone and its estimate aims at them
        _goals = _ends;
        if (pieces && pieces->BuiltFor(*_settings.filter))
        {
            // the pieces the way starts in: the start's own, or for a start that is no floor (rule 1) those of the
            // floor it links to, which the way leaves into
            std::vector<dtPolyRef> starts;
            if (_settings.filter->passFilter(start.ref, view.tile, view.poly))
                starts.push_back(start.ref);
            else
                for (unsigned int l = view.poly->firstLink; l != DT_NULL_LINK; l = view.tile->links[l].next)
                {
                    dtMeshTile const* tile = nullptr;
                    dtPoly const* poly = nullptr;
                    dtPolyRef const ref = view.tile->links[l].ref;
                    _mesh.getTileAndPolyByRefUnsafe(ref, &tile, &poly);
                    if (_settings.filter->passFilter(ref, tile, poly))
                        starts.push_back(ref);
                }
            // An end that lies apart from every piece the way starts in is never reached: with all of them so there
            // is no way, and FindNearestEnds does not wait for such an end
            _goals.clear();
            for (Target const& end : _ends)
            {
                bool apart = true;
                for (dtPolyRef const ref : starts)
                    apart = apart && pieces->Apart(ref, end.ref);
                if (!apart)
                    _goals.push_back(end);
            }
            if (_goals.empty())
            {
                answer.status = Status::NO_CONNECTION;
                return answer;
            }
        }
        std::size_t const joined = _goals.size();
        _estimate = estimate;
        // every way on from a dry place makes an entry only when every end lies in water (Toll)
        _goalWet = std::all_of(_goals.begin(), _goals.end(), [](Target const& goal) { return goal.wet; });
        _penalty = std::max(0.0, _settings.waterEntryPenalty);
        Prices();

        bool fresh = false;
        _table.At(Key{{KEY_STATE, start.ref, Bits(from.x), Bits(from.z)}}, 0, fresh);
        _states.push_back({0.0, 0});
        Root first;
        first.at = from;
        first.state = 0;
        _roots.push_back(first);
        Node seed;
        seed.poly = start.ref;
        seed.wedge.full = true;
        seed.a = seed.b = from;
        seed.atRoot = true;
        _table.At(Key{{KEY_AT_ROOT, start.ref, 0, 0}}, 0, fresh);
        Push(seed, Ahead(from, view.wet, 0));

        std::vector<char> taken(several ? count : 0, 0);
        double bound = 0.0;  // several, once the first end is in: no end beyond this cost
        while (!_open.empty())
        {
            std::pop_heap(_open.begin(), _open.end(), Later);
            std::uint32_t const index = _open.back().node;
            double const key = _open.back().key;
            _floor = key;
            _open.pop_back();
            if (several && !several->ends.empty() && key > bound)
                break;  // the list is left in the order of cost and estimate: every end still to come is dearer
            if (_settings.maxCost > 0.0 && key > _settings.maxCost)
            {
                // rule 10: in the same order, every way still to come costs more than the bound
                answer.status = Status::TOO_LONG;
                break;
            }
            if (_nodes[index].step == Step::END)
            {
                if (!several)
                {
                    Trace(index, start, ends, answer);
                    break;
                }
                // An end leaves the list first by its cheapest way: what comes later for the same end is not read
                std::uint32_t const which = _nodes[index].pens;
                if (taken[which])
                    continue;
                taken[which] = 1;
                // the estimate aims at the ends still to come
                _goals.erase(std::remove_if(_goals.begin(), _goals.end(),
                                            [which](Target const& goal) { return goal.index == which; }),
                             _goals.end());
                Answer way;
                Trace(index, start, ends, way);
                several->ends.push_back({way.end, way.mapLength, way.cost});
                if (several->ends.size() == 1)
                    bound = std::max(key, reach);
                if (several->ends.size() >= std::min(most, joined))
                    break;
                continue;
            }
            Root const& root = _roots[_nodes[index].root];
            if (root.cost > _states[root.state].best + SAME_COST)
                continue;  // its root has been reached cheaper since
            if (_settings.maxNodes && _nodes.size() >= _settings.maxNodes)
            {
                answer.status = Status::LIMIT;
                break;
            }
            Expand(index);
        }
        if (answer.status == Status::NOT_ANSWERED)
            answer.status = Status::NO_CONNECTION;
        answer.counters.nodesMade = _nodes.size();
        answer.counters.bytes = _nodes.capacity() * sizeof(Node) + _open.capacity() * sizeof(Open) +
                                _roots.capacity() * sizeof(Root) + _states.capacity() * sizeof(State) +
                                _sectors.capacity() * sizeof(Sector) + _seats.capacity() * sizeof(Seat) +
                                _seen.capacity() * sizeof(Seen) + _table.Bytes();
        answer.counters.polysTouched = _touched;
        return answer;
    }

    // JudgePlace's answer.
    PlaceFault Judge(Place const& place, bool start, double& off)
    {
        View view;
        off = 0.0;
        return _settings.filter ? Fault(place, view, start, off) : PlaceFault::NO_FILTER;
    }

private:
    bool Wet(dtPoly const* poly) const { return (poly->flags & _settings.waterFlags) != 0; }

    // The water rule as a list of prices (rule 6): _price[i] is what an entry costs a way that has made i before it,
    // and after more than the list holds, what the last one says. A list of one price is the flat rule.
    void Prices()
    {
        _price.assign(1, _penalty);
        _dryEnd = 0.0;
        if (_settings.waterRule == WaterRule::AT_MOST)
        {
            _price.assign(_settings.waterEntriesCounted, _penalty);
            _price.push_back(0.0);
        }
        else if (_settings.waterRule == WaterRule::HALVING)
        {
            _price.clear();
            for (std::uint32_t i = 0; i < HALVING_ENTRIES; ++i)
                _price.push_back(std::ldexp(_penalty, -static_cast<int>(i)));
            _price.push_back(0.0);
        }
        else if (_settings.waterRule == WaterRule::GOAL_FREE)
        {
            // Told from the way's start: its first entry is the free one. A way to a dry end has none free and pays
            // for that one where it ends. With no end in water the rule is the flat one.
            bool wet = false;
            for (Target const& end : _ends)
                wet = wet || end.wet;
            if (wet)
            {
                _price = {0.0, _penalty};
                _dryEnd = _penalty;
            }
        }
        while (_price.size() > 1 && _price[_price.size() - 2] == _price.back())
            _price.pop_back();
        _most = static_cast<std::uint32_t>(_price.size() - 1);
        _sum.assign(1, 0.0);
        for (std::uint32_t i = 0; i < _most; ++i)
            _sum.push_back(_sum.back() + _price[i]);
        // _worse[j * layers + k]: the most a way in layer j can have to pay more, for what comes, than a way in layer
        // k that goes on like it. Behind _most further entries both pay the same for each, so no more are tried.
        std::uint32_t const layers = _most + 1;
        _worse.assign(static_cast<std::size_t>(layers) * layers, 0.0);
        for (std::uint32_t j = 0; j < layers; ++j)
            for (std::uint32_t k = 0; k < layers; ++k)
                for (std::uint32_t more = 0; j != k && more <= layers; ++more)
                {
                    double const gap = Paid(j, more) - Paid(k, more);
                    double const atDryEnd = (Layer(j, more) ? _dryEnd : 0.0) - (Layer(k, more) ? _dryEnd : 0.0);
                    double& worst = _worse[static_cast<std::size_t>(j) * layers + k];
                    worst = std::max(worst, std::max(gap, gap + atDryEnd));
                }
    }

    // What `more` entries cost a way that has made `had` (a layer) before them.
    double Paid(std::uint32_t had, std::uint32_t more) const
    {
        if (!_most)
            return _price[0] * more;
        std::uint32_t const all = had + more;
        return (all <= _most ? _sum[all] : _sum[_most] + _price[_most] * (all - _most)) - _sum[had];
    }

    // The layer of a way in layer `had` after `more` entries.
    std::uint32_t Layer(std::uint32_t had, std::uint32_t more) const { return std::min(had + more, _most); }

    void Fill(View& view, dtPolyRef ref, dtMeshTile const* tile, dtPoly const* poly)
    {
        view.ref = ref;
        view.tile = tile;
        view.poly = poly;
        view.count = poly->vertCount;
        view.wet = Wet(poly);
        for (int i = 0; i < view.count; ++i)
            view.v[i] = Spot(tile, poly->verts[i]);
    }

    void Fill(View& view, dtPolyRef ref)
    {
        dtMeshTile const* tile = nullptr;
        dtPoly const* poly = nullptr;
        _mesh.getTileAndPolyByRefUnsafe(ref, &tile, &poly);
        Fill(view, ref, tile, poly);
    }

    // A good place (the header's Place): its polygon is floor (a start's may pass Settings::startFilter instead), no
    // connection, and holds it within PLACE_SLACK.
    bool Good(Place const& place, View& view, bool start)
    {
        double off = 0.0;
        return Fault(place, view, start, off) == PlaceFault::NONE;
    }

    // Why a place is not good, or NONE. off: how far outside its polygon the position lies on the map (0 inside).
    PlaceFault Fault(Place const& place, View& view, bool start, double& off)
    {
        off = 0.0;
        dtMeshTile const* tile = nullptr;
        dtPoly const* poly = nullptr;
        if (!place.ref || dtStatusFailed(_mesh.getTileAndPolyByRef(place.ref, &tile, &poly)) || !tile || !poly)
            return PlaceFault::NO_POLYGON;
        if (poly->getType() == DT_POLYTYPE_OFFMESH_CONNECTION)
            return PlaceFault::CONNECTION;
        if (!_settings.filter->passFilter(place.ref, tile, poly) &&
            !(start && _settings.startFilter && _settings.startFilter->passFilter(place.ref, tile, poly)))
            return PlaceFault::NOT_FLOOR;
        Fill(view, place.ref, tile, poly);
        if (view.count < 3)
            return PlaceFault::FEW_VERTICES;
        Vec const at = MapOf(place.pos);
        Vec low = view.v[0];
        Vec high = view.v[0];
        for (int i = 0; i < view.count; ++i)
        {
            Vec const a = view.v[i];
            Vec const b = view.v[(i + 1) % view.count];
            low = {std::min(low.x, a.x), std::min(low.z, a.z)};
            high = {std::max(high.x, a.x), std::max(high.z, a.z)};
            double const length = Dist(a, b);
            if (length > 0.0)
                off = std::max(off, Cross(b - a, at - a) / length);
        }
        off = std::max({off, low.x - at.x, at.x - high.x, low.z - at.z, at.z - high.z});
        return off > PLACE_SLACK ? PlaceFault::OUTSIDE : PlaceFault::NONE;
    }

    // The place itself when the polygon holds it, else the polygon's nearest point: the search walks from there.
    static Vec Into(View const& view, Vec at)
    {
        // outside an edge; or, beside a polygon without area, on its line and past its end
        Vec low = view.v[0];
        Vec high = view.v[0];
        bool outside = false;
        for (int i = 0; i < view.count; ++i)
        {
            low = {std::min(low.x, view.v[i].x), std::min(low.z, view.v[i].z)};
            high = {std::max(high.x, view.v[i].x), std::max(high.z, view.v[i].z)};
            outside = outside || Cross(view.v[(i + 1) % view.count] - view.v[i], at - view.v[i]) > 0.0;
        }
        outside = outside || at.x < low.x || at.x > high.x || at.z < low.z || at.z > high.z;
        if (!outside)
            return at;
        Vec best = at;
        double bestDist = -1.0;
        for (int i = 0; i < view.count; ++i)
        {
            Vec const a = view.v[i];
            Vec const b = view.v[(i + 1) % view.count];
            Vec const e = b - a;
            double const sq = Dot(e, e);
            Vec const on = Along(a, b, sq > 0.0 ? std::clamp(Dot(at - a, e) / sq, 0.0, 1.0) : 0.0);
            double const dist = Dist(at, on);
            if (bestDist < 0.0 || dist < bestDist)
            {
                bestDist = dist;
                best = on;
            }
        }
        return best;
    }

    End EndOf(dtPolyRef ref, dtMeshTile const* tile, dtPoly const* poly, int index)
    {
        return {Spot(tile, poly->verts[index]), &tile->verts[poly->verts[index] * 3], ref, index};
    }

    // Per vertex of the tile, the borders it ends an edge on: from the caller's Rims when they hold the tile, else read
    // here once per search.
    std::uint8_t const* SidesOf(dtMeshTile const* tile)
    {
        if (_rimTile == tile)
            return _rimSides;
        std::uint8_t const* sides = _known ? _known->Of(tile) : nullptr;
        for (std::size_t i = 0; !sides && i < _rims.size(); ++i)
            if (_rims[i]->tile == tile)
                sides = _rims[i]->sides.data();
        if (!sides)
        {
            _rims.push_back(std::make_unique<Rim>());
            Rim& rim = *_rims.back();
            rim.tile = tile;
            rim.sides.assign(static_cast<std::size_t>(tile->header->vertCount), 0);
            ReadRim(tile, rim.sides.data());
            sides = rim.sides.data();
        }
        _rimTile = tile;
        _rimSides = sides;
        return sides;
    }

    // Where the search takes a vertex to be: where its tile holds it, and a vertex that ends an edge on the tile's
    // border on that border's line. The border is a line of the mesh's grid, and the grid gives the two tiles that
    // meet there one number for it. Each tile holds its border vertices a rounding step beside that line, and not
    // the same step: taken as they are, the two tiles would overlap in a strip or leave one open between them.
    // Along the border nothing is moved: every polygon keeps its shape but for that step across the border.
    Vec Spot(dtMeshTile const* tile, unsigned int vertex)
    {
        Vec at = MapOf(&tile->verts[vertex * 3]);
        std::uint8_t const sides = SidesOf(tile)[vertex];
        if (!sides)
            return at;
        dtNavMeshParams const* grid = _mesh.getParams();
        for (int side = 0; side < 8; side += 2)
        {
            if (!(sides & (1u << (side / 2))))
                continue;
            bool const upright = side == 0 || side == 4;  // the border is a line of one x
            int const index = (upright ? tile->header->x : tile->header->y) + (side < 4 ? 1 : 0);
            double const line =
                static_cast<double>(upright ? grid->orig[0] : grid->orig[2]) +
                static_cast<double>(index) * static_cast<double>(upright ? grid->tileWidth : grid->tileHeight);
            double& value = upright ? at.x : at.z;
            if (std::fabs(value - line) <= WELD)
                value = line;
        }
        return at;
    }

    // Rule 3 for a link across a tile border: the edge, cut to the stretch of the border line that the other polygon
    // covers with its edges facing this side. False when the two do not meet on the map.
    bool BorderDoor(dtLink const& link, dtMeshTile const* otherTile, dtPoly const* other, Door& door)
    {
        bool const upright = link.side == 0 || link.side == 4;  // the border is a line of one x
        End lo = door.a;
        End hi = door.b;
        bool const forward = Beside(upright, lo.at) <= Beside(upright, hi.at);
        if (!forward)
            std::swap(lo, hi);
        double const line = upright ? lo.at.x : lo.at.z;
        unsigned int const facing = DT_EXT_LINK | static_cast<unsigned int>((link.side + 4) & 7);
        bool any = false;
        End low;
        End high;
        for (int k = 0; k < other->vertCount; ++k)
        {
            if (other->neis[k] != facing)
                continue;
            End const ends[2] = {EndOf(link.ref, otherTile, other, k),
                                 EndOf(link.ref, otherTile, other, (k + 1) % other->vertCount)};
            if (std::fabs((upright ? ends[0].at.x : ends[0].at.z) - line) > 0.01)
                continue;
            for (End const& end : ends)
            {
                if (!any || Beside(upright, end.at) < Beside(upright, low.at))
                    low = end;
                if (!any || Beside(upright, end.at) > Beside(upright, high.at))
                    high = end;
                any = true;
            }
        }
        if (!any)
            return false;
        End twinLo;
        End twinHi;
        if (Dist(low.at, lo.at) <= 0.01)
            twinLo = low;
        if (Dist(high.at, hi.at) <= 0.01)
            twinHi = high;
        if (Beside(upright, low.at) > Beside(upright, lo.at))
            lo = low;
        if (Beside(upright, high.at) < Beside(upright, hi.at))
            hi = high;
        if (!(Beside(upright, hi.at) > Beside(upright, lo.at)))
            return false;
        door.a = forward ? lo : hi;
        door.b = forward ? hi : lo;
        door.twinA = forward ? twinLo : twinHi;
        door.twinB = forward ? twinHi : twinLo;
        return true;
    }

    static double Beside(bool upright, Vec at) { return upright ? at.z : at.x; }

    // Rule 5: the ends of a connection that the polygon may step onto.
    void ReadHops(View const& view, dtPolyRef ref, dtMeshTile const* tile, dtPoly const* poly)
    {
        dtPolyRef lands[2] = {0, 0};
        bool wet[2] = {false, false};
        for (unsigned int l = poly->firstLink; l != DT_NULL_LINK; l = tile->links[l].next)
        {
            dtLink const& link = tile->links[l];
            if (link.edge > 1)
                continue;
            dtMeshTile const* landTile = nullptr;
            dtPoly const* land = nullptr;
            _mesh.getTileAndPolyByRefUnsafe(link.ref, &landTile, &land);
            if (land->getType() == DT_POLYTYPE_OFFMESH_CONNECTION ||
                !_settings.filter->passFilter(link.ref, landTile, land))
                continue;
            lands[link.edge] = link.ref;
            wet[link.edge] = Wet(land);
        }
        int const index = static_cast<int>(poly - tile->polys) - tile->header->offMeshBase;
        bool const both = index >= 0 && index < tile->header->offMeshConCount &&
                          (tile->offMeshCons[index].flags & DT_OFFMESH_CON_BIDIR) != 0;
        for (int k = 0; k < 2; ++k)
        {
            if (lands[k] != view.ref || !lands[1 - k] || (k == 1 && !both))
                continue;
            bool known = false;
            for (Hop const& hop : _hops)
                known = known || (hop.con == ref && hop.on.index == k);
            if (known)
                continue;
            Hop hop;
            hop.on = EndOf(ref, tile, poly, k);
            hop.off = EndOf(ref, tile, poly, 1 - k);
            hop.con = ref;
            hop.land = lands[1 - k];
            hop.conWet = Wet(poly);
            hop.landWet = wet[1 - k];
            _hops.push_back(hop);
        }
    }

    // The doorways of a polygon and the connections it may step onto, from its links.
    void ReadDoors(View const& view)
    {
        _doors.clear();
        _hops.clear();
        for (unsigned int l = view.poly->firstLink; l != DT_NULL_LINK; l = view.tile->links[l].next)
        {
            dtLink const& link = view.tile->links[l];
            dtMeshTile const* tile = nullptr;
            dtPoly const* poly = nullptr;
            _mesh.getTileAndPolyByRefUnsafe(link.ref, &tile, &poly);
            if (!_settings.filter->passFilter(link.ref, tile, poly))
                continue;
            if (poly->getType() == DT_POLYTYPE_OFFMESH_CONNECTION)
            {
                ReadHops(view, link.ref, tile, poly);
                continue;
            }
            if (link.edge >= view.count)
                continue;
            bool known = false;
            for (Door const& door : _doors)
                known = known || (door.edge == link.edge && door.to == link.ref);
            if (known)
                continue;
            Door door;
            door.a = EndOf(view.ref, view.tile, view.poly, link.edge);
            door.b = EndOf(view.ref, view.tile, view.poly, (link.edge + 1) % view.count);
            door.to = link.ref;
            door.edge = link.edge;
            door.wet = Wet(poly);
            door.border = link.side != 0xff;
            if (door.border && !BorderDoor(link, tile, poly, door))
                continue;
            _doors.push_back(door);
        }
    }

    // One step of the row round the polygon's vertex (rule 4): to the left through the edge that starts at the
    // vertex, to the right through the edge that ends there. ON only where the step is plain: one doorway on that
    // edge reaches the vertex, the polygon behind it has the vertex at the same place, and the same step leads back.
    Round StepRound(Spoke const& from, bool left, bool back, Spoke& to)
    {
        int const count = from.poly->vertCount;
        int const edge = left ? from.index : (from.index + count - 1) % count;
        unsigned int const nei = from.poly->neis[edge];
        if (!nei)
            return Round::WALL;
        if (!(nei & DT_EXT_LINK))
        {
            to.ref = _mesh.getPolyRefBase(from.tile) | static_cast<dtPolyRef>(nei - 1);
            to.tile = from.tile;
            to.poly = &from.tile->polys[nei - 1];
            if (to.poly->getType() == DT_POLYTYPE_OFFMESH_CONNECTION ||
                !_settings.filter->passFilter(to.ref, to.tile, to.poly))
                return Round::WALL;
            to.index = -1;
            for (int i = 0; i < to.poly->vertCount; ++i)
                if (to.poly->verts[i] == from.poly->verts[from.index])
                    to.index = i;
            return to.index < 0 ? Round::UNSURE : Round::ON;
        }
        float const* vert = &from.tile->verts[from.poly->verts[from.index] * 3];
        Vec const at = Spot(from.tile, from.poly->verts[from.index]);
        int doors = 0;
        bool plain = true;
        for (unsigned int l = from.poly->firstLink; l != DT_NULL_LINK; l = from.tile->links[l].next)
        {
            dtLink const& link = from.tile->links[l];
            if (link.edge != edge || link.side == 0xff || (doors && link.ref == to.ref))
                continue;
            dtMeshTile const* tile = nullptr;
            dtPoly const* poly = nullptr;
            _mesh.getTileAndPolyByRefUnsafe(link.ref, &tile, &poly);
            if (poly->getType() == DT_POLYTYPE_OFFMESH_CONNECTION ||
                !_settings.filter->passFilter(link.ref, tile, poly))
                continue;
            Door door;
            door.a = EndOf(from.ref, from.tile, from.poly, edge);
            door.b = EndOf(from.ref, from.tile, from.poly, (edge + 1) % count);
            if (!BorderDoor(link, tile, poly, door))
                continue;
            End const& end = left ? door.a : door.b;
            End const& twin = left ? door.twinA : door.twinB;
            if (Dist(end.at, at) > AT)
                continue;  // the doorway ends short of the vertex
            ++doors;
            plain = plain && end.vert == vert && twin.vert && twin.at.x == at.x && twin.at.z == at.z;
            to.ref = link.ref;
            to.tile = tile;
            to.poly = poly;
            to.index = twin.index;
        }
        if (!doors)
            return Round::WALL;
        if (doors > 1 || !plain)
            return Round::UNSURE;
        if (back)
        {
            Spoke home;
            if (StepRound(to, !left, false, home) != Round::ON || home.ref != from.ref || home.index != from.index)
                return Round::UNSURE;
        }
        return Round::ON;
    }

    // What the polygon shows of the floor round its vertex. False when it is no plain corner of the polygon: an edge
    // without length there, or another edge of the polygon that passes through the vertex.
    bool Look(Spoke& spoke)
    {
        int const count = spoke.poly->vertCount;
        Vec v[DT_VERTS_PER_POLYGON];
        for (int i = 0; i < count; ++i)
            v[i] = Spot(spoke.tile, spoke.poly->verts[i]);
        Vec const at = v[spoke.index];
        int const edge = (spoke.index + count - 1) % count;
        spoke.before = v[edge] - at;
        spoke.after = v[(spoke.index + 1) % count] - at;
        spoke.wet = Wet(spoke.poly);
        bool plain = count >= 3 && Length(spoke.before) > AT && Length(spoke.after) > AT;
        for (int k = 0; k < count; ++k)
            if (k != spoke.index && k != edge)
                plain = plain && DistToSegment(at, v[k], v[(k + 1) % count]) > AT;
        return plain;
    }

    // The fan of the polygon's vertex: the floor polygons round it, each joined to the next by a doorway that ends at
    // the vertex (StepRound). Returns the polygon's run in it (_sectors).
    //
    // Whether a way may turn at the vertex (rule 8). A way that bends at a vertex passes it along a part of the fan.
    // Where that part spans less than a half turn the way can be pulled straight through the same polygons, with
    // the same entries into water; so a way of the lowest cost bends only along a part that spans more. Hence no
    // turn:
    //   - in a fan that ends at a wall on either hand and spans a half turn or less: a straight wall, a room's corner;
    //   - in a fan that goes once round the vertex with floor of one kind: the other way round is as cheap and shorter;
    //   - in such a ring of one run of water and one of dry floor that meet along one straight line: each run spans
    //     a half turn, and from one into the other either way round costs the same.
    // Everything else is a corner, also every fan that is not plain: the half turn is told by the sign of one cross
    // product of the fan's two outer edges, so a wall that bends by the least angle is a corner.
    std::uint32_t Fan(dtPolyRef ref, dtMeshTile const* tile, dtPoly const* poly, int index)
    {
        bool fresh = false;
        Key const key = {{KEY_FAN, ref, static_cast<std::uint64_t>(index), 0}};
        std::uint32_t const known = _table.At(key, NONE, fresh);
        if (!fresh)
            return known;
        Spoke first;
        first.ref = ref;
        first.tile = tile;
        first.poly = poly;
        first.index = index;
        Spoke next;
        bool unsure = false;
        bool round = false;
        // to the fan's first polygon: to the left until nothing leads on, or once round
        for (std::size_t steps = 0; !round; ++steps)
        {
            Round const step = steps < FAN_MOST ? StepRound(first, true, true, next) : Round::UNSURE;
            unsure = unsure || step == Round::UNSURE;
            if (step != Round::ON)
                break;
            first = next;
            round = first.ref == ref && first.index == index;
        }
        // then to the right, polygon by polygon
        _spokes.clear();
        _spokes.push_back(first);
        bool ring = false;
        for (;;)
        {
            Round const step = _spokes.size() < FAN_MOST ? StepRound(_spokes.back(), false, true, next) : Round::UNSURE;
            unsure = unsure || step == Round::UNSURE;
            ring = step == Round::ON && next.ref == first.ref && next.index == first.index;
            if (step != Round::ON || ring)
                break;
            _spokes.push_back(next);
        }
        unsure = unsure || round != ring;
        double turned = 0.0;
        for (Spoke& spoke : _spokes)
        {
            unsure = !Look(spoke) || unsure;
            turned += std::atan2(std::fabs(Cross(spoke.after, spoke.before)), Dot(spoke.after, spoke.before));
        }

        std::size_t const count = _spokes.size();
        bool corner = true;
        std::size_t shift = 0;  // a ring's runs are counted from a change of kind
        for (std::size_t i = 1; ring && i < count && !shift; ++i)
            if (_spokes[i].wet != _spokes[i - 1].wet)
                shift = i;
        if (!unsure && ring)
        {
            int shores = 0;
            Vec shore[2];
            for (std::size_t i = 0; i < count; ++i)
                if (_spokes[i].wet != _spokes[(i + 1) % count].wet)
                {
                    if (shores < 2)
                        shore[shores] = _spokes[i].before;
                    ++shores;
                }
            bool const once = std::fabs(turned - FULL_TURN) <= 1e-6;
            if (once && !shores)
                corner = false;
            else if (once && shores == 2)
                corner = Cross(shore[0], shore[1]) != 0.0 || Dot(shore[0], shore[1]) >= 0.0;
            // a ring where a way may turn: its polygons in their row, for Reach
            for (std::size_t i = 0; once && corner && i < count; ++i)
            {
                std::uint32_t const seat = static_cast<std::uint32_t>(_seats.size());
                _seats.push_back({_spokes[i].ref, seat - static_cast<std::uint32_t>(i),
                                  static_cast<std::uint16_t>(count), static_cast<std::uint16_t>(i), _spokes[i].wet});
                _table.At(Key{{KEY_RING, _spokes[i].ref, static_cast<std::uint64_t>(_spokes[i].index), 0}}, seat,
                          fresh);
            }
        }
        else if (!unsure)
        {
            // the first polygon's edge that starts at the vertex and the last one's that ends there are the walls
            if (turned < HALF_TURN - 0.5)
                corner = false;
            else if (turned <= HALF_TURN + 0.5)
                corner = Cross(_spokes.front().after, _spokes.back().before) > 0.0;
        }

        // the runs; in a fan that is not plain every polygon is a run of its own
        for (std::size_t j = 0; j < count;)
        {
            Spoke const& head = _spokes[(shift + j) % count];
            dtPolyRef stands = head.ref;
            std::size_t end = j + 1;
            for (; !unsure && end < count && _spokes[(shift + end) % count].wet == head.wet; ++end)
                stands = std::min(stands, _spokes[(shift + end) % count].ref);
            std::uint32_t const sector = static_cast<std::uint32_t>(_sectors.size());
            _sectors.push_back({stands, corner});
            for (; j < end; ++j)
            {
                Spoke const& spoke = _spokes[(shift + j) % count];
                std::uint32_t& kept =
                    _table.At(Key{{KEY_FAN, spoke.ref, static_cast<std::uint64_t>(spoke.index), 0}}, sector, fresh);
                if (kept == NONE)
                    kept = sector;
            }
        }
        std::uint32_t& own = _table.At(key, NONE, fresh);
        if (own == NONE)
        {
            own = static_cast<std::uint32_t>(_sectors.size());
            _sectors.push_back({ref, true});
        }
        return own;
    }

    // Whether a way may turn at this end of a doorway of the polygon. An end that is the vertex of the polygon behind
    // the doorway, inside this polygon's edge, is a corner always.
    bool Turns(View const& view, End const& end)
    {
        return end.poly != view.ref || _sectors[Fan(view.ref, view.tile, view.poly, end.index)].corner;
    }

    // The polygon that stands for a root at this vertex behind the doorway: every polygon of its run round the
    // vertex names the same one, so the vertex seen through another doorway is the same root.
    dtPolyRef Stands(Door const& door, End const& at)
    {
        dtMeshTile const* tile = nullptr;
        dtPoly const* poly = nullptr;
        _mesh.getTileAndPolyByRefUnsafe(door.to, &tile, &poly);
        int index = at.poly == door.to ? at.index : -1;
        for (int i = 0; index < 0 && !door.border && i < poly->vertCount; ++i)
            if (&tile->verts[poly->verts[i] * 3] == at.vert)
                index = i;
        return index < 0 ? door.to : _sectors[Fan(door.to, tile, poly, index)].first;
    }

    // How far a root that turns at this vertex of the polygon, behind the doorway, goes on round the vertex: `last`
    // is the last polygon in which the way may leave it. False when the turn is not worth its first step: no root.
    //
    // Only a ring is asked (Seat). The way comes to the vertex in the polygon, goes round it to the hand it turns
    // to, polygon by polygon, and leaves in one of them. The line it leaves on lies less than a half turn from the
    // line it came on, on the other hand: there the way can be cut short beside the vertex, through the polygons
    // that lie round that hand. The cut is shorter, and it is a way: so the turn is of the lowest cost only where
    // the row round the other hand makes more entries into water than the row the way takes (fewer entries never
    // cost more, under any water rule). Step by step the entries of the row it takes only grow and those round the
    // other hand only fall: behind the first polygon that is not worth it, none is. A way that goes straight on
    // through the vertex needs no root: it is the side of the wedge that has come to the vertex.
    //
    // The polygon is the one the node stands in. That need not be the one in which the way's line meets the vertex:
    // a wedge whose side runs through the vertex, and a ray, step round the vertex first (Leave), and every polygon
    // they come to asks here. The count from such a polygon refuses no turn that the count from the line's polygon
    // would keep:
    //   - stepped to the hand the way then turns to: the row round the other hand leads back through the line's
    //     polygon, so it makes at least the entries of the cut from there, and the way has made at least those
    //     counted here;
    //   - stepped to the other hand and turned back: as far as the line's polygon the same holds. Past it the way
    //     has also made the entries of its steps out, and the cut from the line's polygon makes those same entries
    //     before it comes by this polygon: both counts miss the same number.
    // An end on the vertex needs no root either: the ray's walk round the vertex comes to every polygon of the ring
    // with the fewer entries of the two hands.
    bool Reach(View const& view, End const& end, Door const& door, bool left, dtPolyRef& last)
    {
        last = 0;
        std::uint32_t const* known = _table.Find(Key{{KEY_RING, view.ref, static_cast<std::uint64_t>(end.index), 0}});
        if (!known)
            return true;
        Seat const from = _seats[*known];
        std::uint32_t const count = from.count;
        // the ring from the polygon on: hand[k] after k steps to the hand the way turns to, other[k] to the other
        Seat hand[FAN_MOST + 1];
        Seat other[FAN_MOST + 1];
        for (std::uint32_t k = 0; k <= count; ++k)
        {
            std::uint32_t const right = (from.at + k) % count;
            std::uint32_t const leftward = (from.at + count - k % count) % count;
            hand[k] = _seats[from.first + (left ? leftward : right)];
            other[k] = _seats[from.first + (left ? right : leftward)];
        }
        if (hand[1].ref != door.to)
            return true;  // not the ring's own doorway: no bound
        for (std::uint32_t i = 0; i < count; ++i)
            for (std::uint32_t j = i + 1; j < count; ++j)
                if (hand[i].ref == hand[j].ref)
                    return true;  // a polygon stands in it twice: no bound
        // back[k]: the entries of the row round the other hand, from the polygon to the one k steps away
        std::uint32_t back[FAN_MOST + 1];
        back[0] = 0;
        for (std::uint32_t k = 1; k <= count; ++k)
            back[k] = back[k - 1] + (!other[k - 1].wet && other[k].wet ? 1u : 0u);
        std::uint32_t made = 0;
        for (std::uint32_t k = 1; k < count; ++k)
        {
            made += !hand[k - 1].wet && hand[k].wet ? 1u : 0u;
            if (back[count - k] <= made)
                break;
            last = hand[k].ref;
        }
        return last != 0;
    }

    // What the entry costs that every way on from a place in a polygon of this kind makes, for a way of this layer:
    // with every end in water, one from a dry polygon; else nothing. Never more than the rest of the way costs.
    double Toll(bool wet, std::uint32_t layer) const
    {
        return _estimate && _goalWet && !wet ? _price[std::min(layer, _most)] : 0.0;
    }

    // The least of to(end) over the ends the estimate aims at (_goals); 0 with none.
    template <class To>
    double Least(To const& to) const
    {
        double least = 0.0;
        bool first = true;
        for (Target const& goal : _goals)
        {
            double const one = to(goal.at);
            least = first ? one : std::min(least, one);
            first = false;
        }
        return least;
    }

    // The estimate from a place in a polygon of this kind, for a way of this layer: to the nearest end.
    double Ahead(Vec at, bool wet, std::uint32_t layer) const
    {
        return _estimate ? Least([at](Vec goal) { return Dist(at, goal); }) + Toll(wet, layer) : 0.0;
    }

    // What a root at this place costs at least, when the way to it has cost so much: no less than the list's order
    // has come to. On a mesh that lies flat on the map a way's cost and its estimate never fall behind that order,
    // and this changes nothing. Where polygons lie over each other on the map (a riser that leans back, a fold) a
    // straight piece may come out nearer to its root than it went in, by the width of such a polygon. The root then
    // costs what the order says, a little more than its way: so no root is ever reached cheaper after it was
    // opened, and none is opened twice. `wet` and `layer` are those of the node the root is pushed with (Ahead).
    double Floored(double cost, Vec at, bool wet, std::uint32_t layer) const
    {
        return std::max(cost, _floor - Ahead(at, wet, layer));
    }

    // Whether the straight piece from the root, up to the node `from`, has been in the polygon (a piece crosses a
    // polygon once). The table answers at once for a polygon the root has never stepped into.
    bool Crossed(std::uint32_t from, std::uint32_t root, dtPolyRef poly)
    {
        bool fresh = false;
        _table.At(Key{{KEY_CROSSED | root, poly, 0, 0}}, 0, fresh);
        if (fresh)
            return false;
        for (std::uint32_t at = from; at != NONE && _nodes[at].root == root; at = _nodes[at].parent)
            if (_nodes[at].poly == poly)
                return true;
        return false;
    }

    // The list's order never goes back: a node stands in it no lower than the node it was made from (_floor), and a
    // root costs no less than that order allows (Floored).
    std::uint32_t Push(Node const& node, double key)
    {
        std::uint32_t const index = static_cast<std::uint32_t>(_nodes.size());
        _nodes.push_back(node);
        _open.push_back({std::max(key, _floor), index});
        std::push_heap(_open.begin(), _open.end(), Later);
        return index;
    }

    // A root at this place, in this polygon or in the run it stands for, reached with this cost by a way of this
    // layer; NONE when it is known cheaper, or as cheap from the same direction, or when a way of another layer has
    // come here so much cheaper that it stays cheaper whatever follows.
    std::uint32_t MakeRoot(dtPolyRef poly, Vec at, double cost, Side side, Vec dir, std::uint32_t had)
    {
        for (std::uint32_t other = 0; other <= _most; ++other)
        {
            if (other == had)
                continue;
            std::uint32_t const* known = _table.Find(Key{{KEY_STATE | other, poly, Bits(at.x), Bits(at.z)}});
            if (known &&
                _states[*known].best + _worse[static_cast<std::size_t>(other) * (_most + 1) + had] < cost - SAME_COST)
                return NONE;
        }
        bool fresh = false;
        std::uint32_t const state = _table.At(Key{{KEY_STATE | had, poly, Bits(at.x), Bits(at.z)}},
                                              static_cast<std::uint32_t>(_states.size()), fresh);
        if (fresh)
            _states.push_back({cost, NONE});
        else if (cost > _states[state].best + SAME_COST)
            return NONE;
        else if (cost < _states[state].best - SAME_COST)
            _states[state] = {cost, NONE};
        else
            for (std::uint32_t i = _states[state].first; i != NONE; i = _roots[i].next)
            {
                Root const& known = _roots[i];
                if (known.side == Side::ALL ||
                    (known.side == side && std::fabs(Cross(known.dir, dir)) <= RAY && Dot(known.dir, dir) > 0.0))
                    return NONE;
            }
        Root root;
        root.at = at;
        root.cost = cost;
        root.dir = dir;
        root.state = state;
        root.next = _states[state].first;
        root.had = had;
        root.side = side;
        _roots.push_back(root);
        _states[state].first = static_cast<std::uint32_t>(_roots.size() - 1);
        return _states[state].first;
    }

    // The way turns at a doorway's own end, behind the doorway: it sees the half plane on that end's side.
    // `through` is the window that came to the doorway, NONE when it was not opened: `step` is then put down as a
    // link of this way's chain.
    void Turn(std::uint32_t& through, Node const& step, View const& view, Door const& door, End const& end, bool left,
              Root const& from, double cost, std::uint32_t had)
    {
        Vec const d = end.at - from.at;
        double const length = Length(d);
        if (length <= AT)
            return;
        Vec const dir = {d.x / length, d.z / length};
        // Behind a border doorway the root is the vertex of the tile the way has stepped into. Two tiles may hold one
        // corner at two places, a rounding step apart: a root at this tile's vertex would lie beside the polygons
        // round its twin, and the row round the corner (rule 4) would break off. The way steps from one to the other.
        End const& twin = left ? door.twinA : door.twinB;
        End const& at = twin.vert ? twin : end;
        double const reach = length + Dist(end.at, at.at);
        // the step from the vertex to its twin runs along the border, a turn of its own: from the twin the way may
        // go on to either hand
        bool const stepped = Dist(end.at, at.at) > AT;
        // round a ring only as far as the turn saves entries
        dtPolyRef last = 0;
        if (!stepped && !from.mirror && end.poly == view.ref && !Reach(view, end, door, left, last))
            return;
        double const price = Floored(cost + reach, at.at, door.wet, had);
        std::uint32_t const made = MakeRoot(Stands(door, at), at.at, price,
                                            stepped ? Side::ALL
                                            : left  ? Side::LEFT
                                                    : Side::RIGHT,
                                            stepped ? Vec() : dir, had);
        if (made == NONE)
            return;
        _roots[made].vert = at.vert;
        _roots[made].vertexPoly = at.poly;
        _roots[made].vertexIndex = at.index;
        _roots[made].last = last;
        if (through == NONE)
        {
            through = static_cast<std::uint32_t>(_nodes.size());
            _nodes.push_back(step);
        }
        Node node;
        node.wedge.full = stepped;
        node.wedge.left = left ? Back(dir) : dir;
        node.wedge.right = left ? dir : Back(dir);
        node.a = node.b = at.at;
        node.poly = door.to;
        node.parent = through;
        node.root = made;
        node.step = Step::TURN;
        node.atRoot = true;
        bool fresh = false;
        _table.At(Key{{KEY_AT_ROOT | made, door.to, 0, 0}}, 0, fresh);
        Push(node, price + Ahead(at.at, door.wet, had));
    }

    // The row round a corner (rule 4) steps over a tile border in place, and the two tiles may hold the corner at two
    // places (rule 3). A root at this tile's vertex then lies beside every doorway of the other tile that ends at
    // the twin, and the row would break off there. So the way steps from the vertex to its twin: a root of its own
    // behind the doorway. The step runs along the border, a turn of its own: the twin sees all round.
    void Across(Root const& from, Door const& door, End const& twin, Node const& step, double cost)
    {
        std::uint32_t const layer = Layer(from.had, step.pens);
        double const price = Floored(cost + Dist(from.at, twin.at), twin.at, door.wet, layer);
        std::uint32_t const made = MakeRoot(Stands(door, twin), twin.at, price, Side::ALL, Vec(), layer);
        if (made == NONE)
            return;
        _roots[made].vert = twin.vert;
        _roots[made].vertexPoly = twin.poly;
        _roots[made].vertexIndex = twin.index;
        // the step through the doorway is a link of the way's chain only: it is never opened
        std::uint32_t const through = static_cast<std::uint32_t>(_nodes.size());
        _nodes.push_back(step);
        Node node;
        node.wedge.full = true;
        node.a = node.b = twin.at;
        node.poly = door.to;
        node.parent = through;
        node.root = made;
        node.step = Step::TURN;
        node.atRoot = true;
        bool fresh = false;
        _table.At(Key{{KEY_AT_ROOT | made, door.to, 0, 0}}, 0, fresh);
        Push(node, price + Ahead(twin.at, door.wet, layer));
    }

    // Rule 5: to the connection's end, onto it, along it and off: a root at its far end, which sees all round.
    void Walk(std::uint32_t index, Root const& from, View const& view, Hop const& hop, double cost, std::uint32_t had)
    {
        if (from.vert == hop.on.vert)
            return;  // the way has just come off this connection here
        bool const entry = !view.wet && hop.conWet;
        bool const entryOff = !hop.conWet && hop.landWet;
        std::uint32_t const more = (entry ? 1u : 0u) + (entryOff ? 1u : 0u);
        cost += Dist(from.at, hop.on.at) + Dist(hop.on.at, hop.off.at) + Paid(had, more);
        View land;
        Fill(land, hop.land);
        Vec const at = Into(land, hop.off.at);
        cost = Floored(cost, at, hop.landWet, Layer(had, more));
        std::uint32_t const made = MakeRoot(hop.land, at, cost, Side::ALL, Vec(), Layer(had, more));
        if (made == NONE)
            return;
        Root on;
        on.at = hop.on.at;
        on.vert = hop.on.vert;
        on.vertexPoly = hop.con;
        on.vertexIndex = hop.on.index;
        _roots.push_back(on);
        _roots[made].on = static_cast<std::uint32_t>(_roots.size() - 1);
        _roots[made].vert = hop.off.vert;
        _roots[made].vertexPoly = hop.con;
        _roots[made].vertexIndex = hop.off.index;
        Node next;
        next.wedge.full = true;
        next.a = next.b = at;
        next.poly = hop.land;
        next.parent = index;
        next.root = made;
        next.step = Step::HOP;
        next.atRoot = true;
        next.entry = entry;
        next.entryOff = entryOff;
        bool fresh = false;
        _table.At(Key{{KEY_AT_ROOT | made, hop.land, 0, 0}}, 0, fresh);
        Push(next, cost + Ahead(at, hop.landWet, Layer(had, more)));
    }

    // Opens a node: the ends and the connections its root sees in the polygon, and the doorways that lead on.
    void Expand(std::uint32_t index)
    {
        Node const node = _nodes[index];
        Root const root = _roots[node.root];
        View view;
        Fill(view, node.poly);
        // the edge a window has come in by
        int entered = -1;
        for (int i = 0; i < view.count && !node.atRoot && entered < 0; ++i)
        {
            Vec const va = view.v[i];
            Vec const vb = view.v[(i + 1) % view.count];
            if (Dist(va, vb) > AT && DistToSegment(node.a, va, vb) <= ON_EDGE &&
                DistToSegment(node.b, va, vb) <= ON_EDGE)
                entered = i;
        }
        if (entered >= 0 && node.parent != NONE)
        {
            // a window is opened only where it brings something new to its doorway
            dtPolyRef const from = _nodes[node.parent].poly;
            if (Reached(from, node, view.v[entered], view.v[(entered + 1) % view.count]))
                return;
            bool fresh = false;
            std::uint32_t& row =
                _table.At(Key{{KEY_DOOR, std::min(from, node.poly), std::max(from, node.poly), 0}}, NONE, fresh);
            _seen.push_back({index, row});
            row = static_cast<std::uint32_t>(_seen.size() - 1);
        }
        ReadDoors(view);
        ++_touched;
        double const base = root.cost + Paid(root.had, node.pens);
        std::uint32_t const had = Layer(root.had, node.pens);

        for (Target const& end : _ends)
            if (end.ref == node.poly && Holds(node.wedge, root.at, end.at))
            {
                Node last;
                last.poly = node.poly;
                last.parent = index;
                last.root = node.root;
                last.pens = end.index;
                last.step = Step::END;
                Push(last, base + Dist(root.at, end.at) + (had && !end.wet ? _dryEnd : 0.0));
            }
        for (std::size_t h = 0; h < _hops.size(); ++h)
            if (Holds(node.wedge, root.at, _hops[h].on.at))
                Walk(index, root, view, _hops[h], base, had);

        for (std::size_t d = 0; d < _doors.size(); ++d)
        {
            Door const& door = _doors[d];
            bool const entry = !view.wet && door.wet;
            std::uint32_t const pens = node.pens + (entry ? 1u : 0u);
            double const cost = root.cost + Paid(root.had, pens);
            bool fresh = false;
            Node next;
            next.poly = door.to;
            next.parent = index;
            next.root = node.root;
            next.pens = pens;
            next.step = Step::DOOR;
            next.entry = entry;
            // a root that has turned goes on round its vertex to the hand it turned to: to the left through the
            // doorway that starts at it, to the right through the one that ends there; round a ring no further than
            // its last polygon (Reach)
            bool onward = true;
            if (node.atRoot && root.side != Side::ALL)
            {
                bool const atA = Dist(root.at, view.v[door.edge]) <= AT || Dist(root.at, door.a.at) <= AT;
                bool const atB =
                    Dist(root.at, view.v[(door.edge + 1) % view.count]) <= AT || Dist(root.at, door.b.at) <= AT;
                onward = atA == atB || (atA == (root.side == Side::LEFT) && root.last != node.poly);
            }
            if (onward && door.border && node.atRoot)
            {
                // the root at this polygon's corner, which the tile behind the doorway holds at another place
                End const* twin = nullptr;
                if (Dist(root.at, view.v[door.edge]) <= AT)
                    twin = &door.twinA;
                else if (Dist(root.at, view.v[(door.edge + 1) % view.count]) <= AT)
                    twin = &door.twinB;
                if (twin && twin->vert && Dist(root.at, twin->at) > AT)
                {
                    Node step = next;
                    step.wedge = node.wedge;
                    step.a = step.b = root.at;
                    step.atRoot = true;
                    Across(root, door, *twin, step, cost);
                }
            }
            if (!root.mirror && DistToSegment(root.at, door.a.at, door.b.at) <= AT)
            {
                // the root lies in the doorway: a step of the row at that point, and the wedge stays (rule 4)
                if (!onward)
                    continue;
                std::uint32_t& best =
                    _table.At(Key{{(node.atRoot ? KEY_AT_ROOT : KEY_NARROW) | node.root, door.to, 0, 0}}, pens, fresh);
                if (!fresh && best <= pens)
                    continue;
                best = pens;
                next.wedge = node.wedge;
                next.a = next.b = root.at;
                next.atRoot = true;
                Push(next, cost + Ahead(root.at, door.wet, Layer(root.had, pens)));
                continue;
            }
            Vec const va = view.v[door.edge];
            Vec const vb = view.v[(door.edge + 1) % view.count];
            if (Cross(vb - va, root.at - va) > AT * Dist(va, vb))
                Fold(node, next, view, door, cost);  // the root lies outside this edge: no straight line leaves here
            else
                Leave(next, view, door, root, node.wedge, cost);
        }
    }

    // Cuts the doorway to the wedge and steps through what is left of it; the way may turn at the doorway's own ends.
    void Leave(Node next, View const& view, Door const& door, Root const& root, Wedge const& wedge, double cost)
    {
        if (Crossed(next.parent, next.root, next.poly))
            return;
        Cut cut;
        if (!Clip(door.a.at, door.b.at, root.at, wedge, cut))
            return;
        if (cut.wedge.ray)
        {
            // a ray comes into a polygon at one place once: the walk round a vertex ends
            bool fresh = false;
            std::uint32_t& best =
                _table.At(Key{{KEY_RAY | next.root, door.to, Bits(cut.a.x), Bits(cut.a.z)}}, next.pens, fresh);
            if (!fresh && best <= next.pens)
                return;
            best = next.pens;
        }
        next.wedge = cut.wedge;
        next.a = cut.a;
        next.b = cut.b;
        double const ahead = _estimate ? Least([&](Vec goal) { return Through(root.at, cut.a, cut.b, goal); }) +
                                             Toll(door.wet, Layer(root.had, next.pens))
                                       : DistToSegment(root.at, cut.a, cut.b);
        // A window that brings nothing new to its doorway is not opened. A way may still turn at its ends: whether
        // such a turn is worth a root is the root's own question (MakeRoot).
        std::uint32_t made = NONE;
        if (!Reached(view.ref, next, door.a.at, door.b.at))
            made = Push(next, cost + ahead);
        if (cut.ownA && Turns(view, door.a))
            Turn(made, next, view, door, door.a, true, root, cost, Layer(root.had, next.pens));
        if (cut.ownB && Turns(view, door.b))
            Turn(made, next, view, door, door.b, false, root, cost, Layer(root.had, next.pens));
    }

    Spent SpentOf(Node const& node) const
    {
        Root const& root = _roots[node.root];
        std::uint32_t const pens = node.pens - (node.entry ? 1u : 0u);
        return {root.cost + Paid(root.had, pens), root.cost + Paid(root.had, node.pens), Layer(root.had, pens),
                Layer(root.had, node.pens)};
    }

    // Whether the window brings nothing new to its doorway: every point of it has been reached, on the same side of
    // the doorway and in the same layer, at no higher cost by windows that were opened before it. `from` is the
    // polygon it leaves, la and lb the doorway's edge.
    //
    // Such a window lies on no way that is cheaper than every other. Let a way pass it in the point p, and let an
    // opened window reach p as cheaply, in the polygon the way is in there. The other window's way to p and this
    // way from p on are a way too, and no dearer. It bends in p unless both roots and p lie on one line. Where it
    // bends, p is a point inside the doorway and the bend can be cut short, so a cheaper way exists; or p is the
    // doorway's own end, where the other window has turned (Leave). Where it does not bend, it is the other
    // window's own straight piece. The windows through a doorway in the other direction are held against it too:
    // a point of the doorway lies in both polygons.
    //
    // The same holds for a whole stretch that several windows cover between them. Only stretches that reach one of
    // the window's ends are taken off it, so what is left is one stretch.
    bool Reached(dtPolyRef from, Node const& node, Vec la, Vec lb) const
    {
        std::uint32_t const* row =
            _table.Find(Key{{KEY_DOOR, std::min(from, node.poly), std::max(from, node.poly), 0}});
        double const length = Dist(la, lb);
        if (!row || *row == NONE || length <= AT)
            return false;
        Vec const along = {(lb.x - la.x) / length, (lb.z - la.z) / length};
        Vec const at = _roots[node.root].at;
        Spent const toll = SpentOf(node);
        double lo = Dot(node.a - la, along);
        double hi = Dot(node.b - la, along);
        if (lo > hi)
            std::swap(lo, hi);
        bool const point = hi - lo <= AT;
        for (int pass = 0; pass < REACHED_PASSES; ++pass)
        {
            bool cut = false;
            for (std::uint32_t i = *row; i != NONE; i = _seen[i].next)
            {
                Node const& other = _nodes[_seen[i].node];
                if (std::fabs(Cross(along, other.a - la)) > ON_EDGE || std::fabs(Cross(along, other.b - la)) > ON_EDGE)
                    continue;  // another doorway between the same two polygons
                double low = Dot(other.a - la, along);
                double high = Dot(other.b - la, along);
                if (low > high)
                    std::swap(low, high);
                bool const atLow = low <= lo + AT && high >= lo - AT;
                bool const atHigh = high >= hi - AT && low <= hi + AT;
                if (!atLow && !atHigh)
                    continue;
                // by how much the other's way is cheaper at its root, where both stand in one polygon
                Spent const paid = SpentOf(other);
                double margin = -1.0;
                bool held = false;
                auto const hold = [&margin, &held](double mine, std::uint32_t had, double its, std::uint32_t hadIts)
                {
                    if (had == hadIts && (!held || mine - its > margin))
                    {
                        margin = mine - its;
                        held = true;
                    }
                };
                if (_nodes[other.parent].poly == from && other.poly == node.poly)
                {
                    hold(toll.before, toll.hadBefore, paid.before, paid.hadBefore);
                    hold(toll.after, toll.hadAfter, paid.after, paid.hadAfter);
                }
                else
                {
                    hold(toll.before, toll.hadBefore, paid.after, paid.hadAfter);
                    hold(toll.after, toll.hadAfter, paid.before, paid.hadBefore);
                }
                if (!held)
                    continue;
                Vec const its = _roots[other.root].at;
                double const apart = Dist(its, at);
                if (margin + SAME_COST < -apart)
                    continue;
                double const start = std::max(lo, low);
                double const end = std::max(start, std::min(hi, high));
                if (apart > margin + SAME_COST && MostFarther(its, at, Along(la, lb, start / length),
                                                              Along(la, lb, end / length)) > margin + SAME_COST)
                    continue;
                if (point)
                    return true;
                if (atLow)
                    lo = std::max(lo, high);
                else
                    hi = std::min(hi, low);
                if (hi - lo <= AT)
                    return true;
                cut = true;
            }
            if (!cut || point)
                break;
        }
        return false;
    }

    // A fold: the node has come into the polygon through this edge, and the edge has another doorway, to a floor that
    // lies over or under the one it came from. The way may touch the edge in any point both doorways hold and go
    // back into that floor. From the mirror image of the root across the edge that is a straight line through the
    // doorway, so the node leaves with the mirrored root and wedge, and everything behind is as behind any doorway.
    // Two doorways that share one point only are no fold: the row round that vertex is walked in place.
    void Fold(Node const& node, Node next, View const& view, Door const& door, double cost)
    {
        // The caller has found the root outside the edge. A root on the edge's line (every border vertex, by Spot)
        // never comes here: its ways along the edge are walked in place and as rays.
        if (node.atRoot || node.wedge.ray || node.wedge.full || node.parent == NONE)
            return;
        dtPolyRef const before = _nodes[node.parent].poly;
        bool through = false;
        for (Door const& other : _doors)
            through = through || (other.edge == door.edge && other.to == before);
        if (!through)
            return;
        // The way does not come back into a polygon it has been in since its last turn. Up to here it is one straight
        // line, seen from the root's images, and the polygon is convex: from where the line was in it to where it
        // would come back, the straight piece inside the polygon is no longer and makes no entry. Without this the
        // row would go round at one touch of an edge, and to and fro for ever between two borders that both fold.
        for (std::uint32_t at = node.parent; at != NONE; at = _nodes[at].parent)
        {
            if (_nodes[at].poly == door.to)
                return;
            if (_nodes[at].step != Step::DOOR && _nodes[at].step != Step::FOLD)
                break;
        }
        Vec const va = view.v[door.edge];
        Vec const vb = view.v[(door.edge + 1) % view.count];
        bool fresh = false;
        std::uint32_t const image =
            _table.At(Key{{KEY_MIRROR | node.root, view.ref, static_cast<std::uint64_t>(door.edge), 0}},
                      static_cast<std::uint32_t>(_roots.size()), fresh);
        if (fresh)
        {
            Root mirror = _roots[node.root];
            mirror.at = Mirror(mirror.at, va, vb);
            mirror.dir = Mirror(mirror.dir, Vec(), vb - va);
            mirror.side = mirror.side == Side::LEFT ? Side::RIGHT : mirror.side == Side::RIGHT ? Side::LEFT : Side::ALL;
            mirror.vert = nullptr;
            mirror.vertexPoly = view.ref;
            mirror.vertexIndex = door.edge;
            mirror.last = 0;
            mirror.mirror = true;
            _roots.push_back(mirror);
        }
        Root const root = _roots[image];
        Wedge wedge;
        wedge.left = Mirror(node.wedge.right, Vec(), vb - va);
        wedge.right = Mirror(node.wedge.left, Vec(), vb - va);
        Cut cut;
        if (!Clip(door.a.at, door.b.at, root.at, wedge, cut) || cut.wedge.ray)
            return;
        next.root = image;
        next.step = Step::FOLD;
        Leave(next, view, door, root, wedge, cost);
    }

    // Writes the way out: from the end's node back to the start, then forward as points, row and entries.
    void Trace(std::uint32_t last, Place const& start, Place const* ends, Answer& answer) const
    {
        Place const& goal = ends[_nodes[last].pens];
        std::vector<std::uint32_t> chain;
        for (std::uint32_t i = _nodes[last].parent; i != NONE; i = _nodes[i].parent)
            chain.push_back(i);
        std::reverse(chain.begin(), chain.end());

        std::vector<Raw> raw;
        std::vector<Soak> soaks;
        std::vector<dtPolyRef>& row = answer.polys;
        row.push_back(start.ref);
        raw.push_back({MapOf(start.pos), start.pos, PointKind::START, 0, -1, 0});
        for (std::uint32_t index : chain)
        {
            Node const& node = _nodes[index];
            std::uint32_t const here = static_cast<std::uint32_t>(row.size());  // the index the next polygon gets
            if (node.step == Step::DOOR || node.step == Step::FOLD)
            {
                if (node.step == Step::FOLD)
                {
                    Root const& image = _roots[node.root];
                    raw.push_back({Vec(), nullptr, PointKind::FOLD, image.vertexPoly, image.vertexIndex, here, index});
                }
                row.push_back(node.poly);
                if (node.entry)
                    soaks.push_back({here, index, node.atRoot, node.a});
            }
            else if (node.step == Step::TURN)
            {
                Root const& root = _roots[node.root];
                // the vertex where its tile holds it: the lengths are those between the answer's points
                raw.push_back(
                    {MapOf(root.vert), root.vert, PointKind::CORNER, root.vertexPoly, root.vertexIndex, here - 1});
            }
            else if (node.step == Step::HOP)
            {
                Root const& off = _roots[node.root];
                Root const& on = _roots[off.on];
                raw.push_back(
                    {MapOf(on.vert), on.vert, PointKind::CONNECTION_START, on.vertexPoly, on.vertexIndex, here - 1});
                row.push_back(on.vertexPoly);
                if (node.entry)
                    soaks.push_back({here, index, true, MapOf(on.vert)});
                row.push_back(node.poly);
                if (node.entryOff)
                    soaks.push_back({here + 1, index, true, MapOf(off.vert)});
                raw.push_back(
                    {MapOf(off.vert), off.vert, PointKind::CONNECTION_END, off.vertexPoly, off.vertexIndex, here + 1});
            }
        }
        raw.push_back({MapOf(goal.pos), goal.pos, PointKind::END, 0, -1, static_cast<std::uint32_t>(row.size() - 1)});

        // a fold's point: where the straight line from the mirrored root to the next point meets the edge
        for (std::size_t i = raw.size() - 1; i-- > 1;)
        {
            if (raw[i].fold == NONE)
                continue;
            Node const& node = _nodes[raw[i].fold];
            Root const& image = _roots[node.root];
            raw[i].at = Meet(image.at, raw[i + 1].at, node.a, node.b);
            dtMeshTile const* tile = nullptr;
            dtPoly const* poly = nullptr;
            _mesh.getTileAndPolyByRefUnsafe(image.vertexPoly, &tile, &poly);
            float const* va = &tile->verts[poly->verts[image.vertexIndex] * 3];
            float const* vb = &tile->verts[poly->verts[(image.vertexIndex + 1) % poly->vertCount] * 3];
            Vec const e = MapOf(vb) - MapOf(va);
            double const sq = Dot(e, e);
            double const part = sq > 0.0 ? std::clamp(Dot(raw[i].at - MapOf(va), e) / sq, 0.0, 1.0) : 0.0;
            raw[i].own[0] = static_cast<float>(raw[i].at.x);
            raw[i].own[1] = static_cast<float>(va[1] + (vb[1] - va[1]) * part);
            raw[i].own[2] = static_cast<float>(raw[i].at.z);
        }

        // rule 8: no point where the way goes straight on
        for (std::size_t i = 1; i + 1 < raw.size();)
        {
            // nor a fold's point at the place of the point before or after it: the way turns at that vertex
            bool const straight =
                raw[i].kind == PointKind::CORNER && DistToSegment(raw[i].at, raw[i - 1].at, raw[i + 1].at) <= 1e-3;
            bool const twice = raw[i].kind == PointKind::FOLD &&
                               (Dist(raw[i].at, raw[i - 1].at) <= 1e-3 || Dist(raw[i].at, raw[i + 1].at) <= 1e-3);
            if (straight || twice)
            {
                raw.erase(raw.begin() + static_cast<std::ptrdiff_t>(i));
                i = 1;
            }
            else
                ++i;
        }

        for (Raw const& point : raw)
        {
            PathPoint made;
            std::copy(PosOf(point), PosOf(point) + 3, made.pos);
            made.kind = point.kind;
            made.vertexPoly = point.vertexPoly;
            made.vertexIndex = point.vertexIndex;
            made.firstPoly = point.firstPoly;
            answer.points.push_back(made);
        }
        for (std::size_t i = 0; i + 1 < raw.size(); ++i)
            answer.mapLength += Dist(raw[i].at, raw[i + 1].at);
        for (Soak const& soak : soaks)
        {
            WaterEntry entry;
            while (entry.segment + 2 < raw.size() && raw[entry.segment + 1].firstPoly < soak.into)
                ++entry.segment;
            Raw const& from = raw[entry.segment];
            Raw const& to = raw[entry.segment + 1];
            // where the piece meets the doorway, and on the piece: one that ends at a place in the slack outside its
            // polygon may end short of the doorway's line
            Vec const met = soak.atPoint ? soak.at : Meet(from.at, to.at, _nodes[soak.node].a, _nodes[soak.node].b);
            Vec const piece = to.at - from.at;
            double const sq = Dot(piece, piece);
            double const part = sq > 0.0 ? std::clamp(Dot(met - from.at, piece) / sq, 0.0, 1.0) : 0.0;
            Vec const at = Along(from.at, to.at, part);
            entry.pos[0] = static_cast<float>(at.x);
            entry.pos[1] = static_cast<float>(PosOf(from)[1] + (PosOf(to)[1] - PosOf(from)[1]) * part);
            entry.pos[2] = static_cast<float>(at.z);
            entry.from = row[soak.into - 1];
            entry.into = row[soak.into];
            answer.waterEntries.push_back(entry);
        }
        dtMeshTile const* endTile = nullptr;
        dtPoly const* endPoly = nullptr;
        _mesh.getTileAndPolyByRefUnsafe(goal.ref, &endTile, &endPoly);
        answer.cost = answer.mapLength + WaterCost(_settings, soaks.size(), Wet(endPoly));
        answer.end = static_cast<int>(_nodes[last].pens);
        answer.status = Status::FOUND;
    }

    dtNavMesh const& _mesh;
    Settings const& _settings;
    Rims const* _known = nullptr;  // the caller's
    bool _estimate = false;
    std::vector<Target> _goals;  // the ends the estimate aims at: not apart from the start, not yet taken (Run)
    bool _goalWet = false;       // every one of them lies in water
    double _penalty = 0.0;
    std::vector<double> _price;  // per layer: what the next entry costs (Prices)
    std::vector<double> _sum;    // per layer: what the entries before it have cost
    std::vector<double> _worse;  // per pair of layers (Prices)
    std::uint32_t _most = 0;     // the last layer
    double _dryEnd = 0.0;        // what a way that has made an entry pays at a dry end (GOAL_FREE)
    double _floor = 0.0;         // where the open list's order stands: the key of the node that is being opened
    std::uint64_t _touched = 0;
    std::vector<Target> _ends;
    std::vector<Root> _roots;
    std::vector<State> _states;
    std::vector<Node> _nodes;
    std::vector<Open> _open;
    std::vector<Seen> _seen;
    std::vector<Door> _doors;
    std::vector<Hop> _hops;
    std::vector<Spoke> _spokes;
    std::vector<Sector> _sectors;
    std::vector<Seat> _seats;
    std::vector<std::unique_ptr<Rim>> _rims;  // the tiles that _known does not hold, read by this search
    dtMeshTile const* _rimTile = nullptr;     // the tile asked for last, and its sides
    std::uint8_t const* _rimSides = nullptr;
    Table _table;
};
}  // namespace

double WaterCost(Settings const& settings, std::size_t entries, bool endInWater)
{
    double const penalty = std::max(0.0, settings.waterEntryPenalty);
    switch (settings.waterRule)
    {
        case WaterRule::AT_MOST:
            return penalty * static_cast<double>(std::min<std::size_t>(entries, settings.waterEntriesCounted));
        case WaterRule::HALVING:
            // 1 + 1/2 + 1/4 ... over the entries that cost something
            return penalty *
                   (2.0 - std::ldexp(2.0, -static_cast<int>(std::min<std::size_t>(entries, HALVING_ENTRIES))));
        case WaterRule::GOAL_FREE:
            return penalty * static_cast<double>(endInWater && entries ? entries - 1 : entries);
        default:
            return settings.waterEntryPenalty * static_cast<double>(entries);
    }
}

namespace
{
constexpr std::size_t NO_SLOT = ~static_cast<std::size_t>(0);
constexpr std::uint32_t NO_PIECE = NONE;

// Per tile slot of the mesh: the salt of the tile it holds, and where the slot's items (so many per tile) start in one
// table; first holds one more, the table's size.
template <typename Count>
void SlotTable(dtNavMesh const& mesh, Count count, std::vector<unsigned int>& salt, std::vector<std::uint32_t>& first)
{
    std::size_t const slots = static_cast<std::size_t>(std::max(0, mesh.getMaxTiles()));
    salt.assign(slots, 0);
    first.assign(slots + 1, 0);
    for (std::size_t t = 0; t < slots; ++t)
    {
        dtMeshTile const* tile = mesh.getTile(static_cast<int>(t));
        bool const loaded = tile && tile->header;
        salt[t] = loaded ? tile->salt : 0;
        first[t + 1] = first[t] + (loaded ? static_cast<std::uint32_t>(count(tile)) : 0);
    }
}
}  // namespace

std::size_t Pieces::Slot(dtPolyRef ref) const
{
    if (!_mesh || !ref)
        return NO_SLOT;
    unsigned int salt = 0;
    unsigned int slot = 0;
    unsigned int index = 0;
    _mesh->decodePolyId(ref, salt, slot, index);
    if (slot >= _salt.size() || _salt[slot] != salt || index >= _first[slot + 1] - _first[slot])
        return NO_SLOT;
    return _first[slot] + index;
}

bool Pieces::Apart(dtPolyRef from, dtPolyRef to) const
{
    std::size_t const first = Slot(from);
    std::size_t const second = Slot(to);
    if (first == NO_SLOT || second == NO_SLOT)
        return false;
    std::uint32_t const one = _piece[first];
    std::uint32_t const other = _piece[second];
    return one != NO_PIECE && other != NO_PIECE && one != other;
}

bool Pieces::Same(dtPolyRef from, dtPolyRef to) const
{
    std::size_t const first = Slot(from);
    std::size_t const second = Slot(to);
    if (first == NO_SLOT || second == NO_SLOT)
        return false;
    return _piece[first] != NO_PIECE && _piece[first] == _piece[second];
}

bool Pieces::BuiltFor(dtQueryFilter const& filter) const
{
    return _mesh && filter.getIncludeFlags() == _include && filter.getExcludeFlags() == _exclude;
}

Pieces BuildPieces(dtNavMesh const& mesh, dtQueryFilter const& filter)
{
    Pieces pieces;
    pieces._mesh = &mesh;
    pieces._include = filter.getIncludeFlags();
    pieces._exclude = filter.getExcludeFlags();
    SlotTable(mesh, [](dtMeshTile const* tile) { return tile->header->polyCount; }, pieces._salt, pieces._first);

    // every floor polygon starts as a piece of its own; a link between two of them makes their pieces one
    std::vector<std::uint32_t>& head = pieces._piece;
    head.assign(pieces._first.back(), NO_PIECE);
    for (std::size_t t = 0; t + 1 < pieces._first.size(); ++t)
    {
        if (pieces._first[t + 1] == pieces._first[t])
            continue;
        dtMeshTile const* tile = mesh.getTile(static_cast<int>(t));
        dtPolyRef const base = mesh.getPolyRefBase(tile);
        for (int p = 0; p < tile->header->polyCount; ++p)
            if (filter.passFilter(base | static_cast<dtPolyRef>(p), tile, &tile->polys[p]))
            {
                std::uint32_t const at = pieces._first[t] + static_cast<std::uint32_t>(p);
                head[at] = at;
                ++pieces._floor;
            }
    }
    auto const headOf = [&head](std::uint32_t i)
    {
        while (head[i] != i)
        {
            head[i] = head[head[i]];
            i = head[i];
        }
        return i;
    };
    for (std::size_t t = 0; t + 1 < pieces._first.size(); ++t)
    {
        dtMeshTile const* tile = mesh.getTile(static_cast<int>(t));
        for (std::uint32_t at = pieces._first[t]; at < pieces._first[t + 1]; ++at)
        {
            if (head[at] == NO_PIECE)
                continue;
            dtPoly const& poly = tile->polys[at - pieces._first[t]];
            for (unsigned int l = poly.firstLink; l != DT_NULL_LINK; l = tile->links[l].next)
            {
                std::size_t const other = pieces.Slot(tile->links[l].ref);
                if (other != NO_SLOT && head[other] != NO_PIECE)
                    head[headOf(at)] = headOf(static_cast<std::uint32_t>(other));
            }
        }
    }
    for (std::uint32_t at = 0; at < head.size(); ++at)
        if (head[at] != NO_PIECE)
            head[at] = headOf(at);
    return pieces;
}

std::size_t Pieces::Bytes() const
{
    return _salt.capacity() * sizeof(unsigned int) + (_first.capacity() + _piece.capacity()) * sizeof(std::uint32_t);
}

Floors::Floors(dtNavMesh const& mesh, unsigned short mask)
    : _mesh(&mesh), _mask(static_cast<unsigned short>(mask & 0xff)), _slots(new Slot[std::size_t(mask & 0xff) + 1])
{
}

void Floors::SetFlags(unsigned short kinds, dtQueryFilter& filter) const
{
    filter.setIncludeFlags(static_cast<unsigned short>(kinds & _mask));
    filter.setExcludeFlags(static_cast<unsigned short>(_mask & ~kinds));
}

Pieces const& Floors::Of(unsigned short kinds) const
{
    Slot& slot = _slots[kinds & _mask];
    std::call_once(slot.once,
                   [this, kinds, &slot]()
                   {
                       dtQueryFilter filter;
                       SetFlags(kinds, filter);
                       slot.pieces = BuildPieces(*_mesh, filter);
                       slot.built.store(true, std::memory_order_release);
                   });
    return slot.pieces;
}

Pieces const* Floors::Built(unsigned short kinds) const
{
    Slot const& slot = _slots[kinds & _mask];
    return slot.built.load(std::memory_order_acquire) ? &slot.pieces : nullptr;
}

std::size_t Floors::MixedPolygons() const
{
    std::size_t mixed = 0;
    for (int t = 0; t < _mesh->getMaxTiles(); ++t)
    {
        dtMeshTile const* tile = _mesh->getTile(t);
        if (!tile || !tile->header)
            continue;
        for (int p = 0; p < tile->header->polyCount; ++p)
        {
            unsigned int const kinds = tile->polys[p].flags & _mask;
            if ((tile->polys[p].flags & ~_mask) || (kinds & (kinds - 1)))
                ++mixed;
        }
    }
    return mixed;
}

std::uint8_t const* Rims::Of(dtMeshTile const* tile) const
{
    if (!_mesh)
        return nullptr;
    int const slot = SlotOf(*_mesh, tile);
    if (slot < 0 || static_cast<std::size_t>(slot) >= _salt.size() || _salt[slot] != tile->salt ||
        _first[slot + 1] - _first[slot] != static_cast<std::uint32_t>(tile->header->vertCount))
        return nullptr;
    return _sides.data() + _first[slot];
}

Rims BuildRims(dtNavMesh const& mesh)
{
    Rims rims;
    rims._mesh = &mesh;
    SlotTable(mesh, [](dtMeshTile const* tile) { return tile->header->vertCount; }, rims._salt, rims._first);
    rims._sides.assign(rims._first.back(), 0);
    for (std::size_t t = 0; t < rims._salt.size(); ++t)
    {
        dtMeshTile const* tile = mesh.getTile(static_cast<int>(t));
        if (!tile || !tile->header)
            continue;
        ReadRim(tile, rims._sides.data() + rims._first[t]);
        ++rims._tiles;
    }
    return rims;
}

Answer FindPath(dtNavMesh const& mesh, Settings const& settings, Place const& start, Place const& goal,
                Pieces const* pieces, Rims const* rims)
{
    Search search(mesh, settings, rims);
    return search.Run(start, &goal, 1, true, pieces);
}

PlaceFault JudgePlace(dtNavMesh const& mesh, Settings const& settings, Place const& place, bool start, double* off)
{
    Search search(mesh, settings, nullptr);
    double outside = 0.0;
    PlaceFault const fault = search.Judge(place, start, outside);
    if (off)
        *off = outside;
    return fault;
}

Answer FindNearest(dtNavMesh const& mesh, Settings const& settings, Place const& start, std::vector<Place> const& ends,
                   Pieces const* pieces, Rims const* rims)
{
    Search search(mesh, settings, rims);
    return search.Run(start, ends.data(), ends.size(), false, pieces);
}

NearestEnds FindNearestEnds(dtNavMesh const& mesh, Settings const& settings, Place const& start,
                            std::vector<Place> const& ends, std::size_t most, double reach, Pieces const* pieces,
                            Rims const* rims)
{
    NearestEnds nearest;
    if (!most)
    {
        nearest.status = Status::BAD_INPUT;
        return nearest;
    }
    Search search(mesh, settings, rims);
    Answer const answer =
        search.Run(start, ends.data(), ends.size(), true, pieces, &nearest, most, std::max(0.0, reach));
    nearest.status = nearest.ends.empty() ? answer.status : Status::FOUND;
    nearest.counters = answer.counters;
    return nearest;
}
}  // namespace Acore::CornerPath
