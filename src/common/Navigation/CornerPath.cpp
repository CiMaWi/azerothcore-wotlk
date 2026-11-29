/*
 * Copyright (C) 2016+     AzerothCore <www.azerothcore.org>, released under GNU GPL v2 license, you may redistribute it
 * and/or modify it under version 2 of the License, or (at your option), any later version.
 */

#include "CornerPath.h"

#include <algorithm>
#include <cmath>
#include <cstring>

// The search of CornerPath.h (pathing PA104). How it holds the header's rules:
//
//   - A root is a place where the way has turned: the start, a vertex, the far end of a connection. It is known by
//     the polygon the way is in there and by its place on the map, so two floors, and the wet and the dry side of a
//     shore vertex, are roots of their own. A root keeps the lowest cost it was reached with; a dearer arrival at the
//     same root is dropped.
//   - A node is a root, a polygon the way has stepped into, and the wedge of directions in which the root sees that
//     polygon through the doorways passed so far. The wedge's sides run through doorway ends, never through a point
//     that was computed. A wedge without width is a ray: a way along an edge, or one that touches a vertex.
//   - A node at its root (the root lies in the polygon) steps through every doorway that holds the root without
//     moving: that is rule 4, the row of polygons round a vertex.
//   - Opening a node cuts each doorway of its polygon to the wedge. Where the cut keeps a doorway's own end, the way
//     may turn there: a new root behind the doorway, which sees the half plane on that end's side.
//   - The open list is ordered by the cost so far plus the straight distance through the node's interval to the goal.
//     An end is a node of its own with its full cost, and the search stops when one is taken from the list.
//   - The outward form has no goal to aim at. Its list is ordered by the cost so far plus the distance from the root
//     to the node's interval: no way through the node costs less, and no node behind it lies below it. So the nodes
//     leave the list in the order of their cost, and the first end taken from it is the cheapest of all ends.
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
constexpr double FULL_TURN = 6.283185307179586;
constexpr std::uint32_t NONE = 0xffffffffu;

// What the one table keeps apart: the first part of a key.
constexpr std::uint64_t KEY_STATE = 1ull << 56;
constexpr std::uint64_t KEY_AT_ROOT = 2ull << 56;
constexpr std::uint64_t KEY_NARROW = 3ull << 56;
constexpr std::uint64_t KEY_RAY = 4ull << 56;
constexpr std::uint64_t KEY_CORNER = 5ull << 56;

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

// pa is the doorway's end on the left as the root sees it, pb the one on the right. False when the wedge misses it.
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
    Side side = Side::ALL;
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

bool Later(Open const& l, Open const& r) { return l.key > r.key || (l.key == r.key && l.node > r.node); }

struct Target
{
    dtPolyRef ref = 0;
    Vec at;
    std::uint32_t index = 0;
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
};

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
    Search(dtNavMesh const& mesh, Settings const& settings) : _mesh(mesh), _settings(settings) {}

    // To the cheapest of the ends. With `estimate` and one end the open list is ordered towards it; else outward.
    Answer Run(Place const& start, Place const* ends, std::size_t count, bool estimate, Pieces const* pieces)
    {
        Answer answer;
        View view;
        if (!_settings.filter || !Good(start, view))
        {
            answer.status = Status::BAD_INPUT;
            return answer;
        }
        Vec const from = Into(view, MapOf(start.pos));
        for (std::size_t i = 0; i < count; ++i)
        {
            View there;
            if (Good(ends[i], there))
                _ends.push_back({ends[i].ref, Into(there, MapOf(ends[i].pos)), static_cast<std::uint32_t>(i)});
        }
        if (_ends.empty())
        {
            answer.status = Status::BAD_INPUT;
            return answer;
        }
        if (pieces)
        {
            bool apart = true;
            for (Target const& end : _ends)
                apart = apart && pieces->Apart(start.ref, end.ref);
            if (apart)
            {
                answer.status = Status::NO_CONNECTION;
                return answer;
            }
        }
        _estimate = estimate && _ends.size() == 1;
        _goal = _ends.front().at;
        _penalty = std::max(0.0, _settings.waterEntryPenalty);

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
        Push(seed, Ahead(from));

        while (!_open.empty())
        {
            std::pop_heap(_open.begin(), _open.end(), Later);
            std::uint32_t const index = _open.back().node;
            _open.pop_back();
            if (_nodes[index].step == Step::END)
            {
                Trace(index, start, ends, answer);
                break;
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
        answer.counters.polysTouched = _touched;
        return answer;
    }

private:
    bool Wet(dtPoly const* poly) const { return (poly->flags & _settings.waterFlags) != 0; }

    void Fill(View& view, dtPolyRef ref, dtMeshTile const* tile, dtPoly const* poly) const
    {
        view.ref = ref;
        view.tile = tile;
        view.poly = poly;
        view.count = poly->vertCount;
        view.wet = Wet(poly);
        for (int i = 0; i < view.count; ++i)
            view.v[i] = MapOf(&tile->verts[poly->verts[i] * 3]);
    }

    void Fill(View& view, dtPolyRef ref) const
    {
        dtMeshTile const* tile = nullptr;
        dtPoly const* poly = nullptr;
        _mesh.getTileAndPolyByRefUnsafe(ref, &tile, &poly);
        Fill(view, ref, tile, poly);
    }

    // A good place (the header's Place): its polygon is floor, no connection, and holds it within PLACE_SLACK.
    bool Good(Place const& place, View& view) const
    {
        dtMeshTile const* tile = nullptr;
        dtPoly const* poly = nullptr;
        if (!place.ref || dtStatusFailed(_mesh.getTileAndPolyByRef(place.ref, &tile, &poly)) || !tile || !poly)
            return false;
        if (poly->getType() == DT_POLYTYPE_OFFMESH_CONNECTION || !_settings.filter->passFilter(place.ref, tile, poly))
            return false;
        Fill(view, place.ref, tile, poly);
        if (view.count < 3)
            return false;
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
            if (length > 0.0 && Cross(b - a, at - a) / length > PLACE_SLACK)
                return false;
        }
        return at.x >= low.x - PLACE_SLACK && at.x <= high.x + PLACE_SLACK && at.z >= low.z - PLACE_SLACK &&
               at.z <= high.z + PLACE_SLACK;
    }

    // The place itself when the polygon holds it, else the polygon's nearest point: the search walks from there.
    static Vec Into(View const& view, Vec at)
    {
        bool outside = false;
        for (int i = 0; i < view.count && !outside; ++i)
            outside = Cross(view.v[(i + 1) % view.count] - view.v[i], at - view.v[i]) > 0.0;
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

    static End EndOf(dtPolyRef ref, dtMeshTile const* tile, dtPoly const* poly, int index)
    {
        float const* vert = &tile->verts[poly->verts[index] * 3];
        return {MapOf(vert), vert, ref, index};
    }

    // Rule 3 for a link across a tile border: the edge, cut to the stretch of the border line that the other polygon
    // covers with its edges facing this side. False when the two do not meet on the map.
    bool BorderDoor(dtLink const& link, dtMeshTile const* otherTile, dtPoly const* other, Door& door) const
    {
        bool const upright = link.side == 0 || link.side == 4;  // the border is a line of one x
        End lo = door.a;
        End hi = door.b;
        bool const forward = Beside(upright, lo.at) <= Beside(upright, hi.at);
        if (!forward)
            std::swap(lo, hi);
        double const line = upright ? lo.at.x : lo.at.z;
        unsigned short const facing = static_cast<unsigned short>(DT_EXT_LINK | ((link.side + 4) & 7));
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

    // Whether a way may turn at this vertex of the polygon (rule 8): a corner of a wall or of a shore. It is none
    // when floor of one kind lies all round it inside its tile; a vertex on a tile's border always counts.
    bool Corner(View const& view, int local)
    {
        bool fresh = false;
        std::uint32_t& known = _table.At(
            Key{{KEY_CORNER, reinterpret_cast<std::uintptr_t>(view.tile), view.poly->verts[local], 0}}, 1, fresh);
        if (fresh && !WalledOrShore(view, local))
            known = 0;
        return known != 0;
    }

    bool WalledOrShore(View const& view, int local) const
    {
        dtMeshTile const* tile = view.tile;
        unsigned short const vertex = view.poly->verts[local];
        Vec const at = view.v[local];
        dtPolyRef const base = _mesh.getPolyRefBase(tile);
        dtPoly const* poly = view.poly;
        int index = local;
        double turned = 0.0;
        for (int step = 0; step < 32; ++step)
        {
            int const count = poly->vertCount;
            int const edge = (index + count - 1) % count;  // the edge that ends at the vertex
            Vec const before = MapOf(&tile->verts[poly->verts[edge] * 3]) - at;
            Vec const after = MapOf(&tile->verts[poly->verts[(index + 1) % count] * 3]) - at;
            turned += std::atan2(std::fabs(Cross(after, before)), Dot(after, before));
            unsigned short const nei = poly->neis[edge];
            if (!nei || (nei & DT_EXT_LINK))
                return true;
            dtPoly const* next = &tile->polys[nei - 1];
            if (next == view.poly)
                return std::fabs(turned - FULL_TURN) > 1e-6;  // floor all round, once round
            if (next->getType() == DT_POLYTYPE_OFFMESH_CONNECTION || Wet(next) != view.wet ||
                !_settings.filter->passFilter(base | static_cast<dtPolyRef>(nei - 1), tile, next))
                return true;
            index = -1;
            for (int i = 0; i < next->vertCount; ++i)
                if (next->verts[i] == vertex)
                    index = i;
            if (index < 0)
                return true;
            poly = next;
        }
        return true;
    }

    double Ahead(Vec at) const { return _estimate ? Dist(at, _goal) : 0.0; }

    std::uint32_t Push(Node const& node, double key)
    {
        std::uint32_t const index = static_cast<std::uint32_t>(_nodes.size());
        _nodes.push_back(node);
        _open.push_back({key, index});
        std::push_heap(_open.begin(), _open.end(), Later);
        return index;
    }

    // A root at this place in this polygon, reached with this cost; NONE when it is known cheaper, or as cheap from
    // the same direction.
    std::uint32_t MakeRoot(dtPolyRef poly, Vec at, double cost, Side side, Vec dir)
    {
        bool fresh = false;
        std::uint32_t const state = _table.At(Key{{KEY_STATE, poly, Bits(at.x), Bits(at.z)}},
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
        root.side = side;
        _roots.push_back(root);
        _states[state].first = static_cast<std::uint32_t>(_roots.size() - 1);
        return _states[state].first;
    }

    // The way turns at a doorway's own end, behind the doorway: it sees the half plane on that end's side.
    void Turn(std::uint32_t through, Door const& door, End const& end, bool left, Root const& from, double cost)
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
        std::uint32_t const made = MakeRoot(door.to, at.at, cost + reach, left ? Side::LEFT : Side::RIGHT, dir);
        if (made == NONE)
            return;
        _roots[made].vert = at.vert;
        _roots[made].vertexPoly = at.poly;
        _roots[made].vertexIndex = at.index;
        Node node;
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
        Push(node, cost + reach + Ahead(at.at));
    }

    // The row round a corner (rule 4) steps over a tile border in place, and the two tiles may hold the corner at two
    // places (rule 3). A root at this tile's vertex then lies beside every doorway of the other tile that ends at
    // the twin, and the row would break off there. So the way steps from the vertex to its twin: a root of its own
    // behind the doorway, which sees from the twin what the root saw from here.
    void Across(Root const& from, Door const& door, End const& twin, Node const& step, double cost)
    {
        double const reach = Dist(from.at, twin.at);
        std::uint32_t const made = MakeRoot(door.to, twin.at, cost + reach, from.side, from.dir);
        if (made == NONE)
            return;
        _roots[made].vert = twin.vert;
        _roots[made].vertexPoly = twin.poly;
        _roots[made].vertexIndex = twin.index;
        // the step through the doorway is a link of the way's chain only: it is never opened
        std::uint32_t const through = static_cast<std::uint32_t>(_nodes.size());
        _nodes.push_back(step);
        Node node;
        node.wedge.full = from.side == Side::ALL;
        if (!node.wedge.full)
        {
            node.wedge.left = from.side == Side::LEFT ? Back(from.dir) : from.dir;
            node.wedge.right = from.side == Side::LEFT ? from.dir : Back(from.dir);
        }
        node.a = node.b = twin.at;
        node.poly = door.to;
        node.parent = through;
        node.root = made;
        node.step = Step::TURN;
        node.atRoot = true;
        bool fresh = false;
        _table.At(Key{{KEY_AT_ROOT | made, door.to, 0, 0}}, 0, fresh);
        Push(node, cost + reach + Ahead(twin.at));
    }

    // Rule 5: to the connection's end, onto it, along it and off: a root at its far end, which sees all round.
    void Walk(std::uint32_t index, Root const& from, View const& view, Hop const& hop, double cost)
    {
        if (from.vert == hop.on.vert)
            return;  // the way has just come off this connection here
        bool const entry = !view.wet && hop.conWet;
        bool const entryOff = !hop.conWet && hop.landWet;
        cost += Dist(from.at, hop.on.at) + Dist(hop.on.at, hop.off.at) +
                _penalty * ((entry ? 1.0 : 0.0) + (entryOff ? 1.0 : 0.0));
        View land;
        Fill(land, hop.land);
        Vec const at = Into(land, hop.off.at);
        std::uint32_t const made = MakeRoot(hop.land, at, cost, Side::ALL, Vec());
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
        Push(next, cost + Ahead(at));
    }

    // Opens a node: the ends and the connections its root sees in the polygon, and the doorways that lead on.
    void Expand(std::uint32_t index)
    {
        Node const node = _nodes[index];
        Root const root = _roots[node.root];
        View view;
        Fill(view, node.poly);
        ReadDoors(view);
        ++_touched;
        double const base = root.cost + _penalty * node.pens;

        for (Target const& end : _ends)
            if (end.ref == node.poly && Holds(node.wedge, root.at, end.at))
            {
                Node last;
                last.poly = node.poly;
                last.parent = index;
                last.root = node.root;
                last.pens = end.index;
                last.step = Step::END;
                Push(last, base + Dist(root.at, end.at));
            }
        for (std::size_t h = 0; h < _hops.size(); ++h)
            if (Holds(node.wedge, root.at, _hops[h].on.at))
                Walk(index, root, view, _hops[h], base);

        for (std::size_t d = 0; d < _doors.size(); ++d)
        {
            Door const& door = _doors[d];
            bool const entry = !view.wet && door.wet;
            std::uint32_t const pens = node.pens + (entry ? 1u : 0u);
            double const cost = root.cost + _penalty * pens;
            bool fresh = false;
            Node next;
            next.poly = door.to;
            next.parent = index;
            next.root = node.root;
            next.pens = pens;
            next.step = Step::DOOR;
            next.entry = entry;
            if (door.border && node.atRoot)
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
            if (DistToSegment(root.at, door.a.at, door.b.at) <= AT)
            {
                // the root lies in the doorway: a step of the row at that point, and the wedge stays (rule 4)
                std::uint32_t& best =
                    _table.At(Key{{(node.atRoot ? KEY_AT_ROOT : KEY_NARROW) | node.root, door.to, 0, 0}}, pens, fresh);
                if (!fresh && best <= pens)
                    continue;
                best = pens;
                next.wedge = node.wedge;
                next.a = next.b = root.at;
                next.atRoot = true;
                Push(next, cost + Ahead(root.at));
                continue;
            }
            Vec const va = view.v[door.edge];
            Vec const vb = view.v[(door.edge + 1) % view.count];
            if (Cross(vb - va, root.at - va) > AT * Dist(va, vb))
                continue;  // the root lies outside this edge: nothing leaves through it
            Cut cut;
            if (!Clip(door.a.at, door.b.at, root.at, node.wedge, cut))
                continue;
            if (cut.wedge.ray)
            {
                // a ray comes into a polygon at one place once: the walk round a vertex ends
                std::uint32_t& best =
                    _table.At(Key{{KEY_RAY | node.root, door.to, Bits(cut.a.x), Bits(cut.a.z)}}, pens, fresh);
                if (!fresh && best <= pens)
                    continue;
                best = pens;
            }
            next.wedge = cut.wedge;
            next.a = cut.a;
            next.b = cut.b;
            double const ahead =
                _estimate ? Through(root.at, cut.a, cut.b, _goal) : DistToSegment(root.at, cut.a, cut.b);
            std::uint32_t const made = Push(next, cost + ahead);
            if (cut.ownA && (door.border || Corner(view, door.edge)))
                Turn(made, door, door.a, true, root, cost);
            if (cut.ownB && (door.border || Corner(view, (door.edge + 1) % view.count)))
                Turn(made, door, door.b, false, root, cost);
        }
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
            if (node.step == Step::DOOR)
            {
                row.push_back(node.poly);
                if (node.entry)
                    soaks.push_back({here, index, node.atRoot, node.a});
            }
            else if (node.step == Step::TURN)
            {
                Root const& root = _roots[node.root];
                raw.push_back({root.at, root.vert, PointKind::CORNER, root.vertexPoly, root.vertexIndex, here - 1});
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

        // rule 8: no point where the way goes straight on
        for (std::size_t i = 1; i + 1 < raw.size();)
        {
            if (raw[i].kind == PointKind::CORNER && DistToSegment(raw[i].at, raw[i - 1].at, raw[i + 1].at) <= 1e-3)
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
            std::copy(point.pos, point.pos + 3, made.pos);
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
            Vec const at = soak.atPoint ? soak.at : Meet(from.at, to.at, _nodes[soak.node].a, _nodes[soak.node].b);
            double const whole = Dist(from.at, to.at);
            double const part = whole > 0.0 ? std::min(1.0, Dist(from.at, at) / whole) : 0.0;
            entry.pos[0] = static_cast<float>(at.x);
            entry.pos[1] = static_cast<float>(from.pos[1] + (to.pos[1] - from.pos[1]) * part);
            entry.pos[2] = static_cast<float>(at.z);
            entry.from = row[soak.into - 1];
            entry.into = row[soak.into];
            answer.waterEntries.push_back(entry);
        }
        answer.cost = answer.mapLength + _settings.waterEntryPenalty * static_cast<double>(soaks.size());
        answer.end = static_cast<int>(_nodes[last].pens);
        answer.status = Status::FOUND;
    }

    dtNavMesh const& _mesh;
    Settings const& _settings;
    bool _estimate = false;
    Vec _goal;
    double _penalty = 0.0;
    std::uint64_t _touched = 0;
    std::vector<Target> _ends;
    std::vector<Root> _roots;
    std::vector<State> _states;
    std::vector<Node> _nodes;
    std::vector<Open> _open;
    std::vector<Door> _doors;
    std::vector<Hop> _hops;
    Table _table;
};
}  // namespace

bool Pieces::Apart(dtPolyRef from, dtPolyRef to) const
{
    auto const first = _piece.find(from);
    auto const second = _piece.find(to);
    return first != _piece.end() && second != _piece.end() && first->second != second->second;
}

Pieces BuildPieces(dtNavMesh const& mesh, dtQueryFilter const& filter)
{
    Pieces pieces;
    std::vector<dtPolyRef> floor;
    for (int t = 0; t < mesh.getMaxTiles(); ++t)
    {
        dtMeshTile const* tile = mesh.getTile(t);
        if (!tile || !tile->header)
            continue;
        dtPolyRef const base = mesh.getPolyRefBase(tile);
        for (int p = 0; p < tile->header->polyCount; ++p)
        {
            dtPolyRef const ref = base | static_cast<dtPolyRef>(p);
            if (!filter.passFilter(ref, tile, &tile->polys[p]))
                continue;
            pieces._piece.emplace(ref, static_cast<std::uint32_t>(floor.size()));
            floor.push_back(ref);
        }
    }

    // every polygon starts as a piece of its own; a link between two of them makes their pieces one
    std::vector<std::uint32_t> head(floor.size(), 0);
    for (std::size_t i = 0; i < head.size(); ++i)
        head[i] = static_cast<std::uint32_t>(i);
    auto const headOf = [&head](std::uint32_t i)
    {
        while (head[i] != i)
        {
            head[i] = head[head[i]];
            i = head[i];
        }
        return i;
    };
    for (std::size_t i = 0; i < floor.size(); ++i)
    {
        dtMeshTile const* tile = nullptr;
        dtPoly const* poly = nullptr;
        mesh.getTileAndPolyByRefUnsafe(floor[i], &tile, &poly);
        for (unsigned int l = poly->firstLink; l != DT_NULL_LINK; l = tile->links[l].next)
        {
            auto const other = pieces._piece.find(tile->links[l].ref);
            if (other != pieces._piece.end())
                head[headOf(static_cast<std::uint32_t>(i))] = headOf(other->second);
        }
    }
    for (std::size_t i = 0; i < floor.size(); ++i)
        pieces._piece[floor[i]] = headOf(static_cast<std::uint32_t>(i));
    return pieces;
}

Answer FindPath(dtNavMesh const& mesh, Settings const& settings, Place const& start, Place const& goal,
                Pieces const* pieces)
{
    Search search(mesh, settings);
    return search.Run(start, &goal, 1, true, pieces);
}

Answer FindNearest(dtNavMesh const& mesh, Settings const& settings, Place const& start, std::vector<Place> const& ends,
                   Pieces const* pieces)
{
    Search search(mesh, settings);
    return search.Run(start, ends.data(), ends.size(), false, pieces);
}
}  // namespace Acore::CornerPath
