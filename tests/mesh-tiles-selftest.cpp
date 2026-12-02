// Offline selftest of stage 5 of the staged mesh build, tiles
// (src/tools/mmaps_generator/MeshTiles.h; pathing PA124b: the polygons stage
// written as Detour tiles of 32-bit indices, no detail mesh). Written before
// the stage's runner. It builds its own input, two neighbouring map tiles of
// polygons stages by hand: a lower floor (a flat polygon, a sloped one of
// another area whose corner 0 is not its first point) and an upper floor 12 yd
// above it, both crossing the shared tile edge, and a link from the lower floor
// to the upper. Then:
//   1. both tiles are built; every polygon read back has the stage's corners in
//      order from corner 0 within 0.001 yd; every inner edge is linked both
//      ways; every portal edge links to exactly the neighbour's edge with the
//      same ends, the stacked floors each to their own; the link joins;
//   2. the same bytes twice;
//   3. inputs the writer refuses: a directed edge twice, more corners than
//      Detour's cap, a point off the vertex grid, a point outside the tile's
//      u16 grid, an area of 0;
//   4. mutants the check refuses (floor across within the climb not linked):
//      the neighbour's edge split in two (Detour links one polygon's first
//      edge only), a tile edge whose points lack the edge flag (a border where
//      the neighbour has a portal); and a polygon whose corners are read
//      against another corner 0, a link whose start lies on no floor;
//   5. what the check passes: a floor that ends on the shared side with none
//      across (a wall, no link), a steep floor across that meets it within
//      0.01 yd of an end (walls: Detour judges 0.01 yd in from the ends), five
//      polygons across one edge (Detour links four: counted, not lost), two
//      floors 14 cells apart on both tiles (each
//      joined to its own alone: our Detour links tile edges within one climb,
//      where upstream's overlapSlabs took twice the climb and linked each to
//      the other floor too, which the check refuses as stacked; this case
//      fails against upstream's rule), and beyond world 8192 a point Detour
//      decodes one float step off (more than 0.001 yd in all, within 0.001 yd
//      plus a step on each axis).
// Nothing is written.

#include "DetourNavMesh.h"
#include "MeshStage.h"
#include "MeshTiles.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <map>
#include <string>
#include <tuple>
#include <vector>

using namespace MMAP;

namespace
{
    int passed = 0;
    int failed = 0;

    void expect(bool ok, std::string const& what)
    {
        if (ok)
            ++passed;
        else
        {
            ++failed;
            std::printf("FAIL %s\n", what.c_str());
        }
    }

    float const TILE = 533.3333f;               // the map tile's edge, as the generator's GRID_SIZE
    float const CELL = TILE / 4000.0f;          // the stage's cell
    double const CS = double(CELL * 0.5f);      // Detour's step across: half a cell
    double const CH = double(CELL);             // and up
    long long const GX0 = -136000;              // tile XX 48's first half cell along world x
    float const ORIG[3] = { -32 * TILE, 0.0f, -32 * TILE };

    // A polygons stage of map 0, tile (48, yy), built from points on the global grid of half cells
    struct Scene
    {
        MeshStage::Stage st;
        std::map<std::tuple<long long, long long, long long>, std::uint32_t> index;

        explicit Scene(int yy)
        {
            st.map = 0;
            st.tileX = 48;
            st.tileY = yy;
            st.stage = "polygons";
            st.params = { { "cell", double(CELL) }, { "cellHeight", double(CELL) }, { "walkableHeight", 12.0 },
                          { "walkableClimb", 8.0 }, { "walkableRadius", 4.0 } };
        }

        // w: half cells along world x from the tile's first, gy: global half cells along world y, k: cell heights
        std::uint32_t point(long long w, long long gy, long long k)
        {
            auto const at = index.find({ w, gy, k });
            if (at != index.end())
                return at->second;
            std::uint32_t const i = std::uint32_t(st.points.size() / 3);
            st.points.insert(st.points.end(),
                             { float(double(GX0 + w) * CS), float(double(gy) * CS), float(double(k) * CH) });
            long long const u = gy - (31 - st.tileY) * 8000;
            bool const edge = u == 0 || u == 8000 || w == 0 || w == 8000;
            st.flags.push_back(edge ? MeshStage::POINT_TILE_EDGE : 0);
            index[{ w, gy, k }] = i;
            return i;
        }

        std::uint32_t piece(std::uint32_t area)
        {
            st.pieces.push_back({ area, {} });
            return std::uint32_t(st.pieces.size() - 1);
        }

        // a polygon from corners (w, gy, k), counter-clockwise seen from above
        void poly(std::uint32_t piece, std::vector<std::tuple<long long, long long, long long>> const& corners)
        {
            MeshStage::Poly p;
            p.piece = piece;
            for (auto const& [w, gy, k] : corners)
                p.corners.push_back(point(w, gy, k));
            st.polys.push_back(p);
        }
    };

    long long const LOW = 300;  // the lower floor's height in cells (40 yd)
    long long const HIGH = 390; // the upper floor's (52 yd)

    // tile (48, 31): world y from 0; its x- side is the shared edge
    Scene sceneA()
    {
        Scene s(31);
        std::uint32_t const ground = s.piece(1);
        std::uint32_t const magma = s.piece(2);
        std::uint32_t const upper = s.piece(1);
        s.poly(ground, { { 100, 0, LOW }, { 130, 0, LOW }, { 130, 15, LOW }, { 100, 15, LOW } });
        // sloped, corner 0 the high far corner
        s.poly(magma, { { 130, 30, LOW + 10 }, { 100, 30, LOW + 10 }, { 100, 15, LOW }, { 130, 15, LOW } });
        s.poly(upper, { { 100, 0, HIGH }, { 130, 0, HIGH }, { 130, 30, HIGH }, { 100, 30, HIGH } });
        return s;
    }

    // tile (48, 32): world y up to 0; its x+ side is the shared edge
    Scene sceneB(bool splitEdge)
    {
        Scene s(32);
        std::uint32_t const ground = s.piece(1);
        std::uint32_t const upper = s.piece(1);
        if (splitEdge)
            s.poly(ground, { { 100, -30, LOW }, { 130, -30, LOW }, { 130, 0, LOW }, { 115, 0, LOW }, { 100, 0, LOW } });
        else
            s.poly(ground, { { 100, -30, LOW }, { 130, -30, LOW }, { 130, 0, LOW }, { 100, 0, LOW } });
        s.poly(upper, { { 100, -30, HIGH }, { 130, -30, HIGH }, { 130, 0, HIGH }, { 100, 0, HIGH } });
        return s;
    }

    MeshTiles::TileParams params(bool link, bool linkOffFloor = false)
    {
        MeshTiles::TileParams p;
        std::copy(ORIG, ORIG + 3, p.orig);
        p.tileSize = TILE;
        if (link)
        {
            MeshTiles::TileLink l;
            double const gy = linkOffFloor ? 4000.0 : 22.0;
            l.from[0] = float(double(GX0 + 115) * CS);
            l.from[1] = float(gy * CS);
            l.from[2] = float(double(LOW + 5) * CH);
            l.to[0] = l.from[0];
            l.to[1] = float(22.0 * CS);
            l.to[2] = float(double(HIGH) * CH);
            l.radius = 1.0f;
            p.links.push_back(l);
        }
        return p;
    }

    bool build(Scene const& s, MeshTiles::TileParams const& p, std::vector<std::uint8_t>& data, std::string& error,
               MeshTiles::TileReport* report = nullptr)
    {
        MeshTiles::TileReport r;
        bool const ok = MeshTiles::buildTile(s.st, p, data, r, error);
        if (report)
            *report = r;
        return ok;
    }

    bool refused(Scene const& s, std::string const& code)
    {
        std::vector<std::uint8_t> data;
        std::string error;
        bool const ok = build(s, params(false), data, error);
        if (!ok && error.rfind(code, 0) != 0)
            std::printf("  refused with: %s\n", error.c_str());
        return !ok && error.rfind(code, 0) == 0;
    }
}

int main()
{
    // 1. the two tiles and their read-back
    Scene const a = sceneA();
    Scene const b = sceneB(false);
    std::vector<std::uint8_t> dataA;
    std::vector<std::uint8_t> dataB;
    std::string error;
    MeshTiles::TileReport reportA;
    MeshTiles::TileReport reportB;
    bool const builtA = build(a, params(true), dataA, error, &reportA);
    expect(builtA, "tile A builds: " + error);
    bool const builtB = build(b, params(false), dataB, error, &reportB);
    expect(builtB, "tile B builds: " + error);
    if (!builtA || !builtB)
    {
        std::printf("mesh-tiles: %d passed, %d failed\n", passed, failed);
        return 1;
    }
    expect(reportA.polygons == 3 && reportA.inner == 2 && reportA.portals == 2 && reportA.links == 1,
           "tile A's counts: " + reportA.Json());
    expect(reportB.polygons == 2 && reportB.inner == 0 && reportB.portals == 2, "tile B's counts: " + reportB.Json());
    expect(reportA.gridError <= MeshTiles::GRID_TOLERANCE, "tile A's points on the grid");
    expect(reportA.bytes > 0 && dataA.size() == reportA.bytes, "tile A's bytes");

    MeshTiles::TilesCheck const check = MeshTiles::checkTiles({ { &a.st, &dataA }, { &b.st, &dataB } }, params(false));
    expect(check.Ok(), "the two tiles pass the check: " + check.Json());
    expect(check.tiles == 2 && check.polygons == 5, "both tiles loaded, 5 polygons: " + check.Json());
    expect(check.joined == 4 && check.open == 0 && check.walls == 0 && check.stacked == 0,
           "4 portal edges joined, each stacked floor to its own: " + check.Json());
    expect(check.linksJoined == 1, "the link joins: " + check.Json());
    MeshTiles::TilesCheck const alone = MeshTiles::checkTiles({ { &a.st, &dataA } }, params(false));
    expect(alone.Ok() && alone.open == 2 && alone.joined == 0, "alone, tile A's portals are open: " + alone.Json());
    {
        // seams overlap (PA.14): the neighbour's ground in two polygons whose edges on the line each cover half of
        // tile A's one; every edge's links cover the floor across within the climb, so all of them are joined
        Scene s(32);
        std::uint32_t const ground = s.piece(1);
        std::uint32_t const upper = s.piece(1);
        s.poly(ground, { { 100, -30, LOW }, { 115, -30, LOW }, { 115, 0, LOW }, { 100, 0, LOW } });
        s.poly(ground, { { 115, -30, LOW }, { 130, -30, LOW }, { 130, 0, LOW }, { 115, 0, LOW } });
        s.poly(upper, { { 100, -30, HIGH }, { 130, -30, HIGH }, { 130, 0, HIGH }, { 100, 0, HIGH } });
        std::vector<std::uint8_t> data;
        expect(build(s, params(false), data, error), "the neighbour in two polygons builds: " + error);
        MeshTiles::TilesCheck const c = MeshTiles::checkTiles({ { &a.st, &dataA }, { &s.st, &data } }, params(false));
        expect(c.Ok() && c.split == 0 && c.lost == 0 && c.joined == 5,
               "seams that overlap within the climb are joined: " + c.Json());
    }

    // the polygon's corner 0 and Detour's area kept
    {
        dtMeshHeader const* header = reinterpret_cast<dtMeshHeader const*>(dataA.data());
        expect(header->magic == DT_NAVMESH_MAGIC && header->version == DT_NAVMESH_VERSION &&
                   header->detailTriCount == 2 * 3 && header->detailVertCount == 0,
               "header: Detour's version, a fan per polygon and no detail vertex");
    }

    // 2. the same bytes twice
    {
        std::vector<std::uint8_t> again;
        expect(build(a, params(true), again, error) && again == dataA, "the same bytes twice");
    }

    // 3. inputs the writer refuses
    {
        Scene s = sceneA();
        s.st.polys.push_back(s.st.polys[0]);
        expect(refused(s, "edge-twice"), "a directed edge twice is refused");
    }
    {
        Scene s = sceneA();
        s.poly(0, { { 200, 10, LOW }, { 210, 10, LOW }, { 220, 12, LOW }, { 228, 16, LOW }, { 232, 20, LOW },
                    { 232, 26, LOW }, { 226, 32, LOW }, { 214, 34, LOW }, { 200, 30, LOW } });
        expect(refused(s, "cap"), "a polygon of 9 corners is refused");
    }
    {
        Scene s = sceneA();
        s.st.points[0] += 0.01f;
        expect(refused(s, "off-grid"), "a point 0.01 yd off the grid is refused");
    }
    {
        Scene s = sceneA();
        s.poly(0, { { 100, -2000, LOW }, { 130, -2000, LOW }, { 130, -1990, LOW } });
        expect(refused(s, "range"), "a point outside the tile's grid is refused");
    }
    {
        Scene s = sceneA();
        s.st.pieces[1].area = 0;
        expect(refused(s, "area"), "an area of 0 is refused");
    }

    // 4. mutants the check refuses
    {
        Scene const split = sceneB(true);
        std::vector<std::uint8_t> data;
        expect(build(split, params(false), data, error), "the split neighbour builds");
        MeshTiles::TilesCheck const c = MeshTiles::checkTiles({ { &a.st, &dataA }, { &split.st, &data } },
                                                              params(false));
        expect(!c.Ok() && c.lost == 1 && c.lostYards > 0.9 && c.lostYards < 1.1,
               "a portal edge whose neighbour is split is refused, half its length lost: " + c.Json());
    }
    {
        Scene turned = sceneA();
        auto& corners = turned.st.polys[1].corners;
        std::rotate(corners.begin(), corners.begin() + 1, corners.end());
        MeshTiles::TilesCheck const c = MeshTiles::checkTiles({ { &turned.st, &dataA } }, params(false));
        expect(!c.Ok() && c.corners == 1, "a polygon read against another corner 0 is refused: " + c.Json());
    }
    {
        std::vector<std::uint8_t> data;
        expect(build(a, params(true, true), data, error), "a tile with a link off the floor builds");
        MeshTiles::TilesCheck const c = MeshTiles::checkTiles({ { &a.st, &data } }, params(false));
        expect(!c.Ok() && c.links == 1, "a link whose start lies on no floor is refused: " + c.Json());
    }
    {
        Scene s = sceneA();
        for (std::uint32_t p : s.st.polys[0].corners)
            s.st.flags[p] = 0;
        std::vector<std::uint8_t> data;
        MeshTiles::TileReport r;
        expect(build(s, params(false), data, error, &r) && r.sideUnflagged == 1 && r.portals == 1,
               "an unflagged tile edge is a border: " + r.Json());
        MeshTiles::TilesCheck const c = MeshTiles::checkTiles({ { &s.st, &data }, { &b.st, &dataB } }, params(false));
        expect(!c.Ok() && c.lost == 1 && c.rows.size() == 1,
               "the neighbour's portal without a partner is refused: " + c.Json());
    }

    // 5. what the check passes
    {
        Scene wall = sceneA();
        wall.poly(0, { { 200, 0, LOW }, { 230, 0, LOW }, { 230, 15, LOW }, { 200, 15, LOW } });
        std::vector<std::uint8_t> data;
        expect(build(wall, params(false), data, error), "the tile with a wall builds: " + error);
        MeshTiles::TilesCheck const c = MeshTiles::checkTiles({ { &wall.st, &data }, { &b.st, &dataB } },
                                                              params(false));
        expect(c.Ok() && c.walls == 1 && c.joined == 4 && c.wallYards > 1.9 && c.wallYards < 2.1,
               "a floor ending on the shared side with none across is a wall: " + c.Json());
    }
    {
        // a steep floor across that meets the flat one within 0.01 yd of an end: Detour judges the heights 0.01 yd
        // in from both ends and links nothing there, so both edges are walls, not lost
        Scene flatA = sceneA();
        Scene steepB = sceneB(false);
        flatA.poly(0, { { 200, 0, LOW }, { 230, 0, LOW }, { 230, 15, LOW }, { 200, 15, LOW } });
        steepB.poly(0, { { 200, -15, LOW + 600 }, { 230, -15, LOW - 1 }, { 230, 0, LOW - 1 }, { 200, 0, LOW + 600 } });
        std::vector<std::uint8_t> dA;
        std::vector<std::uint8_t> dB;
        expect(build(flatA, params(false), dA, error) && build(steepB, params(false), dB, error),
               "the tiles with floors meeting at an end build: " + error);
        MeshTiles::TilesCheck const c =
            MeshTiles::checkTiles({ { &flatA.st, &dA }, { &steepB.st, &dB } }, params(false));
        expect(c.Ok() && c.lost == 0 && c.walls == 2 && c.joined == 4,
               "floors meeting within 0.01 yd of an end are walls: " + c.Json());
    }
    {
        // the neighbour's floor in five polygons across one edge: Detour links four (connectExtLinks), the fifth's
        // stretch stays unlinked; counted at Detour's limit, not lost
        Scene oneA = sceneA();
        Scene fiveB = sceneB(false);
        oneA.poly(0, { { 400, 0, LOW }, { 450, 0, LOW }, { 450, 15, LOW }, { 400, 15, LOW } });
        for (long long w = 400; w < 450; w += 10)
            fiveB.poly(0, { { w, -15, LOW }, { w + 10, -15, LOW }, { w + 10, 0, LOW }, { w, 0, LOW } });
        std::vector<std::uint8_t> dA;
        std::vector<std::uint8_t> dB;
        expect(build(oneA, params(false), dA, error) && build(fiveB, params(false), dB, error),
               "the tiles with five polygons across one build: " + error);
        MeshTiles::TilesCheck const c = MeshTiles::checkTiles({ { &oneA.st, &dA }, { &fiveB.st, &dB } }, params(false));
        expect(c.Ok() && c.lost == 0 && c.fourLinks == 1 && c.fourLinksYards > 0.6 && c.fourLinksYards < 0.7 &&
                   c.joined == 9,
               "five polygons across one edge: four linked, at Detour's limit: " + c.Json());
    }
    {
        Scene upperA = sceneA();
        Scene upperB = sceneB(false);
        for (long long k : { LOW, LOW + 14 })
        {
            upperA.poly(0, { { 300, 0, k }, { 330, 0, k }, { 330, 15, k }, { 300, 15, k } });
            upperB.poly(0, { { 300, -15, k }, { 330, -15, k }, { 330, 0, k }, { 300, 0, k } });
        }
        std::vector<std::uint8_t> dA;
        std::vector<std::uint8_t> dB;
        expect(build(upperA, params(false), dA, error) && build(upperB, params(false), dB, error),
               "the tiles with floors 14 cells apart build: " + error);
        MeshTiles::TilesCheck const c = MeshTiles::checkTiles({ { &upperA.st, &dA }, { &upperB.st, &dB } },
                                                              params(false));
        expect(c.Ok() && c.stacked == 0 && c.joined == 8 && c.walls == 0,
               "floors 14 cells apart: each joined to its own alone, none to the other (stacked): " + c.Json());
    }
    {
        // the largest decoding error along world x (tile XX 48) and world y (tile YY 29), found as buildTile decodes
        Scene distant(29);
        float const cs = CELL * 0.5f;
        float const bmaxX = float(32 - 29) * TILE;
        float const bminX = bmaxX - TILE;
        float const bminZ = float(32 - 48) * TILE - TILE;
        auto decodeError = [cs](double world, float bmin)
        {
            float const w = float(world);
            long long const iv = std::llround((double(w) - double(bmin)) / double(cs));
            return std::fabs(double(bmin + float(iv) * cs) - double(w));
        };
        std::pair<double, long long> worstX = { 0.0, 0 };
        std::pair<double, long long> worstY = { 0.0, 0 };
        for (long long w = 0; w + 10 <= 8000; ++w)
            worstX = std::max(worstX, std::make_pair(decodeError(double(GX0 + w) * CS, bminZ), w));
        for (long long u = 0; u + 10 <= 8000; ++u)
            worstY = std::max(worstY, std::make_pair(decodeError(double(2 * 8000 + u) * CS, bminX), 2 * 8000 + u));
        double const off = std::hypot(worstX.first, worstY.first);
        expect(off > MeshTiles::GRID_TOLERANCE, "a point beyond world 8192 decodes more than 0.001 yd off: " +
                                                    std::to_string(off));
        long long const w = worstX.second;
        long long const gy = worstY.second;
        distant.poly(distant.piece(1), { { w, gy, LOW }, { w + 10, gy, LOW }, { w + 10, gy + 10, LOW } });
        std::vector<std::uint8_t> data;
        MeshTiles::TileReport r;
        bool const built = build(distant, params(false), data, error, &r);
        expect(built && r.gridError > MeshTiles::GRID_TOLERANCE,
               "a point decoded one float step off on an axis is on the grid: " + error + " " + r.Json());
        if (built)
        {
            MeshTiles::TilesCheck const c = MeshTiles::checkTiles({ { &distant.st, &data } }, params(false));
            expect(c.Ok() && c.gridError > MeshTiles::GRID_TOLERANCE, "and its corners read back: " + c.Json());
        }
    }

    std::printf("mesh-tiles: %d passed, %d failed\n", passed, failed);
    return failed ? 1 : 0;
}
