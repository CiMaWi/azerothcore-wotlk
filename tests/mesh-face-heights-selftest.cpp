/*
 * Copyright (C) 2016+     AzerothCore <www.azerothcore.org>, released under GNU
 * GPL v2 license, you may redistribute it and/or modify it under version 2 of
 * the License, or (at your option), any later version.
 */

// Offline selftest of stage 3 on pieces measured against faces (pathing PA145
// part b, src/tools/mmaps_generator/MeshFaceHeights.h). Written before the
// stage. It writes a set of its own (a face file, its classes and a pieces
// stage of one map tile) into a temporary folder, runs --stage triangles
// --in pieces through MeshTriangles::runStage and judges the triangles at
// the corners of the faces each piece stands on (the places), from the
// scene's own geometry:
//   1. a tilted plane: no inner point, every place on its triangle;
//   2. a hill: inner points within a band, every place within the tolerance;
//   3. a stair whose riser is higher than the tolerance: both floors followed
//      (a place at the riser may lie at either height), not one mean ramp;
//   4. a bridged gap without faces: no point in it, its triangles counted
//      (no face within reach);
//   5. a floor over the piece that it does not reach: no height from it;
//   6. a piece whose border lies off its faces (unseeded): counted, its
//      places judged against every face under it;
// and the same bytes from a second run (the header's run field aside).
// Part c (stage 4 on the same set, no heights file): the polygons stage runs
// and its checks pass, merges (fewer polygons than triangles on the plane and
// the hill), is judged against the faces by checkPolygonFloor on the file
// alone, which fails a corner raised 3 yd, and gives the same bytes twice.
#include "MeshClasses.h"
#include "MeshFaceHeights.h"
#include "MeshFaces.h"
#include "MeshPolygons.h"
#include "MeshStage.h"
#include "MeshTriangles.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <string>
#include <vector>

using namespace MMAP;
using MeshStage::Stage;

namespace
{
    int passed = 0;
    int failed = 0;

    void check(bool ok, std::string const& what)
    {
        if (ok)
        {
            ++passed;
            return;
        }
        ++failed;
        std::cout << "FAIL " << what << "\n";
    }

    constexpr int MAP = 0;
    constexpr int TILE_X = 48; // x from -9066.67 to -8533.33
    constexpr int TILE_Y = 30; // y from 533.33 to 1066.67
    constexpr double TOLERANCE = 0.5;

    using Height = std::function<double(double x, double y)>; // scene coordinates from its origin

    struct Probe
    {
        float x;
        float y;
        std::vector<double> heights;
    };

    struct Scene
    {
        std::string name;
        double ox;
        double oy;
        std::uint32_t piece;
        std::vector<Probe> probes;  // the corners of the piece's own faces
        std::vector<float> outline; // x, y per loop point (world)
    };

    struct Built
    {
        MeshFaces::FaceFile faces;
        Stage pieces;
        std::vector<Scene> scenes;
    };

    void addFace(Built& b, float const* p, float const* q, float const* r, std::uint8_t cls)
    {
        std::uint32_t const first = static_cast<std::uint32_t>(b.faces.points.size() / 3);
        for (float const* v : { p, q, r })
            b.faces.points.insert(b.faces.points.end(), { v[0], v[1], v[2] });
        b.faces.tris.insert(b.faces.tris.end(), { first, first + 1, first + 2 });
        b.faces.origin.push_back(MeshFaces::ORIGIN_TERRAIN);
        b.faces.surface.push_back(0);
        b.faces.cls.push_back(cls);
        b.faces.rule.push_back(MeshFaces::RULE_SLOPE);
        b.faces.flags.push_back(0);
        b.faces.mark.push_back(MeshFaces::NO_MARK);
        b.faces.owner.push_back(MeshFaces::terrainOwner(TILE_X, TILE_Y));
        b.faces.group.push_back(0);
        b.faces.index.push_back(static_cast<std::uint32_t>(b.faces.origin.size() - 1));
        b.faces.neighbour.insert(b.faces.neighbour.end(),
                                 { MeshFaces::EDGE_OPEN, MeshFaces::EDGE_OPEN, MeshFaces::EDGE_OPEN });
    }

    // faces over the scene's x0..x1, y0..y1 in cells of `step` (two a cell, counter-clockwise seen from above);
    // `probe`: their corners are places of the scene's piece
    void grid(Built& b, Scene& s, double x0, double y0, double x1, double y1, double step, Height const& z,
              std::uint8_t cls, bool probe)
    {
        int const nx = static_cast<int>(std::lround((x1 - x0) / step));
        int const ny = static_cast<int>(std::lround((y1 - y0) / step));
        auto at = [&](int i, int j, float* v)
        {
            double const x = x0 + i * step;
            double const y = y0 + j * step;
            v[0] = static_cast<float>(s.ox + x);
            v[1] = static_cast<float>(s.oy + y);
            v[2] = static_cast<float>(z(x, y));
        };
        for (int i = 0; i < nx; ++i)
        {
            for (int j = 0; j < ny; ++j)
            {
                float p00[3], p10[3], p11[3], p01[3];
                at(i, j, p00);
                at(i + 1, j, p10);
                at(i + 1, j + 1, p11);
                at(i, j + 1, p01);
                addFace(b, p00, p10, p11, cls);
                addFace(b, p00, p11, p01, cls);
            }
        }
        if (!probe)
            return;
        for (int i = 0; i <= nx; ++i)
        {
            for (int j = 0; j <= ny; ++j)
            {
                float v[3];
                at(i, j, v);
                auto same = std::find_if(s.probes.begin(), s.probes.end(),
                                         [&](Probe const& o) { return o.x == v[0] && o.y == v[1]; });
                if (same != s.probes.end())
                    same->heights.push_back(v[2]);
                else
                    s.probes.push_back({ v[0], v[1], { static_cast<double>(v[2]) } });
            }
        }
    }

    // the piece: a rectangle (scene coordinates) with points at the given x along its two long sides and every `step`
    // along the short ones, heights from z
    void piece(Built& b, Scene& s, std::vector<double> const& xs, double y0, double y1, double step, Height const& z)
    {
        std::vector<std::pair<double, double>> loop;
        for (double x : xs)
            loop.push_back({ x, y0 });
        int const ny = static_cast<int>(std::lround((y1 - y0) / step));
        for (int j = 1; j < ny; ++j)
            loop.push_back({ xs.back(), y0 + j * step });
        for (auto it = xs.rbegin(); it != xs.rend(); ++it)
            loop.push_back({ *it, y1 });
        for (int j = ny - 1; j > 0; --j)
            loop.push_back({ xs.front(), y0 + j * step });
        MeshStage::Piece p;
        p.area = 1;
        p.loops.emplace_back();
        for (auto const& [x, y] : loop)
        {
            p.loops[0].push_back(static_cast<std::uint32_t>(b.pieces.flags.size()));
            b.pieces.points.insert(b.pieces.points.end(), { static_cast<float>(s.ox + x), static_cast<float>(s.oy + y),
                                                            static_cast<float>(z(x, y)) });
            b.pieces.flags.push_back(0);
            s.outline.insert(s.outline.end(), { static_cast<float>(s.ox + x), static_cast<float>(s.oy + y) });
        }
        s.piece = static_cast<std::uint32_t>(b.pieces.pieces.size());
        b.pieces.pieces.push_back(std::move(p));
    }

    std::vector<double> steps(double x0, double x1, double step)
    {
        std::vector<double> xs;
        for (int i = 0; x0 + i * step <= x1 + 1e-9; ++i)
            xs.push_back(x0 + i * step);
        return xs;
    }

    Built scenes()
    {
        Built b;
        b.faces.map = MAP;
        b.faces.tileX = TILE_X;
        b.faces.tileY = TILE_Y;
        b.pieces.map = MAP;
        b.pieces.tileX = TILE_X;
        b.pieces.tileY = TILE_Y;
        b.pieces.stage = "pieces";
        auto scene = [&b](std::string const& name, double ox, double oy) -> Scene&
        {
            b.scenes.push_back({ name, ox, oy, 0, {}, {} });
            return b.scenes.back();
        };
        {
            Scene& s = scene("plane", -9000.0, 600.0);
            Height const z = [](double x, double y) { return 50.0 + 0.3 * x + 0.1 * y; };
            grid(b, s, 0, 0, 40, 40, 2, z, MeshFaces::CLASS_FLOOR, true);
            piece(b, s, steps(0, 40, 4), 0, 40, 4, z);
        }
        {
            Scene& s = scene("hill", -8900.0, 600.0);
            Height const z = [](double x, double y)
            { return 50.0 + 6.0 * std::exp(-((x - 20) * (x - 20) + (y - 20) * (y - 20)) / 60.0); };
            grid(b, s, 0, 0, 40, 40, 2, z, MeshFaces::CLASS_FLOOR, true);
            piece(b, s, steps(0, 40, 2), 0, 40, 2, z);
        }
        {
            Scene& s = scene("stair", -8800.0, 600.0);
            Height const z = [](double x, double) { return x < 20.0 ? 50.0 : 51.0; };
            grid(b, s, 0, 0, 20, 20, 2, [](double, double) { return 50.0; }, MeshFaces::CLASS_FLOOR, true);
            grid(b, s, 20, 0, 40, 20, 2, [](double, double) { return 51.0; }, MeshFaces::CLASS_FLOOR, true);
            piece(b, s, { 0, 19.9, 20.1, 40 }, 0, 20, 4, z);
        }
        {
            Scene& s = scene("gap", -8700.0, 600.0);
            Height const z = [](double x, double) { return x < 15.0 ? 50.0 : 50.3; };
            grid(b, s, 0, 0, 12, 24, 2, z, MeshFaces::CLASS_FLOOR, true);
            grid(b, s, 18, 0, 30, 24, 2, z, MeshFaces::CLASS_FLOOR, true);
            piece(b, s, steps(0, 30, 3), 0, 24, 3, z);
        }
        {
            Scene& s = scene("platform", -8600.0, 600.0);
            Height const z = [](double x, double y)
            { return 50.0 + 3.0 * std::exp(-((x - 15) * (x - 15) + (y - 15) * (y - 15)) / 40.0); };
            grid(b, s, 0, 0, 30, 30, 2, z, MeshFaces::CLASS_FLOOR, true);
            grid(b, s, 10, 10, 20, 20, 5, [](double, double) { return 56.0; }, MeshFaces::CLASS_FLOOR, false);
            piece(b, s, steps(0, 30, 3), 0, 30, 3, z);
        }
        {
            Scene& s = scene("unseeded", -9000.0, 700.0);
            Height const z = [](double, double) { return 50.0; };
            grid(b, s, 0, 0, 20, 20, 2, z, MeshFaces::CLASS_FLOOR, true);
            piece(b, s, steps(0, 20, 4), 0, 20, 4, [](double, double) { return 51.0; });
        }
        return b;
    }

    bool writeBytes(std::string const& path, std::vector<std::uint8_t> const& bytes)
    {
        std::ofstream out(path, std::ios::binary);
        out.write(reinterpret_cast<char const*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
        return static_cast<bool>(out);
    }

    bool writeSet(Built const& b, std::string const& set)
    {
        std::error_code ec;
        std::filesystem::remove_all(set, ec);
        for (char const* sub : { "faces", "classes", "pieces" })
            std::filesystem::create_directories(set + "/" + sub, ec);
        std::string error;
        if (!MeshFaces::writeFile(set + "/faces/" + MeshFaces::fileName(MAP, TILE_X, TILE_Y), b.faces, error))
        {
            std::cout << "faces: " << error << "\n";
            return false;
        }
        MeshClasses::Classes c;
        c.map = MAP;
        c.tileX = TILE_X;
        c.tileY = TILE_Y;
        c.faceHash = MeshClasses::faceHash(b.faces);
        c.fields = ",\"params\":{\"step\":1.07,\"gap\":0.3}";
        c.cls = b.faces.cls;
        c.rcls = b.faces.cls;
        c.rule.assign(b.faces.Faces(), MeshClasses::RULE_UNCHANGED);
        c.mark.assign(b.faces.Faces(), MeshFaces::NO_MARK);
        c.patch.assign(b.faces.Faces(), MeshClasses::NO_PATCH);
        std::vector<std::uint8_t> bytes;
        if (!MeshClasses::serialize(c, bytes, error) ||
            !writeBytes(set + "/classes/" + MeshClasses::fileName(MAP, TILE_X, TILE_Y), bytes))
        {
            std::cout << "classes: " << error << "\n";
            return false;
        }
        if (!MeshStage::writeFile(set + "/pieces/" + MeshStage::fileName(MAP, TILE_X, TILE_Y), b.pieces, error))
        {
            std::cout << "pieces: " << error << "\n";
            return false;
        }
        return true;
    }

    double number(std::string const* field, std::string const& name)
    {
        if (!field)
            return -1.0;
        std::size_t const at = field->find("\"" + name + "\":");
        return at == std::string::npos ? -1.0 : std::atof(field->c_str() + at + name.size() + 3);
    }

    double segmentDistance(float const* p, float const* a, float const* b)
    {
        double const dx = b[0] - a[0];
        double const dy = b[1] - a[1];
        double const len = dx * dx + dy * dy;
        double t = len > 0.0 ? ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / len : 0.0;
        t = std::clamp(t, 0.0, 1.0);
        return std::hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy);
    }

    void judge(Built const& b, Stage const& out)
    {
        std::size_t const before = b.pieces.flags.size();
        for (Scene const& s : b.scenes)
        {
            std::vector<std::uint32_t> tris;
            std::size_t inner = 0;
            std::vector<std::uint8_t> seen(out.flags.size(), 0);
            for (std::size_t k = 0; k < out.triPiece.size(); ++k)
            {
                if (out.triPiece[k] != s.piece)
                    continue;
                for (int e = 0; e < 3; ++e)
                {
                    std::uint32_t const i = out.tris[k * 3 + e];
                    tris.push_back(i);
                    if (i >= before && !seen[i])
                    {
                        seen[i] = 1;
                        ++inner;
                    }
                }
            }
            double worst = 0.0;
            std::size_t judged = 0;
            std::size_t uncovered = 0;
            std::size_t n = s.outline.size() / 2;
            for (Probe const& pr : s.probes)
            {
                float const place[2] = { pr.x, pr.y };
                double border = 1e300;
                for (std::size_t k = 0; k < n; ++k)
                    border = std::min(border, segmentDistance(place, &s.outline[k * 2], &s.outline[(k + 1) % n * 2]));
                if (border < 0.06)
                    continue;
                bool covered = false;
                for (std::size_t k = 0; k + 2 < tris.size() && !covered; k += 3)
                {
                    float const* a = &out.points[tris[k] * 3ull];
                    float const* c = &out.points[tris[k + 1] * 3ull];
                    float const* d = &out.points[tris[k + 2] * 3ull];
                    if (MeshStage::orient2d(a, c, place) < 0 || MeshStage::orient2d(c, d, place) < 0 ||
                        MeshStage::orient2d(d, a, place) < 0)
                        continue;
                    covered = true;
                    double const surface = MeshTriangles::surfaceAt(a, c, d, place);
                    double error = 1e300;
                    for (double h : pr.heights)
                        error = std::min(error, std::fabs(surface - h));
                    worst = std::max(worst, error);
                    ++judged;
                }
                uncovered += covered ? 0 : 1;
            }
            check(judged > 0 && uncovered == 0,
                  s.name + ": places judged " + std::to_string(judged) + ", not covered " + std::to_string(uncovered));
            check(worst <= TOLERANCE + 1e-4, s.name + ": the worst place lies " + std::to_string(worst) + " yd off");
            if (s.name == "plane")
                check(inner == 0, "plane: " + std::to_string(inner) + " inner points, none needed");
            if (s.name == "hill")
                check(inner >= 3 && inner <= 120, "hill: " + std::to_string(inner) + " inner points, not 3 to 120");
            if (s.name == "stair")
            {
                // both floors kept: every inner point at one floor's own height, none at a mean of the two
                std::size_t off = 0;
                for (std::size_t i = before; i < out.flags.size(); ++i)
                {
                    if (!seen[i])
                        continue;
                    double const z = out.points[i * 3 + 2];
                    off += std::fabs(z - 50.0) > 1e-4 && std::fabs(z - 51.0) > 1e-4;
                }
                check(inner > 0 && off == 0, "stair: " + std::to_string(inner) + " inner points, " +
                                                 std::to_string(off) + " of them at neither floor's height");
            }
            if (s.name == "gap" || s.name == "platform")
            {
                std::size_t wrong = 0;
                for (std::size_t i = before; i < out.flags.size(); ++i)
                {
                    if (!seen[i])
                        continue;
                    double const x = out.points[i * 3] - s.ox;
                    double const z = out.points[i * 3 + 2];
                    wrong += s.name == "gap" ? (x > 12.05 && x < 17.95) : (z > 54.0);
                }
                check(wrong == 0,
                      s.name + ": " + std::to_string(wrong) + " inner points in the gap or on the floor above");
            }
        }
        std::string const* faces = MeshStage::field(out, "faces");
        check(number(faces, "unseeded") == 1.0,
              "unseeded pieces counted: " + std::to_string(number(faces, "unseeded")));
        check(number(faces, "noFace") >= 1.0,
              "triangles over the gap counted: " + std::to_string(number(faces, "noFace")));
    }

    // the stage's bytes without the header's seconds (run, and the polygons' caps)
    std::vector<std::uint8_t> bytesOf(Stage st)
    {
        st.fields.erase(std::remove_if(st.fields.begin(), st.fields.end(),
                                       [](auto const& f) { return f.first == "run" || f.first == "caps"; }),
                        st.fields.end());
        std::vector<std::uint8_t> bytes;
        std::string error;
        MeshStage::serialize(st, bytes, error);
        return bytes;
    }

    // stage 4 of the same set: the polygons from the triangles file, the faces read again, no heights file
    void polygons(Built const& b, std::string const& set, std::vector<std::pair<int, int>> const& tiles,
                  Stage const& tris)
    {
        std::string const name = MeshStage::fileName(MAP, TILE_X, TILE_Y);
        MeshPolygons::PolygonsParams pp;
        check(MeshPolygons::runStage(set, MAP, tiles, pp, nullptr), "the polygons stage runs and its checks pass");
        Stage polys;
        std::string error;
        if (!MeshStage::readFile(set + "/polygons/" + name, polys, error))
        {
            check(false, "the polygons file is read: " + error);
            return;
        }
        std::string const* faces = MeshStage::field(polys, "faces");
        check(faces && number(faces, "unseeded") == 1.0, "polygons: the faces field names the unseeded piece");
        for (Scene const& s : b.scenes)
        {
            std::size_t polygonsOf = 0;
            std::size_t trianglesOf = 0;
            for (MeshStage::Poly const& poly : polys.polys)
                polygonsOf += poly.piece == s.piece;
            for (std::uint32_t const p : tris.triPiece)
                trianglesOf += p == s.piece;
            check(polygonsOf > 0, s.name + ": polygons exist");
            if (s.name == "plane" || s.name == "hill")
                check(polygonsOf * 2 <= trianglesOf, s.name + ": " + std::to_string(polygonsOf) + " polygons of " +
                                                         std::to_string(trianglesOf) + " triangles, not merged");
        }
        // the polygons judged against the faces from the file alone
        std::vector<MeshFaceHeights::Tile> files;
        MeshFaceHeights::Cover cover;
        MeshTriangles::FloorCheck floor;
        bool const loaded = MeshFaceHeights::load(set, MAP, TILE_X, TILE_Y, files, error);
        check(loaded, "polygons: the faces load: " + error);
        if (!loaded)
            return;
        check(MeshPolygons::checkPolygonFloor(polys, files, TOLERANCE, floor, cover, error) && floor.Ok(),
              "polygons: checkPolygonFloor on faces passes: " + error + floor.first);
        Stage bad = polys;
        std::uint32_t const at = bad.pieces[b.scenes[1].piece].loops[0][4];
        bad.points[at * 3ull + 2] += 3.0f;
        MeshTriangles::FloorCheck mutant;
        check(MeshPolygons::checkPolygonFloor(bad, files, TOLERANCE, mutant, cover, error) && !mutant.Ok(),
              "polygons: a corner raised 3 yd fails checkPolygonFloor");
        Stage again;
        bool const twice = MeshPolygons::runStage(set, MAP, tiles, pp, nullptr) &&
                           MeshStage::readFile(set + "/polygons/" + name, again, error);
        check(twice && bytesOf(polys) == bytesOf(again), "polygons: a second run gives the same bytes");
    }
} // namespace

int main()
{
    std::string const set = (std::filesystem::temp_directory_path() / "mesh-face-heights-selftest").generic_string();
    Built const b = scenes();
    bool const written = writeSet(b, set);
    check(written, "the set is written");
    if (!written)
    {
        std::cout << "mesh-face-heights: " << passed << " passed, " << failed << " failed\n";
        return 1;
    }
    MeshTriangles::TrianglesParams tp;
    tp.in = "pieces";
    std::vector<std::pair<int, int>> const tiles = { { TILE_X, TILE_Y } };
    std::string const name = MeshStage::fileName(MAP, TILE_X, TILE_Y);
    bool const ran = MeshTriangles::runStage(set, MAP, tiles, tp, nullptr);
    check(ran, "the triangles stage runs and its checks pass");
    Stage first;
    std::string error;
    bool const read = MeshStage::readFile(set + "/triangles/" + name, first, error);
    check(read, "the triangles file is read: " + error);
    if (read)
    {
        judge(b, first);
        Stage again;
        bool const twice = MeshTriangles::runStage(set, MAP, tiles, tp, nullptr) &&
                           MeshStage::readFile(set + "/triangles/" + name, again, error);
        check(twice && bytesOf(first) == bytesOf(again), "a second run gives the same bytes");
        polygons(b, set, tiles, first);
    }
    std::error_code ec;
    std::filesystem::remove_all(set, ec);
    std::cout << "mesh-face-heights: " << passed << " passed, " << failed << " failed\n";
    return failed ? 1 : 0;
}
