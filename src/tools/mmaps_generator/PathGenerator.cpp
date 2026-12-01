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

#include "Config.h"
#include "MapBuilder.h"
#include "MeshClasses.h"
#include "MeshPieces.h"
#include "MeshPoints.h"
#include "MeshPolygons.h"
#include "MeshTriangles.h"
#include "PathCommon.h"
#include "Timer.h"
#include "Util.h"
#include <boost/filesystem.hpp>
#include <sstream>
#include <utility>
#include <vector>
#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <psapi.h>
#pragma comment(lib, "psapi.lib")
#endif

using namespace MMAP;

bool checkDirectories(std::string const& dataDirPath)
{
    std::vector<std::string> dirFiles;

    if (getDirContents(dirFiles, (std::filesystem::path(dataDirPath) / "maps").string()) == LISTFILE_DIRECTORY_NOT_FOUND || dirFiles.empty())
    {
        printf("'maps' directory is empty or does not exist\n");
        return false;
    }

    dirFiles.clear();
    if (getDirContents(dirFiles, (std::filesystem::path(dataDirPath) / "vmaps").string(), "*.vmtree") == LISTFILE_DIRECTORY_NOT_FOUND || dirFiles.empty())
    {
        printf("'vmaps' directory is empty or does not exist\n");
        return false;
    }

    dirFiles.clear();
    if (getDirContents(dirFiles, (std::filesystem::path(dataDirPath) / "mmaps").string()) == LISTFILE_DIRECTORY_NOT_FOUND)
        return boost::filesystem::create_directory((std::filesystem::path(dataDirPath) / "mmaps").string());

    return true;
}

bool handleArgs(int argc, char** argv,
                std::string& configFilePath,
                bool& silent,
                char*& vessels,
                char*& stage,
                char*& out,
                char*& tiles,
                char*& trace,
                char*& dataset,
                double& borderDistance,
                double& heightTolerance,
                int& cornerCap,
                std::vector<std::pair<std::string, std::string>>& stageOptions)
{
    bool hasCustomConfigPath = false;
    char* param = nullptr;
    for (int i = 1; i < argc; ++i)
    {
        if (strcmp(argv[i], "--config") == 0)
        {
            param = argv[++i];
            if (!param)
                return false;

            hasCustomConfigPath = true;
            configFilePath = param;
        }
        else if (strcmp(argv[i], "--vessels") == 0)
        {
            param = argv[++i];
            if (!param)
                return false;
            vessels = param;
        }
        else if (strcmp(argv[i], "--silent") == 0)
        {
            silent = true;
        }
        else if (strcmp(argv[i], "--stage") == 0 || strcmp(argv[i], "--out") == 0 || strcmp(argv[i], "--tiles") == 0 ||
                 strcmp(argv[i], "--trace") == 0 || strcmp(argv[i], "--dataset") == 0)
        {
            char*& to = argv[i][2] == 's'   ? stage
                        : argv[i][2] == 'o' ? out
                        : argv[i][2] == 'd' ? dataset
                        : argv[i][4] == 'l' ? tiles
                                            : trace;
            param = argv[++i];
            if (!param)
                return false;
            to = param;
        }
        else if (strcmp(argv[i], "--border-distance") == 0 || strcmp(argv[i], "--height-tolerance") == 0)
        {
            param = argv[++i];
            if (!param)
                return false;
            double const yards = atof(param);
            if (!(yards > 0.0))
            {
                printf("%s takes yards above 0.\n", argv[i - 1]);
                return false;
            }
            (argv[i - 1][2] == 'b' ? borderDistance : heightTolerance) = yards;
        }
        else if (strcmp(argv[i], "--in") == 0 || strcmp(argv[i], "--snap") == 0 || strcmp(argv[i], "--gap") == 0 ||
                 strcmp(argv[i], "--step") == 0 || strcmp(argv[i], "--margin") == 0 ||
                 strcmp(argv[i], "--real-area") == 0 || strcmp(argv[i], "--straighten") == 0 ||
                 strcmp(argv[i], "--straighten-steep") == 0 || strcmp(argv[i], "--steep") == 0)
        {
            param = argv[++i];
            if (!param)
                return false;
            stageOptions.emplace_back(argv[i - 1] + 2, param);
        }
        else if (strcmp(argv[i], "--corner-cap") == 0)
        {
            param = argv[++i];
            if (!param)
                return false;
            cornerCap = atoi(param);
            if (cornerCap != 0 && (cornerCap < 3 || cornerCap > MMAP::MeshPolygons::MAX_CORNERS))
            {
                printf("--corner-cap takes 0 (none) or 3 to %d corners.\n", MMAP::MeshPolygons::MAX_CORNERS);
                return false;
            }
        }
        else
        {
            printf("unknown argument %s\n", argv[i]);
            return false;
        }
    }

    // the map-tile build by Recast is gone (pathing PA124b): a map's tiles come from the stages, vessels from
    // --vessels
    if (!stage && !vessels)
    {
        printf("The map-tile build is gone (pathing PA124b): build a map's tiles with --stage borders, points, "
               "triangles, polygons and tiles; --vessels builds the vessels.\n");
        return false;
    }

    // --stage borders writes stage 1 of the staged build for the tiles of its list (stage file names) into
    // <out>/borders, --stage points stage 2 from <out>/borders into <out>/points, --stage triangles stage 3 from
    // <out>/points and the heights in <out>/borders into <out>/triangles, --stage polygons stage 4 from
    // <out>/triangles and the heights into <out>/polygons, --stage tiles the Detour tiles from <out>/polygons into
    // <dataset>/mmaps at the origin of the dataset's <map>.mmap: no other mode beside them. --stage faces writes
    // each listed tile's face file (pathing PA140: every source triangle with its origin and class by slope) into
    // <out>/faces from the map data, as stage 1 loads it. --stage classes writes each listed tile's classes by
    // surroundings (pathing PA142: the rules step and hillside) into <out>/classes from the face files in
    // <out>/faces of the tile and of the tiles round it: no map data and no configuration. --stage pieces writes
    // each listed tile's pieces (pathing PA143: the walkable faces merged) into <out>/pieces from the face and
    // classes files of the tile and the tiles round it; --stage triangles --in pieces triangulates them.
    // --trace x,y prints the front half's spans of that world column (borders); --border-distance and
    // --height-tolerance are stage 2's tolerances in yards, --height-tolerance also stage 3's and 4's (default: the
    // stage before's); --corner-cap is stage 4's most corners of a polygon (0: none; default: the cap PA124a chose).
    bool const borders = stage && strcmp(stage, "borders") == 0;
    bool const points = stage && strcmp(stage, "points") == 0;
    bool const triangles = stage && strcmp(stage, "triangles") == 0;
    bool const polygons = stage && strcmp(stage, "polygons") == 0;
    bool const tileStage = stage && strcmp(stage, "tiles") == 0;
    bool const faces = stage && strcmp(stage, "faces") == 0;
    bool const classes = stage && strcmp(stage, "classes") == 0;
    bool const pieces = stage && strcmp(stage, "pieces") == 0;
    // --in is stage 3's (points or pieces), the others the pieces stage's
    bool stageOptionsFit = true;
    for (auto const& [name, value] : stageOptions)
        stageOptionsFit = stageOptionsFit && (name == "in" ? triangles && (value == "points" || value == "pieces")
                                                           : pieces);
    if ((stage && ((!borders && !points && !triangles && !polygons && !tileStage && !faces && !classes && !pieces) ||
                   !out || !tiles || vessels)) ||
        !stageOptionsFit ||
        (trace && !borders) || (!dataset != !tileStage) || (borderDistance > 0.0 && !points) ||
        (heightTolerance > 0.0 && !points && !triangles && !polygons) || (cornerCap >= 0 && !polygons))
    {
        printf("--stage borders takes --out <folder>, --tiles <MMMXXYY,...> and --trace <x,y>, --stage points "
               "--out, --tiles, --border-distance <yd> and --height-tolerance <yd>, --stage triangles --out, --tiles "
               "and --height-tolerance <yd>, --stage polygons --out, --tiles, --height-tolerance <yd> and "
               "--corner-cap <corners>, --stage tiles --out, --tiles and --dataset <data folder>, --stage faces --out "
               "and --tiles, --stage classes --out and --tiles, --stage pieces --out, --tiles, --snap, --gap, --step, "
               "--margin <yd>, --real-area <sq yd>, --straighten, --straighten-steep <yd> and --steep "
               "keep|floor|none; --stage triangles also --in points|pieces; no --vessels.\n");
        return false;
    }

    if (!hasCustomConfigPath)
    {
        FILE* f = fopen(configFilePath.c_str(), "r");
        if (!f)
        {
            auto execRelPath = std::filesystem::path(executableDirectoryPath())/configFilePath;
            f = fopen(execRelPath.string().c_str(), "r");
            if (!f)
            {
                printf("Failed to load configuration. Ensure that 'mmaps-config.yaml' exists in the current directory or specify its path using the --config option.'\n");
                return false;
            }
            configFilePath = execRelPath.string();
        }
        fclose(f);
    }

    return true;
}

// the process's peak working set so far, in MB (0 where it is not known)
double peakMegabytes()
{
#ifdef _WIN32
    PROCESS_MEMORY_COUNTERS counters;
    if (GetProcessMemoryInfo(GetCurrentProcess(), &counters, sizeof(counters)))
        return double(counters.PeakWorkingSetSize) / (1024.0 * 1024.0);
#endif
    return 0.0;
}

// "0004830,0004831": the stage's file names (map MMM, XX along world x, YY along world y) as the map and the
// generator's tile x (YY) and y (XX); false when a name is not one or the maps differ
bool stageTiles(char const* list, int& map, std::vector<std::pair<uint32, uint32>>& tiles)
{
    std::stringstream names(list);
    std::string name;
    while (std::getline(names, name, ','))
    {
        if (name.size() != 7 || name.find_first_not_of("0123456789") != std::string::npos)
            return false;
        int const m = std::stoi(name.substr(0, 3));
        if (map >= 0 && m != map)
            return false;
        map = m;
        tiles.emplace_back(uint32(std::stoi(name.substr(5, 2))), uint32(std::stoi(name.substr(3, 2))));
    }
    return !tiles.empty();
}

int finish(char const* message, int returnValue)
{
    printf("%s", message);
    getchar(); // Wait for user input
    return returnValue;
}

int main(int argc, char** argv)
{
    int mapnum = -1;
    bool silent = false;
    char* vessels = nullptr;
    std::string configFilePath = "mmaps-config.yaml";
    char* stage = nullptr;
    char* out = nullptr;
    char* tiles = nullptr;
    char* trace = nullptr;
    char* dataset = nullptr;
    double borderDistance = 0.0;
    double heightTolerance = 0.0;
    int cornerCap = -1;
    std::vector<std::pair<std::string, std::string>> stageOptions;
    bool validParam = handleArgs(argc, argv, configFilePath, silent, vessels, stage, out, tiles, trace, dataset,
                                 borderDistance, heightTolerance, cornerCap, stageOptions);
    std::vector<std::pair<uint32, uint32>> stageTileList;
    if (validParam && stage && !stageTiles(tiles, mapnum, stageTileList))
    {
        printf("--tiles takes stage file names of one map: MMMXXYY,MMMXXYY,...\n");
        validParam = false;
    }

    if (!validParam)
        return silent ? -1 : finish("You have specified invalid parameters", -1);

    // the classes stage reads the face files only: no map data and no configuration
    if (stage && strcmp(stage, "classes") == 0)
    {
        std::vector<std::pair<int, int>> names;
        for (auto const& [generatorX, generatorY] : stageTileList)
            names.emplace_back(int(generatorY), int(generatorX));
        return MMAP::MeshClasses::runStage(out, mapnum, names, MMAP::MeshClasses::Params(), peakMegabytes) ? 0 : 1;
    }

    // the pieces stage reads the face and classes files only (pathing PA143)
    if (stage && strcmp(stage, "pieces") == 0)
    {
        MMAP::MeshPieces::Params params;
        for (auto const& [name, value] : stageOptions)
        {
            std::string error;
            if (!MMAP::MeshPieces::setParam(params, name, value, error))
            {
                printf("%s\n", error.c_str());
                return 1;
            }
        }
        std::vector<std::pair<int, int>> names;
        for (auto const& [generatorX, generatorY] : stageTileList)
            names.emplace_back(int(generatorY), int(generatorX));
        return MMAP::MeshPieces::runStage(out, mapnum, names, params, peakMegabytes) ? 0 : 1;
    }

    // stage 2 reads stage 1's files only: no map data and no configuration
    if (stage && strcmp(stage, "points") == 0)
    {
        MMAP::MeshPoints::PointsParams params;
        if (borderDistance > 0.0)
            params.borderDistance = borderDistance;
        if (heightTolerance > 0.0)
            params.heightTolerance = heightTolerance;
        std::vector<std::pair<int, int>> names;
        for (auto const& [generatorX, generatorY] : stageTileList)
            names.emplace_back(int(generatorY), int(generatorX));
        return MMAP::MeshPoints::runStage(out, mapnum, names, params, peakMegabytes) ? 0 : 1;
    }

    // stage 3 reads stage 2's files and stage 1's heights only
    if (stage && strcmp(stage, "triangles") == 0)
    {
        MMAP::MeshTriangles::TrianglesParams params;
        params.heightTolerance = heightTolerance;
        for (auto const& [name, value] : stageOptions)
            if (name == "in")
                params.in = value;
        std::vector<std::pair<int, int>> names;
        for (auto const& [generatorX, generatorY] : stageTileList)
            names.emplace_back(int(generatorY), int(generatorX));
        return MMAP::MeshTriangles::runStage(out, mapnum, names, params, peakMegabytes) ? 0 : 1;
    }

    // stage 4 reads stage 3's files and stage 1's heights only
    if (stage && strcmp(stage, "polygons") == 0)
    {
        // the cap PA124a chose from the counts at COUNTED_CAPS (the hub's measurements/nav/pa124-polygons.md)
        constexpr int CHOSEN_CORNER_CAP = 8;
        MMAP::MeshPolygons::PolygonsParams params;
        params.heightTolerance = heightTolerance;
        params.cornerCap = cornerCap >= 0 ? cornerCap : CHOSEN_CORNER_CAP;
        std::vector<std::pair<int, int>> names;
        for (auto const& [generatorX, generatorY] : stageTileList)
            names.emplace_back(int(generatorY), int(generatorX));
        return MMAP::MeshPolygons::runStage(out, mapnum, names, params, peakMegabytes) ? 0 : 1;
    }

    auto config = Config::FromFile(configFilePath);
    if (!config)
        return silent ? -1 : finish("Failed to load configuration. Ensure that 'mmaps-config.yaml' exists in the current directory or specify its path using the --config option.", -1);

    MapBuilder builder(&config.value());

    // stage 5 reads stage 4's files, the configuration's links and the dataset's map navmesh
    if (stage && strcmp(stage, "tiles") == 0)
        return builder.buildTiles(uint32(mapnum), stageTileList, out, dataset, peakMegabytes) ? 0 : 1;

    if (!checkDirectories(config->DataDirPath()))
        return silent ? -3 : finish("Press ENTER to close...", -3);

    uint32 start = getMSTime();
    if (stage && strcmp(stage, "faces") == 0)
    {
        bool const built = builder.buildFaces(uint32(mapnum), stageTileList, out, peakMegabytes);
        if (!silent)
            printf("Finished. The faces were built in %s\n",
                   secsToTimeString(GetMSTimeDiffToNow(start) / 1000).c_str());
        return built ? 0 : 1;
    }

    if (stage)
    {
        bool const built = builder.buildBorders(uint32(mapnum), stageTileList, out, peakMegabytes, trace ? trace : "");
        if (!silent)
            printf("Finished. The borders were built in %s\n",
                   secsToTimeString(GetMSTimeDiffToNow(start) / 1000).c_str());
        return built ? 0 : 1;
    }

    builder.buildVessels(vessels);
    if (!silent)
        printf("Finished. The vessels were built in %s\n", secsToTimeString(GetMSTimeDiffToNow(start) / 1000).c_str());
    return 0;
}
