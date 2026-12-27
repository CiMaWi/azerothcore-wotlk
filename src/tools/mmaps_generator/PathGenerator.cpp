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
                char*& stage,
                char*& out,
                char*& tiles)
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
        else if (strcmp(argv[i], "--silent") == 0)
        {
            silent = true;
        }
        else if (strcmp(argv[i], "--stage") == 0 || strcmp(argv[i], "--out") == 0 || strcmp(argv[i], "--tiles") == 0)
        {
            char*& to = argv[i][2] == 's' ? stage : argv[i][2] == 'o' ? out : tiles;
            param = argv[++i];
            if (!param)
                return false;
            to = param;
        }
        else
        {
            printf("unknown argument %s\n", argv[i]);
            return false;
        }
    }

    // --stage faces writes each listed tile's face file (pathing PA140: every source triangle with its origin and class
    // by slope) into <out>/faces from the map data; --stage classes writes each listed tile's classes by surroundings
    // (pathing PA142: the rules step and hillside) into <out>/classes from the face files in <out>/faces of the tile
    // and of the tiles round it: no map data and no configuration. --tiles takes stage file names (MMMXXYY,...).
    if (!stage || (strcmp(stage, "faces") != 0 && strcmp(stage, "classes") != 0) || !out || !tiles)
    {
        printf("--stage faces and --stage classes take --out <folder> and --tiles <MMMXXYY,...>; the map's tiles are "
               "merged by the hub's tools.\n");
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
    std::string configFilePath = "mmaps-config.yaml";
    char* stage = nullptr;
    char* out = nullptr;
    char* tiles = nullptr;
    bool validParam = handleArgs(argc, argv, configFilePath, silent, stage, out, tiles);
    std::vector<std::pair<uint32, uint32>> stageTileList;
    if (validParam && !stageTiles(tiles, mapnum, stageTileList))
    {
        printf("--tiles takes stage file names of one map: MMMXXYY,MMMXXYY,...\n");
        validParam = false;
    }

    if (!validParam)
        return silent ? -1 : finish("You have specified invalid parameters", -1);

    // the classes stage reads the face files only: no map data and no configuration
    if (strcmp(stage, "classes") == 0)
    {
        std::vector<std::pair<int, int>> names;
        for (auto const& [generatorX, generatorY] : stageTileList)
            names.emplace_back(int(generatorY), int(generatorX));
        return MMAP::MeshClasses::runStage(out, mapnum, names, MMAP::MeshClasses::Params(), peakMegabytes) ? 0 : 1;
    }

    auto config = Config::FromFile(configFilePath);
    if (!config)
        return silent ? -1 : finish("Failed to load configuration. Ensure that 'mmaps-config.yaml' exists in the current directory or specify its path using the --config option.", -1);

    MapBuilder builder(&config.value());

    if (!checkDirectories(config->DataDirPath()))
        return silent ? -3 : finish("Press ENTER to close...", -3);

    uint32 start = getMSTime();
    bool const built = builder.buildFaces(uint32(mapnum), stageTileList, out, peakMegabytes);
    if (!silent)
        printf("Finished. The faces were built in %s\n", secsToTimeString(GetMSTimeDiffToNow(start) / 1000).c_str());
    return built ? 0 : 1;
}
