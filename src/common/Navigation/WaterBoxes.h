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

#ifndef ACORE_WATERBOXES_H
#define ACORE_WATERBOXES_H

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <vector>

// The open water of a map as boxes: which of them touch, and for each how far air is and where it lies. The files are
// written by the hub's tools/nav/water-boxes.js, one a tile; the header of tools/nav/lib/water-file.js is the format's
// contract and defines cells, surface cells and air. Water in no box (a tile without a file, slivers the builder
// leaves out) is unknown here, not dry. Standard library only: the selftest compiles it without the core
// (tests/water-boxes-selftest.cpp).
namespace Acore::WaterBoxes
{
// No box: outside of all of them, or (Box::Toward) none to go to
inline constexpr std::uint32_t NONE = 0xffffffff;

// A place in the world, in yards
struct Point
{
    double X = 0.0;
    double Y = 0.0;
    double Z = 0.0;
};

using Cell = std::array<std::int32_t, 3>;

// [Min, Max) in cells. In a file they count inside its tile, in a Water over the whole map: cell 0 starts at world 0.
struct Box
{
    Cell Min{};
    Cell Max{};
    // The yards swum from the box's middle to a place to breathe; infinite where its water leads to none
    float Air = std::numeric_limits<float>::infinity();
    // The linked box that lies on the way to air; NONE where Air ends in the box itself or is infinite
    std::uint32_t Toward = NONE;
    // Two boxes join, over however many others, exactly when their pieces are equal. Set by Water::Make
    std::uint32_t Piece = 0;
    // The cells of the top layer with air over them, and the column (from Min) of the one nearest to the middle
    std::uint16_t Surface = 0;
    std::uint8_t AirX = 0;
    std::uint8_t AirY = 0;
};

enum class Answer : std::uint8_t
{
    Found,
    Blocked,  // the boxes do not join the two places, or lead to no air
    Deep,     // they do, but no way was found within the limit
    NoWater   // a place is in no box
};

// Points holds the places to swim to in turn, the start first; between two of them the line stays in the boxes
// (Water::IsClear). Empty, and Yards 0, unless the answer is Found.
struct Way
{
    Answer Is = Answer::NoWater;
    std::vector<Point> Points;
    double Yards = 0.0;
    // The boxes the search went through; 0 when the straight line did
    std::uint32_t Opened = 0;
};

// A door under water into a dry room: the water ends at a wall of air, and the floor goes on behind it
struct RoomDoor
{
    // In the room, one cell beside the water
    Point Room;
    // The last place in the water before it, in Box
    Point Wet;
    std::uint32_t Box = NONE;
};

// Where a swimmer under water can leave it: up to a place to breathe, or through a door into a dry room
struct Exit
{
    Point Place;
    // Swum from the start: the length of a real way, close to the shortest
    double Yards = 0.0;
    std::uint32_t Box = NONE;
    // Its number in Water::GetDoors, Place is that door's Wet; NONE for a place to breathe
    std::uint32_t Door = NONE;
};

// One tile's file. Box numbers (Toward, Links) count inside the file; the links of box i are Links[First[i]] up to
// Links[First[i + 1]].
struct TileFile
{
    std::uint32_t Map = 0;
    std::uint32_t TileX = 0;
    std::uint32_t TileY = 0;
    std::uint32_t Cells = 0;
    float Height = 0.0f;
    std::vector<Box> Boxes;
    std::vector<std::uint32_t> First;
    std::vector<std::uint32_t> Links;
};

// Nothing, and the fault's name with its place in refusal, when the bytes are no sound file. The boxes' geometry
// (overlaps, links against faces) is the builder's to check.
std::optional<TileFile> Read(std::span<std::uint8_t const> bytes, std::string& refusal);

// The folder's list of the doors into dry rooms, of all maps: a line of names, then a line for each door,
//   map  tile (MMMXXYY)  x  y  z  cells
// tab-separated: the middle of a dry cell that has water beside it (the hub's tools/nav/water-targets.js finds them).
// A folder without the file has no doors.
inline constexpr char const* DOOR_FILE = "doors.tsv";

// A map's places from that list. A line that is none is named in refusals.
std::vector<Point> ReadDoors(std::string const& text, std::uint32_t mapId, std::vector<std::string>& refusals);

// The boxes of a map, joined over the tiles' borders. Never changed once made, and no query keeps anything in it: any
// number of map threads may ask one object at once.
class Water
{
public:
    // The map's files of a folder. Null when it holds none that can be used; a file that cannot be used is left out
    // and named in refusals. A folder that is not there is no fault.
    static std::shared_ptr<Water const> Load(std::string const& folder, std::uint32_t mapId,
        std::vector<std::string>& refusals);

    // The same from files read already, all of one map. A tile that comes twice or has other cells than the first
    // tile is left out. doors: the dry cells of ReadDoors; one with no box beside it is left out.
    static std::shared_ptr<Water const> Make(std::vector<TileFile> const& tiles, std::vector<std::string>& refusals,
        std::vector<Point> const& doors = {});

    std::span<Box const> GetBoxes() const { return _boxes; }
    std::span<RoomDoor const> GetDoors() const { return _doors; }
    // What the boxes and their tables hold in memory
    std::size_t GetBytes() const
    {
        return _tiles.capacity() * sizeof(Tile) + _boxes.capacity() * sizeof(Box) +
            _doors.capacity() * sizeof(RoomDoor) +
            (_tileAt.capacity() + _firstLink.capacity() + _links.capacity() + _firstInBucket.capacity() +
                _inBucket.capacity()) * sizeof(std::uint32_t);
    }
    // The boxes that share a piece of a face with this one, in rising order
    std::span<std::uint32_t const> GetLinks(std::uint32_t box) const
    {
        return std::span(_links).subspan(_firstLink[box], _firstLink[box + 1] - _firstLink[box]);
    }

    // The box a place is in, or NONE
    std::uint32_t BoxAt(Point const& place) const;

    // The middle of the box cell nearest to a place, less than reach yards away. For a place that is in no box though
    // it is in water: at the water's level, which may lie above the top cell, or in a sliver.
    std::optional<Point> Near(Point const& place, double reach) const;

    // Is every cell the straight line between two places passes in a box? A line that runs through an edge of cells
    // passes one of the two cells beside it, so a clear line never slips between two walls that touch there.
    bool IsClear(Point const& from, Point const& to) const;

    // The way between two places, no longer than limit yards: the straight line where it is clear, else a search over
    // the boxes. A bent way is not always the shortest, and the way back may have another length: on real tiles one in
    // twenty is over 1.1 times the shorter of the two, the worst 1.45 times. So Deep can also be said of a place that
    // a way within the limit reaches. The limit bounds the search too, to the boxes a way of that length can touch.
    Way Between(Point const& from, Point const& to, double limit) const;

    // The way to the place to breathe that the boxes' stored air leads to. No limit: the caller compares its yards.
    Way ToAir(Point const& from) const;

    // Where a swimmer can leave the water within limit yards, the nearest first: one place for each box with surface
    // cells, above where the way enters it, and each door. Empty also for a place in no box.
    std::vector<Exit> Exits(Point const& from, double limit) const;

    // The same places however far they are, in no order and without their yards: every box with surface cells that
    // joins this one, and every door. It searches nothing.
    std::vector<Exit> AllExits(std::uint32_t box) const;

private:
    struct Search;

    // A place counted in cells
    using Place = std::array<double, 3>;

    Water() = default;

    void AddTile(TileFile const& tile);
    void Index();
    void Join();
    void NumberPieces();
    void CarryAir(std::vector<std::array<std::uint32_t, 2>> const& joins);

    std::optional<Place> ToCells(Point const& place) const;
    Point ToWorld(Place const& place) const;
    std::uint32_t TileAt(std::int32_t x, std::int32_t y) const;
    std::uint32_t BoxOf(Cell const& cell) const;

    // The rule of the format's header for air
    double Yards(Place const& from, Place const& to) const;
    Place AirPoint(std::uint32_t box, Place const& from) const;
    double AirBy(std::uint32_t box, std::uint32_t by) const;

    std::array<Point, 2> Door(std::uint32_t from, std::uint32_t to, Point const& place) const;
    double YardsTo(std::uint32_t box, Point const& place) const;
    Way Pull(std::vector<Point> const& points) const;

    struct Tile
    {
        // The south-east corner, in the map's cells
        std::int32_t MinX = 0;
        std::int32_t MinY = 0;
        std::uint32_t FirstBox = 0;
        std::uint32_t EndBox = 0;
    };

    std::int32_t _cells = 0;  // on a tile's side
    double _side = 0.0;       // a cell's, in yards
    double _height = 0.0;     // a cell's, in yards

    std::vector<Tile> _tiles;
    std::vector<std::uint32_t> _tileAt;  // by the tile's place in the map's grid
    std::vector<Box> _boxes;
    std::vector<RoomDoor> _doors;  // by their box
    std::vector<std::uint32_t> _firstLink;
    std::vector<std::uint32_t> _links;
    // The boxes over each square of columns, BUCKETS x BUCKETS squares a tile
    std::vector<std::uint32_t> _firstInBucket;
    std::vector<std::uint32_t> _inBucket;
};
}

#endif
