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

#include "WaterBoxes.h"

#include <algorithm>
#include <bit>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#include <queue>
#include <sstream>
#include <system_error>
#include <unordered_map>
#include <utility>

namespace Acore::WaterBoxes
{
namespace
{
constexpr std::uint32_t MAGIC = 0x5254574d;     // MWTR
constexpr std::uint32_t END_MARK = 0x444e574d;  // MWND
constexpr std::uint32_t VERSION = 1;
constexpr std::uint64_t RECORD = 24;
constexpr std::int32_t MAX_LENGTH = 255;

constexpr std::int32_t GRID = 64;
constexpr double TILE_YARDS = 1600.0 / 3.0;
constexpr std::int32_t BUCKETS = 16;

constexpr float NO_AIR = std::numeric_limits<float>::infinity();

// The bytes of a file in turn. Past the end it gives zeros and says so.
class Bytes
{
public:
    explicit Bytes(std::span<std::uint8_t const> bytes) : _bytes(bytes) {}

    bool Has(std::uint64_t count) const { return count <= _bytes.size() - _at; }
    std::uint64_t Left() const { return _bytes.size() - _at; }
    void Skip(std::uint64_t count) { _at += static_cast<std::size_t>(count); }

    std::uint8_t U8() { return static_cast<std::uint8_t>(Take(1)); }
    std::uint16_t U16() { return static_cast<std::uint16_t>(Take(2)); }
    std::int16_t I16() { return static_cast<std::int16_t>(U16()); }
    std::uint32_t U32() { return Take(4); }
    float F32() { return std::bit_cast<float>(U32()); }

private:
    std::uint32_t Take(std::size_t count)
    {
        std::uint32_t value = 0;
        for (std::size_t i = 0; i < count; ++i)
            value |= static_cast<std::uint32_t>(_bytes[_at + i]) << (8 * i);

        _at += count;
        return value;
    }

    std::span<std::uint8_t const> _bytes;
    std::size_t _at = 0;
};

std::int32_t TopCells(Box const& box)
{
    return (box.Max[0] - box.Min[0]) * (box.Max[1] - box.Min[1]);
}

bool Contains(Box const& box, Cell const& cell)
{
    return cell[0] >= box.Min[0] && cell[0] < box.Max[0] && cell[1] >= box.Min[1] && cell[1] < box.Max[1] &&
        cell[2] >= box.Min[2] && cell[2] < box.Max[2];
}

std::int32_t FloorDiv(std::int32_t value, std::int32_t by)
{
    return value >= 0 ? value / by : -((by - 1 - value) / by);
}

// The fault of a file's boxes and links, or an empty text
std::string FindFault(TileFile const& file)
{
    std::uint32_t const count = static_cast<std::uint32_t>(file.Boxes.size());
    std::int32_t const cells = static_cast<std::int32_t>(file.Cells);
    auto const name = [](std::uint32_t box) { return "box " + std::to_string(box); };
    auto const linksOf = [&file](std::uint32_t box)
    {
        return std::span(file.Links).subspan(file.First[box], file.First[box + 1] - file.First[box]);
    };

    for (std::uint32_t i = 0; i < count; ++i)
    {
        Box const& box = file.Boxes[i];
        for (std::size_t k = 0; k < 3; ++k)
            if (box.Min[k] >= box.Max[k] || (k < 2 && (box.Max[k] > cells || box.Max[k] - box.Min[k] > MAX_LENGTH)))
                return "bad-box: " + name(i) + ": side " + std::to_string(k) + " from " + std::to_string(box.Min[k]) +
                    " to " + std::to_string(box.Max[k]);

        if (box.Surface > TopCells(box) || box.AirX >= box.Max[0] - box.Min[0] ||
            box.AirY >= box.Max[1] - box.Min[1] || (!box.Surface && (box.AirX || box.AirY)))
            return "bad-box: " + name(i) + ": " + std::to_string(box.Surface) + " surface cells, air at column " +
                std::to_string(box.AirX) + ", " + std::to_string(box.AirY);

        std::span<std::uint32_t const> const links = linksOf(i);
        for (std::size_t k = 0; k < links.size(); ++k)
            if (links[k] >= count || links[k] == i || (k && links[k - 1] >= links[k]))
                return "bad-index: " + name(i) + ": link " + std::to_string(k) + " is " + std::to_string(links[k]);

        if (box.Toward != NONE && box.Toward >= count)
            return "bad-index: " + name(i) + ": toward " + std::to_string(box.Toward);
    }

    // Only now is every row of links known to be in order
    auto const isLinked = [&linksOf](std::uint32_t box, std::uint32_t other)
    {
        std::span<std::uint32_t const> const links = linksOf(box);
        return std::binary_search(links.begin(), links.end(), other);
    };

    for (std::uint32_t i = 0; i < count; ++i)
    {
        Box const& box = file.Boxes[i];
        for (std::uint32_t const other : linksOf(i))
            if (!isLinked(other, i))
                return "bad-index: " + name(i) + " names " + std::to_string(other) + ", not the other way round";

        auto const badAir = [&name, &box, i]()
        {
            return "bad-air: " + name(i) + ": " + std::to_string(box.Air) + " yd, " + std::to_string(box.Surface) +
                " surface cells, toward ";
        };
        if (!(box.Air >= 0.0f))
            return badAir() + std::to_string(box.Toward);

        if (box.Toward == NONE)
        {
            if ((box.Surface > 0) != (box.Air < NO_AIR))
                return badAir() + "none";

            continue;
        }

        Box const& next = file.Boxes[box.Toward];
        if (box.Surface || box.Air == NO_AIR || !isLinked(i, box.Toward) || (!next.Surface && !(next.Air < box.Air)))
            return badAir() + std::to_string(box.Toward) + ", which has " + std::to_string(next.Air);
    }

    return {};
}
}

std::optional<TileFile> Read(std::span<std::uint8_t const> bytes, std::string& refusal)
{
    Bytes in(bytes);
    auto const refuse = [&refusal](std::string text)
    {
        refusal = std::move(text);
        return std::nullopt;
    };
    auto const truncated = [&]() { return refuse("truncated: " + std::to_string(bytes.size()) + " bytes"); };

    if (!in.Has(4))
        return truncated();

    if (in.U32() != MAGIC)
        return refuse("bad-magic: no water file");

    if (!in.Has(4))
        return truncated();

    if (std::uint32_t const version = in.U32(); version != VERSION)
        return refuse("bad-version: version " + std::to_string(version) + ", known is " + std::to_string(VERSION));

    if (!in.Has(4))
        return truncated();

    // Texts and counts for people
    std::uint64_t const header = (std::uint64_t(in.U32()) + 3) & ~std::uint64_t(3);
    if (!in.Has(header))
        return truncated();

    in.Skip(header);
    if (!in.Has(28))
        return truncated();

    TileFile file;
    file.Map = in.U32();
    file.TileX = in.U32();
    file.TileY = in.U32();
    file.Cells = in.U32();
    file.Height = in.F32();
    std::uint32_t const boxes = in.U32();
    std::uint32_t const links = in.U32();
    if (!in.Has(boxes * RECORD + (std::uint64_t(boxes) + 1 + links + 1) * 4))
        return truncated();

    if (file.TileX >= std::uint32_t(GRID) || file.TileY >= std::uint32_t(GRID) || !file.Cells || file.Cells > 65535 ||
        !(file.Height > 0.0f && file.Height < 100.0f))
        return refuse("bad-tile: tile " + std::to_string(file.TileX) + ", " + std::to_string(file.TileY) + ", " +
            std::to_string(file.Cells) + " cells, " + std::to_string(file.Height) + " yd high");

    file.Boxes.resize(boxes);
    for (Box& box : file.Boxes)
    {
        box.Min[0] = in.U16();
        box.Min[1] = in.U16();
        box.Max[0] = in.U16();
        box.Max[1] = in.U16();
        box.Min[2] = in.I16();
        box.Max[2] = in.I16();
        box.Surface = in.U16();
        box.AirX = in.U8();
        box.AirY = in.U8();
        box.Air = in.F32();
        box.Toward = in.U32();
    }

    file.First.resize(std::size_t(boxes) + 1);
    for (std::uint32_t& first : file.First)
        first = in.U32();

    if (file.First.front() != 0 || file.First.back() != links || !std::is_sorted(file.First.begin(), file.First.end()))
        return refuse("bad-index: the prefix table of the links");

    file.Links.resize(links);
    for (std::uint32_t& link : file.Links)
        link = in.U32();

    if (in.U32() != END_MARK)
        return refuse("bad-end: no end mark");

    if (in.Left())
        return refuse("trailing: " + std::to_string(in.Left()) + " bytes after the end");

    if (std::string fault = FindFault(file); !fault.empty())
        return refuse(std::move(fault));

    return file;
}

std::vector<Point> ReadDoors(std::string const& text, std::uint32_t mapId, std::vector<std::string>& refusals)
{
    std::vector<Point> doors;
    std::istringstream lines(text);
    std::string line;
    std::getline(lines, line);
    for (std::size_t number = 2; std::getline(lines, line); ++number)
    {
        std::istringstream row(line);
        std::uint32_t map = 0;
        std::string tile;
        Point place;
        std::uint32_t cells = 0;
        if (!(row >> map >> tile >> place.X >> place.Y >> place.Z >> cells))
            refusals.push_back("bad-door: line " + std::to_string(number) + " of " + DOOR_FILE);
        else if (map == mapId)
            doors.push_back(place);
    }

    return doors;
}

std::shared_ptr<Water const> Water::Load(std::string const& folder, std::uint32_t mapId,
    std::vector<std::string>& refusals)
{
    // <MMMXXYY>.mwater
    std::string prefix = std::to_string(mapId);
    if (prefix.size() < 3)
        prefix.insert(0, 3 - prefix.size(), '0');

    std::vector<std::filesystem::path> paths;
    std::error_code error;
    for (std::filesystem::directory_iterator it(folder, error), end; !error && it != end; it.increment(error))
    {
        std::string const name = it->path().filename().string();
        if (name.size() == 14 && prefix.size() == 3 && name.starts_with(prefix) && name.ends_with(".mwater") &&
            std::all_of(name.begin() + 3, name.begin() + 7, [](char c) { return c >= '0' && c <= '9'; }))
            paths.push_back(it->path());
    }

    // The box numbers must not hang on the order the folder is listed in
    std::sort(paths.begin(), paths.end());

    std::vector<TileFile> tiles;
    for (std::filesystem::path const& path : paths)
    {
        std::string const name = path.filename().string();
        std::uintmax_t const size = std::filesystem::file_size(path, error);
        std::vector<char> text(error ? 0 : static_cast<std::size_t>(size));
        std::ifstream stream(path, std::ios::binary);
        if (error || !stream.read(text.data(), static_cast<std::streamsize>(text.size())))
        {
            refusals.push_back(name + ": cannot be read");
            continue;
        }

        std::string refusal;
        std::optional<TileFile> file =
            Read(std::span(reinterpret_cast<std::uint8_t const*>(text.data()), text.size()), refusal);
        std::uint32_t const tile = std::uint32_t(std::stoul(name.substr(3, 4)));
        if (file && (file->Map != mapId || file->TileX != tile / 100 || file->TileY != tile % 100))
        {
            refusal = "bad-tile: it holds map " + std::to_string(file->Map) + ", tile " +
                std::to_string(file->TileX) + ", " + std::to_string(file->TileY);
            file.reset();
        }

        if (file)
            tiles.push_back(std::move(*file));
        else
            refusals.push_back(name + ": " + refusal);
    }

    std::vector<Point> doors;
    if (!tiles.empty())
        if (std::ifstream list(std::filesystem::path(folder) / DOOR_FILE, std::ios::binary); list)
            doors = ReadDoors({std::istreambuf_iterator<char>(list), {}}, mapId, refusals);

    return Make(tiles, refusals, doors);
}

std::shared_ptr<Water const> Water::Make(std::vector<TileFile> const& tiles, std::vector<std::string>& refusals,
    std::vector<Point> const& doors)
{
    if (tiles.empty())
        return nullptr;

    std::shared_ptr<Water> water(new Water());
    water->_cells = static_cast<std::int32_t>(tiles.front().Cells);
    water->_side = TILE_YARDS / water->_cells;
    water->_height = tiles.front().Height;
    water->_tileAt.assign(std::size_t(GRID) * GRID, NONE);
    std::size_t boxes = 0;
    std::size_t links = 0;
    for (TileFile const& tile : tiles)
    {
        boxes += tile.Boxes.size();
        links += tile.Links.size();
    }

    // They stay as long as the map does, so without the room a growing vector takes ahead
    water->_boxes.reserve(boxes);
    water->_firstLink.reserve(boxes + 1);
    water->_links.reserve(links);
    water->_firstLink.push_back(0);
    for (TileFile const& tile : tiles)
    {
        std::string const name = "tile " + std::to_string(tile.TileX) + ", " + std::to_string(tile.TileY);
        if (tile.Cells != tiles.front().Cells || tile.Height != tiles.front().Height)
            refusals.push_back("bad-tile: " + name + " has other cells than the map's first tile");
        else if (water->_tileAt[tile.TileX * GRID + tile.TileY] != NONE)
            refusals.push_back("bad-tile: " + name + " comes twice");
        else
            water->AddTile(tile);
    }

    water->Index();
    water->Join();

    water->_doors.reserve(doors.size());
    for (Point const& room : doors)
    {
        // The water is the next cell; half a cell more for the list's rounding, and still short of the cell past it
        std::optional<Point> const wet = water->Near(room, 1.5 * water->_side);
        if (wet && water->BoxAt(room) == NONE)
            water->_doors.push_back({room, *wet, water->BoxAt(*wet)});
        else
            refusals.push_back("bad-door: " + std::to_string(room.X) + ", " + std::to_string(room.Y) + ", " +
                std::to_string(room.Z) + (wet ? " lies in the water" : " has no water beside it"));
    }

    std::stable_sort(water->_doors.begin(), water->_doors.end(),
        [](RoomDoor const& a, RoomDoor const& b) { return a.Box < b.Box; });
    return water;
}

void Water::AddTile(TileFile const& tile)
{
    std::uint32_t const base = static_cast<std::uint32_t>(_boxes.size());
    std::uint32_t const baseLink = static_cast<std::uint32_t>(_links.size());
    std::int32_t const minX = (GRID / 2 - 1 - static_cast<std::int32_t>(tile.TileX)) * _cells;
    std::int32_t const minY = (GRID / 2 - 1 - static_cast<std::int32_t>(tile.TileY)) * _cells;

    _tileAt[tile.TileX * GRID + tile.TileY] = static_cast<std::uint32_t>(_tiles.size());
    _tiles.push_back({minX, minY, base, base + static_cast<std::uint32_t>(tile.Boxes.size())});

    for (Box box : tile.Boxes)
    {
        box.Min[0] += minX;
        box.Max[0] += minX;
        box.Min[1] += minY;
        box.Max[1] += minY;
        if (box.Toward != NONE)
            box.Toward += base;

        _boxes.push_back(box);
    }

    for (std::size_t i = 1; i < tile.First.size(); ++i)
        _firstLink.push_back(baseLink + tile.First[i]);

    for (std::uint32_t const link : tile.Links)
        _links.push_back(base + link);
}

void Water::Index()
{
    auto const forEachBucket = [this](auto&& visit)
    {
        for (std::size_t t = 0; t < _tiles.size(); ++t)
        {
            Tile const& tile = _tiles[t];
            for (std::uint32_t i = tile.FirstBox; i < tile.EndBox; ++i)
            {
                Box const& box = _boxes[i];
                for (std::int32_t x = (box.Min[0] - tile.MinX) * BUCKETS / _cells;
                     x <= (box.Max[0] - 1 - tile.MinX) * BUCKETS / _cells; ++x)
                    for (std::int32_t y = (box.Min[1] - tile.MinY) * BUCKETS / _cells;
                         y <= (box.Max[1] - 1 - tile.MinY) * BUCKETS / _cells; ++y)
                        visit((t * BUCKETS + x) * BUCKETS + y, i);
            }
        }
    };

    _firstInBucket.assign(_tiles.size() * BUCKETS * BUCKETS + 1, 0);
    forEachBucket([this](std::size_t bucket, std::uint32_t) { ++_firstInBucket[bucket + 1]; });
    for (std::size_t i = 1; i < _firstInBucket.size(); ++i)
        _firstInBucket[i] += _firstInBucket[i - 1];

    std::vector<std::uint32_t> next(_firstInBucket.begin(), _firstInBucket.end() - 1);
    _inBucket.resize(_firstInBucket.back());
    forEachBucket([this, &next](std::size_t bucket, std::uint32_t box) { _inBucket[next[bucket]++] = box; });
}

// The files link no boxes over a tile's border. In the map's cells it is the same face test as inside a tile.
void Water::Join()
{
    std::vector<std::array<std::uint32_t, 2>> joins;
    std::vector<std::uint32_t> before, after;
    for (Tile const& tile : _tiles)
        for (std::size_t axis = 0; axis < 2; ++axis)
        {
            std::size_t const along = 1 - axis;
            std::int32_t const border = (axis ? tile.MinY : tile.MinX) + _cells;
            std::uint32_t const neighbour = axis ? TileAt(tile.MinX, border) : TileAt(border, tile.MinY);
            if (neighbour == NONE)
                continue;

            before.clear();
            after.clear();
            for (std::uint32_t i = tile.FirstBox; i < tile.EndBox; ++i)
                if (_boxes[i].Max[axis] == border)
                    before.push_back(i);

            for (std::uint32_t i = _tiles[neighbour].FirstBox; i < _tiles[neighbour].EndBox; ++i)
                if (_boxes[i].Min[axis] == border)
                    after.push_back(i);

            std::sort(after.begin(), after.end(), [this, along](std::uint32_t a, std::uint32_t b)
                { return _boxes[a].Min[along] < _boxes[b].Min[along]; });

            for (std::uint32_t const i : before)
            {
                Box const& box = _boxes[i];
                // No box is longer than MAX_LENGTH: one that starts farther back ends before this one
                auto it = std::upper_bound(after.begin(), after.end(), box.Min[along] - MAX_LENGTH,
                    [this, along](std::int32_t at, std::uint32_t other) { return at < _boxes[other].Min[along]; });
                for (; it != after.end() && _boxes[*it].Min[along] < box.Max[along]; ++it)
                {
                    Box const& other = _boxes[*it];
                    if (other.Max[along] <= box.Min[along] || other.Min[2] >= box.Max[2] || other.Max[2] <= box.Min[2])
                        continue;

                    joins.push_back({i, *it});
                    joins.push_back({*it, i});
                }
            }
        }

    if (!joins.empty())
    {
        std::sort(joins.begin(), joins.end());
        std::vector<std::uint32_t> first{0};
        std::vector<std::uint32_t> links;
        first.reserve(_firstLink.size());
        links.reserve(_links.size() + joins.size());
        auto join = joins.begin();
        for (std::uint32_t i = 0; i < _boxes.size(); ++i)
        {
            std::span<std::uint32_t const> const own = GetLinks(i);
            links.insert(links.end(), own.begin(), own.end());
            for (; join != joins.end() && (*join)[0] == i; ++join)
                links.push_back((*join)[1]);

            std::sort(links.begin() + first.back(), links.end());
            first.push_back(static_cast<std::uint32_t>(links.size()));
        }

        _firstLink = std::move(first);
        _links = std::move(links);
    }

    NumberPieces();
    CarryAir(joins);
}

void Water::NumberPieces()
{
    for (Box& box : _boxes)
        box.Piece = NONE;

    std::uint32_t pieces = 0;
    std::vector<std::uint32_t> open;
    for (std::uint32_t i = 0; i < _boxes.size(); ++i)
    {
        if (_boxes[i].Piece != NONE)
            continue;

        _boxes[i].Piece = pieces;
        open.push_back(i);
        while (!open.empty())
        {
            std::uint32_t const at = open.back();
            open.pop_back();
            for (std::uint32_t const other : GetLinks(at))
                if (_boxes[other].Piece == NONE)
                {
                    _boxes[other].Piece = pieces;
                    open.push_back(other);
                }
        }

        ++pieces;
    }
}

// The files hold the least air inside each tile, so only what a join betters can change: from there on outward, the
// nearest first, by the rule the files are written with.
void Water::CarryAir(std::vector<std::array<std::uint32_t, 2>> const& joins)
{
    using Entry = std::pair<float, std::uint32_t>;
    std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> open;
    auto const offer = [this, &open](std::uint32_t by, std::uint32_t to)
    {
        Box& box = _boxes[to];
        if (box.Surface || _boxes[by].Air == NO_AIR)
            return;

        float const air = static_cast<float>(AirBy(to, by));
        if (air < box.Air)
        {
            box.Air = air;
            box.Toward = by;
            open.push({air, to});
        }
    };

    for (std::array<std::uint32_t, 2> const& join : joins)
        offer(join[0], join[1]);

    while (!open.empty())
    {
        auto const [air, box] = open.top();
        open.pop();
        if (air > _boxes[box].Air)
            continue;

        for (std::uint32_t const other : GetLinks(box))
            offer(box, other);
    }
}

std::optional<Water::Place> Water::ToCells(Point const& place) const
{
    // Far beyond any map, and far inside what a cell number holds
    constexpr double LIMIT = 1e9;
    Place const at{place.X / _side, place.Y / _side, place.Z / _height};
    for (double const value : at)
        if (!(std::abs(value) < LIMIT))
            return std::nullopt;

    return at;
}

Point Water::ToWorld(Place const& place) const
{
    return {place[0] * _side, place[1] * _side, place[2] * _height};
}

std::uint32_t Water::TileAt(std::int32_t x, std::int32_t y) const
{
    std::int32_t const tileX = GRID / 2 - 1 - FloorDiv(x, _cells);
    std::int32_t const tileY = GRID / 2 - 1 - FloorDiv(y, _cells);
    if (tileX < 0 || tileX >= GRID || tileY < 0 || tileY >= GRID)
        return NONE;

    return _tileAt[tileX * GRID + tileY];
}

std::uint32_t Water::BoxOf(Cell const& cell) const
{
    std::uint32_t const t = TileAt(cell[0], cell[1]);
    if (t == NONE)
        return NONE;

    std::size_t const x = (cell[0] - _tiles[t].MinX) * BUCKETS / _cells;
    std::size_t const y = (cell[1] - _tiles[t].MinY) * BUCKETS / _cells;
    std::size_t const bucket = (std::size_t(t) * BUCKETS + x) * BUCKETS + y;
    for (std::uint32_t i = _firstInBucket[bucket]; i < _firstInBucket[bucket + 1]; ++i)
        if (Contains(_boxes[_inBucket[i]], cell))
            return _inBucket[i];

    return NONE;
}

namespace
{
Cell CellOf(std::array<double, 3> const& place)
{
    Cell cell;
    for (std::size_t k = 0; k < 3; ++k)
        cell[k] = static_cast<std::int32_t>(std::floor(place[k]));

    return cell;
}
}

std::uint32_t Water::BoxAt(Point const& place) const
{
    std::optional<Place> const at = ToCells(place);
    return at ? BoxOf(CellOf(*at)) : NONE;
}

std::optional<Point> Water::Near(Point const& place, double reach) const
{
    std::optional<Place> const at = ToCells(place);
    if (!at || !(reach > 0.0))
        return std::nullopt;

    Cell const cell = CellOf(*at);
    std::int32_t const edge = GRID / 2 * _cells;
    std::int32_t const span = static_cast<std::int32_t>(std::min(std::ceil(reach / _side), 2.0 * edge));
    std::int32_t const lowX = std::max(cell[0] - span, -edge), highX = std::min(cell[0] + span, edge - 1);
    std::int32_t const lowY = std::max(cell[1] - span, -edge), highY = std::min(cell[1] + span, edge - 1);

    std::optional<Place> best;
    double least = reach;
    auto const look = [&](Box const& box)
    {
        Place middle;
        for (std::size_t k = 0; k < 3; ++k)
            middle[k] = std::clamp(cell[k], box.Min[k], box.Max[k] - 1) + 0.5;

        if (double const yards = Yards(*at, middle); yards < least)
        {
            least = yards;
            best = middle;
        }
    };

    for (std::int32_t tileX = FloorDiv(lowX, _cells); tileX * _cells <= highX; ++tileX)
        for (std::int32_t tileY = FloorDiv(lowY, _cells); tileY * _cells <= highY; ++tileY)
        {
            std::uint32_t const t = TileAt(tileX * _cells, tileY * _cells);
            if (t == NONE)
                continue;

            Tile const& tile = _tiles[t];
            auto const bucketOf = [this](std::int32_t at)
                { return std::clamp(at, 0, _cells - 1) * BUCKETS / _cells; };
            for (std::int32_t x = bucketOf(lowX - tile.MinX); x <= bucketOf(highX - tile.MinX); ++x)
                for (std::int32_t y = bucketOf(lowY - tile.MinY); y <= bucketOf(highY - tile.MinY); ++y)
                {
                    std::size_t const bucket = (std::size_t(t) * BUCKETS + x) * BUCKETS + y;
                    for (std::uint32_t i = _firstInBucket[bucket]; i < _firstInBucket[bucket + 1]; ++i)
                        look(_boxes[_inBucket[i]]);
                }
        }

    if (!best)
        return std::nullopt;

    return ToWorld(*best);
}

bool Water::IsClear(Point const& from, Point const& to) const
{
    std::optional<Place> const start = ToCells(from);
    std::optional<Place> const end = ToCells(to);
    if (!start || !end)
        return false;

    Cell cell = CellOf(*start);
    Cell const goal = CellOf(*end);
    std::uint32_t box = BoxOf(cell);
    if (box == NONE || BoxOf(goal) == NONE)
        return false;

    // From face to face, the nearest along the line first. Each axis steps as often as its cell numbers differ, so
    // the walk ends in the goal's cell whatever the rounding does to the order.
    while (cell != goal)
    {
        std::size_t axis = 0;
        double nearest = std::numeric_limits<double>::infinity();
        for (std::size_t k = 0; k < 3; ++k)
        {
            if (cell[k] == goal[k])
                continue;

            double const face = cell[k] + (goal[k] > cell[k] ? 1.0 : 0.0);
            double const at = (face - (*start)[k]) / ((*end)[k] - (*start)[k]);
            if (at < nearest)
            {
                nearest = at;
                axis = k;
            }
        }

        cell[axis] += goal[axis] > cell[axis] ? 1 : -1;
        if (Contains(_boxes[box], cell))
            continue;

        // Over a face: the next box can only be a linked one
        std::span<std::uint32_t const> const links = GetLinks(box);
        auto const next = std::find_if(links.begin(), links.end(),
            [this, &cell](std::uint32_t other) { return Contains(_boxes[other], cell); });
        if (next == links.end())
            return false;

        box = *next;
    }

    return true;
}

double Water::Yards(Place const& from, Place const& to) const
{
    double const x = (from[0] - to[0]) * _side;
    double const y = (from[1] - to[1]) * _side;
    double const z = (from[2] - to[2]) * _height;
    return std::sqrt(x * x + y * y + z * z);
}

// Where a swimmer at a place of a box with surface cells breathes
Water::Place Water::AirPoint(std::uint32_t box, Place const& from) const
{
    Box const& water = _boxes[box];
    double const z = water.Max[2] - 0.5;
    if (water.Surface == TopCells(water))
        return {from[0], from[1], z};

    return {water.Min[0] + water.AirX + 0.5, water.Min[1] + water.AirY + 0.5, z};
}

// The air of a box by way of a linked one
double Water::AirBy(std::uint32_t box, std::uint32_t by) const
{
    Box const& from = _boxes[box];
    Box const& over = _boxes[by];
    Place middle, next, gate;
    for (std::size_t k = 0; k < 3; ++k)
    {
        middle[k] = (from.Min[k] + from.Max[k]) / 2.0;
        next[k] = (over.Min[k] + over.Max[k]) / 2.0;
        // The point of the shared face nearest to the middle
        gate[k] = std::min<double>(std::max<double>(middle[k], std::max(from.Min[k], over.Min[k])),
            std::min(from.Max[k], over.Max[k]));
    }

    double const rest = over.Surface ? Yards(gate, AirPoint(by, gate)) : Yards(gate, next) + over.Air;
    return Yards(middle, gate) + rest;
}

namespace
{
double YardsBetween(Point const& from, Point const& to)
{
    double const x = from.X - to.X;
    double const y = from.Y - to.Y;
    double const z = from.Z - to.Z;
    return std::sqrt(x * x + y * y + z * z);
}
}

// Where a swimmer leaves a box into a linked one, nearest to a place: just before the shared face and just behind it,
// half a cell off the face's rim. A line between the two, and one inside a box, is always clear.
std::array<Point, 2> Water::Door(std::uint32_t from, std::uint32_t to, Point const& place) const
{
    constexpr double PAST = 0.01;
    Box const& box = _boxes[from];
    Box const& other = _boxes[to];
    Place const at{place.X / _side, place.Y / _side, place.Z / _height};
    Place before, behind;
    for (std::size_t k = 0; k < 3; ++k)
    {
        std::int32_t const low = std::max(box.Min[k], other.Min[k]);
        std::int32_t const high = std::min(box.Max[k], other.Max[k]);
        if (low == high)
        {
            double const past = other.Min[k] == low ? PAST : -PAST;
            before[k] = low - past;
            behind[k] = low + past;
        }
        else
            before[k] = behind[k] = std::clamp(at[k], low + 0.5, high - 0.5);
    }

    return {ToWorld(before), ToWorld(behind)};
}

// To the nearest point of a box
double Water::YardsTo(std::uint32_t box, Point const& place) const
{
    Box const& to = _boxes[box];
    return YardsBetween(place, {std::clamp(place.X, to.Min[0] * _side, to.Max[0] * _side),
        std::clamp(place.Y, to.Min[1] * _side, to.Max[1] * _side),
        std::clamp(place.Z, to.Min[2] * _height, to.Max[2] * _height)});
}

// A way without the points a straight line can pass by
Way Water::Pull(std::vector<Point> const& points) const
{
    Way way;
    way.Is = Answer::Found;
    way.Points.push_back(points.front());
    for (std::size_t i = 0; i + 1 < points.size();)
    {
        std::size_t next = points.size() - 1;
        while (next > i + 1 && !IsClear(points[i], points[next]))
            --next;

        way.Yards += YardsBetween(points[i], points[next]);
        way.Points.push_back(points[next]);
        i = next;
    }

    return way;
}

// The nearest way from a place into each box, straight lines over as many boxes as they stay clear in. A box is first
// taken to be in a straight line from the last bend, which costs one look at that line when the box's turn comes, not
// one for each link; only where it is not clear does the way bend at the door.
struct Water::Search
{
    struct Node
    {
        Point At;
        double Yards = 0.0;
        std::uint32_t Parent = NONE;
    };

    struct Label
    {
        std::uint32_t Node = NONE;
        bool Proved = false;  // the line from the node's parent is known to be clear
        bool Done = false;
    };

    struct Entry
    {
        double Yards = 0.0;
        std::uint32_t Box = NONE;
        std::uint32_t Node = NONE;

        bool operator>(Entry const& other) const { return Yards > other.Yards; }
    };

    Search(Water const& water, std::uint32_t box, Point const& from, Point const* to, double limit)
        : _water(water), _from(from), _to(to), _limit(limit)
    {
        _nodes.push_back({from});
        _labels[box] = {0, true, false};
        _open.push({0.0, box, 0});
    }

    // The next box, nearest to the start (and the end, when there is one) first; NONE when all in reach are done
    std::uint32_t Next()
    {
        while (!_open.empty())
        {
            Entry const entry = _open.top();
            _open.pop();
            Label& label = _labels[entry.Box];
            if (label.Done || label.Node != entry.Node)
                continue;

            if (!label.Proved && !_water.IsClear(_nodes[_nodes[label.Node].Parent].At, _nodes[label.Node].At))
            {
                Bend(entry.Box, label);
                continue;
            }

            label.Proved = label.Done = true;
            ++_done;
            return entry.Box;
        }

        return NONE;
    }

    void Expand(std::uint32_t box)
    {
        std::uint32_t const at = _labels[box].Node;
        std::uint32_t const bend = _nodes[at].Parent == NONE ? at : _nodes[at].Parent;
        for (std::uint32_t const other : _water.GetLinks(box))
        {
            auto [it, fresh] = _labels.try_emplace(other);
            Label& label = it->second;
            if (label.Done || (fresh && !InReach(other)))
            {
                // Never looked at again
                label.Done = true;
                continue;
            }

            Point const door = _water.Door(box, other, _nodes[bend].At)[1];
            double const yards = _nodes[bend].Yards + YardsBetween(_nodes[bend].At, door);
            if (label.Node == NONE || yards < _nodes[label.Node].Yards)
                Set(other, label, {door, yards, bend}, false);
        }
    }

    Node const& NodeOf(std::uint32_t box) { return _nodes[_labels[box].Node]; }
    Node const& ParentOf(Node const& node) const { return _nodes[node.Parent == NONE ? 0 : node.Parent]; }
    std::uint32_t Done() const { return _done; }

    std::vector<Point> PointsTo(std::uint32_t box)
    {
        std::vector<Point> points;
        for (std::uint32_t i = _labels[box].Node; i != NONE; i = _nodes[i].Parent)
            points.push_back(_nodes[i].At);

        std::reverse(points.begin(), points.end());
        return points;
    }

private:
    // Can a way within the limit touch the box at all?
    bool InReach(std::uint32_t box) const
    {
        return _water.YardsTo(box, _from) + (_to ? _water.YardsTo(box, *_to) : 0.0) <= _limit;
    }

    // By the door from the best of the boxes that are done
    void Bend(std::uint32_t box, Label& label)
    {
        std::array<Point, 2> best{};
        Node node{{}, std::numeric_limits<double>::infinity(), NONE};
        for (std::uint32_t const other : _water.GetLinks(box))
        {
            auto const it = _labels.find(other);
            if (it == _labels.end() || !it->second.Done || it->second.Node == NONE)
                continue;

            Node const& from = _nodes[it->second.Node];
            std::array<Point, 2> const door = _water.Door(other, box, from.At);
            double const yards = from.Yards + YardsBetween(from.At, door[0]);
            if (yards < node.Yards)
            {
                best = door;
                node = {door[0], yards, it->second.Node};
            }
        }

        std::uint32_t const before = static_cast<std::uint32_t>(_nodes.size());
        _nodes.push_back(node);
        Set(box, label, {best[1], node.Yards + YardsBetween(best[0], best[1]), before}, true);
    }

    void Set(std::uint32_t box, Label& label, Node const& node, bool proved)
    {
        label.Node = static_cast<std::uint32_t>(_nodes.size());
        label.Proved = proved;
        _nodes.push_back(node);
        _open.push({node.Yards + (_to ? YardsBetween(node.At, *_to) : 0.0), box, label.Node});
    }

    Water const& _water;
    Point _from;
    Point const* _to;
    double _limit;
    std::uint32_t _done = 0;
    std::vector<Node> _nodes;
    std::unordered_map<std::uint32_t, Label> _labels;
    std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> _open;
};

Way Water::Between(Point const& from, Point const& to, double limit) const
{
    Way way;
    std::uint32_t const start = BoxAt(from);
    std::uint32_t const goal = BoxAt(to);
    if (start == NONE || goal == NONE)
        return way;

    way.Is = Answer::Blocked;
    if (_boxes[start].Piece != _boxes[goal].Piece)
        return way;

    way.Is = Answer::Deep;
    if (!(YardsBetween(from, to) <= limit))
        return way;

    if (IsClear(from, to))
        return Pull({from, to});

    Search search(*this, start, from, &to, limit);
    std::uint32_t box = search.Next();
    for (; box != NONE && box != goal; box = search.Next())
        search.Expand(box);

    way.Opened = search.Done();
    if (box == NONE)
        return way;

    std::vector<Point> points = search.PointsTo(goal);
    points.push_back(to);
    Way found = Pull(points);
    found.Opened = way.Opened;
    return found.Yards <= limit ? found : way;
}

Way Water::ToAir(Point const& from) const
{
    Way way;
    std::uint32_t box = BoxAt(from);
    if (box == NONE)
        return way;

    way.Is = Answer::Blocked;
    if (_boxes[box].Air == NO_AIR)
        return way;

    std::vector<Point> points{from};
    std::uint32_t opened = 1;
    for (; _boxes[box].Toward != NONE; box = _boxes[box].Toward, ++opened)
        for (Point const& point : Door(box, _boxes[box].Toward, points.back()))
            points.push_back(point);

    points.push_back(ToWorld(AirPoint(box, *ToCells(points.back()))));
    way = Pull(points);
    way.Opened = opened;
    return way;
}

std::vector<Exit> Water::Exits(Point const& from, double limit) const
{
    std::vector<Exit> exits;
    std::uint32_t const start = BoxAt(from);
    if (start == NONE)
        return exits;

    Search search(*this, start, from, nullptr, limit);
    for (std::uint32_t box = search.Next(); box != NONE; box = search.Next())
    {
        Search::Node const& node = search.NodeOf(box);
        auto const add = [&](Point const& place, std::uint32_t door)
        {
            Search::Node const& bend = search.ParentOf(node);
            double const yards = IsClear(bend.At, place) ? bend.Yards + YardsBetween(bend.At, place)
                                                         : node.Yards + YardsBetween(node.At, place);
            if (yards <= limit)
                exits.push_back({place, yards, box, door});
        };
        if (_boxes[box].Surface)
            add(ToWorld(AirPoint(box, *ToCells(node.At))), NONE);

        for (auto door = std::lower_bound(_doors.begin(), _doors.end(), box,
                 [](RoomDoor const& a, std::uint32_t b) { return a.Box < b; });
             door != _doors.end() && door->Box == box; ++door)
            add(door->Wet, static_cast<std::uint32_t>(door - _doors.begin()));

        if (node.Yards <= limit)
            search.Expand(box);
    }

    std::sort(exits.begin(), exits.end(), [](Exit const& a, Exit const& b)
        { return a.Yards != b.Yards ? a.Yards < b.Yards : a.Box < b.Box; });
    return exits;
}

std::vector<Exit> Water::AllExits(std::uint32_t box) const
{
    std::vector<Exit> exits;
    std::uint32_t const piece = _boxes[box].Piece;
    for (std::uint32_t i = 0; i < _boxes.size(); ++i)
        if (Box const& other = _boxes[i]; other.Surface && other.Piece == piece)
            exits.push_back({ToWorld(AirPoint(i, {(other.Min[0] + other.Max[0]) / 2.0,
                                 (other.Min[1] + other.Max[1]) / 2.0, other.Max[2] - 0.5})), 0.0, i});

    for (std::uint32_t i = 0; i < _doors.size(); ++i)
        if (_boxes[_doors[i].Box].Piece == piece)
            exits.push_back({_doors[i].Wet, 0.0, _doors[i].Box, i});

    return exits;
}
}
