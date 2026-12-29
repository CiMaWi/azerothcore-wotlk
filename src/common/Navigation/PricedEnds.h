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

#ifndef ACORE_PRICEDENDS_H
#define ACORE_PRICEDENDS_H

#include "CornerPath.h"
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <optional>

// What a caller of a region search needs round a list of places with prices (water movement WM7a): a region that holds
// them, and which of them the answer took. The search itself is CornerPath::FindRegion, with Region::points set.
namespace Acore::PricedEnds
{
// The farthest a listed place may lie from the region's centre on the map, in yards. Together with SLACK it stays below
// CornerPath::REGION_GREATEST_MOST, also as a float: a wider region is bad input, and the whole question is lost.
inline constexpr double FARTHEST = 525.0;
// Yards the region reaches beyond its farthest place, on the map and in height: a place without a polygon moves to its
// floor when the search is asked, by at most CORNER_PATH_PLACE_YARDS, and must not leave the region by it.
inline constexpr double SLACK = 8.0;
static_assert(static_cast<float>(FARTHEST + SLACK) <= CornerPath::REGION_GREATEST_MOST);

// The smallest region round a centre that holds the places taken: its greatest radius and its band. A tight radius
// matters: the search's estimate is the distance to the centre less that radius, so a loose one costs nodes.
class Fit
{
public:
    // Offsets from the centre: two on the map, one in height. False: the place lies too far off or is not finite, and
    // the caller leaves it out of the list.
    bool Take(double dx, double dy, double height)
    {
        double const across = std::hypot(dx, dy);
        if (!(across <= FARTHEST) || !std::isfinite(height))
            return false;

        _greatest = std::max(_greatest, across + SLACK);
        _below = std::max(_below, SLACK - height);
        _above = std::max(_above, SLACK + height);
        return true;
    }

    [[nodiscard]] double Greatest() const { return _greatest; }
    [[nodiscard]] double Below() const { return _below; }
    [[nodiscard]] double Above() const { return _above; }

private:
    double _greatest = 0.0;
    double _below = 0.0;
    double _above = 0.0;
};

// Which listed point of the region the answer's way ends on (searched backwards: begins on). Of two on one spot the
// one with the lower price, as the search takes it. Nothing for a way to no listed point: SHORT, or no way.
inline std::optional<std::size_t> ChosenPoint(CornerPath::Answer const& answer, CornerPath::Region const& region)
{
    std::optional<std::size_t> chosen;
    if (answer.status != CornerPath::Status::FOUND || answer.points.empty() || answer.polys.empty())
        return chosen;

    float const* end = answer.points.back().pos;
    for (std::size_t i = 0; i < region.points.size(); ++i)
    {
        CornerPath::Region::Point const& point = region.points[i];
        if (point.ref == answer.polys.back() && std::equal(point.pos, point.pos + 3, end) &&
            (!chosen || point.price < region.points[*chosen].price))
            chosen = i;
    }

    return chosen;
}
}

#endif
