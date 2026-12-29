/*
 * This file is part of the AzerothCore Project. See AUTHORS file for Copyright information
 *
 * This program is free software; you can redistribute it and/or modify it
 * under the terms of the GNU General Public License as published by the
 * Free Software Foundation; either version 2 of the License, or (at your
 * option) any later version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT
 * ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
 * FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for
 * more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with this program. If not, see <http://www.gnu.org/licenses/>.
 */

#ifndef ACORE_WATERREFUSAL_H
#define ACORE_WATERREFUSAL_H

#include <array>
#include <cstdint>
#include <optional>

// The memory of a chase or a follow that no way through the water led to its target: such a search can cost
// milliseconds, and both would ask again as the target moves or stays out of sight. Standard library only: the core's
// selftest compiles it (tests/water-refusal-selftest.cpp).
namespace Acore::WaterWay
{
class RefusedWay
{
public:
    // How long a refusal holds for the same two places, and how far each may move until they are others
    static constexpr std::uint32_t KEPT_MS = 5000;
    static constexpr float SAME_GOAL_YARDS = 2.0f;
    static constexpr float SAME_START_YARDS = 5.0f;
    // Not asked again sooner than this, wherever the two are: a target that swims on would be asked for at every update
    static constexpr std::uint32_t PAUSE_MS = 1000;

    using Place = std::array<float, 3>;

    void Note(Place const& from, Place const& to, std::uint32_t nowMs) { _refused = Refused{from, to, nowMs}; }
    void Clear() { _refused.reset(); }

    // Whether the way between the two is not asked for now
    [[nodiscard]] bool Holds(Place const& from, Place const& to, std::uint32_t nowMs) const
    {
        if (!_refused)
            return false;

        std::uint32_t const since = nowMs - _refused->atMs;
        return since < PAUSE_MS || (since < KEPT_MS && IsNear(_refused->from, from, SAME_START_YARDS) &&
                                    IsNear(_refused->to, to, SAME_GOAL_YARDS));
    }

private:
    struct Refused
    {
        Place from;
        Place to;
        std::uint32_t atMs = 0;
    };

    static bool IsNear(Place const& a, Place const& b, float yards)
    {
        float const x = a[0] - b[0];
        float const y = a[1] - b[1];
        float const z = a[2] - b[2];
        return x * x + y * y + z * z < yards * yards;
    }

    std::optional<Refused> _refused;
};
}  // namespace Acore::WaterWay

#endif
