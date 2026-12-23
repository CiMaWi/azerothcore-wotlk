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

#ifndef AZEROTHCORE_REACH_ALLOWED_H
#define AZEROTHCORE_REACH_ALLOWED_H

#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

class Map;
class WorldObject;

// map-chunks MC28, the checker: inside a chunk phase, on any thread, what still reaches beyond the cutoff is filed
// under a stable key, and the table of allowed places (ReachAllowed.cpp) classifies it. Three kinds:
//   uncut_lookup:<site>:<function>|<caller>   a far object a lookup by id found and did not cut
//   unexplained_link:<family>:<subject type>  a far link no cell change explains: far in a phase (the census, or the
//                                             cut's walk keeping it for the tail) and still far after the pass's last
//                                             drain, which cuts every link a noted cell change made far
//   outside:<site>:<function>|<caller>        a cell write outside the running task's widened area, or a search clipped
//                                             to it: search_clip up to SmallClip cells, search_outside beyond
// The functions are the first two frames above the lookup, the counter and the grid machinery, without file and
// line. Pure: the selftest (tests/reach-allowed-selftest.cpp) compiles ReachAllowed.cpp alone.
namespace ReachCheck
{
constexpr std::string_view KindUncut = "uncut_lookup";
constexpr std::string_view KindLink = "unexplained_link";
constexpr std::string_view KindOutside = "outside";

// The cells a clipped search may lose and stay allowed (site search_clip)
constexpr int SmallClip = 2;

// One allowed place: the key's kind and site (or family), a prefix of its function part ("*": any), why it may
// reach, and the step that owns the reason
struct Allowed
{
    char const* place;
    char const* function;
    char const* reason;
    char const* owner;
};

using Table = std::span<Allowed const>;
Table Places();

// The function of a resolved frame "function (file:line)": the location dropped, every lambda named <lambda>
std::string FunctionOf(std::string_view frame);
// The lookups by id, the packet send and the counter itself: a key names the code above them
bool IsWrapper(std::string_view function);
// The grid search and cell write machinery: an outside key names the code above it
bool IsGridFrame(std::string_view function);
// kind:site:f1|f2 from the frames' functions, innermost first; no function left: kind:site:-
std::string Key(std::string_view kind, std::string_view site, std::vector<std::string> const& functions);
// The first entry whose place is the key's kind:site and whose function prefixes the rest; none: -1
int Match(Table table, std::string_view key);
// An entry allows the whole place (function "*"): a link family the census then only counts
bool AllowsAll(Table table, std::string_view place);

// Each key's entry (-1: unlisted) and each entry's count of hits (0: unused)
struct Classified
{
    std::vector<int> match;
    std::vector<std::uint64_t> used;
};
Classified Classify(Table table, std::vector<std::pair<std::string, std::uint64_t>> const& keys);
}  // namespace ReachCheck

// The checker's game side, declared here so that ReachCounter.h, which most of the core includes, stays unchanged
namespace ReachCounter
{
// The far find would be cut by ChunkPass::LookupCut (defined beside it in ChunkPass.cpp, without its counts)
bool LookupIsCut(Map const& map, WorldObject const* found);
// The map thread after the pass's last drain: the far links the phases noted that still stand are filed
void RecheckLinks(Map& map);
// ".debug reach check": the console lines, logs/reach-check.tsv; the last line is "reach check: unlisted N"
std::vector<std::string> CheckReport(std::string const& tsvPath);
}  // namespace ReachCounter

#endif
