/*
 * Copyright (C) 2016+     AzerothCore <www.azerothcore.org>, released under GNU GPL v2 license, you may redistribute it
 * and/or modify it under version 2 of the License, or (at your option), any later version.
 */

// Offline selftest of the choice of event tile folders (src/common/Collision/Management/EventTileSets.h; events
// WHE17): which names are sets, which sets run, and their order. Run by the hub's tools/selftests.js
// (tests/selftests.json).

#include <iostream>
#include <string>
#include <vector>

#include "EventTileSets.h"

namespace
{
int passed = 0;
int failed = 0;

void Check(bool ok, std::string const& what)
{
    if (ok)
        ++passed;
    else
    {
        ++failed;
        std::cout << "FAIL " << what << "\n";
    }
}
}

int main()
{
    using Acore::EventTiles::ParseSet;
    using Acore::EventTiles::RunningSets;
    using Ids = std::vector<std::uint32_t>;
    using Names = std::vector<std::string>;

    Check(ParseSet("4") == Ids{4}, "one id");
    Check(ParseSet("5+17") == Ids{5, 17}, "two ids");
    for (char const* name : {"", "+5", "5+", "5++17", "17+5", "5+5", "05", "0", "-5", "5 ", "a", "5+17x",
             "5,17", "99999999999"})
        Check(ParseSet(name).empty(), std::string("malformed '") + name + "'");

    Names const folders = {"17", "3", "4", "5", "5+17", "readme", "17+5"};
    Check(RunningSets(folders, {4}) == Names{"4"}, "one event runs");
    Check(RunningSets(folders, {1, 5, 26}) == Names{"5"}, "other events run too; 5+17 lacks 17");
    Check(RunningSets(folders, {17}) == Names{"17"}, "5+17 lacks 5");
    Check(RunningSets(folders, {17, 5}) == Names{"5+17", "5", "17"}, "largest set first");
    Check(RunningSets(folders, {}).empty(), "nothing runs");
    Check(RunningSets({}, {5}).empty(), "no folders");

    std::cout << "event-tile-sets: " << passed << " passed, " << failed << " failed\n";
    return failed ? 1 : 0;
}
