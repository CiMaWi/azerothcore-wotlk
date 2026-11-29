/*
 * Copyright (C) 2016+     AzerothCore <www.azerothcore.org>, released under GNU GPL v2 license, you may redistribute it
 * and/or modify it under version 2 of the License, or (at your option), any later version.
 */

#include "CornerPath.h"

// The stub the selftest is red against (pathing PA103): it answers nothing and knows no pieces. The search replaces
// every body in this file (PA104).
namespace Acore::CornerPath
{
bool Pieces::Apart(dtPolyRef, dtPolyRef) const { return false; }

Pieces BuildPieces(dtNavMesh const&, dtQueryFilter const&) { return Pieces(); }

Answer FindPath(dtNavMesh const&, Settings const&, Place const&, Place const&, Pieces const*) { return Answer(); }

Answer FindNearest(dtNavMesh const&, Settings const&, Place const&, std::vector<Place> const&, Pieces const*)
{
    return Answer();
}
}  // namespace Acore::CornerPath
