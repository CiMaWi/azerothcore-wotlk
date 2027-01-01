/*
 * Copyright (C) 2016+     AzerothCore <www.azerothcore.org>, released under GNU GPL v2 license, you may redistribute it
 * and/or modify it under version 2 of the License, or (at your option), any later version.
 */

#ifndef _ACORE_CORNER_GROUND_H
#define _ACORE_CORNER_GROUND_H

// The ground lookup against the mesh on a corner path. A point's height is the mesh's (the detail mesh's, MapHeights.h),
// and the lookup (PathGenerator::NormalizePath: the server's collision searched down from about 2.5 yd above the mesh)
// moves it onto the floor. It can find a floor the mesh does not mean, on either side; such a point keeps the mesh's
// height. Ordinary corrections (a detail mesh's error, a step at a polygon's border) stay within both bounds.
// Standard library only.
namespace Acore::CornerGround
{
// Below (pathing PA152): where a mesh polygon reaches past the collision's floor (a pier's or a tower's edge: the mesh
// follows the faces exactly, without erosion), the lookup misses the floor and finds the next one below, the seabed or
// the ground 30 yd down.
// Measured on lab6 (v22 world-9, 109,795 corner paths in 5 minutes, by their largest drop): under 1.5 yd 109,599,
// 1.5-2 yd 90, 2-3 yd 4, 3-5 yd none, 5-10 yd 79, over 10 yd 23. The bound lies in the empty band.
inline constexpr float DROP_YARDS = 4.0f;

// Above (pathing-4 PF18): where something hangs less than 2.5 yd over the mesh (a bar's canopy over its counter), the
// lookup starts over it and finds its top, and the way's end would set the unit up there.
// Measured offline on 12 places of the world mesh (468,195 points, how far the lookup lies over the mesh): up to 0.5 yd
// 104, 0.5-1 yd 14, 1-1.25 yd 2, 1.25-1.5 yd none, over 1.5 yd 11 under something that hangs there, and 2,175 of one
// basin whose mesh is a water surface under the only floor.
inline constexpr float RISE_YARDS = 1.5f;

// Whether a point keeps the mesh's height. above: the lookup's height over the mesh, without the unit's hover height.
// floorUnder(): whether the collision has a floor at the mesh's height or below it. Without one the floor above is the
// only one, and the mesh is wrong. It is asked only for a point over the upper bound.
template <typename FloorUnder>
bool KeepsMesh(float above, FloorUnder const& floorUnder)
{
    return above < -DROP_YARDS || (above > RISE_YARDS && floorUnder());
}
}  // namespace Acore::CornerGround

#endif
