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

#ifndef AZEROTHCORE_CHUNK_PASS_H
#define AZEROTHCORE_CHUNK_PASS_H

// A continent's pass in chunk order (map-chunks batch C; MapUpdate.Chunks not 0 on maps 0, 1, 530, 571): Map holds
// one per continent from its first chunked pass and Map::UpdateChunked runs it. Included by Map.cpp and
// ChunkPass.cpp only. MC9c: the frame; the pass still runs in list order.
class ChunkPass
{
public:
    ChunkPass() = default;
    ChunkPass(ChunkPass const&) = delete;
    ChunkPass& operator=(ChunkPass const&) = delete;
};

#endif
