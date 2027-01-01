// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Which pairs a table without room for all of them keeps.

#ifndef MAUL3D_SRC_PAIR_RANK_H
#define MAUL3D_SRC_PAIR_RANK_H

#include "shape_bounds.h"
#include "world_internal.h"

// The lower, the sooner a pair is kept:
// 1. What touched in the last step, and of that what touches something that does not give way.
// 2. What is in the box of a mesh, a height field or a voxel chunk, which says little of how
//    near its surface is.
// 3. What reaches another thing that does not give way, or a plane.
// 4. What else is near, and last the planes that are out of reach.
// Of 3 and 4 those come first whose boxes, which hold the whole way through the step, are
// deeper in each other, or whose box is deeper in the plane, as a part of the smaller one. All of
// it follows from the world's state, whatever order the pairs are found in, and is worked out in
// double by the same code in every build.
uint32_t m3RankPair(const m3World* world, uint64_t key);

enum
{
    M3_RANK_STEPS = 1000000, // of the depth
    M3_RANK_TOUCHES = 1,     // and below
    M3_RANK_UNKNOWN = 2,
    M3_RANK_HELD = 3,
    M3_RANK_NEAR = M3_RANK_HELD + M3_RANK_STEPS + 1
};

// A shape's box at the start of the step, worked out once while the step looks for its pairs:
// a mesh's takes all its vertices.
const m3Aabb3d* m3RankBox(const m3World* world, int32_t shape);

// Makes a full table a heap, the pair to drop first on top: of the highest rank, and of
// those with the highest key.
void m3HeapPairs(const m3World* world, uint64_t* keys, uint32_t* ranks, int32_t count);

// Adds a pair to such a heap, which drops one.
void m3PushPairHeap(const m3World* world, uint64_t* keys, uint32_t* ranks, int32_t count,
                    uint64_t key);

#endif // MAUL3D_SRC_PAIR_RANK_H
