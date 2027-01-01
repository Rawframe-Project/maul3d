// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The search for a step's pairs: which two shapes may pair at all, and which
// of them have boxes that overlap.

#ifndef MAUL3D_SRC_PAIR_SEARCH_H
#define MAUL3D_SRC_PAIR_SEARCH_H

#include "shape_bounds.h"
#include "world_internal.h"

M3_NODISCARD static inline bool m3BoundsOverlap(const m3Aabb3d* a, const m3Aabb3d* b)
{
    return a->lo[0] <= b->hi[0] && b->lo[0] <= a->hi[0] && a->lo[1] <= b->hi[1] &&
           b->lo[1] <= a->hi[1] && a->lo[2] <= b->hi[2] && b->lo[2] <= a->hi[2];
}

// Whether shapes i and j may touch: the one pair rule the broadphase and
// the continuous phase both ask, so they cannot drift apart.
M3_NODISCARD bool m3PairAllowed(const m3World* world, int32_t i, int32_t j);

// A pair is hot when either endpoint is an awake dynamic
// body. Cold pairs (sleeping-sleeping, static-sleeping, plane-
// sleeping) cannot change until something wakes, so they ride the
// frozen buffer instead of being re-discovered every step.
M3_NODISCARD static inline bool m3PairHot(const m3World* world, int32_t i, int32_t j)
{
    // Kinematic bodies (characters, platforms) move without ever
    // sleeping: they are hot whenever awake, or a walker would glide
    // through a sleeping crate it had never met (the first cut said
    // "dynamic" here and five suites said otherwise).
    int32_t bodyI = world->shapes.shapeBody[i];
    int32_t bodyJ = world->shapes.shapeBody[j];
    if (world->bodies.types[bodyI] != (uint8_t)m3_staticBody && world->bodies.awake[bodyI] != 0)
    {
        return true;
    }
    return world->bodies.types[bodyJ] != (uint8_t)m3_staticBody && world->bodies.awake[bodyJ] != 0;
}

// Adds a pair to a full table, which keeps those that rank first (pair_rank.h)
// in whatever order they come.
void m3PushPairFull(m3World* world, uint64_t key);

// Adds a pair to the table, by its key or by its shapes.
static inline void m3PushPair(m3World* world, uint64_t key)
{
    m3Contacts* contacts = &world->contacts;
    if (contacts->pairCount < contacts->pairCapacity)
    {
        contacts->pairKeys[contacts->pairCount++] = key;
        return;
    }
    m3PushPairFull(world, key);
}

void m3EmitPair(m3World* world, int32_t i, int32_t j);

// What the search of one step works on, in the scratch.
typedef struct m3PairScan
{
    m3Aabb3d* bounds;    // per shape, fresh, where filled says so
    uint8_t* filled;     // per shape, 2 for one that goes far in the step
    int32_t* moving;     // the shapes of the tree on awake bodies that can move, ascending
    int32_t movingCount; // which have their bounds from the start
    float dt;
} m3PairScan;

// False on a short scratch, which the world's sizing rules out.
M3_NODISCARD bool m3BeginPairScan(m3World* world, float dt, m3PairScan* scan);

// Adds each hot pair of shapes in the tree whose fresh bounds overlap.
void m3FindTreePairs(m3World* world, m3PairScan* scan);
int64_t m3PairSearchScratchBytes(int32_t shapeCapacity, int32_t pairCapacity);

#endif
