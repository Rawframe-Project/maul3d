// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen

#include "pair_rank.h"

#include "shape_bounds.h"
#include "shape_state.h"

#include <float.h>
#include <math.h>

// Whether the pair had a manifold in the last step. While a step looks for its pairs, the
// manifolds lie in the order of the last step's keys.
M3_NODISCARD static bool Touched(const m3Contacts* contacts, uint64_t key)
{
    int32_t from = 0;
    int32_t to = contacts->stashPairCount;
    while (from < to)
    {
        int32_t middle = from + (to - from) / 2;
        bool below = contacts->stashPairKeys[middle] < key;
        from = below ? middle + 1 : from;
        to = below ? to : middle;
    }
    return from < contacts->stashPairCount && contacts->stashPairKeys[from] == key &&
           contacts->manifolds[from].pointCount > 0;
}

const m3Aabb3d* m3RankBox(const m3World* world, int32_t shape)
{
    const m3Contacts* contacts = &world->contacts;
    if (contacts->rankBoxed[shape] == 0)
    {
        contacts->rankBoxes[shape] = m3ShapeBounds(world, shape);
        contacts->rankBoxed[shape] = 1;
    }
    return &contacts->rankBoxes[shape];
}

// The box of a shape, as far as it goes in the step.
static m3Aabb3d WayBox(const m3World* world, int32_t shape)
{
    m3Aabb3d box = *m3RankBox(world, shape);
    m3Vec3 v = m3MulSV3(world->contacts.rankDt,
                        world->bodies.linearVelocities[world->shapes.shapeBody[shape]]);
    const double way[3] = {(double)v.x, (double)v.y, (double)v.z};
    for (int32_t k = 0; k < 3; ++k)
    {
        box.lo[k] += fmin(way[k], 0.0);
        box.hi[k] += fmax(way[k], 0.0);
    }
    return box;
}

static double Thinnest(const m3Aabb3d* box)
{
    return fmin(box->hi[0] - box->lo[0], fmin(box->hi[1] - box->lo[1], box->hi[2] - box->lo[2]));
}

// How deep a box is in the solid side of a plane, at most.
static double DepthInPlane(const m3World* world, int32_t plane, const m3Aabb3d* box)
{
    double offset;
    m3Vec3 normal = m3PlaneWorld(world, plane, &offset);
    const double n[3] = {(double)normal.x, (double)normal.y, (double)normal.z};
    double deep = offset;
    for (int32_t k = 0; k < 3; ++k)
    {
        deep -= n[k] * (n[k] > 0.0 ? box->lo[k] : box->hi[k]);
    }
    return deep;
}

static double DepthInBox(const m3Aabb3d* a, const m3Aabb3d* b)
{
    double deep = DBL_MAX;
    for (int32_t k = 0; k < 3; ++k)
    {
        deep = fmin(deep, fmin(a->hi[k], b->hi[k]) - fmax(a->lo[k], b->lo[k]));
    }
    return deep;
}

uint32_t m3RankPair(const m3World* world, uint64_t key)
{
    const int32_t shapes[2] = {(int32_t)(key >> 32), (int32_t)(key & 0xFFFFFFFFu)};
    bool held = false;
    bool ground = false;
    int32_t plane = -1; // which of the two
    for (int32_t k = 0; k < 2; ++k)
    {
        uint8_t type = world->shapes.shapeType[shapes[k]];
        held = held ||
               world->bodies.types[world->shapes.shapeBody[shapes[k]]] != (uint8_t)m3_dynamicBody;
        ground = ground || type == (uint8_t)m3_meshShape || type == (uint8_t)m3_heightFieldShape ||
                 type == (uint8_t)m3_voxelChunkShape;
        plane = type == (uint8_t)m3_planeShape ? k : plane;
    }
    if (Touched(&world->contacts, key))
    {
        return held ? 0u : (uint32_t)M3_RANK_TOUCHES;
    }
    if (ground)
    {
        return M3_RANK_UNKNOWN;
    }
    double deep;
    double size;
    if (plane >= 0)
    {
        m3Aabb3d box = WayBox(world, shapes[1 - plane]);
        deep = DepthInPlane(world, shapes[plane], &box);
        size = Thinnest(&box);
    }
    else
    {
        m3Aabb3d a = WayBox(world, shapes[0]);
        m3Aabb3d b = WayBox(world, shapes[1]);
        deep = DepthInBox(&a, &b);
        size = fmin(Thinnest(&a), Thinnest(&b));
    }
    double part = size > 0.0 ? fmax(0.0, fmin(1.0, deep / size)) : 0.0;
    uint32_t first = held && deep > 0.0 ? (uint32_t)M3_RANK_HELD : (uint32_t)M3_RANK_NEAR;
    return first + (uint32_t)((1.0 - part) * (double)M3_RANK_STEPS);
}

// Whether the pair at one place is dropped before the one at another.
M3_NODISCARD static bool GoesFirst(const uint64_t* keys, const uint32_t* ranks, int32_t a,
                                   int32_t b)
{
    return ranks[a] > ranks[b] || (ranks[a] == ranks[b] && keys[a] > keys[b]);
}

static void SiftDown(uint64_t* keys, uint32_t* ranks, int32_t count, int32_t slot)
{
    for (;;)
    {
        int32_t high = slot;
        int32_t left = 2 * slot + 1;
        int32_t right = left + 1;
        high = left < count && GoesFirst(keys, ranks, left, high) ? left : high;
        high = right < count && GoesFirst(keys, ranks, right, high) ? right : high;
        if (high == slot)
        {
            return;
        }
        uint64_t key = keys[slot];
        uint32_t rank = ranks[slot];
        keys[slot] = keys[high];
        ranks[slot] = ranks[high];
        keys[high] = key;
        ranks[high] = rank;
        slot = high;
    }
}

void m3HeapPairs(const m3World* world, uint64_t* keys, uint32_t* ranks, int32_t count)
{
    for (int32_t i = 0; i < count; ++i)
    {
        ranks[i] = m3RankPair(world, keys[i]);
    }
    for (int32_t slot = count / 2 - 1; slot >= 0; --slot)
    {
        SiftDown(keys, ranks, count, slot);
    }
}

void m3PushPairHeap(const m3World* world, uint64_t* keys, uint32_t* ranks, int32_t count,
                    uint64_t key)
{
    uint32_t rank = m3RankPair(world, key);
    if (count > 0 && (rank < ranks[0] || (rank == ranks[0] && key < keys[0])))
    {
        keys[0] = key;
        ranks[0] = rank;
        SiftDown(keys, ranks, count, 0);
    }
}
