// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
// Copyright (c) 2025 Erin Catto (Box3D)
//
// A body on its way over a step, and what it is swept against.
//
// Altered from Box3D's solver.c.
// Theirs: which bodies sweep against what.
// Ours: surfaces that are always swept, what takes a bullet along, and vetoed pairs.
// Their license is in LICENSES/MIT-box3d.txt.

#include "sweeper.h"

#include "fast_bodies.h"
#include "manifold.h"
#include "pair_search.h"

#include <string.h>

// Whether the fast shape sweeps against shape at all: only a pair the
// narrowphase would let touch, never a bullet or a sensor, and moving
// bodies only for a bullet. Static surfaces are always swept.
bool m3SweepsAgainst(const m3Sweeper* sw, int32_t shape)
{
    const m3World* world = sw->world;
    int32_t body = world->shapes.shapeBody[shape];
    uint8_t type = world->shapes.shapeType[shape];
    if (world->bodies.bulletFlags[body] != 0 || world->shapes.shapeSensor[shape] != 0 ||
        !m3PairAllowed(world, sw->shape, shape))
    {
        return false;
    }
    if (type == (uint8_t)m3_voxelChunkShape || type == (uint8_t)m3_meshShape ||
        type == (uint8_t)m3_heightFieldShape)
    {
        return true;
    }
    return world->bodies.types[body] == (uint8_t)m3_staticBody || sw->bullet ||
           (sw->carrier >= 0 && sw->carrier != body);
}

// Whether a pair is in a part of the step's list, which is in ascending pair
// order.
M3_NODISCARD static bool Listed(const m3ContactConstraint* list, int32_t from, int32_t to,
                                int32_t pair)
{
    int32_t end = to;
    while (from < to)
    {
        int32_t middle = from + (to - from) / 2;
        bool below = list[middle].manifoldIndex < pair;
        from = below ? middle + 1 : from;
        to = below ? to : middle;
    }
    return from < end && list[from].manifoldIndex == pair;
}

// Whether the step found two shapes touching and has them neither among the
// contacts it solved nor among those it set aside: the host's pre-solve
// callback let them pass, as a one-way platform does.
bool m3IsVetoed(const m3Sweeper* sw, int32_t shapeA, int32_t shapeB)
{
    const m3Contacts* contacts = &sw->world->contacts;
    uint64_t low = (uint64_t)(shapeA < shapeB ? shapeA : shapeB);
    uint64_t high = (uint64_t)(shapeA < shapeB ? shapeB : shapeA);
    uint64_t key = low << 32 | high;
    int32_t pair = 0;
    for (int32_t to = contacts->pairCount; pair < to;)
    {
        int32_t middle = pair + (to - pair) / 2;
        bool below = contacts->pairKeys[middle] < key;
        pair = below ? middle + 1 : pair;
        to = below ? to : middle;
    }
    if (pair == contacts->pairCount || contacts->pairKeys[pair] != key ||
        contacts->manifolds[pair].pointCount == 0)
    {
        return false;
    }
    const m3ContactPlan* solved = sw->solved;
    return !Listed(solved->constraints, 0, solved->count, pair) &&
           !Listed(solved->constraints, solved->count, solved->listed, pair);
}

m3Sweeper m3MakeSweeper(m3World* world, int32_t body, const m3Pos3* com0, const m3Quat* rot0,
                        const m3ContactPlan* solved)
{
    m3Sweeper sw;
    memset(&sw, 0, sizeof(sw));
    sw.solved = solved;
    sw.world = world;
    sw.com0 = com0;
    sw.rot0 = rot0;
    sw.body = body;
    sw.base = com0[body];
    sw.fraction = 1.0f;
    sw.met = -1;
    sw.asked = -1;
    sw.carrier = -1;
    sw.rests = -1;
    sw.stopper = -1;
    sw.bullet = world->bodies.bulletFlags[body] != 0;
    sw.sweep = m3BodySweep(world, body, com0, rot0, sw.base);
    return sw;
}
