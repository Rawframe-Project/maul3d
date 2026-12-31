// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The bodies that move, in slot order. Most bodies of a large world stand or sleep, so a
// pass over the ones that move reads their types and their sleep eight at a time. It
// asks the world as it is, so nothing has to be kept in step with it.

#ifndef MAUL3D_SRC_MOVING_H
#define MAUL3D_SRC_MOVING_H

#include "solver_math.h"
#include "world_internal.h"

#include <string.h>

// Whether a body can move: a kinematic one, or a dynamic one that is awake.
M3_NODISCARD static inline bool m3CanMove(const m3World* world, int32_t body)
{
    uint8_t type = world->bodies.types[body];
    return type == (uint8_t)m3_kinematicBody ||
           (type == (uint8_t)m3_dynamicBody && world->bodies.awake[body] != 0);
}

// Up to eight bytes from one place on, one for each of the slots of a list, the rest zero.
static inline uint64_t m3EightBytes(const uint8_t* from, int32_t left)
{
    uint64_t bytes = 0;
    if (left >= 8)
    {
        memcpy(&bytes, from, 8);
        return bytes;
    }
    for (int32_t k = 0; k < left; ++k)
    {
        bytes |= (uint64_t)from[k] << (8 * k);
    }
    return bytes;
}

// The bodies of up to eight slots from one on that can move, dead slots too: a one in the
// lowest bit of each body's byte. A type is 0 for a static body, 1 for a kinematic one and
// 2 for a dynamic one.
static inline uint64_t m3MovingBytes(const m3World* world, int32_t from, int32_t left)
{
    uint64_t types = m3EightBytes(world->bodies.types + from, left);
    uint64_t awake = m3EightBytes(world->bodies.awake + from, left);
    return (types | ((types >> 1) & awake)) & 0x0101010101010101u;
}

// A walk over the live bodies that can move, in slot order. It reads eight bodies ahead, so
// what it does with one may not change whether a later one can move.
typedef struct m3MovingWalk
{
    uint64_t left; // of the eight slots before next
    int32_t next;
    int32_t end;
} m3MovingWalk;

// Reads on to the next eight slots where somebody moves. False at the end.
M3_NODISCARD bool m3WalkOn(const m3World* world, m3MovingWalk* walk);

// The next body of a walk, or -1.
static inline int32_t m3NextMoving(const m3World* world, m3MovingWalk* walk)
{
    while (walk->left != 0 || m3WalkOn(world, walk))
    {
        int32_t body = walk->next - 8 + (__builtin_ctzll(walk->left) >> 3);
        walk->left &= walk->left - 1;
        if (world->bodies.bodyPool.alive[body] != 0)
        {
            return body;
        }
    }
    return -1;
}

// Goes through the bodies of the slots begin to end that can move.
// NOLINTBEGIN(bugprone-macro-parentheses): i is the name of what it declares.
#define M3_EACH_MOVING(world, i, begin, end)                                                       \
    for (m3MovingWalk walk_##i = {0, (begin), (end)}, *w_##i = &walk_##i; w_##i != NULL;           \
         w_##i = NULL)                                                                             \
        for (int32_t i = m3NextMoving((world), w_##i); i >= 0; i = m3NextMoving((world), w_##i))
// NOLINTEND(bugprone-macro-parentheses)

// Where a body was as the step began.
static inline void m3StartOf(const m3World* world, int32_t body, const m3Starts* starts,
                             m3Pos3* center, m3Quat* rotation)
{
    if (starts->has[body] != 0)
    {
        *center = starts->centers[body];
        *rotation = starts->rotations[body];
        return;
    }
    const m3Transform* at = &world->bodies.transforms[body];
    m3Vec3 arm = m3RotateVec3(at->q, world->bodies.localCenters[body]);
    *center = (m3Pos3){at->p.x + (double)arm.x, at->p.y + (double)arm.y, at->p.z + (double)arm.z};
    *rotation = at->q;
}

// The center of mass of a body as the step began. One that woke in the step, as when its
// joint broke, has no start of its own: it is where it was.
static inline m3Pos3 m3CenterBefore(const m3World* world, int32_t body, const m3Starts* starts)
{
    m3Pos3 center;
    m3Quat rotation;
    m3StartOf(world, body, starts, &center, &rotation);
    return center;
}

// The pose of a body as the step began, from its center of mass there.
static inline m3Transform m3PoseBefore(const m3World* world, int32_t body, const m3Starts* starts)
{
    m3Transform pose;
    m3StartOf(world, body, starts, &pose.p, &pose.q);
    m3Vec3 arm = m3RotateVec3(pose.q, world->bodies.localCenters[body]);
    pose.p.x -= (double)arm.x;
    pose.p.y -= (double)arm.y;
    pose.p.z -= (double)arm.z;
    return pose;
}

#endif // MAUL3D_SRC_MOVING_H
