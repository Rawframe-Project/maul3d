// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Contacts of bodies that meet within the step (contact_meet.c).

#ifndef MAUL3D_SRC_CONTACT_MEET_H
#define MAUL3D_SRC_CONTACT_MEET_H

#include "world_internal.h"

// Whether two bodies may come further together within dt than a contact holds
// them apart. How far is a sum of three, whose square is at most three times
// the sum of theirs. Most pairs lie still, so this comes first.
M3_NODISCARD static inline bool m3MayComeFar(const m3World* world, int32_t shapeA, int32_t shapeB,
                                             float dt)
{
    const m3Bodies* bodies = &world->bodies;
    int32_t a = world->shapes.shapeBody[shapeA];
    int32_t b = world->shapes.shapeBody[shapeB];
    m3Vec3 v = m3Sub3(bodies->linearVelocities[b], bodies->linearVelocities[a]);
    m3Vec3 wA = bodies->angularVelocities[a];
    m3Vec3 wB = bodies->angularVelocities[b];
    float rA = bodies->maxExtents[a];
    float rB = bodies->maxExtents[b];
    float squares = m3Dot3(v, v) + rA * rA * m3Dot3(wA, wA) + rB * rB * m3Dot3(wB, wB);
    return 3.0f * dt * dt * squares > M3_AABB_MARGIN * M3_AABB_MARGIN;
}

// The manifold of two such shapes as m3CollidePair gives it, but two hulls, or
// a hull and a plane, that meet within dt get the whole contact they will have
// then.
m3Manifold m3CollideOnTheWay(m3World* world, int32_t shapeA, int32_t shapeB, float dt,
                             m3FurtherList* further);

#endif // MAUL3D_SRC_CONTACT_MEET_H
