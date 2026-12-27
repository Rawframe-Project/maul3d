// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// A contact holds bodies that are up to 2 cm apart. A box that falls at 5 m/s
// goes 8 cm in a step, so that it was found only when it stood in the ground,
// or with one corner within the 2 cm and the others not: it was pushed out at
// an angle, and a box that had fallen flat slid and rocked.
//
// So hulls that come together faster than that are looked for as far as they
// come in the step. But a contact is a plane without an end, and one that holds
// a body which only passes by would turn it aside. Whether the two meet is
// asked where they will be then: only if they touch there does the contact
// count. What misses, by however little, keeps the contact it has now.

#include "contact_meet.h"

#include "manifold.h"
#include "narrowphase.h"
#include "pair_motion.h"
#include "shape_state.h"

// Whether two hulls touch after a time.
M3_NODISCARD static bool TouchAfter(const m3World* world, const int32_t shapes[2],
                                    const m3Motion motions[2], float t)
{
    const float touch = 0.002f; // the first point turns a little on its way
    m3Transform a = m3ShapeOnBody(world, shapes[0], m3PoseAfter(world, &motions[0], t));
    m3Transform b = m3ShapeOnBody(world, shapes[1], m3PoseAfter(world, &motions[1], t));
    m3Quat back = {-a.q.x, -a.q.y, -a.q.z, a.q.w};
    m3Vec3 between = {(float)(b.p.x - a.p.x), (float)(b.p.y - a.p.y), (float)(b.p.z - a.p.z)};
    m3Manifold then = m3CollideHulls(m3ShapeHull(world, shapes[0]), m3ShapeHull(world, shapes[1]),
                                     m3MulQuat(back, b.q), m3InvRotateVec3(a.q, between), touch);
    return then.pointCount > 0;
}

// The whole contact of a pair that comes that far together, if it meets, or
// none where it is further apart than it comes. False where the contact it has
// now is the one.
M3_NODISCARD static bool Meets(const m3World* world, const int32_t shapes[2], float reach, float dt,
                               m3Manifold* contact)
{
    const m3Shapes* s = &world->shapes;
    // A sensor tells what is there, not what comes.
    if (s->shapeSensor[shapes[0]] != 0 || s->shapeSensor[shapes[1]] != 0 ||
        !m3CollideWithin(world, shapes[0], shapes[1], reach, contact))
    {
        return false;
    }
    if (contact->pointCount == 0)
    {
        return true;
    }
    const m3Motion motions[2] = {m3MotionOf(world, s->shapeBody[shapes[0]], dt, 0.0f),
                                 m3MotionOf(world, s->shapeBody[shapes[1]], dt, 0.0f)};
    float aside;
    float meets = m3MeetsAt(contact, &motions[0], &motions[1], &aside);
    // What touches now has met already, and a plane has no end: what comes to
    // it meets it.
    bool hulls = s->shapeType[shapes[0]] == (uint8_t)m3_hullShape &&
                 s->shapeType[shapes[1]] == (uint8_t)m3_hullShape;
    return meets <= 0.0f || (meets <= dt && (!hulls || TouchAfter(world, shapes, motions, meets)));
}

m3Manifold m3CollideOnTheWay(m3World* world, int32_t shapeA, int32_t shapeB, float dt,
                             m3FurtherList* further)
{
    const m3Bodies* bodies = &world->bodies;
    int32_t a = world->shapes.shapeBody[shapeA];
    int32_t b = world->shapes.shapeBody[shapeB];
    float speed = m3Length3(m3Sub3(bodies->linearVelocities[b], bodies->linearVelocities[a])) +
                  m3Length3(bodies->angularVelocities[a]) * bodies->maxExtents[a] +
                  m3Length3(bodies->angularVelocities[b]) * bodies->maxExtents[b];
    float reach = m3MinF(dt * speed, M3_MEET_REACH);
    const int32_t shapes[2] = {shapeA, shapeB};
    m3Manifold contact;
    if (reach > M3_SPECULATIVE_DISTANCE && Meets(world, shapes, reach, dt, &contact))
    {
        return contact;
    }
    return m3CollidePair(world, shapeA, shapeB, further);
}
