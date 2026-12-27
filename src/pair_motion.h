// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// How the two bodies of a pair go on in the step, and when one of their
// contacts is met on the way (contact_ahead.c, contact_meet.c).

#ifndef MAUL3D_SRC_PAIR_MOTION_H
#define MAUL3D_SRC_PAIR_MOTION_H

#include "world_internal.h"

#include <float.h>

// A body's motion in the step, with the mean of what gravity adds to it over
// the substeps: each moves the body at the speed it ends with. What holds the
// body changes v on the way; the body had gone some way until then.
typedef struct m3Motion
{
    int32_t body;
    m3Transform start;
    m3Vec3 v;
    m3Vec3 w;
    m3Vec3 gone;
    float since;
} m3Motion;

static inline m3Motion m3MotionOf(const m3World* world, int32_t body, float dt, float h)
{
    m3Motion m = {body,
                  world->bodies.transforms[body],
                  world->bodies.linearVelocities[body],
                  world->bodies.angularVelocities[body],
                  {0.0f, 0.0f, 0.0f},
                  0.0f};
    if (world->bodies.types[body] == (uint8_t)m3_dynamicBody)
    {
        float fall = 0.5f * (dt + h) * world->bodies.gravityScales[body];
        m.v = m3Add3(m.v, m3MulSV3(fall, world->gravity));
    }
    uint8_t locks = world->bodies.bodyLocks[body];
    m.v = (m3Vec3){(locks & 1u) != 0 ? 0.0f : m.v.x, (locks & 2u) != 0 ? 0.0f : m.v.y,
                   (locks & 4u) != 0 ? 0.0f : m.v.z};
    m.w = (m3Vec3){(locks & 8u) != 0 ? 0.0f : m.w.x, (locks & 16u) != 0 ? 0.0f : m.w.y,
                   (locks & 32u) != 0 ? 0.0f : m.w.z};
    return m;
}

// How far a body's center has gone after a time.
static inline m3Vec3 m3GoneAfter(const m3Motion* m, float t)
{
    return m3Add3(m->gone, m3MulSV3(t - m->since, m->v));
}

// Where a body is after a time, turned about its center of mass.
static inline m3Transform m3PoseAfter(const m3World* world, const m3Motion* m, float t)
{
    m3Vec3 center = world->bodies.localCenters[m->body];
    m3Quat q = m3IntegrateRotation(m->start.q, m3MulSV3(t, m->w));
    m3Vec3 from = m3RotateVec3(m->start.q, center);
    m3Vec3 to = m3RotateVec3(q, center);
    m3Vec3 gone = m3GoneAfter(m, t);
    m3Transform xf = {{m->start.p.x + (double)(from.x - to.x) + (double)gone.x,
                       m->start.p.y + (double)(from.y - to.y) + (double)gone.y,
                       m->start.p.z + (double)(from.z - to.z) + (double)gone.z},
                      q};
    return xf;
}

static inline void m3MoveBodyTo(m3World* world, const m3Motion* m, float t)
{
    world->bodies.transforms[m->body] = m3PoseAfter(world, m, t);
}

// How fast a point of a contact goes: B's against A's.
static inline m3Vec3 m3WayOf(const m3Motion* a, const m3Motion* b, const m3ManifoldPoint* p)
{
    return m3Sub3(m3Add3(b->v, m3Cross3(b->w, p->anchorB)),
                  m3Add3(a->v, m3Cross3(a->w, p->anchorA)));
}

// When the first of a contact's points meets its plane: at once if one is
// there already, FLT_MAX if none ever is. aside is how fast that point goes
// along the plane.
static inline float m3MeetsAt(const m3Manifold* manifold, const m3Motion* a, const m3Motion* b,
                              float* aside)
{
    float first = FLT_MAX;
    *aside = 0.0f;
    for (int32_t k = 0; k < manifold->pointCount; ++k)
    {
        const m3ManifoldPoint* p = &manifold->points[k];
        m3Vec3 way = m3WayOf(a, b, p);
        float closing = -m3Dot3(way, manifold->normal);
        float t =
            p->separation <= 0.0f ? 0.0f : (closing > 0.0f ? p->separation / closing : FLT_MAX);
        if (t < first)
        {
            first = t;
            *aside = m3Length3(m3Add3(way, m3MulSV3(closing, manifold->normal)));
        }
    }
    return first;
}

#endif
