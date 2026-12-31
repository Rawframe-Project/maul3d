// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// How far the bodies went in a step: which of them moved fast enough to be
// swept, and which may have left their boxes in the tree, which stands as the
// step began.

#ifndef MAUL3D_SRC_FAST_BODIES_H
#define MAUL3D_SRC_FAST_BODIES_H

#include "contact_constraint.h"
#include "distance.h"
#include "moving.h"
#include "shape_bounds.h"
#include "world_internal.h"

// Marks of a body, one byte for each.
enum
{
    m3_markDeep = 1,     // in a static shape further than half its thickness
    m3_markFast = 2,     // moved further than half its thinnest extent
    m3_markStray = 4,    // may have been outside a box of its own in the tree
    m3_markFree = 16,    // an awake bullet that flies free
    m3_markStopped = 32, // did not end where its way led
    m3_markMoved = 64,   // moved further than the margin of its boxes
};

// What a fast bullet that flies free met by itself, before anything takes it along.
typedef struct m3BulletHit
{
    int32_t met; // or -1
    float fraction;
    int32_t touches; // the one body it has a contact with, or -1 for none
} m3BulletHit;

// Whether a body stays where it is in this step: a static one, one that sleeps, or a
// kinematic one at rest.
M3_NODISCARD static inline bool m3Stands(const m3World* world, int32_t body)
{
    const m3Bodies* bodies = &world->bodies;
    m3Vec3 v = bodies->linearVelocities[body];
    m3Vec3 w = bodies->angularVelocities[body];
    return bodies->types[body] == (uint8_t)m3_staticBody || bodies->awake[body] == 0 ||
           (bodies->types[body] == (uint8_t)m3_kinematicBody &&
            m3Dot3(v, v) + m3Dot3(w, w) == 0.0f);
}

// A body's sweep from where the step found it, relative to base so the kernels see
// small floats.
static inline m3Sweep m3SweepFrom(const m3World* world, int32_t body, m3Pos3 start, m3Quat rotation,
                                  m3Pos3 base)
{
    m3Sweep sweep;
    sweep.q1 = rotation;
    sweep.localCenter = world->bodies.localCenters[body];
    sweep.c1 =
        (m3Vec3){(float)(start.x - base.x), (float)(start.y - base.y), (float)(start.z - base.z)};
    m3Vec3 rlc = m3RotateVec3(world->bodies.transforms[body].q, world->bodies.localCenters[body]);
    sweep.c2 = (m3Vec3){(float)(world->bodies.transforms[body].p.x + (double)rlc.x - base.x),
                        (float)(world->bodies.transforms[body].p.y + (double)rlc.y - base.y),
                        (float)(world->bodies.transforms[body].p.z + (double)rlc.z - base.z)};
    sweep.q2 = world->bodies.transforms[body].q;
    return sweep;
}

static inline m3Sweep m3BodySweep(const m3World* world, int32_t body, const m3Starts* starts,
                                  m3Pos3 base)
{
    m3Pos3 start;
    m3Quat rotation;
    m3StartOf(world, body, starts, &start, &rotation);
    return m3SweepFrom(world, body, start, rotation, base);
}

// The most any point of a body moves over a sweep of it that goes along way:
// that way plus the arc its farthest point can go.
float m3SweepReach(const m3World* world, int32_t body, const m3Sweep* sweep, m3Vec3 way);

// Adds the marks of those of the movers that moved fast or may have left their boxes.
// Only bullets are swept against bodies that move, so without one that is awake
// none counts as a stray. soft has the marks of what soft bodies touched in the step
// (softbody_push.h), and hits gets what each bullet touches. Returns whether there is one.
M3_NODISCARD bool m3MarkFastBodies(m3World* world, const int32_t* movers, int32_t moverCount,
                                   const m3Starts* starts, const m3ContactPlan* solved,
                                   const uint8_t* soft, uint8_t* marks, m3BulletHit* hits);

// Grows the boxes of the strays in the tree to all of their way, for the bullets
// to find them, and gives them new ones when the bullets are through.
M3_NODISCARD bool m3GrowStrays(m3World* world, const m3Starts* starts, const uint8_t* marks);

// The same for what crosses the way on which a bullet is taken along, which may lead far
// from its own. None of those is near the way of any bullet by itself, or it had its mark.
void m3GrowAcross(m3World* world, const m3Starts* starts, const m3Aabb3d* way, uint8_t* marks);

void m3RenewStrays(m3World* world, const uint8_t* marks);

#endif // MAUL3D_SRC_FAST_BODIES_H
