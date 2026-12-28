// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// How far the bodies went in a step: which of them moved fast enough to be
// swept, and which may have left their boxes in the tree, which stands as the
// step began.

#ifndef MAUL3D_SRC_FAST_BODIES_H
#define MAUL3D_SRC_FAST_BODIES_H

#include "distance.h"
#include "world_internal.h"

// Marks of a body, one byte for each.
enum
{
    m3_markDeep = 1,  // in a static shape further than half its thickness
    m3_markFast = 2,  // moved further than half its thinnest extent
    m3_markStray = 4, // may have been outside a box of its own in the tree
    m3_markRests = 8, // a bullet that has a contact, or a body that touches one
};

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

// A body's sweep over the step, relative to base so the kernels see small
// floats.
static inline m3Sweep m3BodySweep(const m3World* world, int32_t body, const m3Pos3* com0,
                                  const m3Quat* rot0, m3Pos3 base)
{
    m3Sweep sweep;
    sweep.localCenter = world->bodies.localCenters[body];
    sweep.c1 = (m3Vec3){(float)(com0[body].x - base.x), (float)(com0[body].y - base.y),
                        (float)(com0[body].z - base.z)};
    m3Vec3 rlc = m3RotateVec3(world->bodies.transforms[body].q, world->bodies.localCenters[body]);
    sweep.c2 = (m3Vec3){(float)(world->bodies.transforms[body].p.x + (double)rlc.x - base.x),
                        (float)(world->bodies.transforms[body].p.y + (double)rlc.y - base.y),
                        (float)(world->bodies.transforms[body].p.z + (double)rlc.z - base.z)};
    sweep.q1 = rot0[body];
    sweep.q2 = world->bodies.transforms[body].q;
    return sweep;
}

// The most any point of a body moves over a sweep of it that goes along way:
// that way plus the arc its farthest point can go.
float m3SweepReach(const m3World* world, int32_t body, const m3Sweep* sweep, m3Vec3 way);

// Adds the marks of the bodies that moved fast or may have left their boxes.
// Only bullets are swept against bodies that move, so without one that is awake
// none counts as a stray. Returns whether there is one.
M3_NODISCARD bool m3MarkFastBodies(m3World* world, const m3Pos3* com0, const m3Quat* rot0,
                                   uint8_t* marks);

// Grows the boxes of the strays in the tree to all of their way, for the bullets
// to find them, and gives them new ones when the bullets are through.
void m3GrowStrays(m3World* world, const m3Pos3* com0, const m3Quat* rot0, const uint8_t* marks);
void m3RenewStrays(m3World* world, const uint8_t* marks);

#endif // MAUL3D_SRC_FAST_BODIES_H
