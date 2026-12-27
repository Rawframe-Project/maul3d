// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The soft bodies' cull (softbody_cull.c): which shapes no particle inside a
// box can reach in a substep. Most shapes are far from any soft body, and other
// threads have just moved them. So a stage of the solver looks at all of them
// on every thread, against the boxes the particles are expected in, and the
// soft bodies ask after those that are left.

#ifndef MAUL3D_SRC_SOFTBODY_CULL_H
#define MAUL3D_SRC_SOFTBODY_CULL_H

#include "world_internal.h"

// A sphere in the shape's local frame, center *center and the returned
// radius, that holds every point a particle must come within its radius
// of to be projected; -1 for the kinds without one (planes and hulls).
float m3SoftShapeBound(const m3World* world, int32_t shape, uint8_t stype, m3Vec3* center);

// The square of how far from the center of such a sphere a particle is out of reach,
// with the rounding of the tests kept in hand.
double m3SoftSafeSquare(m3Vec3 center, float bound, float radius);

// Whether no particle inside [lo, hi] can reach a shape with that bound
// on a body at xf.
M3_NODISCARD bool m3SoftShapeOutOfReach(const m3Transform* xf, m3Vec3 center, float bound,
                                        float radius, const double lo[3], const double hi[3]);

// Whether one of the hull's faces keeps every particle inside [lo, hi]
// out of its reach.
M3_NODISCARD bool m3SoftHullOutOfReach(const m3World* world, int32_t shape, const m3Transform* xf,
                                       float radius, const double lo[3], const double hi[3]);

// Whether no particle inside [lo, hi] can reach a shape of any kind.
M3_NODISCARD bool m3SoftMisses(const m3World* world, int32_t shape, const m3Transform* xf,
                               float radius, const double lo[3], const double hi[3]);

// Grow [lo, hi] to hold p.
static inline void m3SoftGrowBox(double lo[3], double hi[3], m3Pos3 p)
{
    lo[0] = p.x < lo[0] ? p.x : lo[0];
    lo[1] = p.y < lo[1] ? p.y : lo[1];
    lo[2] = p.z < lo[2] ? p.z : lo[2];
    hi[0] = p.x > hi[0] ? p.x : hi[0];
    hi[1] = p.y > hi[1] ? p.y : hi[1];
    hi[2] = p.z > hi[2] ? p.z : hi[2];
}

// Where a soft body's particles are expected in the next substep. One that goes
// further is no error: what leaves the box is tested against every shape.
typedef struct m3SoftBox
{
    double lo[3];
    double hi[3];
} m3SoftBox;

// The boxes of all soft bodies by slot, from where their particles are and how
// they went in the last substep.
void m3ExpectSoftBodies(const m3World* world, m3SoftBox* boxes);

M3_NODISCARD bool m3SoftBoxHolds(const m3SoftBox* box, const double lo[3], const double hi[3]);

// Marks the shapes that a particle inside those boxes may reach.
typedef struct m3SoftLook
{
    const m3World* world;
    const m3SoftBox* boxes;
    uint8_t* near;
} m3SoftLook;

void m3SoftLookRange(int32_t begin, int32_t end, void* context);

#endif
