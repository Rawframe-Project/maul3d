// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Rays at the places where hulls meet (ray_seam.c).

#ifndef MAUL3D_SRC_RAY_SEAM_H
#define MAUL3D_SRC_RAY_SEAM_H

#include "world_internal.h"

enum
{
    M3_RAY_PASSES = 16
};

// How a ray passes a hull by no more than rounding: on this part of its way it is within that
// of it.
typedef struct m3HullPass
{
    int32_t shape;
    bool sensor;
    bool comes; // from outside: false where the ray begins within rounding of the hull
    float from; // fractions of the ray
    float until;
    float fraction; // where it meets the face that it would enter by, if it comes
    m3Vec3 normal;  // of that face, in the world
    m3Vec3 side;    // from the hull to the ray, in the world, of any length
} m3HullPass;

// The nearest of a ray's passes.
typedef struct m3RaySeams
{
    int32_t count;
    m3HullPass passes[M3_RAY_PASSES];
} m3RaySeams;

// Notes a pass, in any order; of too many the nearest stay.
void m3NotePass(m3RaySeams* seams, const m3HullPass* pass);

// Whether the hull of a pass stops a ray along d as it comes to it, as the last part of a
// surface without a gap, and at which fraction.
M3_NODISCARD bool m3SeamStops(const m3RaySeams* seams, int32_t pass, m3Vec3 d, float* fraction);

#endif // MAUL3D_SRC_RAY_SEAM_H
