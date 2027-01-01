// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Rays at the places where hulls meet (ray_seam.c).

#ifndef MAUL3D_SRC_RAY_SEAM_H
#define MAUL3D_SRC_RAY_SEAM_H

#include "ray_hull.h"
#include "world_internal.h"

enum
{
    M3_RAY_PASSES = 16
};

// The nearest of a ray's passes.
typedef struct m3RaySeams
{
    float slack; // what counts as rounding for all, or 0: for each hull its own
    int32_t count;
    m3HullPass passes[M3_RAY_PASSES];
} m3RaySeams;

// Where a hull stops a ray, as part of a surface without a gap.
typedef struct m3SeamStop
{
    int32_t shape;
    float fraction;
    m3Vec3 normal; // in the world
} m3SeamStop;

// Whether a ray has passed anything, and then has to look once more for all that is as close to
// it as the roughest of what it passed.
M3_NODISCARD bool m3LooksAgain(m3RaySeams* seams);

// Notes a pass, in any order; of too many the nearest stay.
void m3NotePass(m3RaySeams* seams, const m3HullPass* pass);

// The places where passes close the way of a ray along d, one a hull at the most, and how many.
M3_NODISCARD int32_t m3FindSeamStops(const m3RaySeams* seams, m3Vec3 d,
                                     m3SeamStop stops[M3_RAY_PASSES]);

#endif // MAUL3D_SRC_RAY_SEAM_H
