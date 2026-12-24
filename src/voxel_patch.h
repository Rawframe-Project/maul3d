// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The points of one voxel chunk that hold a shape in one direction, from any
// number of its boxes: the corners of their patch are kept, in fixed room.

#ifndef MAUL3D_SRC_VOXEL_PATCH_H
#define MAUL3D_SRC_VOXEL_PATCH_H

#include "world_internal.h"

enum
{
    M3_PATCH_WAYS = 8 // an eighth of a turn apart: they find every corner of a patch
};

// The points furthest out in fixed ways across a normal, which are the
// corners of the patch they span.
typedef struct m3PatchCorners
{
    m3ManifoldPoint point[M3_PATCH_WAYS];
    float out[M3_PATCH_WAYS];
    bool found[M3_PATCH_WAYS];
} m3PatchCorners;

// What holds a body on the boxes that push the way the deepest contact does.
// A point that is about as deep as the deepest carries. One above that hovers
// and only stops a body that tilts, so it never takes the place of one that
// carries.
typedef struct m3VoxelPatch
{
    m3Manifold lead; // the deepest contact
    m3Vec3 t1;
    m3Vec3 t2;
    float carries; // up to this separation
    float same;    // two points no further apart are one
    bool more;     // than the lead has
    m3PatchCorners carrying;
    m3PatchCorners hovering;
} m3VoxelPatch;

static inline float m3DeepestSeparation(const m3Manifold* m)
{
    float deepest = 3.4e38f;
    for (int32_t k = 0; k < m->pointCount; ++k)
    {
        deepest = m3MinF(deepest, m->points[k].separation);
    }
    return deepest;
}

// Starts a patch with its deepest contact.
void m3BeginVoxelPatch(m3VoxelPatch* patch, const m3Manifold* lead, float cell);
// Adds a contact that pushes the way the first one does; others are left out.
void m3AddToVoxelPatch(m3VoxelPatch* patch, const m3Manifold* m);
// One contact of the patch: four of its points.
m3Manifold m3ContactOfVoxelPatch(const m3VoxelPatch* patch);

#endif // MAUL3D_SRC_VOXEL_PATCH_H
