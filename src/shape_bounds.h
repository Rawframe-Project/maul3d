// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// A shape's bounds in world space, in double and fattened by
// M3_AABB_MARGIN: the boxes the broadphase pairs shapes by, the frozen
// buffer's discoveries and the wakes around a static shape included.

#ifndef MAUL3D_SRC_SHAPE_BOUNDS_H
#define MAUL3D_SRC_SHAPE_BOUNDS_H

#include "world_internal.h"

typedef struct m3Aabb3d
{
    double lo[3];
    double hi[3];
} m3Aabb3d;

// The shape's bounds at its body's pose: a hull's, a mesh's and a capsule's
// from their points, a height field's from its grid, a sphere's from its
// center; an infinite plane's are not asked for.
m3Aabb3d m3ShapeBounds(const m3World* world, int32_t shape);

// A height field's grid under its shape's whole world transform, from its
// lowest to its highest sample and grown by margin on every side.
m3Aabb3d m3HeightFieldBounds(const m3World* world, int32_t shape, double margin);

#endif // MAUL3D_SRC_SHAPE_BOUNDS_H
