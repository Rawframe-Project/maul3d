// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// What a contact meets on one of its two shapes: the surface there, and
// whether it is a face.

#ifndef MAUL3D_SRC_CONTACT_SURFACE_H
#define MAUL3D_SRC_CONTACT_SURFACE_H

#include "world_internal.h"

typedef struct m3Surface
{
    float friction;
    float restitution;
    float rolling;
    m3Vec3 velocity; // of a belt
} m3Surface;

m3Surface m3ContactSurface(const m3World* world, int32_t shape, const m3Manifold* manifold);

// Whether a shape has a flat face within a centimeter of a place, facing along
// up. The place is given from an origin. A ray across the surface there tells,
// whatever the shape is.
M3_NODISCARD bool m3HasFaceAt(const m3World* world, int32_t shape, m3Pos3 origin, m3Vec3 at,
                              m3Vec3 up);

#endif
