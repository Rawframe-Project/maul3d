// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The surface a contact meets on one of its two shapes.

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

#endif
