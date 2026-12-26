// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Water volumes: the buoyancy field the step applies to the bodies in
// them.

#ifndef MAUL3D_SRC_WATER_H
#define MAUL3D_SRC_WATER_H

#include "world_internal.h"

// What the water does to a body where it is: a force and a torque about its
// center of mass, the current, and how fast its speed and spin come to that of
// the water, a second.
typedef struct m3Buoyancy
{
    m3Vec3 force;
    m3Vec3 torque;
    m3Vec3 flow;
    float lin;
    float ang;
} m3Buoyancy;

// Whether the world holds a water volume.
M3_NODISCARD bool m3HasWater(const m3World* world);

// Every shape of a dynamic body against every volume, the flow averaged over
// the submerged fractions. The lift goes with how deep the body is, so a substep
// asks for it anew: one that is held for a step lags behind the body, and gives
// it energy each time it goes through the surface.
m3Buoyancy m3BuoyancyOf(const m3World* world, int32_t i);

int32_t m3CreateWaterVolumeInternal(m3World* world, const m3WaterVolumeDef* def);

void m3DestroyWaterVolumeInternal(m3World* world, int32_t slot);

#endif // MAUL3D_SRC_WATER_H
