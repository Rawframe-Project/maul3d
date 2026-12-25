// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Integration: the bodies a step moves, their velocities under forces,
// water and damping, and their poses, which turn a free body's spin with
// them.

#ifndef MAUL3D_SRC_INTEGRATE_H
#define MAUL3D_SRC_INTEGRATE_H

#include "water.h"
#include "world_internal.h"

// Awake dynamic and kinematic bodies in ascending slot order; kinematic
// targets become the velocities that land them this step. Returns the
// count.
int32_t m3BuildMovers(m3World* world, int32_t* movers, float dt);

// The passes over the movers from begin to end. A mover reads and writes only
// what is its own, so the ranges of a pass run in any order on any thread.
void m3IntegrateVelocities(m3World* world, const int32_t* movers, int32_t begin, int32_t end,
                           const m3Buoyancy* buoy, float h);

// Holds every dynamic mover's velocities within M3_SPEED_LIMIT; a
// velocity already within it is left bit for bit.
void m3CapMoverSpeeds(m3World* world, const int32_t* movers, int32_t begin, int32_t end);

// Advances the poses and the drift accumulators the solver measures
// separations with.
void m3IntegratePositions(m3World* world, const int32_t* movers, int32_t begin, int32_t end,
                          m3Vec3* deltaPos, m3Quat* deltaRot, float h);

#endif // MAUL3D_SRC_INTEGRATE_H
