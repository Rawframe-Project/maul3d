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

// Gives each kinematic body with a target the velocities that land it there in
// this step, and spends the target. Before the contacts are found, which look
// ahead by the velocities.
void m3TurnTargets(m3World* world, float dt);

// Awake dynamic and kinematic bodies in ascending slot order. Returns the
// count.
int32_t m3BuildMovers(const m3World* world, int32_t* movers);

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

// Moves one body in the middle of a substep, its drifts with it: its center of
// mass by way and itself by turn, but for the axes its locks hold.
void m3NudgeBody(m3World* world, int32_t i, m3Vec3 way, m3Vec3 turn, m3Vec3* deltaPos,
                 m3Quat* deltaRot);

// Turns a body to a pose of its way through the step, as where it is pulled back to
// an impact. A body that turns freely has another spin at every pose of its way and
// the same angular momentum, and so it has here.
void m3TurnBodyTo(m3World* world, int32_t i, m3Quat q);

#endif // MAUL3D_SRC_INTEGRATE_H
