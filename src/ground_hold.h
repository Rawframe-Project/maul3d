// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Holds a body in front of ground that it would have been pressed through.

#ifndef MAUL3D_SRC_GROUND_HOLD_H
#define MAUL3D_SRC_GROUND_HOLD_H

#include "sweeper.h"

// Holds a body in front of static ground.
void m3HoldInFront(m3Sweeper* sw);

// What m3HoldOnMoving has to know of a body.
typedef struct m3Guard
{
    int32_t rests;   // what it rests on
    int32_t stopper; // the dynamic body that holds it where it is, or -1 for what stands
    m3Vec3 stopped;  // the unit way on which that was met, or zero
} m3Guard;

// Holds a body in front of what it rests on, which moves, over the whole step, where
// nothing holds it against that.
void m3HoldOnMoving(m3World* world, const m3Pos3* com0, const m3Quat* rot0,
                    const m3ContactPlan* solved, int32_t body, const m3Guard* guard);

#endif // MAUL3D_SRC_GROUND_HOLD_H
