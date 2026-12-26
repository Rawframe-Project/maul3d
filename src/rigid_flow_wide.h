// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The turn of a substep for eight free bodies at once, and the inertia of eight
// in the world, with the bits that rigid_flow.h and solver_math.h give them one
// by one.

#ifndef MAUL3D_SRC_RIGID_FLOW_WIDE_H
#define MAUL3D_SRC_RIGID_FLOW_WIDE_H

#include "lanes.h"

#include "maul3d/core_math.h"

#include <stdint.h>

#define M3_TURN_LANES M3_LANES

// Quaternions are x, y, z, w; a vector and the moments x, y, z.
typedef struct m3TurnBlock
{
    float q[4][M3_TURN_LANES];
    float drift[4][M3_TURN_LANES]; // how far each has turned since the step began
    float w[3][M3_TURN_LANES];
    float frame[4][M3_TURN_LANES];
    float moments[3][M3_TURN_LANES];
} m3TurnBlock;

// Turns the bodies through h as m3FreeRotation does, whose moments
// m3FreeRotationApplies takes, and adds the turns to their drifts: writes q,
// drift and w. With round, all three moments of each body are the same.
// Returns a bit for each lane that is done. A body that turns too far in h for
// the short way (more than a quarter turn, or residual turns in pieces) is
// not, nor is one whose spin is not finite; its lane is left as it was.
uint32_t m3TurnWide(m3TurnBlock* block, float h, bool round);

// A matrix is its columns x, y, z, each a vector.
typedef struct m3InertiaBlock
{
    float q[4][M3_TURN_LANES];
    float local[3][3][M3_TURN_LANES];
    float world[3][3][M3_TURN_LANES];
} m3InertiaBlock;

// Writes world, the local inverse inertias in the world's axes, as
// m3WorldInvInertia does for a dynamic body.
void m3InertiaWide(m3InertiaBlock* block);

#endif // MAUL3D_SRC_RIGID_FLOW_WIDE_H
