// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// How soft bodies push the bodies they touch or hang on, inside a substep.

#ifndef MAUL3D_SRC_SOFTBODY_PUSH_H
#define MAUL3D_SRC_SOFTBODY_PUSH_H

#include "world_internal.h"

// A substep as the soft bodies see it: its length, the drifts the contacts and
// joints measure by, which a push moves on, and a mark for each body that was
// pushed or pulled. Such a body is awake after the step.
typedef struct m3SoftStep
{
    float h;
    float invH;
    m3Vec3* deltaPos;
    m3Quat* deltaRot;
    uint8_t* touched;
} m3SoftStep;

// A push on a body at an arm from its center of mass, as mass times way.
typedef struct m3SoftPush
{
    int32_t body;
    m3Vec3 arm;
    m3Vec3 push;
} m3SoftPush;

// Whether pushes move the body: a dynamic one that takes part in the step.
M3_NODISCARD bool m3CanPush(const m3World* world, int32_t body);

// From a body's center of mass to a place.
m3Vec3 m3ArmTo(const m3World* world, int32_t body, m3Pos3 at);

// How far a push of one along n moves the body at the end of the arm.
float m3InvMassAt(const m3World* world, int32_t body, m3Vec3 arm, m3Vec3 n);

// Pushes one body at one or more places. It goes at once by what it is pushed,
// so that the next particle finds it where it is, and its velocity is that way
// over the substep. One that sleeps gets the velocity and goes with the next
// step: it is on no list of this one.
void m3PushBody(m3World* world, const m3SoftStep* step, const m3SoftPush* pushes, int32_t count);

#endif // MAUL3D_SRC_SOFTBODY_PUSH_H
