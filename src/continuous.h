// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Continuous collision for fast bodies.

#ifndef MAUL3D_SRC_CONTINUOUS_H
#define MAUL3D_SRC_CONTINUOUS_H

#include "contact_constraint.h"
#include "world_internal.h"

// solved lists the contacts the step solved, in ascending pair order: a
// touching pair that is not in it was vetoed, and its bodies may pass.
void m3SolveContinuousPhase(m3World* world, const m3Pos3* com0, const m3Quat* rot0,
                            const m3ContactConstraint* solved, int32_t solvedCount);

#endif // MAUL3D_SRC_CONTINUOUS_H
