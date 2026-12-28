// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Continuous collision for fast bodies.

#ifndef MAUL3D_SRC_CONTINUOUS_H
#define MAUL3D_SRC_CONTINUOUS_H

#include "contact_constraint.h"
#include "fast_bodies.h"
#include "world_internal.h"

// solved holds the contacts the step solved, in ascending pair order: a
// touching pair that is not in it was vetoed, and its bodies may pass.
// marks is scratch, a byte for each body, and spare has room for each; the step
// lends the memory of its drift, which nothing reads once the substeps are done.
void m3SolveContinuousPhase(m3World* world, const m3Pos3* com0, const m3Quat* rot0,
                            const m3ContactPlan* solved, uint8_t* marks, m3Stray* spare);

#endif // MAUL3D_SRC_CONTINUOUS_H
