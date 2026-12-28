// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Continuous collision for fast bodies.

#ifndef MAUL3D_SRC_CONTINUOUS_H
#define MAUL3D_SRC_CONTINUOUS_H

#include "contact_constraint.h"
#include "sweeper.h"
#include "world_internal.h"

// Finds what the body meets first and when. It moves nothing.
void m3FindImpact(m3Sweeper* sw);

// Puts the body back to its impact, if it has one.
void m3PutBack(const m3Sweeper* sw);

// Sweeps the fast bodies but for the bullets. solved holds the contacts the step
// solved, in ascending pair order: a touching pair that is not in it was vetoed,
// and its bodies may pass. marks gets those of fast_bodies.h, one byte for each
// body. Returns whether bullets are awake, which come next (bullets.h).
M3_NODISCARD bool m3SolveContinuousPhase(m3World* world, const m3Pos3* com0, const m3Quat* rot0,
                                         const m3ContactPlan* solved, uint8_t* marks);

#endif // MAUL3D_SRC_CONTINUOUS_H
