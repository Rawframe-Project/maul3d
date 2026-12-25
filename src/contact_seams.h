// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Seams between the shapes of one floor: which of a step's contacts are
// with an edge that is level with the ground a ball, a capsule or a hull stands
// on.

#ifndef MAUL3D_SRC_CONTACT_SEAMS_H
#define MAUL3D_SRC_CONTACT_SEAMS_H

#include "contact_constraint.h"
#include "world_internal.h"

// The scratch m3MarkLevelSeams takes, for m3StepScratchBytes.
int64_t m3SeamScratchBytes(int64_t shapes, int64_t pairs);

// Sets the contacts of the step's list aside that are with an edge beside a
// shape, level with the face it stands on. Of the constraints only
// manifoldIndex is read and aside written. False on a short scratch, which the
// world's sizing rules out.
M3_NODISCARD bool m3MarkLevelSeams(m3World* world, m3ContactConstraint* constraints, int32_t count,
                                   float dt);

#endif
