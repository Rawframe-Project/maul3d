// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Seams between the shapes of one floor: which of a step's contacts are
// with an edge that is level with the ground a ball or a capsule stands on.

#ifndef MAUL3D_SRC_CONTACT_SEAMS_H
#define MAUL3D_SRC_CONTACT_SEAMS_H

#include "contact_constraint.h"
#include "world_internal.h"

// The scratch m3SetLevelSeamsAside takes, for m3StepScratchBytes.
int64_t m3SeamScratchBytes(int64_t shapes, int64_t pairs);

// Sets the contacts of the step's list aside that are with an edge beside a
// shape, level with the face it stands on, and those given as ~manifoldIndex,
// whose shapes pass each other: they go to the list's end, and
// both parts keep their order. Of the constraints only manifoldIndex is read
// and written. Returns how many are to be solved, or -1 on a short scratch,
// which the world's sizing rules out.
int32_t m3SetLevelSeamsAside(m3World* world, m3ContactConstraint* constraints, int32_t count);

#endif
