// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The list of a step's pairs and what it keeps from the last one's. Most pairs of a large
// world sleep. Their contacts stay where they lie, and the passes over pairs go through
// the hot ones alone, those with a body that is awake.

#ifndef MAUL3D_SRC_PAIR_LIST_H
#define MAUL3D_SRC_PAIR_LIST_H

#include "world_internal.h"

// Finds the step's pairs (m3UpdatePairs), and moves the contacts of those that were there
// before to their places. New ones have none. False on a short scratch.
M3_NODISCARD bool m3FindStepPairs(m3World* world, float dt, m3PairChanges* changes);

// The scratch it takes after the search itself.
int64_t m3PairListScratchBytes(int64_t pairs);

#endif // MAUL3D_SRC_PAIR_LIST_H
