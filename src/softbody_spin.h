// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The angular momentum of a soft body through its own constraints.

#ifndef MAUL3D_SRC_SOFTBODY_SPIN_H
#define MAUL3D_SRC_SOFTBODY_SPIN_H

#include "world_internal.h"

// What the free particles of a soft body turn by in this substep: the sum of
// mass times arm times way. The arms start at the middle of a body that nothing
// holds, else at a held particle. Zero for one held at three places or more off
// a line, which cannot spin up. held has a bit for each particle an anchor
// drives; pinned ones count by their mass.
m3Pos3 m3SoftSpinOf(const m3World* world, int32_t slot, const uint8_t* held);

// Turns the free particles so that their spin is before again, about the held
// ones if there are any.
void m3KeepSoftSpin(m3World* world, int32_t slot, const uint8_t* held, m3Pos3 before);

#endif
