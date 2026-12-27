// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The angular momentum of a soft body through its own constraints.

#ifndef MAUL3D_SRC_SOFTBODY_SPIN_H
#define MAUL3D_SRC_SOFTBODY_SPIN_H

#include "softbody_hold.h"

// What the free particles of a soft body turn by in this substep: the sum of
// mass times arm times way. The arms start at the middle of a body that nothing
// holds fast, else at a fast particle. Zero for one held fast at three places or
// more off a line, which cannot spin up. A pinned particle is fast, and one that
// is anchored to a body no push moves.
m3Pos3 m3SoftSpinOf(const m3World* world, int32_t slot, const m3SoftHolds* holds);

// Turns the free particles so that their spin is before again, with what the
// bodies they hang on turned them by, about the fast ones if there are any.
void m3KeepSoftSpin(m3World* world, int32_t slot, const m3SoftHolds* holds, m3Pos3 before);

#endif
