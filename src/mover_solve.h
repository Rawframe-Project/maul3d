// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The move that the planes around a mover leave of the one it wants.

#ifndef MAUL3D_SRC_MOVER_SOLVE_H
#define MAUL3D_SRC_MOVER_SOLVE_H

#include "world_internal.h"

// The shortest move that is clear of all planes, at most 32. False where there is none.
M3_NODISCARD bool m3ClearOfPlanes(const m3MoverPlane* planes, int32_t count, m3Vec3* move);

#endif // MAUL3D_SRC_MOVER_SOLVE_H
