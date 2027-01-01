// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// What the mover kit gives the engine's own characters.

#ifndef MAUL3D_SRC_MOVER_H
#define MAUL3D_SRC_MOVER_H

#include "mover_plane.h"
#include "world_internal.h"

// The nearest surface within the skin, or the one the capsule is deepest in,
// the lower shape index on ties. False for none.
M3_NODISCARD bool m3TightestMoverPlane(const m3World* world, const m3MoverProbe* probe,
                                       m3MoverPlane* planeOut);

#endif // MAUL3D_SRC_MOVER_H
