// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The narrow phase: internal declarations.

#ifndef MAUL3D_SRC_NARROWPHASE_H
#define MAUL3D_SRC_NARROWPHASE_H

#include "world_internal.h"

// The manifold of two shapes where their bodies are now, without impulses,
// and those in further directions where a list is given.
m3Manifold m3CollidePair(m3World* world, int32_t shapeA, int32_t shapeB, m3FurtherList* further);

// The manifold of two hulls or of a hull and a plane, with the points that are
// no further apart than the reach. False for any other pair.
M3_NODISCARD bool m3CollideWithin(const m3World* world, int32_t shapeA, int32_t shapeB, float reach,
                                  m3Manifold* found);

#endif // MAUL3D_SRC_NARROWPHASE_H
