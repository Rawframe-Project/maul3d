// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// A light body between a heavy one and what does not move.

#ifndef MAUL3D_SRC_SQUEEZE_H
#define MAUL3D_SRC_SQUEEZE_H

#include "contact_constraint.h"
#include "world_internal.h"

enum
{
    m3_squeezeGrounds = 4, // the contacts with the ground that hold one light body
    m3_squeezeMost = 256   // the pairs of a step that may get a row
};

// What one contact takes of a push of one that goes through the light body.
typedef struct m3SqueezePart
{
    int32_t contact;
    float push[M3_MANIFOLD_MAX_POINTS]; // along the normal, at each point
    float rub1;                         // along the tangents, at the middle
    float rub2;
} m3SqueezePart;

// One row through several contacts: the heavy body's with the light one, then the
// light one's with the ground.
typedef struct m3Squeeze
{
    float give; // the speed a push of one takes away, without what is soft
    float slow; // what of that the heavy body gives
    float push; // what it pushes in this pass
    int32_t count;
    m3SqueezePart parts[1 + m3_squeezeGrounds];
} m3Squeeze;

// The scratch m3FindSqueezes takes at most, in a world of so many bodies and pairs.
int64_t m3SqueezeScratchBytes(int64_t bodies, int64_t pairs);

// Writes the plan's rows, in pair order, and which contacts are in one. The impulses of
// those have to stay in their constraints. Returns false on a scratch stall.
M3_NODISCARD bool m3FindSqueezes(m3World* world, m3ContactPlan* plan);

#endif // MAUL3D_SRC_SQUEEZE_H
