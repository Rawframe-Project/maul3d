// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// What the mover kit gives the engine's own characters.

#ifndef MAUL3D_SRC_MOVER_H
#define MAUL3D_SRC_MOVER_H

#include "world_internal.h"

// A standing capsule that looks for what lies within its skin.
typedef struct m3MoverProbe
{
    m3Pos3 center;
    float halfHeight;
    float radius;
    float skin;
    float cosSlope;     // a dynamic body counts only as floor, not as a wall,
    bool dynamicWalls;  // unless this is set
    int32_t ignoreBody; // the capsule's own
    m3Vec3 toward;      // only surfaces a way in this direction comes nearer to;
                        // zero for all
} m3MoverProbe;

// The nearest surface within the skin, or the one the capsule is deepest in,
// the lower shape index on ties. False for none.
M3_NODISCARD bool m3TightestMoverPlane(const m3World* world, const m3MoverProbe* probe,
                                       m3MoverPlane* planeOut);

#endif // MAUL3D_SRC_MOVER_H
