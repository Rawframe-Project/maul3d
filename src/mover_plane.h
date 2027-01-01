// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// How far a mover is from a shape, and the plane between them.

#ifndef MAUL3D_SRC_MOVER_PLANE_H
#define MAUL3D_SRC_MOVER_PLANE_H

#include "shape_state.h"
#include "world_internal.h"

// A standing capsule that looks for what lies within its skin.
typedef struct m3MoverProbe
{
    m3Pos3 center;
    float halfHeight;
    float radius;
    float skin;
    float cosSlope;              // a dynamic body counts only as floor, not as a wall,
    bool dynamicWalls;           // unless this is set
    int32_t ignoreBody;          // the capsule's own
    m3Vec3 toward;               // only surfaces a way in this direction comes nearer to;
                                 // zero for all
    const m3QueryFilter* filter; // what the host lets it see; NULL for all
} m3MoverProbe;

M3_NODISCARD static inline bool m3MoverSees(const m3World* world, int32_t shape,
                                            const m3QueryFilter* filter)
{
    return filter == NULL ||
           m3FilterPass(filter->categoryBits, filter->maskBits, world->shapes.shapeCategory[shape],
                        world->shapes.shapeMask[shape]) != 0;
}

// The plane of a shape that lies within skin of a mover; false for one further away. A
// shape that the mover's middle line is in has no nearest side, and its plane is up.
M3_NODISCARD bool m3MoverPlaneOf(const m3World* world, int32_t shape, m3Pos3 center,
                                 float halfHeight, float radius, float skin, m3MoverPlane* plane);

// The mover's middle line in a shape's frame. Returns how that is turned.
m3Quat m3MoverLineIn(const m3World* world, int32_t shape, m3Pos3 center, float halfHeight,
                     m3Vec3 caps[2]);

// Whether the middle line meets a shape anywhere on a straight way.
M3_NODISCARD bool m3MoverLineMeets(const m3World* world, int32_t shape, m3Pos3 center,
                                   float halfHeight, m3Vec3 way);

#endif // MAUL3D_SRC_MOVER_PLANE_H
