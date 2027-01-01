// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Rays at convex hulls (ray_hull.c), and what all rays have in common.

#ifndef MAUL3D_SRC_RAY_HULL_H
#define MAUL3D_SRC_RAY_HULL_H

#include "world_internal.h"

#include <float.h>

// A hull that a ray is beside by no more than rounding on a part of its way.
typedef struct m3HullPass
{
    int32_t shape;
    bool sensor;
    float from;  // where it comes beside it, as a fraction of the ray
    float hit;   // where it meets the hull alone, 1 if it does not
    float slack; // what counts as rounding, in meters
    m3Vec3 o;    // the ray in the hull's frame
    m3Vec3 d;
    m3Quat turn; // from there to the world
    const m3HullData* hull;
} m3HullPass;

typedef struct m3RayLocalHit
{
    float fraction; // along the full translation
    m3Vec3 normal;  // body frame
    int hit;
    int32_t material; // a mesh triangle's material group, else 0
    int32_t element;  // the mesh triangle or height field cell, else -1
} m3RayLocalHit;

// How far rounding can move a point of a ray in a shape's frame, in
// meters: the origin rounds into the frame, and a vertex into the plane a
// TriangleRay sees, each by a few units in the last place of the sizes in
// play. extent is the largest coordinate of the surface.
static inline float m3RaySlack(m3Vec3 o, float extent)
{
    float size = extent + m3MaxF(m3AbsF(o.x), m3MaxF(m3AbsF(o.y), m3AbsF(o.z)));
    return 4.0f * FLT_EPSILON * size;
}

// Convex hull. A ray that begins inside enters by the face it is least far
// behind, when that is within the margin. With a pass, a hull that the ray
// passes by no more than rounding is noted there, and its shape is 0 and
// not -1.
m3RayLocalHit m3RayHull(m3Vec3 o, m3Vec3 d, const m3HullData* hull, float margin, m3HullPass* pass);

// Where a ray is inside a hull that is larger by the slack, and the face it enters by, -1 when
// it begins inside. False when it is not.
M3_NODISCARD bool m3CrossWideHull(m3Vec3 o, m3Vec3 d, const m3HullData* hull, float slack,
                                  float* enter, float* leave, int32_t* face);

#endif // MAUL3D_SRC_RAY_HULL_H
