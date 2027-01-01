// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Ray casts: internal declarations.

#ifndef MAUL3D_SRC_RAYCAST_H
#define MAUL3D_SRC_RAYCAST_H

#include "ray_seam.h"
#include "world_internal.h"

// A cast's closest hit as the cast code passes it around: the public hit
// and whether there was one.
typedef struct m3CastResult
{
    m3ShapeId shapeId; // null when hit is false
    m3Pos3 point;
    m3Vec3 normal;
    float fraction;
    int32_t material; // the mesh triangle's material group, 0 on other shapes
    int32_t element;  // the mesh triangle or height field cell, -1 on other shapes
    bool hit;
} m3CastResult;

// A closest cast clears its hit first, before any check, so a miss, a
// refused input and a NULL world all leave zeros.
static inline void m3ClearCastHit(m3CastHit* hitOut)
{
    *hitOut = (m3CastHit){0}; // the null shape id, a zero point, normal and fraction
}

// Writes a hit to hitOut and returns true, or returns false on a miss with
// hitOut as m3ClearCastHit left it.
M3_NODISCARD static inline bool m3TakeCastHit(m3CastResult result, m3CastHit* hitOut)
{
    if (!result.hit)
    {
        return false;
    }
    *hitOut = (m3CastHit){result.shapeId,  result.point,    result.normal,
                          result.fraction, result.material, result.element};
    return true;
}

// Monotonic milliseconds (core.c): the profile clock. Observer only.
// Ray against one shape, in world space; used by the ray queries. Hulls that it passes by no
// more than rounding go to the seams.
m3CastResult m3RayTestOneShape(const m3World* world, int32_t shape, m3Pos3 origin,
                               m3Vec3 translation, m3RaySeams* seams);

// A hit of a shape that is no mesh or height field.
m3CastResult m3CastResultAt(const m3World* world, int32_t shape, m3Pos3 origin, m3Vec3 translation,
                            float fraction, m3Vec3 normal);

// The same for the path of a point that is in front of the shape, but for
// rounding: one that begins behind a face by at most margin meters begins
// on it. A static sphere or capsule takes no margin.
m3CastResult m3PathMeetsShape(const m3World* world, int32_t shape, m3Pos3 origin,
                              m3Vec3 translation, float margin);

// The caster's float budget: a translation
// component beyond this squares past FLT_MAX inside the kernels
// and mints NaN. Every cast path refuses longer translations with
// a documented miss; the character treats them as hostile no-ops.

// The closest hit that skips one body (the caster's own) and sensors: a
// wheel's or a character's ray.
m3CastResult m3RayClosestExcept(m3World* world, m3Pos3 origin, m3Vec3 translation,
                                int32_t ignoreBody);

m3CastResult m3RayClosestFiltered(const m3World* world, m3Pos3 origin, m3Vec3 translation,
                                  int32_t ignoreBody, m3QueryFilter filter);

#endif // MAUL3D_SRC_RAYCAST_H
