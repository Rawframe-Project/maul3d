// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Shape lookups shared by every part that reads shapes: the slot of an
// id, where a shape sits in the world, and the collision filter.

#ifndef MAUL3D_SRC_SHAPE_STATE_H
#define MAUL3D_SRC_SHAPE_STATE_H

#include "world_internal.h"

int32_t m3ShapeSlot(const m3World* world, m3ShapeId shapeId);

// The compound gate: THE one way to read where a shape sits
// in the world. Bodies still move; shapes may ride at an offset.
// Identity short-circuits through the flag so default scenes pay a
// branch and nothing else.
static inline m3Transform m3ShapeOnBody(const m3World* world, int32_t shape, m3Transform xf)
{
    if (world->shapes.shapeHasOffset[shape] != 0)
    {
        m3Vec3 r = m3RotateVec3(xf.q, world->shapes.shapeLocalPos[shape]);
        xf.p.x += (double)r.x;
        xf.p.y += (double)r.y;
        xf.p.z += (double)r.z;
        xf.q = m3MulQuat(xf.q, world->shapes.shapeLocalRot[shape]);
    }
    return xf;
}

static inline m3Transform m3ShapeWorldTransform(const m3World* world, int32_t shape)
{
    return m3ShapeOnBody(world, shape, world->bodies.transforms[world->shapes.shapeBody[shape]]);
}

// A plane's normal and offset in world space. A plane is stored in its
// body's frame like every shape, so it moves with the shape's world
// transform: the offset grows by the turned normal along the position.
static inline m3Vec3 m3PlaneWorld(const m3World* world, int32_t shape, double* offsetOut)
{
    m3Transform xf = m3ShapeWorldTransform(world, shape);
    m3Vec3 n = m3RotateVec3(xf.q, world->shapes.shapeGeom[shape].v);
    *offsetOut = (double)world->shapes.shapeGeom[shape].s + (double)n.x * xf.p.x +
                 (double)n.y * xf.p.y + (double)n.z * xf.p.z;
    return n;
}

// The filter rule, one function for pairs and queries alike.
static inline int m3FilterPass(uint64_t catA, uint64_t maskA, uint64_t catB, uint64_t maskB)
{
    return (catA & maskB) != 0 && (catB & maskA) != 0;
}

// How far the middle of a sphere, a capsule or a hull is from its nearest
// side: a radius, or for a hull the least distance from its centroid to a
// face. Measured in the shape alone, as a body's center of mass need not
// lie in the shape at all.
float m3ShapeThickness(const m3World* world, int32_t shape);

#endif
