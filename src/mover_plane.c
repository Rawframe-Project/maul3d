// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// How far a mover is from a shape, and the plane between them.

#include "mover_plane.h"

#include "distance.h"
#include "manifold.h"
#include "shape_state.h"

#include <float.h>
#include <string.h>

// What is measured to a shape, in its frame: the mover's segment, or the four
// corners of what that sweeps over.
typedef struct Swept
{
    m3Vec3 points[4];
    int32_t count;
} Swept;

// The distance from it to one convex piece of a shape.
static m3DistanceOutput PieceDistance(m3DistanceProxy piece, const Swept* line)
{
    m3DistanceInput input;
    memset(&input, 0, sizeof(input));
    input.proxyA = piece;
    input.proxyB.points = line->points;
    input.proxyB.count = line->count;
    input.proxyB.radius = 0.0f;
    input.q = m3MakeIdentityQuat();
    input.p = (m3Vec3){0.0f, 0.0f, 0.0f};
    input.useRadii = false;
    return m3ShapeDistance(&input);
}

// The nearest of a static surface's pieces within reach of the segment:
// its triangles or a voxel chunk's boxes, tried in the surface's own
// order, the first nearest kept.
typedef struct NearestCtx
{
    const Swept* line;
    m3Vec3 lo; // around it
    m3Vec3 hi;
    m3DistanceOutput best;
    bool found;
} NearestCtx;

// How far one stretch of an axis lies from another.
static float GapAlong(float lo, float hi, float low, float high)
{
    return m3MaxF(0.0f, m3MaxF(lo - high, low - hi));
}

static void BoxAround(const m3Vec3* points, int32_t count, m3Vec3* lo, m3Vec3* hi)
{
    *lo = points[0];
    *hi = points[0];
    for (int32_t i = 1; i < count; ++i)
    {
        m3Vec3 p = points[i];
        *lo = (m3Vec3){m3MinF(lo->x, p.x), m3MinF(lo->y, p.y), m3MinF(lo->z, p.z)};
        *hi = (m3Vec3){m3MaxF(hi->x, p.x), m3MaxF(hi->y, p.y), m3MaxF(hi->z, p.z)};
    }
}

// Whether a piece is surely no nearer than the best so far, by the boxes around it and the
// segment. The slack is far more than the search for a distance is off by.
M3_NODISCARD static bool LiesFurther(const NearestCtx* near, const m3DistanceProxy* piece)
{
    m3Vec3 lo;
    m3Vec3 hi;
    BoxAround(piece->points, piece->count, &lo, &hi);
    m3Vec3 gap = {GapAlong(lo.x, hi.x, near->lo.x, near->hi.x),
                  GapAlong(lo.y, hi.y, near->lo.y, near->hi.y),
                  GapAlong(lo.z, hi.z, near->lo.z, near->hi.z)};
    float wide = m3MaxF(m3MaxF(m3MaxF(-lo.x, hi.x), m3MaxF(-lo.y, hi.y)), m3MaxF(-lo.z, hi.z));
    float best = near->best.distance;
    float reach = best + 1.0e-3f * m3MaxF(best, wide);
    return best == 0.0f || m3Dot3(gap, gap) > reach * reach;
}

static void OfferPiece(NearestCtx* near, m3DistanceProxy piece)
{
    if (near->found && LiesFurther(near, &piece))
    {
        return;
    }
    m3DistanceOutput out = PieceDistance(piece, near->line);
    if (!near->found || out.distance < near->best.distance)
    {
        near->best = out;
        near->found = true;
    }
}

M3_NODISCARD static bool OfferTriangle(const m3Vec3 tri[3], void* context)
{
    NearestCtx* near = (NearestCtx*)context;
    m3Vec3 tv[3] = {tri[0], tri[1], tri[2]};
    OfferPiece(near, (m3DistanceProxy){tv, 3, 0.0f});
    return true;
}

static void NearestOfSurface(const m3World* world, int32_t shape, m3Vec3 lo, m3Vec3 hi,
                             NearestCtx* near)
{
    uint8_t type = world->shapes.shapeType[shape];
    if (type == (uint8_t)m3_heightFieldShape)
    {
        m3HeightFieldVisit(&world->heightFields.hfData[world->shapes.shapeHfIndex[shape]], lo, hi,
                           OfferTriangle, near);
        return;
    }
    m3MeshBvhHits gather;
    if (type == (uint8_t)m3_meshShape)
    {
        int32_t index = world->shapes.shapeMeshIndex[shape];
        const m3MeshData* mesh = &world->meshes.meshData[index];
        m3MeshBvhGather(&world->meshes.meshBvh[index], lo, hi, &gather);
        for (int32_t t = m3MeshBvhFirstHit(&gather); t >= 0; t = m3MeshBvhNextHit(&gather, t))
        {
            m3Vec3 tv[3] = {mesh->vertices[mesh->indices[3 * t + 0]],
                            mesh->vertices[mesh->indices[3 * t + 1]],
                            mesh->vertices[mesh->indices[3 * t + 2]]};
            if (m3TriangleTouchesBox(tv, lo, hi))
            {
                (void)OfferTriangle(tv, near);
            }
        }
        return;
    }
    int32_t slot = world->shapes.shapeVoxelIndex[shape];
    const m3VoxelSurface* surface = &world->voxels.voxelSurface[slot];
    float cell = world->voxels.voxelData[slot].cellSize;
    m3MeshBvhGather(&surface->bvh, lo, hi, &gather);
    for (int32_t g = m3MeshBvhFirstHit(&gather); g >= 0; g = m3MeshBvhNextHit(&gather, g))
    {
        m3Vec3 blo;
        m3Vec3 bhi;
        m3VoxelBoxBounds(surface, cell, g, &blo, &bhi);
        m3Vec3 corners[8];
        for (int32_t k = 0; k < 8; ++k)
        {
            corners[k] = (m3Vec3){(k & 1) != 0 ? bhi.x : blo.x, (k & 2) != 0 ? bhi.y : blo.y,
                                  (k & 4) != 0 ? bhi.z : blo.z};
        }
        OfferPiece(near, (m3DistanceProxy){corners, 8, 0.0f});
    }
}

// The distance from the mover's segment to a shape, and the radius of
// the shape's core it was measured to. A mesh, a grid or a voxel chunk
// is measured to its nearest piece within reach; one with none in reach
// reads as out of reach.
static m3DistanceOutput NearestPiece(const m3World* world, int32_t shape, const Swept* line,
                                     float reach, float* coreRadiusOut)
{
    uint8_t type = world->shapes.shapeType[shape];
    *coreRadiusOut = 0.0f;
    if (type != (uint8_t)m3_meshShape && type != (uint8_t)m3_heightFieldShape &&
        type != (uint8_t)m3_voxelChunkShape)
    {
        m3Vec3 scratch[2];
        m3DistanceProxy proxy = m3MakeShapeProxy(world, shape, scratch);
        *coreRadiusOut = proxy.radius;
        return PieceDistance(proxy, line);
    }
    NearestCtx near;
    memset(&near, 0, sizeof(near));
    near.line = line;
    BoxAround(line->points, line->count, &near.lo, &near.hi);
    const m3Vec3 around = {reach, reach, reach};
    m3Vec3 lo = m3Sub3(near.lo, around);
    m3Vec3 hi = m3Add3(near.hi, around);
    NearestOfSurface(world, shape, lo, hi, &near);
    if (!near.found)
    {
        near.best.distance = FLT_MAX;
    }
    return near.best;
}

m3Quat m3MoverLineIn(const m3World* world, int32_t shape, m3Pos3 center, float halfHeight,
                     m3Vec3 caps[2])
{
    m3Transform xfS = m3ShapeWorldTransform(world, shape);
    m3Vec3 local =
        m3InvRotateVec3(xfS.q, (m3Vec3){(float)(center.x - xfS.p.x), (float)(center.y - xfS.p.y),
                                        (float)(center.z - xfS.p.z)});
    m3Vec3 axis = m3InvRotateVec3(xfS.q, (m3Vec3){0.0f, 1.0f, 0.0f});
    caps[0] = m3Add3(local, m3MulSV3(halfHeight, axis));
    caps[1] = m3Sub3(local, m3MulSV3(halfHeight, axis));
    return xfS.q;
}

bool m3MoverLineMeets(const m3World* world, int32_t shape, m3Pos3 center, float halfHeight,
                      m3Vec3 way)
{
    if (world->shapes.shapeSensor[shape] != 0 ||
        world->bodies.bodyEnabled[world->shapes.shapeBody[shape]] == 0 ||
        world->shapes.shapeType[shape] == (uint8_t)m3_planeShape)
    {
        return false; // a line that ends out of a half-space never went through it
    }
    Swept line;
    line.count = 4;
    m3Quat turn = m3MoverLineIn(world, shape, center, halfHeight, line.points);
    m3Vec3 local = m3InvRotateVec3(turn, way);
    line.points[2] = m3Add3(line.points[1], local);
    line.points[3] = m3Add3(line.points[0], local);
    float coreRadius = 0.0f;
    return NearestPiece(world, shape, &line, 1.0e-3f, &coreRadius).distance <= coreRadius + 1.0e-5f;
}

// Sensors and disabled bodies are invisible.
bool m3MoverPlaneOf(const m3World* world, int32_t shape, m3Pos3 center, float halfHeight,
                    float radius, float skin, m3MoverPlane* plane)
{
    if (world->shapes.shapeSensor[shape] != 0 ||
        world->bodies.bodyEnabled[world->shapes.shapeBody[shape]] == 0)
    {
        return false;
    }
    float gap;
    if (world->shapes.shapeType[shape] == (uint8_t)m3_planeShape)
    {
        double off;
        m3Vec3 n = m3PlaneWorld(world, shape, &off);
        // Closest capsule feature to the half-space.
        float dCenter =
            (float)((double)n.x * center.x + (double)n.y * center.y + (double)n.z * center.z) -
            (float)off;
        gap = dCenter - halfHeight * (n.y > 0.0f ? n.y : -n.y) - radius;
        plane->normal = n;
    }
    else
    {
        Swept line;
        line.count = 2;
        m3Quat turn = m3MoverLineIn(world, shape, center, halfHeight, line.points);
        float coreRadius = 0.0f;
        m3DistanceOutput out = NearestPiece(world, shape, &line, radius + skin, &coreRadius);
        gap = out.distance - coreRadius - radius;
        // Deep overlap: GJK gives no direction; push up (the deterministic
        // fallback a grounded mover wants).
        plane->normal =
            out.distance > 1.0e-6f ? m3RotateVec3(turn, out.normal) : (m3Vec3){0.0f, 1.0f, 0.0f};
    }
    plane->separation = gap;
    plane->shapeId = (m3ShapeId){shape + 1, world->shapes.shapePool.generations[shape]};
    return gap <= skin;
}
