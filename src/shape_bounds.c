// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// A shape's world bounds, the boxes the broadphase pairs shapes by.

#include "shape_bounds.h"

#include "shape_state.h"

// A field that is not turned keeps the exact products its samples use. A
// turned one rounds each corner, and the points between them, in
// proportion to the grid: a millionth of its size covers both.
m3Aabb3d m3HeightFieldBounds(const m3World* world, int32_t shape, double margin)
{
    const m3HeightFieldData* hf = &world->heightFields.hfData[world->shapes.shapeHfIndex[shape]];
    m3Transform xf = m3ShapeWorldTransform(world, shape);
    float x = (float)(hf->nx - 1) * hf->cellSize;
    float z = (float)(hf->nz - 1) * hf->cellSize;
    bool turned = xf.q.x != 0.0f || xf.q.y != 0.0f || xf.q.z != 0.0f;
    double pad = margin;
    if (turned)
    {
        float height = m3MaxF(m3AbsF(hf->minHeight), m3AbsF(hf->maxHeight));
        pad += 1.0e-6 * ((double)x + (double)z + (double)height);
    }
    m3Aabb3d box = {{1.0e30, 1.0e30, 1.0e30}, {-1.0e30, -1.0e30, -1.0e30}};
    for (int32_t c = 0; c < 8; ++c)
    {
        m3Vec3 corner = {(c & 1) != 0 ? x : 0.0f, (c & 2) != 0 ? hf->maxHeight : hf->minHeight,
                         (c & 4) != 0 ? z : 0.0f};
        m3Vec3 r = m3RotateVec3(xf.q, corner);
        const double p[3] = {xf.p.x + (double)r.x, xf.p.y + (double)r.y, xf.p.z + (double)r.z};
        for (int32_t k = 0; k < 3; ++k)
        {
            box.lo[k] = p[k] < box.lo[k] ? p[k] : box.lo[k];
            box.hi[k] = p[k] > box.hi[k] ? p[k] : box.hi[k];
        }
    }
    for (int32_t k = 0; k < 3; ++k)
    {
        box.lo[k] -= pad;
        box.hi[k] += pad;
    }
    return box;
}

m3Aabb3d m3ShapeBounds(const m3World* world, int32_t shape)
{
    m3Transform xfS = m3ShapeWorldTransform(world, shape);
    const m3Transform* xf = &xfS;

    if (world->shapes.shapeType[shape] == (uint8_t)m3_hullShape)
    {
        // Hull bounds: rotate every vertex, min and max in double.
        const m3HullData* hull = &world->hulls.hullData[world->shapes.shapeHullIndex[shape]];
        m3Aabb3d box = {{1.0e30, 1.0e30, 1.0e30}, {-1.0e30, -1.0e30, -1.0e30}};
        for (int32_t v = 0; v < hull->vertexCount; ++v)
        {
            m3Vec3 r = m3RotateVec3(xf->q, hull->vertices[v]);
            double p[3] = {xf->p.x + (double)r.x, xf->p.y + (double)r.y, xf->p.z + (double)r.z};
            for (int32_t k = 0; k < 3; ++k)
            {
                box.lo[k] = p[k] < box.lo[k] ? p[k] : box.lo[k];
                box.hi[k] = p[k] > box.hi[k] ? p[k] : box.hi[k];
            }
        }
        for (int32_t k = 0; k < 3; ++k)
        {
            box.lo[k] -= (double)M3_AABB_MARGIN;
            box.hi[k] += (double)M3_AABB_MARGIN;
        }
        return box;
    }

    if (world->shapes.shapeType[shape] == (uint8_t)m3_heightFieldShape)
    {
        return m3HeightFieldBounds(world, shape, (double)M3_AABB_MARGIN);
    }

    if (world->shapes.shapeType[shape] == (uint8_t)m3_voxelChunkShape)
    {
        // Voxel chunk bounds: the eight corners of the chunk box
        // [0, dim * cell]^3 in the body frame, rotated out.
        float extent = (float)M3_VOXEL_DIM * world->shapes.shapeGeom[shape].s;
        m3Aabb3d box = {{1.0e30, 1.0e30, 1.0e30}, {-1.0e30, -1.0e30, -1.0e30}};
        for (int32_t c = 0; c < 8; ++c)
        {
            m3Vec3 corner = {(c & 1) != 0 ? extent : 0.0f, (c & 2) != 0 ? extent : 0.0f,
                             (c & 4) != 0 ? extent : 0.0f};
            m3Vec3 r = m3RotateVec3(xf->q, corner);
            double p[3] = {xf->p.x + (double)r.x, xf->p.y + (double)r.y, xf->p.z + (double)r.z};
            for (int32_t k = 0; k < 3; ++k)
            {
                box.lo[k] = p[k] < box.lo[k] ? p[k] : box.lo[k];
                box.hi[k] = p[k] > box.hi[k] ? p[k] : box.hi[k];
            }
        }
        for (int32_t k = 0; k < 3; ++k)
        {
            box.lo[k] -= (double)M3_AABB_MARGIN;
            box.hi[k] += (double)M3_AABB_MARGIN;
        }
        return box;
    }

    if (world->shapes.shapeType[shape] == (uint8_t)m3_meshShape)
    {
        // Mesh bounds: min and max over all vertices in double.
        const m3MeshData* mesh = &world->meshes.meshData[world->shapes.shapeMeshIndex[shape]];
        m3Aabb3d box = {{1.0e30, 1.0e30, 1.0e30}, {-1.0e30, -1.0e30, -1.0e30}};
        for (int32_t v = 0; v < mesh->vertexCount; ++v)
        {
            m3Vec3 r = m3RotateVec3(xf->q, mesh->vertices[v]);
            double p[3] = {xf->p.x + (double)r.x, xf->p.y + (double)r.y, xf->p.z + (double)r.z};
            for (int32_t k = 0; k < 3; ++k)
            {
                box.lo[k] = p[k] < box.lo[k] ? p[k] : box.lo[k];
                box.hi[k] = p[k] > box.hi[k] ? p[k] : box.hi[k];
            }
        }
        for (int32_t k = 0; k < 3; ++k)
        {
            box.lo[k] -= (double)M3_AABB_MARGIN;
            box.hi[k] += (double)M3_AABB_MARGIN;
        }
        return box;
    }

    if (world->shapes.shapeType[shape] == (uint8_t)m3_capsuleShape)
    {
        // Capsule bounds: the two cap-center spheres, min and max in
        // double, same fattening as everything else.
        m3Vec3 r1 = m3RotateVec3(xf->q, world->shapes.shapeGeom[shape].v);
        m3Vec3 r2 = m3RotateVec3(xf->q, world->shapes.shapeGeom[shape].v2);
        double c1[3] = {xf->p.x + (double)r1.x, xf->p.y + (double)r1.y, xf->p.z + (double)r1.z};
        double c2[3] = {xf->p.x + (double)r2.x, xf->p.y + (double)r2.y, xf->p.z + (double)r2.z};
        double fat = (double)(world->shapes.shapeGeom[shape].s + M3_AABB_MARGIN);
        m3Aabb3d box;
        for (int32_t k = 0; k < 3; ++k)
        {
            box.lo[k] = (c1[k] < c2[k] ? c1[k] : c2[k]) - fat;
            box.hi[k] = (c1[k] > c2[k] ? c1[k] : c2[k]) + fat;
        }
        return box;
    }

    m3Vec3 local = world->shapes.shapeGeom[shape].v;
    m3Vec3 r = m3RotateVec3(xf->q, local);
    double cx = xf->p.x + (double)r.x;
    double cy = xf->p.y + (double)r.y;
    double cz = xf->p.z + (double)r.z;
    double fat = (double)(world->shapes.shapeGeom[shape].s + M3_AABB_MARGIN);
    m3Aabb3d box = {{cx - fat, cy - fat, cz - fat}, {cx + fat, cy + fat, cz + fat}};
    return box;
}
