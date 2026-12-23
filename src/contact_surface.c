// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The surface a contact meets: a shape's own, or that of the material the
// struck triangle wears.

#include "contact_surface.h"

#include "raycast.h"

// A shape's surface. A mesh with materials wears the entry of the
// struck triangle's group, carried in the first point's flags (points
// are in canonical order, and welded points share a face); a group out
// of range, as a hostile restored manifold could hold, falls to group 0.
m3Surface m3ContactSurface(const m3World* world, int32_t shape, const m3Manifold* manifold)
{
    m3Surface s = {world->shapes.shapeFriction[shape], world->shapes.shapeRestitution[shape],
                   world->shapes.shapeRollingResistance[shape],
                   world->shapes.shapeSurfaceVel[shape]};
    if (world->shapes.shapeType[shape] == (uint8_t)m3_meshShape)
    {
        const m3MeshData* mesh = &world->meshes.meshData[world->shapes.shapeMeshIndex[shape]];
        if (mesh->materialCount > 0)
        {
            int32_t group = manifold->points[0].flags >> 12;
            const m3MeshSurfaceMaterial* m =
                &mesh->materials[group < mesh->materialCount ? group : 0];
            s = (m3Surface){m->friction, m->restitution, m->rollingResistance, m->surfaceVelocity};
        }
    }
    else if (world->shapes.shapeType[shape] == (uint8_t)m3_heightFieldShape)
    {
        // A painted height field's cells, likewise.
        const m3HeightFieldData* hf =
            &world->heightFields.hfData[world->shapes.shapeHfIndex[shape]];
        if (hf->materialCount > 0)
        {
            int32_t group = manifold->points[0].flags >> 12;
            const m3MeshSurfaceMaterial* m = &hf->materials[group < hf->materialCount ? group : 0];
            s = (m3Surface){m->friction, m->restitution, m->rollingResistance, m->surfaceVelocity};
        }
    }
    return s;
}

bool m3HasFaceAt(const m3World* world, int32_t shape, m3Pos3 origin, m3Vec3 at, m3Vec3 up)
{
    const float reach = 0.01f;
    const float sameNormal = 1.0f - 1.0e-6f;
    m3Vec3 from = m3Add3(at, m3MulSV3(reach, up));
    m3Pos3 start = {origin.x + (double)from.x, origin.y + (double)from.y,
                    origin.z + (double)from.z};
    m3CastResult hit = m3PathMeetsShape(world, shape, start, m3MulSV3(-2.0f * reach, up), 0.0f);
    return hit.hit && m3Dot3(hit.normal, up) >= sameNormal;
}
