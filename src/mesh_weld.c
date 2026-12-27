// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
// Copyright (c) 2025 Erin Catto (Box3D)
//
// The rules for welding a mesh's contacts (mesh_weld.h).
//
// Altered from Box3D's mesh_contact.c.
// Theirs: which contacts count at once.
// Ours: all else.
// Their license is in LICENSES/MIT-box3d.txt.

#include "mesh_weld.h"

#include "manifold.h"
#include "shape_state.h"

#include <float.h>
#include <string.h>

static void GrowBounds(m3MeshProbe* probe, m3Vec3 p)
{
    probe->lo =
        (m3Vec3){m3MinF(probe->lo.x, p.x), m3MinF(probe->lo.y, p.y), m3MinF(probe->lo.z, p.z)};
    probe->hi =
        (m3Vec3){m3MaxF(probe->hi.x, p.x), m3MaxF(probe->hi.y, p.y), m3MaxF(probe->hi.z, p.z)};
}

m3MeshProbe m3MakeMeshProbe(const m3World* world, const m3Transform* xfM, int32_t otherShape)
{
    m3MeshProbe probe;
    memset(&probe, 0, sizeof(probe));
    m3Transform xfO = m3ShapeWorldTransform(world, otherShape);
    m3Quat conjM = {-xfM->q.x, -xfM->q.y, -xfM->q.z, xfM->q.w};
    probe.type = world->shapes.shapeType[otherShape];
    probe.qRel = m3MulQuat(conjM, xfO.q);
    m3Vec3 dp = {(float)(xfO.p.x - xfM->p.x), (float)(xfO.p.y - xfM->p.y),
                 (float)(xfO.p.z - xfM->p.z)};
    probe.pRel = m3InvRotateVec3(xfM->q, dp);
    probe.radius = world->shapes.shapeGeom[otherShape].s;
    probe.lo = (m3Vec3){FLT_MAX, FLT_MAX, FLT_MAX};
    probe.hi = (m3Vec3){-FLT_MAX, -FLT_MAX, -FLT_MAX};
    const m3ShapeGeom* g = &world->shapes.shapeGeom[otherShape];
    if (probe.type == (uint8_t)m3_hullShape)
    {
        // The hull kernel runs in the hull's frame: triangles go in,
        // results come back out.
        probe.hull = m3ShapeHull(world, otherShape);
        probe.qHull = (m3Quat){-probe.qRel.x, -probe.qRel.y, -probe.qRel.z, probe.qRel.w};
        probe.pHull = m3Neg3(m3InvRotateVec3(probe.qRel, probe.pRel));
        probe.radius = 0.0f;
        for (int32_t v = 0; v < probe.hull->vertexCount; ++v)
        {
            GrowBounds(&probe,
                       m3Add3(m3RotateVec3(probe.qRel, probe.hull->vertices[v]), probe.pRel));
        }
        return probe;
    }
    probe.s1 = m3Add3(m3RotateVec3(probe.qRel, g->v), probe.pRel);
    probe.s2 = probe.type == (uint8_t)m3_capsuleShape
                   ? m3Add3(m3RotateVec3(probe.qRel, g->v2), probe.pRel)
                   : probe.s1;
    GrowBounds(&probe, probe.s1);
    GrowBounds(&probe, probe.s2);
    return probe;
}

// One triangle's contact in the mesh frame; false without points.
M3_NODISCARD static bool TriangleContact(const m3MeshProbe* probe, m3ProbePart part,
                                         const m3Vec3 tri[3], uint8_t convex, m3TriManifold* local)
{
    memset(local, 0, sizeof(*local));
    if (part != M3_PROBE_WHOLE || probe->type == (uint8_t)m3_sphereShape)
    {
        m3Vec3 center = part == M3_PROBE_END2 ? probe->s2 : probe->s1;
        m3CollideSphereTriangle(local, center, probe->radius, tri);
    }
    else if (probe->type == (uint8_t)m3_capsuleShape)
    {
        m3CollideCapsuleTriangle(local, probe->s1, probe->s2, probe->radius, tri);
    }
    else
    {
        m3Vec3 inHull[3];
        for (int32_t k = 0; k < 3; ++k)
        {
            inHull[k] = m3Add3(m3RotateVec3(probe->qHull, tri[k]), probe->pHull);
        }
        m3CollideHullTriangle(local, probe->hull, inHull, convex);
        local->normal = m3RotateVec3(probe->qRel, local->normal);
        local->triNormal = m3RotateVec3(probe->qRel, local->triNormal);
        for (int32_t k = 0; k < local->pointCount; ++k)
        {
            local->point[k] = m3Add3(m3RotateVec3(probe->qRel, local->point[k]), probe->pRel);
        }
    }
    return local->pointCount > 0;
}

bool m3TrustedMeshContact(const m3TriManifold* local)
{
    if (local->feature == 7)
    {
        return true;
    }
    if (local->feature != M3_TRI_FEATURE_HULL_FACE)
    {
        return false;
    }
    float deepest = FLT_MAX;
    for (int32_t k = 0; k < local->pointCount; ++k)
    {
        deepest = m3MinF(deepest, local->separation[k]);
    }
    return m3Dot3(local->triNormal, local->normal) > 0.5f || deepest < -2.0f * 0.005f;
}

bool m3MakeMeshCandidate(const m3MeshData* mesh, const m3MeshGhosts* ghosts,
                         const m3MeshProbe* probe, int32_t t, m3MeshCandidate* cand)
{
    return m3MakePartCandidate(mesh, ghosts, probe, M3_PROBE_WHOLE, t, cand);
}

bool m3MakePartCandidate(const m3MeshData* mesh, const m3MeshGhosts* ghosts,
                         const m3MeshProbe* probe, m3ProbePart part, int32_t t,
                         m3MeshCandidate* cand)
{
    m3Vec3 tri[3];
    int32_t ghost = t - ghosts->own;
    if (ghosts->window != NULL && ghost >= 0)
    {
        memcpy(tri, ghosts->window->ghostTris[ghost], sizeof(tri));
        probe = &ghosts->probes[ghosts->window->ghostField[ghost / 2]];
    }
    else
    {
        for (int32_t k = 0; k < 3; ++k)
        {
            tri[k] = mesh->vertices[mesh->indices[3 * t + k]];
        }
    }
    float reach = probe->radius + M3_SPECULATIVE_DISTANCE;
    m3Vec3 tlo = {m3MinF(tri[0].x, m3MinF(tri[1].x, tri[2].x)) - reach,
                  m3MinF(tri[0].y, m3MinF(tri[1].y, tri[2].y)) - reach,
                  m3MinF(tri[0].z, m3MinF(tri[1].z, tri[2].z)) - reach};
    m3Vec3 thi = {m3MaxF(tri[0].x, m3MaxF(tri[1].x, tri[2].x)) + reach,
                  m3MaxF(tri[0].y, m3MaxF(tri[1].y, tri[2].y)) + reach,
                  m3MaxF(tri[0].z, m3MaxF(tri[1].z, tri[2].z)) + reach};
    if (probe->hi.x < tlo.x || probe->lo.x > thi.x || probe->hi.y < tlo.y || probe->lo.y > thi.y ||
        probe->hi.z < tlo.z || probe->lo.z > thi.z)
    {
        return false;
    }
    cand->triIndex = t;
    return TriangleContact(probe, part, tri, mesh->edgeFlags[t], &cand->local);
}

bool m3WaitingContactSurvives(int32_t feature, uint8_t convex, int32_t fresh)
{
    switch (feature)
    {
    case 1 | 2:
        return (convex & 1) != 0 || (fresh & 1) != 0;
    case 2 | 4:
        return (convex & 2) != 0 || (fresh & 2) != 0;
    case 1 | 4:
        return (convex & 4) != 0 || (fresh & 4) != 0;
    case 1:
        return (fresh & 8) != 0;
    case 2:
        return (fresh & 16) != 0;
    case 4:
        return (fresh & 32) != 0;
    case M3_TRI_FEATURE_HULL_FACE:
        return convex != 0 || fresh == 63;
    default:
        return false;
    }
}
