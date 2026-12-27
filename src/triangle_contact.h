// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
// Copyright (c) 2025 Erin Catto (Box3D)
//
// Convex shapes against one triangle: the kernels the welded mesh
// pipeline (manifold_mesh.c) runs per candidate triangle.
//
// Altered from Box3D's types.h.
// Theirs: what the contact with one triangle holds, its feature among it.
// Ours: the features beside a face.
// Their license is in LICENSES/MIT-box3d.txt.

#ifndef MAUL3D_SRC_TRIANGLE_CONTACT_H
#define MAUL3D_SRC_TRIANGLE_CONTACT_H

#include "world_internal.h"

// One triangle's local manifold: midway contact points (each anchor
// recovers as point -/+ half the separation along the normal).
// feature: vertex bitmask (1|2|4, 7 = triangle face) or 8 = hull
// face contact (the hull path's special acceptance rules).
#define M3_TRI_FEATURE_HULL_FACE 8
// The hull lies beside the triangle rather than on it, and no ridge of it
// is in the way: the contact has the triangle's own normal, and stands only
// where nothing the hull touches says otherwise.
#define M3_TRI_FEATURE_BESIDE 16

typedef struct m3TriManifold
{
    m3Vec3 normal;    // mesh frame, triangle toward shape
    m3Vec3 triNormal; // mesh frame (the hull-face acceptance reads it)
    float dist2;      // closest squared distance (the tentative sort key)
    int32_t pointCount;
    int32_t feature;
    m3Vec3 point[4];
    float separation[4];
    uint16_t localId[4];
} m3TriManifold;

// Each kernel takes the triangle counterclockwise seen from its front and
// culls shapes behind it. The sphere and capsule run in the triangle's
// frame; the hull kernel runs in the hull's frame.
void m3CollideSphereTriangle(m3TriManifold* out, m3Vec3 center, float radius, const m3Vec3 tri[3]);
void m3CollideCapsuleTriangle(m3TriManifold* out, m3Vec3 c1, m3Vec3 c2, float radius,
                              const m3Vec3 tri[3]);
// convex has a bit per edge of the triangle, as m3MeshData's edgeFlags.
void m3CollideHullTriangle(m3TriManifold* out, const m3HullData* hull, const m3Vec3 tri[3],
                           uint8_t convex);

#endif // MAUL3D_SRC_TRIANGLE_CONTACT_H
