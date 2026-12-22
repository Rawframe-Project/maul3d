// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// What the ways of welding a mesh's contacts share: the shape as the
// triangle kernels need it, one triangle's contact, and the rules for which
// contacts stand.

#ifndef MAUL3D_SRC_MESH_WELD_H
#define MAUL3D_SRC_MESH_WELD_H

#include "heightfield_window.h"
#include "triangle_contact.h"
#include "world_internal.h"

// The convex shape in the mesh frame, and what the triangle kernels need
// of it.
typedef struct m3MeshProbe
{
    uint8_t type;
    m3Quat qRel; // convex frame to mesh frame
    m3Vec3 pRel;
    m3Vec3 s1; // sphere center, or capsule core ends
    m3Vec3 s2;
    float radius;
    const m3HullData* hull;
    m3Quat qHull; // mesh frame to hull frame
    m3Vec3 pHull;
    m3Vec3 lo; // core bounds
    m3Vec3 hi;
} m3MeshProbe;

// What of the shape a contact is asked for: all of it, or a capsule's end
// as the ball it is.
typedef enum m3ProbePart
{
    M3_PROBE_WHOLE,
    M3_PROBE_END1,
    M3_PROBE_END2,
    M3_PROBE_PARTS
} m3ProbePart;

typedef struct m3MeshCandidate
{
    m3TriManifold local;
    int32_t triIndex;
} m3MeshCandidate;

// The ghosts of a height field window, judged as the pair of their own
// field judges them: the same triangle in the same frame against the same
// probe gives the same bits. So the pairs of two fields see one set of
// contacts and one order among them, and never decide apart whether the
// other holds the shape. A ghost's face contact is one its own pair keeps.
// Of the waiting contacts the nearest of all is kept by its own pair, as
// only a nearer one, or an equal one of its own field, comes before it. So
// a contact is left out only where another one holds.
typedef struct Ghosts
{
    int32_t own; // the first ghost triangle; a mesh has none
    const m3HfWindowBuffer* window;
    m3MeshProbe probes[M3_HF_SEAM_FIELDS];
} m3MeshGhosts;

m3MeshProbe m3MakeMeshProbe(const m3World* world, const m3Transform* xfM, int32_t otherShape);

// Face contacts are trusted. A hull face resting on a triangle is trusted
// too when its normal agrees with the triangle's or it sinks deep;
// otherwise it waits like an edge or vertex contact.
M3_NODISCARD bool m3TrustedMeshContact(const m3TriManifold* local);

// Triangle t's contact, in its own field's frame for a ghost. False
// without points.
M3_NODISCARD bool m3MakeMeshCandidate(const m3MeshData* mesh, const m3MeshGhosts* ghosts,
                                      const m3MeshProbe* probe, int32_t t, m3MeshCandidate* cand);
// The same for a part of a round shape.
M3_NODISCARD bool m3MakePartCandidate(const m3MeshData* mesh, const m3MeshGhosts* ghosts,
                                      const m3MeshProbe* probe, m3ProbePart part, int32_t t,
                                      m3MeshCandidate* cand);

// Whether a waiting contact survives, given which of its triangle's
// features were still unclaimed. A convex edge is a real feature and
// always collides; a tilted hull face on a triangle with any convex edge
// is real too (a box teetering on a ridge), and on an all-flat triangle
// only when nothing of the triangle was claimed yet.
M3_NODISCARD bool m3WaitingContactSurvives(int32_t feature, uint8_t convex, int32_t fresh);

// Whether an accepted contact has a say on one with a triangle the shape
// lies beside. An edge that pushes along its triangle rather than off it
// has none.
M3_NODISCARD static inline bool m3MeshContactHasSay(const m3TriManifold* contact)
{
    return contact->feature == M3_TRI_FEATURE_HULL_FACE ||
           m3Dot3(contact->normal, contact->triNormal) > 0.5f;
}

#endif // MAUL3D_SRC_MESH_WELD_H
