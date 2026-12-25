// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Restore's mass checks: the mass floors, the mass limit, every joint's
// lever ratio and the arms of every contact that goes on, asked of the bytes a restore checks
// before any of them lands, through the computation the world itself runs.

#include "snapshot_mass.h"

#include "hull.h"
#include "joint_lever.h"
#include "shape.h"
#include "world_state.h"

#include <float.h>
#include <stddef.h>
#include <string.h>

// Where each hull slot's content starts in the tail, or -1 for an empty
// slot; TailFits has checked every count and size.
static void HullContentStarts(const m3SnapshotView* view, int64_t cursor, int64_t* starts)
{
    const uint8_t* raw = view->raw;
    for (int32_t h = 0; h < view->layout.counts.used[m3_pool_hull]; ++h)
    {
        int32_t counts[4];
        memcpy(counts, raw + cursor, sizeof(counts));
        cursor += 16;
        starts[h] = counts[0] > 0 ? cursor : -1;
        if (counts[0] > 0)
        {
            cursor += 4 + 2 * (int64_t)sizeof(m3Vec3) + (int64_t)sizeof(m3Mat3) +
                      counts[0] * (int64_t)sizeof(m3Vec3) +
                      counts[1] * ((int64_t)sizeof(m3Vec3) + 4 + 1 + 2) + counts[2] +
                      counts[3] * (int64_t)sizeof(m3HullHalfEdge);
        }
    }
}

// The incoming block of a world field.
#define M3_IN(field) (view->blocks + m3StateBlockAt(world, &view->layout, offsetof(m3World, field)))

// The incoming shape arrays, and the hull records' starts, that the mass
// computation reads; hull holds the unit mass properties and the vertices
// of the shape read last.
typedef struct IncomingShapes
{
    const uint8_t* next;
    const uint8_t* types;
    const uint8_t* geoms;
    const uint8_t* densities;
    const uint8_t* hullIndices;
    const uint8_t* hasOffset;
    const uint8_t* localPos;
    const uint8_t* localRot;
    const uint8_t* sensors;
    const uint8_t* categories;
    const uint8_t* masks;
    const uint8_t* groups;
    const uint8_t* raw;
    const int64_t* starts;
    m3HullData* hull;
} IncomingShapes;

static void ReadIncomingShape(const void* context, int32_t s, m3MassShape* out)
{
    const IncomingShapes* in = (const IncomingShapes*)context;
    int32_t h;
    out->type = in->types[s];
    out->hasOffset = in->hasOffset[s];
    memcpy(&out->geom, in->geoms + (size_t)s * sizeof(m3ShapeGeom), sizeof(out->geom));
    memcpy(&out->density, in->densities + 4 * (size_t)s, sizeof(out->density));
    memcpy(&out->localPos, in->localPos + (size_t)s * sizeof(m3Vec3), sizeof(out->localPos));
    memcpy(&out->localRot, in->localRot + (size_t)s * sizeof(m3Quat), sizeof(out->localRot));
    memcpy(&out->next, in->next + 4 * (size_t)s, sizeof(out->next));
    uint64_t category;
    uint64_t mask;
    int32_t group;
    memcpy(&category, in->categories + 8 * (size_t)s, sizeof(category));
    memcpy(&mask, in->masks + 8 * (size_t)s, sizeof(mask));
    memcpy(&group, in->groups + 4 * (size_t)s, sizeof(group));
    out->collides = m3ShapeCanCollide(in->sensors[s], category, mask, group) ? 1 : 0;
    memcpy(&h, in->hullIndices + 4 * (size_t)s, sizeof(h));
    memset(&in->hull->unitMass, 0, sizeof(in->hull->unitMass));
    memset(&in->hull->unitCom, 0, sizeof(in->hull->unitCom));
    memset(&in->hull->unitInertiaCom, 0, sizeof(in->hull->unitInertiaCom));
    in->hull->vertexCount = 0;
    if (h >= 0 && in->starts[h] >= 0)
    {
        // The record: its four counts, the unit mass properties, the
        // vertex centroid, then the vertices (src/snapshot_walk.c).
        const uint8_t* at = in->raw + in->starts[h];
        memcpy(&in->hull->vertexCount, at - 16, sizeof(in->hull->vertexCount));
        memcpy(&in->hull->unitMass, at, sizeof(in->hull->unitMass));
        memcpy(&in->hull->unitCom, at + 4, sizeof(in->hull->unitCom));
        memcpy(&in->hull->unitInertiaCom, at + 4 + sizeof(m3Vec3),
               sizeof(in->hull->unitInertiaCom));
        memcpy(in->hull->vertices, at + 4 + 2 * sizeof(m3Vec3) + sizeof(m3Mat3),
               (size_t)in->hull->vertexCount * sizeof(m3Vec3));
    }
    out->hull = h >= 0 ? in->hull : NULL;
}

// How far a contact's arm to a hull may reach, worked out once for each shape.
static float ReachOf(const IncomingShapes* shapes, int32_t s, m3Vec3 center, float* reaches)
{
    if (reaches[s] < 0.0f)
    {
        m3MassShape shape;
        ReadIncomingShape(shapes, s, &shape);
        reaches[s] = 1.01f * m3HullReach(&shape, center) + 0.001f;
    }
    return reaches[s];
}

// Whether one kept contact's points can be a full test's: the arm to a hull
// ends on it, the one to a plane (whose reach is negative) where the other arm
// and the separation put it, and no point is deeper than the bodies are long.
// An arm is rounded at the distance between the bodies, however small its hull.
M3_NODISCARD static bool PointsFit(const m3Manifold* m, const m3FullTest* test, float reachA,
                                   float reachB)
{
    bool fits = true;
    for (int32_t k = 0; k < m->pointCount && fits; ++k)
    {
        m3Vec3 a = m->points[k].anchorA;
        m3Vec3 b = m->points[k].anchorB;
        float sep = test->separations[k];
        float lengths = m3Length3(test->between) + m3Length3(a) + m3Length3(b);
        m3Vec3 off = m3Sub3(m3Sub3(m3Add3(test->between, b), a), m3MulSV3(sep, m->normal));
        float rounding = 1.0e-5f * lengths;
        bool plane = reachA < 0.0f || reachB < 0.0f;
        // Lengths past float range would bound nothing.
        fits = lengths <= FLT_MAX && (reachA < 0.0f || m3Length3(a) <= reachA + rounding) &&
               (reachB < 0.0f || m3Length3(b) <= reachB + rounding) &&
               sep >= -1.01f * lengths - 0.001f &&
               (!plane || m3Length3(off) <= 0.001f + rounding + 0.25f * m3AbsF(sep));
    }
    return fits;
}

// Whether every contact that goes on from a full test holds arms and
// separations one can have made: the step solves with them as they stand.
// levers has the bodies' centers. False when memory runs out.
M3_NODISCARD static bool KeptContactsFit(m3World* world, const m3SnapshotView* view,
                                         const IncomingShapes* shapes, const m3LeverBody* levers,
                                         bool* fits)
{
    const uint8_t* keys = M3_IN(contacts.pairKeys);
    const uint8_t* manifolds = M3_IN(contacts.manifolds);
    const uint8_t* tests = M3_IN(contacts.tests);
    const uint8_t* bodies = M3_IN(shapes.shapeBody);
    int32_t shapeCap = view->layout.counts.used[m3_pool_shape];
    float* reaches =
        (float*)m3AllocArray(&world->heap, shapeCap > 0 ? shapeCap : 1, (int64_t)sizeof(float));
    if (reaches == NULL)
    {
        return false;
    }
    for (int32_t s = 0; s < shapeCap; ++s)
    {
        reaches[s] = -1.0f;
    }
    for (int32_t i = 0; *fits && i < view->layout.counts.pairs; ++i)
    {
        m3FullTest test;
        memcpy(&test, tests + (size_t)i * sizeof(test), sizeof(test));
        if (!m3KeepsContact(&test))
        {
            continue;
        }
        uint64_t key;
        m3Manifold manifold;
        memcpy(&key, keys + 8 * (size_t)i, sizeof(key));
        memcpy(&manifold, manifolds + (size_t)i * sizeof(manifold), sizeof(manifold));
        float reach[2];
        for (int32_t side = 0; side < 2; ++side)
        {
            int32_t s = side == 0 ? (int32_t)(key >> 32) : (int32_t)(key & 0xFFFFFFFFu);
            int32_t b;
            memcpy(&b, bodies + 4 * (size_t)s, sizeof(b));
            reach[side] = shapes->types[s] == (uint8_t)m3_hullShape
                              ? ReachOf(shapes, s, levers[b].center, reaches)
                              : -1.0f;
        }
        *fits = PointsFit(&manifold, &test, reach[0], reach[1]);
    }
    m3Free(&world->heap, reaches);
    return true;
}

// Whether every incoming dynamic body keeps its contact lever ratio, and
// every incoming joint its lever ratio, at the masses the incoming bodies
// take from their shapes, as restore will compute them.
M3_NODISCARD static bool IncomingLeversFit(m3World* world, const m3SnapshotView* view,
                                           const IncomingShapes* shapes, bool* fits)
{
    const uint8_t* bodyAlive = M3_IN(bodies.bodyPool.alive);
    const uint8_t* bodyTypes = M3_IN(bodies.types);
    const uint8_t* heads = M3_IN(bodies.bodyShapeHead);
    const uint8_t* jointAlive = M3_IN(joints.jointPool.alive);
    const uint8_t* jointTypes = M3_IN(joints.jointType);
    const uint8_t* bodiesA = M3_IN(joints.jointBodyA);
    const uint8_t* bodiesB = M3_IN(joints.jointBodyB);
    const uint8_t* localsA = M3_IN(joints.jointLocalA);
    const uint8_t* localsB = M3_IN(joints.jointLocalB);
    int32_t bodyCap = view->layout.counts.used[m3_pool_body];
    m3LeverBody* levers =
        (m3LeverBody*)m3AllocArray(&world->heap, bodyCap > 0 ? bodyCap : 1, sizeof(m3LeverBody));
    if (levers == NULL)
    {
        return false;
    }
    *fits = true;
    for (int32_t b = 0; b < bodyCap; ++b)
    {
        m3LeverBody none = {0.0f, m3MakeZeroMat3(), {0.0f, 0.0f, 0.0f}};
        levers[b] = none;
        if (bodyAlive[b] != 0 && bodyTypes[b] == (uint8_t)m3_dynamicBody)
        {
            int32_t head;
            m3Mat3 inertia;
            bool massive;
            memcpy(&head, heads + 4 * (size_t)b, sizeof(head));
            levers[b] = m3DynamicMassOf(ReadIncomingShape, shapes, head, &inertia, &massive);
            *fits = *fits && m3ContactLeverFits(ReadIncomingShape, shapes, head, &levers[b],
                                                &inertia, massive);
        }
    }
    for (int32_t j = 0; *fits && j < view->layout.counts.used[m3_pool_joint]; ++j)
    {
        if (jointAlive[j] == 0)
        {
            continue;
        }
        int32_t a;
        int32_t b;
        m3Vec3 localA;
        m3Vec3 localB;
        memcpy(&a, bodiesA + 4 * (size_t)j, sizeof(a));
        memcpy(&b, bodiesB + 4 * (size_t)j, sizeof(b));
        memcpy(&localA, localsA + (size_t)j * sizeof(m3Vec3), sizeof(localA));
        memcpy(&localB, localsB + (size_t)j * sizeof(m3Vec3), sizeof(localB));
        *fits = m3LeverFits(jointTypes[j], &levers[a], localA, &levers[b], localB);
    }
    bool allocated = !*fits || KeptContactsFit(world, view, shapes, levers, fits);
    m3Free(&world->heap, levers);
    return allocated;
}

// Whether every incoming dynamic body's shapes keep the mass floors and
// the body within M3_MASS_LIMIT, the bounds its creates and setters
// kept, through the check they ask, every joint its lever ratio, and every
// kept contact arms that end on its shapes. The
// links check has made the shape lists, joint bodies and content indices
// safe to follow.
m3Result m3SnapshotMassesFit(m3World* world, const m3SnapshotView* view, int64_t hullCursor)
{
    const uint8_t* raw = view->raw;
    int32_t hulls = view->layout.counts.used[m3_pool_hull];
    int64_t* starts =
        (int64_t*)m3AllocArray(&world->heap, hulls > 0 ? hulls : 1, (int64_t)sizeof(int64_t));
    if (starts == NULL)
    {
        return m3_errorCapacity;
    }
    HullContentStarts(view, hullCursor, starts);
    const uint8_t* alive = M3_IN(bodies.bodyPool.alive);
    const uint8_t* types = M3_IN(bodies.types);
    const uint8_t* heads = M3_IN(bodies.bodyShapeHead);
    const uint8_t* next = M3_IN(shapes.shapeNext);
    const uint8_t* shapeTypes = M3_IN(shapes.shapeType);
    const uint8_t* geoms = M3_IN(shapes.shapeGeom);
    const uint8_t* densities = M3_IN(shapes.shapeDensity);
    const uint8_t* hullIndices = M3_IN(shapes.shapeHullIndex);
    m3HullData hull; // only the unit mass properties are read
    memset(&hull, 0, sizeof(hull));
    bool fits = true;
    for (int32_t b = 0; fits && b < view->layout.counts.used[m3_pool_body]; ++b)
    {
        if (alive[b] == 0 || types[b] != (uint8_t)m3_dynamicBody)
        {
            continue;
        }
        double total = 0.0;
        int32_t s;
        memcpy(&s, heads + 4 * (size_t)b, sizeof(s));
        while (fits && s != -1)
        {
            m3ShapeGeom geom;
            float density;
            int32_t h;
            memcpy(&geom, geoms + (size_t)s * sizeof(m3ShapeGeom), sizeof(geom));
            memcpy(&density, densities + 4 * (size_t)s, sizeof(density));
            memcpy(&h, hullIndices + 4 * (size_t)s, sizeof(h));
            // A hull shape names a live slot (the links check); an empty
            // one weighs nothing, below the floor.
            memset(&hull.unitMass, 0, sizeof(hull.unitMass));
            memset(&hull.unitInertiaCom, 0, sizeof(hull.unitInertiaCom));
            if (h >= 0 && starts[h] >= 0)
            {
                const uint8_t* at = raw + starts[h];
                memcpy(&hull.unitMass, at, sizeof(hull.unitMass));
                memcpy(&hull.unitCom, at + 4, sizeof(hull.unitCom));
                memcpy(&hull.unitInertiaCom, at + 4 + sizeof(m3Vec3), sizeof(hull.unitInertiaCom));
            }
            fits = m3ShapeMassFloors(shapeTypes[s], &geom, h >= 0 ? &hull : NULL, density, &total);
            memcpy(&s, next + 4 * (size_t)s, sizeof(s));
        }
        fits = fits && total <= (double)M3_MASS_LIMIT;
    }
    IncomingShapes shapes = {next,
                             shapeTypes,
                             geoms,
                             densities,
                             hullIndices,
                             M3_IN(shapes.shapeHasOffset),
                             M3_IN(shapes.shapeLocalPos),
                             M3_IN(shapes.shapeLocalRot),
                             M3_IN(shapes.shapeSensor),
                             M3_IN(shapes.shapeCategory),
                             M3_IN(shapes.shapeMask),
                             M3_IN(shapes.shapeGroup),
                             raw,
                             starts,
                             &hull};
    bool allocated = !fits || IncomingLeversFit(world, view, &shapes, &fits);
    m3Free(&world->heap, starts);
    if (!allocated)
    {
        return m3_errorCapacity;
    }
    return fits ? m3_success : m3_errorFormat;
}
