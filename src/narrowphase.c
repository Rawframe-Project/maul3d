// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The narrow phase: one collider per shape-type pair, chosen from a
// [typeA][typeB] table. contact_update.c runs it over the step's pairs.

#include "narrowphase.h"

#include "distance.h"
#include "further.h"
#include "manifold.h"
#include "shape_state.h"
#include "world_internal.h"

#include <float.h>
#include <string.h>

typedef void m3CollidePairFunction(m3World* world, m3Manifold* fresh, int32_t shapeA,
                                   int32_t shapeB);

// Whether a shape rides the pipelines of ground in many pieces: a ball, a
// capsule or a hull.
M3_NODISCARD static bool IsConvex(const m3World* world, int32_t shape)
{
    uint8_t type = world->shapes.shapeType[shape];
    return type == (uint8_t)m3_sphereShape || type == (uint8_t)m3_capsuleShape ||
           type == (uint8_t)m3_hullShape;
}

static void CollideVoxel(m3World* world, m3Manifold* fresh, int32_t shapeA, int32_t shapeB,
                         m3FurtherList* further)
{
    memset(fresh, 0, sizeof(*fresh));
    bool voxelIsA = world->shapes.shapeType[shapeA] == (uint8_t)m3_voxelChunkShape;
    int32_t voxelShape = voxelIsA ? shapeA : shapeB;
    int32_t otherShape = voxelIsA ? shapeB : shapeA;
    if (IsConvex(world, otherShape))
    {
        m3CollideVoxelConvex(world, fresh, voxelShape, otherShape, voxelIsA, further);
    }
}

static void CollideHeightField(m3World* world, m3Manifold* fresh, int32_t shapeA, int32_t shapeB,
                               m3FurtherList* further)
{
    memset(fresh, 0, sizeof(*fresh));
    bool hfIsA = world->shapes.shapeType[shapeA] == (uint8_t)m3_heightFieldShape;
    int32_t hfShape = hfIsA ? shapeA : shapeB;
    int32_t otherShape = hfIsA ? shapeB : shapeA;
    if (IsConvex(world, otherShape))
    {
        m3CollideHeightFieldConvex(world, fresh, hfShape, otherShape, hfIsA, further);
    }
}

static void CollideMesh(m3World* world, m3Manifold* fresh, int32_t shapeA, int32_t shapeB,
                        m3FurtherList* further)
{
    memset(fresh, 0, sizeof(*fresh));
    bool meshIsA = world->shapes.shapeType[shapeA] == (uint8_t)m3_meshShape;
    int32_t meshShape = meshIsA ? shapeA : shapeB;
    int32_t otherShape = meshIsA ? shapeB : shapeA;
    if (world->shapes.shapeType[otherShape] != (uint8_t)m3_planeShape)
    {
        // Sphere, capsule, and hull all ride the welded
        // per-triangle pipeline.
        m3CollideMeshConvex(world, fresh, meshShape, otherShape, meshIsA, further);
    }
}

static void CollideVoxelPair(m3World* world, m3Manifold* fresh, int32_t shapeA, int32_t shapeB)
{
    CollideVoxel(world, fresh, shapeA, shapeB, NULL);
}

static void CollideHeightFieldPair(m3World* world, m3Manifold* fresh, int32_t shapeA,
                                   int32_t shapeB)
{
    CollideHeightField(world, fresh, shapeA, shapeB, NULL);
}

static void CollideMeshPair(m3World* world, m3Manifold* fresh, int32_t shapeA, int32_t shapeB)
{
    CollideMesh(world, fresh, shapeA, shapeB, NULL);
}

// The vertices of a hull that a plane may hold.
typedef struct Corners
{
    int32_t index[M3_HULL_MAX_VERTS];
    float sep[M3_HULL_MAX_VERTS];
    double at[M3_HULL_MAX_VERTS][3];
    int32_t count;
} Corners;

// How fast a corner of the hull comes to the plane, which goes as its body's
// middle does.
static float ClosingAt(const m3World* world, int32_t planeBody, int32_t hullBody,
                       const double at[3], m3Vec3 n)
{
    const m3Bodies* bodies = &world->bodies;
    m3Vec3 arm = m3AnchorFromCom(world, hullBody, at[0], at[1], at[2]);
    m3Vec3 v = m3Add3(bodies->linearVelocities[hullBody],
                      m3Cross3(bodies->angularVelocities[hullBody], arm));
    return m3Dot3(m3Sub3(bodies->linearVelocities[planeBody], v), n);
}

// The corners of the face a hull turns toward a plane, a bit each.
static uint64_t FaceToward(const m3HullData* hull, m3Quat q, m3Vec3 n)
{
    m3Vec3 local = m3InvRotateVec3(q, n);
    int32_t best = 0;
    for (int32_t f = 1; f < hull->faceCount; ++f)
    {
        best =
            m3Dot3(hull->faceNormals[f], local) < m3Dot3(hull->faceNormals[best], local) ? f : best;
    }
    uint64_t corners = 0;
    for (int32_t k = 0; k < hull->faceVertCounts[best]; ++k)
    {
        corners |= 1ull << hull->faceIndices[hull->faceVertStart[best] + k];
    }
    return corners;
}

// Of the corners within a longer reach leaves the face that comes down, and
// those that a contact would hold at the time the first of all is at the plane.
// Every corner of a small box that falls fast is within the reach, and it would
// else be held by its upper ones.
static void KeepWhatLands(const m3World* world, int32_t planeBody, int32_t hullBody, m3Vec3 n,
                          uint64_t face, Corners* corners)
{
    float closing[M3_HULL_MAX_VERTS];
    float first = FLT_MAX;
    for (int32_t c = 0; c < corners->count; ++c)
    {
        closing[c] = ClosingAt(world, planeBody, hullBody, corners->at[c], n);
        if (corners->sep[c] <= 0.0f)
        {
            first = 0.0f;
        }
        else if (closing[c] > 0.0f)
        {
            first = m3MinF(first, corners->sep[c] / closing[c]);
        }
    }
    int32_t kept = 0;
    for (int32_t c = 0; c < corners->count; ++c)
    {
        float then = corners->sep[c] - (first < FLT_MAX ? first * closing[c] : 0.0f);
        if (then < M3_SPECULATIVE_DISTANCE || (face >> corners->index[c] & 1) != 0)
        {
            corners->index[kept] = corners->index[c];
            corners->sep[kept] = corners->sep[c];
            memcpy(corners->at[kept], corners->at[c], sizeof(corners->at[c]));
            kept += 1;
        }
    }
    corners->count = kept;
}

static void PlaneHullWithin(const m3World* world, m3Manifold* fresh, int32_t shapeA, int32_t shapeB,
                            float reach)
{
    uint8_t typeA = world->shapes.shapeType[shapeA];
    // Plane versus hull: every hull vertex within the reach is a
    // candidate, four of them spread over the patch survive, in
    // ascending vertex order. Feature id = vertex index, so the
    // carry follows each corner across rebuilds.
    memset(fresh, 0, sizeof(*fresh));
    int32_t planeShape = typeA == (uint8_t)m3_planeShape ? shapeA : shapeB;
    int32_t hullShape = planeShape == shapeA ? shapeB : shapeA;
    const m3HullData* hull = m3ShapeHull(world, hullShape);
    int32_t planeBody = world->shapes.shapeBody[planeShape];
    int32_t hullBody = world->shapes.shapeBody[hullShape];
    m3Transform xfS = m3ShapeWorldTransform(world, hullShape);
    const m3Transform* xf = &xfS;
    double offset;
    m3Vec3 n = m3PlaneWorld(world, planeShape, &offset);

    Corners corners;
    corners.count = 0;
    for (int32_t v = 0; v < hull->vertexCount; ++v)
    {
        m3Vec3 r = m3RotateVec3(xf->q, hull->vertices[v]);
        double wx = xf->p.x + (double)r.x;
        double wy = xf->p.y + (double)r.y;
        double wz = xf->p.z + (double)r.z;
        double sep = (double)n.x * wx + (double)n.y * wy + (double)n.z * wz - offset;
        if ((float)sep < reach)
        {
            corners.index[corners.count] = v;
            corners.sep[corners.count] = (float)sep;
            corners.at[corners.count][0] = wx;
            corners.at[corners.count][1] = wy;
            corners.at[corners.count][2] = wz;
            corners.count += 1;
        }
    }
    if (reach > M3_SPECULATIVE_DISTANCE)
    {
        KeepWhatLands(world, planeBody, hullBody, n, FaceToward(hull, xf->q, n), &corners);
    }
    // Four candidates spread over the patch, in ascending vertex order.
    m3Vec3 candP[M3_HULL_MAX_VERTS];
    for (int32_t c = 0; c < corners.count; ++c)
    {
        candP[c] = (m3Vec3){(float)(corners.at[c][0] - corners.at[0][0]),
                            (float)(corners.at[c][1] - corners.at[0][1]),
                            (float)(corners.at[c][2] - corners.at[0][2])};
    }
    int32_t kept[M3_MANIFOLD_MAX_POINTS];
    int32_t keptCount = m3ReduceContactPoints(candP, corners.sep, corners.count, n, kept);
    fresh->normal = n; // plane (A) toward hull (B)
    fresh->pointCount = keptCount;
    for (int32_t k = 0; k < keptCount; ++k)
    {
        int32_t c = kept[k];
        double sepD = (double)corners.sep[c];
        double px = corners.at[c][0] - (double)n.x * sepD;
        double py = corners.at[c][1] - (double)n.y * sepD;
        double pz = corners.at[c][2] - (double)n.z * sepD;
        fresh->points[k].anchorA = m3AnchorFromCom(world, planeBody, px, py, pz);
        fresh->points[k].anchorB =
            m3AnchorFromCom(world, hullBody, corners.at[c][0], corners.at[c][1], corners.at[c][2]);
        fresh->points[k].separation = corners.sep[c];
        fresh->points[k].id = (uint16_t)corners.index[c];
    }
    if (planeShape != shapeA)
    {
        fresh->normal = m3Neg3(fresh->normal);
        for (int32_t k = 0; k < keptCount; ++k)
        {
            m3Vec3 tmp = fresh->points[k].anchorA;
            fresh->points[k].anchorA = fresh->points[k].anchorB;
            fresh->points[k].anchorB = tmp;
        }
    }
}

static void CollidePlaneHullPair(m3World* world, m3Manifold* fresh, int32_t shapeA, int32_t shapeB)
{
    PlaneHullWithin(world, fresh, shapeA, shapeB, M3_SPECULATIVE_DISTANCE);
}

static void HullHullWithin(const m3World* world, m3Manifold* fresh, int32_t shapeA, int32_t shapeB,
                           float reach)
{
    // Hull versus hull: the SAT runs in A's frame on a
    // float relative pose (doubles localized here), then the
    // manifold rotates out to world with COM-relative anchors.
    int32_t bodyA = world->shapes.shapeBody[shapeA];
    int32_t bodyB = world->shapes.shapeBody[shapeB];
    m3Transform xfAv = m3ShapeWorldTransform(world, shapeA);
    m3Transform xfBv = m3ShapeWorldTransform(world, shapeB);
    const m3Transform* xfA = &xfAv;
    const m3Transform* xfB = &xfBv;
    m3Quat conjA = {-xfA->q.x, -xfA->q.y, -xfA->q.z, xfA->q.w};
    m3Quat qRel = m3MulQuat(conjA, xfB->q);
    m3Vec3 dp = {(float)(xfB->p.x - xfA->p.x), (float)(xfB->p.y - xfA->p.y),
                 (float)(xfB->p.z - xfA->p.z)};
    m3Vec3 pRel = m3InvRotateVec3(xfA->q, dp);
    *fresh =
        m3CollideHulls(m3ShapeHull(world, shapeA), m3ShapeHull(world, shapeB), qRel, pRel, reach);
    if (fresh->pointCount > 0)
    {
        fresh->normal = m3RotateVec3(xfA->q, fresh->normal);
        for (int32_t k = 0; k < fresh->pointCount; ++k)
        {
            // Anchors arrive as positions in A's frame; lift to
            // world, then re-base to each COM.
            m3Vec3 lA = fresh->points[k].anchorA;
            m3Vec3 lB = fresh->points[k].anchorB;
            m3Vec3 rA = m3RotateVec3(xfA->q, lA);
            m3Vec3 rB = m3RotateVec3(xfA->q, lB);
            fresh->points[k].anchorA =
                m3AnchorFromCom(world, bodyA, xfA->p.x + (double)rA.x, xfA->p.y + (double)rA.y,
                                xfA->p.z + (double)rA.z);
            fresh->points[k].anchorB =
                m3AnchorFromCom(world, bodyB, xfA->p.x + (double)rB.x, xfA->p.y + (double)rB.y,
                                xfA->p.z + (double)rB.z);
        }
    }
}

static void CollideHullHullPair(m3World* world, m3Manifold* fresh, int32_t shapeA, int32_t shapeB)
{
    HullHullWithin(world, fresh, shapeA, shapeB, M3_SPECULATIVE_DISTANCE);
}

static void CollidePlaneCapsulePair(m3World* world, m3Manifold* fresh, int32_t shapeA,
                                    int32_t shapeB)
{
    uint8_t typeA = world->shapes.shapeType[shapeA];
    // Plane versus capsule: the two cap centers are the only
    // candidates. Both inside the margin means the capsule
    // lies flat and gets the two-point manifold that keeps it
    // from rocking. Feature id = cap index (0 or 1), emitted
    // in cap order (canonical).
    memset(fresh, 0, sizeof(*fresh));
    int32_t planeShape = typeA == (uint8_t)m3_planeShape ? shapeA : shapeB;
    int32_t capShape = planeShape == shapeA ? shapeB : shapeA;
    int32_t planeBody = world->shapes.shapeBody[planeShape];
    int32_t capBody = world->shapes.shapeBody[capShape];
    m3Transform xfS = m3ShapeWorldTransform(world, capShape);
    const m3Transform* xf = &xfS;
    double offset;
    m3Vec3 n = m3PlaneWorld(world, planeShape, &offset);
    float radius = world->shapes.shapeGeom[capShape].s;
    m3Vec3 caps[2] = {world->shapes.shapeGeom[capShape].v, world->shapes.shapeGeom[capShape].v2};
    int32_t count = 0;
    for (int32_t k = 0; k < 2; ++k)
    {
        m3Vec3 r = m3RotateVec3(xf->q, caps[k]);
        double wx = xf->p.x + (double)r.x;
        double wy = xf->p.y + (double)r.y;
        double wz = xf->p.z + (double)r.z;
        double centerDist = (double)n.x * wx + (double)n.y * wy + (double)n.z * wz - offset;
        float sep = (float)centerDist - radius;
        if (sep > M3_SPECULATIVE_DISTANCE)
        {
            continue;
        }
        // anchorA: the cap center projected onto the plane.
        // anchorB: the deepest point of that cap sphere.
        double px = wx - (double)n.x * centerDist;
        double py = wy - (double)n.y * centerDist;
        double pz = wz - (double)n.z * centerDist;
        fresh->points[count].anchorA = m3AnchorFromCom(world, planeBody, px, py, pz);
        fresh->points[count].anchorB =
            m3AnchorFromCom(world, capBody, wx - (double)(n.x * radius),
                            wy - (double)(n.y * radius), wz - (double)(n.z * radius));
        fresh->points[count].separation = sep;
        fresh->points[count].id = (uint16_t)k;
        count += 1;
    }
    fresh->normal = n;
    fresh->pointCount = count;
    if (count > 0 && planeShape != shapeA)
    {
        fresh->normal = m3Neg3(fresh->normal);
        for (int32_t k = 0; k < count; ++k)
        {
            m3Vec3 tmp = fresh->points[k].anchorA;
            fresh->points[k].anchorA = fresh->points[k].anchorB;
            fresh->points[k].anchorB = tmp;
        }
    }
}

static void CollideHullCapsulePair(m3World* world, m3Manifold* fresh, int32_t shapeA,
                                   int32_t shapeB)
{
    uint8_t typeA = world->shapes.shapeType[shapeA];
    // Capsule versus hull: the segment SAT at every depth,
    // never GJK. GJK's one witness cannot hold a lying
    // capsule (it wobbles off the single point), and a deep
    // skewer needs the same SAT axes anyway. Doubles localize
    // into the hull frame, the kernel answers there, and the
    // manifold lifts out with COM anchors like every other
    // pair.
    memset(fresh, 0, sizeof(*fresh));
    int32_t hullShape = typeA == (uint8_t)m3_hullShape ? shapeA : shapeB;
    int32_t capShape = hullShape == shapeA ? shapeB : shapeA;
    int32_t hullBody = world->shapes.shapeBody[hullShape];
    int32_t capBody = world->shapes.shapeBody[capShape];
    m3Transform xfHv = m3ShapeWorldTransform(world, hullShape);
    m3Transform xfCv = m3ShapeWorldTransform(world, capShape);
    const m3Transform* xfH = &xfHv;
    const m3Transform* xfC = &xfCv;
    m3Quat conjH = {-xfH->q.x, -xfH->q.y, -xfH->q.z, xfH->q.w};
    m3Quat qRel = m3MulQuat(conjH, xfC->q);
    m3Vec3 dp = {(float)(xfC->p.x - xfH->p.x), (float)(xfC->p.y - xfH->p.y),
                 (float)(xfC->p.z - xfH->p.z)};
    m3Vec3 pRel = m3InvRotateVec3(xfH->q, dp);
    m3Vec3 s1 = m3Add3(m3RotateVec3(qRel, world->shapes.shapeGeom[capShape].v), pRel);
    m3Vec3 s2 = m3Add3(m3RotateVec3(qRel, world->shapes.shapeGeom[capShape].v2), pRel);
    const m3HullData* hull = m3ShapeHull(world, hullShape);
    m3Manifold local = m3CollideSegmentHull(hull, s1, s2, world->shapes.shapeGeom[capShape].s);
    if (local.pointCount > 0)
    {
        m3Vec3 nWorld = m3RotateVec3(xfH->q, local.normal); // hull toward capsule
        fresh->normal = hullShape == shapeA ? nWorld : m3Neg3(nWorld);
        fresh->pointCount = local.pointCount;
        for (int32_t k = 0; k < local.pointCount; ++k)
        {
            m3Vec3 rH = m3RotateVec3(xfH->q, local.points[k].anchorA);
            m3Vec3 rC = m3RotateVec3(xfH->q, local.points[k].anchorB);
            m3Vec3 aHull = m3AnchorFromCom(world, hullBody, xfH->p.x + (double)rH.x,
                                           xfH->p.y + (double)rH.y, xfH->p.z + (double)rH.z);
            m3Vec3 aCap = m3AnchorFromCom(world, capBody, xfH->p.x + (double)rC.x,
                                          xfH->p.y + (double)rC.y, xfH->p.z + (double)rC.z);
            fresh->points[k].anchorA = hullShape == shapeA ? aHull : aCap;
            fresh->points[k].anchorB = hullShape == shapeA ? aCap : aHull;
            fresh->points[k].separation = local.points[k].separation;
            fresh->points[k].id = local.points[k].id;
        }
    }
}

static void CollideConvexGjkPair(m3World* world, m3Manifold* fresh, int32_t shapeA, int32_t shapeB)
{
    uint8_t typeA = world->shapes.shapeType[shapeA];
    uint8_t typeB = world->shapes.shapeType[shapeB];
    int hullPair = typeA == (uint8_t)m3_hullShape || typeB == (uint8_t)m3_hullShape;
    // The remaining convex pairs (hull-sphere, capsule-sphere,
    // capsule-capsule): GJK on the cores in A's frame, radii
    // applied analytically, one contact point, feature id 0.
    // Deep core overlap has an exact answer for each family;
    // EPA never became necessary (hull-hull and capsule-hull
    // deep pairs go through their SATs).
    memset(fresh, 0, sizeof(*fresh));
    int32_t bodyA = world->shapes.shapeBody[shapeA];
    int32_t bodyB = world->shapes.shapeBody[shapeB];
    m3Transform xfAv = m3ShapeWorldTransform(world, shapeA);
    m3Transform xfBv = m3ShapeWorldTransform(world, shapeB);
    const m3Transform* xfA = &xfAv;
    const m3Transform* xfB = &xfBv;
    m3Quat conjA = {-xfA->q.x, -xfA->q.y, -xfA->q.z, xfA->q.w};
    m3DistanceInput input;
    memset(&input, 0, sizeof(input));
    input.q = m3MulQuat(conjA, xfB->q);
    m3Vec3 dp = {(float)(xfB->p.x - xfA->p.x), (float)(xfB->p.y - xfA->p.y),
                 (float)(xfB->p.z - xfA->p.z)};
    input.p = m3InvRotateVec3(xfA->q, dp);
    m3Vec3 pointsA[2];
    m3Vec3 pointsB[2];
    input.proxyA = m3MakeShapeProxy(world, shapeA, pointsA);
    input.proxyB = m3MakeShapeProxy(world, shapeB, pointsB);
    input.useRadii = false;
    m3DistanceOutput out = m3ShapeDistance(&input);
    float rA = input.proxyA.radius;
    float rB = input.proxyB.radius;
    float sep = out.distance - rA - rB;
    if (sep <= M3_SPECULATIVE_DISTANCE)
    {
        m3Vec3 nLocal;
        m3Vec3 pALocal;
        m3Vec3 pBLocal;
        if (out.distance > 0.0f)
        {
            nLocal = out.normal;
            pALocal = m3Add3(out.pointA, m3MulSV3(rA, nLocal));
            pBLocal = m3Sub3(out.pointB, m3MulSV3(rB, nLocal));
        }
        else if (hullPair)
        {
            // A sphere center inside a hull: the least-deep
            // face is the exact minimum translation.
            int hullIsA = typeA == (uint8_t)m3_hullShape;
            const m3HullData* hull = m3ShapeHull(world, hullIsA ? shapeA : shapeB);
            const m3DistanceProxy* round = hullIsA ? &input.proxyB : &input.proxyA;
            m3Vec3 core = hullIsA ? m3Add3(m3RotateVec3(input.q, round->points[0]), input.p)
                                  : m3InvRotateVec3(input.q, m3Sub3(round->points[0], input.p));
            m3Vec3 nHull; // hull toward sphere, hull frame
            float coreSep;
            m3Vec3 onHull;
            m3DeepPointInHull(hull, core, &nHull, &coreSep, &onHull);
            float rRound = round->radius;
            sep = coreSep - rRound;
            if (hullIsA)
            {
                nLocal = nHull;
                pALocal = onHull;
                pBLocal = m3Sub3(core, m3MulSV3(rRound, nHull));
            }
            else
            {
                m3Vec3 nA = m3RotateVec3(input.q, nHull);
                nLocal = m3Neg3(nA);
                pALocal =
                    m3Sub3(m3Add3(m3RotateVec3(input.q, core), input.p), m3MulSV3(rRound, nA));
                pBLocal = m3Add3(m3RotateVec3(input.q, onHull), input.p);
            }
        }
        else
        {
            // Sphere and capsule cores meeting exactly (a
            // center on a segment, two segments crossing):
            // measure-zero poses. The mutual perpendicular is
            // the exact axis and the skins overlap by exactly
            // rA + rB along it.
            m3Vec3 axis;
            m3Vec3 cA;
            m3Vec3 cB;
            if (input.proxyA.count == 2 && input.proxyB.count == 2)
            {
                m3Vec3 dirA = m3Sub3(pointsA[1], pointsA[0]);
                m3Vec3 dirB = m3RotateVec3(input.q, m3Sub3(pointsB[1], pointsB[0]));
                axis = m3Cross3(dirA, dirB);
                cA = m3MulSV3(0.5f, m3Add3(pointsA[0], pointsA[1]));
                cB = m3Add3(m3RotateVec3(input.q, m3MulSV3(0.5f, m3Add3(pointsB[0], pointsB[1]))),
                            input.p);
                if (m3Dot3(axis, axis) < 1.0e-10f)
                {
                    axis = m3Sub3(cB, cA); // parallel: center delta
                }
            }
            else
            {
                // Capsule versus sphere: any segment
                // perpendicular works; the tangent basis rule
                // makes the pick bit-stable.
                m3Vec3 dir = input.proxyA.count == 2
                                 ? m3Sub3(pointsA[1], pointsA[0])
                                 : m3RotateVec3(input.q, m3Sub3(pointsB[1], pointsB[0]));
                m3Vec3 t1;
                m3Vec3 t2;
                m3MakeTangentBasis(m3Normalize3(dir), &t1, &t2);
                axis = t1;
                cA = input.proxyA.count == 1 ? pointsA[0]
                                             : m3MulSV3(0.5f, m3Add3(pointsA[0], pointsA[1]));
                cB = input.proxyB.count == 1
                         ? m3Add3(m3RotateVec3(input.q, pointsB[0]), input.p)
                         : m3Add3(m3RotateVec3(input.q,
                                               m3MulSV3(0.5f, m3Add3(pointsB[0], pointsB[1]))),
                                  input.p);
            }
            nLocal = m3Normalize3(axis); // zero falls back to +y
            if (m3Dot3(nLocal, m3Sub3(cB, cA)) < 0.0f)
            {
                nLocal = m3Neg3(nLocal);
            }
            m3Vec3 mid = m3MulSV3(0.5f, m3Add3(cA, cB));
            pALocal = mid;
            pBLocal = mid;
            sep = -(rA + rB);
        }
        fresh->normal = m3RotateVec3(xfA->q, nLocal);
        m3Vec3 wA = m3RotateVec3(xfA->q, pALocal);
        m3Vec3 wB = m3RotateVec3(xfA->q, pBLocal);
        fresh->points[0].anchorA =
            m3AnchorFromCom(world, bodyA, xfA->p.x + (double)wA.x, xfA->p.y + (double)wA.y,
                            xfA->p.z + (double)wA.z);
        fresh->points[0].anchorB =
            m3AnchorFromCom(world, bodyB, xfA->p.x + (double)wB.x, xfA->p.y + (double)wB.y,
                            xfA->p.z + (double)wB.z);
        fresh->points[0].separation = sep;
        fresh->points[0].id = 0;
        fresh->pointCount = 1;
    }
}

static void CollidePlaneSpherePair(m3World* world, m3Manifold* fresh, int32_t shapeA,
                                   int32_t shapeB)
{
    uint8_t typeA = world->shapes.shapeType[shapeA];
    // Canonical orientation: the plane plays A. If the sphere
    // has the lower index the manifold flips on the way out.
    int32_t planeShape = typeA == (uint8_t)m3_planeShape ? shapeA : shapeB;
    int32_t sphereShape = planeShape == shapeA ? shapeB : shapeA;
    double offset;
    m3Vec3 n = m3PlaneWorld(world, planeShape, &offset);
    double cx;
    double cy;
    double cz;
    m3SphereWorldCenter(world, sphereShape, &cx, &cy, &cz);
    double distD = (double)n.x * cx + (double)n.y * cy + (double)n.z * cz - offset;
    *fresh = m3CollidePlaneSphere(n, (float)distD, world->shapes.shapeGeom[sphereShape].s);
    if (fresh->pointCount > 0)
    {
        // anchorA: from the plane BODY's origin to the contact
        // point (the sphere's deepest point projected).
        int32_t planeBody = world->shapes.shapeBody[planeShape];
        int32_t ballBody = world->shapes.shapeBody[sphereShape];
        double px = cx - (double)(fresh->normal.x * (float)distD);
        double py = cy - (double)(fresh->normal.y * (float)distD);
        double pz = cz - (double)(fresh->normal.z * (float)distD);
        fresh->points[0].anchorA = m3AnchorFromCom(world, planeBody, px, py, pz);
        fresh->points[0].anchorB =
            m3Add3(m3AnchorFromCom(world, ballBody, cx, cy, cz), fresh->points[0].anchorB);
        if (planeShape != shapeA)
        {
            // Flip to keep the manifold in key order (A = the
            // lower shape index, always).
            m3Vec3 tmp = fresh->points[0].anchorA;
            fresh->points[0].anchorA = fresh->points[0].anchorB;
            fresh->points[0].anchorB = tmp;
            fresh->normal = m3Neg3(fresh->normal);
        }
    }
}

static void CollideSphereSpherePair(m3World* world, m3Manifold* fresh, int32_t shapeA,
                                    int32_t shapeB)
{
    double ax;
    double ay;
    double az;
    double bx;
    double by;
    double bz;
    m3SphereWorldCenter(world, shapeA, &ax, &ay, &az);
    m3SphereWorldCenter(world, shapeB, &bx, &by, &bz);
    m3Vec3 d = {(float)(bx - ax), (float)(by - ay), (float)(bz - az)};
    *fresh =
        m3CollideSpheres(d, world->shapes.shapeGeom[shapeA].s, world->shapes.shapeGeom[shapeB].s);
    if (fresh->pointCount > 0)
    {
        // Kernel anchors are from the sphere CENTERS; re-base
        // them to each body's COM.
        fresh->points[0].anchorA =
            m3Add3(m3AnchorFromCom(world, world->shapes.shapeBody[shapeA], ax, ay, az),
                   fresh->points[0].anchorA);
        fresh->points[0].anchorB =
            m3Add3(m3AnchorFromCom(world, world->shapes.shapeBody[shapeB], bx, by, bz),
                   fresh->points[0].anchorB);
    }
}

// The function pointer rides in a struct so the table is plain const data.
typedef struct PairCollider
{
    m3CollidePairFunction* collide;
} PairCollider;

// Which collider handles a pair, by the two shape types. The order of
// precedence: voxel, heightfield and mesh pairs route to their own
// pipelines; then plane-hull, hull-hull, plane-capsule and hull-capsule
// have dedicated kernels; any other pair with a hull or a capsule goes
// through GJK on the cores; the rest are plane-sphere and sphere-sphere.
static const PairCollider s_colliders[M3_SHAPE_TYPE_COUNT][M3_SHAPE_TYPE_COUNT] = {
    [m3_sphereShape] = {{CollideSphereSpherePair},
                        {CollidePlaneSpherePair},
                        {CollideConvexGjkPair},
                        {CollideConvexGjkPair},
                        {CollideMeshPair},
                        {CollideVoxelPair},
                        {CollideHeightFieldPair}},
    [m3_planeShape] = {{CollidePlaneSpherePair},
                       {CollidePlaneSpherePair},
                       {CollidePlaneHullPair},
                       {CollidePlaneCapsulePair},
                       {CollideMeshPair},
                       {CollideVoxelPair},
                       {CollideHeightFieldPair}},
    [m3_hullShape] = {{CollideConvexGjkPair},
                      {CollidePlaneHullPair},
                      {CollideHullHullPair},
                      {CollideHullCapsulePair},
                      {CollideMeshPair},
                      {CollideVoxelPair},
                      {CollideHeightFieldPair}},
    [m3_capsuleShape] = {{CollideConvexGjkPair},
                         {CollidePlaneCapsulePair},
                         {CollideHullCapsulePair},
                         {CollideConvexGjkPair},
                         {CollideMeshPair},
                         {CollideVoxelPair},
                         {CollideHeightFieldPair}},
    [m3_meshShape] = {{CollideMeshPair},
                      {CollideMeshPair},
                      {CollideMeshPair},
                      {CollideMeshPair},
                      {CollideMeshPair},
                      {CollideVoxelPair},
                      {CollideHeightFieldPair}},
    [m3_voxelChunkShape] = {{CollideVoxelPair},
                            {CollideVoxelPair},
                            {CollideVoxelPair},
                            {CollideVoxelPair},
                            {CollideVoxelPair},
                            {CollideVoxelPair},
                            {CollideVoxelPair}},
    [m3_heightFieldShape] = {{CollideHeightFieldPair},
                             {CollideHeightFieldPair},
                             {CollideHeightFieldPair},
                             {CollideHeightFieldPair},
                             {CollideHeightFieldPair},
                             {CollideVoxelPair},
                             {CollideHeightFieldPair}},
};

bool m3CollideWithin(const m3World* world, int32_t shapeA, int32_t shapeB, float reach,
                     m3Manifold* found)
{
    uint8_t typeA = world->shapes.shapeType[shapeA];
    uint8_t typeB = world->shapes.shapeType[shapeB];
    bool hullA = typeA == (uint8_t)m3_hullShape;
    bool hullB = typeB == (uint8_t)m3_hullShape;
    if (hullA && hullB)
    {
        HullHullWithin(world, found, shapeA, shapeB, reach);
        return true;
    }
    if ((hullA && typeB == (uint8_t)m3_planeShape) || (typeA == (uint8_t)m3_planeShape && hullB))
    {
        PlaneHullWithin(world, found, shapeA, shapeB, reach);
        return true;
    }
    return false;
}

m3Manifold m3CollidePair(m3World* world, int32_t shapeA, int32_t shapeB, m3FurtherList* further)
{
    m3Manifold fresh;
    uint8_t typeA = world->shapes.shapeType[shapeA];
    uint8_t typeB = world->shapes.shapeType[shapeB];
    m3CollidePairFunction* collide = s_colliders[typeA][typeB].collide;
    if (further != NULL)
    {
        further->count = 0;
    }
    if (further == NULL || !(m3ManyPieces(typeA) || m3ManyPieces(typeB)))
    {
        collide(world, &fresh, shapeA, shapeB);
    }
    else if (collide == CollideVoxelPair)
    {
        CollideVoxel(world, &fresh, shapeA, shapeB, further);
    }
    else if (collide == CollideHeightFieldPair)
    {
        CollideHeightField(world, &fresh, shapeA, shapeB, further);
    }
    else
    {
        CollideMesh(world, &fresh, shapeA, shapeB, further);
    }
    return fresh;
}
