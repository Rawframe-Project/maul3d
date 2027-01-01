// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
// Copyright (c) 2025 Erin Catto (Box3D)
//
// Contact kernels for the convex shapes: sphere-sphere, plane-sphere,
// capsule segment versus hull (two hulls: hull_sat.c), and the shape
// proxies and anchor helpers the narrow phase shares (narrowphase.c).
// Every kernel is a pure function of its inputs.
//
// Altered from Box3D's convex_manifold.c.
// Theirs: two balls, and how a contact is cut down to four points.
// Ours: which point comes first, a capsule beside a hull and the helpers.
// Their license is in LICENSES/MIT-box3d.txt.

#include "manifold.h"

#include "distance.h"
#include "shape_state.h"
#include "world_internal.h"

#include <float.h>
#include <string.h>

void m3MakeTangentBasis(m3Vec3 normal, m3Vec3* t1, m3Vec3* t2)
{
    float ax = m3AbsF(normal.x);
    float ay = m3AbsF(normal.y);
    float az = m3AbsF(normal.z);
    m3Vec3 axis;
    if (ax <= ay && ax <= az)
    {
        axis = (m3Vec3){1.0f, 0.0f, 0.0f};
    }
    else if (ay <= az)
    {
        axis = (m3Vec3){0.0f, 1.0f, 0.0f};
    }
    else
    {
        axis = (m3Vec3){0.0f, 0.0f, 1.0f};
    }
    *t1 = m3Normalize3(m3Cross3(normal, axis));
    *t2 = m3Cross3(normal, *t1);
}

// Twice the signed area of the triangle a, b, c seen along n.
static float TurnAlong(m3Vec3 a, m3Vec3 b, m3Vec3 c, m3Vec3 n)
{
    return m3Dot3(m3Cross3(m3Sub3(b, a), m3Sub3(c, a)), n);
}

// Keeping the deepest four points of a large contact patch can leave
// them all on one side, a support too narrow to rest on; spreading the
// four out keeps the widest patch the points can span. But a point that
// does not touch carries nothing, and one picked before one that does
// takes a leg from under a body at rest: as long as one that touches is
// left, only those are asked.
static float DepthFor(int32_t pick, int32_t touching)
{
    return touching > pick ? 0.0f : FLT_MAX;
}

// The picks in ascending order, each once.
static int32_t KeepInOrder(const int32_t picks[4], int32_t count, int32_t* out)
{
    int32_t n = 0;
    for (int32_t i = 0; i < count; ++i)
    {
        if (picks[0] == i || picks[1] == i || picks[2] == i || picks[3] == i)
        {
            out[n++] = i;
        }
    }
    return n;
}

int32_t m3ReduceContactPoints(const m3Vec3* points, const float* separations, int32_t count,
                              m3Vec3 normal, int32_t out[M3_MANIFOLD_MAX_POINTS])
{
    if (count <= M3_MANIFOLD_MAX_POINTS)
    {
        for (int32_t i = 0; i < count; ++i)
        {
            out[i] = i;
        }
        return count;
    }
    int32_t a = 0;
    int32_t touching = 0;
    for (int32_t i = 0; i < count; ++i)
    {
        a = separations[i] < separations[a] ? i : a;
        touching += separations[i] <= 0.0f ? 1 : 0;
    }
    // Every pick starts at the deepest point, so each names a point of
    // the patch even when no comparison below picks another; the picks
    // index points, so one outside [0, count) would read past the array.
    int32_t b = a;
    float far = -1.0f;
    for (int32_t i = 0; i < count; ++i)
    {
        m3Vec3 d = m3Sub3(points[i], points[a]);
        float along = m3Dot3(d, normal);
        float flat = m3Dot3(d, d) - along * along;
        if (flat > far && separations[i] <= DepthFor(1, touching))
        {
            far = flat;
            b = i;
        }
    }
    int32_t c = a;
    float area = -1.0f;
    for (int32_t i = 0; i < count; ++i)
    {
        float turn = TurnAlong(points[a], points[b], points[i], normal);
        turn = turn < 0.0f ? -turn : turn;
        if (turn > area && separations[i] <= DepthFor(2, touching))
        {
            area = turn;
            c = i;
        }
    }
    // Wind the triangle counterclockwise along the normal; the fourth
    // point lies farthest outside one of its edges.
    if (TurnAlong(points[a], points[b], points[c], normal) < 0.0f)
    {
        int32_t t = b;
        b = c;
        c = t;
    }
    int32_t d = a;
    float outside = 0.0f;
    for (int32_t i = 0; i < count; ++i)
    {
        float reach = TurnAlong(points[a], points[b], points[i], normal);
        reach = m3MinF(reach, TurnAlong(points[b], points[c], points[i], normal));
        reach = m3MinF(reach, TurnAlong(points[c], points[a], points[i], normal));
        if (reach < outside && separations[i] <= DepthFor(3, touching))
        {
            outside = reach;
            d = i;
        }
    }
    return KeepInOrder((const int32_t[4]){a, b, c, d}, count, out);
}

m3Manifold m3CollideSpheres(m3Vec3 d, float radiusA, float radiusB)
{
    m3Manifold manifold;
    memset(&manifold, 0, sizeof(manifold));

    float distance = m3Length3(d);
    float separation = distance - radiusA - radiusB;
    if (separation > M3_SPECULATIVE_DISTANCE)
    {
        return manifold;
    }
    // Concentric centers take the fixed +y fallback (one rule, never
    // NaN, never caller-dependent).
    m3Vec3 normal = m3Normalize3(d);
    manifold.normal = normal;
    manifold.pointCount = 1;
    manifold.points[0].anchorA = m3MulSV3(radiusA, normal);
    manifold.points[0].anchorB = m3MulSV3(-radiusB, normal);
    manifold.points[0].separation = separation;
    manifold.points[0].id = 0;
    return manifold;
}

m3Manifold m3CollidePlaneSphere(m3Vec3 planeNormal, float dist, float radius)
{
    m3Manifold manifold;
    memset(&manifold, 0, sizeof(manifold));

    float separation = dist - radius;
    if (separation > M3_SPECULATIVE_DISTANCE)
    {
        return manifold;
    }
    manifold.normal = planeNormal; // A (plane) to B (sphere)
    manifold.pointCount = 1;
    // The sphere's deepest point toward the plane; anchorA is filled
    // by the contact update, which knows body A's center.
    manifold.points[0].anchorB = m3MulSV3(-radius, planeNormal);
    manifold.points[0].separation = separation;
    manifold.points[0].id = 0;
    return manifold;
}

void m3ClosestOnSegments(m3Vec3 p, m3Vec3 d, m3Vec3 q, m3Vec3 e, m3Vec3* onP, m3Vec3* onQ)
{
    m3Vec3 r = m3Sub3(p, q);
    float dd = m3Dot3(d, d);
    float ee = m3Dot3(e, e);
    float de = m3Dot3(d, e);
    float dr = m3Dot3(d, r);
    float er = m3Dot3(e, r);
    float denom = dd * ee - de * de;
    float s = denom > 1.0e-9f ? m3ClampF((de * er - dr * ee) / denom, 0.0f, 1.0f) : 0.0f;
    float t = ee > 1.0e-9f ? m3ClampF((de * s + er) / ee, 0.0f, 1.0f) : 0.0f;
    s = dd > 1.0e-9f ? m3ClampF((de * t - dr) / dd, 0.0f, 1.0f) : 0.0f;
    *onP = m3Add3(p, m3MulSV3(s, d));
    *onQ = m3Add3(q, m3MulSV3(t, e));
}

// World center of a shape's sphere (double positions, float offsets).
void m3SphereWorldCenter(const m3World* world, int32_t shape, double* cx, double* cy, double* cz)
{
    m3Transform xf = m3ShapeWorldTransform(world, shape);
    m3Vec3 r = m3RotateVec3(xf.q, world->shapes.shapeGeom[shape].v);
    *cx = xf.p.x + (double)r.x;
    *cy = xf.p.y + (double)r.y;
    *cz = xf.p.z + (double)r.z;
}

// Offset from a body's world center of mass to a world point (float
// is exact enough near contact). Anchors are COM-relative because
// impulses and rotation act about the COM.
m3Vec3 m3AnchorFromCom(const m3World* world, int32_t body, double px, double py, double pz)
{
    const m3Transform* xf = &world->bodies.transforms[body];
    m3Vec3 rlc = m3RotateVec3(xf->q, world->bodies.localCenters[body]);
    return (m3Vec3){(float)(px - xf->p.x - (double)rlc.x), (float)(py - xf->p.y - (double)rlc.y),
                    (float)(pz - xf->p.z - (double)rlc.z)};
}

// Build the GJK proxy for one shape in its own local frame. Spheres
// and capsules park their point(s) in the caller's scratch (the proxy
// only borrows the pointer); hulls point straight at the interned
// vertex array.
m3DistanceProxy m3MakeShapeProxy(const m3World* world, int32_t shape, m3Vec3 scratch[2])
{
    m3DistanceProxy proxy;
    uint8_t type = world->shapes.shapeType[shape];
    if (type == (uint8_t)m3_hullShape)
    {
        const m3HullData* hull = m3ShapeHull(world, shape);
        proxy.points = hull->vertices;
        proxy.count = hull->vertexCount;
        proxy.radius = 0.0f;
        return proxy;
    }
    if (type == (uint8_t)m3_capsuleShape)
    {
        scratch[0] = world->shapes.shapeGeom[shape].v;
        scratch[1] = world->shapes.shapeGeom[shape].v2;
        proxy.points = scratch;
        proxy.count = 2;
        proxy.radius = world->shapes.shapeGeom[shape].s;
        return proxy;
    }
    // Sphere. Planes never reach the GJK path, and meshes, height fields
    // and voxel chunks take their own per-piece paths: a proxy of one of
    // those would be a point at its body's origin.
    M3_ASSERT(type == (uint8_t)m3_sphereShape);
    scratch[0] = world->shapes.shapeGeom[shape].v;
    proxy.points = scratch;
    proxy.count = 1;
    proxy.radius = world->shapes.shapeGeom[shape].s;
    return proxy;
}

// Exact deep recovery, part one: a point core strictly inside a hull.
// The least-deep face (max signed distance, ties to the lower face
// index) IS the minimum translation: moving by -d along its normal
// reaches the supporting plane, so the point leaves the hull, and any
// smaller move keeps every face constraint strictly negative. No
// iteration, no polytope, nothing to make deterministic after the
// fact. The projected witness can land off the face polygon in
// obtuse corners; the normal and depth stay exact and the anchor
// error is bounded by one face span.
void m3DeepPointInHull(const m3HullData* hull, m3Vec3 q, m3Vec3* normalOut, float* coreSepOut,
                       m3Vec3* onHullOut)
{
    int32_t best = 0;
    float bestD = -3.4e38f;
    for (int32_t f = 0; f < hull->faceCount; ++f)
    {
        float d = m3Dot3(hull->faceNormals[f], q) - hull->faceOffsets[f];
        if (d > bestD)
        {
            bestD = d;
            best = f;
        }
    }
    *normalOut = hull->faceNormals[best];
    *coreSepOut = bestD;
    *onHullOut = m3Sub3(q, m3MulSV3(bestD, hull->faceNormals[best]));
}

// The contact of a segment clear of the hull along the line between the two
// nearest points, for one that is nearest to an edge or a corner. A segment
// that lies along an edge touches it at both ends of their overlap.
static m3Manifold SegmentBesideHull(const m3HullData* hull, m3Vec3 p1, m3Vec3 p2, float radius,
                                    const m3DistanceOutput* nearest)
{
    const float linearSlop = 0.005f;
    m3Manifold manifold;
    memset(&manifold, 0, sizeof(manifold));
    if (nearest->distance - radius > M3_SPECULATIVE_DISTANCE)
    {
        return manifold;
    }
    m3Vec3 n = nearest->normal;
    m3Vec3 d = m3Sub3(p2, p1);
    float top = m3Dot3(n, nearest->pointA) - 0.1f * linearSlop;
    manifold.normal = n;
    for (int32_t e = 0; e < hull->edgeCount && manifold.pointCount < 2; e += 2)
    {
        m3Vec3 a = hull->vertices[hull->edges[e].origin];
        m3Vec3 b = hull->vertices[hull->edges[e + 1].origin];
        m3Vec3 along = m3Sub3(b, a);
        float slope = m3Dot3(d, along);
        if (m3Dot3(n, a) < top || m3Dot3(n, b) < top || slope == 0.0f)
        {
            continue;
        }
        // Where the segment passes the edge's two ends.
        float atA = m3Dot3(m3Sub3(a, p1), along) / slope;
        float atB = m3Dot3(m3Sub3(b, p1), along) / slope;
        float ends[2] = {m3MaxF(m3MinF(atA, atB), 0.0f), m3MinF(m3MaxF(atA, atB), 1.0f)};
        manifold.pointCount = 0;
        for (int32_t k = 0; k < 2 && ends[0] < ends[1]; ++k)
        {
            m3Vec3 on = m3Add3(p1, m3MulSV3(ends[k], d));
            float t = m3Dot3(m3Sub3(on, a), along) / m3Dot3(along, along);
            m3Vec3 edge = m3Add3(a, m3MulSV3(t, along));
            m3Vec3 gap = m3Sub3(on, edge);
            float separation = m3Dot3(gap, n);
            m3Vec3 off = m3Sub3(gap, m3MulSV3(separation, n));
            if (separation - radius > M3_SPECULATIVE_DISTANCE ||
                m3Dot3(off, off) > linearSlop * linearSlop)
            {
                continue;
            }
            m3ManifoldPoint* point = &manifold.points[manifold.pointCount];
            point->anchorA = edge;
            point->anchorB = m3Sub3(on, m3MulSV3(radius, n));
            point->separation = separation - radius;
            point->id = (uint16_t)(0x4000u | ((uint32_t)e << 1) | (uint32_t)k);
            manifold.pointCount += 1;
        }
    }
    if (manifold.pointCount < 2)
    {
        manifold.pointCount = 1;
        manifold.points[0].anchorA = nearest->pointA;
        manifold.points[0].anchorB = m3Sub3(nearest->pointB, m3MulSV3(radius, n));
        manifold.points[0].separation = nearest->distance - radius;
        manifold.points[0].id = 0x2000u;
    }
    return manifold;
}

// Whether a direction is within about a degree of an edge's.
M3_NODISCARD static bool RunsAlong(const m3HullData* hull, int32_t edge, m3Vec3 d)
{
    m3Vec3 e = m3Sub3(hull->vertices[hull->edges[edge + 1].origin],
                      hull->vertices[hull->edges[edge].origin]);
    m3Vec3 across = m3Cross3(e, d);
    return m3Dot3(across, across) < 4.0e-4f * m3Dot3(e, e) * m3Dot3(d, d);
}

// Checks the contact an axis gave a segment. The axes speak for the faces and
// for edges the segment crosses. One clear of the hull can also be nearest
// to an edge or a corner with an end, or reach past a face with the end that
// touches: then no point of the contact lies where they touch, and the
// nearest points give it. separation is that of the segment on the axis;
// past says that the contact is one point that can lie off the place: past
// a face's sides, or anywhere along an edge the segment runs along.
static m3Manifold NearestOf(const m3HullData* hull, m3Vec3 p1, m3Vec3 p2, float radius,
                            float separation, bool past, const m3Manifold* found)
{
    const float linearSlop = 0.005f;
    float deepest = FLT_MAX;
    for (int32_t k = 0; k < found->pointCount; ++k)
    {
        deepest = m3MinF(deepest, found->points[k].separation);
    }
    // At the axis' own separation the point is exact, and a segment in the
    // hull has the axis for its way out.
    bool exact = !past && deepest <= separation - radius + 0.1f * linearSlop;
    if (exact || separation < 0.1f * linearSlop)
    {
        return *found;
    }
    m3Vec3 segment[2] = {p1, p2};
    m3DistanceInput input;
    input.proxyA = (m3DistanceProxy){hull->vertices, hull->vertexCount, 0.0f};
    input.proxyB = (m3DistanceProxy){segment, 2, 0.0f};
    input.q = (m3Quat){0.0f, 0.0f, 0.0f, 1.0f};
    input.p = (m3Vec3){0.0f, 0.0f, 0.0f};
    input.useRadii = false;
    m3DistanceOutput nearest = m3ShapeDistance(&input);
    // Up to 11 degrees off a face keeps its points, which hold a capsule that
    // lies on it and hangs over its edge.
    bool holds = !past && m3AbsF(deepest - (nearest.distance - radius)) <= 0.2f * linearSlop &&
                 m3Dot3(nearest.normal, found->normal) >= 0.98f;
    if (holds || !(nearest.distance > 0.0f))
    {
        return *found;
    }
    return SegmentBesideHull(hull, p1, p2, radius, &nearest);
}

// The contact of a segment from p1 along d that crosses an edge of the hull,
// on the axis square to both. separation is the segment's on that axis.
static m3Manifold SegmentAcrossEdge(const m3HullData* hull, m3Vec3 p1, m3Vec3 d, float radius,
                                    int32_t edge, m3Vec3 axis, float separation)
{
    m3Vec3 a = hull->vertices[hull->edges[edge].origin];
    m3Vec3 b = hull->vertices[hull->edges[edge + 1].origin];
    m3Vec3 onSegment;
    m3Vec3 onEdge;
    m3ClosestOnSegments(p1, d, a, m3Sub3(b, a), &onSegment, &onEdge);
    float apart = separation > 0.0f ? m3Length3(m3Sub3(onSegment, onEdge)) : separation;
    m3Manifold manifold;
    memset(&manifold, 0, sizeof(manifold));
    manifold.normal = axis;
    manifold.pointCount = 1;
    manifold.points[0].anchorA = onEdge;
    manifold.points[0].anchorB = m3Sub3(onSegment, m3MulSV3(radius, axis));
    manifold.points[0].separation = apart - radius;
    manifold.points[0].id = (uint16_t)(0x8000u | (uint32_t)edge);
    return manifold;
}

// Capsule versus hull, one path for every depth: the segment SAT.
// Axes are the hull faces plus every hull edge crossed with the
// segment direction (the complete set for a convex a segment is in).
// A winning face clips the segment's parameter interval
// against the face side planes and contacts BOTH clipped ends, which
// is what lets a lying capsule rest instead of wobbling on GJK's one
// witness; a winning edge takes the closest-point contact. A segment
// clear of the hull can be nearest to an edge or a corner that neither
// speaks for, and then takes the contact between the nearest points.
// Results in the hull frame: anchorA on the hull, anchorB on the
// capsule skin, normal hull toward capsule.
m3Manifold m3CollideSegmentHull(const m3HullData* hull, m3Vec3 p1, m3Vec3 p2, float radius)
{
    const float linearSlop = 0.005f;
    m3Manifold manifold;
    memset(&manifold, 0, sizeof(manifold));

    int32_t bestFace = 0;
    float bestFaceSep = -3.4e38f;
    for (int32_t f = 0; f < hull->faceCount; ++f)
    {
        float d1 = m3Dot3(hull->faceNormals[f], p1) - hull->faceOffsets[f];
        float d2 = m3Dot3(hull->faceNormals[f], p2) - hull->faceOffsets[f];
        float sep = m3MinF(d1, d2);
        if (sep > bestFaceSep)
        {
            bestFaceSep = sep;
            bestFace = f;
        }
    }

    m3Vec3 segDir = m3Sub3(p2, p1);
    m3Vec3 bestEdgeAxis = {0.0f, 1.0f, 0.0f};
    float bestEdgeSep = -3.4e38f;
    int32_t bestEdge = -1;
    for (int32_t e = 0; e < hull->edgeCount; e += 2)
    {
        m3Vec3 a = hull->vertices[hull->edges[e].origin];
        m3Vec3 b = hull->vertices[hull->edges[e + 1].origin];
        m3Vec3 axis = m3Cross3(m3Sub3(b, a), segDir);
        float len2 = m3Dot3(axis, axis);
        if (len2 < 1.0e-10f)
        {
            continue; // parallel: a face axis covers this direction
        }
        axis = m3MulSV3(1.0f / sqrtf(len2), axis);
        if (m3Dot3(axis, m3Sub3(a, hull->center)) < 0.0f)
        {
            axis = m3Neg3(axis); // outward from the hull
        }
        float hullMax = -3.4e38f;
        for (int32_t v = 0; v < hull->vertexCount; ++v)
        {
            float proj = m3Dot3(axis, hull->vertices[v]);
            if (proj > hullMax)
            {
                hullMax = proj;
            }
        }
        float sep = m3MinF(m3Dot3(axis, p1), m3Dot3(axis, p2)) - hullMax;
        if (sep > bestEdgeSep)
        {
            bestEdgeSep = sep;
            bestEdgeAxis = axis;
            bestEdge = e;
        }
    }

    int edgeWins = bestEdge >= 0 && bestEdgeSep > bestFaceSep + 0.1f * linearSlop;
    float coreSep = edgeWins ? bestEdgeSep : bestFaceSep;
    if (coreSep - radius > M3_SPECULATIVE_DISTANCE)
    {
        return manifold;
    }

    if (edgeWins)
    {
        manifold = SegmentAcrossEdge(hull, p1, segDir, radius, bestEdge, bestEdgeAxis, bestEdgeSep);
        return NearestOf(hull, p1, p2, radius, bestEdgeSep, RunsAlong(hull, bestEdge, segDir),
                         &manifold);
    }

    m3Vec3 n = hull->faceNormals[bestFace];
    float off = hull->faceOffsets[bestFace];
    int32_t count = hull->faceVertCounts[bestFace];
    int32_t startIdx = hull->faceVertStart[bestFace];
    m3Vec3 centroid = {0.0f, 0.0f, 0.0f};
    for (int32_t k = 0; k < count; ++k)
    {
        centroid = m3Add3(centroid, hull->vertices[hull->faceIndices[startIdx + k]]);
    }
    centroid = m3MulSV3(1.0f / (float)count, centroid);

    float t0 = 0.0f;
    float t1 = 1.0f;
    int emptySlab = 0;
    for (int32_t k = 0; k < count; ++k)
    {
        m3Vec3 a = hull->vertices[hull->faceIndices[startIdx + k]];
        m3Vec3 b = hull->vertices[hull->faceIndices[startIdx + (k + 1) % count]];
        m3Vec3 sideN = m3Cross3(m3Sub3(b, a), n);
        if (m3Dot3(sideN, m3Sub3(centroid, a)) < 0.0f)
        {
            sideN = m3Neg3(sideN); // inward: keep the face side
        }
        float c0 = m3Dot3(sideN, m3Sub3(p1, a));
        float cd = m3Dot3(sideN, segDir);
        if (cd > -1.0e-9f && cd < 1.0e-9f)
        {
            if (c0 < 0.0f)
            {
                emptySlab = 1;
                break;
            }
            continue;
        }
        float tc = -c0 / cd;
        if (cd > 0.0f)
        {
            t0 = m3MaxF(t0, tc);
        }
        else
        {
            t1 = m3MinF(t1, tc);
        }
    }
    bool past = emptySlab || t0 > t1;
    if (past)
    {
        // Grazing a corner outside the face slab: one clamped point,
        // the deterministic middle of the crossed-over interval.
        float tm = 0.5f * (t0 + t1);
        tm = m3MaxF(0.0f, m3MinF(1.0f, tm));
        t0 = tm;
        t1 = tm;
    }

    int32_t emitted = 0;
    for (int32_t k = 0; k < 2; ++k)
    {
        if (k == 1 && !(t1 > t0))
        {
            break; // degenerate interval: one point only
        }
        float t = k == 0 ? t0 : t1;
        m3Vec3 pt = m3Add3(p1, m3MulSV3(t, segDir));
        float d = m3Dot3(n, pt) - off;
        float sepK = d - radius;
        if (sepK > M3_SPECULATIVE_DISTANCE)
        {
            continue;
        }
        manifold.points[emitted].anchorA = m3Sub3(pt, m3MulSV3(d, n));
        manifold.points[emitted].anchorB = m3Sub3(pt, m3MulSV3(radius, n));
        manifold.points[emitted].separation = sepK;
        manifold.points[emitted].id = (uint16_t)k;
        emitted += 1;
    }
    manifold.normal = n;
    manifold.pointCount = emitted;
    return NearestOf(hull, p1, p2, radius, bestFaceSep, past, &manifold);
}

// ---------------------------------------------------------------
// Mesh versus convex (sphere, capsule). Feature = the closest voronoi region as a
// vertex bitmask (1|2|4; 7 = face). Face contacts are accepted
// immediately and CLAIM their triangle's edges and vertices; edge
// and vertex contacts are tentative, sorted by distance, accepted
// only while their feature is unclaimed. That filter is the
// internal-edge mitigation. Accepted manifolds then merge into ONE
// pair manifold by normal cluster around the deepest contact (the
// same-normal flat-floor case merges perfectly; the multi-normal
// valley keeps only its dominant cluster).
// ---------------------------------------------------------------
