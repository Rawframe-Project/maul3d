// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// GJK gate: analytic pins plus the separating-axis ORACLE (the Maul2D
// recipe): for any separated pair the returned normal must TRULY
// separate the point sets, the projected gap along it must equal the
// reported distance, and a rerun must reproduce
// the same bits. A wrong closest point cannot satisfy the oracle.
// White box.

#include "distance.h"
#include "helpers.h"
#include "hull.h"
#include "query.h"
#include "test_harness.h"
#include "world_internal.h"

#include <stdio.h>
#include <string.h>

static int NearF(float a, float b, float tol)
{
    float d = a - b;
    return (d < 0.0f ? -d : d) <= tol;
}

static uint32_t s_state = 0x0DDBA11u;
static uint32_t NextU32(void)
{
    s_state += 0x9E3779B9u;
    uint32_t z = s_state;
    z = (z ^ (z >> 16)) * 0x85EBCA6Bu;
    z = (z ^ (z >> 13)) * 0xC2B2AE35u;
    return z ^ (z >> 16);
}
static float NextF(float lo, float hi)
{
    return lo + (hi - lo) * ((float)(NextU32() >> 8) * (1.0f / 16777216.0f));
}

static void TestAnalytic(void)
{
    // Two unit boxes, B three units along x: gap exactly 1.
    m3HullData boxData;
    m3BuildBoxHull(&boxData, (m3Vec3){1.0f, 1.0f, 1.0f});
    m3DistanceInput input;
    memset(&input, 0, sizeof(input));
    input.proxyA = (m3DistanceProxy){boxData.vertices, boxData.vertexCount, 0.0f};
    input.proxyB = (m3DistanceProxy){boxData.vertices, boxData.vertexCount, 0.0f};
    input.q = m3MakeIdentityQuat();
    input.p = (m3Vec3){3.0f, 0.0f, 0.0f};
    m3DistanceOutput out = m3ShapeDistance(&input);
    CHECK(NearF(out.distance, 1.0f, 1.0e-5f), "box-box gap is analytic");
    CHECK(NearF(out.normal.x, 1.0f, 1.0e-5f), "the normal points from A to B");
    CHECK(NearF(out.pointA.x, 1.0f, 1.0e-4f) && NearF(out.pointB.x, 2.0f, 1.0e-4f),
          "witnesses sit on the facing faces");

    // A rerun reproduces the identical bits.
    m3DistanceOutput again = m3ShapeDistance(&input);
    CHECK(memcmp(&again.distance, &out.distance, 4) == 0, "a rerun reproduces the bits");

    // Overlap: B at the origin, distance zero, never NaN.
    input.p = (m3Vec3){0.25f, 0.0f, 0.0f};
    out = m3ShapeDistance(&input);
    CHECK(out.distance == 0.0f, "an overlapped pair reports zero");
    CHECK(out.pointA.x == out.pointA.x, "and stays finite");

    // Point versus segment: the classic 3-4-5.
    m3Vec3 point[1] = {{0.0f, 0.0f, 0.0f}};
    m3Vec3 segment[2] = {{3.0f, 4.0f, 0.0f}, {3.0f, -4.0f, 0.0f}};
    input.proxyA = (m3DistanceProxy){point, 1, 0.0f};
    input.proxyB = (m3DistanceProxy){segment, 2, 0.0f};
    input.p = (m3Vec3){0.0f, 0.0f, 0.0f};
    out = m3ShapeDistance(&input);
    CHECK(NearF(out.distance, 3.0f, 1.0e-5f), "point-segment distance is analytic");

    // Sphere proxies: two points with radii, useRadii on.
    m3Vec3 pa[1] = {{0.0f, 0.0f, 0.0f}};
    m3Vec3 pb[1] = {{0.0f, 0.0f, 0.0f}};
    input.proxyA = (m3DistanceProxy){pa, 1, 0.5f};
    input.proxyB = (m3DistanceProxy){pb, 1, 0.25f};
    input.p = (m3Vec3){2.0f, 0.0f, 0.0f};
    input.useRadii = true;
    out = m3ShapeDistance(&input);
    CHECK(NearF(out.distance, 1.25f, 1.0e-5f), "radii subtract from the core distance");
    input.useRadii = false;
}

static void TestOracle(void)
{
    // Random rotated box pairs: every separated result must satisfy
    // the separating-axis oracle.
    m3HullData boxData;
    m3BuildBoxHull(&boxData, (m3Vec3){0.8f, 0.5f, 1.2f});
    int32_t separated = 0;
    int32_t overlapped = 0;
    for (int32_t iter = 0; iter < 500; ++iter)
    {
        m3Quat q = m3NormalizeQuat((m3Quat){NextF(-1.0f, 1.0f), NextF(-1.0f, 1.0f),
                                            NextF(-1.0f, 1.0f), NextF(-1.0f, 1.0f)});
        m3Vec3 p = {NextF(-2.5f, 2.5f), NextF(-2.5f, 2.5f), NextF(-2.5f, 2.5f)};

        m3DistanceInput input;
        memset(&input, 0, sizeof(input));
        input.proxyA = (m3DistanceProxy){boxData.vertices, boxData.vertexCount, 0.0f};
        input.proxyB = (m3DistanceProxy){boxData.vertices, boxData.vertexCount, 0.0f};
        input.q = q;
        input.p = p;
        m3DistanceOutput out = m3ShapeDistance(&input);

        if (out.distance > 1.0e-4f)
        {
            separated += 1;
            // The oracle: project both point sets on the normal; the
            // gap between the sets must equal the reported distance.
            m3Vec3 n = out.normal;
            float maxA = -3.4e38f;
            for (int32_t v = 0; v < boxData.vertexCount; ++v)
            {
                float d = m3Dot3(n, boxData.vertices[v]);
                maxA = d > maxA ? d : maxA;
            }
            float minB = 3.4e38f;
            for (int32_t v = 0; v < boxData.vertexCount; ++v)
            {
                m3Vec3 w = m3Add3(m3RotateVec3(q, boxData.vertices[v]), p);
                float d = m3Dot3(n, w);
                minB = d < minB ? d : minB;
            }
            CHECK(minB - maxA > -1.0e-3f, "the normal truly separates the sets");
            CHECK(NearF(minB - maxA, out.distance, 2.0e-3f),
                  "the projected gap equals the reported distance");
        }
        else
        {
            overlapped += 1;
        }
    }
    // The sweep must exercise both outcomes to mean anything.
    CHECK(separated > 30 && overlapped > 30, "the sweep hits both regimes");
}

// Nested cores whose simplex can pass exactly through the origin: the
// origin on the simplex is an overlap, never a tiny distance with a
// noise normal. The offset case is the one the drum stack first hit.
static void TestOriginOnSimplex(void)
{
    static m3HullData big;
    static m3HullData small;
    const m3Vec3 offsets[3] = {{0.0f, 0.0f, 0.0f}, {3.0f, 0.0f, 3.0f}, {0.5f, 0.2f, -0.1f}};
    m3BuildBoxHull(&big, (m3Vec3){3.5f, 1.0f, 3.5f});
    m3BuildBoxHull(&small, (m3Vec3){0.4f, 0.4f, 0.4f});
    for (int32_t k = 0; k < 3; ++k)
    {
        m3DistanceInput input;
        memset(&input, 0, sizeof(input));
        input.proxyA = (m3DistanceProxy){big.vertices, big.vertexCount, 0.0f};
        input.proxyB = (m3DistanceProxy){small.vertices, small.vertexCount, 0.0f};
        input.q = m3MakeIdentityQuat();
        input.p = offsets[k];
        m3DistanceOutput out = m3ShapeDistance(&input);
        CHECK(out.distance == 0.0f, "nested cores report no distance");
        CHECK(out.normal.x == 0.0f && out.normal.y == 0.0f && out.normal.z == 0.0f,
              "and no normal");
    }
}

// The distance between the two cores of a cast at a fraction, its normal
// turned into the world.
static m3DistanceOutput CoreGapAt(const m3TOIInput* in, float t)
{
    m3DistanceInput d;
    memset(&d, 0, sizeof(d));
    d.proxyA = in->proxyA;
    d.proxyB = in->proxyB;
    m3Quat conjA = {-in->sweepA.q1.x, -in->sweepA.q1.y, -in->sweepA.q1.z, in->sweepA.q1.w};
    d.q = m3MulQuat(conjA, in->sweepB.q1);
    m3Vec3 b = m3Add3(in->sweepB.c1, m3MulSV3(t, m3Sub3(in->sweepB.c2, in->sweepB.c1)));
    d.p = m3InvRotateVec3(in->sweepA.q1, m3Sub3(b, in->sweepA.c1));
    m3DistanceOutput out = m3ShapeDistance(&d);
    out.normal = m3RotateVec3(in->sweepA.q1, out.normal);
    return out;
}

// A segment level above a box, from 20 m to a kilometer wide. The corners lie so far apart
// and the segment so near that float alone picks the wrong face for it.
static void TestLevelAboveAWideBox(void)
{
    const float widths[3] = {10.0f, 50.0f, 500.0f};
    for (int32_t w = 0; w < 3; ++w)
    {
        const m3Vec3 half = {widths[w], 0.5f, widths[w]};
        m3Vec3 box[8];
        for (int32_t k = 0; k < 8; ++k)
        {
            box[k] = (m3Vec3){(k & 1) != 0 ? half.x : -half.x, (k & 2) != 0 ? half.y : -half.y,
                              (k & 4) != 0 ? half.z : -half.z};
        }
        int32_t wrong = 0;
        for (int32_t i = 0; i < 20000; ++i)
        {
            const float to = half.x - 1.0f;
            float y = half.y + NextF(0.01f, 0.5f);
            float rise = i % 2 == 0 ? 0.0f : NextF(0.0f, 0.3f);
            m3Vec3 a = {NextF(-to, to), y, NextF(-to, to)};
            m3Vec3 ends[2] = {a, {a.x + NextF(-1.0f, 1.0f), y + rise, a.z + NextF(-1.0f, 1.0f)}};
            m3DistanceInput input;
            memset(&input, 0, sizeof(input));
            input.q = (m3Quat){0.0f, 0.0f, 0.0f, 1.0f};
            input.proxyA.points = box;
            input.proxyA.count = 8;
            input.proxyB.points = ends;
            input.proxyB.count = 2;
            m3DistanceOutput out = m3ShapeDistance(&input);
            wrong += !NearF(out.distance, y - half.y, 0.001f) || !(out.normal.y > 0.999f);
        }
        CHECK(wrong == 0, "every answer is the height above the box");
    }
}

// A shape cast's time of impact by ray cast against conservative
// advancement, on random boxes struck by spheres, capsules and boxes:
// both hit or both miss, and a hit stops where the cores are the target
// apart, up to the tolerance, with the normal of the gap there.
static void TestCastAgreesWithAdvance(void)
{
    static m3HullData slab;
    static m3HullData cube;
    m3BuildBoxHull(&slab, (m3Vec3){0.8f, 0.5f, 1.2f});
    m3BuildBoxHull(&cube, (m3Vec3){0.3f, 0.2f, 0.25f});
    const m3Vec3 rod[2] = {{0.0f, -0.4f, 0.0f}, {0.0f, 0.4f, 0.0f}};
    const m3Vec3 dot[1] = {{0.0f, 0.0f, 0.0f}};
    int32_t hits = 0;
    int32_t misses = 0;
    int32_t parted = 0;
    int32_t far = 0;
    for (int32_t iter = 0; iter < 3000; ++iter)
    {
        m3TOIInput in;
        memset(&in, 0, sizeof(in));
        in.proxyA = (m3DistanceProxy){slab.vertices, slab.vertexCount, 0.0f};
        int32_t kind = iter % 3;
        in.proxyB = kind == 0   ? (m3DistanceProxy){dot, 1, 0.3f}
                    : kind == 1 ? (m3DistanceProxy){rod, 2, 0.2f}
                                : (m3DistanceProxy){cube.vertices, cube.vertexCount, 0.0f};
        in.sweepA.q1 = m3NormalizeQuat((m3Quat){NextF(-1.0f, 1.0f), NextF(-1.0f, 1.0f),
                                                NextF(-1.0f, 1.0f), NextF(-1.0f, 1.0f)});
        in.sweepA.q2 = in.sweepA.q1;
        in.sweepA.c1 = (m3Vec3){NextF(-1.0f, 1.0f), NextF(-1.0f, 1.0f), NextF(-1.0f, 1.0f)};
        in.sweepA.c2 = in.sweepA.c1;
        in.sweepB.q1 = m3NormalizeQuat((m3Quat){NextF(-1.0f, 1.0f), NextF(-1.0f, 1.0f),
                                                NextF(-1.0f, 1.0f), NextF(-1.0f, 1.0f)});
        in.sweepB.q2 = in.sweepB.q1;
        in.sweepB.c1 = (m3Vec3){NextF(-6.0f, 6.0f), NextF(-6.0f, 6.0f), NextF(-6.0f, 6.0f)};
        m3Vec3 aim = {NextF(-1.0f, 1.0f), NextF(-1.0f, 1.0f), NextF(-1.0f, 1.0f)};
        in.sweepB.c2 = m3Add3(in.sweepB.c1, m3MulSV3(2.0f, m3Sub3(aim, in.sweepB.c1)));
        in.maxFraction = 1.0f;
        m3TOIOutput advance = m3TimeOfImpact(&in);
        m3TOIOutput ray = m3CastTimeOfImpact(&in, m3ProxyIsBox(&in.proxyA));
        bool hitA = advance.state == m3_toiStateHit;
        bool hitR = ray.state == m3_toiStateHit;
        if (hitA != hitR ||
            (advance.state == m3_toiStateOverlapped) != (ray.state == m3_toiStateOverlapped))
        {
            if (parted++ == 0)
            {
                printf("  case %d (kind %d): advance state %d at %.6f, ray state %d at %.6f\n",
                       iter, kind, (int)advance.state, (double)advance.fraction, (int)ray.state,
                       (double)ray.fraction);
            }
            continue;
        }
        if (!hitR)
        {
            misses += 1;
            continue;
        }
        hits += 1;
        float target = in.proxyB.radius > 0.005f ? in.proxyB.radius - 0.005f : 0.005f;
        m3DistanceOutput gap = CoreGapAt(&in, ray.fraction);
        bool close = gap.distance > target - 2.0e-3f &&
                     gap.distance < target + 0.25f * 0.005f + 1.0e-4f &&
                     m3Dot3(ray.normal, gap.normal) > 0.99f;
        if (!close && far++ == 0)
        {
            printf("  case %d (kind %d): the ray stops at a gap of %.6f for a target of %.6f\n",
                   iter, kind, (double)gap.distance, (double)target);
        }
    }
    printf("  %d casts hit and %d miss alike\n", hits, misses);
    CHECK(hits > 300 && misses > 300, "the casts both hit and miss");
    CHECK(parted == 0, "the ray cast hits, misses and overlaps where the advance does");
    CHECK(far == 0, "and stops the target apart, with the normal of the gap there");
}

// A sphere cast straight down onto a wide floor box that does not turn.
// The simplex's corners lie 100 m out, so its nearest point to the
// origin carries their rounding: it can read the gap a millimetre and
// more short of the truth, and a cast that trusted it stopped short of
// the target. Case 1199 did, by 1.7 mm. The gap's direction is also often
// exactly an axis, so the floor's corners tie on the other two. The first
// case is a cast of the Jolt differential's queries scene.
static void TestCastOntoAWideFloor(void)
{
    static m3HullData floor;
    m3BuildBoxHull(&floor, (m3Vec3){100.0f, 1.0f, 100.0f});
    const m3Vec3 dot[1] = {{0.0f, 0.0f, 0.0f}};
    int32_t stray = 0;
    for (int32_t iter = 0; iter < 2000; ++iter)
    {
        m3TOIInput in;
        memset(&in, 0, sizeof(in));
        in.proxyA = (m3DistanceProxy){floor.vertices, floor.vertexCount, 0.0f};
        in.proxyB = (m3DistanceProxy){dot, 1, 0.3f};
        in.sweepA.q1 = m3MakeIdentityQuat();
        in.sweepA.q2 = in.sweepA.q1;
        in.sweepB.q1 = m3MakeIdentityQuat();
        in.sweepB.q2 = in.sweepB.q1;
        float x = 0x1.4f94b6p+5f;
        float z = 0x1.5018cap+5f;
        if (iter > 0)
        {
            // Half on whole and half metres, half anywhere.
            x = iter % 2 == 0 ? (float)(int32_t)NextF(-198.0f, 198.0f) * 0.5f
                              : NextF(-99.0f, 99.0f);
            z = iter % 4 < 2 ? (float)(int32_t)NextF(-198.0f, 198.0f) * 0.5f : NextF(-99.0f, 99.0f);
        }
        in.sweepB.c1 = (m3Vec3){x, 31.0f, z};
        in.sweepB.c2 = (m3Vec3){x, -4.0f, z};
        in.maxFraction = 1.0f;
        m3TOIOutput ray = m3CastTimeOfImpact(&in, m3ProxyIsBox(&in.proxyA));
        m3DistanceOutput gap =
            ray.state == m3_toiStateHit ? CoreGapAt(&in, ray.fraction) : (m3DistanceOutput){0};
        bool landed = ray.state == m3_toiStateHit && gap.distance > 0.295f - 2.0e-3f &&
                      gap.distance < 0.295f + 0.25f * 0.005f + 1.0e-4f && ray.normal.y > 0.99f;
        if (!landed && stray++ == 0)
        {
            printf("  case %d at (%a, %a): state %d at %.6f, gap %.6f, normal y %.6f\n", iter,
                   (double)x, (double)z, (int)ray.state, (double)ray.fraction, (double)gap.distance,
                   (double)ray.normal.y);
        }
    }
    CHECK(stray == 0, "a sphere cast straight down lands on a wide floor wherever it falls");
}

// A character's cast, which leaves its own body out, at a floor 200 m wide:
// where the fast search circles in its rounding it takes the slower one, as
// every other cast does.
static void TestACharactersCastFindsAWideFloor(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    m3World* world = NewWorld(&def);
    m3BodyDef bd = m3DefaultBodyDef();
    bd.rotation = (m3Quat){0.0f, 0.3826834f, 0.0f, 0.9238795f};
    m3ShapeDef sd = m3DefaultShapeDef();
    NewBoxShape(world, NewBody(world, &bd), &sd, (m3Vec3){100.0f, 0.5f, 100.0f});
    int32_t missed = 0;
    for (int32_t i = 0; i < 30000; ++i)
    {
        m3CosSin lean = m3ComputeCosSin(NextF(-1.5f, 1.5f));
        m3Vec3 end = m3MulSV3(NextF(0.3f, 0.8f), (m3Vec3){lean.s, lean.c, 0.0f});
        m3Vec3 points[2] = {end, m3Neg3(end)};
        m3Pos3 at = {(double)NextF(-40.0f, 40.0f), (double)NextF(2.0f, 4.0f),
                     (double)NextF(-40.0f, 40.0f)};
        float radius = NextF(0.2f, 0.5f);
        m3Vec3 down = {0.0f, -6.0f, 0.0f};
        m3CastResult hit = m3CastConvexClosestEx(world, at, points, 2, radius, down, 1, NULL);
        missed += hit.hit ? 0 : 1;
    }
    CHECK(missed == 0, "every one finds the floor");
    m3DestroyWorld(world);
}

// A step that a float's rounding takes into the shape leaves no gap to tell the normal by.
static void TestAFarImpactHasANormal(void)
{
    static m3HullData slab;
    static m3HullData cube;
    m3BuildBoxHull(&slab, (m3Vec3){0.5f, 0.5f, 0.5f});
    m3BuildBoxHull(&cube, (m3Vec3){0.3f, 0.3f, 0.3f});
    int32_t up = 0;
    for (int32_t i = 0; i < 40; ++i)
    {
        m3TOIInput in;
        memset(&in, 0, sizeof(in));
        in.proxyA = (m3DistanceProxy){slab.vertices, slab.vertexCount, 0.0f};
        in.proxyB = (m3DistanceProxy){cube.vertices, cube.vertexCount, 0.0f};
        in.sweepA.q1 = (m3Quat){0.0f, 0.0f, 0.0f, 1.0f};
        in.sweepA.q2 = in.sweepA.q1;
        in.sweepB.q1 = in.sweepA.q1;
        in.sweepB.q2 = in.sweepA.q1;
        in.sweepB.c1 = (m3Vec3){0.0f, 128000.0f + 90.0f * (float)i, 0.0f};
        in.sweepB.c2 = m3Neg3(in.sweepB.c1);
        in.maxFraction = 1.0f;
        m3TOIOutput out = m3TimeOfImpact(&in);
        up += out.state == m3_toiStateHit && out.normal.y > 0.99f ? 1 : 0;
    }
    CHECK(up == 40, "a box that falls 128 km lands on a face that looks up");
}

// m3ProxyIsBox knows m3BuildBoxHull's box and nothing else: a box with
// any one coordinate's sign flipped, two corners swapped or a radius is
// not one.
static void TestProxyIsBox(void)
{
    static m3HullData box;
    m3BuildBoxHull(&box, (m3Vec3){0.5f, 2.0f, 3.0f});
    m3Vec3 points[8];
    memcpy(points, box.vertices, sizeof(points));
    m3DistanceProxy proxy = {points, 8, 0.0f};
    CHECK(m3ProxyIsBox(&proxy), "the box m3BuildBoxHull makes is a box");
    int32_t wrong = 0;
    for (int32_t i = 0; i < 8; ++i)
    {
        for (int32_t k = 0; k < 3; ++k)
        {
            float* c = k == 0 ? &points[i].x : k == 1 ? &points[i].y : &points[i].z;
            *c = -*c;
            wrong += m3ProxyIsBox(&proxy) ? 1 : 0;
            *c = -*c;
        }
    }
    CHECK(wrong == 0, "a box with one coordinate's sign flipped is not a box");
    m3Vec3 swap = points[2];
    points[2] = points[3];
    points[3] = swap;
    CHECK(!m3ProxyIsBox(&proxy), "a box with two corners swapped is not a box");
    points[3] = points[2];
    points[2] = swap;
    proxy.radius = 0.1f;
    CHECK(!m3ProxyIsBox(&proxy), "a rounded box is not a box");
    proxy.radius = 0.0f;
    proxy.count = 7;
    CHECK(!m3ProxyIsBox(&proxy), "seven corners are not a box");
}

int main(void)
{
    TestProxyIsBox();
    TestAFarImpactHasANormal();
    TestOriginOnSimplex();
    TestAnalytic();
    TestOracle();
    TestCastAgreesWithAdvance();
    TestCastOntoAWideFloor();
    TestACharactersCastFindsAWideFloor();
    TestLevelAboveAWideBox();
    if (s_failures == 0)
    {
        printf("test_distance: all checks passed\n");
    }
    return s_failures == 0 ? 0 : 1;
}
