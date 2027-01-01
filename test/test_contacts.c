// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Narrowphase gate: the pure collide kernels against analytic cases,
// the speculative band, the fixed tangent basis rule, the warm-start
// carry through a full stash-scan-rebuild cycle, and the contact
// reduction's picks. White box.

#include "broad_phase.h"
#include "contact_kernel.h"
#include "contact_push.h"
#include "contact_update.h"
#include "helpers.h"
#include "manifold.h"
#include "pair_list.h"
#include "quickhull.h"
#include "solver_math.h"
#include "test_harness.h"
#include "triangle_contact.h"
#include "voxel.h"
#include "world.h"
#include "world_internal.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static int NearF(float a, float b, float tol)
{
    float d = a - b;
    return (d < 0.0f ? -d : d) <= tol;
}

static void TestSphereKernels(void)
{
    // Two r=0.5 spheres, centers 0.9 apart along x: penetration 0.1.
    m3Manifold m = m3CollideSpheres((m3Vec3){0.9f, 0.0f, 0.0f}, 0.5f, 0.5f);
    CHECK(m.pointCount == 1, "overlapping spheres make one point");
    CHECK(NearF(m.normal.x, 1.0f, 1.0e-6f), "normal points from A to B");
    CHECK(NearF(m.points[0].separation, -0.1f, 1.0e-6f), "penetration is analytic");
    CHECK(NearF(m.points[0].anchorA.x, 0.5f, 1.0e-6f), "anchor A on A's surface");
    CHECK(NearF(m.points[0].anchorB.x, -0.5f, 1.0e-6f), "anchor B on B's surface");

    // The speculative band: a gap inside the margin still contacts.
    m = m3CollideSpheres((m3Vec3){1.01f, 0.0f, 0.0f}, 0.5f, 0.5f);
    CHECK(m.pointCount == 1 && m.points[0].separation > 0.0f, "speculative contact in the band");
    m = m3CollideSpheres((m3Vec3){1.10f, 0.0f, 0.0f}, 0.5f, 0.5f);
    CHECK(m.pointCount == 0, "beyond the margin there is no contact");

    // Concentric centers: the fixed +y fallback, never NaN.
    m = m3CollideSpheres((m3Vec3){0.0f, 0.0f, 0.0f}, 0.5f, 0.5f);
    CHECK(m.pointCount == 1 && m.normal.y == 1.0f, "concentric fallback is the fixed rule");

    // Plane versus sphere: center 0.45 above, r 0.5: penetration 0.05.
    m = m3CollidePlaneSphere((m3Vec3){0.0f, 1.0f, 0.0f}, 0.45f, 0.5f);
    CHECK(m.pointCount == 1, "plane contact");
    CHECK(NearF(m.points[0].separation, -0.05f, 1.0e-6f), "plane penetration is analytic");
    CHECK(m.normal.y == 1.0f, "plane normal is A to B");
}

static void TestTangentBasis(void)
{
    // Orthonormal for axis and skew normals, and bit-identical on
    // repeated calls (one rule, no state).
    m3Vec3 normals[5] = {{0.0f, 1.0f, 0.0f},
                         {1.0f, 0.0f, 0.0f},
                         {0.0f, 0.0f, -1.0f},
                         {0.577350f, 0.577350f, 0.577350f},
                         {-0.267261f, 0.534522f, 0.801784f}};
    for (int32_t i = 0; i < 5; ++i)
    {
        m3Vec3 t1a;
        m3Vec3 t2a;
        m3Vec3 t1b;
        m3Vec3 t2b;
        m3MakeTangentBasis(normals[i], &t1a, &t2a);
        m3MakeTangentBasis(normals[i], &t1b, &t2b);
        CHECK(memcmp(&t1a, &t1b, sizeof(t1a)) == 0 && memcmp(&t2a, &t2b, sizeof(t2a)) == 0,
              "the basis is bit-stable");
        CHECK(NearF(m3Dot3(t1a, normals[i]), 0.0f, 1.0e-5f), "t1 orthogonal to n");
        CHECK(NearF(m3Dot3(t2a, normals[i]), 0.0f, 1.0e-5f), "t2 orthogonal to n");
        CHECK(NearF(m3Dot3(t1a, t2a), 0.0f, 1.0e-5f), "t1 orthogonal to t2");
        CHECK(NearF(m3Length3(t1a), 1.0f, 1.0e-5f), "t1 unit");
        CHECK(NearF(m3Length3(t2a), 1.0f, 1.0e-5f), "t2 unit");
    }
}

static void TestWarmStartCarry(void)
{
    // A sphere resting near a plane: build contacts, inject an
    // impulse, rebuild, and the impulse must persist;
    // separate the pair and rebuild, and it must vanish.
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 4;
    def.shapeCapacity = 4;
    m3World* world = NewWorld(&def);
    m3World* w = world;

    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &gd);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3Plane floor = {{0.0f, 1.0f, 0.0f}, 0.0f};
    NewPlaneShape(world, ground, &sd, &floor);

    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){0.0, 0.45, 0.0};
    m3BodyId ball = NewBody(world, &bd);
    m3Sphere sphere = {{0.0f, 0.0f, 0.0f}, 0.5f};
    NewSphereShape(world, ball, &sd, &sphere);

    m3PairChanges changes;
    m3StackReset(&w->scratch);
    CHECK(m3FindStepPairs(w, 1.0f / 60.0f, &changes), "the pairs are found");
    CHECK(m3UpdateContacts(w, &changes, 1.0f / 60.0f) == m3_success, "first contact build");
    CHECK(w->contacts.pairCount == 1 && w->contacts.manifolds[0].pointCount == 1,
          "one plane contact");
    CHECK((w->contacts.manifolds[0].points[0].flags & 1) == 0, "a fresh contact is not persisted");

    // Inject a solved impulse, then find and rebuild as the next step does.
    w->contacts.manifolds[0].points[0].normalImpulse = 3.5f;
    m3StackReset(&w->scratch);
    CHECK(m3FindStepPairs(w, 1.0f / 60.0f, &changes), "the pairs are found");
    CHECK(m3UpdateContacts(w, &changes, 1.0f / 60.0f) == m3_success, "rebuild");
    CHECK(NearF(w->contacts.manifolds[0].points[0].normalImpulse, 3.5f, 1.0e-6f),
          "the warm-start impulse carries");
    CHECK((w->contacts.manifolds[0].points[0].flags & 1) == 1,
          "the carried point is marked persisted");

    // Separate the pair: the contact and its impulse vanish.
    m3Body_SetLinearVelocity(world, ball, (m3Vec3){0.0f, 0.0f, 0.0f});
    w->bodies.transforms[ball.index1 - 1].p.y = 10.0;
    m3StackReset(&w->scratch);
    CHECK(m3FindStepPairs(w, 1.0f / 60.0f, &changes), "the pairs are found");
    CHECK(m3UpdateContacts(w, &changes, 1.0f / 60.0f) == m3_success, "rebuild after separation");
    int32_t contacts = 0;
    for (int32_t i = 0; i < w->contacts.pairCount; ++i)
    {
        contacts += w->contacts.manifolds[i].pointCount;
    }
    CHECK(contacts == 0, "a separated pair carries nothing");

    m3DestroyWorld(world);
}

// A new test of a contact finds other points, and the pushes of the old ones are shared among
// them: the force stays, and its moment wherever the new points lie around an old one.
static void TestPushesAreShared(void)
{
    const float places[2][4][2] = {{{-1.0f, -1.0f}, {1.0f, -1.0f}, {1.0f, 1.0f}, {-1.0f, 1.0f}},
                                   {{0.2f, -0.9f}, {0.9f, 0.1f}, {0.7f, 0.6f}, {-0.5f, 0.3f}}};
    m3Manifold was;
    m3Manifold now;
    memset(&was, 0, sizeof(was));
    memset(&now, 0, sizeof(now));
    was.normal = now.normal = (m3Vec3){0.0f, 1.0f, 0.0f};
    was.pointCount = now.pointCount = 4;
    for (int32_t k = 0; k < 4; ++k)
    {
        m3Vec3 to = {places[0][k][0], 0.5f, places[0][k][1]};
        m3Vec3 from = {places[1][k][0], 0.5f, places[1][k][1]};
        now.points[k].anchorA = now.points[k].anchorB = to;
        was.points[k].anchorA = was.points[k].anchorB = from;
        now.points[k].separation = was.points[k].separation = -0.001f;
        now.points[k].id = (uint16_t)k;
        was.points[k].id = (uint16_t)k; // the same ids at other places
        was.points[k].normalImpulse = 1.0f + (float)k;
    }
    m3HandOverPushes(&now, &was);
    m3Vec3 before = {0.0f, 0.0f, 0.0f}; // x and z moments, and the sum in y
    m3Vec3 after = {0.0f, 0.0f, 0.0f};
    for (int32_t k = 0; k < 4; ++k)
    {
        m3Vec3 p = was.points[k].anchorA;
        m3Vec3 q = now.points[k].anchorA;
        before = m3Add3(before, m3MulSV3(was.points[k].normalImpulse, (m3Vec3){p.x, 1.0f, p.z}));
        after = m3Add3(after, m3MulSV3(now.points[k].normalImpulse, (m3Vec3){q.x, 1.0f, q.z}));
    }
    CHECK(m3Length3(m3Sub3(before, after)) < 1.0e-5f,
          "a new test's points push as hard as the old ones and about the same axis");
}

// The solver's small solves fall back when a determinant leaves the
// normal floats or cancels: to another scale or to double. Every system here is ordinary: its
// direct solve is exact to rounding, each fallback must give the same solution, and the lane solve
// must give the scalar one bit for bit.
static uint32_t s_seed = 0x5CA1Eu;

static float Uniform(float lo, float hi)
{
    s_seed = s_seed * 1664525u + 1013904223u;
    return lo + (hi - lo) * (float)(s_seed >> 8) / 16777216.0f;
}

// A scale between 2^-20 and 2^21, not a power of two.
static float AnyScale(void)
{
    float scale = Uniform(1.0f, 2.0f);
    int32_t k = (int32_t)Uniform(-20.0f, 20.0f);
    for (; k > 0; --k)
    {
        scale *= 2.0f;
    }
    for (; k < 0; ++k)
    {
        scale *= 0.5f;
    }
    return scale;
}

static float Gap(m3Vec3 a, m3Vec3 b)
{
    m3Vec3 d = m3Sub3(a, b);
    return sqrtf(m3Dot3(d, d) / m3Dot3(a, a));
}

static void TestFallbackSolves(void)
{
    float worstSolve = 0.0f;
    float worstWide = 0.0f;
    float worstPair = 0.0f;
    float worstPairWide = 0.0f;
    int32_t lanesDiffer = 0;
    enum
    {
        CASES = 4000
    };
    float k[9][M3_LANES];
    float b[3][M3_LANES];
    float scale[M3_LANES];
    for (int32_t i = 0; i < CASES; ++i)
    {
        // A general, diagonally dominant 3x3 and a right-hand side.
        m3Mat3 J;
        float* entries[9] = {&J.cx.x, &J.cx.y, &J.cx.z, &J.cy.x, &J.cy.y,
                             &J.cy.z, &J.cz.x, &J.cz.y, &J.cz.z};
        for (int32_t e = 0; e < 9; ++e)
        {
            *entries[e] = Uniform(-1.0f, 1.0f) + (e % 4 == 0 ? 3.0f : 0.0f);
        }
        m3Vec3 rhs = {Uniform(-1.0f, 1.0f), Uniform(-1.0f, 1.0f), Uniform(-1.0f, 1.0f)};
        float s = AnyScale();
        m3Vec3 direct = m3Solve3(&J, rhs);
        m3Vec3 scaled = m3Solve3AtScale(&J, rhs, s);
        worstSolve = fmaxf(worstSolve, Gap(direct, scaled));
        double wide[9];
        for (int32_t e = 0; e < 9; ++e)
        {
            wide[e] = (double)*entries[e];
        }
        worstWide = fmaxf(worstWide, Gap(direct, m3Solve3Wide(wide, rhs)));

        int32_t lane = i % M3_LANES;
        for (int32_t e = 0; e < 9; ++e)
        {
            k[e][lane] = *entries[e];
        }
        b[0][lane] = rhs.x;
        b[1][lane] = rhs.y;
        b[2][lane] = rhs.z;
        scale[lane] = s;
        if (lane == M3_LANES - 1)
        {
            float out[3][M3_LANES];
            float outScaled[3][M3_LANES];
            m3SolveLanes3(k, b, out);
            m3SolveLanes3AtScale(k, b, scale, outScaled);
            for (int32_t l = 0; l < M3_LANES; ++l)
            {
                m3Mat3 Jl = {{k[0][l], k[1][l], k[2][l]},
                             {k[3][l], k[4][l], k[5][l]},
                             {k[6][l], k[7][l], k[8][l]}};
                m3Vec3 bl = {b[0][l], b[1][l], b[2][l]};
                m3Vec3 x = m3Solve3(&Jl, bl);
                m3Vec3 xs = m3Solve3AtScale(&Jl, bl, scale[l]);
                float lanes[6] = {out[0][l],       out[1][l],       out[2][l],
                                  outScaled[0][l], outScaled[1][l], outScaled[2][l]};
                float scalar[6] = {x.x, x.y, x.z, xs.x, xs.y, xs.z};
                lanesDiffer += memcmp(lanes, scalar, sizeof(lanes)) != 0;
            }
        }

        // A symmetric positive definite pair and its direct inverse.
        float k11 = Uniform(0.5f, 4.0f);
        float k22 = Uniform(0.5f, 4.0f);
        float k12 = Uniform(-0.9f, 0.9f) * sqrtf(k11 * k22);
        float det = k11 * k22 - k12 * k12;
        m3Vec3 inverse = {k22 / det, k11 / det, -k12 / det};
        float r[3] = {0.0f, 0.0f, 0.0f};
        CHECK(m3InvertPairAtScale(k11, k22, k12, s, r), "an ordinary pair inverts at any scale");
        worstPair = fmaxf(worstPair, Gap(inverse, (m3Vec3){r[0], r[1], r[2]}));
        float px = Uniform(-1.0f, 1.0f);
        float py = Uniform(-1.0f, 1.0f);
        m3Vec3 pair = {(k22 * px - k12 * py) / det, (k11 * py - k12 * px) / det, 0.0f};
        float sol[2] = {0.0f, 0.0f};
        CHECK(m3SolvePairWide((double)k11, (double)k22, (double)k12, px, py, sol),
              "an ordinary pair solves in double");
        worstPairWide = fmaxf(worstPairWide, Gap(pair, (m3Vec3){sol[0], sol[1], 0.0f}));
    }
    CHECK(worstSolve < 1.0e-5f, "a 3x3 solve at another scale matches the direct one");
    CHECK(worstWide < 1.0e-5f, "a 3x3 solve in double matches the direct one");
    CHECK(worstPair < 1.0e-5f, "a pair inverse at another scale matches the direct one");
    CHECK(worstPairWide < 1.0e-5f, "a pair solve in double matches the direct one");
    CHECK(lanesDiffer == 0, "the lane solves match the scalar ones bit for bit");
    printf("fallback solves: worst 3x3 at scale %.3g, in double %.3g; worst pair at scale %.3g, "
           "in double %.3g; over %d cases\n",
           (double)worstSolve, (double)worstWide, (double)worstPair, (double)worstPairWide, CASES);
}

// Checks one reduction of count points: between one and four picks,
// ascending, each in [0, count), the deepest among them. Returns how many.
static int32_t CheckPicks(const m3Vec3* points, const float* separations, int32_t count,
                          m3Vec3 normal, int32_t out[M3_MANIFOLD_MAX_POINTS])
{
    int32_t n = m3ReduceContactPoints(points, separations, count, normal, out);
    int32_t deepest = 0;
    for (int32_t i = 1; i < count; ++i)
    {
        deepest = separations[i] < separations[deepest] ? i : deepest;
    }
    int ok = n >= 1 && n <= M3_MANIFOLD_MAX_POINTS;
    int hasDeepest = 0;
    for (int32_t k = 0; ok && k < n; ++k)
    {
        ok = out[k] >= 0 && out[k] < count && (k == 0 || out[k] > out[k - 1]);
        hasDeepest |= out[k] == deepest;
    }
    CHECK(ok && hasDeepest,
          "the reduction picks ascending points of the patch, the deepest among them");
    return n;
}

static void TestReducePicks(void)
{
    enum
    {
        MAX_COUNT = 32,
        CASES = 2000
    };
    m3Vec3 points[MAX_COUNT];
    float separations[MAX_COUNT];
    int32_t out[M3_MANIFOLD_MAX_POINTS];

    // A 2 x 2 square's corners and edge midpoints, deepest at a corner:
    // the four corners span it.
    const m3Vec3 ring[8] = {{0.0f, 0.0f, 0.0f}, {1.0f, 0.0f, 0.0f}, {2.0f, 0.0f, 0.0f},
                            {2.0f, 1.0f, 0.0f}, {2.0f, 2.0f, 0.0f}, {1.0f, 2.0f, 0.0f},
                            {0.0f, 2.0f, 0.0f}, {0.0f, 1.0f, 0.0f}};
    for (int32_t i = 0; i < 8; ++i)
    {
        points[i] = ring[i];
        separations[i] = i == 0 ? -0.1f : 0.0f;
    }
    m3Vec3 up = {0.0f, 0.0f, 1.0f};
    int32_t n = CheckPicks(points, separations, 8, up, out);
    CHECK(n == 4 && out[0] == 0 && out[1] == 2 && out[2] == 4 && out[3] == 6,
          "a square's ring reduces to its corners");
    // One corner does not touch. It is the widest pick, but carries nothing.
    separations[4] = 0.001f;
    n = CheckPicks(points, separations, 8, up, out);
    CHECK(n == 4 && out[0] != 4 && out[1] != 4 && out[2] != 4 && out[3] != 4,
          "a point that touches goes before one that does not");

    // Patches that span less than a quad: points on one spot, and points
    // on one line.
    for (int32_t i = 0; i < 8; ++i)
    {
        points[i] = (m3Vec3){1.0f, -2.0f, 0.5f};
        separations[i] = -0.01f * (float)(i % 3);
    }
    CheckPicks(points, separations, 8, up, out);
    for (int32_t i = 0; i < 8; ++i)
    {
        points[i] = (m3Vec3){0.25f * (float)i, 0.0f, 0.0f};
        separations[i] = -0.01f * (float)i;
    }
    n = CheckPicks(points, separations, 8, up, out);
    CHECK(n <= 3, "points on one line reduce to at most three");

    // Random patches of five to 32 points around random normals, with
    // repeated points and repeated depths mixed in.
    for (int32_t c = 0; c < CASES; ++c)
    {
        int32_t count = 5 + (int32_t)Uniform(0.0f, (float)(MAX_COUNT - 4));
        count = count > MAX_COUNT ? MAX_COUNT : count;
        m3Vec3 normal = {Uniform(-1.0f, 1.0f), Uniform(-1.0f, 1.0f), Uniform(0.1f, 1.0f)};
        normal = m3Normalize3(normal);
        float size = AnyScale();
        for (int32_t i = 0; i < count; ++i)
        {
            if (i > 0 && Uniform(0.0f, 1.0f) < 0.2f)
            {
                int32_t from = (int32_t)Uniform(0.0f, (float)i);
                points[i] = points[from < i ? from : i - 1];
                separations[i] = separations[from < i ? from : i - 1];
                continue;
            }
            points[i] = (m3Vec3){size * Uniform(-1.0f, 1.0f), size * Uniform(-1.0f, 1.0f),
                                 size * Uniform(-1.0f, 1.0f)};
            separations[i] = Uniform(-0.1f, 0.0f);
        }
        CheckPicks(points, separations, count, normal, out);
    }
}

// Points that are not finite fail every comparison the reduction makes;
// each pick must still index the patch.
static void TestReducePicksNotFinite(void)
{
    m3Vec3 points[8];
    float separations[8];
    int32_t out[M3_MANIFOLD_MAX_POINTS];
    m3Vec3 up = {0.0f, 0.0f, 1.0f};
    for (int32_t i = 0; i < 8; ++i)
    {
        points[i] = (m3Vec3){NAN, NAN, NAN};
        separations[i] = -0.01f * (float)i;
    }
    CheckPicks(points, separations, 8, up, out);
    // Only the deepest point is not finite.
    for (int32_t i = 0; i < 8; ++i)
    {
        points[i] = (m3Vec3){(float)i, (float)(i % 3), 0.0f};
    }
    points[7] = (m3Vec3){NAN, 0.0f, 0.0f};
    CheckPicks(points, separations, 8, up, out);
}

typedef struct BoxPose
{
    m3Vec3 halfA;
    m3Vec3 halfB;
    m3Quat q;
    m3Vec3 p;
} BoxPose;

static m3Manifold CollideBoxes(const BoxPose* pose)
{
    m3HullData a;
    m3HullData b;
    m3VoxelBoundsHull(m3Neg3(pose->halfA), pose->halfA, &a);
    m3VoxelBoundsHull(m3Neg3(pose->halfB), pose->halfB, &b);
    return m3CollideHulls(&a, &b, pose->q, pose->p, M3_SPECULATIVE_DISTANCE);
}

// Boxes that lie flat on a wide one, each turned so that two long edges are
// nearly parallel. Their cross product is mostly rounding, and an axis from it
// must not call the two apart.
static void TestFlatBoxesOnAWideFloor(void)
{
    static const BoxPose poses[4] = {
        {{32.0909244f, 0.5f, 11.3790925f},
         {1.35082374f, 0.225137291f, 0.750457635f},
         {-1.62854519e-06f, 0.640628397f, 2.01496391e-06f, 0.767851055f},
         {24.6244545f, 0.718059957f, 8.78757477f}},
        {{6.89734479f, 0.5f, 5.65338876f},
         {5.31895812f, 0.88649302f, 2.95497673f},
         {-2.30033919e-07f, 0.296026379f, -9.4591023e-08f, 0.95517987f},
         {-4.50790262f, 1.38360715f, 1.95930314f}},
        {{17.2539592f, 0.5f, 5.39256692f},
         {5.01898563f, 0.836497604f, 2.78832535f},
         {-1.44234562e-07f, 0.76707077f, 2.33091683e-07f, 0.641562521f},
         {11.8819332f, 1.32345235f, 1.96158516f}},
        {{10.1343096f, 0.5f, 9.13765304f},
         {5.04662926f, 0.841104876f, 2.80368292f},
         {-8.72526371e-08f, 0.564075947f, 9.22395387e-08f, 0.825722933f},
         {-6.0220809f, 1.34046984f, -3.95610619f}},
    };
    for (int32_t i = 0; i < 4; ++i)
    {
        m3Manifold m = CollideBoxes(&poses[i]);
        CHECK(m.pointCount >= 3, "a flat box has the points of a face");
        CHECK(m.normal.y > 0.999999f, "and is pushed straight up");
        float depth = poses[i].halfA.y + poses[i].halfB.y - poses[i].p.y;
        CHECK(m.pointCount > 0 && fabsf(m.points[0].separation + depth) < 1.0e-4f,
              "as deep as it lies");
    }
}

// Two beams that stand on their edges, one on the other, and cross at angles
// down to a thousandth: the edges do touch there, and give the contact its axis
// and its first point.
static void TestBeamsCrossOnTheirEdges(void)
{
    static const float angles[6] = {0.3f, 0.03f, 0.01f, 0.004f, 0.002f, 0.001f};
    const float half = 0.1f;
    const float diagonal = half * sqrtf(2.0f);
    const m3Quat onEdge = {sinf(0.125f * M3_PI), 0.0f, 0.0f, cosf(0.125f * M3_PI)};
    const m3Quat back = {-onEdge.x, 0.0f, 0.0f, onEdge.w};
    for (int32_t i = 0; i < 6; ++i)
    {
        m3Quat turn = {0.0f, sinf(0.5f * angles[i]), 0.0f, cosf(0.5f * angles[i])};
        m3Quat q = m3NormalizeQuat(m3MulQuat(m3MulQuat(back, turn), onEdge));
        m3Vec3 up = m3RotateVec3(back, (m3Vec3){0.0f, 1.0f, 0.0f});
        m3Vec3 p = m3MulSV3(2.0f * diagonal - 0.005f, up);
        BoxPose pose = {{10.0f, half, half}, {10.0f, half, half}, q, p};
        m3Manifold m = CollideBoxes(&pose);
        CHECK(m.pointCount >= 1, "beams that cross on their edges touch");
        CHECK(m3Dot3(m.normal, up) > 0.9999f, "square to both edges");
        CHECK(fabsf(m.points[0].separation + 0.005f) < 2.0e-4f, "as deep as they cross");
    }
}

// Long beams on their edges as above, made from corners that are turned in the
// hulls' own frames. Rounding turns the axis of their edges a little, and it
// counts still. Depths from a test in double.
static void TestAskewBeamsCross(void)
{
    static const struct
    {
        BoxPose pose;
        m3Quat turnA;
        m3Quat turnB;
        float depth;
    } beams[4] = {
        {{{18.9498029f, 0.0505988032f, 0.0505988032f},
          {15.3599861f, 0.0505988032f, 0.0505988032f},
          {-0.00542908907f, 0.000708698644f, -0.000587174785f, 0.99998486f},
          {0.0260069463f, 0.10022559f, -0.0839612633f}},
         {-0.863593221f, 0.298722774f, -0.31753695f, 0.253262162f},
         {-0.735356629f, -0.379173249f, -0.167500287f, -0.536117494f},
         0.011741f},
        {{{14.5221826f, 0.199655372f, 0.199655372f},
          {18.1172009f, 0.199655372f, 0.199655372f},
          {0.120031834f, 0.000715471804f, -0.000694455812f, 0.992769599f},
          {0.0699772388f, 0.435876936f, -0.331473559f}},
         {0.477718711f, -0.382312298f, -0.786741078f, 0.0816124454f},
         {0.418060869f, 0.739435136f, 0.0801663995f, 0.521568954f},
         0.012968f},
        {{{16.5242078f, 0.0727905512f, 0.0727905512f},
          {18.8143471f, 0.0727905512f, 0.0727905512f},
          {-0.0600887239f, 0.000708890846f, -0.000740162213f, 0.998192549f},
          {-0.0108239111f, 0.125122994f, -0.147441849f}},
         {0.351249963f, -0.512059569f, -0.281104654f, 0.73170948f},
         {0.549660504f, 0.451346129f, 0.701675534f, -0.0425603501f},
         0.012085f},
        {{{15.3797039f, 0.06310426f, 0.06310426f},
          {6.4099949f, 0.06310426f, 0.06310426f},
          {-0.139412329f, 4.43287399e-06f, -3.61085222e-06f, 0.990234435f},
          {-0.00300431112f, 0.101646923f, -0.109687291f}},
         {-0.598123729f, 0.0903915465f, 0.512417197f, -0.609512866f},
         {0.908363521f, 0.11689426f, -0.03859796f, 0.399652034f},
         0.013236f},
    };
    m3WorldDef def = m3DefaultWorldDef();
    m3World* world = NewWorld(&def);
    for (int32_t i = 0; i < 4; ++i)
    {
        const BoxPose* pose = &beams[i].pose;
        m3Quat turns[2] = {beams[i].turnA, beams[i].turnB};
        m3HullData hulls[2];
        for (int32_t k = 0; k < 2; ++k)
        {
            m3Vec3 half = k == 0 ? pose->halfA : pose->halfB;
            m3HullData box;
            m3VoxelBoundsHull(m3Neg3(half), half, &box);
            m3Vec3 corners[8];
            for (int32_t v = 0; v < 8; ++v)
            {
                corners[v] = m3RotateVec3(turns[k], box.vertices[v]);
            }
            CHECK(m3ComputeHull(&world->heap, corners, 8, &hulls[k]), "the beam is a hull");
        }
        m3Quat back = {-turns[1].x, -turns[1].y, -turns[1].z, turns[1].w};
        m3Quat q = m3NormalizeQuat(m3MulQuat(m3MulQuat(turns[0], pose->q), back));
        m3Manifold m = m3CollideHulls(&hulls[0], &hulls[1], q, m3RotateVec3(turns[0], pose->p),
                                      M3_SPECULATIVE_DISTANCE);
        float deepest = 0.0f;
        for (int32_t k = 0; k < m.pointCount; ++k)
        {
            deepest = m3MinF(deepest, m.points[k].separation);
        }
        CHECK(fabsf(deepest + beams[i].depth) < 0.002f, "as deep as the beams cross");
    }
    m3DestroyWorld(world);
}

// Long beams on a long edge of a triangle, nearly parallel to it. Rounding
// turns the axis of the two edges, and along the wrong one the beams seemed to
// lie some centimeters deeper or higher. Depths from a test in double.
static void TestBeamsLieOnATriangleEdge(void)
{
    static const struct
    {
        m3Vec3 half;
        m3Vec3 tri[3];
        float separation;
    } beams[4] = {
        {{15.6970892f, 0.11407955f, 0.11407955f},
         {{-17.2125816f, -0.189905658f, 0.0615519546f},
          {17.4567318f, -0.071209833f, 0.187061802f},
          {12.004899f, -17.1161175f, 3.42416453f}},
         0.0189996f},
        {{16.662365f, 0.0501284041f, 0.0501284041f},
         {{-19.7826557f, -0.120806962f, -0.0114218136f},
          {19.5977535f, 0.00582356006f, 0.120556176f},
          {13.3242044f, -19.7036972f, 0.314095736f}},
         0.00838629f},
        {{17.4243927f, 0.166183233f, 0.166183233f},
         {{-19.4449368f, -0.230116248f, 0.104475677f},
          {19.3757324f, -0.107849218f, 0.228436336f},
          {-1.85126698f, -19.4714642f, 2.25985312f}},
         0.00218465f},
        {{19.9636612f, 0.099774152f, 0.099774152f},
         {{-17.034502f, -0.161419928f, 0.0591049604f},
          {16.8875179f, -0.0517081842f, 0.163635418f},
          {16.1704235f, -17.0146847f, 0.0172767639f}},
         0.0130792f},
    };
    for (int32_t i = 0; i < 4; ++i)
    {
        m3HullData box;
        m3VoxelBoundsHull(m3Neg3(beams[i].half), beams[i].half, &box);
        m3TriManifold m;
        m3CollideHullTriangle(&m, &box, beams[i].tri, 7);
        float least = 1.0f;
        for (int32_t k = 0; k < m.pointCount; ++k)
        {
            least = m3MinF(least, m.separation[k]);
        }
        CHECK(fabsf(least - beams[i].separation) < 0.005f, "as deep as the beam lies");
    }
}

int main(void)
{
    TestBeamsLieOnATriangleEdge();
    TestAskewBeamsCross();
    TestFlatBoxesOnAWideFloor();
    TestBeamsCrossOnTheirEdges();
    TestSphereKernels();
    TestTangentBasis();
    TestWarmStartCarry();
    TestPushesAreShared();
    TestFallbackSolves();
    TestReducePicks();
    TestReducePicksNotFinite();
    if (s_failures == 0)
    {
        printf("test_contacts: all checks passed\n");
    }
    return s_failures == 0 ? 0 : 1;
}
