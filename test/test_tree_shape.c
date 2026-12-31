// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The broadphase tree's shape is not a result. The tree rebuilds itself
// once as many leaves have changed as it holds, so its shape follows the
// world's history; nothing a step computes or a query answers may follow
// the shape. Two worlds of one history, one rebuilding its tree before
// every step, must reach the same hash every step and give the same
// answers, ties included: the pair table's order and overflow, the
// frozen buffer, continuous collision, and closest, all-hits and overlap
// queries. A closest cast skips the leaves it cannot reach before the
// hit it holds, and answers as if it had tested every shape. And the
// tree's wear is state: a world restored before a rebuild rebuilds on
// the same step as the one it was taken of, so the two write the same
// snapshot bytes after it.

#include "helpers.h"
#include "test_harness.h"

#include "maul3d/body.h"
#include "maul3d/joint.h"
#include "maul3d/shape.h"
#include "maul3d/world.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum
{
    k_rayGrid = 6,
    k_hitCapacity = 16
};

static m3WorldDef YardDef(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 128;
    def.shapeCapacity = 128;
    def.jointCapacity = 16;
    def.pairCapacity = 40; // the pile overflows its pair table and frozen buffer
    return def;
}

static m3BodyId Dynamic(m3World* world, double x, double y, double z)
{
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){x, y, z};
    return NewBody(world, &bd);
}

// The lower slot of two static boxes side by side, whose seam a ray hits
// on both at once.
static m3ShapeId s_seamLow;

// A floor, a thin wall with fast bullets fired at it, a pile of boxes,
// spheres and capsules, a hanging chain, and two static boxes that touch
// at x = -10, the lower slot on the far side, so a centroid order meets
// it second.
static m3World* BuildYard(void)
{
    m3WorldDef def = YardDef();
    m3World* world = NewWorld(&def);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3BodyDef fd = m3DefaultBodyDef();
    fd.position = (m3Pos3){0.0, -1.0, 0.0};
    m3BodyId floor = NewBody(world, &fd);
    (void)NewBoxShape(world, floor, &sd, (m3Vec3){30.0f, 1.0f, 30.0f});
    sd.localPosition = (m3Vec3){12.0f, 3.0f, 0.0f};
    (void)NewBoxShape(world, floor, &sd, (m3Vec3){0.05f, 3.0f, 4.0f}); // the wall
    sd.localPosition = (m3Vec3){-9.0f, 1.5f, -10.0f};
    s_seamLow = NewBoxShape(world, floor, &sd, (m3Vec3){1.0f, 0.5f, 1.0f});
    sd.localPosition = (m3Vec3){-11.0f, 1.5f, -10.0f};
    (void)NewBoxShape(world, floor, &sd, (m3Vec3){1.0f, 0.5f, 1.0f});
    sd.localPosition = (m3Vec3){0.0f, 0.0f, 0.0f};
    for (int32_t i = 0; i < 48; ++i)
    {
        m3BodyId body = Dynamic(world, -2.5 + 1.1 * (double)(i % 5), 0.5 + 1.05 * (double)(i / 10),
                                -1.0 + 1.1 * (double)((i / 5) % 2));
        if (i % 6 == 0)
        {
            m3Sphere ball = {{0.0f, 0.0f, 0.0f}, 0.45f};
            (void)NewSphereShape(world, body, &sd, &ball);
        }
        else if (i % 6 == 3)
        {
            m3Capsule rod = {{-0.3f, 0.0f, 0.0f}, {0.3f, 0.0f, 0.0f}, 0.25f};
            (void)NewCapsuleShape(world, body, &sd, &rod);
        }
        else
        {
            (void)NewBoxShape(world, body, &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
        }
    }
    for (int32_t i = 0; i < 4; ++i)
    {
        m3BodyDef bd = m3DefaultBodyDef();
        bd.type = m3_dynamicBody;
        bd.enableBullet = true;
        bd.position = (m3Pos3){4.0, 1.0 + 1.2 * (double)i, -1.5 + 1.0 * (double)i};
        bd.linearVelocity = (m3Vec3){200.0f, 0.0f, 0.0f};
        m3BodyId bullet = NewBody(world, &bd);
        m3Sphere ball = {{0.0f, 0.0f, 0.0f}, 0.1f};
        (void)NewSphereShape(world, bullet, &sd, &ball);
    }
    m3BodyId previous = floor;
    for (int32_t i = 0; i < 6; ++i)
    {
        m3BodyId link = Dynamic(world, 6.0 + 0.5 * (double)(i + 1), 8.0, 6.0);
        m3Sphere ball = {{0.0f, 0.0f, 0.0f}, 0.2f};
        (void)NewSphereShape(world, link, &sd, &ball);
        m3SphericalJointDef jd = m3DefaultSphericalJointDef();
        jd.bodyIdA = previous;
        jd.bodyIdB = link;
        jd.localAnchorA = i == 0 ? (m3Vec3){6.0f, 9.0f, 6.0f} : (m3Vec3){0.25f, 0.0f, 0.0f};
        jd.localAnchorB = (m3Vec3){-0.25f, 0.0f, 0.0f};
        (void)NewJoint(world, &jd);
        previous = link;
    }
    return world;
}

static bool SameId(m3ShapeId a, m3ShapeId b)
{
    return a.index1 == b.index1 && a.generation == b.generation;
}

static bool SameHit(const m3CastHit* a, const m3CastHit* b)
{
    return SameId(a->shapeId, b->shapeId) && a->point.x == b->point.x && a->point.y == b->point.y &&
           a->point.z == b->point.z && a->normal.x == b->normal.x && a->normal.y == b->normal.y &&
           a->normal.z == b->normal.z && a->fraction == b->fraction;
}

// Every query kind over a grid of points across the yard, the tied boxes
// included, answered alike by the two worlds.
static bool SameAnswers(const m3World* a, const m3World* b)
{
    m3QueryFilter filter = m3DefaultQueryFilter();
    bool same = true;
    for (int32_t i = 0; i <= k_rayGrid * k_rayGrid; ++i)
    {
        // The grid, then a point over the seam, where the closest hits tie.
        m3Pos3 top = {-12.0 + 5.0 * (double)(i % k_rayGrid), 12.0,
                      -12.0 + 5.0 * (double)(i / k_rayGrid)};
        top = i < k_rayGrid * k_rayGrid ? top : (m3Pos3){-10.0, 12.0, -10.2};
        m3Vec3 down =
            i < k_rayGrid * k_rayGrid ? (m3Vec3){0.3f, -20.0f, 0.2f} : (m3Vec3){0.0f, -20.0f, 0.0f};
        m3CastHit ha;
        m3CastHit hb;
        bool hitA = m3World_CastRayClosest(a, top, down, filter, &ha);
        bool hitB = m3World_CastRayClosest(b, top, down, filter, &hb);
        same = same && hitA == hitB && SameHit(&ha, &hb);
        hitA = m3World_CastSphereClosest(a, top, 0.3f, down, filter, &ha);
        hitB = m3World_CastSphereClosest(b, top, 0.3f, down, filter, &hb);
        same = same && hitA == hitB && SameHit(&ha, &hb);
        m3CastHit allA[k_hitCapacity];
        m3CastHit allB[k_hitCapacity];
        int32_t na = m3World_CastRayAll(a, top, down, filter, allA, k_hitCapacity);
        int32_t nb = m3World_CastRayAll(b, top, down, filter, allB, k_hitCapacity);
        same = same && na == nb;
        for (int32_t k = 0; k < na && k < k_hitCapacity && same; ++k)
        {
            same = SameHit(&allA[k], &allB[k]);
        }
        m3ShapeId idsA[k_hitCapacity];
        m3ShapeId idsB[k_hitCapacity];
        m3WorldAabb box = {{top.x - 2.5, -1.0, top.z - 2.5}, {top.x + 2.5, 6.0, top.z + 2.5}};
        na = m3World_OverlapAabb(a, box, filter, idsA, k_hitCapacity);
        nb = m3World_OverlapAabb(b, box, filter, idsB, k_hitCapacity);
        same = same && na == nb;
        for (int32_t k = 0; k < na && k < k_hitCapacity && same; ++k)
        {
            same = SameId(idsA[k], idsB[k]);
        }
        m3Pos3 low = {top.x, 1.0, top.z};
        na = m3World_OverlapSphere(a, low, 2.0f, filter, idsA, k_hitCapacity);
        nb = m3World_OverlapSphere(b, low, 2.0f, filter, idsB, k_hitCapacity);
        same = same && na == nb;
        for (int32_t k = 0; k < na && k < k_hitCapacity && same; ++k)
        {
            same = SameId(idsA[k], idsB[k]);
        }
    }
    return same;
}

static void TestTreeShapeChangesNothing(void)
{
    m3World* kept = BuildYard();
    m3World* rebuilt = BuildYard();
    m3QueryFilter filter = m3DefaultQueryFilter();
    CHECK(m3World_RebuildBroadphase(rebuilt) == m3_success, "the tree rebuilds");
    for (int32_t w = 0; w < 2; ++w)
    {
        m3World* world = w == 0 ? kept : rebuilt;
        m3CastHit tie;
        bool hit = m3World_CastRayClosest(world, (m3Pos3){-10.0, 12.0, -10.2},
                                          (m3Vec3){0.0f, -20.0f, 0.0f}, filter, &tie);
        CHECK(hit && SameId(tie.shapeId, s_seamLow), "a ray on the seam ties to the lower slot");
    }
    bool partedSteps = false;
    bool partedAnswers = false;
    for (int32_t step = 0; step < 240; ++step)
    {
        CHECK(m3World_RebuildBroadphase(rebuilt) == m3_success, "the tree rebuilds");
        CHECK(m3World_Step(kept, 1.0f / 60.0f, 4) == m3_success, "the kept world steps");
        CHECK(m3World_Step(rebuilt, 1.0f / 60.0f, 4) == m3_success, "the rebuilt world steps");
        if (m3World_Hash(kept) != m3World_Hash(rebuilt) && !partedSteps)
        {
            printf("  the steps parted at step %d\n", step);
            partedSteps = true;
        }
        if (step % 20 == 19 && !SameAnswers(kept, rebuilt) && !partedAnswers)
        {
            printf("  the answers parted at step %d\n", step);
            partedAnswers = true;
        }
    }
    m3Counters counters = m3World_GetCounters(kept);
    CHECK(counters.pairsDropped > 0, "the pile overflowed its pair table");
    CHECK(counters.awakeCount < 48, "some of the pile fell asleep, into the frozen buffer");
    CHECK(!partedSteps, "a world whose tree rebuilds every step steps to the same bits");
    CHECK(!partedAnswers, "and answers every query alike, ties included");
    CHECK(m3World_GetCounters(kept).pairsDropped == m3World_GetCounters(rebuilt).pairsDropped,
          "and drops the same pairs");
    m3DestroyWorld(rebuilt);
    m3DestroyWorld(kept);
}

enum
{
    k_crowd = 64, // one category bit a shape
    k_crowdCasts = 300
};

static uint32_t s_seed = 12345u;

static float Uniform(float lo, float hi)
{
    s_seed = s_seed * 1664525u + 1013904223u;
    return lo + (hi - lo) * (float)(s_seed >> 8) / 16777216.0f;
}

static m3Quat RandomRotation(void)
{
    m3Quat q = {Uniform(-1.0f, 1.0f), Uniform(-1.0f, 1.0f), Uniform(-1.0f, 1.0f),
                Uniform(0.1f, 1.0f)};
    float n = sqrtf(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
    return (m3Quat){q.x / n, q.y / n, q.z / n, q.w / n};
}

// Sixty-four shapes of every convex kind packed into a 6 m cube, half of
// them a grid of touching boxes whose faces and seams tie, each in its own
// category, so a filter can see one at a time.
static m3World* BuildCrowd(void)
{
    m3WorldDef def = YardDef();
    m3World* world = NewWorld(&def);
    static const m3Vec3 corners[8] = {{-0.3f, -0.2f, -0.25f}, {0.3f, -0.2f, -0.25f},
                                      {0.0f, 0.35f, -0.25f},  {0.0f, 0.0f, 0.4f},
                                      {-0.2f, 0.1f, 0.2f},    {0.25f, -0.15f, 0.15f},
                                      {0.1f, 0.3f, 0.1f},     {-0.1f, -0.3f, 0.0f}};
    for (int32_t i = 0; i < k_crowd; ++i)
    {
        m3BodyDef bd = m3DefaultBodyDef();
        bd.type = i % 3 == 0 ? m3_dynamicBody : m3_staticBody;
        bd.gravityScale = 0.0f;
        m3ShapeDef sd = m3DefaultShapeDef();
        sd.categoryBits = 1ull << i;
        if (i < k_crowd / 2)
        {
            bd.position = (m3Pos3){-1.5 + (double)(i % 4), -1.5 + (double)((i / 4) % 4),
                                   -0.5 + (double)(i / 16)};
            m3BodyId body = NewBody(world, &bd);
            (void)NewBoxShape(world, body, &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
            continue;
        }
        bd.position = (m3Pos3){(double)Uniform(-3.0f, 3.0f), (double)Uniform(-3.0f, 3.0f),
                               (double)Uniform(1.5f, 3.0f)};
        bd.rotation = RandomRotation();
        m3BodyId body = NewBody(world, &bd);
        if (i % 4 == 0)
        {
            m3Sphere ball = {{0.0f, 0.0f, 0.0f}, Uniform(0.1f, 0.5f)};
            (void)NewSphereShape(world, body, &sd, &ball);
        }
        else if (i % 4 == 1)
        {
            m3Capsule rod = {{-0.3f, 0.0f, 0.0f}, {0.3f, 0.0f, 0.0f}, Uniform(0.05f, 0.3f)};
            (void)NewCapsuleShape(world, body, &sd, &rod);
        }
        else if (i % 4 == 2)
        {
            (void)NewHullShape(world, body, &sd, corners, 8);
        }
        else
        {
            (void)NewBoxShape(world, body, &sd,
                              (m3Vec3){Uniform(0.05f, 0.6f), Uniform(0.05f, 0.6f), 0.1f});
        }
    }
    return world;
}

// One cast of the kind given: a sphere, a turned box, a capsule or a ray.
static bool CastOne(const m3World* world, int32_t kind, m3Pos3 from, m3Vec3 along, float size,
                    m3Quat turn, m3QueryFilter filter, m3CastHit* hit)
{
    if (kind == 0)
    {
        return m3World_CastSphereClosest(world, from, size, along, filter, hit);
    }
    if (kind == 1)
    {
        return m3World_CastBoxClosest(world, from, (m3Vec3){size, 0.5f * size, 0.25f}, turn, along,
                                      filter, hit);
    }
    if (kind == 2)
    {
        return m3World_CastRayClosest(world, from, along, filter, hit);
    }
    return m3World_CastCapsuleClosest(world, from, (m3Vec3){0.0f, -size, 0.0f},
                                      (m3Vec3){0.0f, size, 0.0f}, 0.5f * size, along, filter, hit);
}

// Every closest cast across the crowd answers as the closest of the
// casts that see one shape each: the lowest fraction, ties to the lower
// shape, bit for bit. Half run along the grid's axes through its faces
// and seams, where hits tie.
static void TestClosestCastsSkipOnlyWhatCannotWin(void)
{
    m3World* world = BuildCrowd();
    m3QueryFilter all = m3DefaultQueryFilter();
    int32_t mismatches = 0;
    int32_t hits = 0;
    int32_t ties = 0;
    for (int32_t c = 0; c < k_crowdCasts; ++c)
    {
        int32_t kind = (c / 2) % 4;
        float size = Uniform(0.05f, 0.4f);
        m3Quat turn = RandomRotation();
        m3Pos3 from;
        m3Vec3 along;
        if (c % 2 == 0)
        {
            from = (m3Pos3){(double)Uniform(-5.0f, 5.0f), (double)Uniform(-5.0f, 5.0f), 8.0};
            along = (m3Vec3){Uniform(-6.0f, 6.0f), Uniform(-6.0f, 6.0f), Uniform(-16.0f, -6.0f)};
        }
        else
        {
            // Down a grid line or a seam between two columns.
            from = (m3Pos3){-2.0 + 0.5 * (double)(c % 9), -2.0 + 0.5 * (double)((c / 9) % 9), 6.0};
            along = (m3Vec3){0.0f, 0.0f, -12.0f};
        }
        m3CastHit full;
        bool hit = CastOne(world, kind, from, along, size, turn, all, &full);
        m3CastHit best;
        memset(&best, 0, sizeof(best));
        bool bestHit = false;
        int32_t bestShape = -1;
        int32_t bestTies = 0;
        for (int32_t i = 0; i < k_crowd; ++i)
        {
            m3QueryFilter one = {all.categoryBits, 1ull << i};
            m3CastHit single;
            if (!CastOne(world, kind, from, along, size, turn, one, &single))
            {
                continue;
            }
            if (bestHit && single.fraction == best.fraction)
            {
                ++bestTies;
            }
            if (!bestHit || single.fraction < best.fraction)
            {
                best = single;
                bestHit = true;
                bestShape = i;
                bestTies = 0;
            }
        }
        hits += bestHit ? 1 : 0;
        ties += bestTies > 0 ? 1 : 0;
        bool same = hit == bestHit && (!hit || (SameHit(&full, &best) && bestShape >= 0));
        if (!same && mismatches++ == 0)
        {
            printf("  cast %d (kind %d) parts from the shapes one at a time\n", c, kind);
        }
    }
    printf("  %d of %d casts hit, %d of them on a tie\n", hits, k_crowdCasts, ties);
    CHECK(hits > k_crowdCasts / 2 && ties > 10, "the casts hit the crowd, many on ties");
    CHECK(mismatches == 0, "a closest cast answers as the closest of every shape's own cast");
    m3DestroyWorld(world);
}

// A skinless cast past a sphere onto a box 18 km wide, turned about the
// vertical. The sphere's leaf is met first and gives the best hit so far;
// the box's own face lies up to 8 mm above that hit, so the box is hit
// first and must not be skipped. Its corners lie 13 km out, where a float
// rounds by a millimetre, and a skinless cast has 3.75 mm of margin.
static void TestClosestCastsReachAWideTurnedBox(void)
{
    int32_t mismatches = 0;
    int32_t boxWins = 0;
    for (int32_t round = 0; round < 8; ++round)
    {
        m3WorldDef def = YardDef();
        m3World* world = NewWorld(&def);
        m3BodyDef bd = m3DefaultBodyDef();
        float yaw = Uniform(0.1f, 1.4f);
        bd.rotation = (m3Quat){0.0f, sinf(0.5f * yaw), 0.0f, cosf(0.5f * yaw)};
        m3BodyId slab = NewBody(world, &bd);
        m3ShapeDef sd = m3DefaultShapeDef();
        sd.categoryBits = 1ull;
        (void)NewBoxShape(world, slab, &sd, (m3Vec3){9000.0f, 1.0f, 9000.0f});
        m3Pos3 from[k_crowd];
        for (int32_t i = 1; i < k_crowd; ++i)
        {
            // A sphere whose rim, 0.27 to 0.299 m off the cast's line,
            // meets the line up to 8 mm below the box's face at 1 m.
            float side = Uniform(0.27f, 0.299f);
            float rim = sqrtf(0.09f - side * side);
            double x = (double)Uniform(-6000.0f, 6000.0f);
            double z = (double)Uniform(-6000.0f, 6000.0f);
            bd.rotation = m3MakeIdentityQuat();
            bd.position = (m3Pos3){x, 1.0 - (double)Uniform(0.0f, 0.008f) - (double)rim, z};
            m3BodyId body = NewBody(world, &bd);
            sd.categoryBits = 1ull << i;
            m3Sphere ball = {{0.0f, 0.0f, 0.0f}, 0.3f};
            (void)NewSphereShape(world, body, &sd, &ball);
            from[i] = (m3Pos3){x + (double)side, 2.0, z};
        }
        CHECK(m3World_Step(world, 1.0f / 60.0f, 4) == m3_success, "the wide yard steps");
        m3QueryFilter all = m3DefaultQueryFilter();
        m3Vec3 half = {0.004f, 0.004f, 0.004f};
        m3Vec3 down = {0.0f, -2.0f, 0.0f};
        for (int32_t i = 1; i < k_crowd; ++i)
        {
            m3CastHit full;
            m3CastHit onBox;
            m3CastHit onBall;
            m3QueryFilter boxOnly = {all.categoryBits, 1ull};
            m3QueryFilter ballOnly = {all.categoryBits, 1ull << i};
            bool hit = m3World_CastBoxClosest(world, from[i], half, m3MakeIdentityQuat(), down, all,
                                              &full);
            bool hitBox = m3World_CastBoxClosest(world, from[i], half, m3MakeIdentityQuat(), down,
                                                 boxOnly, &onBox);
            bool hitBall = m3World_CastBoxClosest(world, from[i], half, m3MakeIdentityQuat(), down,
                                                  ballOnly, &onBall);
            // Ties go to the box, the lower shape.
            bool box = hitBox && (!hitBall || onBox.fraction <= onBall.fraction);
            const m3CastHit* expect = box ? &onBox : &onBall;
            boxWins += box ? 1 : 0;
            bool same = hit == (hitBox || hitBall) && (!hit || SameHit(&full, expect));
            if (!same && mismatches++ == 0)
            {
                printf("  round %d, cast %d: the closest cast skips the box it meets %.3g m"
                       " sooner\n",
                       round, i, 2.0 * (double)(onBall.fraction - onBox.fraction));
            }
        }
        m3DestroyWorld(world);
    }
    printf("  the wide box is the closest hit in %d casts\n", boxWins);
    CHECK(boxWins > 100, "the wide box is often met first");
    CHECK(mismatches == 0, "a closest cast never skips a wide turned box it meets first");
}

static unsigned char* TakeSnapshot(const m3World* world, int64_t* sizeOut)
{
    int64_t size = SnapshotBytes(world);
    unsigned char* bytes = (unsigned char*)malloc((size_t)size);
    CHECK(bytes != NULL && Snapshot(world, bytes, size) == size, "the world snapshots");
    *sizeOut = size;
    return bytes;
}

// Moves every dynamic body a little: each leaf leaves its fat box, so the
// tree's wear passes its leaf count on the next step and it rebuilds.
static void ShoveAll(m3World* world)
{
    m3BodyId bodies[128];
    int32_t count = m3World_GetBodies(world, bodies, 128);
    for (int32_t i = 0; i < count && i < 128; ++i)
    {
        if (m3Body_GetType(world, bodies[i]) == m3_dynamicBody)
        {
            m3Pos3 p = m3Body_GetPosition(world, bodies[i]);
            m3Body_SetTransform(world, bodies[i], (m3Pos3){p.x, p.y + 0.5, p.z + 0.5},
                                m3Body_GetRotation(world, bodies[i]));
        }
    }
}

// Whether two worlds write the same snapshot bytes, their trees included.
static bool SameBytes(const m3World* a, const m3World* b)
{
    int64_t sizeA = 0;
    int64_t sizeB = 0;
    unsigned char* bytesA = TakeSnapshot(a, &sizeA);
    unsigned char* bytesB = TakeSnapshot(b, &sizeB);
    bool same = sizeA == sizeB && memcmp(bytesA, bytesB, (size_t)sizeA) == 0;
    free(bytesB);
    free(bytesA);
    return same;
}

static void TestRestoreRebuildsOnTheSameStep(void)
{
    m3World* original = BuildYard();
    for (int32_t step = 0; step < 30; ++step)
    {
        (void)m3World_Step(original, 1.0f / 60.0f, 4);
    }
    int64_t size = 0;
    unsigned char* bytes = TakeSnapshot(original, &size);
    m3World* restored = BuildYard(); // a fresh tree, worn by every insertion
    CHECK(Restore(restored, bytes, size), "the twin restores");
    free(bytes);
    // The falling pile wears the tree as it goes, and both rebuild when
    // the original's wear says, not the fresh tree's.
    bool same = true;
    for (int32_t step = 0; step < 20; ++step)
    {
        (void)m3World_Step(original, 1.0f / 60.0f, 4);
        (void)m3World_Step(restored, 1.0f / 60.0f, 4);
        same = same && SameBytes(original, restored);
    }
    CHECK(same, "a restored world rebuilds its tree on the steps the original does");
    // Every leaf leaves its box: the next step rebuilds in both.
    ShoveAll(original);
    ShoveAll(restored);
    for (int32_t step = 0; step < 3; ++step)
    {
        (void)m3World_Step(original, 1.0f / 60.0f, 4);
        (void)m3World_Step(restored, 1.0f / 60.0f, 4);
        same = same && SameBytes(original, restored);
    }
    CHECK(same, "and across a rebuild every leaf forces");
    m3DestroyWorld(restored);
    m3DestroyWorld(original);
}

int main(void)
{
    TestTreeShapeChangesNothing();
    TestClosestCastsSkipOnlyWhatCannotWin();
    TestClosestCastsReachAWideTurnedBox();
    TestRestoreRebuildsOnTheSameStep();
    if (s_failures == 0)
    {
        printf("test_tree_shape: all checks passed\n");
    }
    return s_failures == 0 ? 0 : 1;
}
