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
// queries. And the tree's wear is state: a world restored before a
// rebuild rebuilds on the same step as the one it was taken of, so the
// two write the same snapshot bytes after it.

#include "helpers.h"
#include "test_harness.h"

#include "maul3d/body.h"
#include "maul3d/joint.h"
#include "maul3d/shape.h"
#include "maul3d/world.h"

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

static unsigned char* TakeSnapshot(const m3World* world, int64_t* sizeOut)
{
    int64_t size = m3World_GetSnapshotSize(world);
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
    TestRestoreRebuildsOnTheSameStep();
    if (s_failures == 0)
    {
        printf("test_tree_shape: all checks passed\n");
    }
    return s_failures == 0 ? 0 : 1;
}
