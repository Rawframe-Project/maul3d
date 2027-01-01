// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// World gate: lifecycle, def-cookie validation, body identity (FIFO
// recycling, generation staleness, world pinning), and the loud
// failure paths. Black box: public headers only.

// White box: pair inspection reads world internals directly.
#include "broad_phase.h"
#include "helpers.h"
#include "integrate.h"
#include "solver_math.h"
#include "test_harness.h"
#include "world.h"
#include "world_internal.h"

#include "maul3d/shape.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void TestWorldLifecycle(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    m3World* world = NewWorld(&def);
    CHECK(world != NULL, "world creation");

    m3WorldDef bad;
    memset(&bad, 0, sizeof(bad));
    CHECK(NewWorld(&bad) == NULL, "a zeroed def is rejected loudly");

    // Worlds are independent: a second one lives beside the first.
    m3World* again = NewWorld(&def);
    CHECK(again != NULL && again != world, "a second world creates");
    m3DestroyWorld(world);
    m3DestroyWorld(again);
}

static void TestBodies(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 4;
    m3World* world = NewWorld(&def);

    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){1.0, 2.0, 3.0};
    bd.linearVelocity = (m3Vec3){0.5f, 0.0f, -0.5f};
    bd.userData = 77;
    m3BodyId a = NewBody(world, &bd);
    CHECK(m3Body_IsValid(world, a), "body creation");

    m3Pos3 p = m3Body_GetPosition(world, a);
    CHECK(p.x == 1.0 && p.y == 2.0 && p.z == 3.0, "position round-trips through the def");
    m3Vec3 v = m3Body_GetLinearVelocity(world, a);
    CHECK(v.x == 0.5f && v.z == -0.5f, "velocity round-trips");
    CHECK(m3Body_GetUserData(world, a) == 77, "user data is carried verbatim");
    CHECK(m3Body_GetType(world, a) == m3_dynamicBody, "type reads back");
    m3Quat q = m3Body_GetRotation(world, a);
    CHECK(q.w == 1.0f, "default rotation is identity");

    // Journaled setters mutate.
    m3Body_SetLinearVelocity(world, a, (m3Vec3){9.0f, 0.0f, 0.0f});
    CHECK(m3Body_GetLinearVelocity(world, a).x == 9.0f, "setter applies");

    // Destroy: the id goes stale, the slot recycles FIFO.
    m3BodyId b = NewBody(world, &bd);
    DestroyBody(world, a);
    CHECK(!m3Body_IsValid(world, a), "a destroyed body id goes stale");
    CHECK(m3Body_IsValid(world, b), "other bodies are untouched");
    m3BodyId c = NewBody(world, &bd);
    CHECK(c.index1 == a.index1 && c.generation != a.generation,
          "the slot recycles with a fresh generation");
    CHECK(!m3Body_IsValid(world, a), "the stale id still fails after recycling");

    // Capacity exhaustion returns the null id, never a hidden growth.
    m3BodyDef sd = m3DefaultBodyDef();
    NewBody(world, &sd);
    NewBody(world, &sd);
    m3BodyId overflow = NewBody(world, &sd);
    CHECK(overflow.index1 == 0, "an exhausted pool returns the null id");

    m3DestroyWorld(world);
}

static void TestTwoWorldsIsolation(void)
{
    // Two worlds hand out ids independently, and destroying one leaves
    // the other's bodies as they were.
    m3WorldDef def = m3DefaultWorldDef();
    m3World* w1 = NewWorld(&def);
    m3World* w2 = NewWorld(&def);
    m3BodyDef bd = m3DefaultBodyDef();
    m3BodyId b1 = NewBody(w1, &bd);
    m3BodyId b2 = NewBody(w2, &bd);
    CHECK(b1.index1 == b2.index1 && b1.generation == b2.generation,
          "each world numbers its own bodies");
    CHECK(m3Body_IsValid(w1, b1) && m3Body_IsValid(w2, b2), "both bodies are live");
    m3DestroyWorld(w1);
    CHECK(m3Body_IsValid(w2, b2), "destroying one world spares the other");
    m3DestroyWorld(w2);
}

static void TestSnapshot(void)
{
    // The day-one rule: if the empty world cannot snapshot and restore
    // byte-identically, the architecture is already wrong.
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 8;
    m3World* world = NewWorld(&def);

    int64_t size = SnapshotBytes(world);
    CHECK(size > 0, "the empty world has a snapshot size");
    int64_t room = m3World_GetSnapshotSize(world); // holds what is created below as well
    void* snapA = malloc((size_t)room);
    void* snapB = malloc((size_t)room);
    CHECK(Snapshot(world, snapA, size) == size, "empty world snapshots");
    CHECK(Restore(world, snapA, size), "empty world restores into itself");
    CHECK(Snapshot(world, snapB, size) == size, "re-snapshot");
    CHECK(memcmp(snapA, snapB, (size_t)size) == 0, "restore then snapshot is byte-identical");

    // Populate, snapshot, mutate, restore: the mutation must vanish
    // completely, hash and bytes both.
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){0.0, 3.0, 0.0};
    m3BodyId a = NewBody(world, &bd);
    m3BodyId doomed = NewBody(world, &bd);
    uint64_t hashBefore = m3World_Hash(world);
    size = SnapshotBytes(world);
    CHECK(size <= room && Snapshot(world, snapA, room) == size, "populated snapshot");

    m3Body_SetLinearVelocity(world, a, (m3Vec3){5.0f, 0.0f, 0.0f});
    DestroyBody(world, doomed);
    m3BodyId intruder = NewBody(world, &bd); // reuses doomed's slot
    uint64_t hashMutated = m3World_Hash(world);
    CHECK(hashMutated != hashBefore, "mutations move the hash");
    CHECK(m3Body_IsValid(world, intruder), "the intruder is live before the rollback");

    CHECK(Restore(world, snapA, size), "restore rolls the world back");
    CHECK(m3World_Hash(world) == hashBefore, "the hash returns to the snapshot value");
    CHECK(Snapshot(world, snapB, size) == size, "post-restore snapshot");
    CHECK(memcmp(snapA, snapB, (size_t)size) == 0, "the bytes return too");
    CHECK(m3Body_IsValid(world, doomed), "the destroyed body lives again after rollback");
    CHECK(!m3Body_IsValid(world, intruder), "the post-snapshot body is stale after rollback");
    CHECK(m3Body_GetLinearVelocity(world, a).x == 0.0f, "the setter is rolled back");

    // The mini rollback-determinism proof: rerun the SAME mutations
    // and the timeline repeats exactly, minted id and hash included.
    m3Body_SetLinearVelocity(world, a, (m3Vec3){5.0f, 0.0f, 0.0f});
    DestroyBody(world, doomed);
    m3BodyId reMinted = NewBody(world, &bd);
    CHECK(reMinted.index1 == intruder.index1 && reMinted.generation == intruder.generation,
          "rerunning the ops after rollback repeats the minted id");
    CHECK(m3World_Hash(world) == hashMutated, "and repeats the hash bit for bit");

    // Refusals are loud and total: corrupt config, corrupt magic,
    // truncated size, and a foreign capacity all fail without touching
    // the world.
    uint64_t untouched = m3World_Hash(world);
    uint8_t* corrupt = (uint8_t*)snapA;
    corrupt[8] ^= 0xFF; // configHash byte
    CHECK(!Restore(world, corrupt, size), "a corrupted config hash is refused");
    corrupt[8] ^= 0xFF;
    corrupt[0] ^= 0xFF; // magic byte
    CHECK(!Restore(world, corrupt, size), "a corrupted magic is refused");
    corrupt[0] ^= 0xFF;
    CHECK(!Restore(world, corrupt, size - 4), "a truncated snapshot is refused");
    m3WorldDef other = m3DefaultWorldDef();
    other.bodyCapacity = 16;
    m3World* foreign = NewWorld(&other);
    CHECK(!Restore(foreign, snapA, size), "a foreign capacity is refused");
    CHECK(m3World_Hash(world) == untouched, "refused restores never touch the world");

    free(snapA);
    free(snapB);
    m3DestroyWorld(foreign);
    m3DestroyWorld(world);
}

static void TestShapes(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 8;
    def.shapeCapacity = 8;
    m3World* world = NewWorld(&def);

    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    m3BodyId body = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.density = 2.0f;

    // Analytic sphere mass: r = 0.5, density 2 -> m = 2 * 4/3 pi / 8.
    m3Sphere ball = {{0.0f, 0.0f, 0.0f}, 0.5f};
    m3ShapeId s = NewSphereShape(world, body, &sd, &ball);
    CHECK(m3Shape_IsValid(world, s), "sphere created");
    m3World* w = world;
    float expectedMass = 2.0f * (4.0f / 3.0f) * M3_PI * 0.125f;
    float gotMass = 1.0f / w->bodies.invMass[body.index1 - 1];
    CHECK(gotMass > expectedMass - 1.0e-4f && gotMass < expectedMass + 1.0e-4f,
          "sphere mass is analytic");
    float expectedI = 0.4f * expectedMass * 0.25f;
    float gotI = 1.0f / w->bodies.invInertiaLocal[body.index1 - 1].cx.x;
    CHECK(gotI > expectedI - 1.0e-4f && gotI < expectedI + 1.0e-4f, "sphere inertia is analytic");
    m3Mat3 tensor = w->bodies.invInertiaLocal[body.index1 - 1];
    CHECK(tensor.cy.x == 0.0f && tensor.cz.x == 0.0f && tensor.cz.y == 0.0f,
          "a centered sphere's tensor is diagonal");

    // Loud refusals: plane on a dynamic body, off-origin dynamic
    // sphere, zero radius.
    m3Plane floor = {{0.0f, 1.0f, 0.0f}, 0.0f};
    CHECK(!m3Shape_IsValid(world, NewPlaneShape(world, body, &sd, &floor)),
          "a plane on a dynamic body is refused");
    // The 2a refusal flips into a feature. An offset sphere on
    // its own body puts the COM at the offset and keeps the tensor at
    // the centroid value (no parallel-axis term about the COM itself).
    m3BodyDef od = m3DefaultBodyDef();
    od.type = m3_dynamicBody;
    m3BodyId offsetBody = NewBody(world, &od);
    m3Sphere offset = {{1.0f, 0.0f, 0.0f}, 0.5f};
    CHECK(m3Shape_IsValid(world, NewSphereShape(world, offsetBody, &sd, &offset)),
          "an off-origin dynamic sphere is exact under the tensor");
    m3Vec3 lc = w->bodies.localCenters[offsetBody.index1 - 1];
    CHECK(lc.x == 1.0f && lc.y == 0.0f && lc.z == 0.0f, "the COM sits at the sphere center");
    float gotOffsetI = 1.0f / w->bodies.invInertiaLocal[offsetBody.index1 - 1].cx.x;
    CHECK(gotOffsetI > expectedI - 1.0e-4f && gotOffsetI < expectedI + 1.0e-4f,
          "inertia about the COM is the centroid value");
    DestroyBody(world, offsetBody);

    // Two spheres at plus and minus x: COM at the origin, and the
    // parallel axis theorem shows up in yy and zz but not xx.
    m3BodyDef td = m3DefaultBodyDef();
    td.type = m3_dynamicBody;
    m3BodyId twin = NewBody(world, &td);
    m3Sphere left = {{-1.0f, 0.0f, 0.0f}, 0.5f};
    m3Sphere right = {{1.0f, 0.0f, 0.0f}, 0.5f};
    CHECK(m3Shape_IsValid(world, NewSphereShape(world, twin, &sd, &left)) &&
              m3Shape_IsValid(world, NewSphereShape(world, twin, &sd, &right)),
          "the twin-sphere body builds");
    m3Vec3 tlc = w->bodies.localCenters[twin.index1 - 1];
    CHECK(tlc.x == 0.0f && tlc.y == 0.0f && tlc.z == 0.0f, "symmetric twins center the COM");
    float ixx = 1.0f / w->bodies.invInertiaLocal[twin.index1 - 1].cx.x;
    float iyy = 1.0f / w->bodies.invInertiaLocal[twin.index1 - 1].cy.y;
    float exx = 2.0f * expectedI;
    float eyy = 2.0f * (expectedI + expectedMass * 1.0f);
    CHECK(ixx > exx - 1.0e-3f && ixx < exx + 1.0e-3f, "xx skips the parallel axis term");
    CHECK(iyy > eyy - 1.0e-3f && iyy < eyy + 1.0e-3f, "yy carries the parallel axis term");
    DestroyBody(world, twin);
    m3Sphere flat = {{0.0f, 0.0f, 0.0f}, 0.0f};
    CHECK(!m3Shape_IsValid(world, NewSphereShape(world, body, &sd, &flat)),
          "zero radius is refused");

    // Boxes: analytic mass (8 rho hx hy hz) and inertia
    // (m/3 (hy^2+hz^2) on xx), plus intern dedupe and refcounts.
    m3BodyDef xd = m3DefaultBodyDef();
    xd.type = m3_dynamicBody;
    m3BodyId boxBody = NewBody(world, &xd);
    m3ShapeDef xs = m3DefaultShapeDef();
    xs.density = 2.0f;
    m3ShapeId box1 = NewBoxShape(world, boxBody, &xs, (m3Vec3){0.5f, 0.25f, 1.0f});
    CHECK(m3Shape_IsValid(world, box1), "box created");
    float bm = 2.0f * 8.0f * 0.5f * 0.25f * 1.0f;
    float gotBm = 1.0f / w->bodies.invMass[boxBody.index1 - 1];
    CHECK(gotBm > bm - 1.0e-4f && gotBm < bm + 1.0e-4f, "box mass is analytic");
    float bIxx = (bm / 3.0f) * (0.25f * 0.25f + 1.0f * 1.0f);
    float gotBIxx = 1.0f / w->bodies.invInertiaLocal[boxBody.index1 - 1].cx.x;
    CHECK(gotBIxx > bIxx - 1.0e-3f && gotBIxx < bIxx + 1.0e-3f, "box inertia is analytic");
    CHECK(!m3Shape_IsValid(world, NewBoxShape(world, boxBody, &xs, (m3Vec3){0.0f, 1.0f, 1.0f})),
          "a degenerate box extent is refused");

    // Identical boxes intern to ONE hull slot; a different box gets
    // its own; releasing the twin frees nothing until both die.
    m3BodyId boxBody2 = NewBody(world, &xd);
    NewBoxShape(world, boxBody2, &xs, (m3Vec3){0.5f, 0.25f, 1.0f});
    int32_t slot1 = w->shapes.shapeHullIndex[box1.index1 - 1];
    CHECK(w->hulls.hullRefCounts[slot1] == 2, "identical boxes share one interned hull");
    m3BodyId boxBody3 = NewBody(world, &xd);
    NewBoxShape(world, boxBody3, &xs, (m3Vec3){0.3f, 0.3f, 0.3f});
    CHECK(w->hulls.hullPool.maxIndex == 2, "a different box interns a second hull");
    DestroyBody(world, boxBody2);
    CHECK(w->hulls.hullRefCounts[slot1] == 1, "releasing the twin decrements the refcount");
    DestroyBody(world, boxBody3);
    DestroyBody(world, boxBody);
    CHECK(w->hulls.hullPool.freeCount == 2, "dead hulls return to the pool");

    // The cascade: a body takes its shapes with it.
    DestroyBody(world, body);
    CHECK(!m3Shape_IsValid(world, s), "shapes die with their body");

    m3DestroyWorld(world);
}

static void TestPairs(void)
{
    // A static plane and three dynamic spheres: A and B overlap, C is
    // far away. The scan must produce exactly the plane pairs plus
    // (A, B), in canonical ascending key order, and the pairs must
    // survive a snapshot round-trip.
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 8;
    def.shapeCapacity = 8;
    m3World* world = NewWorld(&def);
    m3World* w = world;

    m3BodyDef ground = m3DefaultBodyDef();
    m3BodyId groundBody = NewBody(world, &ground);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3Plane floor = {{0.0f, 1.0f, 0.0f}, 0.0f};
    NewPlaneShape(world, groundBody, &sd, &floor); // shape 0

    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    m3Sphere ball = {{0.0f, 0.0f, 0.0f}, 0.5f};
    bd.position = (m3Pos3){0.0, 1.0, 0.0};
    NewSphereShape(world, NewBody(world, &bd), &sd, &ball); // shape 1 (A)
    bd.position = (m3Pos3){0.6, 1.0, 0.0};
    NewSphereShape(world, NewBody(world, &bd), &sd, &ball); // shape 2 (B), overlaps A
    bd.position = (m3Pos3){100.0, 1.0, 0.0};
    NewSphereShape(world, NewBody(world, &bd), &sd, &ball); // shape 3 (C), far

    CHECK(m3UpdatePairs(w, 1.0f / 60.0f), "the pairs are found");
    CHECK(w->contacts.pairCount == 4, "plane pairs with every sphere, plus the A-B overlap");
    uint64_t expected[4] = {
        ((uint64_t)0 << 32) | 1u,
        ((uint64_t)0 << 32) | 2u,
        ((uint64_t)0 << 32) | 3u,
        ((uint64_t)1 << 32) | 2u,
    };
    CHECK(memcmp(w->contacts.pairKeys, expected, sizeof(expected)) == 0,
          "pair keys are exact and canonically ordered");

    // Snapshot round-trip carries the pairs (v2 format).
    int64_t size = SnapshotBytes(world);
    void* snap = malloc((size_t)size);
    CHECK(Snapshot(world, snap, size) == size, "v2 snapshot");
    w->contacts.pairCount = 0;
    memset(w->contacts.pairKeys, 0, sizeof(expected));
    CHECK(Restore(world, snap, size), "v2 restore");
    CHECK(w->contacts.pairCount == 4 &&
              memcmp(w->contacts.pairKeys, expected, sizeof(expected)) == 0,
          "pairs survive the round-trip");
    free(snap);
    m3DestroyWorld(world);
}

static uint32_t s_refState = 0x51ED270Bu;
static uint32_t RefNext(void)
{
    s_refState += 0x9E3779B9u;
    uint32_t z = s_refState;
    z = (z ^ (z >> 16)) * 0x85EBCA6Bu;
    z = (z ^ (z >> 13)) * 0xC2B2AE35u;
    return z ^ (z >> 16);
}
static double RefRange(double lo, double hi)
{
    return lo + (hi - lo) * ((double)(RefNext() >> 8) * (1.0 / 16777216.0));
}

// The tree-backed pair scan against the brute-force referee.
static void CheckReferee(m3World* w)
{
    uint64_t refKeys[512];
    m3UpdatePairsBruteForce(w);
    int32_t refCount = w->contacts.pairCount;
    memcpy(refKeys, w->contacts.pairKeys, (size_t)refCount * sizeof(uint64_t));
    CHECK(m3UpdatePairs(w, 1.0f / 60.0f), "the pairs are found");
    CHECK(w->contacts.pairCount == refCount, "tree and referee agree on the count");
    CHECK(memcmp(w->contacts.pairKeys, refKeys, (size_t)refCount * sizeof(uint64_t)) == 0,
          "tree and referee agree on every key");
}

static void TestTreeReferee(void)
{
    // The module-contract gate: the tree-backed pair scan must produce
    // the IDENTICAL list the brute-force referee produces, on a dense
    // random scene, after motion, and after destruction.
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 64;
    def.shapeCapacity = 64;
    m3World* world = NewWorld(&def);
    m3World* w = world;

    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &gd);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3Plane floor = {{0.0f, 1.0f, 0.0f}, 0.0f};
    NewPlaneShape(world, ground, &sd, &floor);

    m3BodyId bodies[40];
    for (int32_t i = 0; i < 40; ++i)
    {
        m3BodyDef bd = m3DefaultBodyDef();
        bd.type = m3_dynamicBody;
        bd.position = (m3Pos3){RefRange(-6.0, 6.0), RefRange(0.5, 6.0), RefRange(-6.0, 6.0)};
        bd.linearVelocity = (m3Vec3){(float)RefRange(-3.0, 3.0), 0.0f, (float)RefRange(-3.0, 3.0)};
        bodies[i] = NewBody(world, &bd);
        if ((i & 3) == 3)
        {
            NewBoxShape(world, bodies[i], &sd,
                        (m3Vec3){(float)RefRange(0.2, 0.7), (float)RefRange(0.2, 0.7),
                                 (float)RefRange(0.2, 0.7)});
        }
        else
        {
            m3Sphere ball = {{0.0f, 0.0f, 0.0f}, (float)RefRange(0.2, 0.9)};
            NewSphereShape(world, bodies[i], &sd, &ball);
        }
    }

    // Two overlapping static boxes: no pair while both are static, a
    // pair the moment one turns dynamic.
    m3BodyId walls[2];
    for (int32_t i = 0; i < 2; ++i)
    {
        m3BodyDef bd = m3DefaultBodyDef();
        bd.position = (m3Pos3){8.0 + 0.5 * i, 1.0, 8.0};
        walls[i] = NewBody(world, &bd);
        NewBoxShape(world, walls[i], &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
    }

    for (int32_t round = 0; round < 7; ++round)
    {
        CheckReferee(w);

        if (round == 1)
        {
            for (int32_t i = 0; i < 10; ++i)
            {
                DestroyBody(world, bodies[i]); // cascades shapes, removes proxies
            }
        }
        if (round == 2)
        {
            CHECK(m3Body_SetType(world, walls[1], m3_dynamicBody) == m3_success,
                  "a wall turns dynamic");
        }
        if (round == 3)
        {
            m3Body_SetTransform(world, bodies[20], (m3Pos3){8.0, 2.0, 8.0}, (m3Quat){0, 0, 0, 1});
        }
        if (round == 4)
        {
            m3BodyDef bd = m3DefaultBodyDef();
            bd.type = m3_dynamicBody;
            bd.position = (m3Pos3){7.5, 1.0, 8.0};
            m3Sphere ball = {{0.0f, 0.0f, 0.0f}, 0.5f};
            NewSphereShape(world, NewBody(world, &bd), &sd, &ball);
        }
        CheckReferee(w);                            // the change alone, before any motion hides it
        (void)m3World_Step(world, 1.0f / 60.0f, 4); // real motion between rounds
    }

    m3DestroyWorld(world);
}

// A scene for every contact row: box stacks (four points), capsules
// (two), rolling spheres (one), a bouncing ball, a conveyor mesh, a
// kinematic paddle, and a slab carrying enough boxes that its contacts
// overflow the colors.
static m3World* BuildLaneScene(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 128;
    def.shapeCapacity = 128;
    m3World* world = NewWorld(&def);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &gd);
    m3Plane floor = {{0.0f, 1.0f, 0.0f}, 0.0f};
    NewPlaneShape(world, ground, &sd, &floor);

    m3Vec3 belt[4] = {
        {6.0f, 0.1f, -2.0f}, {10.0f, 0.1f, -2.0f}, {10.0f, 0.1f, 2.0f}, {6.0f, 0.1f, 2.0f}};
    uint16_t tris[6] = {0, 2, 1, 0, 3, 2};
    m3ShapeId mesh = NewMeshShape(world, ground, &sd, belt, 4, tris, 2);
    m3MeshSurfaceMaterial moving = {0.8f, 0.0f, 0.0f, {1.5f, 0.0f, 0.5f}};
    uint8_t groups[2] = {0, 0};
    m3MeshShape_SetMaterials(world, mesh, &moving, 1, groups);

    for (int32_t i = 0; i < 40; ++i)
    {
        m3BodyDef bd = m3DefaultBodyDef();
        bd.type = m3_dynamicBody;
        bd.position = (m3Pos3){-6.0 + 0.9 * (i % 8), 0.5 + 1.1 * (i / 8), -3.0 + 0.3 * (i % 3)};
        bd.angularVelocity = (m3Vec3){0.3f * (float)(i % 5), 0.0f, 0.2f};
        m3BodyId body = NewBody(world, &bd);
        sd.friction = 0.2f + 0.1f * (float)(i % 6);
        sd.restitution = i % 7 == 0 ? 0.7f : 0.0f;
        sd.rollingResistance = i % 3 == 0 ? 0.05f : 0.0f;
        if (i % 4 == 0)
        {
            m3Sphere ball = {{0.0f, 0.0f, 0.0f}, 0.4f};
            NewSphereShape(world, body, &sd, &ball);
        }
        else if (i % 4 == 1)
        {
            m3Capsule cap = {{-0.3f, 0.0f, 0.0f}, {0.3f, 0.0f, 0.0f}, 0.25f};
            NewCapsuleShape(world, body, &sd, &cap);
        }
        else
        {
            NewBoxShape(world, body, &sd, (m3Vec3){0.4f, 0.4f, 0.4f});
        }
    }
    sd = m3DefaultShapeDef();
    m3BodyDef slabDef = m3DefaultBodyDef();
    slabDef.type = m3_dynamicBody;
    slabDef.position = (m3Pos3){0.0, 0.5, 6.0};
    NewBoxShape(world, NewBody(world, &slabDef), &sd, (m3Vec3){3.0f, 0.25f, 3.0f});
    for (int32_t i = 0; i < 25; ++i)
    {
        m3BodyDef bd = m3DefaultBodyDef();
        bd.type = m3_dynamicBody;
        bd.position = (m3Pos3){-2.4 + 1.2 * (i % 5), 1.05, 3.6 + 1.2 * (i / 5)};
        NewBoxShape(world, NewBody(world, &bd), &sd, (m3Vec3){0.3f, 0.3f, 0.3f});
    }
    for (int32_t i = 0; i < 6; ++i)
    {
        m3BodyDef bd = m3DefaultBodyDef();
        bd.type = m3_dynamicBody;
        bd.position = (m3Pos3){7.0 + 0.9 * i, 0.8, 0.0};
        NewBoxShape(world, NewBody(world, &bd), &sd, (m3Vec3){0.3f, 0.3f, 0.3f});
    }
    m3BodyDef paddle = m3DefaultBodyDef();
    paddle.type = m3_kinematicBody;
    paddle.position = (m3Pos3){-3.0, 0.6, -6.0};
    paddle.linearVelocity = (m3Vec3){0.0f, 0.0f, 2.0f};
    paddle.angularVelocity = (m3Vec3){0.0f, 1.0f, 0.0f};
    NewBoxShape(world, NewBody(world, &paddle), &sd, (m3Vec3){2.0f, 0.5f, 0.3f});
    return world;
}

static void TestContactLanesMatchScalar(void)
{
    // The lane kernel against the scalar rows it transcribes: the same
    // scene stepped both ways must agree on every bit, every step.
    m3World* lanes = BuildLaneScene();
    m3World* rows = BuildLaneScene();
    m3World* scalar = rows;
    scalar->contacts.scalarRows = 1;
    int32_t firstMismatch = -1;
    for (int32_t step = 0; step < 240 && firstMismatch < 0; ++step)
    {
        (void)m3World_Step(lanes, 1.0f / 60.0f, 4);
        (void)m3World_Step(rows, 1.0f / 60.0f, 4);
        if (m3World_Hash(lanes) != m3World_Hash(rows))
        {
            firstMismatch = step;
        }
    }
    CHECK(firstMismatch < 0, "the lane kernel matches the scalar rows bit for bit");
    m3DestroyWorld(lanes);
    m3DestroyWorld(rows);
}

static void TestHullSnapshotShrink(void)
{
    // Hull content is count-derived in the snapshot: an EMPTY hull
    // slot costs a few bytes, not a whole m3HullData, and a box hull
    // only its used prefix.
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 16;
    def.shapeCapacity = 16;
    m3World* bare = NewWorld(&def);
    int64_t bareBytes = SnapshotBytes(bare);
    m3WorldDef def2 = def;
    m3World* boxed = NewWorld(&def2);
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){0.0, 2.0, 0.0};
    m3BodyId body = NewBody(boxed, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    NewBoxShape(boxed, body, &sd, (m3Vec3){0.4f, 0.4f, 0.4f});
    int64_t boxedBytes = SnapshotBytes(boxed);
    CHECK(boxedBytes - bareBytes < (int32_t)sizeof(m3HullData),
          "one box hull travels lighter than one fixed slab");

    // The round trip still lands on the same bits.
    static uint8_t snap[2097152];
    int64_t bytes = Snapshot(boxed, snap, (int32_t)sizeof(snap));
    CHECK(bytes == boxedBytes, "the measured size is the written size");
    for (int32_t i = 0; i < 60; ++i)
    {
        (void)m3World_Step(boxed, 1.0f / 60.0f, 4);
    }
    uint64_t after = m3World_Hash(boxed);
    CHECK(Restore(boxed, snap, bytes), "the hull snapshot restores");
    for (int32_t i = 0; i < 60; ++i)
    {
        (void)m3World_Step(boxed, 1.0f / 60.0f, 4);
    }
    CHECK(m3World_Hash(boxed) == after, "the refought hull world lands on the same bits");
    m3DestroyWorld(bare);
    m3DestroyWorld(boxed);
}

static int64_t s_hookLive = 0;
static int64_t s_hookCalls = 0;

static void* HookAlloc(size_t bytes, size_t alignment, void* context)
{
    (void)alignment;
    (void)context;
    s_hookLive += 1;
    s_hookCalls += 1;
    return malloc(bytes);
}

static void HookFree(void* memory, size_t bytes, size_t alignment, void* context)
{
    (void)bytes;
    (void)alignment;
    (void)context;
    if (memory != NULL)
    {
        s_hookLive -= 1;
    }
    free(memory);
}

// A world given a host allocator routes every allocation and free
// through it, and dies in balance.
static void TestAllocatorHook(void)
{
    s_hookLive = 0;
    s_hookCalls = 0;
    m3WorldDef def = m3DefaultWorldDef();
    def.allocator = (m3Allocator){HookAlloc, HookFree, NULL};
    def.bodyCapacity = 64;
    def.shapeCapacity = 64;
    m3World* world = NewWorld(&def);
    CHECK(s_hookCalls > 0, "the hook saw the world's allocations");
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){0.0, 2.0, 0.0};
    m3BodyId b = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3Sphere ball = {{0.0f, 0.0f, 0.0f}, 0.5f};
    NewSphereShape(world, b, &sd, &ball);
    for (int32_t i = 0; i < 10; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    m3DestroyWorld(world);
    CHECK(s_hookLive == 0, "every hooked allocation was freed through the hook");
}

// The total is computed, not accumulated, so it
// cannot drift; content grows it and steps do not.
static void TestMemoryUsage(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 128;
    def.shapeCapacity = 128;
    def.meshCapacity = 2;
    m3World* world = NewWorld(&def);
    m3MemoryUsage before = m3World_GetMemoryUsage(world);
    CHECK(before.persistentBytes > 0, "a world weighs something");
    CHECK(before.contentBytes == 0, "no content yet");
    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &gd);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3Vec3 verts[4] = {
        {-5.0f, 0.0f, -5.0f}, {5.0f, 0.0f, -5.0f}, {5.0f, 0.0f, 5.0f}, {-5.0f, 0.0f, 5.0f}};
    uint16_t tris[6] = {0, 1, 2, 0, 2, 3};
    NewMeshShape(world, ground, &sd, verts, 4, tris, 2);
    m3MemoryUsage after = m3World_GetMemoryUsage(world);
    CHECK(after.contentBytes > 0, "mesh content is on the ledger");
    CHECK(after.persistentBytes == before.persistentBytes,
          "the fixed footprint does not move after create");
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){0.0, 2.0, 0.0};
    m3BodyId b = NewBody(world, &bd);
    m3Sphere ball = {{0.0f, 0.0f, 0.0f}, 0.5f};
    NewSphereShape(world, b, &sd, &ball);
    for (int32_t i = 0; i < 30; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    m3MemoryUsage stepped = m3World_GetMemoryUsage(world);
    CHECK(stepped.scratchPeak > 0, "the step scratch reports its high water");
    CHECK(stepped.persistentBytes == before.persistentBytes, "steps allocate nothing persistent");
    m3DestroyWorld(world);
}

// Continuous collision bounds a body's rotation arc by its largest
// extent. For a dumbbell of two offset spheres, the extent is measured
// from the center of mass to the far rims, in the body frame.
static void TestCompoundExtents(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    m3World* world = NewWorld(&def);
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    m3BodyId body = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3Sphere ball = {{0.0f, 0.0f, 0.0f}, 0.25f};
    sd.localPosition = (m3Vec3){3.0f, 0.0f, 0.0f};
    NewSphereShape(world, body, &sd, &ball);
    sd.localPosition = (m3Vec3){-3.0f, 0.0f, 0.0f};
    NewSphereShape(world, body, &sd, &ball);
    m3World* w = world;
    int32_t slot = body.index1 - 1;
    CHECK(fabsf(w->bodies.maxExtents[slot] - 3.25f) < 1.0e-5f,
          "the dumbbell reaches 3.25 from its center of mass");
    CHECK(fabsf(w->bodies.minExtents[slot] - 0.25f) < 1.0e-5f, "its thinnest part is a ball");

    // Two boxes, the center of mass in neither: each is measured from its
    // own middle.
    m3BodyId boxes = NewBody(world, &bd);
    NewBoxShape(world, boxes, &sd, (m3Vec3){0.5f, 0.2f, 0.4f});
    sd.localPosition = (m3Vec3){3.0f, 0.0f, 0.0f};
    NewBoxShape(world, boxes, &sd, (m3Vec3){0.5f, 0.2f, 0.4f});
    CHECK(fabsf(w->bodies.minExtents[boxes.index1 - 1] - 0.2f) < 1.0e-5f,
          "the thinnest part of two boxes is half a box's height");
    m3DestroyWorld(world);
}

// The hash sees every piece of state a setter changes and the step reads:
// two worlds that differ only in one of them hash differently.
typedef struct HashScene
{
    m3World* world;
    m3BodyId box;
    m3JointId hinge;
    m3ShapeId floor;
} HashScene;

static HashScene BuildHashScene(void)
{
    static const m3Vec3 quad[4] = {
        {-3.0f, 0.0f, -3.0f}, {3.0f, 0.0f, -3.0f}, {3.0f, 0.0f, 3.0f}, {-3.0f, 0.0f, 3.0f}};
    static const uint16_t tris[6] = {0, 2, 1, 0, 3, 2};
    HashScene scene;
    m3WorldDef def = m3DefaultWorldDef();
    scene.world = NewWorld(&def);
    m3BodyDef gd = m3DefaultBodyDef();
    m3ShapeDef sd = m3DefaultShapeDef();
    scene.floor = NewMeshShape(scene.world, NewBody(scene.world, &gd), &sd, quad, 4, tris, 2);
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){0.0, 1.0, 0.0};
    scene.box = NewBody(scene.world, &bd);
    NewBoxShape(scene.world, scene.box, &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
    bd.position = (m3Pos3){1.5, 1.0, 0.0};
    m3BodyId arm = NewBody(scene.world, &bd);
    NewBoxShape(scene.world, arm, &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
    m3RevoluteJointDef jd = m3DefaultRevoluteJointDef();
    jd.bodyIdA = scene.box;
    jd.bodyIdB = arm;
    jd.localAnchorA = (m3Vec3){0.75f, 0.0f, 0.0f};
    jd.localAnchorB = (m3Vec3){-0.75f, 0.0f, 0.0f};
    scene.hinge = NewJoint(scene.world, &jd);
    return scene;
}

static void CheckHashSees(int which, const char* what)
{
    HashScene same = BuildHashScene();
    HashScene changed = BuildHashScene();
    m3World* w = changed.world;
    m3MeshSurfaceMaterial paint = {0.02f, 0.0f, 0.0f, {0.0f, 0.0f, 0.0f}};
    uint8_t groups[2] = {0, 0};
    switch (which)
    {
    case 0:
        m3MeshShape_SetMaterials(w, changed.floor, &paint, 1, groups);
        break;
    case 1:
        m3Body_SetGravityScale(w, changed.box, 2.0f);
        break;
    case 2:
        m3Body_SetLinearDamping(w, changed.box, 0.5f);
        break;
    case 3:
        m3Body_SetAngularDamping(w, changed.box, 0.5f);
        break;
    case 4:
        m3Joint_SetLimits(w, changed.hinge, -0.5f, 0.5f);
        m3Joint_EnableLimit(w, changed.hinge, false);
        break;
    case 5:
        m3Joint_SetMotorSpeed(w, changed.hinge, 3.0f);
        m3Joint_SetMaxMotorEffort(w, changed.hinge, 10.0f);
        m3Joint_EnableMotor(w, changed.hinge, false);
        break;
    default:
        m3Joint_EnableConnectedCollision(w, changed.hinge, true);
        break;
    }
    CHECK(m3World_GetCounters(w).misuseCount == 0, "the change is taken");
    CHECK(m3World_Hash(same.world) != m3World_Hash(w), what);
    m3DestroyWorld(same.world);
    m3DestroyWorld(changed.world);
}

// The same damping on the first body in one world and on the second in
// the other: the fold is keyed by slot, so the worlds hash differently.
static void CheckHashSeesWhichBody(void)
{
    HashScene one = BuildHashScene();
    HashScene two = BuildHashScene();
    m3Body_SetLinearDamping(one.world, one.box, 0.5f);
    m3BodyId arm = m3Joint_GetBodyB(two.world, two.hinge);
    m3Body_SetLinearDamping(two.world, arm, 0.5f);
    CHECK(m3World_Hash(one.world) != m3World_Hash(two.world),
          "the hash sees which body carries a damping");
    m3DestroyWorld(one.world);
    m3DestroyWorld(two.world);
}

// Three bodies at one place, two destroyed in the given order: the
// survivors match, the free queue's order does not.
static m3World* DestroyInOrder(int32_t first, int32_t second)
{
    m3WorldDef wd = m3DefaultWorldDef();
    wd.bodyCapacity = 4;
    wd.shapeCapacity = 4;
    m3World* world = NewWorld(&wd);
    m3BodyDef bd = m3DefaultBodyDef();
    m3BodyId bodies[3];
    for (int32_t i = 0; i < 3; ++i)
    {
        bodies[i] = NewBody(world, &bd);
    }
    DestroyBody(world, bodies[first]);
    DestroyBody(world, bodies[second]);
    return world;
}

static void CheckHashSeesFreeOrder(void)
{
    m3World* one = DestroyInOrder(0, 1);
    m3World* two = DestroyInOrder(1, 0);
    CHECK(m3World_Hash(one) != m3World_Hash(two), "the hash sees the free queue's order");
    m3BodyDef bd = m3DefaultBodyDef();
    CHECK(NewBody(one, &bd).index1 != NewBody(two, &bd).index1,
          "and the next create lands in a different slot");
    m3DestroyWorld(one);
    m3DestroyWorld(two);
}

static void TestHashSeesSetterState(void)
{
    CheckHashSees(0, "the hash sees a painted mesh");
    CheckHashSees(1, "the hash sees a gravity scale");
    CheckHashSees(2, "the hash sees a linear damping");
    CheckHashSees(3, "the hash sees an angular damping");
    CheckHashSees(4, "the hash sees limit values");
    CheckHashSees(5, "the hash sees motor values");
    CheckHashSees(6, "the hash sees a connected pair allowed to collide");
    CheckHashSeesWhichBody();
    CheckHashSeesFreeOrder();
}

// 20 spheres heaped at one spot, 190 overlapping pairs, one more falling
// alone 10 m away, and a ground plane made last, which pairs with all 21
// before the tree pass finds the heap's pairs: each plane pair is the
// highest key of its sphere's row, found first. A world of the given
// pair capacity.
static m3World* Crowd(int32_t pairCapacity, m3BodyId* loneOut)
{
    m3WorldDef wd = m3DefaultWorldDef();
    wd.bodyCapacity = 22;
    wd.shapeCapacity = 22;
    wd.pairCapacity = pairCapacity;
    m3World* world = NewWorld(&wd);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3Sphere ball = {{0.0f, 0.0f, 0.0f}, 0.5f};
    for (int32_t i = 0; i < 21; ++i)
    {
        m3BodyDef bd = m3DefaultBodyDef();
        bd.type = m3_dynamicBody;
        bd.position = i < 20 ? (m3Pos3){0.01 * (double)i, 0.0, 0.0} : (m3Pos3){10.0, 5.0, 0.0};
        m3BodyId body = NewBody(world, &bd);
        NewSphereShape(world, body, &sd, &ball);
        *loneOut = body;
    }
    m3BodyDef gd = m3DefaultBodyDef();
    gd.position = (m3Pos3){0.0, -0.4, 0.0};
    m3Plane ground = {{0.0f, 1.0f, 0.0f}, 0.0f};
    NewPlaneShape(world, NewBody(world, &gd), &sd, &ground);
    return world;
}

// How many pairs of a sorted table are with the plane, which was made last.
// Says whether the table is sorted.
M3_NODISCARD static bool PlanePairs(const m3World* world, int32_t* count)
{
    bool sorted = true;
    *count = 0;
    for (int32_t i = 0; i < world->contacts.pairCount; ++i)
    {
        uint64_t key = world->contacts.pairKeys[i];
        sorted = sorted && (i == 0 || world->contacts.pairKeys[i - 1] < key);
        *count += (key & 0xFFFFFFFFu) == 21u ? 1 : 0;
    }
    return sorted;
}

// A step that finds more pairs than the table holds keeps the ground's and
// then the nearest, counts the rest, and runs whole. One once stalled whole:
// no body moved, the lone one included, and nothing said why.
static void TestFullPairTableKeepsTheNearest(void)
{
    m3BodyId lone;
    m3World* roomy = Crowd(400, &lone);
    m3World* full = Crowd(100, &lone);
    CHECK(m3UpdatePairs(roomy, 1.0f / 60.0f), "the pairs are found");
    CHECK(m3UpdatePairs(full, 1.0f / 60.0f), "the pairs are found");
    CHECK(roomy->contacts.pairCount == 211 && roomy->contacts.pairsDropped == 0,
          "a table with room holds all 211 pairs");
    int32_t planes;
    CHECK(PlanePairs(full, &planes) && full->contacts.pairCount == 100,
          "a full table holds 100, in order");
    CHECK(planes == 20, "those of the heap with the ground among them, and not the lone one's");
    bool near = true;
    for (int32_t i = 0; i < 100; ++i)
    {
        uint64_t key = full->contacts.pairKeys[i];
        int32_t apart = (int32_t)(key & 0xFFFFFFFFu) - (int32_t)(key >> 32);
        near = near && ((key & 0xFFFFFFFFu) == 21u || apart <= 5); // 80 of 19 + 18 + ...
    }
    CHECK(near, "and the rest are the nearest");
    CHECK(m3World_GetCounters(full).pairsDropped == 111, "and counts the 111 it dropped");
    m3DestroyWorld(roomy);
    m3DestroyWorld(full);

    full = Crowd(100, &lone);
    bool stepped = true;
    for (int32_t i = 0; i < 30; ++i)
    {
        stepped = stepped && m3World_Step(full, 1.0f / 60.0f, 4) == m3_success;
    }
    CHECK(stepped && m3World_GetStepCount(full) == 30, "every step over a full table runs");
    CHECK(m3Body_GetPosition(full, lone).y < 4.0, "and the lone sphere falls");
    CHECK(m3World_GetCounters(full).pairsDropped > 111, "while the drops are counted");
    m3DestroyWorld(full);
}

// A world of 16 shapes with the given pair table, a few bodies settled
// in it.
static m3World* PairTableWorld(int32_t pairCapacity)
{
    m3WorldDef wd = m3DefaultWorldDef();
    wd.bodyCapacity = 16;
    wd.shapeCapacity = 16;
    wd.pairCapacity = pairCapacity;
    m3World* world = NewWorld(&wd);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3Sphere ball = {{0.0f, 0.0f, 0.0f}, 0.5f};
    for (int32_t i = 0; i < 6; ++i)
    {
        m3BodyDef bd = m3DefaultBodyDef();
        bd.type = m3_dynamicBody;
        bd.position = (m3Pos3){0.6 * (double)i, 0.0, 0.0};
        NewSphereShape(world, NewBody(world, &bd), &sd, &ball);
    }
    for (int32_t i = 0; i < 10; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    return world;
}

// The pair table sizes snapshot blocks, so the snapshot header carries it
// beside the pool capacities. It once did not: a snapshot of a world with
// a large table passed the header check of the same def with the default
// table, and its blocks were read at the wrong offsets.
static void TestPairCapacityInSnapshot(void)
{
    m3World* large = PairTableWorld(50000);
    int64_t size = SnapshotBytes(large);
    uint8_t* bytes = (uint8_t*)malloc((size_t)size);
    CHECK(bytes != NULL && Snapshot(large, bytes, size) == size, "the large table snapshots");
    int32_t stored = 0;
    memcpy(&stored, bytes + 56, sizeof(stored));
    CHECK(stored == 50000, "its header holds the pair capacity after the eight pool capacities");

    m3World* other = PairTableWorld(0);
    uint64_t hash = m3World_Hash(other);
    CHECK(m3World_Restore(other, bytes, size) == m3_errorFormat,
          "a snapshot of another pair capacity is m3_errorFormat");
    CHECK(m3World_Hash(other) == hash, "and leaves the world as it was");

    m3World* same = PairTableWorld(50000);
    CHECK(m3World_Restore(same, bytes, size) == m3_success, "the same pair capacity restores");
    uint8_t* again = (uint8_t*)malloc((size_t)size);
    CHECK(again != NULL && SnapshotBytes(same) == size && Snapshot(same, again, size) == size &&
              memcmp(again, bytes, (size_t)size) == 0,
          "exactly");
    free(again);
    free(bytes);
    m3DestroyWorld(same);
    m3DestroyWorld(other);
    m3DestroyWorld(large);
}

static bool AtUnitLength(m3Quat q)
{
    return fabsf(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w - 1.0f) < 1.0e-6f;
}

// Everything a world keeps a rotation or a direction in, each set by a call with
// one that is half a percent short.
static void SetEveryRotation(m3World* world, m3BodyId bodies[3], m3JointId* joint)
{
    const m3Quat shortTurn = {0.0f, 0.7053f, 0.0f, 0.7053f};
    m3BodyDef bd = m3DefaultBodyDef();
    bodies[0] = NewBody(world, &bd);
    bd.type = m3_kinematicBody;
    bodies[1] = NewBody(world, &bd);
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){0.0, 5.0, 0.0};
    bodies[2] = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.localRotation = shortTurn;
    sd.localPosition = (m3Vec3){0.5f, 0.0f, 0.0f};
    NewBoxShape(world, bodies[2], &sd, (m3Vec3){0.5f, 0.2f, 0.3f});
    m3SphericalJointDef jd = m3DefaultSphericalJointDef();
    jd.bodyIdA = bodies[0];
    jd.bodyIdB = bodies[2];
    CHECK(m3CreateSphericalJoint(world, &jd, joint) == m3_success, "the joint is made");
    m3SphericalJoint_SetTargetRotation(world, *joint, shortTurn);
    m3Body_SetTransform(world, bodies[0], (m3Pos3){0.0, 0.0, 0.0}, shortTurn);
    CHECK(m3Body_SetTargetTransform(world, bodies[1], (m3Pos3){0.0, 0.0, 0.1}, shortTurn) ==
              m3_success,
          "the servo aims");
    m3World_SetWind(world, (m3Vec3){0.0f, 0.0f, 0.9975f}, 3.0f, 0.0f, 0.0f);
}

static void CheckGivenSetsTheSame(m3World* world, m3BodyId body)
{
    m3Quat was = m3Body_GetRotation(world, body);
    m3Body_SetTransform(world, body, (m3Pos3){0.0, 0.0, 0.0}, was);
    m3Quat now = m3Body_GetRotation(world, body);
    CHECK(now.x == was.x && now.y == was.y && now.z == was.z && now.w == was.w,
          "what a getter gave sets the same rotation");
}

// A rotation or a direction that is near unit length comes in at it by every
// call, and a tape of the calls leads to the same bits.
static void TestRotationsComeInAtUnitLength(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    m3World* world = NewWorld(&def);
    m3World* twin = NewWorld(&def);
    static uint8_t tape[1 << 16];
    CHECK(StartJournal(world, tape, (int64_t)sizeof(tape)), "the tape starts");
    m3BodyId bodies[3];
    m3JointId joint = {0};
    SetEveryRotation(world, bodies, &joint);
    CHECK(AtUnitLength(m3Body_GetRotation(world, bodies[0])), "a pose set by hand");
    CHECK(AtUnitLength(world->bodies.bodyTarget[bodies[1].index1 - 1].q), "a servo's target");
    CHECK(AtUnitLength(world->shapes.shapeLocalRot[0]), "a shape's place on its body");
    CHECK(AtUnitLength(m3SphericalJoint_GetTargetRotation(world, joint)), "a joint's target");
    CHECK(fabsf(m3Length3(world->windDir) - 1.0f) < 1.0e-6f, "and the wind");
    CheckGivenSetsTheSame(world, bodies[0]);
    for (int32_t i = 0; i < 10; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    int64_t bytes = StopJournal(world);
    CHECK(m3World_ReplayJournal(twin, tape, bytes) == m3_success, "the tape replays");
    CHECK(m3World_Hash(twin) == m3World_Hash(world), "to the same bits");
    m3DestroyWorld(twin);
    m3DestroyWorld(world);
}

// A box query with a rotation that is short asks for the box at its own size.
static void TestBoxQueriesTurnAtUnitLength(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    m3World* world = NewWorld(&def);
    m3BodyDef bd = m3DefaultBodyDef();
    bd.position = (m3Pos3){0.0, 0.0, 100.505};
    m3ShapeDef sd = m3DefaultShapeDef();
    NewBoxShape(world, NewBody(world, &bd), &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
    // The long side, 100 m, turned from x to z, ends 5 mm short of the box.
    const m3Quat shortTurn = {0.0f, 0.7053f, 0.0f, 0.7053f};
    const m3Vec3 half = {100.0f, 0.1f, 0.1f};
    const m3Pos3 at = {0.0, 0.0, 0.0};
    m3ShapeId found[4];
    CHECK(m3World_OverlapBox(world, at, half, shortTurn, m3DefaultQueryFilter(), found, 4) == 0,
          "it does not reach a box 5 mm past its end");
    const m3Pos3 nearer = {0.0, 0.0, 0.01};
    CHECK(m3World_OverlapBox(world, nearer, half, shortTurn, m3DefaultQueryFilter(), found, 4) == 1,
          "and does 5 mm further on");
    m3CastHit hit;
    const m3Pos3 behind = {0.0, 0.0, -0.1};
    CHECK(m3World_CastBoxClosest(world, behind, half, shortTurn, (m3Vec3){0.0f, 0.0f, 1.0f},
                                 m3DefaultQueryFilter(), &hit) &&
              fabsf(hit.fraction - 0.1f) < 0.01f,
          "a cast from 10 cm further back meets it after those");
    m3DestroyWorld(world);
}

int main(void)
{
    TestRotationsComeInAtUnitLength();
    TestBoxQueriesTurnAtUnitLength();
    TestFullPairTableKeepsTheNearest();
    TestPairCapacityInSnapshot();
    TestAllocatorHook();
    TestMemoryUsage();
    TestWorldLifecycle();
    TestBodies();
    TestTwoWorldsIsolation();
    TestSnapshot();
    TestHullSnapshotShrink();
    TestShapes();
    TestPairs();
    TestTreeReferee();
    TestContactLanesMatchScalar();
    TestCompoundExtents();
    TestHashSeesSetterState();
    if (s_failures == 0)
    {
        printf("test_world: all checks passed\n");
    }
    return s_failures == 0 ? 0 : 1;
}
