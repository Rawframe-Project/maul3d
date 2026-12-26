// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The search for a step's pairs against the scan of every pair with every
// other: in a dense heap, where the list of near shapes is longer than the
// table of pairs, on the host's tasks and without them, and in a world at rest
// that changes before it wakes.

#include "broad_phase.h"
#include "helpers.h"
#include "parallel.h"
#include "state_prefix.h"
#include "test_harness.h"
#include "world_internal.h"
#include "world_state.h"

#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum
{
    SIDE = 9,
    BALLS = SIDE * SIDE * SIDE,
    ROOM = 5000
};

// The host's tasks run at once, the last range first and one item each: any
// order must give the same bits.
static void* Backward(m3TaskFunction* task, int32_t itemCount, int32_t minRange, void* taskContext,
                      void* userContext)
{
    (void)minRange;
    (void)userContext;
    for (int32_t i = itemCount - 1; i >= 0; --i)
    {
        task(i, i + 1, taskContext);
    }
    return NULL;
}

static void Finished(void* task, void* userContext)
{
    (void)task;
    (void)userContext;
}

static void CheckPairs(m3World* world, const char* what)
{
    static uint64_t keys[ROOM];
    m3UpdatePairsBruteForce(world);
    int32_t count = world->contacts.pairCount;
    CHECK(count <= ROOM, "the scan fits the test");
    memcpy(keys, world->contacts.pairKeys, (size_t)count * sizeof(uint64_t));
    m3Crew crew; // as within a step
    m3GatherCrew(world, &crew);
    CHECK(m3UpdatePairs(world), "the pairs are found");
    m3SendCrewHome(world);
    CHECK(world->contacts.pairCount == count &&
              memcmp(world->contacts.pairKeys, keys, (size_t)count * sizeof(uint64_t)) == 0,
          what);
}

// Balls of 20 cm in a block, 32 cm from one to the next, that drift apart and
// into each other without gravity.
static m3World* NewBlock(bool tasks)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.gravity = (m3Vec3){0.0f, 0.0f, 0.0f};
    def.bodyCapacity = BALLS;
    def.shapeCapacity = BALLS;
    def.pairCapacity = ROOM;
    if (tasks)
    {
        def.enqueueTask = Backward;
        def.finishTask = Finished;
    }
    m3World* world = NewWorld(&def);
    m3BodyDef bd = m3DefaultBodyDef();
    m3ShapeDef sd = m3DefaultShapeDef();
    bd.type = m3_dynamicBody;
    m3Sphere ball = {{0.0f, 0.0f, 0.0f}, 0.1f};
    for (int32_t i = 0; i < BALLS; ++i)
    {
        int32_t x = i % SIDE;
        int32_t y = i / SIDE % SIDE;
        int32_t z = i / (SIDE * SIDE);
        bd.position = (m3Pos3){0.32 * x, 0.32 * y, 0.32 * z};
        bd.linearVelocity = (m3Vec3){0.6f * (float)(i * 7 % 5 - 2), 0.6f * (float)(i * 11 % 7 - 3),
                                     0.6f * (float)(i * 13 % 3 - 1)};
        NewSphereShape(world, NewBody(world, &bd), &sd, &ball);
    }
    return world;
}

typedef struct Twins
{
    bool same;       // the hashes of every step
    bool listed;     // the list of near shapes had room at every step
    int32_t longest; // it was
} Twins;

static void StepTwins(m3World* serial, m3World* tasks, Twins* twins)
{
    const m3Broadphase* bp = &serial->broadphase;
    for (int32_t i = 0; i < 20; ++i)
    {
        CHECK(m3World_Step(serial, 1.0f / 60.0f, 4) == m3_success, "the serial world steps");
        CHECK(m3World_Step(tasks, 1.0f / 60.0f, 4) == m3_success, "and its twin on tasks");
        twins->same = twins->same && m3World_Hash(serial) == m3World_Hash(tasks);
        twins->listed = twins->listed && bp->candidatesFresh != 0;
        twins->longest = twins->longest > bp->candidateCount ? twins->longest : bp->candidateCount;
    }
}

static void TestDenseBlock(void)
{
    m3World* serial = NewBlock(false);
    m3World* tasks = NewBlock(true);
    Twins twins = {true, true, 0};
    StepTwins(serial, tasks, &twins);
    CHECK(twins.same, "tasks reach the bits of the serial world");
    CHECK(serial->contacts.pairCount > 100, "balls meet");
    CHECK(twins.longest > ROOM, "more shapes are near each other than the table holds pairs");
    CHECK(twins.listed, "and the list holds them all");
    CheckPairs(serial, "the serial search finds what the scan of all pairs does");
    CheckPairs(tasks, "and so does the search on tasks");
    m3DestroyWorld(serial);
    m3DestroyWorld(tasks);
}

// A ledge comes beside a crate that sleeps, nothing else is awake for a
// while, and the crate wakes without leaving its box in the tree.
static void TestChangesAtRest(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 3;
    def.shapeCapacity = 3;
    m3World* world = NewWorld(&def);
    m3BodyDef bd = m3DefaultBodyDef();
    m3ShapeDef sd = m3DefaultShapeDef();
    bd.position.y = -0.5;
    NewBoxShape(world, NewBody(world, &bd), &sd, (m3Vec3){5.0f, 0.5f, 5.0f});
    bd.type = m3_dynamicBody;
    bd.position.y = 0.25;
    m3BodyId crate = NewBody(world, &bd);
    NewBoxShape(world, crate, &sd, (m3Vec3){0.25f, 0.25f, 0.25f});
    for (int32_t i = 0; i < 120; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(!m3Body_IsAwake(world, crate), "the crate sleeps");
    bd.type = m3_staticBody;
    bd.position = (m3Pos3){0.52, 0.25, 0.0}; // 2 cm beside it
    NewBoxShape(world, NewBody(world, &bd), &sd, (m3Vec3){0.25f, 0.25f, 0.25f});
    m3Body_SetAwake(world, crate, false);
    for (int32_t i = 0; i < 5; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(!m3Body_IsAwake(world, crate), "and sleeps on beside the ledge");
    m3Body_SetLinearVelocity(world, crate, (m3Vec3){2.0f, 0.0f, 0.0f});
    for (int32_t i = 0; i < 3; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    CheckPairs(world, "the crate that woke pairs with the ledge");
    CHECK(m3Body_GetPosition(world, crate).x < 0.03, "and is stopped by it");
    m3DestroyWorld(world);
}

static void StepOnce(m3World* world, const char* what)
{
    CHECK(m3World_Step(world, 1.0f / 60.0f, 4) == m3_success, "the world steps");
    CheckPairs(world, what);
}

// Pillars on one body, which no step looks at while they stand: each change of
// one, or of their body, is seen by the balls between them in the next step.
static void TestStandingShapesChange(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.gravity = (m3Vec3){0.0f, 0.0f, 0.0f};
    m3World* world = NewWorld(&def);
    m3BodyDef bd = m3DefaultBodyDef();
    m3ShapeDef sd = m3DefaultShapeDef();
    m3BodyId wood = NewBody(world, &bd);
    m3ShapeId pillars[40];
    m3Capsule pillar = {{0.0f, 0.0f, 0.0f}, {0.0f, 2.0f, 0.0f}, 0.2f};
    for (int32_t i = 0; i < 40; ++i)
    {
        pillar.point1.x = pillar.point2.x = 2.0f * (float)i;
        pillars[i] = NewCapsuleShape(world, wood, &sd, &pillar);
    }
    bd.type = m3_dynamicBody;
    bd.enableSleep = false;
    m3Sphere ball = {{0.0f, 0.0f, 0.0f}, 0.2f};
    for (int32_t i = 0; i < 40; ++i)
    {
        bd.position = (m3Pos3){2.0 * i + 1.0, 1.0, 0.0};
        NewSphereShape(world, NewBody(world, &bd), &sd, &ball);
    }
    StepOnce(world, "balls between the pillars");
    CHECK(world->contacts.pairCount == 0, "none meets one");
    pillar.point1.x = pillar.point2.x = 14.0f;
    pillar.radius = 0.9f;
    CHECK(m3Shape_SetCapsule(world, pillars[7], &pillar) == m3_success, "one grows");
    StepOnce(world, "a pillar that grew");
    CHECK(world->contacts.pairCount == 2, "and meets the ball on either side");
    const m3Quat upright = {0.0f, 0.0f, 0.0f, 1.0f};
    m3Body_SetTransform(world, wood, (m3Pos3){1.0, 0.0, 0.0}, upright);
    StepOnce(world, "pillars that were moved");
    CHECK(world->contacts.pairCount >= 38, "each onto a ball");
    DestroyShape(world, pillars[20]);
    m3Body_SetTransform(world, wood, (m3Pos3){0.0, 0.0, 0.0}, upright);
    StepOnce(world, "one gone, the others back");
    CHECK(m3Body_SetType(world, wood, m3_kinematicBody) == m3_success, "the wood can move");
    m3Body_SetLinearVelocity(world, wood, (m3Vec3){6.0f, 0.0f, 0.0f});
    for (int32_t i = 0; i < 10; ++i)
    {
        StepOnce(world, "a wood that moves");
    }
    CHECK(world->contacts.pairCount >= 38, "and pushes the balls along");
    CHECK(m3Body_SetType(world, wood, m3_staticBody) == m3_success, "and stands again");
    StepOnce(world, "a wood that stands again");
    m3DestroyWorld(world);
}

// A slab that stands, a crate on it, and a ball above the end of the one that
// asks: 0 for the slab, 1 for the crate asleep, 2 for the crate awake.
static m3World* NewLeafScene(int32_t which, m3BodyId* crate, m3BodyDef* ball)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 4;
    def.shapeCapacity = 4;
    m3World* world = NewWorld(&def);
    m3BodyDef bd = m3DefaultBodyDef();
    m3ShapeDef sd = m3DefaultShapeDef();
    NewBoxShape(world, NewBody(world, &bd), &sd, (m3Vec3){5.0f, 0.5f, 5.0f});
    bd.type = m3_dynamicBody;
    bd.position.y = 0.75;
    *crate = NewBody(world, &bd);
    NewBoxShape(world, *crate, &sd, (m3Vec3){4.0f, 0.25f, 4.0f});
    m3Body_SetAwake(world, *crate, which == 2);
    bd.position = (m3Pos3){which != 0 ? 3.5 : 4.6, 1.6, 0.0};
    *ball = bd;
    return world;
}

// The world's snapshot with one field of a shape's leaf written over.
static uint8_t* SnapshotWithLeaf(const m3World* world, int32_t shape, size_t field,
                                 const void* value, size_t bytes)
{
    int64_t room = m3World_GetSnapshotSize(world);
    uint8_t* snapshot = (uint8_t*)malloc((size_t)room);
    CHECK(Snapshot(world, snapshot, room) > 0, "the snapshot is taken");
    int64_t at = m3StateFieldAt(world, offsetof(m3World, broadphase.tree.nodes));
    size_t leaf = (size_t)world->broadphase.proxyIds[shape];
    memcpy(snapshot + M3_SNAPSHOT_HEADER_BYTES + at + sizeof(m3TreeNode) * leaf + field, value,
           bytes);
    return snapshot;
}

// What lies under a place is found by a ray, and by the ball that falls there.
static void CheckHolds(m3World* world, m3Pos3 above, m3BodyId ball)
{
    m3CastHit hit;
    bool found = m3World_CastRayClosest(world, above, (m3Vec3){0.0f, -1.5f, 0.0f},
                                        m3DefaultQueryFilter(), &hit);
    CHECK(found && hit.shapeId.index1 != 3, "a ray finds what is under the ball");
    for (int32_t i = 0; i < 90; ++i)
    {
        StepOnce(world, "the pairs after it");
    }
    CHECK(m3Body_GetPosition(world, ball).y > 0.7, "and the ball lies on it");
}

// A snapshot from outside whose tree fits together, but where a leaf is a
// fifth of its shape: of a slab that stands, of a crate asleep on it, and of
// one awake that turns static before the first step. It lands, and the ball
// lies on what is there, for a ray before the first step too.
static void TestLeafSmallerThanItsShape(void)
{
    for (int32_t which = 0; which < 3; ++which)
    {
        m3BodyId crate;
        m3BodyDef bd;
        m3World* world = NewLeafScene(which, &crate, &bd);
        m3ShapeDef sd = m3DefaultShapeDef();
        m3Sphere round = {{0.0f, 0.0f, 0.0f}, 0.3f};
        m3BodyId ball = NewBody(world, &bd);
        NewSphereShape(world, ball, &sd, &round);
        double end = 1.0;
        uint8_t* bytes = SnapshotWithLeaf(world, which != 0 ? 1 : 0, offsetof(m3TreeNode, hi), &end,
                                          sizeof(end));
        CHECK(Restore(world, bytes, SnapshotBytes(world)), "a tree that fits together lands");
        free(bytes);
        if (which == 2)
        {
            CHECK(m3Body_SetType(world, crate, m3_staticBody) == m3_success, "it turns static");
        }
        CheckHolds(world, bd.position, ball);
        m3DestroyWorld(world);
    }
}

// A leaf that carries the kind of another body, with the tree above it to
// match, would hide its shape from the searches: such a snapshot is refused.
static void TestLeafOfAnotherKind(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 4;
    def.shapeCapacity = 4;
    m3World* world = NewWorld(&def);
    m3BodyDef bd = m3DefaultBodyDef();
    m3ShapeDef sd = m3DefaultShapeDef();
    bd.type = m3_dynamicBody;
    NewBoxShape(world, NewBody(world, &bd), &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
    uint64_t before = m3World_Hash(world);
    uint32_t kinds[] = {M3_PROXY_DYNAMIC,
                        M3_PROXY_STATIC,
                        M3_PROXY_KINEMATIC,
                        M3_PROXY_DYNAMIC | M3_PROXY_SURFACE,
                        0u,
                        M3_PROXY_DYNAMIC | 0x80u};
    for (size_t k = 0; k < sizeof(kinds) / sizeof(kinds[0]); ++k)
    {
        uint8_t* bytes =
            SnapshotWithLeaf(world, 0, offsetof(m3TreeNode, mask), &kinds[k], sizeof(kinds[k]));
        m3Result result = m3World_Restore(world, bytes, SnapshotBytes(world));
        free(bytes);
        CHECK(result == (k == 0 ? m3_success : m3_errorFormat), "only its own kind lands");
        CHECK(m3World_Hash(world) == before, "and a refusal changes nothing");
    }
    m3DestroyWorld(world);
}

// A plane finds the balls that are awake, those that sleep keep their pair, and
// one on a static body has none.
static void TestPlane(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    m3World* world = NewWorld(&def);
    m3BodyDef bd = m3DefaultBodyDef();
    m3ShapeDef sd = m3DefaultShapeDef();
    m3Plane plane = {{0.0f, 1.0f, 0.0f}, 0.0f};
    NewPlaneShape(world, NewBody(world, &bd), &sd, &plane);
    m3Sphere ball = {{0.0f, 0.0f, 0.0f}, 0.5f};
    m3BodyId balls[5];
    for (int32_t i = 0; i < 5; ++i)
    {
        bd.type = i > 0 ? m3_dynamicBody : m3_staticBody;
        bd.position = (m3Pos3){3.0 * i, 0.5, 0.0};
        balls[i] = NewBody(world, &bd);
        NewSphereShape(world, balls[i], &sd, &ball);
    }
    StepOnce(world, "a plane under balls");
    m3Body_SetAwake(world, balls[1], false);
    m3Body_SetAwake(world, balls[2], false);
    StepOnce(world, "and under some that sleep");
    CHECK(world->contacts.pairCount == 4, "each but the one that stands");
    m3DestroyWorld(world);
}

int main(void)
{
    TestDenseBlock();
    TestChangesAtRest();
    TestStandingShapesChange();
    TestPlane();
    TestLeafSmallerThanItsShape();
    TestLeafOfAnotherKind();
    if (s_failures == 0)
    {
        (void)printf("test_pairs: all checks passed\n");
    }
    return s_failures;
}
