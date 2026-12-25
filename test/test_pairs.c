// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The search for a step's pairs against the scan of every pair with every
// other: in a dense heap, where the list of near shapes is longer than the
// table of pairs, on the host's tasks and without them, and in a world at rest
// that changes before it wakes.

#include "broad_phase.h"
#include "helpers.h"
#include "test_harness.h"
#include "world_internal.h"

#include <stdio.h>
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
    m3UpdatePairs(world);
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

int main(void)
{
    TestDenseBlock();
    TestChangesAtRest();
    if (s_failures == 0)
    {
        (void)printf("test_pairs: all checks passed\n");
    }
    return s_failures;
}
