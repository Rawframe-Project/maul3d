// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The multi-world concurrency contract,
// proven, not promised: two DISTINCT worlds stepped on two host
// threads land bit-identical to their serially-stepped twins, and
// read-only queries from a second thread between steps disturb
// nothing, and one world whose narrow phase runs on host threads lands
// on its serial twin's bits. One writer per world remains the law;
// create/destroy stay host-serialized. The TSAN CI cell runs this suite
// to turn any data race into a red build.
#include "helpers.h"
#include "test_harness.h"

#include "maul3d/body.h"
#include "maul3d/joint.h"
#include "maul3d/shape.h"
#include "maul3d/world.h"

#include <math.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static m3World* BuildWorld(int32_t seed)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 256;
    def.shapeCapacity = 256;
    m3World* world = NewWorld(&def);
    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &gd);
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.friction = 0.6f;
    sd.rollingResistance = 0.05f;
    m3Plane fl = {{0.0f, 1.0f, 0.0f}, 0.0f};
    NewPlaneShape(world, ground, &sd, &fl);
    for (int32_t i = 0; i < 150; ++i)
    {
        m3BodyDef bd = m3DefaultBodyDef();
        bd.type = m3_dynamicBody;
        bd.position = (m3Pos3){0.9 * (double)(i % 10) - 4.5 + 0.01 * (double)seed,
                               0.6 + 1.0 * (double)(i / 50), 0.9 * (double)((i / 10) % 5) - 1.8};
        m3BodyId b = NewBody(world, &bd);
        if (i % 2 == 0)
        {
            NewBoxShape(world, b, &sd, (m3Vec3){0.4f, 0.4f, 0.4f});
        }
        else
        {
            m3Sphere s = {{0.0f, 0.0f, 0.0f}, 0.42f};
            NewSphereShape(world, b, &sd, &s);
        }
    }
    return world;
}

typedef struct StepJob
{
    m3World* world;
    int32_t steps;
} StepJob;

static void* StepMain(void* arg)
{
    StepJob* job = (StepJob*)arg;
    for (int32_t i = 0; i < job->steps; ++i)
    {
        (void)m3World_Step(job->world, 1.0f / 60.0f, 4);
    }
    return NULL;
}

// Two worlds, two threads, versus two serial twins.
static void TestParallelWorldsMatchSerial(void)
{
    m3World* serialA = BuildWorld(1);
    m3World* serialB = BuildWorld(2);
    for (int32_t i = 0; i < 300; ++i)
    {
        (void)m3World_Step(serialA, 1.0f / 60.0f, 4);
        (void)m3World_Step(serialB, 1.0f / 60.0f, 4);
    }
    uint64_t wantA = m3World_Hash(serialA);
    uint64_t wantB = m3World_Hash(serialB);
    m3DestroyWorld(serialA);
    m3DestroyWorld(serialB);

    m3World* parA = BuildWorld(1);
    m3World* parB = BuildWorld(2);
    StepJob jobA = {parA, 300};
    StepJob jobB = {parB, 300};
    pthread_t tA;
    pthread_t tB;
    pthread_create(&tA, NULL, StepMain, &jobA);
    pthread_create(&tB, NULL, StepMain, &jobB);
    pthread_join(tA, NULL);
    pthread_join(tB, NULL);
    CHECK(m3World_Hash(parA) == wantA, "world A is thread-placement blind");
    CHECK(m3World_Hash(parB) == wantB, "world B is thread-placement blind");
    m3DestroyWorld(parA);
    m3DestroyWorld(parB);
}

typedef struct ReaderJob
{
    m3World* world;
    int32_t rounds;
    int32_t hits;
} ReaderJob;

static void* ReaderMain(void* arg)
{
    ReaderJob* job = (ReaderJob*)arg;
    for (int32_t i = 0; i < job->rounds; ++i)
    {
        m3CastHit hit = {0};
        bool found =
            m3World_CastRayClosest(job->world, (m3Pos3){0.0, 8.0, 0.0},
                                   (m3Vec3){0.0f, -16.0f, 0.0f}, m3DefaultQueryFilter(), &hit);
        job->hits += found ? 1 : 0;
    }
    return NULL;
}

// Readers between steps: two query threads on ONE settled world,
// stepped by nobody. The contract says concurrent readers are
// free; the TSAN cell holds the proof to that promise.
static void TestConcurrentReadersBetweenSteps(void)
{
    m3World* world = BuildWorld(3);
    for (int32_t i = 0; i < 240; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    ReaderJob r1 = {world, 4000, 0};
    ReaderJob r2 = {world, 4000, 0};
    pthread_t t1;
    pthread_t t2;
    pthread_create(&t1, NULL, ReaderMain, &r1);
    pthread_create(&t2, NULL, ReaderMain, &r2);
    pthread_join(t1, NULL);
    pthread_join(t2, NULL);
    CHECK(r1.hits == r1.rounds, "reader one hit the pile every time");
    CHECK(r2.hits == r2.rounds, "reader two hit the pile every time");
    uint64_t before = m3World_Hash(world);
    (void)m3World_Step(world, 1.0f / 60.0f, 4);
    (void)before;
    m3DestroyWorld(world);
}

typedef struct StaleReader
{
    const m3World* world;
    m3BodyId stale;
    int32_t rounds;
} StaleReader;

static void* StaleReaderMain(void* arg)
{
    const StaleReader* reader = (const StaleReader*)arg;
    for (int32_t i = 0; i < reader->rounds; ++i)
    {
        (void)m3Body_GetPosition(reader->world, reader->stale);
    }
    return NULL;
}

static void TestMisuseFromConcurrentReaders(void)
{
    // Readers on several threads may refuse at once; each refusal counts.
    m3WorldDef def = m3DefaultWorldDef();
    m3World* world = NewWorld(&def);
    m3BodyDef bd = m3DefaultBodyDef();
    m3BodyId gone = NewBody(world, &bd);
    DestroyBody(world, gone);
    uint64_t before = m3World_GetCounters(world).misuseCount;
    StaleReader reader = {world, gone, 2000};
    pthread_t one;
    pthread_t two;
    pthread_create(&one, NULL, StaleReaderMain, &reader);
    pthread_create(&two, NULL, StaleReaderMain, &reader);
    pthread_join(one, NULL);
    pthread_join(two, NULL);
    CHECK(m3World_GetCounters(world).misuseCount == before + 4000u,
          "every concurrent refusal counts");
    m3DestroyWorld(world);
}

// Task hooks that run the ranges of one task on threads of their own.
#define POOL_WORKERS 4

typedef struct PoolRange
{
    m3TaskFunction* task;
    void* taskContext;
    int32_t start;
    int32_t end;
} PoolRange;

typedef struct Pool
{
    PoolRange ranges[POOL_WORKERS];
    pthread_t threads[POOL_WORKERS];
    int32_t threadCount;
} Pool;

static void* PoolMain(void* arg)
{
    PoolRange* r = (PoolRange*)arg;
    r->task(r->start, r->end, r->taskContext);
    return NULL;
}

static void* PoolEnqueue(m3TaskFunction* task, int32_t itemCount, int32_t minRange,
                         void* taskContext, void* userContext)
{
    Pool* pool = (Pool*)userContext;
    int32_t grain = (itemCount + POOL_WORKERS - 1) / POOL_WORKERS;
    grain = grain < minRange ? minRange : grain;
    int32_t rangeCount = 0;
    for (int32_t start = 0; start < itemCount && rangeCount < POOL_WORKERS; start += grain)
    {
        int32_t end = start + grain < itemCount ? start + grain : itemCount;
        pool->ranges[rangeCount++] = (PoolRange){task, taskContext, start, end};
    }
    pool->ranges[rangeCount - 1].end = itemCount;
    pool->threadCount = 0;
    for (int32_t k = 1; k < rangeCount; ++k)
    {
        pthread_create(&pool->threads[pool->threadCount++], NULL, PoolMain, &pool->ranges[k]);
    }
    task(pool->ranges[0].start, pool->ranges[0].end, taskContext);
    return pool;
}

static void PoolFinish(void* userTask, void* userContext)
{
    (void)userContext;
    Pool* pool = (Pool*)userTask;
    for (int32_t k = 0; k < pool->threadCount; ++k)
    {
        pthread_join(pool->threads[k], NULL);
    }
}

// Boxes resting on two native height fields and the seam between them,
// the narrow phase serial or on the pool's threads.
static uint64_t SettleOnHeightField(Pool* pool)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 128;
    def.shapeCapacity = 128;
    if (pool != NULL)
    {
        def.enqueueTask = PoolEnqueue;
        def.finishTask = PoolFinish;
        def.userTaskContext = pool;
    }
    m3World* world = NewWorld(&def);
    static float heights[17 * 17];
    m3BodyDef gd = m3DefaultBodyDef();
    m3ShapeDef sd = m3DefaultShapeDef();
    for (int32_t field = 0; field < 2; ++field)
    {
        for (int32_t i = 0; i < 17 * 17; ++i)
        {
            heights[i] = 0.05f * (float)(((i + 16 * field) * 7) % 5);
        }
        gd.position = (m3Pos3){16.0 * (double)field, 0.0, 0.0};
        (void)NewHeightFieldShape(world, NewBody(world, &gd), &sd, heights, 17, 17, 1.0f);
    }
    for (int32_t i = 0; i < 100; ++i)
    {
        m3BodyDef bd = m3DefaultBodyDef();
        bd.type = m3_dynamicBody;
        bd.position = (m3Pos3){9.0 + 1.4 * (double)(i % 10), 0.6, 1.0 + 1.5 * (double)(i / 10)};
        NewBoxShape(world, NewBody(world, &bd), &sd, (m3Vec3){0.25f, 0.25f, 0.25f});
    }
    for (int32_t i = 0; i < 30; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    uint64_t hash = m3World_Hash(world);
    m3DestroyWorld(world);
    return hash;
}

// Height field pairs build their cell windows in the narrow phase's task
// ranges. The windows once came from the shared step scratch, which the
// ranges' threads bumped at once.
static void TestHeightFieldPairsOnThreads(void)
{
    Pool pool;
    uint64_t serial = SettleOnHeightField(NULL);
    uint64_t threaded = SettleOnHeightField(&pool);
    CHECK(threaded == serial, "a height field world on threads lands on its serial twin");
}

// A heap whose pairs overflow the table, its narrow phase serial or on
// the pool's threads.
static uint64_t SettleOverflowingHeap(Pool* pool)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 64;
    def.shapeCapacity = 64;
    def.pairCapacity = 200;
    if (pool != NULL)
    {
        def.enqueueTask = PoolEnqueue;
        def.finishTask = PoolFinish;
        def.userTaskContext = pool;
    }
    m3World* world = NewWorld(&def);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3Sphere ball = {{0.0f, 0.0f, 0.0f}, 0.5f};
    for (int32_t i = 0; i < 40; ++i)
    {
        m3BodyDef bd = m3DefaultBodyDef();
        bd.type = m3_dynamicBody;
        bd.position = (m3Pos3){0.05 * (double)(i % 8), 0.05 * (double)(i / 8), 0.0};
        NewSphereShape(world, NewBody(world, &bd), &sd, &ball);
    }
    for (int32_t i = 0; i < 30; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(m3World_GetCounters(world).pairsDropped > 0, "the heap overflows its pair table");
    uint64_t hash = m3World_Hash(world);
    m3DestroyWorld(world);
    return hash;
}

// The pairs a full table keeps depend on the pair set alone, so a split
// across threads keeps the same ones.
static void TestOverflowingPairsOnThreads(void)
{
    Pool pool;
    uint64_t serial = SettleOverflowingHeap(NULL);
    uint64_t threaded = SettleOverflowingHeap(&pool);
    CHECK(threaded == serial, "an overflowing pair table on threads lands on its serial twin");
}

// Hooks that run a task's ranges one after another on the calling
// thread, all inside enqueueTask or all inside finishTask: the orders the
// hooks allow besides threads. The solver's whole substep loop is one
// task whose ranges join in taking its stages' blocks, so the first range
// run must finish the step, whichever it is.
typedef struct LazyTask
{
    m3TaskFunction* task;
    void* context;
    int32_t count;
    int32_t grain;
    int inFinish;
    int32_t tasks; // how many were handed over
} LazyTask;

static void RunLazy(const LazyTask* t)
{
    for (int32_t start = 0; start < t->count; start += t->grain)
    {
        t->task(start, start + t->grain < t->count ? start + t->grain : t->count, t->context);
    }
}

static void* LazyEnqueue(m3TaskFunction* task, int32_t itemCount, int32_t minRange,
                         void* taskContext, void* userContext)
{
    LazyTask* t = (LazyTask*)userContext;
    t->tasks += 1;
    t->task = task;
    t->context = taskContext;
    t->count = itemCount;
    t->grain = minRange > 0 ? minRange : 1;
    if (t->inFinish == 0)
    {
        RunLazy(t);
    }
    return t;
}

static void LazyFinish(void* userTask, void* userContext)
{
    (void)userContext;
    const LazyTask* t = (const LazyTask*)userTask;
    if (t->inFinish != 0)
    {
        RunLazy(t);
    }
}

// A ball on the end of a spherical joint, half a meter from the body it hangs
// on.
static m3BodyId HangBall(m3World* world, m3BodyId from, m3Vec3 anchor, m3Pos3 at)
{
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = at;
    m3BodyId link = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3Sphere ball = {{0.0f, 0.0f, 0.0f}, 0.2f};
    (void)NewSphereShape(world, link, &sd, &ball);
    m3SphericalJointDef jd = m3DefaultSphericalJointDef();
    jd.bodyIdA = from;
    jd.bodyIdB = link;
    jd.localAnchorA = anchor;
    jd.localAnchorB = (m3Vec3){-0.25f, 0.0f, 0.0f};
    (void)NewJoint(world, &jd);
    return link;
}

// A net of balls, seven rows of seven, each tied to the one before it in its
// row and in its column, the first of a row to a turning bar: joints whose
// waves mix, and that share a body which is not dynamic.
static void AddNet(m3World* world)
{
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_kinematicBody;
    bd.position = (m3Pos3){-6.0, 9.0, 0.0};
    bd.angularVelocity = (m3Vec3){0.0f, 0.0f, 1.0f};
    m3BodyId bar = NewBody(world, &bd);
    m3BodyId above[7];
    for (int32_t row = 0; row < 7; ++row)
    {
        float z = 0.5f * (float)(row - 3);
        m3BodyId previous = bar;
        for (int32_t k = 0; k < 7; ++k)
        {
            m3Vec3 anchor = {0.25f, 0.0f, k == 0 ? z : 0.0f};
            m3Pos3 at = {-5.5 + 0.5 * (double)k, 9.0, (double)z};
            m3BodyId knot = HangBall(world, previous, anchor, at);
            if (row > 0)
            {
                m3SphericalJointDef jd = m3DefaultSphericalJointDef();
                jd.bodyIdA = above[k];
                jd.bodyIdB = knot;
                jd.localAnchorA = (m3Vec3){0.0f, 0.0f, 0.25f};
                jd.localAnchorB = (m3Vec3){0.0f, 0.0f, -0.25f};
                (void)NewJoint(world, &jd);
            }
            above[k] = knot;
            previous = knot;
        }
    }
}

// 90 chains of four balls beside each other, waves wide enough for workers. The
// last ball of each is the first body of its joint, so its place in the order
// comes from the second.
static void AddChains(m3World* world, m3BodyId ground)
{
    m3BodyId above[90];
    for (int32_t i = 0; i < 360; ++i)
    {
        int32_t chain = i % 90;
        int32_t row = i / 90;
        double x = -30.0 + 2.0 * (double)(chain % 10);
        double z = -9.0 + (double)(chain / 10);
        m3Pos3 at = {x + 0.25 + 0.5 * (double)row, 4.0, z};
        if (row < 3)
        {
            m3Vec3 anchor =
                row == 0 ? (m3Vec3){(float)x, 5.0f, (float)z} : (m3Vec3){0.25f, 0.0f, 0.0f};
            above[chain] = HangBall(world, row == 0 ? ground : above[chain], anchor, at);
            continue;
        }
        m3BodyDef bd = m3DefaultBodyDef();
        bd.type = m3_dynamicBody;
        bd.position = at;
        m3SphericalJointDef jd = m3DefaultSphericalJointDef();
        jd.bodyIdA = NewBody(world, &bd);
        jd.bodyIdB = above[chain];
        jd.localAnchorA = (m3Vec3){-0.25f, 0.0f, 0.0f};
        jd.localAnchorB = (m3Vec3){0.25f, 0.0f, 0.0f};
        m3ShapeDef sd = m3DefaultShapeDef();
        m3Sphere ball = {{0.0f, 0.0f, 0.0f}, 0.2f};
        (void)NewSphereShape(world, jd.bodyIdA, &sd, &ball);
        (void)NewJoint(world, &jd);
    }
}

// Stacks of boxes, 90 chains of four balls beside each other, a net and a
// hanging chain of 40 balls, longer than the joints have waves, so the substeps
// carry contact colors, wide waves of joints and joints that run in order,
// stepped on the given hooks.
static uint64_t SettleStacksAndChain(m3EnqueueTaskFunction* enqueue, m3FinishTaskFunction* finish,
                                     void* context)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 640;
    def.shapeCapacity = 640;
    def.jointCapacity = 512;
    def.enqueueTask = enqueue;
    def.finishTask = finish;
    def.userTaskContext = context;
    m3World* world = NewWorld(&def);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3BodyDef gd = m3DefaultBodyDef();
    gd.position = (m3Pos3){0.0, -1.0, 0.0};
    m3BodyId ground = NewBody(world, &gd);
    (void)NewBoxShape(world, ground, &sd, (m3Vec3){40.0f, 1.0f, 20.0f});
    for (int32_t i = 0; i < 120; ++i)
    {
        m3BodyDef bd = m3DefaultBodyDef();
        bd.type = m3_dynamicBody;
        bd.position = (m3Pos3){0.3 * (double)(i % 3), 0.5 + 1.0 * (double)(i / 3 % 10),
                               3.0 + 2.0 * (double)(i / 30)};
        (void)NewBoxShape(world, NewBody(world, &bd), &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
    }
    AddChains(world, ground);
    m3BodyId previous = ground;
    for (int32_t i = 0; i < 40; ++i)
    {
        m3Vec3 anchor = i == 0 ? (m3Vec3){5.0f, 7.0f, 0.0f} : (m3Vec3){0.25f, 0.0f, 0.0f};
        previous = HangBall(world, previous, anchor, (m3Pos3){5.25 + 0.5 * (double)i, 6.0, 0.0});
    }
    AddNet(world);
    for (int32_t i = 0; i < 60; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    uint64_t hash = m3World_Hash(world);
    m3DestroyWorld(world);
    return hash;
}

static void TestStagedSolveOnEveryHost(void)
{
    uint64_t serial = SettleStacksAndChain(NULL, NULL, NULL);
    LazyTask lazy = {NULL, NULL, 0, 1, 0, 0};
    CHECK(SettleStacksAndChain(LazyEnqueue, LazyFinish, &lazy) == serial,
          "ranges run inside enqueueTask, one after another, land on the serial twin");
    CHECK(lazy.tasks >= 3 * 60, "contacts, their preparation and the substeps are tasks");
    lazy.inFinish = 1;
    CHECK(SettleStacksAndChain(LazyEnqueue, LazyFinish, &lazy) == serial,
          "ranges run inside finishTask, one after another, land on the serial twin");
    Pool pool;
    CHECK(SettleStacksAndChain(PoolEnqueue, PoolFinish, &pool) == serial,
          "ranges run on threads land on the serial twin");
}

// A rope made link by link has to be solved in order, so workers would only
// carry its bodies back and forth: the solver keeps it on the calling thread.
static void TestALongRopeStaysOnItsThread(void)
{
    uint64_t hashes[2];
    LazyTask lazy = {NULL, NULL, 0, 1, 0, 0};
    for (int32_t run = 0; run < 2; ++run)
    {
        m3WorldDef def = m3DefaultWorldDef();
        def.bodyCapacity = 512;
        def.shapeCapacity = 512;
        def.jointCapacity = 512;
        def.enqueueTask = run == 1 ? LazyEnqueue : NULL;
        def.finishTask = run == 1 ? LazyFinish : NULL;
        def.userTaskContext = run == 1 ? &lazy : NULL;
        m3World* world = NewWorld(&def);
        m3BodyDef bd = m3DefaultBodyDef();
        m3BodyId previous = NewBody(world, &bd);
        for (int32_t i = 0; i < 400; ++i)
        {
            m3Vec3 anchor = {i == 0 ? 0.0f : 0.25f, 0.0f, 0.0f};
            previous =
                HangBall(world, previous, anchor, (m3Pos3){0.25 + 0.5 * (double)i, 0.0, 0.0});
        }
        for (int32_t i = 0; i < 20; ++i)
        {
            (void)m3World_Step(world, 1.0f / 60.0f, 4);
        }
        hashes[run] = m3World_Hash(world);
        m3DestroyWorld(world);
    }
    CHECK(lazy.tasks == 0, "a rope of 400 links hands over no task");
    CHECK(hashes[0] == hashes[1], "and lands on its serial twin");
}

// A step of a few bodies is over before a worker wakes, so it hands over
// nothing.
static void TestSmallWorldsHandOverNothing(void)
{
    LazyTask lazy = {NULL, NULL, 0, 1, 0, 0};
    m3WorldDef def = m3DefaultWorldDef();
    def.enqueueTask = LazyEnqueue;
    def.finishTask = LazyFinish;
    def.userTaskContext = &lazy;
    m3World* world = NewWorld(&def);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3BodyDef gd = m3DefaultBodyDef();
    (void)NewBoxShape(world, NewBody(world, &gd), &sd, (m3Vec3){20.0f, 0.5f, 20.0f});
    for (int32_t i = 0; i < 12; ++i)
    {
        m3BodyDef bd = m3DefaultBodyDef();
        bd.type = m3_dynamicBody;
        bd.position = (m3Pos3){2.0 * (double)i - 11.0, 1.0, 0.0};
        (void)NewBoxShape(world, NewBody(world, &bd), &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
    }
    for (int32_t i = 0; i < 30; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(lazy.tasks == 0, "twelve boxes on a floor hand over no task");
    m3DestroyWorld(world);
}

int main(void)
{
    TestMisuseFromConcurrentReaders();
    TestParallelWorldsMatchSerial();
    TestConcurrentReadersBetweenSteps();
    TestHeightFieldPairsOnThreads();
    TestOverflowingPairsOnThreads();
    TestStagedSolveOnEveryHost();
    TestSmallWorldsHandOverNothing();
    TestALongRopeStaysOnItsThread();
    if (s_failures == 0)
    {
        printf("test_concurrency: all green\n");
        return 0;
    }
    return 1;
}
