// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The task hook docs ask for 64 KiB of stack on the threads that run
// ranges, and say how much of it the narrow phase's deepest call takes.
// Bodies on a mesh, a height field grid and a voxel chunk step on threads
// whose stacks are filled with a pattern, and what is left of it says how
// deep the deepest range went. The stacks are larger than the docs ask for:
// some hosts refuse one so small, and a range that goes too deep shows as a
// number and not as a crash. Every world lands on its serial twin's bits. A
// mesh pair once kept two 128 KiB arrays on the stack.

// glibc declares pthread_attr_setstack only for a POSIX that has it; musl,
// Bionic and macOS always do.
#define _POSIX_C_SOURCE 200809L

#include "helpers.h"
#include "test_harness.h"

#include <pthread.h>
#include <stdio.h>
#include <string.h>

#define POOL_WORKERS 4
#define STACK_BYTES  (256 * 1024)
#define PATTERN      0xA5
// What the docs promise of the deepest call.
#ifdef __OPTIMIZE__
#define DEEPEST_BYTES (48 * 1024)
#else
#define DEEPEST_BYTES (56 * 1024)
#endif
#define CHUNK_DIM 16

typedef struct PoolRange
{
    m3TaskFunction* task;
    void* taskContext;
    int32_t start;
    int32_t end;
    uint8_t* stack;
    ptrdiff_t depth; // how far the range went below its first frame
} PoolRange;

static _Alignas(65536) uint8_t s_stacks[POOL_WORKERS][STACK_BYTES];

typedef struct Pool
{
    PoolRange ranges[POOL_WORKERS];
    pthread_t threads[POOL_WORKERS];
    int32_t threadCount;
    ptrdiff_t deepest;
    bool failed;
} Pool;

static void* PoolMain(void* arg)
{
    PoolRange* r = (PoolRange*)arg;
    const uint8_t* first = (const uint8_t*)__builtin_frame_address(0);
    r->task(r->start, r->end, r->taskContext);
    ptrdiff_t untouched = 0;
    while (untouched < STACK_BYTES && r->stack[untouched] == PATTERN)
    {
        ++untouched;
    }
    r->depth = first - (r->stack + untouched);
    return NULL;
}

// Every range runs on a thread of its own with a stack of the pattern.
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
        pool->ranges[rangeCount] =
            (PoolRange){task, taskContext, start, end, s_stacks[rangeCount], 0};
        rangeCount += 1;
    }
    pool->ranges[rangeCount - 1].end = itemCount;
    pool->threadCount = 0;
    for (int32_t k = 0; k < rangeCount; ++k)
    {
        memset(s_stacks[k], PATTERN, sizeof(s_stacks[k]));
        pthread_attr_t attr;
        bool runs = pthread_attr_init(&attr) == 0;
        if (runs)
        {
            runs = pthread_attr_setstack(&attr, s_stacks[k], STACK_BYTES) == 0 &&
                   pthread_create(&pool->threads[pool->threadCount], &attr, PoolMain,
                                  &pool->ranges[k]) == 0;
            pool->failed |= pthread_attr_destroy(&attr) != 0;
        }
        if (!runs)
        {
            pool->failed = true;
            pool->ranges[k].task(pool->ranges[k].start, pool->ranges[k].end, taskContext);
            continue;
        }
        pool->threadCount += 1;
    }
    return pool;
}

static void PoolFinish(void* userTask, void* userContext)
{
    (void)userContext;
    Pool* pool = (Pool*)userTask;
    for (int32_t k = 0; k < pool->threadCount; ++k)
    {
        pool->failed |= pthread_join(pool->threads[k], NULL) != 0;
        ptrdiff_t depth = pool->ranges[k].depth;
        pool->deepest = depth > pool->deepest ? depth : pool->deepest;
    }
}

enum
{
    FloorMesh,
    FloorFineMesh, // more triangles under a box than fit a list
    FloorHeightField,
    FloorVoxels,
    FloorCount
};

static const char* const kFloorNames[FloorCount] = {"a mesh", "a finely cut mesh",
                                                    "a height field grid", "a voxel chunk"};

// Boxes resting on a floor of one kind, stepped serially or on the pool.
static uint64_t Settle(int32_t floor, Pool* pool)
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
    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &gd);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3ShapeId shape = m3_nullShapeId;
    if (floor == FloorMesh)
    {
        static const m3Vec3 quad[4] = {
            {0.0f, 0.0f, 0.0f}, {16.0f, 0.0f, 0.0f}, {16.0f, 0.0f, 16.0f}, {0.0f, 0.0f, 16.0f}};
        static const uint16_t tris[6] = {0, 2, 1, 0, 3, 2};
        (void)m3CreateMeshShape(world, ground, &sd, quad, 4, tris, 2, &shape);
    }
    else if (floor == FloorFineMesh)
    {
        static const float flat[M3_MAX_HEIGHTFIELD_MESH_SIZE * M3_MAX_HEIGHTFIELD_MESH_SIZE];
        (void)m3CreateHeightFieldMeshShape(world, ground, &sd, flat, M3_MAX_HEIGHTFIELD_MESH_SIZE,
                                           M3_MAX_HEIGHTFIELD_MESH_SIZE, 0.25f, &shape);
    }
    else if (floor == FloorHeightField)
    {
        // Two fields, so that the boxes across their seam take the longest
        // way through the narrow phase.
        static float heights[17 * 17];
        for (int32_t field = 0; field < 2; ++field)
        {
            for (int32_t i = 0; i < 17 * 17; ++i)
            {
                heights[i] = 0.05f * (float)(((i + 16 * field) * 7) % 5);
            }
            sd.localPosition = (m3Vec3){16.0f * (float)field, 0.0f, 0.0f};
            shape = NewHeightFieldShape(world, ground, &sd, heights, 17, 17, 1.0f);
        }
        sd.localPosition = (m3Vec3){0.0f, 0.0f, 0.0f};
    }
    else
    {
        static uint8_t voxels[CHUNK_DIM * CHUNK_DIM * CHUNK_DIM];
        memset(voxels, 0, sizeof(voxels));
        memset(voxels, 1, CHUNK_DIM * CHUNK_DIM); // the bottom layer, a meter thick
        (void)m3CreateVoxelChunkShape(world, ground, &sd, voxels, NULL, 1.0f, &shape);
    }
    CHECK(shape.index1 != 0, "the floor creates");
    int32_t across = floor == FloorFineMesh ? 5 : 10; // that mesh is 7.75 m wide
    for (int32_t i = 0; i < across * across; ++i)
    {
        m3BodyDef bd = m3DefaultBodyDef();
        bd.type = m3_dynamicBody;
        bd.position = (m3Pos3){(floor == FloorHeightField ? 8.5 : 1.0) + 1.5 * (double)(i % across),
                               floor == FloorVoxels ? 1.3 : 0.5, 1.0 + 1.5 * (double)(i / across)};
        float half = floor == FloorFineMesh ? 0.7f : 0.25f;
        NewBoxShape(world, NewBody(world, &bd), &sd, (m3Vec3){half, 0.25f, half});
    }
    for (int32_t i = 0; i < 20; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(m3World_GetCounters(world).contactCount >= across * across,
          "every box rests on the floor");
    uint64_t hash = m3World_Hash(world);
    m3DestroyWorld(world);
    return hash;
}

int main(void)
{
    for (int32_t floor = 0; floor < FloorCount; ++floor)
    {
        Pool pool;
        memset(&pool, 0, sizeof(pool));
        uint64_t serial = Settle(floor, NULL);
        uint64_t threaded = Settle(floor, &pool);
        printf("M3_SMALLSTACK %s: %s, %.1f KiB at the deepest\n", kFloorNames[floor],
               threaded == serial ? "same bits" : "DIFFERENT BITS", (double)pool.deepest / 1024.0);
        CHECK(!pool.failed, "every range got a thread and its stack");
        CHECK(threaded == serial, "a narrow phase on threads lands on its serial twin");
        CHECK(pool.deepest > 0 && pool.deepest < DEEPEST_BYTES,
              "no range goes deeper than the docs say");
    }
    if (s_failures == 0)
    {
        printf("test_smallstack: all passed\n");
        return 0;
    }
    printf("test_smallstack: %d FAILURES\n", s_failures);
    return 1;
}
