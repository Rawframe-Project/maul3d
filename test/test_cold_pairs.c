// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Cold pairs: a pair of two shapes neither of which is on an awake body
// rides the broadphase's frozen buffer, which a restore rebuilds from the
// world it restores. A change that makes or breaks such a pair must reach
// the world it is made in the same way, or a restored world goes on
// differently from the one it was taken of. Each change below is made to
// a settled yard and to a twin restored from the yard's snapshot, and the
// two must reach the same bits. A full frozen buffer keeps the same pairs
// whatever order a freeze meets them in.

#include "helpers.h"
#include "test_harness.h"

#include "maul3d/body.h"
#include "maul3d/shape.h"

#include <stdio.h>
#include <stdlib.h>

enum
{
    k_crateCount = 6
};

typedef struct Yard
{
    m3World* world;
    m3BodyId floor;
    m3ShapeId floorShape;
    m3BodyId wall;       // a static body beside the crates
    m3ShapeId wallShape; // inside the first crate, collides with nothing
    m3BodyId platform;   // a kinematic box a crate sleeps on
    m3ShapeId shy;       // one of two touching crates kept apart by their group
    m3BodyId crates[k_crateCount];
} Yard;

static m3BodyId Crate(m3World* world, double x, double y, double z, int32_t group,
                      m3ShapeId* shapeOut)
{
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){x, y, z};
    m3BodyId body = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.groupIndex = group;
    m3ShapeId shape = NewBoxShape(world, body, &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
    if (shapeOut != NULL)
    {
        *shapeOut = shape;
    }
    return body;
}

static Yard BuildYard(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 32;
    def.shapeCapacity = 32;
    Yard y;
    y.world = NewWorld(&def);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3BodyDef fd = m3DefaultBodyDef();
    fd.position = (m3Pos3){0.0, -1.0, 0.0};
    y.floor = NewBody(y.world, &fd);
    y.floorShape = NewBoxShape(y.world, y.floor, &sd, (m3Vec3){20.0f, 1.0f, 20.0f});
    y.crates[0] = Crate(y.world, -4.0, 0.5, 0.0, 0, NULL);
    y.crates[1] = Crate(y.world, -4.0, 1.5, 0.0, 0, NULL);
    y.crates[2] = Crate(y.world, 0.0, 0.5, 0.0, -1, &y.shy);
    y.crates[3] = Crate(y.world, 1.0, 0.5, 0.0, -1, NULL);
    // A static wall shape inside the bottom crate, colliding with nothing.
    m3BodyDef wd = m3DefaultBodyDef();
    wd.position = (m3Pos3){-4.0, 0.5, 0.0};
    y.wall = NewBody(y.world, &wd);
    sd.maskBits = 0;
    y.wallShape = NewBoxShape(y.world, y.wall, &sd, (m3Vec3){0.2f, 0.2f, 0.2f});
    sd.maskBits = m3DefaultShapeDef().maskBits;
    // A kinematic platform at rest and a crate on it.
    m3BodyDef pd = m3DefaultBodyDef();
    pd.type = m3_kinematicBody;
    pd.position = (m3Pos3){5.0, 0.5, 0.0};
    y.platform = NewBody(y.world, &pd);
    (void)NewBoxShape(y.world, y.platform, &sd, (m3Vec3){1.0f, 0.5f, 1.0f});
    y.crates[4] = Crate(y.world, 5.0, 1.5, 0.0, 0, NULL);
    y.crates[5] = Crate(y.world, -8.0, 0.5, 0.0, 0, NULL);
    return y;
}

static void Step(m3World* world, int32_t steps)
{
    for (int32_t i = 0; i < steps; ++i)
    {
        CHECK(m3World_Step(world, 1.0f / 60.0f, 4) == m3_success, "the world steps");
    }
}

static bool CratesAsleep(const Yard* y)
{
    for (int32_t c = 0; c < k_crateCount; ++c)
    {
        if (m3Body_IsAwake(y->world, y->crates[c]))
        {
            return false;
        }
    }
    return true;
}

typedef void Change(m3World* world, const Yard* yard);

static void FloorPressesCrate(m3World* world, const Yard* y)
{
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.localPosition = (m3Vec3){-4.0f, 1.5f, 0.75f};
    (void)NewBoxShape(world, y->floor, &sd, (m3Vec3){0.3f, 0.3f, 0.3f});
}

static void PlaneRises(m3World* world, const Yard* y)
{
    m3ShapeDef sd = m3DefaultShapeDef();
    m3Plane plane = {{0.0f, 1.0f, 0.0f}, 1.1f};
    (void)NewPlaneShape(world, y->floor, &sd, &plane);
}

static void WallOpens(m3World* world, const Yard* y)
{
    CHECK(m3Shape_SetFilter(world, y->wallShape, 1ull, ~0ull, 0) == m3_success, "the wall opens");
}

static void FloorCloses(m3World* world, const Yard* y)
{
    CHECK(m3Shape_SetFilter(world, y->floorShape, 1ull, 0ull, 0) == m3_success, "the floor closes");
}

static void ShyJoin(m3World* world, const Yard* y)
{
    CHECK(m3Shape_SetFilter(world, y->shy, 1ull, ~0ull, 0) == m3_success, "the crates may touch");
}

static void FloorSinks(m3World* world, const Yard* y)
{
    m3Body_SetTransform(world, y->floor, (m3Pos3){0.0, -1.001, 0.0},
                        (m3Quat){0.0f, 0.0f, 0.0f, 1.0f});
}

static void FloorLeaves(m3World* world, const Yard* y)
{
    m3Body_SetTransform(world, y->floor, (m3Pos3){0.0, -100.0, 0.0},
                        (m3Quat){0.0f, 0.0f, 0.0f, 1.0f});
}

static void FloorDisabled(m3World* world, const Yard* y)
{
    m3Body_Enable(world, y->floor, false);
}

static void PlatformFreezes(m3World* world, const Yard* y)
{
    CHECK(m3Body_SetType(world, y->platform, m3_staticBody) == m3_success,
          "the platform turns static");
}

static void CrateFreezes(m3World* world, const Yard* y)
{
    CHECK(m3Body_SetType(world, y->crates[5], m3_staticBody) == m3_success,
          "a sleeping crate turns static");
}

static void CrateGrows(m3World* world, const Yard* y)
{
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.localPosition = (m3Vec3){0.0f, 0.0f, 0.75f};
    (void)NewBoxShape(world, y->crates[5], &sd, (m3Vec3){0.3f, 0.3f, 0.3f});
}

static void TestColdPairChangesSurviveRestore(void)
{
    static const struct
    {
        Change* change;
        const char* name;
    } changes[] = {
        {FloorPressesCrate, "a static shape is added into a sleeping crate"},
        {PlaneRises, "a plane is added under sleeping crates"},
        {WallOpens, "a static shape inside a sleeping crate starts to collide"},
        {FloorCloses, "the floor stops colliding"},
        {ShyJoin, "two touching sleeping crates start to collide"},
        {FloorSinks, "the floor moves a millimeter"},
        {FloorLeaves, "the floor moves away"},
        {FloorDisabled, "the floor is disabled"},
        {PlatformFreezes, "a kinematic platform turns static"},
        {CrateFreezes, "a sleeping crate on the floor turns static"},
        {CrateGrows, "a shape is added to a sleeping crate"},
    };
    for (size_t c = 0; c < sizeof(changes) / sizeof(changes[0]); ++c)
    {
        Yard yard = BuildYard();
        int32_t settled = 0;
        while (!CratesAsleep(&yard) && settled < 3000)
        {
            Step(yard.world, 1);
            ++settled;
        }
        CHECK(CratesAsleep(&yard), "the crates fall asleep");
        Step(yard.world, 3);
        int64_t size = SnapshotBytes(yard.world);
        void* bytes = malloc((size_t)size);
        CHECK(bytes != NULL && Snapshot(yard.world, bytes, size) == size, "the yard snapshots");
        Yard twin = BuildYard();
        CHECK(Restore(twin.world, bytes, size), "the twin restores");
        free(bytes);
        changes[c].change(yard.world, &yard);
        changes[c].change(twin.world, &twin);
        Step(yard.world, 30);
        Step(twin.world, 30);
        if (m3World_Hash(yard.world) != m3World_Hash(twin.world))
        {
            printf("  parted after: %s\n", changes[c].name);
        }
        CHECK(m3World_Hash(yard.world) == m3World_Hash(twin.world),
              "a restored yard goes on as the yard it was taken of");
        m3DestroyWorld(twin.world);
        m3DestroyWorld(yard.world);
    }
}

// A floor of touching boxes whose pair table holds 12, put to sleep at
// once: each freeze finds more cold pairs than the frozen buffer holds,
// in the order the tree meets them. The second heap rebuilds its tree
// first, so its freezes meet them in another order.
static m3World* BuildHeap(bool rebuildFirst)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 64;
    def.shapeCapacity = 64;
    def.pairCapacity = 12;
    m3World* world = NewWorld(&def);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3BodyDef fd = m3DefaultBodyDef();
    fd.position = (m3Pos3){0.0, -1.0, 0.0};
    (void)NewBoxShape(world, NewBody(world, &fd), &sd, (m3Vec3){20.0f, 1.0f, 20.0f});
    m3BodyId boxes[30];
    for (int32_t i = 0; i < 30; ++i)
    {
        m3BodyDef bd = m3DefaultBodyDef();
        bd.type = m3_dynamicBody;
        bd.position = (m3Pos3){1.0 * (double)(i % 6), 0.5, 1.0 * (double)(i / 6)};
        boxes[i] = NewBody(world, &bd);
        (void)NewBoxShape(world, boxes[i], &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
    }
    if (rebuildFirst)
    {
        CHECK(m3World_RebuildBroadphase(world) == m3_success, "the tree rebuilds");
    }
    for (int32_t i = 0; i < 30; ++i)
    {
        m3Body_SetAwake(world, boxes[i], false);
    }
    return world;
}

// A full frozen buffer keeps the lowest keys, as the pair table does, so
// a world keeps the same cold pairs whatever its tree's shape.
static void TestFullFrozenBufferKeepsTheLowestKeys(void)
{
    m3World* kept = BuildHeap(false);
    m3World* rebuilt = BuildHeap(true);
    bool parted = m3World_Hash(kept) != m3World_Hash(rebuilt);
    for (int32_t step = 0; step < 10; ++step)
    {
        (void)m3World_Step(kept, 1.0f / 60.0f, 4);
        (void)m3World_Step(rebuilt, 1.0f / 60.0f, 4);
        parted = parted || m3World_Hash(kept) != m3World_Hash(rebuilt);
    }
    CHECK(m3World_GetCounters(kept).pairsDropped > 0,
          "the steps find more pairs than the buffer holds");
    CHECK(!parted, "a full frozen buffer keeps the same pairs whatever the tree's shape");
    CHECK(m3World_GetCounters(kept).pairsDropped == m3World_GetCounters(rebuilt).pairsDropped,
          "and drops as many");
    m3DestroyWorld(rebuilt);
    m3DestroyWorld(kept);
}

// Two boxes sleep on a block each, in a world with room for one pair: the pair of the lower
// shapes is kept. The first box goes up, so there is room for the other's. The world that
// ran on finds it as one that was restored does, and counts each step's drop once.
static void TestARestoredWorldFindsTheSamePairs(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 4;
    def.shapeCapacity = 4;
    def.pairCapacity = 1;
    m3World* world = NewWorld(&def);
    m3World* restored = NewWorld(&def);
    m3ShapeDef sd = m3DefaultShapeDef();
    const m3Vec3 half = {0.5f, 0.5f, 0.5f};
    m3BodyId boxes[2];
    for (int32_t i = 0; i < 2; ++i)
    {
        m3BodyDef bd = m3DefaultBodyDef();
        bd.position = (m3Pos3){5.0 * (double)i, 0.0, 0.0};
        NewBoxShape(world, NewBody(world, &bd), &sd, half);
        bd.type = m3_dynamicBody;
        bd.position.y = 0.99;
        boxes[i] = NewBody(world, &bd);
        NewBoxShape(world, boxes[i], &sd, half);
        m3Body_SetAwake(world, boxes[i], false);
    }
    for (uint64_t step = 1; step <= 2; ++step)
    {
        CHECK(m3World_Step(world, 1.0f / 60.0f, 4) == m3_success, "a world short of pairs steps");
        CHECK(m3World_GetCounters(world).pairsDropped == step, "a step without room counts one");
    }
    m3Body_SetTransform(world, boxes[0], (m3Pos3){0.0, 9.0, 0.0}, (m3Quat){0.0f, 0.0f, 0.0f, 1.0f});
    m3Body_SetAwake(world, boxes[0], true);
    static uint8_t saved[1 << 20];
    for (int32_t step = 0; step < 3; ++step)
    {
        int64_t size = Snapshot(world, saved, (int64_t)sizeof(saved));
        CHECK(size > 0 && Restore(restored, saved, size), "the world is saved and restored");
        CHECK(m3World_Step(world, 1.0f / 60.0f, 4) == m3_success, "it steps on");
        CHECK(m3World_Step(restored, 1.0f / 60.0f, 4) == m3_success, "so does the restored one");
        CHECK(m3World_Hash(world) == m3World_Hash(restored), "to the same bits");
    }
    m3ContactData contact;
    CHECK(m3World_GetContactData(world, &contact, 1) == 1, "the other box touches its block");
    CHECK(m3World_GetCounters(world).pairsDropped == 2, "and nothing more is dropped");
    m3DestroyWorld(restored);
    m3DestroyWorld(world);
}

// Saves the world, restores it in another and steps both. They have to agree, and so has
// the count of the pairs that found no room. Returns that count.
static uint64_t StepBoth(m3World* world, m3World* restored, float dt)
{
    static uint8_t saved[1 << 20];
    int64_t size = Snapshot(world, saved, (int64_t)sizeof(saved));
    CHECK(size > 0 && Restore(restored, saved, size), "the world is saved and restored");
    uint64_t before = m3World_GetCounters(world).pairsDropped;
    uint64_t restoredBefore = m3World_GetCounters(restored).pairsDropped;
    CHECK(m3World_Step(world, dt, 4) == m3_success, "it steps on");
    CHECK(m3World_Step(restored, dt, 4) == m3_success, "so does the restored one");
    CHECK(m3World_Hash(world) == m3World_Hash(restored), "both have the same bits");
    uint64_t drops = m3World_GetCounters(world).pairsDropped - before;
    CHECK(m3World_GetCounters(restored).pairsDropped - restoredBefore == drops,
          "both drop as many pairs");
    return drops;
}

static m3BodyId BoxAt(m3World* world, m3BodyType type, double x, double y)
{
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = type;
    bd.position = (m3Pos3){x, y, 0.0};
    m3BodyId body = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    NewBoxShape(world, body, &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
    return body;
}

// A box sleeps on a block and one that is awake floats beside it, clear of the block. There
// is room for the pair of the first two. The other pair is the step's own to count.
static void TestAPairWithABodyAwakeCountsOnce(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.pairCapacity = 1;
    def.gravity = (m3Vec3){0.0f, 0.0f, 0.0f};
    m3World* world = NewWorld(&def);
    m3World* restored = NewWorld(&def);
    BoxAt(world, m3_staticBody, 0.0, 0.0);
    m3BodyId sleeper = BoxAt(world, m3_dynamicBody, 0.0, 0.99);
    m3Body_SetAwake(world, sleeper, false);
    BoxAt(world, m3_dynamicBody, 1.03, 1.5);
    CHECK(StepBoth(world, restored, 1.0f / 60.0f) == 1, "one pair has no room, and counts once");
    m3DestroyWorld(restored);
    m3DestroyWorld(world);
}

// A tall box that sleeps beside a block is pushed from it by a slow and heavy one, which lies
// clear of the block. The step is so long that the box wakes, moves and falls asleep in it.
// Its pair with the block ends there.
static void TestALongStepLeavesNoPairBehind(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.gravity = (m3Vec3){0.0f, 0.0f, 0.0f};
    m3World* world = NewWorld(&def);
    m3World* restored = NewWorld(&def);
    BoxAt(world, m3_staticBody, 0.0, 0.0);
    const m3MotionLocks upright = {.angularX = true, .angularY = true, .angularZ = true};
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.motionLocks = upright;
    bd.position.x = 1.0;
    m3BodyId sleeper = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.density = 10.0f;
    NewBoxShape(world, sleeper, &sd, (m3Vec3){0.5f, 2.0f, 0.5f});
    m3Body_SetAwake(world, sleeper, false);
    bd.position = (m3Pos3){0.0, 1.2, 0.0};
    bd.linearVelocity.x = 0.03f;
    sd.density = 5000.0f;
    NewBoxShape(world, NewBody(world, &bd), &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
    (void)StepBoth(world, restored, 3.0f);
    double moved = m3Body_GetPosition(world, sleeper).x - 1.0;
    CHECK(moved > 0.05 && !m3Body_IsAwake(world, sleeper), "it wakes, moves and sleeps again");
    (void)StepBoth(world, restored, 3.0f);
    m3DestroyWorld(restored);
    m3DestroyWorld(world);
}

static uint32_t s_seed;

static uint32_t Next(void)
{
    s_seed = s_seed * 1664525u + 1013904223u;
    return s_seed >> 8;
}

static double Between(double low, double high)
{
    return low + (high - low) * (double)(Next() % 10000u) / 10000.0;
}

enum
{
    k_heap = 24
};

typedef struct Heap
{
    m3World* world;
    m3BodyId bodies[k_heap];
    m3ShapeId shapes[k_heap];
} Heap;

// Balls, some of them far from the origin of their body and a sixth of them static.
static void FillHeap(Heap* heap)
{
    m3ShapeDef sd = m3DefaultShapeDef();
    for (int32_t i = 0; i < k_heap; ++i)
    {
        m3BodyDef bd = m3DefaultBodyDef();
        bd.type = i % 6 != 0 ? m3_dynamicBody : m3_staticBody;
        double off = i % 3 != 0 ? 0.0 : Between(-4.0, 4.0);
        bd.position = (m3Pos3){Between(-2.0, 2.0) - off, Between(0.0, 2.0), Between(-2.0, 2.0)};
        heap->bodies[i] = NewBody(heap->world, &bd);
        const m3Sphere ball = {{(float)off, 0.0f, 0.0f}, 0.4f};
        heap->shapes[i] = NewSphereShape(heap->world, heap->bodies[i], &sd, &ball);
    }
}

// What a game may do to one body between two steps, by chance.
typedef struct Call
{
    uint32_t kind;
    int32_t which;
    m3Pos3 to;
    m3Sphere ball;
} Call;

static Call NextCall(void)
{
    Call call;
    call.kind = Next() % 5u;
    call.which = (int32_t)(Next() % (uint32_t)k_heap);
    call.to = (m3Pos3){Between(-3.0, 3.0), Between(0.0, 3.0), Between(-3.0, 3.0)};
    call.ball = (m3Sphere){{(float)Between(-4.0, 4.0), 0.0f, 0.0f}, (float)Between(0.2, 0.9)};
    return call;
}

static void Make(const Heap* heap, const Call* call, bool allSleep)
{
    m3BodyId body = heap->bodies[call->which];
    if (call->kind < 2u)
    {
        m3Body_SetTransform(heap->world, body, call->to, (m3Quat){0.0f, 0.0f, 0.0f, 1.0f});
    }
    if (call->kind == 2u)
    {
        CHECK(m3Shape_SetSphere(heap->world, heap->shapes[call->which], &call->ball) == m3_success,
              "a ball gets another size");
    }
    for (int32_t i = 0; i < k_heap && allSleep; ++i)
    {
        m3Body_SetAwake(heap->world, heap->bodies[i], false);
    }
    if (call->kind == 1u || call->kind == 3u)
    {
        m3Body_SetAwake(heap->world, body, false);
    }
}

// Balls in a heap are moved, changed and sent to sleep by chance, in one world and in its
// twin, which is restored from the first now and then. Half the worlds are short of pairs.
// Both step to the same bits all the time.
static void TestRestoredTwinsOfHeaps(void)
{
    enum
    {
        WORLDS = 100
    };
    static uint8_t saved[1 << 20];
    int32_t parted = 0;
    for (int32_t n = 0; n < WORLDS; ++n)
    {
        s_seed = 77u + 7919u * (uint32_t)n;
        m3WorldDef def = m3DefaultWorldDef();
        def.bodyCapacity = k_heap;
        def.shapeCapacity = k_heap;
        def.pairCapacity = n % 2 == 0 ? 8 + (int32_t)(Next() % 40u) : 300;
        Heap heap = {.world = NewWorld(&def)};
        FillHeap(&heap);
        Heap twin = heap;
        twin.world = NewWorld(&def);
        bool same = true;
        for (int32_t step = 0; step < 60; ++step)
        {
            Call call = NextCall();
            Make(&heap, &call, step % 5 == 0);
            if (step > 0)
            {
                Make(&twin, &call, step % 5 == 0);
            }
            if (step % 7 == 0)
            {
                int64_t size = Snapshot(heap.world, saved, (int64_t)sizeof(saved));
                same = same && size > 0 && Restore(twin.world, saved, size);
            }
            (void)m3World_Step(heap.world, 1.0f / 60.0f, 4);
            (void)m3World_Step(twin.world, 1.0f / 60.0f, 4);
            same = same && m3World_Hash(heap.world) == m3World_Hash(twin.world);
        }
        parted += same ? 0 : 1;
        m3DestroyWorld(twin.world);
        m3DestroyWorld(heap.world);
    }
    if (parted > 0)
    {
        printf("%d of %d worlds part from their restored twins\n", parted, WORLDS);
    }
    CHECK(parted == 0, "a restored heap steps as the one that runs on");
}

int main(void)
{
    TestColdPairChangesSurviveRestore();
    TestFullFrozenBufferKeepsTheLowestKeys();
    TestARestoredWorldFindsTheSamePairs();
    TestAPairWithABodyAwakeCountsOnce();
    TestALongStepLeavesNoPairBehind();
    TestRestoredTwinsOfHeaps();
    if (s_failures == 0)
    {
        printf("test_cold_pairs: all checks passed\n");
    }
    return s_failures == 0 ? 0 : 1;
}
