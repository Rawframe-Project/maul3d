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
        int64_t size = m3World_GetSnapshotSize(yard.world);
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
    CHECK(m3World_GetCounters(kept).pairsDropped > 0,
          "the freezes find more pairs than the buffer holds");
    bool parted = m3World_Hash(kept) != m3World_Hash(rebuilt);
    for (int32_t step = 0; step < 10; ++step)
    {
        (void)m3World_Step(kept, 1.0f / 60.0f, 4);
        (void)m3World_Step(rebuilt, 1.0f / 60.0f, 4);
        parted = parted || m3World_Hash(kept) != m3World_Hash(rebuilt);
    }
    CHECK(!parted, "a full frozen buffer keeps the same pairs whatever the tree's shape");
    CHECK(m3World_GetCounters(kept).pairsDropped == m3World_GetCounters(rebuilt).pairsDropped,
          "and drops as many");
    m3DestroyWorld(rebuilt);
    m3DestroyWorld(kept);
}

int main(void)
{
    TestColdPairChangesSurviveRestore();
    TestFullFrozenBufferKeepsTheLowestKeys();
    if (s_failures == 0)
    {
        printf("test_cold_pairs: all checks passed\n");
    }
    return s_failures == 0 ? 0 : 1;
}
