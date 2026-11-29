// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Still pairs: once both bodies of a pair have sat still at one pose
// through two narrowphase passes, the pair keeps its manifold instead of
// rebuilding it (src/narrowphase.c), and builds with assertions check
// every kept manifold against a rebuild. A settled pile reaches that
// state; a world restored from its snapshot starts over, rebuilding
// every pair, and both must reach the same bits through every change
// that reaches a still body or its pairs: a part's density moving the
// center, a sphere's radius, a shape added to the static floor, the
// floor moved, and a push.

#include "helpers.h"
#include "test_harness.h"
#include "world_internal.h"

#include <stdio.h>
#include <stdlib.h>

typedef struct Pile
{
    m3World* world;
    m3BodyId floor;
    m3BodyId dumbbell;
    m3ShapeId bell;   // one of the dumbbell's two boxes
    m3ShapeId pebble; // a sphere
    m3BodyId tower;   // a box at the bottom of a tower
} Pile;

static m3WorldDef PileDef(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 64;
    def.shapeCapacity = 64;
    return def;
}

static m3BodyId Dynamic(m3World* world, double x, double y, double z)
{
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){x, y, z};
    return NewBody(world, &bd);
}

static Pile BuildPile(void)
{
    m3WorldDef def = PileDef();
    Pile p;
    p.world = NewWorld(&def);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3BodyDef fd = m3DefaultBodyDef();
    fd.position = (m3Pos3){0.0, -1.0, 0.0};
    p.floor = NewBody(p.world, &fd);
    (void)NewBoxShape(p.world, p.floor, &sd, (m3Vec3){20.0f, 1.0f, 20.0f});
    for (int32_t t = 0; t < 4; ++t)
    {
        for (int32_t level = 0; level < 3; ++level)
        {
            m3BodyId box = Dynamic(p.world, -4.0 + 2.5 * (double)t, 0.5 + 1.0 * (double)level, 0.0);
            (void)NewBoxShape(p.world, box, &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
            if (t == 0 && level == 0)
            {
                p.tower = box;
            }
        }
    }
    for (int32_t k = 0; k < 4; ++k)
    {
        m3BodyId ball = Dynamic(p.world, -4.0 + 2.5 * (double)k, 0.4, 3.0);
        m3Sphere sphere = {{0.0f, 0.0f, 0.0f}, 0.4f};
        m3ShapeId shape = NewSphereShape(p.world, ball, &sd, &sphere);
        if (k == 0)
        {
            p.pebble = shape;
        }
        m3BodyId rod = Dynamic(p.world, -4.0 + 2.5 * (double)k, 0.3, -3.0);
        m3Capsule capsule = {{-0.5f, 0.0f, 0.0f}, {0.5f, 0.0f, 0.0f}, 0.3f};
        (void)NewCapsuleShape(p.world, rod, &sd, &capsule);
    }
    // Two boxes off the body's origin: a density change moves the center,
    // and with it every anchor of the body's manifolds.
    p.dumbbell = Dynamic(p.world, 0.0, 0.5, 6.0);
    sd.localPosition = (m3Vec3){-0.8f, 0.0f, 0.0f};
    p.bell = NewBoxShape(p.world, p.dumbbell, &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
    sd.localPosition = (m3Vec3){0.8f, 0.0f, 0.0f};
    (void)NewBoxShape(p.world, p.dumbbell, &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
    return p;
}

static void Step(m3World* world, int32_t steps)
{
    for (int32_t i = 0; i < steps; ++i)
    {
        CHECK(m3World_Step(world, 1.0f / 60.0f, 4) == m3_success, "the world steps");
    }
}

// Whether every live body has sat still through two passes.
static bool AllStill(const m3World* world)
{
    for (int32_t b = 0; b < world->bodies.bodyPool.maxIndex; ++b)
    {
        if (world->bodies.bodyPool.alive[b] != 0 && world->bodies.stillPasses[b] < 2)
        {
            return false;
        }
    }
    return true;
}

static bool NoneStill(const m3World* world)
{
    for (int32_t b = 0; b < world->bodies.bodyPool.maxIndex; ++b)
    {
        if (world->bodies.bodyPool.alive[b] != 0 && world->bodies.stillPasses[b] != 0)
        {
            return false;
        }
    }
    return true;
}

// The same change in the pile that keeps its manifolds and in the one
// that rebuilds them, then the same steps.
typedef void Change(m3World* world, const Pile* pile);

static void HeavierBell(m3World* world, const Pile* pile)
{
    CHECK(m3Shape_SetDensity(world, pile->bell, 3.0f) == m3_success, "the bell is heavier");
}

static void SmallerPebble(m3World* world, const Pile* pile)
{
    m3Sphere sphere = {{0.0f, 0.0f, 0.0f}, 0.3f};
    CHECK(m3Shape_SetSphere(world, pile->pebble, &sphere) == m3_success, "the pebble shrinks");
}

static void LowerFloor(m3World* world, const Pile* pile)
{
    m3Body_SetTransform(world, pile->floor, (m3Pos3){0.0, -1.001, 0.0},
                        (m3Quat){0.0f, 0.0f, 0.0f, 1.0f});
}

static void FloorGrows(m3World* world, const Pile* pile)
{
    // A shape added to the static floor wakes nothing, and rebuilds the
    // floor's mass data.
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.localPosition = (m3Vec3){15.0f, 1.5f, 15.0f};
    (void)NewBoxShape(world, pile->floor, &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
}

static void PushTower(m3World* world, const Pile* pile)
{
    m3Body_ApplyLinearImpulse(world, pile->tower, (m3Vec3){3.0f, 0.0f, 0.0f});
}

static void TestStillPairsKeepTheirBits(void)
{
    Pile kept = BuildPile();
    int32_t settled = 0;
    while (m3World_GetCounters(kept.world).awakeCount > 0 && settled < 3000)
    {
        Step(kept.world, 1);
        ++settled;
    }
    CHECK(m3World_GetCounters(kept.world).awakeCount == 0, "the pile falls asleep");
    Step(kept.world, 3);
    CHECK(AllStill(kept.world), "every body has sat still through two passes: pairs are kept");

    int64_t size = m3World_GetSnapshotSize(kept.world);
    uint8_t* snap = (uint8_t*)malloc((size_t)size);
    CHECK(snap != NULL && Snapshot(kept.world, snap, size) == size, "snapshot taken");
    if (snap == NULL)
    {
        m3DestroyWorld(kept.world);
        return;
    }
    m3WorldDef def = PileDef();
    Pile rebuilt = kept;
    rebuilt.world = NewWorld(&def);
    CHECK(Restore(rebuilt.world, snap, size), "the snapshot restores");
    free(snap);
    CHECK(NoneStill(rebuilt.world), "a restored world rebuilds every pair at first");
    CHECK(m3World_Hash(rebuilt.world) == m3World_Hash(kept.world), "the twins start equal");

    static const struct
    {
        Change* change;
        const char* name;
    } changes[] = {
        {HeavierBell, "a part's density moves the center of a still body"},
        {SmallerPebble, "a still sphere's radius changes"},
        {FloorGrows, "a shape is added to the static floor"},
        {LowerFloor, "the static floor moves"},
        {PushTower, "a push wakes a tower"},
    };
    for (size_t c = 0; c < sizeof(changes) / sizeof(changes[0]); ++c)
    {
        Step(kept.world, 4);
        Step(rebuilt.world, 4);
        changes[c].change(kept.world, &kept);
        changes[c].change(rebuilt.world, &rebuilt);
        Step(kept.world, 30);
        Step(rebuilt.world, 30);
        if (m3World_Hash(kept.world) != m3World_Hash(rebuilt.world))
        {
            printf("  parted after: %s\n", changes[c].name);
        }
        CHECK(m3World_Hash(kept.world) == m3World_Hash(rebuilt.world),
              "kept and rebuilt manifolds reach the same bits");
    }
    m3DestroyWorld(rebuilt.world);
    m3DestroyWorld(kept.world);
}

int main(void)
{
    TestStillPairsKeepTheirBits();
    if (s_failures == 0)
    {
        printf("test_still_pairs: all checks passed\n");
    }
    return s_failures == 0 ? 0 : 1;
}
