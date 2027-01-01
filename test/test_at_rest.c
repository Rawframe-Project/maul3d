// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// What rests costs a step next to nothing, since the step leaves alone what cannot have
// changed. A world that was just restored has nothing to go by and looks at everything. So
// one that runs is held against a twin that is restored from it before every step: where
// the first leaves out too much, the two part.

#include "helpers.h"
#include "test_harness.h"

#include "maul3d/joint.h"

#include <stdio.h>
#include <string.h>

enum
{
    k_loose = 14,
    k_grid = 9,
    k_room = 1 << 21
};

static uint32_t s_seed;

static uint32_t Next(void)
{
    s_seed = s_seed * 1664525u + 1013904223u;
    return s_seed >> 8;
}

static float Between(float low, float high)
{
    return low + (high - low) * (float)(Next() % 10000u) / 10000.0f;
}

typedef struct Yard
{
    m3World* world;
    m3BodyId ground;
    m3ShapeId chunk; // the one that is dug in, of a ground of chunks
    m3BodyId beside; // the body of the other
    m3BodyId loose[k_loose];
    m3ShapeId shapes[k_loose];
} Yard;

static void MeshGround(const Yard* yard)
{
    static m3Vec3 points[k_grid * k_grid];
    static uint16_t corners[(k_grid - 1) * (k_grid - 1) * 6];
    int32_t count = 0;
    for (int32_t i = 0; i < k_grid * k_grid; ++i)
    {
        int32_t x = i % k_grid;
        int32_t z = i / k_grid;
        points[i] = (m3Vec3){(float)x - 4.0f, Between(-0.15f, 0.0f), (float)z - 4.0f};
        if (x + 1 < k_grid && z + 1 < k_grid)
        {
            const int32_t square[6] = {i, i + k_grid, i + 1, i + 1, i + k_grid, i + k_grid + 1};
            for (int32_t k = 0; k < 6; ++k)
            {
                corners[count++] = (uint16_t)square[k];
            }
        }
    }
    m3ShapeDef sd = m3DefaultShapeDef();
    NewMeshShape(yard->world, yard->ground, &sd, points, k_grid * k_grid, corners, count / 3);
}

// Two chunks of cells of half a meter, side by side.
static void ChunkGround(Yard* yard)
{
    static uint8_t full[16 * 16 * 16];
    memset(full, 1, sizeof(full));
    m3ShapeDef sd = m3DefaultShapeDef();
    yard->chunk = NewVoxelChunkShape(yard->world, yard->ground, &sd, full, NULL, 0.5f);
    m3BodyDef bd = m3DefaultBodyDef();
    bd.position = (m3Pos3){0.0, -8.0, -4.0};
    yard->beside = NewBody(yard->world, &bd);
    NewVoxelChunkShape(yard->world, yard->beside, &sd, full, NULL, 0.5f);
}

// Crates and balls over a floor, a mesh or voxels. Every sixth stands.
static void FillYard(Yard* yard, int32_t kind)
{
    m3ShapeDef sd = m3DefaultShapeDef();
    m3BodyDef bd = m3DefaultBodyDef();
    bd.position = kind == 2 ? (m3Pos3){-8.0, -8.0, -4.0} : (m3Pos3){0.0, 0.0, 0.0};
    yard->ground = NewBody(yard->world, &bd);
    if (kind == 0)
    {
        sd.localPosition.y = -1.0f;
        NewBoxShape(yard->world, yard->ground, &sd, (m3Vec3){6.0f, 1.0f, 6.0f});
        sd.localPosition.y = 0.0f;
    }
    else if (kind == 1)
    {
        MeshGround(yard);
    }
    else
    {
        ChunkGround(yard);
    }
    for (int32_t i = 0; i < k_loose; ++i)
    {
        bd = m3DefaultBodyDef();
        bd.type = i % 6 != 0 ? m3_dynamicBody : m3_staticBody;
        bd.enableBullet = i % 4 == 1;
        bd.position = (m3Pos3){(double)Between(-1.5f, 1.5f), (double)Between(0.3f, 2.5f),
                               (double)Between(-1.5f, 1.5f)};
        yard->loose[i] = NewBody(yard->world, &bd);
        const m3Sphere ball = {{0.0f, 0.0f, 0.0f}, 0.35f};
        yard->shapes[i] =
            i % 2 != 0 ? NewSphereShape(yard->world, yard->loose[i], &sd, &ball)
                       : NewBoxShape(yard->world, yard->loose[i], &sd, (m3Vec3){0.4f, 0.3f, 0.35f});
    }
}

// What a game may do between two steps, by chance.
static void DoSomething(const Yard* yard)
{
    m3World* world = yard->world;
    int32_t i = (int32_t)(Next() % (uint32_t)k_loose);
    int32_t other = (i + 1 + (int32_t)(Next() % (uint32_t)(k_loose - 1))) % k_loose;
    m3Pos3 to = {(double)Between(-2.0f, 2.0f), (double)Between(0.2f, 3.0f),
                 (double)Between(-2.0f, 2.0f)};
    m3SphericalJointDef jd;
    bool ground = yard->chunk.index1 != 0 && Next() % 2u == 0;
    switch (ground ? 7u + Next() % 2u : Next() % 7u)
    {
    case 0:
        m3Body_SetTransform(world, yard->loose[i], to, (m3Quat){0.0f, 0.0f, 0.0f, 1.0f});
        break;
    case 1:
        m3Body_SetAwake(world, yard->loose[i], false);
        break;
    case 2: // to sleep and awake again before a step has seen it
        m3Body_SetAwake(world, yard->loose[i], false);
        m3Body_SetAwake(world, yard->loose[i], true);
        break;
    case 3:
        m3Body_SetLinearVelocity(world, yard->loose[i],
                                 (m3Vec3){Between(-4.0f, 4.0f), 0.0f, Between(-4.0f, 4.0f)});
        break;
    case 4:
        (void)m3Body_SetType(world, yard->loose[i], (m3BodyType)(Next() % 3u));
        break;
    case 5: // it breaks at once, or in a step with shorter substeps, and wakes both
        jd = m3DefaultSphericalJointDef();
        jd.bodyIdA = yard->loose[i];
        jd.bodyIdB = yard->loose[other];
        jd.enableConnectedCollision = true;
        m3Joint_SetBreakLimits(world, NewSphericalJoint(world, &jd),
                               Next() % 2u == 0 ? 1.0f : Between(1.0f, 200.0f), 1.0e6f);
        break;
    case 7:
        to = (m3Pos3){Next() % 4u != 0 ? 0.0 : 0.25, -8.0, -4.0};
        m3Body_SetTransform(world, yard->beside, to, (m3Quat){0.0f, 0.0f, 0.0f, 1.0f});
        break;
    case 8: // beside the other chunk
        (void)m3VoxelChunkShape_ClearVoxel(world, yard->chunk, 12 + (int32_t)(Next() % 4u), 15,
                                           4 + (int32_t)(Next() % 8u));
        break;
    default:
        break;
    }
    for (int32_t k = 0; k < k_loose && Next() % 8u == 0; ++k)
    {
        m3Body_SetAwake(world, yard->loose[k], false);
    }
}

M3_NODISCARD static bool SameContacts(const m3World* a, const m3World* b)
{
    static m3ContactData data[2][512];
    memset(data, 0, sizeof(data));
    int32_t count = m3World_GetContactData(a, data[0], 512);
    m3ContactEvents one = m3World_GetContactEvents(a);
    m3ContactEvents two = m3World_GetContactEvents(b);
    return count <= 512 && m3World_GetContactData(b, data[1], 512) == count &&
           memcmp(data[0], data[1], (size_t)count * sizeof(data[0][0])) == 0 &&
           one.beginCount == two.beginCount && one.endCount == two.endCount &&
           (one.beginCount == 0 ||
            memcmp(one.beginEvents, two.beginEvents,
                   (size_t)one.beginCount * sizeof(*one.beginEvents)) == 0) &&
           (one.endCount == 0 || memcmp(one.endEvents, two.endEvents,
                                        (size_t)one.endCount * sizeof(*one.endEvents)) == 0);
}

static void TestARunningWorldLeavesNothingOut(void)
{
    // Of 4,900 worlds nine that between them part for each of eleven broken passes, which leave
    // out too much. Three have no room for all pairs, on a box, on a mesh and on chunks. All of
    // them would take minutes under the sanitizers.
    static const int32_t worlds[9] = {7, 11, 68, 128, 281, 1452, 2629, 3878, 4227};
    static uint8_t saved[k_room];
    int32_t parted = 0;
    for (int32_t w = 0; w < 9; ++w)
    {
        const int32_t n = worlds[w];
        s_seed = 19u + 7919u * (uint32_t)n;
        m3WorldDef def = m3DefaultWorldDef();
        def.bodyCapacity = 32;
        def.shapeCapacity = 32;
        def.jointCapacity = 64;
        def.voxelCapacity = 2;
        def.meshCapacity = 1;
        def.softBodyCapacity = 1;
        def.characterCapacity = 1;
        def.vehicleCapacity = 1;
        def.pairCapacity = n % 4 == 3 ? 24 : 256;
        def.furtherCapacity = n % 6 == 1 ? 3 : 0; // on some of the meshes
        Yard yard = {.world = NewWorld(&def)};
        FillYard(&yard, n % 3);
        m3World* twin = NewWorld(&def);
        bool same = true;
        for (int32_t step = 0; step < 40 && same; ++step)
        {
            for (uint32_t calls = Next() % 6u; calls > 3u; --calls)
            {
                DoSomething(&yard);
            }
            int64_t size = Snapshot(yard.world, saved, k_room);
            same = size > 0 && Restore(twin, saved, size);
            float dt = Next() % 6u == 0 ? Between(0.5f, 1.5f) : 1.0f / 60.0f;
            int32_t substeps = Next() % 4u == 0 ? 16 : 4;
            (void)m3World_Step(yard.world, dt, substeps);
            (void)m3World_Step(twin, dt, substeps);
            same = same && m3World_Hash(yard.world) == m3World_Hash(twin) &&
                   SameContacts(yard.world, twin);
            if (!same)
            {
                printf("world %d parts in step %d\n", n, step);
            }
            // What the twin remembers is to be of another world when it is restored.
            (void)m3World_Step(twin, 0.7f, 1);
        }
        parted += same ? 0 : 1;
        m3DestroyWorld(twin);
        m3DestroyWorld(yard.world);
    }
    CHECK(parted == 0, "a world that runs does all that its restored twin does");
}

static m3BodyId LyingCrate(m3World* world)
{
    m3ShapeDef sd = m3DefaultShapeDef();
    m3BodyDef bd = m3DefaultBodyDef();
    bd.position.y = -0.5;
    NewBoxShape(world, NewBody(world, &bd), &sd, (m3Vec3){5.0f, 0.5f, 5.0f});
    bd.type = m3_dynamicBody;
    bd.position.y = 0.5;
    bd.sleepThreshold = 100.0f; // it falls asleep as soon as it may
    m3BodyId crate = NewBody(world, &bd);
    NewBoxShape(world, crate, &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
    return crate;
}

// A crate that touches the ground falls asleep in one long step, without having moved. Its
// contact is new there, so the next step goes on from it once more, though the crate sleeps.
static void TestAContactIsLookedAtAfterItFellAsleep(void)
{
    static uint8_t saved[k_room];
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 8;
    def.shapeCapacity = 8;
    def.gravity = (m3Vec3){0.0f, 0.0f, 0.0f};
    m3World* world = NewWorld(&def);
    m3World* twin = NewWorld(&def);
    m3BodyId crate = LyingCrate(world);
    (void)m3World_Step(world, 1.0f, 4);
    CHECK(!m3Body_IsAwake(world, crate), "the crate sleeps after one step");
    CHECK(Restore(twin, saved, Snapshot(world, saved, k_room)), "the twin takes the world over");
    (void)m3World_Step(world, 1.0f / 60.0f, 4);
    (void)m3World_Step(twin, 1.0f / 60.0f, 4);
    CHECK(m3World_Hash(world) == m3World_Hash(twin), "and both go on alike");
    m3DestroyWorld(twin);
    m3DestroyWorld(world);
}

// A crate that lies on the ground is put far away: its pair is gone with the next step,
// which tells that the contact ended.
static void TestAContactEndsWithItsPair(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    m3World* world = NewWorld(&def);
    m3BodyId crate = LyingCrate(world);
    (void)m3World_Step(world, 1.0f / 60.0f, 4);
    CHECK(m3World_GetContactEvents(world).beginCount == 1, "the crate lies on the ground");
    m3Body_SetTransform(world, crate, (m3Pos3){0.0, 50.0, 0.0}, (m3Quat){0.0f, 0.0f, 0.0f, 1.0f});
    (void)m3World_Step(world, 1.0f / 60.0f, 4);
    CHECK(m3World_GetContactEvents(world).endCount == 1, "and is told to have left it");
    m3DestroyWorld(world);
}

// Five crates sleep on each other, and a ball hits the lowest. In a twin the stack is woken
// by a call just before that step, so there it is awake from the beginning of it.
static void TestAStackThatIsHitIsSolvedAtOnce(void)
{
    m3World* worlds[2];
    m3BodyId crates[2][5];
    for (int32_t w = 0; w < 2; ++w)
    {
        m3WorldDef def = m3DefaultWorldDef();
        worlds[w] = NewWorld(&def);
        m3BodyDef bd = m3DefaultBodyDef();
        m3ShapeDef sd = m3DefaultShapeDef();
        m3Plane floor = {{0.0f, 1.0f, 0.0f}, 0.0f};
        NewPlaneShape(worlds[w], NewBody(worlds[w], &bd), &sd, &floor);
        bd.type = m3_dynamicBody;
        for (int32_t i = 0; i < 5; ++i)
        {
            bd.position = (m3Pos3){0.0, 0.5 + i, 0.0};
            crates[w][i] = NewBody(worlds[w], &bd);
            NewBoxShape(worlds[w], crates[w][i], &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
        }
        for (int32_t i = 0; i < 120; ++i)
        {
            (void)m3World_Step(worlds[w], 1.0f / 60.0f, 4);
        }
        bd.position = (m3Pos3){-3.0, 0.5, 0.0};
        bd.linearVelocity.x = 6.0f;
        const m3Sphere ball = {{0.0f, 0.0f, 0.0f}, 0.4f};
        NewSphereShape(worlds[w], NewBody(worlds[w], &bd), &sd, &ball);
    }
    CHECK(!m3Body_IsAwake(worlds[0], crates[0][4]), "the stack sleeps");
    int32_t hit = 0;
    for (; hit < 60 && !m3Body_IsAwake(worlds[0], crates[0][4]); ++hit)
    {
        (void)m3World_Step(worlds[0], 1.0f / 60.0f, 4);
    }
    for (int32_t i = 1; i < hit; ++i)
    {
        (void)m3World_Step(worlds[1], 1.0f / 60.0f, 4);
    }
    for (int32_t i = 0; i < 5; ++i)
    {
        m3Body_SetAwake(worlds[1], crates[1][i], true);
    }
    (void)m3World_Step(worlds[1], 1.0f / 60.0f, 4);
    CHECK(hit > 5 && hit < 60, "until the ball hits it");
    for (int32_t i = 0; i < 5; ++i)
    {
        m3Transform a = m3Body_GetTransform(worlds[0], crates[0][i]);
        m3Transform b = m3Body_GetTransform(worlds[1], crates[1][i]);
        CHECK(a.p.x == b.p.x && a.p.y == b.p.y && a.q.z == b.q.z,
              "it moves in that step as if it had been awake");
    }
    m3DestroyWorld(worlds[1]);
    m3DestroyWorld(worlds[0]);
}

// A bullet hangs asleep from a joint that bears it in steps of 1/60 s and breaks in a short
// one. It wakes in that step and has not moved, so a box that spins fast nine meters from it
// is no matter of its, in a world just restored either, which has no place of it in memory.
static void TestABulletWakesWhenItsJointBreaks(void)
{
    static uint8_t saved[k_room];
    static uint8_t other[k_room];
    m3WorldDef def = m3DefaultWorldDef();
    m3World* world = NewWorld(&def);
    m3World* twin = NewWorld(&def);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3BodyDef bd = m3DefaultBodyDef();
    bd.position = (m3Pos3){2.0, 0.0, 0.0};
    m3BodyId wall = NewBody(world, &bd);
    NewBoxShape(world, wall, &sd, (m3Vec3){0.1f, 5.0f, 5.0f});
    bd.type = m3_dynamicBody;
    bd.enableBullet = true;
    bd.position = (m3Pos3){12.0, 0.0, 0.0};
    m3BodyId bullet = NewBody(world, &bd);
    const m3Sphere ball = {{0.0f, 0.0f, 0.0f}, 0.1f};
    sd.density = 1000.0f; // 4.2 kg
    NewSphereShape(world, bullet, &sd, &ball);
    m3SphericalJointDef jd = m3DefaultSphericalJointDef();
    jd.bodyIdA = wall;
    jd.bodyIdB = bullet;
    jd.localAnchorA.x = 10.0f;
    m3JointId joint = NewSphericalJoint(world, &jd);
    for (int32_t step = 0; step < 90; ++step)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(!m3Body_IsAwake(world, bullet), "the bullet hangs and sleeps");
    bd.position = (m3Pos3){3.0, 0.0, 0.0};
    bd.angularVelocity.y = 98.0f; // a quarter in the step and a little more
    bd.enableFastRotation = true;
    bd.enableBullet = false;
    NewBoxShape(world, NewBody(world, &bd), &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
    (void)m3World_Step(world, 1.0f / 60.0f, 4);
    m3Joint_SetBreakLimits(world, joint, 100.0f, 1.0e6f); // it weighs 42 N
    m3Body_SetAwake(world, bullet, false);
    CHECK(Restore(twin, saved, Snapshot(world, saved, k_room)), "the twin takes the world over");
    m3Pos3 hung = m3Body_GetPosition(world, bullet);
    (void)m3World_Step(world, 1.0f / 60.0f, 16);
    (void)m3World_Step(twin, 1.0f / 60.0f, 16);
    m3Pos3 now = m3Body_GetPosition(world, bullet);
    CHECK(!m3Joint_IsValid(world, joint) && m3Body_IsAwake(world, bullet), "the joint broke");
    CHECK(now.x == hung.x && now.y == hung.y && now.z == hung.z, "the bullet is still there");
    int64_t size = Snapshot(world, saved, k_room);
    CHECK(size > 0 && Snapshot(twin, other, k_room) == size &&
              memcmp(saved, other, (size_t)size) == 0,
          "in the twin too, to the last bit of its snapshot");
    m3DestroyWorld(twin);
    m3DestroyWorld(world);
}

// A cube of a meter in a world of its own, with this gravity.
static m3World* NewCube(float gravity, m3BodyId* cube)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.gravity = (m3Vec3){0.0f, -gravity, 0.0f};
    m3World* world = NewWorld(&def);
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    *cube = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    NewBoxShape(world, *cube, &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
    return world;
}

// The seconds until the body sleeps, or 10 if it stays awake. Pushed back and forth it goes
// at 9 cm/s in two of three steps, and is where it was in the third.
static double SleepsAfter(m3World* world, m3BodyId body, bool pushed)
{
    int32_t step = 0;
    for (; step < 600 && m3Body_IsAwake(world, body); ++step)
    {
        static const float pushes[3] = {0.09f, -0.18f, 0.09f};
        m3Vec3 force = {60.0f * m3Body_GetMass(world, body) * pushes[step % 3], 0.0f, 0.0f};
        if (pushed)
        {
            m3Body_ApplyForceKeepAsleep(world, body, force);
        }
        CHECK(m3World_Step(world, 1.0f / 60.0f, 4) == m3_success, "a step");
    }
    m3DestroyWorld(world);
    return (double)step / 60.0;
}

// A body that trembles at its place falls asleep, and one that a person sees moving does not:
// a fast step at the same place does not set the timer back, but only slow ones count.
static void TestOnlyWhatStaysFallsAsleep(void)
{
    m3BodyId cube;
    m3World* world = NewCube(0.0f, &cube);
    double slept = SleepsAfter(world, cube, true);
    CHECK(slept > 1.0 && slept < 3.0, "one that trembles sleeps after half a second of slow steps");

    world = NewCube(0.0f, &cube);
    m3Body_SetLinearVelocity(world, cube, (m3Vec3){0.0f, 0.051f, 0.0f});
    CHECK(SleepsAfter(world, cube, false) == 10.0, "one that drifts stays awake");

    world = NewCube(0.0f, &cube);
    m3Body_SetAngularVelocity(world, cube, (m3Vec3){0.0f, 0.059f, 0.0f});
    CHECK(SleepsAfter(world, cube, false) == 10.0, "and one that turns about its middle");

    world = NewCube(0.11f, &cube);
    CHECK(SleepsAfter(world, cube, false) == 10.0, "and one that only begins to fall");

    // A pendulum of a meter is slow for under half a second where it turns.
    world = NewCube(9.81f, &cube);
    m3BodyDef bd = m3DefaultBodyDef();
    bd.position = (m3Pos3){0.0, 1.0, 0.0};
    m3SphericalJointDef jd = m3DefaultSphericalJointDef();
    jd.bodyIdA = NewBody(world, &bd);
    jd.bodyIdB = cube;
    jd.localAnchorB = (m3Vec3){0.0f, 1.0f, 0.0f};
    m3JointId joint;
    CHECK(m3CreateSphericalJoint(world, &jd, &joint) == m3_success, "a pendulum is hung up");
    m3Body_SetLinearVelocity(world, cube, (m3Vec3){0.085f, 0.0f, 0.0f});
    CHECK(SleepsAfter(world, cube, false) == 10.0, "and a pendulum where it turns");

    // A lift at 6 cm/s, with the cube on it.
    world = NewCube(9.81f, &cube);
    bd = m3DefaultBodyDef();
    bd.type = m3_kinematicBody;
    bd.position = (m3Pos3){0.0, -1.0, 0.0};
    bd.linearVelocity = (m3Vec3){0.0f, 0.06f, 0.0f};
    m3ShapeDef sd = m3DefaultShapeDef();
    NewBoxShape(world, NewBody(world, &bd), &sd, (m3Vec3){2.0f, 0.5f, 2.0f});
    CHECK(SleepsAfter(world, cube, false) == 10.0, "and one on a slow lift");
}

int main(void)
{
    TestARunningWorldLeavesNothingOut();
    TestAContactIsLookedAtAfterItFellAsleep();
    TestAContactEndsWithItsPair();
    TestAStackThatIsHitIsSolvedAtOnce();
    TestABulletWakesWhenItsJointBreaks();
    TestOnlyWhatStaysFallsAsleep();
    if (s_failures == 0)
    {
        printf("test_at_rest: all checks passed\n");
    }
    return s_failures == 0 ? 0 : 1;
}
