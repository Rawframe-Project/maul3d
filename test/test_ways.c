// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// A shape on a mesh, a height field or a voxel chunk is held in every
// direction it touches in: it comes to rest between two sides, the readers
// tell its directions, and the further manifolds are state like the first
// ones, on any number of workers, over a snapshot with sleepers and when
// there is no room for them.

#include "further.h"
#include "helpers.h"
#include "test_harness.h"
#include "world_internal.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef enum Ground
{
    GROUND_MESH,
    GROUND_FIELD,
    GROUND_VOXELS,
    GROUNDS
} Ground;

enum
{
    SAMPLES = 17
};

// Ridges along z, 40 cm from one to the next and 20 cm high, with sides of
// 45 degrees; in voxels of 10 cm the sides are steps.
static m3ShapeId NewRidges(m3World* world, m3BodyId floor, const m3ShapeDef* def, Ground ground)
{
    static float heights[SAMPLES * SAMPLES];
    static uint8_t cells[4096];
    if (ground == GROUND_VOXELS)
    {
        for (int32_t i = 0; i < 4096; ++i)
        {
            int32_t x = i % 4;
            int32_t top = x == 0 || x == 3 ? 2 : 1;
            cells[i] = i / 16 % 16 < top ? 1 : 0;
        }
        return NewVoxelChunkShape(world, floor, def, cells, NULL, 0.1f);
    }
    for (int32_t i = 0; i < SAMPLES * SAMPLES; ++i)
    {
        heights[i] = i % SAMPLES % 2 == 0 ? 0.2f : 0.0f;
    }
    return ground == GROUND_MESH
               ? NewHeightFieldMeshShape(world, floor, def, heights, SAMPLES, SAMPLES, 0.2f)
               : NewHeightFieldShape(world, floor, def, heights, SAMPLES, SAMPLES, 0.2f);
}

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

typedef struct Room
{
    int32_t pairs;
    int32_t further;
    bool backward;
} Room;

enum
{
    BODIES = 24
};

// Balls, capsules and boxes dropped among the ridges.
static m3World* Dropped(Ground ground, Room room, m3BodyId bodies[BODIES])
{
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = BODIES + 1;
    def.shapeCapacity = BODIES + 1;
    def.voxelCapacity = 1;
    def.pairCapacity = room.pairs;
    def.furtherCapacity = room.further;
    if (room.backward)
    {
        def.enqueueTask = Backward;
        def.finishTask = Finished;
    }
    m3World* world = NewWorld(&def);
    m3BodyDef bd = m3DefaultBodyDef();
    m3ShapeDef sd = m3DefaultShapeDef();
    m3ShapeId floor = NewRidges(world, NewBody(world, &bd), &sd, ground);
    CHECK(m3Shape_IsValid(world, floor), "the ridges are made");
    bd.type = m3_dynamicBody;
    double gap = ground == GROUND_VOXELS ? 0.2 : 0.4;
    for (int32_t i = 0; i < BODIES; ++i)
    {
        int32_t row = i % 6;
        bd.position = (m3Pos3){gap * (row + 1) + 0.013 * (i % 5), 0.4, gap * (i / 6 + 1)};
        bodies[i] = NewBody(world, &bd);
        m3Sphere ball = {{0.0f, 0.0f, 0.0f}, 0.08f};
        m3Capsule capsule = {{0.0f, 0.0f, -0.04f}, {0.0f, 0.0f, 0.04f}, 0.07f};
        if (i % 3 == 0)
        {
            NewSphereShape(world, bodies[i], &sd, &ball);
        }
        else if (i % 3 == 1)
        {
            NewCapsuleShape(world, bodies[i], &sd, &capsule);
        }
        else
        {
            NewBoxShape(world, bodies[i], &sd, (m3Vec3){0.07f, 0.06f, 0.08f});
        }
    }
    return world;
}

static void StepN(m3World* world, int32_t steps)
{
    for (int32_t i = 0; i < steps; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
}

static const Room s_plenty = {0, 0, false};

static int32_t AsleepOf(m3World* world, const m3BodyId bodies[BODIES])
{
    int32_t asleep = 0;
    for (int32_t i = 0; i < BODIES; ++i)
    {
        asleep += m3Body_IsAwake(world, bodies[i]) ? 0 : 1;
    }
    return asleep;
}

// A ball between two sides is held by both at once and sleeps. The pair has
// one entry in the contact data, its strongest, and one for each side in the
// list of manifolds.
static void TestHeldByBothSides(void)
{
    for (int32_t g = 0; g < GROUNDS; ++g)
    {
        m3WorldDef def = m3DefaultWorldDef();
        def.bodyCapacity = 2;
        def.shapeCapacity = 2;
        def.voxelCapacity = 1;
        m3World* world = NewWorld(&def);
        m3BodyDef bd = m3DefaultBodyDef();
        m3ShapeDef sd = m3DefaultShapeDef();
        NewRidges(world, NewBody(world, &bd), &sd, (Ground)g);
        bd.type = m3_dynamicBody;
        // In voxels the groove is 20 cm wide, and the ball lies on its floor
        // against one side.
        bd.position = g == GROUND_VOXELS ? (m3Pos3){0.18, 0.18, 0.8} : (m3Pos3){0.6, 0.13, 0.7};
        m3BodyId ball = NewBody(world, &bd);
        m3Sphere round = {{0.0f, 0.0f, 0.0f}, 0.08f};
        m3ShapeId shape = NewSphereShape(world, ball, &sd, &round);
        StepN(world, 180);
        CHECK(!m3Body_IsAwake(world, ball), "it sleeps between them");
        m3ContactData strongest[2];
        m3ContactData all[4];
        CHECK(m3Body_GetContactData(world, ball, strongest, 2) == 1, "one entry for the pair");
        int32_t ways = m3Body_GetContactManifolds(world, ball, all, 4);
        CHECK(ways == 2, "and two for its sides");
        CHECK(m3Shape_GetContactManifolds(world, shape, NULL, 0) == ways &&
                  m3Shape_GetContactData(world, shape, NULL, 0) == 1,
              "the shape's say the same");
        CHECK(m3Dot3(all[0].normal, all[1].normal) < M3_ONE_WAY, "in two directions");
        float most = m3MaxF(all[0].normalImpulses[0], all[1].normalImpulses[0]);
        CHECK(strongest[0].normalImpulses[0] == most, "the entry is the strongest one");
        CHECK(m3World_GetCounters(world).furtherCount == ways - 1, "the counter has the second");
        m3DestroyWorld(world);
    }
}

// The snapshot of one world into another.
static bool HandOver(const m3World* from, m3World* to, void* bytes, int64_t room)
{
    int64_t size = Snapshot(from, bytes, room);
    return size > 0 && Restore(to, bytes, size);
}

// Twins: serial, with the tasks run backward, and one restored before
// every step into another world, with sleepers and without, go on to the same bits.
static void TestTwins(void)
{
    for (int32_t g = 0; g < GROUNDS; ++g)
    {
        m3BodyId bodies[BODIES];
        Room backward = {0, 0, true};
        m3World* serial = Dropped((Ground)g, s_plenty, bodies);
        m3World* tasks = Dropped((Ground)g, backward, bodies);
        m3World* moved = Dropped((Ground)g, s_plenty, bodies);
        m3World* spare = Dropped((Ground)g, backward, bodies);
        int64_t room = m3World_GetSnapshotSize(serial);
        void* bytes = malloc((size_t)room);
        bool same = bytes != NULL;
        int32_t most = 0;
        for (int32_t i = 0; i < 100 && same; ++i)
        {
            same = HandOver(moved, spare, bytes, room);
            m3World* next = spare;
            spare = moved;
            moved = next;
            StepN(serial, 1);
            StepN(tasks, 1);
            StepN(moved, 1);
            if (i % 5 == 4)
            {
                uint64_t hash = m3World_Hash(serial);
                same = same && m3World_Hash(tasks) == hash && m3World_Hash(moved) == hash;
            }
            int32_t further = m3World_GetCounters(serial).furtherCount;
            most = further > most ? further : most;
        }
        CHECK(same, "the twins agree all the way");
        CHECK(most > BODIES / 4, "with many further manifolds");
        int32_t asleep = AsleepOf(serial, bodies);
        CHECK(asleep > BODIES / 2, "and most asleep in the end");
        CHECK(m3World_GetCounters(serial).furtherDropped == 0, "all had room");
        free(bytes);
        m3DestroyWorld(serial);
        m3DestroyWorld(tasks);
        m3DestroyWorld(moved);
        m3DestroyWorld(spare);
    }
}

// Too little room, in the table or beside the pairs: the later pairs keep
// their first manifold, nothing falls through, and what was left out is
// counted. It is the same on workers and after a restore.
static void TestNoRoom(void)
{
    const Room rooms[3] = {{0, 1, false}, {0, 5, false}, {BODIES + 6, 0, false}};
    for (int32_t r = 0; r < 3; ++r)
    {
        m3BodyId bodies[BODIES];
        Room backward = rooms[r];
        backward.backward = true;
        m3World* world = Dropped((Ground)r, rooms[r], bodies);
        m3World* twin = Dropped((Ground)r, backward, bodies);
        int64_t room = m3World_GetSnapshotSize(world);
        void* bytes = malloc((size_t)room);
        bool same = bytes != NULL;
        bool within = true;
        for (int32_t i = 0; i < 100 && same; ++i)
        {
            StepN(world, 1);
            StepN(twin, 1);
            same = i % 5 != 4 || m3World_Hash(world) == m3World_Hash(twin);
            const m3Contacts* c = &world->contacts;
            within = within && c->furtherCount <= c->furtherCapacity &&
                     c->furtherCount + c->pairCount <= c->pairCapacity;
            if (i % 30 == 29)
            {
                same = same && HandOver(world, twin, bytes, room);
            }
        }
        CHECK(same, "the twins agree without room");
        CHECK(within, "no more than there is room for");
        CHECK(m3World_GetCounters(world).furtherDropped > 0, "what was left out is counted");
        bool above = true;
        for (int32_t i = 0; i < BODIES; ++i)
        {
            above = above && m3Body_GetPosition(world, bodies[i]).y > 0.0;
        }
        CHECK(above, "and nothing falls through");
        free(bytes);
        m3DestroyWorld(world);
        m3DestroyWorld(twin);
    }
}

// Changes between the steps, each of which may end a pair: after every one
// the world makes a snapshot it reads, and both go on alike.
static void TestChangesBetweenSteps(void)
{
    for (int32_t g = 0; g < GROUNDS; ++g)
    {
        m3BodyId bodies[BODIES];
        m3World* world = Dropped((Ground)g, s_plenty, bodies);
        m3World* twin = Dropped((Ground)g, s_plenty, bodies);
        int64_t room = m3World_GetSnapshotSize(world);
        void* bytes = malloc((size_t)room);
        bool same = bytes != NULL;
        StepN(world, 60);
        for (int32_t i = 0; i < BODIES && same; ++i)
        {
            m3BodyId body = bodies[i];
            m3ShapeId shape;
            CHECK(m3Body_GetShapes(world, body, &shape, 1) == 1, "the body has its shape");
            m3Pos3 up = m3Body_GetPosition(world, body);
            up.y += 0.5;
            switch (i % 6)
            {
            case 0:
                m3Body_SetTransform(world, body, up, m3Body_GetRotation(world, body));
                break;
            case 1:
                m3Body_Enable(world, body, false);
                break;
            case 2:
                CHECK(m3Shape_SetFilter(world, shape, 0, 0, 0) == m3_success, "filtered out");
                break;
            case 3:
                CHECK(m3Body_SetType(world, body, m3_kinematicBody) == m3_success, "held");
                break;
            case 4:
                DestroyBody(world, body);
                break;
            default:
                DestroyShape(world, shape);
                break;
            }
            same = HandOver(world, twin, bytes, room);
            StepN(world, 1);
            StepN(twin, 1);
            same = same && m3World_Hash(world) == m3World_Hash(twin);
        }
        CHECK(same, "every change leaves a world that restores and goes on");
        free(bytes);
        m3DestroyWorld(world);
        m3DestroyWorld(twin);
    }
}

// A crate of 8 cm let go over a plate 3 cm wide and one voxel of 15 mm high,
// leaning by 6 degrees and turned a little about the vertical.
typedef struct Fall
{
    float beside; // the plate's middle
    float above;
    float turned; // radians
    float gravity;
    int32_t hertz;
} Fall;

// How fast the crate turns in the last second of three.
static float TurnOnPlate(Fall fall)
{
    static uint8_t cells[4096];
    for (int32_t i = 0; i < 4096; ++i)
    {
        int32_t x = i % 16;
        int32_t y = i / 16 % 16;
        int32_t z = i / 256;
        bool plate = y == 1 && x >= 7 && x <= 8 && z >= 7 && z <= 8;
        cells[i] = y == 0 || plate ? 1 : 0;
    }
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 2;
    def.shapeCapacity = 2;
    def.voxelCapacity = 1;
    def.enableSleep = false;
    def.gravity = (m3Vec3){0.0f, -fall.gravity, 0.0f};
    m3World* world = NewWorld(&def);
    m3BodyDef bd = m3DefaultBodyDef();
    m3ShapeDef sd = m3DefaultShapeDef();
    NewVoxelChunkShape(world, NewBody(world, &bd), &sd, cells, NULL, 0.015f);
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){0.12 + (double)fall.beside, 0.074 + (double)fall.above, 0.12};
    m3Quat lean = {0.0f, 0.0f, 0.04997917f, 0.99875026f};
    m3Quat yaw = {0.0f, sinf(0.5f * fall.turned), 0.0f, cosf(0.5f * fall.turned)};
    bd.rotation = m3MulQuat(yaw, lean);
    m3BodyId crate = NewBody(world, &bd);
    NewBoxShape(world, crate, &sd, (m3Vec3){0.04f, 0.04f, 0.04f});
    float most = 0.0f;
    for (int32_t i = 0; i < 3 * fall.hertz; ++i)
    {
        (void)m3World_Step(world, 1.0f / (float)fall.hertz, 4);
        most = i < 2 * fall.hertz
                   ? 0.0f
                   : m3MaxF(most, m3Length3(m3Body_GetAngularVelocity(world, crate)));
    }
    m3DestroyWorld(world);
    return most;
}

// A crate that leans on a step and on the floor is pushed in two directions,
// some 10 degrees apart. With one of them at a time it turned for good.
static void TestLeansOnAStep(void)
{
    const Fall falls[] = {
        {0.001f, 0.01f, 0.2f, 10.0f, 30}, {0.006f, 0.001f, 0.3f, 40.0f, 30},
        {0.0f, 0.01f, 0.1f, 10.0f, 60},   {0.003f, 0.01f, 0.4f, 40.0f, 60},
        {0.0f, 0.03f, 0.1f, 10.0f, 120},  {0.0f, 0.01f, 0.1f, 40.0f, 120},
    };
    for (size_t i = 0; i < sizeof(falls) / sizeof(falls[0]); ++i)
    {
        float turn = TurnOnPlate(falls[i]);
        if (turn >= 0.05f)
        {
            (void)printf("fall %d turns at %.3f rad/s\n", (int)i, (double)turn);
        }
        CHECK(turn < 0.05f, "the crate lies still between the step and the floor");
    }
}

// Capsules that fall level into pits hardly longer than they are pass the rim
// without a touch. At the start of that step both ends are near it, and what
// one end meets says nothing about the other: held at one end only, a capsule
// turned over.
static void TestPassesTheRim(void)
{
    enum
    {
        PITS = 9
    };
    static uint8_t cells[4096];
    for (int32_t i = 0; i < 4096; ++i)
    {
        int32_t x = i % 16;
        int32_t y = i / 16 % 16;
        int32_t z = i / 256;
        bool pit = y > 0 && x % 4 == 3 && z % 4 == 3 && x < 15 && z < 15;
        cells[i] = y < 7 && !pit ? 1 : 0;
    }
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = PITS + 1;
    def.shapeCapacity = PITS + 1;
    def.voxelCapacity = 1;
    m3World* world = NewWorld(&def);
    m3BodyDef bd = m3DefaultBodyDef();
    m3ShapeDef sd = m3DefaultShapeDef();
    NewVoxelChunkShape(world, NewBody(world, &bd), &sd, cells, NULL, 0.1f);
    bd.type = m3_dynamicBody;
    m3BodyId bodies[PITS];
    const float radius = 0.0246f;
    m3Vec3 end = {radius, 0.0f, 0.0f};
    for (int32_t i = 0; i < PITS; ++i)
    {
        float turned = 0.35f * (float)i;
        bd.position = (m3Pos3){0.35 + 0.4 * (i % 3), 1.0246, 0.35 + 0.4 * (i / 3)};
        bd.rotation = (m3Quat){0.0f, sinf(0.5f * turned), 0.0f, cosf(0.5f * turned)};
        bodies[i] = NewBody(world, &bd);
        m3Capsule capsule = {end, m3Neg3(end), radius};
        NewCapsuleShape(world, bodies[i], &sd, &capsule);
    }
    float most = 0.0f;
    for (int32_t i = 0; i < 120; ++i)
    {
        StepN(world, 1);
        for (int32_t k = 0; k < PITS; ++k)
        {
            most = m3MaxF(most, m3AbsF(m3RotateVec3(m3Body_GetRotation(world, bodies[k]), end).y));
        }
    }
    CHECK(most < 0.02f * radius, "they fall level");
    bool lies = true;
    for (int32_t k = 0; k < PITS; ++k)
    {
        lies = lies && fabs(m3Body_GetPosition(world, bodies[k]).y - 0.1246) < 0.002;
    }
    CHECK(lies, "and lie on the bottom");
    m3DestroyWorld(world);
}

// A floor, a kerb, its top 48 mm wide, and a wall behind it, all one mesh, along
// z. The floor is too far down for a contact.
static void NewKerb(m3World* world)
{
    const float x[5] = {-3.0f, 0.0f, 0.0f, 0.048f, 0.048f};
    const float y[5] = {-0.05f, -0.05f, 0.0134f, 0.0134f, 0.5f};
    m3Vec3 vertices[10];
    uint16_t indices[24];
    for (int32_t i = 0; i < 5; ++i)
    {
        vertices[2 * i] = (m3Vec3){x[i], y[i], -1.0f};
        vertices[2 * i + 1] = (m3Vec3){x[i], y[i], 1.0f};
    }
    for (int32_t i = 0; i < 4; ++i)
    {
        const int32_t strip[6] = {0, 1, 2, 1, 3, 2};
        for (int32_t k = 0; k < 6; ++k)
        {
            indices[6 * i + k] = (uint16_t)(2 * i + strip[k]);
        }
    }
    m3BodyDef bd = m3DefaultBodyDef();
    m3ShapeDef sd = m3DefaultShapeDef();
    m3ShapeId kerb = NewMeshShape(world, NewBody(world, &bd), &sd, vertices, 10, indices, 8);
    CHECK(m3Shape_IsValid(world, kerb), "the kerb is made");
}

// What a step leaves, restore takes. A ball that flies against the kerb
// has its edge and the wall as it nears them, the edge first, and where it meets the edge
// the wall is the deeper one: the look ahead must not give the wall's
// direction to both.
static void TestKerbBeforeWall(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 2;
    def.shapeCapacity = 2;
    m3World* world = NewWorld(&def);
    m3World* twin = NewWorld(&def);
    NewKerb(world);
    m3BodyDef bd = m3DefaultBodyDef();
    m3ShapeDef sd = m3DefaultShapeDef();
    bd.type = m3_dynamicBody;
    m3BodyId ball = NewBody(world, &bd);
    m3Sphere round = {{0.0f, 0.0f, 0.0f}, 0.1f};
    NewSphereShape(world, ball, &sd, &round);
    int64_t room = m3World_GetSnapshotSize(world);
    void* bytes = malloc((size_t)room);
    bool taken = bytes != NULL;
    bool same = true;
    int32_t both = 0;
    for (int32_t i = 0; i < 200 && taken && same; ++i)
    {
        float speed = 1.0f + (float)(i / 40);
        m3Pos3 at = {-0.0535 - 0.0001 * (i % 40), 0.1, 0.0};
        m3Body_SetTransform(world, ball, at, (m3Quat){0.0f, 0.0f, 0.0f, 1.0f});
        m3Body_SetLinearVelocity(world, ball, (m3Vec3){speed, 0.0f, 0.0f});
        m3Body_SetAngularVelocity(world, ball, (m3Vec3){0.0f, 0.0f, -10.0f * speed});
        for (int32_t k = 0; k < 4 && taken && same; ++k)
        {
            StepN(world, 1);
            both += world->contacts.furtherCount > 0 ? 1 : 0;
            taken = HandOver(world, twin, bytes, room);
            same = m3World_Hash(world) == m3World_Hash(twin);
        }
    }
    CHECK(both > 100, "the ball often has two directions");
    CHECK(taken, "a world takes its own snapshot");
    CHECK(same, "and is the same one");
    free(bytes);
    m3DestroyWorld(world);
    m3DestroyWorld(twin);
}

// A ridge along z of 2 cm with sides of 45 degrees.
static void PutRidge(m3Vec3* vertices, uint16_t* indices, int32_t ridge, m3Vec3 top)
{
    static const uint16_t side[12] = {0, 1, 2, 2, 1, 3, 2, 3, 4, 4, 3, 5};
    for (int32_t k = 0; k < 6; ++k)
    {
        float out = 0.005f * (float)(k / 2 - 1);
        vertices[6 * ridge + k] =
            (m3Vec3){top.x + out, top.y - fabsf(out), top.z + (k % 2 == 0 ? -0.01f : 0.01f)};
    }
    for (int32_t k = 0; k < 12; ++k)
    {
        indices[12 * ridge + k] = (uint16_t)(6 * ridge + side[k]);
    }
}

// A capsule that comes down on two ridges whose directions are 7.95 degrees
// apart, so it has one contact, and 8.12 as it meets them. The second one
// stands as it did, and with its old direction it would be too near to the
// first: restore refused what the step left.
static void TestTurnsApartOnTheWay(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 2;
    def.shapeCapacity = 2;
    m3World* world = NewWorld(&def);
    m3World* twin = NewWorld(&def);
    m3Vec3 vertices[12];
    uint16_t indices[24];
    PutRidge(vertices, indices, 0, (m3Vec3){0.0f, 0.0f, 0.3f});
    PutRidge(vertices, indices, 1, (m3Vec3){-0.013907f, 0.000916f, -0.3f});
    m3BodyDef bd = m3DefaultBodyDef();
    m3ShapeDef sd = m3DefaultShapeDef();
    NewMeshShape(world, NewBody(world, &bd), &sd, vertices, 12, indices, 8);
    bd.type = m3_dynamicBody;
    m3BodyId body = NewBody(world, &bd);
    m3Capsule round = {{0.0f, 0.0f, -0.3f}, {0.0f, 0.0f, 0.3f}, 0.1f};
    NewCapsuleShape(world, body, &sd, &round);
    int64_t room = m3World_GetSnapshotSize(world);
    void* bytes = malloc((size_t)room);
    bool taken = bytes != NULL;
    bool both = true;
    // The case of the review, and falls beside it.
    for (int32_t i = 0; i < 400 && taken; ++i)
    {
        double aside = 0.000002 * (double)(i % 20);
        float turn = -0.1667f + 0.002f * (float)(i / 20);
        m3Body_SetTransform(world, body, (m3Pos3){aside, 0.1005, 0.0},
                            (m3Quat){0.0f, 0.0f, 0.0f, 1.0f});
        m3Body_SetLinearVelocity(world, body, (m3Vec3){0.0f, -0.425f, 0.0f});
        m3Body_SetAngularVelocity(world, body, (m3Vec3){turn, -0.4f, 0.0f});
        StepN(world, 1);
        both = both && world->contacts.furtherCount == 1;
        taken = HandOver(world, twin, bytes, room) && m3World_Hash(world) == m3World_Hash(twin);
    }
    CHECK(both, "the capsule is held by both ridges");
    CHECK(taken, "a world takes its own snapshot");
    free(bytes);
    m3DestroyWorld(world);
    m3DestroyWorld(twin);
}

// A ball that falls on three ridges 1 cm apart, all one mesh. As the step begins
// it has a contact with the outer two, and it meets the middle one, whose
// direction lies between theirs and within 8 degrees of both. Neither may leave
// it to the other: the ball ended 13 mm deep.
static void TestBetweenTwoDirections(void)
{
    const float x[7] = {-1.01f, -0.01f, -0.005f, 0.0f, 0.005f, 0.01f, 1.01f};
    const float y[7] = {-1.0f, 0.0f, -0.005f, 0.0f, -0.005f, 0.0f, -1.0f};
    m3Vec3 vertices[14];
    uint16_t indices[36];
    for (int32_t i = 0; i < 7; ++i)
    {
        vertices[2 * i] = (m3Vec3){x[i], y[i], -1.0f};
        vertices[2 * i + 1] = (m3Vec3){x[i], y[i], 1.0f};
    }
    for (int32_t i = 0; i < 36; ++i)
    {
        const int32_t strip[6] = {0, 1, 2, 1, 3, 2};
        indices[i] = (uint16_t)(2 * (i / 6) + strip[i % 6]);
    }
    float deepest = 0.0f;
    for (int32_t i = 0; i < 41; ++i)
    {
        m3WorldDef def = m3DefaultWorldDef();
        def.bodyCapacity = 2;
        def.shapeCapacity = 2;
        m3World* world = NewWorld(&def);
        m3BodyDef bd = m3DefaultBodyDef();
        m3ShapeDef sd = m3DefaultShapeDef();
        NewMeshShape(world, NewBody(world, &bd), &sd, vertices, 14, indices, 12);
        bd.type = m3_dynamicBody;
        bd.position = (m3Pos3){0.0005 * (i - 20), 0.103, 0.0};
        bd.linearVelocity = (m3Vec3){i <= 20 ? 0.22f : -0.22f, -0.9f, 0.0f};
        if (i == 0)
        {
            bd.position.x = -0.0053;
        }
        m3BodyId ball = NewBody(world, &bd);
        m3Sphere round = {{0.0f, 0.0f, 0.0f}, 0.1f};
        NewSphereShape(world, ball, &sd, &round);
        for (int32_t step = 0; step < 3; ++step)
        {
            StepN(world, 1);
            m3Pos3 at = m3Body_GetPosition(world, ball);
            for (int32_t k = 1; k < 6; k += 2)
            {
                float dx = (float)at.x - x[k];
                float dy = (float)at.y - y[k];
                deepest = m3MaxF(deepest, 0.1f - sqrtf(dx * dx + dy * dy));
            }
        }
        m3DestroyWorld(world);
    }
    if (deepest >= 0.002f)
    {
        (void)printf("the ball is %.1f mm deep\n", (double)(1000.0f * deepest));
    }
    CHECK(deepest < 0.002f, "a ball that falls between two directions is held");
}

// A step's fall onto a floor that is further off than a wall beside the ball.
// The floor is 6 mm below and the ball falls 13: the wall, which is nearer, must
// not be all it has.
static void TestFloorBesideWall(void)
{
    static uint8_t cells[4096];
    for (int32_t i = 0; i < 4096; ++i)
    {
        cells[i] = i / 16 % 16 < (i % 16 < 8 ? 6 : 4) ? 1 : 0;
    }
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 2;
    def.shapeCapacity = 2;
    def.voxelCapacity = 1;
    m3World* world = NewWorld(&def);
    m3BodyDef bd = m3DefaultBodyDef();
    m3ShapeDef sd = m3DefaultShapeDef();
    NewVoxelChunkShape(world, NewBody(world, &bd), &sd, cells, NULL, 0.03f);
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){0.2612, 0.146, 0.24};
    bd.linearVelocity = (m3Vec3){0.08f, -0.8f, 0.0f};
    m3BodyId ball = NewBody(world, &bd);
    m3Sphere round = {{0.0f, 0.0f, 0.0f}, 0.02f};
    NewSphereShape(world, ball, &sd, &round);
    StepN(world, 1);
    CHECK(m3Body_GetPosition(world, ball).y > 0.138, "the floor holds the ball in the same step");
    m3DestroyWorld(world);
}

int main(void)
{
    TestHeldByBothSides();
    TestTwins();
    TestNoRoom();
    TestChangesBetweenSteps();
    TestLeansOnAStep();
    TestPassesTheRim();
    TestKerbBeforeWall();
    TestTurnsApartOnTheWay();
    TestBetweenTwoDirections();
    TestFloorBesideWall();
    if (s_failures == 0)
    {
        (void)printf("test_ways: all checks passed\n");
    }
    return s_failures;
}
