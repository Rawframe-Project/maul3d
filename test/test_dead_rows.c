// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// A slot that is not in use holds no promise: a snapshot may bring anything a
// check lets by, and what a restore does not carry is left from the world
// before it. So every create writes all of its slot, and nothing reads a slot
// before one has. Three worlds run the same calls: one that was never restored,
// one that was, and one whose unused rows are filled with rubbish after that.

#include "helpers.h"
#include "state_table.h"
#include "test_harness.h"
#include "world_internal.h"
#include "world_state.h"

#include "maul3d/character.h"
#include "maul3d/joint.h"
#include "maul3d/shape.h"
#include "maul3d/softbody.h"
#include "maul3d/vehicle.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum
{
    k_shapeKinds = 10,
    k_jointKinds = 12,
    k_worlds = 3
};

// One of everything, in slots that go around with the turn.
typedef struct Kit
{
    m3BodyId bodies[k_shapeKinds];
    m3JointId joints[k_jointKinds];
    m3SoftBodyId soft[2];
    m3VehicleId vehicle;
    m3CharacterId hero;
    m3WaterVolumeId pool;
} Kit;

static uint8_t s_cells[16 * 16 * 16];

static m3World* EmptyWorld(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 64;
    def.shapeCapacity = 64;
    def.meshCapacity = 4;
    def.jointCapacity = 32;
    def.voxelCapacity = 3;
    def.characterCapacity = 3;
    def.vehicleCapacity = 3;
    def.softBodyCapacity = 6;
    m3World* world = NewWorld(&def);
    m3BodyDef bd = m3DefaultBodyDef();
    m3ShapeDef sd = m3DefaultShapeDef();
    m3Plane floor = {{0.0f, 1.0f, 0.0f}, 0.0f};
    NewPlaneShape(world, NewBody(world, &bd), &sd, &floor);
    return world;
}

static m3ShapeId ShapeOfKind(m3World* world, m3BodyId body, const m3ShapeDef* sd, int32_t kind)
{
    static const m3Vec3 rock[5] = {{-0.3f, 0.0f, -0.3f},
                                   {0.3f, 0.0f, -0.3f},
                                   {0.3f, 0.0f, 0.3f},
                                   {-0.3f, 0.0f, 0.3f},
                                   {0.0f, 0.5f, 0.0f}};
    static const m3Vec3 corners[4] = {
        {-1.0f, 0.0f, -1.0f}, {1.0f, 0.0f, -1.0f}, {1.0f, 0.0f, 1.0f}, {-1.0f, 0.0f, 1.0f}};
    static const uint16_t quad[6] = {0, 2, 1, 0, 3, 2};
    static const float bumps[9] = {0.0f, 0.1f, 0.0f, 0.1f, 0.3f, 0.1f, 0.0f, 0.1f, 0.0f};
    m3Sphere ball = {{0.0f, 0.0f, 0.0f}, 0.3f};
    m3Capsule rod = {{-0.3f, 0.0f, 0.0f}, {0.3f, 0.0f, 0.0f}, 0.15f};
    m3Cylinder can = {{0.0f, -0.3f, 0.0f}, {0.0f, 0.3f, 0.0f}, 0.3f};
    m3Plane side = {{1.0f, 0.0f, 0.0f}, -20.0f};
    switch (kind)
    {
    case 0:
        return NewSphereShape(world, body, sd, &ball);
    case 1:
        return NewCapsuleShape(world, body, sd, &rod);
    case 2:
        return NewBoxShape(world, body, sd, (m3Vec3){0.3f, 0.3f, 0.3f});
    case 3:
        return NewCylinderShape(world, body, sd, &can, 8);
    case 4:
        return NewHullShape(world, body, sd, rock, 5);
    case 5:
        return NewPlaneShape(world, body, sd, &side);
    case 6:
        return NewMeshShape(world, body, sd, corners, 4, quad, 2);
    case 7:
        return NewHeightFieldMeshShape(world, body, sd, bumps, 3, 3, 1.0f);
    case 8:
        return NewHeightFieldShape(world, body, sd, bumps, 3, 3, 1.0f);
    default:
        return NewVoxelChunkShape(world, body, sd, s_cells, NULL, 0.25f);
    }
}

// A joint with nothing set but its bodies, so that what a create leaves out
// shows.
static m3JointId JointOfKind(m3World* world, m3BodyId a, m3BodyId b, int32_t kind)
{
#define PLAIN_JOINT(Name)                                                                          \
    {                                                                                              \
        m3##Name##JointDef def = m3Default##Name##JointDef();                                      \
        def.bodyIdA = a;                                                                           \
        def.bodyIdB = b;                                                                           \
        return New##Name##Joint(world, &def);                                                      \
    }
    switch (kind)
    {
    case 0:
        PLAIN_JOINT(Spherical)
    case 1:
        PLAIN_JOINT(Revolute)
    case 2:
        PLAIN_JOINT(Prismatic)
    case 3:
        PLAIN_JOINT(Weld)
    case 4:
        PLAIN_JOINT(Distance)
    case 5:
        PLAIN_JOINT(Generic)
    case 6:
        PLAIN_JOINT(Wheel)
    case 7:
        PLAIN_JOINT(Filter)
    case 8:
        PLAIN_JOINT(Parallel)
    case 9:
        PLAIN_JOINT(Motor)
    case 10:
        PLAIN_JOINT(Gear)
    default:
        PLAIN_JOINT(Pulley)
    }
#undef PLAIN_JOINT
}

static void MakeBodies(m3World* world, Kit* kit, int32_t turn, double x)
{
    for (int32_t i = 0; i < k_shapeKinds; ++i)
    {
        int32_t kind = (i + 3 * turn) % k_shapeKinds;
        m3BodyDef bd = m3DefaultBodyDef();
        bd.type = kind < 5 ? m3_dynamicBody : m3_staticBody;
        bd.position = (m3Pos3){x, kind < 5 ? 0.6 + 0.5 * i : 0.05, 0.4 * (i % 3)};
        bd.enable = (i + turn) % 2 == 0;
        kit->bodies[i] = NewBody(world, &bd);
        m3ShapeDef sd = m3DefaultShapeDef();
        sd.isSensor = kind < 5 && (i + turn) % 5 == 0;
        // One too light is refused halfway through its create.
        sd.density = 1.0e-30f;
        CHECK(kind >= 5 || !m3Shape_IsValid(world, ShapeOfKind(world, kit->bodies[i], &sd, kind)),
              "a shape without weight is refused");
        sd.density = 1000.0f;
        m3ShapeId shape = ShapeOfKind(world, kit->bodies[i], &sd, kind);
        CHECK(m3Shape_IsValid(world, shape), "a shape of every kind is made");
    }
}

// Its differential shares the drive by the speeds the wheels had one step ago.
static m3DrivetrainDef LockedDrive(void)
{
    m3DrivetrainDef drive = m3DefaultDrivetrainDef();
    drive.differentialMode = m3_differentialLocked;
    drive.differentialCoupling = 200.0f;
    return drive;
}

// The joints between the bodies that move, and one of those for a chassis.
static m3BodyId MakeJoints(m3World* world, Kit* kit, int32_t turn)
{
    int32_t at = 0;
    m3BodyId movers[k_shapeKinds];
    for (int32_t i = 0; i < k_shapeKinds; ++i)
    {
        if (m3Body_GetType(world, kit->bodies[i]) == m3_dynamicBody)
        {
            movers[at++] = kit->bodies[i];
        }
    }
    for (int32_t j = 0; j < k_jointKinds; ++j)
    {
        int32_t a = j % at;
        kit->joints[j] = JointOfKind(world, movers[a], movers[(a + 1 + j / at) % at],
                                     (j + 5 * turn) % k_jointKinds);
        CHECK(m3Joint_IsValid(world, kit->joints[j]), "a joint of every kind is made");
    }
    return movers[turn % at];
}

static void MakeCar(m3World* world, Kit* kit, int32_t turn, m3BodyId chassis)
{
    m3VehicleDef vd = m3DefaultVehicleDef();
    vd.chassisId = chassis;
    vd.wheelCount = 2 + 2 * (turn % 2);
    for (int32_t w = 0; w < vd.wheelCount; ++w)
    {
        vd.wheels[w].anchor = (m3Vec3){(w & 1) != 0 ? 0.6f : -0.6f, -0.2f, 0.2f * (float)w};
    }
    kit->vehicle = NewVehicle(world, &vd);
    CHECK(m3Vehicle_IsValid(world, kit->vehicle), "a vehicle is made");
    if (turn % 2 == 0)
    {
        m3DrivetrainDef drive = LockedDrive();
        m3Vehicle_SetDrivetrain(world, kit->vehicle, &drive);
    }
}

static void MakeRest(m3World* world, Kit* kit, int32_t turn, double x)
{
    m3SoftBodyDef cloth = m3DefaultSoftBodyDef();
    cloth.position = (m3Pos3){x + 1.0, 2.0, 0.0};
    cloth.countX = 4 + turn % 3;
    cloth.countY = 1;
    cloth.countZ = 3;
    m3SoftBodyDef jelly = m3DefaultSoftBodyDef();
    jelly.position = (m3Pos3){x + 1.0, 1.0, 1.0};
    static const m3Vec3 points[4] = {
        {0.0f, 0.0f, 0.0f}, {0.4f, 0.0f, 0.0f}, {0.0f, 0.4f, 0.0f}, {0.0f, 0.0f, 0.4f}};
    static const uint16_t tets[4] = {0, 1, 2, 3};
    for (int32_t s = 0; s < 2; ++s)
    {
        kit->soft[s] = (s + turn) % 2 == 0 ? NewSoftBody(world, &cloth)
                                           : NewTetSoftBody(world, &jelly, points, 4, tets, 1);
        CHECK(m3SoftBody_IsValid(world, kit->soft[s]), "a soft body is made");
    }
    m3CharacterDef cd = m3DefaultCharacterDef();
    cd.position = (m3Pos3){x + 2.0, 1.5, 0.0};
    kit->hero = NewCharacter(world, &cd);
    CHECK(m3Character_IsValid(world, kit->hero), "a character is made");
    m3WaterVolumeDef pool = m3DefaultWaterVolumeDef();
    pool.bounds.lowerBound = (m3Pos3){x - 1.0, 0.0, -1.0};
    pool.bounds.upperBound = (m3Pos3){x + 1.0, 0.5, 1.0};
    kit->pool = NewWaterVolume(world, &pool);
    CHECK(m3WaterVolume_IsValid(world, kit->pool), "a volume of water is made");
}

static void MakeKit(m3World* world, Kit* kit, int32_t turn)
{
    double x = 5.0 * (turn % 2);
    MakeBodies(world, kit, turn, x);
    MakeCar(world, kit, turn, MakeJoints(world, kit, turn));
    MakeRest(world, kit, turn, x);
}

static void BreakKit(m3World* world, const Kit* kit)
{
    DestroyWaterVolume(world, kit->pool);
    DestroyCharacter(world, kit->hero);
    DestroySoftBody(world, kit->soft[1]);
    DestroySoftBody(world, kit->soft[0]);
    DestroyVehicle(world, kit->vehicle);
    for (int32_t j = 0; j < k_jointKinds; j += 2)
    {
        DestroyJoint(world, kit->joints[j]); // the others go with their bodies
    }
    for (int32_t i = 0; i < k_shapeKinds; ++i)
    {
        DestroyBody(world, kit->bodies[i]);
    }
}

static void Step(m3World* world, int32_t steps)
{
    for (int32_t i = 0; i < steps; ++i)
    {
        CHECK(m3World_Step(world, 1.0f / 60.0f, 2) == m3_success, "the world steps");
    }
}

// Arrays that are none of their slots' own: what a slot's create and destroy
// give storage to, lists that are as long as a pool but in an order of their
// own, and the marks of what has moved, which the next search for pairs clears.
static bool IsAside(const m3StateArray* entry)
{
    static const uint32_t aside[] = {(uint32_t)offsetof(m3World, broadphase.moved),
                                     (uint32_t)offsetof(m3World, shapes.planeShapes),
                                     (uint32_t)offsetof(m3World, events.moveEvents),
                                     (uint32_t)offsetof(m3World, joints.jointBreakEvents),
                                     (uint32_t)offsetof(m3World, contacts.highStarts),
                                     (uint32_t)offsetof(m3World, contacts.frozenDeadBefore),
                                     (uint32_t)offsetof(m3World, hulls.hullData),
                                     (uint32_t)offsetof(m3World, meshes.meshData),
                                     (uint32_t)offsetof(m3World, meshes.meshBvh),
                                     (uint32_t)offsetof(m3World, heightFields.hfData),
                                     (uint32_t)offsetof(m3World, voxels.voxelSurface)};
    for (size_t i = 0; i < sizeof(aside) / sizeof(aside[0]); ++i)
    {
        if (entry->offset == aside[i])
        {
            return true;
        }
    }
    return false;
}

// A pool's row of one slot in an array, NULL for an array without such rows.
static uint8_t* RowOf(const m3World* world, const m3StateArray* entry, int32_t slot, size_t* bytes)
{
    m3StatePool pool = m3ExtentPool(entry->extent);
    if (pool == m3_pool_count || (entry->flags & M3_STATE_POINTER) == 0 ||
        (entry->flags & M3_STATE_BORROWED) != 0 || IsAside(entry))
    {
        return NULL;
    }
    int64_t each = m3ExtentCount(world, NULL, entry->extent) / m3StatePoolOf(world, pool)->capacity;
    *bytes = (size_t)each * entry->elementSize;
    return *(uint8_t**)((uint8_t*)world + entry->offset) + (size_t)slot * *bytes;
}

static void Litter(m3World* world, uint8_t rubbish)
{
    for (int32_t i = 0; i < m3_stateTableCount; ++i)
    {
        const m3StateArray* entry = &m3_stateTable[i];
        size_t bytes = 0;
        if (RowOf(world, entry, 0, &bytes) == NULL)
        {
            continue;
        }
        const m3IdPool* pool = m3StatePoolOf(world, m3ExtentPool(entry->extent));
        for (int32_t s = 0; s < pool->capacity; ++s)
        {
            if (pool->alive[s] == 0)
            {
                memset(RowOf(world, entry, s, &bytes), rubbish, bytes);
            }
        }
    }
    for (int32_t h = 0; h < world->hulls.hullPool.capacity; ++h)
    {
        if (world->hulls.hullPool.alive[h] == 0 && world->hulls.hullData[h] != NULL)
        {
            memset(world->hulls.hullData[h], rubbish, sizeof(m3HullData));
        }
    }
    int32_t pairs = world->contacts.pairCount;
    size_t left = (size_t)(world->contacts.pairCapacity - pairs);
    memset(world->contacts.pairKeys + pairs, rubbish, left * sizeof(uint64_t));
    memset(world->contacts.manifolds + pairs, rubbish, left * sizeof(m3Manifold));
    memset(world->contacts.tests + pairs, rubbish, left * sizeof(m3FullTest));
    m3WaterVolumes* water = &world->water;
    for (int32_t v = 0; v < M3_MAX_WATER_VOLUMES; ++v)
    {
        if (water->waterPool.alive[v] == 0)
        {
            memset(&water->waterLo[v], rubbish, sizeof(water->waterLo[v]));
            memset(&water->waterHi[v], rubbish, sizeof(water->waterHi[v]));
            memset(&water->waterDensity[v], rubbish, sizeof(water->waterDensity[v]));
            memset(&water->waterLinDrag[v], rubbish, sizeof(water->waterLinDrag[v]));
            memset(&water->waterAngDrag[v], rubbish, sizeof(water->waterAngDrag[v]));
            memset(&water->waterFlow[v], rubbish, sizeof(water->waterFlow[v]));
        }
    }
}

// How much of a row a slot has in use: a soft body writes as many particles,
// edges, tets and anchors as it has.
static size_t InUse(const m3World* world, const m3StateArray* entry, int32_t slot, size_t bytes)
{
    const m3SoftBodies* soft = &world->softBodies;
    bool joins = entry->offset >= (uint32_t)offsetof(m3World, softBodies.softSoftCount);
    switch (entry->extent)
    {
    case m3_extent_softParticle:
        return (size_t)soft->softParticleCount[slot] * entry->elementSize;
    case m3_extent_softEdge:
        return (size_t)soft->softEdgeCount[slot] * entry->elementSize;
    case m3_extent_softTet:
        return (size_t)soft->softTetCount[slot] * entry->elementSize;
    case m3_extent_softAnchor:
        return (size_t)(joins ? soft->softSoftCount[slot] : soft->softAnchorCount[slot]) *
               entry->elementSize;
    default:
        return bytes;
    }
}

// Whether every slot in use holds the same in two worlds, what a snapshot
// carries and what it does not.
static void CheckRows(const m3World* a, const m3World* b, const char* when)
{
    for (int32_t i = 0; i < m3_stateTableCount; ++i)
    {
        const m3StateArray* entry = &m3_stateTable[i];
        size_t bytes = 0;
        if (RowOf(a, entry, 0, &bytes) == NULL)
        {
            continue;
        }
        const m3IdPool* pool = m3StatePoolOf(a, m3ExtentPool(entry->extent));
        for (int32_t s = 0; s < pool->maxIndex; ++s)
        {
            if (pool->alive[s] != 0 &&
                memcmp(RowOf(a, entry, s, &bytes), RowOf(b, entry, s, &bytes),
                       InUse(a, entry, s, bytes)) != 0)
            {
                printf("array %d, slot %d, %s\n", i, s, when);
                CHECK(false, "a slot in use holds the same whatever lay there before");
                break;
            }
        }
    }
}

static void CheckSame(m3World* const* worlds, const char* when)
{
    uint64_t hash = m3World_Hash(worlds[0]);
    CHECK(m3World_Hash(worlds[1]) == hash, "a restored world goes on as the first");
    CHECK(m3World_Hash(worlds[2]) == hash, "one with rubbish in its unused slots does too");
    CheckRows(worlds[1], worlds[2], when);
}

static void TestRubbish(uint8_t rubbish, int32_t turn)
{
    m3World* worlds[k_worlds];
    Kit kit;
    worlds[0] = EmptyWorld();
    MakeKit(worlds[0], &kit, turn);
    Step(worlds[0], 10);
    BreakKit(worlds[0], &kit);
    Step(worlds[0], 2);
    int64_t size = SnapshotBytes(worlds[0]);
    void* image = malloc((size_t)size);
    CHECK(Snapshot(worlds[0], image, size) == size, "the world is snapshot");
    for (int32_t w = 1; w < k_worlds; ++w)
    {
        // They come from another life each.
        worlds[w] = EmptyWorld();
        MakeKit(worlds[w], &kit, turn + w);
        Step(worlds[w], 5);
        CHECK(Restore(worlds[w], image, size), "the snapshot is restored");
    }
    Litter(worlds[2], rubbish);
    CheckSame(worlds, "after the restore");

    Kit kits[k_worlds][2];
    for (int32_t round = 0; round < 3; ++round)
    {
        int32_t next = turn + 1 + 2 * round;
        for (int32_t w = 0; w < k_worlds; ++w)
        {
            MakeKit(worlds[w], &kits[w][0], next);
            MakeKit(worlds[w], &kits[w][1], next + 1);
        }
        CheckSame(worlds, "after the creates");
        for (int32_t w = 0; w < k_worlds; ++w)
        {
            Step(worlds[w], 8);
            for (int32_t i = 0; i < k_shapeKinds; ++i)
            {
                m3BodyId body = kits[w][0].bodies[i];
                m3Body_Enable(worlds[w], body, !m3Body_IsEnabled(worlds[w], body));
            }
            Step(worlds[w], 8);
        }
        CheckSame(worlds, "after the steps");
        for (int32_t w = 0; w < k_worlds; ++w)
        {
            BreakKit(worlds[w], &kits[w][0]);
            Step(worlds[w], 4);
        }
        CheckSame(worlds, "after half is destroyed");
        for (int32_t w = 0; w < k_worlds; ++w)
        {
            BreakKit(worlds[w], &kits[w][1]);
            Step(worlds[w], 1);
        }
        CheckSame(worlds, "after all is destroyed");
        Litter(worlds[2], (uint8_t)(rubbish ^ round));
    }
    free(image);
    for (int32_t w = 0; w < k_worlds; ++w)
    {
        m3DestroyWorld(worlds[w]);
    }
}

static m3VehicleId CarOnTheFloor(m3World* world, m3BodyId* chassis)
{
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){0.0, 0.8, 0.0};
    *chassis = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    NewBoxShape(world, *chassis, &sd, (m3Vec3){0.8f, 0.2f, 0.4f});
    m3VehicleDef vd = m3DefaultVehicleDef();
    vd.chassisId = *chassis;
    vd.wheelCount = 4;
    for (int32_t w = 0; w < 4; ++w)
    {
        vd.wheels[w].anchor =
            (m3Vec3){(w & 1) != 0 ? 0.6f : -0.6f, -0.2f, (w & 2) != 0 ? 0.35f : -0.35f};
        vd.wheels[w].driven = true;
    }
    m3VehicleId car = NewVehicle(world, &vd);
    m3DrivetrainDef drive = LockedDrive();
    m3Vehicle_SetDrivetrain(world, car, &drive);
    return car;
}

// A car without throttle stands, whatever the one before it in its slot did:
// its differential does not take the wheels of that one for its own.
static void TestANewCarStands(void)
{
    m3World* world = EmptyWorld();
    m3BodyId chassis;
    m3VehicleId car = CarOnTheFloor(world, &chassis);
    Step(world, 30);
    m3Body_SetLinearVelocity(world, chassis, (m3Vec3){20.0f, 0.0f, 0.0f});
    Step(world, 1);
    DestroyVehicle(world, car);
    DestroyBody(world, chassis);
    (void)CarOnTheFloor(world, &chassis);
    Step(world, 1);
    m3Vec3 goes = m3Body_GetLinearVelocity(world, chassis);
    CHECK(fabsf(goes.x) < 1.0e-4f && fabsf(goes.z) < 1.0e-4f, "a new car stands");
    m3DestroyWorld(world);
}

int main(void)
{
    for (int32_t i = 0; i < 8; ++i)
    {
        s_cells[(i & 1) + 16 * (((i >> 1) & 1) + 16 * ((i >> 2) & 1))] = 1;
    }
    // Small numbers below zero, ones above, flags that are set, and no numbers.
    static const uint8_t rubbish[] = {0xA5, 0x3F, 0x01, 0xFF};
    for (int32_t r = 0; r < 4; ++r)
    {
        for (int32_t turn = 0; turn < 3; ++turn)
        {
            TestRubbish(rubbish[r], turn);
        }
    }
    TestANewCarStands();
    if (s_failures == 0)
    {
        printf("test_dead_rows: all checks passed\n");
        return 0;
    }
    return 1;
}
