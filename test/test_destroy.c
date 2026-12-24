// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// What a destroyed shape or body held wakes and falls: crates asleep on
// every kind of ground, on another crate and a car on its wheels. What lies
// apart from it sleeps on, and a world restored or replayed over the call
// goes on to the bit. Ground that is streamed out can leave it asleep.

#include "helpers.h"
#include "test_harness.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef enum Ground
{
    GROUND_BOX,
    GROUND_PLANE,
    GROUND_MESH,
    GROUND_FIELD,
    GROUND_VOXELS,
    GROUNDS
} Ground;

static m3World* MakeWorld(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 16;
    def.shapeCapacity = 16;
    def.vehicleCapacity = 1;
    def.voxelCapacity = 1;
    return NewWorld(&def);
}

// Ground 4 m wide from the body's origin on, its top at y = 1.
static m3ShapeId AddGround(m3World* world, m3BodyId body, Ground ground)
{
    m3ShapeDef def = m3DefaultShapeDef();
    static const float heights[25];
    static uint8_t cells[4096];
    switch (ground)
    {
    case GROUND_BOX:
        def.localPosition = (m3Vec3){2.0f, 0.5f, 2.0f};
        return NewBoxShape(world, body, &def, (m3Vec3){2.0f, 0.5f, 2.0f});
    case GROUND_PLANE:
    {
        m3Plane plane = {{0.0f, 1.0f, 0.0f}, 1.0f};
        return NewPlaneShape(world, body, &def, &plane);
    }
    case GROUND_MESH:
        def.localPosition = (m3Vec3){0.0f, 1.0f, 0.0f};
        return NewHeightFieldMeshShape(world, body, &def, heights, 5, 5, 1.0f);
    case GROUND_FIELD:
        def.localPosition = (m3Vec3){0.0f, 1.0f, 0.0f};
        return NewHeightFieldShape(world, body, &def, heights, 5, 5, 1.0f);
    default:
        for (int32_t i = 0; i < 4096; ++i)
        {
            cells[i] = i / 16 % 16 < 4 ? 1 : 0;
        }
        return NewVoxelChunkShape(world, body, &def, cells, NULL, 0.25f);
    }
}

static m3BodyId AddCrate(m3World* world, m3Pos3 at)
{
    m3BodyDef def = m3DefaultBodyDef();
    def.type = m3_dynamicBody;
    def.position = at;
    m3BodyId body = NewBody(world, &def);
    m3ShapeDef shape = m3DefaultShapeDef();
    NewBoxShape(world, body, &shape, (m3Vec3){0.25f, 0.25f, 0.25f});
    return body;
}

static void StepN(m3World* world, int32_t steps)
{
    for (int32_t i = 0; i < steps; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
}

static void TestGroundGoes(Ground ground, bool wholeBody)
{
    m3World* world = MakeWorld();
    m3BodyDef def = m3DefaultBodyDef();
    m3BodyId floor = NewBody(world, &def);
    m3ShapeId shape = AddGround(world, floor, ground);
    CHECK(m3Shape_IsValid(world, shape), "the ground is made");
    def.position = (m3Pos3){20.0, 0.0, 0.0};
    (void)AddGround(world, NewBody(world, &def), GROUND_BOX);
    m3BodyId crate = AddCrate(world, (m3Pos3){2.0, 1.25, 2.0});
    m3BodyId apart = AddCrate(world, (m3Pos3){22.0, 1.25, 2.0});
    StepN(world, 120);
    CHECK(!m3Body_IsAwake(world, crate) && !m3Body_IsAwake(world, apart), "both crates sleep");

    static uint8_t tape[1 << 16];
    int64_t size = m3World_GetSnapshotSize(world);
    void* before = malloc((size_t)size);
    void* after = malloc((size_t)size);
    int64_t beforeBytes = before != NULL ? Snapshot(world, before, size) : -1;
    CHECK(beforeBytes > 0 && after != NULL, "a snapshot");
    CHECK(StartJournal(world, tape, sizeof(tape)), "a tape runs");
    CHECK((wholeBody ? m3DestroyBody(world, floor) : m3DestroyShape(world, shape)) == m3_success,
          "the ground goes");
    CHECK(m3Body_IsAwake(world, crate), "what slept on it wakes");
    CHECK(ground == GROUND_PLANE || !m3Body_IsAwake(world, apart), "what lies apart does not");
    int64_t afterBytes = Snapshot(world, after, size);
    CHECK(afterBytes > 0, "a snapshot after it");
    StepN(world, 60);
    int64_t bytes = StopJournal(world);
    CHECK(m3Body_GetPosition(world, crate).y < -2.0, "and falls");
    CHECK(m3Body_GetPosition(world, apart).y > 1.2, "the other stays where it is");

    m3World* replayed = MakeWorld();
    CHECK(m3World_Restore(replayed, before, beforeBytes) == m3_success &&
              ReplayJournal(replayed, tape, bytes),
          "the tape replays");
    m3World* restored = MakeWorld();
    CHECK(m3World_Restore(restored, after, afterBytes) == m3_success, "the snapshot restores");
    StepN(restored, 60);
    CHECK(m3World_Hash(replayed) == m3World_Hash(world), "a replay lands on the same bits");
    CHECK(m3World_Hash(restored) == m3World_Hash(world), "a restored world goes on to the bit");
    free(before);
    free(after);
    m3DestroyWorld(replayed);
    m3DestroyWorld(restored);
    m3DestroyWorld(world);
}

// Ground that is streamed out leaves what lies on it asleep, a crate and a
// door joined to it, and wakes it when it comes back. A replay does the same.
static void TestGroundIsStreamed(Ground ground, bool wholeBody)
{
    m3World* world = MakeWorld();
    m3World* replayed = MakeWorld();
    static uint8_t tape[1 << 16];
    CHECK(StartJournal(world, tape, sizeof(tape)), "a tape runs");
    m3BodyDef def = m3DefaultBodyDef();
    m3BodyId floor = NewBody(world, &def);
    m3ShapeId shape = AddGround(world, floor, ground);
    m3BodyId crate = AddCrate(world, (m3Pos3){2.0, 1.25, 2.0});
    m3BodyId door = AddCrate(world, (m3Pos3){3.0, 1.25, 3.0});
    m3WeldJointDef weld = m3DefaultWeldJointDef();
    weld.bodyIdA = floor;
    weld.bodyIdB = door;
    weld.localAnchorA = (m3Vec3){3.0f, 1.25f, 3.0f};
    if (wholeBody)
    {
        CHECK(m3Joint_IsValid(world, NewWeldJoint(world, &weld)), "the door is joined");
    }
    StepN(world, 120);
    CHECK(!m3Body_IsAwake(world, crate) && !m3Body_IsAwake(world, door), "both sleep");
    double lay = m3Body_GetPosition(world, crate).y;
    CHECK((wholeBody ? m3DestroyBodyKeepAsleep(world, floor)
                     : m3DestroyShapeKeepAsleep(world, shape)) == m3_success,
          "the ground is streamed out");
    StepN(world, 60);
    CHECK(!m3Body_IsAwake(world, crate) && !m3Body_IsAwake(world, door), "both sleep on");
    CHECK(m3Body_GetPosition(world, crate).y == lay, "where they lay");
    m3BodyId back = wholeBody ? NewBody(world, &def) : floor;
    CHECK(m3Shape_IsValid(world, AddGround(world, back, ground)), "the ground comes back");
    CHECK(m3Body_IsAwake(world, crate), "and wakes the crate");
    StepN(world, 120);
    CHECK(!m3Body_IsAwake(world, crate), "which falls asleep again");
    CHECK(fabs(m3Body_GetPosition(world, crate).y - lay) < 0.001, "where it lay");
    int64_t bytes = StopJournal(world);
    CHECK(ReplayJournal(replayed, tape, bytes), "the tape replays");
    CHECK(m3World_Hash(replayed) == m3World_Hash(world), "a replay lands on the same bits");
    m3DestroyWorld(replayed);
    m3DestroyWorld(world);
}

// The lower of two crates goes, and the upper one falls to the ground.
static void TestCrateGoes(void)
{
    m3World* world = MakeWorld();
    m3BodyDef def = m3DefaultBodyDef();
    (void)AddGround(world, NewBody(world, &def), GROUND_BOX);
    m3BodyId lower = AddCrate(world, (m3Pos3){2.0, 1.25, 2.0});
    m3BodyId upper = AddCrate(world, (m3Pos3){2.0, 1.75, 2.0});
    StepN(world, 180);
    CHECK(!m3Body_IsAwake(world, upper), "the stack sleeps");
    CHECK(m3DestroyBody(world, lower) == m3_success, "the lower crate goes");
    CHECK(m3Body_IsAwake(world, upper), "the upper one wakes");
    StepN(world, 60);
    CHECK(m3Body_GetPosition(world, upper).y < 1.26, "and falls to the ground");
    m3DestroyWorld(world);
}

// A sensor holds nothing, so nothing wakes when it goes.
static void TestSensorGoes(void)
{
    m3World* world = MakeWorld();
    m3BodyDef def = m3DefaultBodyDef();
    m3BodyId floor = NewBody(world, &def);
    (void)AddGround(world, floor, GROUND_BOX);
    m3ShapeDef zone = m3DefaultShapeDef();
    zone.isSensor = true;
    zone.localPosition = (m3Vec3){2.0f, 1.0f, 2.0f};
    m3ShapeId sensor = NewBoxShape(world, floor, &zone, (m3Vec3){1.0f, 1.0f, 1.0f});
    m3BodyId crate = AddCrate(world, (m3Pos3){2.0, 1.25, 2.0});
    StepN(world, 120);
    CHECK(!m3Body_IsAwake(world, crate), "a crate sleeps in a sensor");
    CHECK(m3DestroyShape(world, sensor) == m3_success, "the sensor goes");
    CHECK(!m3Body_IsAwake(world, crate), "and the crate sleeps on");
    m3DestroyWorld(world);
}

// A parked car stands on the rays of its wheels, its chassis well above the
// ground. How the ground goes makes no difference to it.
static void TestGroundUnderACarGoes(int32_t how)
{
    m3World* world = MakeWorld();
    m3BodyDef def = m3DefaultBodyDef();
    m3BodyId floor = NewBody(world, &def);
    m3ShapeId shape = AddGround(world, floor, GROUND_BOX);
    def.type = m3_dynamicBody;
    def.position = (m3Pos3){2.0, 2.0, 2.0};
    m3BodyId chassis = NewBody(world, &def);
    m3ShapeDef box = m3DefaultShapeDef();
    box.density = 300.0f;
    NewBoxShape(world, chassis, &box, (m3Vec3){1.0f, 0.25f, 0.5f});
    m3VehicleDef car = m3DefaultVehicleDef();
    car.chassisId = chassis;
    car.wheelCount = 4;
    for (int32_t w = 0; w < 4; ++w)
    {
        car.wheels[w].anchor =
            (m3Vec3){(w & 1) != 0 ? 0.8f : -0.8f, -0.25f, (w & 2) != 0 ? 0.45f : -0.45f};
    }
    CHECK(m3Vehicle_IsValid(world, NewVehicle(world, &car)), "the car is made");
    StepN(world, 300);
    m3Body_SetAwake(world, chassis, false);
    CHECK(!m3Body_IsAwake(world, chassis), "the parked car sleeps");
    CHECK(m3Body_GetPosition(world, chassis).y > 1.3, "its chassis above the ground");
    if (how == 0)
    {
        CHECK(m3DestroyShape(world, shape) == m3_success, "the ground is destroyed");
    }
    else if (how == 1)
    {
        m3Body_Enable(world, floor, false);
    }
    else
    {
        m3Body_SetTransform(world, floor, (m3Pos3){0.0, -9.0, 0.0},
                            (m3Quat){0.0f, 0.0f, 0.0f, 1.0f});
    }
    CHECK(m3Body_IsAwake(world, chassis), "the car wakes");
    StepN(world, 60);
    CHECK(m3Body_GetPosition(world, chassis).y < 0.0, "and falls");
    m3DestroyWorld(world);
}

int main(void)
{
    for (int32_t ground = 0; ground < GROUNDS; ++ground)
    {
        TestGroundGoes((Ground)ground, false);
        TestGroundGoes((Ground)ground, true);
        TestGroundIsStreamed((Ground)ground, false);
        TestGroundIsStreamed((Ground)ground, true);
    }
    TestCrateGoes();
    TestSensorGoes();
    for (int32_t how = 0; how < 3; ++how)
    {
        TestGroundUnderACarGoes(how);
    }
    if (s_failures == 0)
    {
        printf("test_destroy: all checks passed\n");
    }
    return s_failures == 0 ? 0 : 1;
}
