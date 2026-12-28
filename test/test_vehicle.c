// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The vehicle gate: the raycast suspension. A dropped chassis
// settles with every spring at the analytic balance, the pool churns
// and is refused, and a destroyed chassis takes its vehicle with
// it. Wheels are casts, not bodies: nothing here touches contacts.

#include "helpers.h"
#include "test_harness.h"

#include "maul3d/shape.h"
#include "maul3d/vehicle.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static m3World* PlaneWorld(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 16;
    def.shapeCapacity = 16;
    def.vehicleCapacity = 2;
    m3World* world = NewWorld(&def);
    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &gd);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3Plane floor = {{0.0f, 1.0f, 0.0f}, 0.0f};
    NewPlaneShape(world, ground, &sd, &floor);
    return world;
}

// A one-box car: half extents (1.0, 0.25, 0.5), four corner wheels.
static m3VehicleId MakeCar(m3World* world, m3Pos3 at, m3BodyId* outChassis)
{
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = at;
    m3BodyId chassis = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.density = 300.0f; // mass 300 over 1 m^3
    NewBoxShape(world, chassis, &sd, (m3Vec3){1.0f, 0.25f, 0.5f});
    if (outChassis != NULL)
    {
        *outChassis = chassis;
    }
    m3VehicleDef vd = m3DefaultVehicleDef();
    vd.chassisId = chassis;
    vd.wheelCount = 4;
    for (int32_t w = 0; w < 4; ++w)
    {
        vd.wheels[w].anchor =
            (m3Vec3){(w & 1) != 0 ? 0.8f : -0.8f, -0.25f, (w & 2) != 0 ? 0.45f : -0.45f};
        vd.wheels[w].driven = true;
        vd.wheels[w].steerable = (w & 1) != 0; // the +x pair steers
    }
    return NewVehicle(world, &vd);
}

static void TestStraightLine(void)
{
    // Full throttle on a settled car: four driven wheels at 800 N
    // on 300 kg accelerate inside the analytic band, dead straight,
    // and the wheels visibly spin. Setting commands wakes a
    // sleeping chassis (the settle is long enough to sleep one).
    m3World* world = PlaneWorld();
    m3BodyId chassis;
    m3VehicleId car = MakeCar(world, (m3Pos3){0.0, 1.0, 0.0}, &chassis);
    for (int32_t i = 0; i < 300; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    m3Pos3 start = m3Body_GetPosition(world, chassis);
    m3Vehicle_SetCommands(world, car, 1.0f, 0.0f, 0.0f);
    for (int32_t i = 0; i < 120; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    m3Vec3 v = m3Body_GetLinearVelocity(world, chassis);
    m3Pos3 p = m3Body_GetPosition(world, chassis);
    // 3200 N / 300 kg for two seconds is 21.3 m/s in vacuum; the
    // damper phase and tire losses eat some of it.
    CHECK(v.x > 10.0f && v.x < 23.0f, "the car accelerates inside the analytic band");
    CHECK(fabsf(v.z) < 0.01f, "the run is dead straight in velocity");
    CHECK(fabs(p.z - start.z) < 0.01, "the run is dead straight in position");
    CHECK(m3Vehicle_GetWheelSpin(world, car, 0) > 10.0f, "the wheels spin as they roll");
    m3DestroyWorld(world);
}

static void TestSteerCircle(void)
{
    // A steady steer at modest speed circles with the turning
    // radius in the Ackermann neighborhood: R is wheelbase over
    // tan(steer angle), 1.6 / tan(0.6) = 2.3 m, and slip widens it.
    m3World* world = PlaneWorld();
    m3BodyId chassis;
    m3VehicleId car = MakeCar(world, (m3Pos3){0.0, 1.0, 0.0}, &chassis);
    for (int32_t i = 0; i < 120; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    m3Vehicle_SetCommands(world, car, 0.4f, 1.0f, 0.0f);
    for (int32_t i = 0; i < 600; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    m3Vec3 v = m3Body_GetLinearVelocity(world, chassis);
    m3Vec3 w = m3Body_GetAngularVelocity(world, chassis);
    float speed = sqrtf(v.x * v.x + v.z * v.z);
    CHECK(speed > 1.0f, "the circling car keeps real speed");
    CHECK(fabsf(w.y) > 0.3f, "the steer turns the car");
    float radius = speed / fabsf(w.y);
    CHECK(radius > 1.4f && radius < 5.0f, "the turning radius sits near Ackermann");
    m3DestroyWorld(world);
}

static void TestBrakeStop(void)
{
    // Full brake from speed: 1600 N on 300 kg stops a 15 m/s car
    // in under three seconds, and a stopped car STAYS stopped (the
    // brake clamp never reverses rolling).
    m3World* world = PlaneWorld();
    m3BodyId chassis;
    m3VehicleId car = MakeCar(world, (m3Pos3){0.0, 1.0, 0.0}, &chassis);
    for (int32_t i = 0; i < 120; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    m3Vehicle_SetCommands(world, car, 1.0f, 0.0f, 0.0f);
    for (int32_t i = 0; i < 120; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(m3Body_GetLinearVelocity(world, chassis).x > 8.0f, "the car reaches braking speed");
    m3Vehicle_SetCommands(world, car, 0.0f, 0.0f, 1.0f);
    for (int32_t i = 0; i < 240; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    m3Vec3 v = m3Body_GetLinearVelocity(world, chassis);
    CHECK(fabsf(v.x) < 0.2f, "full brake stops the car");
    m3Pos3 before = m3Body_GetPosition(world, chassis);
    for (int32_t i = 0; i < 60; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    m3Pos3 after = m3Body_GetPosition(world, chassis);
    CHECK(fabs(after.x - before.x) < 0.05, "the stopped car stays stopped");
    m3DestroyWorld(world);
}

static void TestSuspensionSettle(void)
{
    // At rest each spring holds a quarter of the weight, and with
    // stiffness = (m / 4) * omega^2 the balance compression is
    // g / omega^2 for ANY mass: hertz 1.5 and gravity 10 give
    // 10 / (2 pi 1.5)^2 = 0.1126 m. The suite reads it back.
    m3World* world = PlaneWorld();
    m3VehicleId car = MakeCar(world, (m3Pos3){0.0, 1.0, 0.0}, NULL);
    CHECK(m3Vehicle_IsValid(world, car), "the car creates");
    for (int32_t i = 0; i < 360; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    float omega = 2.0f * 3.14159265f * 1.5f;
    float balance = 10.0f / (omega * omega);
    float sum = 0.0f;
    for (int32_t w = 0; w < 4; ++w)
    {
        float x = m3Vehicle_GetWheelCompression(world, car, w);
        CHECK(m3Vehicle_IsWheelGrounded(world, car, w), "every wheel finds the plane");
        CHECK(x > 0.8f * balance && x < 1.2f * balance,
              "the compression sits at the analytic balance");
        sum += x;
    }
    for (int32_t w = 1; w < 4; ++w)
    {
        CHECK(fabsf(m3Vehicle_GetWheelCompression(world, car, w) -
                    m3Vehicle_GetWheelCompression(world, car, 0)) < 0.01f,
              "the symmetric drop loads all four corners alike");
    }
    CHECK(sum > 0.0f, "the suspension carries weight");
    m3DestroyWorld(world);
}

static void TestWheelsPassThroughTriggers(void)
{
    m3Pos3 ends[2];
    for (int32_t trigger = 0; trigger < 2; ++trigger)
    {
        m3World* world = PlaneWorld();
        m3BodyDef bd = m3DefaultBodyDef();
        bd.position = (m3Pos3){0.0, 0.1, 0.0};
        m3ShapeDef sd = m3DefaultShapeDef();
        sd.isSensor = true;
        if (trigger != 0)
        {
            NewBoxShape(world, NewBody(world, &bd), &sd, (m3Vec3){5.0f, 0.1f, 5.0f});
        }
        m3BodyId chassis;
        (void)MakeCar(world, (m3Pos3){0.0, 1.2, 0.0}, &chassis);
        for (int32_t i = 0; i < 120; ++i)
        {
            (void)m3World_Step(world, 1.0f / 60.0f, 4);
        }
        ends[trigger] = m3Body_GetPosition(world, chassis);
        m3DestroyWorld(world);
    }
    CHECK(memcmp(&ends[0], &ends[1], sizeof(m3Pos3)) == 0,
          "a car stands on the ground under a trigger");
}

static void TestVoxelDeckAndSeam(void)
{
    // Two welded chunks make one long deck: the car drives across
    // the seam without a hitch, dead straight, at speed.
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 16;
    def.shapeCapacity = 16;
    def.voxelCapacity = 2;
    def.vehicleCapacity = 1;
    m3World* world = NewWorld(&def);
    static uint8_t deck[16 * 16 * 16];
    memset(deck, 0, sizeof(deck));
    for (int32_t z = 0; z < 16; ++z)
    {
        for (int32_t x = 0; x < 16; ++x)
        {
            deck[x + 16 * (0 + 16 * z)] = 1;
            deck[x + 16 * (1 + 16 * z)] = 1;
        }
    }
    m3ShapeDef sd = m3DefaultShapeDef();
    m3BodyDef ga = m3DefaultBodyDef();
    ga.position = (m3Pos3){-8.0, 0.0, -4.0};
    CHECK(m3Shape_IsValid(world,
                          NewVoxelChunkShape(world, NewBody(world, &ga), &sd, deck, NULL, 0.5f)),
          "the west deck creates");
    m3BodyDef gb = m3DefaultBodyDef();
    gb.position = (m3Pos3){0.0, 0.0, -4.0}; // exactly one extent east: welded
    CHECK(m3Shape_IsValid(world,
                          NewVoxelChunkShape(world, NewBody(world, &gb), &sd, deck, NULL, 0.5f)),
          "the east deck creates");

    m3BodyId chassis;
    m3VehicleId car = MakeCar(world, (m3Pos3){-5.0, 2.0, 0.0}, &chassis);
    CHECK(m3Vehicle_IsValid(world, car), "the deck car creates");
    for (int32_t i = 0; i < 90; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    m3Vehicle_SetCommands(world, car, 0.5f, 0.0f, 0.0f);
    for (int32_t i = 0; i < 300; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
        m3Pos3 q = m3Body_GetPosition(world, chassis);
        CHECK(q.y > 1.3 && q.y < 2.2, "the deck ride never hitches");
        if (q.x > 5.0)
        {
            break;
        }
    }
    m3Pos3 p = m3Body_GetPosition(world, chassis);
    CHECK(p.x > 3.0, "the car crosses the welded seam");
    CHECK(fabs(p.z) < 0.05, "the seam crossing stays dead straight");
    m3DestroyWorld(world);
}

static void TestRampClimbAndWall(void)
{
    // A quarter-cell voxel ramp climbs like rough road; a two-meter
    // voxel wall is a wall. The suspension casts do not care about
    // grade, the chassis contact does.
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 16;
    def.shapeCapacity = 16;
    def.voxelCapacity = 2;
    def.vehicleCapacity = 1;
    m3World* world = NewWorld(&def);
    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &gd);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3Plane floor = {{0.0f, 1.0f, 0.0f}, 0.0f};
    NewPlaneShape(world, ground, &sd, &floor);

    // The ramp chunk: one layer per two cells from x = 4.
    static uint8_t ramp[16 * 16 * 16];
    memset(ramp, 0, sizeof(ramp));
    for (int32_t z = 0; z < 16; ++z)
    {
        for (int32_t x = 0; x < 16; ++x)
        {
            int32_t top = x < 4 ? 0 : (x - 4) / 2;
            for (int32_t y = 0; y <= top; ++y)
            {
                ramp[x + 16 * (y + 16 * z)] = 1;
            }
        }
    }
    m3BodyDef rd = m3DefaultBodyDef();
    rd.position = (m3Pos3){0.0, 0.0, -2.0};
    CHECK(m3Shape_IsValid(world,
                          NewVoxelChunkShape(world, NewBody(world, &rd), &sd, ramp, NULL, 0.25f)),
          "the ramp creates");

    // The wall chunk: a two-meter cliff just past the ramp.
    static uint8_t wall[16 * 16 * 16];
    memset(wall, 0, sizeof(wall));
    for (int32_t z = 0; z < 16; ++z)
    {
        for (int32_t y = 0; y < 8; ++y)
        {
            for (int32_t x = 0; x < 2; ++x)
            {
                wall[x + 16 * (y + 16 * z)] = 1;
            }
        }
    }
    m3BodyDef wd = m3DefaultBodyDef();
    wd.position = (m3Pos3){6.0, 1.5, -2.0};
    CHECK(m3Shape_IsValid(world,
                          NewVoxelChunkShape(world, NewBody(world, &wd), &sd, wall, NULL, 0.25f)),
          "the wall creates");

    m3BodyId chassis;
    m3VehicleId car = MakeCar(world, (m3Pos3){-2.5, 1.0, 0.0}, &chassis);
    for (int32_t i = 0; i < 90; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    double y0 = m3Body_GetPosition(world, chassis).y;
    m3Vehicle_SetCommands(world, car, 0.6f, 0.0f, 0.0f);
    double peak = y0;
    for (int32_t i = 0; i < 420; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
        double y = m3Body_GetPosition(world, chassis).y;
        peak = y > peak ? y : peak;
    }
    m3Pos3 p = m3Body_GetPosition(world, chassis);
    CHECK(peak - y0 > 0.8, "the quarter-cell ramp climbs like road");
    CHECK(p.x < 6.2, "the two-meter wall is a wall");
    CHECK(isfinite(p.x) && isfinite(p.y) && isfinite(p.z), "the blocked car stays finite");
    m3DestroyWorld(world);
}

static void TestCarveUnderParkedCar(void)
{
    // A car parked long enough to sleep drops the SAME step its
    // deck is carved away: the wheel rays overlap the region, the
    // chassis wakes, and the suspension reads the void. Without
    // the wheel-ray wake the sleeper hovers on vanished floor.
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 16;
    def.shapeCapacity = 16;
    def.voxelCapacity = 1;
    def.vehicleCapacity = 1;
    m3World* world = NewWorld(&def);
    static uint8_t deck[16 * 16 * 16];
    memset(deck, 0, sizeof(deck));
    for (int32_t z = 0; z < 16; ++z)
    {
        for (int32_t x = 0; x < 16; ++x)
        {
            deck[x + 16 * (0 + 16 * z)] = 1;
            deck[x + 16 * (1 + 16 * z)] = 1;
        }
    }
    m3BodyDef gd = m3DefaultBodyDef();
    gd.position = (m3Pos3){-4.0, 0.0, -4.0};
    m3ShapeDef sd = m3DefaultShapeDef();
    m3ShapeId chunk = NewVoxelChunkShape(world, NewBody(world, &gd), &sd, deck, NULL, 0.5f);
    CHECK(m3Shape_IsValid(world, chunk), "the parking deck creates");

    m3BodyId chassis;
    m3VehicleId car = MakeCar(world, (m3Pos3){0.0, 2.2, 0.0}, &chassis);
    CHECK(m3Vehicle_IsValid(world, car), "the parked car creates");
    for (int32_t i = 0; i < 600; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4); // long enough to sleep
    }
    double parked = m3Body_GetPosition(world, chassis).y;
    CHECK(parked > 1.4 && parked < 2.0, "the car parks on the deck");

    // Carve everything under and around the car.
    int32_t lo[3] = {4, 0, 4};
    int32_t hi[3] = {12, 1, 12};
    int32_t cleared = 0;
    CHECK(m3VoxelChunkShape_ClearBox(world, chunk, lo, hi, &cleared) == m3_success && cleared > 0,
          "the carve clears the deck");
    for (int32_t i = 0; i < 120; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    m3Pos3 p = m3Body_GetPosition(world, chassis);
    CHECK(parked - p.y > 0.5, "the sleeping car drops the step its floor vanishes");
    m3DestroyWorld(world);
}

static void TestHeightfieldDrive(void)
{
    // Rolling terrain through the heightfield path: the car crosses
    // the swells without losing its line.
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 16;
    def.shapeCapacity = 16;
    def.vehicleCapacity = 1;
    m3World* world = NewWorld(&def);
    static float heights[32 * 32];
    for (int32_t z = 0; z < 32; ++z)
    {
        for (int32_t x = 0; x < 32; ++x)
        {
            heights[x + 32 * z] = 0.25f * sinf((float)x * 0.6f);
        }
    }
    m3BodyDef gd = m3DefaultBodyDef();
    gd.position = (m3Pos3){-8.0, 0.0, -8.0};
    m3ShapeDef sd = m3DefaultShapeDef();
    CHECK(m3Shape_IsValid(world, NewHeightFieldMeshShape(world, NewBody(world, &gd), &sd, heights,
                                                         32, 32, 0.5f)),
          "the terrain creates");

    m3BodyId chassis;
    m3VehicleId car = MakeCar(world, (m3Pos3){-5.0, 1.5, 0.0}, &chassis);
    for (int32_t i = 0; i < 90; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    m3Vehicle_SetCommands(world, car, 0.5f, 0.0f, 0.0f);
    for (int32_t i = 0; i < 300; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
        if (m3Body_GetPosition(world, chassis).x > 4.0)
        {
            break; // stop well before the terrain's east edge
        }
    }
    m3Pos3 p = m3Body_GetPosition(world, chassis);
    CHECK(p.x > -1.0, "the car crosses the swells");
    CHECK(fabs(p.z) < 0.2, "the swells do not steal the line");
    CHECK(p.y > 0.5 && p.y < 2.5, "the ride height stays sane");
    m3DestroyWorld(world);
}

static void TestPoolAndCascade(void)
{
    // Capacity two: the third car refuses; destroying a chassis
    // destroys its vehicle (the cascade rule); stale handles no-op
    // and read zeros.
    m3World* world = PlaneWorld();
    m3BodyId chassisA;
    m3VehicleId a = MakeCar(world, (m3Pos3){0.0, 1.0, 0.0}, &chassisA);
    m3VehicleId b = MakeCar(world, (m3Pos3){4.0, 1.0, 0.0}, NULL);
    CHECK(m3Vehicle_IsValid(world, a) && m3Vehicle_IsValid(world, b), "the pool serves two");
    m3VehicleId c = MakeCar(world, (m3Pos3){8.0, 1.0, 0.0}, NULL);
    CHECK(!m3Vehicle_IsValid(world, c), "the full pool refuses the third");

    DestroyBody(world, chassisA);
    CHECK(!m3Vehicle_IsValid(world, a), "the chassis takes its vehicle with it");
    CHECK(m3Vehicle_GetWheelCompression(world, a, 0) == 0.0f, "a stale handle reads zero");
    CHECK(!m3Vehicle_IsWheelGrounded(world, a, 0), "a stale handle grounds nothing");
    DestroyVehicle(world, a); // stale: no-op
    (void)m3World_Step(world, 1.0f / 60.0f, 4);
    CHECK(m3Vehicle_IsValid(world, b), "the survivor drives on");

    m3VehicleId d = MakeCar(world, (m3Pos3){8.0, 1.0, 0.0}, NULL);
    CHECK(m3Vehicle_IsValid(world, d), "the freed slot serves again");
    m3DestroyWorld(world);
}

static void TestFerryRideAndChurn(void)
{
    // A car parked on a moving kinematic ferry rides it (the tire works in surface-relative
    // velocity), and stops with it; then vehicle churn twins prove the pool under create/destroy
    // load.
    m3World* world = PlaneWorld();
    m3ShapeDef sd = m3DefaultShapeDef();
    m3BodyDef fd = m3DefaultBodyDef();
    fd.type = m3_kinematicBody;
    fd.position = (m3Pos3){0.0, 1.0, 0.0};
    m3BodyId ferry = NewBody(world, &fd);
    NewBoxShape(world, ferry, &sd, (m3Vec3){3.0f, 0.25f, 3.0f}); // top at 1.25

    m3BodyId chassis;
    m3VehicleId car = MakeCar(world, (m3Pos3){0.0, 2.5, 0.0}, &chassis);
    CHECK(m3Vehicle_IsValid(world, car), "the ferry car creates");
    for (int32_t i = 0; i < 120; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    double x0 = m3Body_GetPosition(world, chassis).x;
    // Handbrake on: free-rolling wheels have no longitudinal grip
    // by design (that is what wheels are), so parking on a ferry
    // that sails along the car's forward axis takes the brake.
    m3Vehicle_SetCommands(world, car, 0.0f, 0.0f, 1.0f);
    m3Body_SetLinearVelocity(world, ferry, (m3Vec3){0.6f, 0.0f, 0.0f});
    for (int32_t i = 0; i < 120; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    m3Pos3 p = m3Body_GetPosition(world, chassis);
    CHECK(p.x - x0 > 0.9 && p.x - x0 < 1.3, "the parked car rides the ferry");
    m3Body_SetLinearVelocity(world, ferry, (m3Vec3){0.0f, 0.0f, 0.0f});
    for (int32_t i = 0; i < 90; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    m3Vec3 v = m3Body_GetLinearVelocity(world, chassis);
    CHECK(fabsf(v.x) < 0.05f, "the car stops with its ferry");
    m3DestroyWorld(world);

    // Churn twins: create, drive, destroy, repeat, on two worlds.
    uint64_t hashes[2];
    for (int32_t run = 0; run < 2; ++run)
    {
        m3World* sea = PlaneWorld();
        for (int32_t cycle = 0; cycle < 6; ++cycle)
        {
            m3BodyId body;
            m3VehicleId veh = MakeCar(sea, (m3Pos3){(double)(cycle % 3) * 3.0, 1.0, 0.0}, &body);
            CHECK(m3Vehicle_IsValid(sea, veh), "the churn car creates");
            m3Vehicle_SetCommands(sea, veh, 0.7f, cycle % 2 == 0 ? 0.4f : -0.4f, 0.0f);
            for (int32_t i = 0; i < 30; ++i)
            {
                (void)m3World_Step(sea, 1.0f / 60.0f, 4);
            }
            if (cycle % 2 == 0)
            {
                DestroyVehicle(sea, veh); // the chassis remains a plain body
            }
            else
            {
                DestroyBody(sea, body); // the cascade path
            }
        }
        hashes[run] = m3World_Hash(sea);
        m3DestroyWorld(sea);
    }
    CHECK(hashes[0] == hashes[1], "twin churns are bit-identical");
}

static void TestDriveOnFragment(void)
{
    // Newton holds on loose ground: a car driving across a
    // free-sliding slab (a raft on a frictionless table: held up,
    // free sideways, no outside friction to hide the books) kicks the slab backward
    // while the car goes forward. On a plane, even an icy one, the
    // plane's friction would take part of the kick and hide it; on
    // the frictionless hover only the car and the slab act sideways.
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 16;
    def.shapeCapacity = 16;
    def.vehicleCapacity = 1;
    m3World* world = NewWorld(&def);
    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &gd);
    m3ShapeDef gs = m3DefaultShapeDef();
    gs.friction = 0.0f; // a frictionless table: it holds the raft
                        // up and hides nothing sideways (geometric
                        // mixing makes the pair friction zero)
    m3Plane floor = {{0.0f, 1.0f, 0.0f}, 0.0f};
    NewPlaneShape(world, ground, &gs, &floor);

    m3BodyDef slabDef = m3DefaultBodyDef();
    slabDef.type = m3_dynamicBody;
    slabDef.position = (m3Pos3){0.0, 0.15, 0.0};
    m3BodyId slab = NewBody(world, &slabDef);
    m3ShapeDef ss = m3DefaultShapeDef();
    ss.density = 500.0f; // 4 x 0.3 x 4 slab: 2400 kg
    NewBoxShape(world, slab, &ss, (m3Vec3){2.0f, 0.15f, 2.0f});

    m3BodyId chassis;
    m3VehicleId car = MakeCar(world, (m3Pos3){-1.0, 1.2, 0.0}, &chassis);
    for (int32_t i = 0; i < 90; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    m3Vehicle_SetCommands(world, car, 1.0f, 0.0f, 0.0f);
    for (int32_t i = 0; i < 40; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    m3Vec3 vCar = m3Body_GetLinearVelocity(world, chassis);
    m3Vec3 vSlab = m3Body_GetLinearVelocity(world, slab);
    CHECK(vCar.x > 0.5f, "the car drives forward off the raft");
    CHECK(vSlab.x < -0.05f, "the raft takes the drive reaction backward");
    m3DestroyWorld(world);
}

static void TestVehicleContracts(void)
{
    // Hostile defs refuse with the null id, loudly documented.
    m3World* world = PlaneWorld();
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){0.0, 1.0, 0.0};
    m3BodyId chassis = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    NewBoxShape(world, chassis, &sd, (m3Vec3){1.0f, 0.25f, 0.5f});

    m3VehicleDef vd = m3DefaultVehicleDef();
    vd.chassisId = chassis;
    vd.wheelCount = 0;
    CHECK(!m3Vehicle_IsValid(world, NewVehicle(world, &vd)), "zero wheels refuse");
    vd.wheelCount = M3_MAX_VEHICLE_WHEELS + 1;
    CHECK(!m3Vehicle_IsValid(world, NewVehicle(world, &vd)), "nine wheels refuse");
    vd.wheelCount = 4;
    vd.wheels[2].radius = 0.0f;
    CHECK(!m3Vehicle_IsValid(world, NewVehicle(world, &vd)), "a zero radius refuses");
    vd = m3DefaultVehicleDef();
    vd.chassisId = chassis;
    vd.wheelCount = 4;
    vd.wheels[1].travel = vd.wheels[1].restLength + 0.1f;
    CHECK(!m3Vehicle_IsValid(world, NewVehicle(world, &vd)), "travel past rest length refuses");
    vd = m3DefaultVehicleDef();
    vd.chassisId = chassis;
    vd.wheelCount = 4;
    vd.wheels[0].direction = (m3Vec3){0.0f, 0.0f, 0.0f};
    CHECK(!m3Vehicle_IsValid(world, NewVehicle(world, &vd)), "a zero direction refuses");
    vd = m3DefaultVehicleDef();
    vd.chassisId = chassis;
    vd.wheelCount = 4;
    float bad;
    uint32_t nanBits = 0x7FC00000u;
    memcpy(&bad, &nanBits, sizeof(bad));
    vd.wheels[3].springHertz = bad;
    CHECK(!m3Vehicle_IsValid(world, NewVehicle(world, &vd)), "a NaN hertz refuses");

    // A static chassis refuses (vehicles spring against dynamics).
    m3BodyDef st = m3DefaultBodyDef();
    st.position = (m3Pos3){4.0, 1.0, 0.0};
    m3BodyId wallBody = NewBody(world, &st);
    vd = m3DefaultVehicleDef();
    vd.chassisId = wallBody;
    vd.wheelCount = 4;
    CHECK(!m3Vehicle_IsValid(world, NewVehicle(world, &vd)), "a static chassis refuses");

    // The airborne contract: a car in the air reads zero compression
    // and no contact on every wheel.
    m3VehicleDef good = m3DefaultVehicleDef();
    good.chassisId = chassis;
    good.wheelCount = 4;
    for (int32_t w = 0; w < 4; ++w)
    {
        good.wheels[w].anchor =
            (m3Vec3){(w & 1) != 0 ? 0.8f : -0.8f, -0.25f, (w & 2) != 0 ? 0.45f : -0.45f};
    }
    m3VehicleId car = NewVehicle(world, &good);
    CHECK(m3Vehicle_IsValid(world, car), "the good def creates");
    m3Body_SetLinearVelocity(world, chassis, (m3Vec3){0.0f, 10.0f, 0.0f});
    (void)m3World_Step(world, 1.0f / 60.0f, 4);
    for (int32_t i = 0; i < 30; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(m3Vehicle_GetWheelCompression(world, car, 5) == 0.0f, "an out-of-range wheel reads zero");
    m3DestroyWorld(world);
}

// A car on six driven wheels, without throttle.
static m3BodyId SixWheeler(m3World* world, m3Pos3 at, m3Vec3 velocity, m3DifferentialMode mode)
{
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = at;
    bd.linearVelocity = velocity;
    m3BodyId chassis = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    NewBoxShape(world, chassis, &sd, (m3Vec3){1.0f, 0.2f, 0.4f});
    m3VehicleDef vd = m3DefaultVehicleDef();
    vd.chassisId = chassis;
    vd.wheelCount = 6;
    static const float along[3] = {-0.8f, 0.4f, 0.9f};
    for (int32_t w = 0; w < 6; ++w)
    {
        vd.wheels[w].anchor = (m3Vec3){along[w / 2], -0.2f, (w & 1) != 0 ? 0.4f : -0.4f};
        vd.wheels[w].driven = true;
    }
    m3DrivetrainDef drive = m3DefaultDrivetrainDef();
    drive.differentialMode = mode;
    drive.differentialCoupling = 200.0f;
    m3Vehicle_SetDrivetrain(world, NewVehicle(world, &vd), &drive);
    return chassis;
}

// How fast a car gets that has gone at 20 m/s and comes to a stop with its last
// two wheels past an edge.
static float FastestAtTheEdge(m3DifferentialMode mode)
{
    m3WorldDef def = m3DefaultWorldDef();
    m3World* world = NewWorld(&def);
    m3BodyDef bd = m3DefaultBodyDef();
    bd.position = (m3Pos3){-20.0, -0.5, 0.0};
    m3ShapeDef sd = m3DefaultShapeDef();
    NewBoxShape(world, NewBody(world, &bd), &sd, (m3Vec3){20.0f, 0.5f, 4.0f});
    m3Vec3 still = {0.0f, 0.0f, 0.0f};
    m3BodyId chassis = SixWheeler(world, (m3Pos3){-20.0, 0.8, 0.0}, still, mode);
    for (int32_t t = 0; t < 60; ++t)
    {
        CHECK(m3World_Step(world, 1.0f / 60.0f, 4) == m3_success, "the car settles");
    }
    m3Body_SetLinearVelocity(world, chassis, (m3Vec3){20.0f, 0.0f, 0.0f});
    CHECK(m3World_Step(world, 1.0f / 60.0f, 4) == m3_success, "the car goes");
    m3Pos3 over = m3Body_GetPosition(world, chassis);
    over.x = -0.65;
    m3Body_SetTransform(world, chassis, over, m3Body_GetRotation(world, chassis));
    m3Body_SetLinearVelocity(world, chassis, still);
    m3Body_SetAngularVelocity(world, chassis, still);
    float most = 0.0f;
    for (int32_t t = 0; t < 30; ++t)
    {
        CHECK(m3World_Step(world, 1.0f / 60.0f, 4) == m3_success, "the car stands");
        most = fmaxf(most, fabsf(m3Body_GetLinearVelocity(world, chassis).x));
    }
    m3DestroyWorld(world);
    return most;
}

// A wheel in the air keeps no speed that the differential could hold the others
// to: without throttle a locked one leaves the car as an open one does, on an
// edge and in the step in which it lands.
static void TestAWheelInTheAirDoesNotPull(void)
{
    float open = FastestAtTheEdge(m3_differentialOpen);
    float locked = FastestAtTheEdge(m3_differentialLocked);
    CHECK(locked < open + 0.2f, "a car without throttle is not pulled by its wheels in the air");

    float after[2];
    for (int32_t i = 0; i < 2; ++i)
    {
        m3World* world = PlaneWorld();
        m3BodyId chassis = SixWheeler(world, (m3Pos3){0.0, 0.8, 0.0}, (m3Vec3){20.0f, 0.0f, 0.0f},
                                      i == 0 ? m3_differentialOpen : m3_differentialLocked);
        CHECK(m3World_Step(world, 1.0f / 60.0f, 4) == m3_success, "the car lands");
        after[i] = m3Body_GetLinearVelocity(world, chassis).x;
        m3DestroyWorld(world);
    }
    CHECK(fabsf(after[0] - after[1]) < 1.0e-3f, "a car that lands at speed is not braked by it");
}

// A car that leans itself upright is disabled while it lies on its side. It goes on
// turning, and may not turn faster than a snapshot holds.
static void TestADisabledLeaningCarIsSavable(void)
{
    static uint8_t saved[1 << 20];
    m3World* world = PlaneWorld();
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position.y = 2.0;
    bd.rotation = (m3Quat){0.7071068f, 0.0f, 0.0f, 0.7071068f};
    bd.enable = false;
    m3BodyId chassis = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    NewBoxShape(world, chassis, &sd, (m3Vec3){1.0f, 0.25f, 0.5f});
    m3VehicleDef vd = m3DefaultVehicleDef();
    vd.chassisId = chassis;
    vd.wheelCount = 2;
    vd.wheels[0].anchor = (m3Vec3){-0.8f, -0.25f, 0.0f};
    vd.wheels[1].anchor = (m3Vec3){0.8f, -0.25f, 0.0f};
    vd.leanStabilization = 1.0e4f;
    NewVehicle(world, &vd);
    for (int32_t i = 0; i < 60; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    int64_t size = Snapshot(world, saved, (int64_t)sizeof(saved));
    CHECK(size > 0 && Restore(world, saved, size), "a disabled car that leans can be saved");
    m3DestroyWorld(world);
}

int main(void)
{
    TestSuspensionSettle();
    TestStraightLine();
    TestSteerCircle();
    TestBrakeStop();
    TestWheelsPassThroughTriggers();
    TestVoxelDeckAndSeam();
    TestRampClimbAndWall();
    TestCarveUnderParkedCar();
    TestADisabledLeaningCarIsSavable();
    TestHeightfieldDrive();
    TestFerryRideAndChurn();
    TestDriveOnFragment();
    TestPoolAndCascade();
    TestVehicleContracts();
    TestAWheelInTheAirDoesNotPull();
    if (s_failures == 0)
    {
        printf("test_vehicle: all green\n");
        return 0;
    }
    printf("test_vehicle: %d failure(s)\n", s_failures);
    return 1;
}
