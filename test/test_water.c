// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The water gate: a world-anchored box of water floats what
// should float, sinks what should sink, carries what drifts into
// its current, and wakes sleepers when the tide arrives or leaves.
// No fluid sim BY LAW.

#include "helpers.h"
#include "test_harness.h"

#include "maul3d/body.h"
#include "maul3d/shape.h"
#include "maul3d/softbody.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static m3World* Pool(m3WaterVolumeId* outWater, float flowX)
{
    // A floor at y = 0 and a 4-meter-deep basin of water above it.
    m3WorldDef wd = m3DefaultWorldDef();
    wd.bodyCapacity = 16;
    wd.shapeCapacity = 16;
    m3World* world = NewWorld(&wd);
    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &gd);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3Plane floor = {{0.0f, 1.0f, 0.0f}, 0.0f};
    NewPlaneShape(world, ground, &sd, &floor);
    m3WaterVolumeDef wdf = m3DefaultWaterVolumeDef();
    wdf.bounds.lowerBound = (m3Pos3){-10.0, 0.0, -10.0};
    wdf.bounds.upperBound = (m3Pos3){10.0, 4.0, 10.0};
    wdf.flow = (m3Vec3){flowX, 0.0f, 0.0f};
    m3WaterVolumeId water = NewWaterVolume(world, &wdf);
    if (outWater != NULL)
    {
        *outWater = water;
    }
    return world;
}

static m3BodyId DropCrate(m3World* world, double x, double y, float density)
{
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){x, y, 0.0};
    m3BodyId crate = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.density = density;
    NewBoxShape(world, crate, &sd, (m3Vec3){0.3f, 0.3f, 0.3f});
    return crate;
}

static void TestFloatAndSink(void)
{
    m3WaterVolumeId water;
    m3World* world = Pool(&water, 0.0f);
    CHECK(m3WaterVolume_IsValid(world, water), "the basin fills");
    m3BodyId cork = DropCrate(world, -2.0, 6.0, 400.0f);  // lighter than water
    m3BodyId anvil = DropCrate(world, 2.0, 6.0, 3000.0f); // heavier than water
    for (int32_t i = 0; i < 420; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    double corkY = m3Body_GetPosition(world, cork).y;
    double anvilY = m3Body_GetPosition(world, anvil).y;
    CHECK(corkY > 2.5 && corkY < 4.6, "the light crate floats near the surface");
    CHECK(anvilY < 0.8, "the dense crate sinks to the floor");
    m3DestroyWorld(world);
}

static void TestFlowCarries(void)
{
    m3World* still = Pool(NULL, 0.0f);
    m3World* river = Pool(NULL, 1.5f);
    m3BodyId a = DropCrate(still, 0.0, 3.5, 400.0f);
    m3BodyId b = DropCrate(river, 0.0, 3.5, 400.0f);
    for (int32_t i = 0; i < 300; ++i)
    {
        (void)m3World_Step(still, 1.0f / 60.0f, 4);
        (void)m3World_Step(river, 1.0f / 60.0f, 4);
    }
    double ax = m3Body_GetPosition(still, a).x;
    double bx = m3Body_GetPosition(river, b).x;
    CHECK(fabs(ax) < 0.2, "still water leaves the floater in place");
    CHECK(bx > 2.0, "the current carries the floater downstream");
    m3DestroyWorld(still);
    m3DestroyWorld(river);
}

static void TestTideWakesSleepers(void)
{
    // A crate falls asleep on the dry floor; the tide comes in and
    // it wakes and floats off. Then the tide goes out under a
    // floater and it wakes to fall.
    m3WorldDef wd = m3DefaultWorldDef();
    wd.bodyCapacity = 16;
    wd.shapeCapacity = 16;
    m3World* world = NewWorld(&wd);
    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &gd);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3Plane floor = {{0.0f, 1.0f, 0.0f}, 0.0f};
    NewPlaneShape(world, ground, &sd, &floor);
    m3BodyId crate = DropCrate(world, 0.0, 0.6, 300.0f);
    for (int32_t i = 0; i < 240; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(!m3Body_IsAwake(world, crate), "the crate sleeps on the dry floor");
    m3WaterVolumeDef wdf = m3DefaultWaterVolumeDef();
    wdf.bounds.lowerBound = (m3Pos3){-5.0, 0.0, -5.0};
    wdf.bounds.upperBound = (m3Pos3){5.0, 3.0, 5.0};
    m3WaterVolumeId tide = NewWaterVolume(world, &wdf);
    CHECK(m3Body_IsAwake(world, crate), "the incoming tide wakes the sleeper");
    for (int32_t i = 0; i < 420; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(m3Body_GetPosition(world, crate).y > 1.5, "the woken crate floats up");
    DestroyWaterVolume(world, tide);
    for (int32_t i = 0; i < 300; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(m3Body_GetPosition(world, crate).y < 0.8, "the ebb drops the floater back");
    m3DestroyWorld(world);
}

// Water wakes what it reaches and not what lies beside it, however far the
// tree's box for a crate stands out: by up to 10 cm, from where it once was.
static void TestWaterWakesWhatItReaches(void)
{
    m3WorldDef wd = m3DefaultWorldDef();
    m3World* world = NewWorld(&wd);
    m3BodyDef gd = m3DefaultBodyDef();
    m3ShapeDef sd = m3DefaultShapeDef();
    m3Plane floor = {{0.0f, 1.0f, 0.0f}, 0.0f};
    NewPlaneShape(world, NewBody(world, &gd), &sd, &floor);
    m3BodyId reached = DropCrate(world, 0.0, 0.31, 300.0f);
    m3BodyId beside = DropCrate(world, 1.35, 0.31, 300.0f); // 5 cm past the water's end
    for (int32_t i = 0; i < 240; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(!m3Body_IsAwake(world, reached) && !m3Body_IsAwake(world, beside), "both sleep");
    m3WaterVolumeDef def = m3DefaultWaterVolumeDef();
    def.bounds.lowerBound = (m3Pos3){-1.0, 0.0, -1.0};
    def.bounds.upperBound = (m3Pos3){1.0, 0.1, 1.0};
    m3WaterVolumeId water = NewWaterVolume(world, &def);
    CHECK(m3Body_IsAwake(world, reached), "the water wakes the crate it reaches");
    CHECK(!m3Body_IsAwake(world, beside), "and not the one 5 cm beside it");
    DestroyWaterVolume(world, water);
    CHECK(!m3Body_IsAwake(world, beside), "nor when it goes");
    m3DestroyWorld(world);
}

static void TestWaterWalls(void)
{
    m3WorldDef wd = m3DefaultWorldDef();
    wd.bodyCapacity = 8;
    wd.shapeCapacity = 8;
    m3World* world = NewWorld(&wd);
    uint64_t before = m3World_Hash(world);
    m3WaterVolumeDef def = m3DefaultWaterVolumeDef();
    def.bounds.upperBound = def.bounds.lowerBound; // empty box
    CHECK(!m3WaterVolume_IsValid(world, NewWaterVolume(world, &def)), "an empty box refuses");
    // A box inverted on any axis, or flat on one, can never hold a body:
    // m3_errorInvalid, one misuse, and no slot, which the eight volumes
    // below then fill.
    for (int32_t axis = 0; axis < 3; ++axis)
    {
        for (int32_t flat = 0; flat < 2; ++flat)
        {
            def = m3DefaultWaterVolumeDef();
            double* lower = axis == 0
                                ? &def.bounds.lowerBound.x
                                : (axis == 1 ? &def.bounds.lowerBound.y : &def.bounds.lowerBound.z);
            double upper = axis == 0
                               ? def.bounds.upperBound.x
                               : (axis == 1 ? def.bounds.upperBound.y : def.bounds.upperBound.z);
            *lower = flat != 0 ? upper : upper + 1.0;
            m3WaterVolumeId volume = m3_nullWaterVolumeId;
            CHECK_REFUSES(world,
                          CHECK(m3CreateWaterVolume(world, &def, &volume) == m3_errorInvalid,
                                "an inverted or flat box is m3_errorInvalid"),
                          "an inverted or flat box counts one misuse");
            CHECK(!m3WaterVolume_IsValid(world, volume), "and makes no volume");
        }
    }
    def = m3DefaultWaterVolumeDef();
    def.density = -5.0f;
    CHECK(!m3WaterVolume_IsValid(world, NewWaterVolume(world, &def)), "negative density refuses");
    def = m3DefaultWaterVolumeDef();
    def.bounds.lowerBound.x = (double)NAN;
    CHECK(!m3WaterVolume_IsValid(world, NewWaterVolume(world, &def)), "a NaN corner refuses");
    def = m3DefaultWaterVolumeDef();
    def.linearDrag = -1.0f;
    CHECK(!m3WaterVolume_IsValid(world, NewWaterVolume(world, &def)), "negative drag refuses");
    CHECK(m3World_Hash(world) == before, "refused water moved no bits");
    // The ninth volume refuses loudly.
    m3WaterVolumeId ids[8];
    def = m3DefaultWaterVolumeDef();
    for (int32_t k = 0; k < 8; ++k)
    {
        def.bounds.lowerBound = (m3Pos3){(double)k * 3.0, 0.0, 0.0};
        def.bounds.upperBound = (m3Pos3){(double)k * 3.0 + 2.0, 2.0, 2.0};
        ids[k] = NewWaterVolume(world, &def);
        CHECK(m3WaterVolume_IsValid(world, ids[k]), "eight volumes fit");
    }
    def.bounds.lowerBound = (m3Pos3){30.0, 0.0, 0.0};
    def.bounds.upperBound = (m3Pos3){32.0, 2.0, 2.0};
    CHECK(!m3WaterVolume_IsValid(world, NewWaterVolume(world, &def)), "the ninth refuses");
    DestroyWaterVolume(world, ids[3]);
    CHECK(!m3WaterVolume_IsValid(world, ids[3]), "a destroyed volume goes stale");
    DestroyWaterVolume(world, ids[3]); // stale destroy: quiet no-op
    m3DestroyWorld(world);
}

static void TestSoftBuoyancy(void)
{
    // The density-1000 particle convention: in a density-1500
    // basin a cloth hangs high in the water column while its dry
    // twin crumples to the floor; a current drags the wet one
    // downstream.
    double wetY = 0.0;
    double dryY = 0.0;
    double wetX = 0.0;
    for (int32_t pass = 0; pass < 2; ++pass)
    {
        m3WorldDef wd = m3DefaultWorldDef();
        wd.bodyCapacity = 8;
        wd.shapeCapacity = 8;
        m3World* world = NewWorld(&wd);
        m3BodyDef gd = m3DefaultBodyDef();
        m3BodyId ground = NewBody(world, &gd);
        m3ShapeDef sd = m3DefaultShapeDef();
        m3Plane floor = {{0.0f, 1.0f, 0.0f}, 0.0f};
        NewPlaneShape(world, ground, &sd, &floor);
        if (pass == 1)
        {
            m3WaterVolumeDef wdf = m3DefaultWaterVolumeDef();
            wdf.bounds.lowerBound = (m3Pos3){-8.0, 0.0, -8.0};
            wdf.bounds.upperBound = (m3Pos3){8.0, 4.0, 8.0};
            wdf.density = 1500.0f;
            wdf.flow = (m3Vec3){0.8f, 0.0f, 0.0f};
            NewWaterVolume(world, &wdf);
        }
        m3SoftBodyDef sb = m3DefaultSoftBodyDef();
        sb.position = (m3Pos3){0.0, 3.0, 0.0};
        sb.countX = 4;
        sb.countY = 1;
        sb.countZ = 4;
        sb.spacing = 0.25f;
        m3SoftBodyId cloth = NewSoftBody(world, &sb);
        CHECK(m3SoftBody_IsValid(world, cloth), "the cloth creates");
        for (int32_t i = 0; i < 300; ++i)
        {
            (void)m3World_Step(world, 1.0f / 60.0f, 4);
        }
        m3Pos3 c = m3SoftBody_GetParticlePosition(world, cloth, 5);
        if (pass == 0)
        {
            dryY = c.y;
        }
        else
        {
            wetY = c.y;
            wetX = c.x;
        }
        m3DestroyWorld(world);
    }
    CHECK(dryY < 0.5, "the dry cloth crumples to the floor");
    CHECK(wetY > dryY + 0.8 && wetY < 4.2, "the wet cloth hangs high in the column");
    CHECK(wetX > 1.0 && wetX < 0.25 + 0.8 * 5.0, "the current drags the wet cloth downstream");
}

// Any finite drag is a valid volume. A particle's drag pulls it toward
// the flow without passing it, as a rigid body's does: an explicit step
// with h times the drag past 1 once flipped and multiplied the velocity
// every substep, past the speed cap, until the lattice went NaN.
static void TestSoftDragNeverOvershoots(void)
{
    m3WorldDef wd = m3DefaultWorldDef();
    m3World* world = NewWorld(&wd);
    m3WaterVolumeDef wdf = m3DefaultWaterVolumeDef();
    wdf.bounds.lowerBound = (m3Pos3){-8.0, -8.0, -8.0};
    wdf.bounds.upperBound = (m3Pos3){8.0, 8.0, 8.0};
    wdf.flow = (m3Vec3){0.5f, 0.0f, 0.0f};
    wdf.linearDrag = 2.5e30f;
    NewWaterVolume(world, &wdf);
    m3SoftBodyDef sb = m3DefaultSoftBodyDef();
    sb.countX = 2;
    sb.countY = 2;
    sb.countZ = 1;
    m3SoftBodyId cloth = NewSoftBody(world, &sb);
    m3Pos3 start[4];
    for (int32_t p = 0; p < 4; ++p)
    {
        start[p] = m3SoftBody_GetParticlePosition(world, cloth, p);
    }
    for (int32_t i = 0; i < 60; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    bool carried = true;
    for (int32_t p = 0; p < 4; ++p)
    {
        m3Pos3 c = m3SoftBody_GetParticlePosition(world, cloth, p);
        carried = carried && fabs(c.x - start[p].x - 0.5) < 0.01 && fabs(c.y - start[p].y) < 0.01 &&
                  fabs(c.z - start[p].z) < 0.01;
    }
    CHECK(carried, "a drag past any step's reach carries the cloth with the flow, no faster");
    m3DestroyWorld(world);
}

// A thin rod's loose box under eight dense volumes: the water's torque
// about the rod's own axis, where its inertia sits at the floor, would
// spin it past float range in one step, and a drag or damping factor of
// zero would turn that into a NaN the speed cap traps on. Only that
// increment, past float range, is held to the speed limit, so the rod
// spins at the world's cap instead.
static void TestThinRodStaysFinite(float waterDrag, float bodyDamping)
{
    m3WorldDef wd = m3DefaultWorldDef();
    wd.gravity = (m3Vec3){0.0f, -1.0e4f, -1.0e4f};
    m3World* world = NewWorld(&wd);
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.rotation = (m3Quat){0.3390050f, 0.3390050f, 0.0f, 0.8775826f}; // 1 rad about (1, 1, 0)
    bd.angularDamping = bodyDamping;
    m3BodyId rod = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.density = 3.5e-5f; // a principal moment just above the floor
    m3Capsule capsule = {{-1.0e4f, 0.0f, 0.0f}, {1.0e4f, 0.0f, 0.0f}, 1.0e-3f};
    NewCapsuleShape(world, rod, &sd, &capsule);
    m3WaterVolumeDef wdf = m3DefaultWaterVolumeDef();
    wdf.bounds.lowerBound = (m3Pos3){-1.0e5, -1.0e5, 0.0};
    wdf.bounds.upperBound = (m3Pos3){1.0e5, 0.0, 1.0e5};
    wdf.density = 1.0e6f;
    wdf.angularDrag = waterDrag;
    bool made = true;
    for (int32_t k = 0; k < 8; ++k)
    {
        made = made && m3WaterVolume_IsValid(world, NewWaterVolume(world, &wdf));
    }
    CHECK(made, "eight overlapping volumes are made");
    CHECK(m3World_Step(world, 10.0f, 1) == m3_success, "the rod's step runs");
    m3Vec3 w = m3Body_GetAngularVelocity(world, rod);
    m3Vec3 v = m3Body_GetLinearVelocity(world, rod);
    float cap = wd.maximumAngularSpeed;
    CHECK(isfinite(w.x) && isfinite(w.y) && isfinite(w.z) && isfinite(v.x) && isfinite(v.y) &&
              isfinite(v.z),
          "the rod's velocities stay finite");
    CHECK(sqrtf(w.x * w.x + w.y * w.y + w.z * w.z) <= cap * 1.0001f,
          "the rod spins at most at the world's cap");
    m3DestroyWorld(world);
}

// A 2e4 m cube of density 1e6 in water of density 1e6 under gravity
// 100: forces near 1e21 N, all finite, so nothing holds an increment here
// and the bits are pinned. The cube floats.
static void TestHugeCubeFloatsAsBefore(void)
{
    m3WorldDef wd = m3DefaultWorldDef();
    wd.gravity = (m3Vec3){0.0f, -100.0f, 0.0f};
    m3World* world = NewWorld(&wd);
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.rotation = (m3Quat){0.0998334f, 0.0f, 0.0f, 0.9950042f}; // 0.2 rad about x
    m3BodyId cube = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.density = 1.0e6f;
    NewBoxShape(world, cube, &sd, (m3Vec3){1.0e4f, 1.0e4f, 1.0e4f});
    m3WaterVolumeDef wdf = m3DefaultWaterVolumeDef();
    wdf.bounds.lowerBound = (m3Pos3){-1.0e5, -1.0e5, -1.0e5};
    wdf.bounds.upperBound = (m3Pos3){1.0e5, 5.0e3, 1.0e5};
    wdf.density = 1.0e6f;
    CHECK(m3WaterVolume_IsValid(world, NewWaterVolume(world, &wdf)), "the sea is made");
    for (int32_t i = 0; i < 120; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(fabs(m3Body_GetPosition(world, cube).y) < 2.0, "the cube floats near its waterline");
    CHECK(m3World_Hash(world) == 0x29C88E22B2767D14ull,
          "the cube steps to the same bits as before");
    m3DestroyWorld(world);
}

// A body that falls into water without drag comes back as high as it was, and no
// higher: the lift goes with how deep it is in every substep. Held for a step it
// lagged, and a ball of density 230 came up to 31 m within a minute.
static void TestWaterGivesNoEnergy(void)
{
    double most = 0.0;
    double least = 9.0;
    for (int32_t k = 0; k < 8; ++k)
    {
        m3WorldDef wd = m3DefaultWorldDef();
        m3World* world = NewWorld(&wd);
        m3WaterVolumeDef wdf = m3DefaultWaterVolumeDef();
        wdf.bounds.lowerBound = (m3Pos3){-10.0, -90.0, -10.0};
        wdf.bounds.upperBound = (m3Pos3){10.0, 0.0, 10.0};
        wdf.linearDrag = 0.0f;
        wdf.angularDrag = 0.0f;
        (void)NewWaterVolume(world, &wdf);
        m3BodyDef bd = m3DefaultBodyDef();
        bd.type = m3_dynamicBody;
        bd.position = (m3Pos3){0.0, 3.0, 0.0};
        m3BodyId body = NewBody(world, &bd);
        m3ShapeDef sd = m3DefaultShapeDef();
        sd.density = k % 4 < 2 ? 230.0f : 560.0f;
        m3Sphere ball = {{0.0f, 0.0f, 0.0f}, 0.4f};
        if (k % 2 == 0)
        {
            (void)NewSphereShape(world, body, &sd, &ball);
        }
        else
        {
            (void)NewBoxShape(world, body, &sd, (m3Vec3){0.3f, 0.44f, 0.3f});
        }
        double top = -9.0;
        for (int32_t i = 0; i < 20 * 60; ++i)
        {
            (void)m3World_Step(world, 1.0f / 60.0f, k < 4 ? 4 : 8);
            double y = m3Body_GetPosition(world, body).y;
            top = i > 60 ? fmax(top, y) : top; // it is in the water after a second
        }
        most = fmax(most, top);
        least = fmin(least, top);
        m3DestroyWorld(world);
    }
    CHECK(most < 3.01, "what falls into water comes up no higher than it fell from");
    CHECK(least > 2.9, "and loses nothing without drag");
}

int main(void)
{
    TestFloatAndSink();
    TestFlowCarries();
    TestTideWakesSleepers();
    TestWaterWakesWhatItReaches();
    TestWaterWalls();
    TestSoftBuoyancy();
    TestSoftDragNeverOvershoots();
    TestThinRodStaysFinite(1.0e38f, 0.0f);
    TestThinRodStaysFinite(0.0f, 1.0e38f);
    TestHugeCubeFloatsAsBefore();
    TestWaterGivesNoEnergy();
    if (s_failures == 0)
    {
        printf("test_water: all passed\n");
        return 0;
    }
    printf("test_water: %d FAILURES\n", s_failures);
    return 1;
}
