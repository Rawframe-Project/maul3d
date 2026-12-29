// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The runtime-control gate: teleports wake both
// neighborhoods, the kinematic servo lands ON its target, type
// flips rebuild the books, disabled bodies vanish everywhere,
// motion locks hold their axes exact, and sleep knobs obey.

#include "helpers.h"
#include "test_harness.h"

#include "maul3d/shape.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// Motion locks from bits 0..5: linear x, y, z, then angular x, y, z.
static m3MotionLocks Locks(uint32_t bits)
{
    m3MotionLocks l = {(bits & 0x01u) != 0, (bits & 0x02u) != 0, (bits & 0x04u) != 0,
                       (bits & 0x08u) != 0, (bits & 0x10u) != 0, (bits & 0x20u) != 0};
    return l;
}

static uint32_t Bits(m3MotionLocks l)
{
    return (l.linearX ? 0x01u : 0u) | (l.linearY ? 0x02u : 0u) | (l.linearZ ? 0x04u : 0u) |
           (l.angularX ? 0x08u : 0u) | (l.angularY ? 0x10u : 0u) | (l.angularZ ? 0x20u : 0u);
}

static m3World* PlaneWorld(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 32;
    def.shapeCapacity = 32;
    m3World* world = NewWorld(&def);
    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &gd);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3Plane floor = {{0.0f, 1.0f, 0.0f}, 0.0f};
    NewPlaneShape(world, ground, &sd, &floor);
    return world;
}

static m3BodyId Crate(m3World* world, m3Pos3 at)
{
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = at;
    m3BodyId body = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    NewBoxShape(world, body, &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
    return body;
}

static void TestTeleportWakes(void)
{
    // A crate sleeps on the plane; another crate teleports right
    // above it: BOTH the sleeper and the traveler end awake, and
    // the sleeper takes the landing.
    m3World* world = PlaneWorld();
    m3BodyId sleeper = Crate(world, (m3Pos3){0.0, 0.5, 0.0});
    m3BodyId traveler = Crate(world, (m3Pos3){10.0, 0.5, 0.0});
    for (int32_t i = 0; i < 240; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(!m3Body_IsAwake(world, sleeper), "the crate sleeps before the teleport");
    m3Body_SetTransform(world, traveler, (m3Pos3){0.0, 2.0, 0.0}, (m3Quat){0.0f, 0.0f, 0.0f, 1.0f});
    CHECK(m3Body_IsAwake(world, sleeper), "the arrival neighborhood wakes");
    for (int32_t i = 0; i < 120; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    m3Pos3 t = m3Body_GetPosition(world, traveler);
    CHECK(t.y > 1.3 && t.y < 1.7, "the traveler lands on the sleeper");
    m3DestroyWorld(world);
}

static void TestKinematicServo(void)
{
    // The servo lands the kinematic slab exactly on its target
    // after one step, then holds (the order clears).
    m3World* world = PlaneWorld();
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_kinematicBody;
    bd.position = (m3Pos3){0.0, 2.0, 0.0};
    m3BodyId slab = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    NewBoxShape(world, slab, &sd, (m3Vec3){1.0f, 0.2f, 1.0f});

    CHECK(m3Body_SetTargetTransform(world, slab, (m3Pos3){1.5, 2.5, -0.5},
                                    (m3Quat){0.0f, 0.0f, 0.0f, 1.0f}) == m3_success,
          "the servo takes a target");
    (void)m3World_Step(world, 1.0f / 60.0f, 4);
    m3Pos3 p = m3Body_GetPosition(world, slab);
    CHECK(fabs(p.x - 1.5) < 1.0e-4 && fabs(p.y - 2.5) < 1.0e-4 && fabs(p.z + 0.5) < 1.0e-4,
          "the servo lands on the target in one step");
    // Documented contract: the servo clears its order but leaves
    // the exit velocity on the body; the host zeroes it or issues
    // the next target. Zero it here and prove no further pull.
    m3Body_SetLinearVelocity(world, slab, (m3Vec3){0.0f, 0.0f, 0.0f});
    m3Body_SetAngularVelocity(world, slab, (m3Vec3){0.0f, 0.0f, 0.0f});
    (void)m3World_Step(world, 1.0f / 60.0f, 4);
    m3Pos3 q = m3Body_GetPosition(world, slab);
    CHECK(fabs(q.x - p.x) < 1.0e-6 && fabs(q.y - p.y) < 1.0e-6,
          "the order cleared: no further servo pull");
    // A target 3 km away needs 1.8e5 m/s for one 60 Hz step, past the
    // speed limit the step holds dynamic bodies to; the servo still
    // lands it.
    CHECK(m3Body_SetTargetTransform(world, slab, (m3Pos3){3000.0, 2.5, -0.5},
                                    (m3Quat){0.0f, 0.0f, 0.0f, 1.0f}) == m3_success,
          "the servo takes a target 3 km away");
    (void)m3World_Step(world, 1.0f / 60.0f, 4);
    m3Pos3 far = m3Body_GetPosition(world, slab);
    CHECK(fabs(far.x - 3000.0) < 1.0e-2 && fabs(far.y - 2.5) < 1.0e-4,
          "the servo lands a far target in one step");

    // A target out of reach of where the step left the body is the
    // world's to decide: m3_errorLimit, no misuse. A body that is not
    // kinematic, a bad pose and a stale id are the caller's bug.
    m3Quat identity = {0.0f, 0.0f, 0.0f, 1.0f};
    CHECK_ACCEPTS(world,
                  CHECK(m3Body_SetTargetTransform(world, slab, (m3Pos3){3000.0 + 2.0e6, 2.5, -0.5},
                                                  identity) == m3_errorLimit,
                        "a target past the reach is m3_errorLimit"),
                  "a target past the reach counts no misuse");
    m3BodyDef dd = m3DefaultBodyDef();
    dd.type = m3_dynamicBody;
    m3BodyId crate = NewBody(world, &dd);
    CHECK_REFUSES(world,
                  CHECK(m3Body_SetTargetTransform(world, crate, (m3Pos3){1.0, 0.0, 0.0},
                                                  identity) == m3_errorInvalid,
                        "a dynamic body is m3_errorInvalid"),
                  "a dynamic body counts one misuse");
    m3Quat squashed = {0.0f, 0.0f, 0.0f, 0.5f};
    CHECK_REFUSES(world,
                  CHECK(m3Body_SetTargetTransform(world, slab, (m3Pos3){3000.0, 2.5, -0.5},
                                                  squashed) == m3_errorInvalid,
                        "a rotation that is not normalized is m3_errorInvalid"),
                  "a bad pose counts one misuse");
    DestroyBody(world, crate);
    CHECK_REFUSES(world,
                  CHECK(m3Body_SetTargetTransform(world, crate, (m3Pos3){1.0, 0.0, 0.0},
                                                  identity) == m3_errorStale,
                        "a stale id is m3_errorStale"),
                  "a stale id counts one misuse");
    m3DestroyWorld(world);
}

static void TestTypeFlipAndDisable(void)
{
    // A static shelf HOVERS with a crate on top, then turns
    // DYNAMIC: both fall (a grounded pillar would just stand).
    // Then a crate disables mid-scene: contacts and queries lose
    // it, and enabling brings it back awake.
    m3World* world = PlaneWorld();
    m3BodyDef pd = m3DefaultBodyDef();
    pd.position = (m3Pos3){0.0, 3.0, 0.0};
    m3BodyId shelf = NewBody(world, &pd);
    m3ShapeDef sd = m3DefaultShapeDef();
    NewBoxShape(world, shelf, &sd, (m3Vec3){1.0f, 0.2f, 1.0f});
    m3BodyId crate = Crate(world, (m3Pos3){0.0, 3.8, 0.0});
    for (int32_t i = 0; i < 120; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    double restY = m3Body_GetPosition(world, crate).y;
    CHECK(restY > 3.5, "the crate rests on the hovering static shelf");
    CHECK(m3Body_SetType(world, shelf, m3_dynamicBody) == m3_success, "the shelf turns dynamic");
    for (int32_t i = 0; i < 180; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(m3Body_GetPosition(world, crate).y < 1.8, "the freed shelf drops its rider");

    // Disable: the crate vanishes from a ray and from contacts.
    m3BodyId lid = Crate(world, (m3Pos3){10.0, 0.5, 0.0});
    for (int32_t i = 0; i < 60; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    m3CastHit before = {0};
    bool beforeHit =
        m3World_CastRayClosest(world, (m3Pos3){10.0, 5.0, 0.0}, (m3Vec3){0.0f, -6.0f, 0.0f},
                               m3DefaultQueryFilter(), &before);
    CHECK(beforeHit && before.point.y > 0.9, "the ray sees the enabled crate");
    m3Body_Enable(world, lid, false);
    CHECK(!m3Body_IsEnabled(world, lid), "disabled reads back");
    m3CastHit after = {0};
    bool afterHit =
        m3World_CastRayClosest(world, (m3Pos3){10.0, 5.0, 0.0}, (m3Vec3){0.0f, -6.0f, 0.0f},
                               m3DefaultQueryFilter(), &after);
    CHECK(afterHit && after.point.y < 0.1, "the ray passes through the disabled crate");
    m3Body_Enable(world, lid, true);
    CHECK(m3Body_IsEnabled(world, lid) && m3Body_IsAwake(world, lid), "enabling wakes the body");
    m3DestroyWorld(world);
}

static void TestMotionLocks(void)
{
    // An upright 2.5D crate: linear z and ALL spin locked (a free
    // angular z lets the crate trip over its leading edge and
    // tumble home: physical, but noise here). Shoved
    // diagonally, it slides in x only and never rotates.
    m3World* world = PlaneWorld();
    m3BodyId crate = Crate(world, (m3Pos3){0.0, 0.5, 0.0});
    // lock linear z (bit 2), angular x y z (bits 3, 4, 5).
    m3Body_SetMotionLocks(world, crate, Locks((1u << 2) | (1u << 3) | (1u << 4) | (1u << 5)));
    CHECK(Bits(m3Body_GetMotionLocks(world, crate)) == 0x3Cu, "locks read back");
    m3Body_ApplyLinearImpulse(world, crate, (m3Vec3){3.0f, 0.0f, 3.0f});
    m3Body_ApplyAngularImpulse(world, crate, (m3Vec3){0.0f, 0.4f, 0.0f});
    for (int32_t i = 0; i < 90; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    m3Pos3 p = m3Body_GetPosition(world, crate);
    m3Quat q = m3Body_GetRotation(world, crate);
    // The criterion is the lock asymmetry (x free, z frozen), not
    // the slide distance, which the friction tests pin down.
    CHECK(p.x > 0.05, "the unlocked axis carries the shove");
    CHECK(fabs(p.z) < 1.0e-4, "the locked linear axis never moves");
    CHECK(fabsf(q.x) < 1.0e-4f && fabsf(q.y) < 1.0e-4f && fabsf(q.z) < 1.0e-4f,
          "the locked spin axes never turn");
    m3DestroyWorld(world);
}

static void TestSleepKnobsAndControlReplay(void)
{
    // A can-never-sleep crate stays awake forever; a forced sleep
    // freezes one instantly. The whole control script journals and
    // rolls back bit-exact.
    static uint8_t journal[262144];
    static uint8_t snap[786432];
    uint64_t hashes[2];
    for (int32_t run = 0; run < 2; ++run)
    {
        m3WorldDef def = m3DefaultWorldDef();
        def.bodyCapacity = 32;
        def.shapeCapacity = 32;
        m3World* world = NewWorld(&def);
        bool recording = run == 0 && StartJournal(world, journal, (int32_t)sizeof(journal));
        m3BodyDef gd = m3DefaultBodyDef();
        m3BodyId ground = NewBody(world, &gd);
        m3ShapeDef sg = m3DefaultShapeDef();
        m3Plane floor = {{0.0f, 1.0f, 0.0f}, 0.0f};
        NewPlaneShape(world, ground, &sg, &floor);
        m3BodyId restless = Crate(world, (m3Pos3){0.0, 0.5, 0.0});
        m3BodyId normal = Crate(world, (m3Pos3){3.0, 0.5, 0.0});
        m3Body_EnableSleep(world, restless, false);

        int64_t snapBytes = 0;
        for (int32_t i = 0; i < 260; ++i)
        {
            if (i == 40)
            {
                m3Body_SetMotionLocks(world, normal, Locks(1u << 4));
            }
            if (i == 80)
            {
                m3Body_SetTransform(world, restless, (m3Pos3){0.0, 3.0, 1.0},
                                    (m3Quat){0.0f, 0.0f, 0.0f, 1.0f});
            }
            if (i == 160)
            {
                m3Body_SetAwake(world, normal, false); // force-sleep
            }
            (void)m3World_Step(world, 1.0f / 60.0f, 4);
            if (i == 120 && run == 0)
            {
                snapBytes = Snapshot(world, snap, (int32_t)sizeof(snap));
                CHECK(snapBytes > 0, "the control snapshot fits");
            }
        }
        CHECK(m3Body_IsAwake(world, restless), "the can-never-sleep crate is still awake");
        CHECK(!m3Body_IsAwake(world, normal), "the forced sleeper stays down");
        uint64_t final = m3World_Hash(world);
        if (recording)
        {
            int64_t bytes = StopJournal(world);
            CHECK(bytes > 0, "the control session records");
            m3World* fresh = NewWorld(&def);
            CHECK(ReplayJournal(fresh, journal, bytes), "the control session replays");
            CHECK(m3World_Hash(fresh) == final, "the replay is bit-identical");
            m3DestroyWorld(fresh);
            CHECK(Restore(world, snap, snapBytes), "the control restore lands");
            for (int32_t i = 121; i < 260; ++i)
            {
                if (i == 160)
                {
                    m3Body_SetAwake(world, normal, false);
                }
                (void)m3World_Step(world, 1.0f / 60.0f, 4);
            }
            CHECK(m3World_Hash(world) == final, "the re-run is bit-identical");
        }
        hashes[run] = final;
        m3DestroyWorld(world);
    }
    CHECK(hashes[0] == hashes[1], "control twins are bit-identical");
}

static void TestDefsCarrySettings(void)
{
    // Every body, shape and world setting a setter changes can also be
    // given at creation, and lands the same way.
    m3WorldDef wd = m3DefaultWorldDef();
    wd.maximumAngularSpeed = 5.0f;
    m3World* world = NewWorld(&wd);
    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &gd);
    m3ShapeDef belt = m3DefaultShapeDef();
    belt.surfaceVelocity = (m3Vec3){2.0f, 0.0f, 0.0f};
    NewBoxShape(world, ground, &belt, (m3Vec3){20.0f, 0.5f, 20.0f});

    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){0.0, 1.0, 0.0};
    bd.motionLocks = Locks(0x28u); // linear z and angular y
    bd.enableSleep = false;
    bd.sleepThreshold = 0.25f;
    m3BodyId crate = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    NewBoxShape(world, crate, &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
    CHECK(Bits(m3Body_GetMotionLocks(world, crate)) == 0x28u, "locks from the def");
    CHECK(!m3Body_IsSleepEnabled(world, crate), "sleep switch from the def");
    CHECK(m3Body_GetSleepThreshold(world, crate) == 0.25f, "sleep threshold from the def");

    bd.position = (m3Pos3){6.0, 4.0, 0.0};
    bd.motionLocks = Locks(0u);
    bd.angularVelocity = (m3Vec3){0.0f, 50.0f, 0.0f};
    m3BodyId spinner = NewBody(world, &bd);
    NewBoxShape(world, spinner, &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
    bd.enableFastRotation = true;
    bd.position = (m3Pos3){-6.0, 4.0, 0.0};
    m3BodyId wheel = NewBody(world, &bd);
    NewBoxShape(world, wheel, &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
    CHECK(m3Body_IsFastRotationEnabled(world, wheel), "fast rotation from the def");

    bd.enable = false;
    bd.position = (m3Pos3){0.0, 8.0, 6.0};
    m3BodyId dormant = NewBody(world, &bd);
    CHECK(!m3Body_IsEnabled(world, dormant), "created disabled from the def");

    for (int32_t i = 0; i < 60; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(m3Body_GetLinearVelocity(world, crate).x > 1.0f,
          "the belt from the shape def carries the crate");
    CHECK(m3Body_GetPosition(world, dormant).y == 8.0, "a disabled body does not fall");
    m3Vec3 w = m3Body_GetAngularVelocity(world, spinner);
    CHECK(w.x * w.x + w.y * w.y + w.z * w.z <= 25.0f * 1.0001f, "the world def caps angular speed");
    m3Vec3 fast = m3Body_GetAngularVelocity(world, wheel);
    CHECK(fast.y > 5.0f, "a fast-rotation body passes the cap");
    m3DestroyWorld(world);
}

// A disabled body takes no part in the step, so the awake count leaves it
// out though it keeps its awake flag; enabled again, it counts.
static void TestAwakeCountSkipsDisabled(void)
{
    m3World* world = PlaneWorld();
    m3BodyId crate = Crate(world, (m3Pos3){0.0, 3.0, 0.0});
    CHECK(m3Body_IsAwake(world, crate) && m3World_GetCounters(world).awakeCount == 1,
          "the falling crate is the one awake body");
    m3Body_Enable(world, crate, false);
    CHECK(m3World_GetCounters(world).awakeCount == 0, "disabled while awake, it is not counted");
    m3Body_Enable(world, crate, true);
    CHECK(m3World_GetCounters(world).awakeCount == 1, "enabled again, it counts");
    m3DestroyWorld(world);
}

static uint64_t Misuse(const m3World* world)
{
    return m3World_GetCounters(world).misuseCount;
}

// A static body never moves, so it takes no velocity: create refuses a
// static def that has one, a negative zero excepted, the setters refuse
// a static body, a replay refuses what the call refuses, and a body
// turning static stops.
static void TestStaticTakesNoVelocity(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    m3World* world = NewWorld(&def);
    static uint8_t tape[4096];
    CHECK(StartJournal(world, tape, (int64_t)sizeof(tape)), "the tape opens");
    m3BodyDef gd = m3DefaultBodyDef();
    uint64_t misuse = Misuse(world);
    m3BodyId refused = {7, 7};
    gd.linearVelocity = (m3Vec3){1.0f, 0.0f, 0.0f};
    CHECK(m3CreateBody(world, &gd, &refused) == m3_errorInvalid && refused.index1 == 0 &&
              Misuse(world) == misuse + 1,
          "a static def that moves is refused as misuse");
    gd.linearVelocity = (m3Vec3){0.0f, 0.0f, 0.0f};
    gd.angularVelocity = (m3Vec3){0.0f, 0.0f, 1.0f};
    CHECK(m3CreateBody(world, &gd, &refused) == m3_errorInvalid && Misuse(world) == misuse + 2,
          "and one that spins");
    gd.angularVelocity = (m3Vec3){-0.0f, 0.0f, -0.0f};
    m3BodyId ground = NewBody(world, &gd);
    CHECK(m3Body_IsValid(world, ground), "a negative zero is zero");
    m3BodyId crate = Crate(world, (m3Pos3){0.0, 1.0, 0.0});

    misuse = Misuse(world);
    m3Body_SetLinearVelocity(world, ground, (m3Vec3){5.0f, 0.0f, 0.0f});
    m3Body_SetLinearVelocity(world, ground, (m3Vec3){0.0f, 0.0f, 0.0f});
    m3Body_SetAngularVelocity(world, ground, (m3Vec3){0.0f, 1.0f, 0.0f});
    m3Vec3 v = m3Body_GetLinearVelocity(world, ground);
    m3Vec3 w = m3Body_GetAngularVelocity(world, ground);
    CHECK(Misuse(world) == misuse + 3 && v.x == 0.0f && w.y == 0.0f,
          "the setters refuse a static body, each counting one misuse");
    m3Body_SetLinearVelocity(world, crate, (m3Vec3){7.25f, 0.0f, 0.0f});
    int64_t bytes = StopJournal(world);
    CHECK(bytes > 16, "the tape holds the session");

    // The tape's velocity call names the crate. Pointed at the ground, the
    // static body, it is refused on replay as the call refuses it.
    m3World* twin = NewWorld(&def);
    CHECK(ReplayJournal(twin, tape, bytes), "the tape replays");
    m3DestroyWorld(twin);
    float speed = 7.25f;
    int64_t at = -1;
    for (int64_t i = 16; i + 4 <= bytes && at < 0; ++i)
    {
        at = memcmp(tape + i, &speed, sizeof(speed)) == 0 ? i : -1;
    }
    m3BodyId named;
    CHECK(at >= 16 + (int64_t)sizeof(named), "the velocity call is on the tape");
    if (at >= 16 + (int64_t)sizeof(named))
    {
        memcpy(&named, tape + at - (int64_t)sizeof(named), sizeof(named));
        CHECK(named.index1 == crate.index1 && named.generation == crate.generation,
              "and names the crate");
        memcpy(tape + at - (int64_t)sizeof(named), &ground, sizeof(ground));
        twin = NewWorld(&def);
        CHECK(!ReplayJournal(twin, tape, bytes), "a tape that moves the static body is refused");
        m3DestroyWorld(twin);
        float still = 0.0f;
        memcpy(tape + at, &still, sizeof(still));
        twin = NewWorld(&def);
        CHECK(!ReplayJournal(twin, tape, bytes), "and so is one that sets it still");
        m3DestroyWorld(twin);
    }

    // Turning static stops a moving body.
    CHECK(m3Body_SetType(world, crate, m3_staticBody) == m3_success, "the crate turns static");
    v = m3Body_GetLinearVelocity(world, crate);
    CHECK(v.x == 0.0f && v.y == 0.0f && v.z == 0.0f, "and stops");
    m3DestroyWorld(world);
}

// A crate hangs asleep from another one in the air, which is disabled: the joint rests, so
// the free crate falls as if there were none, the disabled one gets no speed, and the load
// that the joint bore before does not break it. Enabled again, it holds the two together.
static void TestJointsOfADisabledBodyRest(void)
{
    m3World* world = PlaneWorld();
    m3BodyId crates[3]; // the one to disable, the one that hangs, and one with no joint
    for (int32_t i = 0; i < 3; ++i)
    {
        crates[i] = Crate(world, (m3Pos3){i == 2 ? 9.0 : 0.0, i == 0 ? 60.0 : 58.0, 0.0});
    }
    m3Body_SetGravityScale(world, crates[0], 0.0f);
    m3SphericalJointDef jd = m3DefaultSphericalJointDef();
    jd.bodyIdA = crates[0];
    jd.bodyIdB = crates[1];
    jd.localAnchorA.y = -1.0f;
    jd.localAnchorB.y = 1.0f;
    m3JointId joint = NewJoint(world, &jd);
    (void)m3World_Step(world, 1.0f / 60.0f, 4); // the joint bears the lower one now
    m3Joint_SetBreakLimits(world, joint, 1.0f, 1.0f);
    m3Body_SetAwake(world, crates[0], false);
    m3Body_SetAwake(world, crates[1], false);
    m3Pos3 below = m3Body_GetPosition(world, crates[1]);
    m3Body_SetTransform(world, crates[2], (m3Pos3){9.0, below.y, 0.0},
                        (m3Quat){0.0f, 0.0f, 0.0f, 1.0f});
    m3Body_SetLinearVelocity(world, crates[2], (m3Vec3){0.0f, 0.0f, 0.0f});
    m3Body_Enable(world, crates[0], false);
    for (int32_t i = 0; i < 60; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(m3Body_GetPosition(world, crates[1]).y == m3Body_GetPosition(world, crates[2]).y,
          "the crate on a joint falls like the free one");
    m3Vec3 v = m3Body_GetLinearVelocity(world, crates[0]);
    CHECK(m3Length3(v) == 0.0f, "the disabled one gets no speed");
    CHECK(m3Joint_IsValid(world, joint), "and the joint does not break");
    m3Joint_SetBreakLimits(world, joint, 0.0f, 0.0f);
    m3Body_SetTransform(world, crates[1], (m3Pos3){0.0, 58.0, 0.0},
                        (m3Quat){0.0f, 0.0f, 0.0f, 1.0f});
    m3Body_Enable(world, crates[0], true);
    (void)m3World_Step(world, 1.0f / 60.0f, 4);
    v = m3Body_GetLinearVelocity(world, crates[0]);
    CHECK(v.y < -1.0f, "enabled again, the joint pulls");
    m3DestroyWorld(world);
}

// A crate hangs from the ceiling until it is made static. The joint holds nothing from then
// on, so a limit below the crate's weight does not break it.
static void TestAJointOfTwoStaticBodiesBearsNothing(void)
{
    m3World* world = PlaneWorld();
    m3BodyDef bd = m3DefaultBodyDef();
    bd.position.y = 60.0;
    m3BodyId crate = Crate(world, (m3Pos3){0.0, 58.0, 0.0});
    m3SphericalJointDef jd = m3DefaultSphericalJointDef();
    jd.bodyIdA = NewBody(world, &bd);
    jd.bodyIdB = crate;
    jd.localAnchorA.y = -1.0f;
    jd.localAnchorB.y = 1.0f;
    m3JointId joint = NewJoint(world, &jd);
    (void)m3World_Step(world, 1.0f / 60.0f, 4);
    CHECK(m3Body_SetType(world, crate, m3_staticBody) == m3_success, "the crate becomes static");
    m3Joint_SetBreakLimits(world, joint, 1.0f, 1.0f);
    (void)m3World_Step(world, 1.0f / 60.0f, 4);
    CHECK(m3Joint_IsValid(world, joint), "the joint does not break by its last load");
    m3DestroyWorld(world);
}

// A ball that may not move up or down flies at a slope, and a heavy one comes down on it. The
// sweep that lifts it off the slope counts only the speed it may have, and gives it no more.
static void TestTheSweepLeavesALockedAxis(void)
{
    static uint8_t saved[1 << 20];
    const float tilt = 0.121f;
    const m3Sphere sphere = {{0.0f, 0.0f, 0.0f}, 0.2f};
    m3WorldDef def = m3DefaultWorldDef();
    def.maximumLinearSpeed = M3_SPEED_LIMIT;
    m3World* world = NewWorld(&def);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3BodyDef bd = m3DefaultBodyDef();
    bd.rotation = (m3Quat){0.0f, 0.0f, sinf(0.5f * tilt), cosf(0.5f * tilt)};
    NewBoxShape(world, NewBody(world, &bd), &sd, (m3Vec3){20.0f, 0.073f, 20.0f});
    bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position.y = (double)((0.2f + 0.073f) / cosf(tilt) + 0.004f);
    bd.linearVelocity.x = 38072.8f;
    bd.motionLocks.linearY = true;
    m3BodyId ball = NewBody(world, &bd);
    NewSphereShape(world, ball, &sd, &sphere);
    bd.motionLocks.linearY = false;
    bd.position.x = -0.055;
    bd.position.y += 0.41;
    bd.linearVelocity.y = -43858.0f;
    sd.density = 168800.0f;
    NewSphereShape(world, NewBody(world, &bd), &sd, &sphere);
    float fastest = 0.0f;
    for (int32_t i = 0; i < 3; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
        fastest = fmaxf(fastest, fabsf(m3Body_GetLinearVelocity(world, ball).x));
        int64_t size = Snapshot(world, saved, (int64_t)sizeof(saved));
        CHECK(size > 0 && Restore(world, saved, size), "a ball swept off a slope can be saved");
    }
    CHECK(fastest < 60000.0f, "it gets no speed from the axis it may not move on");
    m3DestroyWorld(world);
}

int main(void)
{
    TestTeleportWakes();
    TestKinematicServo();
    TestTypeFlipAndDisable();
    TestMotionLocks();
    TestSleepKnobsAndControlReplay();
    TestDefsCarrySettings();
    TestAwakeCountSkipsDisabled();
    TestStaticTakesNoVelocity();
    TestJointsOfADisabledBodyRest();
    TestAJointOfTwoStaticBodiesBearsNothing();
    TestTheSweepLeavesALockedAxis();
    if (s_failures == 0)
    {
        printf("test_bodycontrol: all green\n");
        return 0;
    }
    printf("test_bodycontrol: %d failure(s)\n", s_failures);
    return 1;
}
