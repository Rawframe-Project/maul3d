// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The introspection gate: counters report the live world
// exactly, and above all READING IS PURE: a twin that polls counters
// and profile every tick lands on the same bits as a twin that never
// looks.

#include "helpers.h"
#include "test_harness.h"

#include "maul3d/body.h"
#include "maul3d/joint.h"
#include "maul3d/shape.h"
#include "maul3d/softbody.h"

#include <stdio.h>
#include <string.h>

static m3World* BuildYard(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 32;
    def.shapeCapacity = 32;
    def.jointCapacity = 4;
    def.softBodyCapacity = 2;
    def.voxelCapacity = 2;
    m3World* world = NewWorld(&def);
    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &gd);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3Plane floor = {{0.0f, 1.0f, 0.0f}, 0.0f};
    NewPlaneShape(world, ground, &sd, &floor);
    for (int32_t i = 0; i < 3; ++i)
    {
        m3BodyDef bd = m3DefaultBodyDef();
        bd.type = m3_dynamicBody;
        bd.position = (m3Pos3){0.0, 0.55 + 1.1 * (double)i, 0.0};
        NewBoxShape(world, NewBody(world, &bd), &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
    }
    return world;
}

static void TestCountsMatchTheScene(void)
{
    m3World* world = BuildYard();
    m3Counters c = m3World_GetCounters(world);
    CHECK(c.bodyCount == 4, "one ground and three crates");
    CHECK(c.shapeCount == 4, "one plane and three boxes");
    CHECK(c.jointCount == 0, "no joints yet");
    CHECK(c.hullCount >= 1, "boxes intern hull slabs");
    CHECK(c.islandCount == 0 && c.colorCount == 0, "step statistics are zero before a step");

    // A joint arrives, then a lattice: the counters follow.
    m3BodyDef ad = m3DefaultBodyDef();
    ad.type = m3_dynamicBody;
    ad.position = (m3Pos3){3.0, 2.0, 0.0};
    m3BodyId a = NewBody(world, &ad);
    m3ShapeDef sd = m3DefaultShapeDef();
    NewBoxShape(world, a, &sd, (m3Vec3){0.3f, 0.3f, 0.3f});
    ad.position = (m3Pos3){3.0, 1.0, 0.0};
    m3BodyId b = NewBody(world, &ad);
    NewBoxShape(world, b, &sd, (m3Vec3){0.3f, 0.3f, 0.3f});
    m3SphericalJointDef jd = m3DefaultSphericalJointDef();
    jd.bodyIdA = a;
    jd.bodyIdB = b;
    m3JointId link = NewJoint(world, &jd);
    m3SoftBodyDef sbd = m3DefaultSoftBodyDef();
    sbd.position = (m3Pos3){-4.0, 3.0, 0.0};
    sbd.countX = 2;
    sbd.countY = 2;
    sbd.countZ = 2;
    sbd.spacing = 0.5f;
    m3SoftBodyId jelly = NewSoftBody(world, &sbd);
    CHECK(m3SoftBody_IsValid(world, jelly), "the lattice creates");
    c = m3World_GetCounters(world);
    CHECK(c.bodyCount == 6, "six bodies now");
    CHECK(c.jointCount == 1, "the joint counts");
    CHECK(c.softBodyCount == 1, "the lattice counts");

    for (int32_t i = 0; i < 60; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    c = m3World_GetCounters(world);
    CHECK(c.contactCount > 0, "the settled stack has contacts");
    CHECK(c.awakeCount >= 1, "something is awake");
    CHECK(c.islandCount >= 1, "the step counted its islands");
    CHECK(c.colorCount >= 1, "the step counted its colors");
    CHECK(c.treeHeight >= 1, "the tree has height");
    m3MemoryUsage usage = m3World_GetMemoryUsage(world);
    CHECK(usage.scratchPeak > 0, "the step used scratch");
    CHECK(usage.scratchPeak <= usage.scratchCapacity, "the peak fits the reserve");

    // Destruction shrinks the census.
    DestroyJoint(world, link);
    DestroyBody(world, b);
    c = m3World_GetCounters(world);
    CHECK(c.bodyCount == 5, "the destroyed body left the count");
    CHECK(c.jointCount == 0, "the destroyed joint left the count");
    m3DestroyWorld(world);
}

static void TestReadingIsPure(void)
{
    // The determinism guard: one twin polls the observers every
    // tick, the other never looks, and the bits must agree.
    uint64_t hashes[2];
    for (int32_t run = 0; run < 2; ++run)
    {
        m3World* world = BuildYard();
        for (int32_t i = 0; i < 120; ++i)
        {
            if (run == 0)
            {
                m3Counters c = m3World_GetCounters(world);
                m3Profile p = m3World_GetProfile(world);
                m3ContactData contacts[4];
                (void)m3World_GetContactData(world, contacts, 4);
                (void)c;
                (void)p;
            }
            (void)m3World_Step(world, 1.0f / 60.0f, 4);
        }
        hashes[run] = m3World_Hash(world);
        m3DestroyWorld(world);
    }
    CHECK(hashes[0] == hashes[1], "watching the world never changes it");
}

static m3Result SetName(m3World* world, m3BodyId body, const char* name)
{
    return m3Body_SetName(world, body, name, (int32_t)strlen(name));
}

static bool NameIs(const m3World* world, m3BodyId body, const char* expected)
{
    char name[M3_MAX_BODY_NAME_BYTES];
    int32_t length = m3Body_GetName(world, body, name, M3_MAX_BODY_NAME_BYTES);
    return length == (int32_t)strlen(expected) && memcmp(name, expected, (size_t)length) == 0;
}

static uint64_t Misuse(const m3World* world)
{
    return m3World_GetCounters(world).misuseCount;
}

// A name is UTF-8 of at most M3_MAX_BODY_NAME_BYTES with no zero byte.
// A name past the bound is refused whole, never cut, so no stored name
// ends inside a character; every refusal keeps the name it replaces.
static void TestNameText(void)
{
    m3World* world = BuildYard();
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    m3BodyId hero = NewBody(world, &bd);
    CHECK(SetName(world, hero, "keep") == m3_success, "a first name lands");
    uint64_t misuse = Misuse(world);

    // 30 ASCII letters and a two-byte e acute: 32 bytes, one past the bound.
    const char* acute = "abcdefghijklmnopqrstuvwxyzabcd\xC3\xA9";
    CHECK(m3Body_SetName(world, hero, acute, 32) == m3_errorLimit, "32 bytes are past the bound");
    CHECK(NameIs(world, hero, "keep") && Misuse(world) == misuse + 1,
          "the long name is refused whole and counts one misuse");
    CHECK(m3Body_SetName(world, hero, acute + 1, 31) == m3_success,
          "31 bytes ending in e acute fit");
    CHECK(NameIs(world, hero, acute + 1), "and read back whole");

    struct
    {
        const char* bytes;
        int32_t count;
        const char* what;
    } bad[] = {
        {"ab\xC3", 3, "a character cut short"},
        {"\xA9", 1, "a lone continuation byte"},
        {"\xC0\x80", 2, "an overlong zero"},
        {"\xE0\x80\xAF", 3, "an overlong slash"},
        {"\xED\xA0\x80", 3, "a surrogate"},
        {"\xF4\x90\x80\x80", 4, "a code point past U+10FFFF"},
        {"\xF5\x80\x80\x80", 4, "a lead byte no character has"},
        {"a\0b", 3, "a zero byte"},
    };
    CHECK(SetName(world, hero, "keep") == m3_success, "the name is reset");
    for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); ++i)
    {
        misuse = Misuse(world);
        char msg[96];
        snprintf(msg, sizeof(msg), "%s is refused as invalid", bad[i].what);
        CHECK(m3Body_SetName(world, hero, bad[i].bytes, bad[i].count) == m3_errorInvalid, msg);
        snprintf(msg, sizeof(msg), "%s keeps the name and counts one misuse", bad[i].what);
        CHECK(NameIs(world, hero, "keep") && Misuse(world) == misuse + 1, msg);
    }
    CHECK(m3Body_SetName(world, hero, "\xF0\x9F\x8E\xB2 \xE2\x82\xAC", 8) == m3_success,
          "four and three byte characters land");
    CHECK(NameIs(world, hero, "\xF0\x9F\x8E\xB2 \xE2\x82\xAC"), "and read back");
    CHECK(m3Body_SetName(world, hero, NULL, 0) == m3_success, "a NULL name of 0 bytes clears it");
    CHECK(m3Body_GetName(world, hero, NULL, 0) == 0, "the body is unnamed again");

    misuse = Misuse(world);
    CHECK(m3Body_SetName(world, hero, NULL, 3) == m3_errorInvalid,
          "a NULL name with bytes is invalid");
    CHECK(m3Body_SetName(world, hero, "abc", -1) == m3_errorInvalid, "a negative count is invalid");
    m3BodyId stale = {99, 7};
    CHECK(m3Body_SetName(world, stale, "ghost", 5) == m3_errorStale, "a stale id is stale");
    CHECK(m3Body_SetName(world, m3_nullBodyId, "ghost", 5) == m3_errorInvalid,
          "the null id is invalid");
    CHECK(m3Body_SetName(NULL, hero, "ghost", 5) == m3_errorInvalid, "a NULL world is invalid");
    CHECK(Misuse(world) == misuse + 4, "each refusal on the world counts one misuse");
    m3DestroyWorld(world);
}

// The getter writes the name only when it fits whole and gives its
// length either way, so a caller can measure first.
static void TestNameReadback(void)
{
    m3World* world = BuildYard();
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    m3BodyId hero = NewBody(world, &bd);
    CHECK(SetName(world, hero, "hero") == m3_success, "the hero is named");
    char out[8];
    uint64_t misuse = Misuse(world);
    CHECK(m3Body_GetName(world, hero, NULL, 0) == 4, "a NULL array of capacity 0 measures");
    memset(out, 0x55, sizeof(out));
    CHECK(m3Body_GetName(world, hero, out, 3) == 4, "a short capacity still gives the length");
    CHECK(out[0] == 0 && out[1] == 0 && out[2] == 0 && out[3] == 0x55,
          "and zeroes the array over its capacity only");
    memset(out, 0x55, sizeof(out));
    CHECK(m3Body_GetName(world, hero, out, 4) == 4 && memcmp(out, "hero", 4) == 0 && out[4] == 0x55,
          "an exact capacity takes the name with no terminator");
    CHECK(Misuse(world) == misuse, "measuring and reading count no misuse");

    memset(out, 0x55, sizeof(out));
    m3BodyId stale = {99, 7};
    CHECK(m3Body_GetName(world, stale, out, 8) == 0 && out[0] == 0 && out[7] == 0,
          "a stale id reads 0 and zeroes the array");
    memset(out, 0x55, sizeof(out));
    CHECK(m3Body_GetName(NULL, hero, out, 8) == 0 && out[0] == 0 && out[7] == 0,
          "a NULL world reads 0 and zeroes the array");
    CHECK(m3Body_GetName(world, hero, NULL, 4) == 0, "a NULL array with a capacity is refused");
    CHECK(m3Body_GetName(world, hero, out, -1) == 0, "a negative capacity is refused");
    CHECK(Misuse(world) == misuse + 3, "the stale id and both bad arrays count one misuse each");
    m3DestroyWorld(world);
}

static void TestNamesAndHooks(void)
{
    static uint8_t journal[65536];
    static uint8_t snap[2097152];
    m3World* world = BuildYard();
    CHECK(StartJournal(world, journal, (int32_t)sizeof(journal)), "the tape opens");
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){5.0, 1.0, 0.0};
    m3BodyId hero = NewBody(world, &bd);
    CHECK(m3Body_GetName(world, hero, NULL, 0) == 0, "a new body is unnamed");
    CHECK(SetName(world, hero, "the crate of destiny") == m3_success, "the name lands");
    CHECK(NameIs(world, hero, "the crate of destiny"), "the name reads back");
    CHECK(SetName(world, hero, "hero") == m3_success, "a rename lands");
    uint64_t before = m3World_Hash(world);
    CHECK(SetName(world, hero, "renamed") == m3_success, "a second rename lands");
    CHECK(m3World_Hash(world) == before, "a name is never a hash input");
    int64_t bytes = StopJournal(world);
    CHECK(bytes > 0, "the naming session records");
    m3World* twin = BuildYard();
    CHECK(ReplayJournal(twin, journal, bytes), "the naming session replays");
    CHECK(NameIs(twin, hero, "renamed"), "the replayed name lands");
    m3DestroyWorld(twin);
    int64_t snapBytes = Snapshot(world, snap, (int32_t)sizeof(snap));
    CHECK(snapBytes > 0, "the named snapshot fits");
    CHECK(SetName(world, hero, "clobbered") == m3_success, "the name is clobbered");
    CHECK(Restore(world, snap, snapBytes), "the restore lands");
    CHECK(NameIs(world, hero, "renamed"), "the snapshot carries the name");
    m3DestroyWorld(world);
}

// A name slot is the text, then zeros to the slot's end. Restore takes
// only slots of that shape: a slot with no terminator would hand
// m3Body_GetName text that runs past it.
static void TestRestoreRefusesBrokenNameSlots(void)
{
    static uint8_t clean[2097152];
    static uint8_t poisoned[2097152];
    static uint8_t after[2097152];
    m3World* world = BuildYard();
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){5.0, 1.0, 0.0};
    m3BodyId hero = NewBody(world, &bd);
    CHECK(SetName(world, hero, "a name of exactly thirty one b!") == m3_success,
          "a full slot holds 31 bytes of text");
    int64_t size = Snapshot(world, clean, (int64_t)sizeof(clean));
    CHECK(size > 0, "the named world is snapshotted");
    CHECK(Restore(world, clean, size), "a full name slot restores");
    int64_t at = -1;
    for (int64_t i = 0; size > 0 && i + 31 <= size && at < 0; ++i)
    {
        at = memcmp(clean + i, "a name of exactly thirty one b!", 31) == 0 ? i : -1;
    }
    CHECK(at >= 0 && at + 32 <= size, "the name slot is found");

    memcpy(poisoned, clean, (size_t)size);
    memset(poisoned + at, 'a', 32);
    CHECK(m3World_Restore(world, poisoned, size) == m3_errorFormat,
          "a name slot with no terminator is refused");
    CHECK(Snapshot(world, after, size) == size && memcmp(after, clean, (size_t)size) == 0,
          "and the world is untouched");

    CHECK(SetName(world, hero, "hero") == m3_success, "the hero is renamed");
    CHECK(Snapshot(world, clean, size) == size, "the short name is snapshotted");
    memcpy(poisoned, clean, (size_t)size);
    poisoned[at + 20] = 'x';
    CHECK(m3World_Restore(world, poisoned, size) == m3_errorFormat,
          "a name slot with a byte after its terminator is refused");
    CHECK(Snapshot(world, after, size) == size && memcmp(after, clean, (size_t)size) == 0,
          "and the world is untouched again");

    memcpy(poisoned, clean, (size_t)size);
    poisoned[at + 1] = 0xC3u;
    CHECK(m3World_Restore(world, poisoned, size) == m3_errorFormat,
          "a name slot that is not valid UTF-8 is refused");
    CHECK(Snapshot(world, after, size) == size && memcmp(after, clean, (size_t)size) == 0,
          "and the world is untouched once more");
    CHECK(NameIs(world, hero, "hero"), "the name is the one it was");
    m3DestroyWorld(world);
}

static void TestContactReadback(void)
{
    m3World* world = BuildYard();
    for (int32_t i = 0; i < 90; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    // The stack settled: the middle crate touches above and below.
    m3Counters c = m3World_GetCounters(world);
    CHECK(c.contactCount > 0, "the yard has contacts");
    m3ContactData data[8];
    int32_t total = 0;
    int32_t maxPer = 0;
    // The readback needs real ids: build a fresh two-crate stack.
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){10.0, 0.55, 0.0};
    m3BodyId a = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3ShapeId shapeA = NewBoxShape(world, a, &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
    bd.position = (m3Pos3){10.0, 1.6, 0.0};
    m3BodyId b = NewBody(world, &bd);
    NewBoxShape(world, b, &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
    for (int32_t i = 0; i < 90; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    total = m3Body_GetContactData(world, a, data, 8);
    CHECK(total >= 1, "the crate reports its touches");
    maxPer = data[0].pointCount;
    CHECK(maxPer >= 1 && maxPer <= 4, "the manifold point count is sane");
    CHECK(data[0].normalImpulses[0] >= 0.0f, "normal impulses are never negative");
    double y = data[0].points[0].y;
    CHECK(y > -0.2 && y < 1.7, "the contact points sit near the stack");
    int32_t viaShape = m3Shape_GetContactData(world, shapeA, data, 8);
    CHECK(viaShape == total, "the shape view agrees with the body view");
    m3ContactData none[2];
    m3BodyId stale = {99, 7};
    CHECK(m3Body_GetContactData(world, stale, none, 2) == 0, "a stale id reads zero contacts");
    m3DestroyWorld(world);
}

// The world's list holds what the bodies' lists hold: every contact once, in
// the order of the first shape and then of the second, asleep too, and no
// sensor's.
static void TestWorldContacts(void)
{
    enum
    {
        CRATES = 12,
        ROOM = 64
    };
    m3World* world = BuildYard();
    m3BodyDef bd = m3DefaultBodyDef();
    m3ShapeDef sd = m3DefaultShapeDef();
    bd.position = (m3Pos3){20.0, 0.0, 0.0};
    m3BodyId floor = NewBody(world, &bd);
    NewBoxShape(world, floor, &sd, (m3Vec3){4.0f, 0.5f, 4.0f});
    sd.isSensor = true;
    bd.position = (m3Pos3){20.0, 1.0, 0.0};
    m3ShapeId sensor = NewBoxShape(world, NewBody(world, &bd), &sd, (m3Vec3){4.0f, 1.0f, 4.0f});
    sd.isSensor = false;
    bd.type = m3_dynamicBody;
    m3BodyId crates[CRATES];
    for (int32_t i = 0; i < CRATES; ++i)
    {
        bd.position = (m3Pos3){18.5 + (double)(i % 4), 0.76 + 0.51 * (i / 4), 0.0};
        crates[i] = NewBody(world, &bd);
        NewBoxShape(world, crates[i], &sd, (m3Vec3){0.25f, 0.25f, 0.25f});
    }
    for (int32_t round = 0; round < 2; ++round)
    {
        for (int32_t i = 0; i < (round == 0 ? 5 : 300); ++i)
        {
            (void)m3World_Step(world, 1.0f / 60.0f, 4);
        }
        static m3ContactData all[ROOM];
        int32_t total = m3World_GetContactData(world, all, ROOM);
        CHECK(total >= CRATES && total <= ROOM, "every crate lies on something");
        bool ordered = true;
        bool solid = true;
        for (int32_t i = 0; i < total; ++i)
        {
            solid = solid && all[i].pointCount > 0 && all[i].shapeIdA.index1 != sensor.index1 &&
                    all[i].shapeIdB.index1 != sensor.index1;
            ordered = ordered && (i == 0 || all[i - 1].shapeIdA.index1 < all[i].shapeIdA.index1 ||
                                  (all[i - 1].shapeIdA.index1 == all[i].shapeIdA.index1 &&
                                   all[i - 1].shapeIdB.index1 < all[i].shapeIdB.index1));
        }
        CHECK(ordered, "each contact once, in pair order");
        CHECK(solid, "and none of a sensor");
        // Each crate's own list is the part of the world's that names it.
        for (int32_t c = 0; c < CRATES; ++c)
        {
            m3ContactData own[8];
            int32_t count = m3Body_GetContactData(world, crates[c], own, 8);
            int32_t next = 0;
            for (int32_t i = 0; i < total; ++i)
            {
                m3BodyId a = m3Shape_GetBody(world, all[i].shapeIdA);
                m3BodyId b = m3Shape_GetBody(world, all[i].shapeIdB);
                if (a.index1 != crates[c].index1 && b.index1 != crates[c].index1)
                {
                    continue;
                }
                while (next < count && (own[next].shapeIdA.index1 == sensor.index1 ||
                                        own[next].shapeIdB.index1 == sensor.index1))
                {
                    next += 1;
                }
                CHECK(next < count && memcmp(&own[next], &all[i], sizeof(all[i])) == 0,
                      "the world's list tells of a crate what the crate's own does");
                next += 1;
            }
            CHECK(next > 0, "and it tells of every crate");
        }
        CHECK(m3Body_IsAwake(world, crates[0]) == (round == 0), "awake first, then asleep");
    }
    m3DestroyWorld(world);
}

static bool Near(double a, double b, double tolerance)
{
    return a - b <= tolerance && b - a <= tolerance;
}

static bool NearF(float a, float b, float tolerance)
{
    return a - b <= tolerance && b - a <= tolerance;
}

static void TestReadback(void)
{
    // The readers Maul2D has, on a two-shape body with a joint.
    m3WorldDef def = m3DefaultWorldDef();
    m3World* world = NewWorld(&def);
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){1.0, 2.0, 3.0};
    bd.rotation = (m3Quat){0.0f, 0.70710678f, 0.0f, 0.70710678f}; // 90 degrees about y
    bd.linearVelocity = (m3Vec3){1.0f, 0.0f, 0.0f};
    bd.angularVelocity = (m3Vec3){0.0f, 2.0f, 0.0f};
    bd.gravityScale = 0.5f;
    bd.linearDamping = 0.25f;
    bd.angularDamping = 0.75f;
    bd.enableBullet = true;
    m3BodyId body = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.density = 2.0f;
    sd.userData = 42u;
    m3ShapeId box = NewBoxShape(world, body, &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
    CHECK(NearF(m3Body_GetMass(world, body), 2.0f, 1e-5f),
          "the unit box at density two weighs two");
    sd.isSensor = true;
    m3Sphere probe = {{0.0f, 0.0f, 0.0f}, 0.25f};
    m3ShapeId sensor = NewSphereShape(world, body, &sd, &probe);
    m3BodyDef ad = m3DefaultBodyDef();
    m3BodyId anchor = NewBody(world, &ad);
    m3SphericalJointDef jd = m3DefaultSphericalJointDef();
    jd.bodyIdA = anchor;
    jd.bodyIdB = body;
    m3JointId joint = NewJoint(world, &jd);

    m3Transform xf = m3Body_GetTransform(world, body);
    CHECK(xf.p.x == 1.0 && xf.p.y == 2.0 && xf.p.z == 3.0, "body transform");
    m3Mat3 inertia = m3Body_GetCentralInertia(world, body);
    CHECK(inertia.cx.x > 0.0f && inertia.cy.y > 0.0f && inertia.cz.z > 0.0f, "inertia tensor");
    m3Pos3 p = m3Body_GetWorldPoint(world, body, (m3Vec3){1.0f, 0.0f, 0.0f});
    CHECK(Near(p.x, 1.0, 1e-5) && Near(p.z, 2.0, 1e-5), "local +x maps to world -z");
    m3Vec3 back = m3Body_GetLocalPoint(world, body, p);
    CHECK(NearF(back.x, 1.0f, 1e-5f) && NearF(back.z, 0.0f, 1e-5f), "and back");
    m3Vec3 v = m3Body_GetWorldVector(world, body, (m3Vec3){0.0f, 0.0f, 1.0f});
    CHECK(NearF(v.x, 1.0f, 1e-5f), "local +z points along world +x");
    CHECK(NearF(m3Body_GetLocalVector(world, body, v).z, 1.0f, 1e-5f), "and back again");
    m3Vec3 pv = m3Body_GetWorldPointVelocity(world, body, (m3Pos3){1.0, 2.0, 2.0});
    CHECK(NearF(pv.x, -1.0f, 1e-5f), "v + w x r at a world point");
    m3Vec3 lv = m3Body_GetLocalPointVelocity(world, body, (m3Vec3){1.0f, 0.0f, 0.0f});
    CHECK(NearF(lv.x, pv.x, 1e-5f) && NearF(lv.z, pv.z, 1e-5f), "the same point, given locally");
    CHECK(m3Body_GetGravityScale(world, body) == 0.5f &&
              m3Body_GetLinearDamping(world, body) == 0.25f &&
              m3Body_GetAngularDamping(world, body) == 0.75f && m3Body_IsBulletEnabled(world, body),
          "def settings read back");
    m3WorldAabb bounds = m3Body_ComputeAabb(world, body);
    CHECK(bounds.lowerBound.x <= 0.5 && bounds.upperBound.x >= 1.5 && bounds.lowerBound.y <= 1.5,
          "the body bounds hold its box");
    m3ShapeId shapes[4];
    CHECK(m3Body_GetShapes(world, body, shapes, 4) == 2 && shapes[0].index1 == box.index1 &&
              shapes[1].index1 == sensor.index1,
          "both shapes, in slot order");
    CHECK(m3Body_GetShapes(world, body, shapes, 1) == 2, "the total survives a short buffer");
    m3JointId joints[2];
    CHECK(m3Body_GetJoints(world, body, joints, 2) == 1 && joints[0].index1 == joint.index1,
          "the joint on the body");

    CHECK(m3Shape_GetType(world, box) == m3_hullShape &&
              m3Shape_GetType(world, sensor) == m3_sphereShape,
          "shape types");
    CHECK(m3Shape_GetUserData(world, box) == 42u && m3Shape_IsSensor(world, sensor) &&
              !m3Shape_IsSensor(world, box),
          "shape settings read back");
    m3WorldAabb sb = m3Shape_GetAabb(world, sensor);
    CHECK(sb.lowerBound.y <= 1.75 && sb.upperBound.y >= 2.25, "the sensor bounds hold it");

    CHECK(m3Joint_GetType(world, joint) == m3_sphericalJoint, "joint type");
    CHECK(m3Joint_GetBodyA(world, joint).index1 == anchor.index1 &&
              m3Joint_GetBodyB(world, joint).index1 == body.index1,
          "joint bodies");

    m3BodyId all[4];
    CHECK(m3World_GetBodies(world, all, 4) == 2, "the world's bodies");
    CHECK(m3World_GetJoints(world, NULL, 0) == 1, "the world's joints, counted");
    (void)m3World_Step(world, 1.0f / 60.0f, 4);
    (void)m3World_Step(world, 1.0f / 60.0f, 4);
    CHECK(m3World_GetStepCount(world) == 2u, "two steps taken");
    m3DestroyWorld(world);
}

static void TestJointGeometryReadback(void)
{
    // A joint's anchors and frames read back as create stored them, and a
    // pulley's ground anchors as its def gave them; another type, a stale
    // id and a null world read the null values.
    m3WorldDef def = m3DefaultWorldDef();
    m3World* world = NewWorld(&def);
    m3BodyDef bd = m3DefaultBodyDef();
    m3BodyId post = NewBody(world, &bd);
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){1.0, 2.0, 0.0};
    m3BodyId door = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    (void)NewBoxShape(world, door, &sd, (m3Vec3){0.5f, 0.5f, 0.5f});

    m3RevoluteJointDef jd = m3DefaultRevoluteJointDef();
    jd.bodyIdA = post;
    jd.bodyIdB = door;
    jd.localAnchorA = (m3Vec3){0.5f, 2.0f, 0.0f};
    jd.localAnchorB = (m3Vec3){-0.5f, 0.0f, 0.0f};
    jd.localAxisA = (m3Vec3){0.0f, 2.0f, 0.0f}; // not unit: the frame normalizes it
    jd.localAxisB = (m3Vec3){0.0f, 1.0f, 0.0f};
    m3JointId hinge = NewJoint(world, &jd);
    m3Vec3 anchorA = {0.0f, 0.0f, 0.0f};
    m3Vec3 anchorB = {0.0f, 0.0f, 0.0f};
    m3Joint_GetLocalAnchors(world, hinge, &anchorA, &anchorB);
    CHECK(anchorA.x == 0.5f && anchorA.y == 2.0f && anchorA.z == 0.0f && anchorB.x == -0.5f &&
              anchorB.y == 0.0f && anchorB.z == 0.0f,
          "the hinge's anchors read back as the def gave them");
    m3Quat frameA = {0.0f, 0.0f, 0.0f, 0.0f};
    m3Quat frameB = {0.0f, 0.0f, 0.0f, 0.0f};
    m3Joint_GetLocalFrames(world, hinge, &frameA, &frameB);
    m3Vec3 zA = m3RotateVec3(frameA, (m3Vec3){0.0f, 0.0f, 1.0f});
    m3Vec3 zB = m3RotateVec3(frameB, (m3Vec3){0.0f, 0.0f, 1.0f});
    CHECK(NearF(zA.y, 1.0f, 1e-6f) && NearF(zB.y, 1.0f, 1e-6f),
          "each frame's z axis is its def's axis, normalized");
    m3Joint_GetLocalAnchors(world, hinge, NULL, NULL);
    m3Joint_GetLocalFrames(world, hinge, NULL, NULL);

    m3WeldJointDef jdWeld = m3DefaultWeldJointDef();
    jdWeld.bodyIdA = post;
    jdWeld.bodyIdB = door;
    m3JointId weld = NewJoint(world, &jdWeld);
    m3Joint_GetLocalFrames(world, weld, &frameA, &frameB);
    CHECK(frameA.x == 0.0f && frameA.y == 0.0f && frameA.z == 0.0f && frameA.w == 1.0f,
          "a weld's frame A is the identity");

    m3PulleyJointDef jdPulley = m3DefaultPulleyJointDef();
    jdPulley.bodyIdA = post;
    jdPulley.bodyIdB = door;
    jdPulley.groundAnchorA = (m3Pos3){-1.0, 6.0, 0.25};
    jdPulley.groundAnchorB = (m3Pos3){1.0, 6.0, 0.25};
    m3JointId pulley = NewJoint(world, &jdPulley);
    m3Pos3 groundA = {0.0, 0.0, 0.0};
    m3Pos3 groundB = {0.0, 0.0, 0.0};
    m3PulleyJoint_GetGroundAnchors(world, pulley, &groundA, &groundB);
    CHECK(groundA.x == -1.0 && groundA.y == 6.0 && groundA.z == 0.25 && groundB.x == 1.0 &&
              groundB.y == 6.0 && groundB.z == 0.25,
          "the pulley's ground anchors read back as the def gave them");
    m3Joint_GetLocalFrames(world, pulley, &frameA, &frameB);
    CHECK(frameA.w == 1.0f && frameB.w == 1.0f, "a pulley has no frames: the identity");

    CHECK_REFUSES(world, m3PulleyJoint_GetGroundAnchors(world, hinge, &groundA, &groundB),
                  "a hinge has no ground anchors");
    CHECK(groundA.x == 0.0 && groundA.y == 0.0 && groundB.y == 0.0, "and reads the origin");
    m3JointId stale = hinge;
    stale.index1 += 99;
    CHECK_REFUSES(world, m3Joint_GetLocalAnchors(world, stale, &anchorA, &anchorB),
                  "a stale id counts one misuse");
    CHECK(anchorA.x == 0.0f && anchorA.y == 0.0f && anchorB.x == 0.0f, "and reads zero anchors");
    CHECK_REFUSES(world, m3Joint_GetLocalFrames(world, stale, &frameA, &frameB),
                  "a stale frame read counts one misuse");
    CHECK(frameA.w == 1.0f && frameB.w == 1.0f, "and reads the identity");
    anchorA.x = 3.0f;
    frameA.w = 0.0f;
    groundA.x = 3.0;
    m3Joint_GetLocalAnchors(NULL, hinge, &anchorA, NULL);
    m3Joint_GetLocalFrames(NULL, hinge, &frameA, NULL);
    m3PulleyJoint_GetGroundAnchors(NULL, pulley, &groundA, NULL);
    CHECK(anchorA.x == 0.0f && frameA.w == 1.0f && groundA.x == 0.0,
          "a null world reads the null values");
    m3DestroyWorld(world);
}

int main(void)
{
    TestCountsMatchTheScene();
    TestReadingIsPure();
    TestNameText();
    TestNameReadback();
    TestNamesAndHooks();
    TestRestoreRefusesBrokenNameSlots();
    TestContactReadback();
    TestWorldContacts();
    TestReadback();
    TestJointGeometryReadback();
    if (s_failures == 0)
    {
        printf("test_introspection: all passed\n");
        return 0;
    }
    return 1;
}
