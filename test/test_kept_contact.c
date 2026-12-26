// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The contact of two hulls, or of a hull and a plane, that goes on over the steps
// (src/kept_contact.c): columns of boxes stand, what a contact goes on from is state like any
// other, and each reason to test it anew holds where its lack would do harm.

#include "broad_phase.h"
#include "helpers.h"
#include "kept_contact.h"
#include "manifold.h"
#include "state_prefix.h"
#include "test_harness.h"
#include "world_internal.h"
#include "world_state.h"

#include <float.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const float k_step = 1.0f / 60.0f;

// Hooks that run a range in eight pieces, the last one first.
static void* EnqueueBackwards(m3TaskFunction* task, int32_t itemCount, int32_t minRange,
                              void* taskContext, void* userContext)
{
    (void)minRange;
    (void)userContext;
    for (int32_t piece = 7; piece >= 0; --piece)
    {
        int32_t begin = itemCount / 8 * piece;
        int32_t end = piece == 7 ? itemCount : itemCount / 8 * (piece + 1);
        if (begin < end)
        {
            task(begin, end, taskContext);
        }
    }
    return NULL;
}

static void FinishAtOnce(void* userTask, void* userContext)
{
    (void)userTask;
    (void)userContext;
}

static m3World* EmptyWorld(bool sleep, bool tasks)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 64;
    def.shapeCapacity = 64;
    def.enableSleep = sleep;
    def.enqueueTask = tasks ? EnqueueBackwards : NULL;
    def.finishTask = tasks ? FinishAtOnce : NULL;
    return NewWorld(&def);
}

static m3BodyId NewBox(m3World* world, m3BodyType type, m3Pos3 at, m3Vec3 half)
{
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = type;
    bd.position = at;
    m3BodyId body = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    (void)NewBoxShape(world, body, &sd, half);
    return body;
}

static void Steps(m3World* world, int32_t count)
{
    for (int32_t i = 0; i < count; ++i)
    {
        (void)m3World_Step(world, k_step, 4);
    }
}

// A column of count boxes on a box, or on a plane; the top one.
static m3BodyId NewColumn(m3World* world, int32_t count, float size, bool plane)
{
    if (plane)
    {
        m3BodyDef bd = m3DefaultBodyDef();
        m3ShapeDef sd = m3DefaultShapeDef();
        m3Plane floor = {{0.0f, 1.0f, 0.0f}, 0.0f};
        (void)NewPlaneShape(world, NewBody(world, &bd), &sd, &floor);
    }
    else
    {
        (void)NewBox(world, m3_staticBody, (m3Pos3){0.0, -1.0, 0.0}, (m3Vec3){20.0f, 1.0f, 20.0f});
    }
    m3BodyId top = {0};
    float half = 0.5f * size;
    for (int32_t i = 0; i < count; ++i)
    {
        top = NewBox(world, m3_dynamicBody, (m3Pos3){0.0, (double)size * (0.5 + (double)i), 0.0},
                     (m3Vec3){half, half, half});
    }
    return top;
}

// With contacts made anew in each step these fell within one to four seconds.
// The builds with a sanitizer, far slower, watch them for five; every other
// build for a minute (test/CMakeLists.txt).
#ifndef M3_COLUMN_SECONDS
#define M3_COLUMN_SECONDS 5
#endif

static void TestColumnsStand(int32_t count, float size, bool plane)
{
    uint64_t hashes[2];
    for (int32_t run = 0; run < 2; ++run)
    {
        m3World* world = EmptyWorld(false, run == 1);
        m3BodyId top = NewColumn(world, count, size, plane);
        Steps(world, 60 * M3_COLUMN_SECONDS);
        m3Pos3 p = m3Body_GetPosition(world, top);
        CHECK(hypot(p.x, p.z) < 0.5 * (double)size, "the top box stays above the lowest");
        CHECK(p.y > (double)size * ((double)count - 1.5), "and near its height");
        hashes[run] = m3World_Hash(world);
        m3DestroyWorld(world);
    }
    CHECK(hashes[0] == hashes[1], "on tasks as on one thread");
    m3World* world = EmptyWorld(true, false);
    m3BodyId top = NewColumn(world, count, size, plane);
    Steps(world, 300);
    CHECK(!m3Body_IsAwake(world, top), "with sleep on it sleeps within 5 s");
    m3DestroyWorld(world);
}

// How many pairs go on from an earlier full test.
static int32_t KeptPairs(const m3World* world)
{
    int32_t kept = 0;
    for (int32_t i = 0; i < world->contacts.pairCount; ++i)
    {
        kept += m3KeepsContact(&world->contacts.tests[i]) ? 1 : 0;
    }
    return kept;
}

// Where entry i of a field lies in a snapshot of the world.
static uint8_t* SnapshotAt(const m3World* world, uint8_t* bytes, size_t field, size_t width,
                           int32_t i)
{
    int64_t at = m3StateFieldAt(world, field);
    CHECK(at >= 0, "the field is snapshot state");
    return bytes + M3_SNAPSHOT_HEADER_BYTES + (at < 0 ? 0 : at) + width * (size_t)i;
}

static uint8_t* Saved(const m3World* world, int64_t* size)
{
    *size = m3World_GetSnapshotSize(world);
    uint8_t* bytes = (uint8_t*)malloc((size_t)*size);
    CHECK(bytes != NULL && m3World_Snapshot(world, bytes, *size, size) == m3_success,
          "the world is saved");
    return bytes;
}

// Three columns of two bodies whose center of mass is off their origin: a hull
// that lies beside it, and in the last column a box on the same body.
static void NewOffCenterBodies(m3World* world)
{
    m3Vec3 corners[8];
    for (int32_t i = 0; i < 8; ++i)
    {
        corners[i] = (m3Vec3){(i & 1) != 0 ? 0.8f : -0.2f, (i & 2) != 0 ? 1.3f : 0.3f,
                              (i & 4) != 0 ? 0.6f : -0.4f};
    }
    for (int32_t i = 0; i < 6; ++i)
    {
        int32_t column = i / 2;
        int32_t level = i % 2;
        m3BodyDef bd = m3DefaultBodyDef();
        bd.type = m3_dynamicBody;
        bd.position = (m3Pos3){3.0 * (double)column - 0.3, (double)level - 0.3, 2.9};
        m3BodyId body = NewBody(world, &bd);
        m3ShapeDef sd = m3DefaultShapeDef();
        m3ShapeId shape;
        CHECK(m3CreateHullShape(world, body, &sd, corners, 8, &shape) == m3_success, "a hull");
        if (column == 2)
        {
            sd.localPosition = (m3Vec3){0.3f, 0.8f, 0.8f};
            NewBoxShape(world, body, &sd, (m3Vec3){0.3f, 0.5f, 0.3f});
        }
    }
}

// Another world takes up the snapshot, and both step on to the same bits.
static void CheckGoesOnIn(m3World* other, m3World* world, const uint8_t* bytes, int64_t size)
{
    CHECK(m3World_Restore(other, bytes, size) == m3_success, "another world takes it up");
    CHECK(m3World_Restore(world, bytes, size) == m3_success, "and its own");
    CHECK(m3World_Hash(other) == m3World_Hash(world), "as the same world");
    CHECK(KeptPairs(other) == KeptPairs(world), "with every contact that goes on");
    Steps(world, 60);
    Steps(other, 60);
    CHECK(m3World_Hash(other) == m3World_Hash(world), "and steps on to the same bits");
}

// A body's center is worked out only once a snapshot has landed: a new world
// knows none yet, and a used one another body's.
static void TestOffCenterBodiesGoOn(bool plane)
{
    m3World* world = EmptyWorld(false, false);
    (void)NewColumn(world, 1, 1.0f, plane);
    NewOffCenterBodies(world);
    Steps(world, 20);
    int32_t kept = KeptPairs(world);
    CHECK(kept >= 7, "each of them goes on from an earlier test");
    uint64_t hash = m3World_Hash(world);
    int64_t size = 0;
    uint8_t* bytes = Saved(world, &size);
    m3World* fresh = EmptyWorld(false, true);
    m3World* used = EmptyWorld(false, false);
    (void)NewColumn(used, 9, 0.5f, false);
    Steps(used, 20);
    CHECK(m3World_Restore(fresh, bytes, size) == m3_success && m3World_Hash(fresh) == hash &&
              KeptPairs(fresh) == kept,
          "a new world is the one that was saved, with every contact that goes on");
    CheckGoesOnIn(fresh, world, bytes, size);
    CheckGoesOnIn(used, world, bytes, size);
    free(bytes);
    m3DestroyWorld(fresh);
    m3DestroyWorld(used);
    m3DestroyWorld(world);
}

static void TestARestoredColumnGoesOn(void)
{
    m3World* world = EmptyWorld(false, false);
    (void)NewColumn(world, 12, 1.0f, false);
    m3World* other = EmptyWorld(false, true);
    for (int32_t at = 0; at < 6; ++at)
    {
        Steps(world, 7);
        CHECK(at == 0 || KeptPairs(world) == 12, "every box goes on from an earlier test");
        int64_t size = 0;
        uint8_t* bytes = Saved(world, &size);
        CHECK(m3World_Restore(other, bytes, size) == m3_success, "another world takes it up");
        CHECK(m3World_Hash(other) == m3World_Hash(world), "as the same world");
        Steps(world, 90);
        Steps(other, 90);
        CHECK(m3World_Hash(other) == m3World_Hash(world), "and steps on to the same bits");
        free(bytes);
    }
    uint64_t before = m3World_Hash(world);
    world->contacts.tests[3].separations[0] += 1.0e-6f;
    CHECK(m3World_Hash(world) != before, "what a contact goes on from is in the hash");
    m3DestroyWorld(other);
    m3DestroyWorld(world);
}

// A rotation typed with three digits is off by enough to put a contact three
// centimeters beside a crate that lies 50 m out on the floor it turns.
static void TestAFloorTurnedByHand(void)
{
    m3World* world = EmptyWorld(false, false);
    m3BodyId floor =
        NewBox(world, m3_staticBody, (m3Pos3){0.0, -1.0, 0.0}, (m3Vec3){60.0f, 1.0f, 60.0f});
    m3Body_SetTransform(world, floor, (m3Pos3){0.0, -1.0, 0.0},
                        (m3Quat){0.0f, 0.707f, 0.0f, 0.707f});
    (void)NewBox(world, m3_dynamicBody, (m3Pos3){35.0, 0.05, 35.0}, (m3Vec3){0.05f, 0.05f, 0.05f});
    Steps(world, 30);
    CHECK(KeptPairs(world) == 1, "the crate's contact goes on");
    const m3Manifold* m = &world->contacts.manifolds[0];
    bool on = m->pointCount == 4;
    for (int32_t k = 0; k < m->pointCount; ++k)
    {
        on = on && m3Length3(m->points[k].anchorB) < 0.0880f;
    }
    CHECK(on, "at its own corners, 8.7 cm from its center");
    int64_t size = 0;
    uint8_t* bytes = Saved(world, &size);
    m3World* other = EmptyWorld(false, false);
    CheckGoesOnIn(other, world, bytes, size);
    free(bytes);
    m3DestroyWorld(other);
    m3DestroyWorld(world);
}

// The floor and the box turn together, so neither moves against the other, but
// an arm of two meters soon points elsewhere: the speed at an old one threw the
// box off.
static void TestABoxStaysOnATurntable(void)
{
    m3World* world = EmptyWorld(false, false);
    m3BodyId table =
        NewBox(world, m3_kinematicBody, (m3Pos3){0.0, -0.5, 0.0}, (m3Vec3){5.0f, 0.5f, 5.0f});
    m3BodyId box =
        NewBox(world, m3_dynamicBody, (m3Pos3){2.0, 0.5, 0.0}, (m3Vec3){0.5f, 0.5f, 0.5f});
    m3Body_SetAngularVelocity(world, table, (m3Vec3){0.0f, 0.5f, 0.0f});
    Steps(world, 600);
    m3Pos3 p = m3Body_GetPosition(world, box);
    CHECK(hypot(p.x, p.z) < 2.1, "a box two meters out stays there for 10 s");
    m3DestroyWorld(world);
}

// A die at the middle of a table that tilts: its arms are too short to tell,
// but the direction it is pushed in must not stay behind.
static void TestTheNormalFollowsATilt(void)
{
    m3World* world = EmptyWorld(false, false);
    m3BodyId table =
        NewBox(world, m3_kinematicBody, (m3Pos3){0.0, 0.0, 0.0}, (m3Vec3){0.5f, 0.0025f, 0.5f});
    (void)NewBox(world, m3_dynamicBody, (m3Pos3){0.0, 0.0075, 0.0},
                 (m3Vec3){0.005f, 0.005f, 0.005f});
    Steps(world, 30);
    m3Body_SetAngularVelocity(world, table, (m3Vec3){0.0f, 0.0f, 0.2f});
    float least = 1.0f;
    float leastTurn = 1.0f; // of the test's pose against the table's, as a dot product
    for (int32_t i = 0; i < 120; ++i)
    {
        Steps(world, 1);
        m3Vec3 up = m3RotateVec3(m3Body_GetRotation(world, table), (m3Vec3){0.0f, 1.0f, 0.0f});
        const m3Manifold* m = &world->contacts.manifolds[0];
        if (world->contacts.pairCount == 1 && m->pointCount > 0)
        {
            least = fminf(least, m3Dot3(m->normal, up));
            m3Quat was = world->contacts.tests[0].rotationA;
            m3Quat now = m3Body_GetRotation(world, table);
            leastTurn = fminf(leastTurn,
                              fabsf(was.x * now.x + was.y * now.y + was.z * now.z + was.w * now.w));
        }
    }
    CHECK(least > 0.99974f, "the normal is at most a degree and a step behind the table");
    CHECK(leastTurn > 0.9959f, "and the arms at most ten");
    m3DestroyWorld(world);
}

// A die of 1 cm pushed slowly over tiles half as wide: it meets the side of the
// next one along a line, and would stop there for good if that were kept as long
// as it does not move.
static void TestADieIsPushedOverSeams(void)
{
    m3World* world = EmptyWorld(false, false);
    for (int32_t i = 0; i < 60; ++i)
    {
        (void)NewBox(world, m3_staticBody, (m3Pos3){0.005 * (double)(i - 3), -0.0025, 0.0},
                     (m3Vec3){0.0025f, 0.0025f, 0.2f});
    }
    m3BodyId die = NewBox(world, m3_dynamicBody, (m3Pos3){0.001, 0.005, 0.0},
                          (m3Vec3){0.005f, 0.005f, 0.005f});
    Steps(world, 60);
    float mass = m3Body_GetMass(world, die);
    for (int32_t i = 0; i < 240; ++i)
    {
        // What holds it at 5 cm/s, and at most a little over its friction.
        float speed = m3Body_GetLinearVelocity(world, die).x;
        float push = fmaxf(0.0f, mass * ((0.05f - speed) * 60.0f + 6.0f));
        m3Body_ApplyForce(world, die, (m3Vec3){fminf(push, 6.5f * mass), 0.0f, 0.0f});
        Steps(world, 1);
    }
    CHECK(m3Body_GetPosition(world, die).x > 0.1, "a die pushed at 5 cm/s goes on for 4 s");
    m3DestroyWorld(world);
}

// A plank that leans on a wall lies on two lines. Asleep it changes in nothing,
// however many steps pass, and a world restored then goes on as it does. (With
// assertions a step also holds each contact it leaves alone against a new one.)
static void TestAPlankLeansAsleep(void)
{
    m3World* world = EmptyWorld(true, false);
    (void)NewBox(world, m3_staticBody, (m3Pos3){0.0, -0.5, 0.0}, (m3Vec3){5.0f, 0.5f, 5.0f});
    (void)NewBox(world, m3_staticBody, (m3Pos3){-0.5, 1.5, 0.0}, (m3Vec3){0.5f, 1.5f, 5.0f});
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    m3CosSin half = m3ComputeCosSin(0.2f);
    bd.rotation = (m3Quat){0.0f, 0.0f, half.s, half.c};
    bd.position = (m3Pos3){0.45, 0.95, 0.0};
    m3BodyId plank = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    (void)NewBoxShape(world, plank, &sd, (m3Vec3){0.05f, 1.0f, 0.3f});
    for (int32_t i = 0; i < 600 && m3Body_IsAwake(world, plank); ++i)
    {
        Steps(world, 1);
    }
    Steps(world, 4); // the step that put it to sleep moved it still
    const m3Contacts* contacts = &world->contacts;
    CHECK(!m3Body_IsAwake(world, plank) && contacts->pairCount == 2 &&
              !m3HasArea(&contacts->manifolds[0]) && !m3HasArea(&contacts->manifolds[1]),
          "the plank comes to rest on two lines");
    CHECK(KeptPairs(world) > 0, "and one of them goes on");
    int64_t size = 0;
    uint8_t* bytes = Saved(world, &size);
    m3World* restored = EmptyWorld(true, false);
    CHECK(m3World_Restore(restored, bytes, size) == m3_success, "it is restored");
    m3Manifold before[2];
    memcpy(before, contacts->manifolds, sizeof(before));
    Steps(world, 20);
    Steps(restored, 20);
    CHECK(memcmp((const void*)before, (const void*)contacts->manifolds, sizeof(before)) == 0,
          "asleep nothing changes");
    CHECK(m3World_Hash(restored) == m3World_Hash(world), "and the restored one is the same");
    free(bytes);
    m3DestroyWorld(world);
    m3DestroyWorld(restored);
}

// What a die has left behind must not trip it: with a bound of five centimeters
// it tumbles at a seam.
static void TestDiceSlideOverSeams(void)
{
    m3World* world = EmptyWorld(false, false);
    for (int32_t i = 0; i < 24; ++i)
    {
        (void)NewBox(world, m3_staticBody, (m3Pos3){0.04 * (double)(i - 2), -0.02, 0.0},
                     (m3Vec3){0.02f, 0.02f, 0.4f});
    }
    m3BodyId die =
        NewBox(world, m3_dynamicBody, (m3Pos3){0.0, 0.01, 0.0}, (m3Vec3){0.01f, 0.01f, 0.01f});
    Steps(world, 60);
    m3Body_SetLinearVelocity(world, die, (m3Vec3){2.0f, 0.0f, 0.0f});
    double highest = 0.0;
    for (int32_t i = 0; i < 60; ++i)
    {
        Steps(world, 1);
        highest = fmax(highest, m3Body_GetPosition(world, die).y);
    }
    CHECK(highest < 0.0105, "a die of 2 cm does not leave the floor");
    CHECK(m3Body_GetPosition(world, die).x > 0.3, "and slides as far as friction lets it");
    m3DestroyWorld(world);
}

// How far a hull of 64 points, all but a ball, rolls down a slope of three
// degrees in 10 s from the given start.
static double RollsOn(int32_t start)
{
    m3World* world = EmptyWorld(false, false);
    m3World_SetGravity(world, (m3Vec3){0.5234f, -9.9863f, 0.0f});
    (void)NewBox(world, m3_staticBody, (m3Pos3){0.0, -1.0, 0.0}, (m3Vec3){200.0f, 1.0f, 200.0f});
    m3Vec3 points[64];
    for (int32_t i = 0; i < 64; ++i)
    {
        float y = 1.0f - (2.0f * (float)i + 1.0f) / 64.0f;
        float ring = 0.3f * sqrtf(1.0f - y * y);
        m3CosSin turn = m3ComputeCosSin(m3UnwindAngle(2.399963f * (float)i));
        points[i] = (m3Vec3){ring * turn.c, 0.3f * y, ring * turn.s};
    }
    m3CosSin half = m3ComputeCosSin(0.13f * (float)start);
    float speed = 1.0f + 0.02f * (float)start;
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){0.0, 0.3, 0.0};
    bd.rotation = (m3Quat){0.0f, half.s, 0.0f, half.c};
    bd.linearVelocity = (m3Vec3){speed, 0.0f, 0.0f};
    bd.angularVelocity = (m3Vec3){0.0f, 0.0f, -speed / 0.3f};
    m3BodyId ball = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3ShapeId shape;
    CHECK(m3CreateHullShape(world, ball, &sd, points, 64, &shape) == m3_success,
          "the hull is made");
    Steps(world, 10 * 60);
    double way = m3Body_GetPosition(world, ball).x;
    m3DestroyWorld(world);
    return way;
}

// Contacts that go on must not hold it on one of its small faces. How far a
// single one gets is chance, so ten starts count.
static void TestABallLikeHullRollsOn(void)
{
    double way = 0.0;
    for (int32_t start = 0; start < 10; ++start)
    {
        way += RollsOn(start) / 10.0;
    }
    printf("  a hull all but a ball rolls %.1f m on average\n", way);
    CHECK(way > 4.5, "a hull that is all but a ball goes on rolling for 10 s");
}

static void TestAContactEndsWhereATestEndsIt(void)
{
    m3World* world = EmptyWorld(false, false);
    m3BodyId table =
        NewBox(world, m3_kinematicBody, (m3Pos3){0.0, -0.5, 0.0}, (m3Vec3){2.0f, 0.5f, 2.0f});
    m3BodyId box =
        NewBox(world, m3_dynamicBody, (m3Pos3){0.0, 0.5, 0.0}, (m3Vec3){0.5f, 0.5f, 0.5f});
    m3Body_SetGravityScale(world, box, 0.0f);
    Steps(world, 30);
    m3Body_SetLinearVelocity(world, table, (m3Vec3){0.0f, -0.05f, 0.0f});
    double gap = 0.0;
    int32_t ends = 0;
    for (int32_t i = 0; i < 60 && ends == 0; ++i)
    {
        // The step tests the poses it begins with.
        gap = m3Body_GetPosition(world, box).y - m3Body_GetPosition(world, table).y - 1.0;
        Steps(world, 1);
        ends = m3World_GetContactEvents(world).endCount;
    }
    CHECK(ends == 1 && gap > (double)M3_SPECULATIVE_DISTANCE &&
              gap < (double)M3_SPECULATIVE_DISTANCE + 0.001,
          "the end is told in the step that begins past the margin");
    m3DestroyWorld(world);
}

// The arms of a contact are held from the center of mass.
static void TestANewCenterAsksForATest(void)
{
    m3World* world = EmptyWorld(false, false);
    m3BodyId box = NewColumn(world, 1, 1.0f, false);
    Steps(world, 30);
    CHECK(KeptPairs(world) == 1, "a box at rest goes on from an earlier test");
    m3ShapeDef sd = m3DefaultShapeDef();
    m3Sphere ball = {{0.4f, 0.4f, 0.0f}, 0.1f};
    sd.density = 0.0f;
    (void)NewSphereShape(world, box, &sd, &ball);
    CHECK(KeptPairs(world) == 1, "a shape without mass changes nothing");
    sd.density = 50.0f;
    (void)NewSphereShape(world, box, &sd, &ball);
    CHECK(KeptPairs(world) == 0, "one with mass moves the center, so the contact is tested anew");
    m3DestroyWorld(world);
}

typedef void Forge(m3FullTest* test, m3Manifold* manifold);

static void NoTest(m3FullTest* test, m3Manifold* manifold)
{
    (void)manifold;
    memset(test, 0, sizeof(*test));
}

static void AtTheMargin(m3FullTest* test, m3Manifold* manifold)
{
    (void)manifold;
    test->separations[0] = M3_SPECULATIVE_DISTANCE;
}

static void PastTheMargin(m3FullTest* test, m3Manifold* manifold)
{
    (void)manifold;
    test->separations[0] = nextafterf(M3_SPECULATIVE_DISTANCE, 1.0f);
}

static void LongRotationA(m3FullTest* test, m3Manifold* manifold)
{
    (void)manifold;
    test->rotationA.w = 1.02f;
}

static void NoRotationB(m3FullTest* test, m3Manifold* manifold)
{
    (void)manifold;
    memset(&test->rotationB, 0, sizeof(test->rotationB));
}

static void InfiniteWay(m3FullTest* test, m3Manifold* manifold)
{
    (void)manifold;
    test->between.y = HUGE_VALF;
}

static void SeparationOfNone(m3FullTest* test, m3Manifold* manifold)
{
    (void)manifold;
    test->separations[3] = -0.001f; // the point it belongs to is taken away
}

static void NoneBehindTwo(m3FullTest* test, m3Manifold* manifold)
{
    (void)manifold;
    test->separations[2] = 0.0f;
    test->separations[3] = 0.0f;
}

static void NoneBehindOne(m3FullTest* test, m3Manifold* manifold)
{
    NoneBehindTwo(test, manifold);
    test->separations[1] = 0.0f;
}

static void NoneBehindNone(m3FullTest* test, m3Manifold* manifold)
{
    NoneBehindOne(test, manifold);
    test->separations[0] = 0.0f;
}

static void LongestNormal(m3FullTest* test, m3Manifold* manifold)
{
    (void)test;
    manifold->normal = (m3Vec3){0.0f, 1.00004f, 0.0f};
}

static void LongNormal(m3FullTest* test, m3Manifold* manifold)
{
    (void)test;
    manifold->normal = (m3Vec3){0.0f, 1.00006f, 0.0f};
}

// All of it finite, and the first step would make an infinite separation.
static void HugeNormal(m3FullTest* test, m3Manifold* manifold)
{
    test->separations[0] = -FLT_MAX;
    manifold->normal = (m3Vec3){0.0f, 3.0e38f, 0.0f};
}

static void NoNormal(m3FullTest* test, m3Manifold* manifold)
{
    (void)test;
    manifold->normal = (m3Vec3){0.0f, 0.0f, 0.0f};
}

// The upper box is a cube of 1 m, so its corners are 0.87 m from its center.
static void ArmPastTheBox(m3FullTest* test, m3Manifold* manifold)
{
    (void)test;
    manifold->points[1].anchorB.y = -1.2f;
}

static void HugeArms(m3FullTest* test, m3Manifold* manifold)
{
    (void)test;
    manifold->points[2].anchorA.x = 1.0e30f;
    manifold->points[2].anchorB.x = 1.0e30f;
}

static void DeeperThanTheBoxes(m3FullTest* test, m3Manifold* manifold)
{
    (void)manifold;
    test->separations[0] = -100.0f;
}

static void OtherFlags(m3FullTest* test, m3Manifold* manifold)
{
    (void)test;
    manifold->points[0].flags |= 2u;
}

typedef struct ForgedCase
{
    Forge* forge;
    int32_t points; // the manifold's
    bool valid;
    const char* what;
} ForgedCase;

// The clean snapshot with its first pair's test forged, offered to the world
// that wrote it.
static void CheckForged(m3World* world, const uint8_t* clean, uint8_t* forged, int64_t size,
                        const ForgedCase* c)
{
    uint64_t hash = m3World_Hash(world);
    memcpy(forged, clean, (size_t)size);
    uint8_t* at =
        SnapshotAt(world, forged, offsetof(m3World, contacts.tests), sizeof(m3FullTest), 0);
    m3FullTest test;
    memcpy(&test, at, sizeof(test));
    uint8_t* manifoldAt =
        SnapshotAt(world, forged, offsetof(m3World, contacts.manifolds), sizeof(m3Manifold), 0);
    m3Manifold manifold;
    memcpy(&manifold, manifoldAt, sizeof(manifold));
    c->forge(&test, &manifold);
    manifold.pointCount = c->points;
    memcpy(at, &test, sizeof(test));
    memcpy(manifoldAt, &manifold, sizeof(manifold));
    m3Result result = m3World_Restore(world, forged, size);
    CHECK(result == (c->valid ? m3_success : m3_errorFormat), c->what);
    CHECK(c->valid || m3World_Hash(world) == hash, "and leaves the world as it was");
    CHECK(m3World_Restore(world, clean, size) == m3_success, "the clean one is taken up");
}

static void TestForgedTests(void)
{
    static const ForgedCase cases[] = {
        {NoTest, 4, true, "none at all is a contact tested anew"},
        {AtTheMargin, 4, true, "a separation at the margin is held"},
        {PastTheMargin, 4, false, "one past the margin is refused"},
        {LongRotationA, 4, false, "a long rotation is refused"},
        {NoRotationB, 4, false, "a rotation of zeros is refused"},
        {InfiniteWay, 4, false, "an infinite way is refused"},
        {SeparationOfNone, 3, false, "a separation without a point is refused"},
        {NoneBehindTwo, 2, true, "a test of a contact on a line is held"},
        {NoneBehindOne, 1, true, "and of one at a corner"},
        {NoneBehindNone, 0, false, "a test of no contact is refused"},
        {LongestNormal, 4, true, "a normal within its band is held"},
        {LongNormal, 4, false, "a longer one is refused"},
        {HugeNormal, 4, false, "a huge one too"},
        {NoNormal, 4, false, "and none at all"},
        {ArmPastTheBox, 4, false, "an arm that ends off the box is refused"},
        {HugeArms, 4, false, "two huge arms that agree are refused"},
        {DeeperThanTheBoxes, 4, false, "a point deeper than the boxes are long is refused"},
        {OtherFlags, 4, false, "a flag no kept point has is refused"}};
    m3World* world = EmptyWorld(false, false);
    (void)NewColumn(world, 2, 1.0f, false);
    Steps(world, 30);
    CHECK(KeptPairs(world) == 2 && world->contacts.manifolds[0].pointCount == 4,
          "two contacts of four points");
    int64_t size = 0;
    uint8_t* clean = Saved(world, &size);
    uint8_t* forged = (uint8_t*)malloc((size_t)size);
    for (size_t i = 0; forged != NULL && i < sizeof(cases) / sizeof(cases[0]); ++i)
    {
        CheckForged(world, clean, forged, size, &cases[i]);
    }
    free(forged);
    free(clean);
    m3DestroyWorld(world);
}

int main(void)
{
    TestColumnsStand(20, 1.0f, false);
    TestColumnsStand(20, 1.0f, true);
    TestColumnsStand(10, 0.1f, false);
    TestColumnsStand(10, 0.1f, true);
    TestColumnsStand(5, 0.02f, true);
    TestARestoredColumnGoesOn();
    TestOffCenterBodiesGoOn(false);
    TestOffCenterBodiesGoOn(true);
    TestAFloorTurnedByHand();
    TestABoxStaysOnATurntable();
    TestTheNormalFollowsATilt();
    TestADieIsPushedOverSeams();
    TestAPlankLeansAsleep();
    TestDiceSlideOverSeams();
    TestABallLikeHullRollsOn();
    TestAContactEndsWhereATestEndsIt();
    TestANewCenterAsksForATest();
    TestForgedTests();
    if (s_failures == 0)
    {
        printf("test_kept_contact: all checks passed\n");
        return 0;
    }
    return 1;
}
