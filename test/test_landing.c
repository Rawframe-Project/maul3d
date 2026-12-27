// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// What lands, lands whole (src/contact_meet.c, PressTogether in
// src/contact_solver.c): a box that falls flat stays where it fell, one that
// falls on an edge tips, and one that misses is not touched. The step has the
// same bits on tasks, with the scalar rows and after a restore.

#include "helpers.h"
#include "test_harness.h"
#include "world_internal.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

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

static m3World* EmptyWorld(bool tasks, float gravity)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 128;
    def.shapeCapacity = 128;
    def.gravity = (m3Vec3){0.0f, -gravity, 0.0f};
    def.enqueueTask = tasks ? EnqueueBackwards : NULL;
    def.finishTask = tasks ? FinishAtOnce : NULL;
    return NewWorld(&def);
}

static m3Quat Turned(m3Vec3 axis, float angle)
{
    m3CosSin half = m3ComputeCosSin(0.5f * angle);
    m3Vec3 n = m3Normalize3(axis);
    return (m3Quat){half.s * n.x, half.s * n.y, half.s * n.z, half.c};
}

static m3BodyId NewBox(m3World* world, m3BodyType type, m3Pos3 at, m3Quat q, m3Vec3 half)
{
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = type;
    bd.position = at;
    bd.rotation = q;
    m3BodyId body = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    (void)NewBoxShape(world, body, &sd, half);
    return body;
}

static const m3Quat k_upright = {0.0f, 0.0f, 0.0f, 1.0f};

static void Steps(m3World* world, int32_t count)
{
    for (int32_t i = 0; i < count; ++i)
    {
        (void)m3World_Step(world, k_step, 4);
    }
}

// The ground as a box or as a plane, its top at zero.
static void NewGround(m3World* world, bool plane)
{
    if (!plane)
    {
        (void)NewBox(world, m3_staticBody, (m3Pos3){0.0, -1.0, 0.0}, k_upright,
                     (m3Vec3){20.0f, 1.0f, 20.0f});
        return;
    }
    m3BodyDef bd = m3DefaultBodyDef();
    m3BodyId body = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3Plane floor = {{0.0f, 1.0f, 0.0f}, 0.0f};
    (void)NewPlaneShape(world, body, &sd, &floor);
}

// How far a box that falls flat ends from where it fell, a meter for one that
// fell over.
static double SlidesAfter(m3Vec3 half, double height, float turn, bool plane)
{
    m3World* world = EmptyWorld(false, 10.0f);
    NewGround(world, plane);
    m3BodyId box = NewBox(world, m3_dynamicBody, (m3Pos3){0.0, (double)half.y + height, 0.0},
                          Turned((m3Vec3){0.0f, 1.0f, 0.0f}, turn), half);
    for (int32_t i = 0; i < 600 && m3Body_IsAwake(world, box); ++i)
    {
        (void)m3World_Step(world, k_step, 4);
    }
    m3Pos3 p = m3Body_GetPosition(world, box);
    m3DestroyWorld(world);
    return fabs(p.y - (double)half.y) < 0.01 ? hypot(p.x, p.z) : 1.0;
}

// One point after the other, the first takes most of the blow: a cube slid up
// to 17 mm, and with the ground in sight a slim pillar fell over.
static void TestWhatFallsFlatStays(void)
{
    static const m3Vec3 k_halves[3] = {
        {0.5f, 0.5f, 0.5f}, {1.0f, 0.25f, 0.5f}, {0.25f, 1.0f, 0.25f}};
    double worst[2] = {0.0, 0.0};
    for (int32_t k = 0; k < 3 * 2 * 12; ++k)
    {
        int32_t plane = k / 3 % 2;
        double slid = SlidesAfter(k_halves[k % 3], 0.1 + 0.07 * (double)k / 1.5,
                                  0.1f * (float)(k % 16), plane != 0);
        worst[plane] = fmax(worst[plane], slid);
    }
    printf("  flat falls slide %.2f mm at most on a box, %.2f mm on a plane\n", 1.0e3 * worst[0],
           1.0e3 * worst[1]);
    CHECK(worst[0] < 0.005, "a box that falls flat on a box stays where it fell");
    CHECK(worst[1] < 0.005, "and on a plane");
}

// The speed about z a tenth of a second after a cube has met the floor with an
// edge.
static float TurnsAfter(float tilt, double height, int32_t rate)
{
    m3World* world = EmptyWorld(false, 10.0f);
    NewGround(world, false);
    double low = 0.5 * ((double)m3ComputeCosSin(tilt).c + (double)m3ComputeCosSin(tilt).s);
    m3BodyId box = NewBox(world, m3_dynamicBody, (m3Pos3){0.0, low + height, 0.0},
                          Turned((m3Vec3){0.0f, 0.0f, 1.0f}, tilt), (m3Vec3){0.5f, 0.5f, 0.5f});
    int32_t steps = (int32_t)((sqrt(2.0 * height / 10.0) + 0.1) * (double)rate + 0.5);
    for (int32_t i = 0; i < steps; ++i)
    {
        (void)m3World_Step(world, 1.0f / (float)rate, 4);
    }
    float turn = m3Body_GetAngularVelocity(world, box).z;
    m3DestroyWorld(world);
    return turn;
}

// A small crate that comes down fast has its upper corners within the way of
// a step as well. It is held by the lower ones: thrown upright or upside down it
// stays where it fell. Turned by two degrees it may roll over now and then, as it
// does more often in steps of 1/3840 s, but not one time in ten.
static void TestSmallAndFast(bool plane)
{
    int32_t over[2] = {0, 0}; // of those that fall flat, and turned
    double most = 0.0;
    for (int32_t i = 0; i < 60; ++i)
    {
        m3World* world = EmptyWorld(false, 10.0f);
        NewGround(world, plane);
        float half = i % 2 == 0 ? 0.025f : 0.05f;
        float speed = i % 4 < 2 ? 10.0f : 20.0f;
        int32_t kind = i % 3; // upright, upside down, two degrees off
        float yaw = 0.5f * (float)i;
        m3Vec3 aside = {cosf(yaw), 0.0f, sinf(yaw)};
        m3Quat q = kind == 0 ? Turned((m3Vec3){0.0f, 1.0f, 0.0f}, yaw)
                             : Turned(aside, kind == 1 ? 3.1415927f : 0.035f);
        double height = 1.0 + (double)half + 0.008 * (double)i * (double)speed;
        m3BodyId crate = NewBox(world, m3_dynamicBody, (m3Pos3){0.3, height, 0.2}, q,
                                (m3Vec3){half, half, half});
        m3Body_SetLinearVelocity(world, crate, (m3Vec3){0.0f, -speed, 0.0f});
        m3Vec3 up = m3RotateVec3(q, (m3Vec3){0.0f, 1.0f, 0.0f});
        Steps(world, 120);
        m3Vec3 now = m3RotateVec3(m3Body_GetRotation(world, crate), (m3Vec3){0.0f, 1.0f, 0.0f});
        m3Pos3 p = m3Body_GetPosition(world, crate);
        over[kind < 2 ? 0 : 1] += m3Dot3(up, now) < 0.99f ? 1 : 0;
        most = kind < 2 ? fmax(most, hypot(p.x - 0.3, p.z - 0.2)) : most;
        m3DestroyWorld(world);
    }
    CHECK(over[0] == 0 && over[1] < 3, "a small fast crate lands on the side it fell on");
    CHECK(most < 0.004, "and where it fell, if it fell flat");
}

// The last corner of a tilted crate's lower side may be more than 2 cm behind the
// first, and counts as well. Without it the crate is thrown about its other
// three and falls over about one time in two.
static void TestATiltedCrateLandsOnItsSide(void)
{
    int32_t over = 0;
    for (int32_t i = 0; i < 24; ++i)
    {
        m3World* world = EmptyWorld(false, 10.0f);
        NewGround(world, true);
        float yaw = 1.7f * (float)i;
        m3Quat q = Turned((m3Vec3){cosf(yaw), 0.0f, sinf(yaw)}, 0.035f);
        m3BodyId crate = NewBox(world, m3_dynamicBody, (m3Pos3){0.3, 1.25 + 0.2 * (double)i, 0.2},
                                q, (m3Vec3){0.25f, 0.25f, 0.25f});
        m3Body_SetLinearVelocity(world, crate, (m3Vec3){0.0f, -20.0f, 0.0f});
        Steps(world, 120);
        m3Vec3 up = m3RotateVec3(m3Body_GetRotation(world, crate), (m3Vec3){0.0f, 1.0f, 0.0f});
        over += up.y < 0.99f ? 1 : 0;
        m3DestroyWorld(world);
    }
    CHECK(over < 5, "a tilted crate that falls fast comes to lie on its lower side");
}

// Boxes that go fast side by side do not meet: a stack that is carried along
// has the pairs it has at rest, and a table that holds those drops none.
static void TestAStackIsCarriedAlong(void)
{
    int32_t pairs[2];
    for (int32_t run = 0; run < 2; ++run)
    {
        m3WorldDef def = m3DefaultWorldDef();
        def.gravity = (m3Vec3){0.0f, 0.0f, 0.0f};
        def.enqueueTask = run == 0 ? NULL : EnqueueBackwards;
        def.finishTask = run == 0 ? NULL : FinishAtOnce;
        m3World* world = NewWorld(&def);
        for (int32_t i = 0; i < 216; ++i)
        {
            int32_t row = i / 6 % 6;
            int32_t layer = i / 36;
            m3Pos3 at = {0.05 * (double)(i % 6), 0.05 * (double)layer, 0.05 * (double)row};
            m3BodyId cube =
                NewBox(world, m3_dynamicBody, at, k_upright, (m3Vec3){0.025f, 0.025f, 0.025f});
            m3Body_SetLinearVelocity(world, cube, (m3Vec3){run == 0 ? 0.0f : 15.0f, 0.0f, 0.0f});
        }
        Steps(world, 2);
        pairs[run] = world->contacts.pairCount;
        CHECK(world->contacts.pairsDropped == 0, "no pair is dropped");
        m3DestroyWorld(world);
    }
    CHECK(pairs[0] == pairs[1], "a carried stack pairs no more than one that stands");
}

// Pushing all points alike must not hold a box flat that lands on an edge: it
// tips as it does in steps of a two thousandth of a second.
static void TestAnEdgeLandingTips(void)
{
    double off = 0.0;
    for (int32_t k = 0; k < 12; ++k)
    {
        double height = 0.3 + 0.11 * (double)k;
        off += fabs((double)(TurnsAfter(0.35f, height, 60) - TurnsAfter(0.35f, height, 1920)));
    }
    printf("  an edge landing turns %.3f rad/s off on average\n", off / 12.0);
    CHECK(off / 12.0 < 0.15, "a cube tilted by 20 degrees tips over its edge");
}

typedef struct Throw
{
    m3Vec3 half;
    m3Quat turn;
    m3Vec3 speed;
    m3Vec3 spin;
    m3Pos3 from;
} Throw;

// Whether a thrown box comes out as if the post were not there, and tells no
// touch.
static bool PassesBy(const Throw* t)
{
    m3World* with = EmptyWorld(false, 0.0f);
    m3World* without = EmptyWorld(false, 0.0f);
    (void)NewBox(with, m3_staticBody, (m3Pos3){0.0, 0.0, 0.0}, k_upright,
                 (m3Vec3){0.2f, 1.5f, 0.2f});
    m3BodyId a = NewBox(with, m3_dynamicBody, t->from, t->turn, t->half);
    m3BodyId b = NewBox(without, m3_dynamicBody, t->from, t->turn, t->half);
    m3Body_SetLinearVelocity(with, a, t->speed);
    m3Body_SetLinearVelocity(without, b, t->speed);
    m3Body_SetAngularVelocity(with, a, t->spin);
    m3Body_SetAngularVelocity(without, b, t->spin);
    bool same = true;
    for (int32_t i = 0; i < 60; ++i)
    {
        (void)m3World_Step(with, k_step, 4);
        (void)m3World_Step(without, k_step, 4);
        m3Vec3 v = m3Body_GetLinearVelocity(with, a);
        m3Vec3 w = m3Body_GetLinearVelocity(without, b);
        same = same && v.x == w.x && v.y == w.y && v.z == w.z &&
               m3World_GetContactEvents(with).beginCount == 0;
    }
    m3DestroyWorld(with);
    m3DestroyWorld(without);
    return same;
}

// A contact is a plane without an end. One that looks as far ahead as the body
// goes must not turn aside what only passes. Past the post's edge at a slant the
// box comes to the plane of its near side, beside it.
static void TestWhatMissesIsNotTouched(void)
{
    uint32_t bits = 1u;
    int32_t touched = 0;
    for (int32_t k = 0; k < 100; ++k)
    {
        float draws[8];
        for (int32_t d = 0; d < 8; ++d)
        {
            bits = bits * 1664525u + 1013904223u;
            draws[d] = (float)(bits >> 8) / 16777216.0f;
        }
        Throw t;
        float size = 0.2f + 0.3f * draws[0];
        t.half = (m3Vec3){size, 0.3f * size, 2.0f * size};
        t.turn =
            Turned((m3Vec3){draws[1] - 0.5f, draws[2] - 0.5f, draws[3] + 0.1f}, 6.28f * draws[4]);
        t.spin = (m3Vec3){12.0f * draws[6] - 6.0f, 12.0f * draws[7] - 6.0f, 3.0f};
        // Its furthest corner goes by three centimeters from the post's edge.
        m3CosSin way = m3ComputeCosSin(0.35f * (float)(k % 4));
        float speed = 5.0f + 25.0f * draws[5];
        float past = 0.03f + m3Length3(t.half);
        t.speed = (m3Vec3){speed * way.c, 0.0f, -speed * way.s};
        t.from = (m3Pos3){(double)(0.2f + past * way.s - 4.0f * way.c), 0.0,
                          (double)(0.2f + past * way.c + 4.0f * way.s)};
        touched += PassesBy(&t) ? 0 : 1;
    }
    printf("  %d of 100 boxes that pass by a post are touched\n", touched);
    CHECK(touched == 0, "a box that tumbles by a post at 3 cm goes on as if it were not there");
}

// Two boxes that fall side by side, 5 cm apart, never touch, and one that hits
// tells so in the step it does.
static void TestTouchesAreToldInTime(void)
{
    m3World* world = EmptyWorld(false, 10.0f);
    NewGround(world, false);
    m3Vec3 half = {0.5f, 0.5f, 0.5f};
    m3BodyId left = NewBox(world, m3_dynamicBody, (m3Pos3){0.0, 6.0, 0.0}, k_upright, half);
    (void)NewBox(world, m3_dynamicBody, (m3Pos3){1.05, 6.0, 0.0}, k_upright, half);
    int32_t told = 0;
    double height = 0.0;
    while (told == 0 && world->stepCount < 200)
    {
        (void)m3World_Step(world, k_step, 4);
        told = m3World_GetContactEvents(world).beginCount;
        height = m3Body_GetPosition(world, left).y - 0.5;
    }
    CHECK(told == 2, "the first touch is that of both with the floor");
    CHECK(height < 0.005 && height > -0.005, "told in the step that brings them there");
    m3DestroyWorld(world);
}

// A plate that is told where to be, step by step, goes there from rest or turns
// back at once: a crate over it is met by the way it goes in this step and not by
// the one of the step before.
static void TestAPlateIsMetByItsNextWay(void)
{
    m3World* world = EmptyWorld(false, 0.0f);
    m3Vec3 half = {0.5f, 0.5f, 0.5f};
    m3BodyId plate =
        NewBox(world, m3_kinematicBody, (m3Pos3){0.0, 0.0, 0.0}, k_upright, (m3Vec3){2, 0.1f, 2});
    m3BodyId crate = NewBox(world, m3_dynamicBody, (m3Pos3){0.0, 0.74, 0.0}, k_upright, half);
    // Up by 8 cm to 6 cm below it, and down again.
    (void)m3Body_SetTargetTransform(world, plate, (m3Pos3){0.0, 0.08, 0.0}, k_upright);
    Steps(world, 1);
    CHECK(m3World_GetContactEvents(world).beginCount == 0,
          "a plate that stops short meets nothing");
    (void)m3Body_SetTargetTransform(world, plate, (m3Pos3){0.0, 0.0, 0.0}, k_upright);
    Steps(world, 1);
    CHECK(m3World_GetContactEvents(world).beginCount == 0 &&
              m3Body_GetLinearVelocity(world, crate).y == 0.0f,
          "nor does one that turns back");
    Steps(world, 1);
    // From rest by 20 cm, 6 cm further than the crate is.
    (void)m3Body_SetTargetTransform(world, plate, (m3Pos3){0.0, 0.2, 0.0}, k_upright);
    Steps(world, 1);
    double gap = m3Body_GetPosition(world, crate).y - 0.5 - 0.3;
    CHECK(m3World_GetContactEvents(world).beginCount == 1, "one that comes from rest does");
    CHECK(gap > -0.01, "and takes the crate along in the same step");
    m3DestroyWorld(world);
}

// A box that flies fast and low comes to the floor late: it is told then, and
// not when the floor comes within the way it goes in a step.
static void TestALowFlightTouchesLate(void)
{
    for (int32_t plane = 0; plane < 2; ++plane)
    {
        m3World* world = EmptyWorld(false, 0.0f);
        NewGround(world, plane != 0);
        m3BodyId box = NewBox(world, m3_dynamicBody, (m3Pos3){-8.0, 0.7, 0.0}, k_upright,
                              (m3Vec3){0.5f, 0.5f, 0.5f});
        m3Body_SetLinearVelocity(world, box, (m3Vec3){12.0f, -0.4f, 0.0f});
        double before = 0.0;
        while (m3World_GetContactEvents(world).beginCount == 0 && world->stepCount < 60)
        {
            before = m3Body_GetPosition(world, box).y - 0.5;
            (void)m3World_Step(world, k_step, 4);
        }
        CHECK(before < 0.021 && before > 0.0, "a low flight touches when it is there");
        m3DestroyWorld(world);
    }
}

static m3World* Heap(bool tasks, bool scalar)
{
    m3World* world = EmptyWorld(tasks, 10.0f);
    world->contacts.scalarRows = scalar ? 1 : 0;
    NewGround(world, false);
    for (int32_t i = 0; i < 60; ++i)
    {
        float size = 0.3f + 0.1f * (float)(i % 3);
        int32_t layer = i / 8;
        int32_t row = i / 4 % 2;
        m3Pos3 at = {0.9 * (double)(i % 4) + 0.03 * (double)(i % 7), 1.0 + 1.2 * (double)layer,
                     1.1 * (double)row};
        (void)NewBox(world, m3_dynamicBody, at,
                     Turned((m3Vec3){1.0f, (float)(i % 5), 2.0f}, 0.05f * (float)(i % 4)),
                     (m3Vec3){size, size, size});
    }
    return world;
}

static void TestTheSameBits(void)
{
    m3World* serial = Heap(false, false);
    m3World* tasks = Heap(true, false);
    m3World* scalar = Heap(false, true);
    m3World* restored = Heap(false, false);
    int64_t size = m3World_GetSnapshotSize(serial);
    void* bytes = malloc((size_t)size);
    bool same = bytes != NULL;
    for (int32_t i = 0; i < 90 && same; ++i)
    {
        int64_t written = 0;
        same = m3World_Snapshot(serial, bytes, size, &written) == m3_success &&
               m3World_Restore(restored, bytes, written) == m3_success;
        (void)m3World_Step(serial, k_step, 4);
        (void)m3World_Step(tasks, k_step, 4);
        (void)m3World_Step(scalar, k_step, 4);
        (void)m3World_Step(restored, k_step, 4);
        uint64_t hash = m3World_Hash(serial);
        same = same && m3World_Hash(tasks) == hash && m3World_Hash(scalar) == hash &&
               m3World_Hash(restored) == hash;
    }
    CHECK(same, "a falling heap has the same bits on tasks, with scalar rows and restored");
    free(bytes);
    m3DestroyWorld(serial);
    m3DestroyWorld(tasks);
    m3DestroyWorld(scalar);
    m3DestroyWorld(restored);
}

int main(void)
{
    TestWhatFallsFlatStays();
    TestSmallAndFast(true);
    TestSmallAndFast(false);
    TestATiltedCrateLandsOnItsSide();
    TestAStackIsCarriedAlong();
    TestAnEdgeLandingTips();
    TestWhatMissesIsNotTouched();
    TestTouchesAreToldInTime();
    TestAPlateIsMetByItsNextWay();
    TestALowFlightTouchesLate();
    TestTheSameBits();
    if (s_failures == 0)
    {
        printf("test_landing: all checks passed\n");
    }
    return s_failures == 0 ? 0 : 1;
}
