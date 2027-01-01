// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// A world whose pair table has no room for all pairs of a heap: what touches comes first, so
// the heap lies as it would with room for all; a body that comes fast is met; and where not
// even what touches fits, the count says so and the world goes on.

#include "helpers.h"
#include "test_harness.h"

#include <math.h>
#include <stdio.h>

enum
{
    PLATES = 180,
    ACROSS = 3 // in a layer, either way
};

typedef struct Shaft
{
    m3World* world;
    m3BodyId plates[PLATES];
} Shaft;

// The sines of two C libraries differ in their last bit, and a heap makes another heap of that.
static float NextSigned(uint32_t* state)
{
    *state = *state * 1664525u + 1013904223u;
    return (float)(*state >> 8) / 8388608.0f - 1.0f;
}

// A shaft of 2.7 by 2.7 m into which flat plates fall, turned every way. Of planes, each of its
// sides pairs with every plate, however far it is.
static Shaft FillShaft(int32_t pairCapacity, bool ofPlanes)
{
    Shaft shaft;
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = PLATES + 8;
    def.shapeCapacity = PLATES + 8;
    def.pairCapacity = pairCapacity;
    shaft.world = NewWorld(&def);
    m3ShapeDef sd = m3DefaultShapeDef();
    static const m3Pos3 places[5] = {
        {0.0, -1.0, 0.0}, {-2.35, 9.0, 0.0}, {2.35, 9.0, 0.0}, {0.0, 9.0, -2.35}, {0.0, 9.0, 2.35}};
    static const m3Vec3 halves[5] = {{4.0f, 1.0f, 4.0f},
                                     {1.0f, 10.0f, 4.0f},
                                     {1.0f, 10.0f, 4.0f},
                                     {4.0f, 10.0f, 1.0f},
                                     {4.0f, 10.0f, 1.0f}};
    for (int32_t i = 0; i < 5; ++i)
    {
        m3BodyDef bd = m3DefaultBodyDef();
        bd.position = places[i];
        m3BodyId side = NewBody(shaft.world, &bd);
        if (ofPlanes)
        {
            static const m3Plane faces[5] = {{{0.0f, 1.0f, 0.0f}, 1.0f},
                                             {{1.0f, 0.0f, 0.0f}, 1.0f},
                                             {{-1.0f, 0.0f, 0.0f}, 1.0f},
                                             {{0.0f, 0.0f, 1.0f}, 1.0f},
                                             {{0.0f, 0.0f, -1.0f}, 1.0f}};
            NewPlaneShape(shaft.world, side, &sd, &faces[i]);
            continue;
        }
        NewBoxShape(shaft.world, side, &sd, halves[i]);
    }
    uint32_t state = 7;
    for (int32_t i = 0; i < PLATES; ++i)
    {
        int32_t layer = i / (ACROSS * ACROSS);
        int32_t row = i / ACROSS % ACROSS;
        m3BodyDef bd = m3DefaultBodyDef();
        bd.type = m3_dynamicBody;
        bd.position = (m3Pos3){0.85 * (i % ACROSS) - 0.85, 0.5 + 0.6 * layer, 0.85 * row - 0.85};
        m3Quat turn = {NextSigned(&state), 0.0f, 0.0f, 0.0f};
        turn.y = NextSigned(&state);
        turn.z = NextSigned(&state);
        turn.w = NextSigned(&state);
        bd.rotation = m3NormalizeQuat(turn);
        shaft.plates[i] = NewBody(shaft.world, &bd);
        NewBoxShape(shaft.world, shaft.plates[i], &sd, (m3Vec3){0.35f, 0.04f, 0.35f});
    }
    return shaft;
}

static void Steps(Shaft* shaft, int32_t count)
{
    for (int32_t i = 0; i < count; ++i)
    {
        CHECK(m3World_Step(shaft->world, 1.0f / 60.0f, 4) == m3_success, "the step runs");
    }
}

static double MeanHeight(const Shaft* shaft, double* lowest)
{
    double sum = 0.0;
    *lowest = HUGE_VAL;
    for (int32_t i = 0; i < PLATES; ++i)
    {
        double y = m3Body_GetPosition(shaft->world, shaft->plates[i]).y;
        sum += y;
        *lowest = fmin(*lowest, y);
    }
    return sum / PLATES;
}

// How deep a ball that comes down at 60 m/s gets into the heap below where it met it.
static double ShootDown(Shaft* shaft)
{
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){0.1, 7.0, 0.1};
    bd.linearVelocity = (m3Vec3){0.0f, -60.0f, 0.0f};
    m3BodyId ball = NewBody(shaft->world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    const m3Sphere round = {{0.0f, 0.0f, 0.0f}, 0.15f};
    NewSphereShape(shaft->world, ball, &sd, &round);
    double lowest = 7.0;
    for (int32_t i = 0; i < 20; ++i)
    {
        Steps(shaft, 1);
        lowest = fmin(lowest, m3Body_GetPosition(shaft->world, ball).y);
    }
    return lowest;
}

// A full table kept the pairs of the lowest shapes, and the plates on top, which touched as
// well, sank into the others: the heap lay lower than the plates have volume.
static void TestWhatTouchesStays(bool ofPlanes)
{
    Shaft roomy = FillShaft(40 * PLATES, ofPlanes);
    Shaft tight = FillShaft(6 * PLATES, ofPlanes);
    Steps(&roomy, 240);
    Steps(&tight, 240);
    double low;
    double high = MeanHeight(&roomy, &low);
    double tightHigh = MeanHeight(&tight, &low);
    m3Counters counters = m3World_GetCounters(tight.world);
    printf("full table: plates lie %.3f m high, with room for all %.3f; %llu dropped\n", tightHigh,
           high, (unsigned long long)counters.pairsDropped);
    CHECK(m3World_GetCounters(roomy.world).pairsDropped == 0, "one has room for all pairs");
    CHECK(counters.pairsDropped > 0 && counters.touchingDropped == 0,
          "the other drops some, and none of a table full of what touches");
    CHECK(tightHigh > 0.95 * high, "and lies as high");

    double reached = ShootDown(&roomy);
    double tightReached = ShootDown(&tight);
    printf("full table: a fast ball gets down to %.3f m, with room for all %.3f\n", tightReached,
           reached);
    CHECK(reached > 0.5 * high && tightReached > 0.5 * high,
          "a fast ball is met in the step in which it comes");
    m3DestroyWorld(roomy.world);
    m3DestroyWorld(tight.world);
}

// Half a pair for a body: most of what touches finds no room.
static void TestTooSmallATable(void)
{
    Shaft shaft = FillShaft(PLATES / 2, false);
    Steps(&shaft, 240);
    double lowest;
    double high = MeanHeight(&shaft, &lowest);
    CHECK(m3World_GetCounters(shaft.world).touchingDropped > 0, "the count says so");
    CHECK(isfinite(high) && isfinite(lowest), "and the world goes on");
    printf("full table: with half a pair a body the lowest is at %.3f m\n", lowest);
    m3DestroyWorld(shaft.world);
}

// Two pairs of boxes that lie still and touch, with no gravity and room for one pair. The one
// that was dropped is found again in the step after there is room, though nothing moved.
static void TestADroppedPairComesBack(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.gravity = (m3Vec3){0.0f, 0.0f, 0.0f};
    def.bodyCapacity = 4;
    def.shapeCapacity = 4;
    def.pairCapacity = 1;
    def.enableSleep = false;
    m3World* world = NewWorld(&def);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3BodyId boxes[4];
    for (int32_t i = 0; i < 4; ++i)
    {
        m3BodyDef bd = m3DefaultBodyDef();
        bd.type = m3_dynamicBody;
        bd.position = (m3Pos3){5.0 * (double)(i / 2), i % 2 == 0 ? 0.0 : 1.0, 0.0};
        boxes[i] = NewBody(world, &bd);
        NewBoxShape(world, boxes[i], &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
    }
    m3ContactData data[2];
    for (int32_t i = 0; i < 10; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(m3World_GetContactData(world, data, 2) == 1, "one pair has room");
    CHECK(m3World_GetCounters(world).touchingDropped > 0, "and the other is missed");
    bool first = m3Body_GetContactData(world, boxes[0], data, 2) == 1;
    (void)m3DestroyBody(world, boxes[first ? 0 : 2]);
    (void)m3World_Step(world, 1.0f / 60.0f, 4);
    CHECK(m3Body_GetContactData(world, boxes[first ? 2 : 0], data, 2) == 1, "it comes back");
    m3DestroyWorld(world);
}

int main(void)
{
    TestADroppedPairComesBack();
    TestWhatTouchesStays(false);
    TestWhatTouchesStays(true);
    TestTooSmallATable();
    if (s_failures == 0)
    {
        printf("test_full_table: all checks passed\n");
    }
    return s_failures == 0 ? 0 : 1;
}
