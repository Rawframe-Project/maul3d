// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The wind on rigid bodies: a drag of zero changes nothing, a light box
// drifts up to the wind sooner than a dense one, a sleeping box stays
// asleep, the wind reads back as set and its velocity follows the gust,
// the drag's setter refuses what it must, and rollback and replay run
// through it. Restore takes a drag only within the setter's bounds.

#include "helpers.h"
#include "state_prefix.h"
#include "test_harness.h"
#include "world_internal.h"
#include "world_state.h"

#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum
{
    TAPE_BYTES = 1 << 16
};

#define F(field) offsetof(m3World, field)

static const m3Vec3 kEast = {1.0f, 0.0f, 0.0f};

static m3World* Calm(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.gravity = (m3Vec3){0.0f, 0.0f, 0.0f};
    return NewWorld(&def);
}

// A unit box at x, on a lane of its own so boxes that drift never meet.
static m3BodyId Box(m3World* world, double x, float density)
{
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){x, 0.0, 3.0 * x};
    m3BodyId body = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.density = density;
    (void)NewBoxShape(world, body, &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
    return body;
}

static void StepFor(m3World* world, int32_t steps)
{
    for (int32_t i = 0; i < steps; ++i)
    {
        CHECK(m3World_Step(world, 1.0f / 60.0f, 4) == m3_success, "the world steps");
    }
}

static uint64_t Misuse(const m3World* world)
{
    return m3World_GetCounters(world).misuseCount;
}

static void TestNoDragChangesNothing(void)
{
    m3World* plain = Calm();
    m3World* reset = Calm();
    m3BodyId a = Box(plain, 0.0, 1.0f);
    m3BodyId b = Box(reset, 0.0, 1.0f);
    m3World_SetWind(plain, kEast, 5.0f, 0.5f, 0.3f);
    m3World_SetWind(reset, kEast, 5.0f, 0.5f, 0.3f);
    m3World_SetWindDrag(reset, 2.0f);
    m3World_SetWindDrag(reset, 0.0f);
    m3Body_SetLinearVelocity(plain, a, (m3Vec3){0.0f, 1.0f, 0.0f});
    m3Body_SetLinearVelocity(reset, b, (m3Vec3){0.0f, 1.0f, 0.0f});
    StepFor(plain, 60);
    StepFor(reset, 60);
    CHECK(m3World_Hash(plain) == m3World_Hash(reset), "a drag set back to zero changes nothing");
    CHECK(m3Body_GetLinearVelocity(plain, a).x == 0.0f, "and the wind leaves rigid bodies alone");
    m3DestroyWorld(reset);
    m3DestroyWorld(plain);
}

static void TestLightBoxesDriftSooner(void)
{
    m3World* world = Calm();
    m3BodyId light = Box(world, 0.0, 1.0f);
    m3BodyId dense = Box(world, 5.0, 8.0f);
    m3World_SetWind(world, kEast, 4.0f, 0.0f, 0.0f);
    m3World_SetWindDrag(world, 0.5f);
    StepFor(world, 30);
    float vLight = m3Body_GetLinearVelocity(world, light).x;
    float vDense = m3Body_GetLinearVelocity(world, dense).x;
    printf("  after half a second: light %.4f m/s, dense %.4f m/s\n", (double)vLight,
           (double)vDense);
    CHECK(vLight > 0.0f && vDense > 0.0f, "the wind pushes both boxes downwind");
    CHECK(vLight > vDense, "the light box drifts sooner");
    StepFor(world, 1200);
    vLight = m3Body_GetLinearVelocity(world, light).x;
    CHECK(vLight > 3.9f && vLight <= 4.0f, "and comes up to the wind's speed, never past it");
    m3DestroyWorld(world);
}

static void TestSleepersStayAsleep(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    m3World* world = NewWorld(&def);
    m3BodyDef gd = m3DefaultBodyDef();
    gd.position = (m3Pos3){0.0, -1.0, 0.0};
    m3ShapeDef sd = m3DefaultShapeDef();
    (void)NewBoxShape(world, NewBody(world, &gd), &sd, (m3Vec3){10.0f, 1.0f, 10.0f});
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){0.0, 0.5, 0.0};
    m3BodyId box = NewBody(world, &bd);
    (void)NewBoxShape(world, box, &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
    int32_t steps = 0;
    while (m3Body_IsAwake(world, box) && steps < 600)
    {
        StepFor(world, 1);
        ++steps;
    }
    CHECK(!m3Body_IsAwake(world, box), "the box falls asleep");
    m3Pos3 before = m3Body_GetPosition(world, box);
    m3World_SetWind(world, kEast, 6.0f, 1.0f, 0.5f);
    m3World_SetWindDrag(world, 1.0f);
    StepFor(world, 60);
    m3Pos3 after = m3Body_GetPosition(world, box);
    CHECK(!m3Body_IsAwake(world, box) && before.x == after.x, "the wind wakes no sleeping box");
    m3DestroyWorld(world);
}

static void TestReadsBack(void)
{
    m3World* world = Calm();
    m3World_SetWind(world, kEast, 3.0f, 0.0f, 0.0f);
    m3World_SetWindDrag(world, 0.25f);
    m3Vec3 direction;
    float speed = 0.0f;
    float hertz = 0.0f;
    float scale = 0.0f;
    m3World_GetWind(world, &direction, &speed, &hertz, &scale);
    CHECK(direction.x == 1.0f && speed == 3.0f && hertz == 0.0f && scale == 0.0f &&
              m3World_GetWindDrag(world) == 0.25f,
          "the wind and its drag read back as set");
    m3Vec3 v = m3World_GetWindVelocity(world);
    CHECK(v.x == 3.0f && v.y == 0.0f && v.z == 0.0f, "a steady wind blows at its speed");
    m3World_SetWind(world, kEast, 3.0f, 2.0f, 0.5f);
    bool within = true;
    bool swings = false;
    for (int32_t i = 0; i < 60; ++i)
    {
        StepFor(world, 1);
        float x = m3World_GetWindVelocity(world).x;
        within = within && x >= 1.5f - 1e-5f && x <= 4.5f + 1e-5f;
        swings = swings || x != 3.0f;
    }
    CHECK(within && swings, "a gusting wind swings within its share of the speed");
    m3World_SetWind(world, kEast, 0.0f, 2.0f, 0.5f);
    v = m3World_GetWindVelocity(world);
    CHECK(v.x == 0.0f && v.y == 0.0f && v.z == 0.0f, "a still wind blows nothing");
    m3World_GetWind(NULL, &direction, &speed, NULL, NULL);
    CHECK(speed == 0.0f && direction.x == 0.0f && m3World_GetWindDrag(NULL) == 0.0f,
          "a null world reads zeros");
    m3DestroyWorld(world);
}

static void TestSetterRefuses(void)
{
    m3World* world = Calm();
    m3World_SetWindDrag(world, 0.5f);
    uint64_t before = Misuse(world);
    m3World_SetWindDrag(world, -1.0f);
    m3World_SetWindDrag(world, NAN);
    m3World_SetWindDrag(world, INFINITY);
    m3World_SetWindDrag(world, 2.0e4f);
    CHECK(Misuse(world) == before + 4 && m3World_GetWindDrag(world) == 0.5f,
          "a negative, NaN, infinite or too large drag is refused and changes nothing");
    m3World_SetWindDrag(world, 1.0e4f);
    CHECK(m3World_GetWindDrag(world) == 1.0e4f && Misuse(world) == before + 4,
          "a drag at its bound is taken");
    m3World_SetWindDrag(NULL, 1.0f);
    m3DestroyWorld(world);
}

static void TestRollbackAndReplay(void)
{
    uint8_t* tape = (uint8_t*)malloc(TAPE_BYTES);
    m3World* world = Calm();
    CHECK(tape != NULL && StartJournal(world, tape, TAPE_BYTES), "the journal starts");
    if (tape == NULL)
    {
        m3DestroyWorld(world);
        return;
    }
    (void)Box(world, 0.0, 1.0f);
    (void)Box(world, 3.0, 4.0f);
    m3World_SetWind(world, kEast, 4.0f, 1.0f, 0.4f);
    m3World_SetWindDrag(world, 0.7f);
    StepFor(world, 20);
    int64_t size = m3World_GetSnapshotSize(world);
    uint8_t* snap = (uint8_t*)malloc((size_t)size);
    CHECK(snap != NULL && Snapshot(world, snap, size) == size, "snapshot taken");
    StepFor(world, 30);
    int64_t bytes = StopJournal(world);
    uint64_t hash = m3World_Hash(world);
    m3World* again = Calm();
    CHECK(ReplayJournal(again, tape, bytes) && m3World_Hash(again) == hash,
          "the tape replays onto the same hash");
    m3DestroyWorld(again);
    if (snap != NULL)
    {
        CHECK(Restore(world, snap, size), "the snapshot restores");
        StepFor(world, 30);
        CHECK(m3World_Hash(world) == hash, "and continues as the original");
        free(snap);
    }
    free(tape);
    m3DestroyWorld(world);
}

static void TestRestoreHoldsTheBound(void)
{
    m3World* world = Calm();
    m3World_SetWindDrag(world, 0.5f);
    int64_t size = m3World_GetSnapshotSize(world);
    uint8_t* clean = (uint8_t*)malloc((size_t)size);
    uint8_t* edited = (uint8_t*)malloc((size_t)size);
    CHECK(clean != NULL && edited != NULL && Snapshot(world, clean, size) == size,
          "snapshot taken");
    const struct
    {
        const char* name;
        float value;
        bool refused;
    } cases[] = {
        {"a drag at 1e4 restores", 1.0e4f, false},
        {"one past it is refused", nextafterf(1.0e4f, 2.0e4f), true},
        {"a negative drag is refused", -0.5f, true},
    };
    for (size_t c = 0; clean != NULL && edited != NULL && c < sizeof(cases) / sizeof(cases[0]); ++c)
    {
        memcpy(edited, clean, (size_t)size);
        memcpy(edited + M3_SNAPSHOT_HEADER_BYTES + m3StateFieldAt(world, F(windDrag)),
               &cases[c].value, sizeof(float));
        m3Result result = m3World_Restore(world, edited, size);
        CHECK(result == (cases[c].refused ? m3_errorFormat : m3_success), cases[c].name);
        CHECK(Restore(world, clean, size) && m3World_GetWindDrag(world) == 0.5f,
              "the clean snapshot restores the world");
    }
    free(edited);
    free(clean);
    m3DestroyWorld(world);
}

int main(void)
{
    TestNoDragChangesNothing();
    TestLightBoxesDriftSooner();
    TestSleepersStayAsleep();
    TestReadsBack();
    TestSetterRefuses();
    TestRollbackAndReplay();
    TestRestoreHoldsTheBound();
    if (s_failures == 0)
    {
        printf("test_wind: all checks passed\n");
    }
    return s_failures == 0 ? 0 : 1;
}
