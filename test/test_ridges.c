// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The look ahead of a pair (contact_ahead.c): setting a contact aside may
// leave no point of a body deeper after the step than keeping it would. A body
// that comes down on ridges is held at both ends, a slow one does not sink
// into a ridge that is nearly level with where it lies, and a fast one still
// rolls over such ridges and keeps its speed.

#include "helpers.h"
#include "test_harness.h"
#include "world_internal.h"

#include <float.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>

enum
{
    SAMPLES = 25
};

static float Between(uint32_t* state, float low, float high)
{
    *state = *state * 1664525u + 1013904223u;
    return low + (high - low) * ((float)(*state >> 8) / 16777216.0f);
}

static void StepOnce(m3World* world)
{
    CHECK(m3World_Step(world, 1.0f / 60.0f, 4) == m3_success, "a step");
}

// Two ridges along x, 10 cm long and 60 cm from one to the other, each a
// little to one side of the middle.
static void NewTwoRidges(m3World* world, const float aside[2])
{
    m3Vec3 vertices[12];
    uint16_t indices[24];
    for (int32_t i = 0; i < 12; ++i)
    {
        int32_t ridge = i / 6;
        int32_t across = i % 6 / 2 - 1; // the foot, the top, the other foot
        vertices[i] = (m3Vec3){(ridge == 0 ? -0.3f : 0.3f) + (i % 2 == 0 ? -0.05f : 0.05f),
                               across == 0 ? 0.0f : -0.05f, aside[ridge] - 0.03f * (float)across};
    }
    for (int32_t i = 0; i < 24; ++i)
    {
        const int32_t strip[6] = {0, 1, 2, 1, 3, 2};
        indices[i] = (uint16_t)(6 * (i / 12) + 2 * (i / 6 % 2) + strip[i % 6]);
    }
    m3BodyDef bd = m3DefaultBodyDef();
    m3ShapeDef sd = m3DefaultShapeDef();
    NewMeshShape(world, NewBody(world, &bd), &sd, vertices, 12, indices, 8);
}

// How far the top of a ridge is from a capsule's axis, both nearly along x.
static float ToAxis(m3World* world, m3BodyId body, float x, float z)
{
    m3Pos3 at = m3Body_GetPosition(world, body);
    m3Vec3 axis = m3Body_GetWorldVector(world, body, (m3Vec3){1.0f, 0.0f, 0.0f});
    float least = FLT_MAX;
    for (int32_t k = 0; k <= 20; ++k)
    {
        m3Vec3 off = {x + 0.005f * (float)(k - 10) - (float)at.x, -(float)at.y, z - (float)at.z};
        m3Vec3 beside = m3Sub3(off, m3MulSV3(m3Dot3(off, axis), axis));
        least = m3MinF(least, m3Length3(beside));
    }
    return least;
}

// A capsule comes down level on both ridges and turns a little. It meets them
// in directions that differ, and where one end is held the other goes on.
static void TestBothEndsHeld(void)
{
    uint32_t state = 1;
    float deepest = 0.0f;
    for (int32_t i = 0; i < 1000; ++i)
    {
        m3WorldDef def = m3DefaultWorldDef();
        def.bodyCapacity = 2;
        def.shapeCapacity = 2;
        m3World* world = NewWorld(&def);
        float aside[2] = {Between(&state, -0.015f, 0.015f), Between(&state, -0.015f, 0.015f)};
        NewTwoRidges(world, aside);
        m3BodyDef bd = m3DefaultBodyDef();
        m3ShapeDef sd = m3DefaultShapeDef();
        bd.type = m3_dynamicBody;
        bd.position = (m3Pos3){0.0, (double)Between(&state, 0.1f, 0.115f), 0.0};
        bd.linearVelocity =
            (m3Vec3){Between(&state, -0.3f, 0.3f), -0.5f, Between(&state, -0.3f, 0.3f)};
        bd.angularVelocity =
            (m3Vec3){0.0f, Between(&state, -1.0f, 1.0f), Between(&state, -0.5f, 0.5f)};
        m3BodyId body = NewBody(world, &bd);
        m3Capsule capsule = {{-0.4f, 0.0f, 0.0f}, {0.4f, 0.0f, 0.0f}, 0.1f};
        NewCapsuleShape(world, body, &sd, &capsule);
        for (int32_t step = 0; step < 3; ++step)
        {
            StepOnce(world);
            deepest = m3MaxF(deepest, 0.1f - ToAxis(world, body, -0.3f, aside[0]));
            deepest = m3MaxF(deepest, 0.1f - ToAxis(world, body, 0.3f, aside[1]));
        }
        m3DestroyWorld(world);
    }
    if (deepest >= 0.002f)
    {
        (void)printf("an end is %.1f mm deep\n", (double)(1000.0f * deepest));
    }
    CHECK(deepest < 0.002f, "a capsule on two ridges is held at both ends");
}

// A slow ball falls between the ridges of one field, 2.5 mm high. One contact
// is with a slope beside it, one with the ridge ahead, which is nearly level
// with it (contact_seams.c), and the ball may not sink into that one.
static void TestSlowBallOnLowRidge(void)
{
    static float heights[SAMPLES * SAMPLES];
    for (int32_t i = 0; i < SAMPLES * SAMPLES; ++i)
    {
        heights[i] = i % SAMPLES % 2 == 0 ? 0.0f : 0.0025f;
    }
    float deepest = 0.0f;
    for (int32_t i = 0; i < 20; ++i)
    {
        m3WorldDef def = m3DefaultWorldDef();
        def.bodyCapacity = 2;
        def.shapeCapacity = 2;
        m3World* world = NewWorld(&def);
        m3BodyDef bd = m3DefaultBodyDef();
        m3ShapeDef sd = m3DefaultShapeDef();
        NewHeightFieldMeshShape(world, NewBody(world, &bd), &sd, heights, SAMPLES, SAMPLES, 0.01f);
        bd.type = m3_dynamicBody;
        bd.position = (m3Pos3){0.0814 + 0.0004 * i, 0.0343, 0.08};
        bd.linearVelocity = (m3Vec3){0.31f, -0.33f, 0.0f};
        m3BodyId ball = NewBody(world, &bd);
        m3Sphere round = {{0.0f, 0.0f, 0.0f}, 0.03f};
        NewSphereShape(world, ball, &sd, &round);
        StepOnce(world);
        m3Pos3 at = m3Body_GetPosition(world, ball);
        for (int32_t k = 1; k < SAMPLES; k += 2)
        {
            float dx = (float)at.x - 0.01f * (float)k;
            float dy = (float)at.y - 0.0025f;
            deepest = m3MaxF(deepest, 0.03f - sqrtf(dx * dx + dy * dy));
        }
        m3DestroyWorld(world);
    }
    if (deepest >= 0.0015f)
    {
        (void)printf("the ball is %.1f mm deep\n", (double)(1000.0f * deepest));
    }
    CHECK(deepest < 0.0015f, "a slow ball does not sink into a low ridge");
}

// The other side of it: balls at 4 to 6 m/s roll 8 m over a mesh with bumps of
// 2 cm on cells of 50 cm. Holding every edge they pass would brake them and
// throw them up.
static void TestFastBallsKeepRolling(void)
{
    static float heights[SAMPLES * SAMPLES];
    enum
    {
        BALLS = 80
    };
    uint32_t state = 7;
    double kept = 0.0;
    double highest = 0.0;
    for (int32_t i = 0; i < BALLS; ++i)
    {
        for (int32_t k = 0; k < SAMPLES * SAMPLES; ++k)
        {
            heights[k] = Between(&state, 0.0f, 0.02f);
        }
        m3WorldDef def = m3DefaultWorldDef();
        def.bodyCapacity = 2;
        def.shapeCapacity = 2;
        m3World* world = NewWorld(&def);
        m3BodyDef bd = m3DefaultBodyDef();
        m3ShapeDef sd = m3DefaultShapeDef();
        NewHeightFieldMeshShape(world, NewBody(world, &bd), &sd, heights, SAMPLES, SAMPLES, 0.5f);
        float radius = Between(&state, 0.1f, 0.4f);
        float speed = Between(&state, 4.0f, 6.0f);
        bd.type = m3_dynamicBody;
        bd.position = (m3Pos3){1.0, (double)radius + 0.02, (double)Between(&state, 4.0f, 8.0f)};
        bd.linearVelocity = (m3Vec3){speed, 0.0f, 0.0f};
        bd.angularVelocity = (m3Vec3){0.0f, 0.0f, -speed / radius};
        m3BodyId ball = NewBody(world, &bd);
        m3Sphere round = {{0.0f, 0.0f, 0.0f}, radius};
        NewSphereShape(world, ball, &sd, &round);
        for (int32_t step = 0; step < 300 && m3Body_GetPosition(world, ball).x < 9.0; ++step)
        {
            StepOnce(world);
            highest = fmax(highest, m3Body_GetPosition(world, ball).y - (double)radius);
        }
        kept += (double)(m3Body_GetLinearVelocity(world, ball).x / speed) / BALLS;
        m3DestroyWorld(world);
    }
    if (kept < 0.93 || highest > 0.08)
    {
        (void)printf("they keep %.3f of their speed and go %.1f cm up\n", kept, 100.0 * highest);
    }
    CHECK(kept >= 0.93, "balls keep their speed over low bumps");
    CHECK(highest <= 0.08, "and are not thrown up");
}

int main(void)
{
    TestBothEndsHeld();
    TestSlowBallOnLowRidge();
    TestFastBallsKeepRolling();
    if (s_failures == 0)
    {
        (void)printf("test_ridges: all checks passed\n");
    }
    return s_failures;
}
