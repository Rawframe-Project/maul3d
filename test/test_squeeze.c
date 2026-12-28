// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// A heavy ball falls on a light body that lies on the ground: the ground has to stop both.

#include "helpers.h"
#include "test_harness.h"

#include "maul3d/maul3d.h"

#include <math.h>

static const float s_ball = 0.4f; // its radius

typedef enum Light
{
    k_slab, // 1 m x 10 cm x 60 cm, 60 kg
    k_rod,  // 1 m long, 10 cm thick, 8 kg
    k_cube, // 10 cm, 1 kg
} Light;

typedef struct Blow
{
    const char* what;
    Light light;
    float x; // where the ball comes down, from the middle
    float z;
    float speed;
    float mass;
    float friction;
    float deep;   // how far a corner may come into the ground within twelve steps
    float thrown; // how fast the light body may go
    float turns;  // the ground turns about z, in rad/s
} Blow;

// The deepest corner under the ground, which is at zero.
static float DepthOf(const m3World* world, m3BodyId body, Light light)
{
    static const m3Vec3 halves[] = {{0.5f, 0.05f, 0.3f}, {0.5f, 0.0f, 0.0f}, {0.05f, 0.05f, 0.05f}};
    m3Transform xf = m3Body_GetTransform(world, body);
    m3Vec3 half = halves[light];
    float deepest = 0.0f;
    for (int32_t c = 0; c < 8; ++c)
    {
        m3Vec3 r = m3RotateVec3(xf.q, (m3Vec3){(c & 1) != 0 ? half.x : -half.x,
                                               (c & 2) != 0 ? half.y : -half.y,
                                               (c & 4) != 0 ? half.z : -half.z});
        float low = (float)xf.p.y + r.y - (light == k_rod ? 0.05f : 0.0f);
        deepest = fmaxf(deepest, -low);
    }
    return deepest;
}

static m3BodyId MakeLight(m3World* world, Light light, float friction)
{
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){0.0, 0.05, 0.0};
    m3BodyId body = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.density = 1000.0f;
    sd.friction = friction;
    if (light == k_rod)
    {
        const m3Capsule rod = {{-0.5f, 0.0f, 0.0f}, {0.5f, 0.0f, 0.0f}, 0.05f};
        NewCapsuleShape(world, body, &sd, &rod);
    }
    else
    {
        const m3Vec3 slab = {0.5f, 0.05f, 0.3f};
        const m3Vec3 cube = {0.05f, 0.05f, 0.05f};
        NewBoxShape(world, body, &sd, light == k_slab ? slab : cube);
    }
    return body;
}

// Steps, goes back and steps again: both times to the same bits.
static void StepTwice(m3World* world)
{
    static uint8_t saved[1 << 20];
    int64_t size = Snapshot(world, saved, (int64_t)sizeof(saved));
    CHECK(size > 0, "the world is saved");
    (void)m3World_Step(world, 1.0f / 60.0f, 4);
    uint64_t hash = m3World_Hash(world);
    CHECK(Restore(world, saved, size), "a blow is taken back");
    (void)m3World_Step(world, 1.0f / 60.0f, 4);
    CHECK(m3World_Hash(world) == hash, "and lands again to the same bits");
}

// The blow comes at a part of the step.
static void Strike(const Blow* blow, float part)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.gravity = (m3Vec3){0.0f, -10.0f, 0.0f};
    def.bodyCapacity = 4;
    def.shapeCapacity = 4;
    def.pairCapacity = 16;
    m3World* world = NewWorld(&def);
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = blow->turns != 0.0f ? m3_kinematicBody : m3_staticBody;
    bd.position = (m3Pos3){0.0, -1.0, 0.0};
    m3ShapeDef sd = m3DefaultShapeDef();
    bd.angularVelocity = (m3Vec3){0.0f, 0.0f, blow->turns};
    NewBoxShape(world, NewBody(world, &bd), &sd, (m3Vec3){5.0f, 1.0f, 5.0f});
    bd.angularVelocity = (m3Vec3){0.0f, 0.0f, 0.0f};
    m3BodyId body = MakeLight(world, blow->light, blow->friction);
    for (int32_t i = 0; i < (blow->turns != 0.0f ? 10 : 20); ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    m3Pos3 lies = m3Body_GetPosition(world, body);
    bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    float high = 0.05f + s_ball + blow->speed * part / 60.0f;
    bd.position =
        (m3Pos3){lies.x + (double)blow->x, lies.y + (double)high, lies.z + (double)blow->z};
    bd.linearVelocity = (m3Vec3){0.0f, -blow->speed, 0.0f};
    m3BodyId ball = NewBody(world, &bd);
    const m3Sphere sphere = {{0.0f, 0.0f, 0.0f}, s_ball};
    sd.density = blow->mass / (4.18879f * s_ball * s_ball * s_ball);
    NewSphereShape(world, ball, &sd, &sphere);
    float deep = 0.0f;
    float thrown = 0.0f;
    for (int32_t i = 0; i < 12; ++i)
    {
        StepTwice(world);
        deep = fmaxf(deep, DepthOf(world, body, blow->light));
        thrown = fmaxf(thrown, m3Length3(m3Body_GetLinearVelocity(world, body)));
    }
    CHECK(deep < blow->deep, blow->what);
    CHECK(thrown < blow->thrown, blow->what);
    m3DestroyWorld(world);
}

// A slab has a stack of boxes on one end, and a fast ball comes down on the other. It goes
// into the slab within a step and lies on the ground, which stops it. The stack stays.
static void StrikeBesideAStack(float part)
{
    enum
    {
        BOXES = 5
    };
    m3WorldDef def = m3DefaultWorldDef();
    def.gravity = (m3Vec3){0.0f, -10.0f, 0.0f};
    def.bodyCapacity = BOXES + 3;
    def.shapeCapacity = BOXES + 3;
    m3World* world = NewWorld(&def);
    m3BodyDef bd = m3DefaultBodyDef();
    bd.position = (m3Pos3){0.0, -1.0, 0.0};
    m3ShapeDef sd = m3DefaultShapeDef();
    NewBoxShape(world, NewBody(world, &bd), &sd, (m3Vec3){5.0f, 1.0f, 5.0f});
    (void)MakeLight(world, k_slab, 0.6f);
    bd.type = m3_dynamicBody;
    sd.density = 1000.0f;
    m3BodyId top = {0};
    for (int32_t i = 0; i < BOXES; ++i)
    {
        bd.position = (m3Pos3){-0.35, 0.2 + 0.2 * (double)i, 0.0};
        top = NewBody(world, &bd);
        NewBoxShape(world, top, &sd, (m3Vec3){0.1f, 0.1f, 0.1f});
    }
    for (int32_t i = 0; i < 60; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    double stood = m3Body_GetPosition(world, top).y;
    bd.position = (m3Pos3){0.35, 0.1 + (double)(s_ball + 30.0f * part / 60.0f), 0.0};
    bd.linearVelocity = (m3Vec3){0.0f, -30.0f, 0.0f};
    const m3Sphere sphere = {{0.0f, 0.0f, 0.0f}, s_ball};
    sd.density = 2000.0f;
    NewSphereShape(world, NewBody(world, &bd), &sd, &sphere);
    for (int32_t i = 0; i < 30; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(m3Body_GetPosition(world, top).y > stood - 0.1, "a stack beside the blow stays");
    m3DestroyWorld(world);
}

// A slab lands on a square of cubes, side of them in each row, and is so many times as
// heavy as one. It comes at a part of the step. How far it leans at the most, as the sine.
static float LeanOf(int32_t side, float ratio, float part)
{
    const float pitch = 0.3f;
    float half = 0.5f * pitch * (float)side;
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = side * side + 2;
    def.shapeCapacity = side * side + 2;
    def.pairCapacity = 8 * side * side;
    m3World* world = NewWorld(&def);
    m3ShapeDef sd = m3DefaultShapeDef();
    const m3Plane ground = {{0.0f, 1.0f, 0.0f}, 0.0f};
    m3BodyDef bd = m3DefaultBodyDef();
    NewPlaneShape(world, NewBody(world, &bd), &sd, &ground);
    bd.type = m3_dynamicBody;
    sd.density = 1000.0f;
    for (int32_t i = 0; i < side * side; ++i)
    {
        float x = pitch * ((float)(i % side) + 0.5f) - half;
        float z = pitch * ((float)(i / side) + 0.5f) - half;
        bd.position = (m3Pos3){(double)x, 0.1, (double)z};
        NewBoxShape(world, NewBody(world, &bd), &sd, (m3Vec3){0.1f, 0.1f, 0.1f});
    }
    bd.position = (m3Pos3){0.0, 0.4 + 5.0 * (double)part / 60.0, 0.0};
    bd.linearVelocity = (m3Vec3){0.0f, -5.0f, 0.0f};
    m3BodyId slab = NewBody(world, &bd);
    sd.density = ratio * 8.0f / (8.0f * half * 0.2f * half);
    NewBoxShape(world, slab, &sd, (m3Vec3){half, 0.2f, half});
    float lean = 0.0f;
    for (int32_t i = 0; i < 20; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
        m3Vec3 up = m3RotateVec3(m3Body_GetTransform(world, slab).q, (m3Vec3){0.0f, 1.0f, 0.0f});
        lean = fmaxf(lean, sqrtf(up.x * up.x + up.z * up.z));
    }
    m3DestroyWorld(world);
    return lean;
}

int main(void)
{
    static const Blow blows[] = {
        {"on the middle of a slab", k_slab, 0.0f, 0.0f, 30.0f, 536.0f, 0.6f, 0.055f, 10.0f, 0.0f},
        {"on the end of a slab", k_slab, 0.35f, 0.1f, 30.0f, 536.0f, 0.6f, 0.05f, 10.0f, 0.0f},
        {"on the corner of a slab", k_slab, 0.45f, 0.25f, 30.0f, 536.0f, 0.6f, 0.075f, 10.0f, 0.0f},
        {"beside a slab, on its edge", k_slab, 0.7f, 0.0f, 30.0f, 536.0f, 0.6f, 0.05f, 10.0f, 0.0f},
        {"slowly on a slab", k_slab, 0.1f, 0.1f, 3.0f, 536.0f, 0.6f, 0.02f, 10.0f, 0.0f},
        {"on a rod, beside its middle", k_rod, 0.2f, 0.03f, 30.0f, 536.0f, 0.6f, 0.05f, 30.0f,
         0.0f},
        {"beside a slippery rod", k_rod, 0.2f, 0.03f, 30.0f, 536.0f, 0.0f, 0.05f, 60.0f, 0.0f},
        {"on the end of a rod", k_rod, 0.5f, 0.0f, 30.0f, 536.0f, 0.6f, 0.05f, 10.0f, 0.0f},
        {"on a tenth as heavy a cube", k_cube, 0.005f, 0.003f, 10.0f, 10.0f, 0.6f, 0.025f, 10.0f,
         0.0f},
        {"on a hundredth", k_cube, 0.005f, 0.003f, 5.0f, 100.0f, 0.6f, 0.03f, 10.0f, 0.0f},
        {"on a thousandth", k_cube, 0.005f, 0.003f, 5.0f, 1000.0f, 0.6f, 0.045f, 10.0f, 0.0f},
        {"on ground that turns", k_cube, 0.005f, 0.003f, 20.0f, 1000.0f, 0.6f, 9.0f, 25.0f, 3.0f},
    };
    for (size_t b = 0; b < sizeof(blows) / sizeof(blows[0]); ++b)
    {
        for (int32_t p = 0; p < 20; ++p)
        {
            Strike(&blows[b], 0.025f + 0.05f * (float)p);
        }
    }
    for (int32_t p = 0; p < 10; ++p)
    {
        float part = 0.05f + 0.1f * (float)p;
        StrikeBesideAStack(part);
        CHECK(LeanOf(4, 100.0f, part) < 0.06f, "a slab on a few cubes lands level");
    }
    CHECK(LeanOf(8, 1000.0f, 0.6f) < 0.04f, "a slab on many cubes lands level");
    CHECK(LeanOf(24, 10000.0f, 0.6f) < 0.008f, "more cubes than rows, and it lands level");
    if (s_failures == 0)
    {
        printf("test_squeeze: all checks passed\n");
    }
    return s_failures == 0 ? 0 : 1;
}
