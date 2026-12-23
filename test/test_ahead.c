// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Contacts of bodies that are still apart (contact_ahead.c): what falls or
// runs past an edge is not touched by it, what meets one is turned as by the
// true touch, and nothing gets through the ground for it.

#include "helpers.h"
#include "test_harness.h"
#include "world_internal.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static const float s_dt = 1.0f / 60.0f;

// A world for a few bodies, quick to make.
static m3World* SmallWorld(int32_t bodies)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = bodies;
    def.shapeCapacity = bodies;
    return NewWorld(&def);
}

typedef enum Ground
{
    GROUND_BOX,
    GROUND_VOXELS,
    GROUND_MESH,
    GROUND_FIELD,
    GROUND_COUNT
} Ground;

typedef enum Faller
{
    FALLER_BALL,
    FALLER_CAPSULE_ACROSS,
    FALLER_CAPSULE_UPRIGHT,
    FALLER_CRATE,
    FALLER_COUNT
} Faller;

// Level ground at y = 0 from x = -8 to its edge at x = 0.
static void AddGroundWithEdge(m3World* world, m3BodyId body, Ground ground)
{
    m3ShapeDef sd = m3DefaultShapeDef();
    if (ground == GROUND_BOX)
    {
        sd.localPosition = (m3Vec3){-4.0f, -2.0f, 0.0f};
        NewBoxShape(world, body, &sd, (m3Vec3){4.0f, 2.0f, 4.0f});
    }
    else if (ground == GROUND_VOXELS)
    {
        static uint8_t cells[4096];
        memset(cells, 1, sizeof(cells));
        sd.localPosition = (m3Vec3){-8.0f, -8.0f, -4.0f};
        NewVoxelChunkShape(world, body, &sd, cells, NULL, 0.5f);
    }
    else if (ground == GROUND_MESH)
    {
        const m3Vec3 corners[4] = {
            {-8.0f, 0.0f, -4.0f}, {-8.0f, 0.0f, 4.0f}, {0.0f, 0.0f, 4.0f}, {0.0f, 0.0f, -4.0f}};
        const uint16_t indices[6] = {0, 1, 2, 0, 2, 3};
        NewMeshShape(world, body, &sd, corners, 4, indices, 2);
    }
    else
    {
        static const float heights[17 * 17];
        sd.localPosition = (m3Vec3){-8.0f, 0.0f, -4.0f};
        NewHeightFieldShape(world, body, &sd, heights, 17, 17, 0.5f);
    }
}

// Lets a body of 15 cm fall at the given speed past the edge, gap beside it,
// until it is well below, and returns how fast it goes aside and turns then,
// in m/s and rad/s together.
static float FallPast(Ground ground, Faller faller, float gap, float speed, float height)
{
    const float r = 0.15f;
    const float half = 0.1f;
    m3World* world = SmallWorld(4);
    m3BodyDef bd = m3DefaultBodyDef();
    AddGroundWithEdge(world, NewBody(world, &bd), ground);
    float reach = faller == FALLER_CAPSULE_ACROSS ? r + half : r;
    float low = faller == FALLER_CAPSULE_UPRIGHT ? r + half : r;
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){(double)(reach + gap), (double)(low + height), 0.0};
    bd.linearVelocity = (m3Vec3){0.0f, -speed, 0.0f};
    m3BodyId body = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3Vec3 end =
        faller == FALLER_CAPSULE_ACROSS ? (m3Vec3){half, 0.0f, 0.0f} : (m3Vec3){0.0f, half, 0.0f};
    m3Sphere ball = {{0.0f, 0.0f, 0.0f}, r};
    m3Capsule capsule = {{-end.x, -end.y, -end.z}, end, r};
    if (faller == FALLER_BALL)
    {
        NewSphereShape(world, body, &sd, &ball);
    }
    else if (faller == FALLER_CRATE)
    {
        NewBoxShape(world, body, &sd, (m3Vec3){r, r, r});
    }
    else
    {
        NewCapsuleShape(world, body, &sd, &capsule);
    }
    for (int32_t i = 0; i < 90 && m3Body_GetPosition(world, body).y > -0.4; ++i)
    {
        (void)m3World_Step(world, s_dt, 4);
    }
    m3Vec3 v = m3Body_GetLinearVelocity(world, body);
    m3Vec3 w = m3Body_GetAngularVelocity(world, body);
    m3DestroyWorld(world);
    return fabsf(v.x) + fabsf(v.z) + m3Length3(w);
}

// A body that falls past an edge with some millimeters to spare is not
// touched by it, wherever its steps end. One that hits it by as much is, if
// it is slow enough for a step to end there.
static void TestFallsPastAnEdge(void)
{
    for (int32_t ground = 0; ground < GROUND_COUNT; ++ground)
    {
        for (int32_t faller = 0; faller < FALLER_COUNT; ++faller)
        {
            float touched = 0.0f;
            float missed = 1000.0f;
            for (int32_t i = 0; i < 40; ++i)
            {
                float gap = 0.001f + 0.0002f * (float)i;
                float speed = 1.0f + 0.27f * (float)i;
                float height = 0.05f + 0.013f * (float)i;
                touched =
                    m3MaxF(touched, FallPast((Ground)ground, (Faller)faller, gap, speed, height));
                missed = m3MinF(missed, FallPast((Ground)ground, (Faller)faller, -gap - 0.004f,
                                                 0.25f * speed, height));
            }
            CHECK(touched < 1.0e-3f, "what passes an edge is not touched by it");
            CHECK(missed > 0.01f, "what hits it is");
        }
    }
}

// A ball without friction that runs against a step of 5.5 mm goes up it as it
// must: the step takes the part of its speed that runs against its edge, and
// what it throws up is that part of the speed along the edge's plane.
static void TestBallGoesUpAStep(void)
{
    const float r = 0.2f;
    const float step = 0.0055f;
    for (int32_t i = 0; i < 60; ++i)
    {
        float speed = 3.0f + 0.1f * (float)i;
        m3World* world = SmallWorld(4);
        m3BodyDef bd = m3DefaultBodyDef();
        m3BodyId floor = NewBody(world, &bd);
        m3ShapeDef sd = m3DefaultShapeDef();
        sd.localPosition = (m3Vec3){0.0f, -0.5f, 0.0f};
        NewBoxShape(world, floor, &sd, (m3Vec3){20.0f, 0.5f, 5.0f});
        sd.localPosition = (m3Vec3){10.0f, step - 0.5f, 0.0f};
        NewBoxShape(world, floor, &sd, (m3Vec3){10.0f, 0.5f, 5.0f});
        bd.type = m3_dynamicBody;
        bd.position = (m3Pos3){-1.0 - 0.017 * i, (double)r, 0.0};
        bd.linearVelocity = (m3Vec3){speed, 0.0f, 0.0f};
        m3BodyId body = NewBody(world, &bd);
        sd = m3DefaultShapeDef();
        sd.friction = 0.0f;
        m3Sphere ball = {{0.0f, 0.0f, 0.0f}, r};
        NewSphereShape(world, body, &sd, &ball);
        float top = 0.0f;
        for (int32_t k = 0; k < 120; ++k)
        {
            (void)m3World_Step(world, s_dt, 4);
            top = m3MaxF(top, (float)m3Body_GetPosition(world, body).y - r - step);
        }
        // At the touch the edge's plane has the slope of the ball's arc at
        // the step's height: sine squared is hit.
        float level = 1.0f - step / r;
        float hit = 1.0f - level * level;
        float rise = hit * level * level * speed * speed / (2.0f * 9.81f);
        CHECK(top <= 1.5f * rise + 0.003f, "a step throws a ball no higher than it can");
        CHECK(m3Body_GetLinearVelocity(world, body).x > (1.0f - 2.0f * hit) * speed - 0.05f,
              "and takes no more of its speed");
        m3DestroyWorld(world);
    }
}

// Balls that run over the corner of four tiles whose tops differ by some
// millimeters: 6 of 141 that hopped among 40,000. By the time such a ball meets
// a tile's edge it has left the tile that carries it now, and that tile still
// tells that the edge is level.
static void TestFastBallsOverLevelTiles(void)
{
    static const struct
    {
        float tops[4];
        float radius;
        m3Vec3 velocity;
        m3Vec3 from;
    } balls[6] = {
        {{0.00269493088f, 0.00071266439f, 0.00233350205f, 0.00190272217f},
         0.0782069515f,
         {-7.2209874f, 0.0f, -3.53723785f},
         {0.747632374f, 0.0f, 0.31391511f}},
        {{0.00151334063f, 0.000417046773f, 0.00124095136f, 0.00181420334f},
         0.0812358204f,
         {5.6547294f, 0.0f, 5.15721065f},
         {-0.733436853f, 0.0f, -0.714995536f}},
        {{0.00306480331f, 0.0010727942f, 0.00108225993f, 0.00311244256f},
         0.149104572f,
         {6.43207668f, 0.0f, 6.5267636f},
         {-0.287316618f, 0.0f, -0.376916355f}},
        {{0.001999486f, 0.000298453437f, 0.00136985071f, 0.00253712106f},
         0.0997373366f,
         {4.44584437f, 0.0f, 7.73252224f},
         {-0.311187566f, 0.0f, -0.454764364f}},
        {{0.00142133248f, 0.00185946818f, 0.00190612231f, 0.00106310041f},
         0.0726600912f,
         {-7.46513108f, 0.0f, 5.47943124f},
         {0.713950112f, 0.0f, -0.558375451f}},
        {{0.00199785805f, 0.00184174872f, 8.87220958e-05f, 0.00154214853f},
         0.573323649f,
         {-7.50655727f, 0.0f, -6.49015068f},
         {0.542252682f, 0.0f, 0.587776744f}},
    };
    for (int32_t i = 0; i < 6; ++i)
    {
        m3World* world = SmallWorld(6);
        m3BodyDef bd = m3DefaultBodyDef();
        m3BodyId floor = NewBody(world, &bd);
        m3ShapeDef sd = m3DefaultShapeDef();
        float highest = 0.0f;
        for (int32_t k = 0; k < 4; ++k)
        {
            sd.localPosition = (m3Vec3){k % 2 == 0 ? -4.0f : 4.0f, balls[i].tops[k] - 0.5f,
                                        k / 2 == 0 ? -4.0f : 4.0f};
            NewBoxShape(world, floor, &sd, (m3Vec3){4.0f, 0.5f, 4.0f});
            highest = m3MaxF(highest, balls[i].tops[k]);
        }
        m3Vec3 from = balls[i].from;
        int32_t under = (from.x > 0.0f ? 1 : 0) + (from.z > 0.0f ? 2 : 0);
        bd.type = m3_dynamicBody;
        float up = balls[i].tops[under] + balls[i].radius;
        bd.position = (m3Pos3){(double)from.x, (double)up, (double)from.z};
        bd.linearVelocity = balls[i].velocity;
        m3BodyId body = NewBody(world, &bd);
        sd = m3DefaultShapeDef();
        sd.friction = 0.0f;
        m3Sphere ball = {{0.0f, 0.0f, 0.0f}, balls[i].radius};
        NewSphereShape(world, body, &sd, &ball);
        float hop = 0.0f;
        for (int32_t k = 0; k < 30; ++k)
        {
            (void)m3World_Step(world, s_dt, 4);
            float bottom = (float)m3Body_GetPosition(world, body).y - balls[i].radius;
            hop = m3MaxF(hop, bottom - highest);
        }
        CHECK(hop < 0.003f, "a ball does not hop over level tiles");
        m3DestroyWorld(world);
    }
}

// How deep a ball of 20 cm gets that comes down on a floor of one box, or of two
// that meet at x = 0.
static float LandingDepth(int32_t boxes, float before, float height, float speed, float fall)
{
    m3World* world = SmallWorld(4);
    m3BodyDef bd = m3DefaultBodyDef();
    m3BodyId floor = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    for (int32_t k = 0; k < boxes; ++k)
    {
        float half = boxes == 1 ? 10.0f : 5.0f;
        sd.localPosition = (m3Vec3){boxes == 1 ? 0.0f : 10.0f * (float)k - 5.0f, -0.5f, 0.0f};
        NewBoxShape(world, floor, &sd, (m3Vec3){half, 0.5f, 5.0f});
    }
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){-(double)before, 0.2 + (double)height, 0.0};
    bd.linearVelocity = (m3Vec3){speed, -fall, 0.0f};
    m3BodyId body = NewBody(world, &bd);
    sd = m3DefaultShapeDef();
    sd.friction = 0.0f; // a ball that spins lies deeper by itself
    m3Sphere ball = {{0.0f, 0.0f, 0.0f}, 0.2f};
    NewSphereShape(world, body, &sd, &ball);
    float deepest = 0.0f;
    for (int32_t k = 0; k < 10; ++k)
    {
        (void)m3World_Step(world, s_dt, 4);
        deepest = m3MaxF(deepest, 0.2f - (float)m3Body_GetPosition(world, body).y);
    }
    m3DestroyWorld(world);
    return deepest;
}

// Balls that come down just before the line of two level tiles and are past it
// when they land. The next tile's edge is set aside for the tile under them now,
// or is too far away to have a contact: the one under them holds them still.
static void TestBallsLandAcrossALevelLine(void)
{
    CHECK(LandingDepth(2, 0.02f, 0.015f, 8.0f, 2.0f) < 0.002f, "a fast ball does not sink");
    CHECK(LandingDepth(2, 0.0195f, 0.01f, 5.0f, 1.0f) < 0.002f, "nor does a slower one");
    for (int32_t i = 0; i < 200; ++i)
    {
        float before = 0.0011f * (float)(i % 71);
        float height = 0.001f * (float)(i % 29);
        float speed = 3.0f + 0.5f * (float)(i % 17);
        float fall = 0.25f * (float)(i % 11);
        float over = LandingDepth(2, before, height, speed, fall) -
                     LandingDepth(1, before, height, speed, fall);
        CHECK(over < 0.002f, "a line in the floor lets no ball sink deeper");
    }
}

// Small thin things that fly at the ground at 30 and 100 m/s. A contact left
// out for shapes that pass each other is no pair the host has let through:
// the sweep still holds the thing.
static void TestFastCrumbsStayOnTheGround(void)
{
    enum
    {
        CRUMBS = 200
    };
    static float heights[33 * 33];
    for (int32_t i = 0; i < 33 * 33; ++i)
    {
        heights[i] = (float)((i % 33 * 37) % 200 + (i / 33 * 53) % 300) / 1000.0f;
    }
    for (int32_t coin = 0; coin < 2; ++coin)
    {
        m3World* world = SmallWorld(CRUMBS + 1);
        m3BodyDef bd = m3DefaultBodyDef();
        m3ShapeDef sd = m3DefaultShapeDef();
        NewHeightFieldShape(world, NewBody(world, &bd), &sd, heights, 33, 33, 1.0f);
        m3BodyId crumbs[CRUMBS];
        for (int32_t i = 0; i < CRUMBS; ++i)
        {
            float a = 2.4f * (float)i;
            float speed = i % 2 == 0 ? 30.0f : 100.0f;
            bd = m3DefaultBodyDef();
            bd.type = m3_dynamicBody;
            bd.position = (m3Pos3){9.0 + 0.71 * (i % 20), 2.0 + 0.013 * i, 9.0 + 1.37 * (i / 20)};
            bd.linearVelocity = (m3Vec3){0.5f * speed * cosf(a), -speed, 0.5f * speed * sinf(a)};
            bd.angularVelocity = (m3Vec3){10.0f * cosf(3.0f * a), 0.0f, 10.0f * sinf(5.0f * a)};
            crumbs[i] = NewBody(world, &bd);
            m3ShapeDef thin = m3DefaultShapeDef();
            thin.categoryBits = 2;
            thin.maskBits = 1;
            m3Cylinder disc = {{0.0f, -0.002f, 0.0f}, {0.0f, 0.002f, 0.0f}, 0.02f};
            if (coin != 0)
            {
                NewCylinderShape(world, crumbs[i], &thin, &disc, 12);
            }
            else
            {
                NewBoxShape(world, crumbs[i], &thin, (m3Vec3){0.02f, 0.01f, 0.014f});
            }
        }
        for (int32_t k = 0; k < 60; ++k)
        {
            (void)m3World_Step(world, s_dt, 4);
        }
        int32_t lost = 0;
        for (int32_t i = 0; i < CRUMBS; ++i)
        {
            m3Pos3 p = m3Body_GetPosition(world, crumbs[i]);
            bool over = p.x > 1.0 && p.x < 31.0 && p.z > 1.0 && p.z < 31.0;
            lost += over && p.y < -0.05 ? 1 : 0;
        }
        CHECK(lost == 0, "nothing gets through the ground");
        m3DestroyWorld(world);
    }
}

int main(void)
{
    TestFallsPastAnEdge();
    TestBallGoesUpAStep();
    TestFastBallsOverLevelTiles();
    TestBallsLandAcrossALevelLine();
    TestFastCrumbsStayOnTheGround();
    if (s_failures == 0)
    {
        printf("test_ahead: all checks passed\n");
    }
    return s_failures == 0 ? 0 : 1;
}
