// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// A law of crowds. Cubes that lie in a heap have few neighbors; thin bodies have many, and a
// world that loses a contact for want of room lets them sink into each other.

#include "laws.h"

#include <math.h>
#include <stdio.h>

enum
{
    CROWD = 700,
    WIDE = 5, // bodies in a layer, either way
    KINDS = 4
};

static const char* const k_kinds[KINDS] = {"plates", "long boxes", "capsules", "hulls"};

static double Next(uint64_t* state)
{
    *state = *state * 6364136223846793005u + 1442695040888963407u;
    return (double)(*state >> 40) / 16777216.0;
}

typedef enum Ground
{
    g_boxes,
    g_planes, // each pairs with every body, however far it is
    g_mesh    // the floor: its box holds all that lie on it
} Ground;

static const char* const k_grounds[3] = {"boxes", "planes", "a mesh"};

static void LayPlane(m3World* world, m3Pos3 at, m3Vec3 normal, float offset)
{
    m3ShapeDef def = m3DefaultShapeDef();
    const m3Plane plane = {normal, offset};
    m3ShapeId id;
    LawMust(m3CreatePlaneShape(world, LawBody(world, m3_staticBody, at), &def, &plane, &id),
            "a plane");
}

static void LayMesh(m3World* world)
{
    enum
    {
        SIDE = 24
    };
    static m3Vec3 points[(SIDE + 1) * (SIDE + 1)];
    static uint16_t triangles[6 * SIDE * SIDE];
    int32_t n = 0;
    for (int32_t i = 0; i < (SIDE + 1) * (SIDE + 1); ++i)
    {
        int32_t row = i / (SIDE + 1);
        points[i] =
            (m3Vec3){0.25f * (float)(i % (SIDE + 1)) - 3.0f, 0.0f, 0.25f * (float)row - 3.0f};
    }
    for (int32_t i = 0; i < SIDE * SIDE; ++i)
    {
        int32_t a = i / SIDE * (SIDE + 1) + i % SIDE;
        const int32_t corners[6] = {a, a + SIDE + 1, a + 1, a + 1, a + SIDE + 1, a + SIDE + 2};
        for (int32_t k = 0; k < 6; ++k)
        {
            triangles[n++] = (uint16_t)corners[k];
        }
    }
    m3ShapeDef def = m3DefaultShapeDef();
    m3ShapeId id;
    LawMust(m3CreateMeshShape(world, LawBody(world, m3_staticBody, (m3Pos3){0.0, 0.0, 0.0}), &def,
                              points, (SIDE + 1) * (SIDE + 1), triangles, n / 3, &id),
            "a level mesh");
}

static void LaySides(m3World* world, Ground ground)
{
    for (int32_t side = -1; side <= 1; side += 2)
    {
        float into = (float)-side;
        m3Pos3 atX = {3.25 * side, 20.0, 0.0};
        m3Pos3 atZ = {0.0, 20.0, 3.25 * side};
        if (ground == g_planes)
        {
            LayPlane(world, atX, (m3Vec3){into, 0.0f, 0.0f}, 1.0f);
            LayPlane(world, atZ, (m3Vec3){0.0f, 0.0f, into}, 1.0f);
            continue;
        }
        (void)LawBox(world, m3_staticBody, atX, (m3Vec3){1.0f, 20.0f, 4.0f}, 0.6f);
        (void)LawBox(world, m3_staticBody, atZ, (m3Vec3){4.0f, 20.0f, 1.0f}, 0.6f);
    }
}

static m3World* Shaft(Ground ground)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = CROWD + 8;
    def.shapeCapacity = CROWD + 8;
    m3World* world = NULL;
    LawMust(m3CreateWorld(&def, &world), "a shaft");
    if (ground == g_planes)
    {
        LayPlane(world, (m3Pos3){0.0, 0.0, 0.0}, (m3Vec3){0.0f, 1.0f, 0.0f}, 0.0f);
    }
    else if (ground == g_mesh)
    {
        LayMesh(world);
    }
    else
    {
        m3Pos3 under = {0.0, -1.0, 0.0};
        (void)LawBox(world, m3_staticBody, under, (m3Vec3){4.0f, 1.0f, 4.0f}, 0.6f);
    }
    LaySides(world, ground);
    return world;
}

static void Shape(m3World* world, m3BodyId body, int32_t kind, uint64_t* state)
{
    m3ShapeDef def = m3DefaultShapeDef();
    def.density = 1000.0f;
    m3ShapeId id;
    if (kind < 2)
    {
        m3Vec3 half = kind == 0 ? (m3Vec3){0.35f, 0.04f, 0.35f} : (m3Vec3){0.08f, 0.4f, 0.08f};
        LawMust(m3CreateBoxShape(world, body, &def, half, &id), "a thin box");
        return;
    }
    if (kind == 2)
    {
        m3Capsule capsule = {{0.0f, -0.3f, 0.0f}, {0.0f, 0.3f, 0.0f}, 0.1f};
        LawMust(m3CreateCapsuleShape(world, body, &def, &capsule, &id), "a capsule");
        return;
    }
    m3Vec3 points[12];
    for (int32_t k = 0; k < 12; ++k)
    {
        double a = 6.283 * Next(state);
        double y = 2.0 * Next(state) - 1.0;
        double r = 0.27 * sqrt(1.0 - y * y);
        points[k] = (m3Vec3){(float)(r * cos(a)), (float)(0.27 * y), (float)(r * sin(a))};
    }
    LawMust(m3CreateHullShape(world, body, &def, points, 12, &id), "a stone");
}

// Seven hundred thin bodies, turned at random, fall into a shaft of 4.5 by 4.5 m. They lie on
// each other, so the heap takes more room than they have volume: twice its mean height times
// the floor is about what it takes. Where all pairs have room none fills more than 0.51.
static void FallInto(Law* law, int32_t kind, Ground ground)
{
    m3World* world = Shaft(ground);
    static m3BodyId ids[CROWD];
    uint64_t state = 11;
    for (int32_t i = 0; i < CROWD; ++i)
    {
        int32_t layer = i / (WIDE * WIDE);
        int32_t row = i / WIDE % WIDE;
        m3Pos3 at = {0.85 * (i % WIDE) - 1.75 + 0.1 * Next(&state), 0.6 + 0.85 * layer,
                     0.85 * row - 1.75 + 0.1 * Next(&state)};
        ids[i] = LawBody(world, m3_dynamicBody, at);
        m3Quat turn = {(float)Next(&state) - 0.5f, (float)Next(&state) - 0.5f,
                       (float)Next(&state) - 0.5f, (float)Next(&state) - 0.5f};
        m3Body_SetTransform(world, ids[i], at, m3NormalizeQuat(turn));
        Shape(world, ids[i], kind, &state);
    }
    for (int32_t step = 0; step < 360; ++step)
    {
        LawMust(m3World_Step(world, 1.0f / 60.0f, 4), "a step of a crowd");
    }
    double volume = 0.0;
    double height = 0.0;
    bool in = true;
    for (int32_t i = 0; i < CROWD; ++i)
    {
        m3Pos3 p = m3Body_GetPosition(world, ids[i]);
        volume += (double)m3Body_GetMass(world, ids[i]) / 1000.0;
        height += p.y / CROWD;
        in = in && p.y > -0.1 && p.y < 40.0 && fabs(p.x) < 2.35 && fabs(p.z) < 2.35;
    }
    double share = volume / (2.0 * height * 4.5 * 4.5);
    m3Counters counters = m3World_GetCounters(world);
    in = in && counters.touchingDropped == 0;
    printf("  %s in %s: %.2f of the room that they take\n", k_kinds[kind], k_grounds[ground],
           share);
    LawAsk(law, LawIf(in, share), 0.55, "%s in %s fill too much of the room", k_kinds[kind],
           k_grounds[ground]);
    m3DestroyWorld(world);
}

void LawCrowd(Law* law)
{
    for (int32_t i = 0; i < KINDS + 3; ++i)
    {
        // All in boxes, then plates and capsules between planes, and plates on a mesh.
        int32_t kind = i < KINDS ? i : (i == KINDS + 1 ? 2 : 0);
        Ground ground = i < KINDS ? g_boxes : (i == KINDS + 2 ? g_mesh : g_planes);
        FallInto(law, kind, ground);
    }
}
