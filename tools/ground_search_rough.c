// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The group of ground_search on rough ground, where a body has contacts in
// several directions and they turn from step to step. Where it has to lie
// there is not known without the library. That a world takes its own snapshot
// and goes on from it as before is, so that is what is asked, after every
// step.

#include "ground_search.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

enum
{
    BODIES = 40,
    STEPS = 90,
    SIDE = 25 // samples of a mesh or a field
};

static const char* TwinLost(m3World* world, m3World* twin, void* bytes, void* again, int64_t room)
{
    int64_t written = 0;
    int64_t rewritten = 0;
    SearchCheck(m3World_Snapshot(world, bytes, room, &written));
    if (m3World_Restore(twin, bytes, written) != m3_success)
    {
        return "is refused";
    }
    SearchCheck(m3World_Snapshot(twin, again, room, &rewritten));
    return rewritten == written && memcmp(bytes, again, (size_t)written) == 0
               ? NULL
               : "comes back with other bytes";
}

const char* SearchRestored(m3World* world, const m3WorldDef* def, int32_t count, int32_t* steps)
{
    m3World* twin;
    SearchCheck(m3CreateWorld(def, &twin));
    int64_t room = m3World_GetSnapshotSize(world);
    void* bytes = malloc((size_t)room);
    void* again = malloc((size_t)room);
    const char* lost = bytes != NULL && again != NULL ? NULL : "has no memory";
    for (*steps = 0; *steps < count && lost == NULL; ++*steps)
    {
        SearchCheck(m3World_Step(world, 1.0f / 60.0f, 4));
        if (*steps > 0)
        {
            SearchCheck(m3World_Step(twin, 1.0f / 60.0f, 4));
            lost = m3World_Hash(twin) == m3World_Hash(world) ? NULL
                                                             : "does not step on as its world does";
        }
        lost = lost != NULL ? lost : TwinLost(world, twin, bytes, again, room);
    }
    free(bytes);
    free(again);
    m3DestroyWorld(twin);
    return lost;
}

// A turn about any axis, by up to so many radians.
static m3Quat Turned(SearchRandom* random, double most)
{
    double x = SearchBetween(random, -1.0, 1.0);
    double y = SearchBetween(random, -1.0, 1.0);
    double z = SearchBetween(random, -1.0, 1.0);
    double half = 0.5 * SearchBetween(random, 0.0, most);
    double scale = sin(half) / (sqrt(x * x + y * y + z * z) + 1.0e-9);
    return (m3Quat){(float)(x * scale), (float)(y * scale), (float)(z * scale), (float)cos(half)};
}

typedef struct Rough
{
    int32_t kind; // 0 a mesh, 1 a height field, 2 voxels
    double cell;
    double bump;
    m3Quat turn;
} Rough;

// Ridges or random heights over the whole ground.
static void AddRough(m3World* world, SearchRandom* random, const Rough* rough)
{
    m3BodyId ground = SearchBody(world, m3_staticBody, (m3Pos3){0.0, 0.0, 0.0}, rough->turn);
    m3ShapeDef def = m3DefaultShapeDef();
    m3ShapeId id;
    if (rough->kind == 2)
    {
        static uint8_t cells[4096];
        memset(cells, 0, sizeof(cells));
        for (int32_t column = 0; column < 256; ++column)
        {
            int32_t top = 2 + SearchPick(random, 4);
            for (int32_t y = 0; y < top; ++y)
            {
                cells[column % 16 + 16 * y + 256 * (column / 16)] = 1;
            }
        }
        SearchCheck(
            m3CreateVoxelChunkShape(world, ground, &def, cells, NULL, (float)rough->cell, &id));
        return;
    }
    static float heights[SIDE * SIDE];
    bool ridges = SearchChance(random, 0.4);
    for (int32_t i = 0; i < SIDE * SIDE; ++i)
    {
        double height =
            ridges ? (i % SIDE % 2) * rough->bump : SearchBetween(random, 0.0, rough->bump);
        heights[i] = (float)height;
    }
    SearchCheck(rough->kind == 0 ? m3CreateHeightFieldMeshShape(world, ground, &def, heights, SIDE,
                                                                SIDE, (float)rough->cell, &id)
                                 : m3CreateHeightFieldShape(world, ground, &def, heights, SIDE,
                                                            SIDE, (float)rough->cell, &id));
}

static void AddFast(m3World* world, SearchRandom* random, const Rough* rough, double speed)
{
    double span = rough->cell * (rough->kind == 2 ? 16 : SIDE - 1);
    double top = rough->kind == 2 ? 6.0 * rough->cell : rough->bump;
    m3Vec3 local = {(float)(span * SearchBetween(random, 0.1, 0.9)),
                    (float)(top + rough->cell * SearchBetween(random, 0.0, 1.5)),
                    (float)(span * SearchBetween(random, 0.1, 0.9))};
    m3Vec3 at = m3RotateVec3(rough->turn, local);
    m3Pos3 place = {(double)at.x, (double)at.y, (double)at.z};
    m3BodyId body = SearchBody(world, m3_dynamicBody, place, Turned(random, 3.1));
    m3Vec3 v = {(float)(speed * SearchBetween(random, -1.0, 1.0)),
                (float)(speed * SearchBetween(random, -0.6, 0.2)),
                (float)(speed * SearchBetween(random, -1.0, 1.0))};
    m3Vec3 w = {(float)SearchBetween(random, -20.0, 20.0),
                (float)SearchBetween(random, -20.0, 20.0),
                (float)SearchBetween(random, -20.0, 20.0)};
    m3Body_SetLinearVelocity(world, body, v);
    m3Body_SetAngularVelocity(world, body, w);
    m3ShapeDef def = m3DefaultShapeDef();
    def.density = 1000.0f; // the smallest here are too light otherwise
    m3ShapeId id;
    float r = (float)(rough->cell * pow(10.0, SearchBetween(random, -0.7, 0.3)));
    int32_t kind = SearchPick(random, 4);
    if (kind == 0)
    {
        m3Sphere ball = {{0.0f, 0.0f, 0.0f}, r};
        SearchCheck(m3CreateSphereShape(world, body, &def, &ball, &id));
    }
    else if (kind == 1)
    {
        m3Capsule capsule = {{-r, 0.0f, 0.0f}, {r, 0.0f, 0.0f}, 0.6f * r};
        SearchCheck(m3CreateCapsuleShape(world, body, &def, &capsule, &id));
    }
    else
    {
        m3Vec3 half = {r, r * (float)SearchBetween(random, 0.2, 1.0),
                       r * (float)SearchBetween(random, 0.2, 1.0)};
        SearchCheck(m3CreateBoxShape(world, body, &def, half, &id));
    }
}

// Bodies of every kind at up to 20 m/s, which meet each other too. In a
// quarter of the scenes there is no room for all directions they touch in.
void SearchRough(SearchTally* tally, uint64_t seed, int32_t scene)
{
    static const double sizes[4] = {0.05, 0.1, 0.25, 0.5};
    SearchRandom random = SearchSeed(seed, (uint64_t)scene + 5100000u);
    Rough rough = {scene % 3, sizes[SearchPick(&random, 4)], 0.0, {0.0f, 0.0f, 0.0f, 1.0f}};
    rough.bump = rough.cell * SearchBetween(&random, 0.02, 1.2);
    rough.turn = SearchChance(&random, 0.5) ? Turned(&random, 0.5) : rough.turn;
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = BODIES + 1;
    def.shapeCapacity = BODIES + 1;
    def.voxelCapacity = 1;
    def.furtherCapacity = SearchChance(&random, 0.25) ? 1 + SearchPick(&random, 8) : 0;
    m3World* world = SearchWorld(&def);
    AddRough(world, &random, &rough);
    double speed = pow(10.0, SearchBetween(&random, -0.5, 1.3));
    for (int32_t i = 0; i < BODIES; ++i)
    {
        AddFast(world, &random, &rough, speed);
    }
    int32_t steps;
    const char* lost = SearchRestored(world, &def, STEPS, &steps);
    for (int32_t i = 0; i < BODIES; ++i)
    {
        SearchCount(tally, lost != NULL && i == 0 ? 2.0 : 0.0, lost != NULL && i == 0,
                    "scene %d: the snapshot of step %d %s; %c, cells of %.2f, bumps of %.3f, "
                    "up to %.1f m/s, room for %d",
                    scene, steps, lost != NULL ? lost : "is right", "mfv"[rough.kind], rough.cell,
                    rough.bump, speed, def.furtherCapacity);
    }
    m3DestroyWorld(world);
}
