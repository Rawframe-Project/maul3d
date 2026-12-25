// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Every hit of a swept sphere, capsule, box and hull: held against the
// closest cast at each shape alone, among shapes of every type.

#include "helpers.h"
#include "test_harness.h"

#include "maul3d/shape.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

enum
{
    k_shapes = 40,
    k_room = 64,
    k_cells = 16 * 16 * 16
};

static uint32_t s_state = 20261226u;

static float NextF(float low, float high)
{
    s_state = s_state * 1664525u + 1013904223u;
    return low + (high - low) * (float)(s_state >> 8) / 16777216.0f;
}

static m3Vec3 NextV3(float reach)
{
    m3Vec3 v = {NextF(-reach, reach), NextF(-reach, reach), NextF(-reach, reach)};
    return v;
}

static m3Quat NextTurn(void)
{
    m3Quat q = {NextF(-1.0f, 1.0f), NextF(-1.0f, 1.0f), NextF(-1.0f, 1.0f), NextF(0.1f, 1.0f)};
    return m3NormalizeQuat(q);
}

// The ground shapes and a wall that lets through, each on a body of its own.
static int32_t AddGround(m3World* world, m3ShapeDef* sd)
{
    int32_t made = 0;
    m3BodyDef bd = m3DefaultBodyDef();
    m3Plane plane = {{0.0f, 1.0f, 0.0f}, -9.0f};
    sd->categoryBits = 1ull << made++;
    NewPlaneShape(world, NewBody(world, &bd), sd, &plane);
    static const m3Vec3 corners[4] = {
        {-9.0f, -8.0f, -9.0f}, {-9.0f, -7.0f, 9.0f}, {9.0f, -8.0f, 9.0f}, {9.0f, -7.0f, -9.0f}};
    static const uint16_t indices[6] = {0, 1, 2, 0, 2, 3};
    sd->categoryBits = 1ull << made++;
    NewMeshShape(world, NewBody(world, &bd), sd, corners, 4, indices, 2);
    float heights[64];
    for (int32_t i = 0; i < 64; ++i)
    {
        heights[i] = NextF(0.0f, 1.0f);
    }
    bd.position = (m3Pos3){-7.0, -6.0, -7.0};
    sd->categoryBits = 1ull << made++;
    NewHeightFieldShape(world, NewBody(world, &bd), sd, heights, 8, 8, 2.0f);
    static uint8_t voxels[k_cells];
    for (int32_t i = 0; i < k_cells; ++i)
    {
        voxels[i] = NextF(0.0f, 1.0f) < 0.1f ? 1 : 0;
    }
    bd.position = (m3Pos3){-4.0, -4.0, -4.0};
    sd->categoryBits = 1ull << made++;
    NewVoxelChunkShape(world, NewBody(world, &bd), sd, voxels, NULL, 0.5f);
    return made;
}

static void AddSolid(m3World* world, m3BodyId body, const m3ShapeDef* sd, int32_t kind)
{
    m3Sphere sphere = {{0.0f, 0.0f, 0.0f}, NextF(0.3f, 1.2f)};
    m3Capsule capsule = {{0.0f, -0.8f, 0.0f}, {0.0f, 0.8f, 0.0f}, 0.3f};
    m3Vec3 points[8];
    for (int32_t i = 0; i < 8; ++i)
    {
        points[i] = NextV3(1.0f);
    }
    switch (kind)
    {
    case 0:
        NewSphereShape(world, body, sd, &sphere);
        break;
    case 1:
        NewCapsuleShape(world, body, sd, &capsule);
        break;
    case 2:
        NewHullShape(world, body, sd, points, 8);
        break;
    default:
        NewBoxShape(world, body, sd, (m3Vec3){0.7f, 0.4f, 1.0f});
        break;
    }
}

// Forty shapes of every type, each in a category of its own, some of them
// sensors, and one on a body that is switched off.
static m3World* MixedWorld(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    m3World* world = NewWorld(&def);
    m3ShapeDef sd = m3DefaultShapeDef();
    int32_t made = AddGround(world, &sd);
    for (int32_t i = made; i < k_shapes; ++i)
    {
        m3BodyDef bd = m3DefaultBodyDef();
        bd.type = i % 3 == 0 ? m3_dynamicBody : m3_staticBody;
        bd.position = (m3Pos3){(double)NextF(-4.0f, 4.0f), (double)NextF(-3.0f, 4.0f),
                               (double)NextF(-4.0f, 4.0f)};
        bd.rotation = NextTurn();
        m3BodyId body = NewBody(world, &bd);
        sd.categoryBits = 1ull << i;
        sd.isSensor = i % 7 == 0;
        AddSolid(world, body, &sd, i % 4);
        if (i == k_shapes - 1)
        {
            m3Body_Enable(world, body, false);
        }
    }
    return world;
}

// One cast of any of the four shapes, asked both ways.
typedef struct Sweep
{
    int32_t kind; // sphere, capsule, box, hull
    m3Pos3 at;
    float radius;
    m3Vec3 points[8];
    m3Quat turn;
    m3Vec3 way;
} Sweep;

static Sweep NextSweep(int32_t i)
{
    Sweep s = {.kind = i % 4, .radius = NextF(0.05f, 0.8f), .turn = NextTurn()};
    s.at = (m3Pos3){(double)NextF(-5.0f, 5.0f), (double)NextF(-5.0f, 5.0f),
                    (double)NextF(-5.0f, 5.0f)};
    for (int32_t k = 0; k < 8; ++k)
    {
        s.points[k] = NextV3(0.8f);
    }
    s.way = NextV3(i % 5 == 0 ? 60.0f : 12.0f);
    return s;
}

static bool Closest(const m3World* world, const Sweep* s, m3QueryFilter filter, m3CastHit* hit)
{
    const m3Vec3 half = {s->radius, 0.3f, 0.5f};
    switch (s->kind)
    {
    case 0:
        return m3World_CastSphereClosest(world, s->at, s->radius, s->way, filter, hit);
    case 1:
        return m3World_CastCapsuleClosest(world, s->at, s->points[0], s->points[1], s->radius,
                                          s->way, filter, hit);
    case 2:
        return m3World_CastBoxClosest(world, s->at, half, s->turn, s->way, filter, hit);
    default:
        return m3World_CastHullClosest(world, s->at, s->points, 8, s->way, filter, hit);
    }
}

static int32_t All(const m3World* world, const Sweep* s, m3QueryFilter filter, m3CastHit* hits,
                   int32_t capacity)
{
    const m3Vec3 half = {s->radius, 0.3f, 0.5f};
    switch (s->kind)
    {
    case 0:
        return m3World_CastSphereAll(world, s->at, s->radius, s->way, filter, hits, capacity);
    case 1:
        return m3World_CastCapsuleAll(world, s->at, s->points[0], s->points[1], s->radius, s->way,
                                      filter, hits, capacity);
    case 2:
        return m3World_CastBoxAll(world, s->at, half, s->turn, s->way, filter, hits, capacity);
    default:
        return m3World_CastHullAll(world, s->at, s->points, 8, s->way, filter, hits, capacity);
    }
}

static bool Same(const m3CastHit* a, const m3CastHit* b)
{
    return a->shapeId.index1 == b->shapeId.index1 &&
           a->shapeId.generation == b->shapeId.generation && a->fraction == b->fraction &&
           a->point.x == b->point.x && a->point.y == b->point.y && a->point.z == b->point.z &&
           a->normal.x == b->normal.x && a->normal.y == b->normal.y && a->normal.z == b->normal.z &&
           a->material == b->material && a->element == b->element;
}

// The closest cast at each shape alone, sorted by fraction and then shape.
static int32_t OneByOne(const m3World* world, const Sweep* s, m3CastHit hits[k_shapes])
{
    int32_t count = 0;
    for (int32_t i = 0; i < k_shapes; ++i)
    {
        m3QueryFilter only = m3DefaultQueryFilter();
        only.maskBits = 1ull << i;
        m3CastHit hit;
        if (!Closest(world, s, only, &hit))
        {
            continue;
        }
        int32_t at = count++;
        for (; at > 0 && hits[at - 1].fraction > hit.fraction; --at)
        {
            hits[at] = hits[at - 1];
        }
        hits[at] = hit;
    }
    return count;
}

// A list of three keeps the nearest three and writes nothing past them.
static bool ShortListHolds(const m3World* world, const Sweep* s, const m3CastHit* want,
                           int32_t total)
{
    m3CastHit few[4];
    memset(few, 0x5A, sizeof(few));
    bool holds = All(world, s, m3DefaultQueryFilter(), few, 3) == total;
    int32_t kept = total < 3 ? total : 3;
    for (int32_t i = 0; i < kept; ++i)
    {
        holds = holds && Same(&few[i], &want[i]);
    }
    const unsigned char* past = (const unsigned char*)&few[kept];
    for (size_t i = 0; i < sizeof(few[0]); ++i)
    {
        holds = holds && past[i] == 0x5A;
    }
    return holds && All(world, s, m3DefaultQueryFilter(), NULL, 0) == total;
}

// What a run of sweeps found.
typedef struct Tally
{
    int32_t wrong;      // lists that are not the shapes' own hits in order
    int32_t shortWrong; // short lists that do not hold
    int32_t firstWrong; // first hits that are not the closest cast's
    int32_t several;    // sweeps that met more than three shapes
    int32_t inside;     // sweeps that started in two
    int32_t ground;     // a bit for each of the four ground shapes, which come first
} Tally;

// Whether the whole list is what each shape gave alone.
static bool ListIs(const m3World* world, const Sweep* s, const m3CastHit* want, int32_t count,
                   int32_t* ground)
{
    m3CastHit got[k_room];
    bool same = All(world, s, m3DefaultQueryFilter(), got, k_room) == count;
    for (int32_t k = 0; same && k < count; ++k)
    {
        same = Same(&got[k], &want[k]);
        *ground |= got[k].shapeId.index1 <= 4 ? 1 << (got[k].shapeId.index1 - 1) : 0;
    }
    return same;
}

// Whether the closest cast gives the first of the list, to the bit: what it has
// found cuts its search but never enters a fraction.
static bool FirstIsClosest(const m3World* world, const Sweep* s, const m3CastHit* want,
                           int32_t count)
{
    m3CastHit first;
    if (!Closest(world, s, m3DefaultQueryFilter(), &first))
    {
        return count == 0;
    }
    return count > 0 && Same(&first, &want[0]);
}

static void TestEveryHitIsEachShapesOwn(void)
{
    m3World* world = MixedWorld();
    Tally t = {0};
    for (int32_t i = 0; i < 4000; ++i)
    {
        Sweep s = NextSweep(i);
        m3CastHit want[k_shapes];
        int32_t count = OneByOne(world, &s, want);
        t.wrong += !ListIs(world, &s, want, count, &t.ground);
        t.shortWrong += !ShortListHolds(world, &s, want, count);
        t.firstWrong += !FirstIsClosest(world, &s, want, count);
        t.several += count > 3;
        t.inside += count > 1 && want[1].fraction == 0.0f ? 1 : 0;
    }
    CHECK(t.wrong == 0, "a sweep lists each shape's own hit, nearest first");
    CHECK(t.shortWrong == 0, "a short list keeps the nearest, and the total stays");
    CHECK(t.firstWrong == 0, "the first is the closest cast's");
    CHECK(t.ground == 15, "every kind of ground is met");
    CHECK(t.several > 400, "many sweeps meet more than three");
    CHECK(t.inside > 100, "and many start in two shapes, whose order goes by the shape");
    m3DestroyWorld(world);
}

// What a list call refuses, it refuses with a zeroed array and one misuse.
static void CheckRefused(m3World* world, const Sweep* s, const char* what)
{
    m3CastHit hits[2];
    memset(hits, 0x5A, sizeof(hits));
    uint64_t misuse = m3World_GetCounters(world).misuseCount;
    int32_t total = All(world, s, m3DefaultQueryFilter(), hits, 2);
    bool zeroed = true;
    for (size_t i = 0; i < sizeof(hits); ++i)
    {
        zeroed = zeroed && ((const unsigned char*)hits)[i] == 0;
    }
    CHECK(total == 0 && zeroed && m3World_GetCounters(world).misuseCount == misuse + 1u, what);
}

static void TestHostileSweeps(void)
{
    m3World* world = MixedWorld();
    for (int32_t kind = 0; kind < 4; ++kind)
    {
        Sweep s = NextSweep(kind);
        s.way.y = NAN;
        CheckRefused(world, &s, "a way that is no number");
        s = NextSweep(kind);
        s.way.x = 1.1e18f;
        CheckRefused(world, &s, "a way past the limit");
        s = NextSweep(kind);
        s.at.z = (double)INFINITY;
        CheckRefused(world, &s, "a start without a place");
    }
    Sweep s = NextSweep(0);
    s.radius = 0.0f;
    CheckRefused(world, &s, "a sphere without a radius");
    s = NextSweep(1);
    s.radius = -0.1f;
    CheckRefused(world, &s, "a capsule with a negative one");
    s = NextSweep(1);
    s.points[1].x = NAN;
    CheckRefused(world, &s, "a capsule with an end nowhere");
    s = NextSweep(2);
    s.radius = 0.0f;
    CheckRefused(world, &s, "a flat box");
    s = NextSweep(2);
    s.turn = (m3Quat){0.0f, 0.0f, 0.0f, 0.9f};
    CheckRefused(world, &s, "a box with a rotation far from unit length");
    s = NextSweep(3);
    s.points[7].y = INFINITY;
    CheckRefused(world, &s, "a hull with a point nowhere");
    m3CastHit hit;
    const m3Vec3 way = {1.0f, 0.0f, 0.0f};
    m3QueryFilter all = m3DefaultQueryFilter();
    uint64_t misuse = m3World_GetCounters(world).misuseCount;
    CHECK(m3World_CastHullAll(world, s.at, NULL, 4, way, all, &hit, 1) == 0 &&
              m3World_CastHullAll(world, s.at, s.points, 1, way, all, &hit, 1) == 0 &&
              m3World_CastHullAll(world, s.at, s.points, M3_MAX_CAST_POINTS + 1, way, all, &hit,
                                  1) == 0 &&
              m3World_GetCounters(world).misuseCount == misuse + 3u,
          "a hull without points, with one and with too many");
    m3DestroyWorld(world);
}

int main(void)
{
    TestEveryHitIsEachShapesOwn();
    TestHostileSweeps();
    if (s_failures == 0)
    {
        printf("test_cast_all: all checks passed\n");
    }
    return s_failures == 0 ? 0 : 1;
}
