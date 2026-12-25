// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The native terrain gate: a grid heightfield lands as raw
// samples (the low-memory path beside meshes), refuses hostile grids
// in both doors, carries bodies on its surface, and answers rays and
// overlaps.

#include "helpers.h"
#include "test_harness.h"

#include "maul3d/body.h"
#include "maul3d/shape.h"
#include "maul3d/world.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void FillHills(float* h, int32_t nx, int32_t nz)
{
    for (int32_t z = 0; z < nz; ++z)
    {
        for (int32_t x = 0; x < nx; ++x)
        {
            h[z * nx + x] = 0.25f * (float)((x * 7 + z * 3) % 5);
        }
    }
}

static void TestCreateAndWalls(void)
{
    m3WorldDef wd = m3DefaultWorldDef();
    wd.bodyCapacity = 8;
    wd.shapeCapacity = 8;
    m3World* world = NewWorld(&wd);
    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &gd);
    m3ShapeDef sd = m3DefaultShapeDef();
    static float hills[16 * 16];
    FillHills(hills, 16, 16);
    m3ShapeId terrain = NewHeightFieldShape(world, ground, &sd, hills, 16, 16, 0.5f);
    CHECK(m3Shape_IsValid(world, terrain), "the native grid lands");

    m3BodyDef dd = m3DefaultBodyDef();
    dd.type = m3_dynamicBody;
    dd.position = (m3Pos3){0.0, 5.0, 0.0};
    m3BodyId mover = NewBody(world, &dd);
    uint64_t before = m3World_Hash(world);
    CHECK(!m3Shape_IsValid(world, NewHeightFieldShape(world, mover, &sd, hills, 16, 16, 0.5f)),
          "a dynamic body refuses terrain");
    CHECK(!m3Shape_IsValid(world, NewHeightFieldShape(world, ground, &sd, hills, 1, 16, 0.5f)),
          "a one-column grid refuses");
    CHECK(!m3Shape_IsValid(world, NewHeightFieldShape(world, ground, &sd, hills, 16, 16, 0.0f)),
          "a zero cell refuses");
    static float poisoned[16 * 16];
    FillHills(poisoned, 16, 16);
    poisoned[40] = NAN;
    CHECK(!m3Shape_IsValid(world, NewHeightFieldShape(world, ground, &sd, poisoned, 16, 16, 0.5f)),
          "a NaN sample refuses");
    CHECK(m3World_Hash(world) == before, "refused terrain moved no bits");
    DestroyBody(world, mover);

    DestroyShape(world, terrain);
    CHECK(!m3Shape_IsValid(world, terrain), "destroyed terrain goes stale");
    m3DestroyWorld(world);
}

static void TestContacts(void)
{
    // Bodies land ON native terrain. A ball rests on a flat
    // grid, a box slides across it without ghost snags, and a ball
    // on a slope rolls downhill.
    m3WorldDef wd = m3DefaultWorldDef();
    wd.bodyCapacity = 16;
    wd.shapeCapacity = 16;
    m3World* world = NewWorld(&wd);
    m3BodyDef gd = m3DefaultBodyDef();
    gd.position = (m3Pos3){-8.0, 0.0, -8.0};
    m3BodyId ground = NewBody(world, &gd);
    m3ShapeDef sd = m3DefaultShapeDef();
    static float flat[33 * 33]; // zeros: a flat 16m field
    m3ShapeId terrain = NewHeightFieldShape(world, ground, &sd, flat, 33, 33, 0.5f);
    CHECK(m3Shape_IsValid(world, terrain), "the flat field lands");

    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){0.0, 2.0, 0.0};
    m3BodyId ball = NewBody(world, &bd);
    m3Sphere s = {{0.0f, 0.0f, 0.0f}, 0.4f};
    NewSphereShape(world, ball, &sd, &s);

    bd.position = (m3Pos3){-4.0, 1.0, 3.0};
    bd.linearVelocity = (m3Vec3){4.0f, 0.0f, 0.0f};
    m3BodyId slider = NewBody(world, &bd);
    m3ShapeDef bs = m3DefaultShapeDef();
    bs.friction = 0.05f;
    NewBoxShape(world, slider, &bs, (m3Vec3){0.3f, 0.3f, 0.3f});

    double maxSliderY = 0.0;
    for (int32_t i = 0; i < 300; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
        if (i > 60)
        {
            double y = m3Body_GetPosition(world, slider).y;
            maxSliderY = y > maxSliderY ? y : maxSliderY;
        }
    }
    double ballY = m3Body_GetPosition(world, ball).y;
    CHECK(ballY > 0.3 && ballY < 0.5, "the ball rests on the field");
    CHECK(m3Body_GetPosition(world, slider).x > -1.0, "the slick box slides across cells");
    CHECK(maxSliderY < 0.45, "no ghost snag pops the slider");
    m3DestroyWorld(world);

    // The slope: heights rise along x; a ball rolls downhill (-x).
    m3WorldDef wd2 = m3DefaultWorldDef();
    wd2.bodyCapacity = 8;
    wd2.shapeCapacity = 8;
    m3World* hill = NewWorld(&wd2);
    m3BodyDef gd2 = m3DefaultBodyDef();
    gd2.position = (m3Pos3){-8.0, 0.0, -8.0};
    m3BodyId ground2 = NewBody(hill, &gd2);
    static float ramp[33 * 33];
    for (int32_t z = 0; z < 33; ++z)
    {
        for (int32_t x = 0; x < 33; ++x)
        {
            ramp[z * 33 + x] = 0.3f * (float)x;
        }
    }
    CHECK(m3Shape_IsValid(hill, NewHeightFieldShape(hill, ground2, &sd, ramp, 33, 33, 0.5f)),
          "the ramp lands");
    m3BodyDef rb = m3DefaultBodyDef();
    rb.type = m3_dynamicBody;
    rb.position = (m3Pos3){0.0, 6.0, 0.0}; // the ramp is 4.8 high here
    m3BodyId roller = NewBody(hill, &rb);
    NewSphereShape(hill, roller, &sd, &s);
    for (int32_t i = 0; i < 300; ++i)
    {
        (void)m3World_Step(hill, 1.0f / 60.0f, 4);
    }
    CHECK(m3Body_GetPosition(hill, roller).x < -1.0, "the ball rolls downhill");
    m3DestroyWorld(hill);
}

static void TestRayAndOverlap(void)
{
    // Rays land on terrain triangles and the overlap family
    // sees them.
    m3WorldDef wd = m3DefaultWorldDef();
    wd.bodyCapacity = 8;
    wd.shapeCapacity = 8;
    m3World* world = NewWorld(&wd);
    m3BodyDef gd = m3DefaultBodyDef();
    gd.position = (m3Pos3){-4.0, 0.0, -4.0};
    m3BodyId ground = NewBody(world, &gd);
    m3ShapeDef sd = m3DefaultShapeDef();
    static float ramp[17 * 17];
    for (int32_t z = 0; z < 17; ++z)
    {
        for (int32_t x = 0; x < 17; ++x)
        {
            ramp[z * 17 + x] = 0.2f * (float)x;
        }
    }
    m3ShapeId terrain = NewHeightFieldShape(world, ground, &sd, ramp, 17, 17, 0.5f);
    CHECK(m3Shape_IsValid(world, terrain), "the ray ramp lands");

    // Straight down inside a cell: local x = 4.1 on the y = 0.4 x plane
    // gives 1.64.
    m3CastHit hit = {0};
    bool landed =
        m3World_CastRayClosest(world, (m3Pos3){0.1, 5.0, 0.05}, (m3Vec3){0.0f, -10.0f, 0.0f},
                               m3DefaultQueryFilter(), &hit);
    CHECK(landed, "the ray finds the terrain");
    CHECK(fabs(hit.point.y - 1.64) < 0.02, "the ray lands on the sampled height");
    CHECK(hit.normal.y > 0.9f, "the slope normal points mostly up");

    // A miss beside the grid stays a miss.
    m3CastHit miss = {0};
    bool missHit =
        m3World_CastRayClosest(world, (m3Pos3){40.0, 5.0, 0.0}, (m3Vec3){0.0f, -10.0f, 0.0f},
                               m3DefaultQueryFilter(), &miss);
    CHECK(!missHit, "a ray beside the grid misses");

    m3ShapeId found[8];
    int32_t n = m3World_OverlapSphere(world, (m3Pos3){0.0, 1.6, 0.0}, 0.5f, m3DefaultQueryFilter(),
                                      found, 8);
    CHECK(n == 1 && found[0].index1 == terrain.index1, "the overlap family sees terrain");
    n = m3World_OverlapSphere(world, (m3Pos3){0.0, 6.0, 0.0}, 0.5f, m3DefaultQueryFilter(), found,
                              8);
    CHECK(n == 0, "a sphere above the ramp sees nothing");
    m3DestroyWorld(world);
}

// A flat grid of 1 m cells at height 2, its body's origin 2 m below
// the surface at the grid's corner. Casts, fast bodies and characters
// meet the surface everywhere; none meets the origin, which a point
// proxy of the grid once stood for.
static m3World* RaisedGrid(void)
{
    m3WorldDef wd = m3DefaultWorldDef();
    m3World* world = NewWorld(&wd);
    m3BodyDef gd = m3DefaultBodyDef();
    gd.position = (m3Pos3){-32.0, 0.0, -32.0};
    m3BodyId ground = NewBody(world, &gd);
    static float heights[64 * 64];
    for (int32_t i = 0; i < 64 * 64; ++i)
    {
        heights[i] = 2.0f;
    }
    m3ShapeDef sd = m3DefaultShapeDef();
    m3ShapeId terrain = NewHeightFieldShape(world, ground, &sd, heights, 64, 64, 1.0f);
    CHECK(m3Shape_IsValid(world, terrain), "the raised grid lands");
    return world;
}

static void TestCastsMeetTheGrid(void)
{
    m3World* world = RaisedGrid();
    m3QueryFilter all = m3DefaultQueryFilter();
    const m3Pos3 starts[2] = {{0.3, 6.0, 0.2}, {-31.7, 6.0, -31.8}};
    const m3Vec3 down = {0.0f, -10.0f, 0.0f};
    for (int32_t i = 0; i < 2; ++i)
    {
        m3CastHit sphere = {0};
        bool sphereHit = m3World_CastSphereClosest(world, starts[i], 0.5f, down, all, &sphere);
        CHECK(sphereHit && fabsf(sphere.fraction - 0.35f) < 1.0e-3f && sphere.normal.y > 0.99f,
              "a sphere cast meets the surface, in the middle and over the corner");
        m3CastHit capsule = {0};
        bool capsuleHit =
            m3World_CastCapsuleClosest(world, starts[i], (m3Vec3){0.0f, 0.25f, 0.0f},
                                       (m3Vec3){0.0f, -0.25f, 0.0f}, 0.5f, down, all, &capsule);
        CHECK(capsuleHit && fabsf(capsule.fraction - 0.325f) < 1.0e-3f,
              "a capsule cast meets the surface");
        m3CastHit box = {0};
        bool boxHit = m3World_CastBoxClosest(world, starts[i], (m3Vec3){0.5f, 0.5f, 0.5f},
                                             m3MakeIdentityQuat(), down, all, &box);
        CHECK(boxHit && fabsf(box.fraction - 0.35f) < 1.0e-3f, "a box cast meets the surface");
        m3CastHit mover = {0};
        bool moverHit = m3World_CastMover(world, starts[i], 0.5f, 0.25f, down, &mover);
        CHECK(moverHit && fabsf(mover.fraction - 0.325f) < 1.0e-3f,
              "a mover cast meets the surface");
    }
    m3DestroyWorld(world);
}

// A body crossing the grid in one step stops on it, a bullet or not, and
// a character walking down onto it stands on it.
static void TestFastBodiesAndCharactersStayOnTheGrid(void)
{
    m3World* world = RaisedGrid();
    m3ShapeDef sd = m3DefaultShapeDef();
    m3BodyId fast[2];
    for (int32_t i = 0; i < 2; ++i)
    {
        m3BodyDef bd = m3DefaultBodyDef();
        bd.type = m3_dynamicBody;
        bd.enableBullet = i == 1;
        bd.position = (m3Pos3){-10.0 + 20.0 * i, 6.0, 0.5};
        bd.linearVelocity = (m3Vec3){0.0f, -2000.0f, 0.0f};
        fast[i] = NewBody(world, &bd);
        m3Sphere pellet = {{0.0f, 0.0f, 0.0f}, 0.05f};
        NewSphereShape(world, fast[i], &sd, &pellet);
    }
    m3CharacterDef cd = m3DefaultCharacterDef();
    cd.position = (m3Pos3){5.0, 5.0, 5.0};
    m3CharacterId walker = NewCharacter(world, &cd);
    for (int32_t i = 0; i < 60; ++i)
    {
        m3Character_Move(world, walker, (m3Vec3){0.0f, -0.2f, 0.0f});
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    for (int32_t i = 0; i < 2; ++i)
    {
        CHECK(m3Body_GetPosition(world, fast[i]).y > 1.9,
              "a body crossing the grid in a step stops on it");
    }
    CHECK(m3Character_GetPosition(world, walker).y > 2.0,
          "a character walking down onto the grid stands on it");
    m3DestroyWorld(world);
}

// Where a field stands: its body's pose and the shape's own on it.
typedef struct Placement
{
    m3Pos3 position;
    m3Quat rotation;
    m3Vec3 localPosition;
    m3Quat localRotation;
} Placement;

static m3Quat Turn(m3Vec3 axis, float angle)
{
    float s = sinf(0.5f * angle);
    return m3NormalizeQuat((m3Quat){s * axis.x, s * axis.y, s * axis.z, cosf(0.5f * angle)});
}

static m3Pos3 FieldToWorld(const Placement* at, m3Vec3 v)
{
    m3Vec3 onBody = m3Add3(at->localPosition, m3RotateVec3(at->localRotation, v));
    m3Vec3 r = m3RotateVec3(at->rotation, onBody);
    return (m3Pos3){at->position.x + (double)r.x, at->position.y + (double)r.y,
                    at->position.z + (double)r.z};
}

static m3Vec3 FieldTurn(const Placement* at, m3Vec3 v)
{
    return m3RotateVec3(at->rotation, m3RotateVec3(at->localRotation, v));
}

// How many of the queries over the field's middle and its four corners
// find it: a ray, a sphere cast, a mover cast and a sphere overlap each.
static int32_t QueriesThatFind(const m3World* world, const Placement* at)
{
    static const float spots[5][2] = {
        {8.3f, 8.6f}, {0.3f, 0.2f}, {15.6f, 0.3f}, {0.2f, 15.7f}, {15.7f, 15.6f}};
    m3QueryFilter all = m3DefaultQueryFilter();
    m3Vec3 down = FieldTurn(at, (m3Vec3){0.0f, -6.0f, 0.0f});
    int32_t found = 0;
    for (int32_t i = 0; i < 5; ++i)
    {
        m3Pos3 above = FieldToWorld(at, (m3Vec3){spots[i][0], 4.0f, spots[i][1]});
        m3Pos3 touching = FieldToWorld(at, (m3Vec3){spots[i][0], 1.1f, spots[i][1]});
        m3CastHit hit = {0};
        m3ShapeId id;
        found += m3World_CastRayClosest(world, above, down, all, &hit) &&
                 fabsf(hit.fraction - 0.5f) < 1.0e-3f;
        found += m3World_CastSphereClosest(world, above, 0.3f, down, all, &hit) &&
                 fabsf(hit.fraction - 2.7f / 6.0f) < 1.0e-3f;
        found += m3World_CastMover(world, above, 0.2f, 0.2f, down, &hit) && hit.fraction < 0.5f;
        found += m3World_OverlapSphere(world, touching, 0.2f, all, &id, 1) == 1;
    }
    return found;
}

// Drops a ball on the field along the world's gravity and returns its
// height over the field's plane after a second.
static float BallHeight(m3World* world, const Placement* at, m3BodyId* ballOut)
{
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = FieldToWorld(at, (m3Vec3){14.3f, 2.0f, 13.6f});
    *ballOut = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.rollingResistance = 0.2f;
    m3Sphere ball = {{0.0f, 0.0f, 0.0f}, 0.25f};
    NewSphereShape(world, *ballOut, &sd, &ball);
    for (int32_t i = 0; i < 60; ++i)
    {
        CHECK(m3World_Step(world, 1.0f / 60.0f, 4) == m3_success, "the field's world steps");
    }
    m3Pos3 p = m3Body_GetPosition(world, *ballOut);
    m3Pos3 o = FieldToWorld(at, (m3Vec3){0.0f, 0.0f, 0.0f});
    m3Vec3 up = FieldTurn(at, (m3Vec3){0.0f, 1.0f, 0.0f});
    return m3Dot3(up, (m3Vec3){(float)(p.x - o.x), (float)(p.y - o.y), (float)(p.z - o.z)});
}

// A field is found wherever its body and its own offset put it, before
// the first step and after, in the world that made it and in one
// restored, and a body asleep on it wakes when it leaves.
static void TestMovedAndTurnedFields(void)
{
    const m3Quat still = m3MakeIdentityQuat();
    const m3Quat quarter = Turn((m3Vec3){0.0f, 1.0f, 0.0f}, 0.5f * M3_PI);
    const m3Quat tilt = Turn(m3Normalize3((m3Vec3){1.0f, 0.4f, -0.7f}), 0.6f);
    const Placement placements[6] = {
        {{0.0, 0.0, 0.0}, still, {64.0f, 0.0f, 0.0f}, still},
        {{0.0, 0.0, 64.0}, quarter, {0.0f, 0.0f, 0.0f}, still},
        {{0.0, 0.0, 0.0}, still, {-3.0f, 2.0f, 5.0f}, quarter},
        {{10.0, -4.0, 7.0}, quarter, {-30.0f, 1.0f, 12.0f}, still},
        {{100.0, 20.0, -50.0}, tilt, {8.0f, -3.0f, 2.0f}, quarter},
        {{5000.0, 0.0, 5000.0}, tilt, {0.0f, 0.0f, 0.0f}, tilt},
    };
    static float flat[17 * 17];
    for (int32_t i = 0; i < 17 * 17; ++i)
    {
        flat[i] = 1.0f;
    }
    for (int32_t i = 0; i < 6; ++i)
    {
        const Placement* at = &placements[i];
        m3WorldDef wd = m3DefaultWorldDef();
        wd.gravity = FieldTurn(at, (m3Vec3){0.0f, -10.0f, 0.0f});
        m3World* world = NewWorld(&wd);
        m3BodyDef gd = m3DefaultBodyDef();
        gd.position = at->position;
        gd.rotation = at->rotation;
        m3BodyId ground = NewBody(world, &gd);
        m3ShapeDef sd = m3DefaultShapeDef();
        sd.localPosition = at->localPosition;
        sd.localRotation = at->localRotation;
        NewHeightFieldShape(world, ground, &sd, flat, 17, 17, 1.0f);
        CHECK(QueriesThatFind(world, at) == 20, "queries find a moved or turned field");

        m3BodyId ball;
        float height = BallHeight(world, at, &ball);
        CHECK(fabsf(height - 1.25f) < 0.02f, "a ball lands on it");
        CHECK(QueriesThatFind(world, at) == 20, "queries find it after steps too");

        int64_t size = m3World_GetSnapshotSize(world);
        uint8_t* snap = (uint8_t*)malloc((size_t)size);
        m3World* again = NewWorld(&wd);
        CHECK(snap != NULL && Snapshot(world, snap, size) == size && Restore(again, snap, size),
              "its world restores");
        CHECK(QueriesThatFind(again, at) == QueriesThatFind(world, at), "and finds it as well");
        free(snap);
        m3DestroyWorld(again);

        for (int32_t k = 0; k < 600 && m3Body_IsAwake(world, ball); ++k)
        {
            CHECK(m3World_Step(world, 1.0f / 60.0f, 4) == m3_success, "the field's world steps");
        }
        CHECK(!m3Body_IsAwake(world, ball), "the ball falls asleep on it");
        m3Body_SetTransform(world, ground, (m3Pos3){-900.0, 0.0, 0.0}, at->rotation);
        CHECK(m3Body_IsAwake(world, ball), "and wakes when the field leaves");
        m3DestroyWorld(world);
    }
}

// A sphere over the middle of cells larger than itself touches them, on
// the grid and on its mesh form, and a box over the whole grid finds the
// one peak in its last cells.
static void TestOverlapsReachEveryTriangle(void)
{
    m3QueryFilter all = m3DefaultQueryFilter();
    static float samples[64 * 64];
    m3ShapeDef sd = m3DefaultShapeDef();
    m3BodyDef gd = m3DefaultBodyDef();
    m3ShapeId id;
    for (int32_t mesh = 0; mesh < 2; ++mesh)
    {
        m3WorldDef wd = m3DefaultWorldDef();
        m3World* world = NewWorld(&wd);
        m3BodyId ground = NewBody(world, &gd);
        memset(samples, 0, sizeof(samples));
        if (mesh != 0)
        {
            NewHeightFieldMeshShape(world, ground, &sd, samples, 16, 16, 2.0f);
        }
        else
        {
            NewHeightFieldShape(world, ground, &sd, samples, 16, 16, 2.0f);
        }
        const m3Pos3 over = {5.3, 0.1, 5.6}; // 0.7 m from the nearest sample
        CHECK(m3World_OverlapSphere(world, over, 0.12f, all, &id, 1) == 1,
              "a small sphere touches the middle of a large triangle");
        CHECK(m3World_OverlapSphere(world, over, 0.08f, all, &id, 1) == 0,
              "and a smaller one above it does not");
        m3DestroyWorld(world);
    }
    m3WorldDef wd = m3DefaultWorldDef();
    m3World* world = NewWorld(&wd);
    samples[62 * 64 + 62] = 5.0f;
    NewHeightFieldShape(world, NewBody(world, &gd), &sd, samples, 64, 64, 1.0f);
    const m3Pos3 middle = {31.5, 3.5, 31.5};
    CHECK(m3World_OverlapBox(world, middle, (m3Vec3){31.5f, 0.5f, 31.5f}, m3MakeIdentityQuat(), all,
                             &id, 1) == 1,
          "a wide box finds a peak in the grid's last cells");
    m3DestroyWorld(world);

    // A sphere 0.1 m over 10 cm cells, with a 3 m peak under its far side.
    world = NewWorld(&wd);
    memset(samples, 0, sizeof(samples));
    samples[60 * 64 + 31] = 3.0f;
    NewHeightFieldShape(world, NewBody(world, &gd), &sd, samples, 64, 64, 0.1f);
    CHECK(m3World_OverlapSphere(world, (m3Pos3){3.15, 3.1, 3.15}, 3.0f, all, &id, 1) == 1,
          "a sphere over many cells finds a peak in the last of them");
    m3DestroyWorld(world);
}

// The ground of the edge tests: 32 by 16 cells of bumps, as one mesh, or
// as two height fields or two voxel chunks side by side at x = 16 cells.
typedef enum EdgeGround
{
    EDGE_MESH,
    EDGE_FIELDS,
    EDGE_CHUNKS
} EdgeGround;

static float Bump(int32_t x, int32_t z)
{
    return (float)((x * 37) % 200 + (z * 53) % 300) / 1000.0f;
}

// A point of the ground's frame in the world.
static m3Pos3 PlacePoint(m3Pos3 at, m3Quat q, m3Vec3 local)
{
    m3Vec3 r = m3RotateVec3(q, local);
    return (m3Pos3){at.x + (double)r.x, at.y + (double)r.y, at.z + (double)r.z};
}

static m3World* NewEdgeWorld(EdgeGround kind, m3Pos3 at, m3Quat q, float cell)
{
    m3WorldDef wd = m3DefaultWorldDef();
    wd.voxelCapacity = 2;
    m3World* world = NewWorld(&wd);
    m3BodyDef gd = m3DefaultBodyDef();
    gd.rotation = q;
    m3ShapeDef sd = m3DefaultShapeDef();
    if (kind == EDGE_MESH)
    {
        static m3Vec3 vertices[33 * 17];
        static uint16_t indices[32 * 16 * 6];
        int32_t n = 0;
        for (int32_t v = 0; v < 33 * 17; ++v)
        {
            int32_t x = v % 33;
            int32_t z = v / 33;
            vertices[v] = (m3Vec3){(float)x * cell, Bump(x, z) * cell, (float)z * cell};
            if (x < 32 && z < 16)
            {
                const int32_t quad[6] = {v, v + 34, v + 1, v, v + 33, v + 34};
                for (int32_t k = 0; k < 6; ++k)
                {
                    indices[n++] = (uint16_t)quad[k];
                }
            }
        }
        gd.position = at;
        NewMeshShape(world, NewBody(world, &gd), &sd, vertices, 33 * 17, indices, n / 3);
        return world;
    }
    for (int32_t side = 0; side < 2; ++side)
    {
        gd.position = PlacePoint(at, q, (m3Vec3){(float)(16 * side) * cell, 0.0f, 0.0f});
        m3BodyId body = NewBody(world, &gd);
        if (kind == EDGE_FIELDS)
        {
            float heights[17 * 17];
            for (int32_t i = 0; i < 17 * 17; ++i)
            {
                heights[i] = Bump(i % 17 + 16 * side, i / 17) * cell;
            }
            NewHeightFieldShape(world, body, &sd, heights, 17, 17, cell);
        }
        else
        {
            static uint8_t voxels[16 * 16 * 16];
            for (int32_t i = 0; i < 16 * 16 * 16; ++i)
            {
                int32_t x = i % 16;
                int32_t y = i / 16 % 16;
                voxels[i] = y < 3 + (x * 7 + i / 256 * 5) % 3 ? 1 : 0;
            }
            NewVoxelChunkShape(world, body, &sd, voxels, NULL, cell);
        }
    }
    return world;
}

static uint32_t Roll(uint32_t* state, uint32_t below)
{
    *state = *state * 1664525u + 1013904223u;
    return (*state >> 8) % below;
}

// Casts rays at points on cell edges and corners, every third on the seam
// at x = 16 cells and every other one slanted, and counts those that go
// through. Rays between cells must land wherever they meet the ground.
static int32_t RaysThroughEdges(EdgeGround kind, m3Pos3 at, m3Quat q, float cell)
{
    m3World* world = NewEdgeWorld(kind, at, q, cell);
    uint32_t state = 11;
    int32_t through = 0;
    for (int32_t i = 0; i < 6000; ++i)
    {
        float x = (float)(i % 3 == 0 ? 16 : 2 + (int32_t)Roll(&state, 28));
        float z = (float)(2 + (int32_t)Roll(&state, 12));
        z += i % 4 == 0 ? 0.0f : (float)Roll(&state, 1000) / 1000.0f;
        float slantX = i % 2 == 0 ? 0.0f : (float)Roll(&state, 2000) / 1000.0f - 1.0f;
        float slantZ = i % 2 == 0 ? 0.0f : (float)Roll(&state, 2000) / 1000.0f - 1.0f;
        m3Vec3 from = {(x + slantX) * cell, 12.0f * cell, (z + slantZ) * cell};
        m3Vec3 path = {-slantX * cell, -12.0f * cell, -slantZ * cell};
        m3CastHit hit;
        if (!m3World_CastRayClosest(world, PlacePoint(at, q, from), m3RotateVec3(q, path),
                                    m3DefaultQueryFilter(), &hit))
        {
            through += 1;
        }
    }
    m3DestroyWorld(world);
    return through;
}

// Casts rays at a wall in the plane x = 0, at and a few millionths beside
// a line where one triangle's edge meets two of another's. Triangles
// without area, ahead of the others, close the junction, as exporters do.
// Counts the rays that go through or do not get the wall's own normal.
static int32_t RaysThroughJunction(void)
{
    m3WorldDef wd = m3DefaultWorldDef();
    m3World* world = NewWorld(&wd);
    m3BodyDef gd = m3DefaultBodyDef();
    m3ShapeDef sd = m3DefaultShapeDef();
    static const m3Vec3 vertices[5] = {{0.0f, 0.0f, 0.0f},
                                       {0.0f, 0.5f, 1.5f},
                                       {0.0f, 3.0f, 9.0f},
                                       {0.0f, 3.0f, 0.0f},
                                       {0.0f, 0.0f, 9.0f}};
    static const uint16_t indices[15] = {0, 1, 2, 0, 2, 1, 0, 3, 2, 0, 1, 4, 1, 2, 4};
    NewMeshShape(world, NewBody(world, &gd), &sd, vertices, 5, indices, 5);
    uint32_t state = 3;
    int32_t wrong = 0;
    for (int32_t i = 0; i < 20000; ++i)
    {
        double s = 0.1 + 0.8 * (double)Roll(&state, 4096) / 4096.0;
        double y = 3.0 * s + ((double)Roll(&state, 9) - 4.0) * 0x1p-25;
        double z = 9.0 * s + ((double)Roll(&state, 9) - 4.0) * 0x1p-25;
        float dy = (float)((int32_t)Roll(&state, 9) - 4) / 8.0f;
        float dz = (float)((int32_t)Roll(&state, 9) - 4) / 8.0f;
        m3CastHit hit;
        if (!m3World_CastRayClosest(world, (m3Pos3){1.0, y + (double)dy, z + (double)dz},
                                    (m3Vec3){-2.0f, -2.0f * dy, -2.0f * dz}, m3DefaultQueryFilter(),
                                    &hit) ||
            hit.normal.x < 0.99f)
        {
            wrong += 1;
        }
    }
    m3DestroyWorld(world);
    return wrong;
}

// Casts level rays at the axis of a pole 4.8 cm thick with 32 sides, in a
// mesh that reaches 10 km, and counts those that go through: its sides, 5
// mm wide, are as good as any.
static int32_t RaysThroughPole(void)
{
    m3WorldDef wd = m3DefaultWorldDef();
    m3World* world = NewWorld(&wd);
    m3BodyDef gd = m3DefaultBodyDef();
    m3ShapeDef sd = m3DefaultShapeDef();
    m3Vec3 vertices[67] = {{0}};
    uint16_t indices[65 * 3];
    for (int32_t i = 0; i < 32; ++i)
    {
        float angle = 2.0f * M3_PI * (float)i / 32.0f;
        vertices[i] = (m3Vec3){0.024f * cosf(angle), 0.0f, -0.024f * sinf(angle)};
        vertices[32 + i] = m3Add3(vertices[i], (m3Vec3){0.0f, 2.0f, 0.0f});
        int32_t next = (i + 1) % 32;
        const int32_t side[6] = {i, next, 32 + next, i, 32 + next, 32 + i};
        for (int32_t k = 0; k < 6; ++k)
        {
            indices[6 * i + k] = (uint16_t)side[k];
        }
    }
    for (int32_t k = 0; k < 3; ++k)
    {
        vertices[64 + k] = (m3Vec3){1.0e4f, k == 1 ? 9.0f : 0.0f, k == 2 ? 9.0f : 0.0f};
        indices[64 * 3 + k] = (uint16_t)(64 + k);
    }
    NewMeshShape(world, NewBody(world, &gd), &sd, vertices, 67, indices, 65);
    int32_t through = 0;
    for (int32_t i = 0; i < 1000; ++i)
    {
        float angle = 2.0f * M3_PI * (float)i / 1000.0f;
        m3Vec3 out = {cosf(angle), 0.0f, sinf(angle)};
        m3CastHit hit;
        if (!m3World_CastRayClosest(world, (m3Pos3){(double)out.x, 0.7, (double)out.z},
                                    m3MulSV3(-1.0f, out), m3DefaultQueryFilter(), &hit) ||
            m3Dot3(hit.normal, out) < 0.9f)
        {
            through += 1;
        }
    }
    m3DestroyWorld(world);
    return through;
}

static void TestRaysMeetSharedEdges(void)
{
    CHECK(RaysThroughPole() == 0, "a thin pole in a wide mesh stops every ray");
    CHECK(RaysThroughJunction() == 0, "a junction closed without area answers as the wall");
    static const m3Quat turn = {0.18257418f, 0.36514837f, 0.54772256f, 0.73029674f};
    static const EdgeGround kinds[3] = {EDGE_MESH, EDGE_FIELDS, EDGE_CHUNKS};
    for (int32_t k = 0; k < 3; ++k)
    {
        CHECK(RaysThroughEdges(kinds[k], (m3Pos3){0.0, 0.0, 0.0}, m3MakeIdentityQuat(), 1.0f) == 0,
              "no ray slips between two cells");
        CHECK(RaysThroughEdges(kinds[k], (m3Pos3){103.3, -20.1, 77.7}, turn, 0.1f) == 0,
              "nor when the ground is turned");
    }
}

// A hole is open inside its cell. Its edges and corners are the ground's
// beside it, and from below no edge stops a ray.
static void TestRaysAtAHolesEdge(void)
{
    m3WorldDef wd = m3DefaultWorldDef();
    m3World* world = NewWorld(&wd);
    m3BodyDef gd = m3DefaultBodyDef();
    m3ShapeDef sd = m3DefaultShapeDef();
    static const float heights[9 * 9];
    m3ShapeId field = NewHeightFieldShape(world, NewBody(world, &gd), &sd, heights, 9, 9, 1.0f);
    uint8_t cells[8 * 8] = {0};
    cells[4 * 8 + 4] = M3_HEIGHTFIELD_HOLE;
    m3HeightFieldShape_SetMaterials(world, field, NULL, 0, cells);
    static const struct
    {
        double x;
        double z;
        bool ground;
    } points[9] = {{4.5, 4.5, false}, {4.001, 4.999, false}, {4.999, 4.001, false},
                   {4.0, 4.5, true},  {5.0, 4.5, true},      {4.5, 4.0, true},
                   {4.5, 5.0, true},  {4.0, 4.0, true},      {5.0, 5.0, true}};
    for (int32_t i = 0; i < 9; ++i)
    {
        m3CastHit hit;
        CHECK(m3World_CastRayClosest(world, (m3Pos3){points[i].x, 3.0, points[i].z},
                                     (m3Vec3){0.0f, -6.0f, 0.0f}, m3DefaultQueryFilter(),
                                     &hit) == points[i].ground,
              "a ray falls into the hole and lands on its edges");
        CHECK(!m3World_CastRayClosest(world, (m3Pos3){points[i].x, -3.0, points[i].z},
                                      (m3Vec3){0.0f, 6.0f, 0.0f}, m3DefaultQueryFilter(), &hit),
              "and passes the ground from below");
    }
    m3DestroyWorld(world);
}

// Small and thin things shot at the ground at 10 to 350 m/s, straight down
// and slanted, stay on it when they have landed, slide and tumble. Every
// fifth is locked to its lane along z, and stays in that too.
static int32_t ThingsLost(EdgeGround kind)
{
    enum
    {
        THINGS = 200
    };
    m3World* world = NewEdgeWorld(kind, (m3Pos3){0.0, 0.0, 0.0}, m3MakeIdentityQuat(), 4.0f);
    m3BodyId things[THINGS];
    double lanes[THINGS];
    uint32_t state = 5;
    for (int32_t i = 0; i < THINGS; ++i)
    {
        static const float speeds[4] = {10.0f, 30.0f, 100.0f, 350.0f};
        float speed = speeds[i % 4];
        float r = i % 8 < 4 ? 0.02f : 0.05f;
        float slant = i % 3 == 0 ? 0.0f : 0.3f * speed;
        m3BodyDef bd = m3DefaultBodyDef();
        bd.type = m3_dynamicBody;
        bd.position = (m3Pos3){44.0 + (double)Roll(&state, 4000) / 100.0, 30.0,
                               12.0 + (double)Roll(&state, 4000) / 100.0};
        bd.linearVelocity = (m3Vec3){i % 2 == 0 ? slant : -slant, -speed, 0.2f * slant};
        bd.angularVelocity =
            (m3Vec3){(float)Roll(&state, 20) - 10.0f, 0.0f, (float)Roll(&state, 20) - 10.0f};
        if (i % 5 == 0)
        {
            bd.linearVelocity.z = 0.0f;
            bd.motionLocks.linearZ = true;
        }
        lanes[i] = bd.position.z;
        things[i] = NewBody(world, &bd);
        m3ShapeDef sd = m3DefaultShapeDef();
        sd.categoryBits = 2;
        sd.maskBits = 1;
        const m3Sphere ball = {{0.0f, 0.0f, 0.0f}, r};
        const m3Cylinder coin = {{0.0f, -0.1f * r, 0.0f}, {0.0f, 0.1f * r, 0.0f}, r};
        const m3Capsule shell = {{0.0f, -r, 0.0f}, {0.0f, r, 0.0f}, 0.5f * r};
        const m3Vec3 plate = {r, 0.2f * r, r};
        switch (i / 8 % 5)
        {
        case 0:
            NewSphereShape(world, things[i], &sd, &ball);
            break;
        case 1:
            NewCylinderShape(world, things[i], &sd, &coin, 12);
            break;
        case 2:
            NewCapsuleShape(world, things[i], &sd, &shell);
            break;
        case 3: // two plates on one body, whose center lies in neither
            sd.localPosition = (m3Vec3){-2.0f * r, 0.0f, 0.0f};
            NewBoxShape(world, things[i], &sd, plate);
            sd.localPosition = (m3Vec3){2.0f * r, 0.0f, 0.0f};
            NewBoxShape(world, things[i], &sd, plate);
            break;
        default:
            NewBoxShape(world, things[i], &sd, (m3Vec3){r, 0.5f * r, 0.7f * r});
            break;
        }
    }
    for (int32_t i = 0; i < 260; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    // The ground's lowest point is at 0. What slid over the rim is not lost.
    int32_t lost = 0;
    for (int32_t i = 0; i < THINGS; ++i)
    {
        m3Pos3 p = m3Body_GetPosition(world, things[i]);
        bool over = p.x < 0.0 || p.x > 128.0 || p.z < 0.0 || p.z > 64.0;
        bool strayed = i % 5 == 0 && fabs(p.z - lanes[i]) > 1.0e-6;
        lost += (!over && p.y < -0.1) || strayed ? 1 : 0;
    }
    m3DestroyWorld(world);
    return lost;
}

static void TestSmallFastThingsStayUp(void)
{
    CHECK(ThingsLost(EDGE_FIELDS) == 0, "nothing falls through a height field");
    CHECK(ThingsLost(EDGE_MESH) == 0, "nor through a mesh");
}

typedef enum FineGround
{
    FINE_FIELD,
    FINE_MESH,
    FINE_MESH_STIRRED, // the same triangles in another order
} FineGround;

// A flat floor of 64 by 64 cells around x = 0 and z = 0.
static m3World* NewFineWorld(FineGround kind, float cell)
{
    enum
    {
        SIDE = 65,
        TRIANGLES = 2 * (SIDE - 1) * (SIDE - 1)
    };
    static float heights[SIDE * SIDE];
    static m3Vec3 v[SIDE * SIDE];
    static uint16_t tris[3 * TRIANGLES];
    m3WorldDef def = m3DefaultWorldDef();
    m3World* world = NewWorld(&def);
    float edge = -0.5f * (float)(SIDE - 1) * cell;
    m3BodyDef bd = m3DefaultBodyDef();
    bd.position = (m3Pos3){(double)edge, 0.0, (double)edge};
    m3BodyId ground = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3ShapeId shape;
    if (kind == FINE_FIELD)
    {
        CHECK(m3CreateHeightFieldShape(world, ground, &sd, heights, SIDE, SIDE, cell, &shape) ==
                  m3_success,
              "the fine field creates");
        return world;
    }
    int32_t n = 0;
    for (int32_t i = 0; i < SIDE * SIDE; ++i)
    {
        int32_t x = i % SIDE;
        int32_t z = i / SIDE;
        v[i] = (m3Vec3){(float)x * cell, 0.0f, (float)z * cell};
        if (x < SIDE - 1 && z < SIDE - 1)
        {
            const int32_t quad[6] = {i, i + SIDE, i + 1, i + 1, i + SIDE, i + SIDE + 1};
            for (int32_t k = 0; k < 6; ++k)
            {
                // A step that shares no factor with the count visits every
                // place once.
                int32_t place = kind == FINE_MESH ? n / 3 : (n / 3 * 4099 + 17) % TRIANGLES;
                tris[3 * place + n % 3] = (uint16_t)quad[k];
                n += 1;
            }
        }
    }
    CHECK(m3CreateMeshShape(world, ground, &sd, v, SIDE * SIDE, tris, TRIANGLES, &shape) ==
              m3_success,
          "the fine mesh creates");
    return world;
}

// How far a box 1 m wide ends from where it was set down, on up to 4,000
// triangles.
static double BoxError(FineGround kind, float cell)
{
    m3World* world = NewFineWorld(kind, cell);
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){0.01, 0.51, 0.01};
    m3BodyId box = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    NewBoxShape(world, box, &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
    for (int32_t i = 0; i < 90; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    m3Pos3 p = m3Body_GetPosition(world, box);
    m3DestroyWorld(world);
    return fabs(p.y - 0.5) + fabs(p.x - 0.01) + fabs(p.z - 0.01);
}

// The lowest particle of a soft cube that came to rest on it.
static double SoftHeight(FineGround kind, float cell)
{
    m3World* world = NewFineWorld(kind, cell);
    m3SoftBodyDef def = m3DefaultSoftBodyDef();
    def.countX = 2;
    def.countY = 2;
    def.countZ = 2;
    def.spacing = 0.1f;
    def.position = (m3Pos3){-0.05, 0.1, -0.05};
    m3SoftBodyId soft;
    CHECK(m3CreateSoftBody(world, &def, &soft) == m3_success, "the soft cube creates");
    for (int32_t i = 0; i < 90; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    double lowest = 1.0;
    for (int32_t i = 0; i < 8; ++i)
    {
        lowest = fmin(lowest, m3SoftBody_GetParticlePosition(world, soft, i).y);
    }
    m3DestroyWorld(world);
    return lowest;
}

// The most a ball of 1 m radius, or a capsule on its side, leaves the
// height of its radius while it rolls at 5 m/s over cells 5 cm wide.
static double RollHop(FineGround kind, bool capsule)
{
    m3World* world = NewFineWorld(kind, 0.05f);
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    double radius = capsule ? 0.5 : 1.0;
    bd.position = (m3Pos3){-1.2, radius, 0.003};
    bd.linearVelocity = (m3Vec3){5.0f, 0.0f, 0.0f};
    bd.angularVelocity = (m3Vec3){0.0f, 0.0f, (float)(-5.0 / radius)};
    m3BodyId body = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    if (capsule)
    {
        m3Capsule core = {{0.0f, 0.0f, -0.3f}, {0.0f, 0.0f, 0.3f}, 0.5f};
        NewCapsuleShape(world, body, &sd, &core);
    }
    else
    {
        m3Sphere ball = {{0.0f, 0.0f, 0.0f}, 1.0f};
        NewSphereShape(world, body, &sd, &ball);
    }
    double hop = 0.0;
    for (int32_t i = 0; i < 28; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
        hop = fmax(hop, m3Body_GetPosition(world, body).y - radius);
    }
    CHECK(fabs(m3Body_GetPosition(world, body).x - (28.0 * 5.0 / 60.0 - 1.2)) < 0.01,
          "it rolls as far as its speed says");
    m3DestroyWorld(world);
    return hop;
}

// The part of its way a ball of 20 cm radius covers that rolls at 10 m/s
// over cells 25 cm wide: how far it got against the sum of its velocities.
static double RollWay(FineGround kind)
{
    m3World* world = NewFineWorld(kind, 0.25f);
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){-6.0, 0.2, 0.003};
    bd.linearVelocity = (m3Vec3){10.0f, 0.0f, 0.0f};
    bd.angularVelocity = (m3Vec3){0.0f, 0.0f, -50.0f};
    m3BodyId body = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3Sphere ball = {{0.0f, 0.0f, 0.0f}, 0.2f};
    NewSphereShape(world, body, &sd, &ball);
    double wanted = 0.0;
    for (int32_t i = 0; i < 60; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
        wanted += (double)m3Body_GetLinearVelocity(world, body).x / 60.0;
    }
    double way = (m3Body_GetPosition(world, body).x + 6.0) / wanted;
    m3DestroyWorld(world);
    return way;
}

static void TestFastBallCoversItsWay(void)
{
    for (int32_t kind = FINE_FIELD; kind <= FINE_MESH_STIRRED; ++kind)
    {
        CHECK(fabs(RollWay((FineGround)kind) - 1.0) < 0.01,
              "a fast ball gets as far as its velocity says");
    }
}

static void TestFineGroundHolds(void)
{
    for (int32_t kind = FINE_FIELD; kind <= FINE_MESH_STIRRED; ++kind)
    {
        CHECK(BoxError((FineGround)kind, 0.15f) < 0.005, "a box stands on 90 triangles");
        CHECK(BoxError((FineGround)kind, 0.05f) < 0.005, "on 800");
        CHECK(BoxError((FineGround)kind, 0.025f) < 0.005, "and on 3,200");
        CHECK(fabs(SoftHeight((FineGround)kind, 0.01f) - 0.05) < 0.002, "a soft body as well");
        CHECK(RollHop((FineGround)kind, false) < 0.001, "a ball rolls without a hop");
        CHECK(RollHop((FineGround)kind, true) < 0.001, "and a capsule on its side");
    }
}

int main(int argc, char** argv)
{
    if (argc > 1 && strcmp(argv[1], "fine") == 0)
    {
        TestFineGroundHolds();
    }
    else
    {
        TestCreateAndWalls();
        TestContacts();
        TestRayAndOverlap();
        TestRaysMeetSharedEdges();
        TestRaysAtAHolesEdge();
        TestSmallFastThingsStayUp();
        TestFastBallCoversItsWay();
        TestCastsMeetTheGrid();
        TestFastBodiesAndCharactersStayOnTheGrid();
        TestMovedAndTurnedFields();
        TestOverlapsReachEveryTriangle();
    }
    if (s_failures == 0)
    {
        printf("test_heightfield: all passed\n");
        return 0;
    }
    printf("test_heightfield: %d FAILURES\n", s_failures);
    return 1;
}
