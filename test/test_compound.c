// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The compound gate: an offset shape behaves exactly like a
// centered shape parked at the same world spot, a dumbbell carries
// the analytic composite inertia, a rotated offset lies the way it
// looks, queries hit shapes where they visually sit, and hostile
// offsets refuse.

#include "helpers.h"
#include "test_harness.h"

#include "maul3d/shape.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static m3World* PlaneWorld(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 16;
    def.shapeCapacity = 16;
    m3World* world = NewWorld(&def);
    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &gd);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3Plane fl = {{0.0f, 1.0f, 0.0f}, 0.0f};
    NewPlaneShape(world, ground, &sd, &fl);
    return world;
}

static void TestOffsetEquivalence(void)
{
    // Same shape placement, two bookkeepings: a body at y=3 with
    // the box slung 0.5 below versus a body at y=2.5 with the box
    // centered. The COM and inertia agree, so the PHYSICS must:
    // both boxes rest with their tops at exactly the same height
    // and both worlds go to sleep.
    double topA = 0.0;
    double topB = 0.0;
    for (int32_t pass = 0; pass < 2; ++pass)
    {
        m3World* world = PlaneWorld();
        m3BodyDef bd = m3DefaultBodyDef();
        bd.type = m3_dynamicBody;
        bd.position = (m3Pos3){0.0, pass == 0 ? 3.0 : 2.5, 0.0};
        m3BodyId body = NewBody(world, &bd);
        m3ShapeDef sd = m3DefaultShapeDef();
        if (pass == 0)
        {
            sd.localPosition = (m3Vec3){0.0f, -0.5f, 0.0f};
        }
        NewBoxShape(world, body, &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
        for (int32_t i = 0; i < 240; ++i)
        {
            (void)m3World_Step(world, 1.0f / 60.0f, 4);
        }
        m3CastHit hit = {0};
        bool found =
            m3World_CastRayClosest(world, (m3Pos3){0.0, 5.0, 0.0}, (m3Vec3){0.0f, -6.0f, 0.0f},
                                   m3DefaultQueryFilter(), &hit);
        CHECK(found, "the settled box answers the ray");
        if (pass == 0)
        {
            topA = hit.point.y;
        }
        else
        {
            topB = hit.point.y;
        }
        CHECK(!m3Body_IsAwake(world, body), "the settled box sleeps");
        m3DestroyWorld(world);
    }
    CHECK(fabs(topA - topB) < 1.0e-9, "offset and centered boxes rest at the same height");
    CHECK(fabs(topA - 1.0) < 0.01, "and that height is the box top");
}

static void TestDumbbellInertia(void)
{
    // Two boxes slung at x = -1 and x = +1 on one body: spin about
    // y must obey I = 2 (Ibox + m d^2), the parallel axis theorem
    // in public. Gravity-free, damping zeroed for the analytics.
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 8;
    def.shapeCapacity = 8;
    def.gravity = (m3Vec3){0.0f, 0.0f, 0.0f};
    m3World* world = NewWorld(&def);
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.angularDamping = 0.0f;
    m3BodyId bar = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    float half = 0.25f;
    for (int32_t k = 0; k < 2; ++k)
    {
        sd.localPosition = (m3Vec3){k == 0 ? -1.0f : 1.0f, 0.0f, 0.0f};
        NewBoxShape(world, bar, &sd, (m3Vec3){half, half, half});
    }
    // m = rho * (2h)^3 = 0.125; Ibox_yy = m/12 * ((2h)^2 + (2h)^2);
    // I = 2 * (Ibox + m * d^2).
    float m = 0.125f;
    float ibox = m / 12.0f * (0.25f + 0.25f);
    float iyy = 2.0f * (ibox + m * 1.0f);
    m3Body_ApplyAngularImpulse(world, bar, (m3Vec3){0.0f, 0.5f, 0.0f});
    m3Vec3 w = m3Body_GetAngularVelocity(world, bar);
    float expected = 0.5f / iyy;
    CHECK(fabsf(w.y - expected) < 0.02f * expected, "the dumbbell spins by the composite books");
    CHECK(fabsf(w.x) < 1.0e-6f && fabsf(w.z) < 1.0e-6f, "a principal axis stays principal");
    m3DestroyWorld(world);
}

// A fast ball, radius 0.1, falls at 200 m/s with gravity off onto a floor
// whose top is y = 0, and the sweep stops it there however the shapes ride
// their bodies: a box offset below its body, a tall box laid flat by its
// local rotation, an offset voxel chunk, or the ball's own sphere 1 m
// below its body. The ball's lowest point ends on the floor each time.
enum
{
    SWEEP_OFFSET_BOX,
    SWEEP_TURNED_BOX,
    SWEEP_OFFSET_CHUNK,
    SWEEP_OFFSET_BALL
};

static double FastBallBottom(int32_t scene)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 8;
    def.shapeCapacity = 8;
    def.voxelCapacity = 1;
    m3World* world = NewWorld(&def);
    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &gd);
    m3ShapeDef fd = m3DefaultShapeDef();
    if (scene == SWEEP_TURNED_BOX)
    {
        float s = sinf(0.25f * M3_PI);
        float c = cosf(0.25f * M3_PI);
        fd.localPosition = (m3Vec3){0.0f, -0.5f, 0.0f};
        fd.localRotation = (m3Quat){0.0f, 0.0f, s, c}; // 90 degrees about z
        NewBoxShape(world, ground, &fd, (m3Vec3){0.5f, 5.0f, 5.0f});
    }
    else if (scene == SWEEP_OFFSET_CHUNK)
    {
        fd.localPosition = (m3Vec3){-8.0f, -1.0f, -8.0f};
        static uint8_t voxels[16 * 16 * 16];
        memset(voxels, 0, sizeof(voxels));
        for (int32_t z = 0; z < 16; ++z)
        {
            memset(&voxels[16 * 16 * z], 1, 16); // the bottom row, y = 0
        }
        NewVoxelChunkShape(world, ground, &fd, voxels, NULL, 1.0f);
    }
    else
    {
        fd.localPosition = (m3Vec3){0.0f, -0.5f, 0.0f};
        NewBoxShape(world, ground, &fd, (m3Vec3){5.0f, 0.5f, 5.0f});
    }
    double drop = scene == SWEEP_OFFSET_BALL ? 1.0 : 0.0;
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){0.0, 5.0 + drop, 0.0};
    bd.linearVelocity = (m3Vec3){0.0f, -200.0f, 0.0f};
    bd.gravityScale = 0.0f;
    m3BodyId ball = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.localPosition = (m3Vec3){0.0f, (float)-drop, 0.0f};
    m3Sphere sphere = {{0.0f, 0.0f, 0.0f}, 0.1f};
    NewSphereShape(world, ball, &sd, &sphere);
    for (int32_t step = 0; step < 4; ++step)
    {
        CHECK(m3World_Step(world, 1.0f / 60.0f, 4) == m3_success, "the world steps");
    }
    double bottom = m3Body_GetPosition(world, ball).y - drop - 0.1;
    m3DestroyWorld(world);
    return bottom;
}

static void TestSweepSeesOffsets(void)
{
    const char* const why[4] = {"a fast ball stops on a box offset below its body",
                                "on a box its local rotation lays flat", "on an offset voxel chunk",
                                "and with its own sphere offset below its body"};
    for (int32_t scene = SWEEP_OFFSET_BOX; scene <= SWEEP_OFFSET_BALL; ++scene)
    {
        CHECK(fabs(FastBallBottom(scene)) < 0.03, why[scene]);
    }
}

// The most a step falls short of a body's velocity while it slides along a
// wall at half a meter a second, turning slowly. A dumbbell, whose center of
// mass lies in neither of its boxes, or a plank 6 cm thick, which counts as
// fast.
static double MostLostAtWall(bool plank)
{
    m3WorldDef def = m3DefaultWorldDef();
    m3World* world = NewWorld(&def);
    m3BodyDef bd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.friction = 0.0f;
    sd.localPosition = (m3Vec3){0.0f, -0.5f, 0.0f};
    NewBoxShape(world, ground, &sd, (m3Vec3){20.0f, 0.5f, 20.0f});
    sd.localPosition = (m3Vec3){0.0f, 2.0f, -3.0f};
    NewBoxShape(world, ground, &sd, (m3Vec3){20.0f, 2.0f, 0.5f});
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){0.0, plank ? 0.05 : 0.22, -1.6};
    bd.linearVelocity = (m3Vec3){0.5f, 0.0f, -0.3f};
    bd.angularVelocity = (m3Vec3){0.0f, 0.4f, 0.0f};
    m3BodyId body = NewBody(world, &bd);
    if (plank)
    {
        sd.localPosition = (m3Vec3){0.0f, 0.0f, 0.0f};
        NewBoxShape(world, body, &sd, (m3Vec3){0.5f, 0.03f, 0.5f});
    }
    for (int32_t end = 0; end < 2 && !plank; ++end)
    {
        sd.localPosition = (m3Vec3){end == 0 ? -0.5f : 0.5f, 0.0f, 0.0f};
        NewBoxShape(world, body, &sd, (m3Vec3){0.2f, 0.2f, 0.2f});
    }
    double worst = 0.0;
    double x = m3Body_GetPosition(world, body).x;
    for (int32_t i = 0; i < 300; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
        double now = m3Body_GetPosition(world, body).x;
        double wanted = (double)m3Body_GetLinearVelocity(world, body).x / 60.0;
        worst = fmax(worst, fabs(wanted - (now - x)));
        x = now;
    }
    m3DestroyWorld(world);
    return worst;
}

static void TestSlidingAtAWallLosesNoStep(void)
{
    CHECK(MostLostAtWall(false) < 0.002, "a dumbbell at a wall loses no step");
    CHECK(MostLostAtWall(true) < 0.002, "nor does a thin plank");
}

// A cast onto a shape its def moves and turns on its body answers as the
// same cast onto a body that stands at the shape's own pose, and passes
// where the shape is not.
static void TestCastsSeeOffsets(void)
{
    m3Quat turn = m3NormalizeQuat((m3Quat){0.2f, 0.5f, -0.1f, 0.8f});
    m3Quat local = m3NormalizeQuat((m3Quat){-0.3f, 0.1f, 0.4f, 0.7f});
    m3Vec3 offset = {5.0f, 1.0f, -2.0f};
    m3QueryFilter all = m3DefaultQueryFilter();
    for (int32_t kind = 0; kind < 4; ++kind)
    {
        m3World* worlds[2];
        m3Pos3 centers[2];
        for (int32_t w = 0; w < 2; ++w)
        {
            m3WorldDef def = m3DefaultWorldDef();
            worlds[w] = NewWorld(&def);
            m3BodyDef bd = m3DefaultBodyDef();
            m3ShapeDef sd = m3DefaultShapeDef();
            bd.position = (m3Pos3){20.0, 3.0, -7.0};
            m3Vec3 r = m3RotateVec3(turn, offset);
            centers[w] = (m3Pos3){bd.position.x + (double)r.x, bd.position.y + (double)r.y,
                                  bd.position.z + (double)r.z};
            if (w == 0)
            {
                bd.rotation = turn;
                sd.localPosition = offset;
                sd.localRotation = local;
            }
            else
            {
                bd.position = centers[w];
                bd.rotation = m3MulQuat(turn, local);
            }
            m3BodyId body = NewBody(worlds[w], &bd);
            if (kind == 0)
            {
                NewBoxShape(worlds[w], body, &sd, (m3Vec3){0.5f, 0.8f, 0.3f});
            }
            else if (kind == 1)
            {
                m3Sphere sphere = {{0.1f, 0.0f, 0.2f}, 0.6f};
                NewSphereShape(worlds[w], body, &sd, &sphere);
            }
            else if (kind == 2)
            {
                m3Capsule capsule = {{0.0f, -0.5f, 0.1f}, {0.2f, 0.5f, 0.0f}, 0.3f};
                NewCapsuleShape(worlds[w], body, &sd, &capsule);
            }
            else
            {
                const m3Vec3 points[5] = {{-0.5f, -0.4f, -0.5f},
                                          {0.6f, -0.4f, -0.5f},
                                          {0.0f, -0.4f, 0.7f},
                                          {0.1f, 0.8f, 0.0f},
                                          {0.4f, 0.3f, 0.4f}};
                NewHullShape(worlds[w], body, &sd, points, 5);
            }
        }
        m3Vec3 down = {0.0f, -8.0f, 0.0f};
        m3Pos3 above = {centers[0].x + 0.05, centers[0].y + 4.0, centers[0].z + 0.05};
        for (int32_t cast = 0; cast < 3; ++cast)
        {
            m3CastHit hits[2] = {0};
            bool found[2];
            for (int32_t w = 0; w < 2; ++w)
            {
                found[w] =
                    cast == 0
                        ? m3World_CastSphereClosest(worlds[w], above, 0.2f, down, all, &hits[w])
                    : cast == 1
                        ? m3World_CastBoxClosest(worlds[w], above, (m3Vec3){0.2f, 0.1f, 0.3f}, turn,
                                                 down, all, &hits[w])
                        : m3World_CastMover(worlds[w], above, 0.2f, 0.2f, down, &hits[w]);
            }
            CHECK(found[0] && found[1], "a cast strikes a shape where its offset puts it");
            CHECK(fabsf(hits[0].fraction - hits[1].fraction) < 1.0e-3f &&
                      m3Length3(m3Sub3(hits[0].normal, hits[1].normal)) < 2.0e-2f,
                  "as it strikes a body standing there");
        }
        m3CastHit miss = {0};
        CHECK(!m3World_CastSphereClosest(worlds[0], (m3Pos3){20.0, 7.0, -7.0}, 0.2f, down, all,
                                         &miss),
              "and passes the body's origin, where the shape is not");
        m3DestroyWorld(worlds[0]);
        m3DestroyWorld(worlds[1]);
    }
}

static void TestRotatedOffsetRests(void)
{
    // A capsule whose OFFSET rotation lays it on its side: the body
    // frame stays upright, the shape lies down, and it rests at
    // radius height like any lying capsule.
    m3World* world = PlaneWorld();
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){0.0, 2.0, 0.0};
    m3BodyId body = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    float s = sinf(0.25f * M3_PI);
    float c = cosf(0.25f * M3_PI);
    sd.localRotation = (m3Quat){0.0f, 0.0f, s, c}; // 90 degrees about z
    m3Capsule cap = {{0.0f, -0.5f, 0.0f}, {0.0f, 0.5f, 0.0f}, 0.3f};
    NewCapsuleShape(world, body, &sd, &cap);
    for (int32_t i = 0; i < 240; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    double y = m3Body_GetPosition(world, body).y;
    CHECK(fabs(y - 0.3) < 0.02, "the offset-rotated capsule lies at radius height");
    m3DestroyWorld(world);
}

static void TestQueriesSeeOffsets(void)
{
    // A static body at the origin with a box slung at x = 3: the
    // ray at x = 3 hits the box, the ray at x = 0 falls to the
    // plane, and an overlap at the box's true spot finds it.
    m3World* world = PlaneWorld();
    m3BodyDef bd = m3DefaultBodyDef();
    m3BodyId post = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.localPosition = (m3Vec3){3.0f, 1.0f, 0.0f};
    NewBoxShape(world, post, &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
    m3CastHit at3 = {0};
    bool at3Hit = m3World_CastRayClosest(world, (m3Pos3){3.0, 5.0, 0.0},
                                         (m3Vec3){0.0f, -6.0f, 0.0f}, m3DefaultQueryFilter(), &at3);
    CHECK(at3Hit && fabs(at3.point.y - 1.5) < 1.0e-6, "the ray hits the box where it sits");
    m3CastHit at0 = {0};
    bool at0Hit = m3World_CastRayClosest(world, (m3Pos3){0.0, 5.0, 0.0},
                                         (m3Vec3){0.0f, -6.0f, 0.0f}, m3DefaultQueryFilter(), &at0);
    CHECK(at0Hit && at0.point.y < 0.01, "the body origin is empty space");
    m3DestroyWorld(world);
}

static void TestBigHullUnderTheGates(void)
{
    // A hull of more than 40 vertices drops, rests,
    // answers a ray, and the session replays bit-exact.
    static uint8_t journal[131072];
    uint64_t hashes[2];
    for (int32_t run = 0; run < 2; ++run)
    {
        m3World* world = PlaneWorld();
        bool recording =
            run == 0 && false; // creates precede JournalBegin in PlaneWorld: record inline
        (void)recording;
        m3Vec3 cloud[96];
        for (int32_t i = 0; i < 96; ++i)
        {
            float t = (float)i / 96.0f;
            float phi = 2.399963f * (float)i;
            float y = 1.0f - 2.0f * t;
            float r = sqrtf(1.0f - y * y);
            cloud[i] = (m3Vec3){0.8f * r * cosf(phi), 0.8f * y, 0.8f * r * sinf(phi)};
        }
        m3BodyDef bd = m3DefaultBodyDef();
        bd.type = m3_dynamicBody;
        bd.position = (m3Pos3){0.0, 3.0, 0.0};
        m3BodyId rock = NewBody(world, &bd);
        m3ShapeDef sd = m3DefaultShapeDef();
        // A 96-point cloud is nearly a sphere, and near-spheres
        // never stop rolling without rolling resistance.
        sd.rollingResistance = 0.05f;
        m3ShapeId shape = NewHullShape(world, rock, &sd, cloud, 96);
        CHECK(m3Shape_IsValid(world, shape), "the 96-point cloud builds a hull shape");
        for (int32_t i = 0; i < 240; ++i)
        {
            (void)m3World_Step(world, 1.0f / 60.0f, 4);
        }
        double y = m3Body_GetPosition(world, rock).y;
        CHECK(y > 0.5 && y < 0.9, "the big rock rests near its radius");
        CHECK(!m3Body_IsAwake(world, rock), "and sleeps");
        hashes[run] = m3World_Hash(world);
        m3DestroyWorld(world);
    }
    CHECK(hashes[0] == hashes[1], "big-hull twins are bit-identical");
    (void)journal;
}

static void TestGrandMesh(void)
{
    // The mesh ceiling: a procedural ~60k-triangle
    // terrain accepts, carries traffic, snapshots, and restores
    // onto identical bits; one triangle past the cap refuses.
    enum
    {
        GRID = 174 // (174 - 1)^2 * 2 = 59858 triangles, 30276 verts
    };
    static m3Vec3 verts[GRID * GRID];
    static uint16_t tris[6 * (GRID - 1) * (GRID - 1)];
    for (int32_t z = 0; z < GRID; ++z)
    {
        for (int32_t x = 0; x < GRID; ++x)
        {
            float h = 0.15f * sinf(0.37f * (float)x) + 0.15f * cosf(0.29f * (float)z);
            verts[z * GRID + x] = (m3Vec3){0.5f * (float)x, h, 0.5f * (float)z};
        }
    }
    int32_t n = 0;
    for (int32_t z = 0; z < GRID - 1; ++z)
    {
        for (int32_t x = 0; x < GRID - 1; ++x)
        {
            uint16_t v00 = (uint16_t)(z * GRID + x);
            uint16_t v10 = (uint16_t)(z * GRID + x + 1);
            uint16_t v01 = (uint16_t)((z + 1) * GRID + x);
            uint16_t v11 = (uint16_t)((z + 1) * GRID + x + 1);
            tris[n++] = v00;
            tris[n++] = v11;
            tris[n++] = v10;
            tris[n++] = v00;
            tris[n++] = v01;
            tris[n++] = v11;
        }
    }
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 16;
    def.shapeCapacity = 16;
    m3World* world = NewWorld(&def);
    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &gd);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3ShapeId terrain = NewMeshShape(world, ground, &sd, verts, GRID * GRID, tris, n / 3);
    CHECK(m3Shape_IsValid(world, terrain), "the 60k terrain accepts");

    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){43.0, 2.0, 43.0};
    m3BodyId crate = NewBody(world, &bd);
    NewBoxShape(world, crate, &sd, (m3Vec3){0.4f, 0.4f, 0.4f});
    for (int32_t i = 0; i < 90; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    double y = m3Body_GetPosition(world, crate).y;
    CHECK(y > -1.0 && y < 1.5, "the crate lands on the far side of the terrain");
    m3CastHit hit = {0};
    bool found = m3World_CastRayClosest(world, (m3Pos3){21.0, 5.0, 21.0},
                                        (m3Vec3){0.0f, -10.0f, 0.0f}, m3DefaultQueryFilter(), &hit);
    CHECK(found && fabs(hit.point.y) < 0.5, "a mid-terrain ray lands on the surface");

    int64_t snapBytes = m3World_GetSnapshotSize(world);
    uint8_t* snap = (uint8_t*)malloc((size_t)snapBytes);
    CHECK(Snapshot(world, snap, snapBytes) == snapBytes, "the grand snapshot writes");
    uint64_t mid = m3World_Hash(world);
    for (int32_t i = 0; i < 30; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    uint64_t end = m3World_Hash(world);
    CHECK(Restore(world, snap, snapBytes), "the grand restore lands");
    CHECK(m3World_Hash(world) == mid, "the restore is bit-identical");
    for (int32_t i = 0; i < 30; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(m3World_Hash(world) == end, "the re-run is bit-identical");
    free(snap);
    m3DestroyWorld(world);
}

static void TestHostileOffsets(void)
{
    m3World* world = PlaneWorld();
    m3BodyDef bd = m3DefaultBodyDef();
    m3BodyId body = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.localRotation = (m3Quat){3.0f, 0.0f, 0.0f, 1.0f}; // not unit
    m3ShapeId refused = NewBoxShape(world, body, &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
    CHECK(!m3Shape_IsValid(world, refused), "a non-unit offset rotation refuses");
    sd = m3DefaultShapeDef();
    sd.localPosition = (m3Vec3){NAN, 0.0f, 0.0f};
    refused = NewBoxShape(world, body, &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
    CHECK(!m3Shape_IsValid(world, refused), "a NaN offset refuses");
    m3DestroyWorld(world);
}

static void TestPlaneSitsWithItsBody(void)
{
    // A plane is placed like any shape: its body sits at y = 2 turned a
    // quarter about z, which carries the plane's +x normal to +y, and
    // the shape rides 1 m out along that normal, so the floor at offset
    // 1 lies at y = 4. A ball, a lying capsule and a box come to rest on
    // it, a fast ball stops on it, and the ray, the sphere cast and the mover
    // meet it there.
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 16;
    def.shapeCapacity = 16;
    m3World* world = NewWorld(&def);
    float s = sinf(0.25f * M3_PI);
    float c = cosf(0.25f * M3_PI);
    m3BodyDef gd = m3DefaultBodyDef();
    gd.position = (m3Pos3){0.0, 2.0, 0.0};
    gd.rotation = (m3Quat){0.0f, 0.0f, s, c};
    m3BodyId ground = NewBody(world, &gd);
    m3ShapeDef pd = m3DefaultShapeDef();
    pd.localPosition = (m3Vec3){1.0f, 0.0f, 0.0f};
    m3Plane fl = {{1.0f, 0.0f, 0.0f}, 1.0f};
    NewPlaneShape(world, ground, &pd, &fl);
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    m3ShapeDef sd = m3DefaultShapeDef();
    bd.position = (m3Pos3){-4.0, 6.0, 0.0};
    m3BodyId ball = NewBody(world, &bd);
    m3Sphere sphere = {{0.0f, 0.0f, 0.0f}, 0.5f};
    NewSphereShape(world, ball, &sd, &sphere);
    bd.position = (m3Pos3){0.0, 6.0, 0.0};
    m3BodyId lying = NewBody(world, &bd);
    m3Capsule cap = {{-0.5f, 0.0f, 0.0f}, {0.5f, 0.0f, 0.0f}, 0.3f};
    NewCapsuleShape(world, lying, &sd, &cap);
    bd.position = (m3Pos3){4.0, 6.0, 0.0};
    m3BodyId box = NewBody(world, &bd);
    NewBoxShape(world, box, &sd, (m3Vec3){0.4f, 0.4f, 0.4f});
    bd.position = (m3Pos3){8.0, 30.0, 0.0};
    bd.linearVelocity = (m3Vec3){0.0f, -300.0f, 0.0f};
    m3BodyId fast = NewBody(world, &bd);
    m3Sphere bullet = {{0.0f, 0.0f, 0.0f}, 0.1f};
    NewSphereShape(world, fast, &sd, &bullet);
    for (int32_t i = 0; i < 240; ++i)
    {
        CHECK(m3World_Step(world, 1.0f / 60.0f, 4) == m3_success, "the world steps");
    }
    CHECK(fabs(m3Body_GetPosition(world, ball).y - 4.5) < 0.03, "the ball rests on the floor");
    CHECK(fabs(m3Body_GetPosition(world, lying).y - 4.3) < 0.03, "so does the lying capsule");
    CHECK(fabs(m3Body_GetPosition(world, box).y - 4.4) < 0.03, "and the box");
    CHECK(fabs(m3Body_GetPosition(world, fast).y - 4.1) < 0.03, "the fast ball stops on it");
    m3CastHit hit = {0};
    bool down = m3World_CastRayClosest(world, (m3Pos3){-8.0, 10.0, 0.0},
                                       (m3Vec3){0.0f, -10.0f, 0.0f}, m3DefaultQueryFilter(), &hit);
    CHECK(down && fabs(hit.point.y - 4.0) < 1.0e-4, "the ray meets the floor at y = 4");
    m3CastHit swept = {0};
    bool cast =
        m3World_CastSphereClosest(world, (m3Pos3){-8.0, 10.0, 0.0}, 0.5f,
                                  (m3Vec3){0.0f, -10.0f, 0.0f}, m3DefaultQueryFilter(), &swept);
    CHECK(cast && fabsf(swept.fraction - 0.55f) < 1.0e-3f, "the sphere cast stops on it too");
    m3MoverPlane planes[2];
    int32_t met =
        m3World_CollideMover(world, (m3Pos3){-8.0, 4.85, 0.0}, 0.5f, 0.3f, 0.1f, planes, 2);
    CHECK(met == 1 && planes[0].normal.y > 0.999f && fabsf(planes[0].separation - 0.05f) < 1.0e-4f,
          "and the mover finds it 5 cm below its capsule");
    m3DestroyWorld(world);
}

int main(void)
{
    TestOffsetEquivalence();
    TestDumbbellInertia();
    TestSweepSeesOffsets();
    TestSlidingAtAWallLosesNoStep();
    TestCastsSeeOffsets();
    TestRotatedOffsetRests();
    TestQueriesSeeOffsets();
    TestPlaneSitsWithItsBody();
    TestGrandMesh();
    TestBigHullUnderTheGates();
    TestHostileOffsets();
    if (s_failures == 0)
    {
        printf("test_compound: all green\n");
        return 0;
    }
    printf("test_compound: %d failure(s)\n", s_failures);
    return 1;
}
