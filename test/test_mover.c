// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The mover toolkit gate: pure capsule casts, contact plane
// collection, and the plane accumulator. Nothing here mutates a
// world: the hash fence proves it.

#include "helpers.h"
#include "test_harness.h"

#include "maul3d/body.h"
#include "maul3d/shape.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

// Motion locks from bits 0..5: linear x, y, z, then angular x, y, z.
static m3MotionLocks Locks(uint32_t bits)
{
    m3MotionLocks l = {(bits & 0x01u) != 0, (bits & 0x02u) != 0, (bits & 0x04u) != 0,
                       (bits & 0x08u) != 0, (bits & 0x10u) != 0, (bits & 0x20u) != 0};
    return l;
}

static void TestRigidWalkerRecipe(void)
{
    // The rigid character RECIPE on the public API alone: a
    // dynamic capsule with angular locks, steered by forces toward
    // a target speed, grounded by a ray. It crosses the yard
    // upright and stops when told; docs/user/character.md documents
    // exactly this loop.
    m3WorldDef wd = m3DefaultWorldDef();
    wd.bodyCapacity = 8;
    wd.shapeCapacity = 8;
    m3World* world = NewWorld(&wd);
    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &gd);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3Plane floor = {{0.0f, 1.0f, 0.0f}, 0.0f};
    NewPlaneShape(world, ground, &sd, &floor);
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){0.0, 1.0, 0.0};
    m3BodyId hero = NewBody(world, &bd);
    m3ShapeDef hs = m3DefaultShapeDef();
    hs.density = 985.0f;
    // Frictionless BY RECIPE: an externally-forced capsule loses a
    // tug of war against static friction (0.42 mix here holds 2290
    // N against a 2000 N drive and the walker stands still); the
    // drive does the braking too, the classic controller contract.
    hs.friction = 0.0f;
    m3Capsule cap = {{0.0f, -0.5f, 0.0f}, {0.0f, 0.5f, 0.0f}, 0.35f};
    NewCapsuleShape(world, hero, &hs, &cap);
    m3Body_SetMotionLocks(world, hero, Locks(0x38)); // angular x, y, z: upright
    float mass = 556.0f;                             // the capsule at density 985

    for (int32_t i = 0; i < 300; ++i)
    {
        m3Vec3 v = m3Body_GetLinearVelocity(world, hero);
        float want = i < 180 ? 3.0f : 0.0f; // walk, then halt
        // Grounding via the mover toolkit itself: collect the
        // contact planes around the body's own capsule and look
        // for an upward-facing one that is NOT our own shape (a
        // ray would first find our own hull; the plane list makes
        // the self-filter one comparison).
        m3MoverPlane gp[8];
        int32_t gn =
            m3World_CollideMover(world, m3Body_GetPosition(world, hero), 0.5f, 0.36f, 0.05f, gp, 8);
        int onGround = 0;
        for (int32_t g = 0; g < gn; ++g)
        {
            if (gp[g].normal.y > 0.7f &&
                m3Shape_GetBody(world, gp[g].shapeId).index1 != hero.index1)
            {
                onGround = 1;
            }
        }
        if (onGround)
        {
            // The capsule weighs ~556 kg at this density: budget
            // the drive like a real actuator, not a wish.
            float fx = mass * (want - v.x) * 10.0f;
            fx = fx > 2000.0f ? 2000.0f : (fx < -2000.0f ? -2000.0f : fx);
            m3Body_ApplyForce(world, hero, (m3Vec3){fx, 0.0f, 0.0f});
        }
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    m3Pos3 p = m3Body_GetPosition(world, hero);
    m3Vec3 v = m3Body_GetLinearVelocity(world, hero);
    CHECK(p.x > 4.0, "the walker crosses the yard");
    CHECK(fabsf(v.x) < 0.3f, "the walker halts when told");
    CHECK(p.y > 0.7 && p.y < 1.1, "the walker stays upright on its locks");
    m3Quat q = m3Body_GetRotation(world, hero);
    CHECK(fabsf(q.x) + fabsf(q.y) + fabsf(q.z) < 0.01f, "no tumble ever leaked in");
    m3DestroyWorld(world);
}

// A mover resting 1 cm above a static surface gets one plane from it,
// pointing up, whatever the surface is: a mesh, a height field grid, a
// voxel slab or a box. Each surface's body origin sits off the mover,
// where a point proxy of the surface once stood for all of it.
static void TestPlanesFromEverySurface(void)
{
    static const m3Vec3 quad[4] = {
        {0.0f, 0.0f, 0.0f}, {60.0f, 0.0f, 0.0f}, {60.0f, 0.0f, 60.0f}, {0.0f, 0.0f, 60.0f}};
    static const uint16_t tris[6] = {0, 2, 1, 0, 3, 2};
    static float flat[64 * 64];
    static uint8_t slab[16 * 16 * 16];
    memset(slab, 0, sizeof(slab));
    for (int32_t i = 0; i < 16 * 16; ++i)
    {
        slab[i % 16 + 16 * 16 * (i / 16)] = 1; // the bottom layer, y 0 to 4
    }
    const float tops[4] = {0.0f, 0.0f, 4.0f, 0.5f};
    for (int32_t kind = 0; kind < 4; ++kind)
    {
        m3WorldDef wd = m3DefaultWorldDef();
        m3World* world = NewWorld(&wd);
        m3BodyDef gd = m3DefaultBodyDef();
        gd.position = (m3Pos3){-30.0, 0.0, -30.0};
        m3BodyId ground = NewBody(world, &gd);
        m3ShapeDef sd = m3DefaultShapeDef();
        m3ShapeId surface = m3_nullShapeId;
        if (kind == 0)
        {
            surface = NewMeshShape(world, ground, &sd, quad, 4, tris, 2);
        }
        else if (kind == 1)
        {
            surface = NewHeightFieldShape(world, ground, &sd, flat, 64, 64, 1.0f);
        }
        else if (kind == 2)
        {
            surface = NewVoxelChunkShape(world, ground, &sd, slab, NULL, 4.0f);
        }
        else
        {
            surface = NewBoxShape(world, ground, &sd, (m3Vec3){60.0f, 0.5f, 60.0f});
        }
        m3MoverPlane planes[4];
        int32_t count = m3World_CollideMover(world, (m3Pos3){0.0, (double)tops[kind] + 1.41, 0.0},
                                             1.0f, 0.4f, 0.05f, planes, 4);
        CHECK(count == 1 && planes[0].shapeId.index1 == surface.index1 &&
                  planes[0].normal.y > 0.99f && fabsf(planes[0].separation - 0.01f) < 1.0e-4f,
              "a mover above a static surface gets its plane");
        m3DestroyWorld(world);
    }
}

// A mover whose middle is inside a shape gets the least way out and its depth:
// of a wall the nearer side, not over it, and under what comes down on its head.
static void TestInsideAShape(void)
{
    static const struct
    {
        m3Vec3 half; // of a box; with no height a ball of half.x, with no depth a rod along z,
                     // or upright with a mover that is a ball
        m3Vec3 at;
        m3Vec3 way;
        float separation;
        const char* what;
    } cases[] = {
        {{0.1f, 2.0f, 2.0f}, {-0.03f, 0.0f, 0.5f}, {1.0f, 0.0f, 0.0f}, -0.37f, "a wall's side"},
        {{0.1f, 2.0f, 2.0f}, {0.03f, 1.5f, 0.5f}, {-1.0f, 0.0f, 0.0f}, -0.37f, "its other side"},
        {{2.0f, 0.25f, 2.0f}, {0.2f, 0.5f, 0.0f}, {0.0f, -1.0f, 0.0f}, -0.45f, "under a lift"},
        {{2.0f, 0.25f, 2.0f}, {0.2f, -0.5f, 0.0f}, {0.0f, 1.0f, 0.0f}, -0.45f, "onto a floor"},
        {{0.2f, 0.0f, 0.0f}, {0.0f, 0.1f, 0.0f}, {1.0f, 0.0f, 0.0f}, -0.5f, "beside a ball"},
        {{0.2f, 1.0f, 0.0f}, {0.0f, 0.1f, 0.0f}, {1.0f, 0.0f, 0.0f}, -0.5f, "beside a rod"},
        {{0.2f, -1.0f, 0.0f}, {0.0f, 0.3f, 0.0f}, {1.0f, 0.0f, 0.0f}, -0.5f, "a ball in a rod"},
    };
    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i)
    {
        m3WorldDef wd = m3DefaultWorldDef();
        m3World* world = NewWorld(&wd);
        m3BodyDef bd = m3DefaultBodyDef();
        m3Vec3 at = cases[i].at;
        bd.position = (m3Pos3){(double)at.x, (double)at.y, (double)at.z};
        m3BodyId body = NewBody(world, &bd);
        m3ShapeDef sd = m3DefaultShapeDef();
        m3Vec3 half = cases[i].half;
        if (half.y == 0.0f)
        {
            m3Sphere ball = {{0.0f, 0.0f, 0.0f}, half.x};
            NewSphereShape(world, body, &sd, &ball);
        }
        else if (half.z == 0.0f)
        {
            m3Capsule rod = {{0.0f, 0.0f, -half.y}, {0.0f, 0.0f, half.y}, half.x};
            if (half.y < 0.0f)
            {
                rod = (m3Capsule){{0.0f, half.y, 0.0f}, {0.0f, -half.y, 0.0f}, half.x};
            }
            NewCapsuleShape(world, body, &sd, &rod);
        }
        else
        {
            NewBoxShape(world, body, &sd, half);
        }
        m3MoverPlane plane;
        int32_t count = m3World_CollideMover(world, (m3Pos3){0.0, 0.0, 0.0},
                                             half.y < 0.0f ? 0.0f : 0.4f, 0.3f, 0.05f, &plane, 1);
        float along = m3Dot3(plane.normal, cases[i].way);
        bool round = half.y == 0.0f || half.z == 0.0f; // either side is as near
        CHECK(count == 1 && (round ? fabsf(along) : along) > 0.999f, cases[i].what);
        CHECK(fabsf(plane.separation - cases[i].separation) < 1.0e-4f, cases[i].what);
        m3DestroyWorld(world);
    }
}

// A way out that ends in another shape is none. Near the seam of two boxes of a
// floor the nearest side of each leads into the other, and the mover has to come
// out on top; a wall that stands in the floor still lets it out at its side.
static void TestWayOutIntoAnother(void)
{
    for (int32_t i = 0; i < 3; ++i)
    {
        m3WorldDef wd = m3DefaultWorldDef();
        m3World* world = NewWorld(&wd);
        m3ShapeDef sd = m3DefaultShapeDef();
        m3BodyId body = m3_nullBodyId;
        for (int32_t k = 0; k < (i == 2 ? 1 : 2); ++k)
        {
            m3BodyDef bd = m3DefaultBodyDef();
            bd.position = (m3Pos3){i == 2 ? 0.0 : (double)k - 0.5, -0.5, 0.0};
            if (i == 1 && k == 1)
            {
                sd.localPosition.x = 1.0f; // two boxes of one body
            }
            else
            {
                body = NewBody(world, &bd);
            }
            NewBoxShape(world, body, &sd, (m3Vec3){i == 2 ? 3.0f : 0.5f, 0.5f, 3.0f});
        }
        if (i == 2)
        {
            m3BodyDef bd = m3DefaultBodyDef();
            bd.position = (m3Pos3){0.0, 1.0, 0.0};
            NewBoxShape(world, NewBody(world, &bd), &sd, (m3Vec3){0.1f, 2.0f, 2.0f});
        }
        m3Pos3 at = {0.05, 0.2, 0.0}; // 0.2 m of the line under the floor
        m3MoverPlane planes[4];
        int32_t count = m3World_CollideMover(world, at, 0.4f, 0.3f, 0.02f, planes, 4);
        CHECK(count == 2, "a mover at a seam has a plane of each");
        m3MoverMove out = m3SolveMover((m3Vec3){0.0f, 0.0f, 0.0f}, planes, count);
        CHECK(fabsf(out.translation.y - 0.5f) < 1.0e-4f, "it comes out on top of the floor");
        CHECK(i < 2 || fabsf(out.translation.x - 0.35f) < 1.0e-4f, "and beside the wall");
        m3DestroyWorld(world);
    }
}

// A mover that is pressed into the ground under a ceiling that it does not touch, with no room
// to stand there. It stays below: to come out on the storey above would be a way through every
// ceiling.
static void TestACeilingHolds(void)
{
    m3WorldDef wd = m3DefaultWorldDef();
    m3World* world = NewWorld(&wd);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3BodyDef bd = m3DefaultBodyDef();
    bd.position = (m3Pos3){0.0, -1.5, 0.0};
    NewBoxShape(world, NewBody(world, &bd), &sd, (m3Vec3){3.0f, 1.5f, 3.0f});
    bd.position = (m3Pos3){0.0, 1.35, 0.0}; // from 1.3 m up; the mover is 1.4 m tall
    NewBoxShape(world, NewBody(world, &bd), &sd, (m3Vec3){3.0f, 0.05f, 3.0f});
    m3Pos3 at = {0.0, 0.35, 0.0};
    for (int32_t i = 0; i < 60; ++i)
    {
        m3MoverPlane planes[4];
        int32_t count = m3World_CollideMover(world, at, 0.4f, 0.3f, 0.02f, planes, 4);
        m3MoverMove move = m3SolveMover((m3Vec3){0.01f, -0.01f, 0.0f}, planes, count);
        at.y += (double)move.translation.y;
    }
    CHECK(at.y > 0.5 && at.y < 0.8, "a mover between ground and ceiling stays there");
    m3DestroyWorld(world);
}

enum
{
    GROUNDS = 5
};

// A slope of 20 or of 40 degrees, tiles, a slope of tiles, or a floor with a wall: a mover at the
// origin is `gap` off each of them. Returns where it stands.
static m3Pos3 LayGround(m3World* world, int32_t kind, float gap)
{
    const float turns[GROUNDS] = {20.0f, 40.0f, 0.0f, 20.0f, 0.0f};
    float turn = turns[kind] * M3_PI / 180.0f;
    float c = cosf(turn);
    float s = sinf(turn);
    bool tiles = kind == 2 || kind == 3;
    m3ShapeDef sd = m3DefaultShapeDef();
    m3BodyDef bd = m3DefaultBodyDef();
    bd.rotation = (m3Quat){0.0f, 0.0f, sinf(0.5f * turn), cosf(0.5f * turn)};
    for (int32_t i = 0; i < (tiles ? 25 : 1); ++i)
    {
        int32_t row = i / 5;
        float x = tiles ? 0.5f * (float)(i % 5 - 2) + 0.03f : 0.0f;
        float z = tiles ? 0.5f * (float)(row - 2) + 0.02f : 0.0f;
        float half = tiles ? 0.25f : 5.0f;
        bd.position = (m3Pos3){(double)(x * c + 0.5f * s), (double)(x * s - 0.5f * c), (double)z};
        NewBoxShape(world, NewBody(world, &bd), &sd, (m3Vec3){half, 0.5f, half});
    }
    if (kind == 4)
    {
        bd.rotation = (m3Quat){0.0f, 0.0f, 0.0f, 1.0f};
        bd.position = (m3Pos3){(double)(-0.8f - gap), 2.0, 0.0};
        NewBoxShape(world, NewBody(world, &bd), &sd, (m3Vec3){0.5f, 2.0f, 5.0f});
    }
    return (m3Pos3){0.0, (double)(0.4f + (0.3f + gap) / c), 0.0};
}

typedef enum Own
{
    OWN_NONE,
    OWN_KINEMATIC,
    OWN_DYNAMIC,
    OWN_BEHIND, // by half a radius
    OWN_FAR,    // by nearly a radius, past which the mover is no longer in it
    OWN_TALL,   // twice as tall, on the same feet: the mover has just crouched
    OWN_BOX,    // a box around the mover, turned by 45 degrees
    OWN_SHAPES, // three balls and a sword
    OWN_KINDS
} Own;

// The body that a game gives a mover 1.4 m tall, at the same place.
static m3BodyId GiveBody(m3World* world, m3Pos3 at, Own own)
{
    m3ShapeDef sd = m3DefaultShapeDef();
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = own == OWN_DYNAMIC ? m3_dynamicBody : m3_kinematicBody;
    bd.position = at;
    bd.position.x += own == OWN_BEHIND ? 0.15 : 0.0;
    bd.position.z += own == OWN_FAR ? 0.29 : 0.0;
    bd.rotation = own == OWN_BOX ? (m3Quat){0.0f, 0.38268343f, 0.0f, 0.92387953f} : bd.rotation;
    m3BodyId body = NewBody(world, &bd);
    if (own == OWN_BOX)
    {
        NewBoxShape(world, body, &sd, (m3Vec3){0.3f, 0.7f, 0.3f});
    }
    else if (own == OWN_SHAPES)
    {
        for (int32_t i = -1; i < 2; ++i)
        {
            m3Sphere ball = {{0.0f, 0.4f * (float)i, 0.0f}, 0.3f};
            NewSphereShape(world, body, &sd, &ball);
        }
        sd.localPosition = (m3Vec3){0.6f, 0.2f, 0.0f};
        NewBoxShape(world, body, &sd, (m3Vec3){0.35f, 0.02f, 0.02f});
    }
    else
    {
        m3Capsule capsule = {
            {0.0f, -0.4f, 0.0f}, {0.0f, own == OWN_TALL ? 1.8f : 0.4f, 0.0f}, 0.3f};
        NewCapsuleShape(world, body, &sd, &capsule);
    }
    return body;
}

enum
{
    OWN_PLANES = 16
};

// The planes of a mover without those of the body of its own that it may have.
static int32_t PlanesBesideItsOwn(int32_t ground, float gap, Own own, m3MoverPlane* planes)
{
    m3WorldDef wd = m3DefaultWorldDef();
    m3World* world = NewWorld(&wd);
    m3Pos3 at = LayGround(world, ground, gap);
    m3BodyId self = own == OWN_NONE ? m3_nullBodyId : GiveBody(world, at, own);
    int32_t count = m3World_CollideMover(world, at, 0.4f, 0.3f, 0.02f, planes, OWN_PLANES);
    int32_t kept = 0;
    for (int32_t i = 0; i < count && i < OWN_PLANES; ++i)
    {
        if (own == OWN_NONE || m3Shape_GetBody(world, planes[i].shapeId).index1 != self.index1)
        {
            planes[kept] = planes[i];
            kept += 1;
        }
    }
    CHECK(own == OWN_NONE || kept < count, "the mover's own body gives a plane as well");
    m3DestroyWorld(world);
    return kept;
}

// A game gives its character a body of its own, so that the world feels it, and leaves that out
// of the planes. The character then stands on everything as one without a body does, to the bit:
// what moves must not decide where the way out is.
static void TestABodyOfItsOwn(void)
{
    const float gaps[4] = {0.004f, -0.0005f, -0.002f, -0.05f};
    for (int32_t i = 0; i < GROUNDS * 4; ++i)
    {
        int32_t ground = i / 4;
        m3MoverPlane alone[OWN_PLANES];
        int32_t want = PlanesBesideItsOwn(ground, gaps[i % 4], OWN_NONE, alone);
        for (Own own = OWN_KINEMATIC; own < OWN_KINDS; own = (Own)(own + 1))
        {
            m3MoverPlane planes[OWN_PLANES];
            int32_t count = PlanesBesideItsOwn(ground, gaps[i % 4], own, planes);
            bool same = want > 0 && count == want;
            for (int32_t k = 0; k < want && same; ++k)
            {
                m3Vec3 off = m3Sub3(planes[k].normal, alone[k].normal);
                same = planes[k].shapeId.index1 == alone[k].shapeId.index1 &&
                       m3Dot3(off, off) == 0.0f && planes[k].separation == alone[k].separation;
            }
            CHECK(same, "a mover with a body of its own stands as one without");
        }
    }
}

// A door that moves presses a mover against a wall. Each gives its own plane, and the solver finds
// a place between them: the mover goes through neither.
static void TestADoorAndAWall(void)
{
    m3WorldDef wd = m3DefaultWorldDef();
    m3World* world = NewWorld(&wd);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3BodyDef bd = m3DefaultBodyDef();
    bd.position = (m3Pos3){-1.25, 0.0, 0.0};
    NewBoxShape(world, NewBody(world, &bd), &sd, (m3Vec3){1.0f, 2.0f, 2.0f});
    bd.type = m3_kinematicBody;
    bd.position = (m3Pos3){0.22, 0.0, 0.0};
    NewBoxShape(world, NewBody(world, &bd), &sd, (m3Vec3){0.02f, 1.0f, 0.5f});
    m3MoverPlane planes[4];
    int32_t count =
        m3World_CollideMover(world, (m3Pos3){0.0, 0.0, 0.0}, 0.4f, 0.3f, 0.02f, planes, 4);
    CHECK(count == 2 && planes[0].normal.x > 0.999f && planes[1].normal.x < -0.999f,
          "the wall and the door push against each other");
    m3MoverMove move = m3SolveMover((m3Vec3){0.0f, 0.0f, 0.0f}, planes, count);
    CHECK(m3Length3(move.translation) < 0.11f, "and the mover goes through neither");
    m3DestroyWorld(world);
}

// Two sides that push against each other and lean by a hair open far away.
// The move stays near and is still out of the floor. A true wedge of 30 degrees,
// whose sides open four times as far off as it overlaps them, is left.
static void TestPlanesThatContradict(void)
{
    m3MoverPlane planes[3] = {{m3_nullShapeId, {0.0f, 1.0f, 0.0f}, -0.5f},
                              {m3_nullShapeId, {1.0f, 0.01f, 0.0f}, -0.3f},
                              {m3_nullShapeId, {-1.0f, 0.01f, 0.0f}, -0.2f}};
    m3MoverMove move = m3SolveMover((m3Vec3){0.0f, 0.0f, 0.0f}, planes, 3);
    CHECK(m3Length3(move.translation) < 1.0f, "no way out is tens of meters long");
    CHECK(move.translation.y > 0.499f, "and the floor is left");
    float turn = 15.0f * M3_PI / 180.0f;
    planes[0].normal = (m3Vec3){cosf(turn), sinf(turn), 0.0f};
    planes[1].normal = (m3Vec3){-cosf(turn), sinf(turn), 0.0f};
    planes[0].separation = -0.1f;
    planes[1].separation = -0.1f;
    move = m3SolveMover((m3Vec3){0.0f, 0.0f, 0.0f}, planes, 2);
    CHECK(fabsf(move.translation.y - 0.1f / sinf(turn)) < 1.0e-4f, "a wedge is left at its mouth");
}

static float RandomSigned(uint32_t* state)
{
    *state = *state * 1664525u + 1013904223u;
    return (float)(*state >> 8) / 8388608.0f - 1.0f;
}

// Ground of a few planes that lean by a few degrees, as the corners of tiles give, none of
// them overlapped. Straight up there is always a clear move, so the solver's is clear and no
// further from the wish than the best of those. Where four tiles meet it once gave none, and
// the mover stood there for good.
static void TestPlanesThatHardlyLean(void)
{
    uint32_t state = 7;
    int32_t into = 0;
    int32_t far = 0;
    for (int32_t i = 0; i < 20000; ++i)
    {
        m3MoverPlane planes[4];
        memset(planes, 0, sizeof(planes));
        float lean = i % 2 == 0 ? 0.15f : 0.02f;
        m3Vec3 wish = {0.05f * RandomSigned(&state), -0.05f, 0.05f * RandomSigned(&state)};
        float lift = 0.0f;
        for (int32_t k = 0; k < 4; ++k)
        {
            planes[k].normal = m3Normalize3(
                (m3Vec3){lean * RandomSigned(&state), 1.0f, lean * RandomSigned(&state)});
            planes[k].separation = 0.005f * (1.0f + RandomSigned(&state));
            float gap = planes[k].separation + m3Dot3(planes[k].normal, wish);
            lift = fmaxf(lift, -gap / planes[k].normal.y);
        }
        m3Vec3 d = m3SolveMover(wish, planes, 4).translation;
        for (int32_t k = 0; k < 4; ++k)
        {
            into += planes[k].separation + m3Dot3(planes[k].normal, d) < -2.0e-5f ? 1 : 0;
        }
        far += m3Length3(m3Sub3(d, wish)) > lift + 2.0e-5f ? 1 : 0;
    }
    CHECK(into == 0, "no move goes into the ground");
    CHECK(far == 0, "and none is further from the wish than straight up");
}

int main(void)
{
    TestPlanesThatHardlyLean();
    TestACeilingHolds();
    TestInsideAShape();
    TestPlanesThatContradict();
    TestWayOutIntoAnother();
    TestPlanesFromEverySurface();
    TestABodyOfItsOwn();
    TestADoorAndAWall();
    m3WorldDef wd = m3DefaultWorldDef();
    wd.bodyCapacity = 8;
    wd.shapeCapacity = 8;
    m3World* world = NewWorld(&wd);
    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &gd);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3Plane floor = {{0.0f, 1.0f, 0.0f}, 0.0f};
    NewPlaneShape(world, ground, &sd, &floor);
    gd.position = (m3Pos3){2.0, 1.0, 0.0};
    m3BodyId wallBody = NewBody(world, &gd);
    NewBoxShape(world, wallBody, &sd, (m3Vec3){0.2f, 2.0f, 2.0f});
    gd.position = (m3Pos3){-2.0, 1.0, 0.0};
    m3BodyId sensorBody = NewBody(world, &gd);
    m3ShapeDef sens = m3DefaultShapeDef();
    sens.isSensor = true;
    NewBoxShape(world, sensorBody, &sens, (m3Vec3){0.5f, 2.0f, 2.0f});

    uint64_t before = m3World_Hash(world);

    // Cast: a mover dropped from above strikes the floor.
    m3CastHit hit = {0};
    bool found = m3World_CastMover(world, (m3Pos3){0.0, 3.0, 0.0}, 0.5f, 0.4f,
                                   (m3Vec3){0.0f, -5.0f, 0.0f}, &hit);
    CHECK(found, "the falling mover strikes the floor");
    CHECK(hit.normal.y > 0.9f, "the strike normal points up");

    CHECK(!m3World_CastMover(world, (m3Pos3){0.0, 1.0, 0.0}, 0.5f, 0.4f,
                             (m3Vec3){-5.0f, 0.0f, 0.0f}, &hit),
          "a sensor on the way does not stop a mover");
    CHECK(!m3World_CastMover(world, (m3Pos3){-2.0, 1.0, 0.0}, 0.5f, 0.4f,
                             (m3Vec3){-5.0f, 0.0f, 0.0f}, &hit),
          "nor does one around it");
    CHECK(m3World_CastCapsuleClosest(world, (m3Pos3){0.0, 1.0, 0.0}, (m3Vec3){0.0f, -0.5f, 0.0f},
                                     (m3Vec3){0.0f, 0.5f, 0.0f}, 0.4f, (m3Vec3){-5.0f, 0.0f, 0.0f},
                                     m3DefaultQueryFilter(), &hit),
          "a query's cast still finds it");

    // Collide: standing on the floor beside the wall yields both
    // planes; the sensor contributes nothing.
    m3MoverPlane planes[8];
    int32_t n = m3World_CollideMover(world, (m3Pos3){1.35, 0.9, 0.0}, 0.5f, 0.4f, 0.05f, planes, 8);
    CHECK(n == 2, "floor and wall each contribute one plane");
    int sawFloor = 0;
    int sawWall = 0;
    for (int32_t i = 0; i < n; ++i)
    {
        if (planes[i].normal.y > 0.9f)
        {
            sawFloor = 1;
        }
        if (planes[i].normal.x < -0.9f)
        {
            sawWall = 1;
        }
    }
    CHECK(sawFloor && sawWall, "the planes face out of their shapes");
    int32_t nSensor =
        m3World_CollideMover(world, (m3Pos3){-2.0, 0.92, 0.0}, 0.5f, 0.4f, 0.05f, planes, 8);
    CHECK(nSensor == 1 && planes[0].normal.y > 0.9f,
          "a sensor is invisible; only the floor speaks");

    // Solve: a downhill-and-forward wish against the floor plane
    // keeps its slide and loses its sink.
    m3MoverPlane fp;
    fp.normal = (m3Vec3){0.0f, 1.0f, 0.0f};
    fp.separation = 0.0f;
    fp.shapeId = m3_nullShapeId;
    m3MoverMove solved = m3SolveMover((m3Vec3){1.0f, -0.5f, 0.0f}, &fp, 1);
    CHECK(fabsf(solved.translation.x - 1.0f) < 1.0e-5f, "the slide survives");
    CHECK(solved.translation.y > -1.0e-5f, "the sink is absorbed");
    CHECK(solved.pressed == 1u, "the floor is pressed");

    // The corner: two planes leave only the free axis.
    m3MoverPlane corner[3];
    corner[0] = fp;
    corner[1].normal = (m3Vec3){-1.0f, 0.0f, 0.0f};
    corner[1].separation = 0.0f;
    corner[1].shapeId = m3_nullShapeId;
    solved = m3SolveMover((m3Vec3){1.0f, -0.5f, 0.7f}, corner, 2);
    CHECK(solved.translation.x < 1.0e-5f && solved.translation.y > -1.0e-5f &&
              fabsf(solved.translation.z - 0.7f) < 1.0e-5f,
          "the corner leaves only the free axis");

    // Three walls meeting at a corner of a box stop every component that
    // points into them; the velocity clip keeps what slides.
    corner[2].normal = (m3Vec3){0.0f, 0.0f, -1.0f};
    corner[2].separation = 0.0f;
    corner[2].shapeId = m3_nullShapeId;
    solved = m3SolveMover((m3Vec3){1.0f, -0.5f, 0.7f}, corner, 3);
    CHECK(fabsf(solved.translation.x) < 1.0e-5f && fabsf(solved.translation.y) < 1.0e-5f &&
              fabsf(solved.translation.z) < 1.0e-5f,
          "a box corner stops the move entirely");
    m3Vec3 slide = m3ClipMoverVelocity((m3Vec3){1.0f, -0.5f, -0.3f}, corner, 3, solved.pressed);
    CHECK(fabsf(slide.x) < 1.0e-5f && fabsf(slide.y) < 1.0e-5f && fabsf(slide.z + 0.3f) < 1.0e-5f,
          "the clip keeps the part that leaves the corner");

    CHECK(m3World_Hash(world) == before, "the toolkit moved no bits");
    m3DestroyWorld(world);
    TestRigidWalkerRecipe();
    if (s_failures == 0)
    {
        printf("test_mover: all passed\n");
        return 0;
    }
    printf("test_mover: %d FAILURES\n", s_failures);
    return 1;
}
