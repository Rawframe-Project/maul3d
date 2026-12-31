// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Bodies over the seams of grounds laid edge to edge: a level seam
// stops nothing, and steps, walls and hits beside a seam still count.

#include "helpers.h"
#include "test_harness.h"

#include "maul3d/shape.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static m3World* MakeWorld(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 32;
    def.shapeCapacity = 32;
    return NewWorld(&def);
}

static void StepN(m3World* world, int32_t steps)
{
    for (int32_t i = 0; i < steps; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
}

typedef enum Mover
{
    MOVER_BALL,
    MOVER_ROLLING,
    MOVER_UPRIGHT,
    MOVER_CRATE,
    MOVER_TURNED, // a crate that slides with a corner first
    MOVERS,
} Mover;

// What every other tile of a floor is; the others are boxes.
typedef enum OddTile
{
    ODD_BOX,
    ODD_LIFT,  // a box on a kinematic body of its own
    ODD_RAFT,  // on a dynamic one, heavy and out of gravity
    ODD_MESH,  // a sheet of eight triangles
    ODD_FIELD, // a height field
    ODD_TILES,
} OddTile;

static void AddOddTile(m3World* world, m3BodyId floor, OddTile odd, m3Vec3 center)
{
    m3ShapeDef sd = m3DefaultShapeDef();
    const m3Vec3 half = {0.5f, 0.5f, 2.0f};
    if (odd == ODD_LIFT || odd == ODD_RAFT)
    {
        m3BodyDef bd = m3DefaultBodyDef();
        bd.type = odd == ODD_LIFT ? m3_kinematicBody : m3_dynamicBody;
        bd.gravityScale = 0.0f;
        bd.enableSleep = false;
        bd.position = (m3Pos3){(double)center.x, (double)center.y, (double)center.z};
        sd.density = 100000.0f;
        sd.categoryBits = 2; // beside each other the tiles do not touch
        sd.maskBits = 4;
        NewBoxShape(world, NewBody(world, &bd), &sd, half);
        return;
    }
    if (odd == ODD_BOX)
    {
        sd.localPosition = center;
        NewBoxShape(world, floor, &sd, half);
        return;
    }
    // Two cells of half a meter by eight.
    sd.localPosition = (m3Vec3){center.x - 0.5f, center.y + 0.5f, center.z - 2.0f};
    if (odd == ODD_FIELD)
    {
        float heights[27] = {0.0f};
        NewHeightFieldShape(world, floor, &sd, heights, 3, 9, 0.5f);
        return;
    }
    m3Vec3 corners[10];
    uint16_t indices[24];
    for (int32_t i = 0; i < 10; ++i)
    {
        corners[i] = (m3Vec3){(float)(i % 2), 0.0f, (float)(i / 2)};
    }
    for (int32_t i = 0; i < 4; ++i)
    {
        const int32_t a = 2 * i;
        const int32_t quad[6] = {a, a + 2, a + 1, a + 1, a + 2, a + 3};
        for (int32_t k = 0; k < 6; ++k)
        {
            indices[6 * i + k] = (uint16_t)quad[k];
        }
    }
    NewMeshShape(world, floor, &sd, corners, 10, indices, 8);
}

// A floor of tiles 1 m long from -2 to 12 m, and a ball, a capsule that
// rolls or one that slides upright, or a crate that slides over it from the
// middle of a tile.
typedef struct TileRun
{
    m3World* world;
    m3BodyId body;
    double rest; // the height it began at
    double highest;
} TileRun;

// Puts the mover's shape on its body.
static void AddMover(TileRun* run, Mover mover, float radius)
{
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.categoryBits = 4;
    if (mover == MOVER_BALL)
    {
        m3Sphere ball = {{0.0f, 0.0f, 0.0f}, radius};
        NewSphereShape(run->world, run->body, &sd, &ball);
        return;
    }
    if (mover == MOVER_CRATE || mover == MOVER_TURNED)
    {
        sd.friction = 0.0f;
        NewBoxShape(run->world, run->body, &sd, (m3Vec3){0.3f, radius, 0.2f});
        return;
    }
    m3Vec3 end = mover == MOVER_ROLLING ? (m3Vec3){0.0f, 0.0f, 0.5f} : (m3Vec3){0.0f, 0.5f, 0.0f};
    if (mover == MOVER_UPRIGHT)
    {
        m3MotionLocks locks = {false, false, false, true, true, true};
        m3Body_SetMotionLocks(run->world, run->body, locks);
        sd.friction = 0.0f;
    }
    m3Capsule capsule = {m3Neg3(end), end, radius};
    NewCapsuleShape(run->world, run->body, &sd, &capsule);
}

// Every other tile is odd, and raised by ledge. The floor moves at
// floorSpeed.
static void AddTiles(m3World* world, OddTile odd, float ledge, float floorSpeed)
{
    m3BodyDef bd = m3DefaultBodyDef();
    if (floorSpeed != 0.0f)
    {
        bd.type = m3_kinematicBody;
        bd.linearVelocity = (m3Vec3){floorSpeed, 0.0f, 0.0f};
    }
    m3BodyId floor = NewBody(world, &bd);
    for (int32_t i = -2; i < 12; ++i)
    {
        bool isOdd = (i & 1) != 0;
        AddOddTile(world, floor, isOdd ? odd : ODD_BOX,
                   (m3Vec3){(float)i + 0.5f, (isOdd ? ledge : 0.0f) - 0.5f, 0.0f});
    }
}

// The mover is made before the tiles or after them, so that it is the first or
// the second shape of its contacts.
static TileRun RunOverTiles(Mover mover, float speed, OddTile odd, float ledge, float floorSpeed,
                            bool moverFirst)
{
    const float radius = 0.3f;
    m3WorldDef def = m3DefaultWorldDef();
    def.meshCapacity = 8;
    TileRun run = {NewWorld(&def), {0}, 0.0, 0.0};
    if (!moverFirst)
    {
        AddTiles(run.world, odd, ledge, floorSpeed);
    }
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.enableSleep = false;
    run.rest = (double)radius + (mover == MOVER_UPRIGHT ? 0.5 : 0.0);
    bd.position = (m3Pos3){0.5, run.rest, 0.1};
    bd.linearVelocity = (m3Vec3){speed + floorSpeed, 0.0f, 0.0f};
    if (mover == MOVER_TURNED)
    {
        bd.rotation = (m3Quat){0.0f, 0.3826834f, 0.0f, 0.9238795f};
    }
    if (mover == MOVER_BALL || mover == MOVER_ROLLING)
    {
        bd.angularVelocity = (m3Vec3){0.0f, 0.0f, -speed / radius};
    }
    run.body = NewBody(run.world, &bd);
    AddMover(&run, mover, radius);
    if (moverFirst)
    {
        AddTiles(run.world, odd, ledge, floorSpeed);
    }
    return run;
}

static void StepRun(TileRun* run, int32_t steps)
{
    for (int32_t i = 0; i < steps; ++i)
    {
        (void)m3World_Step(run->world, 1.0f / 60.0f, 4);
        run->highest = fmax(run->highest, m3Body_GetPosition(run->world, run->body).y - run->rest);
    }
}

// Balls, capsules and crates go over a floor of tiles as over one box, at their
// speed and at their height: over tiles of every kind, over ledges of 3 mm
// and on a floor that moves.
static void TestBodiesPassLevelSeams(void)
{
    static const float speeds[3] = {0.5f, 1.0f, 4.0f};
    for (int32_t n = 0; n < 2 * 3 * (ODD_TILES + 2) * MOVERS; ++n)
    {
        int32_t i = n / 2;
        bool first = n % 2 != 0;
        float speed = speeds[i % 3];
        int32_t kind = i / 3 % (ODD_TILES + 2);
        OddTile odd = kind < ODD_TILES ? (OddTile)kind : ODD_BOX;
        float ledge = kind == ODD_TILES ? 0.003f : 0.0f;
        float floorSpeed = kind == ODD_TILES + 1 ? 3.0f : 0.0f;
        TileRun run =
            RunOverTiles((Mover)(i / (3 * (ODD_TILES + 2))), speed, odd, ledge, floorSpeed, first);
        StepRun(&run, speed < 3.0f ? 300 : 120);
        float kept = m3Body_GetLinearVelocity(run.world, run.body).x - floorSpeed;
        // A ledge lifts a crate by its front, which at half a meter a second
        // costs it a twentieth.
        float slack = ledge > 0.0f && i / (3 * (ODD_TILES + 2)) >= MOVER_CRATE ? 0.06f : 0.01f;
        CHECK(fabsf(kept - speed) < slack * speed, "a level seam takes no speed");
        CHECK(run.highest < (double)ledge + 0.001, "and throws nothing up");
        m3DestroyWorld(run.world);
    }
}

// A floor for x < 0, and beside it a slab whose top is higher by step, of
// the given type, with a belt that runs along z.
static m3BodyId AddFloorAndSlab(m3World* world, m3BodyType type, float step, float belt)
{
    m3BodyDef bd = m3DefaultBodyDef();
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.localPosition = (m3Vec3){-1.0f, -0.5f, 0.0f};
    NewBoxShape(world, NewBody(world, &bd), &sd, (m3Vec3){1.0f, 0.5f, 2.0f});
    bd.type = type;
    bd.gravityScale = 0.0f;
    m3BodyId slab = NewBody(world, &bd);
    sd.localPosition = (m3Vec3){1.0f, step - 0.05f, 0.0f};
    sd.surfaceVelocity = (m3Vec3){0.0f, 0.0f, belt};
    sd.density = 50.0f;
    sd.categoryBits = 2;
    sd.maskBits = 4;
    NewBoxShape(world, slab, &sd, (m3Vec3){1.0f, 0.05f, 2.0f});
    return slab;
}

typedef enum Rester
{
    REST_BALL,
    REST_UPRIGHT,
    REST_LYING, // over the seam
    RESTERS
} Rester;

// A ball or capsule of 30 cm radius at rest, its middle at x.
static m3BodyId AddRester(m3World* world, Rester rester, float x)
{
    const float half = 0.5f;
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){(double)x, rester == REST_UPRIGHT ? 0.3 + (double)half : 0.3, 0.0};
    m3BodyId body = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.categoryBits = 4;
    if (rester == REST_BALL)
    {
        m3Sphere ball = {{0.0f, 0.0f, 0.0f}, 0.3f};
        NewSphereShape(world, body, &sd, &ball);
        return body;
    }
    m3Vec3 end = rester == REST_UPRIGHT ? (m3Vec3){0.0f, half, 0.0f} : (m3Vec3){half, 0.0f, 0.0f};
    m3Capsule capsule = {m3Neg3(end), end, 0.3f};
    NewCapsuleShape(world, body, &sd, &capsule);
    if (rester == REST_UPRIGHT)
    {
        m3MotionLocks locks = {.angularX = true, .angularY = true, .angularZ = true};
        m3Body_SetMotionLocks(world, body, locks);
    }
    return body;
}

// The ground beside the one a body stands on does nothing to it: a belt
// does not pull it along, and a light slab is not pressed down.
static void TestGroundBesideABodyDoesNothing(void)
{
    for (int32_t i = 0; i < 4 * RESTERS; ++i)
    {
        Rester rester = (Rester)(i % RESTERS);
        float step = i % 2 == 0 ? 0.0f : 0.001f;
        bool belt = i < 2 * RESTERS;
        m3World* world = MakeWorld();
        m3BodyId slab =
            AddFloorAndSlab(world, belt ? m3_staticBody : m3_dynamicBody, step, belt ? 1.0f : 0.0f);
        float x = rester == REST_LYING ? -0.55f : -0.05f;
        m3BodyId body = AddRester(world, rester, x);
        StepN(world, 120);
        m3Pos3 at = m3Body_GetPosition(world, body);
        CHECK(fabs(at.x - (double)x) < 0.001 && fabs(at.z) < 0.001, "a belt beside does not pull");
        CHECK(fabs(m3Body_GetPosition(world, slab).y) < 0.0001, "a slab beside is not pressed");
        m3DestroyWorld(world);
    }
}

// A mesh with a belt painted on beside the floor: a ball whose middle is a
// hair beside its edge stays where it is, as beside a belt of a whole shape.
static void TestPaintedBeltBesideABall(void)
{
    m3World* world = MakeWorld();
    m3BodyDef bd = m3DefaultBodyDef();
    m3BodyId floor = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.localPosition = (m3Vec3){-1.0f, -0.5f, 0.0f};
    NewBoxShape(world, floor, &sd, (m3Vec3){1.0f, 0.5f, 2.0f});
    static const m3Vec3 corners[4] = {
        {0.0f, 0.0f, -2.0f}, {0.0f, 0.0f, 2.0f}, {2.0f, 0.0f, 2.0f}, {2.0f, 0.0f, -2.0f}};
    static const uint16_t indices[6] = {0, 1, 2, 0, 2, 3};
    m3ShapeDef plain = m3DefaultShapeDef();
    m3ShapeId mesh = NewMeshShape(world, floor, &plain, corners, 4, indices, 2);
    m3MeshSurfaceMaterial belt;
    memset(&belt, 0, sizeof(belt));
    belt.friction = 0.6f;
    belt.surfaceVelocity = (m3Vec3){0.0f, 0.0f, 1.0f};
    static const uint8_t both[2] = {0, 0};
    m3MeshShape_SetMaterials(world, mesh, &belt, 1, both);
    m3BodyId ball = AddRester(world, REST_BALL, -0.0003f);
    StepN(world, 120);
    m3Pos3 at = m3Body_GetPosition(world, ball);
    CHECK(fabs(at.z) < 0.001, "a painted belt beside does not pull");
    m3DestroyWorld(world);
}

static m3Quat Turned(float angle)
{
    return (m3Quat){0.0f, sinf(0.5f * angle), 0.0f, cosf(0.5f * angle)};
}

// A capsule that lies over a small step, square to it or turned, has two
// grounds under it, and rests on both.
static void TestCapsuleRestsOnTwoGrounds(void)
{
    for (int32_t i = 0; i < 18; ++i)
    {
        const float steps[] = {0.0f, 0.001f, 0.003f};
        const float turns[] = {0.0f, 0.35f, 0.785f};
        m3World* world = MakeWorld();
        AddFloorAndSlab(world, m3_staticBody, steps[i % 3], 0.0f);
        m3BodyId body = AddRester(world, REST_LYING, i < 9 ? 0.0f : -0.0004f);
        m3Body_SetTransform(world, body, m3Body_GetPosition(world, body), Turned(turns[i / 3 % 3]));
        StepN(world, 300);
        CHECK(!m3Body_IsAwake(world, body), "a capsule over a seam comes to rest");
        CHECK(fabs(m3Body_GetPosition(world, body).x) < 0.01, "where it was put");
        m3DestroyWorld(world);
    }
}

// Four tiles of 8 m that meet at the origin, their tops at the heights.
static m3World* FourTiles(const float heights[4])
{
    m3World* world = MakeWorld();
    m3BodyDef bd = m3DefaultBodyDef();
    m3BodyId floor = NewBody(world, &bd);
    for (int32_t i = 0; i < 4; ++i)
    {
        m3ShapeDef sd = m3DefaultShapeDef();
        sd.localPosition =
            (m3Vec3){(i & 1) != 0 ? 4.0f : -4.0f, heights[i] - 0.5f, (i & 2) != 0 ? 4.0f : -4.0f};
        NewBoxShape(world, floor, &sd, (m3Vec3){4.0f, 0.5f, 4.0f});
    }
    return world;
}

// The two worst of some ten thousand random poses. A capsule that slides
// over the corner of four tiles lies on the edge of the one under its middle,
// and the corner of the fourth beside it does not throw it up. One whose end
// comes to lie on the line of an edge is not lifted and let go in turns.
static void TestCapsulesWhereFourTilesMeet(void)
{
    m3World* world = FourTiles((float[4]){0.00463f, 0.0058f, 0.00404f, 0.00235f});
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){3.106, 0.3198, 0.825};
    bd.linearVelocity = (m3Vec3){-9.51f, 0.0f, -2.81f};
    m3BodyId body = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.friction = 0.0f;
    m3Capsule slider = {{0.218f, 0.0f, 0.734f}, {-0.218f, 0.0f, -0.734f}, 0.313f};
    NewCapsuleShape(world, body, &sd, &slider);
    double top = 0.0;
    for (int32_t i = 0; i < 50; ++i)
    {
        StepN(world, 1);
        top = fmax(top, m3Body_GetPosition(world, body).y);
    }
    CHECK(top < 0.324, "a capsule slides over the corner of four tiles");
    CHECK(m3Body_GetLinearVelocity(world, body).x < -9.4f, "and keeps its speed");
    m3DestroyWorld(world);

    world = FourTiles((float[4]){0.00361f, 0.00593f, 0.00124f, 0.00156f});
    bd.position = (m3Pos3){0.0, 0.153, 0.232};
    bd.linearVelocity = (m3Vec3){0.01f, 0.0f, 0.0f};
    body = NewBody(world, &bd);
    sd = m3DefaultShapeDef();
    m3Capsule rester = {{0.135f, 0.0f, -0.232f}, {-0.135f, 0.0f, 0.232f}, 0.15f};
    NewCapsuleShape(world, body, &sd, &rester);
    StepN(world, 120);
    float change = 0.0f;
    m3Vec3 before = m3Body_GetLinearVelocity(world, body);
    for (int32_t i = 0; i < 120; ++i)
    {
        StepN(world, 1);
        m3Vec3 now = m3Body_GetLinearVelocity(world, body);
        change += m3Length3(m3Sub3(now, before));
        before = now;
    }
    CHECK(change < 0.3f, "a capsule with its end on an edge lies calm");
    m3DestroyWorld(world);
}

// What is round and rolls fast over seams lies on the ground, and does not stop there while
// it keeps its speed. Its touching point turns up with it, which must not count as a way
// up. The ground is the first body of the pair or the second.
static void TestFastRollersOnSeams(float radius, float speed, bool capsule, bool groundLast)
{
    m3World* world = MakeWorld();
    m3BodyId bodies[2];
    m3BodyDef bd = m3DefaultBodyDef();
    for (int32_t i = 0; i < 2; ++i)
    {
        m3ShapeDef sd = m3DefaultShapeDef();
        bool ground = (i == 1) == groundLast;
        bd = m3DefaultBodyDef();
        if (ground)
        {
            bodies[i] = NewBody(world, &bd);
            for (int32_t k = 0; k < 24; ++k)
            {
                sd.localPosition = (m3Vec3){2.0f * (float)k, -0.5f, 0.0f};
                NewBoxShape(world, bodies[i], &sd, (m3Vec3){1.0f, 0.5f, 1.0f});
            }
            continue;
        }
        bd.type = m3_dynamicBody;
        bd.position = (m3Pos3){0.0, (double)radius, 0.0};
        bd.linearVelocity = (m3Vec3){speed, 0.0f, 0.0f};
        bd.angularVelocity = (m3Vec3){0.0f, 0.0f, -speed / radius};
        bodies[i] = NewBody(world, &bd);
        const m3Sphere ball = {{0.0f, 0.0f, 0.0f}, radius};
        const m3Capsule roll = {{0.0f, 0.0f, -0.3f}, {0.0f, 0.0f, 0.3f}, radius};
        if (capsule)
        {
            NewCapsuleShape(world, bodies[i], &sd, &roll);
        }
        else
        {
            NewSphereShape(world, bodies[i], &sd, &ball);
        }
    }
    m3BodyId body = bodies[groundLast ? 0 : 1];
    double low = 0.0;
    double high = 0.0;
    int32_t steps = (int32_t)(42.0f * 60.0f / speed);
    for (int32_t i = 0; i < steps; ++i)
    {
        StepN(world, 1);
        double up = m3Body_GetPosition(world, body).y - (double)radius;
        low = fmin(low, up);
        high = fmax(high, up);
    }
    CHECK(low > -0.005 && high < 0.01, "what rolls fast stays on the ground");
    CHECK(m3Body_GetPosition(world, body).x > 0.9 * (double)(speed * (float)steps) / 60.0,
          "and gets as far as its speed says");
    m3DestroyWorld(world);
}

// A ball that falls beside a seam hits the tile under it. The other tile's
// edge touches it too, for a game to read, and gives no push and no hit.
static void TestHitBesideASeam(void)
{
    m3World* world = MakeWorld();
    m3BodyDef bd = m3DefaultBodyDef();
    m3BodyId floor = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3ShapeId tiles[2];
    for (int32_t i = 0; i < 2; ++i)
    {
        sd.localPosition = (m3Vec3){i == 0 ? -0.5f : 0.5f, -0.5f, 0.0f};
        tiles[i] = NewBoxShape(world, floor, &sd, (m3Vec3){0.5f, 0.5f, 1.0f});
    }
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){0.03, 0.31, 0.0};
    bd.linearVelocity = (m3Vec3){0.0f, -4.0f, 0.0f};
    m3BodyId body = NewBody(world, &bd);
    sd = m3DefaultShapeDef();
    m3Sphere ball = {{0.0f, 0.0f, 0.0f}, 0.3f};
    m3Shape_EnableHitEvents(world, NewSphereShape(world, body, &sd, &ball), true);
    int32_t hits = 0;
    int32_t edges = 0;
    for (int32_t i = 0; i < 5; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
        m3ContactEvents events = m3World_GetContactEvents(world);
        for (int32_t k = 0; k < events.hitCount; ++k)
        {
            ++hits;
            CHECK(events.hitEvents[k].shapeIdA.index1 == tiles[1].index1, "the tile below is hit");
            CHECK(events.hitEvents[k].normal.y > 0.9999f, "straight from above");
        }
        m3ContactData contacts[4];
        int32_t count = m3Body_GetContactData(world, body, contacts, 4);
        for (int32_t k = 0; k < count; ++k)
        {
            if (contacts[k].shapeIdA.index1 == tiles[0].index1)
            {
                ++edges;
                CHECK(contacts[k].normal.x > 0.05f, "the contact beside leans as the edge does");
                CHECK(contacts[k].normalImpulses[0] == 0.0f, "and pushes nothing");
            }
        }
    }
    CHECK(hits > 0 && edges > 0, "the ball meets the tile below and the edge beside");
    CHECK(fabsf(m3Body_GetLinearVelocity(world, body).x) < 0.01f, "and nothing moves it aside");
    m3DestroyWorld(world);
}

// What is no level seam stops a body as before: a step of 10 cm, and a wall
// whose foot is level with the floor. Past the last tile's edge it falls.
static void TestStepsAndWallsStayInTheWay(void)
{
    for (int32_t i = 0; i < 2 * MOVERS; ++i)
    {
        bool wall = i % 2 != 0;
        TileRun run = RunOverTiles((Mover)(i / 2), 1.0f, ODD_BOX, wall ? 0.0f : 0.1f, 0.0f, false);
        if (wall)
        {
            m3BodyDef bd = m3DefaultBodyDef();
            m3ShapeDef sd = m3DefaultShapeDef();
            sd.localPosition = (m3Vec3){2.1f, 1.0f, 0.0f};
            NewBoxShape(run.world, NewBody(run.world, &bd), &sd, (m3Vec3){0.1f, 1.0f, 2.0f});
        }
        StepRun(&run, 240);
        CHECK(m3Body_GetPosition(run.world, run.body).x < (wall ? 1.8 : 1.0),
              "a step and a wall stay in the way");
        m3DestroyWorld(run.world);
    }
    for (int32_t mover = 0; mover < MOVERS; ++mover)
    {
        TileRun run = RunOverTiles((Mover)mover, 4.0f, ODD_BOX, 0.0f, 0.0f, false);
        StepRun(&run, 210);
        CHECK(m3Body_GetPosition(run.world, run.body).y < -0.3, "past the last tile it falls");
        m3DestroyWorld(run.world);
    }
}

// A slab 3 mm higher than the floor is a seam for a crate, and a step for a
// board 4 mm thick.
static void TestThinBoardStopsAtALowStep(void)
{
    for (int32_t i = 0; i < 2; ++i)
    {
        const float half = i == 0 ? 0.002f : 0.2f;
        m3World* world = MakeWorld();
        AddFloorAndSlab(world, m3_staticBody, 0.003f, 0.0f);
        m3BodyDef bd = m3DefaultBodyDef();
        bd.type = m3_dynamicBody;
        bd.position = (m3Pos3){-0.5, (double)half, 0.0};
        bd.linearVelocity = (m3Vec3){1.0f, 0.0f, 0.0f};
        m3BodyId body = NewBody(world, &bd);
        m3ShapeDef sd = m3DefaultShapeDef();
        sd.friction = 0.0f;
        sd.categoryBits = 4;
        NewBoxShape(world, body, &sd, (m3Vec3){0.2f, half, 0.2f});
        StepN(world, 60);
        double x = m3Body_GetPosition(world, body).x;
        CHECK(i == 0 ? x < -0.19 : x > 0.45, "a low step stops the board and not the crate");
        m3DestroyWorld(world);
    }
}

// A mesh with a floor from x = 1 to 3 and a wall or a bank that rises from
// x = 1.03, so that the floor goes on below and behind it.
static void AddFloorWithARise(m3World* world, m3BodyId ground, float run, float height)
{
    const m3Vec3 corners[8] = {{1.0f, 0.0f, -1.0f},         {1.0f, 0.0f, 1.0f},
                               {3.0f, 0.0f, 1.0f},          {3.0f, 0.0f, -1.0f},
                               {1.03f, 0.0f, -1.0f},        {1.03f, 0.0f, 1.0f},
                               {1.03f + run, height, 1.0f}, {1.03f + run, height, -1.0f}};
    const uint16_t indices[12] = {0, 1, 2, 0, 2, 3, 4, 5, 6, 4, 6, 7};
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.friction = 0.2f;
    NewMeshShape(world, ground, &sd, corners, 8, indices, 4);
    sd.localPosition = (m3Vec3){-0.5f, -0.5f, 0.0f};
    NewBoxShape(world, ground, &sd, (m3Vec3){1.5f, 0.5f, 1.0f});
}

// A hull that is widest at its base meets a wall, or a steep bank, with the
// edge of its base alone: level with the floor, and no part of it.
static void TestWallsStopWhatIsWidestAtItsBase(void)
{
    for (int32_t i = 0; i < 2; ++i)
    {
        const bool wall = i == 0;
        m3World* world = MakeWorld();
        m3BodyDef bd = m3DefaultBodyDef();
        const float run = wall ? 0.0f : 0.67f; // a bank of 50 degrees
        AddFloorWithARise(world, NewBody(world, &bd), run, 0.8f);
        bd.type = m3_dynamicBody;
        bd.position = (m3Pos3){0.4, 0.15, 0.0};
        bd.linearVelocity = (m3Vec3){wall ? 1.0f : 8.0f, 0.0f, 0.0f};
        m3BodyId body = NewBody(world, &bd);
        // A wedge with its ridge at the back, and a pyramid.
        const m3Vec3 corners[6] = {{-0.2f, -0.15f, -0.2f},
                                   {0.2f, -0.15f, -0.2f},
                                   {-0.2f, -0.15f, 0.2f},
                                   {0.2f, -0.15f, 0.2f},
                                   {wall ? -0.2f : 0.0f, 0.15f, wall ? -0.2f : 0.0f},
                                   {-0.2f, 0.15f, 0.2f}};
        m3ShapeDef sd = m3DefaultShapeDef();
        sd.friction = 0.05f;
        NewHullShape(world, body, &sd, corners, wall ? 6 : 5);
        float push = wall ? 15.0f * m3Body_GetMass(world, body) : 0.0f;
        double deepest = 0.0; // how far a corner of its base is behind the wall or the bank
        for (int32_t k = 0; k < 150; ++k)
        {
            m3Body_ApplyForce(world, body, (m3Vec3){push, 0.0f, 0.0f});
            StepN(world, 1);
            m3Transform at = m3Body_GetTransform(world, body);
            for (int32_t c = 0; c < 4; ++c)
            {
                m3Vec3 corner = m3RotateVec3(at.q, corners[c]);
                double x = at.p.x + (double)corner.x - 1.03;
                double y = at.p.y + (double)corner.y;
                double behind = wall ? x : (x * 0.8 - y * (double)run) / hypot(0.8, (double)run);
                deepest = fmax(deepest, behind);
            }
        }
        CHECK(deepest < 0.02, "a wall and a bank stop what meets them with its base");
        m3DestroyWorld(world);
    }
}

int main(void)
{
    TestBodiesPassLevelSeams();
    TestGroundBesideABodyDoesNothing();
    TestPaintedBeltBesideABall();
    TestCapsuleRestsOnTwoGrounds();
    TestCapsulesWhereFourTilesMeet();
    TestFastRollersOnSeams(0.1f, 40.0f, false, false);
    TestFastRollersOnSeams(0.25f, 160.0f, false, true);
    TestFastRollersOnSeams(0.1f, 10.0f, true, false);
    TestHitBesideASeam();
    TestStepsAndWallsStayInTheWay();
    TestThinBoardStopsAtALowStep();
    TestWallsStopWhatIsWidestAtItsBase();
    if (s_failures == 0)
    {
        printf("test_seams: all checks passed\n");
    }
    return s_failures == 0 ? 0 : 1;
}
