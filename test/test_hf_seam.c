// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Seams between height fields: where the border samples of two fields lie
// on each other the ground goes on, so what slides, rolls, walks and
// drives over the seam moves as on one field. A ridge along the seam still
// collides, and so does a border the other field does not carry on.

#include "helpers.h"
#include "manifold.h"
#include "test_harness.h"
#include "world_internal.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define SIDE 33 // samples a side of a tile; its cells span 32 m

static m3Quat Yaw(float angle)
{
    return (m3Quat){0.0f, sinf(0.5f * angle), 0.0f, cosf(0.5f * angle)};
}

// A ground whose height follows x alone.
typedef float HeightAt(float x);

static float Flat(float x)
{
    (void)x;
    return 0.0f;
}

static float Ridge(float x) // up to the seam at 32 and down after it
{
    return 3.2f - 0.1f * fabsf(x - 32.0f);
}

static float Valley(float x)
{
    return 0.1f * fabsf(x - 32.0f);
}

typedef enum Layout
{
    LAYOUT_ONE,    // one field of 64 by 64 cells
    LAYOUT_BODIES, // four tiles, a body each
    LAYOUT_SHAPES, // four tiles moved on one body
    LAYOUT_TURNED, // four tiles on bodies turned a quarter, a half, ...
    LAYOUT_COUNT
} Layout;

// Fills 64 by 64 m of ground from the origin, in a frame the whole layout
// is turned by.
static void AddGround(m3World* world, Layout layout, HeightAt* height, m3Quat frame, float friction)
{
    static float samples[(2 * SIDE - 1) * (2 * SIDE - 1)];
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.friction = friction;
    m3BodyDef gd = m3DefaultBodyDef();
    gd.rotation = frame;
    if (layout == LAYOUT_ONE)
    {
        int32_t side = 2 * SIDE - 1;
        for (int32_t i = 0; i < side * side; ++i)
        {
            samples[i] = height((float)(i % side));
        }
        NewHeightFieldShape(world, NewBody(world, &gd), &sd, samples, side, side, 1.0f);
        return;
    }
    m3BodyId shared = m3_nullBodyId;
    for (int32_t tile = 0; tile < 4; ++tile)
    {
        float tx = 32.0f * (float)(tile & 1);
        float tz = 32.0f * (float)(tile >> 1);
        // A tile turned by k quarters about y starts from another corner.
        int32_t k = layout == LAYOUT_TURNED ? tile : 0;
        static const float cornerX[4] = {0.0f, 0.0f, 32.0f, 32.0f};
        static const float cornerZ[4] = {0.0f, 32.0f, 32.0f, 0.0f};
        m3Vec3 corner = {tx + cornerX[k], 0.0f, tz + cornerZ[k]};
        m3Quat turn = Yaw(0.5f * M3_PI * (float)k);
        for (int32_t i = 0; i < SIDE * SIDE; ++i)
        {
            m3Vec3 at = m3Add3(
                corner, m3RotateVec3(turn, (m3Vec3){(float)(i % SIDE), 0.0f, (float)(i / SIDE)}));
            samples[i] = height(roundf(at.x));
        }
        if (layout == LAYOUT_SHAPES)
        {
            sd.localPosition = corner;
            shared = tile == 0 ? NewBody(world, &gd) : shared;
        }
        else
        {
            m3Vec3 r = m3RotateVec3(frame, corner);
            gd.position = (m3Pos3){(double)r.x, (double)r.y, (double)r.z};
            gd.rotation = m3NormalizeQuat(m3MulQuat(frame, turn));
            shared = NewBody(world, &gd);
        }
        NewHeightFieldShape(world, shared, &sd, samples, SIDE, SIDE, 1.0f);
    }
}

typedef enum Rider
{
    RIDER_BOX,
    RIDER_SPHERE,
    RIDER_CAPSULE,
    RIDER_HULL,
    RIDER_COUNT
} Rider;

static m3BodyId AddRider(m3World* world, Rider rider, m3Pos3 position, m3Quat rotation,
                         m3Vec3 velocity)
{
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = position;
    bd.rotation = rotation;
    bd.linearVelocity = velocity;
    m3BodyId body = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.friction = 0.0f;
    if (rider == RIDER_BOX)
    {
        NewBoxShape(world, body, &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
    }
    else if (rider == RIDER_SPHERE)
    {
        m3Sphere sphere = {{0.0f, 0.0f, 0.0f}, 0.5f};
        NewSphereShape(world, body, &sd, &sphere);
    }
    else if (rider == RIDER_CAPSULE)
    {
        m3Capsule capsule = {{0.0f, 0.0f, -0.6f}, {0.0f, 0.0f, 0.6f}, 0.5f};
        NewCapsuleShape(world, body, &sd, &capsule);
    }
    else
    {
        const m3Vec3 points[6] = {{-0.6f, -0.5f, -0.5f}, {0.6f, -0.5f, -0.5f}, {0.7f, -0.5f, 0.6f},
                                  {-0.5f, -0.5f, 0.5f},  {0.0f, 0.4f, 0.3f},   {0.1f, 0.5f, -0.2f}};
        NewHullShape(world, body, &sd, points, 6);
    }
    return body;
}

// Two seconds of a slide without friction over flat ground, once over a
// seam and once over the corner four tiles share, in a turned frame and
// not: nothing slows the rider, lifts it or turns it.
static void TestSlidesKeepTheirSpeed(void)
{
    for (int32_t run = 0; run < LAYOUT_COUNT * RIDER_COUNT * 4; ++run)
    {
        Layout layout = (Layout)(run % LAYOUT_COUNT);
        Rider rider = (Rider)(run / LAYOUT_COUNT % RIDER_COUNT);
        bool corner = run / (LAYOUT_COUNT * RIDER_COUNT) % 2 == 1;
        m3Quat frame = Yaw(run / (LAYOUT_COUNT * RIDER_COUNT * 2) == 1 ? 0.7f : 0.0f);
        m3WorldDef def = m3DefaultWorldDef();
        m3World* world = NewWorld(&def);
        AddGround(world, layout, Flat, frame, 0.0f);
        m3Vec3 velocity = corner ? (m3Vec3){3.5f, 0.0f, 3.5f} : (m3Vec3){5.0f, 0.0f, 0.0f};
        float z = corner ? 27.1f : 14.3f;
        m3Vec3 start = m3RotateVec3(frame, (m3Vec3){27.0f, 0.5f, z});
        m3BodyId body =
            AddRider(world, rider, (m3Pos3){(double)start.x, (double)start.y, (double)start.z},
                     frame, m3RotateVec3(frame, velocity));
        float slowest = 1.0e9f;
        double low = 1.0e9;
        double high = -1.0e9;
        float spin = 0.0f;
        for (int32_t i = 0; i < 120; ++i)
        {
            CHECK(m3World_Step(world, 1.0f / 60.0f, 4) == m3_success, "the slide steps");
            m3Vec3 v = m3Body_GetLinearVelocity(world, body);
            double y = m3Body_GetPosition(world, body).y;
            slowest = m3Length3(v) < slowest ? m3Length3(v) : slowest;
            low = y < low ? y : low;
            high = y > high ? y : high;
            float w = m3Length3(m3Body_GetAngularVelocity(world, body));
            spin = w > spin ? w : spin;
        }
        bool even =
            slowest > m3Length3(velocity) - 0.01f && low > 0.495 && high < 0.505 && spin < 0.05f;
        if (!even)
        {
            printf("  layout %d, rider %d, corner %d, turned %d: slowest %.3f, y %.4f to %.4f, "
                   "spin %.3f\n",
                   (int)layout, (int)rider, corner ? 1 : 0, frame.y != 0.0f ? 1 : 0,
                   (double)slowest, low, high, (double)spin);
        }
        CHECK(even, "a rider crosses a flat seam as it crosses one field");
        m3DestroyWorld(world);
    }
}

// The largest distance between the paths of one rider over one field and
// over a layout of tiles.
static double PathApart(Layout layout, HeightAt* height, Rider rider, m3Pos3 start, m3Vec3 velocity)
{
    m3World* worlds[2];
    m3BodyId bodies[2];
    for (int32_t w = 0; w < 2; ++w)
    {
        m3WorldDef def = m3DefaultWorldDef();
        worlds[w] = NewWorld(&def);
        AddGround(worlds[w], w == 0 ? LAYOUT_ONE : layout, height, m3MakeIdentityQuat(), 0.0f);
        bodies[w] = AddRider(worlds[w], rider, start, m3MakeIdentityQuat(), velocity);
    }
    double apart = 0.0;
    for (int32_t i = 0; i < 150; ++i)
    {
        for (int32_t w = 0; w < 2; ++w)
        {
            CHECK(m3World_Step(worlds[w], 1.0f / 60.0f, 4) == m3_success, "the path steps");
        }
        m3Pos3 a = m3Body_GetPosition(worlds[0], bodies[0]);
        m3Pos3 b = m3Body_GetPosition(worlds[1], bodies[1]);
        double d =
            sqrt((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y) + (a.z - b.z) * (a.z - b.z));
        apart = d > apart ? d : apart;
    }
    m3DestroyWorld(worlds[0]);
    m3DestroyWorld(worlds[1]);
    return apart;
}

// A ridge along the seam sends a sphere on the way one field's does. In a
// valley the two fields each hold it with a normal of their own, where one
// field keeps the deeper one, so the paths may part by a little there.
static void TestCreasesCollide(void)
{
    for (int32_t layout = LAYOUT_BODIES; layout < LAYOUT_COUNT; ++layout)
    {
        for (int32_t speed = 0; speed < 2; ++speed)
        {
            m3Vec3 velocity = {speed == 0 ? 5.0f : 12.0f, 0.0f, 0.0f};
            double ridge = PathApart((Layout)layout, Ridge, RIDER_SPHERE,
                                     (m3Pos3){28.0, 3.35, 14.3}, velocity);
            double valley = PathApart((Layout)layout, Valley, RIDER_SPHERE,
                                      (m3Pos3){28.0, 0.95, 14.3}, velocity);
            if (ridge > 0.02 || valley > 0.1)
            {
                printf("  layout %d, speed %d: ridge %.4f m, valley %.4f m apart\n", (int)layout,
                       (int)speed, ridge, valley);
            }
            CHECK(ridge < 0.02, "a sphere takes a ridge on a seam as one field's");
            CHECK(valley < 0.1, "and a valley nearly so");
        }
    }
}

typedef enum Border
{
    BORDER_STEP,     // the next tile stands 0.3 m higher
    BORDER_HOLE,     // its first cells are holes
    BORDER_FILTERED, // the rider passes through it
    BORDER_DISABLED, // its body is disabled
    BORDER_SENSOR,   // it is a sensor
    BORDER_COUNT
} Border;

// A tile the ground does not go on into leaves the border as it was: a
// step stops the box, and the others let it fall past the last cell.
static void TestOtherBordersStay(void)
{
    static float samples[SIDE * SIDE];
    memset(samples, 0, sizeof(samples));
    for (int32_t border = 0; border < BORDER_COUNT; ++border)
    {
        m3WorldDef def = m3DefaultWorldDef();
        m3World* world = NewWorld(&def);
        m3ShapeDef sd = m3DefaultShapeDef();
        sd.friction = 0.0f;
        m3BodyDef gd = m3DefaultBodyDef();
        NewHeightFieldShape(world, NewBody(world, &gd), &sd, samples, SIDE, SIDE, 1.0f);
        gd.position = (m3Pos3){32.0, border == BORDER_STEP ? 0.3 : 0.0, 0.0};
        sd.maskBits = border == BORDER_FILTERED ? 0 : sd.maskBits;
        sd.isSensor = border == BORDER_SENSOR;
        m3BodyId next = NewBody(world, &gd);
        m3ShapeId tile = NewHeightFieldShape(world, next, &sd, samples, SIDE, SIDE, 1.0f);
        if (border == BORDER_HOLE)
        {
            static uint8_t cells[(SIDE - 1) * (SIDE - 1)];
            for (int32_t i = 0; i < (SIDE - 1) * (SIDE - 1); ++i)
            {
                cells[i] = i % (SIDE - 1) < 6 ? M3_HEIGHTFIELD_HOLE : 0;
            }
            m3HeightFieldShape_SetMaterials(world, tile, NULL, 0, cells);
        }
        else if (border == BORDER_DISABLED)
        {
            m3Body_Enable(world, next, false);
        }
        m3BodyId box = AddRider(world, RIDER_BOX, (m3Pos3){29.0, 0.5, 14.3}, m3MakeIdentityQuat(),
                                (m3Vec3){3.0f, 0.0f, 0.0f});
        for (int32_t i = 0; i < 90; ++i)
        {
            CHECK(m3World_Step(world, 1.0f / 60.0f, 4) == m3_success, "the border steps");
        }
        m3Pos3 p = m3Body_GetPosition(world, box);
        if (border == BORDER_STEP)
        {
            CHECK(p.x < 32.0, "a step up at the border stops a box");
        }
        else
        {
            CHECK(p.y < 0.3, "a box falls where the next tile is not ground for it");
        }
        m3DestroyWorld(world);
    }
}

// A character walks and a car drives over the corner of four tiles as over
// one field.
static void TestWalkersAndWheels(void)
{
    double walked[2];
    double lowest[2];
    m3Pos3 driven[2];
    double chassis[2][2];
    for (int32_t w = 0; w < 2; ++w)
    {
        m3WorldDef def = m3DefaultWorldDef();
        m3World* world = NewWorld(&def);
        AddGround(world, w == 0 ? LAYOUT_ONE : LAYOUT_BODIES, Flat, m3MakeIdentityQuat(), 0.8f);
        m3CharacterDef cd = m3DefaultCharacterDef();
        cd.position = (m3Pos3){29.0, 1.0, 29.1};
        m3CharacterId walker = NewCharacter(world, &cd);
        for (int32_t i = 0; i < 30; ++i)
        {
            m3Character_Move(world, walker, (m3Vec3){0.0f, -0.05f, 0.0f});
        }
        double floor = m3Character_GetPosition(world, walker).y;
        double off = 0.0;
        for (int32_t i = 0; i < 120; ++i)
        {
            m3Character_Move(world, walker, (m3Vec3){0.05f, -0.02f, 0.05f});
            double y = m3Character_GetPosition(world, walker).y - floor;
            off = fabs(y) > off ? fabs(y) : off;
        }
        walked[w] = m3Character_GetPosition(world, walker).x - 29.0;
        lowest[w] = off;

        // Four wheels: spheres on suspension-free hinges under a box, the
        // way a cart rolls, pushed at a steady speed.
        m3BodyDef bd = m3DefaultBodyDef();
        bd.type = m3_dynamicBody;
        bd.position = (m3Pos3){24.0, 0.7, 31.9};
        bd.linearVelocity = (m3Vec3){6.0f, 0.0f, 0.0f};
        m3BodyId cart = NewBody(world, &bd);
        m3ShapeDef sd = m3DefaultShapeDef();
        NewBoxShape(world, cart, &sd, (m3Vec3){1.0f, 0.2f, 0.5f});
        for (int32_t k = 0; k < 4; ++k)
        {
            m3Vec3 hub = {(k & 1) != 0 ? 0.8f : -0.8f, -0.3f, (k & 2) != 0 ? 0.8f : -0.8f};
            bd.position = (m3Pos3){24.0 + (double)hub.x, 0.4, 31.9 + (double)hub.z};
            m3BodyId wheel = NewBody(world, &bd);
            m3Sphere tire = {{0.0f, 0.0f, 0.0f}, 0.4f};
            NewSphereShape(world, wheel, &sd, &tire);
            m3RevoluteJointDef jd = m3DefaultRevoluteJointDef();
            jd.bodyIdA = cart;
            jd.bodyIdB = wheel;
            jd.localAnchorA = hub;
            jd.localAxisA = (m3Vec3){0.0f, 0.0f, 1.0f};
            jd.localAxisB = (m3Vec3){0.0f, 0.0f, 1.0f};
            (void)NewRevoluteJoint(world, &jd);
        }
        for (int32_t i = 0; i < 60; ++i)
        {
            CHECK(m3World_Step(world, 1.0f / 60.0f, 4) == m3_success, "the cart settles");
        }
        chassis[w][0] = 1.0e9;
        chassis[w][1] = -1.0e9;
        for (int32_t i = 0; i < 90; ++i)
        {
            CHECK(m3World_Step(world, 1.0f / 60.0f, 4) == m3_success, "the cart rolls");
            double y = m3Body_GetPosition(world, cart).y;
            chassis[w][0] = y < chassis[w][0] ? y : chassis[w][0];
            chassis[w][1] = y > chassis[w][1] ? y : chassis[w][1];
        }
        driven[w] = m3Body_GetPosition(world, cart);
        m3DestroyWorld(world);
    }
    CHECK(walked[0] > 5.5 && fabs(walked[1] - walked[0]) < 0.02, "a character walks as far");
    CHECK(lowest[1] < lowest[0] + 0.005, "and as level");
    if (fabs(driven[1].x - driven[0].x) > 0.05 || chassis[1][1] - chassis[1][0] > 0.01)
    {
        printf("  cart at %.3f against %.3f, height %.4f to %.4f against %.4f to %.4f\n",
               driven[1].x, driven[0].x, chassis[1][0], chassis[1][1], chassis[0][0],
               chassis[0][1]);
    }
    CHECK(driven[0].x > 34.0 && fabs(driven[1].x - driven[0].x) < 0.05, "a cart rolls as far");
    CHECK(chassis[1][1] - chassis[1][0] < 0.01, "and as level");
}

// Boxes asleep across a seam follow what happens to the tile beside them:
// a world restored at any point goes on as the one it was taken of, and so
// does one replayed from the tape.
static void TestNeighborsComeAndGo(void)
{
    enum
    {
        TAPE = 1 << 22
    };
    static float samples[SIDE * SIDE];
    memset(samples, 0, sizeof(samples));
    m3WorldDef def = m3DefaultWorldDef();
    m3World* world = NewWorld(&def);
    uint8_t* tape = (uint8_t*)malloc(TAPE);
    CHECK(tape != NULL && StartJournal(world, tape, TAPE), "the tape starts");
    m3ShapeDef sd = m3DefaultShapeDef();
    m3BodyDef gd = m3DefaultBodyDef();
    NewHeightFieldShape(world, NewBody(world, &gd), &sd, samples, SIDE, SIDE, 1.0f);
    gd.position = (m3Pos3){32.0, 0.0, 0.0};
    m3BodyId next = NewBody(world, &gd);
    m3ShapeId tile = NewHeightFieldShape(world, next, &sd, samples, SIDE, SIDE, 1.0f);
    m3BodyId boxes[3];
    for (int32_t i = 0; i < 3; ++i)
    {
        boxes[i] = AddRider(world, RIDER_BOX, (m3Pos3){31.2 + 0.6 * i, 0.5, 5.0 + 3.0 * i},
                            Yaw(0.3f * (float)i), (m3Vec3){0.0f, 0.0f, 0.0f});
    }
    for (int32_t event = 0; event < 6; ++event)
    {
        for (int32_t i = 0; i < 240; ++i)
        {
            CHECK(m3World_Step(world, 1.0f / 60.0f, 4) == m3_success, "the seam steps");
        }
        if (event == 0)
        {
            CHECK(!m3Body_IsAwake(world, boxes[0]) && !m3Body_IsAwake(world, boxes[1]),
                  "boxes fall asleep across the seam");
        }
        int64_t size = m3World_GetSnapshotSize(world);
        uint8_t* snap = (uint8_t*)malloc((size_t)size);
        CHECK(snap != NULL && Snapshot(world, snap, size) == size, "a snapshot is taken");
        m3World* again = NewWorld(&def);
        CHECK(Restore(again, snap, size), "and restores");
        m3World* both[2] = {world, again};
        for (int32_t w = 0; w < 2; ++w)
        {
            switch (event)
            {
            case 0:
                m3Body_Enable(both[w], next, false);
                break;
            case 1:
                m3Body_Enable(both[w], next, true);
                break;
            case 2:
            {
                static uint8_t cells[(SIDE - 1) * (SIDE - 1)];
                memset(cells, 0, sizeof(cells));
                cells[5 * (SIDE - 1)] = M3_HEIGHTFIELD_HOLE;
                m3HeightFieldShape_SetMaterials(both[w], tile, NULL, 0, cells);
                break;
            }
            case 3:
                m3Body_SetTransform(both[w], next, (m3Pos3){32.0, -0.05, 0.0},
                                    m3MakeIdentityQuat());
                break;
            case 4:
                (void)m3DestroyShape(both[w], tile);
                break;
            default:
                break;
            }
            for (int32_t i = 0; i < 30; ++i)
            {
                CHECK(m3World_Step(both[w], 1.0f / 60.0f, 4) == m3_success, "both go on");
            }
        }
        CHECK(m3World_Hash(again) == m3World_Hash(world), "a restored seam goes on to the bit");
        free(snap);
        m3DestroyWorld(again);
    }
    int64_t bytes = StopJournal(world);
    m3World* replay = NewWorld(&def);
    CHECK(ReplayJournal(replay, tape, bytes) && m3World_Hash(replay) == m3World_Hash(world),
          "and a replayed one");
    free(tape);
    m3DestroyWorld(replay);
    m3DestroyWorld(world);
}

typedef enum Change
{
    CHANGE_NONE,
    CHANGE_DESTROY_SHAPE,
    CHANGE_DESTROY_BODY,
    CHANGE_MOVE,
    CHANGE_DISABLE,
    CHANGE_HOLE,
    CHANGE_FILTER,
    CHANGE_ADD,          // the field comes back beside the other
    CHANGE_RIDER_FILTER, // the sphere no longer collides with the field
    CHANGE_RIDER_JOINT,  // nor here, by a joint to the field's body
    CHANGE_COUNT
} Change;

// Whether every manifold between a height field and a body has the points
// a rebuild gives, and how many points there are.
static bool KeptAsRebuilt(m3World* world, int32_t* points)
{
    bool same = true;
    *points = 0;
    for (int32_t i = 0; i < world->contacts.pairCount; ++i)
    {
        int32_t a = (int32_t)(world->contacts.pairKeys[i] >> 32);
        int32_t b = (int32_t)(world->contacts.pairKeys[i] & 0xFFFFFFFFu);
        bool first = world->shapes.shapeType[a] == (uint8_t)m3_heightFieldShape;
        m3Manifold fresh;
        memset(&fresh, 0, sizeof(fresh));
        m3CollideHeightFieldConvex(world, &fresh, first ? a : b, first ? b : a, first ? 1 : 0,
                                   NULL);
        const m3Manifold* kept = &world->contacts.manifolds[i];
        same = same && kept->pointCount == fresh.pointCount;
        for (int32_t k = 0; same && k < fresh.pointCount; ++k)
        {
            same = kept->points[k].id == fresh.points[k].id &&
                   kept->points[k].separation == fresh.points[k].separation;
        }
        *points += kept->pointCount;
    }
    return same;
}

// A sphere asleep beside a seam, on either side of it, and the field it
// does or does not lie on changes. The pair with the other field keeps its
// manifold while nothing happens, and never one a rebuild would not give,
// also when it is the sphere that changes and sleeps on.
static void TestSleepersFollowTheirNeighbor(void)
{
    static float samples[SIDE * SIDE];
    memset(samples, 0, sizeof(samples));
    for (int32_t run = 0; run < 2 * CHANGE_COUNT; ++run)
    {
        Change change = (Change)(run / 2);
        m3WorldDef def = m3DefaultWorldDef();
        m3World* world = NewWorld(&def);
        m3ShapeDef sd = m3DefaultShapeDef();
        m3BodyDef gd = m3DefaultBodyDef();
        m3BodyId ground = NewBody(world, &gd);
        NewHeightFieldShape(world, ground, &sd, samples, SIDE, SIDE, 1.0f);
        gd.position = (m3Pos3){32.0, 0.0, 0.0};
        m3BodyId next = NewBody(world, &gd);
        sd.categoryBits = 2;
        m3ShapeId tile = NewHeightFieldShape(world, next, &sd, samples, SIDE, SIDE, 1.0f);
        // Beside the seam, over the field that changes or over the other;
        // over the other when the changing one is not there yet.
        double x = run % 2 == 0 && change != CHANGE_ADD ? 32.05 : 31.95;
        m3BodyId sphere = AddRider(world, RIDER_SPHERE, (m3Pos3){x, 0.5, 14.3},
                                   m3MakeIdentityQuat(), (m3Vec3){0.0f, 0.0f, 0.0f});
        if (change == CHANGE_ADD)
        {
            DestroyBody(world, next);
        }
        for (int32_t i = 0; i < 120; ++i)
        {
            CHECK(m3World_Step(world, 1.0f / 60.0f, 4) == m3_success, "the sphere settles");
        }
        CHECK(!m3Body_IsAwake(world, sphere), "and falls asleep");
        if (change == CHANGE_NONE)
        {
            CHECK(world->bodies.stillPasses[ground.index1 - 1] == 2 &&
                      world->bodies.stillPasses[next.index1 - 1] == 2,
                  "pairs at rest beside a seam keep their manifolds");
        }
        static uint8_t cells[(SIDE - 1) * (SIDE - 1)];
        memset(cells, M3_HEIGHTFIELD_HOLE, sizeof(cells));
        switch (change)
        {
        // The calls that wake nothing: only a sphere that sleeps on tells
        // whether the seam beside it restarts.
        case CHANGE_DESTROY_SHAPE:
            CHECK(m3DestroyShapeKeepAsleep(world, tile) == m3_success, "the field goes");
            CHECK(!m3Body_IsAwake(world, sphere), "and the sphere sleeps on");
            break;
        case CHANGE_DESTROY_BODY:
            CHECK(m3DestroyBodyKeepAsleep(world, next) == m3_success, "its body goes");
            CHECK(!m3Body_IsAwake(world, sphere), "and the sphere sleeps on");
            break;
        case CHANGE_MOVE:
            m3Body_SetTransform(world, next, (m3Pos3){32.0, -2.0, 0.0}, m3MakeIdentityQuat());
            break;
        case CHANGE_DISABLE:
            m3Body_Enable(world, next, false);
            break;
        case CHANGE_HOLE:
            m3HeightFieldShape_SetMaterials(world, tile, NULL, 0, cells);
            break;
        case CHANGE_FILTER:
            (void)m3Shape_SetFilter(world, tile, 1, 0, 0);
            break;
        case CHANGE_ADD:
            next = NewBody(world, &gd);
            NewHeightFieldShape(world, next, &sd, samples, SIDE, SIDE, 1.0f);
            break;
        case CHANGE_RIDER_FILTER:
        {
            m3ShapeId shape = {world->bodies.bodyShapeHead[sphere.index1 - 1] + 1, 0};
            shape.generation = world->shapes.shapePool.generations[shape.index1 - 1];
            CHECK(m3Shape_SetFilter(world, shape, 1, ~(uint64_t)2, 0) == m3_success,
                  "the sphere leaves the field");
            m3Body_SetAwake(world, sphere, false);
            break;
        }
        case CHANGE_RIDER_JOINT:
        {
            m3FilterJointDef jd = m3DefaultFilterJointDef();
            jd.bodyIdA = next;
            jd.bodyIdB = sphere;
            CHECK(NewFilterJoint(world, &jd).index1 != 0, "the joint is made");
            m3Body_SetAwake(world, sphere, false);
            break;
        }
        default:
            break;
        }
        for (int32_t i = 0; i < 4; ++i)
        {
            CHECK(m3World_Step(world, 1.0f / 60.0f, 4) == m3_success, "the change steps");
            int32_t points = 0;
            // An awake sphere has moved on since its manifold was built.
            bool same = KeptAsRebuilt(world, &points) || m3Body_IsAwake(world, sphere);
            if (!same || points == 0)
            {
                printf("  change %d, side %d, step %d: %s, %d points\n", (int)change,
                       (int)(run % 2), (int)i, same ? "same" : "stale", (int)points);
            }
            CHECK(same, "a manifold beside a seam is what a rebuild gives");
            CHECK(points > 0, "and the sphere is held");
        }
        m3DestroyWorld(world);
    }
}

// The roof over a seam at x 32 for the search below: flat, or a low or a
// high ridge along it, with a bump at every other sample.
static float Roof(float x, float z, float slope)
{
    return 1.0f - slope * fabsf(x - 32.0f) + (fmodf(z, 2.0f) < 0.5f ? 2.0f * slope : 0.0f);
}

// A sphere or a capsule along the seam, a millimeter deep in its crest, at
// many places along it, leaning over by many angles and off the seam by
// millionths of a meter: two fields that are turned or stand at different
// heights judge it in different frames, and one of them holds it every
// time.
static void TestNoContactIsLostOnACrest(void)
{
    enum
    {
        PLACES = 1000
    };
    static const float kSlopes[4] = {0.0f, 0.001f, 0.004f, 0.2f};
    for (int32_t run = 0; run < 32; ++run)
    {
        float slope = kSlopes[run % 4];
        float angle = run / 4 % 2 == 0 ? 0.0f : 0.7f;
        double far = run / 8 % 2 == 0 ? 0.0 : 900.0;
        Rider rider = run / 16 == 0 ? RIDER_SPHERE : RIDER_CAPSULE;
        m3Quat frame = Yaw(angle);
        m3WorldDef def = m3DefaultWorldDef();
        m3World* world = NewWorld(&def);
        static float samples[SIDE * SIDE];
        m3BodyDef gd = m3DefaultBodyDef();
        m3ShapeDef sd = m3DefaultShapeDef();
        int32_t fields[2];
        for (int32_t f = 0; f < 2; ++f)
        {
            // The second field stands on the seam's far corner, turned
            // half around, 0.37 m higher with samples as much lower.
            float up = f == 0 ? 0.0f : 0.37f;
            for (int32_t i = 0; i < SIDE * SIDE; ++i)
            {
                float x = f == 0 ? (float)(i % SIDE) : 64.0f - (float)(i % SIDE);
                float z = f == 0 ? (float)(i / SIDE) : 32.0f - (float)(i / SIDE);
                samples[i] = Roof(x, z, slope) - up;
            }
            m3Vec3 r = m3RotateVec3(frame, f == 0 ? (m3Vec3){0.0f, 0.0f, 0.0f}
                                                  : (m3Vec3){64.0f, up, 32.0f});
            gd.position = (m3Pos3){far + (double)r.x, (double)r.y, (double)r.z - far};
            gd.rotation = f == 0 ? frame : m3NormalizeQuat(m3MulQuat(frame, Yaw(M3_PI)));
            fields[f] =
                NewHeightFieldShape(world, NewBody(world, &gd), &sd, samples, SIDE, SIDE, 1.0f)
                    .index1 -
                1;
        }
        m3BodyId body =
            AddRider(world, rider, (m3Pos3){0.0, 50.0, 0.0}, frame, (m3Vec3){0.0f, 0.0f, 0.0f});
        int32_t slot = body.index1 - 1;
        int32_t shape = world->bodies.bodyShapeHead[slot];
        int32_t lost = 0;
        for (int32_t i = 0; i < PLACES; ++i)
        {
            float z = 10.0f + 0.0086f * (float)i;
            float off = 1.0e-6f * (float)(i % 11 - 5);
            float whole = floorf(z);
            float crest =
                Roof(32.0f, whole, slope) +
                (z - whole) * (Roof(32.0f, whole + 1.0f, slope) - Roof(32.0f, whole, slope));
            float lean = slope * ((float)(i % 41) - 20.0f) / 20.0f;
            m3Vec3 out = m3Normalize3((m3Vec3){lean, 1.0f, 0.0f});
            m3Vec3 center =
                m3RotateVec3(frame, m3Add3((m3Vec3){32.0f + off, crest, z}, m3MulSV3(0.499f, out)));
            world->bodies.transforms[slot].p =
                (m3Pos3){far + (double)center.x, (double)center.y, (double)center.z - far};
            int32_t points = 0;
            for (int32_t f = 0; f < 2; ++f)
            {
                m3Manifold m;
                memset(&m, 0, sizeof(m));
                m3CollideHeightFieldConvex(world, &m, fields[f], shape, 1, NULL);
                points += m.pointCount;
            }
            lost += points == 0 ? 1 : 0;
        }
        if (lost > 0)
        {
            printf("  rider %d, slope %.3f, turned %.1f, %.0f m out: %d of %d places without a "
                   "contact\n",
                   (int)rider, (double)slope, (double)angle, far, (int)lost, (int)PLACES);
        }
        CHECK(lost == 0, "one of two fields holds what lies on the crest between them");
        m3DestroyWorld(world);
    }
}

// Two fields that meet at x = 0 of a frame turned about y, the second
// turned half around and apart meters off the first: the ground rises by
// left before the seam and by right after it.
typedef struct Seam
{
    m3World* world;
    m3Quat frame;
    int32_t fields[2];
} Seam;

static Seam MakeSeam(int32_t side, float cell, float left, float right, float angle, float apart)
{
    static float samples[255 * 255];
    m3WorldDef def = m3DefaultWorldDef();
    Seam seam = {NewWorld(&def), Yaw(angle), {0, 0}};
    m3BodyDef gd = m3DefaultBodyDef();
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.friction = 0.0f;
    float width = (float)(side - 1) * cell;
    for (int32_t f = 0; f < 2; ++f)
    {
        float slope = f == 0 ? left : -right;
        for (int32_t i = 0; i < side * side; ++i)
        {
            samples[i] = slope * ((float)(i % side) * cell - width);
        }
        m3Vec3 r = m3RotateVec3(seam.frame, f == 0 ? (m3Vec3){-width, 0.0f, 0.0f}
                                                   : (m3Vec3){width + apart, 0.0f, width});
        gd.position = (m3Pos3){(double)r.x, (double)r.y, (double)r.z};
        gd.rotation = f == 0 ? seam.frame : m3NormalizeQuat(m3MulQuat(seam.frame, Yaw(M3_PI)));
        m3ShapeId id = NewHeightFieldShape(seam.world, NewBody(seam.world, &gd), &sd, samples, side,
                                           side, cell);
        seam.fields[f] = id.index1 - 1;
    }
    return seam;
}

// The height at which a sphere of radius r over x touches the ground of a
// seam: on the slope before it, the one after it, or the crest between.
static float RestingHeight(float x, float r, float left, float right)
{
    float before = left * x + r * sqrtf(1.0f + left * left);
    float after = right * x + r * sqrtf(1.0f + right * right);
    if (left <= right)
    {
        return before > after ? before : after;
    }
    if (x + r * left / sqrtf(1.0f + left * left) <= 0.0f)
    {
        return before;
    }
    return x + r * right / sqrtf(1.0f + right * right) >= 0.0f ? after : sqrtf(r * r - x * x);
}

// Two pairs decide apart what each leaves to the other, so this looks at
// them together, with the shape put at every place of the strip on both
// sides of a seam: by millionths of a meter, by half millimeters and by
// half centimeters. Some field always holds it, and no normal leans more
// than the ground does.
static void SweepSeam(int32_t side, float cell, float left, float right, float angle, float apart,
                      Rider rider, float turn)
{
    Seam seam = MakeSeam(side, cell, left, right, angle, apart);
    m3Quat rotation = m3NormalizeQuat(m3MulQuat(seam.frame, Yaw(turn)));
    m3BodyId body =
        AddRider(seam.world, rider, (m3Pos3){0.0, 50.0, 0.0}, rotation, (m3Vec3){0.0f, 0.0f, 0.0f});
    int32_t slot = body.index1 - 1;
    int32_t shape = seam.world->bodies.bodyShapeHead[slot];
    float leanLeft = -left / sqrtf(1.0f + left * left);
    float leanRight = -right / sqrtf(1.0f + right * right);
    // Rounding, and the lean over the gap between corners that lie apart.
    float slack = 1.0e-3f + 2.0f * fabsf(apart) / 0.5f;
    float low = (leanLeft < leanRight ? leanLeft : leanRight) - slack;
    float high = (leanLeft < leanRight ? leanRight : leanLeft) + slack;
    int32_t lost = 0;
    int32_t leaning = 0;
    float worst = 0.0f;
    for (int32_t i = 0; i < 213; ++i)
    {
        float x = i < 11    ? 1.0e-6f * (float)(i - 5)
                  : i < 112 ? 0.5e-3f * (float)(i - 61)
                            : 5.0e-3f * (float)(i - 162);
        float z = cell * ((float)(side / 2) + 0.0371f * (float)(i % 27));
        float y = RestingHeight(x, 0.499f, left, right);
        m3Vec3 at = m3RotateVec3(seam.frame, (m3Vec3){x, y, z});
        seam.world->bodies.transforms[slot].p = (m3Pos3){(double)at.x, (double)at.y, (double)at.z};
        int32_t points = 0;
        for (int32_t f = 0; f < 2; ++f)
        {
            m3Manifold m;
            memset(&m, 0, sizeof(m));
            m3CollideHeightFieldConvex(seam.world, &m, seam.fields[f], shape, 1, NULL);
            if (m.pointCount == 0)
            {
                continue;
            }
            points += m.pointCount;
            float lean = m3InvRotateVec3(seam.frame, m.normal).x;
            if (lean < low || lean > high)
            {
                leaning += 1;
                worst = fabsf(lean) > fabsf(worst) ? lean : worst;
            }
        }
        lost += points == 0 ? 1 : 0;
    }
    if (lost > 0 || leaning > 0)
    {
        printf("  %d samples of %.1f m, slopes %.3f and %.3f, turned %.1f, apart %.3f, rider %d: "
               "%d places without a contact, %d with a leaning normal, worst %.4f\n",
               (int)side, (double)cell, (double)left, (double)right, (double)angle, (double)apart,
               (int)rider, (int)lost, (int)leaning, (double)worst);
    }
    CHECK(lost == 0, "some field holds a shape at every place beside a seam");
    CHECK(leaning == 0, "and no normal leans more than the ground does");
    m3DestroyWorld(seam.world);
}

static void TestNothingIsLostOrLeansBesideASeam(void)
{
    static const float kSlopes[7][2] = {{0.0f, 0.0f},     {0.1f, -0.1f}, {-0.1f, 0.1f},
                                        {0.2f, 0.2f},     {0.0f, -0.1f}, {0.1f, 0.0f},
                                        {0.002f, -0.002f}};
    for (int32_t turned = 0; turned < 2; ++turned)
    {
        float angle = turned == 0 ? 0.0f : 0.7f;
        for (int32_t s = 0; s < 7; ++s)
        {
            float left = kSlopes[s][0];
            float right = kSlopes[s][1];
            SweepSeam(SIDE, 1.0f, left, right, angle, 0.0f, RIDER_SPHERE, 0.0f);
            SweepSeam(SIDE, 0.1f, left, right, angle, 0.0f, RIDER_SPHERE, 0.0f);
            SweepSeam(255, 1.0f, left, right, angle, 0.0f, RIDER_SPHERE, 0.0f);
            SweepSeam(SIDE, 1.0f, left, right, angle, 0.0f, RIDER_CAPSULE, 0.0f);
            SweepSeam(255, 1.0f, left, right, angle, 0.0f, RIDER_CAPSULE, 0.0f);
        }
        // A capsule across the seam and one askew, and corners that meet
        // within the tolerance only, with a gap and with an overlap.
        SweepSeam(SIDE, 1.0f, 0.0f, 0.0f, angle, 0.0f, RIDER_CAPSULE, 0.5f * M3_PI);
        SweepSeam(SIDE, 1.0f, 0.0f, 0.0f, angle, 0.0f, RIDER_CAPSULE, 0.4f);
        for (int32_t k = 0; k < 2; ++k)
        {
            float apart = k == 0 ? 0.004f : -0.004f;
            SweepSeam(SIDE, 1.0f, 0.0f, 0.0f, angle, apart, RIDER_SPHERE, 0.0f);
            SweepSeam(SIDE, 1.0f, 0.0f, 0.0f, angle, apart, RIDER_CAPSULE, 0.0f);
        }
    }
}

// Slides at 5 to 20 m/s whose first step begins 1 to 20 mm short of a flat
// seam, where a contact on the edge ahead would lift the shape.
static void TestFastSlidesStayLevel(void)
{
    for (int32_t run = 0; run < 160; ++run)
    {
        float start = -1.0e-3f * (float)(run % 20 + 1);
        Rider rider = run / 20 % 2 == 0 ? RIDER_SPHERE : RIDER_CAPSULE;
        int32_t side = run / 40 % 2 == 0 ? SIDE : 255;
        float speed = run / 80 == 0 ? 20.0f : 5.0f;
        Seam seam = MakeSeam(side, 1.0f, 0.0f, 0.0f, run % 2 == 0 ? 0.0f : 0.7f, 0.0f);
        m3Vec3 at = m3RotateVec3(seam.frame, (m3Vec3){start, 0.4999f, (float)(side / 2) + 0.3f});
        m3BodyId body =
            AddRider(seam.world, rider, (m3Pos3){(double)at.x, (double)at.y, (double)at.z},
                     seam.frame, m3RotateVec3(seam.frame, (m3Vec3){speed, 0.0f, 0.0f}));
        double high = 0.0;
        for (int32_t i = 0; i < 20; ++i)
        {
            CHECK(m3World_Step(seam.world, 1.0f / 60.0f, 4) == m3_success, "the slide steps");
            double y = m3Body_GetPosition(seam.world, body).y;
            high = y > high ? y : high;
        }
        if (high > 0.5002)
        {
            printf("  rider %d at %.0f m/s from %.0f mm, %d samples: rises to %.4f\n", (int)rider,
                   (double)speed, 1000.0 * (double)start, (int)side, high);
        }
        CHECK(high <= 0.5002, "a fast slide over a flat seam stays level");
        m3DestroyWorld(seam.world);
    }
}

// Two flat fields of 4 m side by side, the one toward -x 2.4 mm lower. A
// capsule held 1 mm deep in the edge of the higher one while it reaches over
// the lower keeps its contact with the higher, however it lies.
static void TestCapsuleKeepsTheHigherField(void)
{
    // radius, half length, turn, lean, share of the half length past the edge
    static const double poses[6][5] = {
        {0.115, 0.196, 1.48, 0.0225, 0.06}, {0.208, 0.375, -1.44, 0.0294, 0.25},
        {0.210, 0.406, 1.45, 0.0288, 0.01}, {0.200, 0.300, 1.20, -0.0200, 0.30},
        {0.100, 0.250, 1.55, 0.0100, 0.50}, {0.500, 0.400, -1.30, 0.0050, 0.70}};
    static const float flat[25];
    m3WorldDef def = m3DefaultWorldDef();
    m3World* world = NewWorld(&def);
    m3World_SetGravity(world, (m3Vec3){0.0f, 0.0f, 0.0f});
    m3BodyDef bd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.localPosition = (m3Vec3){0.0f, 0.0f, -2.0f};
    m3ShapeId higher = NewHeightFieldShape(world, ground, &sd, flat, 5, 5, 1.0f);
    sd.localPosition = (m3Vec3){-4.0f, -0.0024f, -2.0f};
    NewHeightFieldShape(world, ground, &sd, flat, 5, 5, 1.0f);
    for (int32_t i = 0; i < 6; ++i)
    {
        const double* p = poses[i];
        m3Vec3 end = {(float)(p[1] * cos(p[3]) * cos(p[2])), (float)(p[1] * sin(p[3])),
                      (float)(p[1] * cos(p[3]) * sin(p[2]))};
        double before = 1.0 - p[4]; // the share of the core before the edge
        bd.type = m3_dynamicBody;
        bd.position = (m3Pos3){-(double)end.x * before,
                               p[0] / cos(p[3]) - 0.001 - before * (double)end.y, 0.05};
        m3BodyId body = NewBody(world, &bd);
        m3MotionLocks locks = {true, true, true, true, true, true};
        m3Body_SetMotionLocks(world, body, locks);
        m3ShapeDef shape = m3DefaultShapeDef();
        m3Capsule capsule = {{-end.x, -end.y, -end.z}, end, (float)p[0]};
        NewCapsuleShape(world, body, &shape, &capsule);
        (void)m3World_Step(world, 1.0f / 60.0f, 1);
        (void)m3World_Step(world, 1.0f / 60.0f, 1);
        m3ContactData contacts[2];
        int32_t count = m3Body_GetContactData(world, body, contacts, 2);
        bool found = false;
        for (int32_t c = 0; c < count && c < 2; ++c)
        {
            found = found || contacts[c].shapeIdA.index1 == higher.index1;
        }
        CHECK(found, "a capsule over the border touches the higher field");
        CHECK(m3DestroyBody(world, body) == m3_success, "and makes room for the next");
    }
    m3DestroyWorld(world);
}

int main(void)
{
    TestCapsuleKeepsTheHigherField();
    TestNothingIsLostOrLeansBesideASeam();
    TestFastSlidesStayLevel();
    TestSleepersFollowTheirNeighbor();
    TestNoContactIsLostOnACrest();
    TestSlidesKeepTheirSpeed();
    TestCreasesCollide();
    TestOtherBordersStay();
    TestWalkersAndWheels();
    TestNeighborsComeAndGo();
    if (s_failures == 0)
    {
        printf("test_hf_seam: all checks passed\n");
    }
    return s_failures == 0 ? 0 : 1;
}
