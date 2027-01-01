// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The laws of what lies in a heap (laws.h). A few bodies can be right where thousands are not:
// each pair has little to do with the next in a tower, and in a heap all strike at once.

#include "laws.h"

#include "maul3d/maul3d.h"

#include <float.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

enum
{
    BOXES = 10000,
    DOLLS = 300,
    COLUMNS = 400,
    HIGH = 8,   // boxes in a column
    PARTS = 10, // of a doll: trunk, head, and an upper and a lower part of each limb
    LINKS = 9,
};

// Numbers from 0 to 1, the same in every run.
static double Next(uint64_t* state)
{
    *state = *state * 6364136223846793005u + 1442695040888963407u;
    return (double)(*state >> 40) / 16777216.0;
}

static m3World* HeapWorld(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.gravity = (m3Vec3){0.0f, -9.81f, 0.0f};
    def.enableSleep = false;
    def.bodyCapacity = BOXES + 64;
    def.shapeCapacity = BOXES + 64;
    def.jointCapacity = DOLLS * LINKS;
    return LawNewWorld(&def);
}

// Asks for what a whole heap comes to, and prints it: a law lists its misses alone, and a heap
// that gets worse within its bound would not show. The bounds are not from physics. They are what
// eight other seeds found, the mean and four standard deviations.
static void AskOfHeap(Law* law, double found, double allowed, const char* what)
{
    printf("  %s: %.4g of %.4g\n", what, found, allowed);
    LawAsk(law, found, allowed, "%s", what);
}

static void Go(m3World* world, int32_t steps)
{
    for (int32_t i = 0; i < steps; ++i)
    {
        LawMust(m3World_Step(world, 1.0f / 60.0f, 4), "a step");
    }
    LawHasRoom(world);
}

// How deep two cubes lie in each other: the least way out along any of the fifteen axes that
// can part them, or less than nothing where one does. The engine is not asked.
static double Depth(m3Pos3 pA, m3Quat qA, m3Pos3 pB, m3Quat qB, double half)
{
    const m3Vec3 unit[3] = {{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}};
    m3Vec3 a[3];
    m3Vec3 b[3];
    m3Vec3 axes[15];
    int32_t count = 0;
    for (int32_t i = 0; i < 3; ++i)
    {
        a[i] = m3RotateVec3(qA, unit[i]);
        b[i] = m3RotateVec3(qB, unit[i]);
        axes[count++] = a[i];
        axes[count++] = b[i];
    }
    for (int32_t i = 0; i < 9; ++i)
    {
        axes[count++] = m3Cross3(a[i / 3], b[i % 3]);
    }
    m3Vec3 way = {(float)(pB.x - pA.x), (float)(pB.y - pA.y), (float)(pB.z - pA.z)};
    double least = DBL_MAX;
    for (int32_t i = 0; i < count; ++i)
    {
        double length = LawLength(axes[i]);
        if (length < 1.0e-3)
        {
            continue; // of edges that run alike
        }
        double wide = 0.0;
        for (int32_t k = 0; k < 3; ++k)
        {
            wide +=
                half * (fabs((double)m3Dot3(axes[i], a[k])) + fabs((double)m3Dot3(axes[i], b[k])));
        }
        least = fmin(least, (wide - fabs((double)m3Dot3(axes[i], way))) / length);
    }
    return least;
}

// The boxes' pairs that are deeper than a depth in each other.
static int32_t DeepPairs(const m3World* world, const m3BodyId* ids, int32_t count, double half,
                         double depth)
{
    static m3Pos3 at[BOXES];
    int32_t deep = 0;
    for (int32_t i = 0; i < count; ++i)
    {
        at[i] = m3Body_GetPosition(world, ids[i]);
        for (int32_t k = 0; k < i; ++k)
        {
            double x = at[i].x - at[k].x;
            double y = at[i].y - at[k].y;
            double z = at[i].z - at[k].z;
            if (x * x + y * y + z * z < 12.0 * half * half)
            {
                deep += Depth(at[i], m3Body_GetRotation(world, ids[i]), at[k],
                              m3Body_GetRotation(world, ids[k]), half) > depth
                            ? 1
                            : 0;
            }
        }
    }
    return deep;
}

// Ten thousand boxes of half a meter fall into a shaft of 14 by 14 m, turned at random, the last
// of them from 34 m. Four seconds later they have to lie on and not in each other, and most have
// to lie still. Counted for each box: the pairs that are deeper than a fifth of a box, and the
// boxes that go faster than 5 cm/s.
static void HeapOfBoxes(Law* law)
{
    static m3BodyId ids[BOXES];
    const double half = 0.25;
    m3World* world = HeapWorld();
    (void)LawBox(world, m3_staticBody, (m3Pos3){0.0, -1.0, 0.0}, (m3Vec3){8.0f, 1.0f, 8.0f}, 0.6f);
    for (int32_t k = 0; k < 4; ++k)
    {
        double side = k % 2 == 0 ? -7.5 : 7.5;
        m3Pos3 at = {k < 2 ? side : 0.0, 30.0, k < 2 ? 0.0 : side};
        m3Vec3 size = {k < 2 ? 0.5f : 8.0f, 30.0f, k < 2 ? 8.0f : 0.5f};
        (void)LawBox(world, m3_staticBody, at, size, 0.6f);
    }
    uint64_t state = 9;
    for (int32_t i = 0; i < BOXES; ++i)
    {
        int32_t layer = i / 256;
        m3Pos3 at = {0.85 * (i % 16) - 6.4 + 0.1 * Next(&state), 1.0 + 0.85 * layer,
                     0.85 * (i / 16 % 16) - 6.4 + 0.1 * Next(&state)};
        ids[i] = LawBox(world, m3_dynamicBody, at, (m3Vec3){0.25f, 0.25f, 0.25f}, 0.6f);
        m3Quat turn = {(float)Next(&state) - 0.5f, (float)Next(&state) - 0.5f,
                       (float)Next(&state) - 0.5f, (float)Next(&state) - 0.5f};
        m3Body_SetTransform(world, ids[i], at, m3NormalizeQuat(turn));
    }
    Go(world, 240);
    int32_t moving = 0;
    bool within = true;
    for (int32_t i = 0; i < BOXES; ++i)
    {
        m3Pos3 p = m3Body_GetPosition(world, ids[i]);
        within = within && fabs(p.x) < 8.0 && fabs(p.z) < 8.0 && p.y > -0.5 && p.y < 60.0;
        moving += LawLength(m3Body_GetLinearVelocity(world, ids[i])) < 0.05 ? 0 : 1;
    }
    double deep = within ? (double)DeepPairs(world, ids, BOXES, half, 0.4 * half) : 0.0;
    AskOfHeap(law, LawIf(within, deep / BOXES), 0.003, "boxes deeper than a fifth in each other");
    AskOfHeap(law, LawIf(within, (double)moving / BOXES), 0.12, "boxes that still move after 4 s");
    m3DestroyWorld(world);
}

// A joint between two parts of a doll, and where it holds each of them.
typedef struct Link
{
    m3BodyId a;
    m3BodyId b;
    m3Vec3 onA;
    m3Vec3 onB;
} Link;

static m3Vec3 Side(double x, double y)
{
    return (m3Vec3){(float)x, (float)y, 0.0f};
}

// A part of a doll: a box, a ball where its half size has no height, or a rod of a radius.
static m3BodyId Part(m3World* world, m3Pos3 at, m3Vec3 half, float radius, int32_t doll)
{
    m3BodyId body = LawBody(world, m3_dynamicBody, at);
    m3Body_SetLinearVelocity(world, body, (m3Vec3){2.0f, 0.0f, 0.0f});
    m3ShapeDef def = m3DefaultShapeDef();
    def.friction = 0.6f;
    def.density = 1000.0f;
    def.groupIndex = -(doll + 1); // the parts of one doll pass each other
    m3ShapeId shape;
    if (radius == 0.0f)
    {
        LawMust(m3CreateBoxShape(world, body, &def, half, &shape), "a trunk");
    }
    else if (half.y == 0.0f)
    {
        m3Sphere head = {{0.0f, 0.0f, 0.0f}, radius};
        LawMust(m3CreateSphereShape(world, body, &def, &head, &shape), "a head");
    }
    else
    {
        m3Capsule rod = {{0.0f, half.y, 0.0f}, {0.0f, -half.y, 0.0f}, radius};
        LawMust(m3CreateCapsuleShape(world, body, &def, &rod, &shape), "a limb");
    }
    return body;
}

static Link Ball(m3World* world, m3BodyId a, m3BodyId b, m3Vec3 onA, m3Vec3 onB, float cone)
{
    m3SphericalJointDef def = m3DefaultSphericalJointDef();
    def.bodyIdA = a;
    def.bodyIdB = b;
    def.localAnchorA = onA;
    def.localAnchorB = onB;
    def.enableCone = true;
    def.coneAngle = cone;
    m3JointId joint;
    LawMust(m3CreateSphericalJoint(world, &def, &joint), "a ball joint");
    return (Link){a, b, onA, onB};
}

static Link Hinge(m3World* world, m3BodyId a, m3BodyId b, float lower, float upper)
{
    m3RevoluteJointDef def = m3DefaultRevoluteJointDef();
    def.bodyIdA = a;
    def.bodyIdB = b;
    def.localAnchorA = Side(0.0, -0.175);
    def.localAnchorB = Side(0.0, 0.175);
    def.localAxisA = (m3Vec3){1.0f, 0.0f, 0.0f};
    def.localAxisB = (m3Vec3){1.0f, 0.0f, 0.0f};
    def.enableLimit = true;
    def.lowerAngle = lower;
    def.upperAngle = upper;
    m3JointId joint;
    LawMust(m3CreateRevoluteJoint(world, &def, &joint), "a hinge");
    return (Link){a, b, def.localAnchorA, def.localAnchorB};
}

static void Doll(m3World* world, int32_t doll, m3Pos3 at, Link links[LINKS])
{
    int32_t n = 0;
    m3BodyId trunk =
        Part(world, (m3Pos3){at.x, at.y + 0.3, at.z}, (m3Vec3){0.2f, 0.3f, 0.12f}, 0.0f, doll);
    m3BodyId head =
        Part(world, (m3Pos3){at.x, at.y + 0.8, at.z}, (m3Vec3){0.0f, 0.0f, 0.0f}, 0.12f, doll);
    links[n++] = Ball(world, trunk, head, Side(0.0, 0.35), Side(0.0, -0.15), 0.5f);
    for (int32_t limb = 0; limb < 4; ++limb)
    {
        bool leg = limb % 2 != 0;
        double x = (limb < 2 ? -1.0 : 1.0) * (leg ? 0.1 : 0.28);
        double y = leg ? -0.3 : 0.25;
        const m3Vec3 half = {0.0f, 0.15f, 0.0f};
        m3BodyId upper = Part(world, (m3Pos3){at.x + x, at.y + y + 0.1, at.z}, half, 0.05f, doll);
        m3BodyId lower = Part(world, (m3Pos3){at.x + x, at.y + y - 0.25, at.z}, half, 0.05f, doll);
        links[n++] = Ball(world, trunk, upper, Side(x, y), Side(0.0, 0.2), 1.2f);
        links[n++] = Hinge(world, upper, lower, leg ? -2.0f : 0.0f, leg ? 0.0f : 2.0f);
    }
}

static m3Pos3 PlaceOn(const m3World* world, m3BodyId body, m3Vec3 local)
{
    m3Pos3 p = m3Body_GetPosition(world, body);
    m3Vec3 at = m3RotateVec3(m3Body_GetRotation(world, body), local);
    return (m3Pos3){p.x + (double)at.x, p.y + (double)at.y, p.z + (double)at.z};
}

// Three hundred ragdolls fall down a flight of stairs onto each other. Asked is the joint that
// stands open the widest five seconds later. It is one of 2,700, caught between others, so it
// says little by itself; half a limb's radius would show in a game.
static void HeapOfDolls(Law* law)
{
    static Link links[DOLLS * LINKS];
    m3World* world = HeapWorld();
    (void)LawBox(world, m3_staticBody, (m3Pos3){20.0, -1.0, 0.0}, (m3Vec3){60.0f, 1.0f, 40.0f},
                 0.6f);
    for (int32_t i = 0; i < 24; ++i)
    {
        double high = 0.15 * (24 - i);
        (void)LawBox(world, m3_staticBody, (m3Pos3){0.25 + 0.5 * i, high, 0.0},
                     (m3Vec3){0.25f, (float)high, 8.0f}, 0.6f);
    }
    (void)LawBox(world, m3_staticBody, (m3Pos3){-4.0, 3.6, 0.0}, (m3Vec3){4.0f, 3.6f, 8.0f}, 0.6f);
    uint64_t state = 7;
    for (int32_t i = 0; i < DOLLS; ++i)
    {
        int32_t layer = i / 100;
        m3Pos3 at = {-7.0 + 1.1 * (i % 10) + 0.1 * Next(&state), 8.4 + 1.9 * layer,
                     -7.0 + 1.5 * (i / 10 % 10) + 0.1 * Next(&state)};
        Doll(world, i, at, &links[i * LINKS]);
    }
    Go(world, 300);
    double widest = 0.0;
    bool within = true;
    for (int32_t i = 0; i < DOLLS * LINKS; ++i)
    {
        m3Pos3 a = PlaceOn(world, links[i].a, links[i].onA);
        m3Pos3 b = PlaceOn(world, links[i].b, links[i].onB);
        within = within && fabs(a.x) < 100.0 && fabs(a.z) < 100.0 && a.y > -0.5 && a.y < 20.0;
        widest = fmax(widest, hypot(hypot(a.x - b.x, a.y - b.y), a.z - b.z));
    }
    AskOfHeap(law, LawIf(within, widest), 0.025, "ragdolls' joints open after 5 s");
    m3DestroyWorld(world);
}

// Four hundred columns of eight boxes of half a meter, each turned at random, strike each other
// and the ground at 7 m/s. Counted are the columns in which two boxes are ever deeper than a fifth
// of a box in each other, though several press one at once.
static void FallingColumns(Law* law)
{
    static m3BodyId ids[COLUMNS][HIGH];
    static bool deep[COLUMNS];
    const double half = 0.25;
    m3World* world = HeapWorld();
    (void)LawBox(world, m3_staticBody, (m3Pos3){0.0, -1.0, 0.0}, (m3Vec3){50.0f, 1.0f, 50.0f},
                 0.6f);
    uint64_t state = 5;
    for (int32_t i = 0; i < COLUMNS * HIGH; ++i)
    {
        int32_t column = i / HIGH;
        int32_t row = column / 20;
        m3Pos3 at = {4.0 * (column % 20) - 38.0 + 0.1 * Next(&state), 0.6 + 0.9 * (i % HIGH),
                     4.0 * row - 38.0 + 0.1 * Next(&state)};
        m3BodyId body = LawBox(world, m3_dynamicBody, at, (m3Vec3){0.25f, 0.25f, 0.25f}, 0.6f);
        m3Quat turn = {(float)Next(&state) - 0.5f, (float)Next(&state) - 0.5f,
                       (float)Next(&state) - 0.5f, (float)Next(&state) - 0.5f};
        m3Body_SetTransform(world, body, at, m3NormalizeQuat(turn));
        m3Body_SetLinearVelocity(world, body, (m3Vec3){0.0f, -7.0f, 0.0f});
        ids[column][i % HIGH] = body;
    }
    int32_t count = 0;
    for (int32_t step = 0; step < 60; ++step)
    {
        Go(world, 1);
        for (int32_t c = 0; c < COLUMNS; ++c)
        {
            if (!deep[c] && DeepPairs(world, ids[c], HIGH, half, 0.4 * half) > 0)
            {
                deep[c] = true;
                count += 1;
            }
        }
    }
    // A box that fell out of the scene overlaps nobody, and would make the number better.
    bool all = true;
    for (int32_t i = 0; i < COLUMNS * HIGH; ++i)
    {
        int32_t column = i / HIGH;
        int32_t row = column / 20;
        m3Pos3 p = m3Body_GetPosition(world, ids[column][i % HIGH]);
        all = all && p.y > 0.0 && p.y < 10.0 && fabs(p.x + 38.0 - 4.0 * (column % 20)) < 10.0 &&
              fabs(p.z + 38.0 - 4.0 * row) < 10.0;
    }
    AskOfHeap(law, LawIf(all, (double)count / COLUMNS), 0.08,
              "columns that strike deeper than a fifth of a box");
    m3DestroyWorld(world);
}

void LawHeap(Law* law)
{
    FallingColumns(law);
    HeapOfBoxes(law);
    HeapOfDolls(law);
}

// Whether a heap of 500 in a shaft falls asleep within the seconds.
static bool HeapSleeps(m3Vec3 halves, uint64_t state, int32_t seconds)
{
    enum
    {
        BODIES = 500,
        WIDE = 7
    };
    m3WorldDef def = m3DefaultWorldDef();
    def.pairCapacity = 32 * BODIES;
    m3World* world = LawNewWorld(&def);
    (void)LawBox(world, m3_staticBody, (m3Pos3){0.0, -1.0, 0.0}, (m3Vec3){6.0f, 1.0f, 6.0f}, 0.6f);
    for (int32_t side = -1; side <= 1; side += 2)
    {
        (void)LawBox(world, m3_staticBody, (m3Pos3){4.1 * side, 15.0, 0.0},
                     (m3Vec3){0.5f, 15.0f, 5.0f}, 0.6f);
        (void)LawBox(world, m3_staticBody, (m3Pos3){0.0, 15.0, 4.1 * side},
                     (m3Vec3){5.0f, 15.0f, 0.5f}, 0.6f);
    }
    static m3BodyId ids[BODIES];
    for (int32_t i = 0; i < BODIES; ++i)
    {
        int32_t row = i / WIDE % WIDE;
        int32_t layer = i / (WIDE * WIDE);
        m3Pos3 at = {0.95 * (i % WIDE) - 2.9 + 0.1 * Next(&state), 0.8 + 0.9 * layer,
                     0.95 * row - 2.9 + 0.1 * Next(&state)};
        ids[i] = LawBox(world, m3_dynamicBody, at, halves, 0.6f);
        m3Quat turn = {(float)Next(&state) - 0.5f, (float)Next(&state) - 0.5f,
                       (float)Next(&state) - 0.5f, (float)Next(&state) - 0.5f};
        m3Body_SetTransform(world, ids[i], at, m3NormalizeQuat(turn));
    }
    bool awake = true;
    for (int32_t step = 0; step < 60 * seconds && awake; ++step)
    {
        LawMust(m3World_Step(world, 1.0f / 60.0f, 4), "a step of a heap");
        awake = false;
        for (int32_t i = 0; i < BODIES && !awake; ++i)
        {
            awake = m3Body_IsAwake(world, ids[i]);
        }
    }
    LawHasRoom(world);
    m3DestroyWorld(world);
    return !awake;
}

// A heap comes to rest: all its bodies at once are under the speed that lets them sleep, for
// half a second. One that trembles between its neighbors keeps the whole heap awake. Which
// heap has such a one is chance, so eight of each kind are asked.
void LawQuiet(Law* law)
{
    enum
    {
        HEAPS = 8
    };
    static const char* const names[3] = {"cubes", "long boxes", "plates"};
    static const m3Vec3 halves[3] = {
        {0.25f, 0.25f, 0.25f}, {0.08f, 0.4f, 0.08f}, {0.35f, 0.04f, 0.35f}};
    for (int32_t kind = 0; kind < 3; ++kind)
    {
        int32_t awake = 0;
        for (int32_t heap = 0; heap < HEAPS; ++heap)
        {
            awake += HeapSleeps(halves[kind], (uint64_t)heap + 5u, 10) ? 0 : 1;
        }
        AskOfHeap(law, (double)awake / HEAPS, 0.15, names[kind]);
    }
}
