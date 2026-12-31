// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The laws of tools/laws.c that take more than one or two bodies.

#include "laws.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static double Random(uint32_t* seed)
{
    *seed = *seed * 1664525u + 1013904223u;
    return (double)(*seed >> 8) / 16777216.0;
}

static m3Quat RandomTurn(uint32_t* seed)
{
    double q[4];
    double sum = 0.0;
    for (int32_t i = 0; i < 4; ++i)
    {
        q[i] = Random(seed) - 0.5;
        sum += q[i] * q[i];
    }
    double s = 1.0 / sqrt(sum);
    return (m3Quat){(float)(s * q[0]), (float)(s * q[1]), (float)(s * q[2]), (float)(s * q[3])};
}

enum
{
    PLATE,
    PLANE,
    MESH,
    FIELD,
    VOXELS,
    MOVING_PLATE,
    GROUNDS
};
static const char* const k_grounds[GROUNDS] = {"a plate of 1 cm", "a plane",
                                               "a mesh",          "a height field",
                                               "voxels",          "a plate of 2 cm that can move"};

// A level ground of 16 m whose top is at zero.
static void Ground(m3World* world, int32_t kind)
{
    m3ShapeDef def = m3DefaultShapeDef();
    m3ShapeId shape;
    if (kind == PLATE)
    {
        (void)LawBox(world, m3_staticBody, (m3Pos3){8.0, -0.005, 8.0},
                     (m3Vec3){20.0f, 0.005f, 20.0f}, 0.5f);
    }
    else if (kind == MOVING_PLATE)
    {
        (void)LawBox(world, m3_kinematicBody, (m3Pos3){8.0, -0.01, 8.0},
                     (m3Vec3){20.0f, 0.01f, 20.0f}, 0.5f);
    }
    else if (kind == PLANE)
    {
        m3Plane plane = {{0.0f, 1.0f, 0.0f}, 0.0f};
        LawMust(m3CreatePlaneShape(world, LawBody(world, m3_staticBody, (m3Pos3){0.0, 0.0, 0.0}),
                                   &def, &plane, &shape),
                "a plane");
    }
    else if (kind == VOXELS)
    {
        static uint8_t cells[16 * 16 * 16];
        memset(cells, 1, sizeof(cells));
        for (int32_t i = 0; i < 9; ++i)
        {
            int32_t row = i / 3;
            m3Pos3 at = {8.0 * (i % 3) - 4.0, -8.0, 8.0 * row - 4.0};
            m3BodyId body = LawBody(world, m3_staticBody, at);
            LawMust(m3CreateVoxelChunkShape(world, body, &def, cells, NULL, 0.5f, &shape),
                    "a chunk");
        }
    }
    else
    {
        enum
        {
            N = 25
        };
        static float heights[N * N];
        static m3Vec3 corners[N * N];
        static uint16_t indices[6 * (N - 1) * (N - 1)];
        int32_t count = 0;
        for (int32_t i = 0; i < N * N; ++i)
        {
            heights[i] = 0.0f;
            int32_t row = i / N;
            corners[i] = (m3Vec3){(float)(i % N), 0.0f, (float)row};
            if (i % N < N - 1 && row < N - 1)
            {
                const int32_t at[6] = {i, i + N, i + 1, i + 1, i + N, i + N + 1};
                for (int32_t k = 0; k < 6; ++k)
                {
                    indices[count++] = (uint16_t)at[k];
                }
            }
        }
        m3BodyId body = LawBody(world, m3_staticBody, (m3Pos3){-4.0, 0.0, -4.0});
        LawMust(
            kind == MESH
                ? m3CreateMeshShape(world, body, &def, corners, N * N, indices, count / 3, &shape)
                : m3CreateHeightFieldShape(world, body, &def, heights, N, N, 1.0f, &shape),
            "a ground");
    }
}

enum
{
    SHOTS = 64
};

// Balls or boxes of 10 cm that do not see each other, over the middle of the ground, at any
// slant but the flattest, which carries none further than 5.2 m aside on its way down. They are
// turned at random.
static void Shoot(m3World* world, m3BodyId ids[SHOTS], bool box, bool bullet, double speed,
                  uint32_t seed)
{
    for (int32_t k = 0; k < SHOTS; ++k)
    {
        m3BodyDef body = m3DefaultBodyDef();
        body.type = m3_dynamicBody;
        body.enableBullet = bullet;
        int32_t row = k / 8;
        body.position = (m3Pos3){2.75 + 1.5 * (k % 8), 0.5 + 1.5 * Random(&seed), 2.75 + 1.5 * row};
        body.rotation = RandomTurn(&seed);
        double slant = 1.2 * Random(&seed);
        double about = 2.0 * LAW_PI * Random(&seed);
        body.linearVelocity =
            (m3Vec3){(float)(speed * sin(slant) * cos(about)), -(float)(speed * cos(slant)),
                     (float)(speed * sin(slant) * sin(about))};
        LawMust(m3CreateBody(world, &body, &ids[k]), "a shot");
        m3ShapeDef def = m3DefaultShapeDef();
        def.groupIndex = -1;
        def.friction = 0.9f;
        m3Sphere ball = {{0.0f, 0.0f, 0.0f}, 0.05f};
        m3ShapeId shape;
        LawMust(box ? m3CreateBoxShape(world, ids[k], &def, (m3Vec3){0.05f, 0.05f, 0.05f}, &shape)
                    : m3CreateSphereShape(world, ids[k], &def, &ball, &shape),
                "a shot's shape");
    }
}

// How many of the shots do not strike the ground, or go through it within a second. One that is
// pressed into it and comes back is not through, and one that strikes and leaves over an edge
// has passed. Where a shot is under the ground, it went through where its last way crossed it.
static int32_t Through(m3World* world, const m3BodyId ids[SHOTS])
{
    const LawSetting s = {60.0, 4, 0.0};
    int32_t wrong = 0;
    bool struck[SHOTS] = {false};
    bool gone[SHOTS] = {false};
    m3Pos3 last[SHOTS];
    double down[SHOTS];
    for (int32_t k = 0; k < SHOTS; ++k)
    {
        last[k] = m3Body_GetPosition(world, ids[k]);
        down[k] = (double)m3Body_GetLinearVelocity(world, ids[k]).y;
    }
    for (int32_t step = 0; step < 60; ++step)
    {
        LawGo(world, &s, 1);
        for (int32_t k = 0; k < SHOTS; ++k)
        {
            m3Pos3 p = m3Body_GetPosition(world, ids[k]);
            struck[k] =
                struck[k] || (double)m3Body_GetLinearVelocity(world, ids[k]).y > 0.5 * down[k];
            if (!gone[k] && p.y < -0.3)
            {
                double t = last[k].y > 0.0 ? last[k].y / (last[k].y - p.y) : 0.0;
                double x = last[k].x + t * (p.x - last[k].x);
                double z = last[k].z + t * (p.z - last[k].z);
                gone[k] = true;
                wrong += x > -4.0 && x < 20.0 && z > -4.0 && z < 20.0 ? 1 : 0;
            }
            last[k] = p;
        }
    }
    for (int32_t k = 0; k < SHOTS; ++k)
    {
        wrong += !gone[k] && !struck[k] ? 1 : 0;
    }
    return wrong;
}

// What is shot at ground does not get through it: every body at ground that stands, and a
// bullet at ground that can move.
void LawShots(Law* law)
{
    const double speeds[] = {5.0, 20.0, 60.0, 200.0};
    for (int32_t i = 0; i < GROUNDS * 4 * 4; ++i)
    {
        int32_t kind = i % GROUNDS;
        double speed = speeds[i / GROUNDS % 4];
        bool box = i / (GROUNDS * 4) % 2 == 1;
        bool bullet = i / (GROUNDS * 8) == 1;
        if (kind == MOVING_PLATE && !bullet)
        {
            continue; // only a bullet asks after what can move
        }
        m3WorldDef def = m3DefaultWorldDef();
        def.gravity = (m3Vec3){0.0f, -9.81f, 0.0f};
        def.enableSleep = false;
        def.voxelCapacity = 9;
        m3World* world = LawNewWorld(&def);
        Ground(world, kind);
        m3BodyId ids[SHOTS];
        Shoot(world, ids, box, bullet, speed, 77u + (uint32_t)i);
        LawAsk(law, (double)Through(world, ids), 0.5, "of 64 %s%s at %.0f m/s through %s",
               box ? "boxes" : "balls", bullet ? ", bullets," : "", speed, k_grounds[kind]);
        m3DestroyWorld(world);
    }
}

// A press that comes down on a box on the ground at a tenth of its height a second for a third
// of it: the box is pressed, stays between them, and goes through neither.
void LawPress(Law* law)
{
    for (int32_t i = 0; i < LAW_SETTINGS * LAW_SIZES; ++i)
    {
        const LawSetting* s = &k_lawSettings[i % LAW_SETTINGS];
        float half = 0.5f * k_lawSizes[i / LAW_SETTINGS];
        double size = 2.0 * (double)half;
        m3World* world = LawWorld(9.81);
        (void)LawBox(world, m3_staticBody, (m3Pos3){s->at, -(double)half, 0.0},
                     (m3Vec3){10.0f * half, half, 10.0f * half}, 0.5f);
        m3BodyId box = LawBox(world, m3_dynamicBody, (m3Pos3){s->at, (double)half, 0.0},
                              (m3Vec3){half, half, half}, 0.5f);
        m3BodyId press = LawBox(world, m3_kinematicBody, (m3Pos3){s->at, 3.02 * (double)half, 0.0},
                                (m3Vec3){10.0f * half, half, 10.0f * half}, 0.5f);
        m3Body_SetLinearVelocity(world, press, (m3Vec3){0.0f, -0.1f * (float)size, 0.0f});
        LawGo(world, s, (int32_t)(3.0 * s->hz));
        m3Pos3 p = m3Body_GetPosition(world, box);
        double top = 2.02 * (double)half - 0.3 * size;
        // Between the two the middle of the box stays in the gap that is left.
        double out = fmax(fmax(-p.y, p.y - top), 0.0);
        bool between = hypot(p.x - s->at, p.z) < 9.0 * (double)half;
        LawAsk(law, LawIf(between, out), 0.01 * size, "%.2f m at %.0f Hz x %d, %.0e m out", size,
               s->hz, s->substeps, s->at);
        m3DestroyWorld(world);
    }
}

// A box on a belt goes with it, and one on a platform that moves goes with that: the same
// speed after two seconds, within a hundredth.
void LawBelt(Law* law)
{
    for (int32_t i = 0; i < LAW_SETTINGS * LAW_SIZES * 2; ++i)
    {
        const LawSetting* s = &k_lawSettings[i % LAW_SETTINGS];
        float half = 0.5f * k_lawSizes[i / LAW_SETTINGS % LAW_SIZES];
        bool belt = i < LAW_SETTINGS * LAW_SIZES;
        m3World* world = LawWorld(9.81);
        m3BodyId ground =
            LawBody(world, belt ? m3_staticBody : m3_kinematicBody, (m3Pos3){s->at, -1.0, 0.0});
        m3ShapeDef def = m3DefaultShapeDef();
        def.surfaceVelocity = belt ? (m3Vec3){2.0f, 0.0f, 0.0f} : (m3Vec3){0.0f, 0.0f, 0.0f};
        m3ShapeId shape;
        LawMust(m3CreateBoxShape(world, ground, &def, (m3Vec3){200.0f, 1.0f, 200.0f}, &shape),
                "a belt");
        if (!belt)
        {
            m3Body_SetLinearVelocity(world, ground, (m3Vec3){2.0f, 0.0f, 0.0f});
        }
        m3BodyId box = LawBox(world, m3_dynamicBody, (m3Pos3){s->at, (double)half, 0.0},
                              (m3Vec3){half, half, half}, 0.6f);
        LawGo(world, s, (int32_t)(2.0 * s->hz));
        m3Vec3 v = m3Body_GetLinearVelocity(world, box);
        LawAsk(law, LawLength((m3Vec3){v.x - 2.0f, v.y, v.z}), 0.02,
               "%s, %.2f m at %.0f Hz x %d, %.0e m out", belt ? "belt" : "platform",
               2.0 * (double)half, s->hz, s->substeps, s->at);
        m3DestroyWorld(world);
    }
}

// Twelve links that hang, with a load of up to a hundred links at the end. The chain is no more
// than 2 percent longer than its links at a light load, and 10 at a heavy one. No link moves by
// more than a centimeter a second, a fifth of what keeps a body from sleeping.
void LawChain(Law* law)
{
    const float loads[] = {1.0f, 10.0f, 100.0f};
    for (int32_t i = 0; i < LAW_SETTINGS * LAW_SIZES * 3; ++i)
    {
        const LawSetting* s = &k_lawSettings[i % LAW_SETTINGS];
        float half = 0.5f * k_lawSizes[i / LAW_SETTINGS % LAW_SIZES];
        float load = loads[i / (LAW_SETTINGS * LAW_SIZES)];
        double link = 2.0 * (double)half;
        m3World* world = LawWorld(9.81);
        m3BodyId links[12];
        m3BodyId last = LawBody(world, m3_staticBody, (m3Pos3){s->at, 0.0, 0.0});
        for (int32_t k = 0; k < 12; ++k)
        {
            m3BodyId next =
                LawBody(world, m3_dynamicBody, (m3Pos3){s->at, -link * ((double)k + 0.5), 0.0});
            m3ShapeDef def = m3DefaultShapeDef();
            def.density *= k == 11 ? load : 1.0f;
            m3ShapeId shape;
            LawMust(m3CreateBoxShape(world, next, &def, (m3Vec3){0.5f * half, half, 0.5f * half},
                                     &shape),
                    "a link");
            m3SphericalJointDef joint = m3DefaultSphericalJointDef();
            joint.bodyIdA = last;
            joint.bodyIdB = next;
            joint.localAnchorA = (m3Vec3){0.0f, k == 0 ? 0.0f : -half, 0.0f};
            joint.localAnchorB = (m3Vec3){0.0f, half, 0.0f};
            m3JointId id;
            LawMust(m3CreateSphericalJoint(world, &joint, &id), "a chain's joint");
            links[k] = next;
            last = next;
        }
        LawGo(world, s, (int32_t)(5.0 * s->hz));
        m3Pos3 p = m3Body_GetPosition(world, last);
        double longer = -p.y / (11.5 * link) - 1.0;
        LawAsk(law, longer, load > 50.0f ? 0.1 : 0.02,
               "length, %.2f m, a load of %.0f, at %.0f Hz x %d, %.0e m out", link, (double)load,
               s->hz, s->substeps, s->at);
        double most = 0.0;
        for (int32_t k = 0; k < 12; ++k)
        {
            most = fmax(most, LawLength(m3Body_GetLinearVelocity(world, links[k])));
        }
        LawAsk(law, most, 0.01, "still, %.2f m, a load of %.0f, at %.0f Hz x %d, %.0e m out", link,
               (double)load, s->hz, s->substeps, s->at);
        m3DestroyWorld(world);
    }
}

// A raft in still water comes to lie as deep in it as it is dense against the water, within 2
// percent of its height. It has 80 seconds for that, since the drag goes by the share of it that
// is under water, and is small for a light one.
void LawFloat(Law* law)
{
    const float shares[] = {0.1f, 0.5f, 0.9f};
    for (int32_t i = 0; i < LAW_SETTINGS * LAW_SIZES * 3; ++i)
    {
        const LawSetting* s = &k_lawSettings[i % LAW_SETTINGS];
        float half = 0.5f * k_lawSizes[i / LAW_SETTINGS % LAW_SIZES];
        float share = shares[i / (LAW_SETTINGS * LAW_SIZES)];
        m3World* world = LawWorld(9.81);
        m3WaterVolumeDef water = m3DefaultWaterVolumeDef();
        water.bounds.lowerBound = (m3Pos3){s->at - 500.0, -500.0, -500.0};
        water.bounds.upperBound = (m3Pos3){s->at + 500.0, 0.0, 500.0};
        m3WaterVolumeId id;
        LawMust(m3CreateWaterVolume(world, &water, &id), "water");
        m3BodyId box = LawBody(world, m3_dynamicBody, (m3Pos3){s->at, 0.0, 0.0});
        m3ShapeDef def = m3DefaultShapeDef();
        def.density = 1000.0f * share;
        m3ShapeId shape;
        // Flat, so that it lies upright.
        LawMust(
            m3CreateBoxShape(world, box, &def, (m3Vec3){2.0f * half, half, 2.0f * half}, &shape),
            "a raft");
        LawGo(world, s, (int32_t)(80.0 * s->hz));
        double y = m3Body_GetPosition(world, box).y;
        double wanted = (double)half * (1.0 - 2.0 * (double)share);
        LawAsk(law, (y - wanted) / (2.0 * (double)half), 0.02,
               "%.2f m, %.1f of the water, at %.0f Hz x %d, %.0e m out", 2.0 * (double)half,
               (double)share, s->hz, s->substeps, s->at);
        m3DestroyWorld(world);
    }
}

static double BallMass(double r)
{
    return LawDensity() * 4.0 / 3.0 * LAW_PI * r * r * r;
}

// A motor on a hinge that turns a wheel: at most its torque times the time over the inertia,
// then the speed asked for, both within 2 percent.
static void Turn(Law* law)
{
    for (int32_t i = 0; i < LAW_SETTINGS * LAW_SIZES; ++i)
    {
        const LawSetting* s = &k_lawSettings[i % LAW_SETTINGS];
        float r = 0.5f * k_lawSizes[i / LAW_SETTINGS];
        m3World* world = LawWorld(0.0);
        m3BodyId post = LawBody(world, m3_staticBody, (m3Pos3){s->at, 0.0, 0.0});
        m3BodyId wheel = LawBall(world, (m3Pos3){s->at, 0.0, 0.0}, r, 0.5f, 0.0f);
        double inertia = 0.4 * BallMass((double)r) * (double)r * (double)r;
        m3RevoluteJointDef def = m3DefaultRevoluteJointDef();
        def.bodyIdA = post;
        def.bodyIdB = wheel;
        def.localAxisA = (m3Vec3){0.0f, 0.0f, 1.0f};
        def.localAxisB = def.localAxisA;
        def.enableMotor = true;
        def.motorSpeed = 10.0f;
        def.maxMotorEffort = (float)(5.0 * inertia); // 5 rad/s^2
        m3JointId joint;
        LawMust(m3CreateRevoluteJoint(world, &def, &joint), "a motor");
        LawGo(world, s, (int32_t)s->hz);
        LawAsk(law, (double)m3Body_GetAngularVelocity(world, wheel).z - 5.0, 0.1,
               "gaining, %.2f m at %.0f Hz x %d, %.0e m out", 2.0 * (double)r, s->hz, s->substeps,
               s->at);
        LawGo(world, s, (int32_t)(2.0 * s->hz));
        LawAsk(law, (double)m3Body_GetAngularVelocity(world, wheel).z - 10.0, 0.05,
               "holding, %.2f m at %.0f Hz x %d, %.0e m out", 2.0 * (double)r, s->hz, s->substeps,
               s->at);
        m3DestroyWorld(world);
    }
}

// A motor that holds an arm out level against its weight. One with half as much again as that
// takes gives by less than half a degree in the first second, as the joint takes the weight up,
// and no more than that again in the next two. One with two thirds of it lets the arm go down,
// at least half as far as a third of its weight takes it in the first second.
static void Hold(Law* law)
{
    for (int32_t i = 0; i < LAW_SETTINGS * LAW_SIZES * 2; ++i)
    {
        const LawSetting* s = &k_lawSettings[i % LAW_SETTINGS];
        float r = 0.5f * k_lawSizes[i / LAW_SETTINGS % LAW_SIZES];
        bool strong = i < LAW_SETTINGS * LAW_SIZES;
        const double g = 9.81;
        double arm = 6.0 * (double)r;
        m3World* world = LawWorld(g);
        m3BodyId post = LawBody(world, m3_staticBody, (m3Pos3){s->at, 0.0, 0.0});
        m3BodyId bob = LawBall(world, (m3Pos3){s->at + arm, 0.0, 0.0}, r, 0.5f, 0.0f);
        double weight = BallMass((double)r) * g * arm;
        m3RevoluteJointDef def = m3DefaultRevoluteJointDef();
        def.bodyIdA = post;
        def.bodyIdB = bob;
        def.localAnchorB = (m3Vec3){-(float)arm, 0.0f, 0.0f};
        def.localAxisA = (m3Vec3){0.0f, 0.0f, 1.0f};
        def.localAxisB = def.localAxisA;
        def.enableMotor = true;
        def.maxMotorEffort = (float)(weight * (strong ? 1.5 : 2.0 / 3.0));
        m3JointId joint;
        LawMust(m3CreateRevoluteJoint(world, &def, &joint), "a motor");
        LawGo(world, s, (int32_t)s->hz);
        double first = -m3Body_GetPosition(world, bob).y / arm;
        LawGo(world, s, (int32_t)(2.0 * s->hz));
        double went = -m3Body_GetPosition(world, bob).y / arm - first;
        const char* format = "%s, %.2f m at %.0f Hz x %d, %.0e m out";
        if (strong)
        {
            LawAsk(law, first, 0.0087, format, "gives", 2.0 * (double)r, s->hz, s->substeps, s->at);
            LawAsk(law, went, 0.0087, format, "holds", 2.0 * (double)r, s->hz, s->substeps, s->at);
        }
        else
        {
            bool down = first > fmin(0.1, 0.25 * g / 3.0 / arm);
            LawAsk(law, LawIf(down, 0.0), 0.0087, format, "too weak", 2.0 * (double)r, s->hz,
                   s->substeps, s->at);
        }
        m3DestroyWorld(world);
    }
}

void LawMotor(Law* law)
{
    Turn(law);
    Hold(law);
}

// A place or a speed on the level in the scene as it is, turned by a quarter about the vertical,
// or seen in a mirror of x or of z.
static void Seen(int32_t how, double x, double z, double out[2])
{
    out[0] = how == 1 ? -z : how == 2 ? -x : x;
    out[1] = how == 1 ? x : how == 3 ? -z : z;
}

// And back.
static void Unseen(int32_t how, double x, double z, double out[2])
{
    out[0] = how == 1 ? z : how == 2 ? -x : x;
    out[1] = how == 1 ? -x : how == 3 ? -z : z;
}

enum
{
    WALL = 13
};

// Throws a ball at a wall of twelve boxes and tells where each ends, seen as it was.
static void Wall(const LawSetting* s, int32_t how, double ends[WALL][3])
{
    m3World* world = LawWorld(9.81);
    (void)LawBox(world, m3_staticBody, (m3Pos3){s->at, -1.0, 0.0}, (m3Vec3){50.0f, 1.0f, 50.0f},
                 0.5f);
    m3BodyId ids[WALL];
    double at[2];
    for (int32_t k = 0; k < 12; ++k)
    {
        int32_t row = k / 4;
        Seen(how, 0.0, 1.02 * (k % 4) - 1.53, at);
        ids[k] = LawBox(world, m3_dynamicBody, (m3Pos3){s->at + at[0], 0.5 + row, at[1]},
                        (m3Vec3){0.5f, 0.5f, 0.5f}, 0.5f);
    }
    Seen(how, -4.0, 0.2, at);
    ids[12] = LawBall(world, (m3Pos3){s->at + at[0], 1.3, at[1]}, 0.5f, 0.5f, 0.0f);
    Seen(how, 12.0, 0.0, at);
    m3Body_SetLinearVelocity(world, ids[12], (m3Vec3){(float)at[0], 0.0f, (float)at[1]});
    LawGo(world, s, (int32_t)(0.5 * s->hz));
    for (int32_t k = 0; k < WALL; ++k)
    {
        m3Pos3 p = m3Body_GetPosition(world, ids[k]);
        Unseen(how, p.x - s->at, p.z, at);
        ends[k][0] = at[0];
        ends[k][1] = p.y;
        ends[k][2] = at[1];
    }
    m3DestroyWorld(world);
}

// The same scene turned by a quarter about the vertical, or seen in a mirror, comes out the
// same: nothing in the engine knows north. Asked for a time that is too short for the paths to
// part by rounding, of each body, within 5 cm. The ball has to have struck the wall.
void LawTurned(Law* law)
{
    static const char* const k_names[4] = {"", "turned", "mirrored in x", "mirrored in z"};
    for (int32_t i = 0; i < LAW_SETTINGS; ++i)
    {
        const LawSetting* s = &k_lawSettings[i];
        double plain[WALL][3];
        Wall(s, 0, plain);
        double moved = 0.0;
        for (int32_t k = 0; k < WALL - 1; ++k)
        {
            moved = fmax(moved, fabs(plain[k][0]));
        }
        for (int32_t how = 1; how < 4; ++how)
        {
            double ends[WALL][3];
            Wall(s, how, ends);
            double apart = 0.0;
            for (int32_t k = 0; k < WALL; ++k)
            {
                apart = fmax(apart, hypot(hypot(ends[k][0] - plain[k][0], ends[k][1] - plain[k][1]),
                                          ends[k][2] - plain[k][2]));
            }
            LawAsk(law, LawIf(moved > 0.2, apart), 0.05, "%s, at %.0f Hz x %d, %.0e m out",
                   k_names[how], s->hz, s->substeps, s->at);
        }
    }
}
