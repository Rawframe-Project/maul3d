// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// laws: asks of the engine what physics says, over a range of sizes, step rates and places.
// The golden values tell that a result has changed; this tells that one is wrong.
//
//   laws list                          the names of the laws
//   laws [law...]                      these laws, or all; every miss is a fault
//   laws check tools/laws.txt [law...] against the misses that are known
//
// Each law tells how many cases it asked, how many miss their tolerance, each miss that is not
// on file, and the case that comes nearest to its tolerance or furthest past it. A tolerance
// stands beside its law with its reason. A scene that goes wrong is a miss and not left out: the
// step refuses it, a body is at no number, or what the law is about never happens. Known misses
// stand in tools/laws.txt, each on its own line.
//
// What none asks yet: one thread against many (the twins in test/ do), springs, limits and
// wheels under load, meshes under stacks, soft bodies, voxels, characters, and vehicles.

#include "laws.h"

#include "maul3d/maul3d.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// A thrown body. The step adds gravity to the velocity and then the velocity to the place, so
// after n substeps of h it is lower than on the parabola by g h t / 2: that is the method's
// known error and not asked for. What is left is rounding: of the velocity, a float, in each
// substep, over the way.
static void Fall(Law* law)
{
    const double g = 9.81;
    for (int32_t i = 0; i < LAW_SETTINGS * LAW_SIZES; ++i)
    {
        const LawSetting* s = &k_lawSettings[i % LAW_SETTINGS];
        float size = k_lawSizes[i / LAW_SETTINGS];
        m3World* world = LawWorld(g);
        m3BodyId ball = LawBall(world, (m3Pos3){s->at, 0.0, 0.0}, 0.5f * size, 0.5f, 0.0f);
        m3Body_SetLinearVelocity(world, ball, (m3Vec3){7.0f, 11.0f, -3.0f});
        int32_t steps = (int32_t)(2.0 * s->hz);
        LawGo(world, s, steps);
        double n = (double)steps * s->substeps;
        double h = 1.0 / (s->hz * s->substeps);
        m3Pos3 p = m3Body_GetPosition(world, ball);
        double x = 7.0 * n * h;
        double y = 11.0 * n * h - 0.5 * g * h * h * n * (n + 1.0);
        double off = hypot(hypot(p.x - s->at - x, p.y - y), p.z + 3.0 * n * h);
        LawAsk(law, off, 2.0e-6 * n * h * 20.0 * sqrt(n) + 1.0e-15 * s->at,
               "%.2f m at %.0f Hz x %d, %.0e m out", (double)size, s->hz, s->substeps, s->at);
        m3DestroyWorld(world);
    }
}

// A box on a slope of a share of its friction angle. The ground does not push back in the first
// substep yet, so the box gets the speed of one substep without friction. Above the angle it
// keeps that and slides by g (sin - mu cos), within 2 percent of the way and a millimeter. Below
// it, it slips by that substep and until friction has taken the speed, and a millimeter, and
// stands in the next second: a creep of a millimeter and a thousandth of its size is what nobody
// sees. It is flat, since a cube tips over at 45 degrees.
static void Slope(Law* law)
{
    const double shares[] = {0.5, 0.9, 0.98, 1.05, 1.5, 2.0};
    const double frictions[] = {0.2, 0.6, 1.0};
    for (int32_t i = 0; i < LAW_SETTINGS * LAW_SIZES * 18; ++i)
    {
        const LawSetting* s = &k_lawSettings[i % LAW_SETTINGS];
        float size = k_lawSizes[i / LAW_SETTINGS % LAW_SIZES];
        double share = shares[i / (LAW_SETTINGS * LAW_SIZES) % 6];
        double mu = frictions[i / (LAW_SETTINGS * LAW_SIZES * 6)];
        double angle = atan(mu) * share;
        // Gravity is turned and not the ground, so that the floor's top stays exact.
        m3WorldDef def = m3DefaultWorldDef();
        def.enableSleep = false;
        const double g = 9.81;
        def.gravity = (m3Vec3){(float)(g * sin(angle)), -(float)(g * cos(angle)), 0.0f};
        m3World* world = LawNewWorld(&def);
        float half = 0.5f * size;
        float wide = 100.0f + 20.0f * size;
        (void)LawBox(world, m3_staticBody, (m3Pos3){s->at, -1.0, 0.0}, (m3Vec3){wide, 1.0f, wide},
                     (float)mu);
        m3BodyId box = LawBox(world, m3_dynamicBody, (m3Pos3){s->at, 0.6 * (double)half, 0.0},
                              (m3Vec3){half, 0.6f * half, half}, (float)mu);
        // Above nought it gains speed, and below that is what friction can take from it.
        double net = g * (sin(angle) - mu * cos(angle));
        double h = 1.0 / (s->hz * s->substeps);
        double late = g * sin(angle) * h;
        double from = s->at;
        for (int32_t second = 1; second <= 2; ++second)
        {
            LawGo(world, s, (int32_t)s->hz);
            m3Pos3 p = m3Body_GetPosition(world, box);
            double wanted = share > 1.0 ? 0.5 * net * second * second : 0.0;
            double room = share > 1.0   ? 0.02 * wanted + 0.001 + late * second
                          : second == 1 ? 0.001 + late * h + 0.5 * late * late / -net
                                        : 0.001 + 0.001 * (double)size;
            LawAsk(law, hypot(p.x - from - wanted, p.z), room,
                   "%d s, %.2f m, mu %.1f, %.2f of its angle at %.0f Hz x %d, %.0e m out", second,
                   (double)size, mu, share, s->hz, s->substeps, s->at);
            from = share > 1.0 ? from : p.x;
        }
        m3DestroyWorld(world);
    }
}

// A ball that rolls down a slope without slipping gains 5/7 of g sin. Within 2 percent.
static void Roll(Law* law)
{
    for (int32_t i = 0; i < LAW_SETTINGS * LAW_SIZES * 3; ++i)
    {
        const LawSetting* s = &k_lawSettings[i % LAW_SETTINGS];
        float size = k_lawSizes[i / LAW_SETTINGS % LAW_SIZES];
        double angle = 0.05 * (1 << (i / (LAW_SETTINGS * LAW_SIZES)));
        m3WorldDef def = m3DefaultWorldDef();
        def.enableSleep = false;
        const double g = 9.81;
        def.gravity = (m3Vec3){(float)(g * sin(angle)), -(float)(g * cos(angle)), 0.0f};
        m3World* world = LawNewWorld(&def);
        (void)LawBox(world, m3_staticBody, (m3Pos3){s->at, -1.0, 0.0},
                     (m3Vec3){500.0f, 1.0f, 100.0f}, 0.9f);
        float r = 0.5f * size;
        m3BodyId ball = LawBall(world, (m3Pos3){s->at, (double)r, 0.0}, r, 0.9f, 0.0f);
        for (int32_t second = 1; second <= 2; ++second)
        {
            LawGo(world, s, (int32_t)s->hz);
            double wanted = 5.0 / 7.0 * g * sin(angle) * second;
            LawAsk(law, (double)m3Body_GetLinearVelocity(world, ball).x - wanted, 0.02 * wanted,
                   "%d s, %.2f m at %.2f rad, %.0f Hz x %d, %.0e m out", second, (double)size,
                   angle, s->hz, s->substeps, s->at);
        }
        m3DestroyWorld(world);
    }
}

// A ball that is dropped comes back to e squared of its height. Within 5 percent of the drop and
// a step's fall, since the step in which it lands is met somewhere in between.
static void Bounce(Law* law)
{
    const float shares[] = {0.0f, 0.3f, 0.7f, 1.0f};
    for (int32_t i = 0; i < LAW_SETTINGS * LAW_SIZES * 4; ++i)
    {
        const LawSetting* s = &k_lawSettings[i % LAW_SETTINGS];
        float size = k_lawSizes[i / LAW_SETTINGS % LAW_SIZES];
        float e = shares[i / (LAW_SETTINGS * LAW_SIZES)];
        const double g = 9.81;
        m3World* world = LawWorld(g);
        (void)LawBox(world, m3_staticBody, (m3Pos3){s->at, -1.0, 0.0},
                     (m3Vec3){200.0f, 1.0f, 200.0f}, 0.5f);
        double r = 0.5 * (double)size;
        const double drop = 5.0;
        m3BodyId ball = LawBall(world, (m3Pos3){s->at, r + drop, 0.0}, (float)r, 0.5f, e);
        bool landed = false;
        bool under = false;
        double most = 0.0;
        for (int32_t k = 0; k < (int32_t)(3.2 * s->hz); ++k)
        {
            LawGo(world, s, 1);
            double y = m3Body_GetPosition(world, ball).y;
            landed = landed || (double)m3Body_GetLinearVelocity(world, ball).y > -0.01;
            under = under || y < 0.0;
            most = landed ? fmax(most, y - r) : 0.0;
        }
        double speed = sqrt(2.0 * g * drop);
        LawAsk(law, LawIf(landed && !under, most - (double)(e * e) * drop),
               0.05 * drop + 2.0 * speed / (s->hz * s->substeps) * 0.5,
               "%.2f m, e %.1f, at %.0f Hz x %d, %.0e m out", (double)size, (double)e, s->hz,
               s->substeps, s->at);
        m3DestroyWorld(world);
    }
}

// The period of a pendulum on a hinge, its swing's first correction and the bob's own inertia
// with it, over ten swings: within 1 percent, and it swings no higher than it began.
static void Pendulum(Law* law)
{
    for (int32_t i = 0; i < LAW_SETTINGS * LAW_SIZES * 2; ++i)
    {
        const LawSetting* s = &k_lawSettings[i % LAW_SETTINGS];
        double size = (double)k_lawSizes[i / LAW_SETTINGS % LAW_SIZES];
        double swing = i < LAW_SETTINGS * LAW_SIZES ? 0.1 : 0.8;
        const double g = 9.81;
        double arm = 3.0 * size;
        double r = 0.5 * size;
        double length = arm + 0.4 * r * r / arm; // of the mathematical one of that period
        double x = swing * swing;
        double period = 2.0 * LAW_PI * sqrt(length / g) * (1.0 + x / 16.0 + 11.0 * x * x / 3072.0);
        if (period * s->hz < 40.0)
        {
            continue; // the step is too long to see a swing of it
        }
        m3World* world = LawWorld(g);
        m3BodyId post = LawBody(world, m3_staticBody, (m3Pos3){s->at, 0.0, 0.0});
        m3BodyId bob = LawBall(world, (m3Pos3){s->at + arm * sin(swing), -arm * cos(swing), 0.0},
                               (float)r, 0.5f, 0.0f);
        m3RevoluteJointDef def = m3DefaultRevoluteJointDef();
        def.bodyIdA = post;
        def.bodyIdB = bob;
        def.localAnchorB = (m3Vec3){-(float)(arm * sin(swing)), (float)(arm * cos(swing)), 0.0f};
        def.localAxisA = (m3Vec3){0.0f, 0.0f, 1.0f};
        def.localAxisB = def.localAxisA;
        m3JointId joint;
        LawMust(m3CreateRevoluteJoint(world, &def, &joint), "a pendulum's joint");
        double last = arm * sin(swing);
        double first = 0.0;
        double end = 0.0;
        double highest = 0.0;
        int32_t crossings = 0;
        for (int32_t k = 1; crossings < 21 && k < (int32_t)(15.0 * period * s->hz); ++k)
        {
            LawGo(world, s, 1);
            m3Pos3 p = m3Body_GetPosition(world, bob);
            double now = p.x - s->at;
            highest = crossings > 1 ? fmax(highest, p.y + arm * cos(swing)) : highest;
            if ((last > 0.0) != (now > 0.0))
            {
                double t = ((double)k - now / (now - last)) / s->hz;
                first = crossings == 0 ? t : first;
                end = t;
                crossings += 1;
            }
            last = now;
        }
        double measured = (end - first) / 10.0;
        LawAsk(law, LawIf(crossings == 21, measured / period - 1.0), 0.01,
               "period, %.2f m, swing %.1f, at %.0f Hz x %d, %.0e m out", size, swing, s->hz,
               s->substeps, s->at);
        LawAsk(law, fmax(0.0, highest), 0.01 * arm * (1.0 - cos(swing)) + 1.0e-4 * arm,
               "height, %.2f m, swing %.1f, at %.0f Hz x %d, %.0e m out", size, swing, s->hz,
               s->substeps, s->at);
        m3DestroyWorld(world);
    }
}

enum
{
    CROWD = 20
};

// Twenty balls and boxes, two sizes apart, that fly inward, each a little aside and spinning.
static void Crowd(m3World* world, m3BodyId ids[CROWD], double x, float size, float bounce,
                  uint32_t seed)
{
    for (int32_t k = 0; k < CROWD; ++k)
    {
        float r[6];
        for (int32_t j = 0; j < 6; ++j)
        {
            seed = seed * 1664525u + 1013904223u;
            r[j] = (float)(seed >> 8) / 16777216.0f - 0.5f;
        }
        int32_t row = k / 3 % 3;
        int32_t layer = k / 9;
        m3Pos3 at = {x + (double)size * (2.0 * (k % 3) - 2.0), (double)size * (2.0 * row - 2.0),
                     (double)size * (2.0 * layer - 2.0)};
        ids[k] = LawBody(world, m3_dynamicBody, at);
        m3ShapeDef def = m3DefaultShapeDef();
        def.restitution = bounce;
        float h = 0.5f * size;
        m3Sphere ball = {{0.0f, 0.0f, 0.0f}, h};
        m3Vec3 half = {h, 0.6f * h, 0.8f * h};
        m3ShapeId shape;
        LawMust(k % 2 == 0 ? m3CreateSphereShape(world, ids[k], &def, &ball, &shape)
                           : m3CreateBoxShape(world, ids[k], &def, half, &shape),
                "one of a crowd");
        float v = 5.0f * size;
        m3Body_SetLinearVelocity(
            world, ids[k],
            (m3Vec3){v * r[0] - (float)(at.x - x), v * r[1] - (float)at.y, v * r[2] - (float)at.z});
        m3Body_SetAngularVelocity(world, ids[k], (m3Vec3){5.0f * r[3], 5.0f * r[4], 5.0f * r[5]});
    }
}

// What a crowd has together: momentum, angular momentum about where it began, energy, and the
// sums of the sizes of the first two, which their errors are held against.
typedef struct Sums
{
    double pushed[3];
    double turned[3];
    double energy;
    double pushes;
    double turns;
} Sums;

static Sums SumsOf(const m3World* world, const m3BodyId ids[CROWD], double x)
{
    Sums sums = {{0.0}, {0.0}, 0.0, 0.0, 0.0};
    for (int32_t k = 0; k < CROWD; ++k)
    {
        double m = (double)m3Body_GetMass(world, ids[k]);
        m3Vec3 v = m3Body_GetLinearVelocity(world, ids[k]);
        double own[3] = {0.0, 0.0, 0.0};
        LawAddTurning(world, ids[k], (m3Pos3){x, 0.0, 0.0}, own);
        const double push[3] = {m * (double)v.x, m * (double)v.y, m * (double)v.z};
        for (int32_t j = 0; j < 3; ++j)
        {
            sums.pushed[j] += push[j];
            sums.turned[j] += own[j];
        }
        sums.energy += LawEnergyOf(world, ids[k]);
        sums.pushes += m * LawLength(v);
        sums.turns += hypot(hypot(own[0], own[1]), own[2]);
    }
    return sums;
}

static double Between(const double a[3], const double b[3])
{
    return hypot(hypot(a[0] - b[0], a[1] - b[1]), a[2] - b[2]);
}

// Twenty bodies that fly into each other where nothing pulls. What they have of momentum
// together stays, to the rounding of their velocities; their energy may only fall. Angular
// momentum is held to 2 percent: a contact pushes both bodies at points that lie as far apart as
// they are in each other, which grows with the way of a step. At least a quarter of them have to
// have met another.
static void Closed(Law* law)
{
    for (int32_t i = 0; i < LAW_SETTINGS * LAW_SIZES * 2; ++i)
    {
        const LawSetting* s = &k_lawSettings[i % LAW_SETTINGS];
        float size = k_lawSizes[i / LAW_SETTINGS % LAW_SIZES];
        float bounce = i < LAW_SETTINGS * LAW_SIZES ? 0.0f : 1.0f;
        m3World* world = LawWorld(0.0);
        m3BodyId ids[CROWD];
        Crowd(world, ids, s->at, size, bounce, 12345u + (uint32_t)i);
        m3Vec3 began[CROWD];
        for (int32_t k = 0; k < CROWD; ++k)
        {
            began[k] = m3Body_GetLinearVelocity(world, ids[k]);
        }
        Sums was = SumsOf(world, ids, s->at);
        LawGo(world, s, (int32_t)(2.0 * s->hz));
        Sums is = SumsOf(world, ids, s->at);
        int32_t met = 0;
        for (int32_t k = 0; k < CROWD; ++k)
        {
            m3Vec3 v = m3Body_GetLinearVelocity(world, ids[k]);
            m3Vec3 d = {v.x - began[k].x, v.y - began[k].y, v.z - began[k].z};
            met += LawLength(d) > 0.05 * LawLength(began[k]) ? 1 : 0;
        }
        const struct
        {
            const char* name;
            double error;
            double tolerance;
        } asked[] = {
            {"momentum", Between(is.pushed, was.pushed) / was.pushes, 2.0e-5},
            {"turning", Between(is.turned, was.turned) / was.turns, 0.02},
            {"energy", fmax(0.0, is.energy / was.energy - 1.0), 0.02},
        };
        for (int32_t k = 0; k < 3; ++k)
        {
            LawAsk(law, LawIf(met >= CROWD / 4, asked[k].error), asked[k].tolerance,
                   "%s, %.2f m, e %.0f, at %.0f Hz x %d, %.0e m out", asked[k].name, (double)size,
                   (double)bounce, s->hz, s->substeps, s->at);
        }
        m3DestroyWorld(world);
    }
}

// A box with three unlike sides that spins freely. Its angular momentum and its energy stay;
// about the middle axis it turns over again and again, at the time that Euler's equations give,
// integrated here in small steps. The time is held to 10 percent and the two sums to 2.
static void Spin(Law* law)
{
    for (int32_t i = 0; i < LAW_SETTINGS * LAW_SIZES * 3; ++i)
    {
        const LawSetting* s = &k_lawSettings[i % LAW_SETTINGS];
        float size = k_lawSizes[i / LAW_SETTINGS % LAW_SIZES];
        int32_t axis = i / (LAW_SETTINGS * LAW_SIZES);
        m3World* world = LawWorld(0.0);
        m3Vec3 half = {0.5f * size, 0.4f * size, 0.26f * size};
        m3BodyId box = LawBox(world, m3_dynamicBody, (m3Pos3){s->at, 0.0, 0.0}, half, 0.5f);
        double w[3] = {0.02, 0.02, 0.02};
        w[axis] = 6.0;
        m3Body_SetAngularVelocity(world, box, (m3Vec3){(float)w[0], (float)w[1], (float)w[2]});
        double a = (double)half.x * (double)half.x;
        double b = (double)half.y * (double)half.y;
        double c = (double)half.z * (double)half.z;
        double inertia[3] = {b + c, a + c, a + b};
        double wanted = LawFirstFlip(inertia, w, axis, 10.0);
        double third = LawDensity() * 8.0 * sqrt(a * b * c) / 3.0;
        double before = 0.0;
        double was[3];
        for (int32_t k = 0; k < 3; ++k)
        {
            was[k] = third * inertia[k] * w[k];
            before += 0.5 * was[k] * w[k];
        }
        double measured = 10.0;
        for (int32_t k = 1; k <= (int32_t)(10.0 * s->hz); ++k)
        {
            LawGo(world, s, 1);
            m3Vec3 local = m3Body_GetLocalVector(world, box, m3Body_GetAngularVelocity(world, box));
            double about = axis == 0   ? (double)local.x
                           : axis == 1 ? (double)local.y
                                       : (double)local.z;
            if (about < 0.0 && measured == 10.0)
            {
                measured = (double)k / s->hz;
            }
        }
        LawAsk(law, measured / wanted - 1.0, 0.1,
               "flip, %.2f m, axis %d, at %.0f Hz x %d, %.0e m out", (double)size, axis, s->hz,
               s->substeps, s->at);
        LawAsk(law, LawEnergyOf(world, box) / before - 1.0, 0.02,
               "energy, %.2f m, axis %d, at %.0f Hz x %d, %.0e m out", (double)size, axis, s->hz,
               s->substeps, s->at);
        double is[3] = {0.0, 0.0, 0.0};
        LawAddTurning(world, box, (m3Pos3){s->at, 0.0, 0.0}, is);
        const double none[3] = {0.0, 0.0, 0.0};
        LawAsk(law, Between(is, was) / Between(was, none), 0.02,
               "turning, %.2f m, axis %d, at %.0f Hz x %d, %.0e m out", (double)size, axis, s->hz,
               s->substeps, s->at);
        m3DestroyWorld(world);
    }
}

// How deep a box and a ball lie at rest. A contact is a spring of 30 Hz, twice that on what
// stands, and at most 3/16 of the substeps' rate. Under its own weight a body sinks by g over
// the square of that, which is no matter of its size: 1 mm at 60 substeps a second, less at
// more. The rest of the 5 mm is the margin that contacts are held at.
static void Rest(Law* law)
{
    for (int32_t i = 0; i < LAW_SETTINGS * LAW_SIZES * 2; ++i)
    {
        const LawSetting* s = &k_lawSettings[i % LAW_SETTINGS];
        float size = k_lawSizes[i / LAW_SETTINGS % LAW_SIZES];
        bool ball = i >= LAW_SETTINGS * LAW_SIZES;
        m3World* world = LawWorld(9.81);
        (void)LawBox(world, m3_staticBody, (m3Pos3){s->at, -1.0, 0.0},
                     (m3Vec3){200.0f, 1.0f, 200.0f}, 0.5f);
        float half = 0.5f * size;
        m3Pos3 at = {s->at, 1.2 * (double)half, 0.0};
        m3BodyId body = ball ? LawBall(world, at, half, 0.5f, 0.0f)
                             : LawBox(world, m3_dynamicBody, at, (m3Vec3){half, half, half}, 0.5f);
        LawGo(world, s, (int32_t)(4.0 * s->hz));
        m3Pos3 p = m3Body_GetPosition(world, body);
        double off = hypot(hypot(p.x - s->at, p.z), p.y - (double)half);
        LawAsk(law, off, 0.005, "%s of %.2f m at %.0f Hz x %d, %.0e m out", ball ? "ball" : "box",
               (double)size, s->hz, s->substeps, s->at);
        LawAsk(law, LawLength(m3Body_GetLinearVelocity(world, body)), 0.005,
               "speed left, %s of %.2f m at %.0f Hz x %d, %.0e m out", ball ? "ball" : "box",
               (double)size, s->hz, s->substeps, s->at);
        m3DestroyWorld(world);
    }
}

// A heavy box on a light one: the light one is pressed into the ground and the heavy one into
// it, by no more than a tenth of its size in all up to a hundred times the mass.
static void Heavy(Law* law)
{
    const float ratios[] = {1.0f, 10.0f, 100.0f};
    for (int32_t i = 0; i < LAW_SETTINGS * LAW_SIZES * 3; ++i)
    {
        const LawSetting* s = &k_lawSettings[i % LAW_SETTINGS];
        float size = k_lawSizes[i / LAW_SETTINGS % LAW_SIZES];
        float ratio = ratios[i / (LAW_SETTINGS * LAW_SIZES)];
        m3World* world = LawWorld(9.81);
        (void)LawBox(world, m3_staticBody, (m3Pos3){s->at, -1.0, 0.0},
                     (m3Vec3){200.0f, 1.0f, 200.0f}, 0.5f);
        float half = 0.5f * size;
        (void)LawBox(world, m3_dynamicBody, (m3Pos3){s->at, (double)half, 0.0},
                     (m3Vec3){half, half, half}, 0.5f);
        m3BodyId top = LawBody(world, m3_dynamicBody, (m3Pos3){s->at, 3.0 * (double)half, 0.0});
        m3ShapeDef def = m3DefaultShapeDef();
        def.density *= ratio;
        m3ShapeId shape;
        LawMust(m3CreateBoxShape(world, top, &def, (m3Vec3){half, half, half}, &shape), "a box");
        LawGo(world, s, (int32_t)(4.0 * s->hz));
        m3Pos3 p = m3Body_GetPosition(world, top);
        bool on = hypot(p.x - s->at, p.z) < (double)size && p.y > 0.0;
        LawAsk(law, LawIf(on, p.y - 3.0 * (double)half), 0.01 + 0.1 * (double)size,
               "%.2f m, %.0f times as heavy, at %.0f Hz x %d, %.0e m out", (double)size,
               (double)ratio, s->hz, s->substeps, s->at);
        m3DestroyWorld(world);
    }
}

static double Chance(uint64_t* state)
{
    *state = *state * 6364136223846793005u + 1442695040888963407u;
    return (double)(*state >> 40) / 16777216.0;
}

// Columns of boxes that nobody touches stand. Eight of each, each box up to a thousandth of its
// size aside: near the height at which a column buckles it is chance whether one stands, and
// one alone says nothing.
static void Tower(Law* law)
{
    enum
    {
        COLUMNS = 8
    };
    const struct
    {
        int32_t high;
        float size;
    } towers[] = {{10, 0.05f}, {20, 0.2f}, {25, 0.5f}, {30, 0.5f},
                  {30, 1.0f},  {35, 1.0f}, {40, 1.0f}, {10, 10.0f}};
    const LawSetting s = {60.0, 4, 0.0};
    uint64_t state = 3;
    for (int32_t i = 0; i < (int32_t)(sizeof(towers) / sizeof(towers[0])); ++i)
    {
        double size = (double)towers[i].size;
        float half = 0.5f * towers[i].size;
        double fell = 0.0;
        for (int32_t c = 0; c < COLUMNS; ++c)
        {
            m3World* world = LawWorld(9.81);
            (void)LawBox(world, m3_staticBody, (m3Pos3){0.0, -1.0, 0.0},
                         (m3Vec3){200.0f, 1.0f, 200.0f}, 0.6f);
            m3BodyId top = {0};
            for (int32_t k = 0; k < towers[i].high; ++k)
            {
                double x = 0.001 * size * (2.0 * Chance(&state) - 1.0);
                double z = 0.001 * size * (2.0 * Chance(&state) - 1.0);
                top = LawBox(world, m3_dynamicBody, (m3Pos3){x, size * (0.5 + (double)k), z},
                             (m3Vec3){half, half, half}, 0.6f);
            }
            LawGo(world, &s, 1800);
            m3Pos3 p = m3Body_GetPosition(world, top);
            bool stands = p.y > size * 0.8 * (double)towers[i].high;
            fell += stands && hypot(p.x, p.z) < 0.25 * size ? 0.0 : 1.0;
            m3DestroyWorld(world);
        }
        LawAsk(law, fell / COLUMNS, 0.3, "%d boxes of %.2f m", towers[i].high, size);
    }
}

// A column of 2 to 14 boxes stands and lies still after 20 seconds. Asked height by height,
// since one of five can shake where one of ten does not. A centimeter a second is a fifth of
// what keeps a body from sleeping.
static void Still(Law* law)
{
    const LawSetting settings[] = {
        {60.0, 4, 0.0}, {30.0, 4, 0.0}, {60.0, 2, 0.0}, {60.0, 8, 0.0}, {20.0, 4, 0.0}};
    for (int32_t i = 0; i < 5 * 13; ++i)
    {
        const LawSetting* s = &settings[i % 5];
        int32_t high = 2 + i / 5;
        m3World* world = LawWorld(9.81);
        (void)LawBox(world, m3_staticBody, (m3Pos3){0.0, -1.0, 0.0}, (m3Vec3){50.0f, 1.0f, 50.0f},
                     0.6f);
        m3BodyId ids[14];
        for (int32_t k = 0; k < high; ++k)
        {
            ids[k] = LawBox(world, m3_dynamicBody, (m3Pos3){0.0, 0.5 + (double)k, 0.0},
                            (m3Vec3){0.5f, 0.5f, 0.5f}, 0.6f);
        }
        LawGo(world, s, (int32_t)(20.0 * s->hz));
        double most = 0.0;
        for (int32_t k = 0; k < high; ++k)
        {
            most = fmax(most, LawLength(m3Body_GetLinearVelocity(world, ids[k])));
        }
        bool stands = m3Body_GetPosition(world, ids[high - 1]).y > 0.9 * (double)high - 0.5;
        LawAsk(law, LawIf(stands, most), 0.01, "%d high at %.0f Hz x %d", high, s->hz, s->substeps);
        m3DestroyWorld(world);
    }
}

static const struct
{
    const char* name;
    void (*ask)(Law* law);
} k_laws[] = {
    {"fall", Fall},         {"slope", Slope},    {"roll", Roll},      {"bounce", Bounce},
    {"pendulum", Pendulum}, {"closed", Closed},  {"spin", Spin},      {"rest", Rest},
    {"heavy", Heavy},       {"tower", Tower},    {"shots", LawShots}, {"press", LawPress},
    {"belt", LawBelt},      {"chain", LawChain}, {"float", LawFloat}, {"motor", LawMotor},
    {"turned", LawTurned},  {"still", Still},    {"heap", LawHeap},   {"ice", LawIce},
    {"struck", LawStruck},  {"hits", LawHits},   {"crowd", LawCrowd}, {"quiet", LawQuiet},
};

// Takes from the file what it says of the law: how many cases it asks, and which of them miss.
static bool ReadKnown(const char* path, Law* law)
{
    FILE* file = fopen(path, "r");
    char line[256];
    while (file != NULL && fgets(line, sizeof(line), file) != NULL)
    {
        char of[32];
        char what[32];
        int at = 0;
        if (line[0] == '#' || sscanf(line, "%31s %31s %n", of, what, &at) != 2 ||
            strcmp(of, law->name) != 0)
        {
            continue;
        }
        line[strcspn(line, "\r\n")] = '\0';
        if (strcmp(what, "asks") == 0)
        {
            law->knownCases = (int32_t)strtol(line + at, NULL, 10);
        }
        else if (law->knownCount < LAW_KNOWN)
        {
            LawMiss* miss = &law->known[law->knownCount++];
            miss->share = strcmp(what, "broken") == 0 ? LAW_BROKEN : strtod(what, NULL);
            miss->met = false;
            (void)snprintf(miss->where, sizeof(miss->where), "%s", line + at);
        }
    }
    if (file != NULL)
    {
        (void)fclose(file);
    }
    return law->knownCases >= 0;
}

// Asks one law, tells what it found, and says whether it is as the file holds it, or right in
// every case where there is no file.
static bool Ask(size_t which, const char* path)
{
    static Law law; // too long for the stack
    memset(&law, 0, sizeof(law));
    law.name = k_laws[which].name;
    law.knownCases = -1;
    printf("%s\n", law.name);
    if (path != NULL && !ReadKnown(path, &law))
    {
        printf("  %s does not say how many cases it asks\n", path);
        return false;
    }
    k_laws[which].ask(&law);
    printf("  %d cases, %d miss; the worst has %.3g of %.3g allowed: %s\n", law.cases, law.misses,
           law.error, law.tolerance, law.where);
    bool right = law.wrong == 0;
    if (law.wrong > 0)
    {
        printf("  WRONG: %d of them are not as on file\n", law.wrong);
    }
    for (int32_t i = 0; i < law.knownCount; ++i)
    {
        if (!law.known[i].met)
        {
            printf("  MENDED, take its line down: %s, %s\n", law.name, law.known[i].where);
            right = false;
        }
    }
    if (path != NULL && law.cases != law.knownCases)
    {
        printf("  %d cases are on file: %s asks %d\n", law.knownCases, law.name, law.cases);
        right = false;
    }
    return right;
}

int main(int argc, char** argv)
{
    bool list = argc == 2 && strcmp(argv[1], "list") == 0;
    bool check = argc > 2 && strcmp(argv[1], "check") == 0;
    int first = check ? 3 : 1;
    bool right = true;
    bool any = list;
    for (size_t i = 0; i < sizeof(k_laws) / sizeof(k_laws[0]); ++i)
    {
        bool asked = argc <= first;
        for (int k = first; k < argc && !list; ++k)
        {
            asked = asked || strcmp(argv[k], k_laws[i].name) == 0;
        }
        if (list)
        {
            printf("%s\n", k_laws[i].name);
        }
        else if (asked)
        {
            right = Ask(i, check ? argv[2] : NULL) && right;
            any = true;
        }
    }
    if (!any)
    {
        printf("no law of that name\n");
    }
    return right && any ? 0 : 1;
}
