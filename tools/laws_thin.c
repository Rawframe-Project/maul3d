// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Laws of thin bodies, whose inertia points somewhere else once they have turned a little.

#include "laws.h"

#include <math.h>
#include <stddef.h>

enum
{
    THIN = 7,
    THROWS = 120 // of each body at each rate
};

typedef struct Thin
{
    const char* name;
    m3Vec3 half; // of a box; of a capsule, which is as deep as it is wide, with no depth
} Thin;

static const Thin k_thin[THIN] = {
    {"a rod of 6 cm", {0.03f, 0.5f, 0.0f}},   {"a rod of 2 cm", {0.01f, 0.5f, 0.0f}},
    {"a rod of 6 mm", {0.003f, 0.5f, 0.0f}},  {"a rod of 2 mm", {0.001f, 0.5f, 0.0f}},
    {"a plate of 6 cm", {0.5f, 0.03f, 0.5f}}, {"a plate of 2 cm", {0.5f, 0.01f, 0.5f}},
    {"a blade", {0.04f, 0.5f, 0.005f}},
};

static m3BodyId ThinBody(m3World* world, const Thin* t, m3Pos3 at, float friction)
{
    m3ShapeDef def = m3DefaultShapeDef();
    def.friction = friction;
    m3BodyId body = LawBody(world, m3_dynamicBody, at);
    m3ShapeId shape;
    m3Capsule rod = {{0.0f, t->half.y, 0.0f}, {0.0f, -t->half.y, 0.0f}, t->half.x};
    LawMust(t->half.z > 0.0f ? m3CreateBoxShape(world, body, &def, t->half, &shape)
                             : m3CreateCapsuleShape(world, body, &def, &rod, &shape),
            "a thin body");
    return body;
}

static m3World* IceWorld(void)
{
    m3World* world = LawWorld(9.81);
    m3BodyId ground = LawBody(world, m3_staticBody, (m3Pos3){0.0, 0.0, 0.0});
    m3ShapeDef def = m3DefaultShapeDef();
    def.friction = 0.0f;
    m3ShapeId shape;
    m3Plane floor = {{0.0f, 1.0f, 0.0f}, 0.0f};
    LawMust(m3CreatePlaneShape(world, ground, &def, &floor, &shape), "ice");
    return world;
}

// A body that is thrown tumbling onto ice: the floor pushes straight up, so its turn about the
// vertical stays what it was, through every strike and however fine the substeps are. Most
// telling for a needle, whose inertia points somewhere else once it has turned a little. The
// tolerance is for a body that is put back to its impact: where keeping all of the momentum
// would make energy, some of it is given up.
void LawIce(Law* law)
{
    static const char* const names[] = {"capsule", "rod", "plate", "box"};
    static const m3Vec3 halves[] = {
        {0.05f, 0.45f, 0.05f}, {0.05f, 0.5f, 0.05f}, {0.5f, 0.03f, 0.5f}, {0.3f, 0.5f, 0.2f}};
    static const float sizes[] = {0.1f, 1.0f, 10.0f};
    for (int32_t i = 0; i < 4 * 3 * 5; ++i)
    {
        int32_t kind = i % 4;
        float size = sizes[i / 4 % 3];
        int32_t substeps = 1 << (i / 12);
        m3Vec3 half = m3MulSV3(size, halves[kind]);
        m3World* world = IceWorld();
        m3ShapeDef def = m3DefaultShapeDef();
        def.friction = 0.0f;
        m3ShapeId shape;
        m3BodyId body = LawBody(world, m3_dynamicBody, (m3Pos3){0.0, 1.5 * (double)size, 0.0});
        m3Capsule capsule = {{0.0f, half.y, 0.0f}, {0.0f, -half.y, 0.0f}, half.x};
        LawMust(kind == 0 ? m3CreateCapsuleShape(world, body, &def, &capsule, &shape)
                          : m3CreateBoxShape(world, body, &def, half, &shape),
                "a body on ice");
        m3Body_SetTransform(world, body, (m3Pos3){0.0, 1.5 * (double)size, 0.0},
                            (m3Quat){0.0f, 0.0f, 0.24740396f, 0.96891242f});
        m3Body_SetLinearVelocity(world, body, (m3Vec3){3.0f * size, 0.0f, 0.0f});
        m3Body_SetAngularVelocity(world, body, (m3Vec3){3.0f, 6.0f, 12.0f});
        m3Pos3 about = m3Body_GetPosition(world, body);
        double was[3] = {0.0, 0.0, 0.0};
        LawAddTurning(world, body, about, was);
        const LawSetting s = {60.0, substeps, 0.0};
        LawGo(world, &s, 180);
        double is[3] = {0.0, 0.0, 0.0};
        LawAddTurning(world, body, m3Body_GetPosition(world, body), is);
        m3Pos3 p = m3Body_GetPosition(world, body);
        bool down = p.y > -0.01 && p.y < 1.2 * (double)size;
        LawAsk(law, LawIf(down, is[1] / was[1] - 1.0), 0.005, "%s of %.1f m at 60 Hz x %d",
               names[kind], (double)size, substeps);
        m3DestroyWorld(world);
    }
}

// A body that falls on ice without a turn, at a slant: the strike sets it tumbling, and still
// nothing turns it about the vertical. Against the turn that the strike gives it in all.
void LawStruck(Law* law)
{
    for (int32_t i = 0; i < THIN * 5; ++i)
    {
        const Thin* t = &k_thin[i % THIN];
        int32_t substeps = 1 << (i / THIN);
        m3World* world = IceWorld();
        m3BodyId body = ThinBody(world, t, (m3Pos3){0.0, 1.0, 0.0}, 0.0f);
        m3Body_SetTransform(world, body, (m3Pos3){0.0, 1.0, 0.0},
                            m3NormalizeQuat((m3Quat){0.3f, 0.2f, 0.35f, 0.85f}));
        m3Body_SetLinearVelocity(world, body, (m3Vec3){1.0f, -6.0f, 0.0f});
        double most = 0.0;
        double aside = 0.0;
        const LawSetting s = {60.0, substeps, 0.0};
        for (int32_t step = 0; step < 60; ++step)
        {
            LawGo(world, &s, 1);
            double turn[3] = {0.0, 0.0, 0.0};
            LawAddTurning(world, body, m3Body_GetPosition(world, body), turn);
            most = fmax(most, hypot(turn[0], turn[2]));
            aside = fmax(aside, fabs(turn[1]));
        }
        LawAsk(law, LawIf(most > 0.0, aside / most), 0.02, "%s at 60 Hz x %d", t->name, substeps);
        m3DestroyWorld(world);
    }
}

// What a body has, with what strikes it, before a hit against a wall is the most that they can
// have after it: nothing here drives them. Each tumbles and spins as it comes, and every
// second one is struck by a ball on the way. The springs of a contact may
// give back a little more than they took.
void LawHits(Law* law)
{
    static const float speeds[3] = {15.0f, 60.0f, 300.0f};
    for (int32_t i = 0; i < THIN * 5; ++i)
    {
        const Thin* t = &k_thin[i % THIN];
        int32_t substeps = 1 << (i / THIN);
        double most = 0.0;
        for (int32_t n = 0; n < THROWS; ++n)
        {
            m3WorldDef def = m3DefaultWorldDef();
            def.gravity = (m3Vec3){0.0f, 0.0f, 0.0f};
            m3World* world = NULL;
            LawMust(m3CreateWorld(&def, &world), "a wall");
            (void)LawBox(world, m3_staticBody, (m3Pos3){0.0, 0.0, 0.0},
                         (m3Vec3){0.5f, 20.0f, 20.0f}, 0.6f);
            m3Pos3 at = {2.0 + 0.01 * n, 0.0, 0.0};
            m3BodyId body = ThinBody(world, t, at, n % 2 == 1 ? 0.6f : 0.0f);
            float a = 0.1f * (float)n;
            m3Quat q = m3NormalizeQuat((m3Quat){sinf(a), cosf(2.0f * a), sinf(3.0f * a), 0.7f});
            m3Body_SetTransform(world, body, at, q);
            m3Body_SetLinearVelocity(world, body,
                                     (m3Vec3){-speeds[n % 3] - 0.1f * (float)n, 1.0f, 2.0f});
            m3Body_SetAngularVelocity(world, body, m3RotateVec3(q, (m3Vec3){12.0f, 12.0f, 0.0f}));
            m3BodyId ball = {0};
            double first = LawEnergyOf(world, body);
            bool struck = n % 4 >= 2;
            if (struck)
            {
                ball = LawBody(world, m3_dynamicBody, (m3Pos3){at.x - 0.25, 0.3, 0.1});
                m3ShapeDef shape = m3DefaultShapeDef();
                shape.density = 100.0f;
                m3ShapeId id;
                m3Sphere round = {{0.0f, 0.0f, 0.0f}, 0.05f};
                LawMust(m3CreateSphereShape(world, ball, &shape, &round, &id), "a ball");
                m3Body_SetLinearVelocity(world, ball, (m3Vec3){-10.0f, 0.0f, 0.0f});
                first += LawEnergyOf(world, ball);
            }
            const LawSetting s = {60.0, substeps, 0.0};
            for (int32_t step = 0; step < 40; ++step)
            {
                LawGo(world, &s, 1);
                double now = LawEnergyOf(world, body) + (struck ? LawEnergyOf(world, ball) : 0.0);
                most = fmax(most, now / first - 1.0);
            }
            m3DestroyWorld(world);
        }
        LawAsk(law, most, 0.02, "%s at 60 Hz x %d", t->name, substeps);
    }
}
