// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// What holds a body holds a bullet that something takes along. One table: every
// holder there is, times what comes at the bullet, from every side. The world is run
// twice, with the flag and without, and after one step no holder may be broken by
// more than 2 mm more with it.

#include "helpers.h"
#include "test_harness.h"

#include "maul3d/joint.h"
#include "maul3d/shape.h"
#include "maul3d/softbody.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

typedef enum Holder
{
    k_nothing,
    k_filterJoint,
    k_lockX,
    k_lockY,
    k_lockTurn,
    k_ball,
    k_hinge,
    k_slider,
    k_weld,
    k_rod,
    k_generic,
    k_wheel,
    k_parallel,
    k_motor,
    k_gear,
    k_pulley,
    k_ballToMoving,
    k_ballToHeavy,
    k_ballToLight,
    k_cloth,
    k_firstContact, // from here on a face holds it, from below or ahead
    k_floor = k_firstContact,
    k_slope,
    k_lockedOnSlope,
    k_lockedOnSlopeDepth,
    k_groove,
    k_door,
    k_liftUp,
    k_liftDown,
    k_liftAcross,
    k_crateHeavy,
    k_crateLight,
    k_otherBullet,
    k_wallAhead,
    k_doorAhead,
    k_sleeperAhead,
    k_crateAhead,
    k_liftAhead,
    k_firstTarget, // from here on what comes at it is held
    k_targetBall = k_firstTarget,
    k_targetRod,
    k_targetToBody,
    k_holders
} Holder;

static const char* const s_names[k_holders] = {
    "nothing",
    "a joint that only filters",
    "a lock along x",
    "a lock along y",
    "locks against turning",
    "a ball joint",
    "a hinge",
    "a slider",
    "a weld",
    "a rod",
    "a generic joint",
    "a wheel joint",
    "a parallel joint",
    "a motor joint",
    "a gear",
    "a pulley",
    "a ball joint to a moving body",
    "a ball joint to a heavy body",
    "a ball joint to a light body",
    "a soft body's anchor",
    "a floor",
    "a slope",
    "a lock along y on a slope",
    "that slope",
    "a groove",
    "a kinematic body at rest",
    "a lift that comes up",
    "a lift that goes down",
    "a lift that goes across",
    "a heavy crate under it",
    "a light crate under it",
    "another bullet under it",
    "a wall ahead",
    "a door ahead",
    "a crate that sleeps ahead",
    "a crate that is awake ahead",
    "a lift that comes from ahead",
    "a ball joint of what comes",
    "a rod of what comes",
    "a ball joint of what comes to a body",
};

typedef struct Scene
{
    m3World* world;
    m3BodyId bullet;
    m3BodyId comes;
    m3BodyId holder;
    m3Vec3 faces[2]; // the normals of what holds it, and how far from its middle
    int32_t faceCount;
    float faceAt;
    m3Transform bulletAt; // where they began
    m3Transform comesAt;
    m3Transform holderAt;
} Scene;

enum
{
    BULLET = 1,
    COMES = 2,
    HOLDS = 4
};

static const float s_half = 0.05f; // of the bullet, a cube of one kilogram
static const float s_reach = 0.2f; // of the ball that comes
static const float s_speed = 30.0f;

// How the bullet moves by itself, and whether what holds it goes the same way (1), or
// comes the other way (-1).
typedef struct Motion
{
    m3Vec3 v;
    float with;
} Motion;

static m3Pos3 Place(m3Vec3 at)
{
    return (m3Pos3){(double)at.x, (double)at.y, (double)at.z};
}

static m3BodyId Body(m3World* world, m3BodyType type, m3Vec3 at, m3Vec3 v)
{
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = type;
    bd.position = Place(at);
    bd.linearVelocity = type == m3_staticBody ? (m3Vec3){0.0f, 0.0f, 0.0f} : v;
    bd.enableSleep = false;
    return NewBody(world, &bd);
}

static m3ShapeDef Material(float density, uint64_t is, uint64_t meets)
{
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.density = density;
    sd.categoryBits = is;
    sd.maskBits = meets;
    return sd;
}

// A slab whose face has the normal n, at a distance from the middle of the bullet.
static m3BodyId Face(Scene* s, m3BodyType type, m3Vec3 n, float at, m3Vec3 v, float density)
{
    const float thick = 0.5f;
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = type;
    float away = at + thick;
    bd.position = Place(m3MulSV3(-away, n));
    float angle = atan2f(-n.x, n.y); // of y about z
    bd.rotation = (m3Quat){0.0f, 0.0f, sinf(0.5f * angle), cosf(0.5f * angle)};
    bd.linearVelocity = v;
    bd.enableSleep = false;
    m3BodyId body = NewBody(s->world, &bd);
    m3ShapeDef sd = Material(density, HOLDS, BULLET);
    NewBoxShape(s->world, body, &sd, (m3Vec3){2.0f, thick, 2.0f});
    s->faces[s->faceCount++] = n;
    s->faceAt = at;
    s->holder = body;
    return body;
}

#define TIE(Type, ...)                                                                             \
    do                                                                                             \
    {                                                                                              \
        m3##Type##JointDef jd = m3Default##Type##JointDef();                                       \
        jd.bodyIdA = to;                                                                           \
        jd.bodyIdB = body;                                                                         \
        __VA_ARGS__;                                                                               \
        CHECK(m3Create##Type##Joint(world, &jd, &joint) == m3_success, "the joint is made");       \
    } while (0)

// Ties a body to another one, whose middle is at an offset from it.
static void Tie(m3World* world, Holder kind, m3BodyId to, m3BodyId body, m3Vec3 offset)
{
    m3JointId joint;
    m3Vec3 anchor = {-offset.x, -offset.y, -offset.z};
    float length = m3Length3(offset);
    switch (kind)
    {
    case k_hinge:
        TIE(Revolute, jd.localAnchorA = anchor);
        break;
    case k_slider:
        TIE(Prismatic, jd.localAnchorA = anchor);
        break;
    case k_weld:
        TIE(Weld, jd.localAnchorA = anchor);
        break;
    case k_rod:
    case k_targetRod:
        TIE(Distance, jd.length = jd.minLength = jd.maxLength = length);
        break;
    case k_generic:
        TIE(Generic, jd.localAnchorA = anchor);
        break;
    case k_wheel:
        TIE(Wheel, jd.localAnchorA = anchor);
        break;
    case k_parallel:
        TIE(Parallel, jd.localAnchorA = anchor);
        break;
    case k_motor:
        TIE(Motor, jd.localAnchorA = anchor);
        break;
    case k_gear:
        TIE(Gear, (void)anchor);
        break;
    case k_pulley:
        TIE(Pulley, jd.groundAnchorA = Place((m3Vec3){offset.x, offset.y + 2.0f, offset.z});
            jd.groundAnchorB = (m3Pos3){0.0, 2.0, 0.0});
        break;
    case k_filterJoint:
        TIE(Filter, (void)anchor);
        break;
    default:
        TIE(Spherical, jd.localAnchorA = anchor);
        break;
    }
}

static void TieBullet(Scene* s, Holder kind)
{
    const m3Vec3 offset = {0.0f, 0.0f, -1.0f};
    const m3Vec3 still = {0.0f, 0.0f, 0.0f};
    m3BodyType type = m3_staticBody;
    m3Vec3 v = still;
    if (kind == k_ballToMoving)
    {
        type = m3_kinematicBody;
        v = (m3Vec3){0.0f, 0.0f, 1.0f}; // a faster one would be stopped as at a wall
        m3Body_SetLinearVelocity(s->world, s->bullet, v);
    }
    else if (kind == k_ballToHeavy || kind == k_ballToLight)
    {
        type = m3_dynamicBody;
    }
    s->holder = Body(s->world, type, offset, v);
    m3ShapeDef sd = Material(kind == k_ballToLight ? 0.01f : 100.0f, HOLDS, 0);
    NewBoxShape(s->world, s->holder, &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
    if (kind != k_cloth)
    {
        Tie(s->world, kind, s->holder, s->bullet, offset);
        return;
    }
    m3SoftBodyDef cloth = m3DefaultSoftBodyDef();
    cloth.position = (m3Pos3){0.0, 0.0, 1.0};
    cloth.countX = 3;
    cloth.countY = 3;
    cloth.countZ = 1;
    cloth.spacing = 0.1f;
    cloth.radius = 0.01f;
    m3SoftBodyId soft = NewSoftBody(s->world, &cloth);
    CHECK(m3SoftBody_AnchorParticle(s->world, soft, 0, s->bullet) == m3_success, "it is anchored");
}

// Puts one face, or two, under the bullet or ahead of it. dir is where it is taken.
static void FaceBullet(Scene* s, Holder kind, m3Vec3 dir)
{
    const m3Vec3 still = {0.0f, 0.0f, 0.0f};
    const m3Vec3 up = {0.0f, 1.0f, 0.0f};
    const m3Vec3 against = {-dir.x, -dir.y, -dir.z};
    const float touch = s_half - 0.001f;
    const float corner = 1.41421356f * s_half - 0.001f; // of a cube on its edge
    const float ahead = 2.0f * s_half + 0.05f;
    const m3Vec3 slope = {-0.70710678f, 0.70710678f, 0.0f};
    switch (kind)
    {
    case k_slope:
    case k_lockedOnSlope:
    case k_lockedOnSlopeDepth:
        Face(s, m3_staticBody, slope, corner, still, 1.0f);
        break;
    case k_groove:
        Face(s, m3_staticBody, slope, corner, still, 1.0f);
        Face(s, m3_staticBody, (m3Vec3){0.70710678f, 0.70710678f, 0.0f}, corner, still, 1.0f);
        break;
    case k_door:
        Face(s, m3_kinematicBody, up, touch, still, 1.0f);
        break;
    case k_liftUp:
        m3Body_SetLinearVelocity(s->world, s->bullet, (m3Vec3){0.0f, 3.0f, 0.0f});
        Face(s, m3_kinematicBody, up, touch, (m3Vec3){0.0f, 3.0f, 0.0f}, 1.0f);
        break;
    case k_liftDown:
        m3Body_SetLinearVelocity(s->world, s->bullet, (m3Vec3){0.0f, -3.0f, 0.0f});
        Face(s, m3_kinematicBody, up, touch, (m3Vec3){0.0f, -3.0f, 0.0f}, 1.0f);
        break;
    case k_liftAcross:
        Face(s, m3_kinematicBody, up, touch, (m3Vec3){3.0f, 0.0f, 0.0f}, 1.0f);
        break;
    case k_crateHeavy:
        Face(s, m3_dynamicBody, up, touch, still, 100.0f);
        break;
    case k_crateLight:
        Face(s, m3_dynamicBody, up, touch, still, 0.01f);
        break;
    case k_otherBullet:
        m3Body_EnableBullet(s->world, Face(s, m3_dynamicBody, up, touch, still, 1.0f),
                            m3Body_IsBulletEnabled(s->world, s->bullet));
        break;
    case k_wallAhead:
        Face(s, m3_staticBody, against, ahead, still, 1.0f);
        break;
    case k_doorAhead:
        Face(s, m3_kinematicBody, against, ahead, still, 1.0f);
        break;
    case k_sleeperAhead:
        m3Body_SetAwake(s->world, Face(s, m3_dynamicBody, against, ahead, still, 100.0f), false);
        break;
    case k_crateAhead:
        Face(s, m3_dynamicBody, against, ahead, still, 100.0f);
        break;
    case k_liftAhead:
        Face(s, m3_kinematicBody, against, ahead, m3MulSV3(1.0f, against), 1.0f);
        break;
    default:
        Face(s, m3_staticBody, up, touch, still, 1.0f);
        break;
    }
}

static void HoldTarget(Scene* s, Holder kind, m3Vec3 dir)
{
    // Across its way, so that the joint lets it come.
    const m3Vec3 offset = {-10.0f * dir.y, 10.0f * dir.x, 0.0f};
    m3Pos3 p = m3Body_GetPosition(s->world, s->comes);
    m3Vec3 at = {(float)p.x + offset.x, (float)p.y + offset.y, (float)p.z + offset.z};
    bool body = kind == k_targetToBody;
    s->holder = Body(s->world, body ? m3_dynamicBody : m3_staticBody, at, m3MulSV3(s_speed, dir));
    m3ShapeDef sd = Material(1000.0f, HOLDS, 0);
    NewBoxShape(s->world, s->holder, &sd, (m3Vec3){0.1f, 0.1f, 0.1f});
    Tie(s->world, kind, s->holder, s->comes, offset);
}

static void Hasten(m3World* world, m3BodyId body, m3Vec3 by)
{
    if (m3Body_GetType(world, body) != m3_staticBody)
    {
        m3Body_SetLinearVelocity(world, body, m3Add3(m3Body_GetLinearVelocity(world, body), by));
    }
}

static Scene Build(Holder kind, m3BodyType type, float density, m3Vec3 dir, float phase,
                   Motion motion, bool flag)
{
    Scene s;
    memset(&s, 0, sizeof(s));
    m3WorldDef def = m3DefaultWorldDef();
    def.gravity = (m3Vec3){0.0f, 0.0f, 0.0f};
    def.bodyCapacity = 8; // small ones: the table makes thousands
    def.shapeCapacity = 8;
    def.jointCapacity = 2;
    s.world = NewWorld(&def);
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.enableBullet = flag;
    bd.enableSleep = false;
    bd.motionLocks.linearX = kind == k_lockX;
    bd.motionLocks.linearY = kind == k_lockY || kind == k_lockedOnSlope;
    bd.motionLocks.angularX = kind == k_lockTurn;
    bd.motionLocks.angularY = kind == k_lockTurn;
    bd.motionLocks.angularZ = kind == k_lockTurn;
    s.bullet = NewBody(s.world, &bd);
    m3ShapeDef sd = Material(1000.0f, BULLET, ~(uint64_t)0);
    NewBoxShape(s.world, s.bullet, &sd, (m3Vec3){s_half, s_half, s_half});
    m3Vec3 speed = m3MulSV3(s_speed, dir);
    m3Vec3 toward = m3Sub3(speed, motion.v);
    float gap = (s_reach + s_half) / m3Length3(toward) + phase / 60.0f;
    s.comes = Body(s.world, type, m3MulSV3(-gap, toward), speed);
    m3Body_SetAngularVelocity(s.world, s.comes, (m3Vec3){0.0f, 0.0f, 10.0f});
    sd = Material(density, COMES, BULLET);
    const m3Sphere ball = {{0.0f, 0.0f, 0.0f}, s_reach};
    NewSphereShape(s.world, s.comes, &sd, &ball);
    if (kind >= k_firstTarget)
    {
        m3Body_SetAngularVelocity(s.world, s.comes, (m3Vec3){0.0f, 0.0f, 0.0f});
        HoldTarget(&s, kind, dir);
    }
    else if (kind >= k_firstContact)
    {
        FaceBullet(&s, kind, dir);
    }
    else if (kind >= k_ball || kind == k_filterJoint)
    {
        TieBullet(&s, kind);
    }
    s.bulletAt = m3Body_GetTransform(s.world, s.bullet);
    s.comesAt = m3Body_GetTransform(s.world, s.comes);
    if (m3Dot3(motion.v, motion.v) > 0.0f)
    {
        Hasten(s.world, s.bullet, motion.v);
        if ((kind >= k_ball || kind == k_filterJoint) && kind < k_firstTarget)
        {
            Hasten(s.world, s.holder, m3MulSV3(motion.with, motion.v));
        }
    }
    if (kind >= k_ball || kind == k_filterJoint)
    {
        s.holderAt = m3Body_GetTransform(s.world, s.holder);
    }
    return s;
}

static m3Vec3 Between(m3Pos3 a, m3Pos3 b)
{
    return (m3Vec3){(float)(b.x - a.x), (float)(b.y - a.y), (float)(b.z - a.z)};
}

// How far the bullet is behind the faces that hold it, with their body where it is.
static float DepthOf(const Scene* s)
{
    m3Transform xf = m3Body_GetTransform(s->world, s->bullet);
    float deepest = 0.0f;
    for (int32_t f = 0; f < s->faceCount; ++f)
    {
        // Only a face of the last body moves, and those only go along.
        m3Vec3 gone = Between(s->holderAt.p, m3Body_GetPosition(s->world, s->holder));
        m3Vec3 at = Between(s->bulletAt.p, xf.p);
        for (int32_t c = 0; c < 8; ++c)
        {
            m3Vec3 r = {(c & 1) != 0 ? s_half : -s_half, (c & 2) != 0 ? s_half : -s_half,
                        (c & 4) != 0 ? s_half : -s_half};
            m3Vec3 p = m3Add3(m3Sub3(at, gone), m3RotateVec3(xf.q, r));
            deepest = fmaxf(deepest, -s->faceAt - m3Dot3(p, s->faces[f]));
        }
    }
    return deepest;
}

// How far a holder is broken.
static float BrokenBy(const Scene* s, Holder kind)
{
    m3Transform xf = m3Body_GetTransform(s->world, s->bullet);
    m3Vec3 way = Between(s->bulletAt.p, xf.p);
    switch (kind)
    {
    case k_nothing:
    case k_filterJoint:
        return 0.0f;
    case k_lockX:
        return fabsf(way.x);
    case k_lockY:
    case k_lockedOnSlope:
        return fabsf(way.y);
    case k_lockTurn:
        return 2.0f * m3Length3((m3Vec3){xf.q.x, xf.q.y, xf.q.z});
    case k_targetBall:
    case k_targetRod:
    case k_targetToBody:
    {
        m3Vec3 before = Between(s->holderAt.p, s->comesAt.p);
        m3Vec3 now = Between(m3Body_GetPosition(s->world, s->holder),
                             m3Body_GetPosition(s->world, s->comes));
        return fabsf(m3Length3(now) - m3Length3(before));
    }
    default:
        break;
    }
    if (kind >= k_firstContact)
    {
        return DepthOf(s);
    }
    m3Vec3 its = Between(s->holderAt.p, m3Body_GetPosition(s->world, s->holder));
    return m3Length3(m3Sub3(way, its));
}

// How deep what comes ends in the bullet.
static float OverlapOf(const Scene* s)
{
    m3Transform xf = m3Body_GetTransform(s->world, s->bullet);
    m3Vec3 at = m3InvRotateVec3(xf.q, Between(xf.p, m3Body_GetPosition(s->world, s->comes)));
    m3Vec3 out = {fmaxf(fabsf(at.x) - s_half, 0.0f), fmaxf(fabsf(at.y) - s_half, 0.0f),
                  fmaxf(fabsf(at.z) - s_half, 0.0f)};
    return s_reach - m3Length3(out);
}

typedef struct Outcome
{
    float excess; // the most that the holder is broken with the flag beyond without it
    float along;  // the most that the bullet goes along
    float inside; // the most that what comes ends in it
} Outcome;

// All sides, and all times in the step when they meet.
static Outcome Try(Holder kind, m3BodyType type, float density, Motion motion)
{
    static const m3Vec3 dirs[] = {{1.0f, 0.0f, 0.0f},
                                  {-1.0f, 0.0f, 0.0f},
                                  {0.0f, -1.0f, 0.0f},
                                  {0.0f, 1.0f, 0.0f},
                                  {0.70710678f, -0.70710678f, 0.0f},
                                  {-0.8660254f, -0.5f, 0.0f}};
#ifdef MANY
    enum
    {
        PHASES = 100
    };
#else
    static const float phases[] = {0.02f, 0.17f, 0.5f, 0.65f, 0.83f};
    enum
    {
        PHASES = 5
    };
#endif
    Outcome out = {0.0f, 0.0f, 0.0f};
    bool moves = m3Dot3(motion.v, motion.v) > 0.0f;
    for (size_t d = 0; d < sizeof(dirs) / sizeof(dirs[0]); ++d)
    {
        // A bullet on a joint that flies into what it meets stops as at a wall. So only
        // where it flies away from it.
        bool into = moves && kind < k_firstContact && m3Dot3(motion.v, dirs[d]) < 8.0f;
        for (int32_t i = 0; i < PHASES && !into; ++i)
        {
#ifdef MANY
            float phase = ((float)i + 0.5f) / (float)PHASES;
#else
            float phase = phases[i];
#endif
            float broken[2];
            for (int32_t flag = 0; flag < 2; ++flag)
            {
                Scene s = Build(kind, type, density, dirs[d], phase, motion, flag == 1);
                (void)m3World_Step(s.world, 1.0f / 60.0f, 4);
                broken[flag] = BrokenBy(&s, kind);
                m3Vec3 way = Between(s.bulletAt.p, m3Body_GetPosition(s.world, s.bullet));
                if (flag == 1 && phase > 0.1f) // else their contact pushed in this step
                {
                    out.along = fmaxf(out.along, m3Dot3(way, dirs[d]));
                    out.inside = fmaxf(out.inside, OverlapOf(&s));
                }
                m3DestroyWorld(s.world);
            }
            // Pressed from both sides it goes through without the flag as well.
            if (broken[0] <= 0.2f && !(moves && phase < 0.1f))
            {
                out.excess = fmaxf(out.excess, broken[1] - broken[0]);
            }
        }
    }
    return out;
}

static void TestWhatHoldsABulletHoldsIt(void)
{
    static const struct
    {
        const char* what;
        m3BodyType type;
        float density;
    } comers[] = {{"kinematic", m3_kinematicBody, 1.0f},
                  {"100 times as heavy", m3_dynamicBody, 2984.0f},
                  {"as heavy", m3_dynamicBody, 29.84f},
                  {"a hundredth as heavy", m3_dynamicBody, 0.2984f}};
    for (int32_t kind = 0; kind < (int32_t)k_holders; ++kind)
    {
        for (size_t c = 0; c < sizeof(comers) / sizeof(comers[0]); ++c)
        {
            if (kind >= (int32_t)k_firstTarget && comers[c].type == m3_kinematicBody)
            {
                continue; // nothing holds that
            }
            const Motion still = {{0.0f, 0.0f, 0.0f}, 0.0f};
            Outcome out = Try((Holder)kind, comers[c].type, comers[c].density, still);
#ifdef MANY
            printf("| %-36s | %-20s | %7.1f | %7.1f | %7.1f |\n", s_names[kind], comers[c].what,
                   1000.0 * (double)out.excess, 1000.0 * (double)out.along,
                   1000.0 * (double)out.inside);
#endif
            CHECK(out.excess < 0.002f, s_names[kind]);
            CHECK(kind > (int32_t)k_filterJoint || c > 1 || out.along > 0.3f,
                  "what nothing holds goes along");
            CHECK(kind < (int32_t)k_firstTarget || c < 3 || out.along < 0.01f,
                  "what is lighter does not take it along");
            // The lift pushes the bullet into what falls on it: one of the two has to give.
            CHECK(comers[c].type != m3_dynamicBody || kind >= (int32_t)k_firstTarget ||
                      kind == (int32_t)k_liftUp || out.inside < 0.01f,
                  "what is held up waits at it");
        }
    }
}

// The same while the bullet moves by itself, to eight sides, and what holds it goes
// with it or comes against it.
static void TestItHoldsAMovingBullet(void)
{
    static const Holder kinds[] = {k_ballToMoving, k_ballToHeavy, k_ballToLight,
                                   k_floor,        k_slope,       k_groove,
                                   k_door,         k_liftUp,      k_crateHeavy};
    for (size_t k = 0; k < sizeof(kinds) / sizeof(kinds[0]); ++k)
    {
        // A joint to what comes against it would throw it into what it meets.
        int32_t sides = kinds[k] < k_firstContact ? 8 : 16;
        for (int32_t side = 0; side < sides; ++side)
        {
            float angle = 0.785398f * (float)(side % 8);
            Motion motion = {{12.0f * cosf(angle), 12.0f * sinf(angle), 0.0f},
                             side < 8 ? 1.0f : -1.0f};
            float excess = Try(kinds[k], m3_kinematicBody, 1.0f, motion).excess;
            excess = fmaxf(excess, Try(kinds[k], m3_dynamicBody, 2984.0f, motion).excess);
#ifdef MANY
            printf("> %-36s | side %2d | %7.1f |\n", s_names[kinds[k]], side,
                   1000.0 * (double)excess);
#endif
            CHECK(excess < 0.002f, s_names[kinds[k]]);
        }
    }
}

// A bullet on a slack rope flies into a crate, and stops at it as at a wall. When that
// goes on ahead of it, only the difference of their speeds is lost.
static void TestJointedBulletStopsAtWhatItMeets(void)
{
    static const float ahead[2] = {0.0f, 50.0f};
    for (int32_t i = 0; i < 2; ++i)
    {
        m3WorldDef def = m3DefaultWorldDef();
        def.gravity = (m3Vec3){0.0f, 0.0f, 0.0f};
        m3World* world = NewWorld(&def);
        m3BodyDef bd = m3DefaultBodyDef();
        bd.type = m3_dynamicBody;
        bd.enableBullet = true;
        bd.linearVelocity = (m3Vec3){100.0f, 0.0f, 0.0f};
        m3BodyId bullet = NewBody(world, &bd);
        m3ShapeDef sd = Material(1000.0f, BULLET, ~(uint64_t)0);
        NewBoxShape(world, bullet, &sd, (m3Vec3){s_half, s_half, s_half});
        const m3Vec3 still = {0.0f, 0.0f, 0.0f};
        m3BodyId post = Body(world, m3_staticBody, still, still);
        m3DistanceJointDef rope = m3DefaultDistanceJointDef();
        rope.bodyIdA = post;
        rope.bodyIdB = bullet;
        rope.maxLength = 10.0f;
        m3JointId joint;
        CHECK(m3CreateDistanceJoint(world, &rope, &joint) == m3_success, "the rope is made");
        m3BodyType type = i == 0 ? m3_dynamicBody : m3_kinematicBody;
        m3BodyId crate =
            Body(world, type, (m3Vec3){0.6f, 0.0f, 0.0f}, (m3Vec3){ahead[i], 0.0f, 0.0f});
        sd = Material(1000.0f, COMES, BULLET);
        NewBoxShape(world, crate, &sd, (m3Vec3){0.1f, 0.5f, 0.5f});
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
        double gap = m3Body_GetPosition(world, crate).x - m3Body_GetPosition(world, bullet).x -
                     (double)(0.1f + s_half);
        CHECK(gap > -0.01 && gap < 0.02, "it ends at the crate");
        m3DestroyWorld(world);
    }
}

int main(void)
{
    TestJointedBulletStopsAtWhatItMeets();
    TestWhatHoldsABulletHoldsIt();
    TestItHoldsAMovingBullet();
    if (s_failures == 0)
    {
        printf("test_bullets: all checks passed\n");
    }
    return s_failures == 0 ? 0 : 1;
}
