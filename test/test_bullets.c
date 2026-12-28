// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// What holds a body holds a bullet that something takes along. One table: every
// holder there is, times what comes at the bullet, from every side. The world is run
// twice, with the flag and without, and after one step no holder may be broken by
// more than 2 mm more with it. And what a bullet stops stays above ground that moves.

#include "helpers.h"
#include "test_harness.h"

#include "maul3d/joint.h"
#include "maul3d/shape.h"
#include "maul3d/softbody.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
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

// One that holds the bullet, or what comes at it.
typedef struct Hold
{
    Holder kind;
    m3BodyId body;
    m3Transform at;  // where it began
    m3Vec3 faces[2]; // the normals of what holds it, and how far from its middle
    int32_t faceCount;
    float faceAt;
} Hold;

typedef struct Scene
{
    m3World* world;
    m3Vec3 origin; // of its place in the world, which it shares with others
    m3BodyId bullet;
    m3BodyId comes;
    m3Transform bulletAt; // where they began
    m3Transform comesAt;
    Hold holds[2];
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

static void Hasten(m3World* world, m3BodyId body, m3Vec3 by)
{
    if (m3Body_GetType(world, body) != m3_staticBody)
    {
        m3Body_SetLinearVelocity(world, body, m3Add3(m3Body_GetLinearVelocity(world, body), by));
    }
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
static m3BodyId Face(Scene* s, Hold* hold, m3BodyType type, m3Vec3 n, float at, m3Vec3 v,
                     float density)
{
    const float thick = 0.5f;
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = type;
    float away = at + thick;
    bd.position = Place(m3Add3(s->origin, m3MulSV3(-away, n)));
    float angle = atan2f(-n.x, n.y); // of y about z
    bd.rotation = (m3Quat){0.0f, 0.0f, sinf(0.5f * angle), cosf(0.5f * angle)};
    bd.linearVelocity = v;
    bd.enableSleep = false;
    m3BodyId body = NewBody(s->world, &bd);
    m3ShapeDef sd = Material(density, HOLDS, BULLET);
    NewBoxShape(s->world, body, &sd, (m3Vec3){2.0f, thick, 2.0f});
    hold->faces[hold->faceCount++] = n;
    hold->faceAt = at;
    hold->body = body;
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
        TIE(Pulley, jd.groundAnchorA = m3Body_GetPosition(world, to); jd.groundAnchorA.y += 2.0;
            jd.groundAnchorB = m3Body_GetPosition(world, body); jd.groundAnchorB.y += 2.0);
        break;
    case k_filterJoint:
        TIE(Filter, (void)anchor);
        break;
    default:
        TIE(Spherical, jd.localAnchorA = anchor);
        break;
    }
}

static void TieBullet(Scene* s, Hold* hold)
{
    Holder kind = hold->kind;
    const m3Vec3 offset = {0.0f, 0.0f, -1.0f};
    const m3Vec3 still = {0.0f, 0.0f, 0.0f};
    m3BodyType type = m3_staticBody;
    m3Vec3 v = still;
    if (kind == k_ballToMoving)
    {
        type = m3_kinematicBody;
        v = (m3Vec3){0.0f, 0.0f, 1.0f}; // a faster one would be stopped as at a wall
        Hasten(s->world, s->bullet, v);
    }
    else if (kind == k_ballToHeavy || kind == k_ballToLight)
    {
        type = m3_dynamicBody;
    }
    hold->body = Body(s->world, type, m3Add3(s->origin, offset), v);
    m3ShapeDef sd = Material(kind == k_ballToLight ? 0.01f : 100.0f, HOLDS, 0);
    NewBoxShape(s->world, hold->body, &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
    if (kind != k_cloth)
    {
        Tie(s->world, kind, hold->body, s->bullet, offset);
        return;
    }
    m3SoftBodyDef cloth = m3DefaultSoftBodyDef();
    cloth.position = Place(m3Add3(s->origin, (m3Vec3){0.0f, 0.0f, 1.0f}));
    cloth.countX = 3;
    cloth.countY = 3;
    cloth.countZ = 1;
    cloth.spacing = 0.1f;
    cloth.radius = 0.01f;
    m3SoftBodyId soft = NewSoftBody(s->world, &cloth);
    CHECK(m3SoftBody_AnchorParticle(s->world, soft, 0, s->bullet) == m3_success, "it is anchored");
}

// Puts one face, or two, under the bullet or ahead of it. dir is where it is taken.
static void FaceBullet(Scene* s, Hold* hold, m3Vec3 dir)
{
    const m3Vec3 still = {0.0f, 0.0f, 0.0f};
    const m3Vec3 up = {0.0f, 1.0f, 0.0f};
    const m3Vec3 against = {-dir.x, -dir.y, -dir.z};
    const float touch = s_half - 0.001f;
    const float corner = 1.41421356f * s_half - 0.001f; // of a cube on its edge
    const float ahead = 2.0f * s_half + 0.05f;
    const m3Vec3 slope = {-0.70710678f, 0.70710678f, 0.0f};
    switch (hold->kind)
    {
    case k_slope:
    case k_lockedOnSlope:
    case k_lockedOnSlopeDepth:
        Face(s, hold, m3_staticBody, slope, corner, still, 1.0f);
        break;
    case k_groove:
        Face(s, hold, m3_staticBody, slope, corner, still, 1.0f);
        Face(s, hold, m3_staticBody, (m3Vec3){0.70710678f, 0.70710678f, 0.0f}, corner, still, 1.0f);
        break;
    case k_door:
        Face(s, hold, m3_kinematicBody, up, touch, still, 1.0f);
        break;
    case k_liftUp:
        Hasten(s->world, s->bullet, (m3Vec3){0.0f, 3.0f, 0.0f});
        Face(s, hold, m3_kinematicBody, up, touch, (m3Vec3){0.0f, 3.0f, 0.0f}, 1.0f);
        break;
    case k_liftDown:
        Hasten(s->world, s->bullet, (m3Vec3){0.0f, -3.0f, 0.0f});
        Face(s, hold, m3_kinematicBody, up, touch, (m3Vec3){0.0f, -3.0f, 0.0f}, 1.0f);
        break;
    case k_liftAcross:
        Face(s, hold, m3_kinematicBody, up, touch, (m3Vec3){3.0f, 0.0f, 0.0f}, 1.0f);
        break;
    case k_crateHeavy:
        Face(s, hold, m3_dynamicBody, up, touch, still, 100.0f);
        break;
    case k_crateLight:
        Face(s, hold, m3_dynamicBody, up, touch, still, 0.01f);
        break;
    case k_otherBullet:
        m3Body_EnableBullet(s->world, Face(s, hold, m3_dynamicBody, up, touch, still, 1.0f),
                            m3Body_IsBulletEnabled(s->world, s->bullet));
        break;
    case k_wallAhead:
        Face(s, hold, m3_staticBody, against, ahead, still, 1.0f);
        break;
    case k_doorAhead:
        Face(s, hold, m3_kinematicBody, against, ahead, still, 1.0f);
        break;
    case k_sleeperAhead:
        m3Body_SetAwake(s->world, Face(s, hold, m3_dynamicBody, against, ahead, still, 100.0f),
                        false);
        break;
    case k_crateAhead:
        Face(s, hold, m3_dynamicBody, against, ahead, still, 100.0f);
        break;
    case k_liftAhead:
        Face(s, hold, m3_kinematicBody, against, ahead, m3MulSV3(1.0f, against), 1.0f);
        break;
    default:
        Face(s, hold, m3_staticBody, up, touch, still, 1.0f);
        break;
    }
}

static void HoldTarget(Scene* s, Hold* hold, m3Vec3 dir)
{
    Holder kind = hold->kind;
    // Across its way, so that the joint lets it come.
    const m3Vec3 offset = {-10.0f * dir.y, 10.0f * dir.x, 0.0f};
    m3Pos3 p = m3Body_GetPosition(s->world, s->comes);
    m3Vec3 at = {(float)p.x + offset.x, (float)p.y + offset.y, (float)p.z + offset.z};
    bool body = kind == k_targetToBody;
    hold->body = Body(s->world, body ? m3_dynamicBody : m3_staticBody, at, m3MulSV3(s_speed, dir));
    m3ShapeDef sd = Material(1000.0f, HOLDS, 0);
    NewBoxShape(s->world, hold->body, &sd, (m3Vec3){0.1f, 0.1f, 0.1f});
    Tie(s->world, kind, hold->body, s->comes, offset);
}

// What is asked of one or two holders.
typedef struct Ask
{
    Holder kinds[2]; // the second may be nothing
    m3BodyType type; // of what comes
    float density;
    Motion motion;
} Ask;

// A world for a number of scenes, which stand beside each other: one world for each
// would take most of the time.
static m3World* MakeWorld(int32_t scenes, bool cloth)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.gravity = (m3Vec3){0.0f, 0.0f, 0.0f};
    def.bodyCapacity = 4 * scenes;
    def.shapeCapacity = 4 * scenes;
    def.jointCapacity = 2 * scenes;
    def.softBodyCapacity = cloth ? scenes : 1;
    return NewWorld(&def);
}

static Scene Build(m3World* world, float z, const Ask* ask, m3Vec3 dir, float phase, bool flag)
{
    Scene s;
    memset(&s, 0, sizeof(s));
    s.world = world;
    s.origin = (m3Vec3){0.0f, 0.0f, z};
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = Place(s.origin);
    bd.enableBullet = flag;
    bd.enableSleep = false;
    for (int32_t h = 0; h < 2; ++h)
    {
        Holder kind = ask->kinds[h];
        s.holds[h].kind = kind;
        bd.motionLocks.linearX |= kind == k_lockX;
        bd.motionLocks.linearY |= kind == k_lockY || kind == k_lockedOnSlope;
        bd.motionLocks.angularX |= kind == k_lockTurn;
        bd.motionLocks.angularY |= kind == k_lockTurn;
        bd.motionLocks.angularZ |= kind == k_lockTurn;
    }
    s.bullet = NewBody(s.world, &bd);
    m3ShapeDef sd = Material(1000.0f, BULLET, ~(uint64_t)0);
    NewBoxShape(s.world, s.bullet, &sd, (m3Vec3){s_half, s_half, s_half});
    m3Vec3 speed = m3MulSV3(s_speed, dir);
    m3Vec3 toward = m3Sub3(speed, ask->motion.v);
    float gap = (s_reach + s_half) / m3Length3(toward) + phase / 60.0f;
    s.comes = Body(s.world, ask->type, m3Add3(s.origin, m3MulSV3(-gap, toward)), speed);
    m3Body_SetAngularVelocity(s.world, s.comes, (m3Vec3){0.0f, 0.0f, 10.0f});
    sd = Material(ask->density, COMES, BULLET);
    const m3Sphere ball = {{0.0f, 0.0f, 0.0f}, s_reach};
    NewSphereShape(s.world, s.comes, &sd, &ball);
    Hasten(s.world, s.bullet, ask->motion.v);
    for (int32_t h = 0; h < 2; ++h)
    {
        Hold* hold = &s.holds[h];
        if (hold->kind >= k_firstTarget)
        {
            m3Body_SetAngularVelocity(s.world, s.comes, (m3Vec3){0.0f, 0.0f, 0.0f});
            HoldTarget(&s, hold, dir);
        }
        else if (hold->kind >= k_firstContact)
        {
            FaceBullet(&s, hold, dir);
            if (ask->kinds[1] == k_nothing) // two that move are the limit the guide names
            {
                Hasten(s.world, hold->body, m3MulSV3(ask->motion.with, ask->motion.v));
            }
        }
        else if (hold->kind >= k_ball || hold->kind == k_filterJoint)
        {
            TieBullet(&s, hold);
            Hasten(s.world, hold->body, m3MulSV3(ask->motion.with, ask->motion.v));
        }
        if (hold->kind >= k_ball || hold->kind == k_filterJoint)
        {
            hold->at = m3Body_GetTransform(s.world, hold->body);
        }
    }
    s.bulletAt = m3Body_GetTransform(s.world, s.bullet);
    s.comesAt = m3Body_GetTransform(s.world, s.comes);
    return s;
}

static m3Vec3 Between(m3Pos3 a, m3Pos3 b)
{
    return (m3Vec3){(float)(b.x - a.x), (float)(b.y - a.y), (float)(b.z - a.z)};
}

// How far the bullet is behind the faces that hold it, with their body where it is.
static float DepthOf(const Scene* s, const Hold* hold)
{
    m3Transform xf = m3Body_GetTransform(s->world, s->bullet);
    float deepest = 0.0f;
    for (int32_t f = 0; f < hold->faceCount; ++f)
    {
        // Only a face of the last body moves, and those only go along.
        m3Vec3 gone = Between(hold->at.p, m3Body_GetPosition(s->world, hold->body));
        m3Vec3 at = Between(s->bulletAt.p, xf.p);
        for (int32_t c = 0; c < 8; ++c)
        {
            m3Vec3 r = {(c & 1) != 0 ? s_half : -s_half, (c & 2) != 0 ? s_half : -s_half,
                        (c & 4) != 0 ? s_half : -s_half};
            m3Vec3 p = m3Add3(m3Sub3(at, gone), m3RotateVec3(xf.q, r));
            deepest = fmaxf(deepest, -hold->faceAt - m3Dot3(p, hold->faces[f]));
        }
    }
    return deepest;
}

// How far a holder is broken.
static float BrokenBy(const Scene* s, const Hold* hold)
{
    Holder kind = hold->kind;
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
        m3Vec3 before = Between(hold->at.p, s->comesAt.p);
        m3Vec3 now = Between(m3Body_GetPosition(s->world, hold->body),
                             m3Body_GetPosition(s->world, s->comes));
        return fabsf(m3Length3(now) - m3Length3(before));
    }
    default:
        break;
    }
    if (kind >= k_firstContact)
    {
        return DepthOf(s, hold);
    }
    m3Vec3 its = Between(hold->at.p, m3Body_GetPosition(s->world, hold->body));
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

static bool IsTie(Holder kind)
{
    return kind >= k_ball && kind < k_firstContact;
}

static float Excess(const Scene* with, const Scene* without, bool pair)
{
    float most = 0.0f;
    for (int32_t h = 0; h < 2; ++h)
    {
        float plain = BrokenBy(without, &without->holds[h]);
        // Pressed from both sides it goes in without the flag as well.
        most = plain > (pair ? 0.04f : 0.2f) ? most
                                             : fmaxf(most, BrokenBy(with, &with->holds[h]) - plain);
    }
    return most;
}

// All sides, and all times in the step when they meet.
static Outcome Try(const Ask* ask)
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
        PHASES = MANY
    };
#else
    static const float phases[] = {0.02f, 0.17f, 0.5f, 0.65f, 0.83f};
    enum
    {
        PHASES = 5
    };
#endif
    const int32_t sides = (int32_t)(sizeof(dirs) / sizeof(dirs[0]));
    const int32_t count = 2 * sides * PHASES;
    bool cloth = ask->kinds[0] == k_cloth || ask->kinds[1] == k_cloth;
    m3World* world = MakeWorld(count, cloth);
    Scene* scenes = (Scene*)malloc((size_t)count * sizeof(Scene));
    float at[PHASES];
    for (int32_t i = 0; i < PHASES; ++i)
    {
#ifdef MANY
        at[i] = ((float)i + 0.5f) / (float)PHASES;
#else
        at[i] = phases[i];
#endif
    }
    for (int32_t k = 0; k < count; ++k)
    {
        scenes[k] = Build(world, 8.0f * (float)k, ask, dirs[k / 2 / PHASES], at[k / 2 % PHASES],
                          k % 2 == 0);
    }
    (void)m3World_Step(world, 1.0f / 60.0f, 4);
    Outcome out = {0.0f, 0.0f, 0.0f};
    bool moves = m3Dot3(ask->motion.v, ask->motion.v) > 0.0f;
    bool pair = ask->kinds[1] != k_nothing;
    for (int32_t k = 0; k < count; k += 2)
    {
        const Scene* with = &scenes[k];
        bool early = at[k / 2 % PHASES] < 0.1f; // their contact pushed in this step
        if (!moves || !early)
        {
            out.excess = fmaxf(out.excess, Excess(with, &scenes[k + 1], pair));
        }
        if (!early)
        {
            m3Vec3 way = Between(with->bulletAt.p, m3Body_GetPosition(world, with->bullet));
            out.along = fmaxf(out.along, m3Dot3(way, dirs[k / 2 / PHASES]));
            out.inside = fmaxf(out.inside, OverlapOf(with));
        }
    }
    free(scenes);
    m3DestroyWorld(world);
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
            const Ask ask = {{(Holder)kind, k_nothing},
                             comers[c].type,
                             comers[c].density,
                             {{0.0f, 0.0f, 0.0f}, 0.0f}};
            Outcome out = Try(&ask);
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
            // And what runs into a bullet on a joint goes on past it.
            CHECK(comers[c].type != m3_dynamicBody || kind >= (int32_t)k_firstTarget ||
                      kind == (int32_t)k_liftUp || IsTie((Holder)kind) || out.inside < 0.01f,
                  "what is held up waits at it");
        }
    }
}

static float ExcessOf(Holder one, Holder two, Motion motion)
{
    const Ask kinematic = {{one, two}, m3_kinematicBody, 1.0f, motion};
    const Ask heavy = {{one, two}, m3_dynamicBody, 2984.0f, motion};
    return fmaxf(Try(&kinematic).excess, Try(&heavy).excess);
}

// To eight sides, with what holds it going along, and then coming against it.
static Motion MotionTo(int32_t side)
{
    float angle = 0.785398f * (float)(side % 8);
    return (Motion){{12.0f * cosf(angle), 12.0f * sinf(angle), 0.0f}, side < 8 ? 1.0f : -1.0f};
}

// The same while the bullet moves by itself.
static void TestItHoldsAMovingBullet(void)
{
    static const Holder kinds[] = {k_floor, k_slope, k_groove, k_door, k_liftUp, k_crateHeavy};
    for (size_t k = 0; k < sizeof(kinds) / sizeof(kinds[0]); ++k)
    {
        for (int32_t side = 0; side < 16; ++side)
        {
            float excess = ExcessOf(kinds[k], k_nothing, MotionTo(side));
#ifdef MANY
            printf("> %-36s | side %2d | %7.1f |\n", s_names[kinds[k]], side,
                   1000.0 * (double)excess);
#endif
            CHECK(excess < 0.002f, s_names[kinds[k]]);
        }
    }
}

// Two at once, since each way out of one can break the other.
static void TestTwoHoldersHoldAtOnce(void)
{
    static const Holder kinds[] = {
        k_lockX, k_lockY, k_lockTurn,   k_ball,      k_rod,       k_cloth,        k_floor,
        k_slope, k_door,  k_crateHeavy, k_wallAhead, k_doorAhead, k_sleeperAhead, k_crateAhead};
    enum
    {
        KINDS = sizeof(kinds) / sizeof(kinds[0])
    };
    const Motion still = {{0.0f, 0.0f, 0.0f}, 0.0f};
    for (int32_t a = 0; a < KINDS; ++a)
    {
        for (int32_t b = a + 1; b < KINDS; ++b)
        {
            float excess = ExcessOf(kinds[a], kinds[b], still);
            // A bullet on a joint that flies by itself stops as at a wall, off its joint.
            bool tied = IsTie(kinds[a]) || IsTie(kinds[b]);
            for (int32_t side = 1; side < 8 && !tied; side += 3)
            {
                excess = fmaxf(excess, ExcessOf(kinds[a], kinds[b], MotionTo(side)));
            }
#ifdef MANY
            printf("+ %-30s | %-30s | %7.1f |\n", s_names[kinds[a]], s_names[kinds[b]],
                   1000.0 * (double)excess);
#endif
            // It is put back to where it was within its turn, which costs a corner some.
            CHECK(excess < 0.005f, s_names[kinds[a]]);
            CHECK(excess < 0.005f, s_names[kinds[b]]);
        }
    }
}

// Locked against going up, a bullet lies on a lift that comes up and leans by a degree. It
// can hardly get out of the way of that, and is not thrown along it for that.
static void TestLiftDoesNotThrowALockedBullet(void)
{
    const Ask ask = {{k_lockY, k_nothing}, m3_kinematicBody, 1.0f, {{0.0f, 0.0f, 0.0f}, 0.0f}};
    m3World* world = MakeWorld(1, false);
    Scene s = Build(world, 0.0f, &ask, (m3Vec3){1.0f, 0.0f, 0.0f}, 0.2f, true);
    Hold lift = {.kind = k_liftUp};
    const m3Vec3 lean = {-0.0174524f, 0.9998477f, 0.0f};
    Face(&s, &lift, m3_kinematicBody, lean, s_half + 0.001f, (m3Vec3){0.0f, 3.0f, 0.0f}, 1.0f);
    (void)m3World_Step(world, 1.0f / 60.0f, 4);
    m3Vec3 way = Between(s.bulletAt.p, m3Body_GetPosition(world, s.bullet));
    CHECK(fabsf(way.x) < 0.6f, "it goes no further than what it met");
    m3DestroyWorld(world);
}

// A bullet is met in the very moment that it reaches a mesh, too soon for a contact
// there, and is carried toward it. A sweep that begins at a surface, which for a ball is
// half a centimeter in, does not stop there.
static void TestCarriedBulletStaysInFrontOfAMesh(void)
{
    enum
    {
        SCENES = 20
    };
    const m3Vec3 still = {0.0f, 0.0f, 0.0f};
    const float t = 0.6f / 60.0f; // when they meet
    m3World* world = MakeWorld(SCENES, false);
    const m3Vec3 verts[4] = {{-9.0f, 0.0f, -9.0f},
                             {-9.0f, 0.0f, 8.0f * (float)SCENES},
                             {9.0f, 0.0f, -9.0f},
                             {9.0f, 0.0f, 8.0f * (float)SCENES}};
    const uint16_t tris[6] = {0, 1, 2, 2, 1, 3};
    m3ShapeDef sd = Material(1000.0f, HOLDS, BULLET);
    NewMeshShape(world, Body(world, m3_staticBody, still, still), &sd, verts, 4, tris, 2);
    m3BodyId bullets[SCENES];
    for (int32_t i = 0; i < SCENES; ++i)
    {
        const m3Vec3 at = {0.0f, s_half + 0.004f + 0.00025f * (float)i, 8.0f * (float)i};
        const m3Vec3 down = {0.0f, -100.0f, 0.0f};
        const m3Vec3 comes = {0.0f, -150.0f, 0.0f};
        const m3Vec3 from = {0.0f, at.y + s_reach + s_half, at.z};
        bullets[i] = Body(world, m3_dynamicBody, m3Sub3(at, m3MulSV3(t, down)), down);
        m3Body_EnableBullet(world, bullets[i], true);
        sd = Material(1000.0f, BULLET, ~(uint64_t)0);
        const m3Sphere small = {{0.0f, 0.0f, 0.0f}, s_half};
        NewSphereShape(world, bullets[i], &sd, &small);
        m3BodyId ball = Body(world, m3_kinematicBody, m3Sub3(from, m3MulSV3(t, comes)), comes);
        sd = Material(1.0f, COMES, BULLET);
        const m3Sphere large = {{0.0f, 0.0f, 0.0f}, s_reach};
        NewSphereShape(world, ball, &sd, &large);
    }
    (void)m3World_Step(world, 1.0f / 60.0f, 4);
    for (int32_t i = 0; i < SCENES; ++i)
    {
        CHECK(m3Body_GetPosition(world, bullets[i]).y > 0.0, "it stays in front of the mesh");
    }
    m3DestroyWorld(world);
}

// A bullet on a slack rope flies into a crate, and stops at it.
static void TestJointedBulletStopsAtWhatItMeets(void)
{
    const m3Vec3 still = {0.0f, 0.0f, 0.0f};
    m3WorldDef def = m3DefaultWorldDef();
    def.gravity = still;
    m3World* world = NewWorld(&def);
    m3BodyId bullet = Body(world, m3_dynamicBody, still, (m3Vec3){100.0f, 0.0f, 0.0f});
    m3Body_EnableBullet(world, bullet, true);
    m3ShapeDef sd = Material(1000.0f, BULLET, ~(uint64_t)0);
    NewBoxShape(world, bullet, &sd, (m3Vec3){s_half, s_half, s_half});
    m3DistanceJointDef rope = m3DefaultDistanceJointDef();
    rope.bodyIdA = Body(world, m3_staticBody, still, still);
    rope.bodyIdB = bullet;
    rope.maxLength = 10.0f;
    m3JointId joint;
    CHECK(m3CreateDistanceJoint(world, &rope, &joint) == m3_success, "the rope is made");
    m3BodyId crate = Body(world, m3_dynamicBody, (m3Vec3){0.6f, 0.0f, 0.0f}, still);
    sd = Material(1000.0f, COMES, BULLET);
    NewBoxShape(world, crate, &sd, (m3Vec3){0.1f, 0.5f, 0.5f});
    (void)m3World_Step(world, 1.0f / 60.0f, 4);
    double gap = m3Body_GetPosition(world, crate).x - m3Body_GetPosition(world, bullet).x;
    CHECK(gap > (double)s_half + 0.09 && gap < (double)s_half + 0.12, "it ends at the crate");
    m3DestroyWorld(world);
}

// A lift may be faster than a dynamic body can, and does not make the bullet on it so.
static void TestNoLiftMakesABulletTooFast(void)
{
    const float speed = 1.0e7f;
    m3World* world = MakeWorld(1, false);
    m3ShapeDef sd = m3DefaultShapeDef();
    const m3Vec3 up = {0.0f, speed, 0.0f};
    m3BodyId lift = Body(world, m3_kinematicBody, (m3Vec3){0.0f, -0.5f, 0.0f}, up);
    NewBoxShape(world, lift, &sd, (m3Vec3){2.0f, 0.5f, 2.0f});
    m3BodyId bullet =
        Body(world, m3_dynamicBody, (m3Vec3){0.0f, s_half, 0.0f}, (m3Vec3){0.0f, 0.0f, 0.0f});
    m3Body_EnableBullet(world, bullet, true);
    NewBoxShape(world, bullet, &sd, (m3Vec3){s_half, s_half, s_half});
    (void)m3World_Step(world, 1.0f / 60.0f, 4);
    CHECK(m3Length3(m3Body_GetLinearVelocity(world, bullet)) <= 1.0001f * M3_SPEED_LIMIT,
          "no bullet is faster than a body can be");
    m3DestroyWorld(world);
}

// A small body lies on ground that moves, and a heavy ball comes down on it. One of the two
// is a bullet, so the ball stops at the small body, and presses it from the next step on. It
// must not go through the ground.
static void TestNothingIsPressedThroughMovingGround(void)
{
    static const struct
    {
        const char* what;
        m3Vec3 speed;   // of the ground
        float thick;    // half of that
        bool dynamic;   // a crate, and not kinematic
        bool ballIsOne; // the ball is the bullet
        float times;    // the ball's mass over the small body's
        float comes;    // how fast the ball does
    } rows[] = {{"a plate that slides", {10.0f, 0.0f, 0.0f}, 0.02f, false, false, 10.0f, 20.0f},
                {"a plate that sinks", {0.0f, -5.0f, 0.0f}, 0.02f, false, false, 1000.0f, 20.0f},
                {"a plate that rises", {0.0f, 5.0f, 0.0f}, 0.02f, false, false, 100.0f, 60.0f},
                {"a slow ball", {0.0f, 5.0f, 0.0f}, 0.02f, false, false, 100.0f, 5.0f},
                {"a crate that sinks", {0.0f, -5.0f, 0.0f}, 0.5f, true, false, 1000.0f, 20.0f},
                {"a bullet from above", {0.0f, -5.0f, 0.0f}, 0.02f, false, true, 100.0f, 20.0f},
                {"that on a crate", {0.0f, -5.0f, 0.0f}, 0.5f, true, true, 100.0f, 20.0f}};
    enum
    {
        ROWS = sizeof(rows) / sizeof(rows[0]),
        PHASES = 8
    };
    const m3Vec3 still = {0.0f, 0.0f, 0.0f};
    m3WorldDef def = m3DefaultWorldDef();
    def.gravity = still;
    def.bodyCapacity = 3 * ROWS * PHASES;
    def.shapeCapacity = 3 * ROWS * PHASES;
    m3World* world = NewWorld(&def);
    m3BodyId small[ROWS * PHASES];
    m3BodyId ground[ROWS * PHASES];
    for (int32_t i = 0; i < ROWS * PHASES; ++i)
    {
        const m3Vec3 at = {0.0f, 0.0f, 24.0f * (float)i};
        const m3Vec3 speed = rows[i / PHASES].speed;
        float thick = rows[i / PHASES].thick;
        ground[i] = Body(world, rows[i / PHASES].dynamic ? m3_dynamicBody : m3_kinematicBody,
                         m3Add3(at, (m3Vec3){0.0f, -thick, 0.0f}), speed);
        m3ShapeDef sd = m3DefaultShapeDef();
        sd.density = 1000.0f;
        NewBoxShape(world, ground[i], &sd, (m3Vec3){9.0f, thick, 9.0f});
        small[i] = Body(world, m3_dynamicBody, m3Add3(at, (m3Vec3){0.0f, s_half, 0.0f}), speed);
        m3Body_EnableBullet(world, small[i], !rows[i / PHASES].ballIsOne);
        NewBoxShape(world, small[i], &sd, (m3Vec3){s_half, s_half, s_half});
        const float radius = 0.3f;
        float comes = rows[i / PHASES].comes;
        float gap = comes / 60.0f * ((float)(i % PHASES) + 0.5f) / (float)PHASES;
        const m3Vec3 above = {0.004f, 2.0f * s_half + radius + gap, 0.003f};
        m3BodyId ball = Body(world, m3_dynamicBody, m3Add3(at, above),
                             m3Add3(speed, (m3Vec3){0.0f, -comes, 0.0f}));
        m3Body_EnableBullet(world, ball, rows[i / PHASES].ballIsOne);
        sd.density = rows[i / PHASES].times * m3Body_GetMass(world, small[i]) /
                     (4.18879f * radius * radius * radius);
        const m3Sphere sphere = {{0.0f, 0.0f, 0.0f}, radius};
        NewSphereShape(world, ball, &sd, &sphere);
    }
    for (int32_t step = 0; step < 6; ++step)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    for (int32_t i = 0; i < ROWS * PHASES; ++i)
    {
        double top = m3Body_GetPosition(world, ground[i]).y + (double)rows[i / PHASES].thick;
        CHECK(m3Body_GetPosition(world, small[i]).y > top, rows[i / PHASES].what);
    }
    m3DestroyWorld(world);
}

int main(void)
{
    TestNoLiftMakesABulletTooFast();
    TestNothingIsPressedThroughMovingGround();
    TestLiftDoesNotThrowALockedBullet();
    TestCarriedBulletStaysInFrontOfAMesh();
    TestJointedBulletStopsAtWhatItMeets();
    TestWhatHoldsABulletHoldsIt();
    TestItHoldsAMovingBullet();
    TestTwoHoldersHoldAtOnce();
    if (s_failures == 0)
    {
        printf("test_bullets: all checks passed\n");
    }
    return s_failures == 0 ? 0 : 1;
}
