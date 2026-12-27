// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// What soft bodies and rigid ones do to each other. Every push goes to both:
// the momentum of all that move stays what it was, a light body is not thrown,
// and what holds a body, be it the ground, a pile, a motor or a joint that
// breaks, feels a soft body on it.

#include "helpers.h"
#include "test_harness.h"

#include "maul3d/joint.h"
#include "maul3d/shape.h"
#include "maul3d/softbody.h"

#include <math.h>
#include <stdio.h>

static m3World* PlaneWorld(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 16;
    def.shapeCapacity = 16;
    m3World* world = NewWorld(&def);
    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &gd);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3Plane floor = {{0.0f, 1.0f, 0.0f}, 0.0f};
    NewPlaneShape(world, ground, &sd, &floor);
    return world;
}

static double MiddleOf(const m3World* world, m3SoftBodyId jelly)
{
    int32_t count = m3SoftBody_GetParticleCount(world, jelly);
    double y = 0.0;
    for (int32_t i = 0; i < count; ++i)
    {
        y += m3SoftBody_GetParticlePosition(world, jelly, i).y / (double)count;
    }
    return y;
}

static m3SoftBodyId NewJellyAt(m3World* world, double x, double y)
{
    m3SoftBodyDef sb = m3DefaultSoftBodyDef();
    sb.position = (m3Pos3){x, y, -0.2};
    sb.countX = 3;
    sb.countY = 3;
    sb.countZ = 3;
    sb.spacing = 0.2f;
    sb.compliance = 1.0e-4f;
    sb.radius = 0.08f;
    sb.particleMass = 0.2f; // 5.4 kg
    return NewSoftBody(world, &sb);
}

static m3SoftBodyId NewJelly(m3World* world, double y)
{
    return NewJellyAt(world, -0.2, y);
}

typedef enum MeetIs
{
    MEET_FREE,     // the crate floats, and so do the jellies
    MEET_GROUND,   // it slides on a floor without friction, on which the jelly stands
    MEET_JOINT,    // it floats and draws another one behind it on a joint
    MEET_DRIVEN,   // as on the ground, and another one comes behind and touches it
    MEET_SLIDER,   // the same, afloat on a slider that is fixed to the world
    MEET_ASLEEP,   // as on the ground, and the jelly goes on into a crate that sleeps
    MEET_DISABLED, // the same, but that one is disabled
    MEET_KINDS
} MeetIs;

static double MiddleAlong(const m3World* world, m3SoftBodyId jelly)
{
    int32_t count = m3SoftBody_GetParticleCount(world, jelly);
    double x = 0.0;
    for (int32_t i = 0; i < count; ++i)
    {
        x += m3SoftBody_GetParticlePosition(world, jelly, i).x / (double)count;
    }
    return x;
}

// A crate comes to a jelly of 5.4 kg at 5 m/s, and all that move keep the momentum
// it came with, whatever else holds the crate or stands behind the jelly. A particle
// that a body pushed out, and that the body paid nothing for, would add to it. On the
// slider a crate of 0.2 kg may give 2 %, by its edges, which push at a slant. Only
// the crate that sleeps is as firm as the ground in the step in which it is touched,
// and may take some.
static void TestMomentumIsKept(MeetIs is)
{
    m3WorldDef def = m3DefaultWorldDef();
    bool floats = is == MEET_FREE || is == MEET_JOINT || is == MEET_SLIDER;
    def.gravity.y = floats ? 0.0f : def.gravity.y;
    m3World* world = NewWorld(&def);
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.friction = 0.0f;
    m3BodyDef bd = m3DefaultBodyDef();
    bd.position = (m3Pos3){0.0, floats ? -9.0 : -0.5, 0.0};
    NewBoxShape(world, NewBody(world, &bd), &sd, (m3Vec3){20.0f, 0.5f, 20.0f});
    sd.density = 1.0f; // 0.22 kg
    bd.type = m3_dynamicBody;
    bd.enableSleep = is == MEET_ASLEEP;
    bd.linearVelocity = (m3Vec3){5.0f, 0.0f, 0.0f};
    bd.position = (m3Pos3){0.0, 0.3, 0.0};
    m3BodyId bodies[2];
    bodies[0] = NewBody(world, &bd);
    NewBoxShape(world, bodies[0], &sd, (m3Vec3){0.3f, 0.3f, 0.3f});
    bool second = is != MEET_FREE && is != MEET_GROUND;
    bool follows = is == MEET_JOINT || is == MEET_DRIVEN || is == MEET_SLIDER;
    if (second)
    {
        bd.position.x = follows ? (is == MEET_JOINT ? -0.8 : -0.6) : 1.6;
        bd.linearVelocity.x = follows ? 5.0f : 0.0f;
        bodies[1] = NewBody(world, &bd);
        NewBoxShape(world, bodies[1], &sd, (m3Vec3){0.3f, 0.3f, 0.3f});
    }
    if (is == MEET_SLIDER)
    {
        m3BodyDef gd = m3DefaultBodyDef();
        m3PrismaticJointDef jd = m3DefaultPrismaticJointDef();
        jd.bodyIdA = NewBody(world, &gd);
        jd.bodyIdB = bodies[0];
        jd.localAnchorA = (m3Vec3){0.0f, 0.3f, 0.0f};
        jd.localAxisA = (m3Vec3){1.0f, 0.0f, 0.0f};
        NewJoint(world, &jd);
    }
    if (is == MEET_JOINT)
    {
        m3SphericalJointDef jd = m3DefaultSphericalJointDef();
        jd.bodyIdA = bodies[1];
        jd.bodyIdB = bodies[0];
        jd.localAnchorA = (m3Vec3){0.4f, 0.0f, 0.0f};
        jd.localAnchorB = (m3Vec3){-0.4f, 0.0f, 0.0f};
        NewJoint(world, &jd);
    }
    if (is == MEET_ASLEEP)
    {
        m3Body_SetAwake(world, bodies[1], false);
    }
    if (is == MEET_DISABLED)
    {
        m3Body_Enable(world, bodies[1], false);
    }
    m3SoftBodyId jelly = NewJellyAt(world, 0.5, 0.08);
    double mass = (double)m3Body_GetMass(world, bodies[0]);
    double came = 5.0 * mass * (follows ? 2.0 : 1.0);
    for (int32_t i = 0; i < 120; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    double before = MiddleAlong(world, jelly);
    (void)m3World_Step(world, 1.0f / 60.0f, 4);
    double has = 5.4 * 60.0 * (MiddleAlong(world, jelly) - before);
    for (int32_t i = 0; i < (second ? 2 : 1); ++i)
    {
        has += mass * (double)m3Body_GetLinearVelocity(world, bodies[i]).x;
    }
    double least = is == MEET_ASLEEP ? 0.0 : 0.98 * came;
    if (has < least || has > 1.02 * came)
    {
        printf("kind %d, %.2f kg: %.3f of %.3f kg m/s\n", (int)is, mass, has, came);
    }
    CHECK(has >= least, "a crate and a jelly keep the momentum they had");
    CHECK(has <= 1.02 * came, "and get none from nowhere");
    m3DestroyWorld(world);
}

// What turns about the y axis at the origin, of a body or of a particle.
static double TurnOf(m3Pos3 p, m3Vec3 v, double mass)
{
    return mass * (p.z * (double)v.x - p.x * (double)v.z);
}

// A crate drives a door on its hinge into a jelly. The hinge takes momentum, but
// nothing about its axis, so what turns about it stays the same.
static void TestADoorKeepsWhatTurns(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.gravity = (m3Vec3){0.0f, 0.0f, 0.0f};
    m3World* world = NewWorld(&def);
    m3BodyDef bd = m3DefaultBodyDef();
    m3BodyId wall = NewBody(world, &bd);
    bd.type = m3_dynamicBody;
    bd.enableSleep = false;
    bd.position = (m3Pos3){0.0, 0.3, 0.6};
    m3BodyId door = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.friction = 0.0f;
    sd.density = 1.0f;
    NewBoxShape(world, door, &sd, (m3Vec3){0.05f, 0.4f, 0.5f});
    m3RevoluteJointDef jd = m3DefaultRevoluteJointDef();
    jd.bodyIdA = wall;
    jd.bodyIdB = door;
    jd.localAnchorA = (m3Vec3){0.0f, 0.3f, 0.0f};
    jd.localAnchorB = (m3Vec3){0.0f, 0.0f, -0.6f};
    jd.localAxisA = (m3Vec3){0.0f, 1.0f, 0.0f};
    jd.localAxisB = jd.localAxisA;
    NewJoint(world, &jd);
    bd.position = (m3Pos3){-0.3, 0.3, 1.0};
    bd.linearVelocity.x = 5.0f;
    m3BodyId crate = NewBody(world, &bd);
    NewBoxShape(world, crate, &sd, (m3Vec3){0.1f, 0.1f, 0.1f});
    m3SoftBodyDef sb = m3DefaultSoftBodyDef();
    sb.position = (m3Pos3){0.15, 0.1, 0.4};
    sb.countX = 3;
    sb.countY = 3;
    sb.countZ = 3;
    sb.spacing = 0.2f;
    sb.compliance = 1.0e-4f;
    sb.radius = 0.08f;
    sb.particleMass = 0.2f;
    m3SoftBodyId jelly = NewSoftBody(world, &sb);
    double mass = (double)m3Body_GetMass(world, crate);
    double doorMass = (double)m3Body_GetMass(world, door);
    double came = TurnOf(bd.position, bd.linearVelocity, mass);
    for (int32_t i = 0; i < 30; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    m3Pos3 before[27];
    for (int32_t k = 0; k < 27; ++k)
    {
        before[k] = m3SoftBody_GetParticlePosition(world, jelly, k);
    }
    (void)m3World_Step(world, 1.0f / 60.0f, 4);
    double has =
        TurnOf(m3Body_GetPosition(world, crate), m3Body_GetLinearVelocity(world, crate), mass) +
        mass * 0.02 / 3.0 * (double)m3Body_GetAngularVelocity(world, crate).y +
        TurnOf(m3Body_GetPosition(world, door), m3Body_GetLinearVelocity(world, door), doorMass) +
        doorMass * (0.0025 + 0.25) / 3.0 * (double)m3Body_GetAngularVelocity(world, door).y;
    for (int32_t k = 0; k < 27; ++k)
    {
        m3Pos3 p = m3SoftBody_GetParticlePosition(world, jelly, k);
        m3Vec3 v = {60.0f * (float)(p.x - before[k].x), 0.0f, 60.0f * (float)(p.z - before[k].z)};
        has += TurnOf(p, v, 0.2);
    }
    if (fabs(has - came) > 0.02 * came)
    {
        printf("door: %.4f of %.4f\n", has, came);
    }
    CHECK(fabs(has - came) <= 0.02 * came, "a door gives a jelly no more than it was given");
    m3DestroyWorld(world);
}

// The jelly on a light crate, which lies on the ground: the crate stays there.
static void TestALightCrateCarriesAJelly(void)
{
    m3World* world = PlaneWorld();
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){0.0, 0.3, 0.0};
    m3BodyId crate = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.density = 20.0f; // 4.3 kg
    NewBoxShape(world, crate, &sd, (m3Vec3){0.3f, 0.3f, 0.3f});
    m3SoftBodyId jelly = NewJelly(world, 1.6);
    double lowest = 1.0;
    for (int32_t i = 0; i < 240; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
        lowest = fmin(lowest, m3Body_GetPosition(world, crate).y);
    }
    CHECK(lowest > 0.29, "a crate is not pressed into the ground");
    CHECK(MiddleOf(world, jelly) > 0.8, "and carries the jelly");
    m3DestroyWorld(world);
}

typedef enum CrateIs
{
    CRATE_FREE,   // it flies up into jellies that float
    CRATE_HELD,   // it lies on the ground awake, and the jellies fall on it
    CRATE_ASLEEP, // the same, asleep
    CRATE_RAISED, // awake, on another one of its kind
    CRATE_PILED,  // on two others, all made from the top down and the ground last
    CRATE_FIXED,  // welded to the world over the ground
    CRATE_LIFT,   // on a slider that goes up and down, and that its motor holds
    CRATE_LIMIT,  // on such a slider, at its lower end
    CRATE_SPRING, // on such a slider, on a stiff spring
    CRATE_KINDS
} CrateIs;

// A slider along y from the world to a crate, held in one way or another.
static void HangOnSlider(m3World* world, m3BodyId crate, m3Pos3 at, CrateIs is)
{
    m3BodyDef gd = m3DefaultBodyDef();
    gd.position = at;
    m3PrismaticJointDef jd = m3DefaultPrismaticJointDef();
    jd.bodyIdA = NewBody(world, &gd);
    jd.bodyIdB = crate;
    jd.localAxisA = (m3Vec3){0.0f, 1.0f, 0.0f};
    jd.localAxisB = jd.localAxisA;
    jd.enableMotor = is == CRATE_LIFT;
    jd.maxMotorEffort = 1.0e5f;
    jd.enableLimit = is == CRATE_LIMIT;
    jd.upperTranslation = 1.0f;
    jd.enableSpring = is == CRATE_SPRING;
    jd.springHertz = 30.0f;
    jd.springDampingRatio = 1.0f;
    NewJoint(world, &jd);
}

// A crate of 0.6 m made of one box, or of two, three or four side by side.
static m3BodyId NewCrate(m3World* world, CrateIs is)
{
    // The middle of each of its four boxes.
    static const m3Vec3 quarters[4] = {
        {-0.15f, 0.0f, -0.15f}, {-0.15f, 0.0f, 0.15f}, {0.15f, 0.0f, -0.15f}, {0.15f, 0.0f, 0.15f}};
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){0.0, 0.3, 0.0};
    bd.linearVelocity = (m3Vec3){0.0f, is == CRATE_FREE ? 5.0f : 0.0f, 0.0f};
    bd.enableSleep = is == CRATE_ASLEEP;
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.density = 0.2f / 0.216f;
    if (is == CRATE_RAISED)
    {
        NewBoxShape(world, NewBody(world, &bd), &sd, (m3Vec3){0.3f, 0.3f, 0.3f});
        bd.position.y = 0.9;
    }
    bd.position.y += is >= CRATE_FIXED ? 0.6 : 0.0;
    bd.position.y += is == CRATE_PILED ? 1.2 : 0.0;
    m3BodyId crate = NewBody(world, &bd);
    if (is == CRATE_FIXED)
    {
        m3BodyDef gd = m3DefaultBodyDef();
        gd.position = bd.position;
        m3WeldJointDef jd = m3DefaultWeldJointDef();
        jd.bodyIdA = NewBody(world, &gd);
        jd.bodyIdB = crate;
        NewJoint(world, &jd);
    }
    if (is > CRATE_FIXED)
    {
        HangOnSlider(world, crate, bd.position, is);
    }
    for (int32_t i = 0; i < 4; ++i)
    {
        sd.localPosition = quarters[i];
        NewBoxShape(world, crate, &sd, (m3Vec3){0.15f, 0.3f, 0.15f});
    }
    sd.localPosition = (m3Vec3){0.0f, 0.0f, 0.0f};
    for (int32_t i = is == CRATE_PILED ? 1 : -1; i >= 0; --i)
    {
        bd.position.y = 0.3 + 0.6 * i;
        NewBoxShape(world, NewBody(world, &bd), &sd, (m3Vec3){0.3f, 0.3f, 0.3f});
    }
    return crate;
}

static void NewFloor(m3World* world)
{
    m3BodyDef gd = m3DefaultBodyDef();
    gd.position.y = -0.5;
    m3ShapeDef sd = m3DefaultShapeDef();
    NewBoxShape(world, NewBody(world, &gd), &sd, (m3Vec3){5.0f, 0.5f, 5.0f});
}

// Two particles, the first anchored to a body: what else touches or hangs on that one
// pushes the body.
static m3SoftBodyId NewHook(m3World* world, m3Pos3 at, m3BodyId body)
{
    m3SoftBodyDef sb = m3DefaultSoftBodyDef();
    sb.position = at;
    sb.countX = 1;
    sb.countY = 2;
    sb.countZ = 1;
    sb.spacing = 0.1f;
    sb.radius = 0.02f;
    sb.particleMass = 0.01f;
    m3SoftBodyId hook = NewSoftBody(world, &sb);
    CHECK(m3SoftBody_AnchorParticle(world, hook, 0, body) == m3_success, "the hook is anchored");
    return hook;
}

// A crate that floats by draws a jelly behind it that is joined to the hook on it, or
// drives the hook into the jelly. The hook has no place of its own, so its share is
// the crate's. Lost, the jelly had momentum that nothing gave.
static void TestAHookKeepsMomentum(bool joined)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.gravity.y = 0.0f;
    m3World* world = NewWorld(&def);
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.linearVelocity = (m3Vec3){joined ? -5.0f : 5.0f, 0.0f, 0.0f};
    m3BodyId crate = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.friction = 0.0f;
    sd.density = 2.0f; // 0.43 kg
    NewBoxShape(world, crate, &sd, (m3Vec3){0.3f, 0.3f, 0.3f});
    m3SoftBodyId hook = NewHook(world, (m3Pos3){0.6, 0.0, 0.0}, crate);
    m3SoftBodyId jelly = NewJellyAt(world, joined ? 0.6 : 0.75, -0.2);
    if (joined)
    {
        CHECK(m3SoftBody_AnchorToSoftBody(world, hook, 0, jelly, 12) == m3_success, "joined");
    }
    double mass = (double)m3Body_GetMass(world, crate);
    double came = mass * (joined ? -5.0 : 5.0);
    for (int32_t i = 0; i < 60; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    // The anchored one has no mass of its own: it goes as the crate does.
    double before =
        5.4 * MiddleAlong(world, jelly) + 0.01 * m3SoftBody_GetParticlePosition(world, hook, 1).x;
    (void)m3World_Step(world, 1.0f / 60.0f, 4);
    double after =
        5.4 * MiddleAlong(world, jelly) + 0.01 * m3SoftBody_GetParticlePosition(world, hook, 1).x;
    double soft = 60.0 * (after - before);
    double has = soft + mass * (double)m3Body_GetLinearVelocity(world, crate).x;
    if (fabs(has - came) > 0.02 * fabs(came))
    {
        printf("hook %d: %.3f of %.3f kg m/s\n", joined, has, came);
    }
    CHECK(fabs(soft) > 0.05 * fabs(came), "the hook gives the jelly some of it");
    CHECK(fabs(has - came) <= 0.02 * fabs(came), "what a hook gives a jelly its crate loses");
    m3DestroyWorld(world);
}

// All that soft bodies push a body in a substep shares one momentum, however many
// shapes, particles or soft bodies meet. So a crate that meets jellies of 5.4 kg at
// 5 m/s never gets more than it would from a blow without any loss. Pushed by all
// the way that each particle had come, one of 0.2 kg went off at up to 330 m/s.
static void TestAPushIsSharedOnce(CrateIs is)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.gravity.y = is == CRATE_FREE ? 0.0f : def.gravity.y;
    m3World* world = NewWorld(&def);
    if (is != CRATE_FREE && is != CRATE_PILED)
    {
        NewFloor(world);
    }
    m3BodyId crate = NewCrate(world, is);
    if (is == CRATE_PILED)
    {
        NewFloor(world);
    }
    for (int32_t i = 0; i < 60 && is != CRATE_FREE; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(m3Body_IsAwake(world, crate) == (is != CRATE_ASLEEP), "the crate is as asked");
    for (int32_t i = 0; i < 2; ++i)
    {
        double x = 0.6 * i - 0.5;
        double top = m3Body_GetPosition(world, crate).y + 0.3;
        (void)NewJellyAt(world, x, top + (is == CRATE_FREE ? 0.2 : 1.35)); // it falls 1.27 m
    }
    const float most = 2.0f * 10.8f / (10.8f + 0.2f) * 5.0f;
    float fastest = 0.0f;
    for (int32_t i = 0; i < 150; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
        m3Vec3 v = m3Body_GetLinearVelocity(world, crate);
        v.y -= is == CRATE_FREE ? 5.0f : 0.0f;
        fastest = fmaxf(fastest, m3Length3(v));
    }
    if (fastest <= 0.0f || fastest > most)
    {
        printf("kind %d: %.2f of %.2f m/s\n", (int)is, (double)fastest, (double)most);
    }
    CHECK(fastest > 0.0f, "the jellies meet the crate");
    CHECK(fastest <= most, "a crate gets no more than one blow without loss would give it");
    m3DestroyWorld(world);
}

// A platform of 0.2 kg that a joint to the world holds, with a jelly of 5.4 kg on it:
// what the joint has to hold is the weight of both, 56 N.
typedef enum JellyIs
{
    JELLY_ON_IT,        // it lies on the platform
    JELLY_ON_HOOK,      // joined to an anchored particle under it
    JELLY_ON_SHOULDERS, // it falls on a sheet that is anchored over it
} JellyIs;

typedef struct Shelf
{
    m3World* world;
    m3BodyId platform;
    m3JointId joint;
    double low;  // how far it went down in two seconds
    double felt; // what the joint held in the last one, on average
} Shelf;

static void NewShoulders(m3World* world, m3BodyId body)
{
    m3SoftBodyDef sb = m3DefaultSoftBodyDef();
    sb.position = (m3Pos3){-0.4, 2.4, -0.4};
    sb.countX = 5;
    sb.countY = 1;
    sb.countZ = 5;
    sb.spacing = 0.2f;
    sb.radius = 0.1f;
    sb.particleMass = 0.01f;
    m3SoftBodyId sheet = NewSoftBody(world, &sb);
    for (int32_t i = 0; i < 25; ++i)
    {
        CHECK(m3SoftBody_AnchorParticle(world, sheet, i, body) == m3_success, "anchored");
    }
}

static Shelf NewShelf(JellyIs is)
{
    m3WorldDef def = m3DefaultWorldDef();
    Shelf shelf = {.world = NewWorld(&def)};
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.enableSleep = false;
    bd.position = (m3Pos3){0.0, 2.0, 0.0};
    shelf.platform = NewBody(shelf.world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.density = 0.2f / 0.036f;
    NewBoxShape(shelf.world, shelf.platform, &sd, (m3Vec3){0.3f, 0.05f, 0.3f});
    static const double lowest[3] = {2.13, 1.5, 2.9};
    m3SoftBodyId jelly = NewJellyAt(shelf.world, -0.2, lowest[is]);
    if (is == JELLY_ON_HOOK)
    {
        m3SoftBodyId hook = NewHook(shelf.world, (m3Pos3){0.0, 1.9, 0.0}, shelf.platform);
        CHECK(m3SoftBody_AnchorToSoftBody(shelf.world, hook, 0, jelly, 16) == m3_success,
              "the jelly hangs on the hook");
    }
    if (is == JELLY_ON_SHOULDERS)
    {
        NewShoulders(shelf.world, shelf.platform);
    }
    return shelf;
}

static void RunShelf(Shelf* shelf)
{
    for (int32_t i = 0; i < 120; ++i)
    {
        (void)m3World_Step(shelf->world, 1.0f / 60.0f, 4);
        if (i >= 60 && m3Joint_IsValid(shelf->world, shelf->joint))
        {
            shelf->felt += (double)m3Joint_GetReactionForce(shelf->world, shelf->joint) / 60.0;
        }
    }
    shelf->low = 2.0 - m3Body_GetPosition(shelf->world, shelf->platform).y;
}

static m3PrismaticJointDef UpAndDown(Shelf* shelf)
{
    m3BodyDef bd = m3DefaultBodyDef();
    bd.position = (m3Pos3){0.0, 2.0, 0.0};
    m3PrismaticJointDef jd = m3DefaultPrismaticJointDef();
    jd.bodyIdA = NewBody(shelf->world, &bd);
    jd.bodyIdB = shelf->platform;
    jd.localAxisA = (m3Vec3){0.0f, 1.0f, 0.0f};
    jd.localAxisB = jd.localAxisA;
    return jd;
}

// A motor holds what its force allows, and no more.
static void TestAMotorFeelsAJelly(JellyIs is, float force, bool holds)
{
    Shelf shelf = NewShelf(is);
    m3PrismaticJointDef jd = UpAndDown(&shelf);
    jd.enableMotor = true;
    jd.maxMotorEffort = force;
    shelf.joint = NewJoint(shelf.world, &jd);
    RunShelf(&shelf);
    if (holds)
    {
        CHECK(fabs(shelf.low) < 0.02, "a strong motor holds a light platform under a jelly");
        CHECK(shelf.felt > 50.0 && shelf.felt < 75.0, "and it carries the weight of both");
    }
    else
    {
        CHECK(shelf.low > 1.0, "a weak motor slips under a jelly, however light its platform");
    }
    m3DestroyWorld(shelf.world);
}

// A spring gives way as far as the weight of both asks.
static void TestASpringFeelsAJelly(void)
{
    Shelf shelf = NewShelf(JELLY_ON_IT);
    m3PrismaticJointDef jd = UpAndDown(&shelf);
    jd.enableSpring = true;
    jd.springHertz = 10.0f;
    jd.springDampingRatio = 1.0f;
    shelf.joint = NewJoint(shelf.world, &jd);
    RunShelf(&shelf);
    double asked = 5.6 * 10.0 / (0.2 * 62.83 * 62.83); // its stiffness is by the platform's mass
    CHECK(fabs(shelf.low - asked) < 0.1 * asked, "a spring gives way by the weight of both");
    m3DestroyWorld(shelf.world);
}

// A joint breaks under the weight of a jelly on a platform that weighs next to nothing.
static void TestAJointBreaksUnderAJelly(float limit, bool breaks)
{
    Shelf shelf = NewShelf(JELLY_ON_IT);
    m3BodyDef bd = m3DefaultBodyDef();
    bd.position = (m3Pos3){0.0, 2.0, 0.0};
    m3WeldJointDef jd = m3DefaultWeldJointDef();
    jd.bodyIdA = NewBody(shelf.world, &bd);
    jd.bodyIdB = shelf.platform;
    shelf.joint = NewJoint(shelf.world, &jd);
    m3Joint_SetBreakLimits(shelf.world, shelf.joint, limit, 0.0f);
    RunShelf(&shelf);
    CHECK(m3Joint_IsValid(shelf.world, shelf.joint) == !breaks,
          "a joint breaks under a jelly at its limit, and not before");
    m3DestroyWorld(shelf.world);
}

// Count crates of 0.2 kg on each other, from the lowest up.
static void PileUp(m3World* world, double x, double z, int32_t count, m3BodyId* crates)
{
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.density = 0.2f / 0.216f;
    for (int32_t i = 0; i < count; ++i)
    {
        bd.position = (m3Pos3){x, 0.3 + 0.6 * i, z};
        crates[i] = NewBody(world, &bd);
        NewBoxShape(world, crates[i], &sd, (m3Vec3){0.3f, 0.3f, 0.3f});
    }
}

// A jelly of 5.4 kg falls at 5 m/s onto a pile of light crates that stands among
// others, and each of them hands on what comes down from above. It presses them into
// one another as a rigid block of its weight does, but no more.
static void TestAPileCarriesAJelly(int32_t count, double most)
{
    m3WorldDef def = m3DefaultWorldDef();
    m3World* world = NewWorld(&def);
    NewFloor(world);
    m3BodyId crates[4];
    for (int32_t i = 0; i < 24; ++i)
    {
        int32_t row = i / 8;
        PileUp(world, 1.0 * (i % 8) - 3.5, 1.5 + 0.8 * row, 4, crates);
    }
    PileUp(world, 0.0, 0.0, count, crates);
    (void)NewJellyAt(world, -0.2, 0.6 * count + 1.35);
    double deepest = 0.0;
    for (int32_t i = 0; i < 120; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
        for (int32_t k = 0; k < count; ++k)
        {
            double y = m3Body_GetPosition(world, crates[k]).y;
            deepest = fmax(deepest, 0.3 + 0.6 * k - y);
        }
    }
    if (deepest > most)
    {
        printf("a pile of %d: %.1f mm deep\n", count, 1000.0 * deepest);
    }
    CHECK(deepest <= most, "light crates on each other carry a jelly");
    m3DestroyWorld(world);
}

// Twenty light crates on one slab have more contacts than there are colors, so the
// last of them have theirs in the overflow. Those are held by it as the others are:
// taken for free, one went 25 cm into the slab under a jelly.
static void TestTheLastOfManyCratesHolds(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    m3World* world = NewWorld(&def);
    m3BodyDef bd = m3DefaultBodyDef();
    m3ShapeDef sd = m3DefaultShapeDef();
    bd.position = (m3Pos3){0.0, -0.5, 0.0};
    NewBoxShape(world, NewBody(world, &bd), &sd, (m3Vec3){6.0f, 0.5f, 6.0f});
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){0.0, 0.25, 0.0};
    NewBoxShape(world, NewBody(world, &bd), &sd, (m3Vec3){4.0f, 0.25f, 4.0f});
    sd.density = 3.0f;
    m3BodyId last = {0};
    for (int32_t i = 0; i < 20; ++i)
    {
        int32_t row = i / 5;
        bd.position = (m3Pos3){1.4 * (i % 5) - 2.8, 0.7, 1.4 * row - 2.1};
        last = NewBody(world, &bd);
        NewBoxShape(world, last, &sd, (m3Vec3){0.2f, 0.2f, 0.2f});
    }
    m3SoftBodyDef sb = m3DefaultSoftBodyDef();
    sb.position = (m3Pos3){2.6, 1.3, 1.9};
    sb.countX = 3;
    sb.countY = 3;
    sb.countZ = 3;
    sb.spacing = 0.2f;
    sb.radius = 0.08f;
    sb.particleMass = 0.2f;
    NewSoftBody(world, &sb);
    double lowest = 1.0;
    for (int32_t i = 0; i < 90; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
        lowest = fmin(lowest, m3Body_GetPosition(world, last).y);
    }
    CHECK(lowest > 0.69, "the last of many crates is not pressed into the slab");
    m3DestroyWorld(world);
}

// A disabled body is no part of the step: what is anchored to it hangs there.
static void TestADisabledBodyHoldsAJelly(void)
{
    m3World* world = PlaneWorld();
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){0.0, 2.0, 0.0};
    m3BodyId hook = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    NewBoxShape(world, hook, &sd, (m3Vec3){0.1f, 0.1f, 0.1f});
    m3SoftBodyId jelly = NewJelly(world, 1.5);
    CHECK(m3SoftBody_AnchorParticle(world, jelly, 4, hook) == m3_success, "the jelly is hung up");
    m3Body_Enable(world, hook, false);
    for (int32_t i = 0; i < 60; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    m3Pos3 at = m3Body_GetPosition(world, hook);
    CHECK(at.x == 0.0 && at.y == 2.0 && at.z == 0.0, "a disabled body stays where it is");
    CHECK(m3Length3(m3Body_GetLinearVelocity(world, hook)) == 0.0f, "and gets no velocity");
    CHECK(MiddleOf(world, jelly) > 1.0, "while the jelly hangs on it");
    m3DestroyWorld(world);
}

// Where a particle is in a body's frame.
static m3Vec3 AnchorOn(const m3World* world, m3SoftBodyId soft, int32_t particle, m3BodyId body)
{
    m3Pos3 p = m3SoftBody_GetParticlePosition(world, soft, particle);
    m3Pos3 at = m3Body_GetPosition(world, body);
    m3Vec3 d = {(float)(p.x - at.x), (float)(p.y - at.y), (float)(p.z - at.z)};
    return m3InvRotateVec3(m3Body_GetRotation(world, body), d);
}

// The jelly stands on a light crate and is anchored to it. It pushes the crate
// down by the anchor, but not into the ground, where it went 13 cm deep.
static void TestALightCrateHoldsAJelly(void)
{
    m3World* world = PlaneWorld();
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){0.0, 0.2, 0.0};
    m3BodyId crate = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.density = 3.125f; // 0.2 kg
    NewBoxShape(world, crate, &sd, (m3Vec3){0.2f, 0.2f, 0.2f});
    m3SoftBodyId jelly = NewJelly(world, 0.7);
    static const int32_t corners[4] = {1, 9, 10, 11};
    for (int32_t i = 0; i < 4; ++i)
    {
        CHECK(m3SoftBody_AnchorParticle(world, jelly, corners[i], crate) == m3_success,
              "the jelly is anchored");
    }
    double lowest = 1.0;
    float off = 0.0f;
    m3Vec3 place = AnchorOn(world, jelly, corners[0], crate);
    for (int32_t i = 0; i < 300; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
        m3Pos3 at = m3Body_GetPosition(world, crate);
        m3Quat q = m3Body_GetRotation(world, crate);
        off = fmaxf(off, m3Length3(m3Sub3(AnchorOn(world, jelly, corners[0], crate), place)));
        for (int32_t v = 0; v < 8; ++v)
        {
            m3Vec3 corner = {(v & 1) != 0 ? 0.2f : -0.2f, (v & 2) != 0 ? 0.2f : -0.2f,
                             (v & 4) != 0 ? 0.2f : -0.2f};
            lowest = fmin(lowest, at.y + (double)m3RotateVec3(q, corner).y);
        }
    }
    CHECK(lowest > -0.01, "a jelly does not press the crate it is anchored to into the ground");
    CHECK(off < 1.0e-5f, "and an anchored particle is where its body is");
    m3DestroyWorld(world);
}

// A light weight on a ball joint that carries the jelly stays at its joint. Moved
// at once by what the jelly pulls, it hung 3 cm off it.
static void TestALightWeightStaysAtItsJoint(void)
{
    m3World* world = PlaneWorld();
    m3BodyDef bd = m3DefaultBodyDef();
    m3BodyId ceiling = NewBody(world, &bd);
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){0.0, 3.0, 0.0};
    m3BodyId weight = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.density = 25.0f; // 0.2 kg
    NewBoxShape(world, weight, &sd, (m3Vec3){0.1f, 0.1f, 0.1f});
    m3SphericalJointDef jd = m3DefaultSphericalJointDef();
    jd.bodyIdA = ceiling;
    jd.bodyIdB = weight;
    jd.localAnchorA = (m3Vec3){0.0f, 3.1f, 0.0f};
    jd.localAnchorB = (m3Vec3){0.0f, 0.1f, 0.0f};
    NewJoint(world, &jd);
    m3SoftBodyId jelly = NewJelly(world, 2.5);
    CHECK(m3SoftBody_AnchorParticle(world, jelly, 16, weight) == m3_success, "the jelly hangs");
    double most = 0.0;
    for (int32_t i = 0; i < 300; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
        m3Pos3 at = m3Body_GetPosition(world, weight);
        m3Vec3 up = m3RotateVec3(m3Body_GetRotation(world, weight), jd.localAnchorB);
        m3Vec3 off = {(float)at.x + up.x, (float)(at.y - 3.1) + up.y, (float)at.z + up.z};
        most = fmax(most, (double)m3Length3(off));
    }
    CHECK(most < 0.01, "a light weight that carries a jelly stays at its joint");
    m3DestroyWorld(world);
}

static void* CountTask(m3TaskFunction* task, int32_t itemCount, int32_t minRange, void* taskContext,
                       void* userContext)
{
    (void)minRange;
    int32_t* count = (int32_t*)userContext;
    *count += 1;
    task(0, itemCount, taskContext);
    return count;
}

static void FinishTask(void* userTask, void* userContext)
{
    (void)userTask;
    (void)userContext;
}

// The most tasks a step hands to the host, over crates that fall in rows.
static int32_t MostTasks(bool withJelly)
{
    int32_t count = 0;
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 1024;
    def.shapeCapacity = 1024;
    def.enqueueTask = CountTask;
    def.finishTask = FinishTask;
    def.userTaskContext = &count;
    m3World* world = NewWorld(&def);
    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &gd);
    m3ShapeDef sd = m3DefaultShapeDef();
    NewBoxShape(world, ground, &sd, (m3Vec3){20.0f, 1.0f, 20.0f});
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    for (int32_t i = 0; i < 900; ++i)
    {
        int32_t row = i / 30;
        bd.position = (m3Pos3){i % 30 - 15.0, 1.45, row - 15.0};
        NewBoxShape(world, NewBody(world, &bd), &sd, (m3Vec3){0.4f, 0.4f, 0.4f});
    }
    if (withJelly)
    {
        (void)NewJelly(world, 3.0);
    }
    int32_t most = 0;
    for (int32_t i = 0; i < 8; ++i)
    {
        count = 0;
        (void)m3World_Step(world, 1.0f / 60.0f, 16);
        most = count > most ? count : most;
    }
    m3DestroyWorld(world);
    return most;
}

// The solver is one task with soft bodies too, however many substeps it takes: a
// host may have made room for the twelve that are promised.
static void TestSoftBodiesTakeNoTask(void)
{
    int32_t without = MostTasks(false);
    CHECK(without > 5 && without <= 12, "the crates are enough for tasks");
    CHECK(MostTasks(true) == without, "a soft body takes no task of its own, nor does a substep");
}

// A block hangs by one particle on a ball that nothing else holds. What the two
// give each other is nothing on the whole, however light the ball.
static void TestABlockHangsOnALightBall(float pressure)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.gravity = (m3Vec3){0.0f, 0.0f, 0.0f};
    m3World* world = NewWorld(&def);
    m3SoftBodyDef sb = m3DefaultSoftBodyDef();
    sb.countX = 5;
    sb.countY = 5;
    sb.countZ = 5;
    sb.spacing = 0.2f;
    sb.pressure = pressure;
    m3SoftBodyId block = NewSoftBody(world, &sb);
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){0.4, 1.2, 0.4};
    m3BodyId ball = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.density = 500.0f;
    m3Sphere round = {{0.0f, 0.0f, 0.0f}, 0.1f};
    NewSphereShape(world, ball, &sd, &round);
    CHECK(m3SoftBody_AnchorParticle(world, block, 72, ball) == m3_success, "the block is hung up");
    float fastest = 0.0f;
    for (int32_t i = 0; i < 600; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
        fastest = fmaxf(fastest, m3Length3(m3Body_GetLinearVelocity(world, ball)));
    }
    CHECK(fastest < 0.01f, "a ball that carries a block at rest stays at rest");
    m3DestroyWorld(world);
}

int main(void)
{
    for (int32_t is = 0; is < MEET_KINDS; ++is)
    {
        TestMomentumIsKept((MeetIs)is);
    }
    TestALightCrateCarriesAJelly();
    TestADoorKeepsWhatTurns();
    TestAPileCarriesAJelly(2, 0.015);
    TestAPileCarriesAJelly(4, 0.125);
    TestAMotorFeelsAJelly(JELLY_ON_IT, 40.0f, false);
    TestAMotorFeelsAJelly(JELLY_ON_IT, 100.0f, true);
    TestASpringFeelsAJelly();
    TestAJointBreaksUnderAJelly(40.0f, true);
    TestAJointBreaksUnderAJelly(200.0f, false);
    TestAMotorFeelsAJelly(JELLY_ON_HOOK, 100.0f, true);
    TestAMotorFeelsAJelly(JELLY_ON_SHOULDERS, 1.0e5f, true);
    TestAHookKeepsMomentum(true);
    TestAHookKeepsMomentum(false);
    TestTheLastOfManyCratesHolds();
    for (int32_t is = 0; is < CRATE_KINDS; ++is)
    {
        TestAPushIsSharedOnce((CrateIs)is);
    }
    TestADisabledBodyHoldsAJelly();
    TestALightCrateHoldsAJelly();
    TestALightWeightStaysAtItsJoint();
    TestSoftBodiesTakeNoTask();
    TestABlockHangsOnALightBall(0.0f);
    TestABlockHangsOnALightBall(1.0f);
    if (s_failures == 0)
    {
        printf("test_softpush: all green\n");
        return 0;
    }
    printf("test_softpush: %d failure(s)\n", s_failures);
    return 1;
}
