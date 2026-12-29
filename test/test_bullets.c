// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// A bullet that flies free goes along with a fast body it meets, if that is no lighter and
// nothing is ahead. In every other case it stays as it was. One scene, one row for each
// part of the rule.

#include "helpers.h"
#include "test_harness.h"

#include "maul3d/joint.h"
#include "maul3d/shape.h"
#include "maul3d/softbody.h"

#include <math.h>
#include <stdio.h>

typedef enum Beside
{
    k_nothing,
    k_filterJoint,   // on the bullet
    k_joint,         // on the bullet
    k_anchor,        // of a cloth on the bullet
    k_jointOfTarget, // on what comes
    k_road,          // under what comes, which touches it
    k_wall,          // ahead on the way along
    k_sleeper,       // the same, a crate that sleeps
    k_flagged,       // the same, and it is a bullet too
    k_across,        // falls into the way along, from where no way of the bullet's own leads
    k_mesh,          // the same as the wall, two triangles
    k_second,        // another bullet, on the other side of the middle
} Beside;

typedef struct Row
{
    const char* what;
    float mass; // of what comes, over the bullet's, or 0 for a kinematic body
    Beside beside;
    float along;       // how far the bullet goes, of the 0.5 m that a body goes in the step
    float turn;        // rad/s, of what comes
    m3MotionLocks own; // the bullet's
    int8_t dominance;  // of what comes
} Row;

static const Row s_rows[] = {
    {.what = "a kinematic body takes it along", .along = 0.25f},
    {.what = "one as heavy does", .mass = 1.0f, .along = 0.25f},
    {.what = "one of half its mass does not", .mass = 0.5f},
    {.what = "but does when it dominates", .mass = 0.5f, .along = 0.25f, .dominance = 1},
    {.what = "one on a joint does", .mass = 9.0f, .beside = k_jointOfTarget, .along = 0.25f},
    {.what = "one on a road does", .mass = 9.0f, .beside = k_road, .along = 0.25f},
    {.what = "a ball that rolls takes it straight", .along = 0.25f, .turn = -100.0f},
    {.what = "a filter joint does not hold it", .beside = k_filterJoint, .along = 0.25f},
    {.what = "a joint does", .beside = k_joint},
    {.what = "an anchor does", .beside = k_anchor},
    {.what = "a lock across the way does not", .along = 0.25f, .own = {.linearY = true}},
    {.what = "a lock along it does", .own = {.linearX = true}},
    {.what = "nothing goes into a wall", .beside = k_wall},
    {.what = "nor into a crate that sleeps", .mass = 9.0f, .beside = k_sleeper},
    {.what = "nor into a bullet that sleeps", .mass = 9.0f, .beside = k_flagged},
    {.what = "nor into what falls across the way", .beside = k_across},
    {.what = "nor into a mesh", .beside = k_mesh},
    {.what = "two bullets both go along", .beside = k_second, .along = 0.25f},
};

static const float s_half = 0.05f; // of the bullet, a cube
static const float s_ball = 0.3f;  // radius of what comes

static m3BodyId Body(m3World* world, m3BodyType type, m3Vec3 at)
{
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = type;
    bd.position = (m3Pos3){(double)at.x, (double)at.y, (double)at.z};
    return NewBody(world, &bd);
}

static m3BodyId Bullet(m3World* world, const Row* row, float y)
{
    m3BodyId bullet = Body(world, m3_dynamicBody, (m3Vec3){0.0f, y, 0.0f});
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.density = 1000.0f;
    NewBoxShape(world, bullet, &sd, (m3Vec3){s_half, s_half, s_half});
    m3Body_EnableBullet(world, bullet, true);
    m3Body_SetMotionLocks(world, bullet, row->own);
    return bullet;
}

// A slack rope from a body to one that stands, or a joint that only filters.
static void Tie(m3World* world, m3BodyId body, bool filter)
{
    m3Pos3 p = m3Body_GetPosition(world, body);
    m3BodyId post = Body(world, m3_staticBody, (m3Vec3){(float)p.x, 0.0f, 2.0f});
    if (filter)
    {
        m3FilterJointDef jd = m3DefaultFilterJointDef();
        jd.bodyIdA = post;
        jd.bodyIdB = body;
        NewJoint(world, &jd);
        return;
    }
    m3DistanceJointDef jd = m3DefaultDistanceJointDef();
    jd.bodyIdA = post;
    jd.bodyIdB = body;
    jd.maxLength = 10.0f;
    NewJoint(world, &jd);
}

static void Anchor(m3World* world, m3BodyId bullet)
{
    m3SoftBodyDef cloth = m3DefaultSoftBodyDef();
    cloth.position.z = 1.0;
    cloth.countX = 3;
    cloth.countY = 3;
    cloth.countZ = 1;
    cloth.spacing = 0.1f;
    cloth.radius = 0.01f;
    m3SoftBodyId soft = NewSoftBody(world, &cloth);
    CHECK(m3SoftBody_AnchorParticle(world, soft, 0, bullet) == m3_success, "it is anchored");
}

// What stands 10 cm behind the bullet, and the road.
static void PutBeside(m3World* world, Beside beside)
{
    const float face = s_half + 0.1f;
    m3ShapeDef sd = m3DefaultShapeDef();
    if (beside == k_mesh)
    {
        const m3Vec3 verts[4] = {
            {face, -2.0f, -2.0f}, {face, 2.0f, -2.0f}, {face, 2.0f, 2.0f}, {face, -2.0f, 2.0f}};
        const uint16_t tris[6] = {0, 2, 1, 0, 3, 2};
        m3BodyId body = Body(world, m3_staticBody, (m3Vec3){0.0f, 0.0f, 0.0f});
        NewMeshShape(world, body, &sd, verts, 4, tris, 2);
    }
    else if (beside == k_road)
    {
        m3BodyId body = Body(world, m3_staticBody, (m3Vec3){0.0f, -s_ball - 1.0f, 0.0f});
        NewBoxShape(world, body, &sd, (m3Vec3){5.0f, 1.0f, 5.0f});
    }
    else if (beside == k_across)
    {
        m3BodyId body = Body(world, m3_dynamicBody, (m3Vec3){0.38f, 1.0f, 0.0f});
        NewBoxShape(world, body, &sd, (m3Vec3){0.1f, 0.1f, 0.1f});
        m3Body_SetLinearVelocity(world, body, (m3Vec3){0.0f, -60.0f, 0.0f});
    }
    else if (beside == k_wall || beside == k_sleeper || beside == k_flagged)
    {
        m3BodyType type = beside == k_wall ? m3_staticBody : m3_dynamicBody;
        m3BodyId body = Body(world, type, (m3Vec3){face + 1.0f, 0.0f, 0.0f});
        NewBoxShape(world, body, &sd, (m3Vec3){1.0f, 1.0f, 1.0f});
        m3Body_EnableBullet(world, body, beside == k_flagged);
        m3Body_SetAwake(world, body, false);
    }
}

// The ball reaches the bullet in the middle of the step.
static void Shoot(const Row* row)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.gravity = (m3Vec3){0.0f, 0.0f, 0.0f};
    m3World* world = NewWorld(&def);
    bool two = row->beside == k_second;
    float y = two ? 0.1f : 0.0f;
    m3BodyId bullet = Bullet(world, row, y);
    m3BodyId second = two ? Bullet(world, row, -y) : bullet;
    float reach = two ? sqrtf(s_ball * s_ball - s_half * s_half) : s_ball;
    m3BodyType type = row->mass > 0.0f ? m3_dynamicBody : m3_kinematicBody;
    m3BodyId ball = Body(world, type, (m3Vec3){-s_half - reach - 0.25f, 0.0f, 0.0f});
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.density = fmaxf(row->mass, 0.1f) / (4.18879f * s_ball * s_ball * s_ball);
    const m3Sphere sphere = {{0.0f, 0.0f, 0.0f}, s_ball};
    NewSphereShape(world, ball, &sd, &sphere);
    m3Body_SetLinearVelocity(world, ball, (m3Vec3){30.0f, 0.0f, 0.0f});
    m3Body_SetAngularVelocity(world, ball, (m3Vec3){0.0f, 0.0f, row->turn});
    m3Body_SetDominance(world, ball, row->dominance);
    if (row->beside == k_filterJoint || row->beside == k_joint)
    {
        Tie(world, bullet, row->beside == k_filterJoint);
    }
    else if (row->beside == k_jointOfTarget)
    {
        Tie(world, ball, false);
    }
    else if (row->beside == k_anchor)
    {
        Anchor(world, bullet);
    }
    PutBeside(world, row->beside);
    (void)m3World_Step(world, 1.0f / 60.0f, 4);
    m3Pos3 p = m3Body_GetPosition(world, bullet);
    m3Pos3 q = m3Body_GetPosition(world, second);
    CHECK(fabs(p.x - (double)row->along) < 0.012 && fabs(p.y - (double)y) < 0.012, row->what);
    CHECK(fabs(q.x - (double)row->along) < 0.012, row->what);
    CHECK(m3Body_GetPosition(world, ball).x > (double)(0.24f - s_half - reach),
          "what comes goes all its way");
    m3DestroyWorld(world);
}

// A thin plate turns about its middle and sweeps a bullet along, which turns with it but for
// what it is locked against.
static void TestAPlateTurnsTheBulletAlong(bool locked)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.gravity = (m3Vec3){0.0f, 0.0f, 0.0f};
    m3World* world = NewWorld(&def);
    const Row row = {.own = {.angularZ = locked}};
    m3BodyId bullet = Bullet(world, &row, 0.0f);
    m3BodyId plate = Body(world, m3_kinematicBody, (m3Vec3){-1.0f, -0.12f, 0.0f});
    m3ShapeDef sd = m3DefaultShapeDef();
    NewBoxShape(world, plate, &sd, (m3Vec3){1.5f, 0.01f, 0.5f});
    m3Body_SetAngularVelocity(world, plate, (m3Vec3){0.0f, 0.0f, 10.0f});
    (void)m3World_Step(world, 1.0f / 60.0f, 4);
    m3Pos3 p = m3Body_GetPosition(world, bullet);
    float turned = 2.0f * fabsf(m3Body_GetRotation(world, bullet).z);

    CHECK(p.y > 0.05, "the bullet stays in front of a plate that turns");
    CHECK(locked ? turned == 0.0f : turned > 0.05f, "and turns with it when it may");
    m3DestroyWorld(world);
}

// A ball on a mesh is hit by a heavy crate, which would press it through but for the hold that
// keeps it in front. A bullet flies at it from below. Whether the bullet was made first or
// last, it meets the floor and not the way that the ball never went.
static void TestAHeldBodyIsMetWhereItEnds(void)
{
    double ends[2];
    for (int32_t last = 0; last < 2; ++last)
    {
        m3WorldDef def = m3DefaultWorldDef();
        m3World* world = NewWorld(&def);
        const Row row = {.what = "a bullet from below"};
        m3BodyId bullet = last == 0 ? Bullet(world, &row, -0.75f) : (m3BodyId){0};
        m3ShapeDef sd = m3DefaultShapeDef();
        const m3Vec3 verts[4] = {
            {-5.0f, 0.0f, -5.0f}, {5.0f, 0.0f, -5.0f}, {5.0f, 0.0f, 5.0f}, {-5.0f, 0.0f, 5.0f}};
        const uint16_t tris[6] = {0, 2, 1, 0, 3, 2};
        m3BodyId floor = Body(world, m3_staticBody, (m3Vec3){0.0f, 0.0f, 0.0f});
        NewMeshShape(world, floor, &sd, verts, 4, tris, 2);
        const m3Sphere sphere = {{0.0f, 0.0f, 0.0f}, 0.1f};
        m3BodyId ball = Body(world, m3_dynamicBody, (m3Vec3){0.0f, 0.08f, 0.0f});
        NewSphereShape(world, ball, &sd, &sphere);
        m3BodyId crate = Body(world, m3_dynamicBody, (m3Vec3){0.0f, 0.75f, 0.0f});
        sd.density = 3000.0f;
        NewBoxShape(world, crate, &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
        m3Body_SetLinearVelocity(world, ball, (m3Vec3){0.0f, -60.0f, 0.0f});
        m3Body_SetLinearVelocity(world, crate, (m3Vec3){0.0f, -60.0f, 0.0f});
        bullet = last == 0 ? bullet : Bullet(world, &row, -0.75f);
        m3Body_SetLinearVelocity(world, bullet, (m3Vec3){0.0f, 60.0f, 0.0f});
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
        ends[last] = m3Body_GetPosition(world, bullet).y;
        m3DestroyWorld(world);
    }
    CHECK(ends[0] == ends[1] && fabs(ends[0] + (double)s_half) < 0.02, "it stops at the floor");
}

// A thin plate that comes strikes a bullet, and three steps later still has it in front. The
// first bullet is 3 cm away when the step begins, so they have a contact, which pushes it, and
// the plate must take along what it pushes. The second is a small ball that flies at the
// plate, and what a soft contact gives at that speed is more than half of both.
static void TestABulletStaysInFront(bool flies)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.gravity = (m3Vec3){0.0f, 0.0f, 0.0f};
    m3World* world = NewWorld(&def);
    m3ShapeDef sd = m3DefaultShapeDef();
    const m3Sphere ball = {{0.0f, 0.0f, 0.0f}, 0.01f};
    const Row row = {.what = "a bullet at rest"};
    m3BodyId bullet = {0};
    if (flies)
    {
        bullet = Body(world, m3_dynamicBody, (m3Vec3){0.0f, 0.0f, 0.0f});
        NewSphereShape(world, bullet, &sd, &ball);
        m3Body_EnableBullet(world, bullet, true);
        m3Body_SetLinearVelocity(world, bullet, (m3Vec3){-200.0f, 0.0f, 0.0f});
    }
    else
    {
        bullet = Bullet(world, &row, 0.0f);
    }
    m3BodyId plate =
        Body(world, m3_kinematicBody, (m3Vec3){flies ? -2.0f : -s_half - 0.04f, 0.0f, 0.0f});
    NewBoxShape(world, plate, &sd, (m3Vec3){0.01f, 1.0f, 1.0f});
    m3Body_SetLinearVelocity(world, plate, (m3Vec3){40.0f, 0.0f, 0.0f});
    for (int32_t i = 0; i < 4; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(m3Body_GetPosition(world, bullet).x > m3Body_GetPosition(world, plate).x,
          "the bullet stays in front of what struck it");
    m3DestroyWorld(world);
}

// The flag means nothing on a wall: it stops a fast ball all the same, bullet or not.
static void TestAWallWithTheFlagIsAWall(void)
{
    for (int32_t i = 0; i < 2; ++i)
    {
        m3WorldDef def = m3DefaultWorldDef();
        def.gravity = (m3Vec3){0.0f, 0.0f, 0.0f};
        m3World* world = NewWorld(&def);
        m3ShapeDef sd = m3DefaultShapeDef();
        m3BodyId wall = Body(world, m3_staticBody, (m3Vec3){0.0f, 0.0f, 0.0f});
        NewBoxShape(world, wall, &sd, (m3Vec3){0.02f, 2.0f, 2.0f});
        m3Body_EnableBullet(world, wall, true);
        m3BodyId ball = Body(world, m3_dynamicBody, (m3Vec3){-0.8f, 0.0f, 0.0f});
        const m3Sphere sphere = {{0.0f, 0.0f, 0.0f}, 0.05f};
        NewSphereShape(world, ball, &sd, &sphere);
        m3Body_EnableBullet(world, ball, i == 1);
        m3Body_SetLinearVelocity(world, ball, (m3Vec3){100.0f, 0.0f, 0.0f});
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
        CHECK(m3Body_GetPosition(world, ball).x < 0.0, "a wall with the flag stops a ball");
        m3DestroyWorld(world);
    }
}

int main(void)
{
    for (size_t i = 0; i < sizeof(s_rows) / sizeof(s_rows[0]); ++i)
    {
        Shoot(&s_rows[i]);
    }
    TestAPlateTurnsTheBulletAlong(false);
    TestAPlateTurnsTheBulletAlong(true);
    TestAHeldBodyIsMetWhereItEnds();
    TestABulletStaysInFront(false);
    TestABulletStaysInFront(true);
    TestAWallWithTheFlagIsAWall();
    if (s_failures == 0)
    {
        printf("test_bullets: all checks passed\n");
    }
    return s_failures == 0 ? 0 : 1;
}
