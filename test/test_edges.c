// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Balls, capsules and rods against the edges and corners of boxes, voxels
// and meshes: a fast one is stopped by the true edge, a slow one rests on it.
// "test_edges fast" runs the fast capsules at a plate's edge, a test of its
// own so each stays fast under the sanitizers.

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

// Ground a fast body meets off center.
typedef enum SideGround
{
    SIDE_BOX,
    SIDE_VOXELS,
    SIDE_MESH,
    SIDE_GROUNDS,
} SideGround;

// A solid that spans lo to hi, in whole cells of 25 cm when it is voxels.
static void AddSolid(m3World* world, SideGround ground, m3Vec3 lo, m3Vec3 hi)
{
    m3BodyDef bd = m3DefaultBodyDef();
    m3ShapeDef sd = m3DefaultShapeDef();
    if (ground == SIDE_VOXELS)
    {
        static uint8_t cells[4096];
        for (int32_t i = 0; i < 4096; ++i)
        {
            m3Vec3 at = {0.25f * (float)(i % 16), 0.25f * (float)(i / 16 % 16),
                         0.25f * (float)(i / 256)};
            cells[i] = at.x < hi.x - lo.x && at.y < hi.y - lo.y && at.z < hi.z - lo.z ? 1 : 0;
        }
        bd.position = (m3Pos3){(double)lo.x, (double)lo.y, (double)lo.z};
        NewVoxelChunkShape(world, NewBody(world, &bd), &sd, cells, NULL, 0.25f);
        return;
    }
    m3BodyId body = NewBody(world, &bd);
    if (ground == SIDE_BOX)
    {
        sd.localPosition = m3MulSV3(0.5f, m3Add3(lo, hi));
        NewBoxShape(world, body, &sd, m3MulSV3(0.5f, m3Sub3(hi, lo)));
        return;
    }
    m3Vec3 corners[8];
    for (int32_t i = 0; i < 8; ++i)
    {
        corners[i] = (m3Vec3){(i & 1) != 0 ? hi.x : lo.x, (i & 2) != 0 ? hi.y : lo.y,
                              (i & 4) != 0 ? hi.z : lo.z};
    }
    static const uint16_t faces[36] = {0, 4, 6, 0, 6, 2, 1, 3, 7, 1, 7, 5, 0, 1, 5, 0, 5, 4,
                                       2, 6, 7, 2, 7, 3, 0, 2, 3, 0, 3, 1, 4, 5, 7, 4, 7, 6};
    NewMeshShape(world, body, &sd, corners, 8, faces, 12);
}

// A ball of 50 cm at 100 m/s that meets a post, a rail or a kerb 30 cm off
// its middle bounces off it: its middle passes in front of one of the
// solid's faces, and it still hits the solid.
static void TestFastBallMeetsAPost(void)
{
    static const m3Vec3 solids[3][2] = {
        {{5.0f, -2.0f, 0.3f}, {5.25f, 2.0f, 0.55f}},   // a post beside it
        {{5.0f, 0.3f, -2.0f}, {5.25f, 0.55f, 2.0f}},   // a rail above it
        {{5.0f, -0.55f, -2.0f}, {5.25f, -0.3f, 2.0f}}, // a kerb below it
    };
    for (int32_t i = 0; i < 3 * SIDE_GROUNDS; ++i)
    {
        m3WorldDef def = m3DefaultWorldDef();
        def.gravity = (m3Vec3){0.0f, 0.0f, 0.0f};
        m3World* world = NewWorld(&def);
        AddSolid(world, (SideGround)(i % SIDE_GROUNDS), solids[i / SIDE_GROUNDS][0],
                 solids[i / SIDE_GROUNDS][1]);
        m3BodyDef bd = m3DefaultBodyDef();
        bd.type = m3_dynamicBody;
        bd.position = (m3Pos3){0.8, 0.0, 0.0};
        bd.linearVelocity = (m3Vec3){100.0f, 0.0f, 0.0f};
        m3BodyId ball = NewBody(world, &bd);
        m3ShapeDef sd = m3DefaultShapeDef();
        m3Sphere sphere = {{0.0f, 0.0f, 0.0f}, 0.5f};
        NewSphereShape(world, ball, &sd, &sphere);
        for (int32_t k = 0; k < 10; ++k)
        {
            (void)m3World_Step(world, 1.0f / 60.0f, 4);
        }
        CHECK(m3Body_GetLinearVelocity(world, ball).x < 90.0f, "the ball hits what is in its way");
        m3DestroyWorld(world);
    }
}

// A rod of 2 m that turns at 30 rad/s half a meter from a wall: its middle
// stays where it is and its end does not swing through the wall.
static void TestTurningRodStopsAtAWall(void)
{
    for (int32_t ground = 0; ground < SIDE_GROUNDS; ++ground)
    {
        m3WorldDef def = m3DefaultWorldDef();
        def.gravity = (m3Vec3){0.0f, 0.0f, 0.0f};
        m3World* world = NewWorld(&def);
        AddSolid(world, (SideGround)ground, (m3Vec3){-2.0f, -2.0f, 0.5f},
                 (m3Vec3){2.0f, 2.0f, 0.75f});
        m3BodyDef bd = m3DefaultBodyDef();
        bd.type = m3_dynamicBody;
        bd.rotation = (m3Quat){0.0f, -sinf(0.2f), 0.0f, cosf(0.2f)};
        bd.angularVelocity = (m3Vec3){0.0f, -30.0f, 0.0f};
        m3BodyId rod = NewBody(world, &bd);
        m3ShapeDef sd = m3DefaultShapeDef();
        m3Capsule capsule = {{-1.0f, 0.0f, 0.0f}, {1.0f, 0.0f, 0.0f}, 0.05f};
        NewCapsuleShape(world, rod, &sd, &capsule);
        double deepest = 0.0;
        for (int32_t k = 0; k < 30; ++k)
        {
            (void)m3World_Step(world, 1.0f / 60.0f, 4);
            m3Vec3 end = m3RotateVec3(m3Body_GetRotation(world, rod), (m3Vec3){1.0f, 0.0f, 0.0f});
            double z = m3Body_GetPosition(world, rod).z;
            deepest = fmax(deepest, z + fabs((double)end.z) + 0.05 - 0.5);
        }
        CHECK(deepest < 0.05, "the rod's end stays out of the wall");
        m3DestroyWorld(world);
    }
}

// Asks a body at rest that touches one solid for its contact: whether it
// points along n, and how deep its deepest point lies.
static bool ContactAlong(const m3World* world, m3BodyId body, m3Vec3 n, float depth)
{
    m3ContactData contacts[4];
    int32_t count = m3Body_GetContactData(world, body, contacts, 4);
    bool along = false;
    float deepest = 1.0f;
    for (int32_t i = 0; i < count; ++i)
    {
        along = along || fabsf(m3Dot3(contacts[i].normal, n)) > 0.99f;
        for (int32_t k = 0; k < contacts[i].pointCount; ++k)
        {
            deepest = fminf(deepest, contacts[i].separations[k]);
        }
    }
    return along && fabsf(deepest + depth) < 0.001f;
}

// A capsule that touches a cube's edge or corner with its end, from any
// side and with its other end pointing any way out: the contact runs along
// the line between the two nearest points, as deep as they are.
static void TestCapsuleEndMeetsEdgesAndCorners(void)
{
    const float radius = 0.3f;
    const float depth = 0.005f;
    for (int32_t ground = 0; ground < SIDE_GROUNDS; ++ground)
    {
        int32_t wrong = 0;
        for (int32_t i = 0; i < 90; ++i)
        {
            // The nearest point is on an edge in every other scene, else in
            // a corner. n points out between the faces that meet there.
            float along = i % 2 == 0 ? 0.0f : 0.3f + 0.2f * (float)(i % 3);
            m3Vec3 n = m3Normalize3(
                (m3Vec3){0.3f + 0.2f * (float)(i % 5), 0.3f + 0.25f * (float)(i / 5 % 3), along});
            m3Vec3 at = {0.5f, 0.5f, i % 2 == 0 ? 0.1f : 0.5f};
            m3Vec3 side = m3Normalize3(m3Cross3(n, (m3Vec3){0.0f, 0.0f, 1.0f}));
            m3Vec3 up = m3Cross3(side, n);
            float turn = 0.35f * (float)i;
            m3Vec3 away = m3Add3(m3MulSV3(cosf(turn), side), m3MulSV3(sinf(turn), up));
            away = m3Normalize3(m3Add3(away, m3MulSV3(0.05f + 0.1f * (float)(i % 4), n)));

            m3WorldDef def = m3DefaultWorldDef();
            def.gravity = (m3Vec3){0.0f, 0.0f, 0.0f};
            m3World* world = NewWorld(&def);
            AddSolid(world, (SideGround)ground, (m3Vec3){-0.5f, -0.5f, -0.5f},
                     (m3Vec3){0.5f, 0.5f, 0.5f});
            m3Vec3 end = m3Add3(at, m3MulSV3(radius - depth, n));
            m3BodyDef bd = m3DefaultBodyDef();
            bd.type = m3_dynamicBody;
            bd.position = (m3Pos3){(double)end.x, (double)end.y, (double)end.z};
            m3BodyId body = NewBody(world, &bd);
            m3ShapeDef sd = m3DefaultShapeDef();
            m3Capsule capsule = {{0.0f, 0.0f, 0.0f}, m3MulSV3(1.2f, away), radius};
            NewCapsuleShape(world, body, &sd, &capsule);
            (void)m3World_Step(world, 1.0f / 6000.0f, 1);
            wrong += ContactAlong(world, body, n, depth) ? 0 : 1;
            m3DestroyWorld(world);
        }
        CHECK(wrong == 0, "a capsule's end touches an edge or a corner where they meet");
    }
}

// A capsule laid across a beam of 25 cm stays on it, a little off its
// middle and a little askew too.
static void TestCapsuleLiesAcrossABeam(void)
{
    for (int32_t ground = 0; ground < SIDE_GROUNDS; ++ground)
    {
        int32_t fell = 0;
        for (int32_t i = 0; i < 24; ++i)
        {
            m3World* world = MakeWorld();
            AddSolid(world, (SideGround)ground, (m3Vec3){-0.125f, 0.0f, -1.0f},
                     (m3Vec3){0.125f, 0.75f, 1.0f});
            float half = 0.25f + 0.1f * (float)(i % 6);
            float radius = 0.06f + 0.06f * (float)(i % 4);
            float yaw = 0.06f * (float)(i % 5 - 2);
            m3BodyDef bd = m3DefaultBodyDef();
            bd.type = m3_dynamicBody;
            bd.position = (m3Pos3){0.012 * (double)(i % 7 - 3), 0.76 + (double)radius, 0.0};
            m3BodyId body = NewBody(world, &bd);
            m3ShapeDef sd = m3DefaultShapeDef();
            m3Vec3 end = {half * cosf(yaw), 0.0f, half * sinf(yaw)};
            m3Capsule capsule = {m3Neg3(end), end, radius};
            NewCapsuleShape(world, body, &sd, &capsule);
            StepN(world, 360);
            fell += m3Body_GetPosition(world, body).y < 0.75 ? 1 : 0;
            m3DestroyWorld(world);
        }
        CHECK(fell == 0, "a capsule laid across a beam stays on it");
    }
}

// A capsule at 60 m/s whose middle passes just beside a plate's edge hits
// the plate, however it is tilted and wherever its steps end.
static void TestFastCapsuleMeetsAPlatesEdge(void)
{
    for (int32_t ground = 0; ground < SIDE_GROUNDS; ++ground)
    {
        int32_t missed = 0;
        for (int32_t i = 0; i < 160; ++i)
        {
            m3WorldDef def = m3DefaultWorldDef();
            def.gravity = (m3Vec3){0.0f, 0.0f, 0.0f};
            m3World* world = NewWorld(&def);
            AddSolid(world, (SideGround)ground, (m3Vec3){-1.0f, -1.0f, 0.0f},
                     (m3Vec3){1.0f, 1.0f, 0.25f});
            float tilt = 0.39f * (float)(i % 8);
            float yaw = 1.2f + 0.17f * (float)(i % 5);
            m3BodyDef bd = m3DefaultBodyDef();
            bd.type = m3_dynamicBody;
            bd.position =
                (m3Pos3){1.0 + 0.02 * (double)(i / 40), 0.2, 1.6 + 0.12 * (double)(i % 9)};
            bd.linearVelocity = (m3Vec3){0.0f, 0.0f, -60.0f};
            m3BodyId body = NewBody(world, &bd);
            m3ShapeDef sd = m3DefaultShapeDef();
            m3Vec3 end = {0.5f * cosf(tilt) * cosf(yaw), 0.5f * cosf(tilt) * sinf(yaw),
                          0.5f * sinf(tilt)};
            m3Capsule capsule = {m3Neg3(end), end, 0.45f};
            NewCapsuleShape(world, body, &sd, &capsule);
            for (int32_t k = 0; k < 12; ++k)
            {
                (void)m3World_Step(world, 1.0f / 60.0f, 4);
            }
            missed += m3Body_GetLinearVelocity(world, body).z < -59.0f ? 1 : 0;
            m3DestroyWorld(world);
        }
        CHECK(missed == 0, "a fast capsule hits the edge in its way");
    }
}

// Puts a capsule from end to end at rest and counts the points of its
// contact that lie on the solid that spans lo to hi, a centimeter around.
static int32_t PointsOn(m3World* world, m3Vec3 end1, m3Vec3 end2, float radius, m3Vec3 lo,
                        m3Vec3 hi)
{
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    m3BodyId body = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3Capsule capsule = {end1, end2, radius};
    NewCapsuleShape(world, body, &sd, &capsule);
    (void)m3World_Step(world, 1.0f / 6000.0f, 1);
    m3ContactData contact;
    int32_t on = 0;
    if (m3Body_GetContactData(world, body, &contact, 1) == 1)
    {
        for (int32_t k = 0; k < contact.pointCount; ++k)
        {
            m3Pos3 p = contact.points[k];
            on += p.x > (double)lo.x - 0.01 && p.x < (double)hi.x + 0.01 &&
                          p.y > (double)lo.y - 0.01 && p.y < (double)hi.y + 0.01 &&
                          p.z > (double)lo.z - 0.01 && p.z < (double)hi.z + 0.01
                      ? 1
                      : 0;
        }
    }
    m3DestroyWorld(world);
    return on;
}

// A capsule that lies along an edge, a little beside it and a little askew,
// has two points on it: on top of it with its axis 10 mm outside, and at 45
// degrees to both faces. So has one that lies on voxels beside the seam of
// two of their boxes.
static void TestCapsuleAlongAnEdgeHasTwoPoints(void)
{
    const float radius = 0.3f;
    const m3Vec3 lo = {-0.5f, -0.5f, -0.5f};
    const m3Vec3 hi = {0.5f, 0.5f, 0.5f};
    m3WorldDef def = m3DefaultWorldDef();
    def.gravity = (m3Vec3){0.0f, 0.0f, 0.0f};
    for (int32_t i = 0; i < 8; ++i)
    {
        float half = (i & 1) != 0 ? 0.4f : 0.8f;
        float askew = (i & 2) != 0 ? 0.0005f : 0.0f;
        SideGround ground = (i & 4) != 0 ? SIDE_VOXELS : SIDE_BOX;
        m3World* world = NewWorld(&def);
        AddSolid(world, ground, lo, hi);
        float x = 0.51f;
        float y = 0.5f + radius - 0.005f;
        CHECK(PointsOn(world, (m3Vec3){x - askew, y, -half}, (m3Vec3){x + askew, y, half}, radius,
                       lo, hi) == 2,
              "a capsule just outside an edge lies on it with two points");
        world = NewWorld(&def);
        AddSolid(world, ground, lo, hi);
        float d = 0.5f + sqrtf(0.5f) * (radius - 0.005f);
        CHECK(PointsOn(world, (m3Vec3){d - askew, d + askew, -half},
                       (m3Vec3){d + askew, d - askew, half}, radius, lo, hi) == 2,
              "and so does one at an angle to both faces");
    }
    for (int32_t i = 0; i < 12; ++i)
    {
        // Two strips side by side, 1 m wide, one 2 m long and one 1 m.
        static uint8_t cells[4096];
        for (int32_t c = 0; c < 4096; ++c)
        {
            int32_t x = c % 16;
            int32_t z = c / 256;
            bool first = (i & 1) != 0 ? x >= 4 : x < 4;
            cells[c] = c / 16 % 16 < 1 && x < 8 && z < (first ? 8 : 4) ? 1 : 0;
        }
        m3World* world = NewWorld(&def);
        m3BodyDef bd = m3DefaultBodyDef();
        m3ShapeDef sd = m3DefaultShapeDef();
        NewVoxelChunkShape(world, NewBody(world, &bd), &sd, cells, NULL, 0.25f);
        float x = 1.0f + ((i & 1) != 0 ? -0.004f : 0.004f) * (float)(i / 2);
        float y = 0.25f + radius - 0.005f;
        CHECK(PointsOn(world, (m3Vec3){x, y, 0.2f}, (m3Vec3){x + 0.0005f, y, 0.8f}, radius,
                       (m3Vec3){0.0f, 0.0f, 0.0f}, (m3Vec3){2.0f, 0.25f, 2.0f}) == 2,
              "a capsule on level voxels has two points beside a seam");
    }
}

int main(int argc, char** argv)
{
    if (argc > 1 && strcmp(argv[1], "fast") == 0)
    {
        TestFastCapsuleMeetsAPlatesEdge();
    }
    else
    {
        TestFastBallMeetsAPost();
        TestTurningRodStopsAtAWall();
        TestCapsuleEndMeetsEdgesAndCorners();
        TestCapsuleLiesAcrossABeam();
        TestCapsuleAlongAnEdgeHasTwoPoints();
    }
    if (s_failures == 0)
    {
        printf("test_edges: all checks passed\n");
    }
    return s_failures == 0 ? 0 : 1;
}
