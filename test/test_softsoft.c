// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The soft-vs-soft gate: two lattices refuse to share
// space, and a rope drapes over a cloth instead of falling through.

#include "helpers.h"
#include "test_harness.h"

#include "maul3d/shape.h"
#include "maul3d/softbody.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static m3World* PlaneWorld(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 16;
    def.shapeCapacity = 16;
    def.softBodyCapacity = 4;
    m3World* world = NewWorld(&def);
    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &gd);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3Plane fl = {{0.0f, 1.0f, 0.0f}, 0.0f};
    NewPlaneShape(world, ground, &sd, &fl);
    return world;
}

static double MinPairDistance(const m3World* world, m3SoftBodyId a, m3SoftBodyId b)
{
    int32_t na = m3SoftBody_GetParticleCount(world, a);
    int32_t nb = m3SoftBody_GetParticleCount(world, b);
    double best = 1.0e30;
    for (int32_t i = 0; i < na; ++i)
    {
        m3Pos3 pa = m3SoftBody_GetParticlePosition(world, a, i);
        for (int32_t j = 0; j < nb; ++j)
        {
            m3Pos3 pb = m3SoftBody_GetParticlePosition(world, b, j);
            double dx = pa.x - pb.x;
            double dy = pa.y - pb.y;
            double dz = pa.z - pb.z;
            double d = sqrt(dx * dx + dy * dy + dz * dz);
            if (d < best)
            {
                best = d;
            }
        }
    }
    return best;
}

static void TestJelliesRefuseToMerge(void)
{
    // One jelly dropped onto another: they stack, and no particle
    // pair ends closer than the contact target minus half the
    // smaller radius (the overlap law from the plan).
    m3World* world = PlaneWorld();
    m3SoftBodyDef sd = m3DefaultSoftBodyDef();
    sd.countX = 4;
    sd.countY = 4;
    sd.countZ = 4;
    sd.spacing = 0.3f;
    sd.radius = 0.12f;
    sd.position = (m3Pos3){0.0, 0.15, 0.0};
    m3SoftBodyId lower = NewSoftBody(world, &sd);
    // Dead-center drop from a modest height: an offset landing
    // SLIDES OFF sideways (correct physics, wrong premise for a
    // stacking proof).
    sd.position = (m3Pos3){0.0, 1.4, 0.0};
    m3SoftBodyId upper = NewSoftBody(world, &sd);
    CHECK(m3SoftBody_IsValid(world, lower) && m3SoftBody_IsValid(world, upper),
          "both jellies create");
    for (int32_t i = 0; i < 300; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    double gap = MinPairDistance(world, lower, upper);
    CHECK(gap > 0.24 - 0.06, "no particle pair interpenetrates past the law");
    // And the upper jelly actually RESTS on the lower one, well
    // above where it would sit had it fallen through to the plane.
    double lowY = 1.0e30;
    for (int32_t i = 0; i < m3SoftBody_GetParticleCount(world, upper); ++i)
    {
        double y = m3SoftBody_GetParticlePosition(world, upper, i).y;
        if (y < lowY)
        {
            lowY = y;
        }
    }
    // Resting ON the lower jelly means the upper one's floor sits
    // far above the ground plane's particle-radius shelf.
    // It lies there too, and was not thrown up.
    CHECK(lowY > 0.6 && lowY < 1.35, "the upper jelly stacks instead of merging or sliding off");
    m3DestroyWorld(world);
}

static void TestRopeDrapesOverCloth(void)
{
    // A cloth pinned at its four corners, a rope dropped across:
    // the rope must NOT fall through the sheet.
    m3World* world = PlaneWorld();
    m3SoftBodyDef cd = m3DefaultSoftBodyDef();
    cd.countX = 8;
    cd.countY = 1;
    cd.countZ = 8;
    cd.spacing = 0.25f;
    cd.radius = 0.1f;
    cd.position = (m3Pos3){0.0, 2.0, 0.0};
    m3SoftBodyId cloth = NewSoftBody(world, &cd);
    CHECK(m3SoftBody_PinParticle(world, cloth, 0) == m3_success &&
              m3SoftBody_PinParticle(world, cloth, 7) == m3_success &&
              m3SoftBody_PinParticle(world, cloth, 56) == m3_success &&
              m3SoftBody_PinParticle(world, cloth, 63) == m3_success,
          "the cloth's corners pin");

    m3SoftBodyDef rd = m3DefaultSoftBodyDef();
    rd.countX = 10;
    rd.countY = 1;
    rd.countZ = 1;
    rd.spacing = 0.22f;
    rd.radius = 0.09f;
    rd.position = (m3Pos3){-0.2, 3.0, 0.875};
    m3SoftBodyId rope = NewSoftBody(world, &rd);

    for (int32_t i = 0; i < 300; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    double ropeLow = 1.0e30;
    for (int32_t i = 0; i < m3SoftBody_GetParticleCount(world, rope); ++i)
    {
        double y = m3SoftBody_GetParticlePosition(world, rope, i).y;
        if (y < ropeLow)
        {
            ropeLow = y;
        }
    }
    CHECK(ropeLow > 1.2 && ropeLow < 2.1,
          "the rope drapes over the cloth instead of falling through");
    m3DestroyWorld(world);
}

static void TestRopeBridge(void)
{
    // The deep dive's showcase: a rope mat anchored between two pinned
    // cloths carries a dropped rigid ball. Soft-vs-soft contact,
    // soft-to-soft anchors, and rigid coupling in one scene.
    m3World* world = PlaneWorld();
    m3SoftBodyDef cd = m3DefaultSoftBodyDef();
    cd.countX = 5;
    cd.countY = 1;
    cd.countZ = 5;
    cd.spacing = 0.25f;
    cd.radius = 0.1f;
    cd.position = (m3Pos3){-2.2, 2.0, -0.5};
    m3SoftBodyId west = NewSoftBody(world, &cd);
    cd.position = (m3Pos3){1.2, 2.0, -0.5};
    m3SoftBodyId east = NewSoftBody(world, &cd);
    for (int32_t c = 0; c < 25; c += 4)
    {
        CHECK(m3SoftBody_PinParticle(world, west, c) == m3_success &&
                  m3SoftBody_PinParticle(world, east, c) == m3_success,
              "the cloths pin");
    }

    m3SoftBodyDef rd = m3DefaultSoftBodyDef();
    rd.countX = 9;
    rd.countY = 1;
    rd.countZ = 3;
    rd.spacing = 0.25f;
    rd.radius = 0.09f;
    rd.particleMass = 0.3f;
    rd.position = (m3Pos3){-1.1, 2.05, -0.25};
    m3SoftBodyId rope = NewSoftBody(world, &rd);
    // Tie the mat's three ropes to the two cloths.
    bool tied = true;
    for (int32_t row = 0; row < 3; ++row)
    {
        tied =
            tied &&
            m3SoftBody_AnchorToSoftBody(world, rope, 9 * row, west, 7 + 5 * row) == m3_success &&
            m3SoftBody_AnchorToSoftBody(world, rope, 9 * row + 8, east, 5 + 5 * row) == m3_success;
    }
    CHECK(tied, "the rope ties to both cloths");

    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){0.0, 3.2, 0.0};
    m3BodyId ball = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.density = 50.0f; // 1.2 kg
    m3Sphere s = {{0.0f, 0.0f, 0.0f}, 0.18f};
    NewSphereShape(world, ball, &sd, &s);

    for (int32_t i = 0; i < 360; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    m3Pos3 rests = m3Body_GetPosition(world, ball);
    m3Vec3 v = m3Body_GetLinearVelocity(world, ball);
    CHECK(rests.y > 0.6 && rests.y < 2.5 && fabs(rests.x) < 1.0 && fabs(rests.z) < 0.5,
          "the bridge carries the ball above the floor");
    CHECK(m3Length3(v) < 0.5f, "and does not throw it about");
    m3Pos3 r0 = m3SoftBody_GetParticlePosition(world, rope, 9);
    m3Pos3 r8 = m3SoftBody_GetParticlePosition(world, rope, 17);
    m3Pos3 w12 = m3SoftBody_GetParticlePosition(world, west, 12);
    m3Pos3 e10 = m3SoftBody_GetParticlePosition(world, east, 10);
    double dw = sqrt((r0.x - w12.x) * (r0.x - w12.x) + (r0.y - w12.y) * (r0.y - w12.y) +
                     (r0.z - w12.z) * (r0.z - w12.z));
    double de = sqrt((r8.x - e10.x) * (r8.x - e10.x) + (r8.y - e10.y) * (r8.y - e10.y) +
                     (r8.z - e10.z) * (r8.z - e10.z));
    CHECK(dw < 0.05 && de < 0.05, "the anchors hold the rope to both cloths");
    m3DestroyWorld(world);
}

// A pin one past either body's particles is refused while the table has
// room, and the world steps on without it.
static void TestSoftAnchorPastParticles(void)
{
    m3World* world = PlaneWorld();
    m3SoftBodyDef sd = m3DefaultSoftBodyDef();
    sd.position = (m3Pos3){-2.0, 2.0, 0.0};
    m3SoftBodyId west = NewSoftBody(world, &sd);
    sd.position = (m3Pos3){2.0, 2.0, 0.0};
    m3SoftBodyId east = NewSoftBody(world, &sd);
    int32_t count = m3SoftBody_GetParticleCount(world, east);
    CHECK_REFUSES(world,
                  CHECK(m3SoftBody_AnchorToSoftBody(world, west, 0, east, count) == m3_errorInvalid,
                        "a pin one past the partner's particles is m3_errorInvalid"),
                  "it counts one misuse");
    CHECK(m3World_Step(world, 1.0f / 60.0f, 4) == m3_success, "the world steps on");
    m3DestroyWorld(world);
}

// The soft-to-soft table holds M3_MAX_SOFTBODY_ANCHORS pins in the lower
// slot: one more is m3_errorLimit and counts no misuse, and a hostile pin
// is m3_errorInvalid and counts one.
static void TestSoftAnchorTableLimit(void)
{
    m3World* world = PlaneWorld();
    m3SoftBodyDef sd = m3DefaultSoftBodyDef();
    sd.countX = 8;
    sd.countY = 1;
    sd.countZ = 5;
    sd.position = (m3Pos3){-2.0, 2.0, 0.0};
    m3SoftBodyId west = NewSoftBody(world, &sd);
    sd.position = (m3Pos3){2.0, 2.0, 0.0};
    m3SoftBodyId east = NewSoftBody(world, &sd);
    for (int32_t a = 0; a < M3_MAX_SOFTBODY_ANCHORS; ++a)
    {
        CHECK_ACCEPTS(
            world,
            CHECK(m3SoftBody_AnchorToSoftBody(world, east, a, west, a) == m3_success, "a pin fits"),
            "a pin that fits counts no misuse");
    }
    uint64_t hash = m3World_Hash(world);
    CHECK_ACCEPTS(world,
                  CHECK(m3SoftBody_AnchorToSoftBody(world, west, 39, east, 39) == m3_errorLimit,
                        "a pin past the full table is m3_errorLimit"),
                  "a pin past the full table counts no misuse");
    CHECK(m3World_Hash(world) == hash, "the refused pin changes nothing");
    CHECK_REFUSES(world,
                  CHECK(m3SoftBody_AnchorToSoftBody(world, west, 0, west, 1) == m3_errorInvalid,
                        "a pin to the same lattice is m3_errorInvalid"),
                  "a pin to the same lattice counts one misuse");
    CHECK_REFUSES(world,
                  CHECK(m3SoftBody_AnchorToSoftBody(world, west, 40, east, 0) == m3_errorInvalid,
                        "an out-of-range particle is m3_errorInvalid"),
                  "an out-of-range particle counts one misuse");
    m3DestroyWorld(world);
}

// Three particles in a row. The second overlaps the first and pushes it on, and
// only there it reaches the third, which it has to push in the same substep.
static void TestAPushReachesTheThird(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.gravity = (m3Vec3){0.0f, 0.0f, 0.0f};
    def.softBodyCapacity = 3;
    m3World* world = NewWorld(&def);
    m3SoftBodyDef sd = m3DefaultSoftBodyDef();
    sd.countX = 1;
    sd.countY = 1;
    sd.countZ = 1;
    sd.radius = 0.05f;
    static const double at[3] = {0.0, -0.02, 0.12};
    m3SoftBodyId bodies[3];
    for (int32_t i = 0; i < 3; ++i)
    {
        sd.position = (m3Pos3){at[i], 0.0, 0.0};
        bodies[i] = NewSoftBody(world, &sd);
    }
    (void)m3World_Step(world, 1.0f / 60.0f, 1);
    double third = m3SoftBody_GetParticlePosition(world, bodies[2], 0).x;
    CHECK(third > at[2] + 0.005, "the third is pushed in the same substep");
    m3DestroyWorld(world);
}

int main(void)
{
    TestJelliesRefuseToMerge();
    TestRopeDrapesOverCloth();
    TestRopeBridge();
    TestSoftAnchorTableLimit();
    TestSoftAnchorPastParticles();
    TestAPushReachesTheThird();
    if (s_failures == 0)
    {
        printf("test_softsoft: all green\n");
        return 0;
    }
    printf("test_softsoft: %d failure(s)\n", s_failures);
    return 1;
}
