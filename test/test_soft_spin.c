// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// A soft body under pressure does not spin up by itself: its edges and its
// pressure push against each other in every substep, and what turn comes of it
// is taken out again.

#include "helpers.h"
#include "test_harness.h"

#include "maul3d/shape.h"
#include "maul3d/softbody.h"

#include <math.h>
#include <stdio.h>

enum
{
    k_side = 5,
    k_count = k_side * k_side * k_side
};

typedef struct Block
{
    m3World* world;
    m3SoftBodyId id;
    m3Pos3 at[k_count];
    double speed; // of its particles about its middle, root mean square
} Block;

// A block under pressure, held at the first pins of three particles of its
// sides: their middle, then two at one height.
static void MakeLimitedBlock(Block* block, m3World* world, float pressure, float compliance,
                             int32_t pins, float maxDeviation)
{
    static const int32_t held[3] = {2 + 4 * k_side + 2 * k_side * k_side, 4 * k_side,
                                    4 + 4 * k_side};
    m3SoftBodyDef def = m3DefaultSoftBodyDef();
    def.position = (m3Pos3){0.0, 0.5, 0.0};
    def.countX = k_side;
    def.countY = k_side;
    def.countZ = k_side;
    def.spacing = 0.2f;
    def.pressure = pressure;
    def.compliance = compliance;
    def.maxDeviation = maxDeviation;
    *block = (Block){.world = world, .id = NewSoftBody(world, &def)};
    for (int32_t i = 0; i < pins; ++i)
    {
        int32_t particle = held[pins == 1 ? 0 : i + 1];
        CHECK(m3SoftBody_PinParticle(world, block->id, particle) == m3_success, "a pin holds");
    }
}

static void MakeBlock(Block* block, m3World* world, float pressure, float compliance, int32_t pins)
{
    MakeLimitedBlock(block, world, pressure, compliance, pins, 0.0f);
}

// A blast past one corner of a block, which turns it.
static void BlastTheCorner(m3World* world)
{
    m3ExplosionDef blast = m3DefaultExplosionDef();
    blast.position = (m3Pos3){-0.3, 0.9, 0.9};
    blast.radius = 0.6f;
    blast.impulsePerArea = 1000.0f;
    m3World_Explode(world, &blast);
}

static void Run(Block* block, int32_t steps)
{
    for (int32_t t = 0; t < steps; ++t)
    {
        CHECK(m3World_Step(block->world, 1.0f / 60.0f, 4) == m3_success, "the block steps");
        m3Pos3 ways[k_count];
        m3Pos3 mean = {0.0, 0.0, 0.0};
        for (int32_t i = 0; i < k_count; ++i)
        {
            m3Pos3 p = m3SoftBody_GetParticlePosition(block->world, block->id, i);
            m3Pos3 last = block->at[i];
            ways[i] = (m3Pos3){p.x - last.x, p.y - last.y, p.z - last.z};
            mean.x += ways[i].x / (double)k_count;
            mean.y += ways[i].y / (double)k_count;
            mean.z += ways[i].z / (double)k_count;
            block->at[i] = p;
        }
        double sum = 0.0;
        for (int32_t i = 0; i < k_count; ++i)
        {
            double x = ways[i].x - mean.x;
            double y = ways[i].y - mean.y;
            double z = ways[i].z - mean.z;
            sum += x * x + y * y + z * z;
        }
        block->speed = 60.0 * sqrt(sum / (double)k_count);
    }
}

static void TestAFreeBlockDoesNotTurn(void)
{
    // The last asks for more than its edges allow, so it rests between the two.
    static const float cases[][2] = {{1.05f, 0.0f},   {1.5f, 0.0f}, {1.5f, 1.0e-3f},
                                     {2.0f, 1.0e-3f}, {2.5f, 0.0f}, {3.0f, 0.0f}};
    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i)
    {
        m3WorldDef def = m3DefaultWorldDef();
        def.gravity = (m3Vec3){0.0f, 0.0f, 0.0f};
        Block block;
        MakeBlock(&block, NewWorld(&def), cases[i][0], cases[i][1], 0);
        Run(&block, 600);
        CHECK(block.speed < 0.02, "a block under pressure in an empty world lies still");
        m3DestroyWorld(block.world);
    }
}

// Hung from one particle it comes to rest under it. From two it swings about
// them like any other, no faster than its fall from their height makes it.
static void TestAHungBlockDoesNotTurn(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    Block block;
    MakeBlock(&block, NewWorld(&def), 1.5f, 1.0e-3f, 1);
    Run(&block, 900);
    CHECK(block.speed < 0.05, "a block hung from one particle comes to rest");
    m3DestroyWorld(block.world);

    MakeBlock(&block, NewWorld(&def), 1.5f, 1.0e-3f, 2);
    Run(&block, 600);
    double most = 0.0;
    for (int32_t t = 0; t < 300; ++t)
    {
        Run(&block, 1);
        most = fmax(most, block.speed);
    }
    CHECK(most > 0.3 && most < 1.5, "one hung from two swings and no more");
    m3DestroyWorld(block.world);
}

// The turn that is a body's own stays: one that a blast at its corner
// has turned goes on turning.
static void TestATurnOfItsOwnStays(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.gravity = (m3Vec3){0.0f, 0.0f, 0.0f};
    m3World* world = NewWorld(&def);
    Block block;
    MakeBlock(&block, world, 1.2f, 1.0e-3f, 0);
    Run(&block, 60);
    BlastTheCorner(world);
    Run(&block, 60);
    double early = block.speed;
    Run(&block, 300);
    CHECK(early > 0.1 && block.speed > 0.5 * early, "a block that was turned goes on turning");
    m3DestroyWorld(world);
}

// Its limit holds a block under pressure as it holds any other: each particle
// stays within maxDeviation of where it was made, under a blast at the corner
// that would turn it, with rigid edges and with ones that give way.
static void TestALimitHoldsAPressedBlock(void)
{
    static const float cases[][2] = {{1.2f, 1.0e-3f}, {1.5f, 1.0e-3f}, {1.2f, 0.0f}};
    for (size_t c = 0; c < sizeof(cases) / sizeof(cases[0]); ++c)
    {
        m3WorldDef def = m3DefaultWorldDef();
        def.gravity = (m3Vec3){0.0f, 0.0f, 0.0f};
        m3World* world = NewWorld(&def);
        Block block;
        MakeLimitedBlock(&block, world, cases[c][0], cases[c][1], 0, 0.1f);
        m3Pos3 made[k_count];
        for (int32_t i = 0; i < k_count; ++i)
        {
            made[i] = m3SoftBody_GetParticlePosition(world, block.id, i);
        }
        Run(&block, 60);
        BlastTheCorner(world);
        double farthest = 0.0;
        for (int32_t t = 0; t < 300; ++t)
        {
            Run(&block, 1);
            for (int32_t i = 0; i < k_count; ++i)
            {
                double x = block.at[i].x - made[i].x;
                double y = block.at[i].y - made[i].y;
                double z = block.at[i].z - made[i].z;
                farthest = fmax(farthest, sqrt(x * x + y * y + z * z));
            }
        }
        CHECK(farthest > 0.09, "the blast takes the block to its limit");
        CHECK(farthest < 0.1001, "no particle goes past the limit");
        m3DestroyWorld(world);
    }
}

// How far the farthest particle is from the middle of them.
static double FarthestOut(const Block* block)
{
    m3Pos3 at[k_count];
    m3Pos3 mean = {0.0, 0.0, 0.0};
    for (int32_t i = 0; i < k_count; ++i)
    {
        at[i] = m3SoftBody_GetParticlePosition(block->world, block->id, i);
        mean.x += at[i].x / (double)k_count;
        mean.y += at[i].y / (double)k_count;
        mean.z += at[i].z / (double)k_count;
    }
    double most = 0.0;
    for (int32_t i = 0; i < k_count; ++i)
    {
        double x = at[i].x - mean.x;
        double y = at[i].y - mean.y;
        double z = at[i].z - mean.z;
        most = fmax(most, sqrt(x * x + y * y + z * z));
    }
    return most;
}

// A blast that turns the block by more than a quarter of a turn in its one substep.
// The turn back is a straight one and could throw it out to 20 times its size.
static void TestAViolentTurnDoesNotThrowItOut(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.gravity = (m3Vec3){0.0f, 0.0f, 0.0f};
    m3World* world = NewWorld(&def);
    Block block;
    MakeBlock(&block, world, 1.2f, 1.0e-3f, 0);
    for (int32_t t = 0; t < 120; ++t)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 1);
    }
    double size = FarthestOut(&block);
    m3ExplosionDef blast = m3DefaultExplosionDef();
    blast.position = (m3Pos3){-0.32, 1.38, 0.88};
    blast.radius = 0.6f;
    blast.impulsePerArea = 10000.0f;
    m3World_Explode(world, &blast);
    double most = 0.0;
    for (int32_t t = 0; t < 30; ++t)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 1);
        most = fmax(most, FarthestOut(&block));
    }
    printf("a blast took the block to %.2f times its size\n", most / size);
    CHECK(most > 3.0 * size, "the blast is a violent one");
    CHECK(most < 5.0 * size, "the turn back does not throw the block out");
    m3DestroyWorld(world);
}

static void TestABlockRestsOnAFloor(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    m3World* world = NewWorld(&def);
    m3BodyDef bd = m3DefaultBodyDef();
    m3ShapeDef sd = m3DefaultShapeDef();
    m3Plane floor = {{0.0f, 1.0f, 0.0f}, 0.0f};
    NewPlaneShape(world, NewBody(world, &bd), &sd, &floor);
    Block block;
    MakeBlock(&block, world, 1.5f, 1.0e-3f, 0);
    Run(&block, 900);
    CHECK(block.speed < 0.1, "a block under pressure lies on a floor");
    m3DestroyWorld(world);
}

int main(void)
{
    TestAFreeBlockDoesNotTurn();
    TestAHungBlockDoesNotTurn();
    TestATurnOfItsOwnStays();
    TestALimitHoldsAPressedBlock();
    TestAViolentTurnDoesNotThrowItOut();
    TestABlockRestsOnAFloor();
    if (s_failures == 0)
    {
        printf("test_soft_spin: all checks passed\n");
        return 0;
    }
    return 1;
}
