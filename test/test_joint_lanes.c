// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Eight joints solved at once (src/joint_lanes.h) against the same eight one by
// one, pass by pass and to the bit: balls and hinges with each of their limits,
// at random poses and speeds, on a shared static body, with axes that are aligned,
// opposite or free, and with bodies that cannot turn. And the order of a step's
// joints, which every body has to see by slot.

#include "helpers.h"
#include "joint_order.h"
#include "test_harness.h"
#include "world_internal.h"

#include <stdio.h>
#include <string.h>

enum
{
    BODIES = 2 * M3_LANES + 1,
    KINDS = 6
};

static float Random(uint64_t* state, float lo, float hi)
{
    *state ^= *state << 13;
    *state ^= *state >> 7;
    *state ^= *state << 17;
    return lo + (hi - lo) * (float)(*state >> 40) / 16777216.0f;
}

static m3Vec3 RandomVec3(uint64_t* rng, float reach)
{
    return (m3Vec3){Random(rng, -reach, reach), Random(rng, -reach, reach),
                    Random(rng, -reach, reach)};
}

static m3Quat RandomQuat(uint64_t* rng, float reach)
{
    m3Vec3 v = RandomVec3(rng, reach);
    return m3NormalizeQuat((m3Quat){v.x, v.y, v.z, 1.0f});
}

// What the eight joints of a round have in common.
typedef struct Round
{
    int32_t kind;   // its bits: a twist range or limits, a cone, a hinge
    bool aligned;   // both frames the same at first
    bool opposite;  // B's axis turned to the back
    bool stiff;     // some bodies cannot turn
    bool onStatic;  // some joints hang from the one static body
    bool still;     // the bodies rest, and nothing is stored
    bool far;       // the bodies are carried off
    float inertia;  // that some bodies' own is divided by
    float strength; // of the stored impulses
} Round;

static Round RandomRound(uint64_t* rng, int32_t r)
{
    bool still = r % 17 == 5;
    return (Round){.kind = r % KINDS,
                   .aligned = r % 5 == 1,
                   .opposite = r % 7 == 2,
                   .stiff = r % 11 == 3,
                   .onStatic = r % 2 == 0,
                   .still = still,
                   .far = r % 19 == 6,
                   .inertia = r % 3 == 1 ? 1.0e4f : 1.0f,
                   .strength = still         ? 0.0f
                               : r % 13 == 4 ? 1.0e6f
                                             : Random(rng, 0.0f, 5.0f)};
}

static m3JointId AddJoint(m3World* world, const Round* round, m3BodyId a, m3BodyId b, uint64_t* rng)
{
    m3Vec3 anchorA = RandomVec3(rng, 1.0f);
    m3Vec3 anchorB = RandomVec3(rng, 1.0f);
    m3Vec3 axis = {0.0f, 0.0f, 1.0f};
    float reach = Random(rng, 0.0f, 1.0f);
    if (round->kind >= 4)
    {
        m3RevoluteJointDef def = m3DefaultRevoluteJointDef();
        def.bodyIdA = a;
        def.bodyIdB = b;
        def.localAnchorA = anchorA;
        def.localAnchorB = anchorB;
        def.localAxisA = axis;
        def.localAxisB = axis;
        def.enableLimit = round->kind == 5;
        def.lowerAngle = -reach;
        def.upperAngle = 0.3f * reach;
        return NewRevoluteJoint(world, &def);
    }
    m3SphericalJointDef def = m3DefaultSphericalJointDef();
    def.bodyIdA = a;
    def.bodyIdB = b;
    def.localAnchorA = anchorA;
    def.localAnchorB = anchorB;
    def.localAxisA = axis;
    def.localAxisB = axis;
    def.enableLimit = (round->kind & 1) != 0;
    def.lowerTwist = -reach;
    def.upperTwist = 0.3f * reach;
    def.enableCone = (round->kind & 2) != 0;
    def.coneAngle = reach;
    return NewSphericalJoint(world, &def);
}

static m3World* BuildRound(const Round* round, uint64_t* rng)
{
    m3WorldDef wd = m3DefaultWorldDef();
    m3World* world = NewWorld(&wd);
    m3BodyDef bd = m3DefaultBodyDef();
    m3BodyId bodies[BODIES];
    bodies[0] = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    for (int32_t i = 1; i < BODIES; ++i)
    {
        bd.type = m3_dynamicBody;
        bd.position =
            (m3Pos3){(double)Random(rng, -2.0f, 2.0f), (double)i, (double)Random(rng, -2.0f, 2.0f)};
        bd.rotation = round->aligned ? m3MakeIdentityQuat() : RandomQuat(rng, 0.8f);
        if (round->opposite && i % 2 == 0)
        {
            bd.rotation = (m3Quat){1.0f, 0.0f, 0.0f, 0.0f};
        }
        bodies[i] = NewBody(world, &bd);
        NewBoxShape(world, bodies[i], &sd,
                    (m3Vec3){Random(rng, 0.1f, 0.6f), Random(rng, 0.1f, 0.6f), 0.3f});
        m3Mat3* inertia = &world->bodies.invInertiaLocal[bodies[i].index1 - 1];
        float scale = round->stiff && i % 4 != 0 ? 0.0f : (i % 3 == 0 ? round->inertia : 1.0f);
        *inertia = (m3Mat3){m3MulSV3(scale, inertia->cx), m3MulSV3(scale, inertia->cy),
                            m3MulSV3(scale, inertia->cz)};
    }
    for (int32_t k = 0; k < M3_LANES; ++k)
    {
        bool hangs = round->onStatic && k % 3 == 0;
        m3JointId joint =
            AddJoint(world, round, hangs ? bodies[0] : bodies[1 + 2 * k], bodies[2 + 2 * k], rng);
        int32_t slot = joint.index1 - 1;
        world->joints.jointImpulse[slot] = RandomVec3(rng, round->strength);
        world->joints.jointPerpImpulse[slot] = RandomVec3(rng, round->strength);
        world->joints.jointLimitImpulse[slot] =
            (m3Vec3){Random(rng, 0.0f, round->strength), Random(rng, 0.0f, round->strength),
                     Random(rng, 0.0f, round->strength)};
    }
    return world;
}

// Every body's inverse inertia in the world's axes, as the step works it out.
static const m3Mat3* Inertia(const m3World* world)
{
    static m3Mat3 inertia[1024];
    for (int32_t i = 0; i < world->bodies.bodyPool.maxIndex; ++i)
    {
        inertia[i] = m3WorldInvInertia(world, i);
    }
    return inertia;
}

// The bodies' speeds and how far they have moved, twice.
typedef struct Side
{
    m3Vec3 v[BODIES];
    m3Vec3 w[BODIES];
    m3JointConstraint joints[M3_LANES];
} Side;

static void Put(m3World* world, const Side* side)
{
    memcpy(world->bodies.linearVelocities, side->v, sizeof(side->v));
    memcpy(world->bodies.angularVelocities, side->w, sizeof(side->w));
}

static void Take(const m3World* world, Side* side)
{
    memcpy(side->v, world->bodies.linearVelocities, sizeof(side->v));
    memcpy(side->w, world->bodies.angularVelocities, sizeof(side->w));
}

M3_NODISCARD static bool SameBytes(const void* a, const void* b, size_t bytes)
{
    return memcmp(a, b, bytes) == 0;
}

M3_NODISCARD static bool SameBits(const Side* one, const Side* eight, const m3JointLanes* lanes)
{
    static Side unpacked;
    unpacked = *eight;
    m3UnpackJointLanes(lanes, unpacked.joints);
    bool same =
        SameBytes(one->v, eight->v, sizeof(one->v)) && SameBytes(one->w, eight->w, sizeof(one->w));
    for (int32_t k = 0; k < M3_LANES; ++k)
    {
        const m3JointConstraint* a = &one->joints[k];
        const m3JointConstraint* b = &unpacked.joints[k];
        same = same && SameBytes(&a->impulse, &b->impulse, sizeof(m3Vec3)) &&
               SameBytes(&a->perpImpulse, &b->perpImpulse, sizeof(m3Vec3)) &&
               SameBytes(&a->limitImpulse, &b->limitImpulse, sizeof(m3Vec3));
    }
    return same;
}

typedef struct Tally
{
    int32_t passes;
    int32_t wrong;
    int32_t alone; // lanes that took the one by one form
} Tally;

// One pass on both sides: a warm start, or a solve that pass describes.
static void RunPass(m3World* world, Side* one, Side* eight, m3JointLanes* lanes,
                    const m3Vec3* deltaPos, const m3Quat* deltaRot, const m3JointPass* pass,
                    Tally* tally)
{
    Put(world, one);
    for (int32_t k = 0; k < M3_LANES; ++k)
    {
        if (pass == NULL)
        {
            m3WarmStartJoint(world, &one->joints[k], deltaPos, deltaRot);
        }
        else
        {
            m3SolveJoint(world, &one->joints[k], deltaPos, deltaRot, pass);
        }
    }
    Take(world, one);
    Put(world, eight);
    if (pass == NULL)
    {
        m3WarmStartJointLanes(world, eight->joints, lanes, deltaPos, deltaRot);
    }
    else
    {
        m3SolveJointLanes(world, eight->joints, lanes, deltaPos, deltaRot, pass);
    }
    Take(world, eight);
    tally->passes += 1;
    tally->wrong += SameBits(one, eight, lanes) ? 0 : 1;
    for (uint32_t k = 0; k < M3_LANES; ++k)
    {
        tally->alone += (lanes->alone & (1u << k)) != 0 ? 1 : 0;
    }
}

// The bodies' speeds at first. One at rest may have a zero of either sign.
static void Launch(Side* side, const Round* round, uint64_t* rng)
{
    for (int32_t i = 0; i < BODIES; ++i)
    {
        float scale = i == 0 || round->still ? 0.0f : 1.0f;
        side->v[i] = m3MulSV3(scale, RandomVec3(rng, 5.0f));
        side->w[i] = m3MulSV3(scale, RandomVec3(rng, 5.0f));
    }
}

// Where the bodies are after a substep, from where the step began.
typedef struct Pose
{
    m3Vec3 moved[BODIES];
    m3Quat turned[BODIES];
} Pose;

static Pose FirstPose(void)
{
    Pose pose = {0};
    for (int32_t i = 0; i < BODIES; ++i)
    {
        pose.turned[i] = m3MakeIdentityQuat();
    }
    return pose;
}

static Pose RandomPose(const Round* round, uint64_t* rng)
{
    Pose pose = FirstPose();
    for (int32_t i = 1; i < BODIES; ++i)
    {
        pose.moved[i] = RandomVec3(rng, round->far ? 1.0e6f : 0.05f);
        pose.turned[i] = RandomQuat(rng, 0.1f);
    }
    return pose;
}

static void RunRoundOfEight(int32_t r, uint64_t* rng, Tally* tally)
{
    static Side one;
    static Side eight;
    static m3JointLanes lanes;
    static m3JointKept kept[M3_LANES];
    static const int32_t at[M3_LANES] = {0, 1, 2, 3, 4, 5, 6, 7};
    const float h = 1.0f / 240.0f;
    Round round = RandomRound(rng, r);
    m3World* world = BuildRound(&round, rng);
    Launch(&one, &round, rng);
    CHECK(m3PrepareJoints(world, one.joints, Inertia(world), h) == M3_LANES,
          "eight joints prepare");
    eight = one;
    CHECK(m3JointHasLanes(&eight.joints[0]), "their kind has a form of eight");
    m3PackJointLanes(&lanes, eight.joints, at);
    for (int32_t k = 0; k < M3_LANES; ++k)
    {
        one.joints[k].kept = &kept[k];
        kept[k].stands = false;
    }
    const m3JointPass push = {true, h, 1.0f / h};
    const m3JointPass relax = {false, h, 1.0f / h};
    Pose pose = FirstPose();
    for (int32_t s = 0; s < 4; ++s)
    {
        RunPass(world, &one, &eight, &lanes, pose.moved, pose.turned, NULL, tally);
        RunPass(world, &one, &eight, &lanes, pose.moved, pose.turned, &push, tally);
        // Every second pose is the first one again, so a lane that needs the one
        // by one form there takes turns with the eights.
        pose = s % 2 == 1 || round.still ? FirstPose() : RandomPose(&round, rng);
        RunPass(world, &one, &eight, &lanes, pose.moved, pose.turned, &relax, tally);
    }
    m3DestroyWorld(world);
}

static void TestEightAreAsOneByOne(void)
{
    uint64_t rng = 0x10A5ull;
    Tally tally = {0, 0, 0};
    int32_t rounds = 1200;
    for (int32_t r = 0; r < rounds; ++r)
    {
        RunRoundOfEight(r, &rng, &tally);
    }
    printf("%d passes of eight, %d lanes one by one\n", tally.passes, tally.alone);
    CHECK(tally.wrong == 0, "eight joints at once have the bits of one by one");
    CHECK(tally.alone > 0 && tally.alone < tally.passes * M3_LANES / 6,
          "few need the one by one form, and some do");
}

// --- The order of a step's joints -------------------------------------------------

// Chains that hang from one body, and one joint of another kind among them.
static m3World* BuildChains(int32_t chains, int32_t links)
{
    m3WorldDef wd = m3DefaultWorldDef();
    wd.jointCapacity = 512;
    m3World* world = NewWorld(&wd);
    m3BodyDef bd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    bd.type = m3_dynamicBody;
    for (int32_t c = 0; c < chains; ++c)
    {
        m3BodyId from = ground;
        for (int32_t k = 0; k < links; ++k)
        {
            bd.position = (m3Pos3){2.0 * (double)c, -(double)k, 0.0};
            m3BodyId body = NewBody(world, &bd);
            NewBoxShape(world, body, &sd, (m3Vec3){0.2f, 0.4f, 0.2f});
            if (c == 3 && k == 1)
            {
                m3WeldJointDef def = m3DefaultWeldJointDef();
                def.bodyIdA = from;
                def.bodyIdB = body;
                def.localAnchorB = (m3Vec3){0.0f, 1.0f, 0.0f};
                (void)NewWeldJoint(world, &def);
            }
            else
            {
                m3SphericalJointDef def = m3DefaultSphericalJointDef();
                def.bodyIdA = from;
                def.bodyIdB = body;
                def.localAnchorB = (m3Vec3){0.0f, 1.0f, 0.0f};
                (void)NewSphericalJoint(world, &def);
            }
            from = body;
        }
    }
    return world;
}

// How often a joint comes after one of a later slot that shares a dynamic body
// with it. last holds each body's last joint so far.
static int32_t LateBodies(const m3World* world, const m3JointConstraint* c, int32_t* last)
{
    const int32_t bodies[2] = {c->bodyA, c->bodyB};
    int32_t late = 0;
    for (int32_t side = 0; side < 2; ++side)
    {
        int32_t body = bodies[side];
        if (world->bodies.types[body] == (uint8_t)m3_dynamicBody)
        {
            late += last[body] < c->joint ? 0 : 1;
            last[body] = c->joint;
        }
    }
    return late;
}

// Every joint once, and each body's joints in the order of their slots.
static void CheckUnits(const m3World* world, const m3JointOrder* order,
                       const m3JointConstraint* joints, int32_t count)
{
    static int32_t last[1024];
    memset(last, -1, sizeof(last));
    int32_t seen = 0;
    int32_t late = 0;
    for (int32_t i = 0; i < order->starts[M3_JOINT_WAVES + 1]; ++i)
    {
        int32_t unit = order->units[i];
        const int32_t* at = unit < 0 ? order->lanes[~unit].at : &unit;
        for (int32_t k = 0; k < (unit < 0 ? M3_LANES : 1); ++k)
        {
            seen += 1;
            late += LateBodies(world, &joints[at[k]], last);
        }
    }
    CHECK(seen == count && late == 0, "each stands there once, after those before it");
}

// What the joints that are solved alone keep lies side by side after the eights,
// and all of it in the room of one m3JointKept a joint.
static void CheckRoom(const m3JointOrder* order, const m3JointConstraint* joints, int32_t count)
{
    int32_t alone = 0;
    int32_t astray = 0;
    for (int32_t i = 0; i < order->starts[M3_JOINT_WAVES + 1]; ++i)
    {
        int32_t unit = order->units[i];
        if (unit >= 0)
        {
            astray += joints[unit].kept == order->kept + alone ? 0 : 1;
            alone += 1;
        }
    }
    const char* begin = (const char*)order->lanes;
    CHECK(astray == 0 && (const char*)order->kept == (const char*)(order->lanes + order->laneCount),
          "each that is alone has room of its own");
    CHECK((const char*)(order->kept + alone) <= begin + (size_t)count * sizeof(m3JointKept),
          "and all of them fit");
}

static void CheckOrder(m3World* world, int32_t chains, int32_t links, bool eights)
{
    static m3JointConstraint joints[512];
    int32_t count = m3PrepareJoints(world, joints, Inertia(world), 1.0f / 240.0f);
    CHECK(count == chains * links, "every joint is prepared");
    m3StackReset(&world->scratch);
    m3JointOrder order;
    CHECK(m3OrderJoints(world, joints, count, &order), "and put in order");
    CHECK((order.laneCount > 0) == eights, "eights form where eight chains hang side by side");
    CheckUnits(world, &order, joints, count);
    if (count > 0)
    {
        CheckRoom(&order, joints, count);
    }
    m3DestroyWorld(world);
}

static void TestOrder(void)
{
    CheckOrder(BuildChains(20, 5), 20, 5, true);
    CheckOrder(BuildChains(9, 40), 9, 40, true); // past the last wave
    CheckOrder(BuildChains(1, 100), 1, 100, false);
    CheckOrder(BuildChains(0, 0), 0, 0, false);
}

int main(void)
{
    TestEightAreAsOneByOne();
    TestOrder();
    if (s_failures == 0)
    {
        printf("test_joint_lanes: all green\n");
        return 0;
    }
    return 1;
}
