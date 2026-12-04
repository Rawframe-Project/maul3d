// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The generic joint's soft limits: what their setter takes and refuses, a
// slider and a twist that pass their bound and come back to it where a
// rigid limit stops them dead, a rigid limit set back that steps as one
// never softened, a def and its setter that build the same joint, and
// rollback and replay through a soft limit. Restore takes a soft limit
// only in a form the calls make: one value past its bound is refused.

#include "helpers.h"
#include "state_prefix.h"
#include "test_harness.h"
#include "world_internal.h"
#include "world_state.h"

#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum
{
    TAPE_BYTES = 1 << 16,
    AXIS_SLIDE = 2, // the linear axis along the joint frame's z
    AXIS_TWIST = 5  // the angular axis about it
};

#define F(field) offsetof(m3World, field)

static const float kBound = 0.25f; // meters or radians either side

typedef struct Rig
{
    m3World* world;
    m3BodyId crate;
    m3JointId joint;
} Rig;

static m3World* QuietWorld(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.gravity = (m3Vec3){0.0f, 0.0f, 0.0f};
    return NewWorld(&def);
}

// A crate held to a static post by a generic joint whose only moving axis
// is axis (slide or twist), limited to +-kBound, the other five locked.
static m3GenericJointDef RigDef(int32_t axis)
{
    m3GenericJointDef jd = m3DefaultGenericJointDef();
    if (axis < 3)
    {
        jd.linearModes[axis] = m3_axisLimited;
        jd.linearLower[axis] = -kBound;
        jd.linearUpper[axis] = kBound;
    }
    else
    {
        jd.angularModes[axis - 3] = m3_axisLimited;
        jd.angularLower[axis - 3] = -kBound;
        jd.angularUpper[axis - 3] = kBound;
    }
    return jd;
}

static Rig BuildRig(m3World* world, int32_t axis, const m3GenericJointDef* given)
{
    Rig rig = {world, m3_nullBodyId, m3_nullJointId};
    m3BodyDef bd = m3DefaultBodyDef();
    m3BodyId post = NewBody(world, &bd);
    bd.type = m3_dynamicBody;
    rig.crate = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    (void)NewBoxShape(world, rig.crate, &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
    m3GenericJointDef jd = given != NULL ? *given : RigDef(axis);
    jd.bodyIdA = post;
    jd.bodyIdB = rig.crate;
    rig.joint = NewJoint(world, &jd);
    return rig;
}

static void StepFor(m3World* world, int32_t steps)
{
    for (int32_t i = 0; i < steps; ++i)
    {
        CHECK(m3World_Step(world, 1.0f / 60.0f, 4) == m3_success, "the world steps");
    }
}

static uint64_t Misuse(const m3World* world)
{
    return m3World_GetCounters(world).misuseCount;
}

static void TestSetterTakesAndRefuses(void)
{
    m3World* world = QuietWorld();
    Rig rig = BuildRig(world, AXIS_SLIDE, NULL);
    m3JointId joint = rig.joint;
    CHECK(m3GenericJoint_GetLimitHertz(world, joint, AXIS_SLIDE) == 0.0f &&
              m3GenericJoint_GetLimitDampingRatio(world, joint, AXIS_SLIDE) == 0.0f,
          "a new joint's limits are rigid");
    uint64_t before = Misuse(world);
    m3GenericJoint_SetLimitSoftness(world, joint, AXIS_SLIDE, 4.0f, 0.7f);
    CHECK(m3GenericJoint_GetLimitHertz(world, joint, AXIS_SLIDE) == 4.0f &&
              m3GenericJoint_GetLimitDampingRatio(world, joint, AXIS_SLIDE) == 0.7f &&
              Misuse(world) == before,
          "a limited axis takes a soft limit");
    m3GenericJoint_SetLimitSoftness(world, joint, AXIS_SLIDE, -1.0f, 0.7f);
    m3GenericJoint_SetLimitSoftness(world, joint, AXIS_SLIDE, 2.0e5f, 0.7f);
    m3GenericJoint_SetLimitSoftness(world, joint, AXIS_SLIDE, NAN, 0.7f);
    m3GenericJoint_SetLimitSoftness(world, joint, AXIS_SLIDE, 4.0f, 2.0e4f);
    m3GenericJoint_SetLimitSoftness(world, joint, AXIS_SLIDE, 0.0f, 0.7f);
    m3GenericJoint_SetLimitSoftness(world, joint, 0, 4.0f, 0.7f);
    m3GenericJoint_SetLimitSoftness(world, joint, 6, 4.0f, 0.7f);
    m3GenericJoint_SetLimitSoftness(world, joint, -1, 4.0f, 0.7f);
    CHECK(Misuse(world) == before + 8 &&
              m3GenericJoint_GetLimitHertz(world, joint, AXIS_SLIDE) == 4.0f &&
              m3GenericJoint_GetLimitHertz(world, joint, 0) == 0.0f,
          "values past their domain, a damping ratio without a frequency, a locked axis and an "
          "axis past 5 are each refused and change nothing");
    m3GenericJoint_SetLimitSoftness(world, joint, AXIS_SLIDE, 0.0f, 0.0f);
    CHECK(m3GenericJoint_GetLimitHertz(world, joint, AXIS_SLIDE) == 0.0f &&
              Misuse(world) == before + 8,
          "a zero frequency makes the limit rigid again");
    m3GenericJoint_SetLimitSoftness(world, joint, 0, 0.0f, 0.0f);
    m3GenericJoint_SetLimitSoftness(world, joint, AXIS_TWIST, 0.0f, 0.0f);
    CHECK(Misuse(world) == before + 10,
          "a rigid limit on an axis that is not limited is refused like any other value");
    CHECK(m3GenericJoint_GetLimitHertz(world, joint, 6) == 0.0f && Misuse(world) == before + 11,
          "a read of an axis past 5 counts one misuse");
    m3RevoluteJointDef hinge = m3DefaultRevoluteJointDef();
    hinge.bodyIdA = m3Joint_GetBodyA(world, joint);
    hinge.bodyIdB = rig.crate;
    m3JointId other = NewJoint(world, &hinge);
    m3GenericJoint_SetLimitSoftness(world, other, AXIS_SLIDE, 4.0f, 0.7f);
    CHECK(m3GenericJoint_GetLimitDampingRatio(world, other, AXIS_SLIDE) == 0.0f &&
              Misuse(world) == before + 13,
          "another type of joint refuses the set and the read");
    m3GenericJoint_SetLimitSoftness(NULL, joint, AXIS_SLIDE, 4.0f, 0.7f);
    CHECK(m3GenericJoint_GetLimitHertz(NULL, joint, AXIS_SLIDE) == 0.0f,
          "a null world reads nothing");
    m3GenericJointDef free = RigDef(AXIS_SLIDE);
    free.linearModes[AXIS_SLIDE] = m3_axisFree;
    free.linearLimitHertz[AXIS_SLIDE] = 4.0f;
    m3JointId refused = m3_nullJointId;
    free.bodyIdA = m3Joint_GetBodyA(world, joint);
    free.bodyIdB = rig.crate;
    CHECK(m3CreateGenericJoint(world, &free, &refused) == m3_errorInvalid,
          "a def with a soft limit on a free axis is refused");
    m3DestroyWorld(world);
}

// The rig's coordinate on its axis: the crate's offset along z, or its
// turn about z.
static float Coordinate(const Rig* rig, int32_t axis)
{
    m3Transform xf = m3Body_GetTransform(rig->world, rig->crate);
    if (axis < 3)
    {
        return (float)xf.p.z;
    }
    return 2.0f * atan2f(xf.q.z, xf.q.w);
}

// The crate driven at the upper bound: the rigid limit stops it there, the
// soft limit lets it pass and brings it back.
static void TestSoftLimitsGiveAndReturn(void)
{
    for (int32_t pass = 0; pass < 2; ++pass)
    {
        int32_t axis = pass == 0 ? AXIS_SLIDE : AXIS_TWIST;
        m3World* rigidWorld = QuietWorld();
        m3World* softWorld = QuietWorld();
        Rig rigid = BuildRig(rigidWorld, axis, NULL);
        Rig soft = BuildRig(softWorld, axis, NULL);
        uint64_t misuse = Misuse(softWorld);
        m3GenericJoint_SetLimitSoftness(softWorld, soft.joint, axis, 2.0f, 1.0f);
        CHECK(Misuse(softWorld) == misuse &&
                  m3GenericJoint_GetLimitHertz(softWorld, soft.joint, axis) == 2.0f,
              "the limited axis takes its soft limit");
        if (axis < 3)
        {
            m3Body_SetLinearVelocity(rigidWorld, rigid.crate, (m3Vec3){0.0f, 0.0f, 3.0f});
            m3Body_SetLinearVelocity(softWorld, soft.crate, (m3Vec3){0.0f, 0.0f, 3.0f});
        }
        else
        {
            m3Body_SetAngularVelocity(rigidWorld, rigid.crate, (m3Vec3){0.0f, 0.0f, 3.0f});
            m3Body_SetAngularVelocity(softWorld, soft.crate, (m3Vec3){0.0f, 0.0f, 3.0f});
        }
        float rigidMost = -1.0f;
        float softMost = -1.0f;
        for (int32_t step = 0; step < 180; ++step)
        {
            StepFor(rigidWorld, 1);
            StepFor(softWorld, 1);
            rigidMost = fmaxf(rigidMost, Coordinate(&rigid, axis));
            softMost = fmaxf(softMost, Coordinate(&soft, axis));
        }
        float rest = Coordinate(&soft, axis);
        printf("  axis %d: rigid reaches %.4f, soft %.4f, soft rests at %.4f\n", axis,
               (double)rigidMost, (double)softMost, (double)rest);
        CHECK(rigidMost < kBound + 0.02f, "a rigid limit stops the axis at its bound");
        CHECK(softMost > kBound + 0.05f, "a soft limit lets it pass its bound");
        CHECK(rest < kBound + 0.01f && rest > -kBound - 0.01f,
              "and brings it back within its range");
        m3DestroyWorld(softWorld);
        m3DestroyWorld(rigidWorld);
    }
}

static void TestTwins(void)
{
    m3World* plain = QuietWorld();
    m3World* reset = QuietWorld();
    Rig a = BuildRig(plain, AXIS_SLIDE, NULL);
    Rig b = BuildRig(reset, AXIS_SLIDE, NULL);
    m3GenericJoint_SetLimitSoftness(reset, b.joint, AXIS_SLIDE, 5.0f, 0.5f);
    m3GenericJoint_SetLimitSoftness(reset, b.joint, AXIS_SLIDE, 0.0f, 0.0f);
    m3Body_SetLinearVelocity(plain, a.crate, (m3Vec3){0.0f, 0.0f, 2.0f});
    m3Body_SetLinearVelocity(reset, b.crate, (m3Vec3){0.0f, 0.0f, 2.0f});
    StepFor(plain, 60);
    StepFor(reset, 60);
    CHECK(m3World_Hash(plain) == m3World_Hash(reset),
          "a limit made rigid again steps as one never softened");
    m3DestroyWorld(reset);
    m3DestroyWorld(plain);

    m3World* byDef = QuietWorld();
    m3World* bySetter = QuietWorld();
    m3GenericJointDef jd = RigDef(AXIS_TWIST);
    jd.angularLimitHertz[AXIS_TWIST - 3] = 3.0f;
    jd.angularLimitDampingRatio[AXIS_TWIST - 3] = 0.4f;
    Rig d = BuildRig(byDef, AXIS_TWIST, &jd);
    Rig s = BuildRig(bySetter, AXIS_TWIST, NULL);
    m3GenericJoint_SetLimitSoftness(bySetter, s.joint, AXIS_TWIST, 3.0f, 0.4f);
    CHECK(m3World_Hash(byDef) == m3World_Hash(bySetter), "a def builds what its setter builds");
    m3Body_SetAngularVelocity(byDef, d.crate, (m3Vec3){0.0f, 0.0f, 2.0f});
    m3Body_SetAngularVelocity(bySetter, s.crate, (m3Vec3){0.0f, 0.0f, 2.0f});
    StepFor(byDef, 30);
    StepFor(bySetter, 30);
    CHECK(m3World_Hash(byDef) == m3World_Hash(bySetter), "and both step alike");
    m3DestroyWorld(bySetter);
    m3DestroyWorld(byDef);
}

// A soft rig recorded from its start, snapshotted midway: the tape replays
// onto the same hash, and the snapshot continues as the original.
static void TestRollbackAndReplay(void)
{
    uint8_t* tape = (uint8_t*)malloc(TAPE_BYTES);
    m3World* world = QuietWorld();
    CHECK(tape != NULL && StartJournal(world, tape, TAPE_BYTES), "the journal starts");
    if (tape == NULL)
    {
        m3DestroyWorld(world);
        return;
    }
    Rig rig = BuildRig(world, AXIS_SLIDE, NULL);
    m3GenericJoint_SetLimitSoftness(world, rig.joint, AXIS_SLIDE, 3.0f, 0.2f);
    m3Body_SetLinearVelocity(world, rig.crate, (m3Vec3){0.0f, 0.0f, 3.0f});
    StepFor(world, 10);
    int64_t size = m3World_GetSnapshotSize(world);
    uint8_t* snap = (uint8_t*)malloc((size_t)size);
    CHECK(snap != NULL && Snapshot(world, snap, size) == size, "snapshot taken");
    StepFor(world, 30);
    int64_t bytes = StopJournal(world);
    uint64_t hash = m3World_Hash(world);
    m3World* again = QuietWorld();
    CHECK(ReplayJournal(again, tape, bytes) && m3World_Hash(again) == hash,
          "the tape replays onto the same hash");
    m3DestroyWorld(again);
    if (snap != NULL)
    {
        CHECK(Restore(world, snap, size), "the snapshot restores");
        StepFor(world, 30);
        CHECK(m3World_Hash(world) == hash, "and continues as the original");
        free(snap);
    }
    free(tape);
    m3DestroyWorld(world);
}

// One float of a snapshot's soft limits, and the status its restore must
// give.
typedef struct SnapCase
{
    const char* name;
    bool onHinge; // the edit lands on the revolute joint
    size_t at;    // within m3GenericLimitSoftness
    float value;
    bool refused;
} SnapCase;

static void TestRestoreHoldsTheRules(void)
{
    m3World* world = QuietWorld();
    Rig rig = BuildRig(world, AXIS_SLIDE, NULL);
    m3GenericJoint_SetLimitSoftness(world, rig.joint, AXIS_SLIDE, 2.0f, 0.5f);
    m3RevoluteJointDef hd = m3DefaultRevoluteJointDef();
    hd.bodyIdA = m3Joint_GetBodyA(world, rig.joint);
    hd.bodyIdB = rig.crate;
    m3JointId hinge = NewJoint(world, &hd);
    size_t hertz = offsetof(m3GenericLimitSoftness, hertz);
    size_t damping = offsetof(m3GenericLimitSoftness, dampingRatio);
    const SnapCase cases[] = {
        {"a frequency at 1e5 restores", false, hertz + 4 * AXIS_SLIDE, 1.0e5f, false},
        {"one past it is refused", false, hertz + 4 * AXIS_SLIDE, nextafterf(1.0e5f, 2.0e5f), true},
        {"a damping ratio at 1e4 restores", false, damping + 4 * AXIS_SLIDE, 1.0e4f, false},
        {"one past it is refused", false, damping + 4 * AXIS_SLIDE, nextafterf(1.0e4f, 2.0e4f),
         true},
        {"a negative frequency is refused", false, hertz + 4 * AXIS_SLIDE, -1.0f, true},
        {"a soft limit on a locked axis is refused", false, hertz, 1.0f, true},
        {"a damping ratio on a locked axis is refused", false, damping + 4 * AXIS_TWIST, 1.0f,
         true},
        {"a soft limit on a revolute joint is refused", true, hertz + 4 * AXIS_SLIDE, 1.0f, true},
    };
    int64_t size = m3World_GetSnapshotSize(world);
    uint8_t* clean = (uint8_t*)malloc((size_t)size);
    uint8_t* edited = (uint8_t*)malloc((size_t)size);
    CHECK(clean != NULL && edited != NULL && Snapshot(world, clean, size) == size,
          "snapshot taken");
    uint64_t hash = m3World_Hash(world);
    for (size_t c = 0; clean != NULL && edited != NULL && c < sizeof(cases) / sizeof(cases[0]); ++c)
    {
        const SnapCase* k = &cases[c];
        int32_t slot = (int32_t)(k->onHinge ? hinge.index1 : rig.joint.index1) - 1;
        memcpy(edited, clean, (size_t)size);
        uint8_t* block = edited + M3_SNAPSHOT_HEADER_BYTES;
        memcpy(block + m3StateFieldAt(world, F(joints.jointGenLimitSoft)) +
                   sizeof(m3GenericLimitSoftness) * (size_t)slot + k->at,
               &k->value, sizeof(k->value));
        m3Result result = m3World_Restore(world, edited, size);
        CHECK(result == (k->refused ? m3_errorFormat : m3_success), k->name);
        CHECK(Restore(world, clean, size) && m3World_Hash(world) == hash,
              "the clean snapshot restores the world");
    }
    free(edited);
    free(clean);
    m3DestroyWorld(world);
}

int main(void)
{
    TestSetterTakesAndRefuses();
    TestSoftLimitsGiveAndReturn();
    TestTwins();
    TestRollbackAndReplay();
    TestRestoreHoldsTheRules();
    if (s_failures == 0)
    {
        printf("test_soft_limits: all checks passed\n");
    }
    return s_failures == 0 ? 0 : 1;
}
