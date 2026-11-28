// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The generic joint's drive springs: what their setters take and refuse,
// a slider spring and a torsion spring that settle at their targets, a
// spring left off that steps as no spring does, a def and its setters
// that build the same joint, and rollback and replay through a live
// spring. Restore and replay take a spring only in a form the calls make:
// one value past each bound in a snapshot or a tape is refused.

#include "helpers.h"
#include "journal.h"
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
// is axis (slide or twist), the other five locked.
static m3GenericJointDef RigDef(m3BodyId post, m3BodyId crate, int32_t axis)
{
    m3GenericJointDef jd = m3DefaultGenericJointDef();
    jd.bodyIdA = post;
    jd.bodyIdB = crate;
    if (axis < 3)
    {
        jd.linearModes[axis] = m3_axisFree;
    }
    else
    {
        jd.angularModes[axis - 3] = m3_axisFree;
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
    m3GenericJointDef jd = given != NULL ? *given : RigDef(post, rig.crate, axis);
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

static void TestSettersTakeAndRefuse(void)
{
    m3World* world = QuietWorld();
    Rig rig = BuildRig(world, AXIS_SLIDE, NULL);
    m3JointId joint = rig.joint;
    CHECK(!m3GenericJoint_IsSpringEnabled(world, joint, AXIS_SLIDE) &&
              m3GenericJoint_GetSpringHertz(world, joint, AXIS_SLIDE) == 0.0f &&
              m3GenericJoint_GetSpringDampingRatio(world, joint, AXIS_SLIDE) == 0.0f &&
              m3GenericJoint_GetTarget(world, joint, AXIS_SLIDE) == 0.0f,
          "a new joint's springs are off and zero");
    uint64_t before = Misuse(world);
    m3GenericJoint_EnableSpring(world, joint, AXIS_SLIDE, true);
    CHECK(!m3GenericJoint_IsSpringEnabled(world, joint, AXIS_SLIDE) && Misuse(world) == before + 1,
          "a spring with no frequency does not switch on");
    m3GenericJoint_SetSpringHertz(world, joint, AXIS_SLIDE, 3.0f);
    m3GenericJoint_SetSpringDampingRatio(world, joint, AXIS_SLIDE, 0.5f);
    m3GenericJoint_SetTarget(world, joint, AXIS_SLIDE, -2.0f);
    m3GenericJoint_EnableSpring(world, joint, AXIS_SLIDE, true);
    CHECK(m3GenericJoint_IsSpringEnabled(world, joint, AXIS_SLIDE) &&
              m3GenericJoint_GetSpringHertz(world, joint, AXIS_SLIDE) == 3.0f &&
              m3GenericJoint_GetSpringDampingRatio(world, joint, AXIS_SLIDE) == 0.5f &&
              m3GenericJoint_GetTarget(world, joint, AXIS_SLIDE) == -2.0f &&
              Misuse(world) == before + 1,
          "the free axis takes each value and the switch");
    m3GenericJoint_SetSpringHertz(world, joint, AXIS_SLIDE, 0.0f);
    m3GenericJoint_SetSpringHertz(world, joint, AXIS_SLIDE, -1.0f);
    m3GenericJoint_SetSpringHertz(world, joint, AXIS_SLIDE, 2.0e5f);
    m3GenericJoint_SetSpringDampingRatio(world, joint, AXIS_SLIDE, 2.0e4f);
    m3GenericJoint_SetTarget(world, joint, AXIS_SLIDE, INFINITY);
    m3GenericJoint_SetSpringHertz(world, joint, 0, 1.0f);
    m3GenericJoint_SetTarget(world, joint, AXIS_TWIST, 0.1f);
    m3GenericJoint_SetSpringHertz(world, joint, 6, 1.0f);
    m3GenericJoint_SetSpringHertz(world, joint, -1, 1.0f);
    CHECK(Misuse(world) == before + 10 &&
              m3GenericJoint_GetSpringHertz(world, joint, AXIS_SLIDE) == 3.0f &&
              m3GenericJoint_GetSpringHertz(world, joint, 0) == 0.0f,
          "zero frequency while on, values past their domain, a locked axis and an axis "
          "past 5 are each refused and change nothing");
    CHECK(m3GenericJoint_GetSpringHertz(world, joint, 6) == 0.0f && Misuse(world) == before + 11,
          "a read of an axis past 5 counts one misuse");
    m3RevoluteJointDef hinge = m3DefaultRevoluteJointDef();
    hinge.bodyIdA = m3Joint_GetBodyA(world, joint);
    hinge.bodyIdB = rig.crate;
    m3JointId other = NewJoint(world, &hinge);
    m3GenericJoint_SetSpringHertz(world, other, AXIS_SLIDE, 1.0f);
    CHECK(m3GenericJoint_GetTarget(world, other, AXIS_SLIDE) == 0.0f &&
              Misuse(world) == before + 13,
          "another type of joint refuses the set and the read");
    m3GenericJoint_SetSpringHertz(NULL, joint, AXIS_SLIDE, 1.0f);
    CHECK(m3GenericJoint_GetSpringHertz(NULL, joint, AXIS_SLIDE) == 0.0f,
          "a null world reads nothing");
    m3DestroyWorld(world);
}

// Every angular axis free: each could carry a spring, but only one at a
// time does.
static void TestOneAngularSpring(void)
{
    m3World* world = QuietWorld();
    m3GenericJointDef jd = m3DefaultGenericJointDef();
    for (int32_t k = 0; k < 3; ++k)
    {
        jd.angularModes[k] = m3_axisFree;
    }
    Rig rig = BuildRig(world, 3, &jd);
    uint64_t before = Misuse(world);
    m3GenericJoint_SetTarget(world, rig.joint, 3, 0.5f);
    m3GenericJoint_SetTarget(world, rig.joint, 4, 0.5f);
    m3GenericJoint_SetTarget(world, rig.joint, 3, 4.0f);
    CHECK(m3GenericJoint_GetTarget(world, rig.joint, 3) == 0.5f &&
              m3GenericJoint_GetTarget(world, rig.joint, 4) == 0.0f && Misuse(world) == before + 2,
          "a second angular spring and an angle past pi are refused");
    m3GenericJoint_SetTarget(world, rig.joint, 3, 0.0f);
    m3GenericJoint_SetTarget(world, rig.joint, 4, 0.5f);
    CHECK(m3GenericJoint_GetTarget(world, rig.joint, 4) == 0.5f && Misuse(world) == before + 2,
          "once the first is back at zero another axis takes one");
    m3GenericJointDef twoSprings = jd;
    twoSprings.angularTarget[0] = 0.1f;
    twoSprings.angularTarget[1] = 0.1f;
    twoSprings.bodyIdA = m3Joint_GetBodyA(world, rig.joint);
    twoSprings.bodyIdB = rig.crate;
    m3JointId refused = m3_nullJointId;
    CHECK(m3CreateGenericJoint(world, &twoSprings, &refused) == m3_errorInvalid,
          "and create refuses two");
    m3DestroyWorld(world);
}

static void TestSpringsSettle(void)
{
    m3World* world = QuietWorld();
    Rig slide = BuildRig(world, AXIS_SLIDE, NULL);
    m3GenericJoint_SetSpringHertz(world, slide.joint, AXIS_SLIDE, 2.0f);
    m3GenericJoint_SetSpringDampingRatio(world, slide.joint, AXIS_SLIDE, 1.0f);
    m3GenericJoint_SetTarget(world, slide.joint, AXIS_SLIDE, 0.5f);
    m3GenericJoint_EnableSpring(world, slide.joint, AXIS_SLIDE, true);
    m3World* other = QuietWorld();
    Rig twist = BuildRig(other, AXIS_TWIST, NULL);
    m3GenericJoint_SetSpringHertz(other, twist.joint, AXIS_TWIST, 2.0f);
    m3GenericJoint_SetSpringDampingRatio(other, twist.joint, AXIS_TWIST, 1.0f);
    m3GenericJoint_SetTarget(other, twist.joint, AXIS_TWIST, 0.6f);
    m3GenericJoint_EnableSpring(other, twist.joint, AXIS_TWIST, true);
    StepFor(world, 600);
    StepFor(other, 600);
    m3Pos3 at = m3Body_GetPosition(world, slide.crate);
    CHECK(fabs(at.z - 0.5) < 1.0e-3 && fabs(at.x) < 1.0e-4 && fabs(at.y) < 1.0e-4,
          "the slider spring holds the crate at its target");
    m3Quat q = m3Body_GetRotation(other, twist.crate);
    float angle = 2.0f * atan2f(q.z, q.w);
    CHECK(fabsf(angle - 0.6f) < 1.0e-3f && fabsf(q.x) < 1.0e-4f && fabsf(q.y) < 1.0e-4f,
          "the torsion spring turns the crate to its target");
    m3DestroyWorld(other);
    m3DestroyWorld(world);
}

// A spring with values but switched off steps as a joint with none, and a
// def's springs build the joint its setters build.
static void TestTwins(void)
{
    m3World* plain = QuietWorld();
    m3World* idle = QuietWorld();
    Rig a = BuildRig(plain, AXIS_SLIDE, NULL);
    Rig b = BuildRig(idle, AXIS_SLIDE, NULL);
    m3GenericJoint_SetSpringHertz(idle, b.joint, AXIS_SLIDE, 5.0f);
    m3GenericJoint_SetTarget(idle, b.joint, AXIS_SLIDE, 1.0f);
    m3Body_SetLinearVelocity(plain, a.crate, (m3Vec3){0.0f, 0.0f, 1.0f});
    m3Body_SetLinearVelocity(idle, b.crate, (m3Vec3){0.0f, 0.0f, 1.0f});
    StepFor(plain, 60);
    StepFor(idle, 60);
    m3Transform pa = m3Body_GetTransform(plain, a.crate);
    m3Transform pb = m3Body_GetTransform(idle, b.crate);
    CHECK(memcmp(&pa, &pb, sizeof(pa)) == 0, "a spring left off steps as no spring does");
    m3DestroyWorld(idle);
    m3DestroyWorld(plain);

    m3World* byDef = QuietWorld();
    m3World* bySetters = QuietWorld();
    m3GenericJointDef jd = RigDef(m3_nullBodyId, m3_nullBodyId, AXIS_SLIDE);
    jd.enableLinearSpring[AXIS_SLIDE] = true;
    jd.linearSpringHertz[AXIS_SLIDE] = 2.0f;
    jd.linearSpringDampingRatio[AXIS_SLIDE] = 0.3f;
    jd.linearTarget[AXIS_SLIDE] = 0.75f;
    (void)BuildRig(byDef, AXIS_SLIDE, &jd);
    Rig set = BuildRig(bySetters, AXIS_SLIDE, NULL);
    m3GenericJoint_SetSpringHertz(bySetters, set.joint, AXIS_SLIDE, 2.0f);
    m3GenericJoint_SetSpringDampingRatio(bySetters, set.joint, AXIS_SLIDE, 0.3f);
    m3GenericJoint_SetTarget(bySetters, set.joint, AXIS_SLIDE, 0.75f);
    m3GenericJoint_EnableSpring(bySetters, set.joint, AXIS_SLIDE, true);
    CHECK(m3World_Hash(byDef) == m3World_Hash(bySetters), "a def builds what its setters build");
    StepFor(byDef, 30);
    StepFor(bySetters, 30);
    CHECK(m3World_Hash(byDef) == m3World_Hash(bySetters), "and both step alike");
    m3DestroyWorld(bySetters);
    m3DestroyWorld(byDef);
}

// A sprung rig recorded from its start, snapshotted midway: the tape
// replays onto the same hash, and the snapshot continues as the original.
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
    Rig rig = BuildRig(world, AXIS_TWIST, NULL);
    m3GenericJoint_SetSpringHertz(world, rig.joint, AXIS_TWIST, 3.0f);
    m3GenericJoint_SetTarget(world, rig.joint, AXIS_TWIST, -1.0f);
    m3GenericJoint_EnableSpring(world, rig.joint, AXIS_TWIST, true);
    StepFor(world, 20);
    int64_t size = m3World_GetSnapshotSize(world);
    uint8_t* snap = (uint8_t*)malloc((size_t)size);
    CHECK(snap != NULL && Snapshot(world, snap, size) == size, "snapshot taken");
    StepFor(world, 20);
    int64_t bytes = StopJournal(world);
    uint64_t hash = m3World_Hash(world);
    m3World* again = QuietWorld();
    CHECK(ReplayJournal(again, tape, bytes) && m3World_Hash(again) == hash,
          "the tape replays onto the same hash");
    m3DestroyWorld(again);
    if (snap != NULL)
    {
        CHECK(Restore(world, snap, size), "the snapshot restores");
        StepFor(world, 20);
        CHECK(m3World_Hash(world) == hash, "and continues as the original");
        free(snap);
    }
    free(tape);
    m3DestroyWorld(world);
}

// One edit of a snapshot of the slider rig, with a second joint that is
// not generic, and the status its restore must give.
typedef struct SnapCase
{
    const char* name;
    bool onHinge;    // the edit lands on the revolute joint
    bool switchByte; // the switches, else a float
    size_t at;       // within m3GenericSprings, for a float
    float value;     // the float, or the switch byte
    bool refused;
} SnapCase;

static void TestRestoreHoldsTheRules(void)
{
    m3World* world = QuietWorld();
    Rig rig = BuildRig(world, AXIS_SLIDE, NULL);
    m3GenericJoint_SetSpringHertz(world, rig.joint, AXIS_SLIDE, 2.0f);
    m3GenericJoint_EnableSpring(world, rig.joint, AXIS_SLIDE, true);
    m3RevoluteJointDef hd = m3DefaultRevoluteJointDef();
    hd.bodyIdA = m3Joint_GetBodyA(world, rig.joint);
    hd.bodyIdB = rig.crate;
    m3JointId hinge = NewJoint(world, &hd);
    size_t hertz = offsetof(m3GenericSprings, hertz);
    size_t target = offsetof(m3GenericSprings, target);
    const SnapCase cases[] = {
        {"a frequency at 1e5 restores", false, false, hertz + 4 * AXIS_SLIDE, 1.0e5f, false},
        {"one past it is refused", false, false, hertz + 4 * AXIS_SLIDE, nextafterf(1.0e5f, 2.0e5f),
         true},
        {"a frequency on a locked axis is refused", false, false, hertz, 1.0f, true},
        {"a target on a locked angular axis is refused", false, false, target + 4 * AXIS_TWIST,
         0.1f, true},
        {"a switch past the six axes is refused", false, true, 0, 64.0f, true},
        {"a switch on a locked axis is refused", false, true, 0, 5.0f, true},
        {"a spring on a revolute joint is refused", true, false, hertz + 4 * AXIS_SLIDE, 1.0f,
         true},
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
        if (k->switchByte)
        {
            block[m3StateFieldAt(world, F(joints.jointGenSpringOn)) + slot] = (uint8_t)k->value;
        }
        else
        {
            memcpy(block + m3StateFieldAt(world, F(joints.jointGenSprings)) +
                       sizeof(m3GenericSprings) * (size_t)slot + k->at,
                   &k->value, sizeof(k->value));
        }
        m3Result result = m3World_Restore(world, edited, size);
        CHECK(result == (k->refused ? m3_errorFormat : m3_success), k->name);
        CHECK(Restore(world, clean, size) && m3World_Hash(world) == hash,
              "the clean snapshot restores the world");
    }
    free(edited);
    free(clean);
    m3DestroyWorld(world);
}

// The offset of the last record of an op on a tape, past its header.
static int32_t LastRecord(const uint8_t* tape, int64_t bytes, int32_t wanted)
{
    int32_t found = -1;
    for (int32_t at = M3_JOURNAL_HEADER_BYTES; at + 8 <= bytes;)
    {
        int32_t op;
        int32_t size;
        memcpy(&op, tape + at, sizeof(op));
        memcpy(&size, tape + at + 4, sizeof(size));
        found = op == wanted ? at + 8 : found;
        at += 8 + size;
    }
    return found;
}

static void TestReplayHoldsTheRules(void)
{
    uint8_t* tape = (uint8_t*)malloc(TAPE_BYTES);
    uint8_t* edited = (uint8_t*)malloc(TAPE_BYTES);
    m3World* world = QuietWorld();
    CHECK(tape != NULL && edited != NULL && StartJournal(world, tape, TAPE_BYTES),
          "the journal starts");
    if (tape == NULL || edited == NULL)
    {
        free(tape);
        free(edited);
        m3DestroyWorld(world);
        return;
    }
    Rig rig = BuildRig(world, AXIS_SLIDE, NULL);
    m3GenericJoint_SetTarget(world, rig.joint, AXIS_SLIDE, 0.25f);
    int64_t bytes = StopJournal(world);
    m3DestroyWorld(world);
    m3World* again = QuietWorld();
    CHECK(ReplayJournal(again, tape, bytes), "the tape replays");
    m3DestroyWorld(again);

    int32_t set = LastRecord(tape, bytes, (int32_t)m3_opGenericJointSetSpring);
    int32_t create = LastRecord(tape, bytes, (int32_t)m3_opCreateJoint);
    CHECK(set >= 0 && create >= 0, "the create and the set are on the tape");
    if (set >= 0 && create >= 0)
    {
        memcpy(edited, tape, (size_t)bytes);
        int32_t locked = 0;
        memcpy(edited + set + offsetof(m3OpGenericJointSetSpring, axis), &locked, sizeof(locked));
        m3World* refused = QuietWorld();
        CHECK(m3World_ReplayJournal(refused, edited, bytes) == m3_errorFormat,
              "a set on a locked axis is refused");
        m3DestroyWorld(refused);

        memcpy(edited, tape, (size_t)bytes);
        uint8_t* def = edited + create + offsetof(m3CreateJointOp, def);
        float hertz = 1.0f;
        def[offsetof(m3JointDef, genericSpring)] = 1;
        memcpy(def + offsetof(m3JointDef, genericSpringHertz), &hertz, sizeof(hertz));
        refused = QuietWorld();
        CHECK(m3World_ReplayJournal(refused, edited, bytes) == m3_errorFormat,
              "a create with a spring on a locked axis is refused");
        m3DestroyWorld(refused);
    }
    free(edited);
    free(tape);
}

int main(void)
{
    TestSettersTakeAndRefuse();
    TestOneAngularSpring();
    TestSpringsSettle();
    TestTwins();
    TestRollbackAndReplay();
    TestRestoreHoldsTheRules();
    TestReplayHoldsTheRules();
    if (s_failures == 0)
    {
        printf("test_generic_spring: all checks passed\n");
    }
    return s_failures == 0 ? 0 : 1;
}
