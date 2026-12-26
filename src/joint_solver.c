// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The joint solver's stages. Prepare fills what every joint shares and
// hands the rest to its kind. Each pass then loads the two bodies,
// works out where the substep has taken the joint, lets the kind solve
// its rows against that pose, and stores the dynamic bodies back.
// Every body sees its joints in the order of their slots: the joints run in
// waves (m3JointOrder), and those of a wave share no dynamic body.
//
// The angular rows rest on one identity. With the relative rotation
// q = conj(qA) qB and the relative spin u = conj(qA) (wB - wA) qA seen in
// A's frame, dq/dt = (1/2) (0, u) q, and the product expands to
//   d(q.w)/dt = -(1/2) u . v,   d(q.v)/dt = (1/2) (w u + u x v),
// where q = (v, w). Every angle and alignment row below takes its
// gradient from this.

#include "joint_solver.h"

#include "solver_math.h"
#include "world_internal.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

static const m3JointKind s_filterJointKind = {NULL, NULL, NULL, NULL};

static const m3JointKind* const s_kinds[] = {
    [m3_sphericalJoint] = &m3_sphericalJointKind, [m3_revoluteJoint] = &m3_revoluteJointKind,
    [m3_prismaticJoint] = &m3_prismaticJointKind, [m3_weldJoint] = &m3_weldJointKind,
    [m3_distanceJoint] = &m3_distanceJointKind,   [m3_genericJoint] = &m3_genericJointKind,
    [m3_wheelJoint] = &m3_wheelJointKind,         [m3_filterJoint] = &s_filterJointKind,
    [m3_parallelJoint] = &m3_parallelJointKind,   [m3_motorJoint] = &m3_motorJointKind,
    [m3_gearJoint] = &m3_gearJointKind,           [m3_pulleyJoint] = &m3_pulleyJointKind,
};

m3Softness m3StiffJointSoftness(float h)
{
    return m3MakeSoft(M3_JOINT_HERTZ, M3_JOINT_DAMPING_RATIO, h);
}

M3_NODISCARD static bool AwakeDynamic(const m3World* world, int32_t body)
{
    return world->bodies.types[body] == (uint8_t)m3_dynamicBody && world->bodies.awake[body] != 0;
}

static float DynamicMass(const m3World* world, int32_t body)
{
    return world->bodies.types[body] == (uint8_t)m3_dynamicBody ? world->bodies.invMass[body]
                                                                : 0.0f;
}

static void PrepareCommon(const m3World* world, m3JointConstraint* c, int32_t j, float h,
                          m3JointFrame* frame)
{
    const m3Joints* joints = &world->joints;
    // What is kept is written before it is read.
    memset(c, 0, offsetof(m3JointConstraint, kept));
    c->kept.stands = false;
    c->joint = j;
    c->type = joints->jointType[j];
    c->flags = joints->jointFlags[j];
    c->bodyA = joints->jointBodyA[j];
    c->bodyB = joints->jointBodyB[j];
    const m3Transform* xfA = &world->bodies.transforms[c->bodyA];
    const m3Transform* xfB = &world->bodies.transforms[c->bodyB];
    c->rA =
        m3RotateVec3(xfA->q, m3Sub3(joints->jointLocalA[j], world->bodies.localCenters[c->bodyA]));
    c->rB =
        m3RotateVec3(xfB->q, m3Sub3(joints->jointLocalB[j], world->bodies.localCenters[c->bodyB]));
    m3Vec3 rlcA = m3RotateVec3(xfA->q, world->bodies.localCenters[c->bodyA]);
    m3Vec3 rlcB = m3RotateVec3(xfB->q, world->bodies.localCenters[c->bodyB]);
    c->deltaCenter = (m3Vec3){(float)(xfB->p.x + (double)rlcB.x - xfA->p.x - (double)rlcA.x),
                              (float)(xfB->p.y + (double)rlcB.y - xfA->p.y - (double)rlcA.y),
                              (float)(xfB->p.z + (double)rlcB.z - xfA->p.z - (double)rlcA.z)};
    c->invMassA = DynamicMass(world, c->bodyA);
    c->invMassB = DynamicMass(world, c->bodyB);
    c->invIA = m3WorldInvInertia(world, c->bodyA);
    c->invIB = m3WorldInvInertia(world, c->bodyB);
    c->frameQA = m3MulQuat(xfA->q, joints->jointFrameQA[j]);
    c->frameQB = m3MulQuat(xfB->q, joints->jointFrameQB[j]);
    c->softness = m3StiffJointSoftness(h);
    if ((c->flags & M3_JOINT_SPRING) != 0)
    {
        c->springSoft = m3MakeSoft(joints->jointSpring[j].x, joints->jointSpring[j].y, h);
    }
    c->motorSpeed = joints->jointMotor[j].x;
    c->maxMotorEffort = joints->jointMotor[j].y;
    c->lowerLimit = joints->jointLimits[j].x;
    c->upperLimit = joints->jointLimits[j].y;
    c->coneAngle = joints->jointLimits[j].z;
    c->target = joints->jointTargetScalar[j];
    c->targetQ = joints->jointTargetQ[j];
    c->impulse = joints->jointImpulse[j];
    c->perpImpulse = joints->jointPerpImpulse[j];
    c->limitImpulse = joints->jointLimitImpulse[j];
    c->angularImpulse = joints->jointAngularImpulse[j];
    c->springImpulse = joints->jointSpringImpulse[j];
    *frame = (m3JointFrame){j, h, xfA, xfB, rlcA, rlcB};
}

// The loaded impulses, held as a whole within M3_WARM_LIMIT (core.h) at
// this step's masses and levers. A row's lever is an arm, or A's arm
// plus the gap between the anchors; a gear or pulley row carries its
// ratio on B's side. Every row reaches both bodies, moving or not.
static void HoldWarmStart(m3JointConstraint* c)
{
    m3Vec3* slots[5] = {&c->impulse, &c->perpImpulse, &c->limitImpulse, &c->angularImpulse,
                        &c->springImpulse};
    double sum = 0.0;
    for (int32_t k = 0; k < 5; ++k)
    {
        sum += m3NormL1(*slots[k]);
    }
    if (c->type == (uint8_t)m3_gearJoint || c->type == (uint8_t)m3_pulleyJoint)
    {
        double ratio = (double)m3AbsF(c->ratio);
        sum *= ratio > 1.0 ? ratio : 1.0;
    }
    double lever = 2.0 * (m3NormL1(c->rA) + m3NormL1(c->rB)) + m3NormL1(c->deltaCenter);
    float scale = m3WarmHold(c->invMassA, &c->invIA, c->invMassB, &c->invIB, lever, sum);
    if (scale == 1.0f)
    {
        return;
    }
    for (int32_t k = 0; k < 5; ++k)
    {
        *slots[k] = m3MulSV3(scale, *slots[k]);
    }
}

int32_t m3PrepareJoints(m3World* world, m3JointConstraint* joints, float h)
{
    int32_t count = 0;
    for (int32_t j = 0; j < world->joints.jointPool.maxIndex; ++j)
    {
        if (world->joints.jointPool.alive[j] == 0 ||
            world->joints.jointType[j] == (uint8_t)m3_filterJoint)
        {
            continue; // gone, or the filter joint, which has no rows
        }
        if (!AwakeDynamic(world, world->joints.jointBodyA[j]) &&
            !AwakeDynamic(world, world->joints.jointBodyB[j]))
        {
            continue; // nothing awake to move
        }
        // The wake pass woke every island jointed to an awake body, so
        // each dynamic side is awake: the stores below write it.
        M3_ASSERT(world->bodies.types[world->joints.jointBodyA[j]] != (uint8_t)m3_dynamicBody ||
                  world->bodies.awake[world->joints.jointBodyA[j]] != 0);
        M3_ASSERT(world->bodies.types[world->joints.jointBodyB[j]] != (uint8_t)m3_dynamicBody ||
                  world->bodies.awake[world->joints.jointBodyB[j]] != 0);
        m3JointConstraint* c = &joints[count];
        count += 1;
        m3JointFrame frame;
        PrepareCommon(world, c, j, h, &frame);
        // Create and restore name only known types, and the filter joint,
        // whose kind has no rows, was skipped above.
        M3_ASSERT(c->type < (uint8_t)(sizeof(s_kinds) / sizeof(s_kinds[0])) &&
                  s_kinds[c->type] != NULL && s_kinds[c->type]->prepare != NULL);
        s_kinds[c->type]->prepare(world, c, &frame);
        HoldWarmStart(c);
    }
    return count;
}

int64_t m3JointOrderScratchBytes(int64_t bodies, int64_t joints)
{
    return m3StackBytes(joints, (int64_t)sizeof(int32_t)) + m3StackBytes(joints, 1) +
           m3StackBytes(bodies, 1);
}

// The wave of a joint, one past the last of its dynamic bodies' joints before
// it, and marks the bodies with it.
static uint8_t NextWave(const m3World* world, const m3JointConstraint* c, uint8_t* next)
{
    bool movesA = world->bodies.types[c->bodyA] == (uint8_t)m3_dynamicBody;
    bool movesB = world->bodies.types[c->bodyB] == (uint8_t)m3_dynamicBody;
    uint8_t a = movesA ? next[c->bodyA] : 0;
    uint8_t b = movesB ? next[c->bodyB] : 0;
    uint8_t wave = a > b ? a : b;
    uint8_t after = wave < M3_JOINT_WAVES ? (uint8_t)(wave + 1) : wave;
    if (movesA)
    {
        next[c->bodyA] = after;
    }
    if (movesB)
    {
        next[c->bodyB] = after;
    }
    return wave;
}

// Puts the last waves, while each is too narrow to feed two workers, into the
// one that runs as one piece in the order of the slots. No joint of an earlier
// wave comes after one of them that shares a body with it, so every body keeps
// its order.
static void FoldNarrowWaves(int32_t sizes[M3_JOINT_WAVES + 1], uint8_t* waves, int32_t count)
{
    int32_t cut = M3_JOINT_WAVES;
    while (cut > 0 && sizes[cut - 1] < M3_JOINT_WAVE_LEAST)
    {
        cut -= 1;
        sizes[M3_JOINT_WAVES] += sizes[cut];
        sizes[cut] = 0;
    }
    for (int32_t i = 0; i < count; ++i)
    {
        waves[i] = waves[i] < cut ? waves[i] : M3_JOINT_WAVES;
    }
}

bool m3OrderJoints(m3World* world, const m3JointConstraint* joints, int32_t count,
                   m3JointOrder* out)
{
    int32_t bodies = world->bodies.bodyPool.maxIndex;
    out->at =
        (int32_t*)m3StackAlloc(&world->scratch, (count > 0 ? count : 1) * (int32_t)sizeof(int32_t));
    uint8_t* waves = (uint8_t*)m3StackAlloc(&world->scratch, count > 0 ? count : 1);
    uint8_t* next = (uint8_t*)m3StackAlloc(&world->scratch, bodies > 0 ? bodies : 1);
    if (out->at == NULL || waves == NULL || next == NULL)
    {
        return false;
    }
    memset(out->starts, 0, sizeof(out->starts));
    memset(waves, 0, (size_t)count);
    if (world->enqueueTask != NULL)
    {
        memset(next, 0, (size_t)bodies);
        for (int32_t i = 0; i < count; ++i)
        {
            waves[i] = NextWave(world, &joints[i], next);
        }
    }
    int32_t sizes[M3_JOINT_WAVES + 1] = {0};
    for (int32_t i = 0; i < count; ++i)
    {
        sizes[waves[i]] += 1;
    }
    if (world->enqueueTask != NULL)
    {
        FoldNarrowWaves(sizes, waves, count);
    }
    int32_t place[M3_JOINT_WAVES + 1];
    for (int32_t w = 0; w <= M3_JOINT_WAVES; ++w)
    {
        place[w] = out->starts[w];
        out->starts[w + 1] = out->starts[w] + sizes[w];
    }
    for (int32_t i = 0; i < count; ++i)
    {
        out->at[place[waves[i]]] = i;
        place[waves[i]] += 1;
    }
    return true;
}

static m3JointBodies LoadBodies(const m3World* world, const m3JointConstraint* c)
{
    m3JointBodies b = {world->bodies.linearVelocities[c->bodyA],
                       world->bodies.angularVelocities[c->bodyA],
                       world->bodies.linearVelocities[c->bodyB],
                       world->bodies.angularVelocities[c->bodyB],
                       c->invMassA,
                       c->invMassB,
                       c->invIA,
                       c->invIB};
    return b;
}

static void StoreBodies(m3World* world, const m3JointConstraint* c, const m3JointBodies* b)
{
    if (world->bodies.types[c->bodyA] == (uint8_t)m3_dynamicBody)
    {
        world->bodies.linearVelocities[c->bodyA] = b->vA;
        world->bodies.angularVelocities[c->bodyA] = b->wA;
    }
    if (world->bodies.types[c->bodyB] == (uint8_t)m3_dynamicBody)
    {
        world->bodies.linearVelocities[c->bodyB] = b->vB;
        world->bodies.angularVelocities[c->bodyB] = b->wB;
    }
}

static m3JointPose CurrentPose(const m3JointConstraint* c, const m3Vec3* deltaPos,
                               const m3Quat* deltaRot)
{
    m3JointPose pose;
    pose.moveA = deltaPos[c->bodyA];
    pose.moveB = deltaPos[c->bodyB];
    pose.turnA = deltaRot[c->bodyA];
    pose.turnB = deltaRot[c->bodyB];
    pose.armA = m3RotateVec3(pose.turnA, c->rA);
    pose.armB = m3RotateVec3(pose.turnB, c->rB);
    pose.gap = m3Add3(m3Add3(m3Sub3(pose.moveB, pose.moveA), m3Sub3(pose.armB, pose.armA)),
                      c->deltaCenter);
    return pose;
}

#if !defined(NDEBUG)
// Whether the pose that is kept is the one the bodies are at.
M3_NODISCARD static bool PoseStands(const m3JointConstraint* c, const m3Vec3* deltaPos,
                                    const m3Quat* deltaRot)
{
    m3JointPose now = CurrentPose(c, deltaPos, deltaRot);
    const void* there = &now;
    const void* kept = &c->kept.pose;
    return memcmp(there, kept, sizeof(now)) == 0;
}
#endif

// Brings what the joint keeps up to its pose, unless it stands there.
static void KeepPose(m3JointConstraint* c, const m3JointBodies* b, const m3Vec3* deltaPos,
                     const m3Quat* deltaRot)
{
    if (c->kept.stands)
    {
#if !defined(NDEBUG)
        M3_ASSERT(PoseStands(c, deltaPos, deltaRot));
#endif
        return;
    }
    c->kept.pose = CurrentPose(c, deltaPos, deltaRot);
    if (s_kinds[c->type]->keep != NULL)
    {
        s_kinds[c->type]->keep(c, &c->kept.pose, b);
    }
    c->kept.stands = true;
}

void m3WarmStartJoints(m3World* world, m3JointConstraint* joints, const int32_t* at, int32_t begin,
                       int32_t end, const m3Vec3* deltaPos, const m3Quat* deltaRot)
{
    for (int32_t i = begin; i < end; ++i)
    {
        m3JointConstraint* c = &joints[at[i]];
        m3JointBodies b = LoadBodies(world, c);
        KeepPose(c, &b, deltaPos, deltaRot);
        s_kinds[c->type]->warmStart(c, &c->kept.pose, &b);
        StoreBodies(world, c, &b);
    }
}

void m3SolveJoints(m3World* world, m3JointConstraint* joints, const int32_t* at, int32_t begin,
                   int32_t end, const m3Vec3* deltaPos, const m3Quat* deltaRot,
                   const m3JointPass* pass)
{
    for (int32_t i = begin; i < end; ++i)
    {
        m3JointConstraint* c = &joints[at[i]];
        m3JointBodies b = LoadBodies(world, c);
        // The bodies have moved since the biased pass.
        c->kept.stands = c->kept.stands && pass->biased;
        KeepPose(c, &b, deltaPos, deltaRot);
        s_kinds[c->type]->solve(c, &c->kept.pose, &b, pass);
        StoreBodies(world, c, &b);
    }
}

void m3StoreJointImpulses(m3World* world, m3JointConstraint* joints, int32_t count)
{
    for (int32_t i = 0; i < count; ++i)
    {
        const m3JointConstraint* c = &joints[i];
        world->joints.jointImpulse[c->joint] = c->impulse;
        world->joints.jointPerpImpulse[c->joint] = c->perpImpulse;
        world->joints.jointLimitImpulse[c->joint] = c->limitImpulse;
        world->joints.jointAngularImpulse[c->joint] = c->angularImpulse;
        world->joints.jointSpringImpulse[c->joint] = c->springImpulse;
    }
}

// --- Shared by the kinds -----------------------------------------------------

m3Vec3 m3FrameAxis(m3Quat frame, int32_t k)
{
    m3Vec3 e = {k == 0 ? 1.0f : 0.0f, k == 1 ? 1.0f : 0.0f, k == 2 ? 1.0f : 0.0f};
    return m3RotateVec3(frame, e);
}

m3JointFrames m3PoseFrames(const m3JointConstraint* c, const m3JointPose* pose)
{
    m3JointFrames f;
    f.a = m3MulQuat(pose->turnA, c->frameQA);
    f.b = m3MulQuat(pose->turnB, c->frameQB);
    m3Quat conjA = {-f.a.x, -f.a.y, -f.a.z, f.a.w};
    f.rel = m3MulQuat(conjA, f.b);
    if (f.rel.w < 0.0f)
    {
        f.b = (m3Quat){-f.b.x, -f.b.y, -f.b.z, -f.b.w};
        f.rel = (m3Quat){-f.rel.x, -f.rel.y, -f.rel.z, -f.rel.w};
    }
    return f;
}

m3JointRow m3SlideRow(const m3JointPose* pose, m3Vec3 axis)
{
    return m3LineRow(m3Add3(pose->armA, pose->gap), pose->armB, axis);
}

// From the identity above, the part of d(q.v)/dt along e is
// (1/2) u . (w e + v x e); in the world that is the gradient below.
m3Vec3 m3RelativeGradient(const m3JointFrames* f, int32_t k)
{
    m3Vec3 e = {k == 0 ? 1.0f : 0.0f, k == 1 ? 1.0f : 0.0f, k == 2 ? 1.0f : 0.0f};
    m3Vec3 v = {f->rel.x, f->rel.y, f->rel.z};
    m3Vec3 local = m3Add3(m3MulSV3(f->rel.w, e), m3Cross3(v, e));
    return m3MulSV3(0.5f, m3RotateVec3(f->a, local));
}

m3Vec3 m3RotationVector(m3Quat q)
{
    if (q.w < 0.0f)
    {
        q = (m3Quat){-q.x, -q.y, -q.z, -q.w};
    }
    m3Vec3 v = {q.x, q.y, q.z};
    float length = sqrtf(m3Dot3(v, v));
    return length < 1.0e-9f ? m3MulSV3(2.0f, v) : m3MulSV3(2.0f * m3Atan2(length, q.w) / length, v);
}

// E = q conj(target) obeys the same identity as q, so its rotation
// vector, turned into the world by A's frame, changes at wB - wA.
m3Vec3 m3RotationError(const m3JointFrames* f, m3Quat target)
{
    m3Quat conjT = {-target.x, -target.y, -target.z, target.w};
    return m3RotateVec3(f->a, m3RotationVector(m3MulQuat(f->rel, conjT)));
}

void m3SolveLimits(const m3JointRow* row, float mass, float value, float lower, float upper,
                   m3Softness soft, float* lowerImpulse, float* upperImpulse, m3JointBodies* b,
                   const m3JointPass* pass)
{
    m3RowDrive low = m3LimitDrive(soft, value - lower, pass->invH, pass->biased);
    m3SolveRowOfMass(row, mass, b, low, lowerImpulse, 0.0f, M3_ROW_FREE);
    m3JointRow back = m3ScaleRow(*row, -1.0f);
    m3RowDrive high = m3LimitDrive(soft, upper - value, pass->invH, pass->biased);
    m3SolveRowOfMass(&back, mass, b, high, upperImpulse, 0.0f, M3_ROW_FREE);
}

// One side of a soft limit at distance C inside its bound. Inside, the
// axis is free, as it may cross the bound: any push it held is taken back.
// Past the bound a spring pushes it back, never pulls.
static void SoftLimitSide(const m3JointRow* row, m3JointBodies* b, m3Softness soft, float C,
                          float* impulse)
{
    if (C > 0.0f)
    {
        m3PushRow(row, b, -*impulse);
        *impulse = 0.0f;
        return;
    }
    m3SolveRow(row, b, m3SpringDrive(soft, C), impulse, 0.0f, M3_ROW_FREE);
}

void m3SolveSoftLimits(const m3JointRow* row, float value, float lower, float upper,
                       m3Softness soft, float* lowerImpulse, float* upperImpulse, m3JointBodies* b,
                       const m3JointPass* pass)
{
    (void)pass;
    SoftLimitSide(row, b, soft, value - lower, lowerImpulse);
    m3JointRow back = m3ScaleRow(*row, -1.0f);
    SoftLimitSide(&back, b, soft, upper - value, upperImpulse);
}

void m3WarmStartLimits(const m3JointRow* row, float lowerImpulse, float upperImpulse,
                       m3JointBodies* b)
{
    m3PushRow(row, b, lowerImpulse - upperImpulse);
}

m3Vec3 m3BlockBias(m3RowDrive unit, m3Vec3 C)
{
    return m3MulSV3(unit.bias, C);
}

float* m3Component(m3Vec3* v, int32_t k)
{
    return k == 0 ? &v->x : (k == 1 ? &v->y : &v->z);
}

void m3SolveDrive(const m3JointRow* row, float mass, float value, const m3JointConstraint* c,
                  m3JointBodies* b, const m3JointPass* pass, float* spring, float* motor)
{
    bool motorOn = (c->flags & M3_JOINT_MOTOR) != 0;
    float budget = c->maxMotorEffort * pass->h;
    if ((c->flags & M3_JOINT_SPRING) != 0)
    {
        float room = motorOn ? m3MaxF(budget - m3AbsF(*motor), 0.0f) : M3_ROW_FREE;
        m3SolveRowOfMass(row, mass, b, m3SpringDrive(c->springSoft, value - c->target), spring,
                         -room, room);
    }
    if (motorOn)
    {
        m3SolveRowOfMass(row, mass, b, m3RigidDrive(-c->motorSpeed), motor, -budget, budget);
    }
}

void m3SolveAlignment(const m3JointFrames* f, m3JointBodies* b, m3Softness soft, bool biased,
                      float* first, float* second)
{
    m3JointRow rows[2] = {m3TurnRow(m3RelativeGradient(f, 0)), m3TurnRow(m3RelativeGradient(f, 1))};
    m3RowDrive unit = m3HeldDrive(soft, 1.0f, biased);
    float bias[2] = {unit.bias * f->rel.x, unit.bias * f->rel.y};
    m3SolveRowPair(rows, b, bias, unit, first, second);
}

void m3WarmStartAlignment(const m3JointFrames* f, m3JointBodies* b, float first, float second)
{
    m3JointRow x = m3TurnRow(m3RelativeGradient(f, 0));
    m3JointRow y = m3TurnRow(m3RelativeGradient(f, 1));
    m3PushRow(&x, b, first);
    m3PushRow(&y, b, second);
}

void m3PinRows(const m3JointPose* pose, m3JointRow* rows)
{
    const m3Vec3 axes[3] = {{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}};
    for (int32_t k = 0; k < 3; ++k)
    {
        rows[k] = m3LineRow(pose->armA, pose->armB, axes[k]);
    }
}

void m3PinSlots(m3JointConstraint* c, m3Vec3 bias, float* biases, float** accumulated)
{
    for (int32_t k = 0; k < 3; ++k)
    {
        biases[k] = *m3Component(&bias, k);
        accumulated[k] = m3Component(&c->impulse, k);
    }
}
