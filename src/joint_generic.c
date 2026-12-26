// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The generic joint: each of the six axes of the joint frame (three
// slides, three turns) is locked, limited or free, with at most one
// motor. The axes are fixed in A and turn with it.
//
// Modes pack two bits per axis, linear x, y, z then angular x, y, z,
// with the motor axis (0 to 2 linear, 3 to 5 angular, else none) in the
// top four bits.
//
// Slots: a linear axis's locked or lower row (impulse) and upper row
// (perpImpulse); an angular axis's locked or lower row
// (angularImpulse); the one angular upper row (limitImpulse.x, one
// angular axis at most is limited); the motor (limitImpulse.y); a linear
// axis's drive spring (springImpulse); the one angular drive spring
// (limitImpulse.z, one angular axis at most carries a spring).

#include "joint_solver.h"
#include "world_internal.h"

#define MODE_LOCKED  0u
#define MODE_FREE    1u
#define MODE_LIMITED 2u

static const m3Quat s_identity = {0.0f, 0.0f, 0.0f, 1.0f};

static void PrepareGeneric(m3World* world, m3JointConstraint* c, const m3JointFrame* f)
{
    int32_t j = f->joint;
    c->genModes = world->joints.jointGenericModes[j];
    c->genLinLower = world->joints.jointGenLinLower[j];
    c->genLinUpper = world->joints.jointGenLinUpper[j];
    c->genAngLower = world->joints.jointGenAngLower[j];
    c->genAngUpper = world->joints.jointGenAngUpper[j];
    c->genSprings = world->joints.jointGenSpringOn[j];
    c->genSoftLimits = 0;
    const m3GenericLimitSoftness* soft = &world->joints.jointGenLimitSoft[j];
    for (int32_t a = 0; a < 6; ++a)
    {
        if (soft->hertz[a] > 0.0f)
        {
            c->genSoftLimits |= (uint8_t)(1u << a);
            c->genLimitSoft[a] = m3MakeSoft(soft->hertz[a], soft->dampingRatio[a], f->h);
        }
    }
    const m3GenericSprings* springs = &world->joints.jointGenSprings[j];
    for (int32_t a = 0; a < 6; ++a)
    {
        if (((c->genSprings >> a) & 1u) != 0)
        {
            c->genSpringSoft[a] = m3MakeSoft(springs->hertz[a], springs->dampingRatio[a], f->h);
            c->genTarget[a] = springs->target[a];
        }
    }
}

static uint32_t LinearMode(const m3JointConstraint* c, int32_t k)
{
    return (uint32_t)(c->genModes >> (2 * k)) & 3u;
}

static uint32_t AngularMode(const m3JointConstraint* c, int32_t k)
{
    return (uint32_t)(c->genModes >> (6 + 2 * k)) & 3u;
}

static uint32_t MotorAxis(const m3JointConstraint* c)
{
    return (uint32_t)(c->genModes >> 12) & 15u;
}

// A drive spring's row on one axis and its coordinate: meters along a
// linear axis, or the angle 2 atan2 of an angular axis's part of the
// relative rotation.
static m3JointRow SpringRow(const m3JointPose* pose, const m3JointFrames* f, int32_t a,
                            float* value)
{
    if (a < 3)
    {
        m3Vec3 axis = m3FrameAxis(f->a, a);
        *value = m3Dot3(axis, pose->gap);
        return m3SlideRow(pose, axis);
    }
    m3Vec3 part = {f->rel.x, f->rel.y, f->rel.z};
    *value = 2.0f * m3Atan2(*m3Component(&part, a - 3), f->rel.w);
    return m3TurnRow(m3FrameAxis(f->a, a - 3));
}

// The slot of a drive spring's row.
static float* SpringSlot(m3JointConstraint* c, int32_t a)
{
    return a < 3 ? m3Component(&c->springImpulse, a) : &c->limitImpulse.z;
}

// The motor's row, when the joint has a motor axis and its motor is on.
M3_NODISCARD static bool MotorRow(const m3JointConstraint* c, const m3JointPose* pose,
                                  const m3JointFrames* f, m3JointRow* row)
{
    uint32_t axis = (c->flags & M3_JOINT_MOTOR) != 0 ? MotorAxis(c) : 15u;
    if (axis < 3u)
    {
        *row = m3SlideRow(pose, m3FrameAxis(f->a, (int32_t)axis));
    }
    else if (axis < 6u)
    {
        *row = m3TurnRow(m3FrameAxis(f->a, (int32_t)axis - 3));
    }
    return axis < 6u;
}

static void WarmStartGeneric(const m3JointConstraint* c, const m3JointPose* pose, m3JointBodies* b)
{
    m3JointFrames f = m3PoseFrames(c, pose);
    m3Vec3 linear = c->impulse;
    m3Vec3 upper = c->perpImpulse;
    m3Vec3 angular = c->angularImpulse;
    for (int32_t k = 0; k < 3; ++k)
    {
        if (LinearMode(c, k) != MODE_FREE)
        {
            m3JointRow row = m3SlideRow(pose, m3FrameAxis(f.a, k));
            m3PushRow(&row, b, *m3Component(&linear, k) - *m3Component(&upper, k));
        }
        if (AngularMode(c, k) != MODE_FREE)
        {
            m3JointRow row = m3TurnRow(m3FrameAxis(f.a, k));
            float push = *m3Component(&angular, k);
            push -= AngularMode(c, k) == MODE_LIMITED ? c->limitImpulse.x : 0.0f;
            m3PushRow(&row, b, push);
        }
    }
    m3JointRow motor;
    if (MotorRow(c, pose, &f, &motor))
    {
        m3PushRow(&motor, b, c->limitImpulse.y);
    }
    for (int32_t a = 0; a < 6; ++a)
    {
        if (((c->genSprings >> a) & 1u) != 0)
        {
            float value;
            m3JointRow row = SpringRow(pose, &f, a, &value);
            m3Vec3 springs = c->springImpulse;
            m3PushRow(&row, b, a < 3 ? *m3Component(&springs, a) : c->limitImpulse.z);
        }
    }
}

// The drive springs, each pulling its axis toward its target. On the
// motor's axis while the motor is on, a spring takes only what the
// motor's budget leaves, as m3SolveDrive shares it on the other joints.
static void SolveSprings(m3JointConstraint* c, const m3JointPose* pose, const m3JointFrames* f,
                         m3JointBodies* b, const m3JointPass* pass)
{
    uint32_t motorAxis = (c->flags & M3_JOINT_MOTOR) != 0 ? MotorAxis(c) : 15u;
    float budget = c->maxMotorEffort * pass->h;
    for (int32_t a = 0; a < 6; ++a)
    {
        if (((c->genSprings >> a) & 1u) == 0)
        {
            continue;
        }
        float value;
        m3JointRow row = SpringRow(pose, f, a, &value);
        float* slot = SpringSlot(c, a);
        float room = (uint32_t)a == motorAxis ? m3MaxF(budget - m3AbsF(c->limitImpulse.y), 0.0f)
                                              : M3_ROW_FREE;
        m3SolveRow(&row, b, m3SpringDrive(c->genSpringSoft[a], value - c->genTarget[a]), slot,
                   -room, room);
    }
}

// The locked axes, whatever subset of the six, solved as one block: a
// slide row per locked linear axis and a turn row per locked angular one.
// Solved one after another, rows that share a body far from its center
// undo each other's work. One locked axis is a single row.
static void SolveLockedAxes(m3JointConstraint* c, const m3JointPose* pose, const m3JointFrames* f,
                            m3JointBodies* b, const m3JointPass* pass)
{
    m3RowDrive unit = m3HeldDrive(c->softness, 1.0f, pass->biased);
    bool turns = false;
    for (int32_t k = 0; k < 3; ++k)
    {
        turns = turns || AngularMode(c, k) == MODE_LOCKED;
    }
    m3Vec3 error = turns ? m3RotationError(f, s_identity) : (m3Vec3){0.0f, 0.0f, 0.0f};
    m3JointRow rows[M3_BLOCK_ROWS];
    float bias[M3_BLOCK_ROWS];
    float* accumulated[M3_BLOCK_ROWS];
    int32_t count = 0;
    for (int32_t k = 0; k < 3; ++k)
    {
        if (LinearMode(c, k) == MODE_LOCKED)
        {
            m3Vec3 axis = m3FrameAxis(f->a, k);
            rows[count] = m3SlideRow(pose, axis);
            bias[count] = unit.bias * m3Dot3(axis, pose->gap);
            accumulated[count++] = m3Component(&c->impulse, k);
        }
    }
    for (int32_t k = 0; k < 3; ++k)
    {
        if (AngularMode(c, k) == MODE_LOCKED)
        {
            m3Vec3 axis = m3FrameAxis(f->a, k);
            rows[count] = m3TurnRow(axis);
            bias[count] = unit.bias * m3Dot3(axis, error);
            accumulated[count++] = m3Component(&c->angularImpulse, k);
        }
    }
    if (count == 1)
    {
        m3RowDrive one = {bias[0], unit.scale, unit.leak};
        m3SolveRow(&rows[0], b, one, accumulated[0], -M3_ROW_FREE, M3_ROW_FREE);
    }
    else if (count > 1)
    {
        m3SolveRowBlock(rows, count, b, bias, unit, accumulated);
    }
}

static void SolveLinearLimits(m3JointConstraint* c, const m3JointPose* pose, const m3JointFrames* f,
                              m3JointBodies* b, const m3JointPass* pass)
{
    for (int32_t k = 0; k < 3; ++k)
    {
        uint32_t mode = LinearMode(c, k);
        m3Vec3 axis = m3FrameAxis(f->a, k);
        m3JointRow row = m3SlideRow(pose, axis);
        float coord = m3Dot3(axis, pose->gap);
        if (mode == MODE_LIMITED && ((c->genSoftLimits >> k) & 1u) != 0)
        {
            m3SolveSoftLimits(&row, coord, *m3Component(&c->genLinLower, k),
                              *m3Component(&c->genLinUpper, k), c->genLimitSoft[k],
                              m3Component(&c->impulse, k), m3Component(&c->perpImpulse, k), b,
                              pass);
        }
        else if (mode == MODE_LIMITED)
        {
            m3SolveLimits(&row, m3RowMass(&row, b), coord, *m3Component(&c->genLinLower, k),
                          *m3Component(&c->genLinUpper, k), c->softness,
                          m3Component(&c->impulse, k), m3Component(&c->perpImpulse, k), b, pass);
        }
    }
}

// A limited angular axis measures its angle as 2 atan2 of its part of
// the relative rotation; the joint contract keeps that well posed (the
// other two axes both locked or both free).
static void SolveAngularLimits(m3JointConstraint* c, const m3JointFrames* f, m3JointBodies* b,
                               const m3JointPass* pass)
{
    m3Quat rel = f->rel;
    m3Vec3 part = {rel.x, rel.y, rel.z};
    for (int32_t k = 0; k < 3; ++k)
    {
        uint32_t mode = AngularMode(c, k);
        m3Vec3 axis = m3FrameAxis(f->a, k);
        m3JointRow row = m3TurnRow(axis);
        if (mode == MODE_LIMITED)
        {
            float angle = 2.0f * m3Atan2(*m3Component(&part, k), rel.w);
            float lower = *m3Component(&c->genAngLower, k);
            float upper = *m3Component(&c->genAngUpper, k);
            if (((c->genSoftLimits >> (3 + k)) & 1u) != 0)
            {
                m3SolveSoftLimits(&row, angle, lower, upper, c->genLimitSoft[3 + k],
                                  m3Component(&c->angularImpulse, k), &c->limitImpulse.x, b, pass);
            }
            else
            {
                m3SolveLimits(&row, m3RowMass(&row, b), angle, lower, upper, c->softness,
                              m3Component(&c->angularImpulse, k), &c->limitImpulse.x, b, pass);
            }
        }
    }
}

static void SolveGeneric(m3JointConstraint* c, const m3JointPose* pose, m3JointBodies* b,
                         const m3JointPass* pass)
{
    m3JointFrames f = m3PoseFrames(c, pose);
    SolveSprings(c, pose, &f, b, pass);
    SolveLockedAxes(c, pose, &f, b, pass);
    SolveLinearLimits(c, pose, &f, b, pass);
    SolveAngularLimits(c, &f, b, pass);
    m3JointRow motor;
    if (MotorRow(c, pose, &f, &motor))
    {
        float budget = c->maxMotorEffort * pass->h;
        m3SolveRow(&motor, b, m3RigidDrive(-c->motorSpeed), &c->limitImpulse.y, -budget, budget);
    }
}

const m3JointKind m3_genericJointKind = {PrepareGeneric, WarmStartGeneric, SolveGeneric, NULL};
