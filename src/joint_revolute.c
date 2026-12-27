// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
// Copyright (c) 2025 Erin Catto (Box3D)
//
// The revolute joint: a hinge about the frame z axis, with an optional
// motor, limits and drive spring.
//
// Slots: the hinge angle row carries the drive spring (springImpulse.x),
// the motor (perpImpulse.z) and the limits (limitImpulse.x and .y); the
// alignment pair keeps the frame z axes together (perpImpulse.x and .y);
// the point block pins the anchors (impulse).
//
// Altered from Box3D's revolute_joint.c.
// Theirs: which rows the joint has and their order.
// Ours: the block of the hinge and what is kept.
// Their license is in LICENSES/MIT-box3d.txt.

#include "joint_solver.h"
#include "world_internal.h"

static void PrepareRevolute(m3World* world, m3JointConstraint* c, const m3JointFrame* f)
{
    (void)world; // the common setup is all a hinge needs
    (void)c;
    (void)f;
}

#define ANGLE_ROWS (M3_JOINT_LIMIT | M3_JOINT_MOTOR | M3_JOINT_SPRING)

static void KeepRevolute(m3JointConstraint* c, const m3JointPose* pose, const m3JointBodies* b)
{
    m3JointKept* kept = c->kept;
    m3JointFrames f = m3PoseFrames(c, pose);
    kept->frames = f;
    kept->rows[0] = m3TurnRow(m3FrameAxis(f.a, 2));
    bool angled = (c->flags & (M3_JOINT_SPRING | M3_JOINT_LIMIT)) != 0;
    kept->values[0] = angled ? 2.0f * m3Atan2(f.rel.z, f.rel.w) : 0.0f;
    kept->masses[0] = (c->flags & ANGLE_ROWS) != 0 ? m3RowMass(&kept->rows[0], b) : 0.0f;
    m3RowBlock* block = &kept->block;
    block->count = 5;
    block->rows[0] = m3TurnRow(m3RelativeGradient(&f, 0));
    block->rows[1] = m3TurnRow(m3RelativeGradient(&f, 1));
    m3PinRows(pose, block->rows + 2);
    m3FactorRowBlock(block, b);
}

static void WarmStartRevolute(const m3JointConstraint* c, const m3JointPose* pose, m3JointBodies* b)
{
    const m3JointKept* kept = c->kept;
    const m3JointRow* spin = &kept->rows[0];
    m3PushRow(spin, b, c->springImpulse.x + c->perpImpulse.z);
    m3WarmStartLimits(spin, c->limitImpulse.x, c->limitImpulse.y, b);
    m3PushRow(&kept->block.rows[0], b, c->perpImpulse.x);
    m3PushRow(&kept->block.rows[1], b, c->perpImpulse.y);
    m3PushPoint(pose->armA, pose->armB, b, c->impulse);
}

static void SolveRevolute(m3JointConstraint* c, const m3JointPose* pose, m3JointBodies* b,
                          const m3JointPass* pass)
{
    const m3JointKept* kept = c->kept;
    const m3JointRow* spin = &kept->rows[0];
    float mass = kept->masses[0];
    float angle = kept->values[0];
    m3SolveDrive(spin, mass, angle, c, b, pass, &c->springImpulse.x, &c->perpImpulse.z);
    if ((c->flags & M3_JOINT_LIMIT) != 0)
    {
        m3SolveLimits(spin, mass, angle, c->lowerLimit, c->upperLimit, c->softness,
                      &c->limitImpulse.x, &c->limitImpulse.y, b, pass);
    }
    m3RowDrive unit = m3HeldDrive(c->softness, 1.0f, pass->biased);
    const m3Quat rel = kept->frames.rel;
    float bias[5] = {unit.bias * rel.x, unit.bias * rel.y};
    float* accumulated[5] = {&c->perpImpulse.x, &c->perpImpulse.y};
    m3PinSlots(c, m3BlockBias(unit, pose->gap), bias + 2, accumulated + 2);
    m3SolveFactoredBlock(&kept->block, b, bias, unit, accumulated);
}

const m3JointKind m3_revoluteJointKind = {PrepareRevolute, WarmStartRevolute, SolveRevolute,
                                          KeepRevolute};
