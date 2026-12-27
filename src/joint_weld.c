// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
// Copyright (c) 2025 Erin Catto (Box3D)
//
// The weld joint: a shared point and a locked relative rotation, both
// held at the pose the joint was created in.
//
// Slots: the rotation lock (angularImpulse) and the point block
// (impulse).
//
// Altered from Box3D's weld_joint.c.
// Theirs: which rows the joint has.
// Ours: the block of the two.
// Their license is in LICENSES/MIT-box3d.txt.

#include "joint_solver.h"
#include "world_internal.h"

static const m3Quat s_identity = {0.0f, 0.0f, 0.0f, 1.0f};

static void PrepareWeld(m3World* world, m3JointConstraint* c, const m3JointFrame* f)
{
    (void)world; // the frames from the common setup are all it needs
    (void)c;
    (void)f;
}

static void KeepWeld(m3JointConstraint* c, const m3JointPose* pose, const m3JointBodies* b)
{
    m3JointKept* kept = c->kept;
    kept->frames = m3PoseFrames(c, pose);
    m3RowBlock* block = &kept->block;
    block->count = 6;
    block->rows[0] = m3TurnRow((m3Vec3){1.0f, 0.0f, 0.0f});
    block->rows[1] = m3TurnRow((m3Vec3){0.0f, 1.0f, 0.0f});
    block->rows[2] = m3TurnRow((m3Vec3){0.0f, 0.0f, 1.0f});
    m3PinRows(pose, block->rows + 3);
    m3FactorRowBlock(block, b);
}

static void WarmStartWeld(const m3JointConstraint* c, const m3JointPose* pose, m3JointBodies* b)
{
    m3PushTurn(b, c->angularImpulse);
    m3PushPoint(pose->armA, pose->armB, b, c->impulse);
}

static void SolveWeld(m3JointConstraint* c, const m3JointPose* pose, m3JointBodies* b,
                      const m3JointPass* pass)
{
    m3RowDrive unit = m3HeldDrive(c->softness, 1.0f, pass->biased);
    m3Vec3 error = {0.0f, 0.0f, 0.0f};
    if (pass->biased)
    {
        error = m3RotationError(&c->kept->frames, s_identity);
    }
    m3Vec3 turnBias = m3BlockBias(unit, error);
    float bias[6] = {turnBias.x, turnBias.y, turnBias.z};
    float* accumulated[6] = {&c->angularImpulse.x, &c->angularImpulse.y, &c->angularImpulse.z};
    m3PinSlots(c, m3BlockBias(unit, pose->gap), bias + 3, accumulated + 3);
    m3SolveFactoredBlock(&c->kept->block, b, bias, unit, accumulated);
}

const m3JointKind m3_weldJointKind = {PrepareWeld, WarmStartWeld, SolveWeld, KeepWeld};
