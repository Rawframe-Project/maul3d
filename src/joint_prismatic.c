// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
// Copyright (c) 2025 Erin Catto (Box3D)
//
// The prismatic joint: a slider along the frame z axis with the rotation
// locked, an optional motor, limits and drive spring. The slide axes are
// fixed in A and turn with it, so every linear row reaches from A's
// center to B's anchor.
//
// Slots: the slide row carries the drive spring (springImpulse.x), the
// motor (perpImpulse.z) and the limits (limitImpulse.x and .y); the rows
// across the slide along the frame x and y axes (perpImpulse.x and .y);
// the rotation lock (angularImpulse).
//
// Altered from Box3D's prismatic_joint.c.
// Theirs: which rows the joint has, their order and their arms.
// Ours: the block of the slide and what is kept.
// Their license is in LICENSES/MIT-box3d.txt.

#include "joint_solver.h"
#include "world_internal.h"

static const m3Quat s_identity = {0.0f, 0.0f, 0.0f, 1.0f};

static void PreparePrismatic(m3World* world, m3JointConstraint* c, const m3JointFrame* f)
{
    (void)world; // the frames from the common setup are all it needs
    (void)c;
    (void)f;
}

#define TRAVEL_ROWS (M3_JOINT_LIMIT | M3_JOINT_MOTOR | M3_JOINT_SPRING)

static void KeepPrismatic(m3JointConstraint* c, const m3JointPose* pose, const m3JointBodies* b)
{
    m3JointKept* kept = c->kept;
    m3JointFrames f = m3PoseFrames(c, pose);
    kept->frames = f;
    m3Vec3 along = m3FrameAxis(f.a, 2);
    kept->rows[0] = m3SlideRow(pose, along);
    kept->values[0] = m3Dot3(pose->gap, along);
    kept->masses[0] = (c->flags & TRAVEL_ROWS) != 0 ? m3RowMass(&kept->rows[0], b) : 0.0f;
    // The rotation lock and the two rows across the slide share B, and an
    // anchor far from B's center couples them almost fully: solved one
    // after the other, each undid most of the other's work.
    m3RowBlock* block = &kept->block;
    block->count = 5;
    block->rows[0] = m3TurnRow((m3Vec3){1.0f, 0.0f, 0.0f});
    block->rows[1] = m3TurnRow((m3Vec3){0.0f, 1.0f, 0.0f});
    block->rows[2] = m3TurnRow((m3Vec3){0.0f, 0.0f, 1.0f});
    block->rows[3] = m3SlideRow(pose, m3FrameAxis(f.a, 0));
    block->rows[4] = m3SlideRow(pose, m3FrameAxis(f.a, 1));
    m3FactorRowBlock(block, b);
}

static void WarmStartPrismatic(const m3JointConstraint* c, const m3JointPose* pose,
                               m3JointBodies* b)
{
    (void)pose; // the rows are kept
    const m3JointKept* kept = c->kept;
    const m3JointRow* along = &kept->rows[0];
    m3PushRow(along, b, c->springImpulse.x + c->perpImpulse.z);
    m3WarmStartLimits(along, c->limitImpulse.x, c->limitImpulse.y, b);
    m3PushTurn(b, c->angularImpulse);
    m3PushRow(&kept->block.rows[3], b, c->perpImpulse.x);
    m3PushRow(&kept->block.rows[4], b, c->perpImpulse.y);
}

static void SolvePrismatic(m3JointConstraint* c, const m3JointPose* pose, m3JointBodies* b,
                           const m3JointPass* pass)
{
    const m3JointKept* kept = c->kept;
    const m3JointFrames* f = &kept->frames;
    const m3JointRow* along = &kept->rows[0];
    float mass = kept->masses[0];
    float travel = kept->values[0];
    m3SolveDrive(along, mass, travel, c, b, pass, &c->springImpulse.x, &c->perpImpulse.z);
    if ((c->flags & M3_JOINT_LIMIT) != 0)
    {
        m3SolveLimits(along, mass, travel, c->lowerLimit, c->upperLimit, c->softness,
                      &c->limitImpulse.x, &c->limitImpulse.y, b, pass);
    }
    m3RowDrive unit = m3HeldDrive(c->softness, 1.0f, pass->biased);
    m3Vec3 error = pass->biased ? m3RotationError(f, s_identity) : (m3Vec3){0.0f, 0.0f, 0.0f};
    m3Vec3 turnBias = m3BlockBias(unit, error);
    const float bias[5] = {turnBias.x, turnBias.y, turnBias.z,
                           unit.bias * m3Dot3(pose->gap, m3FrameAxis(f->a, 0)),
                           unit.bias * m3Dot3(pose->gap, m3FrameAxis(f->a, 1))};
    float* const accumulated[5] = {&c->angularImpulse.x, &c->angularImpulse.y, &c->angularImpulse.z,
                                   &c->perpImpulse.x, &c->perpImpulse.y};
    m3SolveFactoredBlock(&kept->block, b, bias, unit, accumulated);
}

const m3JointKind m3_prismaticJointKind = {PreparePrismatic, WarmStartPrismatic, SolvePrismatic,
                                           KeepPrismatic};
