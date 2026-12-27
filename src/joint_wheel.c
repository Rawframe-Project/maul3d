// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
// Copyright (c) 2025 Erin Catto (Box3D)
//
// The wheel joint: a suspension strut with a spinning, optionally
// steered wheel. In the joint frame, z is the axle, x the suspension
// slide and y the fore-aft direction; all turn with A.
//
// Rows in order: the suspension spring and travel limits along x, the
// spin motor about the axle, the alignment that keeps the axle in the
// chassis frame (with steering on, only its y part stays locked and the
// strut twist becomes a soft drive toward the steer angle), and the rows
// that keep the wheel center on the strut line along y and z.
//
// Slots: the rows across the strut (impulse.x and .y), the alignment
// (perpImpulse.x and .y), the spin motor (perpImpulse.z), the travel
// limits (limitImpulse.x and .y), the suspension spring
// (springImpulse.x) and the steering drive (springImpulse.y).
//
// Altered from Box3D's wheel_joint.c.
// Theirs: which rows the joint has.
// Ours: the block of the strut and what is kept.
// Their license is in LICENSES/MIT-box3d.txt.

#include "joint_solver.h"
#include "solver_math.h"
#include "world_internal.h"

static void PrepareWheel(m3World* world, m3JointConstraint* c, const m3JointFrame* f)
{
    if ((c->flags & M3_JOINT_STEER) != 0)
    {
        // The steering drive keeps its stiffness, damping and budget in
        // the rotation target slots, which a wheel never uses otherwise,
        // and its angle in the motor z slot.
        int32_t j = f->joint;
        c->steerSoft =
            m3MakeSoft(world->joints.jointTargetQ[j].x, world->joints.jointTargetQ[j].y, f->h);
        c->steerTarget = world->joints.jointMotor[j].z;
        c->steerBudget = world->joints.jointTargetQ[j].z;
    }
}

enum
{
    k_strut, // along the suspension slide: the places of the rows kept
    k_spin   // about the axle
};

M3_NODISCARD static bool Steers(const m3JointConstraint* c)
{
    return (c->flags & M3_JOINT_STEER) != 0;
}

static void KeepWheel(m3JointConstraint* c, const m3JointPose* pose, const m3JointBodies* b)
{
    m3JointKept* kept = c->kept;
    m3JointFrames f = m3PoseFrames(c, pose);
    kept->frames = f;
    m3Vec3 along = m3FrameAxis(f.a, 0);
    kept->rows[k_strut] = m3SlideRow(pose, along);
    kept->values[k_strut] = m3Dot3(pose->gap, along);
    kept->rows[k_spin] = m3TurnRow(m3FrameAxis(f.a, 2));
    kept->masses[k_strut] = (c->flags & (M3_JOINT_SPRING | M3_JOINT_LIMIT)) != 0
                                ? m3RowMass(&kept->rows[k_strut], b)
                                : 0.0f;
    kept->masses[k_spin] =
        (c->flags & M3_JOINT_MOTOR) != 0 ? m3RowMass(&kept->rows[k_spin], b) : 0.0f;
    // The axle's alignment, or with steering its one lock, and the two rows
    // across the strut, fore-aft and along the axle, share the wheel, solved
    // as one block: a strut far from the wheel's center couples them almost
    // fully.
    m3RowBlock* block = &kept->block;
    int32_t count = 0;
    for (int32_t k = Steers(c) ? 1 : 0; k < 2; ++k)
    {
        block->rows[count++] = m3TurnRow(m3RelativeGradient(&f, k));
    }
    block->rows[count++] = m3SlideRow(pose, m3FrameAxis(f.a, 1));
    block->rows[count++] = m3SlideRow(pose, m3FrameAxis(f.a, 2));
    block->count = count;
    m3FactorRowBlock(block, b);
}

static void WarmStartWheel(const m3JointConstraint* c, const m3JointPose* pose, m3JointBodies* b)
{
    (void)pose; // the rows are kept
    const m3JointKept* kept = c->kept;
    const m3JointRow* row = kept->block.rows;
    m3PushRow(&kept->rows[k_strut], b, c->springImpulse.x);
    m3WarmStartLimits(&kept->rows[k_strut], c->limitImpulse.x, c->limitImpulse.y, b);
    m3PushRow(&kept->rows[k_spin], b, c->perpImpulse.z);
    if (!Steers(c))
    {
        m3PushRow(row++, b, c->perpImpulse.x);
        m3PushRow(row++, b, c->perpImpulse.y);
    }
    else
    {
        m3JointRow steer = m3TurnRow(m3FrameAxis(kept->frames.a, 0));
        m3PushRow(row++, b, c->perpImpulse.y);
        m3PushRow(&steer, b, c->springImpulse.y);
    }
    m3PushRow(row, b, c->impulse.x);
    m3PushRow(row + 1, b, c->impulse.y);
}

// With steering on: the twist about the strut, 2 atan2(x, w) of the
// relative rotation whatever the axle's spin, is driven softly toward the
// steer angle, and the alignment's y lock joins the strut block.
static void SolveSteer(m3JointConstraint* c, const m3JointFrames* f, m3JointBodies* b,
                       const m3JointPass* pass)
{
    m3JointRow steer = m3TurnRow(m3FrameAxis(f->a, 0));
    float twist = 2.0f * m3Atan2(f->rel.x, f->rel.w);
    float budget = c->steerBudget > 0.0f ? c->steerBudget * pass->h : M3_ROW_FREE;
    m3SolveRow(&steer, b, m3SpringDrive(c->steerSoft, twist - c->steerTarget), &c->springImpulse.y,
               -budget, budget);
}

static void SolveWheel(m3JointConstraint* c, const m3JointPose* pose, m3JointBodies* b,
                       const m3JointPass* pass)
{
    const m3JointKept* kept = c->kept;
    const m3JointFrames* f = &kept->frames;
    const m3JointRow* strut = &kept->rows[k_strut];
    float mass = kept->masses[k_strut];
    float travel = kept->values[k_strut];
    if ((c->flags & M3_JOINT_SPRING) != 0)
    {
        m3SolveRowOfMass(strut, mass, b, m3SpringDrive(c->springSoft, travel - c->target),
                         &c->springImpulse.x, -M3_ROW_FREE, M3_ROW_FREE);
    }
    if ((c->flags & M3_JOINT_MOTOR) != 0)
    {
        float budget = c->maxMotorEffort * pass->h;
        m3SolveRowOfMass(&kept->rows[k_spin], kept->masses[k_spin], b, m3RigidDrive(-c->motorSpeed),
                         &c->perpImpulse.z, -budget, budget);
    }
    if ((c->flags & M3_JOINT_LIMIT) != 0)
    {
        m3SolveLimits(strut, mass, travel, c->lowerLimit, c->upperLimit, c->softness,
                      &c->limitImpulse.x, &c->limitImpulse.y, b, pass);
    }
    if (Steers(c))
    {
        SolveSteer(c, f, b, pass);
    }
    m3RowDrive unit = m3HeldDrive(c->softness, 1.0f, pass->biased);
    float bias[4];
    float* accumulated[4];
    int32_t count = 0;
    for (int32_t k = Steers(c) ? 1 : 0; k < 2; ++k)
    {
        bias[count] = unit.bias * (k == 0 ? f->rel.x : f->rel.y);
        accumulated[count++] = m3Component(&c->perpImpulse, k);
    }
    for (int32_t k = 0; k < 2; ++k)
    {
        bias[count] = unit.bias * m3Dot3(pose->gap, m3FrameAxis(f->a, 1 + k));
        accumulated[count++] = m3Component(&c->impulse, k);
    }
    m3SolveFactoredBlock(&kept->block, b, bias, unit, accumulated);
}

const m3JointKind m3_wheelJointKind = {PrepareWheel, WarmStartWheel, SolveWheel, KeepWheel};
