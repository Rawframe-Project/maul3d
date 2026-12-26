// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The order in which a step solves its joints, and its passes over them.

#ifndef MAUL3D_SRC_JOINT_ORDER_H
#define MAUL3D_SRC_JOINT_ORDER_H

#include "joint_lanes.h"
#include "joint_solver.h"

// The joints of a step stand in waves: a joint is in the wave after the last
// one before it that shares a dynamic body with it. So the joints of a wave
// share none and run in any order on any thread, and every body sees its joints
// in the order of their slots, to the same bits as one after the other. What
// would come after M3_JOINT_WAVES waves, in a long chain, comes last, in the
// order of the slots.
#define M3_JOINT_WAVES 24

// A wave of fewer joints than these does not gain enough from workers to pay
// for bringing them together. Such waves at the end run as one piece.
#define M3_JOINT_WAVE_LEAST 64

// A wave's joints are solved as units: eight at once, while there are eight of
// a kind that has the form (joint_lanes.h) with the same flags, and the rest
// one by one.
typedef struct m3JointOrder
{
    int32_t* units;      // a joint's place in the step's list, or ~ that of its eight
    m3JointLanes* lanes; // the eights
    m3JointKept* kept;   // of the joints that are solved alone, in the units' order
    int32_t laneCount;
    int32_t inOrder; // the joints of the last piece
    // Where the units of each wave start, those of the piece that runs in order,
    // and the end. Without the host's task hooks all run in order.
    int32_t starts[M3_JOINT_WAVES + 2];
} m3JointOrder;

// The scratch m3OrderJoints takes, for m3StepScratchBytes.
int64_t m3JointOrderScratchBytes(int64_t bodies, int64_t joints);

// Also gives each joint that no eight takes its room to keep what a pose has. False
// on a short scratch, which the world's sizing rules out.
M3_NODISCARD bool m3OrderJoints(m3World* world, m3JointConstraint* joints, int32_t count,
                                m3JointOrder* out);

// The passes over the units from begin to end.
void m3WarmStartJoints(m3World* world, m3JointConstraint* joints, const m3JointOrder* order,
                       int32_t begin, int32_t end, const m3Vec3* deltaPos, const m3Quat* deltaRot);
void m3SolveJoints(m3World* world, m3JointConstraint* joints, const m3JointOrder* order,
                   int32_t begin, int32_t end, const m3Vec3* deltaPos, const m3Quat* deltaRot,
                   const m3JointPass* pass);

// Drops what the joints keep of their bodies' places, after something other than
// the positions pass has moved some of those.
void m3ForgetJointPoses(const m3JointOrder* order, m3JointConstraint* joints, int32_t count);

// Writes the impulses of the eights back to their joints.
void m3FinishJointOrder(const m3JointOrder* order, m3JointConstraint* joints);

#endif // MAUL3D_SRC_JOINT_ORDER_H
