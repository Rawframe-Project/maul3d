// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// What holds the bodies that soft bodies push, their contacts and joints, answers
// within the substep. So a light crate between a jelly and the ground hands on what
// the jelly pushes it by, and each push goes through a real impulse: the ground or
// a joint takes it as far as it can, and a motor or a joint that breaks feels it.

#ifndef MAUL3D_SRC_SOFTBODY_ANSWER_H
#define MAUL3D_SRC_SOFTBODY_ANSWER_H

#include "contact_constraint.h"
#include "contact_solver.h"
#include "joint_order.h"
#include "world_internal.h"

// The contacts and joints of a step, and by body where each is worked on: a group of
// eight contacts of a color, or a unit of the joints' order. Nothing is linked before
// the first body asks, since most steps push none.
typedef struct m3SoftAnswer
{
    const m3ContactPlan* contacts;
    m3JointConstraint* joints;
    const m3JointOrder* order;
    int32_t jointCount;
    bool linked;
    int32_t* heads;  // per body: its first link, or -1
    int32_t* nexts;  // two per contact and per joint, for side A and side B
    int32_t* places; // per contact and per joint: the work that has it
    int32_t* works;  // those found for the bodies pushed
    uint8_t* found;  // per work
    // What the contacts found in this substep pushed by before.
    m3ContactPush* before;
    int32_t* noted;
    uint8_t* isNoted; // per work
    int32_t notedCount;
    int32_t pushCount;
    int32_t* queue; // per body
    uint8_t* seen;  // per body
} m3SoftAnswer;

// The scratch m3TakeAnswer takes, for m3StepScratchBytes.
int64_t m3AnswerScratchBytes(int64_t bodies, int64_t pairs, int64_t joints);

// Room for all of it. False on a short scratch, which the world's sizing rules out.
M3_NODISCARD bool m3TakeAnswer(m3World* world, m3SoftAnswer* answer);

// Starts and ends a list of bodies.
void m3AskFor(const m3World* world, m3SoftAnswer* answer, int32_t body, int32_t* count);

// Solves the contacts and joints of the count bodies asked for, and of those next to
// them, without pushing overlap out. False if they have none.
M3_NODISCARD bool m3AnswerPushed(m3World* world, m3SoftAnswer* answer, int32_t count, float h,
                                 float invH);

// Ends the answers of a substep. The contacts push again as before them: the next
// substep begins without the soft bodies, and a load that is not there yet would
// throw a light body up from the ground.
void m3EndAnswers(m3SoftAnswer* answer);

// The joints of a body keep nothing of the pose they were solved at, as it has moved.
void m3ForgetPoses(m3SoftAnswer* answer, int32_t body);

#endif // MAUL3D_SRC_SOFTBODY_ANSWER_H
