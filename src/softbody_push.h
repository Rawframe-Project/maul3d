// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// How soft bodies push the bodies they touch or hang on, inside a substep.

#ifndef MAUL3D_SRC_SOFTBODY_PUSH_H
#define MAUL3D_SRC_SOFTBODY_PUSH_H

#include "softbody_answer.h"
#include "softbody_cull.h"
#include "world_internal.h"

// Where a body stood and how it went before the first push of a substep, and the
// drifts that went with it.
typedef struct m3SoftStand
{
    int32_t body;
    m3Transform xf;
    m3Vec3 way;
    m3Quat turn;
    m3Vec3 v;     // linear velocity
    m3Vec3 w;     // angular velocity
    m3Vec3 lastV; // the two after the last answer
    m3Vec3 lastW;
} m3SoftStand;

// A particle that a shape of a dynamic body has pushed in this substep, or another
// particle, with one of the two anchored to a body.
typedef struct m3SoftMeet
{
    int32_t particle;
    int32_t shape; // or -1
    int32_t other; // the other particle, or -1
} m3SoftMeet;

// The bodies that soft bodies have moved in this substep.
typedef struct m3SoftMoved
{
    m3SoftStand* stands;
    int32_t count;
    int32_t pushes; // since the last answer
    bool answered;  // once at least in this substep
    m3SoftMeet* meets;
    int32_t meetCount;
    int32_t meetRoom; // what finds none is pushed again in the next substep only
} m3SoftMoved;

// The marks of a body in m3SoftStep.marks.
#define M3_SOFT_TOUCHED 1u // in this step: it is awake after it
#define M3_SOFT_MOVED   2u // in this substep: it is among the moved

// A substep as the soft bodies see it: its length, the drifts the contacts and
// joints measure by, which a push moves on, what was touched and moved, the shapes
// a particle may reach while it stays inside its soft body's box
// (softbody_cull.h), what holds the bodies (softbody_answer.h), and what a sweep
// over the edges works in (softbody_edges.h).
typedef struct m3SoftStep
{
    float h;
    float invH;
    m3Vec3* deltaPos;
    m3Quat* deltaRot;
    uint8_t* marks; // per body
    m3SoftMoved* moved;
    uint8_t* near; // per shape
    m3SoftBox* boxes;
    m3SoftAnswer* answer;
    struct m3SoftSweep* sweep;
} m3SoftStep;

// A push on a body at an arm from its center of mass, as mass times way.
typedef struct m3SoftPush
{
    int32_t body;
    m3Vec3 arm;
    m3Vec3 push;
} m3SoftPush;

// Whether pushes move the body: a dynamic one that takes part in the step. One
// that sleeps stands still in it. It is on no list of the step, so it would get
// a velocity and not move, and each particle in turn would push it by the whole
// way again.
M3_NODISCARD bool m3CanPush(const m3World* world, int32_t body);

// From a body's center of mass to a place.
m3Vec3 m3ArmTo(const m3World* world, int32_t body, m3Pos3 at);

// How far a push of one along n moves the body at the end of the arm.
float m3InvMassAt(const m3World* world, int32_t body, m3Vec3 arm, m3Vec3 n);

// Marks a body that a soft body touches, so that one that sleeps is awake after
// the step and moves with the next. A disabled one is left as it is.
void m3TouchBody(const m3World* world, const m3SoftStep* step, int32_t body);

// Pushes one body that m3CanPush at one or more places. It goes at once by what
// it is pushed, and its velocity is that way over the substep. So all that push it
// in a substep, particles, shapes and soft bodies alike, share one momentum: each
// finds it where the ones before have pushed it.
void m3PushBody(m3World* world, const m3SoftStep* step, const m3SoftPush* pushes, int32_t count);

// Notes who has met, so that they push again after the bodies have answered. The same
// two in a row are noted once.
void m3NoteMeet(const m3SoftStep* step, m3SoftMeet meet);

// Whether a body has been moved in this substep, so that its shapes may have come
// where none was looked for.
M3_NODISCARD bool m3IsMoved(const m3World* world, const m3SoftStep* step, int32_t shape);

// Lets the contacts and joints of the pushed bodies answer, and puts each body where
// it goes by what is left of the pushes: one that lies on the ground stays there.
// False if nothing holds any of them, or if no push since the last answer is worth
// one. If none in the substep was, the bodies go by their velocity in the next.
M3_NODISCARD bool m3AnswerPushes(m3World* world, const m3SoftStep* step);

// Ends the pushes of a substep.
void m3EndPushes(const m3SoftStep* step);

#endif // MAUL3D_SRC_SOFTBODY_PUSH_H
