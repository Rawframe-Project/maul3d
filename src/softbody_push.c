// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// A soft body and a rigid one that push each other share the way between them
// by how light each is where they meet. If the soft body took all of it and the
// body only got the momentum, a light body would come out faster than the two
// ever were: a block on a ball of 2 kg pushed it to 50 m/s.

#include "softbody_push.h"

#include "body_state.h"
#include "integrate.h"
#include "solver_math.h"

bool m3CanPush(const m3World* world, int32_t body)
{
    return world->bodies.types[body] == (uint8_t)m3_dynamicBody &&
           world->bodies.bodyEnabled[body] != 0 && world->bodies.awake[body] != 0 &&
           world->bodies.invMass[body] > 0.0f;
}

void m3TouchBody(const m3World* world, const m3SoftStep* step, int32_t body)
{
    if (world->bodies.types[body] == (uint8_t)m3_dynamicBody &&
        world->bodies.bodyEnabled[body] != 0)
    {
        step->marks[body] |= M3_SOFT_TOUCHED;
    }
}

m3Vec3 m3ArmTo(const m3World* world, int32_t body, m3Pos3 at)
{
    const m3Transform* xf = &world->bodies.transforms[body];
    m3Vec3 rlc = m3RotateVec3(xf->q, world->bodies.localCenters[body]);
    return (m3Vec3){(float)(at.x - xf->p.x) - rlc.x, (float)(at.y - xf->p.y) - rlc.y,
                    (float)(at.z - xf->p.z) - rlc.z};
}

float m3InvMassAt(const m3World* world, int32_t body, m3Vec3 arm, m3Vec3 n)
{
    m3Vec3 turn = m3Cross3(arm, n);
    return world->bodies.invMass[body] * m3Dot3(n, n) +
           m3Dot3(turn, m3MulMV3(m3WorldInvInertia(world, body), turn));
}

// Notes where a body stands before it is pushed for the first time in a substep.
static void NoteStand(const m3World* world, const m3SoftStep* step, int32_t body)
{
    if ((step->marks[body] & M3_SOFT_MOVED) == 0u)
    {
        step->marks[body] |= M3_SOFT_TOUCHED | M3_SOFT_MOVED;
        step->moved->stands[step->moved->count] =
            (m3SoftStand){body,
                          world->bodies.transforms[body],
                          step->deltaPos[body],
                          step->deltaRot[body],
                          world->bodies.linearVelocities[body],
                          world->bodies.angularVelocities[body],
                          world->bodies.linearVelocities[body],
                          world->bodies.angularVelocities[body]};
        step->moved->count += 1;
    }
}

void m3PushBody(m3World* world, const m3SoftStep* step, const m3SoftPush* pushes, int32_t count)
{
    int32_t body = pushes[0].body;
    NoteStand(world, step, body);
    step->moved->pushes += 1;
    m3Vec3 v = world->bodies.linearVelocities[body];
    m3Vec3 w = world->bodies.angularVelocities[body];
    for (int32_t i = 0; i < count; ++i)
    {
        m3PushHeld(world, body, step->invH, pushes[i].push, pushes[i].arm);
    }
    m3NudgeBody(world, body, m3MulSV3(step->h, m3Sub3(world->bodies.linearVelocities[body], v)),
                m3MulSV3(step->h, m3Sub3(world->bodies.angularVelocities[body], w)),
                &step->deltaPos[body], &step->deltaRot[body]);
}

void m3NoteMeet(const m3SoftStep* step, m3SoftMeet meet)
{
    m3SoftMoved* moved = step->moved;
    int32_t last = moved->meetCount - 1;
    bool isNoted = last >= 0 && moved->meets[last].particle == meet.particle &&
                   moved->meets[last].shape == meet.shape && moved->meets[last].other == meet.other;
    if (!isNoted && moved->meetCount < moved->meetRoom)
    {
        moved->meets[moved->meetCount++] = meet;
    }
}

bool m3IsMoved(const m3World* world, const m3SoftStep* step, int32_t shape)
{
    return step->moved->count > 0 &&
           (step->marks[world->shapes.shapeBody[shape]] & M3_SOFT_MOVED) != 0u;
}

// Whether the pushes since the last answer took any body further than 0.02 mm. The
// weight of a cape of 1 kg takes the one of 60 kg who wears it 0.003 mm further in a
// substep of 1/240 s, which needs no rounds.
M3_NODISCARD static bool WorthAnAnswer(const m3World* world, const m3SoftStep* step)
{
    const float least = 2.0e-5f;
    bool worth = false;
    for (int32_t i = 0; i < step->moved->count && !worth; ++i)
    {
        const m3SoftStand* stand = &step->moved->stands[i];
        m3Vec3 v = m3Sub3(world->bodies.linearVelocities[stand->body], stand->lastV);
        m3Vec3 w = m3Sub3(world->bodies.angularVelocities[stand->body], stand->lastW);
        worth =
            step->h * (m3Length3(v) + world->bodies.maxExtents[stand->body] * m3Length3(w)) > least;
    }
    return worth;
}

bool m3AnswerPushes(m3World* world, const m3SoftStep* step)
{
    m3Bodies* bodies = &world->bodies;
    m3SoftMoved* moved = step->moved;
    bool worth = WorthAnAnswer(world, step);
    int32_t asked = 0;
    for (int32_t i = 0; i < moved->count; ++i)
    {
        // The rows were set up for where the bodies stood.
        const m3SoftStand* stand = &moved->stands[i];
        bodies->transforms[stand->body] = stand->xf;
        step->deltaPos[stand->body] = stand->way;
        step->deltaRot[stand->body] = stand->turn;
        if (worth)
        {
            m3AskFor(world, step->answer, stand->body, &asked);
        }
    }
    bool held = worth && m3AnswerPushed(world, step->answer, asked, step->h, step->invH);
    moved->answered = moved->answered || worth;
    for (int32_t i = 0; moved->answered && i < moved->count; ++i)
    {
        m3SoftStand* stand = &moved->stands[i];
        int32_t body = stand->body;
        stand->lastV = bodies->linearVelocities[body];
        stand->lastW = bodies->angularVelocities[body];
        m3NudgeBody(world, body, m3MulSV3(step->h, m3Sub3(stand->lastV, stand->v)),
                    m3MulSV3(step->h, m3Sub3(stand->lastW, stand->w)), &step->deltaPos[body],
                    &step->deltaRot[body]);
    }
    return held;
}

void m3EndPushes(const m3SoftStep* step)
{
    for (int32_t i = 0; i < step->moved->count; ++i)
    {
        int32_t body = step->moved->stands[i].body;
        step->marks[body] &= (uint8_t)~M3_SOFT_MOVED;
        m3ForgetPoses(step->answer, body);
    }
    step->moved->count = 0;
    step->moved->meetCount = 0;
    step->moved->answered = false;
    m3EndAnswers(step->answer);
}
