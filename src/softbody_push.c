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
    return body >= 0 && world->bodies.types[body] == (uint8_t)m3_dynamicBody &&
           world->bodies.invMass[body] > 0.0f;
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

void m3PushBody(m3World* world, const m3SoftStep* step, const m3SoftPush* pushes, int32_t count)
{
    int32_t body = pushes[0].body;
    m3Vec3 v = world->bodies.linearVelocities[body];
    m3Vec3 w = world->bodies.angularVelocities[body];
    for (int32_t i = 0; i < count; ++i)
    {
        m3PushHeld(world, body, step->invH, pushes[i].push, pushes[i].arm);
    }
    step->touched[body] = 1;
    if (world->bodies.awake[body] != 0)
    {
        m3NudgeBody(world, body, m3MulSV3(step->h, m3Sub3(world->bodies.linearVelocities[body], v)),
                    m3MulSV3(step->h, m3Sub3(world->bodies.angularVelocities[body], w)),
                    &step->deltaPos[body], &step->deltaRot[body]);
    }
}
