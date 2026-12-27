// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// An anchored particle has no place of its own: it is where its body is. What
// an edge, a tet or the pressure would move it by, they move the body by. While
// the body was moved only after the soft body was done, and by all the way the
// particle had come, a light body was pushed further than it had to go, and
// further each time.

#include "softbody_hold.h"

#include "solver_math.h"

#include <string.h>

M3_NODISCARD static bool StillThere(const m3World* world, int32_t anchor)
{
    int32_t body = world->softBodies.softAnchorBody[anchor];
    return body >= 0 && world->bodies.bodyPool.alive[body] != 0 &&
           world->bodies.bodyPool.generations[body] == world->softBodies.softAnchorGen[anchor];
}

void m3TakeSoftHolds(const m3World* world, int32_t slot, m3SoftHolds* holds)
{
    holds->count = 0;
    holds->origin = world->softBodies.softPos[slot * M3_MAX_SOFTBODY_PARTICLES];
    holds->pull = (m3Pos3){0.0, 0.0, 0.0};
    holds->twist = (m3Pos3){0.0, 0.0, 0.0};
    memset(holds->of, m3_noHold, sizeof(holds->of));
    for (int32_t a = 0; a < world->softBodies.softAnchorCount[slot]; ++a)
    {
        int32_t anchor = slot * M3_MAX_SOFTBODY_ANCHORS + a;
        if (!StillThere(world, anchor))
        {
            continue;
        }
        m3SoftHold* hold = &holds->at[holds->count];
        hold->particle = world->softBodies.softAnchorParticle[anchor];
        hold->body = world->softBodies.softAnchorBody[anchor];
        hold->local = world->softBodies.softAnchorLocal[anchor];
        hold->moves = m3CanPush(world, hold->body);
        const m3Transform* xf = &world->bodies.transforms[hold->body];
        m3Vec3 to = m3RotateVec3(xf->q, hold->local);
        hold->place =
            (m3Pos3){xf->p.x + (double)to.x, xf->p.y + (double)to.y, xf->p.z + (double)to.z};
        hold->arm = m3ArmTo(world, hold->body, hold->place);
        hold->invInertia = m3WorldInvInertia(world, hold->body);
        hold->lead = 0;
        while (holds->at[hold->lead].body != hold->body)
        {
            hold->lead += 1;
        }
        M3_ASSERT(hold->particle >= 0 &&
                  hold->particle < world->softBodies.softParticleCount[slot]);
        holds->of[hold->particle] = (uint8_t)holds->count;
        holds->count += 1;
    }
}

// Where an anchor's body has its particle.
static m3Pos3 PlaceOn(const m3World* world, int32_t body, m3Vec3 local)
{
    const m3Transform* xf = &world->bodies.transforms[body];
    m3Vec3 at = m3RotateVec3(xf->q, local);
    return (m3Pos3){xf->p.x + (double)at.x, xf->p.y + (double)at.y, xf->p.z + (double)at.z};
}

static void PlaceOne(m3World* world, int32_t slot, const m3SoftHold* hold)
{
    world->softBodies.softPos[slot * M3_MAX_SOFTBODY_PARTICLES + hold->particle] =
        PlaceOn(world, hold->body, hold->local);
}

void m3PlaceHeld(m3World* world, int32_t slot, const m3SoftHolds* holds, const int32_t* particles,
                 int32_t count)
{
    for (int32_t i = 0; i < count; ++i)
    {
        uint8_t hold = holds->of[particles[i]];
        if (hold != m3_noHold)
        {
            PlaceOne(world, slot, &holds->at[hold]);
        }
    }
}

void m3PlaceAllHeld(m3World* world, int32_t slot, const m3SoftHolds* holds)
{
    for (int32_t a = 0; a < holds->count; ++a)
    {
        PlaceOne(world, slot, &holds->at[a]);
    }
}

// What a row does to one body: its gradients there and the sum of them and of
// their turns about the center of mass.
typedef struct Pull
{
    const m3SoftHold* lead;
    m3Vec3 along;
    m3Vec3 about;
    m3SoftPush at[M3_MAX_SOFTBODY_ANCHORS]; // for a push of one
    int32_t count;
} Pull;

// The row's gradients on the body of a lead, false without any.
M3_NODISCARD static bool Gather(const m3SoftHolds* holds, const m3SoftRow* row, int32_t lead,
                                Pull* pull)
{
    pull->lead = &holds->at[lead];
    pull->along = (m3Vec3){0.0f, 0.0f, 0.0f};
    pull->about = (m3Vec3){0.0f, 0.0f, 0.0f};
    pull->count = 0;
    for (int32_t i = 0; i < row->count; ++i)
    {
        uint8_t a = holds->of[row->particles[i]];
        if (a != m3_noHold && holds->at[a].lead == lead)
        {
            m3SoftPush* push = &pull->at[pull->count++];
            *push = (m3SoftPush){pull->lead->body, holds->at[a].arm, row->grads[i]};
            pull->along = m3Add3(pull->along, push->push);
            pull->about = m3Add3(pull->about, m3Cross3(push->arm, push->push));
        }
    }
    return pull->count > 0;
}

// The leads of the bodies a row holds on to, in the order of its particles.
static int32_t LeadsOf(const m3SoftHolds* holds, const m3SoftRow* row,
                       int32_t leads[M3_MAX_SOFTBODY_ANCHORS])
{
    int32_t count = 0;
    for (int32_t i = 0; i < row->count; ++i)
    {
        uint8_t a = holds->of[row->particles[i]];
        bool known = a == m3_noHold;
        for (int32_t k = 0; k < count && !known; ++k)
        {
            known = leads[k] == holds->at[a].lead;
        }
        if (!known)
        {
            leads[count++] = holds->at[a].lead;
        }
    }
    return count;
}

// The most one push of a row turns a body, in radians. The row takes the body to go
// straight on as it begins to turn, so a push that would whirl a light body round by a
// particle far from its middle throws that particle somewhere else, and the next push
// throws it further. What is left of the row is met by those that follow.
static const float k_mostTurn = 0.1f;

// How far a push of one meets the row, and the most it turns any of the bodies.
static float GivesBy(const m3World* world, int32_t slot, const m3SoftHolds* holds,
                     const m3SoftRow* row, const int32_t* leads, int32_t leadCount, float* turns)
{
    const float* invMass = &world->softBodies.softInvMass[slot * M3_MAX_SOFTBODY_PARTICLES];
    float gives = 0.0f;
    *turns = 0.0f;
    for (int32_t i = 0; i < row->count; ++i)
    {
        int32_t p = row->particles[i];
        gives +=
            holds->of[p] == m3_noHold ? invMass[p] * m3Dot3(row->grads[i], row->grads[i]) : 0.0f;
    }
    for (int32_t k = 0; k < leadCount; ++k)
    {
        Pull pull;
        if (Gather(holds, row, leads[k], &pull) && pull.lead->moves)
        {
            m3Vec3 turn = m3MulMV3(pull.lead->invInertia, pull.about);
            gives += world->bodies.invMass[pull.lead->body] * m3Dot3(pull.along, pull.along) +
                     m3Dot3(pull.about, turn);
            *turns = m3MaxF(*turns, m3Length3(turn));
        }
    }
    return gives;
}

// The bodies' part of a push.
static void PushBodies(m3World* world, const m3SoftStep* step, const m3SoftHolds* holds,
                       const m3SoftRow* row, const int32_t* leads, int32_t leadCount, float push)
{
    for (int32_t k = 0; k < leadCount; ++k)
    {
        Pull pull;
        if (Gather(holds, row, leads[k], &pull) && pull.lead->moves)
        {
            for (int32_t i = 0; i < pull.count; ++i)
            {
                pull.at[i].push = m3MulSV3(push, pull.at[i].push);
            }
            m3PushBody(world, step, pull.at, pull.count);
        }
        m3TouchBody(world, step, pull.lead->body);
    }
}

void m3SolveHeldRow(m3World* world, const m3SoftStep* step, int32_t slot, m3SoftHolds* holds,
                    const m3SoftRow* row)
{
    int32_t leads[M3_MAX_SOFTBODY_ANCHORS];
    int32_t leadCount = LeadsOf(holds, row, leads);
    float turns;
    float gives = GivesBy(world, slot, holds, row, leads, leadCount, &turns);
    if (!(gives > 1.0e-9f))
    {
        return;
    }
    float given = row->total != NULL ? *row->total : 0.0f;
    float push = (-row->error - row->compliance * given) / (gives + row->compliance);
    float turn = turns * m3AbsF(push);
    push = turn > k_mostTurn ? push * (k_mostTurn / turn) : push;
    if (row->total != NULL)
    {
        *row->total += push;
    }
    int32_t base = slot * M3_MAX_SOFTBODY_PARTICLES;
    for (int32_t i = 0; i < row->count; ++i)
    {
        int32_t p = row->particles[i];
        m3Pos3* at = &world->softBodies.softPos[base + p];
        m3Vec3 g = row->grads[i];
        if (holds->of[p] == m3_noHold)
        {
            float way = push * world->softBodies.softInvMass[base + p];
            at->x += (double)(way * g.x);
            at->y += (double)(way * g.y);
            at->z += (double)(way * g.z);
            continue;
        }
        const m3SoftHold* hold = &holds->at[holds->of[p]];
        if (!hold->moves)
        {
            continue;
        }
        // The others got the opposite of what the held ones give their bodies.
        double r[3] = {hold->place.x - holds->origin.x, hold->place.y - holds->origin.y,
                       hold->place.z - holds->origin.z};
        double f[3] = {(double)(push * g.x), (double)(push * g.y), (double)(push * g.z)};
        holds->pull = (m3Pos3){holds->pull.x - f[0], holds->pull.y - f[1], holds->pull.z - f[2]};
        holds->twist.x -= r[1] * f[2] - r[2] * f[1];
        holds->twist.y -= r[2] * f[0] - r[0] * f[2];
        holds->twist.z -= r[0] * f[1] - r[1] * f[0];
    }
    PushBodies(world, step, holds, row, leads, leadCount, push);
}

void m3PlaceAnchored(m3World* world)
{
    m3SoftBodies* soft = &world->softBodies;
    for (int32_t slot = 0; slot < soft->softPool.maxIndex; ++slot)
    {
        for (int32_t a = 0; soft->softPool.alive[slot] != 0 && a < soft->softAnchorCount[slot]; ++a)
        {
            int32_t anchor = slot * M3_MAX_SOFTBODY_ANCHORS + a;
            if (StillThere(world, anchor))
            {
                soft->softPos[slot * M3_MAX_SOFTBODY_PARTICLES + soft->softAnchorParticle[anchor]] =
                    PlaceOn(world, soft->softAnchorBody[anchor], soft->softAnchorLocal[anchor]);
            }
        }
    }
}

m3SoftEnd m3TakeEnd(m3World* world, int32_t slot, int32_t particle)
{
    m3SoftBodies* soft = &world->softBodies;
    m3SoftEnd end = {.particle = slot * M3_MAX_SOFTBODY_PARTICLES + particle, .body = -1};
    // The last of two anchors holds the particle, as in m3TakeSoftHolds.
    for (int32_t a = soft->softAnchorCount[slot] - 1; a >= 0 && end.body < 0; --a)
    {
        int32_t anchor = slot * M3_MAX_SOFTBODY_ANCHORS + a;
        if (soft->softAnchorParticle[anchor] == particle && StillThere(world, anchor))
        {
            end.body = soft->softAnchorBody[anchor];
            end.local = soft->softAnchorLocal[anchor];
            end.moves = m3CanPush(world, end.body);
            soft->softPos[end.particle] = PlaceOn(world, end.body, end.local);
        }
    }
    return end;
}

float m3EndGives(const m3World* world, const m3SoftEnd* end, m3Vec3 n)
{
    if (end->body < 0)
    {
        return world->softBodies.softInvMass[end->particle];
    }
    m3Vec3 arm = m3ArmTo(world, end->body, world->softBodies.softPos[end->particle]);
    return end->moves ? m3InvMassAt(world, end->body, arm, n) : 0.0f;
}

void m3MoveEnd(m3World* world, const m3SoftStep* step, const m3SoftEnd* end, m3Vec3 way,
               float gives, float all)
{
    m3Pos3* at = &world->softBodies.softPos[end->particle];
    if (end->body < 0)
    {
        m3Vec3 part = m3MulSV3(gives / all, way);
        at->x += (double)part.x;
        at->y += (double)part.y;
        at->z += (double)part.z;
        return;
    }
    m3TouchBody(world, step, end->body);
    if (end->moves)
    {
        m3SoftPush push = {end->body, m3ArmTo(world, end->body, *at), m3MulSV3(1.0f / all, way)};
        m3PushBody(world, step, &push, 1);
        *at = PlaceOn(world, end->body, end->local);
    }
}
