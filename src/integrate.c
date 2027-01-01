// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
// Copyright (c) 2025 Erin Catto (Box3D)
//
// Integration: the mover list, velocities and poses.
//
// Altered from Box3D's solver.c.
// Theirs: how forces, gravity and damping go into a velocity.
// Ours: the turn, wind, water, locks and what is held within limits.
// Their license is in LICENSES/MIT-box3d.txt.

#include "integrate.h"

#include "body_state.h"
#include "moving.h"
#include "rigid_flow.h"
#include "rigid_flow_wide.h"
#include "solver_math.h"
#include "world_internal.h"

#include <float.h>
#include <math.h>

void m3TurnTargets(m3World* world, float dt)
{
    float servoInvDt = 1.0f / dt;
    m3Bodies* bodies = &world->bodies;
    M3_EACH_MOVING(world, i, 0, bodies->bodyPool.maxIndex)
    {
        if (bodies->bodyEnabled[i] == 0 || bodies->types[i] != (uint8_t)m3_kinematicBody ||
            bodies->bodyHasTarget[i] == 0)
        {
            continue;
        }
        const m3Transform* now = &bodies->transforms[i];
        const m3Transform* want = &bodies->bodyTarget[i];
        bodies->linearVelocities[i] = (m3Vec3){(float)(want->p.x - now->p.x) * servoInvDt,
                                               (float)(want->p.y - now->p.y) * servoInvDt,
                                               (float)(want->p.z - now->p.z) * servoInvDt};
        m3Quat dq = m3MulQuat(want->q, (m3Quat){-now->q.x, -now->q.y, -now->q.z, now->q.w});
        if (dq.w < 0.0f)
        {
            dq = (m3Quat){-dq.x, -dq.y, -dq.z, -dq.w};
        }
        bodies->angularVelocities[i] = m3MulSV3(2.0f * servoInvDt, (m3Vec3){dq.x, dq.y, dq.z});
        bodies->bodyHasTarget[i] = 0;
    }
}

// The mover list: awake dynamics and kinematics in ascending slot order, the
// bodies the substep loops touch. Returns the mover count.
int32_t m3BuildMovers(const m3World* world, int32_t* movers)
{
    int32_t moverCount = 0;
    M3_EACH_MOVING(world, i, 0, world->bodies.bodyPool.maxIndex)
    {
        if (world->bodies.bodyEnabled[i] != 0) // disabled bodies vanish from the step
        {
            movers[moverCount] = i;
            moverCount += 1;
        }
    }
    return moverCount;
}

// v plus an increment whose float sum left float range, which the
// integrator takes again in double, exact, where every finite input stays
// finite, and holds within M3_SPEED_LIMIT along its direction, the limit
// the mover caps apply next. A double increment within it, as when float
// terms that overflowed cancel, is kept as it is. An increment without a
// direction, from an input that is not finite itself, is dropped. So a
// velocity a drag or damping factor multiplies is always finite, and a
// factor of zero leaves zero, never a NaN.
static m3Vec3 AddHeld(m3Vec3 v, double x, double y, double z)
{
    double length = sqrt(x * x + y * y + z * z);
    if (!(length > 0.0) || !(length <= DBL_MAX))
    {
        return v;
    }
    double k = length > (double)M3_SPEED_LIMIT ? (double)M3_SPEED_LIMIT / length : 1.0;
    return m3Add3(v, (m3Vec3){(float)(k * x), (float)(k * y), (float)(k * z)});
}

// v + s f in float, as the step has always added it; only a sum that
// leaves float range takes AddHeld instead, so a step whose arithmetic
// stays finite keeps its bits.
static m3Vec3 AddLinear(m3Vec3 v, float s, m3Vec3 f)
{
    m3Vec3 sum = m3Add3(v, m3MulSV3(s, f));
    if (m3FiniteV3(sum))
    {
        return sum;
    }
    return AddHeld(v, (double)s * (double)f.x, (double)s * (double)f.y, (double)s * (double)f.z);
}

// w + h I t, I a world inverse inertia, held as AddLinear holds it.
static m3Vec3 AddAngular(m3Vec3 w, float h, const m3Mat3* inv, m3Vec3 t)
{
    m3Vec3 sum = m3Add3(w, m3MulSV3(h, m3MulMV3(*inv, t)));
    if (m3FiniteV3(sum))
    {
        return sum;
    }
    double x = (double)t.x;
    double y = (double)t.y;
    double z = (double)t.z;
    return AddHeld(
        w, (double)h * ((double)inv->cx.x * x + (double)inv->cy.x * y + (double)inv->cz.x * z),
        (double)h * ((double)inv->cx.y * x + (double)inv->cy.y * y + (double)inv->cz.y * z),
        (double)h * ((double)inv->cx.z * x + (double)inv->cy.z * y + (double)inv->cz.z * z));
}

void m3IntegrateVelocities(m3World* world, const int32_t* movers, int32_t begin, int32_t end,
                           const m3Buoyancy* buoy, float h)
{
    // Integrate velocities (fixed body order): gravity, damping.
    bool windy = world->windDrag > 0.0f && world->windSpeed > 0.0f;
    m3Vec3 wind = windy ? m3WindVelocity(world) : (m3Vec3){0.0f, 0.0f, 0.0f};
    for (int32_t m = begin; m < end; ++m)
    {
        int32_t i = movers[m];
        if (world->bodies.types[i] != (uint8_t)m3_dynamicBody)
        {
            continue; // kinematics ride the list for positions only
        }
        m3Vec3 v = world->bodies.linearVelocities[i];
        m3Vec3 w = world->bodies.angularVelocities[i];
        v = m3Add3(v, m3MulSV3(h * world->bodies.gravityScales[i], world->gravity));
        // Host forces and torques integrate beside
        // gravity, every substep, so a force held for one step
        // delivers exactly force times dt.
        v = AddLinear(v, h * world->bodies.invMass[i], world->bodies.bodyForce[i]);
        if (world->bodies.bodyTorque[i].x != 0.0f || world->bodies.bodyTorque[i].y != 0.0f ||
            world->bodies.bodyTorque[i].z != 0.0f)
        {
            m3Mat3 inv = m3WorldInvInertia(world, i);
            w = AddAngular(w, h, &inv, world->bodies.bodyTorque[i]);
        }
        if (buoy->active > 0 && (buoy->lin[m] > 0.0f || buoy->force[m].y != 0.0f ||
                                 buoy->force[m].x != 0.0f || buoy->force[m].z != 0.0f))
        {
            // The water field: buoyant impulse, torque
            // about the submerged centroid, then drag pulls the
            // RELATIVE velocity toward the flow (the damping
            // recipe, recentered on the current).
            v = AddLinear(v, h * world->bodies.invMass[i], buoy->force[m]);
            m3Mat3 inv = m3WorldInvInertia(world, i);
            w = AddAngular(w, h, &inv, buoy->torque[m]);
            m3Vec3 rel = m3Sub3(v, buoy->flow[m]);
            v = m3Add3(buoy->flow[m], m3MulSV3(1.0f / (1.0f + h * buoy->lin[m]), rel));
            w = m3MulSV3(1.0f / (1.0f + h * buoy->ang[m]), w);
        }
        if (windy && world->bodies.windAreas[i] > 0.0f)
        {
            // The wind pulls the velocity toward its own at a rate of the
            // drag times the area over the mass, the damping recipe
            // recentered on the wind as for the water's flow: a light
            // body with a broad face drifts sooner than a dense one.
            float rate = world->windDrag * world->bodies.windAreas[i] * world->bodies.invMass[i];
            m3Vec3 rel = m3Sub3(v, wind);
            v = m3Add3(wind, m3MulSV3(1.0f / (1.0f + h * rate), rel));
        }
        v = m3MulSV3(1.0f / (1.0f + h * world->bodies.linearDamping[i]), v);
        w = m3MulSV3(1.0f / (1.0f + h * world->bodies.angularDamping[i]), w);
        // Safety caps: a degenerate setup is held here instead of
        // pumping speed into infinity.
        v = m3CapSpeed(v, world->maximumLinearSpeed);
        // The angular cap is waived for bodies that allow fast
        // rotation (bodyLocks bit 6); m3CapMoverSpeeds still holds them
        // within the speed limit. Its default sits far above any real
        // tumbling.
        if ((world->bodies.bodyLocks[i] & M3_LOCKS_ALLOW_FAST_ROTATION) == 0)
        {
            w = m3CapSpeed(w, world->maximumAngularSpeed);
        }
        world->bodies.linearVelocities[i] = v;
        world->bodies.angularVelocities[i] = w;
    }
}

void m3CapMoverSpeeds(m3World* world, const int32_t* movers, int32_t begin, int32_t end)
{
    // Warm starting and restitution add stored impulses to velocities
    // after the caps above, which a world may set high and a flagged body
    // skips; this holds every dynamic mover within the speed limit before
    // positions or the next step read it. Kinematic movers take no
    // impulses, and their servo velocity must land its target.
    for (int32_t m = begin; m < end; ++m)
    {
        int32_t i = movers[m];
        if (world->bodies.types[i] != (uint8_t)m3_dynamicBody)
        {
            continue;
        }
        world->bodies.linearVelocities[i] =
            m3CapSpeed(world->bodies.linearVelocities[i], M3_SPEED_LIMIT);
        world->bodies.angularVelocities[i] =
            m3CapSpeed(world->bodies.angularVelocities[i], M3_SPEED_LIMIT);
    }
}

// Whether a body turns as a free rigid body: a dynamic one that can turn about
// every axis. A kinematic body, a body with a locked rotation axis or one whose
// moments leave float range turns at its spin.
M3_NODISCARD static bool TurnsFreely(const m3World* world, int32_t i)
{
    return world->bodies.types[i] == (uint8_t)m3_dynamicBody &&
           (world->bodies.bodyLocks[i] & 56u) == 0 &&
           m3FreeRotationApplies(world->bodies.principalMoments[i]);
}

// Twice the turning energy of a spin in the principal frame, over the largest moment.
static float TurningEnergy(m3Vec3 scaled, m3Vec3 w)
{
    return scaled.x * w.x * w.x + scaled.y * w.y * w.y + scaled.z * w.z * w.z;
}

void m3TurnBodyTo(m3World* world, int32_t i, m3Quat q)
{
    m3Quat was = world->bodies.transforms[i].q;
    world->bodies.transforms[i].q = q;
    if (!TurnsFreely(world, i) || (was.x == q.x && was.y == q.y && was.z == q.z && was.w == q.w))
    {
        return;
    }
    // The momentum in the principal frame of the one pose, turned into the
    // other's. Only the ratios of the moments count.
    m3Vec3 moments = world->bodies.principalMoments[i];
    m3Vec3 scaled = {1.0f, moments.y / moments.x, moments.z / moments.x};
    m3Quat from = m3NormalizeQuat(m3MulQuat(was, world->bodies.principalFrames[i]));
    m3Quat to = m3NormalizeQuat(m3MulQuat(q, world->bodies.principalFrames[i]));
    m3Vec3 w = m3InvRotateVec3(from, world->bodies.angularVelocities[i]);
    m3Vec3 momentum = {w.x, scaled.y * w.y, scaled.z * w.z};
    momentum = m3InvRotateVec3(to, m3RotateVec3(from, momentum));
    m3Vec3 next = {momentum.x, momentum.y / scaled.y, momentum.z / scaled.z};
    // The pose lies between two poses of the body's way and not on it. The little that it is
    // off by makes a spin out of nothing about a thin axis, where a true turn leaves what
    // there was nearly as it was. Free turning keeps the energy, so the rest may not add any.
    float had = TurningEnergy(scaled, w);
    const float rounding = 1.0001f;
    if (!(TurningEnergy(scaled, next) <= rounding * had))
    {
        next.z = w.z;
        float has = TurningEnergy(scaled, next);
        next = has > had ? m3MulSV3(sqrtf(had / has), next) : next;
    }
    world->bodies.angularVelocities[i] = m3CapSpeed(m3RotateVec3(to, next), M3_SPEED_LIMIT);
}

// Motion locks: locked components re-zero every substep, in the stored
// velocity too, so contacts cannot bank motion on a frozen axis.
static void HoldLocks(m3World* world, int32_t i)
{
    uint8_t locks = world->bodies.bodyLocks[i];
    if (locks == 0)
    {
        return;
    }
    float* v = &world->bodies.linearVelocities[i].x;
    float* w = &world->bodies.angularVelocities[i].x;
    for (int32_t k = 0; k < 3; ++k)
    {
        v[k] = (locks & (1u << k)) != 0 ? 0.0f : v[k];
        w[k] = (locks & (8u << k)) != 0 ? 0.0f : w[k];
    }
}

// Rigid bodies rotate about the center of mass: this is where it is after the
// substep. A centered body (local center zero) reduces to the plain origin.
static m3Pos3 MovedCenter(const m3World* world, int32_t i, float h)
{
    const m3Transform* xf = &world->bodies.transforms[i];
    m3Vec3 v = world->bodies.linearVelocities[i];
    m3Vec3 rlc = m3RotateVec3(xf->q, world->bodies.localCenters[i]);
    return (m3Pos3){xf->p.x + (double)rlc.x + (double)(h * v.x),
                    xf->p.y + (double)rlc.y + (double)(h * v.y),
                    xf->p.z + (double)rlc.z + (double)(h * v.z)};
}

// Turns the body to q and places its origin back from the center of mass.
static void PlaceBody(m3World* world, int32_t i, m3Pos3 center, m3Quat q)
{
    m3Vec3 rlc = m3RotateVec3(q, world->bodies.localCenters[i]);
    world->bodies.transforms[i].q = q;
    world->bodies.transforms[i].p = m3HoldPosition(
        (m3Pos3){center.x - (double)rlc.x, center.y - (double)rlc.y, center.z - (double)rlc.z});
}

// One body's turn through the substep, by itself. The free rotation turns the
// spin with the pose and keeps the world angular momentum; the solve has
// already applied every impulse.
static void TurnOne(m3World* world, int32_t i, m3Pos3 center, m3Quat* drift, float h)
{
    m3Quat q = world->bodies.transforms[i].q;
    m3Vec3 w = world->bodies.angularVelocities[i];
    m3Quat turned;
    if (TurnsFreely(world, i))
    {
        m3FreeRotation(world->bodies.principalMoments[i], world->bodies.principalFrames[i], q, w, h,
                       &turned, &world->bodies.angularVelocities[i]);
    }
    else
    {
        turned = m3IntegrateRotation(q, m3MulSV3(h, w));
    }
    PlaceBody(world, i, center, turned);
    m3Quat turn = m3MulQuat(turned, (m3Quat){-q.x, -q.y, -q.z, q.w});
    *drift = m3NormalizeQuat(m3MulQuat(turn, *drift));
}

// Bodies that wait to be turned together.
typedef struct TurnBatch
{
    m3TurnBlock block;
    m3Pos3 centers[M3_TURN_LANES];
    int32_t bodies[M3_TURN_LANES];
    int32_t count;
    bool round; // all of equal moments, or none
} TurnBatch;

static void PutQuat(float to[4][M3_TURN_LANES], int32_t lane, m3Quat q)
{
    to[0][lane] = q.x;
    to[1][lane] = q.y;
    to[2][lane] = q.z;
    to[3][lane] = q.w;
}

static void PutVec3(float to[3][M3_TURN_LANES], int32_t lane, m3Vec3 v)
{
    to[0][lane] = v.x;
    to[1][lane] = v.y;
    to[2][lane] = v.z;
}

static void PutBody(const m3World* world, TurnBatch* batch, int32_t lane, int32_t i, m3Quat drift)
{
    PutQuat(batch->block.q, lane, world->bodies.transforms[i].q);
    PutQuat(batch->block.drift, lane, drift);
    PutQuat(batch->block.frame, lane, world->bodies.principalFrames[i]);
    PutVec3(batch->block.w, lane, world->bodies.angularVelocities[i]);
    PutVec3(batch->block.moments, lane, world->bodies.principalMoments[i]);
}

// Turns the bodies that wait, and leaves none. A body whose lane is not done
// turns by itself, with the bits the lane would have had.
static void TurnBatched(m3World* world, TurnBatch* batch, m3Quat* deltaRot, float h)
{
    int32_t count = batch->count;
    uint32_t done = 0;
    if (count > 2)
    {
        for (int32_t lane = count; lane < M3_TURN_LANES; ++lane)
        {
            int32_t first = batch->bodies[0];
            PutBody(world, batch, lane, first, deltaRot[first]);
        }
        done = m3TurnWide(&batch->block, h, batch->round);
    }
    for (int32_t lane = 0; lane < count; ++lane)
    {
        int32_t i = batch->bodies[lane];
        if ((done & (1u << lane)) == 0)
        {
            TurnOne(world, i, batch->centers[lane], &deltaRot[i], h);
            continue;
        }
        const m3TurnBlock* b = &batch->block;
        PlaceBody(world, i, batch->centers[lane],
                  (m3Quat){b->q[0][lane], b->q[1][lane], b->q[2][lane], b->q[3][lane]});
        deltaRot[i] =
            (m3Quat){b->drift[0][lane], b->drift[1][lane], b->drift[2][lane], b->drift[3][lane]};
        world->bodies.angularVelocities[i] = (m3Vec3){b->w[0][lane], b->w[1][lane], b->w[2][lane]};
    }
    batch->count = 0;
}

// Integrates positions and accumulates the substep deltas the separation
// tracking reads. Free bodies turn eight at a time, those of equal moments
// apart from the others; no body reads another, so the order makes no
// difference.
void m3IntegratePositions(m3World* world, const int32_t* movers, int32_t begin, int32_t end,
                          m3Vec3* deltaPos, m3Quat* deltaRot, float h)
{
    TurnBatch batches[2];
    batches[0].count = 0;
    batches[0].round = false;
    batches[1].count = 0;
    batches[1].round = true;
    for (int32_t m = begin; m < end; ++m)
    {
        int32_t i = movers[m];
        HoldLocks(world, i);
        m3Pos3 center = MovedCenter(world, i, h);
        deltaPos[i] = m3Add3(deltaPos[i], m3MulSV3(h, world->bodies.linearVelocities[i]));
        if (!TurnsFreely(world, i))
        {
            TurnOne(world, i, center, &deltaRot[i], h);
            continue;
        }
        m3Vec3 moments = world->bodies.principalMoments[i];
        TurnBatch* batch = &batches[moments.y == moments.x && moments.z == moments.x ? 1 : 0];
        PutBody(world, batch, batch->count, i, deltaRot[i]);
        batch->centers[batch->count] = center;
        batch->bodies[batch->count++] = i;
        if (batch->count == M3_TURN_LANES)
        {
            TurnBatched(world, batch, deltaRot, h);
        }
    }
    TurnBatched(world, &batches[0], deltaRot, h);
    TurnBatched(world, &batches[1], deltaRot, h);
}

void m3NudgeBody(m3World* world, int32_t i, m3Vec3 way, m3Vec3 turn, m3Vec3* deltaPos,
                 m3Quat* deltaRot)
{
    HoldLocks(world, i);
    uint8_t locks = world->bodies.bodyLocks[i];
    m3Vec3 to = {(locks & 1u) != 0 ? 0.0f : way.x, (locks & 2u) != 0 ? 0.0f : way.y,
                 (locks & 4u) != 0 ? 0.0f : way.z};
    m3Vec3 by = {(locks & 8u) != 0 ? 0.0f : turn.x, (locks & 16u) != 0 ? 0.0f : turn.y,
                 (locks & 32u) != 0 ? 0.0f : turn.z};
    const m3Transform* xf = &world->bodies.transforms[i];
    m3Vec3 rlc = m3RotateVec3(xf->q, world->bodies.localCenters[i]);
    m3Pos3 center = {xf->p.x + (double)(rlc.x + to.x), xf->p.y + (double)(rlc.y + to.y),
                     xf->p.z + (double)(rlc.z + to.z)};
    PlaceBody(world, i, center, m3IntegrateRotation(xf->q, by));
    *deltaPos = m3Add3(*deltaPos, to);
    *deltaRot = m3IntegrateRotation(*deltaRot, by);
}
