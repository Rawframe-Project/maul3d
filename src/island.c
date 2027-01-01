// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
// Copyright (c) 2025 Erin Catto (Box3D)
//
// Islands and sleep: union-find over touching pairs and joints, the wake
// pass after contacts are built, the sleep pass at the end of the step.
//
// Altered from Box3D's solver.c.
// Theirs: the speed a body rests by, which counts what the solver moved it.
// Ours: the islands and the wake pass.
// Their license is in LICENSES/MIT-box3d.txt.

#include "island.h"

#include "body_state.h"
#include "broad_phase.h"
#include "moving.h"
#include "world_internal.h"

#include <string.h>

// ---------------------------------------------------------------
// Islands and sleep: union-find over the
// touching dynamic pairs in canonical order. The wake pass runs
// right after contacts are built (a sleeping body touched by an
// awake one must join THIS step's solve); the sleep decision runs at
// the end of the step with the same island labels. Sleeping bodies
// are bit-frozen: velocities zeroed once, integration and solving
// skip them, and the hash stands still.
// ---------------------------------------------------------------

// The body checks below. Release builds compile the asserts out, and
// this helper with them.
#ifndef NDEBUG
// A live body slot: what a live joint names. A body's destroy takes its
// joints with it, and restore checks that a live joint names two
// different live bodies (snapshot_links.c).
M3_NODISCARD static bool LiveBody(const m3World* world, int32_t b)
{
    return b >= 0 && b < world->bodies.bodyPool.maxIndex && world->bodies.bodyPool.alive[b] != 0;
}
#define ASSERT_LIVE_BODY(world, b) M3_ASSERT(LiveBody((world), (b)))
#else
#define ASSERT_LIVE_BODY(world, b) ((void)(world), (void)(b))
#endif

// A node that is not a root has a parent below it: a union links the
// higher root under the lower, and halving only moves a node to a lower
// ancestor.
static int32_t IslandFind(int32_t* parent, int32_t i)
{
    while (parent[i] != i)
    {
        M3_ASSERT(parent[i] < i);
        parent[i] = parent[parent[i]]; // halving, deterministic
        i = parent[i];
    }
    return i;
}

static void IslandUnion(int32_t* parent, int32_t a, int32_t b)
{
    int32_t ra = IslandFind(parent, a);
    int32_t rb = IslandFind(parent, b);
    if (ra != rb)
    {
        // Lower root wins: canonical labels independent of order.
        if (ra < rb)
        {
            parent[rb] = ra;
        }
        else
        {
            parent[ra] = rb;
        }
    }
}

// Two bodies a touching contact or a joint couples: two dynamic bodies
// join one island, and a moving kinematic neighbor forces its dynamic
// partner awake. Returns whether that reaches a body that sleeps.
M3_NODISCARD static bool IslandCouple(const m3World* world, int32_t* parent, uint8_t* forced,
                                      int32_t bodyA, int32_t bodyB)
{
    int dynA = world->bodies.types[bodyA] == (uint8_t)m3_dynamicBody;
    int dynB = world->bodies.types[bodyB] == (uint8_t)m3_dynamicBody;
    if (dynA && dynB)
    {
        IslandUnion(parent, bodyA, bodyB);
        return world->bodies.awake[bodyA] != world->bodies.awake[bodyB];
    }
    if (dynA || dynB)
    {
        int32_t kin = dynA ? bodyB : bodyA;
        int32_t dyn = dynA ? bodyA : bodyB;
        if (world->bodies.types[kin] == (uint8_t)m3_kinematicBody)
        {
            m3Vec3 v = world->bodies.linearVelocities[kin];
            m3Vec3 w = world->bodies.angularVelocities[kin];
            if (m3Dot3(v, v) > 0.0f || m3Dot3(w, w) > 0.0f)
            {
                forced[dyn] = 1;
                return world->bodies.awake[dyn] == 0;
            }
        }
    }
    return false;
}

// Couples the bodies of every touching pair and joint: all of them, or those
// that stir, where a body can move and so wake what it touches. Sensor overlap couples
// nothing and wakes no one. Joints couple islands exactly like touching contacts, and a
// moving kinematic partner is a wake source through a joint too. Returns whether
// something awake or moving was coupled to a sleeper, which has to wake.
M3_NODISCARD static bool CoupleAll(const m3World* world, int32_t* parent, uint8_t* forced,
                                   bool stirring)
{
    bool wakes = false;
    int32_t pairs = stirring ? world->contacts.hotCount : world->contacts.pairCount;
    for (int32_t k = 0; k < pairs; ++k)
    {
        int32_t i = stirring ? world->contacts.hotPairs[k] : k;
        uint64_t key = world->contacts.pairKeys[i];
        int32_t shapeA = (int32_t)(key >> 32);
        int32_t shapeB = (int32_t)(key & 0xFFFFFFFFu);
        int32_t bodyA = world->shapes.shapeBody[shapeA];
        int32_t bodyB = world->shapes.shapeBody[shapeB];
        if (world->contacts.manifolds[i].pointCount == 0 ||
            world->shapes.shapeSensor[shapeA] != 0 || world->shapes.shapeSensor[shapeB] != 0)
        {
            continue;
        }
        wakes |= IslandCouple(world, parent, forced, bodyA, bodyB);
    }
    int32_t maxJoint = world->joints.jointPool.maxIndex;
    for (int32_t j = 0; j < maxJoint; ++j)
    {
        if (world->joints.jointPool.alive[j] == 0)
        {
            continue;
        }
        int32_t bodyA = world->joints.jointBodyA[j];
        int32_t bodyB = world->joints.jointBodyB[j];
        ASSERT_LIVE_BODY(world, bodyA);
        ASSERT_LIVE_BODY(world, bodyB);
        M3_ASSERT(bodyA != bodyB);
        if (!m3JointRests(world, j) &&
            (!stirring || m3CanMove(world, bodyA) || m3CanMove(world, bodyB)))
        {
            wakes |= IslandCouple(world, parent, forced, bodyA, bodyB);
        }
    }
    return wakes;
}

// Marks the islands that have to be awake as a whole: those that hold a member awake or
// beside a moving kinematic body.
static void MarkForced(const m3World* world, int32_t* parent, uint8_t* forced)
{
    int32_t maxBody = world->bodies.bodyPool.maxIndex;
    for (int32_t i = 0; i < maxBody; ++i)
    {
        if (world->bodies.bodyPool.alive[i] != 0 &&
            world->bodies.types[i] == (uint8_t)m3_dynamicBody &&
            (world->bodies.awake[i] != 0 || forced[i] != 0))
        {
            forced[IslandFind(parent, i)] = 1;
        }
    }
}

// Build islands from the current touching pairs and wake every
// island that contains an awake member or a moving kinematic
// neighbor. Returns the parent array (scratch-allocated).
//
// What sleeps far from all that is awake is not coupled at all: its islands
// matter only once one of them wakes, and nothing reads them before. So the
// pairs that stir come first, and all of them only when one reaches a sleeper.
int32_t* m3IslandWakePass(m3World* world)
{
    int32_t maxBody = world->bodies.bodyPool.maxIndex;
    int32_t* parent = (int32_t*)m3StackAlloc(&world->scratch,
                                             maxBody > 0 ? maxBody * (int32_t)sizeof(int32_t) : 4);
    uint8_t* forced = (uint8_t*)m3StackAlloc(&world->scratch, maxBody > 0 ? maxBody : 1);
    if (parent == NULL || forced == NULL)
    {
        return NULL;
    }
    for (int32_t i = 0; i < maxBody; ++i)
    {
        parent[i] = i;
        forced[i] = 0;
    }
    if (!CoupleAll(world, parent, forced, true))
    {
        return parent;
    }
    (void)CoupleAll(world, parent, forced, false);
    MarkForced(world, parent, forced);
    for (int32_t i = 0; i < maxBody; ++i)
    {
        if (world->bodies.bodyPool.alive[i] == 0 ||
            world->bodies.types[i] != (uint8_t)m3_dynamicBody)
        {
            continue;
        }
        if (world->bodies.awake[i] == 0 && forced[IslandFind(parent, i)] != 0)
        {
            world->bodies.awake[i] = 1; // woken by the island: timers restart
            world->bodies.sleepTimes[i] = 0.0f;
        }
    }
    m3ListHotPairs(world);
    return parent;
}

// Advances the timer of a body that is awake, or restarts it when the body is too fast. One that
// was slow may be fast for a while as long as it stays at its place: in a heap a body may tremble
// in every third step and come back each time. Each turn adds up with the others, so one that
// spins or rolls leaves.
static void AdvanceSleepTimer(m3World* world, int32_t i, const m3Starts* starts, float dt,
                              float invDt)
{
    m3Bodies* bodies = &world->bodies;
    m3Vec3 v = bodies->linearVelocities[i];
    m3Vec3 w = bodies->angularVelocities[i];
    float velocity = sqrtf(m3Dot3(v, v)) + sqrtf(m3Dot3(w, w)) * bodies->maxExtents[i];
    // Position correction counts too: bias pushes move bodies that
    // report zero velocity. A joint that broke may have woken the body
    // after the step began, and then it has no start.
    m3Pos3 from;
    m3Quat q0;
    m3StartOf(world, i, starts, &from, &q0);
    const m3Transform* now = &bodies->transforms[i];
    m3Vec3 rlc = m3RotateVec3(now->q, bodies->localCenters[i]);
    m3Vec3 dc = {(float)(now->p.x + (double)rlc.x - from.x),
                 (float)(now->p.y + (double)rlc.y - from.y),
                 (float)(now->p.z + (double)rlc.z - from.z)};
    m3Quat dq = m3MulQuat(now->q, (m3Quat){-q0.x, -q0.y, -q0.z, q0.w});
    float motion = sqrtf(m3Dot3(dc, dc)) +
                   2.0f * sqrtf(dq.x * dq.x + dq.y * dq.y + dq.z * dq.z) * bodies->maxExtents[i];
    float sleepVelocity = m3MaxF(velocity, 0.5f * invDt * motion);
    bool slow = sleepVelocity < bodies->bodySleepThreshold[i];
    float arc = (dq.w < 0.0f ? -2.0f : 2.0f) * bodies->maxExtents[i];
    m3Vec3 turn = {arc * dq.x, arc * dq.y, arc * dq.z};
    dc = m3Add3(dc, bodies->stillMoves[i]);
    turn = m3Add3(turn, bodies->stillTurns[i]);
    bool stays =
        bodies->sleepTimes[i] > 0.0f && m3IsAtItsPlace(dc, turn, bodies->bodySleepThreshold[i]);
    bool rests = bodies->bodyCanSleep[i] != 0 && (slow || stays);
    bool away = rests && !slow;
    bodies->stillMoves[i] = away ? dc : (m3Vec3){0.0f, 0.0f, 0.0f};
    bodies->stillTurns[i] = away ? turn : (m3Vec3){0.0f, 0.0f, 0.0f};
    bodies->sleepTimes[i] = rests ? bodies->sleepTimes[i] + (slow ? dt : 0.0f) : 0.0f;
}

// End-of-step sleep decision: timers advance for slow awake bodies,
// and an island sleeps only when EVERY member is ready.
void m3IslandSleepPass(m3World* world, int32_t* parent, const m3Starts* starts, float dt)
{
    int32_t maxBody = world->bodies.bodyPool.maxIndex;
    float invDt = dt > 0.0f ? 1.0f / dt : 0.0f;
    // Island readiness: every member past the time-to-sleep bar.
    uint8_t* ready = (uint8_t*)m3StackAlloc(&world->scratch, maxBody > 0 ? maxBody : 1);
    if (ready == NULL)
    {
        return;
    }
    memset(ready, 1, (size_t)(maxBody > 0 ? maxBody : 1));
    bool any = false;
    M3_EACH_MOVING(world, i, 0, maxBody)
    {
        if (world->bodies.types[i] == (uint8_t)m3_dynamicBody)
        {
            AdvanceSleepTimer(world, i, starts, dt, invDt);
            bool rests = world->bodies.sleepTimes[i] >= 0.5f;
            any = any || rests;
            if (!rests)
            {
                ready[IslandFind(parent, i)] = 0;
            }
        }
    }
    if (!any)
    {
        return;
    }
    M3_EACH_MOVING(world, i, 0, maxBody)
    {
        if (world->bodies.types[i] == (uint8_t)m3_dynamicBody && ready[IslandFind(parent, i)] != 0)
        {
            // The whole island crosses together: freeze bit-solid.
            world->bodies.awake[i] = 0;
            m3MovedAtRest(world, i); // it may have woken in this very step
            world->bodies.linearVelocities[i] = (m3Vec3){0.0f, 0.0f, 0.0f};
            world->bodies.angularVelocities[i] = (m3Vec3){0.0f, 0.0f, 0.0f};
            // The freeze step may have pushed this body into
            // overlaps no pair list ever saw; discover them now so
            // the frozen buffer equals what a full query would find.
            m3FreezeDiscoverPairs(world, i);
        }
    }
}
