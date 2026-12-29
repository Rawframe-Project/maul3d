// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
// Copyright (c) 2025 Erin Catto (Box3D)
// Copyright (c) 2023 Erin Catto (Box2D)
//
// The step. Contacts and joints are prepared once at the step's
// starting pose; then each substep integrates velocities, warm starts,
// solves with the soft push, moves the bodies and relaxes without it
// (see SolveSubsteps); after the substeps come the bounce, the
// impulse store and the joint breaks. Constraint errors inside the step
// are measured from each body's accumulated motion since it began, and
// the rows keep their prepare-time Jacobians. Around the solve sit the
// pair update, the events, continuous collision, sleep, the characters
// and the soft bodies.
//
// Altered from Box2D's and Box3D's solver.c.
// Theirs: the order of a substep, and what is left to the end of the step.
// Ours: the stages around it, the tasks and the answers to soft bodies.
// Their license is in LICENSES/MIT-box3d.txt and LICENSES/MIT-box2d.txt.

#include "solver.h"

#include "broad_phase.h"
#include "bullets.h"
#include "character.h"
#include "contact_solver.h"
#include "contact_update.h"
#include "continuous.h"
#include "fpenv.h"
#include "further.h"
#include "integrate.h"
#include "island.h"
#include "joint.h"
#include "joint_order.h"
#include "joint_solver.h"
#include "journal.h"
#include "misuse.h"
#include "parallel.h"
#include "rigid_flow_wide.h"
#include "softbody.h"
#include "softbody_cull.h"
#include "softbody_edges.h"
#include "vehicle.h"
#include "water.h"
#include "world.h"
#include "world_internal.h"

#include <string.h>

// The gust's phase advances last in a step: rigid bodies and soft
// particles were blown toward the same gust this step, and
// m3World_GetWindVelocity reads the one the next step blows toward.
static void AdvanceWind(m3World* world, float dt)
{
    // Wind phase: accumulated STATE, so a rollback resumes
    // the exact same gust wave. Wrapped to keep the float precise.
    if (world->windGustHertz > 0.0f)
    {
        world->windPhase += 2.0f * M3_PI * world->windGustHertz * dt;
        if (world->windPhase > 2.0f * M3_PI)
        {
            world->windPhase -=
                2.0f * M3_PI * (float)m3CellFromF(world->windPhase / (2.0f * M3_PI), 0.0f);
        }
    }
}

static void BreakJoints(m3World* world, float invH)
{
    // Joint breakage: reactions over threshold destroy the
    // joint and emit the break event, serially in ascending joint
    // order, a pure function of state (like fragmentation: derived
    // transitions never need their own journal op).
    {
        int32_t maxJoint = world->joints.jointPool.maxIndex;
        for (int32_t j = 0; j < maxJoint; ++j)
        {
            if (world->joints.jointPool.alive[j] == 0)
            {
                continue;
            }
            float maxForce = world->joints.jointBreak[j].x;
            float maxTorque = world->joints.jointBreak[j].y;
            if (maxForce == 0.0f && maxTorque == 0.0f)
            {
                continue;
            }
            float force;
            float torque;
            m3JointReactionMagnitudes(world, j, invH, &force, &torque);
            if ((maxForce > 0.0f && force > maxForce) || (maxTorque > 0.0f && torque > maxTorque))
            {
                m3JointId id = {j + 1, world->joints.jointPool.generations[j]};
                m3AppendJointBreakEvent(world, id);
                m3DestroyJointInternal(world, j);
            }
        }
    }
}

// Labels every awake dynamic body with its island root and returns the
// island count (observer data).
static int32_t LabelIslands(m3World* world, const int32_t* islandParent)
{
    int32_t maxBody = world->bodies.bodyPool.maxIndex;
    // Island census before the sleep pass retires anyone: awake
    // dynamic union-find roots, an observer count, and the
    // per-body island label the extras draw tints by.
    // Sleeping bodies keep the label of the island they slept in.
    int32_t islands = 0;
    for (int32_t i = 0; i < maxBody; ++i)
    {
        if (world->bodies.bodyPool.alive[i] != 0 &&
            world->bodies.types[i] == (uint8_t)m3_dynamicBody && world->bodies.awake[i] != 0)
        {
            int32_t root = i;
            while (islandParent[root] != root)
            {
                root = islandParent[root];
            }
            world->bodies.bodyIsland[i] = root;
            if (root == i)
            {
                islands += 1;
            }
        }
    }
    return islands;
}

// Everything one step takes from the scratch stack, in the order it takes
// it. m3StepScratchBytes counts the same arrays at the world's capacities.
typedef struct m3StepScratch
{
    m3Pos3* com0; // begin-of-step centers of mass (continuous, sleep, riders)
    m3Quat* rot0;
    uint8_t* softMarks; // bodies a soft body pushed or pulled
    uint8_t* nearSoft;  // shapes a soft body may reach
    m3SoftBox* softBoxes;
    m3SoftMoved softMoved;
    m3SoftAnswer softAnswer;
    m3SoftSweep* softSweep; // one, for each soft body in turn
    m3Mat3* inertia;        // world inverse inertia of each body that moves, or zero
    int32_t* islandParent;
    m3ContactPlan contacts;
    m3Vec3* deltaPos; // per-body position and rotation drift within the step
    m3Quat* deltaRot;
    int32_t usedColors;
    m3JointConstraint* joints;
    int32_t jointCount;
    m3JointOrder jointOrder;
    int32_t* movers;
    int32_t moverCount;
    m3Buoyancy buoy;
    float h;
    float invH;
} m3StepScratch;

static void SwapManifolds(m3Contacts* contacts)
{
    m3Manifold* manifolds = contacts->manifolds;
    m3FullTest* tests = contacts->tests;
    contacts->manifolds = contacts->stashManifolds;
    contacts->tests = contacts->stashTests;
    contacts->stashManifolds = manifolds;
    contacts->stashTests = tests;
}

// Puts the previous pairs, manifolds and tests aside before the pair scan writes
// new ones: the two sets of arrays change places, so nothing is copied. The
// warm-start carry and the event walk read what was put aside; the scan and the
// contact update write every entry anew that the step then reads.
static m3OldContacts StashPairs(m3World* world)
{
    m3Contacts* contacts = &world->contacts;
    uint64_t* keys = contacts->pairKeys;
    contacts->pairKeys = contacts->stashPairKeys;
    contacts->stashPairKeys = keys;
    SwapManifolds(contacts);
    return (m3OldContacts){keys, contacts->stashManifolds, contacts->pairCount, NULL};
}

// Where the step found the pairs it had, their manifolds go back to their
// places: what sleeps, which is most of a large world, is then left alone and
// not copied. False on a short scratch.
M3_NODISCARD static bool KeepPlaces(m3World* world, m3OldContacts* old)
{
    m3Contacts* contacts = &world->contacts;
    int32_t pairs = contacts->pairCount;
    if (pairs == 0 || pairs != old->count ||
        memcmp(contacts->pairKeys, old->keys, (size_t)pairs * sizeof(uint64_t)) != 0)
    {
        return true;
    }
    SwapManifolds(contacts);
    old->manifolds = contacts->manifolds;
    old->turned = (uint8_t*)m3StackAlloc(&world->scratch, pairs);
    return old->turned != NULL;
}

// Empties the step's event streams and emits the contact changes.
static void StartEvents(m3World* world, const m3OldContacts* old)
{
    m3ResetStepEvents(world);
    m3EmitContactEvents(world, old);
}

static void* ScratchArray(m3World* world, int32_t count, int32_t elementSize)
{
    return m3StackAlloc(&world->scratch, count > 0 ? count * elementSize : elementSize);
}

typedef struct BeginTask
{
    const m3World* world;
    m3StepScratch* s;
} BeginTask;

// Works out the inertia of up to eight bodies in the world's axes.
static void BeginInertia(const m3Bodies* bodies, const int32_t* moving, int32_t count,
                         m3Mat3* inertia)
{
    m3InertiaBlock block;
    for (int32_t lane = 0; lane < M3_TURN_LANES; ++lane)
    {
        // The lanes left over hold the first body again.
        int32_t i = moving[lane < count ? lane : 0];
        m3Quat q = bodies->transforms[i].q;
        block.q[0][lane] = q.x;
        block.q[1][lane] = q.y;
        block.q[2][lane] = q.z;
        block.q[3][lane] = q.w;
        const m3Vec3* column = &bodies->invInertiaLocal[i].cx;
        for (int32_t k = 0; k < 3; ++k)
        {
            block.local[k][0][lane] = column[k].x;
            block.local[k][1][lane] = column[k].y;
            block.local[k][2][lane] = column[k].z;
        }
    }
    m3InertiaWide(&block);
    for (int32_t lane = 0; lane < count; ++lane)
    {
        m3Vec3* column = &inertia[moving[lane]].cx;
        for (int32_t k = 0; k < 3; ++k)
        {
            column[k] =
                (m3Vec3){block.world[k][0][lane], block.world[k][1][lane], block.world[k][2][lane]};
        }
    }
}

// Begin-of-step centers of mass and rotations, the sweeps the continuous pass
// needs, drifts of zero, and the inertia that every contact of a body takes.
static void BeginRange(int32_t begin, int32_t end, void* context)
{
    const BeginTask* task = (const BeginTask*)context;
    const m3Bodies* bodies = &task->world->bodies;
    m3StepScratch* s = task->s;
    int32_t moving[M3_TURN_LANES];
    int32_t count = 0;
    for (int32_t i = begin; i < end; ++i)
    {
        s->deltaPos[i] = (m3Vec3){0.0f, 0.0f, 0.0f};
        s->deltaRot[i] = m3MakeIdentityQuat();
        s->inertia[i] = m3MakeZeroMat3();
        s->softMarks[i] = 0;
        if (bodies->bodyPool.alive[i] == 0)
        {
            continue;
        }
        const m3Transform* xf = &bodies->transforms[i];
        m3Vec3 rlc = m3RotateVec3(xf->q, bodies->localCenters[i]);
        s->com0[i].x = xf->p.x + (double)rlc.x;
        s->com0[i].y = xf->p.y + (double)rlc.y;
        s->com0[i].z = xf->p.z + (double)rlc.z;
        s->rot0[i] = xf->q;
        if (bodies->awake[i] != 0 && bodies->types[i] == (uint8_t)m3_dynamicBody)
        {
            moving[count++] = i;
        }
        if (count == M3_TURN_LANES)
        {
            BeginInertia(bodies, moving, count, s->inertia);
            count = 0;
        }
    }
    if (count > 0)
    {
        BeginInertia(bodies, moving, count, s->inertia);
    }
}

// The sweep starts, the island wake pass (a sleeping body touched by an
// awake one joins this step) and the per-body drift accumulators. Returns
// false on a short scratch, which the world's sizing rules out.
M3_NODISCARD static bool BeginStep(m3World* world, m3StepScratch* s)
{
    int32_t maxBody = world->bodies.bodyPool.maxIndex;
    s->com0 = (m3Pos3*)ScratchArray(world, maxBody, (int32_t)sizeof(m3Pos3));
    s->rot0 = (m3Quat*)ScratchArray(world, maxBody, (int32_t)sizeof(m3Quat));
    s->deltaPos = (m3Vec3*)ScratchArray(world, maxBody, (int32_t)sizeof(m3Vec3));
    s->deltaRot = (m3Quat*)ScratchArray(world, maxBody, (int32_t)sizeof(m3Quat));
    s->inertia = (m3Mat3*)ScratchArray(world, maxBody, (int32_t)sizeof(m3Mat3));
    s->softMarks = (uint8_t*)ScratchArray(world, maxBody, 1);
    s->nearSoft = (uint8_t*)ScratchArray(world, world->shapes.shapePool.maxIndex, 1);
    s->softBoxes = (m3SoftBox*)ScratchArray(world, world->softBodies.softPool.maxIndex,
                                            (int32_t)sizeof(m3SoftBox));
    s->softMoved.stands = (m3SoftStand*)ScratchArray(world, maxBody, (int32_t)sizeof(m3SoftStand));
    s->softMoved.count = 0;
    s->softMoved.meetCount = 0;
    s->softMoved.answered = false;
    s->softMoved.meetRoom = 2 * M3_MAX_SOFTBODY_PARTICLES * world->softBodies.softPool.maxIndex;
    s->softMoved.meets =
        (m3SoftMeet*)ScratchArray(world, s->softMoved.meetRoom, (int32_t)sizeof(m3SoftMeet));
    s->softSweep = (m3SoftSweep*)ScratchArray(
        world, world->softBodies.softPool.maxIndex > 0 ? 1 : 0, (int32_t)sizeof(m3SoftSweep));
    if (s->com0 == NULL || s->rot0 == NULL || s->deltaPos == NULL || s->deltaRot == NULL ||
        s->inertia == NULL || s->softMarks == NULL || s->nearSoft == NULL || s->softBoxes == NULL ||
        s->softMoved.stands == NULL || s->softMoved.meets == NULL || s->softSweep == NULL)
    {
        return false; // unreachable at m3StepScratchBytes; a backstop
    }
    s->islandParent = m3IslandWakePass(world);
    if (s->islandParent == NULL)
    {
        return false;
    }
    // After the wake pass, which moves no body: what it woke moves too.
    BeginTask task = {world, s};
    const int32_t least = 512;
    if (world->enqueueTask != NULL && maxBody > 2 * least)
    {
        m3RunTasks(world, BeginRange, &task, maxBody, least);
    }
    else
    {
        BeginRange(0, maxBody, &task);
    }
    s->contacts.constraints = (m3ContactConstraint*)ScratchArray(
        world,
        world->contacts.pairCount + m3FurtherRoom(&world->contacts, world->contacts.pairCount),
        (int32_t)sizeof(m3ContactConstraint));
    return s->contacts.constraints != NULL;
}

// Contact and joint constraints, the graph coloring, the mover list and
// the water field for the substep loop. Returns false on a short scratch,
// which the world's sizing rules out.
M3_NODISCARD static bool PrepareSolve(m3World* world, m3StepScratch* s, float dt, int32_t substeps)
{
    s->h = dt / (float)substeps;
    s->invH = s->h > 0.0f ? 1.0f / s->h : 0.0f;
    s->contacts.count = m3PrepareContacts(world, s->contacts.constraints, s->inertia, s->h, dt,
                                          &s->contacts.listed);
    if (s->contacts.count < 0)
    {
        return false;
    }
    s->contacts.deltaPos = s->deltaPos;
    s->contacts.deltaRot = s->deltaRot;
    s->contacts.invH = s->invH;
    if (!m3ColorContacts(world, &s->contacts))
    {
        return false;
    }
    s->usedColors = 0;
    for (int32_t c = 0; c < M3_GRAPH_COLORS + 1; ++c)
    {
        if (s->contacts.coloring.starts[c + 1] > s->contacts.coloring.starts[c])
        {
            s->usedColors += 1;
        }
    }
    s->joints = (m3JointConstraint*)ScratchArray(world, world->joints.jointPool.maxIndex,
                                                 (int32_t)sizeof(m3JointConstraint));
    if (s->joints == NULL)
    {
        return false;
    }
    s->jointCount = m3PrepareJoints(world, s->joints, s->inertia, s->h);
    if (!m3OrderJoints(world, s->joints, s->jointCount, &s->jointOrder))
    {
        return false;
    }
    s->softAnswer = (m3SoftAnswer){.contacts = &s->contacts,
                                   .joints = s->joints,
                                   .order = &s->jointOrder,
                                   .jointCount = s->jointCount};
    if (world->softBodies.softPool.maxIndex > 0 && !m3TakeAnswer(world, &s->softAnswer))
    {
        return false;
    }
    int32_t maxBody = world->bodies.bodyPool.maxIndex;
    s->movers = (int32_t*)m3StackAlloc(&world->scratch,
                                       maxBody > 0 ? maxBody * (int32_t)sizeof(int32_t) : 4);
    if (s->movers == NULL)
    {
        return false;
    }
    s->moverCount = m3BuildMovers(world, s->movers);
    m3PrepareBuoyancy(world, s->movers, s->moverCount, &s->buoy);
    return true;
}

// A substep is three passes, each a step of the bodies, then the joints' waves,
// then the contacts' colors:
//   forces in; warm start,
//   held within the speed limit; the biased solve, which pushes overlap and
//   joint error out (joints first, so contacts see the joints' result),
//   positions move; the relax solve, unbiased, which removes the velocity the
//   push added.
// The soft bodies come last, in two stages: which shapes they may reach, and all
// of them, which one thread works through. What holds the bodies they push
// answers in that stage too.
enum
{
    k_warmPass,
    k_pushPass,
    k_relaxPass,
    k_passes
};

enum
{
    k_jointStages = M3_JOINT_WAVES + 1,
    k_colorStages = M3_GRAPH_COLORS + 1,
    k_substepStages = k_passes * (1 + k_jointStages + k_colorStages) + 2
};

typedef struct SubstepRun SubstepRun;

typedef struct PassTask
{
    SubstepRun* run;
    int32_t pass;
    int32_t wave;
} PassTask;

// The stages of a substep that have work, in the substep's order, and what
// they work on. Each substep runs the same ones.
struct SubstepRun
{
    m3World* world;
    m3StepScratch* s;
    PassTask joints[k_passes][k_jointStages];
    m3ContactColorTask colors[k_passes][k_colorStages];
    m3Stage stages[k_substepStages];
    int32_t count;
    m3SoftStep soft;
    m3SoftLook look;
    double softMs;
};

static void MoverRange(int32_t begin, int32_t end, void* context)
{
    const PassTask* task = (const PassTask*)context;
    m3World* world = task->run->world;
    m3StepScratch* s = task->run->s;
    switch (task->pass)
    {
    case k_warmPass:
        m3IntegrateVelocities(world, s->movers, begin, end, &s->buoy, s->h);
        break;
    case k_pushPass:
        m3CapMoverSpeeds(world, s->movers, begin, end);
        break;
    default:
        m3IntegratePositions(world, s->movers, begin, end, s->deltaPos, s->deltaRot, s->h);
        break;
    }
}

static void JointRange(int32_t begin, int32_t end, void* context)
{
    const PassTask* task = (const PassTask*)context;
    m3World* world = task->run->world;
    m3StepScratch* s = task->run->s;
    int32_t from = s->jointOrder.starts[task->wave];
    if (task->pass == k_warmPass)
    {
        m3WarmStartJoints(world, s->joints, &s->jointOrder, from + begin, from + end, s->deltaPos,
                          s->deltaRot);
        return;
    }
    m3JointPass pass = {task->pass == k_pushPass, s->h, s->invH};
    m3SolveJoints(world, s->joints, &s->jointOrder, from + begin, from + end, s->deltaPos,
                  s->deltaRot, &pass);
}

// All soft bodies: they pin and push each other and the bodies, one after the
// other.
static void SoftBodyStage(int32_t begin, int32_t end, void* context)
{
    (void)begin;
    (void)end;
    SubstepRun* run = (SubstepRun*)context;
    double t0 = m3NowMs();
    m3SoftBodySubstep(run->world, &run->soft);
    m3ExpectSoftBodies(run->world, run->s->softBoxes);
    run->softMs += m3NowMs() - t0;
}

static void DescribeSubstep(int32_t index, void* context, m3Stage* out)
{
    const SubstepRun* run = (const SubstepRun*)context;
    *out = run->stages[index % run->count];
}

// Adds a stage of size items to a substep, if there are any. About sixteen
// claims a stage, as for a color, but one for what runs in order.
static void AddStage(SubstepRun* run, m3TaskFunction* fn, PassTask* task, int32_t size,
                     int32_t least, bool inOrder)
{
    if (size > 0)
    {
        int32_t grain = size / 16 > least ? size / 16 : least;
        run->stages[run->count] = (m3Stage){fn, task, size, inOrder ? size : grain};
        run->count += 1;
    }
}

static void AddSoftBodies(SubstepRun* run)
{
    m3World* world = run->world;
    m3StepScratch* s = run->s;
    if (world->softBodies.softPool.maxIndex == 0)
    {
        return;
    }
    run->soft = (m3SoftStep){.h = s->h,
                             .invH = s->invH,
                             .deltaPos = s->deltaPos,
                             .deltaRot = s->deltaRot,
                             .marks = s->softMarks,
                             .moved = &s->softMoved,
                             .near = s->nearSoft,
                             .boxes = s->softBoxes,
                             .answer = &s->softAnswer,
                             .sweep = s->softSweep};
    run->look = (m3SoftLook){world, s->softBoxes, s->nearSoft};
    m3ExpectSoftBodies(world, s->softBoxes);
    run->stages[run->count++] =
        (m3Stage){m3SoftLookRange, &run->look, world->shapes.shapePool.maxIndex, 128};
    run->stages[run->count++] = (m3Stage){SoftBodyStage, run, 1, 1};
}

static void AddPass(SubstepRun* run, int32_t pass)
{
    static const m3ContactStage contacts[k_passes] = {m3_contactWarmStart, m3_contactSolve,
                                                      m3_contactRelax};
    const int32_t* starts = run->s->jointOrder.starts;
    for (int32_t w = 0; w < k_jointStages; ++w)
    {
        run->joints[pass][w] = (PassTask){run, pass, w};
    }
    AddStage(run, MoverRange, &run->joints[pass][0], run->s->moverCount, 32, false);
    for (int32_t w = 0; w < k_jointStages; ++w)
    {
        AddStage(run, JointRange, &run->joints[pass][w], starts[w + 1] - starts[w], 2,
                 w == M3_JOINT_WAVES);
    }
    for (int32_t c = 0; c < k_colorStages; ++c)
    {
        m3ContactColorTask* task = &run->colors[pass][c];
        *task = (m3ContactColorTask){run->world, &run->s->contacts, c, contacts[pass]};
        m3DescribeContactColor(task, &run->stages[run->count]);
        run->count += run->stages[run->count].itemCount > 0 ? 1 : 0;
    }
    if (pass == k_relaxPass)
    {
        AddSoftBodies(run);
    }
}

// The substeps, as one staged run: one task for the host's workers
// however many substeps and colors there are.
static void SolveSubsteps(m3World* world, m3StepScratch* s, int32_t substeps, m3Profile* prof)
{
    SubstepRun run;
    run.world = world;
    run.s = s;
    run.count = 0;
    run.softMs = 0.0;
    for (int32_t p = 0; p < k_passes; ++p)
    {
        AddPass(&run, p);
    }
    // Joints that run in order gain nothing from workers, and cost more on
    // them, as each stage may go to another thread. So the rest of the step has
    // to be the larger part, with a joint taken for two bodies or contacts.
    int32_t inOrder = s->jointOrder.inOrder;
    int32_t apart = s->moverCount + s->jointCount - inOrder + s->contacts.count;
    int32_t items = apart > 2 * inOrder ? apart : 0;
    m3RunStages(world, substeps * run.count, DescribeSubstep, &run, items);
    prof->softBodies = (float)run.softMs;
}

// A joint still pushes on an end that is disabled, which is no mover. Its speed is held
// like a mover's, or a snapshot would carry one that a restore refuses.
static void CapDisabledEnds(m3World* world, const m3JointConstraint* joints, int32_t count)
{
    for (int32_t j = 0; j < count; ++j)
    {
        const int32_t ends[2] = {joints[j].bodyA, joints[j].bodyB};
        for (int32_t k = 0; k < 2; ++k)
        {
            if (world->bodies.bodyEnabled[ends[k]] == 0)
            {
                m3CapMoverSpeeds(world, ends, k, k + 1);
            }
        }
    }
}

// After the substeps: host forces are consumed (a force lives for one
// step, and only movers can carry one), restitution runs and the speed
// limit holds its result, impulses are
// stored for the next warm start and overloaded joints break.
static void FinishSolve(m3World* world, const m3StepScratch* s)
{
    for (int32_t m = 0; m < s->moverCount; ++m)
    {
        world->bodies.bodyForce[s->movers[m]] = (m3Vec3){0.0f, 0.0f, 0.0f};
        world->bodies.bodyTorque[s->movers[m]] = (m3Vec3){0.0f, 0.0f, 0.0f};
    }
    m3RunContactStage(world, &s->contacts, m3_contactRestitution);
    m3CapMoverSpeeds(world, s->movers, 0, s->moverCount);
    CapDisabledEnds(world, s->joints, s->jointCount);
    m3RunContactStage(world, &s->contacts, m3_contactStore);
    m3FinishJointOrder(&s->jointOrder, s->joints);
    m3StoreJointImpulses(world, s->joints, s->jointCount);
    world->lastInvH = s->invH;
    BreakJoints(world, s->invH);
}

// A step whose scratch ran short, which cannot happen: the world was
// created with m3StepScratchBytes.
static m3Result ScratchRanShort(void)
{
    M3_ASSERT(false);
    return m3_errorCapacity;
}

// Fast bodies stop where they would tunnel, which ends the step's moves; then
// the boxes in the tree follow the bodies, so that the sleep pass, the
// characters the step carries and every query after it find them there.
static void FinishMoves(m3World* world, const m3StepScratch* s, m3Profile* prof)
{
    double t0 = m3NowMs();
    if (world->continuousEnabled != 0)
    {
        uint8_t* marks = (uint8_t*)s->deltaPos; // which nothing reads any more
        _Static_assert(sizeof(m3BulletHit) <= sizeof(m3Mat3), "it fits in what is spent");
        m3BulletHit* hits = (m3BulletHit*)s->inertia;
        if (m3SolveContinuousPhase(world, s->com0, s->rot0, &s->contacts, s->softMarks, marks,
                                   hits))
        {
            m3SweepBullets(world, s->com0, s->rot0, &s->contacts, marks, hits);
        }
    }
    prof->continuous = (float)(m3NowMs() - t0);
    t0 = m3NowMs();
    m3RefreshProxiesOf(world, s->movers, s->moverCount, (uint8_t*)s->deltaPos); // which is spent
    prof->broadphase += (float)(m3NowMs() - t0);
}

// The step's pairs and their manifolds, which take over the impulses of the
// ones stashed. False on a short scratch.
M3_NODISCARD static bool FindContacts(m3World* world, m3OldContacts* old, float dt, m3Profile* prof)
{
    double t0 = m3NowMs();
    if (!m3UpdatePairs(world, dt)) // a full table keeps the lowest keys
    {
        return false;
    }
    prof->broadphase = (float)(m3NowMs() - t0);
    t0 = m3NowMs();
    m3StackReset(&world->scratch); // what the pair update took is spent
    bool found = KeepPlaces(world, old) && m3UpdateContacts(world, old, dt) == m3_success;
    prof->narrowphase = (float)(m3NowMs() - t0);
    return found;
}

m3Result m3StepInternal(m3World* world, float dt, int32_t substeps)
{
    // The profile is written to the world only when the step completes,
    // so a stalled step keeps the previous one. Observer data only.
    m3Profile prof;
    memset(&prof, 0, sizeof(prof));
    double tStep = m3NowMs();

    m3StackReset(&world->scratch);
    m3OldContacts old = StashPairs(world);

    m3TurnTargets(world, dt);

    // Vehicle suspension impulses land first, so the narrow phase and the
    // solver see the sprung chassis the way they see gravity.
    double t0 = m3NowMs();
    m3VehicleApplySuspension(world, dt);
    prof.vehicles = (float)(m3NowMs() - t0);

    if (!FindContacts(world, &old, dt, &prof))
    {
        return ScratchRanShort();
    }

    t0 = m3NowMs();
    StartEvents(world, &old);
    prof.events = (float)(m3NowMs() - t0);

    t0 = m3NowMs();
    m3StackReset(&world->scratch); // the contacts are collected
    m3StepScratch s;
    memset(&s, 0, sizeof(s));
    if (!BeginStep(world, &s))
    {
        return ScratchRanShort();
    }
    prof.prepare = (float)(m3NowMs() - t0);

    t0 = m3NowMs();
    if (!PrepareSolve(world, &s, dt, substeps))
    {
        return ScratchRanShort();
    }
    SolveSubsteps(world, &s, substeps, &prof);
    FinishSolve(world, &s);
    prof.solve = (float)(m3NowMs() - t0) - prof.softBodies;

    FinishMoves(world, &s, &prof);
    m3FinishSoftBodies(world, s.softMarks);
    int32_t islands = LabelIslands(world, s.islandParent);
    t0 = m3NowMs();
    if (world->sleepEnabled != 0)
    {
        m3IslandSleepPass(world, s.islandParent, s.com0, s.rot0, dt);
    }
    prof.sleep = (float)(m3NowMs() - t0);

    m3EmitMoveEvents(world, s.movers, s.moverCount);
    t0 = m3NowMs();
    m3CharacterCarryRiders(world, s.com0, s.rot0);
    prof.characters = (float)(m3NowMs() - t0);
    AdvanceWind(world, dt);

    world->stepCount += 1;
    prof.step = (float)(m3NowMs() - tStep);
    world->profile = prof;
    world->lastIslandCount = islands;
    world->lastColorCount = s.usedColors;
    world->lastScratchPeak = world->scratch.top;
    // No take ran short, those with a fallback included: the scratch the
    // world was created with covers a step.
    M3_ASSERT(world->scratch.overflow == 0);
    M3_ASSERT(m3FurtherIntact(world));
    return m3_success;
}

static M3_NOINLINE m3Result WorldStepWorker(m3World* world, float dt, int32_t substepCount)
{
    if (m3WorldBusy(world))
    {
        return m3Refuse(world, m3_errorBusy);
    }
    m3Result checked = world == NULL ? m3_errorInvalid : m3StepCheck(dt, substepCount);
    if (checked != m3_success)
    {
        return m3Refuse(world, checked);
    }
    world->contacts.stepVetoCount = 0;
    m3WorldEnter(world);
    m3Result result = m3StepInternal(world, dt, substepCount);
    m3WorldLeave(world);
    if (world->recorder.journalActive != 0)
    {
        // Recording follows the execution, since nothing can
        // journal during a step: a step that vetoed contacts writes
        // those keys first. A bare replay (no
        // callback installed) then applies the recorded vetoes and
        // lands on the recorded bits: the tape is self-sufficient.
        if (world->contacts.stepVetoCount > 0)
        {
            m3JournalRecord(world, m3_opStepVetoes, world->contacts.stepVetoKeys,
                            world->contacts.stepVetoCount * (int32_t)sizeof(uint64_t));
        }
        m3OpStep record;
        memset(&record, 0, sizeof(record));
        record.dt = dt;
        record.substeps = substepCount;
        m3JournalRecord(world, m3_opStep, &record, (int32_t)sizeof(record));
    }
    return result;
}

m3Result m3World_Step(m3World* world, float dt, int32_t substepCount)
{
    uint64_t env = m3FloatEnvEnter();
    m3Result result = WorldStepWorker(world, dt, substepCount);
    m3FloatEnvLeave(env);
    return result;
}
