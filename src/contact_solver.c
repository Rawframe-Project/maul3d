// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
// Copyright (c) 2025 Erin Catto (Box3D)
//
// The contact rows and stages. A pass over one constraint loads both
// bodies' velocities, works through its rows and stores the dynamic
// sides back. The solve pass runs the normal rows alone with the soft
// push: the push's motion is not real sliding, and friction solved
// against it would fight it. The relax pass runs the normal rows rigid,
// then twist, rolling and friction, each budgeted by the normal
// impulses of that same pass.
//
// Altered from Box3D's contact_solver.c.
// Theirs: the rows, their order and their limits, in both passes, and the bounce.
// Ours: the code around them, and what lands (PressTogether).
// Their license is in LICENSES/MIT-box3d.txt.

#include "contact_solver.h"

#include "contact_kernel.h"
#include "further.h"
#include "parallel.h"
#include "solver_math.h"
#include "squeeze.h"
#include "world_internal.h"

#include <math.h>
#include <string.h>

// Both bodies of a constraint during one pass. A side that is not
// dynamic keeps its velocity: it is never written, and a body shared by
// many constraints of one color must not be.
typedef struct Pair
{
    m3Vec3 vA;
    m3Vec3 wA;
    m3Vec3 vB;
    m3Vec3 wB;
    bool movesA;
    bool movesB;
} Pair;

static Pair LoadPair(const m3World* world, const m3ContactConstraint* c)
{
    Pair p = {world->bodies.linearVelocities[c->bodyA],
              world->bodies.angularVelocities[c->bodyA],
              world->bodies.linearVelocities[c->bodyB],
              world->bodies.angularVelocities[c->bodyB],
              world->bodies.types[c->bodyA] == (uint8_t)m3_dynamicBody,
              world->bodies.types[c->bodyB] == (uint8_t)m3_dynamicBody};
    return p;
}

static void StorePair(m3World* world, const m3ContactConstraint* c, const Pair* p)
{
    if (p->movesA)
    {
        world->bodies.linearVelocities[c->bodyA] = p->vA;
        world->bodies.angularVelocities[c->bodyA] = p->wA;
    }
    if (p->movesB)
    {
        world->bodies.linearVelocities[c->bodyB] = p->vB;
        world->bodies.angularVelocities[c->bodyB] = p->wB;
    }
}

// B's point velocity minus A's.
static m3Vec3 RelativeVelocity(const Pair* p, m3Vec3 rA, m3Vec3 rB)
{
    return m3Sub3(m3Add3(p->vB, m3Cross3(p->wB, rB)), m3Add3(p->vA, m3Cross3(p->wA, rA)));
}

// The impulse on B at rB and its opposite on A at rA.
static void Push(Pair* p, const m3ContactConstraint* c, m3Vec3 impulse, m3Vec3 rA, m3Vec3 rB)
{
    if (p->movesA)
    {
        p->vA = m3Sub3(p->vA, m3MulSV3(c->invMassA, impulse));
        p->wA = m3Sub3(p->wA, m3MulMV3(c->invIA, m3Cross3(rA, impulse)));
    }
    if (p->movesB)
    {
        p->vB = m3Add3(p->vB, m3MulSV3(c->invMassB, impulse));
        p->wB = m3Add3(p->wB, m3MulMV3(c->invIB, m3Cross3(rB, impulse)));
    }
}

// An angular impulse on B and its opposite on A.
static void Turn(Pair* p, const m3ContactConstraint* c, m3Vec3 impulse)
{
    if (p->movesA)
    {
        p->wA = m3Sub3(p->wA, m3MulMV3(c->invIA, impulse));
    }
    if (p->movesB)
    {
        p->wB = m3Add3(p->wB, m3MulMV3(c->invIB, impulse));
    }
}

static void WarmStart(Pair* p, const m3ContactConstraint* c)
{
    for (int32_t k = 0; k < c->pointCount; ++k)
    {
        const m3ConstraintPoint* cp = &c->points[k];
        Push(p, c, m3MulSV3(cp->normalImpulse, c->normal), cp->rA, cp->rB);
    }
    m3Vec3 f = m3Add3(m3MulSV3(c->frictionImpulse1, c->t1), m3MulSV3(c->frictionImpulse2, c->t2));
    Push(p, c, f, c->originA, c->originB);
    Turn(p, c, m3Add3(m3MulSV3(c->twistImpulse, c->normal), c->rollingImpulse));
}

// The pass's normal impulses: their sum budgets friction and rolling,
// their lever-weighted sum the twist.
typedef struct Budget
{
    float normal;
    float twist;
} Budget;

// What a normal row of a pass aims at: the relative speed it takes away, the
// share of its mass it does so with, and the part of its impulse it lets go.
typedef struct Aim
{
    float target;
    float scale;
    float leak;
} Aim;

// The normal rows' aims. Rows keep their prepare-time anchors; the anchors
// turned by each body's rotation since the step began only measure the
// separation. A separated point lets the bodies close the gap in this
// substep; an overlapping one is pushed out softly, never faster than
// the push speed limit, while solving and held rigid while relaxing.
static void TakeAim(const m3World* world, const m3ContactPlan* plan, const m3ContactConstraint* c,
                    bool soft, Aim* aims)
{
    m3Vec3 drift = m3Sub3(plan->deltaPos[c->bodyB], plan->deltaPos[c->bodyA]);
    for (int32_t k = 0; k < c->pointCount; ++k)
    {
        const m3ConstraintPoint* cp = &c->points[k];
        m3Vec3 turnedA = m3RotateVec3(plan->deltaRot[c->bodyA], cp->rA);
        m3Vec3 turnedB = m3RotateVec3(plan->deltaRot[c->bodyB], cp->rB);
        float s = cp->baseSeparation + m3Dot3(m3Add3(drift, m3Sub3(turnedB, turnedA)), c->normal);
        aims[k] = (Aim){0.0f, 1.0f, 0.0f};
        if (s > 0.0f)
        {
            aims[k].target = s * plan->invH;
        }
        else if (soft)
        {
            aims[k].target = m3MaxF(c->softness.biasRate * s, -world->contactPushMaxSpeed);
            aims[k].scale = c->softness.massScale;
            aims[k].leak = c->softness.impulseScale;
        }
    }
}

// The points of a contact that lands are pushed alike first, by what stops the
// middle between them. One after the other, the first would take most of the
// blow and turn a body that fell flat. It is left out while a point neither
// pushes nor closes, as when a body rocks on an edge.
static void PressTogether(Pair* p, m3ContactConstraint* c, const Aim* aims)
{
    float target = 0.0f;
    float scale = 0.0f;
    float leak = 0.0f;
    float least = HUGE_VALF;
    for (int32_t k = 0; k < c->pointCount; ++k)
    {
        const m3ConstraintPoint* cp = &c->points[k];
        float old = cp->normalImpulse;
        if (!(old > 0.0f) &&
            !(m3Dot3(RelativeVelocity(p, cp->rA, cp->rB), c->normal) + aims[k].target < 0.0f))
        {
            return;
        }
        target += aims[k].target;
        scale += aims[k].scale;
        leak += aims[k].leak * old;
        least = m3MinF(least, old);
    }
    float closing =
        m3Dot3(RelativeVelocity(p, c->originA, c->originB), c->normal) + target * c->share;
    float all = -c->pressMass * (scale * c->share) * closing - leak;
    float each = m3MaxF(all * c->share, -least);
    float sum = 0.0f;
    for (int32_t k = 0; k < c->pointCount; ++k)
    {
        c->points[k].normalImpulse += each;
        sum += each;
    }
    Push(p, c, m3MulSV3(sum, c->normal), c->originA, c->originB);
}

static Budget NormalRows(const m3World* world, const m3ContactPlan* plan, Pair* p,
                         m3ContactConstraint* c, bool soft)
{
    const int32_t points = c->pointCount;
    Aim aims[M3_MANIFOLD_MAX_POINTS];
    TakeAim(world, plan, c, soft, aims);
    if (c->pressMass > 0.0f)
    {
        PressTogether(p, c, aims);
    }
    Budget budget = {0.0f, 0.0f};
    for (int32_t k = 0; k < points; ++k)
    {
        m3ConstraintPoint* cp = &c->points[k];
        float vn = m3Dot3(RelativeVelocity(p, cp->rA, cp->rB), c->normal);
        float old = cp->normalImpulse;
        float next = m3MaxF(
            old + (-cp->normalMass * aims[k].scale * (vn + aims[k].target) - aims[k].leak * old),
            0.0f);
        cp->normalImpulse = next;
        cp->totalNormalImpulse += next;
        budget.normal += next;
        budget.twist += cp->leverArm * next;
        Push(p, c, m3MulSV3(next - old, c->normal), cp->rA, cp->rB);
    }
    return budget;
}

// Brakes spin about the normal. A single point has no lever, so no
// twist budget.
static void TwistRow(Pair* p, m3ContactConstraint* c, Budget budget)
{
    float spin = m3Dot3(c->normal, m3Sub3(p->wB, p->wA));
    float bound = c->friction * budget.twist;
    float old = c->twistImpulse;
    float next = old - c->twistMass * spin;
    next = next < -bound ? -bound : (next > bound ? bound : next);
    c->twistImpulse = next;
    Turn(p, c, m3MulSV3(next - old, c->normal));
}

// Brakes relative rotation, within a ball of the rolling resistance
// times the normal budget. Without it a pile of spheres never stops
// rolling and never sleeps.
static void RollingRow(Pair* p, m3ContactConstraint* c, Budget budget)
{
    m3Vec3 delta = m3MulSV3(-1.0f, m3Solve3(&c->rollingK, m3Sub3(p->wB, p->wA)));
    m3Vec3 next = m3Add3(c->rollingImpulse, delta);
    float bound = c->rollingResistance * budget.normal;
    float length2 = m3Dot3(next, next);
    if (length2 > bound * bound && length2 > 0.0f)
    {
        next = m3MulSV3(bound / sqrtf(length2), next);
    }
    delta = m3Sub3(next, c->rollingImpulse);
    c->rollingImpulse = next;
    Turn(p, c, delta);
}

// The tangent pair at the manifold center, within the Coulomb circle of
// the normal budget, driving the tangential speed toward the belt speed.
static void FrictionRows(Pair* p, m3ContactConstraint* c, Budget budget)
{
    m3Vec3 v = RelativeVelocity(p, c->originA, c->originB);
    float vt1 = m3Dot3(v, c->t1) - c->tangentVelocity1;
    float vt2 = m3Dot3(v, c->t2) - c->tangentVelocity2;
    float f1 = c->frictionImpulse1 - (c->frictionK11 * vt1 + c->frictionK12 * vt2);
    float f2 = c->frictionImpulse2 - (c->frictionK12 * vt1 + c->frictionK22 * vt2);
    float bound = c->friction * budget.normal;
    float length2 = f1 * f1 + f2 * f2;
    if (length2 > bound * bound)
    {
        float length = sqrtf(length2);
        float scale = length > 0.0f ? bound / length : 0.0f;
        f1 *= scale;
        f2 *= scale;
    }
    m3Vec3 delta = m3Add3(m3MulSV3(f1 - c->frictionImpulse1, c->t1),
                          m3MulSV3(f2 - c->frictionImpulse2, c->t2));
    c->frictionImpulse1 = f1;
    c->frictionImpulse2 = f2;
    Push(p, c, delta, c->originA, c->originB);
}

static void SolveConstraint(m3World* world, const m3ContactPlan* plan, m3ContactConstraint* c,
                            m3ContactStage stage)
{
    Pair p = LoadPair(world, c);
    if (stage == m3_contactWarmStart)
    {
        WarmStart(&p, c);
    }
    else
    {
        Budget budget = NormalRows(world, plan, &p, c, stage == m3_contactSolve);
        if (stage == m3_contactRelax)
        {
            TwistRow(&p, c, budget);
            if (c->rollingResistance > 0.0f)
            {
                RollingRow(&p, c, budget);
            }
            FrictionRows(&p, c, budget);
        }
    }
    StorePair(world, c, &p);
}

void m3RunSqueezes(m3World* world, const m3ContactPlan* plan, bool soft)
{
    for (int32_t i = 0; i < plan->squeezeCount; ++i)
    {
        m3Squeeze* row = &plan->squeezes[i];
        float speed = 0.0f;
        float give = row->give;
        float least = -HUGE_VALF; // no contact may pull
        for (int32_t p = 0; p < row->count; ++p)
        {
            const m3SqueezePart* part = &row->parts[p];
            const m3ContactConstraint* c = &plan->constraints[part->contact];
            Pair pair = LoadPair(world, c);
            Aim aims[M3_MANIFOLD_MAX_POINTS];
            TakeAim(world, plan, c, soft, aims);
            for (int32_t k = 0; k < c->pointCount; ++k)
            {
                const m3ConstraintPoint* cp = &c->points[k];
                float share = part->push[k];
                if (!(share > 0.0f))
                {
                    continue;
                }
                float leak = aims[k].leak / (aims[k].scale * cp->normalMass);
                float closing =
                    m3Dot3(RelativeVelocity(&pair, cp->rA, cp->rB), c->normal) + aims[k].target;
                speed += share * (closing + leak * cp->normalImpulse);
                give += share * share * leak;
                least = m3MaxF(least, -cp->normalImpulse / share);
            }
            if (!soft) // the push's motion is not real sliding
            {
                m3Vec3 slides = RelativeVelocity(&pair, c->originA, c->originB);
                speed += part->rub1 * (m3Dot3(slides, c->t1) - c->tangentVelocity1) +
                         part->rub2 * (m3Dot3(slides, c->t2) - c->tangentVelocity2);
            }
        }
        row->push = m3MaxF(-speed / give, least);
    }
    for (int32_t i = 0; i < plan->squeezeCount; ++i)
    {
        const m3Squeeze* row = &plan->squeezes[i];
        float by = row->push;
        for (int32_t p = 0; p < row->count; ++p)
        {
            const m3SqueezePart* part = &row->parts[p];
            m3ContactConstraint* c = &plan->constraints[part->contact];
            Pair pair = LoadPair(world, c);
            for (int32_t k = 0; k < c->pointCount; ++k)
            {
                m3ConstraintPoint* cp = &c->points[k];
                cp->normalImpulse = m3MaxF(cp->normalImpulse + by * part->push[k], 0.0f);
                Push(&pair, c, m3MulSV3(by * part->push[k], c->normal), cp->rA, cp->rB);
            }
            c->frictionImpulse1 += by * part->rub1;
            c->frictionImpulse2 += by * part->rub2;
            Push(&pair, c,
                 m3Add3(m3MulSV3(by * part->rub1, c->t1), m3MulSV3(by * part->rub2, c->t2)),
                 c->originA, c->originB);
            StorePair(world, c, &pair);
        }
    }
}

// Bounce: a point that closed faster than the restitution threshold and
// pushed at some pass is driven apart at restitution times its approach,
// held within M3_SPEED_LIMIT like every row's correction speed; the step
// holds the bodies there anyway.
static void Restitution(m3World* world, m3ContactConstraint* c)
{
    if (c->restitution == 0.0f)
    {
        return;
    }
    Pair p = LoadPair(world, c);
    for (int32_t k = 0; k < c->pointCount; ++k)
    {
        m3ConstraintPoint* cp = &c->points[k];
        if (cp->relativeVelocity > -world->restitutionThreshold || cp->totalNormalImpulse == 0.0f)
        {
            continue;
        }
        float vn = m3Dot3(RelativeVelocity(&p, cp->rA, cp->rB), c->normal);
        float old = cp->normalImpulse;
        float bounce = m3MaxF(c->restitution * cp->relativeVelocity, -M3_SPEED_LIMIT);
        float next = m3MaxF(old + -cp->normalMass * (vn + bounce), 0.0f);
        cp->normalImpulse = next;
        Push(&p, c, m3MulSV3(next - old, c->normal), cp->rA, cp->rB);
    }
    StorePair(world, c, &p);
}

// The fastest-closing point of a constraint that pushed, of those faster than
// the threshold, or -1.
static int32_t FastestHit(const m3World* world, const m3ContactConstraint* c)
{
    int32_t best = -1;
    for (int32_t k = 0; k < c->pointCount; ++k)
    {
        const m3ConstraintPoint* cp = &c->points[k];
        if (cp->relativeVelocity < -world->hitEventThreshold && cp->totalNormalImpulse > 0.0f &&
            (best < 0 || cp->relativeVelocity < c->points[best].relativeVelocity))
        {
            best = k;
        }
    }
    return best;
}

static void HitEvent(m3World* world, const m3ContactConstraint* c, int32_t best, int32_t shapeA,
                     int32_t shapeB)
{
    if (world->events.hitEventCount >= world->contacts.pairCapacity)
    {
        world->events.hitEventsDropped += 1;
        return;
    }
    m3ContactHitEvent* e = &world->events.hitEvents[world->events.hitEventCount++];
    e->shapeIdA = (m3ShapeId){shapeA + 1, world->shapes.shapePool.generations[shapeA]};
    e->shapeIdB = (m3ShapeId){shapeB + 1, world->shapes.shapePool.generations[shapeB]};
    m3Transform t = world->bodies.transforms[c->bodyA];
    m3Vec3 center = m3RotateVec3(t.q, world->bodies.localCenters[c->bodyA]);
    m3Vec3 arm = c->points[best].rA;
    e->point =
        (m3Pos3){t.p.x + (double)center.x + (double)arm.x, t.p.y + (double)center.y + (double)arm.y,
                 t.p.z + (double)center.z + (double)arm.z};
    e->normal = c->normal;
    e->approachSpeed = -c->points[best].relativeVelocity;
}

// At most one hit event for a pair that asked for them, in pair order: its
// fastest point over all its manifolds, the first one's on ties. The solved
// constraints are the pairs' own and then the further ones, each part in the
// order of the pairs, so the two are walked together.
static void HitEvents(m3World* world, const m3ContactPlan* plan)
{
    const m3ContactConstraint* all = plan->constraints;
    int32_t own = plan->count;
    while (own > 0 && all[own - 1].manifoldIndex >= world->contacts.pairCount)
    {
        own -= 1;
    }
    int32_t next[2] = {0, own};
    const int32_t end[2] = {own, plan->count};
    while (next[0] < end[0] || next[1] < end[1])
    {
        uint64_t key = UINT64_MAX;
        for (int32_t part = 0; part < 2; ++part)
        {
            uint64_t there = next[part] < end[part]
                                 ? m3ContactKey(world, all[next[part]].manifoldIndex)
                                 : UINT64_MAX;
            key = there < key ? there : key;
        }
        int32_t shapeA = (int32_t)(key >> 32);
        int32_t shapeB = (int32_t)(key & 0xFFFFFFFFu);
        bool asked =
            world->shapes.shapeHitEvents[shapeA] != 0 || world->shapes.shapeHitEvents[shapeB] != 0;
        const m3ContactConstraint* hit = NULL;
        int32_t best = -1;
        for (int32_t part = 0; part < 2; ++part)
        {
            for (; next[part] < end[part] &&
                   m3ContactKey(world, all[next[part]].manifoldIndex) == key;
                 ++next[part])
            {
                const m3ContactConstraint* c = &all[next[part]];
                int32_t point = asked ? FastestHit(world, c) : -1;
                if (point >= 0 && (hit == NULL || c->points[point].relativeVelocity <
                                                      hit->points[best].relativeVelocity))
                {
                    hit = c;
                    best = point;
                }
            }
        }
        if (hit != NULL)
        {
            HitEvent(world, hit, best, shapeA, shapeB);
        }
    }
}

// Writes what a constraint pushed back. Whether its pair asked for hit events.
M3_NODISCARD static bool Store(m3World* world, const m3ContactConstraint* c)
{
    m3Manifold* manifold = m3ContactManifold(world, c->manifoldIndex);
    for (int32_t k = 0; k < c->pointCount; ++k)
    {
        manifold->points[k].normalImpulse = c->points[k].normalImpulse;
    }
    manifold->frictionImpulse =
        m3Add3(m3MulSV3(c->frictionImpulse1, c->t1), m3MulSV3(c->frictionImpulse2, c->t2));
    manifold->twistImpulse = c->twistImpulse;
    manifold->rollingImpulse = c->rollingImpulse;
    uint64_t key = m3ContactKey(world, c->manifoldIndex);
    return world->shapes.shapeHitEvents[(int32_t)(key >> 32)] != 0 ||
           world->shapes.shapeHitEvents[(int32_t)(key & 0xFFFFFFFFu)] != 0;
}

typedef struct PackTask
{
    m3World* world;
    m3ContactPlan* plan;
} PackTask;

// Fills blocks from their colors' lists. A block reads its own constraints and
// writes itself alone.
static void PackRange(int32_t begin, int32_t end, void* context)
{
    const PackTask* task = (const PackTask*)context;
    const m3ContactPlan* plan = task->plan;
    const m3SolverColoring* coloring = &plan->coloring;
    int32_t color = 0;
    for (int32_t b = begin; b < end; ++b)
    {
        while (b >= plan->blockStarts[color + 1])
        {
            color += 1;
        }
        int32_t first = coloring->starts[color] + (b - plan->blockStarts[color]) * M3_LANES;
        int32_t left = coloring->starts[color + 1] - first;
        m3ContactBlock* block = &plan->blocks[b];
        memset(block, 0, sizeof(*block));
        block->lanes = left < M3_LANES ? left : M3_LANES;
        for (int32_t lane = 0; lane < M3_LANES; ++lane)
        {
            if (lane < block->lanes)
            {
                int32_t index = coloring->lists[first + lane];
                m3PackContactLane(task->world, block, lane, &plan->constraints[index], index);
            }
            else
            {
                m3PadContactLane(block, lane);
            }
        }
    }
}

// Packs each color's constraints, in list order, into lane blocks. The
// overflow stays scalar: its constraints share bodies and run in order.
// A dynamic side is always awake (prepare keeps only awake islands'
// contacts), so every such side is colored and no two lanes of a color
// share one.
static void PackBlocks(m3World* world, m3ContactPlan* plan)
{
    const m3SolverColoring* coloring = &plan->coloring;
    int32_t blockCount = 0;
    for (int32_t color = 0; color < M3_GRAPH_COLORS; ++color)
    {
        plan->blockStarts[color] = blockCount;
        int32_t size = coloring->starts[color + 1] - coloring->starts[color];
        blockCount += (size + M3_LANES - 1) / M3_LANES;
    }
    plan->blockStarts[M3_GRAPH_COLORS] = blockCount;
    plan->blocks = NULL;
    if (world->contacts.scalarRows != 0 || blockCount == 0)
    {
        return;
    }
    plan->blocks = (m3ContactBlock*)m3StackAlloc(&world->scratch,
                                                 blockCount * (int32_t)sizeof(m3ContactBlock));
    if (plan->blocks == NULL)
    {
        return; // the scalar rows give the same result
    }
    PackTask task = {world, plan};
    const int32_t least = 32;
    if (world->enqueueTask != NULL && blockCount > 2 * least)
    {
        m3RunTasks(world, PackRange, &task, blockCount, least);
    }
    else
    {
        PackRange(0, blockCount, &task);
    }
}

bool m3ColorContacts(m3World* world, m3ContactPlan* plan)
{
    if (!m3FindSqueezes(world, plan))
    {
        return false;
    }
    int32_t count = plan->count;
    m3SolverColoring* out = &plan->coloring;
    int32_t maxBody = world->bodies.bodyPool.maxIndex;
    out->colors = (uint8_t*)m3StackAlloc(&world->scratch, count > 0 ? count : 1);
    uint32_t* used = (uint32_t*)m3StackAlloc(&world->scratch,
                                             maxBody > 0 ? maxBody * (int32_t)sizeof(uint32_t) : 4);
    out->lists =
        (int32_t*)m3StackAlloc(&world->scratch, count > 0 ? count * (int32_t)sizeof(int32_t) : 4);
    if (out->colors == NULL || used == NULL || out->lists == NULL)
    {
        return false;
    }
    memset(used, 0, (size_t)(maxBody > 0 ? maxBody : 1) * sizeof(uint32_t));
    int32_t counts[M3_GRAPH_COLORS + 1];
    memset(counts, 0, sizeof(counts));
    for (int32_t i = 0; i < count; ++i)
    {
        const m3ContactConstraint* c = &plan->constraints[i];
        bool colorsA = world->bodies.types[c->bodyA] == (uint8_t)m3_dynamicBody &&
                       world->bodies.awake[c->bodyA] != 0;
        bool colorsB = world->bodies.types[c->bodyB] == (uint8_t)m3_dynamicBody &&
                       world->bodies.awake[c->bodyB] != 0;
        uint32_t taken = (colorsA ? used[c->bodyA] : 0u) | (colorsB ? used[c->bodyB] : 0u);
        bool squeezed = plan->squeezed != NULL && plan->squeezed[i] != 0;
        int32_t color = squeezed ? M3_GRAPH_COLORS : 0;
        while (color < M3_GRAPH_COLORS && (taken & (1u << color)) != 0u)
        {
            color += 1;
        }
        if (color < M3_GRAPH_COLORS)
        {
            used[c->bodyA] |= colorsA ? 1u << color : 0u;
            used[c->bodyB] |= colorsB ? 1u << color : 0u;
        }
        out->colors[i] = (uint8_t)color;
        counts[color] += 1;
    }
    out->starts[0] = 0;
    for (int32_t color = 0; color <= M3_GRAPH_COLORS; ++color)
    {
        out->starts[color + 1] = out->starts[color] + counts[color];
    }
    int32_t fill[M3_GRAPH_COLORS + 1];
    memcpy(fill, out->starts, sizeof(fill));
    for (int32_t i = 0; i < count; ++i)
    {
        M3_ASSERT(world->bodies.types[plan->constraints[i].bodyA] != (uint8_t)m3_dynamicBody ||
                  world->bodies.awake[plan->constraints[i].bodyA] != 0);
        M3_ASSERT(world->bodies.types[plan->constraints[i].bodyB] != (uint8_t)m3_dynamicBody ||
                  world->bodies.awake[plan->constraints[i].bodyB] != 0);
        out->lists[fill[out->colors[i]]++] = i; // ascending within a color
    }
    PackBlocks(world, plan);
    return true;
}

// Color task->color of its stage over [begin, end): lane blocks, or
// constraints one by one.
static void ColorRange(int32_t begin, int32_t end, void* context)
{
    const m3ContactColorTask* task = (const m3ContactColorTask*)context;
    const m3ContactPlan* plan = task->plan;
    if (plan->blocks != NULL && task->color < M3_GRAPH_COLORS)
    {
        m3ContactBlock* blocks = plan->blocks + plan->blockStarts[task->color];
        for (int32_t k = begin; k < end; ++k)
        {
            m3RunContactBlock(task->world, plan, &blocks[k], task->stage);
        }
        return;
    }
    const int32_t* list = plan->coloring.lists + plan->coloring.starts[task->color];
    for (int32_t k = begin; k < end; ++k)
    {
        SolveConstraint(task->world, plan, &plan->constraints[list[k]], task->stage);
    }
}

// The lane block of a group and its size, or no block where the rows are scalar.
static m3ContactBlock* GroupOf(const m3ContactPlan* plan, int32_t first, int32_t* size)
{
    const m3SolverColoring* coloring = &plan->coloring;
    int32_t color = coloring->colors[coloring->lists[first]];
    int32_t left = coloring->starts[color + 1] - first;
    int32_t most = color < M3_GRAPH_COLORS ? M3_LANES : 1;
    *size = left < most ? left : most;
    if (plan->blocks == NULL || color == M3_GRAPH_COLORS)
    {
        return NULL;
    }
    return &plan->blocks[plan->blockStarts[color] + (first - coloring->starts[color]) / M3_LANES];
}

void m3RunContactGroup(m3World* world, const m3ContactPlan* plan, int32_t first,
                       m3ContactStage stage)
{
    int32_t size;
    m3ContactBlock* block = GroupOf(plan, first, &size);
    if (block != NULL)
    {
        m3RunContactBlock(world, plan, block, stage);
        return;
    }
    for (int32_t i = 0; i < size; ++i)
    {
        SolveConstraint(world, plan, &plan->constraints[plan->coloring.lists[first + i]], stage);
    }
}

int32_t m3ReadContactGroup(const m3ContactPlan* plan, int32_t first, m3ContactPush* out)
{
    int32_t size;
    const m3ContactBlock* block = GroupOf(plan, first, &size);
    for (int32_t i = 0; i < size; ++i)
    {
        const m3ContactConstraint* c = &plan->constraints[plan->coloring.lists[first + i]];
        m3ContactPush push = {
            {0}, c->frictionImpulse1, c->frictionImpulse2, c->twistImpulse, c->rollingImpulse};
        for (int32_t p = 0; p < M3_MANIFOLD_MAX_POINTS; ++p)
        {
            push.normal[p] =
                block != NULL ? block->points[p].normalImpulse[i] : c->points[p].normalImpulse;
        }
        if (block != NULL)
        {
            push.friction1 = block->frictionImpulse1[i];
            push.friction2 = block->frictionImpulse2[i];
            push.twist = block->twistImpulse[i];
            push.rolling = (m3Vec3){block->rollingImpulse[0][i], block->rollingImpulse[1][i],
                                    block->rollingImpulse[2][i]};
        }
        out[i] = push;
    }
    return size;
}

int32_t m3SetContactGroup(const m3ContactPlan* plan, int32_t first, const m3ContactPush* pushes)
{
    int32_t size;
    m3ContactBlock* block = GroupOf(plan, first, &size);
    for (int32_t i = 0; i < size; ++i)
    {
        const m3ContactPush* push = &pushes[i];
        if (block != NULL)
        {
            for (int32_t p = 0; p < M3_MANIFOLD_MAX_POINTS; ++p)
            {
                block->points[p].normalImpulse[i] = push->normal[p];
            }
            block->frictionImpulse1[i] = push->friction1;
            block->frictionImpulse2[i] = push->friction2;
            block->twistImpulse[i] = push->twist;
            block->rollingImpulse[0][i] = push->rolling.x;
            block->rollingImpulse[1][i] = push->rolling.y;
            block->rollingImpulse[2][i] = push->rolling.z;
            continue;
        }
        m3ContactConstraint* c = &plan->constraints[plan->coloring.lists[first + i]];
        for (int32_t p = 0; p < M3_MANIFOLD_MAX_POINTS; ++p)
        {
            c->points[p].normalImpulse = push->normal[p];
        }
        c->frictionImpulse1 = push->friction1;
        c->frictionImpulse2 = push->friction2;
        c->twistImpulse = push->twist;
        c->rollingImpulse = push->rolling;
    }
    return size;
}

void m3DescribeContactColor(m3ContactColorTask* task, m3Stage* out)
{
    const m3ContactPlan* plan = task->plan;
    int32_t color = task->color;
    int32_t size = plan->coloring.starts[color + 1] - plan->coloring.starts[color];
    out->fn = ColorRange;
    out->context = task;
    out->itemCount = size;
    int32_t least = 8;
    if (plan->blocks != NULL && color < M3_GRAPH_COLORS)
    {
        out->itemCount = plan->blockStarts[color + 1] - plan->blockStarts[color];
        least = 1;
    }
    // About sixteen claims a color: enough to share among the workers,
    // few enough that the claims cost nothing beside the work.
    out->grain = out->itemCount / 16 > least ? out->itemCount / 16 : least;
    if (size < 16 || color == M3_GRAPH_COLORS)
    {
        out->grain = out->itemCount > 0 ? out->itemCount : 1; // one block
    }
}

typedef struct ColorRun
{
    m3ContactColorTask colors[M3_GRAPH_COLORS + 1];
} ColorRun;

static void DescribeColor(int32_t index, void* context, m3Stage* out)
{
    m3DescribeContactColor(&((ColorRun*)context)->colors[index], out);
}

// What stops a heavy body on a light one is spent with that. The two have moved on when the
// next step begins, and there the same push would throw the light one away. So a game may
// read what the contacts of a row pushed, and the next step does not start from it.
static void SpendSqueezes(m3World* world, const m3ContactPlan* plan)
{
    for (int32_t i = 0; i < plan->squeezeCount; ++i)
    {
        const m3Squeeze* row = &plan->squeezes[i];
        for (int32_t p = 0; p < row->count; ++p)
        {
            const m3ContactConstraint* c = &plan->constraints[row->parts[p].contact];
            m3ContactManifold(world, c->manifoldIndex)->points[0].flags |= M3_PUSH_SPENT;
        }
    }
}

// Colors run in order with a barrier between them; the overflow always
// runs serially. Bounce and store run once, serially, in canonical
// order, on the constraints: the blocks hand their impulses back first.
void m3RunContactStage(m3World* world, const m3ContactPlan* plan, m3ContactStage stage)
{
    if (stage == m3_contactRestitution || stage == m3_contactStore)
    {
        if (stage == m3_contactRestitution && plan->blocks != NULL)
        {
            for (int32_t k = 0; k < plan->blockStarts[M3_GRAPH_COLORS]; ++k)
            {
                m3UnpackContactBlock(&plan->blocks[k], plan->constraints);
            }
        }
        if (stage == m3_contactStore)
        {
            SpendSqueezes(world, plan);
        }
        bool asked = false;
        for (int32_t i = 0; i < plan->count; ++i)
        {
            if (stage == m3_contactRestitution)
            {
                Restitution(world, &plan->constraints[i]);
            }
            else
            {
                asked = Store(world, &plan->constraints[i]) || asked;
            }
        }
        if (asked)
        {
            HitEvents(world, plan);
        }
        return;
    }
    ColorRun run;
    for (int32_t color = 0; color <= M3_GRAPH_COLORS; ++color)
    {
        run.colors[color] = (m3ContactColorTask){world, plan, color, stage};
    }
    m3RunStages(world, M3_GRAPH_COLORS + 1, DescribeColor, &run, plan->count);
}
