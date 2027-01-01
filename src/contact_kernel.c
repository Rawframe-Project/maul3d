// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
// Copyright (c) 2025 Erin Catto (Box3D)
//
// The contact kernel. Each stage gathers the velocities of a block's
// bodies into lane vectors, works through the rows of every lane at
// once, and scatters the velocities back.
//
// The rows are the scalar rows of contact_solver.c, operation for
// operation: the same products and sums in the same order, no fused
// multiply-add, and each branch of the scalar code taken as a select
// between both outcomes. A lane therefore produces the bits the scalar
// row produces for its constraint, and a test holds the two paths to
// that. What the scalar code skips (a point the constraint does not
// have, a side that does not move, rolling with no resistance) the
// kernel computes and then discards.
//
// Altered from Box3D's contact_solver.c.
// Theirs: the rows, as in contact_solver.c here.
// Ours: the lanes, and what lands together.
// Their license is in LICENSES/MIT-box3d.txt.

#include "contact_kernel.h"

#include "contact_mass.h"
#include "fpenv.h"
#include "lanes.h"
#include "simd.h"
#include "world_internal.h"

#include <math.h>
#include <string.h>

static m3LaneMat LoadMat(const float src[9][M3_LANES])
{
    m3LaneMat m = {m3LaneLoadV3((const float (*)[M3_LANES])src[0]),
                   m3LaneLoadV3((const float (*)[M3_LANES])src[3]),
                   m3LaneLoadV3((const float (*)[M3_LANES])src[6])};
    return m;
}

// Cramer's rule, with its determinant.
static m3LaneV3 Cramer(const m3LaneMat* k, m3LaneV3 b, m3f8* detOut)
{
    m3LaneV3 cxy = m3LaneCross3(k->cy, k->cz);
    m3f8 det = m3LaneDot3(k->cx, cxy);
    m3f8 inv = m3F8Div(m3F8Set1(1.0f), det);
    m3LaneV3 x = {m3F8Mul(inv, m3LaneDot3(b, cxy)),
                  m3F8Mul(inv, m3LaneDot3(k->cx, m3LaneCross3(b, k->cz))),
                  m3F8Mul(inv, m3LaneDot3(k->cx, m3LaneCross3(k->cy, b)))};
    *detOut = det;
    return x;
}

static m3f8 Abs(m3f8 a)
{
    return m3F8Max(a, m3F8Neg(a));
}

M3_NODISCARD static bool AllLanesSet(m3f8 mask)
{
    float lanes[M3_LANES];
    m3F8Store(lanes, mask);
    for (int32_t i = 0; i < M3_LANES; ++i)
    {
        uint32_t bits;
        memcpy(&bits, &lanes[i], sizeof(bits));
        if (bits == 0u)
        {
            return false;
        }
    }
    return true;
}

// m3Solve3AtScale lane by lane, with the same arithmetic.
static m3LaneV3 SolveAtScale(const m3LaneMat* k, m3LaneV3 b, m3f8 scale)
{
    m3f8 zero = m3F8Zero();
    m3LaneV3 zero3 = {zero, zero, zero};
    const m3LaneV3* cols[3] = {&k->cx, &k->cy, &k->cz};
    m3LaneMat unit;
    m3LaneV3* units[3] = {&unit.cx, &unit.cy, &unit.cz};
    for (int32_t c = 0; c < 3; ++c)
    {
        units[c]->x = m3F8Div(cols[c]->x, scale);
        units[c]->y = m3F8Div(cols[c]->y, scale);
        units[c]->z = m3F8Div(cols[c]->z, scale);
    }
    m3f8 det;
    m3LaneV3 y = Cramer(&unit, b, &det);
    y = m3LaneSelect3(m3F8EQ(det, zero), zero3, y);
    y = (m3LaneV3){m3F8Div(y.x, scale), m3F8Div(y.y, scale), m3F8Div(y.z, scale)};
    m3f8 finite = m3F8And(m3F8And(m3F8EQ(m3F8Sub(y.x, y.x), zero), m3F8EQ(m3F8Sub(y.y, y.y), zero)),
                          m3F8EQ(m3F8Sub(y.z, y.z), zero));
    m3f8 usable = m3F8And(m3F8And(m3F8GT(scale, zero), m3F8LT(scale, m3F8Set1(HUGE_VALF))), finite);
    return m3LaneSelect3(usable, y, zero3);
}

// m3Solve3 lane by lane, with the same arithmetic: a lane whose
// determinant is not a normal float, zero included, is solved at the scale
// of its largest entry, where a singular matrix gives zero. The scaled pass runs only
// when some lane needs it.
static m3LaneV3 Solve3(const m3LaneMat* k, m3LaneV3 b)
{
    m3f8 det;
    m3LaneV3 x = Cramer(k, b, &det);
    m3f8 zero = m3F8Zero();
    m3f8 size = Abs(det);
    // Above the largest subnormal and below infinity: a normal float. A
    // zero determinant is solved at scale too, which gives zero for a
    // singular matrix and the solution for one whose determinant only
    // underflowed.
    m3f8 direct =
        m3F8And(m3F8GT(size, m3F8Set1(0x1.fffffcp-127f)), m3F8LT(size, m3F8Set1(HUGE_VALF)));
    if (AllLanesSet(direct))
    {
        return x;
    }
    m3f8 scale = zero;
    const m3LaneV3* cols[3] = {&k->cx, &k->cy, &k->cz};
    for (int32_t c = 0; c < 3; ++c)
    {
        scale = m3F8Max(scale, m3F8Max(Abs(cols[c]->x), m3F8Max(Abs(cols[c]->y), Abs(cols[c]->z))));
    }
    return m3LaneSelect3(direct, x, SolveAtScale(k, b, scale));
}

void m3SolveLanes3(const float k[9][M3_LANES], const float b[3][M3_LANES], float out[3][M3_LANES])
{
    m3LaneMat m = LoadMat(k);
    m3LaneStoreV3(out, Solve3(&m, m3LaneLoadV3(b)));
}

void m3SolveLanes3AtScale(const float k[9][M3_LANES], const float b[3][M3_LANES],
                          const float scale[M3_LANES], float out[3][M3_LANES])
{
    m3LaneMat m = LoadMat(k);
    m3LaneV3 x = SolveAtScale(&m, m3LaneLoadV3(b), m3F8Load(scale));
    m3LaneStoreV3(out, x);
}

// Both bodies of every lane during one stage.
typedef struct Pair
{
    m3LaneV3 vA;
    m3LaneV3 wA;
    m3LaneV3 vB;
    m3LaneV3 wB;
    m3f8 movesA;
    m3f8 movesB;
    m3f8 mA;
    m3f8 mB;
    m3LaneMat iA;
    m3LaneMat iB;
} Pair;

static void GatherVec3(const m3Vec3* values, const int32_t* bodies, float lanes[3][M3_LANES])
{
    for (int32_t lane = 0; lane < M3_LANES; ++lane)
    {
        m3Vec3 v = values[bodies[lane]];
        lanes[0][lane] = v.x;
        lanes[1][lane] = v.y;
        lanes[2][lane] = v.z;
    }
}

static Pair GatherPair(const m3World* world, const m3ContactBlock* b)
{
    float lanes[4][3][M3_LANES];
    GatherVec3(world->bodies.linearVelocities, b->bodyA, lanes[0]);
    GatherVec3(world->bodies.angularVelocities, b->bodyA, lanes[1]);
    GatherVec3(world->bodies.linearVelocities, b->bodyB, lanes[2]);
    GatherVec3(world->bodies.angularVelocities, b->bodyB, lanes[3]);
    Pair p;
    p.vA = m3LaneLoadV3((const float (*)[M3_LANES])lanes[0]);
    p.wA = m3LaneLoadV3((const float (*)[M3_LANES])lanes[1]);
    p.vB = m3LaneLoadV3((const float (*)[M3_LANES])lanes[2]);
    p.wB = m3LaneLoadV3((const float (*)[M3_LANES])lanes[3]);
    p.movesA = m3F8Load(b->movesA);
    p.movesB = m3F8Load(b->movesB);
    p.mA = m3F8Load(b->invMassA);
    p.mB = m3F8Load(b->invMassB);
    p.iA = LoadMat((const float (*)[M3_LANES])b->invIA);
    p.iB = LoadMat((const float (*)[M3_LANES])b->invIB);
    return p;
}

// Only dynamic sides are written: a static or kinematic body appears in
// many lanes of one color, and even an unchanged write would race.
static void ScatterPair(m3World* world, const m3ContactBlock* b, const Pair* p)
{
    float lanes[4][3][M3_LANES];
    m3LaneStoreV3(lanes[0], p->vA);
    m3LaneStoreV3(lanes[1], p->wA);
    m3LaneStoreV3(lanes[2], p->vB);
    m3LaneStoreV3(lanes[3], p->wB);
    for (int32_t lane = 0; lane < b->lanes; ++lane)
    {
        int32_t body = b->bodyA[lane];
        if (world->bodies.types[body] == (uint8_t)m3_dynamicBody)
        {
            world->bodies.linearVelocities[body] =
                (m3Vec3){lanes[0][0][lane], lanes[0][1][lane], lanes[0][2][lane]};
            world->bodies.angularVelocities[body] =
                (m3Vec3){lanes[1][0][lane], lanes[1][1][lane], lanes[1][2][lane]};
        }
        body = b->bodyB[lane];
        if (world->bodies.types[body] == (uint8_t)m3_dynamicBody)
        {
            world->bodies.linearVelocities[body] =
                (m3Vec3){lanes[2][0][lane], lanes[2][1][lane], lanes[2][2][lane]};
            world->bodies.angularVelocities[body] =
                (m3Vec3){lanes[3][0][lane], lanes[3][1][lane], lanes[3][2][lane]};
        }
    }
}

// B's point velocity minus A's.
static m3LaneV3 RelativeVelocity(const Pair* p, m3LaneV3 rA, m3LaneV3 rB)
{
    return m3LaneSub3(m3LaneAdd3(p->vB, m3LaneCross3(p->wB, rB)),
                      m3LaneAdd3(p->vA, m3LaneCross3(p->wA, rA)));
}

// The impulse on B at rB and its opposite on A at rA, in the lanes of
// mask.
static void Push(Pair* p, m3LaneV3 impulse, m3LaneV3 rA, m3LaneV3 rB, m3f8 mask)
{
    m3f8 onA = m3F8And(p->movesA, mask);
    m3f8 onB = m3F8And(p->movesB, mask);
    p->vA = m3LaneSelect3(onA, m3LaneSub3(p->vA, m3LaneScale3(p->mA, impulse)), p->vA);
    p->wA = m3LaneSelect3(onA, m3LaneSub3(p->wA, m3LaneMulMV3(&p->iA, m3LaneCross3(rA, impulse))),
                          p->wA);
    p->vB = m3LaneSelect3(onB, m3LaneAdd3(p->vB, m3LaneScale3(p->mB, impulse)), p->vB);
    p->wB = m3LaneSelect3(onB, m3LaneAdd3(p->wB, m3LaneMulMV3(&p->iB, m3LaneCross3(rB, impulse))),
                          p->wB);
}

// An angular impulse on B and its opposite on A, in the lanes of mask.
static void Turn(Pair* p, m3LaneV3 impulse, m3f8 mask)
{
    m3f8 onA = m3F8And(p->movesA, mask);
    m3f8 onB = m3F8And(p->movesB, mask);
    p->wA = m3LaneSelect3(onA, m3LaneSub3(p->wA, m3LaneMulMV3(&p->iA, impulse)), p->wA);
    p->wB = m3LaneSelect3(onB, m3LaneAdd3(p->wB, m3LaneMulMV3(&p->iB, impulse)), p->wB);
}

static m3f8 AllLanes(void)
{
    return m3F8EQ(m3F8Zero(), m3F8Zero());
}

static void WarmStart(Pair* p, const m3ContactBlock* b)
{
    m3LaneV3 n = m3LaneLoadV3(b->normal);
    for (int32_t k = 0; k < b->pointCount; ++k)
    {
        const m3LanePoint* pt = &b->points[k];
        Push(p, m3LaneScale3(m3F8Load(pt->normalImpulse), n), m3LaneLoadV3(pt->rA),
             m3LaneLoadV3(pt->rB), m3F8Load(pt->active));
    }
    m3LaneV3 f = m3LaneAdd3(m3LaneScale3(m3F8Load(b->frictionImpulse1), m3LaneLoadV3(b->t1)),
                            m3LaneScale3(m3F8Load(b->frictionImpulse2), m3LaneLoadV3(b->t2)));
    Push(p, f, m3LaneLoadV3(b->originA), m3LaneLoadV3(b->originB), AllLanes());
    Turn(p, m3LaneAdd3(m3LaneScale3(m3F8Load(b->twistImpulse), n), m3LaneLoadV3(b->rollingImpulse)),
         AllLanes());
}

// The pass's normal impulses: their sum budgets friction and rolling,
// their lever-weighted sum the twist.
typedef struct Budget
{
    m3f8 normal;
    m3f8 twist;
} Budget;

// How far each lane's bodies moved and turned since the step began.
typedef struct Drift
{
    m3LaneV3 drift; // B's translation minus A's
    m3f8 rise;      // RiseOf of contact_solver.c
    m3LaneQuat qA;
    m3LaneQuat qB;
} Drift;

// Zero in a lane without a round shape, so a block without any skips it.
static m3f8 RiseOf(const m3ContactBlock* b, m3LaneQuat qA, m3LaneQuat qB)
{
    m3LaneV3 n = m3LaneLoadV3(b->normal);
    m3f8 one = m3F8Set1(1.0f);
    m3f8 cosA = m3LaneDot3(n, m3LaneRotate(qA, n));
    m3f8 cosB = m3LaneDot3(n, m3LaneRotate(qB, n));
    return m3F8Add(m3F8Mul(m3F8Load(b->radiusA), m3F8Sub(one, cosA)),
                   m3F8Mul(m3F8Load(b->radiusB), m3F8Sub(one, cosB)));
}

static Drift GatherDrift(const m3ContactPlan* plan, const m3ContactBlock* b)
{
    float pos[2][3][M3_LANES];
    float rot[2][4][M3_LANES];
    GatherVec3(plan->deltaPos, b->bodyA, pos[0]);
    GatherVec3(plan->deltaPos, b->bodyB, pos[1]);
    for (int32_t lane = 0; lane < M3_LANES; ++lane)
    {
        m3Quat qA = plan->deltaRot[b->bodyA[lane]];
        m3Quat qB = plan->deltaRot[b->bodyB[lane]];
        rot[0][0][lane] = qA.x;
        rot[0][1][lane] = qA.y;
        rot[0][2][lane] = qA.z;
        rot[0][3][lane] = qA.w;
        rot[1][0][lane] = qB.x;
        rot[1][1][lane] = qB.y;
        rot[1][2][lane] = qB.z;
        rot[1][3][lane] = qB.w;
    }
    Drift d;
    d.drift = m3LaneSub3(m3LaneLoadV3((const float (*)[M3_LANES])pos[1]),
                         m3LaneLoadV3((const float (*)[M3_LANES])pos[0]));
    d.qA = m3LaneLoadQuat((const float (*)[M3_LANES])rot[0]);
    d.qB = m3LaneLoadQuat((const float (*)[M3_LANES])rot[1]);
    d.rise = b->rounds ? RiseOf(b, d.qA, d.qB) : m3F8Zero();
    return d;
}

// What one normal row of a pass aims at.
typedef struct Aim
{
    m3f8 target;
    m3f8 scale;
    m3f8 leak;
} Aim;

// TakeAim of contact_solver.c. The scalar row picks the target, mass scale and
// leak by branch; here all are computed and selected.
static inline Aim TakeAim(const m3World* world, const m3ContactPlan* plan, const m3ContactBlock* b,
                          const m3LanePoint* pt, Drift d, m3LaneV3 rA, m3LaneV3 rB, m3LaneV3 n,
                          bool soft)
{
    m3f8 zero = m3F8Zero();
    m3f8 one = m3F8Set1(1.0f);
    m3LaneV3 turnedA = m3LaneRotate(d.qA, rA);
    m3LaneV3 turnedB = m3LaneRotate(d.qB, rB);
    m3f8 s = m3F8Add(m3F8Load(pt->baseSeparation),
                     m3LaneDot3(m3LaneAdd3(d.drift, m3LaneSub3(turnedB, turnedA)), n));
    s = m3F8Sub(s, d.rise);
    m3f8 apart = m3F8GT(s, zero);
    m3f8 target = m3F8Mul(s, m3F8Set1(plan->invH));
    if (!soft)
    {
        return (Aim){m3F8Select(apart, target, zero), one, zero};
    }
    m3f8 push = m3F8Max(m3F8Mul(m3F8Load(b->biasRate), s), m3F8Set1(-world->contactPushMaxSpeed));
    return (Aim){m3F8Select(apart, target, push), m3F8Select(apart, one, m3F8Load(b->massScale)),
                 m3F8Select(apart, zero, m3F8Load(b->impulseScale))};
}

// PressTogether of contact_solver.c, in the lanes whose contact lands.
static M3_NOINLINE void PressTogether(const m3World* world, const m3ContactPlan* plan, Pair* p,
                                      m3ContactBlock* b, const Drift* drift, bool soft)
{
    Drift d = *drift;
    m3f8 zero = m3F8Zero();
    m3f8 target = zero;
    m3f8 scale = zero;
    m3f8 leak = zero;
    m3f8 least = m3F8Set1(HUGE_VALF);
    m3f8 presses = m3F8GT(m3F8Load(b->pressMass), zero);
    m3LaneV3 n = m3LaneLoadV3(b->normal);
    for (int32_t k = 0; k < b->pointCount; ++k)
    {
        const m3LanePoint* pt = &b->points[k];
        m3f8 active = m3F8Load(pt->active);
        m3f8 old = m3F8Load(pt->normalImpulse);
        m3LaneV3 atA = m3LaneLoadV3(pt->rA);
        m3LaneV3 atB = m3LaneLoadV3(pt->rB);
        Aim aim = TakeAim(world, plan, b, pt, d, atA, atB, n, soft);
        target = m3F8Select(active, m3F8Add(target, aim.target), target);
        scale = m3F8Select(active, m3F8Add(scale, aim.scale), scale);
        leak = m3F8Select(active, m3F8Add(leak, m3F8Mul(aim.leak, old)), leak);
        least = m3F8Select(active, m3F8Min(least, old), least);
        m3f8 vn = m3LaneDot3(RelativeVelocity(p, atA, atB), n);
        m3f8 closes = m3F8LT(m3F8Add(vn, aim.target), zero);
        m3f8 joins = m3F8Select(m3F8GT(old, zero), AllLanes(), closes);
        presses = m3F8Select(active, m3F8And(presses, joins), presses);
    }
    m3f8 mass = m3F8Load(b->pressMass);
    m3f8 share = m3F8Load(b->share);
    m3LaneV3 rA = m3LaneLoadV3(b->originA);
    m3LaneV3 rB = m3LaneLoadV3(b->originB);
    m3f8 closing = m3F8Add(m3LaneDot3(RelativeVelocity(p, rA, rB), n), m3F8Mul(target, share));
    m3f8 all = m3F8Sub(m3F8Mul(m3F8Mul(m3F8Neg(mass), m3F8Mul(scale, share)), closing), leak);
    m3f8 each = m3F8Max(m3F8Mul(all, share), m3F8Neg(least));
    m3f8 sum = zero;
    for (int32_t k = 0; k < b->pointCount; ++k)
    {
        m3LanePoint* pt = &b->points[k];
        m3f8 pushed = m3F8And(presses, m3F8Load(pt->active));
        m3f8 old = m3F8Load(pt->normalImpulse);
        m3F8Store(pt->normalImpulse, m3F8Select(pushed, m3F8Add(old, each), old));
        sum = m3F8Select(pushed, m3F8Add(sum, each), sum);
    }
    Push(p, m3LaneScale3(sum, n), rA, rB, presses);
}

// The normal rows of contact_solver.c.
static Budget NormalRows(const m3World* world, const m3ContactPlan* plan, Pair* p,
                         m3ContactBlock* b, bool soft)
{
    Drift d = GatherDrift(plan, b);
    if (b->lands)
    {
        // Copies: what a call sees by its address stays out of the registers.
        Pair pushed = *p;
        Drift gone = d;
        PressTogether(world, plan, &pushed, b, &gone, soft);
        *p = pushed;
    }
    Budget budget = {m3F8Zero(), m3F8Zero()};
    m3LaneV3 n = m3LaneLoadV3(b->normal);
    m3f8 zero = m3F8Zero();
    for (int32_t k = 0; k < b->pointCount; ++k)
    {
        m3LanePoint* pt = &b->points[k];
        m3f8 active = m3F8Load(pt->active);
        m3LaneV3 rA = m3LaneLoadV3(pt->rA);
        m3LaneV3 rB = m3LaneLoadV3(pt->rB);
        Aim aim = TakeAim(world, plan, b, pt, d, rA, rB, n, soft);
        m3f8 vn = m3LaneDot3(RelativeVelocity(p, rA, rB), n);
        m3f8 old = m3F8Load(pt->normalImpulse);
        m3f8 change = m3F8Sub(
            m3F8Mul(m3F8Mul(m3F8Neg(m3F8Load(pt->normalMass)), aim.scale), m3F8Add(vn, aim.target)),
            m3F8Mul(aim.leak, old));
        m3f8 next = m3F8Select(active, m3F8Max(m3F8Add(old, change), zero), old);
        m3F8Store(pt->normalImpulse, next);
        m3f8 total = m3F8Load(pt->totalNormalImpulse);
        m3F8Store(pt->totalNormalImpulse, m3F8Select(active, m3F8Add(total, next), total));
        budget.normal = m3F8Select(active, m3F8Add(budget.normal, next), budget.normal);
        budget.twist = m3F8Select(
            active, m3F8Add(budget.twist, m3F8Mul(m3F8Load(pt->leverArm), next)), budget.twist);
        Push(p, m3LaneScale3(m3F8Sub(next, old), n), rA, rB, active);
    }
    return budget;
}

// Brakes spin about the normal within the twist budget.
static void TwistRow(Pair* p, m3ContactBlock* b, Budget budget)
{
    m3LaneV3 n = m3LaneLoadV3(b->normal);
    m3f8 spin = m3LaneDot3(n, m3LaneSub3(p->wB, p->wA));
    m3f8 bound = m3F8Mul(m3F8Load(b->friction), budget.twist);
    m3f8 old = m3F8Load(b->twistImpulse);
    m3f8 next = m3F8Sub(old, m3F8Mul(m3F8Load(b->twistMass), spin));
    m3f8 low = m3F8Neg(bound);
    next = m3F8Select(m3F8LT(next, low), low, m3F8Select(m3F8GT(next, bound), bound, next));
    m3F8Store(b->twistImpulse, next);
    Turn(p, m3LaneScale3(m3F8Sub(next, old), n), AllLanes());
}

// Brakes relative rotation within the rolling ball, in the lanes that
// have rolling resistance.
static void RollingRow(Pair* p, m3ContactBlock* b, Budget budget)
{
    m3f8 resistance = m3F8Load(b->rollingResistance);
    m3f8 rolls = m3F8GT(resistance, m3F8Zero());
    m3LaneMat k = LoadMat((const float (*)[M3_LANES])b->rollingK);
    m3LaneV3 old = m3LaneLoadV3(b->rollingImpulse);
    m3LaneV3 delta = m3LaneScale3(m3F8Set1(-1.0f), Solve3(&k, m3LaneSub3(p->wB, p->wA)));
    m3LaneV3 next = m3LaneAdd3(old, delta);
    m3f8 bound = m3F8Mul(resistance, budget.normal);
    m3f8 length2 = m3LaneDot3(next, next);
    m3f8 over = m3F8And(m3F8GT(length2, m3F8Mul(bound, bound)), m3F8GT(length2, m3F8Zero()));
    next = m3LaneSelect3(over, m3LaneScale3(m3F8Div(bound, m3F8Sqrt(length2)), next), next);
    delta = m3LaneSub3(next, old);
    m3LaneStoreV3(b->rollingImpulse, m3LaneSelect3(rolls, next, old));
    Turn(p, delta, rolls);
}

// The tangent pair at the manifold center within the Coulomb circle.
static void FrictionRows(Pair* p, m3ContactBlock* b, Budget budget)
{
    m3LaneV3 t1 = m3LaneLoadV3(b->t1);
    m3LaneV3 t2 = m3LaneLoadV3(b->t2);
    m3f8 k11 = m3F8Load(b->frictionK11);
    m3f8 k12 = m3F8Load(b->frictionK12);
    m3f8 k22 = m3F8Load(b->frictionK22);
    m3f8 old1 = m3F8Load(b->frictionImpulse1);
    m3f8 old2 = m3F8Load(b->frictionImpulse2);
    m3LaneV3 originA = m3LaneLoadV3(b->originA);
    m3LaneV3 originB = m3LaneLoadV3(b->originB);
    m3LaneV3 v = RelativeVelocity(p, originA, originB);
    m3f8 vt1 = m3F8Sub(m3LaneDot3(v, t1), m3F8Load(b->tangentVelocity1));
    m3f8 vt2 = m3F8Sub(m3LaneDot3(v, t2), m3F8Load(b->tangentVelocity2));
    m3f8 f1 = m3F8Sub(old1, m3F8Add(m3F8Mul(k11, vt1), m3F8Mul(k12, vt2)));
    m3f8 f2 = m3F8Sub(old2, m3F8Add(m3F8Mul(k12, vt1), m3F8Mul(k22, vt2)));
    m3f8 bound = m3F8Mul(m3F8Load(b->friction), budget.normal);
    m3f8 length2 = m3F8Add(m3F8Mul(f1, f1), m3F8Mul(f2, f2));
    m3f8 over = m3F8GT(length2, m3F8Mul(bound, bound));
    m3f8 length = m3F8Sqrt(length2);
    m3f8 scale = m3F8Select(m3F8GT(length, m3F8Zero()), m3F8Div(bound, length), m3F8Zero());
    f1 = m3F8Select(over, m3F8Mul(f1, scale), f1);
    f2 = m3F8Select(over, m3F8Mul(f2, scale), f2);
    m3LaneV3 delta =
        m3LaneAdd3(m3LaneScale3(m3F8Sub(f1, old1), t1), m3LaneScale3(m3F8Sub(f2, old2), t2));
    m3F8Store(b->frictionImpulse1, f1);
    m3F8Store(b->frictionImpulse2, f2);
    Push(p, delta, originA, originB, AllLanes());
}

static float Mask(bool on)
{
    uint32_t bits = on ? 0xFFFFFFFFu : 0u;
    float f;
    memcpy(&f, &bits, sizeof(f));
    return f;
}

static void PutV3(float dst[3][M3_LANES], int32_t lane, m3Vec3 v)
{
    dst[0][lane] = v.x;
    dst[1][lane] = v.y;
    dst[2][lane] = v.z;
}

static void PutMat(float dst[9][M3_LANES], int32_t lane, const m3Mat3* m)
{
    PutV3((float (*)[M3_LANES])dst[0], lane, m->cx);
    PutV3((float (*)[M3_LANES])dst[3], lane, m->cy);
    PutV3((float (*)[M3_LANES])dst[6], lane, m->cz);
}

// What turns with the bodies: their inverse inertias and the masses of the rows.
static void PutMasses(m3ContactBlock* block, int32_t lane, const m3ContactConstraint* c)
{
    PutMat(block->invIA, lane, &c->invIA);
    PutMat(block->invIB, lane, &c->invIB);
    block->frictionK11[lane] = c->frictionK11;
    block->frictionK12[lane] = c->frictionK12;
    block->frictionK22[lane] = c->frictionK22;
    block->twistMass[lane] = c->twistMass;
    block->pressMass[lane] = c->pressMass;
    PutMat(block->rollingK, lane, &c->rollingK);
    for (int32_t k = 0; k < c->pointCount; ++k)
    {
        block->points[k].normalMass[lane] = c->points[k].normalMass;
    }
}

static M3_NOINLINE void TurnBlock(const m3World* world, const m3ContactPlan* plan,
                                  m3ContactBlock* block)
{
    for (int32_t lane = 0; lane < block->lanes; ++lane)
    {
        m3ContactConstraint* c = &plan->constraints[block->constraint[lane]];
        if (c->turns)
        {
            m3TurnContact(world, c);
            PutMasses(block, lane, c);
        }
    }
}

void m3RunContactBlock(m3World* world, const m3ContactPlan* plan, m3ContactBlock* block,
                       m3ContactStage stage)
{
    if (stage == m3_contactRelax && block->turns)
    {
        TurnBlock(world, plan, block);
    }
    Pair p = GatherPair(world, block);
    if (stage == m3_contactWarmStart)
    {
        WarmStart(&p, block);
    }
    else
    {
        Budget budget = NormalRows(world, plan, &p, block, stage == m3_contactSolve);
        if (stage == m3_contactRelax)
        {
            TwistRow(&p, block, budget);
            if (block->rolls)
            {
                RollingRow(&p, block, budget);
            }
            FrictionRows(&p, block, budget);
        }
    }
    ScatterPair(world, block, &p);
}

void m3PackContactLane(const m3World* world, m3ContactBlock* block, int32_t lane,
                       const m3ContactConstraint* c, int32_t index)
{
    block->bodyA[lane] = c->bodyA;
    block->bodyB[lane] = c->bodyB;
    block->constraint[lane] = index;
    block->movesA[lane] = Mask(world->bodies.types[c->bodyA] == (uint8_t)m3_dynamicBody);
    block->movesB[lane] = Mask(world->bodies.types[c->bodyB] == (uint8_t)m3_dynamicBody);
    PutV3(block->normal, lane, c->normal);
    PutV3(block->t1, lane, c->t1);
    PutV3(block->t2, lane, c->t2);
    PutV3(block->originA, lane, c->originA);
    PutV3(block->originB, lane, c->originB);
    block->frictionImpulse1[lane] = c->frictionImpulse1;
    block->frictionImpulse2[lane] = c->frictionImpulse2;
    block->radiusA[lane] = c->radiusA;
    block->radiusB[lane] = c->radiusB;
    block->rounds = block->rounds || c->radiusA > 0.0f || c->radiusB > 0.0f;
    block->share[lane] = c->share;
    block->lands = block->lands || c->lands;
    block->turns = block->turns || c->turns;
    PutMasses(block, lane, c);
    block->twistImpulse[lane] = c->twistImpulse;
    block->tangentVelocity1[lane] = c->tangentVelocity1;
    block->tangentVelocity2[lane] = c->tangentVelocity2;
    block->friction[lane] = c->friction;
    block->invMassA[lane] = c->invMassA;
    block->invMassB[lane] = c->invMassB;
    block->biasRate[lane] = c->softness.biasRate;
    block->massScale[lane] = c->softness.massScale;
    block->impulseScale[lane] = c->softness.impulseScale;
    block->rollingResistance[lane] = c->rollingResistance;
    block->rolls = block->rolls || c->rollingResistance > 0.0f;
    PutV3(block->rollingImpulse, lane, c->rollingImpulse);
    for (int32_t k = 0; k < M3_MANIFOLD_MAX_POINTS; ++k)
    {
        m3LanePoint* pt = &block->points[k];
        bool has = k < c->pointCount;
        const m3ConstraintPoint* cp = &c->points[has ? k : 0];
        m3Vec3 zero = {0.0f, 0.0f, 0.0f};
        PutV3(pt->rA, lane, has ? cp->rA : zero);
        PutV3(pt->rB, lane, has ? cp->rB : zero);
        pt->baseSeparation[lane] = has ? cp->baseSeparation : 0.0f;
        pt->leverArm[lane] = has ? cp->leverArm : 0.0f;
        pt->normalImpulse[lane] = has ? cp->normalImpulse : 0.0f;
        pt->totalNormalImpulse[lane] = has ? cp->totalNormalImpulse : 0.0f;
        pt->active[lane] = Mask(has);
    }
    if (c->pointCount > block->pointCount)
    {
        block->pointCount = c->pointCount;
    }
}

void m3PadContactLane(m3ContactBlock* block, int32_t lane)
{
    // The block starts zeroed, so the lane's masks are already off; it
    // only needs valid bodies to read.
    block->bodyA[lane] = block->bodyA[0];
    block->bodyB[lane] = block->bodyB[0];
    block->constraint[lane] = -1;
}

void m3UnpackContactBlock(const m3ContactBlock* block, m3ContactConstraint* constraints)
{
    for (int32_t lane = 0; lane < block->lanes; ++lane)
    {
        m3ContactConstraint* c = &constraints[block->constraint[lane]];
        for (int32_t k = 0; k < c->pointCount; ++k)
        {
            c->points[k].normalImpulse = block->points[k].normalImpulse[lane];
            c->points[k].totalNormalImpulse = block->points[k].totalNormalImpulse[lane];
        }
        c->frictionImpulse1 = block->frictionImpulse1[lane];
        c->frictionImpulse2 = block->frictionImpulse2[lane];
        c->twistImpulse = block->twistImpulse[lane];
        c->rollingImpulse = (m3Vec3){block->rollingImpulse[0][lane], block->rollingImpulse[1][lane],
                                     block->rollingImpulse[2][lane]};
    }
}
