// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
// Copyright (c) 2025 Erin Catto (Box3D)
//
// Each function here is one of joint_spherical.c, joint_revolute.c,
// joint_row.c or joint_solver.c, with the same products and sums in the same
// order, those with a zero that a turning row has included: they can change a
// zero's sign. A lane whose numbers need another way (a row that cannot move, a
// block that a float cannot solve) is marked, and its joint is solved by the one
// by one form.
//
// Altered from Box3D's joint files.
// Theirs: the rows, as in joint_row.c here.
// Ours: the lanes.
// Their license is in LICENSES/MIT-box3d.txt.

#include "joint_lanes.h"

#include "core.h"
#include "manifold.h"
#include "world_internal.h"

#include <float.h>
#include <string.h>

typedef struct Bodies
{
    m3LaneV3 vA;
    m3LaneV3 wA;
    m3LaneV3 vB;
    m3LaneV3 wB;
    m3f8 mA;
    m3f8 mB;
    m3LaneMat iA;
    m3LaneMat iB;
} Bodies;

typedef struct Drive
{
    m3f8 bias;
    m3f8 scale;
    m3f8 leak;
} Drive;

// A row without a linear part, as m3TurnRow makes it.
typedef struct TurnRow
{
    m3LaneV3 lin; // a zero of either sign
    m3LaneV3 angA;
    m3LaneV3 angB;
} TurnRow;

typedef const float (*Lanes3)[M3_LANES];
typedef const float (*Lanes33)[3][M3_LANES];
typedef const float (*Lanes4)[M3_LANES];

bool m3JointHasLanes(const m3JointConstraint* c)
{
    uint32_t others = c->type == (uint8_t)m3_sphericalJoint
                          ? c->flags & ~(uint32_t)(M3_JOINT_LIMIT | M3_JOINT_CONE)
                          : c->flags & ~(uint32_t)M3_JOINT_LIMIT;
    return (c->type == (uint8_t)m3_sphericalJoint || c->type == (uint8_t)m3_revoluteJoint) &&
           others == 0;
}

// --- Between the joints and their lanes ---------------------------------------

static void PutVec3(float to[3][M3_LANES], int32_t lane, m3Vec3 v)
{
    to[0][lane] = v.x;
    to[1][lane] = v.y;
    to[2][lane] = v.z;
}

static m3Vec3 TakeVec3(const float from[3][M3_LANES], int32_t lane)
{
    return (m3Vec3){from[0][lane], from[1][lane], from[2][lane]};
}

static void PutQuat(float to[4][M3_LANES], int32_t lane, m3Quat q)
{
    to[0][lane] = q.x;
    to[1][lane] = q.y;
    to[2][lane] = q.z;
    to[3][lane] = q.w;
}

static void PutMat(float to[3][3][M3_LANES], int32_t lane, const m3Mat3* m)
{
    PutVec3(to[0], lane, m->cx);
    PutVec3(to[1], lane, m->cy);
    PutVec3(to[2], lane, m->cz);
}

static void PutImpulses(m3JointLanes* lanes, int32_t lane, const m3JointConstraint* c)
{
    PutVec3(lanes->impulse, lane, c->impulse);
    PutVec3(lanes->limitImpulse, lane, c->limitImpulse);
    lanes->perpImpulse[0][lane] = c->perpImpulse.x;
    lanes->perpImpulse[1][lane] = c->perpImpulse.y;
}

static void TakeImpulses(const m3JointLanes* lanes, int32_t lane, m3JointConstraint* c)
{
    c->impulse = TakeVec3((Lanes3)lanes->impulse, lane);
    c->limitImpulse = TakeVec3((Lanes3)lanes->limitImpulse, lane);
    c->perpImpulse.x = lanes->perpImpulse[0][lane];
    c->perpImpulse.y = lanes->perpImpulse[1][lane];
}

void m3PackJointLanes(m3JointLanes* lanes, const m3JointConstraint* joints, const int32_t* at)
{
    lanes->type = joints[at[0]].type;
    lanes->flags = joints[at[0]].flags;
    lanes->softness = joints[at[0]].softness; // all joints of a step have the same
    lanes->stands = false;
    lanes->alone = 0;
    for (int32_t lane = 0; lane < M3_LANES; ++lane)
    {
        const m3JointConstraint* c = &joints[at[lane]];
        M3_ASSERT(c->type == lanes->type && c->flags == lanes->flags);
        lanes->at[lane] = at[lane];
        lanes->bodyA[lane] = c->bodyA;
        lanes->bodyB[lane] = c->bodyB;
        PutVec3(lanes->rA, lane, c->rA);
        PutVec3(lanes->rB, lane, c->rB);
        PutVec3(lanes->deltaCenter, lane, c->deltaCenter);
        lanes->invMassA[lane] = c->invMassA;
        lanes->invMassB[lane] = c->invMassB;
        PutMat(lanes->invIA, lane, &c->invIA);
        PutMat(lanes->invIB, lane, &c->invIB);
        PutQuat(lanes->frameQA, lane, c->frameQA);
        PutQuat(lanes->frameQB, lane, c->frameQB);
        lanes->lowerLimit[lane] = c->lowerLimit;
        lanes->upperLimit[lane] = c->upperLimit;
        lanes->coneAngle[lane] = c->coneAngle;
        lanes->drive[lane] = c->springImpulse.x + c->perpImpulse.z;
        PutImpulses(lanes, lane, c);
    }
}

void m3UnpackJointLanes(const m3JointLanes* lanes, m3JointConstraint* joints)
{
    for (int32_t lane = 0; lane < M3_LANES; ++lane)
    {
        TakeImpulses(lanes, lane, &joints[lanes->at[lane]]);
    }
}

static Bodies Gather(const m3World* world, const m3JointLanes* lanes)
{
    float v[4][3][M3_LANES];
    for (int32_t lane = 0; lane < M3_LANES; ++lane)
    {
        int32_t a = lanes->bodyA[lane];
        int32_t b = lanes->bodyB[lane];
        PutVec3(v[0], lane, world->bodies.linearVelocities[a]);
        PutVec3(v[1], lane, world->bodies.angularVelocities[a]);
        PutVec3(v[2], lane, world->bodies.linearVelocities[b]);
        PutVec3(v[3], lane, world->bodies.angularVelocities[b]);
    }
    return (Bodies){m3LaneLoadV3((Lanes3)v[0]),
                    m3LaneLoadV3((Lanes3)v[1]),
                    m3LaneLoadV3((Lanes3)v[2]),
                    m3LaneLoadV3((Lanes3)v[3]),
                    m3F8Load(lanes->invMassA),
                    m3F8Load(lanes->invMassB),
                    m3LaneLoadMat((Lanes33)lanes->invIA),
                    m3LaneLoadMat((Lanes33)lanes->invIB)};
}

// Writes the dynamic bodies of the lanes that are not alone. A static body may
// stand in many lanes, and even an unchanged write would race.
static void Scatter(m3World* world, const m3JointLanes* lanes, const Bodies* b)
{
    float v[4][3][M3_LANES];
    m3LaneStoreV3(v[0], b->vA);
    m3LaneStoreV3(v[1], b->wA);
    m3LaneStoreV3(v[2], b->vB);
    m3LaneStoreV3(v[3], b->wB);
    for (int32_t lane = 0; lane < M3_LANES; ++lane)
    {
        const int32_t bodies[2] = {lanes->bodyA[lane], lanes->bodyB[lane]};
        for (int32_t k = 0; k < 2 && (lanes->alone & (1u << lane)) == 0; ++k)
        {
            if (world->bodies.types[bodies[k]] == (uint8_t)m3_dynamicBody)
            {
                world->bodies.linearVelocities[bodies[k]] = TakeVec3((Lanes3)v[2 * k], lane);
                world->bodies.angularVelocities[bodies[k]] = TakeVec3((Lanes3)v[2 * k + 1], lane);
            }
        }
    }
}

// --- Rows ----------------------------------------------------------------------

static inline TurnRow RowAbout(const float axis[3][M3_LANES])
{
    m3LaneV3 u = m3LaneLoadV3(axis);
    return (TurnRow){m3LaneSet3(0.0f, 0.0f, 0.0f), m3LaneNeg3(u), u};
}

static inline TurnRow Backward(const TurnRow* row)
{
    return (TurnRow){m3LaneNeg3(row->lin), m3LaneNeg3(row->angA), m3LaneNeg3(row->angB)};
}

static inline void Push(const TurnRow* row, Bodies* b, m3f8 impulse)
{
    b->vA = m3LaneAdd3(b->vA, m3LaneScale3(m3F8Mul(b->mA, impulse), row->lin));
    b->wA = m3LaneAdd3(b->wA, m3LaneMulMV3(&b->iA, m3LaneScale3(impulse, row->angA)));
    b->vB = m3LaneAdd3(b->vB, m3LaneScale3(m3F8Mul(b->mB, impulse), row->lin));
    b->wB = m3LaneAdd3(b->wB, m3LaneMulMV3(&b->iB, m3LaneScale3(impulse, row->angB)));
}

static inline void PushPoint(const m3JointLanesKept* kept, Bodies* b, m3LaneV3 impulse)
{
    m3LaneV3 armA = m3LaneLoadV3((Lanes3)kept->armA);
    m3LaneV3 armB = m3LaneLoadV3((Lanes3)kept->armB);
    b->vA = m3LaneSub3(b->vA, m3LaneScale3(b->mA, impulse));
    b->wA = m3LaneSub3(b->wA, m3LaneMulMV3(&b->iA, m3LaneCross3(armA, impulse)));
    b->vB = m3LaneAdd3(b->vB, m3LaneScale3(b->mB, impulse));
    b->wB = m3LaneAdd3(b->wB, m3LaneMulMV3(&b->iB, m3LaneCross3(armB, impulse)));
}

// m3ClampF.
static inline m3f8 Clamp(m3f8 a, m3f8 lo, m3f8 hi)
{
    return m3F8Max(lo, m3F8Min(a, hi));
}

static inline m3f8 CapBias(m3f8 bias)
{
    return Clamp(bias, m3F8Set1(-M3_SPEED_LIMIT), m3F8Set1(M3_SPEED_LIMIT));
}

// m3HeldDrive for errors of one.
static inline m3RowDrive UnitDrive(const m3JointLanes* lanes, const m3JointPass* pass)
{
    return m3HeldDrive(lanes->softness, 1.0f, pass->biased);
}

static inline Drive LimitDrive(const m3JointLanes* lanes, m3f8 C, const m3JointPass* pass)
{
    m3f8 open = m3F8GT(C, m3F8Zero());
    m3f8 ahead = m3F8Mul(C, m3F8Set1(pass->invH));
    m3f8 one = m3F8Set1(1.0f);
    if (!pass->biased)
    {
        return (Drive){m3F8Select(open, ahead, m3F8Zero()), one, m3F8Zero()};
    }
    m3Softness soft = lanes->softness;
    m3f8 pull = m3F8Mul(m3F8Set1(soft.massScale * soft.biasRate), C);
    return (Drive){m3F8Select(open, ahead, pull), m3F8Select(open, one, m3F8Set1(soft.massScale)),
                   m3F8Select(open, m3F8Zero(), m3F8Set1(soft.impulseScale))};
}

// m3SolveRowOfMass for a row that only pushes. No lane that counts has a mass
// of zero.
static inline void SolvePush(const TurnRow* row, m3f8 mass, Bodies* b, Drive drive,
                             float accumulated[M3_LANES])
{
    m3f8 old = m3F8Load(accumulated);
    m3f8 speed = m3F8Add(m3F8Add(m3F8Add(m3LaneDot3(row->lin, b->vA), m3LaneDot3(row->angA, b->wA)),
                                 m3LaneDot3(row->lin, b->vB)),
                         m3LaneDot3(row->angB, b->wB));
    m3f8 step = m3F8Mul(mass, m3F8Add(m3F8Mul(drive.scale, speed), CapBias(drive.bias)));
    m3f8 next = m3F8Sub(m3F8Sub(old, step), m3F8Mul(drive.leak, old));
    m3f8 bound = m3F8Mul(mass, m3F8Set1(M3_ROW_SPEED_BOUND));
    m3f8 lo = m3F8Max(m3F8Zero(), m3F8Neg(bound));
    m3f8 hi = m3F8Min(m3F8Set1(M3_ROW_FREE), bound);
    m3f8 below = m3F8LT(next, lo);
    next = m3F8Select(below, lo, m3F8Select(m3F8GT(next, hi), hi, next));
    m3F8Store(accumulated, next);
    Push(row, b, m3F8Sub(next, old));
}

// m3SolveLimits about the first axis.
static void SolveLimits(m3JointLanes* lanes, Bodies* b, const m3JointPass* pass)
{
    const m3JointLanesKept* kept = &lanes->kept;
    TurnRow row = RowAbout((Lanes3)kept->axes[0]);
    m3f8 mass = m3F8Load(kept->masses[0]);
    m3f8 value = m3F8Load(kept->values[0]);
    m3f8 above = m3F8Sub(value, m3F8Load(lanes->lowerLimit));
    SolvePush(&row, mass, b, LimitDrive(lanes, above, pass), lanes->limitImpulse[0]);
    TurnRow back = Backward(&row);
    m3f8 left = m3F8Sub(m3F8Load(lanes->upperLimit), value);
    SolvePush(&back, mass, b, LimitDrive(lanes, left, pass), lanes->limitImpulse[1]);
}

// --- The pose --------------------------------------------------------------------

typedef struct Frames
{
    m3LaneQuat a;
    m3LaneQuat b;
    m3LaneQuat rel;
} Frames;

// The lanes that a mask does not hold.
static uint32_t Unset(m3f8 mask)
{
    float marks[M3_LANES];
    m3F8Store(marks, m3F8Select(mask, m3F8Set1(1.0f), m3F8Zero()));
    uint32_t lanes = 0;
    for (uint32_t lane = 0; lane < M3_LANES; ++lane)
    {
        lanes |= marks[lane] == 0.0f ? 1u << lane : 0u;
    }
    return lanes;
}

// CurrentPose of joint_solver.c, and m3PoseFrames.
static Frames KeepPose(m3JointLanes* lanes, const m3Vec3* deltaPos, const m3Quat* deltaRot)
{
    float moves[2][3][M3_LANES];
    float turns[2][4][M3_LANES];
    for (int32_t lane = 0; lane < M3_LANES; ++lane)
    {
        PutVec3(moves[0], lane, deltaPos[lanes->bodyA[lane]]);
        PutVec3(moves[1], lane, deltaPos[lanes->bodyB[lane]]);
        PutQuat(turns[0], lane, deltaRot[lanes->bodyA[lane]]);
        PutQuat(turns[1], lane, deltaRot[lanes->bodyB[lane]]);
    }
    m3LaneQuat turnA = m3LaneLoadQuat((Lanes4)turns[0]);
    m3LaneQuat turnB = m3LaneLoadQuat((Lanes4)turns[1]);
    m3LaneV3 armA = m3LaneRotate(turnA, m3LaneLoadV3((Lanes3)lanes->rA));
    m3LaneV3 armB = m3LaneRotate(turnB, m3LaneLoadV3((Lanes3)lanes->rB));
    m3LaneV3 moved = m3LaneSub3(m3LaneLoadV3((Lanes3)moves[1]), m3LaneLoadV3((Lanes3)moves[0]));
    m3LaneStoreV3(lanes->kept.armA, armA);
    m3LaneStoreV3(lanes->kept.armB, armB);
    m3LaneStoreV3(lanes->kept.gap, m3LaneAdd3(m3LaneAdd3(moved, m3LaneSub3(armB, armA)),
                                              m3LaneLoadV3((Lanes3)lanes->deltaCenter)));
    Frames f;
    f.a = m3LaneMulQuat(turnA, m3LaneLoadQuat((Lanes4)lanes->frameQA));
    f.b = m3LaneMulQuat(turnB, m3LaneLoadQuat((Lanes4)lanes->frameQB));
    f.rel = m3LaneMulQuat(m3LaneConjugate(f.a), f.b);
    m3f8 far = m3F8LT(f.rel.w, m3F8Zero());
    const m3LaneQuat b = {m3F8Neg(f.b.x), m3F8Neg(f.b.y), m3F8Neg(f.b.z), m3F8Neg(f.b.w)};
    const m3LaneQuat r = {m3F8Neg(f.rel.x), m3F8Neg(f.rel.y), m3F8Neg(f.rel.z), m3F8Neg(f.rel.w)};
    f.b = m3LaneSelectQuat(far, b, f.b);
    f.rel = m3LaneSelectQuat(far, r, f.rel);
    return f;
}

static void Angles(m3f8 y, m3f8 x, float scale, float out[M3_LANES])
{
    float ys[M3_LANES];
    float xs[M3_LANES];
    m3F8Store(ys, y);
    m3F8Store(xs, x);
    for (int32_t lane = 0; lane < M3_LANES; ++lane)
    {
        out[lane] = scale * m3Atan2(ys[lane], xs[lane]);
    }
}

// Keeps a turning row and its mass. A lane whose row cannot move leaves *good.
static void KeepAxis(m3JointLanes* lanes, int32_t k, m3LaneV3 axis, m3f8* good)
{
    m3LaneMat iA = m3LaneLoadMat((Lanes33)lanes->invIA);
    m3LaneMat iB = m3LaneLoadMat((Lanes33)lanes->invIB);
    m3LaneV3 back = m3LaneNeg3(axis);
    m3f8 mass = m3F8Add(m3LaneDot3(back, m3LaneMulMV3(&iA, back)),
                        m3LaneDot3(axis, m3LaneMulMV3(&iB, axis)));
    *good = m3F8And(*good, m3F8GT(mass, m3F8Zero()));
    m3LaneStoreV3(lanes->kept.axes[k], axis);
    m3F8Store(lanes->kept.masses[k], m3F8Div(m3F8Set1(1.0f), mass));
}

// --- Ball joints ------------------------------------------------------------------

// TwistRow of joint_spherical.c.
static void KeepTwist(m3JointLanes* lanes, const Frames* f, m3f8* good)
{
    m3LaneQuat q = f->rel;
    m3f8 norm = m3F8Add(m3F8Mul(q.w, q.w), m3F8Mul(q.z, q.z));
    *good = m3F8And(*good, m3F8GT(norm, m3F8Set1(1.0e-12f)));
    m3LaneV3 local = {m3F8Div(m3F8Add(m3F8Mul(q.w, q.y), m3F8Mul(q.z, q.x)), norm),
                      m3F8Div(m3F8Sub(m3F8Mul(q.z, q.y), m3F8Mul(q.w, q.x)), norm), m3F8Set1(1.0f)};
    Angles(q.z, q.w, 2.0f, lanes->kept.values[0]);
    KeepAxis(lanes, 0, m3LaneRotate(f->a, local), good);
}

// ConeRow of joint_spherical.c. Aligned axes have no direction between them, and
// their lanes take the one by one form's.
static void KeepCone(m3JointLanes* lanes, const Frames* f, m3f8* good)
{
    const m3LaneV3 z = m3LaneSet3(0.0f, 0.0f, 1.0f);
    m3LaneV3 zA = m3LaneRotate(f->a, z);
    m3LaneV3 zB = m3LaneRotate(f->b, z);
    m3LaneV3 n = m3LaneCross3(zA, zB);
    m3f8 s = m3F8Sqrt(m3LaneDot3(n, n));
    Angles(s, m3LaneDot3(zA, zB), 1.0f, lanes->kept.values[1]);
    n = m3LaneScale3(m3F8Div(m3F8Set1(1.0f), s), n);
    uint32_t aligned = Unset(m3F8GT(s, m3F8Set1(1.0e-6f)));
    if (aligned != 0)
    {
        float axes[3][M3_LANES];
        float swings[3][M3_LANES];
        m3LaneStoreV3(axes, zA);
        m3LaneStoreV3(swings, n);
        for (int32_t lane = 0; lane < M3_LANES; ++lane)
        {
            if ((aligned & (1u << lane)) != 0)
            {
                m3Vec3 any;
                m3Vec3 other;
                m3MakeTangentBasis(TakeVec3((Lanes3)axes, lane), &any, &other);
                PutVec3(swings, lane, any);
            }
        }
        n = m3LaneLoadV3((Lanes3)swings);
    }
    KeepAxis(lanes, 1, m3LaneNeg3(n), good);
}

// m3PointBlockOf, and what m3Solve3Direct and WithinBall ask of the block.
static void KeepPoint(m3JointLanes* lanes, m3f8* good)
{
    m3LaneMat iA = m3LaneLoadMat((Lanes33)lanes->invIA);
    m3LaneMat iB = m3LaneLoadMat((Lanes33)lanes->invIB);
    m3LaneV3 armA = m3LaneLoadV3((Lanes3)lanes->kept.armA);
    m3LaneV3 armB = m3LaneLoadV3((Lanes3)lanes->kept.armB);
    m3f8 mass = m3F8Add(m3F8Load(lanes->invMassA), m3F8Load(lanes->invMassB));
    m3LaneMat k;
    m3LaneV3* columns[3] = {&k.cx, &k.cy, &k.cz};
    for (int32_t a = 0; a < 3; ++a)
    {
        m3LaneV3 e = m3LaneSet3(a == 0 ? 1.0f : 0.0f, a == 1 ? 1.0f : 0.0f, a == 2 ? 1.0f : 0.0f);
        m3LaneV3 turnA = m3LaneCross3(m3LaneMulMV3(&iA, m3LaneCross3(armA, e)), armA);
        m3LaneV3 turnB = m3LaneCross3(m3LaneMulMV3(&iB, m3LaneCross3(armB, e)), armB);
        *columns[a] = m3LaneAdd3(m3LaneScale3(mass, e), m3LaneAdd3(turnA, turnB));
    }
    m3LaneStoreMat(lanes->kept.ball.point, &k);
    // m3DirectHolds.
    m3f8 det = m3LaneDot3(k.cx, m3LaneCross3(k.cy, k.cz));
    m3f8 least = m3F8Mul(m3F8Set1(0x1p-12f), m3F8Mul(m3F8Mul(k.cx.x, k.cy.y), k.cz.z));
    least = m3F8Max(least, m3F8Set1(FLT_MIN));
    m3f8 holds = m3F8And(m3F8Select(m3F8LT(det, least), m3F8Zero(), m3F8EQ(det, det)),
                         m3F8LT(det, m3F8Set1(FLT_MAX)));
    m3f8 smallest = m3F8Min(k.cx.x, m3F8Min(k.cy.y, k.cz.z));
    *good = m3F8And(*good, m3F8And(holds, m3F8GT(smallest, m3F8Zero())));
    m3f8 most = m3F8Div(m3F8Set1(M3_ROW_SPEED_BOUND), smallest);
    m3F8Store(lanes->kept.ball.most, m3F8Min(m3F8Set1(M3_ROW_FREE), most));
}

// m3SolvePointBlockOf.
static void SolvePoint(m3JointLanes* lanes, Bodies* b, const m3JointPass* pass)
{
    const m3JointLanesKept* kept = &lanes->kept;
    m3RowDrive unit = UnitDrive(lanes, pass);
    m3LaneV3 armA = m3LaneLoadV3((Lanes3)kept->armA);
    m3LaneV3 armB = m3LaneLoadV3((Lanes3)kept->armB);
    m3LaneV3 speed = m3LaneSub3(m3LaneAdd3(b->vB, m3LaneCross3(b->wB, armB)),
                                m3LaneAdd3(b->vA, m3LaneCross3(b->wA, armA)));
    m3LaneV3 bias = m3LaneScale3(m3F8Set1(unit.bias), m3LaneLoadV3((Lanes3)kept->gap));
    bias = (m3LaneV3){CapBias(bias.x), CapBias(bias.y), CapBias(bias.z)};
    m3LaneV3 rhs = m3LaneAdd3(m3LaneScale3(m3F8Set1(unit.scale), speed), bias);
    m3LaneMat k = m3LaneLoadMat((Lanes33)kept->ball.point);
    m3LaneV3 yz = m3LaneCross3(k.cy, k.cz);
    m3f8 inv = m3F8Div(m3F8Set1(1.0f), m3LaneDot3(k.cx, yz));
    m3LaneV3 solved = {m3F8Mul(inv, m3LaneDot3(rhs, yz)),
                       m3F8Mul(inv, m3LaneDot3(k.cx, m3LaneCross3(rhs, k.cz))),
                       m3F8Mul(inv, m3LaneDot3(k.cx, m3LaneCross3(k.cy, rhs)))};
    m3LaneV3 old = m3LaneLoadV3((Lanes3)lanes->impulse);
    m3LaneV3 next =
        m3LaneAdd3(old, m3LaneSub3(m3LaneNeg3(solved), m3LaneScale3(m3F8Set1(unit.leak), old)));
    m3f8 most = m3F8Load(kept->ball.most);
    m3f8 length2 = m3LaneDot3(next, next);
    m3LaneV3 held = m3LaneScale3(m3F8Div(most, m3F8Sqrt(length2)), next);
    next = m3LaneSelect3(m3F8GT(length2, m3F8Mul(most, most)), held, next);
    m3LaneStoreV3(lanes->impulse, next);
    PushPoint(kept, b, m3LaneSub3(next, old));
}

static void WarmStartBalls(const m3JointLanes* lanes, Bodies* b)
{
    if ((lanes->flags & M3_JOINT_LIMIT) != 0)
    {
        TurnRow twist = RowAbout((Lanes3)lanes->kept.axes[0]);
        Push(&twist, b,
             m3F8Sub(m3F8Load(lanes->limitImpulse[0]), m3F8Load(lanes->limitImpulse[1])));
    }
    if ((lanes->flags & M3_JOINT_CONE) != 0)
    {
        TurnRow cone = RowAbout((Lanes3)lanes->kept.axes[1]);
        Push(&cone, b, m3F8Load(lanes->limitImpulse[2]));
    }
    PushPoint(&lanes->kept, b, m3LaneLoadV3((Lanes3)lanes->impulse));
}

static void SolveBalls(m3JointLanes* lanes, Bodies* b, const m3JointPass* pass)
{
    if ((lanes->flags & M3_JOINT_LIMIT) != 0)
    {
        SolveLimits(lanes, b, pass);
    }
    if ((lanes->flags & M3_JOINT_CONE) != 0)
    {
        TurnRow cone = RowAbout((Lanes3)lanes->kept.axes[1]);
        m3f8 left = m3F8Sub(m3F8Load(lanes->coneAngle), m3F8Load(lanes->kept.values[1]));
        SolvePush(&cone, m3F8Load(lanes->kept.masses[1]), b, LimitDrive(lanes, left, pass),
                  lanes->limitImpulse[2]);
    }
    SolvePoint(lanes, b, pass);
}

// --- Hinges -----------------------------------------------------------------------

// The block's rows: two that hold the axes together and three that pin the
// anchors (m3PinRows).
#define HINGE_ROWS 5

// The angular parts of a pin's row k, A's then B's.
static inline void PinArms(const m3JointLanesKept* kept, int32_t k, m3LaneV3 out[2])
{
    m3LaneV3 e = m3LaneSet3(k == 0 ? 1.0f : 0.0f, k == 1 ? 1.0f : 0.0f, k == 2 ? 1.0f : 0.0f);
    out[0] = m3LaneNeg3(m3LaneCross3(m3LaneLoadV3((Lanes3)kept->armA), e));
    out[1] = m3LaneCross3(m3LaneLoadV3((Lanes3)kept->armB), e);
}

// The place of row i's coupling with row j below it, i > j, in the triangle.
static inline int32_t Below(int32_t i, int32_t j)
{
    return i * (i - 1) / 2 + j;
}

// FactorWide of joint_row.c with its floor for couplings taken in float. The
// pivots come as the couplings' diagonal. Returns the lanes it cannot factor.
static uint32_t Factor(double lower[10][M3_LANES], double pivots[HINGE_ROWS][M3_LANES])
{
    uint32_t bad = 0;
    for (int32_t j = 0; j < HINGE_ROWS; ++j)
    {
        double pivot[M3_LANES];
        memcpy(pivot, pivots[j], sizeof(pivot));
        for (int32_t m = 0; m < j; ++m)
        {
            const double* k = lower[Below(j, m)];
            for (int32_t lane = 0; lane < M3_LANES; ++lane)
            {
                pivot[lane] -= k[lane] * k[lane] * pivots[m][lane];
            }
        }
        for (uint32_t lane = 0; lane < M3_LANES; ++lane)
        {
            bad |= pivot[lane] > 1.0e-4 * pivots[j][lane] ? 0u : 1u << lane;
        }
        memcpy(pivots[j], pivot, sizeof(pivot));
        for (int32_t i = j + 1; i < HINGE_ROWS; ++i)
        {
            double sum[M3_LANES];
            memcpy(sum, lower[Below(i, j)], sizeof(sum));
            for (int32_t m = 0; m < j; ++m)
            {
                const double* a = lower[Below(i, m)];
                const double* b = lower[Below(j, m)];
                for (int32_t lane = 0; lane < M3_LANES; ++lane)
                {
                    sum[lane] -= a[lane] * b[lane] * pivots[m][lane];
                }
            }
            for (int32_t lane = 0; lane < M3_LANES; ++lane)
            {
                sum[lane] /= pivot[lane];
            }
            memcpy(lower[Below(i, j)], sum, sizeof(sum));
        }
    }
    return bad;
}

// The angular parts of the block's row i, A's then B's.
static inline void RowArms(const m3JointLanesKept* kept, int32_t i, m3LaneV3 out[2])
{
    if (i >= 2)
    {
        PinArms(kept, i - 2, out);
        return;
    }
    out[1] = m3LaneLoadV3((Lanes3)kept->hinge.turns[i]);
    out[0] = m3LaneNeg3(out[1]);
}

// Stores the coupling of two rows from the turning parts a and b, with the
// masses that a pin has with itself.
static void KeepCoupling(m3JointLanes* lanes, int32_t i, int32_t j, m3f8 a, m3f8 b)
{
    m3JointLanesKept* kept = &lanes->kept;
    if (j >= 2)
    {
        // Two pins share no mass; the zero they have instead makes a negative
        // one positive.
        a = m3F8Add(i == j ? m3F8Load(lanes->invMassA) : m3F8Zero(), a);
        a = i == j ? m3F8Add(a, m3F8Load(lanes->invMassB)) : a;
    }
    float coupling[M3_LANES];
    m3F8Store(coupling, m3F8Add(a, b));
    double* to = i == j ? kept->hinge.pivots[i] : kept->hinge.lower[Below(i, j)];
    for (int32_t lane = 0; lane < M3_LANES; ++lane)
    {
        to[lane] = (double)coupling[lane];
    }
    if (i == j)
    {
        m3F8Store(kept->hinge.most[i], m3F8Div(m3F8Set1(M3_ROW_SPEED_BOUND), m3F8Load(coupling)));
    }
}

// m3FactorRowBlock for a hinge's rows. Returns the lanes it cannot factor.
static uint32_t KeepBlock(m3JointLanes* lanes)
{
    m3JointLanesKept* kept = &lanes->kept;
    m3LaneMat iA = m3LaneLoadMat((Lanes33)lanes->invIA);
    m3LaneMat iB = m3LaneLoadMat((Lanes33)lanes->invIB);
    m3LaneV3 responseA[HINGE_ROWS];
    m3LaneV3 responseB[HINGE_ROWS];
    for (int32_t i = 0; i < HINGE_ROWS; ++i)
    {
        m3LaneV3 arms[2];
        RowArms(kept, i, arms);
        responseA[i] = m3LaneMulMV3(&iA, arms[0]);
        responseB[i] = m3LaneMulMV3(&iB, arms[1]);
        m3LaneStoreV3(kept->hinge.responseA[i], responseA[i]);
        m3LaneStoreV3(kept->hinge.responseB[i], responseB[i]);
        for (int32_t j = 0; j <= i; ++j)
        {
            KeepCoupling(lanes, i, j, m3LaneDot3(arms[0], responseA[j]),
                         m3LaneDot3(arms[1], responseB[j]));
        }
    }
    return Factor(kept->hinge.lower, kept->hinge.pivots);
}

// x -= k * y.
static inline void TakeOff(double x[M3_LANES], const double k[M3_LANES], const double y[M3_LANES])
{
    for (int32_t lane = 0; lane < M3_LANES; ++lane)
    {
        x[lane] -= k[lane] * y[lane];
    }
}

// SubstituteWide of joint_row.c.
static void Substitute(const m3JointLanesKept* kept, double x[HINGE_ROWS][M3_LANES])
{
    for (int32_t i = 1; i < HINGE_ROWS; ++i)
    {
        for (int32_t m = 0; m < i; ++m)
        {
            TakeOff(x[i], kept->hinge.lower[Below(i, m)], x[m]);
        }
    }
    for (int32_t i = HINGE_ROWS - 1; i >= 0; --i)
    {
        for (int32_t lane = 0; lane < M3_LANES; ++lane)
        {
            x[i][lane] /= kept->hinge.pivots[i][lane];
        }
        for (int32_t m = i + 1; m < HINGE_ROWS; ++m)
        {
            TakeOff(x[i], kept->hinge.lower[Below(m, i)], x[m]);
        }
    }
}

// The speeds of the block's rows with their biases, as doubles.
static void BlockSpeeds(const m3JointLanes* lanes, const Bodies* b, m3RowDrive unit,
                        double x[HINGE_ROWS][M3_LANES])
{
    const m3JointLanesKept* kept = &lanes->kept;
    m3f8 rate = m3F8Set1(unit.bias);
    m3f8 scale = m3F8Set1(unit.scale);
    m3LaneV3 gap = m3LaneLoadV3((Lanes3)kept->gap);
    const m3f8 errors[HINGE_ROWS] = {m3F8Load(kept->hinge.tilt[0]), m3F8Load(kept->hinge.tilt[1]),
                                     gap.x, gap.y, gap.z};
    for (int32_t i = 0; i < HINGE_ROWS; ++i)
    {
        m3LaneV3 arms[2];
        RowArms(kept, i, arms);
        m3f8 speed;
        if (i < 2)
        {
            speed = m3F8Add(m3LaneDot3(arms[0], b->wA), m3LaneDot3(arms[1], b->wB));
        }
        else
        {
            m3LaneV3 e =
                m3LaneSet3(i == 2 ? 1.0f : 0.0f, i == 3 ? 1.0f : 0.0f, i == 4 ? 1.0f : 0.0f);
            speed = m3F8Add(m3LaneDot3(m3LaneNeg3(e), b->vA), m3LaneDot3(arms[0], b->wA));
            speed = m3F8Add(m3F8Add(speed, m3LaneDot3(e, b->vB)), m3LaneDot3(arms[1], b->wB));
        }
        float sum[M3_LANES];
        m3F8Store(sum, m3F8Add(m3F8Mul(scale, speed), CapBias(m3F8Mul(rate, errors[i]))));
        for (int32_t lane = 0; lane < M3_LANES; ++lane)
        {
            x[i][lane] = (double)sum[lane];
        }
    }
}

// m3SolveFactoredBlock.
static void SolveBlock(m3JointLanes* lanes, Bodies* b, const m3JointPass* pass)
{
    const m3JointLanesKept* kept = &lanes->kept;
    m3RowDrive unit = UnitDrive(lanes, pass);
    double x[HINGE_ROWS][M3_LANES];
    BlockSpeeds(lanes, b, unit, x);
    Substitute(kept, x);
    m3f8 applied[HINGE_ROWS];
    const m3LaneV3 zero = m3LaneSet3(0.0f, 0.0f, 0.0f);
    m3LaneV3 turnA = zero;
    m3LaneV3 turnB = zero;
    for (int32_t i = 0; i < HINGE_ROWS; ++i)
    {
        float* accumulated = i < 2 ? lanes->perpImpulse[i] : lanes->impulse[i - 2];
        float solved[M3_LANES];
        for (int32_t lane = 0; lane < M3_LANES; ++lane)
        {
            solved[lane] = (float)x[i][lane];
        }
        m3f8 old = m3F8Load(accumulated);
        m3f8 most = m3F8Load(kept->hinge.most[i]);
        m3f8 next = m3F8Sub(m3F8Sub(old, m3F8Load(solved)), m3F8Mul(m3F8Set1(unit.leak), old));
        next = Clamp(next, m3F8Neg(most), most);
        m3F8Store(accumulated, next);
        applied[i] = m3F8Sub(next, old);
        turnA = m3LaneAdd3(
            turnA, m3LaneScale3(applied[i], m3LaneLoadV3((Lanes3)kept->hinge.responseA[i])));
        turnB = m3LaneAdd3(
            turnB, m3LaneScale3(applied[i], m3LaneLoadV3((Lanes3)kept->hinge.responseB[i])));
    }
    // Each pin pushes along one axis; the sums begin at a positive zero.
    const m3LaneV3 pins = {applied[2], applied[3], applied[4]};
    b->vA = m3LaneAdd3(b->vA, m3LaneAdd3(zero, m3LaneScale3(m3F8Neg(b->mA), pins)));
    b->wA = m3LaneAdd3(b->wA, turnA);
    b->vB = m3LaneAdd3(b->vB, m3LaneAdd3(zero, m3LaneScale3(b->mB, pins)));
    b->wB = m3LaneAdd3(b->wB, turnB);
}

// m3RelativeGradient of the relative rotation's x and y, and the block.
static void KeepHinges(m3JointLanes* lanes, const Frames* f, m3f8* good, uint32_t* alone)
{
    m3JointLanesKept* kept = &lanes->kept;
    m3LaneV3 v = {f->rel.x, f->rel.y, f->rel.z};
    m3F8Store(kept->hinge.tilt[0], v.x);
    m3F8Store(kept->hinge.tilt[1], v.y);
    for (int32_t k = 0; k < 2; ++k)
    {
        m3LaneV3 e = m3LaneSet3(k == 0 ? 1.0f : 0.0f, k == 1 ? 1.0f : 0.0f, 0.0f);
        m3LaneV3 local = m3LaneAdd3(m3LaneScale3(f->rel.w, e), m3LaneCross3(v, e));
        m3LaneStoreV3(kept->hinge.turns[k],
                      m3LaneScale3(m3F8Set1(0.5f), m3LaneRotate(f->a, local)));
    }
    m3LaneV3 axis = m3LaneRotate(f->a, m3LaneSet3(0.0f, 0.0f, 1.0f));
    m3LaneStoreV3(kept->axes[0], axis);
    if ((lanes->flags & M3_JOINT_LIMIT) != 0)
    {
        Angles(f->rel.z, f->rel.w, 2.0f, kept->values[0]);
        KeepAxis(lanes, 0, axis, good);
    }
    *alone = KeepBlock(lanes);
}

static void WarmStartHinges(const m3JointLanes* lanes, Bodies* b)
{
    const m3JointLanesKept* kept = &lanes->kept;
    TurnRow spin = RowAbout((Lanes3)kept->axes[0]);
    Push(&spin, b, m3F8Load(lanes->drive));
    Push(&spin, b, m3F8Sub(m3F8Load(lanes->limitImpulse[0]), m3F8Load(lanes->limitImpulse[1])));
    for (int32_t k = 0; k < 2; ++k)
    {
        TurnRow row = RowAbout((Lanes3)kept->hinge.turns[k]);
        Push(&row, b, m3F8Load(lanes->perpImpulse[k]));
    }
    PushPoint(kept, b, m3LaneLoadV3((Lanes3)lanes->impulse));
}

static void SolveHinges(m3JointLanes* lanes, Bodies* b, const m3JointPass* pass)
{
    if ((lanes->flags & M3_JOINT_LIMIT) != 0)
    {
        SolveLimits(lanes, b, pass);
    }
    SolveBlock(lanes, b, pass);
}

// --- Passes -----------------------------------------------------------------------

// Brings what the lanes keep up to their pose, unless they stand there.
static void Keep(m3JointLanes* lanes, const m3Vec3* deltaPos, const m3Quat* deltaRot)
{
    if (lanes->stands)
    {
        return;
    }
    Frames f = KeepPose(lanes, deltaPos, deltaRot);
    m3f8 good = m3F8EQ(m3F8Zero(), m3F8Zero());
    uint32_t alone = 0;
    if (lanes->type == (uint8_t)m3_revoluteJoint)
    {
        KeepHinges(lanes, &f, &good, &alone);
    }
    else
    {
        if ((lanes->flags & M3_JOINT_LIMIT) != 0)
        {
            KeepTwist(lanes, &f, &good);
        }
        if ((lanes->flags & M3_JOINT_CONE) != 0)
        {
            KeepCone(lanes, &f, &good);
        }
        KeepPoint(lanes, &good);
    }
    lanes->alone = alone | Unset(good);
    lanes->stands = true;
}

// The joints of the lanes that need the one by one form.
typedef struct Alone
{
    m3World* world;
    m3JointConstraint* joints;
    const m3Vec3* deltaPos;
    const m3Quat* deltaRot;
} Alone;

// Hands the impulses of the lanes that are alone to their joints, before the
// pass of the others moves the lanes'.
static void LeaveAlone(const m3JointLanes* lanes, m3JointConstraint* joints)
{
    for (int32_t lane = 0; lane < M3_LANES && lanes->alone != 0; ++lane)
    {
        if ((lanes->alone & (1u << lane)) != 0)
        {
            TakeImpulses(lanes, lane, &joints[lanes->at[lane]]);
        }
    }
}

// Runs those joints' pass, a warm start without one, and takes their impulses
// back.
static void PassAlone(const Alone* run, m3JointLanes* lanes, const m3JointPass* pass)
{
    for (int32_t lane = 0; lane < M3_LANES && lanes->alone != 0; ++lane)
    {
        if ((lanes->alone & (1u << lane)) == 0)
        {
            continue;
        }
        // An eight has no room for what one joint keeps, and few come here.
        m3JointKept kept;
        kept.stands = false;
        m3JointConstraint* c = &run->joints[lanes->at[lane]];
        c->kept = &kept;
        if (pass == NULL)
        {
            m3WarmStartJoint(run->world, c, run->deltaPos, run->deltaRot);
        }
        else
        {
            m3SolveJoint(run->world, c, run->deltaPos, run->deltaRot, pass);
        }
        c->kept = NULL;
        PutImpulses(lanes, lane, c);
    }
}

void m3WarmStartJointLanes(m3World* world, m3JointConstraint* joints, m3JointLanes* lanes,
                           const m3Vec3* deltaPos, const m3Quat* deltaRot)
{
    Keep(lanes, deltaPos, deltaRot);
    LeaveAlone(lanes, joints);
    Bodies b = Gather(world, lanes);
    if (lanes->type == (uint8_t)m3_revoluteJoint)
    {
        WarmStartHinges(lanes, &b);
    }
    else
    {
        WarmStartBalls(lanes, &b);
    }
    Scatter(world, lanes, &b);
    PassAlone(&(Alone){world, joints, deltaPos, deltaRot}, lanes, NULL);
}

void m3SolveJointLanes(m3World* world, m3JointConstraint* joints, m3JointLanes* lanes,
                       const m3Vec3* deltaPos, const m3Quat* deltaRot, const m3JointPass* pass)
{
    // The bodies have moved since the biased pass.
    lanes->stands = lanes->stands && pass->biased;
    Keep(lanes, deltaPos, deltaRot);
    LeaveAlone(lanes, joints);
    Bodies b = Gather(world, lanes);
    if (lanes->type == (uint8_t)m3_revoluteJoint)
    {
        SolveHinges(lanes, &b, pass);
    }
    else
    {
        SolveBalls(lanes, &b, pass);
    }
    Scatter(world, lanes, &b);
    PassAlone(&(Alone){world, joints, deltaPos, deltaRot}, lanes, pass);
}
