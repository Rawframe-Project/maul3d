// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Each function here is one of rigid_flow.c, solver_math.c or core_math.h, operation by
// operation and in the same order, on eight lanes (docs/internals/rotation.md).
// No fused multiply-add: the one by one form has none.

#include "rigid_flow_wide.h"

#include "lanes.h"
#include "simd.h"

#include <string.h>

static inline m3f8 Length3(m3LaneV3 v)
{
    return m3F8Sqrt(m3F8Add(m3F8Add(m3F8Mul(v.x, v.x), m3F8Mul(v.y, v.y)), m3F8Mul(v.z, v.z)));
}

// A lane whose quaternion is too short to have a direction leaves *good.
static inline m3LaneQuat Normalize(m3LaneQuat q, m3f8* good)
{
    m3f8 sum = m3F8Add(m3F8Add(m3F8Mul(q.x, q.x), m3F8Mul(q.y, q.y)), m3F8Mul(q.z, q.z));
    m3f8 length = m3F8Sqrt(m3F8Add(sum, m3F8Mul(q.w, q.w)));
    *good = m3F8And(*good, m3F8GT(length, m3F8Set1(1.0e-6f)));
    m3f8 inverse = m3F8Div(m3F8Set1(1.0f), length);
    return (m3LaneQuat){m3F8Mul(inverse, q.x), m3F8Mul(inverse, q.y), m3F8Mul(inverse, q.z),
                        m3F8Mul(inverse, q.w)};
}

// m3ComputeCosSin within an eighth turn to either side, where it folds
// nothing; a lane beyond that, or not a number, leaves *good.
static inline void CosSin(m3f8 angle, m3f8* cosine, m3f8* sine, m3f8* good)
{
    const float most = 0.78f;
    const m3f8 one = m3F8Set1(1.0f);
    *good = m3F8And(*good, m3F8And(m3F8LT(angle, m3F8Set1(most)), m3F8GT(angle, m3F8Set1(-most))));
    m3f8 r = m3F8Add(angle, m3F8Zero()); // a zero comes out positive there
    m3f8 r2 = m3F8Mul(r, r);
    m3f8 s = m3F8Add(m3F8Set1(-0.0001984127f), m3F8Mul(r2, m3F8Set1(2.7557319e-06f)));
    s = m3F8Add(m3F8Set1(0.008333334f), m3F8Mul(r2, s));
    s = m3F8Add(m3F8Set1(-0.16666667f), m3F8Mul(r2, s));
    s = m3F8Mul(r, m3F8Add(one, m3F8Mul(r2, s)));
    m3f8 c = m3F8Add(m3F8Set1(-0.0013888889f), m3F8Mul(r2, m3F8Set1(2.4801588e-05f)));
    c = m3F8Add(m3F8Set1(0.041666668f), m3F8Mul(r2, c));
    c = m3F8Add(m3F8Set1(-0.5f), m3F8Mul(r2, c));
    c = m3F8Add(one, m3F8Mul(r2, c));
    m3f8 inverse = m3F8Div(one, m3F8Sqrt(m3F8Add(m3F8Mul(s, s), m3F8Mul(c, c))));
    *cosine = m3F8Mul(c, inverse);
    *sine = m3F8Mul(s, inverse);
}

static inline m3LaneQuat AxisTurn(m3LaneV3 axis, m3f8 angle, m3f8* good)
{
    m3f8 c;
    m3f8 s;
    CosSin(m3F8Mul(m3F8Set1(0.5f), angle), &c, &s, good);
    return (m3LaneQuat){m3F8Mul(s, axis.x), m3F8Mul(s, axis.y), m3F8Mul(s, axis.z), c};
}

// Residual about one axis: along is the momentum's part along it, and j and k
// those across it, in cyclic order.
static inline void Residual(m3LaneQuat* turn, m3f8 along, m3f8* j, m3f8* k, bool aboutX, m3f8 rate,
                            m3f8 t, m3f8* good)
{
    const m3f8 half = m3F8Set1(0.5f);
    const m3f8 zero = m3F8Zero();
    m3f8 hc;
    m3f8 hs;
    CosSin(m3F8Mul(half, m3F8Mul(m3F8Mul(t, along), rate)), &hc, &hs, good);
    *turn = m3LaneMulQuat(*turn, (m3LaneQuat){aboutX ? hs : zero, zero, aboutX ? zero : hs, hc});
    m3f8 c = m3F8Sub(m3F8Mul(hc, hc), m3F8Mul(hs, hs));
    m3f8 s = m3F8Mul(m3F8Mul(m3F8Set1(2.0f), hs), hc);
    m3f8 nj = m3F8Add(m3F8Mul(c, *j), m3F8Mul(s, *k));
    m3f8 nk = m3F8Sub(m3F8Mul(c, *k), m3F8Mul(s, *j));
    m3f8 before = m3F8Add(m3F8Mul(*j, *j), m3F8Mul(*k, *k));
    m3f8 after = m3F8Add(m3F8Mul(nj, nj), m3F8Mul(nk, nk));
    m3f8 delta = m3F8Div(m3F8Mul(half, m3F8Sub(before, after)), after);
    m3f8 finite = m3F8EQ(m3F8Sub(delta, delta), zero);
    *j = m3F8Select(finite, m3F8Add(nj, m3F8Mul(delta, nj)), nj);
    *k = m3F8Select(finite, m3F8Add(nk, m3F8Mul(delta, nk)), nk);
}

// Whether the residual turns take one piece.
static inline m3f8 InOnePiece(m3LaneV3 L, m3f8 invMid, m3f8 invMin, m3f8 h)
{
    const float reach = 0.25f; // M3_FLOW_PIECE_TURN
    m3f8 reached = m3F8Mul(h, Length3(L));
    m3f8 a = m3F8Mul(reached, m3F8Sub(invMin, invMid));
    m3f8 b = m3F8Mul(reached, m3F8Sub(invMid, m3F8Set1(1.0f)));
    m3f8 most = m3F8Set1(reach * reach * reach);
    m3f8 first = m3F8Mul(m3F8Mul(a, a), b);
    m3f8 second = m3F8Mul(m3F8Mul(a, b), b);
    // Not above it either way: what is not a number goes the other way.
    m3f8 more = m3F8Max(first, second);
    return m3F8Select(m3F8GT(more, most), m3F8Zero(), m3F8EQ(more, more));
}

// The bodies of unequal moments.
static m3LaneQuat TurnFree(const m3TurnBlock* block, m3LaneQuat q, m3LaneV3* w, m3f8 h, m3f8* good)
{
    const m3f8 one = m3F8Set1(1.0f);
    m3f8 largest = m3F8Load(block->moments[0]);
    m3f8 middle = m3F8Div(m3F8Load(block->moments[1]), largest);
    m3f8 least = m3F8Div(m3F8Load(block->moments[2]), largest);
    m3f8 invMid = m3F8Div(one, middle);
    m3f8 invMin = m3F8Div(one, least);
    m3LaneQuat frame = m3LaneLoadQuat(block->frame);
    m3LaneV3 wp = m3LaneRotate(m3LaneConjugate(Normalize(m3LaneMulQuat(q, frame), good)), *w);
    m3LaneV3 L = {wp.x, m3F8Mul(middle, wp.y), m3F8Mul(least, wp.z)};
    *good = m3F8And(*good, InOnePiece(L, invMid, invMin, h));
    m3f8 halfStep = m3F8Mul(m3F8Set1(0.5f), h);
    m3LaneQuat turn = {m3F8Zero(), m3F8Zero(), m3F8Zero(), one};
    Residual(&turn, L.z, &L.x, &L.y, false, m3F8Sub(invMin, invMid), halfStep, good);
    Residual(&turn, L.x, &L.y, &L.z, true, m3F8Sub(one, invMid), h, good);
    Residual(&turn, L.z, &L.x, &L.y, false, m3F8Sub(invMin, invMid), halfStep, good);
    m3f8 length = Length3(L);
    m3f8 moves = m3F8GT(length, m3F8Zero());
    // A body at rest has no axis: its lane divides by one, and is not used.
    m3LaneV3 axis = m3LaneScale3(m3F8Div(one, m3F8Select(moves, length, one)), L);
    m3LaneQuat about = AxisTurn(axis, m3F8Mul(m3F8Mul(h, length), invMid), good);
    turn = m3LaneSelectQuat(moves, m3LaneMulQuat(turn, about), turn);
    m3LaneQuat next = Normalize(
        m3LaneMulQuat(q, m3LaneMulQuat(m3LaneMulQuat(frame, turn), m3LaneConjugate(frame))), good);
    m3LaneQuat qp = Normalize(m3LaneMulQuat(next, frame), good);
    m3LaneV3 spin = {L.x, m3F8Div(L.y, middle), m3F8Div(L.z, least)};
    m3LaneV3 out = m3LaneRotate(qp, spin);
    m3LaneV3 miss = m3LaneSub3(spin, m3LaneRotate(m3LaneConjugate(qp), out));
    *w = m3LaneAdd3(out, m3LaneRotate(qp, miss));
    return next;
}

// The bodies of equal moments, whose spin stays.
static m3LaneQuat TurnRound(m3LaneQuat q, m3LaneV3 w, m3f8 h, m3f8* good)
{
    const m3f8 one = m3F8Set1(1.0f);
    m3f8 rate = Length3(w);
    m3f8 moves = m3F8GT(rate, m3F8Zero());
    m3LaneV3 axis = m3LaneScale3(m3F8Div(one, m3F8Select(moves, rate, one)), w);
    m3LaneQuat next = Normalize(m3LaneMulQuat(AxisTurn(axis, m3F8Mul(h, rate), good), q), good);
    return m3LaneSelectQuat(moves, next, q);
}

static inline void Keep(float to[M3_TURN_LANES], m3f8 mask, m3f8 now)
{
    m3F8Store(to, m3F8Select(mask, now, m3F8Load(to)));
}

static inline void KeepQ4(float to[4][M3_TURN_LANES], m3f8 mask, m3LaneQuat now)
{
    Keep(to[0], mask, now.x);
    Keep(to[1], mask, now.y);
    Keep(to[2], mask, now.z);
    Keep(to[3], mask, now.w);
}

uint32_t m3TurnWide(m3TurnBlock* block, float h, bool round)
{
    m3f8 good = m3F8EQ(m3F8Zero(), m3F8Zero());
    m3LaneQuat q = m3LaneLoadQuat(block->q);
    m3LaneV3 w = m3LaneLoadV3(block->w);
    m3f8 step = m3F8Set1(h);
    m3LaneQuat next = round ? TurnRound(q, w, step, &good) : TurnFree(block, q, &w, step, &good);
    m3LaneQuat drift = Normalize(
        m3LaneMulQuat(m3LaneMulQuat(next, m3LaneConjugate(q)), m3LaneLoadQuat(block->drift)),
        &good);
    KeepQ4(block->q, good, next);
    KeepQ4(block->drift, good, drift);
    Keep(block->w[0], good, w.x);
    Keep(block->w[1], good, w.y);
    Keep(block->w[2], good, w.z);
    float marks[M3_TURN_LANES];
    m3F8Store(marks, m3F8Select(good, m3F8Set1(1.0f), m3F8Zero()));
    uint32_t done = 0;
    for (uint32_t lane = 0; lane < M3_TURN_LANES; ++lane)
    {
        done |= marks[lane] != 0.0f ? 1u << lane : 0u;
    }
    return done;
}

void m3InertiaWide(m3InertiaBlock* block)
{
    const m3f8 zero = m3F8Zero();
    const m3f8 one = m3F8Set1(1.0f);
    const m3LaneV3 basis[3] = {{one, zero, zero}, {zero, one, zero}, {zero, zero, one}};
    m3LaneQuat q = m3LaneLoadQuat(block->q);
    m3LaneQuat back = m3LaneConjugate(q);
    m3LaneV3 x = m3LaneLoadV3(block->local[0]);
    m3LaneV3 y = m3LaneLoadV3(block->local[1]);
    m3LaneV3 z = m3LaneLoadV3(block->local[2]);
    for (int32_t k = 0; k < 3; ++k)
    {
        m3LaneV3 e = m3LaneRotate(back, basis[k]);
        m3LaneV3 column =
            m3LaneRotate(q, m3LaneAdd3(m3LaneAdd3(m3LaneScale3(e.x, x), m3LaneScale3(e.y, y)),
                                       m3LaneScale3(e.z, z)));
        m3F8Store(block->world[k][0], column.x);
        m3F8Store(block->world[k][1], column.y);
        m3F8Store(block->world[k][2], column.z);
    }
}
