// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Each function here is one of rigid_flow.c or core_math.h, operation by
// operation and in the same order, on eight lanes (docs/internals/rotation.md).
// No fused multiply-add: the one by one form has none.

#include "rigid_flow_wide.h"

#include "simd.h"

#include <string.h>

typedef struct V3
{
    m3f8 x, y, z;
} V3;

typedef struct Q4
{
    m3f8 x, y, z, w;
} Q4;

static inline V3 LoadV3(const float from[3][M3_TURN_LANES])
{
    return (V3){m3F8Load(from[0]), m3F8Load(from[1]), m3F8Load(from[2])};
}

static inline Q4 LoadQ4(const float from[4][M3_TURN_LANES])
{
    return (Q4){m3F8Load(from[0]), m3F8Load(from[1]), m3F8Load(from[2]), m3F8Load(from[3])};
}

static inline V3 Add3(V3 a, V3 b)
{
    return (V3){m3F8Add(a.x, b.x), m3F8Add(a.y, b.y), m3F8Add(a.z, b.z)};
}

static inline V3 Sub3(V3 a, V3 b)
{
    return (V3){m3F8Sub(a.x, b.x), m3F8Sub(a.y, b.y), m3F8Sub(a.z, b.z)};
}

static inline V3 Scale3(m3f8 s, V3 v)
{
    return (V3){m3F8Mul(s, v.x), m3F8Mul(s, v.y), m3F8Mul(s, v.z)};
}

static inline V3 Cross3(V3 a, V3 b)
{
    return (V3){m3F8Sub(m3F8Mul(a.y, b.z), m3F8Mul(a.z, b.y)),
                m3F8Sub(m3F8Mul(a.z, b.x), m3F8Mul(a.x, b.z)),
                m3F8Sub(m3F8Mul(a.x, b.y), m3F8Mul(a.y, b.x))};
}

static inline m3f8 Length3(V3 v)
{
    return m3F8Sqrt(m3F8Add(m3F8Add(m3F8Mul(v.x, v.x), m3F8Mul(v.y, v.y)), m3F8Mul(v.z, v.z)));
}

static inline Q4 Conjugate(Q4 q)
{
    return (Q4){m3F8Neg(q.x), m3F8Neg(q.y), m3F8Neg(q.z), q.w};
}

static inline V3 Rotate(Q4 q, V3 v)
{
    V3 u = {q.x, q.y, q.z};
    V3 t = Scale3(m3F8Set1(2.0f), Cross3(u, v));
    return Add3(Add3(v, Scale3(q.w, t)), Cross3(u, t));
}

static inline Q4 MulQ4(Q4 a, Q4 b)
{
    Q4 q;
    q.w = m3F8Sub(m3F8Sub(m3F8Sub(m3F8Mul(a.w, b.w), m3F8Mul(a.x, b.x)), m3F8Mul(a.y, b.y)),
                  m3F8Mul(a.z, b.z));
    q.x = m3F8Sub(m3F8Add(m3F8Add(m3F8Mul(a.w, b.x), m3F8Mul(a.x, b.w)), m3F8Mul(a.y, b.z)),
                  m3F8Mul(a.z, b.y));
    q.y = m3F8Add(m3F8Add(m3F8Sub(m3F8Mul(a.w, b.y), m3F8Mul(a.x, b.z)), m3F8Mul(a.y, b.w)),
                  m3F8Mul(a.z, b.x));
    q.z = m3F8Add(m3F8Sub(m3F8Add(m3F8Mul(a.w, b.z), m3F8Mul(a.x, b.y)), m3F8Mul(a.y, b.x)),
                  m3F8Mul(a.z, b.w));
    return q;
}

static inline Q4 SelectQ4(m3f8 mask, Q4 a, Q4 b)
{
    return (Q4){m3F8Select(mask, a.x, b.x), m3F8Select(mask, a.y, b.y), m3F8Select(mask, a.z, b.z),
                m3F8Select(mask, a.w, b.w)};
}

// A lane whose quaternion is too short to have a direction leaves *good.
static inline Q4 Normalize(Q4 q, m3f8* good)
{
    m3f8 sum = m3F8Add(m3F8Add(m3F8Mul(q.x, q.x), m3F8Mul(q.y, q.y)), m3F8Mul(q.z, q.z));
    m3f8 length = m3F8Sqrt(m3F8Add(sum, m3F8Mul(q.w, q.w)));
    *good = m3F8And(*good, m3F8GT(length, m3F8Set1(1.0e-6f)));
    m3f8 inverse = m3F8Div(m3F8Set1(1.0f), length);
    return (Q4){m3F8Mul(inverse, q.x), m3F8Mul(inverse, q.y), m3F8Mul(inverse, q.z),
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

static inline Q4 AxisTurn(V3 axis, m3f8 angle, m3f8* good)
{
    m3f8 c;
    m3f8 s;
    CosSin(m3F8Mul(m3F8Set1(0.5f), angle), &c, &s, good);
    return (Q4){m3F8Mul(s, axis.x), m3F8Mul(s, axis.y), m3F8Mul(s, axis.z), c};
}

// Residual about one axis: along is the momentum's part along it, and j and k
// those across it, in cyclic order.
static inline void Residual(Q4* turn, m3f8 along, m3f8* j, m3f8* k, bool aboutX, m3f8 rate, m3f8 t,
                            m3f8* good)
{
    const m3f8 half = m3F8Set1(0.5f);
    const m3f8 zero = m3F8Zero();
    m3f8 hc;
    m3f8 hs;
    CosSin(m3F8Mul(half, m3F8Mul(m3F8Mul(t, along), rate)), &hc, &hs, good);
    *turn = MulQ4(*turn, (Q4){aboutX ? hs : zero, zero, aboutX ? zero : hs, hc});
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
static inline m3f8 InOnePiece(V3 L, m3f8 invMid, m3f8 invMin, m3f8 h)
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
static Q4 TurnFree(const m3TurnBlock* block, Q4 q, V3* w, m3f8 h, m3f8* good)
{
    const m3f8 one = m3F8Set1(1.0f);
    m3f8 largest = m3F8Load(block->moments[0]);
    m3f8 middle = m3F8Div(m3F8Load(block->moments[1]), largest);
    m3f8 least = m3F8Div(m3F8Load(block->moments[2]), largest);
    m3f8 invMid = m3F8Div(one, middle);
    m3f8 invMin = m3F8Div(one, least);
    Q4 frame = LoadQ4(block->frame);
    V3 wp = Rotate(Conjugate(Normalize(MulQ4(q, frame), good)), *w);
    V3 L = {wp.x, m3F8Mul(middle, wp.y), m3F8Mul(least, wp.z)};
    *good = m3F8And(*good, InOnePiece(L, invMid, invMin, h));
    m3f8 halfStep = m3F8Mul(m3F8Set1(0.5f), h);
    Q4 turn = {m3F8Zero(), m3F8Zero(), m3F8Zero(), one};
    Residual(&turn, L.z, &L.x, &L.y, false, m3F8Sub(invMin, invMid), halfStep, good);
    Residual(&turn, L.x, &L.y, &L.z, true, m3F8Sub(one, invMid), h, good);
    Residual(&turn, L.z, &L.x, &L.y, false, m3F8Sub(invMin, invMid), halfStep, good);
    m3f8 length = Length3(L);
    m3f8 moves = m3F8GT(length, m3F8Zero());
    // A body at rest has no axis: its lane divides by one, and is not used.
    V3 axis = Scale3(m3F8Div(one, m3F8Select(moves, length, one)), L);
    Q4 about = AxisTurn(axis, m3F8Mul(m3F8Mul(h, length), invMid), good);
    turn = SelectQ4(moves, MulQ4(turn, about), turn);
    Q4 next = Normalize(MulQ4(q, MulQ4(MulQ4(frame, turn), Conjugate(frame))), good);
    Q4 qp = Normalize(MulQ4(next, frame), good);
    V3 spin = {L.x, m3F8Div(L.y, middle), m3F8Div(L.z, least)};
    V3 out = Rotate(qp, spin);
    V3 miss = Sub3(spin, Rotate(Conjugate(qp), out));
    *w = Add3(out, Rotate(qp, miss));
    return next;
}

// The bodies of equal moments, whose spin stays.
static Q4 TurnRound(Q4 q, V3 w, m3f8 h, m3f8* good)
{
    const m3f8 one = m3F8Set1(1.0f);
    m3f8 rate = Length3(w);
    m3f8 moves = m3F8GT(rate, m3F8Zero());
    V3 axis = Scale3(m3F8Div(one, m3F8Select(moves, rate, one)), w);
    Q4 next = Normalize(MulQ4(AxisTurn(axis, m3F8Mul(h, rate), good), q), good);
    return SelectQ4(moves, next, q);
}

static inline void Keep(float to[M3_TURN_LANES], m3f8 mask, m3f8 now)
{
    m3F8Store(to, m3F8Select(mask, now, m3F8Load(to)));
}

static inline void KeepQ4(float to[4][M3_TURN_LANES], m3f8 mask, Q4 now)
{
    Keep(to[0], mask, now.x);
    Keep(to[1], mask, now.y);
    Keep(to[2], mask, now.z);
    Keep(to[3], mask, now.w);
}

uint32_t m3TurnWide(m3TurnBlock* block, float h, bool round)
{
    m3f8 good = m3F8EQ(m3F8Zero(), m3F8Zero());
    Q4 q = LoadQ4(block->q);
    V3 w = LoadV3(block->w);
    m3f8 step = m3F8Set1(h);
    Q4 next = round ? TurnRound(q, w, step, &good) : TurnFree(block, q, &w, step, &good);
    Q4 drift = Normalize(MulQ4(MulQ4(next, Conjugate(q)), LoadQ4(block->drift)), &good);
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
