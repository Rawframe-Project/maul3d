// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Vectors, quaternions and matrices of eight lanes, each function the one of
// core_math.h it is named after, operation by operation and in the same order.
// No fused multiply-add: the one by one form has none. So a lane has the bits
// that its own item would get alone.

#ifndef MAUL3D_SRC_LANES_H
#define MAUL3D_SRC_LANES_H

#include "simd.h"

// Lane width is a layout constant, never a semantics knob: how items are packed
// into lanes cannot move a bit.
#define M3_LANES 8

typedef struct m3LaneV3
{
    m3f8 x;
    m3f8 y;
    m3f8 z;
} m3LaneV3;

typedef struct m3LaneQuat
{
    m3f8 x;
    m3f8 y;
    m3f8 z;
    m3f8 w;
} m3LaneQuat;

// Columns, like m3Mat3.
typedef struct m3LaneMat
{
    m3LaneV3 cx;
    m3LaneV3 cy;
    m3LaneV3 cz;
} m3LaneMat;

static inline m3LaneV3 m3LaneLoadV3(const float from[3][M3_LANES])
{
    return (m3LaneV3){m3F8Load(from[0]), m3F8Load(from[1]), m3F8Load(from[2])};
}

static inline void m3LaneStoreV3(float to[3][M3_LANES], m3LaneV3 v)
{
    m3F8Store(to[0], v.x);
    m3F8Store(to[1], v.y);
    m3F8Store(to[2], v.z);
}

static inline m3LaneQuat m3LaneLoadQuat(const float from[4][M3_LANES])
{
    return (m3LaneQuat){m3F8Load(from[0]), m3F8Load(from[1]), m3F8Load(from[2]), m3F8Load(from[3])};
}

static inline m3LaneMat m3LaneLoadMat(const float from[3][3][M3_LANES])
{
    return (m3LaneMat){m3LaneLoadV3(from[0]), m3LaneLoadV3(from[1]), m3LaneLoadV3(from[2])};
}

static inline void m3LaneStoreMat(float to[3][3][M3_LANES], const m3LaneMat* m)
{
    m3LaneStoreV3(to[0], m->cx);
    m3LaneStoreV3(to[1], m->cy);
    m3LaneStoreV3(to[2], m->cz);
}

static inline m3LaneV3 m3LaneSet3(float x, float y, float z)
{
    return (m3LaneV3){m3F8Set1(x), m3F8Set1(y), m3F8Set1(z)};
}

static inline m3LaneV3 m3LaneAdd3(m3LaneV3 a, m3LaneV3 b)
{
    return (m3LaneV3){m3F8Add(a.x, b.x), m3F8Add(a.y, b.y), m3F8Add(a.z, b.z)};
}

static inline m3LaneV3 m3LaneSub3(m3LaneV3 a, m3LaneV3 b)
{
    return (m3LaneV3){m3F8Sub(a.x, b.x), m3F8Sub(a.y, b.y), m3F8Sub(a.z, b.z)};
}

static inline m3LaneV3 m3LaneScale3(m3f8 s, m3LaneV3 v)
{
    return (m3LaneV3){m3F8Mul(s, v.x), m3F8Mul(s, v.y), m3F8Mul(s, v.z)};
}

// The product with -1, to the bit.
static inline m3LaneV3 m3LaneNeg3(m3LaneV3 v)
{
    return (m3LaneV3){m3F8Neg(v.x), m3F8Neg(v.y), m3F8Neg(v.z)};
}

static inline m3f8 m3LaneDot3(m3LaneV3 a, m3LaneV3 b)
{
    return m3F8Add(m3F8Add(m3F8Mul(a.x, b.x), m3F8Mul(a.y, b.y)), m3F8Mul(a.z, b.z));
}

static inline m3LaneV3 m3LaneCross3(m3LaneV3 a, m3LaneV3 b)
{
    return (m3LaneV3){m3F8Sub(m3F8Mul(a.y, b.z), m3F8Mul(a.z, b.y)),
                      m3F8Sub(m3F8Mul(a.z, b.x), m3F8Mul(a.x, b.z)),
                      m3F8Sub(m3F8Mul(a.x, b.y), m3F8Mul(a.y, b.x))};
}

static inline m3LaneV3 m3LaneSelect3(m3f8 mask, m3LaneV3 a, m3LaneV3 b)
{
    return (m3LaneV3){m3F8Select(mask, a.x, b.x), m3F8Select(mask, a.y, b.y),
                      m3F8Select(mask, a.z, b.z)};
}

static inline m3LaneV3 m3LaneMulMV3(const m3LaneMat* m, m3LaneV3 v)
{
    return (m3LaneV3){
        m3F8Add(m3F8Add(m3F8Mul(m->cx.x, v.x), m3F8Mul(m->cy.x, v.y)), m3F8Mul(m->cz.x, v.z)),
        m3F8Add(m3F8Add(m3F8Mul(m->cx.y, v.x), m3F8Mul(m->cy.y, v.y)), m3F8Mul(m->cz.y, v.z)),
        m3F8Add(m3F8Add(m3F8Mul(m->cx.z, v.x), m3F8Mul(m->cy.z, v.y)), m3F8Mul(m->cz.z, v.z))};
}

static inline m3LaneQuat m3LaneConjugate(m3LaneQuat q)
{
    return (m3LaneQuat){m3F8Neg(q.x), m3F8Neg(q.y), m3F8Neg(q.z), q.w};
}

static inline m3LaneQuat m3LaneSelectQuat(m3f8 mask, m3LaneQuat a, m3LaneQuat b)
{
    return (m3LaneQuat){m3F8Select(mask, a.x, b.x), m3F8Select(mask, a.y, b.y),
                        m3F8Select(mask, a.z, b.z), m3F8Select(mask, a.w, b.w)};
}

static inline m3LaneV3 m3LaneRotate(m3LaneQuat q, m3LaneV3 v)
{
    m3LaneV3 u = {q.x, q.y, q.z};
    m3LaneV3 t = m3LaneScale3(m3F8Set1(2.0f), m3LaneCross3(u, v));
    return m3LaneAdd3(m3LaneAdd3(v, m3LaneScale3(q.w, t)), m3LaneCross3(u, t));
}

static inline m3LaneQuat m3LaneMulQuat(m3LaneQuat a, m3LaneQuat b)
{
    m3LaneQuat q;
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

#endif // MAUL3D_SRC_LANES_H
