// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Most hulls of a game are boxes, and the full test of two hulls
// (hull_sat.c) asks the same of a box many times over: its twelve edges run
// in three directions only, and two boxes that are apart are so along one of
// fifteen axes. So two boxes are looked at along these first. That never
// decides a contact. It only says where the full test would find nothing, by
// more than a margin that is far over what rounding can do, and the full
// test then leaves that out. So a contact has the same bits with it and
// without.

#include "hull_box.h"

#include "simd.h"

#include <float.h>
#include <math.h>
#include <string.h>

static float LargestOf(m3Vec3 v)
{
    return m3MaxF(m3AbsF(v.x), m3MaxF(m3AbsF(v.y), m3AbsF(v.z)));
}

// The axes of a box are its first three faces that do not face alike. False
// for a hull whose faces are not square to each other.
M3_NODISCARD static bool FindAxes(const m3HullData* hull, m3Vec3 axes[3])
{
    int32_t count = 0;
    for (int32_t f = 0; f < hull->faceCount && count < 3; ++f)
    {
        bool other = true;
        for (int32_t i = 0; i < count; ++i)
        {
            other = other && m3AbsF(m3Dot3(axes[i], hull->faceNormals[f])) < 0.5f;
        }
        if (other)
        {
            axes[count] = hull->faceNormals[f];
            count += 1;
        }
    }
    const float square = 1.0e-5f;
    return count == 3 && m3AbsF(m3Dot3(axes[0], axes[1])) < square &&
           m3AbsF(m3Dot3(axes[1], axes[2])) < square && m3AbsF(m3Dot3(axes[2], axes[0])) < square;
}

// Whether every corner lies where the corner of the box is.
M3_NODISCARD static bool CornersFit(const m3HullData* hull, const m3Vec3 axes[3],
                                    const m3HullBox* box)
{
    float slack = 1.0e-5f * (box->half[0] + box->half[1] + box->half[2]);
    bool fit = true;
    for (int32_t v = 0; v < hull->vertexCount; ++v)
    {
        m3Vec3 d = m3Sub3(hull->vertices[v], box->center);
        for (int32_t i = 0; i < 3; ++i)
        {
            fit = fit && m3AbsF(m3AbsF(m3Dot3(d, axes[i])) - box->half[i]) <= slack;
        }
    }
    return fit;
}

static uint8_t DirectionOf(const m3HullData* hull, int32_t edge, const m3Vec3 axes[3])
{
    const m3HullHalfEdge* half = &hull->edges[2 * edge];
    m3Vec3 along = m3Sub3(hull->vertices[half[1].origin], hull->vertices[half[0].origin]);
    float x = m3AbsF(m3Dot3(along, axes[0]));
    float y = m3AbsF(m3Dot3(along, axes[1]));
    float z = m3AbsF(m3Dot3(along, axes[2]));
    return (uint8_t)(x >= y && x >= z ? 0 : (y >= z ? 1 : 2));
}

void m3MeasureHullBox(const m3HullData* hull, m3HullBox* out)
{
    memset(out, 0, sizeof(*out));
    m3Vec3 axes[3];
    if (hull->vertexCount != 8 || hull->faceCount != 6 || hull->edgeCount != 24 ||
        !FindAxes(hull, axes))
    {
        return;
    }
    for (int32_t i = 0; i < 3; ++i)
    {
        float lo = FLT_MAX;
        float hi = -FLT_MAX;
        for (int32_t v = 0; v < hull->vertexCount; ++v)
        {
            float d = m3Dot3(axes[i], hull->vertices[v]);
            lo = m3MinF(lo, d);
            hi = m3MaxF(hi, d);
        }
        out->axisX[i] = axes[i].x;
        out->axisY[i] = axes[i].y;
        out->axisZ[i] = axes[i].z;
        out->half[i] = 0.5f * (hi - lo);
        out->center = m3Add3(out->center, m3MulSV3(0.5f * (hi + lo), axes[i]));
    }
    for (int32_t v = 0; v < hull->vertexCount; ++v)
    {
        out->largest = m3MaxF(out->largest, LargestOf(hull->vertices[v]));
    }
    for (int32_t e = 0; e < M3_BOX_EDGES; ++e)
    {
        out->direction[e] = DirectionOf(hull, e, axes);
    }
    out->isBox = CornersFit(hull, axes, out) ? 1 : 0;
}

static inline m3f4 Abs4(m3f4 v)
{
    return m3F4Max(v, m3F4Neg(v));
}

// A row of a turn with the columns x, y and z in every lane.
static inline m3f4 Turned(m3f4 x, m3f4 y, m3f4 z, float rx, float ry, float rz)
{
    m3f4 sum = m3F4Mul(x, m3F4Set1(rx));
    return m3F4Add(m3F4Add(sum, m3F4Mul(y, m3F4Set1(ry))), m3F4Mul(z, m3F4Set1(rz)));
}

static float Sum3(m3f4 v)
{
    float lanes[4];
    m3F4Store(lanes, v);
    return lanes[0] + lanes[1] + lanes[2];
}

float m3PlaceBoxes(const m3HullBox* a, const m3HullBox* b, m3Quat q, m3Vec3 p, m3BoxPair* out)
{
    out->a = a;
    out->b = b;
    // The turn as its three columns, and B's axes in A's frame.
    m3Vec3 two = {q.x + q.x, q.y + q.y, q.z + q.z};
    m3Vec3 c0 = {1.0f - two.y * q.y - two.z * q.z, two.x * q.y + two.z * q.w,
                 two.x * q.z - two.y * q.w};
    m3Vec3 c1 = {two.x * q.y - two.z * q.w, 1.0f - two.x * q.x - two.z * q.z,
                 two.y * q.z + two.x * q.w};
    m3Vec3 c2 = {two.x * q.z + two.y * q.w, two.y * q.z - two.x * q.w,
                 1.0f - two.x * q.x - two.y * q.y};
    m3f4 bx = m3F4Load(b->axisX);
    m3f4 by = m3F4Load(b->axisY);
    m3f4 bz = m3F4Load(b->axisZ);
    m3f4 x = Turned(bx, by, bz, c0.x, c1.x, c2.x);
    m3f4 y = Turned(bx, by, bz, c0.y, c1.y, c2.y);
    m3f4 z = Turned(bx, by, bz, c0.z, c1.z, c2.z);
    m3Vec3 at = b->center;
    m3Vec3 apart = {c0.x * at.x + c1.x * at.y + c2.x * at.z + p.x - a->center.x,
                    c0.y * at.x + c1.y * at.y + c2.y * at.z + p.y - a->center.y,
                    c0.z * at.x + c1.z * at.y + c2.z * at.z + p.z - a->center.z};
    m3f4 halfB = m3F4Load(b->half);
    m3f4 along = m3F4Zero();
    m3f4 reach = halfB;
    float most = -FLT_MAX;
    float size = b->half[0] + b->half[1] + b->half[2];
    for (int32_t i = 0; i < 3; ++i)
    {
        m3Vec3 axis = {a->axisX[i], a->axisY[i], a->axisZ[i]};
        m3f4 turn = Turned(x, y, z, axis.x, axis.y, axis.z);
        m3F4Store(out->turn[i], turn);
        float off = m3Dot3(axis, apart);
        out->off[i] = off;
        m3f4 flat = Abs4(turn);
        most = m3MaxF(most, m3AbsF(off) - a->half[i] - Sum3(m3F4Mul(halfB, flat)));
        along = m3F4Add(along, m3F4Mul(m3F4Set1(off), turn));
        reach = m3F4Add(reach, m3F4Mul(m3F4Set1(a->half[i]), flat));
        size += a->half[i];
    }
    float lanes[4];
    m3F4Store(lanes, m3F4Sub(Abs4(along), reach));
    most = m3MaxF(most, m3MaxF(lanes[0], m3MaxF(lanes[1], lanes[2])));
    // A share of the sizes, and the rounding of the largest coordinates: a level's blocks may
    // all be shapes of one body, kilometers from its origin.
    const float rounding = 32.0f * FLT_EPSILON;
    out->margin = 5.0e-5f * size + rounding * (a->largest + b->largest + LargestOf(p));
    return most;
}

uint32_t m3BoxEdgesOver(const m3BoxPair* pair, float least)
{
    static const int32_t next[3] = {1, 2, 0};
    const float* halfA = pair->a->half;
    const float* halfB = pair->b->half;
    // The full test lets two edges be this much further apart than the corners.
    const float tolerance = 0.1f * 0.005f;
    float bar = least - tolerance - pair->margin;
    uint32_t over = 0;
    for (int32_t i = 0; i < 3; ++i)
    {
        int32_t i1 = next[i];
        int32_t i2 = next[i1];
        for (int32_t k = 0; k < 3; ++k)
        {
            int32_t k1 = next[k];
            int32_t k2 = next[k1];
            // The axis is square to A's direction, so it has two parts on A's axes.
            float s = pair->turn[i2][k];
            float t = pair->turn[i1][k];
            float long2 = s * s + t * t;
            float apart = m3AbsF(pair->off[i2] * t - pair->off[i1] * s) - halfA[i1] * m3AbsF(s) -
                          halfA[i2] * m3AbsF(t) - halfB[k1] * m3AbsF(pair->turn[i][k2]) -
                          halfB[k2] * m3AbsF(pair->turn[i][k1]);
            bool may = long2 < 1.0e-4f || apart > bar * sqrtf(long2);
            over |= may ? 1u << (3 * i + k) : 0u;
        }
    }
    return over;
}
