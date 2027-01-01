// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Where the pushes of a contact go when its shapes are tested anew.
//
// A feature id does not tell which new point an old one is: a new test of two hulls that have
// hardly moved often finds as many points with other ids, or gives an id to another corner.
// What is lost so is a kick to a body at rest, and the kick makes the next test. So an old
// point gives its push to the new one at its place, and where there is none to those around
// it, each its share, as a load on a plate goes to the legs.

#include "contact_push.h"

#include "world_internal.h"

#include <float.h>

// Up to three points of a manifold, and the part of a push that goes to each.
typedef struct Shares
{
    int32_t count;
    int32_t point[3];
    float part[3];
} Shares;

static m3Vec3 ArmOf(const m3ManifoldPoint* point, bool onA)
{
    return onA ? point->anchorA : point->anchorB;
}

static float Squared(m3Vec3 v)
{
    return m3Dot3(v, v);
}

// How far a new point is from an old one, squared, by the body on which it moved less: a box
// that slides keeps its own corners, and the ground under it its own.
static float Between2(const m3ManifoldPoint* now, const m3ManifoldPoint* was)
{
    return m3MinF(Squared(m3Sub3(now->anchorA, was->anchorA)),
                  Squared(m3Sub3(now->anchorB, was->anchorB)));
}

// The new point nearest to an old one. Of two that lie together the one that has taken over
// nothing yet, so each old one finds its own.
static int32_t Nearest(const m3Manifold* now, const m3ManifoldPoint* was)
{
    int32_t nearest = 0;
    float best = FLT_MAX;
    for (int32_t k = 0; k < now->pointCount; ++k)
    {
        float far2 = Between2(&now->points[k], was);
        bool free = (now->points[nearest].flags & 1u) != 0u && (now->points[k].flags & 1u) == 0u;
        if (far2 < best || (far2 == best && free))
        {
            best = far2;
            nearest = k;
        }
    }
    return nearest;
}

// The new points that touch, seen from an old one.
typedef struct Around
{
    m3Vec3 normal;
    int32_t count;
    int32_t point[M3_MANIFOLD_MAX_POINTS];
    m3Vec3 arm[M3_MANIFOLD_MAX_POINTS];
} Around;

static Around LookAround(const m3Manifold* now, const m3ManifoldPoint* was,
                         const m3ManifoldPoint* nearest)
{
    bool onA = Squared(m3Sub3(nearest->anchorA, was->anchorA)) <=
               Squared(m3Sub3(nearest->anchorB, was->anchorB));
    Around around;
    around.normal = now->normal;
    around.count = 0;
    for (int32_t k = 0; k < now->pointCount; ++k)
    {
        if (now->points[k].separation <= 0.0f)
        {
            around.point[around.count] = k;
            around.arm[around.count++] = m3Sub3(ArmOf(&now->points[k], onA), ArmOf(was, onA));
        }
    }
    return around;
}

// Twice the area of the triangle from the old point to p and q, seen along the normal.
static float Turn(const Around* around, m3Vec3 p, m3Vec3 q)
{
    return m3Dot3(m3Cross3(p, q), around->normal);
}

// The smallest triangle of three that holds the old point: its parts keep the moment.
M3_NODISCARD static bool ShareOfThree(const Around* around, Shares* shares)
{
    float smallest = FLT_MAX;
    for (int32_t left = 0; around->count >= 3 && left < around->count; ++left)
    {
        // all but one, or all three
        int32_t at[3];
        int32_t n = 0;
        for (int32_t k = 0; k < around->count && n < 3; ++k)
        {
            at[n] = k;
            n += around->count == 3 || k != left ? 1 : 0;
        }
        float a = Turn(around, around->arm[at[1]], around->arm[at[2]]);
        float b = Turn(around, around->arm[at[2]], around->arm[at[0]]);
        float c = Turn(around, around->arm[at[0]], around->arm[at[1]]);
        float whole = a + b + c;
        float area = m3AbsF(whole);
        // A square millimeter is no triangle.
        if (!(area > 1.0e-6f) || area >= smallest || a * whole < 0.0f || b * whole < 0.0f ||
            c * whole < 0.0f)
        {
            continue;
        }
        smallest = area;
        *shares = (Shares){3,
                           {around->point[at[0]], around->point[at[1]], around->point[at[2]]},
                           {a / whole, b / whole, c / whole}};
    }
    return smallest < FLT_MAX;
}

// The line between two that passes the old point nearest.
M3_NODISCARD static bool ShareOfTwo(const Around* around, Shares* shares)
{
    float best = FLT_MAX;
    for (int32_t i = 0; i < around->count; ++i)
    {
        for (int32_t k = i + 1; k < around->count; ++k)
        {
            m3Vec3 line = m3Sub3(around->arm[k], around->arm[i]);
            float length2 = Squared(line);
            if (!(length2 > 1.0e-10f))
            {
                continue; // they lie together
            }
            float t = m3ClampF(-m3Dot3(around->arm[i], line) / length2, 0.0f, 1.0f);
            float far2 = Squared(m3Add3(around->arm[i], m3MulSV3(t, line)));
            if (far2 < best)
            {
                best = far2;
                *shares = (Shares){2, {around->point[i], around->point[k], 0}, {1.0f - t, t, 0.0f}};
            }
        }
    }
    return best < FLT_MAX;
}

void m3HandOverPushes(m3Manifold* now, const m3Manifold* was)
{
    const float same2 = 1.0e-6f; // a millimeter
    for (int32_t o = 0; o < was->pointCount && now->pointCount > 0; ++o)
    {
        const m3ManifoldPoint* old = &was->points[o];
        int32_t nearest = Nearest(now, old);
        Shares shares = {1, {nearest, 0, 0}, {1.0f, 0.0f, 0.0f}};
        if (old->normalImpulse > 0.0f && Between2(&now->points[nearest], old) > same2)
        {
            Around around = LookAround(now, old, &now->points[nearest]);
            (void)(ShareOfThree(&around, &shares) || ShareOfTwo(&around, &shares));
        }
        for (int32_t k = 0; k < shares.count; ++k)
        {
            m3ManifoldPoint* point = &now->points[shares.point[k]];
            point->normalImpulse += shares.part[k] * old->normalImpulse;
            point->flags |= shares.part[k] > 0.0f ? 1 : 0; // persisted
        }
    }
}
