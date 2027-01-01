// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The move that the planes around a mover leave of the one it wants.

#include "mover_solve.h"

#include "fpenv.h"
#include "misuse.h"
#include "world_internal.h"

#include <float.h>

// The move is the translation d closest to the wish w that keeps every
// plane clear, n_i . d + s_i >= 0: a small strictly convex problem, so
// its optimum is unique. At the optimum d = w + sum lambda_j n_j over the
// planes it rests on, each with lambda_j >= 0 (a plane pushes, never
// pulls), and in 3D it rests on at most three. The candidate rest sets
// are tried smallest first, in plane order; the first that clears every
// plane with pushes that are not negative is the optimum. Planes that
// contradict each other leave no such point, and the candidate whose overlaps
// have the least sum of squares is taken instead, so that a floor counts
// between two walls that press alike.

// How far a move may stand inside a plane and still count as clear.
#define M3_MOVER_TOLERANCE 1.0e-5f

typedef struct MoverCandidate
{
    m3Vec3 d;
    float clearance; // the smallest n . d + s over all planes
    float squares;   // of the overlaps
    uint32_t pressed;
} MoverCandidate;

static double DotD(const double a[3], const double b[3])
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

static void CrossD(const double a[3], const double b[3], double out[3])
{
    out[0] = a[1] * b[2] - a[2] * b[1];
    out[1] = a[2] * b[0] - a[0] * b[2];
    out[2] = a[0] * b[1] - a[1] * b[0];
}

// Solves the k by k Gram system g lambda = r (k up to 3) by Cramer's rule; false when it is
// degenerate. In double: the corners of four tiles have normals within a few degrees of each
// other, and the determinant of three of them leaves a float no digit.
M3_NODISCARD static bool SolveGram(double g[3][3], const double r[3], int32_t k, double lambda[3])
{
    if (k == 1)
    {
        lambda[0] = r[0] / g[0][0];
        return g[0][0] > 1.0e-10;
    }
    if (k == 2)
    {
        double det = g[0][0] * g[1][1] - g[0][1] * g[1][0];
        lambda[0] = (g[1][1] * r[0] - g[0][1] * r[1]) / det;
        lambda[1] = (g[0][0] * r[1] - g[1][0] * r[0]) / det;
        return det > 1.0e-10;
    }
    // g is the same read by rows and by columns.
    double across[3];
    CrossD(g[1], g[2], across);
    double det = DotD(g[0], across);
    if (!(det > 1.0e-10))
    {
        return false;
    }
    lambda[0] = DotD(r, across) / det;
    CrossD(r, g[2], across);
    lambda[1] = DotD(g[0], across) / det;
    CrossD(g[1], r, across);
    lambda[2] = DotD(g[0], across) / det;
    return true;
}

// The point closest to the wish on the k planes of set, pushed by each.
// False when the set is degenerate or a push would pull.
M3_NODISCARD static bool RestOn(m3Vec3 wish, const m3MoverPlane* planes, const int32_t* set,
                                int32_t k, m3Vec3* d, uint32_t* pressed)
{
    const double w[3] = {(double)wish.x, (double)wish.y, (double)wish.z};
    double n[3][3];
    double g[3][3];
    double r[3];
    double lambda[3] = {0.0, 0.0, 0.0};
    for (int32_t i = 0; i < k && i < 3; ++i)
    {
        m3Vec3 normal = planes[set[i]].normal;
        n[i][0] = (double)normal.x;
        n[i][1] = (double)normal.y;
        n[i][2] = (double)normal.z;
        r[i] = -((double)planes[set[i]].separation + DotD(n[i], w));
        for (int32_t j = 0; j <= i; ++j)
        {
            g[i][j] = DotD(n[i], n[j]);
            g[j][i] = g[i][j];
        }
    }
    if (k > 0 && !SolveGram(g, r, k, lambda))
    {
        return false;
    }
    double at[3] = {w[0], w[1], w[2]};
    *pressed = 0;
    for (int32_t j = 0; j < k && j < 3; ++j)
    {
        if (!(lambda[j] >= 0.0))
        {
            return false;
        }
        for (int32_t axis = 0; axis < 3; ++axis)
        {
            at[axis] += lambda[j] * n[j][axis];
        }
        *pressed |= lambda[j] > 0.0 ? 1u << set[j] : 0u;
    }
    *d = (m3Vec3){(float)at[0], (float)at[1], (float)at[2]};
    return true;
}

// How far a move may stand inside a plane: rounding grows with its length.
static float Tolerance(m3Vec3 d)
{
    return M3_MOVER_TOLERANCE * (1.0f + m3Length3(d));
}

// The next set of planes, smaller ones first and in plane order; false after the last.
M3_NODISCARD static bool NextSet(int32_t set[3], int32_t* k, int32_t count)
{
    for (int32_t i = *k - 1; i >= 0; --i)
    {
        if (set[i] < count - (*k - i))
        {
            set[i] += 1;
            for (int32_t j = i + 1; j < *k; ++j)
            {
                set[j] = set[j - 1] + 1;
            }
            return true;
        }
    }
    *k += 1;
    for (int32_t i = 0; i < 3; ++i)
    {
        set[i] = i;
    }
    return *k <= 3 && *k <= count;
}

// Measures a move: how near it comes to a plane, and the squares of its overlaps.
static void Measure(const m3MoverPlane* planes, int32_t count, MoverCandidate* c)
{
    c->clearance = FLT_MAX;
    c->squares = 0.0f;
    for (int32_t i = 0; i < count; ++i)
    {
        float gap = m3Dot3(planes[i].normal, c->d) + planes[i].separation;
        float in = m3MinF(gap, 0.0f);
        c->clearance = m3MinF(c->clearance, gap);
        c->squares += in * in;
    }
}

// The clear move that is nearest to the wish. False where the planes leave none.
M3_NODISCARD static bool NearestClear(m3Vec3 wish, const m3MoverPlane* planes, int32_t count,
                                      MoverCandidate* c)
{
    int32_t set[3] = {0, 0, 0};
    int32_t k = 0;
    do
    {
        if (RestOn(wish, planes, set, k, &c->d, &c->pressed))
        {
            Measure(planes, count, c);
            if (c->clearance >= -Tolerance(c->d))
            {
                return true;
            }
        }
    } while (NextSet(set, &k, count));
    return false;
}

bool m3ClearOfPlanes(const m3MoverPlane* planes, int32_t count, m3Vec3* move)
{
    const m3Vec3 none = {0.0f, 0.0f, 0.0f};
    MoverCandidate c;
    bool clear = NearestClear(none, planes, count, &c);
    *move = clear ? c.d : none;
    return clear;
}

// How far from the wish a move may end. Where no plane is overlapped standing
// still is clear, and nothing nearer to the wish than that is further from it
// than the wish is long. An overlap adds what it takes to come out of a corner,
// and a shallow one what it takes to come out of a cleft.
static float FurthestMove(m3Vec3 wish, float deepest)
{
    return 1.001f * m3Length3(wish) + 3.0f * deepest + m3MinF(60.0f * deepest, 0.5f) +
           M3_MOVER_TOLERANCE;
}

// A clear move that is too far is gone toward from where the mover stands, as far as it
// may go at once: each overlap falls in a straight line on the way. One beyond the mouth of
// a cleft of two degrees is no way out.
M3_NODISCARD static bool ShortenMove(m3Vec3 wish, const m3MoverPlane* planes, int32_t count,
                                     float deepest, MoverCandidate* c)
{
    float pressed = 0.0f; // the deepest of those it rests on
    for (int32_t i = 0; i < count; ++i)
    {
        pressed = (c->pressed & (1u << i)) != 0 ? m3MaxF(pressed, -planes[i].separation) : pressed;
    }
    float furthest = FurthestMove(wish, deepest);
    float length = m3Length3(m3Sub3(c->d, wish));
    if (length > furthest && length <= 1.001f * m3Length3(wish) + 60.0f * pressed)
    {
        c->d = m3MulSV3(m3MinF(1.0f, furthest / m3Length3(c->d)), c->d);
        return true;
    }
    return length <= furthest;
}

static M3_NOINLINE m3MoverMove SolveMoverWorker(m3Vec3 wish, const m3MoverPlane* planes,
                                                int32_t count)
{
    m3MoverMove move = {wish, 0};
    if (planes == NULL || count <= 0 || !m3FiniteV3(wish))
    {
        m3Refuse(NULL, m3_errorInvalid);
        return move;
    }
    count = count < M3_MAX_MOVER_PLANES ? count : M3_MAX_MOVER_PLANES;
    MoverCandidate still = {{0.0f, 0.0f, 0.0f}, 0.0f, 0.0f, 0};
    Measure(planes, count, &still);
    float deepest = m3MaxF(-still.clearance, 0.0f);
    MoverCandidate best;
    if (NearestClear(wish, planes, count, &best) &&
        ShortenMove(wish, planes, count, deepest, &best))
    {
        move.translation = best.d;
        move.pressed = best.pressed;
        return move;
    }
    // None is clear. One that goes no deeper into anything there always is: between a floor
    // and a ceiling that both press it leaves the way along them.
    m3MoverPlane level[M3_MAX_MOVER_PLANES];
    for (int32_t i = 0; i < count; ++i)
    {
        level[i] = planes[i];
        level[i].separation = m3MaxF(level[i].separation, 0.0f);
    }
    if (!NearestClear(wish, level, count, &best))
    {
        best = still;
    }
    Measure(planes, count, &best);
    // Another is taken only where its overlaps are less by more than rounding.
    float less = 0.999f * best.squares;
    int32_t set[3] = {0, 0, 0};
    int32_t k = 0;
    do
    {
        MoverCandidate c;
        if (RestOn(wish, planes, set, k, &c.d, &c.pressed) &&
            m3Length3(m3Sub3(c.d, wish)) <= FurthestMove(wish, deepest))
        {
            Measure(planes, count, &c);
            if (c.squares < less)
            {
                best = c;
                less = c.squares;
            }
        }
    } while (NextSet(set, &k, count));
    move.translation = best.d;
    move.pressed = best.pressed;
    return move;
}

m3MoverMove m3SolveMover(m3Vec3 wish, const m3MoverPlane* planes, int32_t count)
{
    uint64_t env = m3FloatEnvEnter();
    m3MoverMove result = SolveMoverWorker(wish, planes, count);
    m3FloatEnvLeave(env);
    return result;
}

static M3_NOINLINE m3Vec3 ClipMoverVelocityWorker(m3Vec3 velocity, const m3MoverPlane* planes,
                                                  int32_t count, uint32_t pressed)
{
    if (planes == NULL || count <= 0 || pressed == 0)
    {
        return velocity;
    }
    m3MoverPlane touching[M3_MAX_MOVER_PLANES];
    int32_t n = 0;
    for (int32_t i = 0; i < count && i < M3_MAX_MOVER_PLANES; ++i)
    {
        if ((pressed & (1u << i)) != 0)
        {
            touching[n] = planes[i];
            touching[n].separation = 0.0f;
            n += 1;
        }
    }
    return m3SolveMover(velocity, touching, n).translation;
}

m3Vec3 m3ClipMoverVelocity(m3Vec3 velocity, const m3MoverPlane* planes, int32_t count,
                           uint32_t pressed)
{
    uint64_t env = m3FloatEnvEnter();
    m3Vec3 result = ClipMoverVelocityWorker(velocity, planes, count, pressed);
    m3FloatEnvLeave(env);
    return result;
}
