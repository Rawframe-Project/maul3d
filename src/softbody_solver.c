// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The soft bodies, solved in each substep after the bodies have moved in it, so
// that the two answer each other at once: integrate every live particle under
// gravity, satisfy the distance constraints in fixed edge order and then in that
// order backwards (many small steps of the XPBD kind beat many sweeps in a big
// one), collide against the world's planes and shapes, then derive velocities
// from the position delta. But for the way back every loop runs in ascending
// slot, particle and edge order.

#include "softbody.h"
#include "softbody_hold.h"
#include "softbody_spin.h"
#include "solver_math.h"
#include "world_internal.h"

#include <math.h>
#include <string.h>

// The particle checks below. Release builds compile the asserts out, and
// this helper with them.
#ifndef NDEBUG
// One of the soft body's own particles: what its edges, tets and anchors
// name. Create and the anchor calls check every index against the
// particle count, and restore refuses one that is not below it
// (snapshot_values.c).
M3_NODISCARD static bool OwnParticle(const m3World* world, int32_t slot, int32_t particle)
{
    return particle >= 0 && particle < world->softBodies.softParticleCount[slot];
}
#define ASSERT_PARTICLE(world, slot, particle) M3_ASSERT(OwnParticle((world), (slot), (particle)))
#else
#define ASSERT_PARTICLE(world, slot, particle) ((void)(world), (void)(slot), (void)(particle))
#endif

// The closed-lattice volume and its gradients: six faces
// walked in fixed order, outward winding, signed tet sum against a
// local origin (the first particle: double-safe far from zero).
// dV/da for triangle (a, b, c) is cross(b, c) / 6; the division by
// six is folded once at the call site.
static float SoftSurfaceVolume6(m3World* world, int32_t slot, m3Vec3* grads, m3Pos3 origin)
{
    int32_t nx = world->softBodies.softDimX[slot];
    int32_t ny = world->softBodies.softDimY[slot];
    int32_t nz = world->softBodies.softDimZ[slot];
    int32_t base = slot * M3_MAX_SOFTBODY_PARTICLES;
    int32_t count = world->softBodies.softParticleCount[slot];
    for (int32_t i = 0; i < count; ++i)
    {
        grads[i] = (m3Vec3){0.0f, 0.0f, 0.0f};
    }
    float volume6 = 0.0f;
    for (int32_t face = 0; face < 6; ++face)
    {
        int32_t nu = face < 2 ? ny : nx;
        int32_t nv = face < 4 ? nz : ny;
        for (int32_t v = 0; v + 1 < nv; ++v)
        {
            for (int32_t u = 0; u + 1 < nu; ++u)
            {
                int32_t i00;
                int32_t i10;
                int32_t i01;
                int32_t i11;
                if (face < 2)
                {
                    int32_t x = face == 0 ? 0 : nx - 1;
                    i00 = x + nx * (u + ny * v);
                    i10 = x + nx * ((u + 1) + ny * v);
                    i01 = x + nx * (u + ny * (v + 1));
                    i11 = x + nx * ((u + 1) + ny * (v + 1));
                }
                else if (face < 4)
                {
                    int32_t y = face == 2 ? 0 : ny - 1;
                    i00 = u + nx * (y + ny * v);
                    i10 = (u + 1) + nx * (y + ny * v);
                    i01 = u + nx * (y + ny * (v + 1));
                    i11 = (u + 1) + nx * (y + ny * (v + 1));
                }
                else
                {
                    int32_t z = face == 4 ? 0 : nz - 1;
                    i00 = u + nx * (v + ny * z);
                    i10 = (u + 1) + nx * (v + ny * z);
                    i01 = u + nx * ((v + 1) + ny * z);
                    i11 = (u + 1) + nx * ((v + 1) + ny * z);
                }
                // Outward winding: faces 1 (+x), 2 (-y), 5 (+z) take
                // one diagonal orientation, their mirrors flip.
                int flip = face == 0 || face == 3 || face == 4;
                int32_t t0b = flip ? i01 : i10;
                int32_t t0c = i11;
                int32_t t1b = i11;
                int32_t t1c = flip ? i10 : i01;
                int32_t tris[2][3] = {{i00, t0b, t0c}, {i00, t1b, t1c}};
                for (int32_t t = 0; t < 2; ++t)
                {
                    m3Vec3 pa = {
                        (float)(world->softBodies.softPos[base + tris[t][0]].x - origin.x),
                        (float)(world->softBodies.softPos[base + tris[t][0]].y - origin.y),
                        (float)(world->softBodies.softPos[base + tris[t][0]].z - origin.z)};
                    m3Vec3 pb = {
                        (float)(world->softBodies.softPos[base + tris[t][1]].x - origin.x),
                        (float)(world->softBodies.softPos[base + tris[t][1]].y - origin.y),
                        (float)(world->softBodies.softPos[base + tris[t][1]].z - origin.z)};
                    m3Vec3 pc = {
                        (float)(world->softBodies.softPos[base + tris[t][2]].x - origin.x),
                        (float)(world->softBodies.softPos[base + tris[t][2]].y - origin.y),
                        (float)(world->softBodies.softPos[base + tris[t][2]].z - origin.z)};
                    volume6 += m3Dot3(pa, m3Cross3(pb, pc));
                    grads[tris[t][0]] = m3Add3(grads[tris[t][0]], m3Cross3(pb, pc));
                    grads[tris[t][1]] = m3Add3(grads[tris[t][1]], m3Cross3(pc, pa));
                    grads[tris[t][2]] = m3Add3(grads[tris[t][2]], m3Cross3(pa, pb));
                }
            }
        }
    }
    return volume6;
}

// The soft pass: XPBD small steps over the full shape set.
// Every particle within M3_POSITION_LIMIT once the substep has placed it,
// an anchored one included.
static void HoldParticles(m3World* world)
{
    for (int32_t slot = 0; slot < world->softBodies.softPool.maxIndex; ++slot)
    {
        if (world->softBodies.softPool.alive[slot] == 0)
        {
            continue;
        }
        int32_t base = slot * M3_MAX_SOFTBODY_PARTICLES;
        for (int32_t i = 0; i < world->softBodies.softParticleCount[slot]; ++i)
        {
            world->softBodies.softPos[base + i] =
                m3HoldPosition(world->softBodies.softPos[base + i]);
            world->softBodies.softPrev[base + i] =
                m3HoldPosition(world->softBodies.softPrev[base + i]);
        }
    }
}

// One edge of a sweep: moves its two particles by what the edge still lacks of
// its rest length. alpha is its compliance over the substep's square, and total
// what it has been pushed in this substep, which a compliant edge gives way to.
static void PushEdge(m3SoftBodies* soft, int32_t base, int32_t edge, float alpha, float* total)
{
    int32_t ka = base + (int32_t)soft->softEdgeA[edge];
    int32_t kb = base + (int32_t)soft->softEdgeB[edge];
    float wa = soft->softInvMass[ka];
    float wb = soft->softInvMass[kb];
    float wSum = wa + wb;
    if (wSum == 0.0f)
    {
        return;
    }
    m3Pos3* a = &soft->softPos[ka];
    m3Pos3* b = &soft->softPos[kb];
    m3Vec3 diff = {(float)(a->x - b->x), (float)(a->y - b->y), (float)(a->z - b->z)};
    float len = sqrtf(m3Dot3(diff, diff));
    if (len < 1.0e-9f)
    {
        return; // coincident: no gradient, no correction
    }
    float c = len - soft->softEdgeRest[edge];
    float push = (-c - alpha * *total) / (wSum + alpha);
    *total += push;
    float scale = push / len;
    a->x += (double)(wa * scale * diff.x);
    a->y += (double)(wa * scale * diff.y);
    a->z += (double)(wa * scale * diff.z);
    b->x -= (double)(wb * scale * diff.x);
    b->y -= (double)(wb * scale * diff.y);
    b->z -= (double)(wb * scale * diff.z);
}

// The same for an edge with a held end, which moves the body there.
static void PushHeldEdge(m3World* world, const m3SoftStep* step, int32_t slot, m3SoftHolds* holds,
                         int32_t edge, float alpha, float* total)
{
    m3SoftBodies* soft = &world->softBodies;
    int32_t base = slot * M3_MAX_SOFTBODY_PARTICLES;
    const int32_t ends[2] = {(int32_t)soft->softEdgeA[edge], (int32_t)soft->softEdgeB[edge]};
    m3PlaceHeld(world, slot, holds, ends, 2);
    m3Pos3 a = soft->softPos[base + ends[0]];
    m3Pos3 b = soft->softPos[base + ends[1]];
    m3Vec3 diff = {(float)(a.x - b.x), (float)(a.y - b.y), (float)(a.z - b.z)};
    float len = sqrtf(m3Dot3(diff, diff));
    if (len < 1.0e-9f)
    {
        return; // coincident: no gradient, no correction
    }
    m3Vec3 along = m3MulSV3(1.0f / len, diff);
    const m3Vec3 grads[2] = {along, m3Neg3(along)};
    m3SoftRow row = {.particles = ends, .grads = grads, .count = 2};
    row.error = len - soft->softEdgeRest[edge];
    row.compliance = alpha;
    row.total = total;
    m3SolveHeldRow(world, step, slot, holds, &row);
}

// One sweep over a soft body's edges: what it needs, and what each has been pushed by.
typedef struct EdgeSweep
{
    m3World* world;
    const m3SoftStep* step;
    m3SoftHolds* holds;
    int32_t slot;
    int32_t bendStart;
    float alpha;
    float bendAlpha;
    float totals[M3_MAX_SOFTBODY_EDGES];
} EdgeSweep;

M3_NODISCARD static bool IsHeldEdge(const EdgeSweep* sweep, int32_t e)
{
    const m3SoftBodies* soft = &sweep->world->softBodies;
    int32_t edge = sweep->slot * M3_MAX_SOFTBODY_EDGES + e;
    // Every bit is set in m3_noHold, so both ends are free if every bit is in both.
    return (sweep->holds->of[soft->softEdgeA[edge]] & sweep->holds->of[soft->softEdgeB[edge]]) !=
           m3_noHold;
}

static float AlphaOf(const EdgeSweep* sweep, int32_t e)
{
    return e >= sweep->bendStart ? sweep->bendAlpha : sweep->alpha;
}

// The count edges from e on, by steps of one or minus one, none of them held.
static void PushFreeEdges(EdgeSweep* sweep, int32_t e, int32_t count, int32_t by)
{
    m3SoftBodies* soft = &sweep->world->softBodies;
    int32_t base = sweep->slot * M3_MAX_SOFTBODY_PARTICLES;
    int32_t first = sweep->slot * M3_MAX_SOFTBODY_EDGES;
    for (int32_t i = 0; i < count; ++i, e += by)
    {
        PushEdge(soft, base, first + e, AlphaOf(sweep, e), &sweep->totals[e]);
    }
}

// All edges once, from the first on or from the last back.
static void SweepOnce(EdgeSweep* sweep, int32_t edges, int32_t by)
{
    int32_t e = by > 0 ? 0 : edges - 1;
    int32_t left = edges;
    while (left > 0)
    {
        int32_t run = sweep->holds->count == 0 ? left : 0;
        while (run < left && !IsHeldEdge(sweep, e + by * run))
        {
            run += 1;
        }
        PushFreeEdges(sweep, e, run, by);
        e += by * run;
        left -= run;
        if (left > 0)
        {
            PushHeldEdge(sweep->world, sweep->step, sweep->slot, sweep->holds,
                         sweep->slot * M3_MAX_SOFTBODY_EDGES + e, AlphaOf(sweep, e),
                         &sweep->totals[e]);
            e += by;
            left -= 1;
        }
    }
}

// The edges in their order and then back. One way alone lets rounding grow: a
// particle's velocity is the difference of its last two places, so a substep is
// x' = G(2x - x_last) for the sweep's map G, and that grows wherever an
// eigenvalue of G is complex. There and back again the map is symmetric, with
// eigenvalues from 0 to 1 for any edges, masses, pins and compliances.
static void SweepEdges(m3World* world, const m3SoftStep* step, int32_t slot, m3SoftHolds* holds)
{
    const m3SoftBodies* soft = &world->softBodies;
    float invH = step->invH;
    int32_t edges = soft->softEdgeCount[slot];
    EdgeSweep sweep;
    sweep.world = world;
    sweep.step = step;
    sweep.holds = holds;
    sweep.slot = slot;
    sweep.bendStart = soft->softBendStart[slot];
    sweep.alpha = soft->softCompliance[slot] * invH * invH;
    sweep.bendAlpha = soft->softBendCompliance[slot] * invH * invH;
    memset(sweep.totals, 0, (size_t)edges * sizeof(float));
    for (int32_t e = 0; e < edges; ++e)
    {
        ASSERT_PARTICLE(world, slot, (int32_t)soft->softEdgeA[slot * M3_MAX_SOFTBODY_EDGES + e]);
        ASSERT_PARTICLE(world, slot, (int32_t)soft->softEdgeB[slot * M3_MAX_SOFTBODY_EDGES + e]);
    }
    SweepOnce(&sweep, edges, 1);
    SweepOnce(&sweep, edges, -1);
}

// The water on one particle: it trades gravity for buoyancy under the
// density-1000 particle convention (density 1000 suspends, denser fluids lift,
// thinner ones let it sink) and drags toward the flow like wind. The first live
// volume wins, and dry worlds never reach the loop (the pool is empty).
static m3Vec3 SwimParticle(const m3World* world, int32_t k, m3Vec3 v, m3Vec3 g, float h)
{
    const m3Pos3* p = &world->softBodies.softPos[k];
    for (int32_t wv = 0; wv < world->water.waterPool.maxIndex; ++wv)
    {
        const m3Pos3* lo = &world->water.waterLo[wv];
        const m3Pos3* hi = &world->water.waterHi[wv];
        if (world->water.waterPool.alive[wv] == 0 || p->x < lo->x || p->x > hi->x || p->y < lo->y ||
            p->y > hi->y || p->z < lo->z || p->z > hi->z)
        {
            continue;
        }
        v = m3Add3(v, m3MulSV3(-h * world->water.waterDensity[wv] * (1.0f / 1000.0f), g));
        // Implicit, as a rigid body's: the pull toward the flow never passes it,
        // whatever the drag.
        m3Vec3 flow = world->water.waterFlow[wv];
        return m3Add3(flow,
                      m3MulSV3(1.0f / (1.0f + h * world->water.waterLinDrag[wv]), m3Sub3(v, flow)));
    }
    return v;
}

// Velocity from the last two places, gravity, wind and water, then the place it
// would go to.
static void MoveParticles(m3World* world, const m3SoftStep* step, int32_t slot,
                          const m3SoftHolds* holds)
{
    m3SoftBodies* soft = &world->softBodies;
    float h = step->h;
    float invH = step->invH;
    int32_t base = slot * M3_MAX_SOFTBODY_PARTICLES;
    m3Vec3 g = m3MulSV3(soft->softGravityScale[slot], world->gravity);
    // Wind: proportional drag toward the wind velocity, gusted by the
    // accumulated phase, the same gust the rigid bodies felt this step.
    m3Vec3 windVel = m3WindVelocity(world);
    float windDrag = world->windSpeed > 0.0f ? 0.5f : 0.0f; // documented fixed coefficient
    for (int32_t i = 0; i < soft->softParticleCount[slot]; ++i)
    {
        int32_t k = base + i;
        if (soft->softInvMass[k] == 0.0f || holds->of[i] != m3_noHold)
        {
            soft->softPrev[k] = soft->softPos[k];
            // A blast kick on a pinned particle evaporates: it must not linger
            // in the hash forever.
            soft->softKick[k] = (m3Vec3){0.0f, 0.0f, 0.0f};
            continue;
        }
        m3Vec3 v = {(float)(soft->softPos[k].x - soft->softPrev[k].x) * invH,
                    (float)(soft->softPos[k].y - soft->softPrev[k].y) * invH,
                    (float)(soft->softPos[k].z - soft->softPrev[k].z) * invH};
        // The pending explosion kick lands exactly once, on the first substep
        // that integrates it.
        v = m3Add3(m3Add3(v, m3MulSV3(h, g)), soft->softKick[k]);
        soft->softKick[k] = (m3Vec3){0.0f, 0.0f, 0.0f};
        // The hard speed cap covers particles too: a mutated blast once drove
        // them into float overflow, positions went NaN, and a NaN cell index was
        // undefined behavior. A capped velocity can never outrun the double
        // range.
        v = m3CapSpeed(v, m3MinF(world->maximumLinearSpeed, M3_SPEED_LIMIT));
        if (windDrag > 0.0f)
        {
            v = m3Add3(v, m3MulSV3(h * windDrag, m3Sub3(windVel, v)));
        }
        v = SwimParticle(world, k, v, g, h);
        soft->softPrev[k] = soft->softPos[k];
        soft->softPos[k].x += (double)(v.x * h);
        soft->softPos[k].y += (double)(v.y * h);
        soft->softPos[k].z += (double)(v.z * h);
    }
}

// Every particle that nothing holds within the body's maxDeviation, if it has
// one, of where it was created.
static void TetherParticles(m3World* world, int32_t slot, const m3SoftHolds* holds)
{
    m3SoftBodies* soft = &world->softBodies;
    float maxDev = soft->softMaxDeviation[slot];
    int32_t base = slot * M3_MAX_SOFTBODY_PARTICLES;
    for (int32_t i = 0; i < soft->softParticleCount[slot] && maxDev > 0.0f; ++i)
    {
        if (soft->softInvMass[base + i] == 0.0f || holds->of[i] != m3_noHold)
        {
            continue;
        }
        m3Pos3* p = &soft->softPos[base + i];
        const m3Pos3* bind = &soft->softBindPos[base + i];
        m3Vec3 off = {(float)(p->x - bind->x), (float)(p->y - bind->y), (float)(p->z - bind->z)};
        float len2 = m3Dot3(off, off);
        if (len2 > maxDev * maxDev)
        {
            float scale = maxDev / sqrtf(len2);
            p->x = bind->x + (double)(off.x * scale);
            p->y = bind->y + (double)(off.y * scale);
            p->z = bind->z + (double)(off.z * scale);
        }
    }
}

// A row without a held particle in it, each of its particles by its own mass.
static void SolveFreeRow(m3World* world, int32_t slot, const m3SoftRow* row)
{
    m3SoftBodies* soft = &world->softBodies;
    int32_t base = slot * M3_MAX_SOFTBODY_PARTICLES;
    float gives = 0.0f;
    for (int32_t i = 0; i < row->count; ++i)
    {
        gives += soft->softInvMass[base + row->particles[i]] * m3Dot3(row->grads[i], row->grads[i]);
    }
    if (!(gives > 1.0e-9f))
    {
        return;
    }
    float push = -row->error / gives;
    for (int32_t i = 0; i < row->count; ++i)
    {
        m3Pos3* p = &soft->softPos[base + row->particles[i]];
        m3Vec3 way = m3MulSV3(push * soft->softInvMass[base + row->particles[i]], row->grads[i]);
        p->x += (double)way.x;
        p->y += (double)way.y;
        p->z += (double)way.z;
    }
}

// Tet volume rows: one rigid row per tet in fixed order (6V against the rest,
// the pressure gradients localized to four particles).
static void KeepVolumes(m3World* world, const m3SoftStep* step, int32_t slot, m3SoftHolds* holds)
{
    const m3SoftBodies* soft = &world->softBodies;
    int32_t base = slot * M3_MAX_SOFTBODY_PARTICLES;
    for (int32_t t = 0; t < soft->softTetCount[slot]; ++t)
    {
        int32_t tet = slot * M3_MAX_SOFTBODY_TETS + t;
        const int32_t at[4] = {(int32_t)soft->softTetA[tet], (int32_t)soft->softTetB[tet],
                               (int32_t)soft->softTetC[tet], (int32_t)soft->softTetD[tet]};
        bool held = false;
        for (int32_t i = 0; i < 4; ++i)
        {
            ASSERT_PARTICLE(world, slot, at[i]);
            held = held || holds->of[at[i]] != m3_noHold;
        }
        if (held)
        {
            m3PlaceHeld(world, slot, holds, at, 4);
        }
        m3Pos3 o = soft->softPos[base + at[0]];
        m3Vec3 e[3];
        for (int32_t i = 0; i < 3; ++i)
        {
            const m3Pos3* p = &soft->softPos[base + at[i + 1]];
            e[i] = (m3Vec3){(float)(p->x - o.x), (float)(p->y - o.y), (float)(p->z - o.z)};
        }
        m3Vec3 grads[4];
        grads[1] = m3Cross3(e[1], e[2]);
        grads[2] = m3Cross3(e[2], e[0]);
        grads[3] = m3Cross3(e[0], e[1]);
        grads[0] = m3Neg3(m3Add3(grads[1], m3Add3(grads[2], grads[3])));
        m3SoftRow row = {.particles = at, .grads = grads, .count = 4};
        row.error = m3Dot3(e[0], grads[1]) - soft->softTetRestV6[tet];
        if (held)
        {
            m3SolveHeldRow(world, step, slot, holds, &row);
        }
        else
        {
            SolveFreeRow(world, slot, &row);
        }
    }
}

// The pressure row: one global volume constraint per substep, PBD-projected in
// fixed particle order. Gradients are of 6V, so the projection solves
// C6 = 6 (V - target) against them directly: the sixes cancel and no
// epsilon-sensitive division sneaks in.
//
// Rigid edges and a volume of three times theirs cannot both be had. The edges take
// back in every substep what the pressure gave, and past about twice the volume the
// block folds over and over instead of coming to rest. So one substep at most doubles
// the volume, or the rest volume if a body is crushed below it.
static void PressOut(m3World* world, const m3SoftStep* step, int32_t slot, m3SoftHolds* holds)
{
    const m3SoftBodies* soft = &world->softBodies;
    m3Vec3 grads[M3_MAX_SOFTBODY_PARTICLES];
    int32_t all[M3_MAX_SOFTBODY_PARTICLES];
    m3SoftRow row = {.particles = all, .grads = grads, .count = soft->softParticleCount[slot]};
    for (int32_t i = 0; i < row.count; ++i)
    {
        all[i] = i;
    }
    m3PlaceAllHeld(world, slot, holds);
    m3Pos3 origin = soft->softPos[slot * M3_MAX_SOFTBODY_PARTICLES];
    float volume6 = SoftSurfaceVolume6(world, slot, grads, origin);
    float rest6 = 6.0f * soft->softRestVolume[slot];
    float target6 = m3MinF(rest6 * soft->softPressure[slot], 2.0f * m3MaxF(volume6, rest6));
    row.error = volume6 - target6;
    if (holds->count > 0)
    {
        m3SolveHeldRow(world, step, slot, holds, &row);
    }
    else
    {
        SolveFreeRow(world, slot, &row);
    }
}

// How often the particles push again in a substep, once the bodies have answered. A
// jelly of 5.4 kg at 5 m/s presses two crates of 0.2 kg on each other 25 mm into one
// another with one round, 10 with four and 5 with eight. A round is only taken while
// it moves something (softbody_push.c), so a cloth on a heavy body needs none.
enum
{
    SOFT_ROUNDS = 4
};

// What is pushed answers, and the particles push it again where it then is.
static void AnswerAll(m3World* world, const m3SoftStep* step)
{
    bool held = step->moved->count > 0 && m3AnswerPushes(world, step);
    for (int32_t round = 0; held && round < SOFT_ROUNDS; ++round)
    {
        step->moved->pushes = 0;
        m3SoftMeetAgain(world, step);
        m3SoftSoftAnchors(world, step);
        held = step->moved->pushes > 0 && m3AnswerPushes(world, step);
    }
    m3EndPushes(step);
}

void m3SoftBodySubstep(m3World* world, const m3SoftStep* step)
{
    for (int32_t slot = 0; slot < world->softBodies.softPool.maxIndex; ++slot)
    {
        if (world->softBodies.softPool.alive[slot] == 0)
        {
            continue;
        }
        m3SoftHolds holds;
        m3TakeSoftHolds(world, slot, &holds);
        MoveParticles(world, step, slot, &holds);
        m3PlaceAllHeld(world, slot, &holds);
        bool pressed = world->softBodies.softPressure[slot] > 0.0f;
        m3Pos3 spin = pressed ? m3SoftSpinOf(world, slot, &holds) : (m3Pos3){0.0, 0.0, 0.0};
        SweepEdges(world, step, slot, &holds);
        // The limit comes before the volume rows, so a crushed tet still
        // restores its volume. Under pressure it comes last, as neither the
        // pressure nor the turn back may take a particle past it.
        if (!pressed)
        {
            TetherParticles(world, slot, &holds);
        }
        KeepVolumes(world, step, slot, &holds);
        if (pressed)
        {
            PressOut(world, step, slot, &holds);
            m3KeepSoftSpin(world, slot, &holds, spin);
            TetherParticles(world, slot, &holds);
        }
        m3PlaceAllHeld(world, slot, &holds);
        m3SoftCollideWorld(world, step, &holds, slot);
    }
    m3SoftSoftContacts(world, step);
    m3SoftSoftAnchors(world, step);
    AnswerAll(world, step);
    HoldParticles(world);
}

void m3FinishSoftBodies(m3World* world, const uint8_t* marks)
{
    for (int32_t i = 0; i < world->bodies.bodyPool.maxIndex; ++i)
    {
        if ((marks[i] & M3_SOFT_TOUCHED) != 0u)
        {
            world->bodies.awake[i] = 1;
            world->bodies.sleepTimes[i] = 0.0f;
        }
    }
    for (int32_t slot = 0; slot < world->softBodies.softPool.maxIndex; ++slot)
    {
        if (world->softBodies.softPool.alive[slot] != 0)
        {
            m3SoftHolds holds;
            m3TakeSoftHolds(world, slot, &holds);
            m3PlaceAllHeld(world, slot, &holds);
        }
    }
}
