// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The edges of a soft body, eight at a time. A sweep solves them one after the
// other, but edges that share no particle cannot affect each other, so those that
// stand side by side in the order and share none are one block of up to eight lanes
// and give the bits they would give alone.
//
// What moves are the ways of the particles since the substep began. Those are
// small, so floats hold them, however far out in the world the body is.

#include "softbody_edges.h"

#include "simd.h"
#include "world_internal.h"

#include <math.h>
#include <string.h>

enum
{
    LANES = M3_SOFT_LANES,
    LAST_COLOR = 63 // takes what finds none free, which then comes one by one
};

typedef m3SoftSweep Sweep;

// The edges of a soft body that are laid together, and what that works in. It is too
// large for the stack of a host's thread, so it lies in the step's scratch, which is
// free between steps and has the room of a sweep.
typedef struct Laid
{
    uint16_t* endA;
    uint16_t* endB;
    float* rest;
    int32_t count;
    uint16_t group[M3_MAX_SOFTBODY_EDGES];                   // an edge's layer or color
    uint16_t starts[M3_MAX_SOFTBODY_EDGES + LAST_COLOR + 1]; // where a group's next one goes
    uint16_t order[M3_MAX_SOFTBODY_EDGES];                   // the edges by their length
    uint16_t other[M3_MAX_SOFTBODY_EDGES];
    uint32_t bits[M3_MAX_SOFTBODY_EDGES];      // of the lengths
    uint16_t next[M3_MAX_SOFTBODY_PARTICLES];  // the first layer open to a particle
    uint64_t taken[M3_MAX_SOFTBODY_PARTICLES]; // the colors at a particle
    uint16_t oldA[M3_MAX_SOFTBODY_EDGES];
    uint16_t oldB[M3_MAX_SOFTBODY_EDGES];
    float oldRest[M3_MAX_SOFTBODY_EDGES];
} Laid;

_Static_assert(sizeof(Laid) <= sizeof(m3SoftSweep), "the step's scratch must have the room");

// Layers: an edge comes in the first one after those it shares a particle with. So
// the edges keep their order, and what pulls at the end of a sheet or a rope gets
// through all of it in one sweep.
static void Layer(Laid* l)
{
    memset(l->next, 0, sizeof(l->next));
    for (int32_t e = 0; e < l->count; ++e)
    {
        uint16_t a = l->next[l->endA[e]];
        uint16_t b = l->next[l->endB[e]];
        l->group[e] = a > b ? a : b;
        l->next[l->endA[e]] = (uint16_t)(l->group[e] + 1);
        l->next[l->endB[e]] = (uint16_t)(l->group[e] + 1);
    }
}

// The edges by their length, those alike in the order they came in: by one byte of
// the length after the other, the lowest first. Lengths are not negative, so their
// bits stand in the order of their values.
static void SortByLength(Laid* l)
{
    memcpy(l->bits, l->rest, (size_t)l->count * sizeof(l->bits[0]));
    uint16_t* from = l->order;
    uint16_t* to = l->other;
    for (int32_t e = 0; e < l->count; ++e)
    {
        from[e] = (uint16_t)e;
    }
    for (uint32_t shift = 0; shift < 32; shift += 8) // four times, so it ends in order
    {
        uint16_t starts[257] = {0};
        for (int32_t e = 0; e < l->count; ++e)
        {
            starts[((l->bits[e] >> shift) & 255u) + 1] += 1;
        }
        for (int32_t b = 0; b < 256; ++b)
        {
            starts[b + 1] = (uint16_t)(starts[b + 1] + starts[b]);
        }
        for (int32_t i = 0; i < l->count; ++i)
        {
            to[starts[(l->bits[from[i]] >> shift) & 255u]++] = from[i];
        }
        uint16_t* last = from;
        from = to;
        to = last;
    }
}

// Colors, the shorter edges first: an edge takes the first color that no other at
// its particles has. A jelly of 5 x 5 x 5 has 97 layers, each of which waits for the
// one before it, and only 18 colors. It holds its lengths as well as in layers.
static void Color(Laid* l)
{
    SortByLength(l);
    memset(l->taken, 0, sizeof(l->taken));
    for (int32_t i = 0; i < l->count; ++i)
    {
        int32_t e = l->order[i];
        uint64_t both = l->taken[l->endA[e]] | l->taken[l->endB[e]];
        uint16_t color = (uint16_t)__builtin_ctzll(~both | (uint64_t)1 << LAST_COLOR);
        l->taken[l->endA[e]] |= (uint64_t)1 << color;
        l->taken[l->endB[e]] |= (uint64_t)1 << color;
        l->group[e] = color;
    }
}

// Puts the edges in the order of their groups, those of one group in their own.
static void Place(Laid* l)
{
    int32_t groups = l->count > LAST_COLOR ? l->count : LAST_COLOR + 1;
    memset(l->starts, 0, sizeof(l->starts));
    for (int32_t e = 0; e < l->count; ++e)
    {
        l->starts[l->group[e] + 1] += 1;
    }
    for (int32_t g = 0; g + 1 < groups; ++g)
    {
        l->starts[g + 1] = (uint16_t)(l->starts[g + 1] + l->starts[g]);
    }
    memcpy(l->oldA, l->endA, (size_t)l->count * sizeof(l->oldA[0]));
    memcpy(l->oldB, l->endB, (size_t)l->count * sizeof(l->oldB[0]));
    memcpy(l->oldRest, l->rest, (size_t)l->count * sizeof(l->oldRest[0]));
    for (int32_t e = 0; e < l->count; ++e)
    {
        int32_t at = l->starts[l->group[e]]++;
        l->endA[at] = l->oldA[e];
        l->endB[at] = l->oldB[e];
        l->rest[at] = l->oldRest[e];
    }
}

void m3LaySoftEdges(m3World* world, int32_t slot, int32_t from, int32_t to, bool solid)
{
    m3SoftBodies* soft = &world->softBodies;
    m3StackReset(&world->scratch); // the last step is through with it
    Laid* l = (Laid*)m3StackAlloc(&world->scratch, (int32_t)sizeof(Laid));
    if (l == NULL)
    {
        return; // unreachable at m3StepScratchBytes; a backstop
    }
    int32_t first = slot * M3_MAX_SOFTBODY_EDGES + from;
    l->endA = &soft->softEdgeA[first];
    l->endB = &soft->softEdgeB[first];
    l->rest = &soft->softEdgeRest[first];
    l->count = to - from;
    if (solid)
    {
        Color(l);
    }
    else
    {
        Layer(l);
    }
    Place(l);
    m3StackReset(&world->scratch);
}

M3_NODISCARD static bool IsHeldEdge(const Sweep* s, int32_t e)
{
    // Every bit is set in m3_noHold, so both ends are free if every bit is in both.
    return (s->holds->of[s->endA[e]] & s->holds->of[s->endB[e]]) != m3_noHold;
}

// Cuts the edges into blocks: up to eight in their order that share no particle and
// have one compliance, or one that is held.
static void CutBlocks(Sweep* s, int32_t edges)
{
    uint16_t in[M3_MAX_SOFTBODY_PARTICLES] = {0}; // the last block a particle is in, from 1
    int32_t blocks = 0;
    int32_t lanes = LANES;
    for (int32_t e = 0; e < edges; ++e)
    {
        int32_t a = s->endA[e];
        int32_t b = s->endB[e];
        // Create checks every index against the particle count, and restore refuses
        // one that is not below it (snapshot_values.c).
        M3_ASSERT(a < s->world->softBodies.softParticleCount[s->slot] &&
                  b < s->world->softBodies.softParticleCount[s->slot]);
        bool held = s->holds->count > 0 && IsHeldEdge(s, e);
        if (held || lanes == LANES || e == s->bend || in[a] == blocks || in[b] == blocks)
        {
            s->starts[blocks] = (uint16_t)e;
            blocks += 1;
            lanes = 0;
        }
        in[a] = (uint16_t)blocks;
        in[b] = (uint16_t)blocks;
        lanes = held ? LANES : lanes + 1;
    }
    s->starts[blocks] = (uint16_t)edges;
    s->blocks = blocks;
}

static void Begin(Sweep* s, int32_t edges)
{
    const m3SoftBodies* soft = &s->world->softBodies;
    int32_t base = s->slot * M3_MAX_SOFTBODY_PARTICLES;
    const m3Pos3* pos = &soft->softPos[base];
    const m3Pos3* prev = &soft->softPrev[base];
    for (int32_t i = 0; i < soft->softParticleCount[s->slot]; ++i)
    {
        s->ways[i][0] = (float)(pos[i].x - prev[i].x);
        s->ways[i][1] = (float)(pos[i].y - prev[i].y);
        s->ways[i][2] = (float)(pos[i].z - prev[i].z);
        s->ways[i][3] = soft->softInvMass[base + i];
    }
    for (int32_t e = 0; e < edges; ++e)
    {
        const m3Pos3* a = &prev[s->endA[e]];
        const m3Pos3* b = &prev[s->endB[e]];
        s->gapX[e] = (float)(a->x - b->x);
        s->gapY[e] = (float)(a->y - b->y);
        s->gapZ[e] = (float)(a->z - b->z);
        s->rests[e] = soft->softEdgeRest[s->slot * M3_MAX_SOFTBODY_EDGES + e];
    }
    memset(s->totals, 0, (size_t)(edges + LANES) * sizeof(float));
    size_t past = LANES * sizeof(float);
    memset(&s->gapX[edges], 0, past);
    memset(&s->gapY[edges], 0, past);
    memset(&s->gapZ[edges], 0, past);
    memset(&s->rests[edges], 0, past);
}

// Where a particle that nothing holds is by now.
static void PutBack(const Sweep* s, int32_t i)
{
    m3SoftBodies* soft = &s->world->softBodies;
    int32_t k = s->slot * M3_MAX_SOFTBODY_PARTICLES + i;
    if (s->ways[i][3] > 0.0f && s->holds->of[i] == m3_noHold)
    {
        const m3Pos3* from = &soft->softPrev[k];
        soft->softPos[k] =
            (m3Pos3){from->x + (double)s->ways[i][0], from->y + (double)s->ways[i][1],
                     from->z + (double)s->ways[i][2]};
    }
}

static void TakeWay(Sweep* s, int32_t i)
{
    const m3SoftBodies* soft = &s->world->softBodies;
    int32_t k = s->slot * M3_MAX_SOFTBODY_PARTICLES + i;
    s->ways[i][0] = (float)(soft->softPos[k].x - soft->softPrev[k].x);
    s->ways[i][1] = (float)(soft->softPos[k].y - soft->softPrev[k].y);
    s->ways[i][2] = (float)(soft->softPos[k].z - soft->softPrev[k].z);
}

// An edge with a held end moves the body there, so it is solved in the world.
static void PushHeldEdge(Sweep* s, int32_t e, float alpha)
{
    m3SoftBodies* soft = &s->world->softBodies;
    int32_t base = s->slot * M3_MAX_SOFTBODY_PARTICLES;
    const int32_t ends[2] = {(int32_t)s->endA[e], (int32_t)s->endB[e]};
    PutBack(s, ends[0]);
    PutBack(s, ends[1]);
    m3PlaceHeld(s->world, s->slot, s->holds, ends, 2);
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
    row.error = len - s->rests[e];
    row.compliance = alpha;
    row.total = &s->totals[e];
    m3SolveHeldRow(s->world, s->step, s->slot, s->holds, &row);
    TakeWay(s, ends[0]);
    TakeWay(s, ends[1]);
}

// The count edges from first on, which share no particle: moves the two particles of
// each by what the edge still lacks of its rest length. A compliant one gives way to
// what it has been pushed by in this substep.
static void PushBlock(Sweep* s, int32_t first, int32_t count, float alpha)
{
    static const float s_on[2 * LANES] = {1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f};
    float sink[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    float* rowsA[LANES];
    float* rowsB[LANES];
    for (int32_t k = 0; k < LANES; ++k)
    {
        rowsA[k] = k < count ? s->ways[s->endA[first + k]] : sink;
        rowsB[k] = k < count ? s->ways[s->endB[first + k]] : sink;
    }
    m3f8 a[4];
    m3f8 b[4];
    m3F8LoadRows4((const float* const*)rowsA, a);
    m3F8LoadRows4((const float* const*)rowsB, b);
    m3f8 x = m3F8Add(m3F8Load(&s->gapX[first]), m3F8Sub(a[0], b[0]));
    m3f8 y = m3F8Add(m3F8Load(&s->gapY[first]), m3F8Sub(a[1], b[1]));
    m3f8 z = m3F8Add(m3F8Load(&s->gapZ[first]), m3F8Sub(a[2], b[2]));
    m3f8 len = m3F8Sqrt(m3F8MulAdd(z, z, m3F8MulAdd(y, y, m3F8Mul(x, x))));
    m3f8 total = m3F8Load(&s->totals[first]);
    m3f8 soft = m3F8Set1(alpha);
    m3f8 gives = m3F8Add(a[3], b[3]);
    m3f8 lacks = m3F8NegMulAdd(soft, total, m3F8Sub(m3F8Load(&s->rests[first]), len));
    m3f8 scale = m3F8Div(lacks, m3F8Mul(m3F8Add(gives, soft), len));
    // Nothing moves an edge between two pins, and one of no length has no direction.
    m3f8 zero = m3F8Zero();
    m3f8 on = m3F8And(m3F8GT(m3F8Load(&s_on[LANES - count]), zero),
                      m3F8And(m3F8GT(gives, zero), m3F8GT(len, m3F8Set1(1.0e-9f))));
    scale = m3F8Select(on, scale, zero);
    m3F8Store(&s->totals[first], m3F8MulAdd(scale, len, total));
    m3f8 byA = m3F8Mul(a[3], scale);
    m3f8 byB = m3F8Mul(b[3], scale);
    a[0] = m3F8MulAdd(byA, x, a[0]);
    a[1] = m3F8MulAdd(byA, y, a[1]);
    a[2] = m3F8MulAdd(byA, z, a[2]);
    b[0] = m3F8NegMulAdd(byB, x, b[0]);
    b[1] = m3F8NegMulAdd(byB, y, b[1]);
    b[2] = m3F8NegMulAdd(byB, z, b[2]);
    m3F8StoreRows4(rowsA, a);
    m3F8StoreRows4(rowsB, b);
}

static void PushAt(Sweep* s, int32_t block)
{
    int32_t first = s->starts[block];
    float alpha = first >= s->bend ? s->bendAlpha : s->alpha;
    if (s->holds->count > 0 && IsHeldEdge(s, first))
    {
        PushHeldEdge(s, first, alpha);
    }
    else
    {
        PushBlock(s, first, s->starts[block + 1] - first, alpha);
    }
}

void m3SweepSoftEdges(m3World* world, const m3SoftStep* step, int32_t slot, m3SoftHolds* holds)
{
    const m3SoftBodies* soft = &world->softBodies;
    int32_t edges = soft->softEdgeCount[slot];
    int32_t first = slot * M3_MAX_SOFTBODY_EDGES;
    float invH2 = step->invH * step->invH;
    Sweep* s = step->sweep;
    s->world = world;
    s->step = step;
    s->holds = holds;
    s->slot = slot;
    s->bend = soft->softBendStart[slot];
    s->endA = &soft->softEdgeA[first];
    s->endB = &soft->softEdgeB[first];
    s->alpha = soft->softCompliance[slot] * invH2;
    s->bendAlpha = soft->softBendCompliance[slot] * invH2;
    CutBlocks(s, edges);
    Begin(s, edges);
    for (int32_t b = 0; b < s->blocks; ++b)
    {
        PushAt(s, b);
    }
    for (int32_t b = s->blocks - 1; b >= 0; --b)
    {
        PushAt(s, b);
    }
    for (int32_t i = 0; i < soft->softParticleCount[slot]; ++i)
    {
        PutBack(s, i);
    }
}
