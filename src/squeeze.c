// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// A light body between a heavy one and what does not move. Contacts are solved one after
// the other, and each turn hands on about a light body's worth of the heavy one's push.
// In the few turns of a step nearly nothing of it arrives at the ground, so the heavy
// body presses the light one through. A row of its own hands it on at once: it pushes the
// heavy body off the light one and the light one off the ground, in such shares that the
// light one stays where it is. The shares are found here, once a step; the rows are run
// with the contacts (contact_solver.c).

#include "squeeze.h"

#include "allocator.h"
#include "further.h"

#include <math.h>
#include <string.h>

// Below this ratio of masses the contacts do it by themselves.
static const float s_ratio = 4.0f;

// How near the ground, in meters, a body is that lies on it.
static const float s_lies = 0.005f;

// A body that only lies on another needs no row: what the contacts pushed by in the last
// step holds it up. So it has to come down faster than this.
static const float s_lands = 1.0f;

// How fast the light body may be thrown out, in parts of the speed that the push takes
// from the heavy one. A thin rod under the side of a ball cannot be held by any share.
static const float s_thrown = 0.1f;

// One body of a contact: which side it is on and how it answers a push.
typedef struct Side
{
    const m3ContactConstraint* c;
    bool isB;
} Side;

// How a body moves that was at rest, and what it was pushed and turned by in all.
typedef struct Motion
{
    m3Vec3 v;
    m3Vec3 w;
    m3Vec3 push;
    m3Vec3 turn;
} Motion;

static m3Vec3 ArmOf(Side s, int32_t k)
{
    return s.isB ? s.c->points[k].rB : s.c->points[k].rA;
}

// The velocity of a body at an arm, as the contact counts it: B's less A's.
static m3Vec3 SpeedAt(Side s, const Motion* m, m3Vec3 arm)
{
    m3Vec3 v = m3Add3(m->v, m3Cross3(m->w, arm));
    return s.isB ? v : m3Neg3(v);
}

static void PushAt(Side s, Motion* m, m3Vec3 arm, m3Vec3 impulse)
{
    impulse = s.isB ? impulse : m3Neg3(impulse);
    m->push = m3Add3(m->push, impulse);
    m->turn = m3Add3(m->turn, m3Cross3(arm, impulse));
    m->v = m3MulSV3(s.isB ? s.c->invMassB : s.c->invMassA, m->push);
    m->w = m3MulMV3(s.isB ? s.c->invIB : s.c->invIA, m->turn);
}

static m3Vec3 RubOf(const m3ContactConstraint* c, float rub1, float rub2)
{
    return m3Add3(m3MulSV3(rub1, c->t1), m3MulSV3(rub2, c->t2));
}

static float PushOf(const m3SqueezePart* part)
{
    return part->push[0] + part->push[1] + part->push[2] + part->push[3];
}

// All of a part's push on one of its bodies.
static void PushPart(Side s, const m3SqueezePart* part, Motion* m)
{
    for (int32_t k = 0; k < s.c->pointCount; ++k)
    {
        PushAt(s, m, ArmOf(s, k), m3MulSV3(part->push[k], s.c->normal));
    }
    PushAt(s, m, s.isB ? s.c->originB : s.c->originA, RubOf(s.c, part->rub1, part->rub2));
}

// Twice the energy that a body has of all it was pushed by. What is left of pushes that
// cancel each other is far below the rounding of any one of them, so it is summed apart.
static float EnergyOf(const Motion* m)
{
    return m3Dot3(m->push, m->v) + m3Dot3(m->turn, m->w);
}

// Turns a part's points with the ground so that each stops the light body there.
static void HoldPoints(Side s, m3SqueezePart* part, Motion* m)
{
    float invMass = s.isB ? s.c->invMassB : s.c->invMassA;
    const m3Mat3* invI = s.isB ? &s.c->invIB : &s.c->invIA;
    for (int32_t k = 0; k < s.c->pointCount; ++k)
    {
        m3Vec3 arm = ArmOf(s, k);
        m3Vec3 lever = m3Cross3(arm, s.c->normal);
        float own = invMass + m3Dot3(lever, m3MulMV3(*invI, lever));
        float old = part->push[k];
        float next = m3MaxF(old - m3Dot3(SpeedAt(s, m, arm), s.c->normal) / own, 0.0f);
        part->push[k] = next;
        PushAt(s, m, arm, m3MulSV3(next - old, s.c->normal));
    }
}

// One share of a row, as a push on the light body: along x, y and z, and what it turns it
// by; and how much of it may change.
typedef struct Lever
{
    float by[6];
    float room;
    float* share;
} Lever;

static Lever LeverOf(Side s, m3Vec3 arm, m3Vec3 along, float room, float* share)
{
    along = s.isB ? along : m3Neg3(along);
    m3Vec3 turn = m3Cross3(arm, along);
    return (Lever){{along.x, along.y, along.z, turn.x, turn.y, turn.z}, room, share};
}

// Solves a * x = b, a symmetric and not negative, by Cholesky in place. What a cannot reach
// stays zero in x.
static void SolveSix(double a[6][6], const double* b, double* x)
{
    double root[6];
    for (int32_t i = 0; i < 6; ++i)
    {
        double before = a[i][i];
        double y = b[i];
        for (int32_t k = 0; k < i; ++k)
        {
            before -= a[i][k] * a[i][k];
            y -= a[i][k] * x[k];
        }
        root[i] = before > 1e-9 * a[i][i] ? 1.0 / sqrt(before) : 0.0;
        x[i] = y * root[i];
        for (int32_t j = i + 1; j < 6; ++j)
        {
            double sum = a[j][i];
            for (int32_t k = 0; k < i; ++k)
            {
                sum -= a[j][k] * a[i][k];
            }
            a[j][i] = sum * root[i];
        }
    }
    for (int32_t i = 5; i >= 0; --i)
    {
        for (int32_t j = i + 1; j < 6; ++j)
        {
            x[i] -= a[j][i] * x[j];
        }
        x[i] *= root[i];
    }
}

// The shares of a row that may change: all but the heavy body's pushes along the normal.
static int32_t ListLevers(const m3ContactConstraint* all, m3Squeeze* row, int32_t body,
                          Lever* levers)
{
    int32_t count = 0;
    for (int32_t p = 0; p < row->count; ++p)
    {
        m3SqueezePart* part = &row->parts[p];
        Side s = {&all[part->contact], false};
        s.isB = s.c->bodyB == body;
        m3Vec3 arm = s.isB ? s.c->originB : s.c->originA;
        float bound = s.c->friction * PushOf(part);
        levers[count++] = LeverOf(s, arm, s.c->t1, bound, &part->rub1);
        levers[count++] = LeverOf(s, arm, s.c->t2, bound, &part->rub2);
        for (int32_t k = 0; p > 0 && k < s.c->pointCount; ++k)
        {
            levers[count++] = LeverOf(s, ArmOf(s, k), s.c->normal, part->push[k], &part->push[k]);
        }
    }
    return count;
}

// Takes what is left of the pushes on the light body out at once, with friction as well,
// each share in proportion to what it has: taken one after the other they come to rest
// very slowly.
static void Settle(const m3ContactConstraint* all, m3Squeeze* row, int32_t body, Motion* m)
{
    Lever levers[(1 + m3_squeezeGrounds) * (M3_MANIFOLD_MAX_POINTS + 2)];
    int32_t count = ListLevers(all, row, body, levers);
    double a[6][6] = {{0.0}};
    for (int32_t l = 0; l < count; ++l)
    {
        for (int32_t i = 0; i < 6; ++i)
        {
            for (int32_t j = 0; j <= i; ++j)
            {
                a[i][j] += (double)(levers[l].room * levers[l].by[i] * levers[l].by[j]);
            }
        }
    }
    const double b[6] = {-(double)m->push.x, -(double)m->push.y, -(double)m->push.z,
                         -(double)m->turn.x, -(double)m->turn.y, -(double)m->turn.z};
    double x[6];
    SolveSix(a, b, x);
    for (int32_t l = 0; l < count; ++l)
    {
        double by = 0.0;
        for (int32_t i = 0; i < 6; ++i)
        {
            by += x[i] * (double)levers[l].by[i];
        }
        *levers[l].share += levers[l].room * (float)by;
    }
    memset(m, 0, sizeof(*m));
    for (int32_t p = 0; p < row->count; ++p)
    {
        m3SqueezePart* part = &row->parts[p];
        Side s = {&all[part->contact], false};
        s.isB = s.c->bodyB == body;
        for (int32_t k = 0; k < M3_MANIFOLD_MAX_POINTS; ++k)
        {
            part->push[k] = m3MaxF(part->push[k], 0.0f);
        }
        float bound = s.c->friction * PushOf(part);
        float length = sqrtf(part->rub1 * part->rub1 + part->rub2 * part->rub2);
        float scale = length > bound ? bound / length : 1.0f;
        part->rub1 *= scale;
        part->rub2 *= scale;
        PushPart(s, part, m);
    }
}

// Leaves out the points that take next to nothing of the push, and the contacts without any
// other. A row takes its push back only as far as each of its points has one, so such a
// point would hold all of it.
static void DropIdle(m3Squeeze* row)
{
    const float idle = 0.01f;
    int32_t kept = 0;
    for (int32_t p = 0; p < row->count; ++p)
    {
        m3SqueezePart part = row->parts[p];
        bool pushes = false;
        for (int32_t k = 0; k < M3_MANIFOLD_MAX_POINTS; ++k)
        {
            part.push[k] = part.push[k] > idle ? part.push[k] : 0.0f;
            pushes = pushes || part.push[k] > 0.0f;
        }
        if (pushes)
        {
            row->parts[kept++] = part;
        }
    }
    row->count = kept;
}

// Shares a push of one between the light body's contacts, so that it moves as little as it
// can. Returns whether that is little enough for a row, and writes the row's give.
M3_NODISCARD static bool Share(const m3ContactConstraint* all, m3Squeeze* row, bool lightIsB)
{
    m3SqueezePart* top = &row->parts[0];
    Side light = {&all[top->contact], lightIsB};
    Side heavy = {light.c, !lightIsB};
    Motion m;
    Motion back;
    memset(&m, 0, sizeof(m));
    memset(&back, 0, sizeof(back));
    for (int32_t k = 0; k < light.c->pointCount; ++k)
    {
        top->push[k] = 1.0f / (float)light.c->pointCount;
    }
    PushPart(light, top, &m);
    float freely = EnergyOf(&m); // with nothing under it
    int32_t body = lightIsB ? light.c->bodyB : light.c->bodyA;
    const int32_t rounds = 10;
    for (int32_t round = 0; round < rounds; ++round)
    {
        for (int32_t p = 1; p < row->count; ++p)
        {
            Side s = {&all[row->parts[p].contact], false};
            s.isB = s.c->bodyB == body;
            HoldPoints(s, &row->parts[p], &m);
        }
    }
    DropIdle(row);
    for (int32_t pass = 0; pass < 2; ++pass) // friction cut at its bound leaves some again
    {
        Settle(all, row, body, &m);
    }
    PushPart(heavy, top, &back);
    float slow = EnergyOf(&back);
    float left = EnergyOf(&m);
    row->slow = slow;
    row->give = slow + left;
    // The square of the speed the light body is thrown out with is about left * freely.
    return row->give > 0.0f && left * freely <= s_thrown * s_thrown * slow * slow;
}

// Whether one of the two bodies is much heavier than the other, which can move.
M3_NODISCARD static bool IsUneven(const m3ContactConstraint* c)
{
    return c->invMassA > 0.0f && c->invMassB > 0.0f &&
           (c->invMassA >= s_ratio * c->invMassB || c->invMassB >= s_ratio * c->invMassA);
}

// Whether the heavy one of two such bodies may be landing on the light one.
M3_NODISCARD static bool IsPressed(const m3ContactConstraint* c)
{
    bool closes = false;
    for (int32_t k = 0; k < c->pointCount; ++k)
    {
        closes = closes || c->points[k].relativeVelocity < -s_lands;
    }
    return closes && IsUneven(c);
}

// What a body touches in this step: what does not move, and much lighter bodies.
typedef struct Load
{
    int32_t ground; // the first of them, or -1
    int32_t rows;   // how many of the light bodies it presses got a row
} Load;

int64_t m3SqueezeScratchBytes(int64_t bodies, int64_t pairs)
{
    int64_t rows = pairs < m3_squeezeMost ? pairs : m3_squeezeMost;
    return m3StackBytes(rows, (int64_t)sizeof(m3Squeeze)) + m3StackBytes(pairs, 1) +
           m3StackBytes(pairs, (int64_t)sizeof(int32_t)) +
           m3StackBytes(bodies, (int64_t)sizeof(Load));
}

// Notes for each body its contacts with what does not move, in pair order, and its much
// lighter ones.
static void NoteLoads(const m3ContactPlan* plan, Load* loads, int32_t bodies, int32_t* next)
{
    for (int32_t b = 0; b < bodies; ++b)
    {
        loads[b] = (Load){-1, 0};
    }
    for (int32_t i = plan->count - 1; i >= 0; --i)
    {
        const m3ContactConstraint* c = &plan->constraints[i];
        next[i] = -1;
        if ((c->invMassA > 0.0f) != (c->invMassB > 0.0f) && c->pointCount > 0)
        {
            Load* load = &loads[c->invMassA > 0.0f ? c->bodyA : c->bodyB];
            next[i] = load->ground;
            load->ground = i;
        }
    }
}

// Whether a heavy body still lands on a light one when the ground has stopped it. A fast ball
// may lie on the ground with the light body inside it, and a row would only throw that.
M3_NODISCARD static bool LandsApart(const m3World* world, const m3ContactPlan* plan, int32_t pair,
                                    int32_t ground, const int32_t* next)
{
    const m3ContactConstraint* top = &plan->constraints[pair];
    int32_t heavy = top->invMassB > top->invMassA ? top->bodyA : top->bodyB;
    m3Vec3 was = world->bodies.linearVelocities[heavy];
    m3Vec3 v = was;
    for (; ground >= 0; ground = next[ground])
    {
        const m3ContactConstraint* c = &plan->constraints[ground];
        m3Vec3 up = c->bodyB == heavy ? c->normal : m3Neg3(c->normal);
        float falls = m3Dot3(v, up);
        if (falls < 0.0f &&
            m3ContactManifold(world, c->manifoldIndex)->points[0].separation < s_lies)
        {
            v = m3Sub3(v, m3MulSV3(falls, up));
        }
    }
    float held = m3Dot3(m3Sub3(v, was), top->normal) * (top->bodyB == heavy ? 1.0f : -1.0f);
    bool closes = false;
    for (int32_t k = 0; k < top->pointCount; ++k)
    {
        closes = closes || top->points[k].relativeVelocity + held < -s_lands;
    }
    return closes;
}

// Writes the row of one pressed pair, if its light body lies on the ground and a share
// holds it there. Returns whether it did.
M3_NODISCARD static bool AddRow(m3ContactPlan* plan, int32_t pair, bool lightIsB, int32_t ground,
                                const int32_t* next)
{
    if (ground < 0)
    {
        return false;
    }
    m3Squeeze* row = &plan->squeezes[plan->squeezeCount];
    memset(row, 0, sizeof(*row));
    row->parts[row->count++].contact = pair;
    for (; ground >= 0 && row->count <= m3_squeezeGrounds; ground = next[ground])
    {
        row->parts[row->count++].contact = ground;
    }
    if (!Share(plan->constraints, row, lightIsB))
    {
        return false;
    }
    plan->squeezeCount += 1;
    for (int32_t p = 0; p < row->count; ++p)
    {
        plan->squeezed[row->parts[p].contact] = 1;
    }
    return true;
}

bool m3FindSqueezes(m3World* world, m3ContactPlan* plan)
{
    int32_t pressed = 0;
    for (int32_t i = 0; i < plan->count; ++i)
    {
        pressed += IsPressed(&plan->constraints[i]) ? 1 : 0;
    }
    plan->squeezes = NULL;
    plan->squeezeCount = 0;
    plan->squeezed = NULL;
    if (pressed == 0)
    {
        return true;
    }
    int32_t bodies = world->bodies.bodyPool.maxIndex;
    int32_t most = pressed < m3_squeezeMost ? pressed : m3_squeezeMost;
    plan->squeezes = (m3Squeeze*)m3StackAlloc(&world->scratch, most * (int32_t)sizeof(m3Squeeze));
    plan->squeezed = (uint8_t*)m3StackAlloc(&world->scratch, plan->count);
    int32_t* next = (int32_t*)m3StackAlloc(&world->scratch, plan->count * (int32_t)sizeof(int32_t));
    Load* loads = (Load*)m3StackAlloc(&world->scratch, bodies * (int32_t)sizeof(Load));
    if (plan->squeezes == NULL || plan->squeezed == NULL || next == NULL || loads == NULL)
    {
        return false;
    }
    memset(plan->squeezed, 0, (size_t)plan->count);
    NoteLoads(plan, loads, bodies, next);
    // When they are more than there are rows, every second or third gets one, and so on. If
    // the first ones got them all, a heavy body would tip over the rest.
    int64_t seen = 0;
    for (int32_t i = 0; i < plan->count; ++i)
    {
        const m3ContactConstraint* c = &plan->constraints[i];
        if (!IsPressed(c))
        {
            continue;
        }
        bool turn = (seen + 1) * most / pressed > seen * most / pressed;
        seen += 1;
        bool lightIsB = c->invMassB > c->invMassA;
        if (turn &&
            LandsApart(world, plan, i, loads[lightIsB ? c->bodyA : c->bodyB].ground, next) &&
            AddRow(plan, i, lightIsB, loads[lightIsB ? c->bodyB : c->bodyA].ground, next))
        {
            loads[lightIsB ? c->bodyA : c->bodyB].rows += 1;
        }
    }
    // The rows of one heavy body push at once, so each has to do its part alone. One after
    // the other, the first would stop all of it at one end and tip it over the rest.
    for (int32_t r = 0; r < plan->squeezeCount; ++r)
    {
        m3Squeeze* row = &plan->squeezes[r];
        const m3ContactConstraint* c = &plan->constraints[row->parts[0].contact];
        int32_t rows = loads[c->invMassB > c->invMassA ? c->bodyA : c->bodyB].rows;
        row->give += row->slow * (float)(rows - 1);
    }
    return true;
}
