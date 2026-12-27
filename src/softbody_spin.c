// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Under pressure the edges of a soft body pull it together and the pressure
// pushes it apart again, in every substep, and neither can win. Each push alone
// keeps the angular momentum. But the body goes out by another way than it came
// in, and one that goes round a loop of shapes comes back turned, as a falling
// cat does. The step takes the speed from the change of place, so those small
// turns would add up to tens of radians a second. They are taken out again.

#include "softbody_spin.h"

// How a body may turn: about any axis through its pivot, or about one alone.
typedef struct Hinge
{
    m3Pos3 pivot;
    m3Pos3 axis;
    int32_t holds; // of one place each: 0 is free, 1 a pivot, 2 an axis, 3 or more fast
} Hinge;

// What a small turn does to the spin of the free particles, as the rows of a matrix.
typedef struct Turning
{
    m3Pos3 x;
    m3Pos3 y;
    m3Pos3 z;
} Turning;

M3_NODISCARD static bool IsHeld(const m3SoftBodies* soft, int32_t base, const m3SoftHolds* holds,
                                int32_t i)
{
    return soft->softInvMass[base + i] == 0.0f || holds->of[i] != m3_noHold;
}

// Whether a particle is a pivot: one held by a body that a push moves is none.
M3_NODISCARD static bool IsFast(const m3SoftBodies* soft, int32_t base, const m3SoftHolds* holds,
                                int32_t i)
{
    uint8_t hold = holds->of[i];
    return hold == m3_noHold ? soft->softInvMass[base + i] == 0.0f : !holds->at[hold].moves;
}

static m3Pos3 Between(m3Pos3 from, m3Pos3 to)
{
    return (m3Pos3){to.x - from.x, to.y - from.y, to.z - from.z};
}

static m3Pos3 Cross(m3Pos3 a, m3Pos3 b)
{
    return (m3Pos3){a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

static double Dot(m3Pos3 a, m3Pos3 b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

// One more particle that is held at p. On the line of those before it, by a
// thousandth of its distance, it changes nothing.
static void HoldAt(Hinge* hinge, m3Pos3 p)
{
    m3Pos3 arm = Between(hinge->pivot, p);
    double far2 = Dot(arm, arm);
    if (hinge->holds == 0)
    {
        hinge->pivot = p;
        hinge->holds = 1;
    }
    else if (hinge->holds == 1 && far2 > 0.0)
    {
        hinge->axis = arm;
        hinge->holds = 2;
    }
    else if (hinge->holds == 2)
    {
        m3Pos3 off = Cross(hinge->axis, arm);
        bool aside = Dot(off, off) > 1.0e-6 * Dot(hinge->axis, hinge->axis) * far2;
        hinge->holds = aside ? 3 : 2;
    }
}

// The hinge the held particles make, at the places the step leaves them. A body
// that nothing holds turns about the middle of its mass.
static Hinge HingeOf(const m3SoftBodies* soft, int32_t base, int32_t count,
                     const m3SoftHolds* holds)
{
    Hinge hinge = {0};
    double mass = 0.0;
    m3Pos3 sum = {0.0, 0.0, 0.0};
    for (int32_t i = 0; i < count; ++i)
    {
        if (IsFast(soft, base, holds, i))
        {
            HoldAt(&hinge, soft->softPos[base + i]);
        }
        if (IsHeld(soft, base, holds, i))
        {
            continue;
        }
        double m = 1.0 / (double)soft->softInvMass[base + i];
        m3Pos3 p = soft->softPos[base + i];
        mass += m;
        sum = (m3Pos3){sum.x + m * p.x, sum.y + m * p.y, sum.z + m * p.z};
    }
    if (hinge.holds == 0 && mass > 0.0)
    {
        hinge.pivot = (m3Pos3){sum.x / mass, sum.y / mass, sum.z / mass};
    }
    return hinge;
}

// The spin of the free particles about the pivot, by their way in this substep.
static m3Pos3 SpinOf(const m3SoftBodies* soft, int32_t base, int32_t count,
                     const m3SoftHolds* holds, m3Pos3 pivot)
{
    m3Pos3 sum = {0.0, 0.0, 0.0};
    for (int32_t i = 0; i < count; ++i)
    {
        if (!IsHeld(soft, base, holds, i))
        {
            double m = 1.0 / (double)soft->softInvMass[base + i];
            m3Pos3 r = Between(pivot, soft->softPos[base + i]);
            m3Pos3 spin = Cross(r, Between(soft->softPrev[base + i], soft->softPos[base + i]));
            sum = (m3Pos3){sum.x + m * spin.x, sum.y + m * spin.y, sum.z + m * spin.z};
        }
    }
    return sum;
}

// A turn w moves a particle at r, which came from p, to r + w x r, and changes its
// spin by p x (w x r) = w (p . r) - r (p . w): exactly, however far it went. That is
// the inertia only where p is r, so with the inertia a part of the spin is left, in
// every substep to the same side: a block with rigid edges under a pressure of 2.5
// began to turn by itself and flew about at 63 m/s after 20 s.
static Turning TurningOf(const m3SoftBodies* soft, int32_t base, int32_t count,
                         const m3SoftHolds* holds, m3Pos3 pivot, const m3Pos3* from)
{
    Turning t = {0};
    for (int32_t i = 0; i < count; ++i)
    {
        if (IsHeld(soft, base, holds, i))
        {
            continue;
        }
        double m = 1.0 / (double)soft->softInvMass[base + i];
        m3Pos3 r = Between(pivot, soft->softPos[base + i]);
        m3Pos3 p = Between(pivot, from[base + i]);
        t.x.x += m * (p.y * r.y + p.z * r.z);
        t.x.y -= m * r.x * p.y;
        t.x.z -= m * r.x * p.z;
        t.y.x -= m * r.y * p.x;
        t.y.y += m * (p.x * r.x + p.z * r.z);
        t.y.z -= m * r.y * p.z;
        t.z.x -= m * r.z * p.x;
        t.z.y -= m * r.z * p.y;
        t.z.z += m * (p.x * r.x + p.y * r.y);
    }
    return t;
}

// How far a matrix is from having no turn for some spin: its determinant, or what
// it does about the hinge's axis. It is the same however the body lies.
static double FirmnessOf(const Turning* t, const Hinge* hinge)
{
    if (hinge->holds == 2)
    {
        m3Pos3 u = hinge->axis;
        return Dot(u, (m3Pos3){Dot(t->x, u), Dot(t->y, u), Dot(t->z, u)});
    }
    bool upright = t->x.x > 0.0 && t->y.y > 0.0 && t->z.z > 0.0;
    return upright ? Dot(t->x, Cross(t->y, t->z)) : 0.0;
}

// The turn that gives the spin a body lacks, by a matrix of that firmness.
static m3Pos3 TurnFor(const Turning* t, const Hinge* hinge, m3Pos3 lacks, double firmness)
{
    if (hinge->holds == 2)
    {
        double share = Dot(hinge->axis, lacks) / firmness;
        return (m3Pos3){share * hinge->axis.x, share * hinge->axis.y, share * hinge->axis.z};
    }
    m3Pos3 yz = Cross(t->y, t->z);
    m3Pos3 zx = Cross(t->z, t->x);
    m3Pos3 xy = Cross(t->x, t->y);
    m3Pos3 by = {lacks.x / firmness, lacks.y / firmness, lacks.z / firmness};
    return (m3Pos3){yz.x * by.x + zx.x * by.y + xy.x * by.z,
                    yz.y * by.x + zx.y * by.y + xy.y * by.z,
                    yz.z * by.x + zx.z * by.y + xy.z * by.z};
}

// Turns every particle that nothing holds about the pivot by a small turn.
static void TurnFree(m3SoftBodies* soft, int32_t base, int32_t count, const m3SoftHolds* holds,
                     m3Pos3 pivot, m3Pos3 turn)
{
    for (int32_t i = 0; i < count; ++i)
    {
        if (!IsHeld(soft, base, holds, i))
        {
            m3Pos3* p = &soft->softPos[base + i];
            m3Pos3 way = Cross(turn, Between(pivot, *p));
            *p = (m3Pos3){p->x + way.x, p->y + way.y, p->z + way.z};
        }
    }
}

m3Pos3 m3SoftSpinOf(const m3World* world, int32_t slot, const m3SoftHolds* holds)
{
    const m3SoftBodies* soft = &world->softBodies;
    int32_t base = slot * M3_MAX_SOFTBODY_PARTICLES;
    int32_t count = soft->softParticleCount[slot];
    Hinge hinge = HingeOf(soft, base, count, holds);
    return hinge.holds < 3 ? SpinOf(soft, base, count, holds, hinge.pivot)
                           : (m3Pos3){0.0, 0.0, 0.0};
}

void m3KeepSoftSpin(m3World* world, int32_t slot, const m3SoftHolds* holds, m3Pos3 before)
{
    m3SoftBodies* soft = &world->softBodies;
    int32_t base = slot * M3_MAX_SOFTBODY_PARTICLES;
    int32_t count = soft->softParticleCount[slot];
    Hinge hinge = HingeOf(soft, base, count, holds);
    if (hinge.holds >= 3)
    {
        return;
    }
    // A body it hangs on turns it as well, and that turn is its own.
    m3Pos3 aside = Cross(Between(holds->origin, hinge.pivot), holds->pull);
    m3Pos3 due = {before.x + holds->twist.x - aside.x, before.y + holds->twist.y - aside.y,
                  before.z + holds->twist.z - aside.z};
    m3Pos3 lacks = Between(SpinOf(soft, base, count, holds, hinge.pivot), due);
    Turning inertia = TurningOf(soft, base, count, holds, hinge.pivot, soft->softPos);
    double firmness = FirmnessOf(&inertia, &hinge);
    double least = hinge.holds == 2 ? 0.0 : 1.0e-9 * inertia.x.x * inertia.y.y * inertia.z.z;
    if (!(firmness > least))
    {
        return; // crushed to a line, which no turn about it would move
    }
    // The turn is a straight one. After a stray turn of 45 degrees in the substep it
    // leaves the body 1.4 times as large, after one of 80 degrees 5.8 times, and the
    // inertia, which leaves some of the spin, never more than 1.4. So the exact one is
    // for less than about 69 degrees, or 60 about an axis.
    Turning exact = TurningOf(soft, base, count, holds, hinge.pivot, soft->softPrev);
    double firm = FirmnessOf(&exact, &hinge);
    bool isExact = firm > (hinge.holds == 2 ? 0.5 : 0.25) * firmness;
    m3Pos3 turn = TurnFor(isExact ? &exact : &inertia, &hinge, lacks, isExact ? firm : firmness);
    TurnFree(soft, base, count, holds, hinge.pivot, turn);
}
