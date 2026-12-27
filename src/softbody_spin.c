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

// How often the turn back is reckoned. One small turn leaves an error of the second
// order, and it has the same sign in every substep: a block with rigid edges under
// a pressure of 2.5 began to turn by itself and flew about at 63 m/s after 20 s.
// Each round squares what is left.
enum
{
    SPIN_ROUNDS = 3
};

// How a body may turn: about any axis through its pivot, or about one alone.
typedef struct Hinge
{
    m3Pos3 pivot;
    m3Pos3 axis;
    int32_t holds; // of one place each: 0 is free, 1 a pivot, 2 an axis, 3 or more fast
} Hinge;

// The free particles about the hinge's pivot: their inertia and their spin.
typedef struct Moments
{
    m3Pos3 spin;
    double xx, yy, zz, xy, xz, yz;
} Moments;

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

static Moments MomentsOf(const m3SoftBodies* soft, int32_t base, int32_t count,
                         const m3SoftHolds* holds, m3Pos3 pivot)
{
    Moments s = {0};
    for (int32_t i = 0; i < count; ++i)
    {
        if (IsHeld(soft, base, holds, i))
        {
            continue;
        }
        double m = 1.0 / (double)soft->softInvMass[base + i];
        m3Pos3 r = Between(pivot, soft->softPos[base + i]);
        m3Pos3 spin = Cross(r, Between(soft->softPrev[base + i], soft->softPos[base + i]));
        s.spin.x += m * spin.x;
        s.spin.y += m * spin.y;
        s.spin.z += m * spin.z;
        s.xx += m * (r.y * r.y + r.z * r.z);
        s.yy += m * (r.x * r.x + r.z * r.z);
        s.zz += m * (r.x * r.x + r.y * r.y);
        s.xy -= m * r.x * r.y;
        s.xz -= m * r.x * r.z;
        s.yz -= m * r.y * r.z;
    }
    return s;
}

// The small turn that gives a body with these moments the spin it lacks. None
// for one crushed to a line, which no turn about it would move.
static m3Pos3 TurnFor(const Moments* s, const Hinge* hinge, m3Pos3 lacks)
{
    if (hinge->holds == 2)
    {
        m3Pos3 u = hinge->axis;
        m3Pos3 along = {s->xx * u.x + s->xy * u.y + s->xz * u.z,
                        s->xy * u.x + s->yy * u.y + s->yz * u.z,
                        s->xz * u.x + s->yz * u.y + s->zz * u.z};
        double about = Dot(u, along);
        double share = about > 0.0 ? Dot(u, lacks) / about : 0.0;
        return (m3Pos3){share * u.x, share * u.y, share * u.z};
    }
    m3Pos3 x = {s->xx, s->xy, s->xz};
    m3Pos3 y = {s->xy, s->yy, s->yz};
    m3Pos3 z = {s->xz, s->yz, s->zz};
    m3Pos3 yz = Cross(y, z);
    m3Pos3 zx = Cross(z, x);
    m3Pos3 xy = Cross(x, y);
    double det = Dot(x, yz);
    if (!(det > 1.0e-9 * s->xx * s->yy * s->zz))
    {
        return (m3Pos3){0.0, 0.0, 0.0};
    }
    return (m3Pos3){Dot(yz, lacks) / det, Dot(zx, lacks) / det, Dot(xy, lacks) / det};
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
    return hinge.holds < 3 ? MomentsOf(soft, base, count, holds, hinge.pivot).spin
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
    for (int32_t round = 0; round < SPIN_ROUNDS; ++round)
    {
        Moments s = MomentsOf(soft, base, count, holds, hinge.pivot);
        TurnFree(soft, base, count, holds, hinge.pivot, TurnFor(&s, &hinge, Between(s.spin, due)));
    }
}
