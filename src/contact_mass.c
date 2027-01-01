// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
// Copyright (c) 2025 Erin Catto (Box3D)
//
// The masses that the rows of a contact meet.
//
// Altered from Box3D's contact_solver.c.
// Theirs: the masses of the normal, tangent, twist and rolling rows.
// Ours: pairs that are near singular, and the turn with the bodies.
// Their license is in LICENSES/MIT-box3d.txt.

#include "contact_mass.h"

#include "solver_math.h"

#include <float.h>

// The inverse mass a row along dir through the arms meets; zero for a
// row that cannot move.
static inline float RowMass(const m3ContactConstraint* c, m3Vec3 rA, m3Vec3 rB, m3Vec3 dir)
{
    m3Vec3 turnA = m3Cross3(rA, dir);
    m3Vec3 turnB = m3Cross3(rB, dir);
    float k = c->invMassA + c->invMassB + m3Dot3(turnA, m3MulMV3(c->invIA, turnA)) +
              m3Dot3(turnB, m3MulMV3(c->invIB, turnB));
    return k > 0.0f ? 1.0f / k : 0.0f;
}

// The inverse of the tangent pair's symmetric 2x2 mass matrix. The direct
// inverse stands whenever the determinant is a normal float, so every
// ordinary pair keeps its bits; otherwise, a zero determinant included,
// the pair is inverted at the scale of its larger diagonal. A singular
// pair, or one that is not finite even at that scale, gets zero: no
// tangent rows.
static void InvertPair(float k11, float k22, float k12, m3ContactConstraint* c)
{
    float det = k11 * k22 - k12 * k12;
    if (det >= FLT_MIN && det <= FLT_MAX)
    {
        float inv = 1.0f / det;
        c->frictionK11 = k22 * inv;
        c->frictionK22 = k11 * inv;
        c->frictionK12 = -k12 * inv;
        return;
    }
    float r[3] = {0.0f, 0.0f, 0.0f};
    if (!(det < 0.0f))
    {
        (void)m3InvertPairAtScale(k11, k22, k12, m3MaxF(k11, k22), r);
    }
    c->frictionK11 = r[0];
    c->frictionK22 = r[1];
    c->frictionK12 = r[2];
}

void m3ContactMasses(m3ContactConstraint* c)
{
    for (int32_t k = 0; k < c->pointCount; ++k)
    {
        m3ConstraintPoint* cp = &c->points[k];
        cp->normalMass = RowMass(c, cp->rA, cp->rB, c->normal);
    }
    c->pressMass = c->lands ? RowMass(c, c->originA, c->originB, c->normal) : 0.0f;
    m3Vec3 a1 = m3Cross3(c->originA, c->t1);
    m3Vec3 a2 = m3Cross3(c->originA, c->t2);
    m3Vec3 b1 = m3Cross3(c->originB, c->t1);
    m3Vec3 b2 = m3Cross3(c->originB, c->t2);
    float k11 = c->invMassA + c->invMassB + m3Dot3(a1, m3MulMV3(c->invIA, a1)) +
                m3Dot3(b1, m3MulMV3(c->invIB, b1));
    float k22 = c->invMassA + c->invMassB + m3Dot3(a2, m3MulMV3(c->invIA, a2)) +
                m3Dot3(b2, m3MulMV3(c->invIB, b2));
    float k12 = m3Dot3(a1, m3MulMV3(c->invIA, a2)) + m3Dot3(b1, m3MulMV3(c->invIB, b2));
    InvertPair(k11, k22, k12, c);

    m3Vec3 spin = m3Add3(m3MulMV3(c->invIA, c->normal), m3MulMV3(c->invIB, c->normal));
    float twistK = m3Dot3(c->normal, spin);
    c->twistMass = twistK > 0.0f ? 1.0f / twistK : 0.0f;
    if (c->rollingResistance > 0.0f)
    {
        c->rollingK.cx = m3Add3(c->invIA.cx, c->invIB.cx);
        c->rollingK.cy = m3Add3(c->invIA.cy, c->invIB.cy);
        c->rollingK.cz = m3Add3(c->invIA.cz, c->invIB.cz);
    }
}

void m3TurnContact(const m3World* world, m3ContactConstraint* c)
{
    // A side that the contact holds still keeps an inertia of zero.
    c->invIA = c->invMassA > 0.0f ? m3WorldInvInertia(world, c->bodyA) : c->invIA;
    c->invIB = c->invMassB > 0.0f ? m3WorldInvInertia(world, c->bodyB) : c->invIB;
    m3ContactMasses(c);
}
