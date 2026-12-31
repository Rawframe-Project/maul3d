// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// What tools/laws.c holds the engine against, worked out without it.

#include "laws.h"

double LawEnergyOf(const m3World* world, m3BodyId body)
{
    m3Vec3 v = m3Body_GetLinearVelocity(world, body);
    m3Vec3 w = m3Body_GetLocalVector(world, body, m3Body_GetAngularVelocity(world, body));
    m3Mat3 inertia = m3Body_GetCentralInertia(world, body);
    const double a[3] = {(double)w.x, (double)w.y, (double)w.z};
    const m3Vec3 columns[3] = {inertia.cx, inertia.cy, inertia.cz};
    double spin = 0.0;
    for (int32_t i = 0; i < 3; ++i)
    {
        spin += a[i] * ((double)columns[i].x * a[0] + (double)columns[i].y * a[1] +
                        (double)columns[i].z * a[2]);
    }
    double speed = LawLength(v);
    return 0.5 * (double)m3Body_GetMass(world, body) * speed * speed + 0.5 * spin;
}

void LawAddTurning(const m3World* world, m3BodyId body, m3Pos3 about, double out[3])
{
    m3Pos3 p = m3Body_GetPosition(world, body); // every body here has its center there
    m3Vec3 v = m3Body_GetLinearVelocity(world, body);
    double m = (double)m3Body_GetMass(world, body);
    const double r[3] = {p.x - about.x, p.y - about.y, p.z - about.z};
    const double u[3] = {m * (double)v.x, m * (double)v.y, m * (double)v.z};
    m3Vec3 w = m3Body_GetLocalVector(world, body, m3Body_GetAngularVelocity(world, body));
    m3Mat3 inertia = m3Body_GetCentralInertia(world, body);
    m3Vec3 own = {inertia.cx.x * w.x + inertia.cy.x * w.y + inertia.cz.x * w.z,
                  inertia.cx.y * w.x + inertia.cy.y * w.y + inertia.cz.y * w.z,
                  inertia.cx.z * w.x + inertia.cy.z * w.y + inertia.cz.z * w.z};
    own = m3Body_GetWorldVector(world, body, own);
    out[0] += (double)own.x + r[1] * u[2] - r[2] * u[1];
    out[1] += (double)own.y + r[2] * u[0] - r[0] * u[2];
    out[2] += (double)own.z + r[0] * u[1] - r[1] * u[0];
}

static void Euler(const double inertia[3], const double w[3], double out[3])
{
    out[0] = (inertia[1] - inertia[2]) * w[1] * w[2] / inertia[0];
    out[1] = (inertia[2] - inertia[0]) * w[2] * w[0] / inertia[1];
    out[2] = (inertia[0] - inertia[1]) * w[0] * w[1] / inertia[2];
}

double LawFirstFlip(const double inertia[3], const double spin[3], int32_t axis, double longest)
{
    double w[3] = {spin[0], spin[1], spin[2]};
    const double h = 1.0e-4;
    for (int32_t n = 1; n * h < longest; ++n)
    {
        // The classic method of the fourth order.
        double k[4][3];
        double at[3] = {w[0], w[1], w[2]};
        for (int32_t part = 0; part < 4; ++part)
        {
            Euler(inertia, at, k[part]);
            double way = part < 2 ? 0.5 * h : h;
            for (int32_t j = 0; j < 3; ++j)
            {
                at[j] = w[j] + way * k[part][j];
            }
        }
        for (int32_t j = 0; j < 3; ++j)
        {
            w[j] += h / 6.0 * (k[0][j] + 2.0 * k[1][j] + 2.0 * k[2][j] + k[3][j]);
        }
        if (w[axis] < 0.0)
        {
            return n * h;
        }
    }
    return longest;
}
