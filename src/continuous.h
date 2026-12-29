// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Continuous collision for fast bodies.

#ifndef MAUL3D_SRC_CONTINUOUS_H
#define MAUL3D_SRC_CONTINUOUS_H

#include "contact_constraint.h"
#include "distance.h"
#include "fast_bodies.h"
#include "world_internal.h"

// One body on its way over a step, and what it meets there first.
typedef struct m3Sweeper
{
    m3World* world;
    const m3Pos3* com0;
    const m3Quat* rot0;
    const m3ContactPlan* solved; // the contacts the step solved
    int32_t body;
    int32_t shape;
    m3Pos3 base; // the fast body's start: the sweep frame's origin
    m3Sweep sweep;
    m3Sweep shapeSweep;    // the fast shape's own sweep, its local transform composed
    float fraction;        // the earliest impact so far
    int32_t met;           // the body met there, or -1
    int32_t asked;         // the body asked now
    bool bullet;           // it sweeps against bodies that move, too
    bool fast;             // by itself: it is swept against all that is near its way
    const uint8_t* marked; // the marks, if it asks only what left its box or was stopped
    // What takes the body along, or -1, and from when in the step on. Then it is swept
    // against every other body, each over the same part of the step.
    int32_t carrier;
    float from;
    const uint8_t* marks; // then too: no other bullet that flies free is asked
} m3Sweeper;

// The way of a body from where the step found it to where it is now.
m3Sweeper m3MakeSweeper(m3World* world, int32_t body, const m3Pos3* com0, const m3Quat* rot0,
                        const m3ContactPlan* solved);

// Finds what the body meets first and when. It moves nothing.
void m3FindImpact(m3Sweeper* sw);

// Puts the body back to its impact, if it has one.
void m3PutBack(const m3Sweeper* sw);

// Holds a body in front of static ground. Returns whether it had to.
M3_NODISCARD bool m3HoldInFront(m3Sweeper* sw);

// Sweeps the fast bodies but for the bullets. solved holds the contacts the step
// solved, in ascending pair order: a touching pair that is not in it was vetoed,
// and its bodies may pass. marks gets those of fast_bodies.h, one byte for each
// body. Returns whether bullets are awake, which come next (bullets.h).
M3_NODISCARD bool m3SolveContinuousPhase(m3World* world, const m3Pos3* com0, const m3Quat* rot0,
                                         const m3ContactPlan* solved, const uint8_t* soft,
                                         uint8_t* marks, m3BulletHit* hits);

#endif // MAUL3D_SRC_CONTINUOUS_H
