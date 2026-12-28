// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// A body on its way over a step, and what it is swept against.

#ifndef MAUL3D_SRC_SWEEPER_H
#define MAUL3D_SRC_SWEEPER_H

#include "contact_constraint.h"
#include "distance.h"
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
    m3Sweep shapeSweep; // the fast shape's own sweep, its local transform composed
    float fraction;     // the earliest impact so far
    int32_t met;        // the body met there, or -1
    int32_t asked;      // the body asked now
    bool bullet;        // it sweeps against bodies that move, too
    // What takes the body along, or -1, and over which part of that one's way. Then
    // it is swept against every other body, each over the same part of the step.
    int32_t carrier;
    float from;
    float to;
    // For m3HoldOnMoving: it is held in front of ground that moves, and not of static one.
    bool guarded;
    int32_t rests;
    int32_t stopper;
    m3Vec3 stopped;
} m3Sweeper;

// The way of a body from where the step found it to where it is now.
m3Sweeper m3MakeSweeper(m3World* world, int32_t body, const m3Pos3* com0, const m3Quat* rot0,
                        const m3ContactPlan* solved);

// Whether the fast shape sweeps against a shape at all.
M3_NODISCARD bool m3SweepsAgainst(const m3Sweeper* sw, int32_t shape);

// Whether the host vetoed the contact of two shapes in this step.
M3_NODISCARD bool m3IsVetoed(const m3Sweeper* sw, int32_t shapeA, int32_t shapeB);

#endif // MAUL3D_SRC_SWEEPER_H
