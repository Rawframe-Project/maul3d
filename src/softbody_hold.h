// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The particles of a soft body that are anchored to rigid bodies.

#ifndef MAUL3D_SRC_SOFTBODY_HOLD_H
#define MAUL3D_SRC_SOFTBODY_HOLD_H

#include "softbody_push.h"

enum
{
    m3_noHold = 0xFF
};

// One anchored particle.
typedef struct m3SoftHold
{
    int32_t particle; // of the soft body
    int32_t body;
    m3Vec3 local; // where it sits, in the body's frame
    // Where it is when the substep begins, and from the body's center of mass:
    // every push of the substep acts there. The particle goes a little with each,
    // and pushes that cancel would leave a turn if each had its own arm.
    m3Pos3 place;
    m3Vec3 arm;
    m3Mat3 invInertia; // the body's as the substep begins
    int32_t lead;      // the first hold on the same body
    bool moves;        // pushes move the body in this step
} m3SoftHold;

// A soft body's holds in one substep. What its other particles got through those
// on bodies that move: pull is the sum of mass times way, and twist that of its
// turns about the origin.
typedef struct m3SoftHolds
{
    m3SoftHold at[M3_MAX_SOFTBODY_ANCHORS];
    int32_t count;
    m3Pos3 origin;
    m3Pos3 pull;
    m3Pos3 twist;
    uint8_t of[M3_MAX_SOFTBODY_PARTICLES]; // a particle's hold, or m3_noHold
} m3SoftHolds;

// A row that holds a sum over particles at a value: error is how far it is off,
// grads how it changes with each particle's place. A compliant row gives way to
// what it has been pushed by in this substep, which total holds.
typedef struct m3SoftRow
{
    const int32_t* particles; // of the soft body
    const m3Vec3* grads;
    int32_t count;
    float error;
    float compliance; // over the substep's square
    float* total;     // NULL for a row without compliance
} m3SoftRow;

// The anchors whose bodies are still there. A dead or recycled body releases
// its anchors silently. A particle that two anchors hold follows the last one.
void m3TakeSoftHolds(const m3World* world, int32_t slot, m3SoftHolds* holds);

// Puts the held particles of a row where their bodies are by now, before its
// error is measured.
void m3PlaceHeld(m3World* world, int32_t slot, const m3SoftHolds* holds, const int32_t* particles,
                 int32_t count);

// And all of them.
void m3PlaceAllHeld(m3World* world, int32_t slot, const m3SoftHolds* holds);

// Solves a row with held particles in it. Such a particle moves with its body,
// by the mass and the inertia of that body there: the row is met at once
// whatever the body weighs, and pushes it as hard as it pushes the particles.
void m3SolveHeldRow(m3World* world, const m3SoftStep* step, int32_t slot, m3SoftHolds* holds,
                    const m3SoftRow* row);

#endif // MAUL3D_SRC_SOFTBODY_HOLD_H
