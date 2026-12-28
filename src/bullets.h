// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The sweeps of the bullets, which also meet bodies that move.

#ifndef MAUL3D_SRC_BULLETS_H
#define MAUL3D_SRC_BULLETS_H

#include "contact_constraint.h"
#include "world_internal.h"

// What the bullets' sweeps note of a body.
typedef struct m3BulletHit
{
    int32_t met;    // by a bullet, or -1
    float fraction; // when it met it
    float part;     // of the step that it would go on with what it met
    bool tied;      // the bullet, by a joint or an anchor
    bool free;      // it is, and its own way does not go into what it met
    bool goes;      // it does go on
    bool alone;     // what it met goes all of its way, whatever stops the bullet
    float into;     // how far its way on goes into a contact
    m3Vec3 way;     // on from the impact, of a bullet that has contacts
    float place;    // of any other body: how far along its way the bullets let it get
} m3BulletHit;

// Sweeps the bullets, once every other body is where it ends. marks are those of
// the sweeps before (continuous.h), and hits is scratch with room for every body.
void m3SweepBullets(m3World* world, const m3Pos3* com0, const m3Quat* rot0,
                    const m3ContactPlan* solved, uint8_t* marks, m3BulletHit* hits);

#endif // MAUL3D_SRC_BULLETS_H
