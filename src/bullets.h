// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The sweeps of the bullets, which also meet bodies that move.

#ifndef MAUL3D_SRC_BULLETS_H
#define MAUL3D_SRC_BULLETS_H

#include "continuous.h"

// Sweeps the bullets that fly free, once every other body is where it ends. marks are those of
// the sweeps before (continuous.h), and hits is scratch with room for every body.
void m3SweepBullets(m3World* world, const m3Pos3* com0, const m3Quat* rot0,
                    const m3ContactPlan* solved, uint8_t* marks, const m3BulletHit* hits);

#endif // MAUL3D_SRC_BULLETS_H
