// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Soft bodies: internal declarations.

#ifndef MAUL3D_SRC_SOFTBODY_H
#define MAUL3D_SRC_SOFTBODY_H

#include "softbody_hold.h"
#include "world_internal.h"

int32_t m3SoftBodySlot(const m3World* world, m3SoftBodyId softId);

int32_t m3CreateSoftBodyInternal(m3World* world, const m3SoftBodyDef* def);

int32_t m3CreateTetSoftBodyInternal(m3World* world, const m3SoftBodyDef* def, const m3Vec3* points,
                                    int32_t pointCount, const uint16_t* tets, int32_t tetCount);

void m3DestroySoftBodyInternal(m3World* world, int32_t slot);

void m3SoftBodyPinInternal(m3World* world, int32_t slot, int32_t particle);

// The soft bodies' part of a substep, after the bodies have moved in it.
void m3SoftBodySubstep(m3World* world, const m3SoftStep* step);

// After the last one, with every body where the step leaves it: the anchored
// particles go there too, and the bodies that were touched are awake.
void m3FinishSoftBodies(m3World* world, const uint8_t* marks);

// The particles against the shapes of the world (softbody_contact.c).
void m3SoftCollideWorld(m3World* world, const m3SoftStep* step, const m3SoftHolds* holds,
                        int32_t slot);

// Once more for all that have met in this substep.
void m3SoftMeetAgain(m3World* world, const m3SoftStep* step);

// The substep's lattice-to-lattice work (softbody_pairs.c): particle
// contacts between different soft bodies, then the soft-to-soft pins.
void m3SoftSoftContacts(m3World* world, const m3SoftStep* step);

// One such contact again, of two particles of the world.
void m3SoftPairAgain(m3World* world, const m3SoftStep* step, int32_t ka, int32_t kb);

void m3SoftSoftAnchors(m3World* world, const m3SoftStep* step);

void m3SoftBodyAnchorInternal(m3World* world, int32_t slot, int32_t particle, int32_t body);

void m3SoftBodyAnchorSoftInternal(m3World* world, int32_t slotA, int32_t particleA, int32_t slotB,
                                  int32_t particleB);

#endif // MAUL3D_SRC_SOFTBODY_H
