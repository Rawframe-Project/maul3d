// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The narrow phase over a step's pairs (contact_update.c).

#ifndef MAUL3D_SRC_CONTACT_UPDATE_H
#define MAUL3D_SRC_CONTACT_UPDATE_H

#include "world_internal.h"

// Rebuilds the manifolds of the current pairs in pair order, carrying warm-start impulses forward
// by feature id from the PREVIOUS step's stash (the caller copies keys and manifolds to step
// scratch BEFORE m3UpdatePairs overwrites them; oldKeys are sorted).
m3Result m3UpdateContacts(m3World* world, const uint64_t* oldKeys, const m3Manifold* oldManifolds,
                          int32_t oldCount, float dt);

// The scratch m3UpdateContacts takes, for m3StepScratchBytes.
int64_t m3ContactUpdateScratchBytes(int64_t pairs);

#endif // MAUL3D_SRC_CONTACT_UPDATE_H
