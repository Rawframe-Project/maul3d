// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// What a new test of a contact takes over from the one before (contact_push.c).

#ifndef MAUL3D_SRC_CONTACT_PUSH_H
#define MAUL3D_SRC_CONTACT_PUSH_H

#include "world_internal.h"

// Gives the pushes of a manifold's points to those of the one that takes its place. Their sum
// stays, and where the new points lie around an old one its moment does too.
void m3HandOverPushes(m3Manifold* now, const m3Manifold* was);

#endif // MAUL3D_SRC_CONTACT_PUSH_H
