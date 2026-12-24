// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Contacts of bodies that are still apart, asked for where they will meet.

#ifndef MAUL3D_SRC_CONTACT_AHEAD_H
#define MAUL3D_SRC_CONTACT_AHEAD_H

#include "contact_constraint.h"
#include "world_internal.h"

// Follows the pairs of the step's list that have a contact with an edge or a
// corner, still apart, that would push within dt, solved in substeps of h, and
// gives them the contacts they will meet and those they end beside. A pair can
// end with more contacts or with fewer: the world's table and the list, which
// needs room for a full table, are written anew. Returns the list's new
// length, or -1 on a short scratch. Of the constraints only manifoldIndex and
// aside are read and written.
int32_t m3LookAhead(m3World* world, m3ContactConstraint* constraints, int32_t count, float dt,
                    float h);

#endif
