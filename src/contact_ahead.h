// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Contacts of bodies that are still apart, asked for where they will meet.

#ifndef MAUL3D_SRC_CONTACT_AHEAD_H
#define MAUL3D_SRC_CONTACT_AHEAD_H

#include "contact_constraint.h"
#include "world_internal.h"

// Gives the contacts of the step's list that are not aside, are with an edge or a corner,
// are still apart, and would
// push within dt, solved in substeps of h, the direction in which the two will
// meet. Those whose shapes pass each other are set aside. Of the constraints
// only manifoldIndex and aside are read, and aside written.
void m3LookAhead(m3World* world, m3ContactConstraint* constraints, int32_t count, float dt,
                 float h);

#endif
