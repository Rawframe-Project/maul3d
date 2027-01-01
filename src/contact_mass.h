// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The masses that the rows of a contact meet, and how they turn with the
// bodies in the course of a step.

#ifndef MAUL3D_SRC_CONTACT_MASS_H
#define MAUL3D_SRC_CONTACT_MASS_H

#include "contact_constraint.h"
#include "world_internal.h"

// Works out the masses of all rows from the contact's arms, axes and inverse
// inertias.
void m3ContactMasses(m3ContactConstraint* c);

// Takes the bodies' inverse inertias at the poses they have now, and the
// masses with them. An impulse that goes through an inertia of another pose
// changes an angular momentum it does not act on: a needle that tumbles over
// ice lost a third of its turn about the vertical.
void m3TurnContact(const m3World* world, m3ContactConstraint* c);

#endif
