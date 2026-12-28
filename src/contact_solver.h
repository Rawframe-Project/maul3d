// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Contact constraints: one per touching manifold that can move. Each has
// a normal row per point, and at the manifold's center one friction row
// pair, a twist row about the normal and a rolling row. Built by
// contact_prepare.c, solved by graph color in contact_solver.c.

#ifndef MAUL3D_SRC_CONTACT_SOLVER_H
#define MAUL3D_SRC_CONTACT_SOLVER_H

#include "contact_constraint.h"
#include "parallel.h"
#include "solver_math.h"
#include "world_internal.h"

// The constraints of the pairs the step solves, in pair order; their number,
// or -1 on a scratch stall. Behind them, up to listed, stand the pairs set
// aside, at level seams (contact_seams.h) or as their shapes pass each other
// within the step dt (contact_ahead.h), of which only manifoldIndex is
// written. inertia holds each moving body's inverse inertia in the world.
int32_t m3PrepareContacts(m3World* world, m3ContactConstraint* constraints, const m3Mat3* inertia,
                          float h, float dt, int32_t* listed);

// Colors the prepared constraints. Returns false on a scratch stall.
M3_NODISCARD bool m3ColorContacts(m3World* world, m3ContactPlan* plan);

// Runs the rows through light bodies one after the other (squeeze.h), soft as the solve
// stage or hard as the relax stage. Before the contacts of that stage.
void m3RunSqueezes(m3World* world, const m3ContactPlan* plan, bool soft);

void m3RunContactStage(m3World* world, const m3ContactPlan* plan, m3ContactStage stage);

// One color of a warm start, solve or relax stage, as a stage of a staged
// run (src/parallel.h). The colors run in order; a color's constraints
// share no moving body, so its blocks may run on any thread. The overflow
// color, and a color too small to be worth splitting, is one block.
typedef struct m3ContactColorTask
{
    m3World* world;
    const m3ContactPlan* plan;
    int32_t color; // 0 .. M3_GRAPH_COLORS, the last the overflow
    m3ContactStage stage;
} m3ContactColorTask;

// The eight contacts of a color that begin at a place in the lists by color, or the
// one of the overflow there.
void m3RunContactGroup(m3World* world, const m3ContactPlan* plan, int32_t first,
                       m3ContactStage stage);

// What a contact pushes by.
typedef struct m3ContactPush
{
    float normal[M3_MANIFOLD_MAX_POINTS];
    float friction1;
    float friction2;
    float twist;
    m3Vec3 rolling;
} m3ContactPush;

// Reads what the contacts of such a group push by, or sets it. How many it has: eight
// at most.
int32_t m3ReadContactGroup(const m3ContactPlan* plan, int32_t first, m3ContactPush* out);
int32_t m3SetContactGroup(const m3ContactPlan* plan, int32_t first, const m3ContactPush* pushes);

void m3DescribeContactColor(m3ContactColorTask* task, m3Stage* out);

#endif // MAUL3D_SRC_CONTACT_SOLVER_H
