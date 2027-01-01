// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
// Copyright (c) 2025 Erin Catto (Box3D)
//
// The contact constraint data the solver builds and the lane kernel runs
// on: points, constraints, the graph coloring and a step's plan.
//
// Altered from Box3D's contact_solver.h.
// Theirs: what a constraint and its points hold.
// Ours: the blocks, the plan and the coloring.
// Their license is in LICENSES/MIT-box3d.txt.

#ifndef MAUL3D_SRC_CONTACT_CONSTRAINT_H
#define MAUL3D_SRC_CONTACT_CONSTRAINT_H

#include "solver_math.h"
#include "world_internal.h"

// Constraints in one graph color share no awake dynamic body, so a color
// may solve in any split without moving a bit. Colors are assigned
// greedily in canonical constraint order; what does not fit the palette
// lands in the overflow, solved serially.
#define M3_GRAPH_COLORS 16

typedef struct m3ConstraintPoint
{
    m3Vec3 rA; // anchors from each center of mass, fixed at prepare
    m3Vec3 rB;
    float baseSeparation; // separation minus the anchors' normal gap at prepare
    float normalMass;
    float leverArm;         // distance from the manifold center: the twist budget arm
    float relativeVelocity; // normal speed at prepare, negative when closing
    float normalImpulse;
    // Summed over every pass of the step: a zero means the point never
    // pushed, and restitution skips it. The friction budgets use the
    // current pass's impulses instead; a sum across passes would inflate
    // the cone several times over.
    float totalNormalImpulse;
} m3ConstraintPoint;

typedef struct m3ContactConstraint
{
    int32_t bodyA;
    int32_t bodyB;
    int32_t manifoldIndex;
    int32_t pointCount;
    bool aside;   // listed, and not solved in this step
    bool ownFace; // set aside for a face of its own ground only, not of another
    bool lands;   // several points that did not push in the last step close in
    bool turns;   // a body turns so far in the step that its inertia is taken anew
    m3Vec3 normal;
    m3Vec3 t1;
    m3Vec3 t2;
    // Friction acts at the mean of the anchors, not per point: friction
    // at each corner of a box gives gravity a false pitching lever.
    m3Vec3 originA;
    m3Vec3 originB;
    float radiusA; // of a ball or a capsule, else zero
    float radiusB;
    float frictionK11; // inverse of the 2x2 tangent mass, symmetric
    float frictionK12;
    float frictionK22;
    float frictionImpulse1;
    float frictionImpulse2;
    float twistMass;
    float pressMass; // of the row its points share while it lands, else zero
    float share;     // one part in the number of its points
    float twistImpulse;
    float tangentVelocity1; // conveyor target along t1 and t2
    float tangentVelocity2;
    float friction;
    float restitution;
    float invMassA;
    float invMassB;
    m3Mat3 invIA; // world inverse inertia, as the step begins or as it turns
    m3Mat3 invIB;
    m3Softness softness;
    float rollingResistance; // mixed by maximum, scaled by the pair's extent
    m3Vec3 rollingImpulse;
    m3Mat3 rollingK; // iA + iB
    m3ConstraintPoint points[M3_MANIFOLD_MAX_POINTS];
} m3ContactConstraint;

typedef struct m3SolverColoring
{
    uint8_t* colors; // per constraint
    int32_t* lists;  // constraint indices grouped by color
    int32_t starts[M3_GRAPH_COLORS + 2];
} m3SolverColoring;

struct m3ContactBlock;

// A step's contact work. The colored constraints also sit in lane
// blocks (contact_kernel.h), which carry their impulses through the
// substeps; without scratch for them every row runs scalar, with the
// same result.
typedef struct m3ContactPlan
{
    m3ContactConstraint* constraints;
    int32_t count;
    int32_t listed; // behind count, up to here: pairs set aside, at level seams or passing
    m3SolverColoring coloring;
    struct m3ContactBlock* blocks;            // NULL: scalar rows only
    int32_t blockStarts[M3_GRAPH_COLORS + 1]; // per color, then the end
    const m3Vec3* deltaPos; // how far each body moved and turned since the step began
    const m3Quat* deltaRot;
    float invH;
} m3ContactPlan;

typedef enum m3ContactStage
{
    m3_contactWarmStart,
    m3_contactSolve,       // normal rows push overlap out, nothing else
    m3_contactRelax,       // rigid normal rows, then twist, rolling and friction
    m3_contactRestitution, // bounce, once per step, canonical order
    m3_contactStore,       // impulses back to the manifolds, hit events
} m3ContactStage;

#endif
