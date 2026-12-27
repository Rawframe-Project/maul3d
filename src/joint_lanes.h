// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
// Copyright (c) 2025 Erin Catto (Box3D)
//
// Eight ball joints or eight hinges solved at once, with the bits that
// joint_spherical.c and joint_revolute.c give them one by one. The eight share
// no dynamic body, and have the same kind and the same flags.
//
// Altered from Box3D's joint files.
// Theirs: what a joint holds, as in joint_solver.h here.
// Ours: the lanes.
// Their license is in LICENSES/MIT-box3d.txt.

#ifndef MAUL3D_SRC_JOINT_LANES_H
#define MAUL3D_SRC_JOINT_LANES_H

#include "joint_solver.h"
#include "lanes.h"

// What the passes at one pose share, as m3JointKept.
typedef struct m3JointLanesKept
{
    float armA[3][M3_LANES];
    float armB[3][M3_LANES];
    float gap[3][M3_LANES];
    // The rows of drives and limits: the axis B turns about against A.
    float axes[2][3][M3_LANES];
    float values[2][M3_LANES];
    float masses[2][M3_LANES];
    union
    {
        struct
        {
            float point[3][3][M3_LANES]; // the point block's inverse mass
            float most[M3_LANES];        // that its impulse may reach
        } ball;
        struct
        {
            float tilt[2][M3_LANES];     // how far the axes stand apart
            float turns[2][3][M3_LANES]; // the axes of the two rows against it
            float responseA[5][3][M3_LANES];
            float responseB[5][3][M3_LANES];
            float most[5][M3_LANES]; // that each impulse may reach
            double pivots[5][M3_LANES];
            double lower[10][M3_LANES]; // below the diagonal, row by row
        } hinge;
    };
} m3JointLanesKept;

typedef struct m3JointLanes
{
    int32_t at[M3_LANES]; // places in the step's list
    int32_t bodyA[M3_LANES];
    int32_t bodyB[M3_LANES];
    uint8_t type;
    uint8_t flags;
    bool stands;    // kept is made, and the bodies have not moved since
    uint32_t alone; // lanes that need the one by one form at this pose
    m3Softness softness;
    float rA[3][M3_LANES];
    float rB[3][M3_LANES];
    float deltaCenter[3][M3_LANES];
    float invMassA[M3_LANES];
    float invMassB[M3_LANES];
    float invIA[3][3][M3_LANES];
    float invIB[3][3][M3_LANES];
    float frameQA[4][M3_LANES];
    float frameQB[4][M3_LANES];
    float lowerLimit[M3_LANES];
    float upperLimit[M3_LANES];
    float coneAngle[M3_LANES];
    float drive[M3_LANES]; // hinge: what a drive that is off had stored
    float impulse[3][M3_LANES];
    float perpImpulse[2][M3_LANES];
    float limitImpulse[3][M3_LANES];
    m3JointLanesKept kept;
} m3JointLanes;

// Whether joints like c have a form of eight.
M3_NODISCARD bool m3JointHasLanes(const m3JointConstraint* c);

// Fills the lanes from the eight joints at the places in at.
void m3PackJointLanes(m3JointLanes* lanes, const m3JointConstraint* joints, const int32_t* at);

void m3WarmStartJointLanes(m3World* world, m3JointConstraint* joints, m3JointLanes* lanes,
                           const m3Vec3* deltaPos, const m3Quat* deltaRot);
void m3SolveJointLanes(m3World* world, m3JointConstraint* joints, m3JointLanes* lanes,
                       const m3Vec3* deltaPos, const m3Quat* deltaRot, const m3JointPass* pass);

// Writes the lanes' impulses back to their joints.
void m3UnpackJointLanes(const m3JointLanes* lanes, m3JointConstraint* joints);

#endif // MAUL3D_SRC_JOINT_LANES_H
