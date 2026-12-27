// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
// Copyright (c) 2025 Erin Catto (Box3D)
//
// Joint rows. Every joint is a list of scalar rows, each a linear
// function J of the two bodies' velocities that the solver drives
// toward a target:
//   J v = linA . vA + angA . wA + linB . vB + angB . wB.
// An impulse lambda on a row changes the velocities by M^-1 J^T lambda.
// The kinds build their rows from the current pose every pass; this
// module solves them alone, as coupled pairs, and as the two 3x3 blocks
// that pin a point and lock a rotation.
//
// Altered from Box3D's joint files.
// Theirs: the four ways a row is driven: rigid, held, a spring and a limit.
// Ours: the row as a type, and the blocks.
// Their license is in LICENSES/MIT-box3d.txt.

#ifndef MAUL3D_SRC_JOINT_ROW_H
#define MAUL3D_SRC_JOINT_ROW_H

#include "solver_math.h"

// The two bodies of a joint as one pass sees them.
typedef struct m3JointBodies
{
    m3Vec3 vA;
    m3Vec3 wA;
    m3Vec3 vB;
    m3Vec3 wB;
    float mA;
    float mB;
    m3Mat3 iA; // world inverse inertia
    m3Mat3 iB;
} m3JointBodies;

typedef struct m3JointRow
{
    m3Vec3 linA;
    m3Vec3 angA;
    m3Vec3 linB;
    m3Vec3 angB;
} m3JointRow;

// How a row is driven in one pass. The impulse added is
//   -mass (scale J v + bias) - leak accumulated.
typedef struct m3RowDrive
{
    float bias;
    float scale;
    float leak;
} m3RowDrive;

// No bound on an accumulated impulse.
#define M3_ROW_FREE 3.0e38f

// A safety bound, like the solver's speed caps: no accumulated impulse
// may change its row's speed by more than this. Rows that contradict
// each other (two joints that cannot both hold) fight through the
// softness leak and grow their impulses without limit; this holds them
// finite instead of letting them overflow into a NaN. Ordinary scenes
// never come near it.
#define M3_ROW_SPEED_BOUND 1.0e8f

// B's point minus A's point moving along u, where u is fixed in the world
// (leverA = A's arm) or turns with A (leverA = A's arm plus the gap).
m3JointRow m3LineRow(m3Vec3 leverA, m3Vec3 armB, m3Vec3 u);

// B's spin minus A's about axis.
m3JointRow m3TurnRow(m3Vec3 axis);

m3JointRow m3ScaleRow(m3JointRow row, float s);

float m3RowSpeed(const m3JointRow* row, const m3JointBodies* b);

// The row's effective mass, zero when the row cannot move.
float m3RowMass(const m3JointRow* row, const m3JointBodies* b);

void m3PushRow(const m3JointRow* row, m3JointBodies* b, float impulse);

// Solves one row with its accumulated impulse held in [lo, hi] and
// within M3_ROW_SPEED_BOUND. Returns the impulse applied. The second form
// takes the row's mass, for one that is solved more than once at its pose.
float m3SolveRowOfMass(const m3JointRow* row, float mass, m3JointBodies* b, m3RowDrive drive,
                       float* accumulated, float lo, float hi);
float m3SolveRow(const m3JointRow* row, m3JointBodies* b, m3RowDrive drive, float* accumulated,
                 float lo, float hi);

// Solves two coupled rows, both driven with the same scale and leak and
// each with its own bias. A singular pair falls back to the rows one at
// a time.
void m3SolveRowPair(const m3JointRow rows[2], m3JointBodies* b, const float bias[2],
                    m3RowDrive drive, float* first, float* second);

// The most rows m3SolveRowBlock takes.
#define M3_BLOCK_ROWS 6

// Rows of one block with what follows from them and the bodies' masses alone:
// the responses M^-1 J^T and the factors L and D of their couplings.
typedef struct m3RowBlock
{
    int32_t count;
    bool solid; // factored; else the rows are solved one at a time
    bool linear[M3_BLOCK_ROWS];
    float diagonal[M3_BLOCK_ROWS]; // of the couplings
    double pivots[M3_BLOCK_ROWS];
    double lower[M3_BLOCK_ROWS][M3_BLOCK_ROWS];
    m3JointRow rows[M3_BLOCK_ROWS];
    m3JointRow response[M3_BLOCK_ROWS];
} m3RowBlock;

// Factors a block whose rows and count are set.
void m3FactorRowBlock(m3RowBlock* block, const m3JointBodies* b);

// One solve of a factored block, as m3SolveRowBlock does it.
void m3SolveFactoredBlock(const m3RowBlock* block, m3JointBodies* b, const float* bias,
                          m3RowDrive drive, float* const* accumulated);

// Solves up to M3_BLOCK_ROWS coupled rows as one block, all driven with
// the same scale and leak and each with its own bias, each accumulated
// impulse held within M3_ROW_SPEED_BOUND. The couplings are factored in
// double. A singular block falls back to the rows one at a time.
void m3SolveRowBlock(const m3JointRow* rows, int32_t count, m3JointBodies* b, const float* bias,
                     m3RowDrive drive, float* const* accumulated);

// The three rows that pin B's anchor to A's, solved as one block, with
// the accumulated impulse held within a ball of radius budget.
// The first form makes the block's inverse mass k, which the second takes.
m3Mat3 m3PointBlockOf(m3Vec3 armA, m3Vec3 armB, const m3JointBodies* b);
void m3SolvePointBlockOf(const m3Mat3* k, m3Vec3 armA, m3Vec3 armB, m3JointBodies* b, m3Vec3 bias,
                         m3RowDrive drive, m3Vec3* accumulated, float budget);
void m3SolvePointBlock(m3Vec3 armA, m3Vec3 armB, m3JointBodies* b, m3Vec3 bias, m3RowDrive drive,
                       m3Vec3* accumulated, float budget);
void m3PushPoint(m3Vec3 armA, m3Vec3 armB, m3JointBodies* b, m3Vec3 impulse);

// The three rows that lock B's rotation to A's, solved as one block,
// with the accumulated impulse held within a ball of radius budget.
void m3SolveTurnBlock(m3JointBodies* b, m3Vec3 bias, m3RowDrive drive, m3Vec3* accumulated,
                      float budget);
void m3PushTurn(m3JointBodies* b, m3Vec3 impulse);

// Drives. A rigid row meets bias exactly; a held row pulls its error C
// out through the softness while biased and is rigid while relaxing; a
// spring pulls in every pass; a limit is speculative while open
// (C > 0), held while violated.
m3RowDrive m3RigidDrive(float bias);
m3RowDrive m3SpringDrive(m3Softness soft, float C);
m3RowDrive m3HeldDrive(m3Softness soft, float C, bool biased);
m3RowDrive m3LimitDrive(m3Softness soft, float C, float invH, bool biased);

#endif // MAUL3D_SRC_JOINT_ROW_H
