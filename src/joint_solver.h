// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The joint solver: the per-step constraint every joint gets, the pose
// its rows are built from, and the kind table (one joint_<kind>.c per
// type).

#ifndef MAUL3D_SRC_JOINT_SOLVER_H
#define MAUL3D_SRC_JOINT_SOLVER_H

#include "joint_row.h"
#include "solver_math.h"
#include "world_internal.h"

// Joint flags (world->joints.jointFlags). The cone bit is the wheel's steer bit.
#define M3_JOINT_LIMIT  1u // limits enabled
#define M3_JOINT_MOTOR  2u // motor enabled
#define M3_JOINT_CONE   4u // spherical: swing cone enabled; its twist range is the limit
#define M3_JOINT_STEER  4u // wheel: steering drive enabled
#define M3_JOINT_SPRING 8u // drive spring enabled

// The joint where the substep has taken it.
typedef struct m3JointPose
{
    m3Vec3 armA; // arms turned by each body's rotation since the step began
    m3Vec3 armB;
    m3Vec3 gap;   // anchor B minus anchor A
    m3Vec3 moveA; // how far each center of mass moved since the step began
    m3Vec3 moveB;
    m3Quat turnA; // each body's rotation since the step began
    m3Quat turnB;
} m3JointPose;

// The joint frames now and B's frame relative to A's, taken in the
// hemisphere where its scalar part is not negative.
typedef struct m3JointFrames
{
    m3Quat a;
    m3Quat b;
    m3Quat rel;
} m3JointFrames;

// What the passes of one pose share. A substep's last pass and the next one's
// first two find the bodies where the positions left them, so the pose, and
// what a kind works out from it (its keep), is made once for the three.
typedef struct m3JointKept
{
    bool stands; // made, and the bodies have not moved since
    m3JointPose pose;
    m3JointFrames frames;
    m3JointRow rows[2]; // of drives and limits, solved alone, with
    float values[2];    // the angle or travel along each
    float masses[2];    // and its mass
    m3Mat3 point;       // ball: the point block's inverse mass
    m3RowBlock block;   // the others: what is solved as one
} m3JointKept;

// A joint as the solver sees it for one step. The accumulated impulses
// live in the five stored slots, loaded and stored whole; what each slot
// component means is the kind's (see each joint_<kind>.c), and the
// reaction readback in joint_params.c reads the same map.
typedef struct m3JointConstraint
{
    int32_t joint; // world joint slot
    uint8_t type;
    uint8_t flags; // M3_JOINT_*
    int32_t bodyA;
    int32_t bodyB;
    m3Vec3 rA; // anchors from the centers of mass, world-rotated at prepare
    m3Vec3 rB;
    m3Vec3 deltaCenter; // center B minus center A at prepare
    float invMassA;
    float invMassB;
    m3Mat3 invIA; // world inverse inertia, fixed at prepare
    m3Mat3 invIB;
    m3Quat frameQA; // joint frames in the world at prepare
    m3Quat frameQB;
    m3Softness softness;   // the constraint rows
    m3Softness springSoft; // the drive spring
    m3Softness steerSoft;  // wheel: the steering drive
    float motorSpeed;
    float maxMotorEffort;
    float lowerLimit;
    float upperLimit;
    float coneAngle;
    float target;   // drive target (angle or translation); gear: the phase drift
    m3Quat targetQ; // rotation drive target
    m3Vec3 offset;  // motor: B's target position in A's frame
    m3Vec3 axis;    // distance: the prepare direction, kept for anchors that meet
    m3Vec3 ropeA;   // pulley: each anchor minus its ground point at prepare
    m3Vec3 ropeB;
    float ratio;      // gear, pulley
    float restLength; // distance, pulley
    float steerTarget;
    float steerBudget;  // 0 = unbudgeted
    uint16_t genModes;  // generic: packed axis modes and the motor axis
    uint8_t genSprings; // generic: the drive springs on, bits 0..5 by axis
    m3Softness genSpringSoft[6];
    float genTarget[6];
    uint8_t genSoftLimits; // generic: the soft limits, bits 0..5 by axis
    m3Softness genLimitSoft[6];
    m3Vec3 genLinLower;
    m3Vec3 genLinUpper;
    m3Vec3 genAngLower;
    m3Vec3 genAngUpper;
    m3Vec3 impulse;
    m3Vec3 perpImpulse;
    m3Vec3 limitImpulse;
    m3Vec3 angularImpulse;
    m3Vec3 springImpulse;
    m3JointKept kept;
} m3JointConstraint;

// What a kind's prepare receives beyond the common setup.
typedef struct m3JointFrame
{
    int32_t joint;
    float h;
    const m3Transform* xfA;
    const m3Transform* xfB;
    m3Vec3 rlcA; // world-rotated local centers of mass
    m3Vec3 rlcB;
} m3JointFrame;

// One solve pass: biased while solving, not while relaxing.
typedef struct m3JointPass
{
    bool biased;
    float h;
    float invH;
} m3JointPass;

// A kind's functions. The filter joint never enters the constraint
// array, so its entry is empty.
typedef struct m3JointKind
{
    void (*prepare)(m3World* world, m3JointConstraint* c, const m3JointFrame* f);
    void (*warmStart)(const m3JointConstraint* c, const m3JointPose* pose, m3JointBodies* b);
    void (*solve)(m3JointConstraint* c, const m3JointPose* pose, m3JointBodies* b,
                  const m3JointPass* pass);
    // Fills c->kept for a new pose, before the other two; or NULL.
    void (*keep)(m3JointConstraint* c, const m3JointPose* pose, const m3JointBodies* b);
} m3JointKind;

extern const m3JointKind m3_sphericalJointKind;
extern const m3JointKind m3_revoluteJointKind;
extern const m3JointKind m3_prismaticJointKind;
extern const m3JointKind m3_weldJointKind;
extern const m3JointKind m3_distanceJointKind;
extern const m3JointKind m3_genericJointKind;
extern const m3JointKind m3_wheelJointKind;
extern const m3JointKind m3_parallelJointKind;
extern const m3JointKind m3_motorJointKind;
extern const m3JointKind m3_gearJointKind;
extern const m3JointKind m3_pulleyJointKind;

// The step's joint stages, in the order the solver runs them.
int32_t m3PrepareJoints(m3World* world, m3JointConstraint* joints, float h);

// The joints of a step in the order they are solved, in waves: a joint is in
// the wave after the last one before it that shares a dynamic body with it. So
// the joints of a wave share none and run in any order on any thread, and
// every body sees its joints in the order of their slots, to the same bits as
// one after the other. What would come after M3_JOINT_WAVES waves, in a long
// chain, is the last wave and runs as one piece.
#define M3_JOINT_WAVES 24

// A wave of fewer joints than these does not gain enough from workers to pay
// for bringing them together. Such waves at the end go into the last one.
#define M3_JOINT_WAVE_LEAST 64

typedef struct m3JointOrder
{
    int32_t* at;                        // places in the step's list
    int32_t starts[M3_JOINT_WAVES + 2]; // of each wave in at, and the end
} m3JointOrder;

// The scratch m3OrderJoints takes, for m3StepScratchBytes.
int64_t m3JointOrderScratchBytes(int64_t bodies, int64_t joints);

// Without the host's task hooks all are one wave, in the order of their
// slots. False on a short scratch, which the world's sizing rules out.
M3_NODISCARD bool m3OrderJoints(m3World* world, const m3JointConstraint* joints, int32_t count,
                                m3JointOrder* out);

// The passes over the joints of a list from begin to end, places in at.
void m3WarmStartJoints(m3World* world, m3JointConstraint* joints, const int32_t* at, int32_t begin,
                       int32_t end, const m3Vec3* deltaPos, const m3Quat* deltaRot);
void m3SolveJoints(m3World* world, m3JointConstraint* joints, const int32_t* at, int32_t begin,
                   int32_t end, const m3Vec3* deltaPos, const m3Quat* deltaRot,
                   const m3JointPass* pass);
void m3StoreJointImpulses(m3World* world, m3JointConstraint* joints, int32_t count);

// Shared by the kinds.
m3JointFrames m3PoseFrames(const m3JointConstraint* c, const m3JointPose* pose);
m3Vec3 m3FrameAxis(m3Quat frame, int32_t k); // the frame's axis k in the world

// A row along a direction fixed in A: the lever reaches from A's center
// to B's anchor.
m3JointRow m3SlideRow(const m3JointPose* pose, m3Vec3 axis);

// The gradient, with respect to the relative spin wB - wA, of component
// k (x, y or z) of the relative rotation.
m3Vec3 m3RelativeGradient(const m3JointFrames* f, int32_t k);

// The rotation that takes B's frame to where the target puts it, as a
// world rotation vector: its time derivative is wB - wA.
m3Vec3 m3RotationError(const m3JointFrames* f, m3Quat target);

// Both limits of a row whose value is held in [lower, upper]. The upper
// limit runs the row backward, so both impulses are never negative. mass is
// the row's own (m3RowMass).
// A soft limit's two sides: past a bound the axis is pushed back as a
// spring of soft, in both passes; inside its range the axis is free, and
// may cross the bound within the substep.
void m3SolveSoftLimits(const m3JointRow* row, float value, float lower, float upper,
                       m3Softness soft, float* lowerImpulse, float* upperImpulse, m3JointBodies* b,
                       const m3JointPass* pass);
void m3SolveLimits(const m3JointRow* row, float mass, float value, float lower, float upper,
                   m3Softness soft, float* lowerImpulse, float* upperImpulse, m3JointBodies* b,
                   const m3JointPass* pass);
void m3WarmStartLimits(const m3JointRow* row, float lowerImpulse, float upperImpulse,
                       m3JointBodies* b);

// A drive's rigid part and a vector error's bias for the 3x3 blocks.
m3Vec3 m3BlockBias(m3RowDrive unit, m3Vec3 C);

// The rotation vector of a unit quaternion (angle times axis).
m3Vec3 m3RotationVector(m3Quat q);

// The drive on one row: a spring toward the target and a motor toward
// the speed. With both on they share one effort budget, the spring
// spending what the motor's impulse leaves.
void m3SolveDrive(const m3JointRow* row, float mass, float value, const m3JointConstraint* c,
                  m3JointBodies* b, const m3JointPass* pass, float* spring, float* motor);

// The two rows that keep the frame z axes together: the gradients of
// the relative rotation's x and y parts, which vanish when aligned.
void m3SolveAlignment(const m3JointFrames* f, m3JointBodies* b, m3Softness soft, bool biased,
                      float* first, float* second);
void m3WarmStartAlignment(const m3JointFrames* f, m3JointBodies* b, float first, float second);

// The point pin's three rows, for a block with more rows of the same joint, and
// their biases and impulses: rows that share a body far from its center of mass
// undo each other when solved one at a time.
void m3PinRows(const m3JointPose* pose, m3JointRow* rows);
void m3PinSlots(m3JointConstraint* c, m3Vec3 bias, float* biases, float** accumulated);

// A component of a vector by index.
float* m3Component(m3Vec3* v, int32_t k);

// The stiff softness a joint row gets.
m3Softness m3StiffJointSoftness(float h);

#endif // MAUL3D_SRC_JOINT_SOLVER_H
