// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Joint runtime control: limits, motors, springs, targets and breakage,
// and the joint readback. Public functions validate and journal; the
// internal setters mutate and are what replay drives.

#include "body_state.h"
#include "fpenv.h"
#include "joint.h"
#include "joint_solver.h"
#include "journal.h"
#include "misuse.h"
#include "world_internal.h"

#include <string.h>

static void JointWakeBodies(m3World* world, int32_t j)
{
    int32_t bodyA = world->joints.jointBodyA[j];
    int32_t bodyB = world->joints.jointBodyB[j];
    if (bodyA >= 0 && world->bodies.types[bodyA] == (uint8_t)m3_dynamicBody)
    {
        m3SetAwakeInternal(world, bodyA, 1);
    }
    if (bodyB >= 0 && world->bodies.types[bodyB] == (uint8_t)m3_dynamicBody)
    {
        m3SetAwakeInternal(world, bodyB, 1);
    }
}

void m3JointSetLimitsInternal(m3World* world, int32_t j, int32_t enable, float lower, float upper)
{
    world->joints.jointFlags[j] = (uint8_t)((world->joints.jointFlags[j] & ~M3_JOINT_LIMIT) |
                                            (enable != 0 ? M3_JOINT_LIMIT : 0u));
    // z carries the spherical cone angle: never clobbered here.
    world->joints.jointLimits[j].x = lower;
    world->joints.jointLimits[j].y = upper;
    // A toggled or moved limit invalidates the stored row impulses
    // (x = lower, y = upper; the spherical's swing rides z and
    // survives only when untouched by this setter's rows).
    world->joints.jointLimitImpulse[j].x = 0.0f;
    world->joints.jointLimitImpulse[j].y = 0.0f;
    JointWakeBodies(world, j);
}

void m3JointSetMotorInternal(m3World* world, int32_t j, int32_t enable, float speed, float effort)
{
    world->joints.jointFlags[j] = (uint8_t)((world->joints.jointFlags[j] & ~M3_JOINT_MOTOR) |
                                            (enable != 0 ? M3_JOINT_MOTOR : 0u));
    world->joints.jointMotor[j].x = speed;
    world->joints.jointMotor[j].y = effort;
    if (world->joints.jointType[j] == (uint8_t)m3_genericJoint)
    {
        world->joints.jointLimitImpulse[j].y = 0.0f; // the generic slot map
    }
    else
    {
        world->joints.jointPerpImpulse[j].z = 0.0f;
    }
    JointWakeBodies(world, j);
}

void m3JointSetSteerInternal(m3World* world, int32_t j, int32_t enable, float target, float hertz,
                             float zeta, float maxEffort)
{
    // The wheel slot map: M3_JOINT_STEER (the cone bit, unused
    // on wheels), target in jointMotor.z, softness and budget in
    // the spherical target slots, warm impulse in spring slot y.
    world->joints.jointFlags[j] = (uint8_t)((world->joints.jointFlags[j] & ~M3_JOINT_STEER) |
                                            (enable != 0 ? M3_JOINT_STEER : 0u));
    world->joints.jointMotor[j].z = target;
    world->joints.jointTargetQ[j].x = hertz;
    world->joints.jointTargetQ[j].y = zeta;
    world->joints.jointTargetQ[j].z = maxEffort;
    if (enable == 0)
    {
        world->joints.jointSpringImpulse[j].y = 0.0f; // the warm slot dies too
    }
    JointWakeBodies(world, j);
}

void m3MotorJointSetOffsetsInternal(m3World* world, int32_t j, m3Vec3 linearOffset,
                                    m3Quat angularOffset)
{
    // The motor slot map: the target offset rides jointMotor
    // (the servo has no velocity motor), the rotation rides the
    // spherical target slot.
    world->joints.jointMotor[j] = linearOffset;
    world->joints.jointTargetQ[j] = m3NormalizeQuat(angularOffset);
    JointWakeBodies(world, j);
}

void m3JointEnableConnectedCollisionInternal(m3World* world, int32_t j, int32_t on)
{
    world->joints.jointConnectedCollision[j] = on != 0 ? 1 : 0;
    JointWakeBodies(world, j);
}

void m3JointSetBreakInternal(m3World* world, int32_t j, float maxForce, float maxTorque)
{
    world->joints.jointBreak[j] = (m3Vec3){maxForce, maxTorque, 0.0f};
    JointWakeBodies(world, j);
}

// Reaction magnitudes, the per-type assembly documented on the API:
// linear rows fold into force, angular rows into torque, and the
// generic joint reports a conservative sum of its slot map.
void m3JointReactionMagnitudes(const m3World* world, int32_t j, float invH, float* outForce,
                               float* outTorque)
{
    m3Vec3 lin = world->joints.jointImpulse[j];
    m3Vec3 perp = world->joints.jointPerpImpulse[j];
    m3Vec3 lim = world->joints.jointLimitImpulse[j];
    m3Vec3 ang = world->joints.jointAngularImpulse[j];
    float force = m3Length3(lin);
    float torque = 0.0f;
    switch (world->joints.jointType[j])
    {
    case (uint8_t)m3_parallelJoint:
        // Two angular locks, nothing else.
        *outForce = 0.0f;
        *outTorque = invH * m3Length3((m3Vec3){perp.x, perp.y, 0.0f});
        return;
    case (uint8_t)m3_filterJoint:
        // No rows, no reactions, ever.
        *outForce = 0.0f;
        *outTorque = 0.0f;
        return;
    case (uint8_t)m3_revoluteJoint:
        // Perp x, y are the hinge's cross-axis ANGULAR locks; the
        // motor rides perp.z and the limits ride lim.x, lim.y, all
        // about the hinge axis.
        torque =
            sqrtf(perp.x * perp.x + perp.y * perp.y) + fabsf(perp.z) + fabsf(lim.x) + fabsf(lim.y);
        break;
    case (uint8_t)m3_prismaticJoint:
        // Perp x, y are LINEAR translation locks, the motor and the
        // limits act along the slide axis: all force. The 3-DOF
        // rotation lock is the torque.
        force +=
            sqrtf(perp.x * perp.x + perp.y * perp.y) + fabsf(perp.z) + fabsf(lim.x) + fabsf(lim.y);
        torque = m3Length3(ang);
        break;
    case (uint8_t)m3_sphericalJoint:
        // Twist rows ride lim.x, lim.y; the swing row rides lim.z.
        torque = fabsf(lim.x) + fabsf(lim.y) + fabsf(lim.z);
        break;
    case (uint8_t)m3_distanceJoint:
        // The range rides lim.x, lim.y and the spring springImpulse.x,
        // all along the anchor line.
        force += fabsf(lim.x) + fabsf(lim.y) + fabsf(world->joints.jointSpringImpulse[j].x);
        break;
    case (uint8_t)m3_genericJoint:
        // The slot map: linear uppers ride perp x, y; the
        // angular upper and the motor ride lim.x, lim.y. The motor
        // may be either kind: fold it into BOTH sums, conservative
        // by construction, documented. The linear drive springs ride
        // springImpulse and the angular one lim.z.
        force += sqrtf(perp.x * perp.x + perp.y * perp.y) + fabsf(lim.x) + fabsf(lim.y) +
                 m3Length3(world->joints.jointSpringImpulse[j]);
        torque = m3Length3(ang) + fabsf(lim.x) + fabsf(lim.y) + fabsf(lim.z);
        break;
    case (uint8_t)m3_wheelJoint:
        // The composed split: lin carries the two point-to-
        // line rows and the suspension limits are linear (force);
        // perp x, y are the axle collinearity locks and the spin
        // motor rides perp.z (torque). The BREAK CONTRACT for an
        // axle: the force cap snaps a wheel torn sideways, the
        // torque cap snaps a drive axle over-driven.
        force += fabsf(lim.x) + fabsf(lim.y);
        torque = sqrtf(perp.x * perp.x + perp.y * perp.y) + fabsf(perp.z);
        break;
    case (uint8_t)m3_gearJoint:
        // One angular row on two axes: report the LARGER
        // side of the mesh, conservative for the break law.
        *outForce = 0.0f;
        *outTorque = invH * fabsf(perp.z) * m3MaxF(1.0f, fabsf(world->joints.jointMotor[j].z));
        return;
    case (uint8_t)m3_pulleyJoint:
        // The rope impulse rides perp.z; the B side carries ratio
        // times it: again the larger side.
        *outForce = invH * fabsf(perp.z) * m3MaxF(1.0f, world->joints.jointMotor[j].z);
        *outTorque = 0.0f;
        return;
    default: // weld and motor: weld rows
        torque = m3Length3(ang);
        break;
    }
    *outForce = force * invH;
    *outTorque = torque * invH;
}

M3_NODISCARD static bool ResolveJoint(const m3World* world, m3JointId id, int32_t* slotOut)
{
    int32_t slot = m3JointSlot(world, id);
    if (slot < 0)
    {
        m3Refuse(world, m3_errorInvalid);
        return false;
    }
    *slotOut = slot;
    return true;
}

static M3_NOINLINE void JointEnableConnectedCollisionWorker(m3World* world, m3JointId joint,
                                                            bool flag)
{
    if (m3WorldBusy(world))
    {
        m3Refuse(world, m3_errorBusy);
        return;
    }
    int32_t slot;
    if (!ResolveJoint(world, joint, &slot))
    {
        return;
    }
    if (world->recorder.journalActive != 0)
    {
        m3OpJointEnableConnectedCollision record;
        memset(&record, 0, sizeof(record));
        record.id = joint;
        record.on = flag ? 1 : 0;
        m3JournalRecord(world, m3_opJointEnableConnectedCollision, &record,
                        (int32_t)sizeof(record));
    }
    m3JointEnableConnectedCollisionInternal(world, slot, flag ? 1 : 0);
}

void m3Joint_EnableConnectedCollision(m3World* world, m3JointId joint, bool flag)
{
    uint64_t env = m3FloatEnvEnter();
    JointEnableConnectedCollisionWorker(world, joint, flag);
    m3FloatEnvLeave(env);
}

bool m3Joint_IsConnectedCollisionEnabled(const m3World* world, m3JointId joint)
{
    int32_t slot;
    return ResolveJoint(world, joint, &slot) && world->joints.jointConnectedCollision[slot] != 0;
}

static M3_NOINLINE void JointSetBreakLimitsWorker(m3World* world, m3JointId joint, float maxForce,
                                                  float maxTorque)
{
    if (m3WorldBusy(world))
    {
        m3Refuse(world, m3_errorBusy);
        return;
    }
    int32_t slot;
    if (!ResolveJoint(world, joint, &slot))
    {
        return;
    }
    if (!m3FiniteF(maxForce) || maxForce < 0.0f || !m3FiniteF(maxTorque) || maxTorque < 0.0f)
    {
        m3Refuse(world, m3_errorInvalid);
        return;
    }
    if (world->recorder.journalActive != 0)
    {
        m3OpJointSetBreak record;
        memset(&record, 0, sizeof(record));
        record.id = joint;
        record.maxForce = maxForce;
        record.maxTorque = maxTorque;
        m3JournalRecord(world, m3_opJointSetBreak, &record, (int32_t)sizeof(record));
    }
    m3JointSetBreakInternal(world, slot, maxForce, maxTorque);
}

void m3Joint_SetBreakLimits(m3World* world, m3JointId joint, float maxForce, float maxTorque)
{
    uint64_t env = m3FloatEnvEnter();
    JointSetBreakLimitsWorker(world, joint, maxForce, maxTorque);
    m3FloatEnvLeave(env);
}

void m3Joint_GetBreakLimits(const m3World* world, m3JointId joint, float* maxForceOut,
                            float* maxTorqueOut)
{
    if (maxForceOut != NULL)
    {
        *maxForceOut = 0.0f;
    }
    if (maxTorqueOut != NULL)
    {
        *maxTorqueOut = 0.0f;
    }
    int32_t slot;
    if (!ResolveJoint(world, joint, &slot))
    {
        return;
    }
    m3Vec3 limits = world->joints.jointBreak[slot];
    if (maxForceOut != NULL)
    {
        *maxForceOut = limits.x;
    }
    if (maxTorqueOut != NULL)
    {
        *maxTorqueOut = limits.y;
    }
}

static M3_NOINLINE float JointGetReactionForceWorker(const m3World* world, m3JointId joint)
{
    int32_t slot;
    if (!ResolveJoint(world, joint, &slot) || world->lastInvH == 0.0f)
    {
        return 0.0f;
    }
    float force;
    float torque;
    m3JointReactionMagnitudes(world, slot, world->lastInvH, &force, &torque);
    return force;
}

float m3Joint_GetReactionForce(const m3World* world, m3JointId joint)
{
    uint64_t env = m3FloatEnvEnter();
    float result = JointGetReactionForceWorker(world, joint);
    m3FloatEnvLeave(env);
    return result;
}

static M3_NOINLINE float JointGetReactionTorqueWorker(const m3World* world, m3JointId joint)
{
    int32_t slot;
    if (!ResolveJoint(world, joint, &slot) || world->lastInvH == 0.0f)
    {
        return 0.0f;
    }
    float force;
    float torque;
    m3JointReactionMagnitudes(world, slot, world->lastInvH, &force, &torque);
    return torque;
}

float m3Joint_GetReactionTorque(const m3World* world, m3JointId joint)
{
    uint64_t env = m3FloatEnvEnter();
    float result = JointGetReactionTorqueWorker(world, joint);
    m3FloatEnvLeave(env);
    return result;
}

static M3_NOINLINE float JointGetAngleWorker(const m3World* world, m3JointId joint)
{
    int32_t slot;
    if (!ResolveJoint(world, joint, &slot))
    {
        return 0.0f; // the wheel's frame z is its axle: same twist read
    }
    if ((world->joints.jointType[slot] != (uint8_t)m3_revoluteJoint &&
         world->joints.jointType[slot] != (uint8_t)m3_wheelJoint))
    {
        m3Refuse(world, m3_errorInvalid);
        return 0.0f; // the wheel's frame z is its axle: same twist read
    }
    m3Quat qA = m3MulQuat(world->bodies.transforms[world->joints.jointBodyA[slot]].q,
                          world->joints.jointFrameQA[slot]);
    m3Quat qB = m3MulQuat(world->bodies.transforms[world->joints.jointBodyB[slot]].q,
                          world->joints.jointFrameQB[slot]);
    m3Quat conjA = {-qA.x, -qA.y, -qA.z, qA.w};
    m3Quat relQ = m3MulQuat(conjA, qB);
    float twist = relQ.w < 0.0f ? m3Atan2(-relQ.z, -relQ.w) : m3Atan2(relQ.z, relQ.w);
    return 2.0f * twist;
}

float m3Joint_GetAngle(const m3World* world, m3JointId joint)
{
    uint64_t env = m3FloatEnvEnter();
    float result = JointGetAngleWorker(world, joint);
    m3FloatEnvLeave(env);
    return result;
}

static M3_NOINLINE float JointGetTranslationWorker(const m3World* world, m3JointId joint)
{
    int32_t slot;
    if (!ResolveJoint(world, joint, &slot))
    {
        return 0.0f;
    }
    if ((world->joints.jointType[slot] != (uint8_t)m3_prismaticJoint &&
         world->joints.jointType[slot] != (uint8_t)m3_wheelJoint))
    {
        m3Refuse(world, m3_errorInvalid);
        return 0.0f;
    }
    int32_t bodyA = world->joints.jointBodyA[slot];
    int32_t bodyB = world->joints.jointBodyB[slot];
    const m3Transform* xfA = &world->bodies.transforms[bodyA];
    const m3Transform* xfB = &world->bodies.transforms[bodyB];
    m3Vec3 pA = m3RotateVec3(xfA->q, world->joints.jointLocalA[slot]);
    m3Vec3 pB = m3RotateVec3(xfB->q, world->joints.jointLocalB[slot]);
    m3Vec3 d = {(float)(xfB->p.x + (double)pB.x - xfA->p.x - (double)pA.x),
                (float)(xfB->p.y + (double)pB.y - xfA->p.y - (double)pA.y),
                (float)(xfB->p.z + (double)pB.z - xfA->p.z - (double)pA.z)};
    m3Quat frameQ = m3MulQuat(xfA->q, world->joints.jointFrameQA[slot]);
    // The slide axis is frame z for the prismatic and frame x for
    // the wheel (whose z is the axle).
    m3Vec3 local = world->joints.jointType[slot] == (uint8_t)m3_wheelJoint
                       ? (m3Vec3){1.0f, 0.0f, 0.0f}
                       : (m3Vec3){0.0f, 0.0f, 1.0f};
    m3Vec3 axis = m3RotateVec3(frameQ, local);
    return m3Dot3(d, axis);
}

float m3Joint_GetTranslation(const m3World* world, m3JointId joint)
{
    uint64_t env = m3FloatEnvEnter();
    float result = JointGetTranslationWorker(world, joint);
    m3FloatEnvLeave(env);
    return result;
}

// --- Position drive --------------------------------------------------

void m3JointSetSpringInternal(m3World* world, int32_t j, int32_t enable, float hertz, float zeta)
{
    world->joints.jointFlags[j] = (uint8_t)((world->joints.jointFlags[j] & ~M3_JOINT_SPRING) |
                                            (enable != 0 ? M3_JOINT_SPRING : 0u));
    world->joints.jointSpring[j] = (m3Vec3){hertz, zeta, 0.0f};
    // Any change invalidates the stored spring impulse: a stale
    // warm start toward an old target kicks.
    world->joints.jointSpringImpulse[j] = (m3Vec3){0.0f, 0.0f, 0.0f};
    JointWakeBodies(world, j);
}

void m3DistanceJointSetLengthInternal(m3World* world, int32_t j, float length)
{
    world->joints.jointLimits[j].z = length;
    JointWakeBodies(world, j);
}

void m3SphericalJointSetConeInternal(m3World* world, int32_t j, int32_t enable, float angle)
{
    world->joints.jointFlags[j] = (uint8_t)((world->joints.jointFlags[j] & ~M3_JOINT_CONE) |
                                            (enable != 0 ? M3_JOINT_CONE : 0u));
    world->joints.jointLimits[j].z = angle;
    // A toggled or moved cone invalidates its stored row impulse.
    world->joints.jointLimitImpulse[j].z = 0.0f;
    JointWakeBodies(world, j);
}

void m3JointSetTargetInternal(m3World* world, int32_t j, float scalar, m3Quat q)
{
    world->joints.jointTargetScalar[j] = scalar;
    // Only a spherical joint's target is a rotation. A wheel keeps its
    // steering in these slots, and every other type holds the identity.
    if (world->joints.jointType[j] == (uint8_t)m3_sphericalJoint)
    {
        world->joints.jointTargetQ[j] = m3UnitQuat(q);
    }
    JointWakeBodies(world, j);
}

bool m3JointHasSpring(uint8_t type)
{
    return type == (uint8_t)m3_revoluteJoint || type == (uint8_t)m3_prismaticJoint ||
           type == (uint8_t)m3_sphericalJoint || type == (uint8_t)m3_wheelJoint ||
           type == (uint8_t)m3_motorJoint || type == (uint8_t)m3_distanceJoint;
}

bool m3JointHasMotor(uint8_t type)
{
    return type == (uint8_t)m3_revoluteJoint || type == (uint8_t)m3_prismaticJoint ||
           type == (uint8_t)m3_wheelJoint || type == (uint8_t)m3_genericJoint;
}

m3Result m3JointMotorCheck(float speed, float maxEffort)
{
    return m3BothChecks(m3CheckWithin(speed, M3_SPEED_LIMIT),
                        m3CheckNonNegative(maxEffort, M3_FORCE_LIMIT));
}

// A spring keeps its values while off, so only an enabled one needs a
// positive frequency.
m3Result m3JointSpringCheck(int32_t enable, float hertz, float dampingRatio)
{
    return m3BothChecks(m3BothChecks(m3CheckNonNegative(hertz, M3_HERTZ_LIMIT),
                                     m3CheckValid(enable == 0 || hertz > 0.0f)),
                        m3CheckNonNegative(dampingRatio, M3_RATIO_LIMIT));
}

bool m3JointHasLimits(uint8_t type)
{
    return type == (uint8_t)m3_revoluteJoint || type == (uint8_t)m3_prismaticJoint ||
           type == (uint8_t)m3_sphericalJoint || type == (uint8_t)m3_wheelJoint;
}

bool m3DistanceLengthsFit(float minLength, float maxLength)
{
    return m3FiniteF(minLength) && m3FiniteF(maxLength) && minLength >= 0.0f &&
           minLength <= maxLength;
}

bool m3DistanceRestLengthFits(float length)
{
    return m3FiniteF(length) && length >= 0.0f;
}

bool m3SphericalConeFits(float angle)
{
    return m3FiniteF(angle) && angle >= 0.0f;
}

m3Result m3JointLimitsCheck(int32_t type, int32_t enable, float lower, float upper)
{
    if (type == m3_motorJoint)
    {
        // The servo budgets: lower = maxForce, upper = maxTorque,
        // independent allowances rather than a range.
        return m3BothChecks(m3CheckNonNegative(lower, M3_FORCE_LIMIT),
                            m3CheckNonNegative(upper, M3_FORCE_LIMIT));
    }
    return m3CheckValid(m3FiniteF(lower) && m3FiniteF(upper) && (enable == 0 || lower <= upper));
}

bool m3JointSpringValid(const m3World* world, int32_t slot, int32_t enable, float hertz, float zeta)
{
    return m3JointSpringFits(world->joints.jointType[slot], enable, hertz, zeta);
}

bool m3JointSpringFits(uint8_t type, int32_t enable, float hertz, float zeta)
{
    return m3JointHasSpring(type) && m3JointSpringCheck(enable, hertz, zeta) == m3_success;
}

bool m3JointSteerValid(const m3World* world, int32_t slot, int32_t enable, float target,
                       float hertz, float zeta, float maxEffort)
{
    return m3JointSteerFits(world->joints.jointType[slot], enable, target, hertz, zeta, maxEffort);
}

// Steering is a wheel contract: a target within one radian, and a
// positive frequency while it is on.
bool m3JointSteerFits(uint8_t type, int32_t enable, float target, float hertz, float zeta,
                      float maxEffort)
{
    return type == (uint8_t)m3_wheelJoint && m3WithinF(target, 1.0f) && hertz >= 0.0f &&
           hertz <= M3_HERTZ_LIMIT && (enable == 0 || hertz > 0.0f) && zeta >= 0.0f &&
           zeta <= M3_RATIO_LIMIT && maxEffort >= 0.0f && maxEffort <= M3_FORCE_LIMIT;
}

bool m3MotorJointOffsetsValid(const m3World* world, int32_t slot, m3Vec3 linearOffset,
                              m3Quat angularOffset)
{
    float q2 = angularOffset.x * angularOffset.x + angularOffset.y * angularOffset.y +
               angularOffset.z * angularOffset.z + angularOffset.w * angularOffset.w;
    return world->joints.jointType[slot] == (uint8_t)m3_motorJoint && m3LocalV3(linearOffset) &&
           m3FiniteQuat(angularOffset) && q2 >= 0.81f && q2 <= 1.21f;
}

// --- Limits, motor and spring ----------------------------------------
//
// Each switch shares one journal record with its two values, so the
// switch and every value setter record the whole record: the part the
// call sets and the rest as the joint holds it.

typedef enum JointFamily
{
    JOINT_LIMITS,
    JOINT_MOTOR,
    JOINT_SPRING,
} JointFamily;

// The part of a record a call sets: the switch, the first value (lower,
// speed, hertz), the second (upper, effort, damping) or both values.
typedef enum JointPart
{
    PART_SWITCH,
    PART_FIRST,
    PART_SECOND,
    PART_VALUES,
} JointPart;

typedef struct JointRecord
{
    int32_t enable;
    float first;
    float second;
} JointRecord;

static const m3Vec3* JointFamilySlot(const m3World* world, int32_t slot, JointFamily family)
{
    if (family == JOINT_LIMITS)
    {
        return &world->joints.jointLimits[slot];
    }
    return family == JOINT_MOTOR ? &world->joints.jointMotor[slot]
                                 : &world->joints.jointSpring[slot];
}

static uint8_t JointFamilyFlag(JointFamily family)
{
    if (family == JOINT_LIMITS)
    {
        return M3_JOINT_LIMIT;
    }
    return family == JOINT_MOTOR ? M3_JOINT_MOTOR : M3_JOINT_SPRING;
}

static JointRecord JointHeld(const m3World* world, int32_t slot, JointFamily family)
{
    const m3Vec3* values = JointFamilySlot(world, slot, family);
    int32_t enable = (world->joints.jointFlags[slot] & JointFamilyFlag(family)) != 0 ? 1 : 0;
    return (JointRecord){enable, values->x, values->y};
}

// A limit range is ordered whenever a call sets it, and whenever the
// limit is switched on.
M3_NODISCARD static bool JointRecordFits(uint8_t type, JointFamily family, JointPart part,
                                         JointRecord r)
{
    if (family == JOINT_LIMITS)
    {
        int32_t ordered = part == PART_SWITCH ? r.enable : 1;
        return m3JointHasLimits(type) &&
               m3JointLimitsCheck(type, ordered, r.first, r.second) == m3_success;
    }
    if (family == JOINT_MOTOR)
    {
        return m3JointHasMotor(type) && m3JointMotorCheck(r.first, r.second) == m3_success;
    }
    return m3JointSpringFits(type, r.enable, r.first, r.second);
}

static void JointRecordJournal(m3World* world, m3JointId joint, JointFamily family, JointRecord r)
{
    if (world->recorder.journalActive == 0)
    {
        return;
    }
    if (family == JOINT_SPRING)
    {
        m3OpJointSetSpring record;
        memset(&record, 0, sizeof(record));
        record.id = joint;
        record.enable = r.enable;
        record.hertz = r.first;
        record.zeta = r.second;
        m3JournalRecord(world, m3_opJointSetSpring, &record, (int32_t)sizeof(record));
        return;
    }
    m3OpJointVector record;
    memset(&record, 0, sizeof(record));
    record.id = joint;
    record.enable = r.enable;
    record.a = r.first;
    record.b = r.second;
    m3JournalRecord(world, family == JOINT_LIMITS ? m3_opJointSetLimits : m3_opJointSetMotor,
                    &record, (int32_t)sizeof(record));
}

static M3_NOINLINE void JointSetPart(m3World* world, m3JointId joint, JointFamily family,
                                     JointPart part, bool enable, float first, float second)
{
    if (m3WorldBusy(world))
    {
        m3Refuse(world, m3_errorBusy);
        return;
    }
    int32_t slot;
    if (!ResolveJoint(world, joint, &slot))
    {
        return;
    }
    JointRecord r = JointHeld(world, slot, family);
    r.enable = part == PART_SWITCH ? (enable ? 1 : 0) : r.enable;
    r.first = part == PART_FIRST || part == PART_VALUES ? first : r.first;
    r.second = part == PART_SECOND || part == PART_VALUES ? second : r.second;
    if (!JointRecordFits(world->joints.jointType[slot], family, part, r))
    {
        m3Refuse(world, m3_errorInvalid);
        return;
    }
    JointRecordJournal(world, joint, family, r);
    if (family == JOINT_LIMITS)
    {
        m3JointSetLimitsInternal(world, slot, r.enable, r.first, r.second);
    }
    else if (family == JOINT_MOTOR)
    {
        m3JointSetMotorInternal(world, slot, r.enable, r.first, r.second);
    }
    else
    {
        m3JointSetSpringInternal(world, slot, r.enable, r.first, r.second);
    }
}

// The record as the joint holds it; zeros for a stale id, which counts
// one misuse, and for a type without that family.
static JointRecord JointGetPart(const m3World* world, m3JointId joint, JointFamily family)
{
    int32_t slot;
    if (!ResolveJoint(world, joint, &slot))
    {
        return (JointRecord){0, 0.0f, 0.0f};
    }
    uint8_t type = world->joints.jointType[slot];
    bool has = family == JOINT_LIMITS
                   ? m3JointHasLimits(type)
                   : (family == JOINT_MOTOR ? m3JointHasMotor(type) : m3JointHasSpring(type));
    return has ? JointHeld(world, slot, family) : (JointRecord){0, 0.0f, 0.0f};
}

void m3Joint_EnableLimit(m3World* world, m3JointId joint, bool enable)
{
    uint64_t env = m3FloatEnvEnter();
    JointSetPart(world, joint, JOINT_LIMITS, PART_SWITCH, enable, 0, 0);
    m3FloatEnvLeave(env);
}

bool m3Joint_IsLimitEnabled(const m3World* world, m3JointId joint)
{
    return JointGetPart(world, joint, JOINT_LIMITS).enable != 0;
}

void m3Joint_SetLimits(m3World* world, m3JointId joint, float lower, float upper)
{
    uint64_t env = m3FloatEnvEnter();
    JointSetPart(world, joint, JOINT_LIMITS, PART_VALUES, false, lower, upper);
    m3FloatEnvLeave(env);
}

void m3Joint_GetLimits(const m3World* world, m3JointId joint, float* lowerOut, float* upperOut)
{
    JointRecord r = JointGetPart(world, joint, JOINT_LIMITS);
    if (lowerOut != NULL)
    {
        *lowerOut = r.first;
    }
    if (upperOut != NULL)
    {
        *upperOut = r.second;
    }
}

void m3Joint_EnableMotor(m3World* world, m3JointId joint, bool enable)
{
    uint64_t env = m3FloatEnvEnter();
    JointSetPart(world, joint, JOINT_MOTOR, PART_SWITCH, enable, 0, 0);
    m3FloatEnvLeave(env);
}

bool m3Joint_IsMotorEnabled(const m3World* world, m3JointId joint)
{
    return JointGetPart(world, joint, JOINT_MOTOR).enable != 0;
}

void m3Joint_SetMotorSpeed(m3World* world, m3JointId joint, float speed)
{
    uint64_t env = m3FloatEnvEnter();
    JointSetPart(world, joint, JOINT_MOTOR, PART_FIRST, false, speed, 0);
    m3FloatEnvLeave(env);
}

float m3Joint_GetMotorSpeed(const m3World* world, m3JointId joint)
{
    return JointGetPart(world, joint, JOINT_MOTOR).first;
}

void m3Joint_SetMaxMotorEffort(m3World* world, m3JointId joint, float maxEffort)
{
    uint64_t env = m3FloatEnvEnter();
    JointSetPart(world, joint, JOINT_MOTOR, PART_SECOND, false, 0, maxEffort);
    m3FloatEnvLeave(env);
}

float m3Joint_GetMaxMotorEffort(const m3World* world, m3JointId joint)
{
    return JointGetPart(world, joint, JOINT_MOTOR).second;
}

void m3Joint_EnableSpring(m3World* world, m3JointId joint, bool enable)
{
    uint64_t env = m3FloatEnvEnter();
    JointSetPart(world, joint, JOINT_SPRING, PART_SWITCH, enable, 0, 0);
    m3FloatEnvLeave(env);
}

bool m3Joint_IsSpringEnabled(const m3World* world, m3JointId joint)
{
    return JointGetPart(world, joint, JOINT_SPRING).enable != 0;
}

void m3Joint_SetSpringHertz(m3World* world, m3JointId joint, float hertz)
{
    uint64_t env = m3FloatEnvEnter();
    JointSetPart(world, joint, JOINT_SPRING, PART_FIRST, false, hertz, 0);
    m3FloatEnvLeave(env);
}

float m3Joint_GetSpringHertz(const m3World* world, m3JointId joint)
{
    return JointGetPart(world, joint, JOINT_SPRING).first;
}

void m3Joint_SetSpringDampingRatio(m3World* world, m3JointId joint, float dampingRatio)
{
    uint64_t env = m3FloatEnvEnter();
    JointSetPart(world, joint, JOINT_SPRING, PART_SECOND, false, 0, dampingRatio);
    m3FloatEnvLeave(env);
}

float m3Joint_GetSpringDampingRatio(const m3World* world, m3JointId joint)
{
    return JointGetPart(world, joint, JOINT_SPRING).second;
}

bool m3JointTargetValid(uint8_t type, float scalar, m3Quat q)
{
    bool identity = q.x == 0.0f && q.y == 0.0f && q.z == 0.0f && q.w == 1.0f;
    if (type == (uint8_t)m3_revoluteJoint)
    {
        return identity && m3FiniteF(scalar) && scalar >= -M3_PI && scalar <= M3_PI;
    }
    if (type == (uint8_t)m3_prismaticJoint || type == (uint8_t)m3_wheelJoint)
    {
        return identity && m3FiniteF(scalar);
    }
    if (type != (uint8_t)m3_sphericalJoint || !m3UnusedF(scalar) || !m3FiniteQuat(q))
    {
        return false;
    }
    float len2 = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
    return len2 >= 0.99f && len2 <= 1.01f;
}

static void JointTargetOp(m3World* world, m3JointId jointId, int32_t slot, float scalar, m3Quat q)
{
    if (world->recorder.journalActive != 0)
    {
        m3OpJointSetTarget record;
        memset(&record, 0, sizeof(record));
        record.id = jointId;
        record.scalar = scalar;
        record.q = q;
        m3JournalRecord(world, m3_opJointSetTarget, &record, (int32_t)sizeof(record));
    }
    m3JointSetTargetInternal(world, slot, scalar, q);
}

static M3_NOINLINE void JointSetTargetAngleWorker(m3World* world, m3JointId joint, float radians)
{
    if (m3WorldBusy(world))
    {
        m3Refuse(world, m3_errorBusy);
        return;
    }
    int32_t slot;
    if (!ResolveJoint(world, joint, &slot))
    {
        return;
    }
    if (world->joints.jointType[slot] != (uint8_t)m3_revoluteJoint ||
        !m3JointTargetValid(world->joints.jointType[slot], radians,
                            (m3Quat){0.0f, 0.0f, 0.0f, 1.0f}))
    {
        m3Refuse(world, m3_errorInvalid);
        return;
    }
    JointTargetOp(world, joint, slot, radians, (m3Quat){0.0f, 0.0f, 0.0f, 1.0f});
}

void m3RevoluteJoint_SetTargetAngle(m3World* world, m3JointId joint, float radians)
{
    uint64_t env = m3FloatEnvEnter();
    JointSetTargetAngleWorker(world, joint, radians);
    m3FloatEnvLeave(env);
}

static M3_NOINLINE void JointSetTargetTranslationWorker(m3World* world, m3JointId joint,
                                                        float meters)
{
    if (m3WorldBusy(world))
    {
        m3Refuse(world, m3_errorBusy);
        return;
    }
    int32_t slot;
    if (!ResolveJoint(world, joint, &slot))
    {
        return; // the wheel's drive is its suspension spring
    }
    if ((world->joints.jointType[slot] != (uint8_t)m3_prismaticJoint &&
         world->joints.jointType[slot] != (uint8_t)m3_wheelJoint) ||
        !m3JointTargetValid(world->joints.jointType[slot], meters,
                            (m3Quat){0.0f, 0.0f, 0.0f, 1.0f}))
    {
        m3Refuse(world, m3_errorInvalid);
        return; // the wheel's drive is its suspension spring
    }
    JointTargetOp(world, joint, slot, meters, (m3Quat){0.0f, 0.0f, 0.0f, 1.0f});
}

void m3Joint_SetTargetTranslation(m3World* world, m3JointId joint, float meters)
{
    uint64_t env = m3FloatEnvEnter();
    JointSetTargetTranslationWorker(world, joint, meters);
    m3FloatEnvLeave(env);
}

static M3_NOINLINE void JointSetTargetRotationWorker(m3World* world, m3JointId joint, m3Quat target)
{
    if (m3WorldBusy(world))
    {
        m3Refuse(world, m3_errorBusy);
        return;
    }
    int32_t slot;
    if (!ResolveJoint(world, joint, &slot))
    {
        return;
    }
    if (world->joints.jointType[slot] != (uint8_t)m3_sphericalJoint ||
        !m3JointTargetValid(world->joints.jointType[slot], 0.0f, target))
    {
        m3Refuse(world, m3_errorInvalid);
        return; // not a unit rotation: refuse by doing nothing
    }
    JointTargetOp(world, joint, slot, 0.0f, target);
}

void m3SphericalJoint_SetTargetRotation(m3World* world, m3JointId joint, m3Quat target)
{
    uint64_t env = m3FloatEnvEnter();
    JointSetTargetRotationWorker(world, joint, target);
    m3FloatEnvLeave(env);
}

// The slot of a joint of one of two types, or -1 for a stale id and for
// any other type, each of which counts one misuse.
static int32_t TargetJointSlot(const m3World* world, m3JointId joint, m3JointType a, m3JointType b)
{
    int32_t slot;
    if (!ResolveJoint(world, joint, &slot))
    {
        return -1;
    }
    uint8_t type = world->joints.jointType[slot];
    if (type != (uint8_t)a && type != (uint8_t)b)
    {
        m3Refuse(world, m3_errorInvalid);
        return -1;
    }
    return slot;
}

float m3RevoluteJoint_GetTargetAngle(const m3World* world, m3JointId joint)
{
    int32_t slot = TargetJointSlot(world, joint, m3_revoluteJoint, m3_revoluteJoint);
    return slot >= 0 ? world->joints.jointTargetScalar[slot] : 0.0f;
}

float m3Joint_GetTargetTranslation(const m3World* world, m3JointId joint)
{
    int32_t slot = TargetJointSlot(world, joint, m3_prismaticJoint, m3_wheelJoint);
    return slot >= 0 ? world->joints.jointTargetScalar[slot] : 0.0f;
}

m3Quat m3SphericalJoint_GetTargetRotation(const m3World* world, m3JointId joint)
{
    int32_t slot = TargetJointSlot(world, joint, m3_sphericalJoint, m3_sphericalJoint);
    return slot >= 0 ? world->joints.jointTargetQ[slot] : (m3Quat){0.0f, 0.0f, 0.0f, 1.0f};
}
