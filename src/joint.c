// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Joint lifecycle: the same law as bodies and shapes. Public
// functions resolve ids and journal, internal functions validate and
// mutate, replay drives the internals and verifies minted ids. The warm-start
// impulse lives in the persistent arena and rides the snapshot.

#include "joint.h"

#include "body_state.h"
#include "fpenv.h"
#include "joint_lever.h"
#include "joint_solver.h"
#include "journal.h"
#include "manifold.h"
#include "misuse.h"
#include "world_internal.h"

#include <string.h>

#define M3_JOINT_COOKIE ((int32_t)(M3_COOKIE ^ ((int32_t)sizeof(m3JointDef) << 8) ^ 3))

m3JointDef m3JointDefaults(m3JointType type)
{
    m3JointDef def;
    memset(&def, 0, sizeof(def));
    def.type = type;
    def.localAxisA = (m3Vec3){0.0f, 0.0f, 1.0f};
    def.localAxisB = (m3Vec3){0.0f, 0.0f, 1.0f};
    def.genericMotorAxis = 255; // no motor unless chosen
    def.ratio = 1.0f;
    def.internalValue = M3_JOINT_COOKIE;
    return def;
}

// Quaternion from an orthonormal right-handed column basis
// (deterministic: Shepperd's branch on the largest diagonal).
static m3Quat QuatFromBasis(m3Vec3 t1, m3Vec3 t2, m3Vec3 axis)
{
    float m00 = t1.x, m01 = t2.x, m02 = axis.x;
    float m10 = t1.y, m11 = t2.y, m12 = axis.y;
    float m20 = t1.z, m21 = t2.z, m22 = axis.z;
    m3Quat q;
    float trace = m00 + m11 + m22;
    if (trace > 0.0f)
    {
        float s = sqrtf(trace + 1.0f) * 2.0f;
        q.w = 0.25f * s;
        q.x = (m21 - m12) / s;
        q.y = (m02 - m20) / s;
        q.z = (m10 - m01) / s;
    }
    else if (m00 > m11 && m00 > m22)
    {
        float s = sqrtf(1.0f + m00 - m11 - m22) * 2.0f;
        q.w = (m21 - m12) / s;
        q.x = 0.25f * s;
        q.y = (m01 + m10) / s;
        q.z = (m02 + m20) / s;
    }
    else if (m11 > m22)
    {
        float s = sqrtf(1.0f + m11 - m00 - m22) * 2.0f;
        q.w = (m02 - m20) / s;
        q.x = (m01 + m10) / s;
        q.y = 0.25f * s;
        q.z = (m12 + m21) / s;
    }
    else
    {
        float s = sqrtf(1.0f + m22 - m00 - m11) * 2.0f;
        q.w = (m10 - m01) / s;
        q.x = (m02 + m20) / s;
        q.y = (m12 + m21) / s;
        q.z = 0.25f * s;
    }
    return m3NormalizeQuat(q);
}

// Quaternion whose z-axis is the given unit axis, with the tangent
// basis rule fixing the other two columns.
static m3Quat QuatFromAxisZ(m3Vec3 axis)
{
    m3Vec3 t1;
    m3Vec3 t2;
    m3MakeTangentBasis(axis, &t1, &t2);
    return QuatFromBasis(t1, t2, axis);
}

// Whether the joint holds the turn about its own axis, which its two axes say nothing of.
M3_NODISCARD static bool HoldsTwist(const m3JointDef* def)
{
    return def->type == m3_prismaticJoint ||
           (def->type == m3_genericJoint && def->genericAngular[2] == m3_axisLocked);
}

// B's frame about the given axis, turned so that it lies beside A's frame as the bodies are now:
// the joint then holds the turn that they have against each other, and not one that the tangent
// basis rule chose. Where the rule's own frame lies there already it is kept to the bit, as for
// two bodies at one rotation.
static m3Quat FrameBeside(m3Quat frameA, m3Quat rotationA, m3Quat rotationB, m3Vec3 axisB)
{
    m3Quat made = QuatFromAxisZ(axisB);
    m3Vec3 inWorld = m3RotateVec3(rotationA, m3FrameAxis(frameA, 0));
    m3Vec3 x = m3InvRotateVec3(rotationB, inWorld);
    x = m3Sub3(x, m3MulSV3(m3Dot3(x, axisB), axisB));
    float length2 = m3Dot3(x, x);
    // A's x along B's axis: the two axes stand across each other, and no turn is meant.
    if (length2 < 1.0e-6f)
    {
        return made;
    }
    x = m3MulSV3(1.0f / sqrtf(length2), x);
    if (m3Dot3(x, m3FrameAxis(made, 0)) > 1.0f - 1.0e-6f)
    {
        return made;
    }
    return QuatFromBasis(x, m3Cross3(axisB, x), axisB);
}

int32_t m3JointSlot(const m3World* world, m3JointId jointId)
{
    int32_t index = jointId.index1 - 1;
    if (world == NULL || !m3IdPoolValid(&world->joints.jointPool, index, jointId.generation))
    {
        return -1;
    }
    return index;
}

// Joint geometry derived from the bodies' create poses before a slot is
// taken, so a refused geometry leaks nothing.
typedef struct JointBake
{
    float pulleyLen1;
    float pulleyLen2;
    m3Quat wheelQA;
    m3Quat wheelQB;
} JointBake;

// A gear needs real axes and a real ratio.
static m3Result GearDefCheck(const m3JointDef* def)
{
    return m3BothChecks(m3CheckValid(m3FiniteV3(def->localAxisA) && m3FiniteV3(def->localAxisB) &&
                                     m3Dot3(def->localAxisA, def->localAxisA) > 1.0e-8f &&
                                     m3Dot3(def->localAxisB, def->localAxisB) > 1.0e-8f &&
                                     def->ratio != 0.0f),
                        m3CheckWithin(def->ratio, M3_RATIO_LIMIT));
}

// The rope lengths from each anchor to its ground pulley at create. A
// rope end on its pulley has no direction and refuses.
static m3Result BakePulley(const m3World* world, const m3JointDef* def, int32_t bodyA,
                           int32_t bodyB, JointBake* bake)
{
    m3Result result =
        m3BothChecks(m3CheckPosition(def->groundAnchorA), m3CheckPosition(def->groundAnchorB));
    result = m3BothChecks(result, m3CheckPositive(def->ratio, M3_RATIO_LIMIT));
    result = m3BothChecks(
        result, m3BothChecks(m3CheckLocalV3(def->localAnchorA), m3CheckLocalV3(def->localAnchorB)));
    if (result != m3_success)
    {
        return result;
    }
    const m3Transform* xfA = &world->bodies.transforms[bodyA];
    const m3Transform* xfB = &world->bodies.transforms[bodyB];
    m3Vec3 aA = m3RotateVec3(xfA->q, def->localAnchorA);
    m3Vec3 aB = m3RotateVec3(xfB->q, def->localAnchorB);
    m3Vec3 u1 = {(float)(xfA->p.x + (double)aA.x - def->groundAnchorA.x),
                 (float)(xfA->p.y + (double)aA.y - def->groundAnchorA.y),
                 (float)(xfA->p.z + (double)aA.z - def->groundAnchorA.z)};
    m3Vec3 u2 = {(float)(xfB->p.x + (double)aB.x - def->groundAnchorB.x),
                 (float)(xfB->p.y + (double)aB.y - def->groundAnchorB.y),
                 (float)(xfB->p.z + (double)aB.z - def->groundAnchorB.z)};
    bake->pulleyLen1 = m3Length3(u1);
    bake->pulleyLen2 = m3Length3(u2);
    return m3CheckValid(m3FiniteF(bake->pulleyLen1) && m3FiniteF(bake->pulleyLen2) &&
                        bake->pulleyLen1 > 1.0e-3f && bake->pulleyLen2 > 1.0e-3f);
}

// The wheel frame: x is the suspension axis (from A), z the axle
// captured from B's world image and snapped exactly perpendicular. An
// axle along the strut is not a wheel and refuses.
M3_NODISCARD static bool BakeWheel(const m3World* world, const m3JointDef* def, int32_t bodyA,
                                   int32_t bodyB, JointBake* bake)
{
    const m3Transform* xfA = &world->bodies.transforms[bodyA];
    const m3Transform* xfB = &world->bodies.transforms[bodyB];
    m3Vec3 susp = m3Normalize3(def->localAxisA);
    m3Vec3 axleWorld = m3RotateVec3(xfB->q, m3Normalize3(def->localAxisB));
    m3Quat conjA = {-xfA->q.x, -xfA->q.y, -xfA->q.z, xfA->q.w};
    m3Vec3 axleA = m3RotateVec3(conjA, axleWorld);
    float skew = m3Dot3(axleA, susp);
    if (skew > 0.1f || skew < -0.1f)
    {
        return false;
    }
    m3Vec3 z = m3Normalize3(m3Sub3(axleA, m3MulSV3(skew, susp)));
    m3Vec3 y = m3Cross3(z, susp); // x cross y = z, right-handed
    bake->wheelQA = QuatFromBasis(susp, y, z);
    m3Quat conjB = {-xfB->q.x, -xfB->q.y, -xfB->q.z, xfB->q.w};
    bake->wheelQB = m3NormalizeQuat(m3MulQuat(conjB, m3MulQuat(xfA->q, bake->wheelQA)));
    return true;
}

M3_NODISCARD static bool AxesReal(const m3JointDef* def)
{
    return m3Dot3(def->localAxisA, def->localAxisA) > 0.0f &&
           m3Dot3(def->localAxisB, def->localAxisB) > 0.0f;
}

// Sane modes and finite ordered limits on every axis. At most one
// angular axis is limited, and only when the other two are both locked
// or both free.
M3_NODISCARD static bool GenericAxesValid(const m3JointDef* def)
{
    int32_t limitedAngular = 0;
    int32_t lockedAngular = 0;
    int32_t freeAngular = 0;
    for (int32_t k = 0; k < 3; ++k)
    {
        if (def->genericLinear[k] < m3_axisLocked || def->genericLinear[k] > m3_axisLimited ||
            def->genericAngular[k] < m3_axisLocked || def->genericAngular[k] > m3_axisLimited)
        {
            return false;
        }
        if (def->genericLinear[k] == m3_axisLimited &&
            !(m3FiniteF(def->genericLinearLower[k]) && m3FiniteF(def->genericLinearUpper[k]) &&
              def->genericLinearLower[k] <= def->genericLinearUpper[k]))
        {
            return false;
        }
        if (def->genericAngular[k] == m3_axisLimited &&
            !(m3FiniteF(def->genericAngularLower[k]) && m3FiniteF(def->genericAngularUpper[k]) &&
              def->genericAngularLower[k] <= def->genericAngularUpper[k]))
        {
            return false;
        }
        limitedAngular += def->genericAngular[k] == m3_axisLimited ? 1 : 0;
        lockedAngular += def->genericAngular[k] == m3_axisLocked ? 1 : 0;
        freeAngular += def->genericAngular[k] == m3_axisFree ? 1 : 0;
    }
    return limitedAngular == 0 || (limitedAngular == 1 && (lockedAngular == 2 || freeAngular == 2));
}

// The generic contract: valid axes, at most one motor and only on an
// axis that can move, and a joint frame with real axes.
M3_NODISCARD static bool GenericDefValid(const m3JointDef* def)
{
    if (!GenericAxesValid(def) || !AxesReal(def))
    {
        return false;
    }
    for (int32_t i = 0; i < 3; ++i)
    {
        if (!m3FiniteF(def->genericLinearLower[i]) || !m3FiniteF(def->genericLinearUpper[i]) ||
            !m3FiniteF(def->genericAngularLower[i]) || !m3FiniteF(def->genericAngularUpper[i]))
        {
            return false;
        }
    }
    if (def->genericMotorAxis == 255)
    {
        return true;
    }
    if (def->genericMotorAxis > 5 || !m3FiniteF(def->motorSpeed) ||
        !m3FiniteF(def->maxMotorEffort) || def->maxMotorEffort < 0.0f)
    {
        return false;
    }
    m3AxisMode mode = def->genericMotorAxis < 3 ? def->genericLinear[def->genericMotorAxis]
                                                : def->genericAngular[def->genericMotorAxis - 3];
    return mode != m3_axisLocked;
}

// The distance contract: an explicit range (a rod has equal bounds), a
// spring rest length, and neither a limit nor a motor.
M3_NODISCARD static bool DistanceDefValid(const m3JointDef* def)
{
    return !def->enableLimit && !def->enableMotor &&
           m3DistanceLengthsFit(def->minLength, def->maxLength) &&
           m3DistanceRestLengthFits(def->length);
}

M3_NODISCARD static bool UnitZ(m3Vec3 v)
{
    return m3UnusedF(v.x) && m3UnusedF(v.y) && v.z == 1.0f;
}

// Generic joint modes pack two bits per axis: linear in bits 0..5,
// angular in bits 6..11, the motor axis in bits 12..15.
static uint16_t GenericModes(const m3JointDef* def)
{
    uint16_t packed = 0;
    for (int32_t k = 0; k < 3; ++k)
    {
        packed |= (uint16_t)(def->genericLinear[k] & 3) << (2 * k);
        packed |= (uint16_t)(def->genericAngular[k] & 3) << (6 + 2 * k);
    }
    packed |= (uint16_t)(def->genericMotorAxis == 255 ? 15 : def->genericMotorAxis) << 12;
    return packed;
}

static m3GenericSprings GenericSprings(const m3JointDef* def)
{
    m3GenericSprings springs;
    memcpy(springs.hertz, def->genericSpringHertz, sizeof(springs.hertz));
    memcpy(springs.dampingRatio, def->genericSpringDampingRatio, sizeof(springs.dampingRatio));
    memcpy(springs.target, def->genericTarget, sizeof(springs.target));
    return springs;
}

static m3GenericLimitSoftness GenericLimitSoftness(const m3JointDef* def)
{
    m3GenericLimitSoftness soft;
    memcpy(soft.hertz, def->genericLimitHertz, sizeof(soft.hertz));
    memcpy(soft.dampingRatio, def->genericLimitDampingRatio, sizeof(soft.dampingRatio));
    return soft;
}

// Whether the generic joint's fields keep their defaults: locked axes, no
// ranges, no springs, rigid limits and no motor axis.
M3_NODISCARD static bool GenericFieldsDefault(const m3JointDef* def)
{
    if (def->genericMotorAxis != 255 || def->genericSpring != 0)
    {
        return false;
    }
    for (int32_t a = 0; a < 6; ++a)
    {
        if (!m3UnusedF(def->genericSpringHertz[a]) ||
            !m3UnusedF(def->genericSpringDampingRatio[a]) || !m3UnusedF(def->genericTarget[a]) ||
            !m3UnusedF(def->genericLimitHertz[a]) || !m3UnusedF(def->genericLimitDampingRatio[a]))
        {
            return false;
        }
    }
    for (int32_t k = 0; k < 3; ++k)
    {
        if (def->genericLinear[k] != m3_axisLocked || def->genericAngular[k] != m3_axisLocked ||
            !m3UnusedF(def->genericLinearLower[k]) || !m3UnusedF(def->genericLinearUpper[k]) ||
            !m3UnusedF(def->genericAngularLower[k]) || !m3UnusedF(def->genericAngularUpper[k]))
        {
            return false;
        }
    }
    return true;
}

// Whether every field the def's type has no public def field for keeps its
// m3JointDefaults value, as each create's conversion leaves it
// (src/joint_create.c). Replay hands m3CreateJointInternal raw journal
// bytes, so without this a create op could give a type a part it has no
// field for: a motor on a ball joint, a cone on a hinge.
M3_NODISCARD static bool JointDefFieldsFit(const m3JointDef* def)
{
    m3JointType t = def->type;
    uint8_t type = (uint8_t)t;
    bool anchors = t != m3_filterJoint && t != m3_gearJoint;
    bool axes = t == m3_sphericalJoint || t == m3_revoluteJoint || t == m3_prismaticJoint ||
                t == m3_genericJoint || t == m3_wheelJoint || t == m3_parallelJoint ||
                t == m3_gearJoint;
    bool ratio = t == m3_gearJoint || t == m3_pulleyJoint;
    return (anchors || (m3UnusedV3(def->localAnchorA) && m3UnusedV3(def->localAnchorB))) &&
           (axes || (UnitZ(def->localAxisA) && UnitZ(def->localAxisB))) &&
           (m3JointHasLimits(type) ||
            (!def->enableLimit && m3UnusedF(def->lowerLimit) && m3UnusedF(def->upperLimit))) &&
           (m3JointHasMotor(type) ||
            (!def->enableMotor && m3UnusedF(def->motorSpeed) && m3UnusedF(def->maxMotorEffort))) &&
           (m3JointHasSpring(type) || (!def->enableSpring && m3UnusedF(def->springHertz) &&
                                       m3UnusedF(def->springDampingRatio))) &&
           (t == m3_sphericalJoint || (!def->enableCone && m3UnusedF(def->coneAngle))) &&
           (t != m3_filterJoint || !def->enableConnectedCollision) &&
           (t == m3_genericJoint || GenericFieldsDefault(def)) && (ratio || def->ratio == 1.0f) &&
           (t == m3_pulleyJoint ||
            (m3UnusedPos3(def->groundAnchorA) && m3UnusedPos3(def->groundAnchorB))) &&
           (t == m3_motorJoint || (m3UnusedF(def->maxForce) && m3UnusedF(def->maxTorque))) &&
           (t == m3_distanceJoint ||
            (m3UnusedF(def->minLength) && m3UnusedF(def->maxLength) && m3UnusedF(def->length)));
}

// The whole def contract in one place: known type, real axes where the
// type needs them, the generic and distance rules, and finite, ordered
// fields. m3CreateJointFromDef runs it before resolving the bodies, and
// m3CreateJointInternal runs it again for replay.
static m3Result JointDefCheck(const m3JointDef* def)
{
    if (def->internalValue != M3_JOINT_COOKIE || def->type < 0 ||
        def->type > (int32_t)m3_pulleyJoint)
    {
        return m3_errorInvalid;
    }
    bool typeValid = JointDefFieldsFit(def);
    m3Result springs = m3_success;
    switch (def->type)
    {
    case m3_revoluteJoint:
    case m3_prismaticJoint:
    case m3_wheelJoint:
    case m3_parallelJoint:
        typeValid = typeValid && AxesReal(def);
        break;
    case m3_genericJoint:
        typeValid = typeValid && GenericDefValid(def);
        if (typeValid)
        {
            m3GenericSprings values = GenericSprings(def);
            m3GenericLimitSoftness soft = GenericLimitSoftness(def);
            springs =
                m3BothChecks(m3GenericSpringsCheck(GenericModes(def), def->genericSpring, &values),
                             m3GenericLimitSoftnessCheck(GenericModes(def), &soft));
        }
        break;
    case m3_distanceJoint:
        typeValid = typeValid && DistanceDefValid(def);
        break;
    default:
        break;
    }
    bool motorJoint = def->type == (int32_t)m3_motorJoint;
    m3Result result =
        m3CheckValid(typeValid && m3FiniteV3(def->localAxisA) && m3FiniteV3(def->localAxisB) &&
                     m3SphericalConeFits(def->coneAngle) &&
                     !(def->enableCone && def->type != (int32_t)m3_sphericalJoint) &&
                     m3FiniteF(def->lowerLimit) && m3FiniteF(def->upperLimit) &&
                     !(def->enableLimit && def->lowerLimit > def->upperLimit));
    result = m3BothChecks(
        result, m3BothChecks(m3CheckLocalV3(def->localAnchorA), m3CheckLocalV3(def->localAnchorB)));
    result = m3BothChecks(result, m3JointMotorCheck(def->motorSpeed, def->maxMotorEffort));
    // The spring on the types that take one, as SetSpringHertz and
    // SetSpringDampingRatio take it; no other type switches one on.
    if (m3JointHasSpring((uint8_t)def->type))
    {
        result =
            m3BothChecks(result, m3JointSpringCheck(def->enableSpring ? 1 : 0, def->springHertz,
                                                    def->springDampingRatio));
    }
    else
    {
        result = m3BothChecks(result, m3CheckValid(!def->enableSpring));
    }
    if (motorJoint)
    {
        // The budgets ride the limit slot, so they take its check.
        result =
            m3BothChecks(result, m3JointLimitsCheck(def->type, 0, def->maxForce, def->maxTorque));
    }
    return m3BothChecks(result, springs);
}

// The type whitelist and the geometry walls live here, not only in the
// public wall, because replay hands m3CreateJointInternal raw journal
// bytes: a flipped type byte must refuse instead of minting a joint no
// solver branch owns.
static m3Result BakeJointDef(const m3World* world, const m3JointDef* def, int32_t bodyA,
                             int32_t bodyB, JointBake* bake)
{
    bake->pulleyLen1 = 0.0f;
    bake->pulleyLen2 = 0.0f;
    bake->wheelQA = (m3Quat){0.0f, 0.0f, 0.0f, 1.0f};
    bake->wheelQB = (m3Quat){0.0f, 0.0f, 0.0f, 1.0f};
    switch (def->type)
    {
    case m3_gearJoint:
        return GearDefCheck(def);
    case m3_pulleyJoint:
        return BakePulley(world, def, bodyA, bodyB, bake);
    case m3_wheelJoint:
        return m3CheckValid(BakeWheel(world, def, bodyA, bodyB, bake));
    default:
        return m3CheckValid(def->type >= 0 && def->type <= (int32_t)m3_pulleyJoint);
    }
}

// The joint frames. A weld or servo stores frames that coincide at the
// create pose (frameA identity, frameB = conj(qB0) * qA0), so the
// rotation lock drives the live relative rotation back to identity.
// Distance, pulley and filter joints use no frames and keep identity. A
// joint that holds the turn about its axis holds the one of the create pose.
static void InitJointFrames(m3World* world, int32_t index, const m3JointDef* def,
                            const JointBake* bake)
{
    m3Joints* j = &world->joints;
    m3Quat identity = {0.0f, 0.0f, 0.0f, 1.0f};
    j->jointFrameQA[index] = identity;
    j->jointFrameQB[index] = identity;
    switch (def->type)
    {
    case m3_weldJoint:
    case m3_motorJoint:
    {
        const m3Transform* xfA = &world->bodies.transforms[j->jointBodyA[index]];
        const m3Transform* xfB = &world->bodies.transforms[j->jointBodyB[index]];
        m3Quat conjB = {-xfB->q.x, -xfB->q.y, -xfB->q.z, xfB->q.w};
        j->jointFrameQB[index] = m3NormalizeQuat(m3MulQuat(conjB, xfA->q));
        break;
    }
    case m3_distanceJoint:
    case m3_pulleyJoint:
    case m3_filterJoint:
        break;
    case m3_wheelJoint:
        // The spin angle and the collinearity error both start at zero.
        j->jointFrameQA[index] = bake->wheelQA;
        j->jointFrameQB[index] = bake->wheelQB;
        break;
    default:
    {
        m3Vec3 axisB = m3Normalize3(def->localAxisB);
        j->jointFrameQA[index] = QuatFromAxisZ(m3Normalize3(def->localAxisA));
        j->jointFrameQB[index] =
            HoldsTwist(def) ? FrameBeside(j->jointFrameQA[index],
                                          world->bodies.transforms[j->jointBodyA[index]].q,
                                          world->bodies.transforms[j->jointBodyB[index]].q, axisB)
                            : QuatFromAxisZ(axisB);
        break;
    }
    }
}

// The servo's default aim is the create pose: the anchor gap in A's
// frame, so a fresh servo holds where it was built.
static m3Vec3 ServoCreateGap(const m3World* world, const m3JointDef* def, int32_t bodyA,
                             int32_t bodyB)
{
    const m3Transform* xfA = &world->bodies.transforms[bodyA];
    const m3Transform* xfB = &world->bodies.transforms[bodyB];
    m3Vec3 aA = m3RotateVec3(xfA->q, def->localAnchorA);
    m3Vec3 aB = m3RotateVec3(xfB->q, def->localAnchorB);
    m3Vec3 gap = {(float)(xfB->p.x + (double)aB.x - xfA->p.x - (double)aA.x),
                  (float)(xfB->p.y + (double)aB.y - xfA->p.y - (double)aA.y),
                  (float)(xfB->p.z + (double)aB.z - xfA->p.z - (double)aA.z)};
    m3Quat conjA = {-xfA->q.x, -xfA->q.y, -xfA->q.z, xfA->q.w};
    return m3RotateVec3(conjA, gap);
}

// The motor, limit and ground slots. The spherical keeps its cone angle
// in limits.z. The motor joint keeps its aim in the motor slot and its
// budgets in the limit slot, the distance joint its length range in the
// limit slot, and the gear and the pulley reuse the motor and limit
// slots; each is written after the generic values on purpose.
static void InitJointSlots(m3World* world, int32_t index, const m3JointDef* def,
                           const JointBake* bake)
{
    m3Joints* j = &world->joints;
    int32_t bodyA = j->jointBodyA[index];
    int32_t bodyB = j->jointBodyB[index];
    j->jointMotor[index] = (m3Vec3){def->motorSpeed, def->maxMotorEffort, 0.0f};
    if (def->type == (int32_t)m3_motorJoint)
    {
        j->jointMotor[index] = ServoCreateGap(world, def, bodyA, bodyB);
    }
    j->jointGroundA[index] = (m3Pos3){0.0, 0.0, 0.0};
    j->jointGroundB[index] = (m3Pos3){0.0, 0.0, 0.0};
    j->jointLimits[index] = (m3Vec3){def->lowerLimit, def->upperLimit, def->coneAngle};
    if (def->type == (int32_t)m3_motorJoint)
    {
        // The servo's force and torque budgets ride its limit slot.
        j->jointLimits[index].x = def->maxForce;
        j->jointLimits[index].y = def->maxTorque;
    }
    else if (def->type == (int32_t)m3_distanceJoint)
    {
        // The length range rides the limit slot, always on, and the
        // spring's rest length the cone slot.
        j->jointLimits[index] = (m3Vec3){def->minLength, def->maxLength, def->length};
    }
    if (def->type == (int32_t)m3_gearJoint)
    {
        // Each body's spin about its own gear axis at create, and the
        // ratio: the solver holds (phiA - phiA0) + ratio * (phiB - phiB0).
        j->jointMotor[index] = (m3Vec3){
            m3GearSpin(world->bodies.transforms[bodyA].q, j->jointFrameQA[index]),
            m3GearSpin(world->bodies.transforms[bodyB].q, j->jointFrameQB[index]), def->ratio};
    }
    else if (def->type == (int32_t)m3_pulleyJoint)
    {
        // The rope law: length1 + ratio * length2 at create is the constant.
        j->jointGroundA[index] = def->groundAnchorA;
        j->jointGroundB[index] = def->groundAnchorB;
        j->jointMotor[index] = (m3Vec3){0.0f, 0.0f, def->ratio};
        j->jointLimits[index].z = bake->pulleyLen1 + def->ratio * bake->pulleyLen2;
    }
}

static void InitGenericJoint(m3World* world, int32_t index, const m3JointDef* def)
{
    m3Joints* j = &world->joints;
    j->jointGenericModes[index] = GenericModes(def);
    j->jointGenSpringOn[index] = def->genericSpring;
    j->jointGenSprings[index] = GenericSprings(def);
    j->jointGenLimitSoft[index] = GenericLimitSoftness(def);
    j->jointGenLinLower[index] = (m3Vec3){def->genericLinearLower[0], def->genericLinearLower[1],
                                          def->genericLinearLower[2]};
    j->jointGenLinUpper[index] = (m3Vec3){def->genericLinearUpper[0], def->genericLinearUpper[1],
                                          def->genericLinearUpper[2]};
    j->jointGenAngLower[index] = (m3Vec3){def->genericAngularLower[0], def->genericAngularLower[1],
                                          def->genericAngularLower[2]};
    j->jointGenAngUpper[index] = (m3Vec3){def->genericAngularUpper[0], def->genericAngularUpper[1],
                                          def->genericAngularUpper[2]};
}

int32_t m3CreateJointInternal(m3World* world, const m3JointDef* def, int32_t bodyA, int32_t bodyB)
{
    // The def contract and the body pair are checked here, not only in
    // m3CreateJointFromDef, because replay hands this function raw journal
    // bytes.
    // A joint between two immovable bodies is inert and refuses, and so
    // does one whose bodies' masses would pass its lever ratio.
    JointBake bake;
    m3Result result = m3BothChecks(
        JointDefCheck(def),
        m3CheckValid(bodyA != bodyB && (world->bodies.types[bodyA] == (uint8_t)m3_dynamicBody ||
                                        world->bodies.types[bodyB] == (uint8_t)m3_dynamicBody)));
    if (result == m3_success)
    {
        result = BakeJointDef(world, def, bodyA, bodyB, &bake);
    }
    if (result != m3_success)
    {
        return (int32_t)result;
    }
    m3LeverBody leverA = m3LeverBodyOf(world, bodyA);
    m3LeverBody leverB = m3LeverBodyOf(world, bodyB);
    if (!m3LeverFits((uint8_t)def->type, &leverA, def->localAnchorA, &leverB, def->localAnchorB))
    {
        return M3_CREATE_HELD; // the bodies' masses decide it: no misuse
    }
    int32_t index = m3IdPoolAlloc(&world->joints.jointPool);
    if (index < 0)
    {
        return M3_CREATE_FULL; // exhausted: loud at the caller
    }
    m3Joints* j = &world->joints;
    m3Vec3 zero = {0.0f, 0.0f, 0.0f};
    j->jointType[index] = (uint8_t)def->type;
    j->jointBodyA[index] = bodyA;
    j->jointBodyB[index] = bodyB;
    j->jointLocalA[index] = def->localAnchorA;
    j->jointLocalB[index] = def->localAnchorB;
    j->jointConnectedCollision[index] = def->enableConnectedCollision ? 1 : 0;
    j->jointImpulse[index] = zero;
    j->jointPerpImpulse[index] = zero;
    j->jointLimitImpulse[index] = zero;
    j->jointAngularImpulse[index] = zero;
    bool limited = def->enableLimit || def->type == (int32_t)m3_distanceJoint;
    bool sprung = m3JointHasSpring((uint8_t)def->type);
    j->jointFlags[index] =
        (uint8_t)((limited ? M3_JOINT_LIMIT : 0u) | (def->enableMotor ? M3_JOINT_MOTOR : 0u) |
                  (def->enableCone ? M3_JOINT_CONE : 0u) |
                  (sprung && def->enableSpring ? M3_JOINT_SPRING : 0u));
    j->jointBreak[index] = zero; // unbreakable
    j->jointSpring[index] =
        sprung ? (m3Vec3){def->springHertz, def->springDampingRatio, 0.0f} : zero;
    j->jointTargetScalar[index] = 0.0f;
    j->jointTargetQ[index] = (m3Quat){0.0f, 0.0f, 0.0f, 1.0f};
    j->jointSpringImpulse[index] = zero;
    j->jointGenericModes[index] = 0;
    j->jointGenSpringOn[index] = 0;
    memset(&j->jointGenSprings[index], 0, sizeof(m3GenericSprings));
    memset(&j->jointGenLimitSoft[index], 0, sizeof(m3GenericLimitSoftness));
    j->jointGenLinLower[index] = zero;
    j->jointGenLinUpper[index] = zero;
    j->jointGenAngLower[index] = zero;
    j->jointGenAngUpper[index] = zero;
    InitJointFrames(world, index, def, &bake);
    InitJointSlots(world, index, def, &bake);
    if (def->type == (int32_t)m3_genericJoint)
    {
        InitGenericJoint(world, index, def);
    }
    // Push onto both bodies' joint lists; replay recreates in the same
    // order. A new joint wakes both sides.
    j->jointNextA[index] = j->bodyJointHead[bodyA];
    j->bodyJointHead[bodyA] = index;
    j->jointNextB[index] = j->bodyJointHead[bodyB];
    j->bodyJointHead[bodyB] = index;
    m3WakeIfDynamic(world, bodyA);
    m3WakeIfDynamic(world, bodyB);
    return index;
}

// Unlink from one body's list (the list is threaded through nextA
// for joints where the body plays A and nextB where it plays B).
static void UnlinkJoint(m3World* world, int32_t body, int32_t index)
{
    int32_t* cursor = &world->joints.bodyJointHead[body];
    while (*cursor != -1)
    {
        int32_t j = *cursor;
        if (j == index)
        {
            *cursor = world->joints.jointBodyA[j] == body ? world->joints.jointNextA[j]
                                                          : world->joints.jointNextB[j];
            return;
        }
        cursor = world->joints.jointBodyA[j] == body ? &world->joints.jointNextA[j]
                                                     : &world->joints.jointNextB[j];
    }
}

static void DropLoad(m3Joints* joints, int32_t j)
{
    const m3Vec3 zero = {0.0f, 0.0f, 0.0f};
    joints->jointImpulse[j] = zero;
    joints->jointPerpImpulse[j] = zero;
    joints->jointLimitImpulse[j] = zero;
    joints->jointAngularImpulse[j] = zero;
    joints->jointSpringImpulse[j] = zero;
}

void m3DropIdleLoadsOf(m3World* world, int32_t body)
{
    m3Joints* joints = &world->joints;
    for (int32_t j = joints->bodyJointHead[body]; j != -1;
         j = joints->jointBodyA[j] == body ? joints->jointNextA[j] : joints->jointNextB[j])
    {
        if (world->bodies.types[joints->jointBodyA[j]] != (uint8_t)m3_dynamicBody &&
            world->bodies.types[joints->jointBodyB[j]] != (uint8_t)m3_dynamicBody)
        {
            DropLoad(joints, j);
        }
    }
}

void m3RestartJointsOf(m3World* world, int32_t body)
{
    m3Joints* joints = &world->joints;
    for (int32_t j = joints->bodyJointHead[body]; j != -1;
         j = joints->jointBodyA[j] == body ? joints->jointNextA[j] : joints->jointNextB[j])
    {
        DropLoad(joints, j);
        int32_t other =
            joints->jointBodyA[j] == body ? joints->jointBodyB[j] : joints->jointBodyA[j];
        if (world->bodies.types[other] == (uint8_t)m3_dynamicBody)
        {
            world->bodies.awake[other] = 1;
            world->bodies.sleepTimes[other] = 0.0f;
        }
    }
}

void m3DestroyJointInternal(m3World* world, int32_t index)
{
    int32_t bodyA = world->joints.jointBodyA[index];
    int32_t bodyB = world->joints.jointBodyB[index];
    UnlinkJoint(world, bodyA, index);
    UnlinkJoint(world, bodyB, index);
    if (world->bodies.types[bodyA] == (uint8_t)m3_dynamicBody &&
        world->bodies.bodyPool.alive[bodyA] != 0)
    {
        world->bodies.awake[bodyA] = 1;
        world->bodies.sleepTimes[bodyA] = 0.0f;
    }
    if (world->bodies.types[bodyB] == (uint8_t)m3_dynamicBody &&
        world->bodies.bodyPool.alive[bodyB] != 0)
    {
        world->bodies.awake[bodyB] = 1;
        world->bodies.sleepTimes[bodyB] = 0.0f;
    }
    world->joints.jointType[index] = 0;
    world->joints.jointBodyA[index] = -1;
    world->joints.jointBodyB[index] = -1;
    world->joints.jointLocalA[index] = (m3Vec3){0.0f, 0.0f, 0.0f};
    world->joints.jointLocalB[index] = (m3Vec3){0.0f, 0.0f, 0.0f};
    world->joints.jointConnectedCollision[index] = 0;
    world->joints.jointImpulse[index] = (m3Vec3){0.0f, 0.0f, 0.0f};
    world->joints.jointPerpImpulse[index] = (m3Vec3){0.0f, 0.0f, 0.0f};
    world->joints.jointLimitImpulse[index] = (m3Vec3){0.0f, 0.0f, 0.0f};
    world->joints.jointAngularImpulse[index] = (m3Vec3){0.0f, 0.0f, 0.0f};
    world->joints.jointFrameQA[index] = m3MakeIdentityQuat();
    world->joints.jointFrameQB[index] = m3MakeIdentityQuat();
    world->joints.jointFlags[index] = 0;
    world->joints.jointMotor[index] = (m3Vec3){0.0f, 0.0f, 0.0f};
    world->joints.jointBreak[index] = (m3Vec3){0.0f, 0.0f, 0.0f};
    world->joints.jointSpring[index] = (m3Vec3){0.0f, 0.0f, 0.0f};
    world->joints.jointTargetScalar[index] = 0.0f;
    world->joints.jointTargetQ[index] = (m3Quat){0.0f, 0.0f, 0.0f, 1.0f};
    world->joints.jointSpringImpulse[index] = (m3Vec3){0.0f, 0.0f, 0.0f};
    world->joints.jointLimits[index] = (m3Vec3){0.0f, 0.0f, 0.0f};
    world->joints.jointGenericModes[index] = 0;
    world->joints.jointGenSpringOn[index] = 0;
    memset(&world->joints.jointGenSprings[index], 0, sizeof(m3GenericSprings));
    memset(&world->joints.jointGenLimitSoft[index], 0, sizeof(m3GenericLimitSoftness));
    world->joints.jointGenLinLower[index] = (m3Vec3){0.0f, 0.0f, 0.0f};
    world->joints.jointGenLinUpper[index] = (m3Vec3){0.0f, 0.0f, 0.0f};
    world->joints.jointGenAngLower[index] = (m3Vec3){0.0f, 0.0f, 0.0f};
    world->joints.jointGenAngUpper[index] = (m3Vec3){0.0f, 0.0f, 0.0f};
    world->joints.jointGroundA[index] = (m3Pos3){0.0, 0.0, 0.0};
    world->joints.jointGroundB[index] = (m3Pos3){0.0, 0.0, 0.0};
    world->joints.jointNextA[index] = -1;
    world->joints.jointNextB[index] = -1;
    m3IdPoolFree(&world->joints.jointPool, index);
}

m3Result m3CreateJointFromDef(m3World* world, const m3JointDef* def, m3JointId* jointOut)
{
    if (jointOut == NULL)
    {
        return m3Refuse(world, m3_errorInvalid);
    }
    *jointOut = m3_nullJointId;
    if (m3WorldBusy(world))
    {
        return m3Refuse(world, m3_errorBusy);
    }
    if (world == NULL || def == NULL)
    {
        return m3Refuse(world, m3_errorInvalid);
    }
    m3Result checked = JointDefCheck(def);
    if (checked != m3_success)
    {
        return m3Refuse(world, checked);
    }
    int32_t bodyA = m3BodySlot(world, def->bodyIdA);
    int32_t bodyB = m3BodySlot(world, def->bodyIdB);
    if (bodyA < 0 || bodyB < 0)
    {
        return m3Refuse(world,
                        m3MissingId(world, bodyA < 0 ? def->bodyIdA.index1 : def->bodyIdB.index1));
    }
    int32_t index = m3CreateJointInternal(world, def, bodyA, bodyB);
    if (index < 0)
    {
        return m3CreateRefusal(world, index);
    }
    m3JointId id = {index + 1, world->joints.jointPool.generations[index]};
    if (world->recorder.journalActive != 0)
    {
        m3CreateJointOp record;
        memset(&record, 0, sizeof(record));
        m3JournalJointDef(&record.def, def);
        record.expected = id;
        m3JournalRecord(world, m3_opCreateJoint, &record, (int32_t)sizeof(record));
    }
    *jointOut = id;
    return m3_success;
}

static M3_NOINLINE m3Result DestroyJointWorker(m3World* world, m3JointId joint)
{
    if (m3WorldBusy(world))
    {
        return m3Refuse(world, m3_errorBusy);
    }
    int32_t index = m3JointSlot(world, joint);
    if (index < 0)
    {
        return m3Refuse(world, m3MissingId(world, joint.index1));
    }
    if (world->recorder.journalActive != 0)
    {
        m3JournalRecord(world, m3_opDestroyJoint, &joint, (int32_t)sizeof(joint));
    }
    m3DestroyJointInternal(world, index);
    return m3_success;
}

m3Result m3DestroyJoint(m3World* world, m3JointId joint)
{
    uint64_t env = m3FloatEnvEnter();
    m3Result result = DestroyJointWorker(world, joint);
    m3FloatEnvLeave(env);
    return result;
}

bool m3Joint_IsValid(const m3World* world, m3JointId joint)
{
    return m3JointSlot(world, joint) >= 0;
}

// Resolves a joint id to its slot; for a stale id, refuses and returns
// false.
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

m3JointType m3Joint_GetType(const m3World* world, m3JointId joint)
{
    int32_t index;
    return ResolveJoint(world, joint, &index) ? (m3JointType)world->joints.jointType[index]
                                              : m3_sphericalJoint;
}

static m3BodyId JointBody(const m3World* world, m3JointId jointId, bool sideB)
{
    int32_t index;
    m3BodyId id = m3_nullBodyId;
    if (ResolveJoint(world, jointId, &index))
    {
        int32_t body = sideB ? world->joints.jointBodyB[index] : world->joints.jointBodyA[index];
        id = (m3BodyId){body + 1, world->bodies.bodyPool.generations[body]};
    }
    return id;
}

m3BodyId m3Joint_GetBodyA(const m3World* world, m3JointId joint)
{
    return JointBody(world, joint, false);
}

m3BodyId m3Joint_GetBodyB(const m3World* world, m3JointId joint)
{
    return JointBody(world, joint, true);
}

void m3Joint_GetLocalAnchors(const m3World* world, m3JointId joint, m3Vec3* anchorAOut,
                             m3Vec3* anchorBOut)
{
    int32_t slot;
    bool live = ResolveJoint(world, joint, &slot);
    m3Vec3 zero = {0.0f, 0.0f, 0.0f};
    if (anchorAOut != NULL)
    {
        *anchorAOut = live ? world->joints.jointLocalA[slot] : zero;
    }
    if (anchorBOut != NULL)
    {
        *anchorBOut = live ? world->joints.jointLocalB[slot] : zero;
    }
}

void m3Joint_GetLocalFrames(const m3World* world, m3JointId joint, m3Quat* frameAOut,
                            m3Quat* frameBOut)
{
    int32_t slot;
    bool live = ResolveJoint(world, joint, &slot);
    m3Quat identity = {0.0f, 0.0f, 0.0f, 1.0f};
    if (frameAOut != NULL)
    {
        *frameAOut = live ? world->joints.jointFrameQA[slot] : identity;
    }
    if (frameBOut != NULL)
    {
        *frameBOut = live ? world->joints.jointFrameQB[slot] : identity;
    }
}

void m3PulleyJoint_GetGroundAnchors(const m3World* world, m3JointId joint, m3Pos3* groundAOut,
                                    m3Pos3* groundBOut)
{
    int32_t slot;
    bool live = ResolveJoint(world, joint, &slot);
    if (live && world->joints.jointType[slot] != (uint8_t)m3_pulleyJoint)
    {
        m3Refuse(world, m3_errorInvalid);
        live = false;
    }
    m3Pos3 origin = {0.0, 0.0, 0.0};
    if (groundAOut != NULL)
    {
        *groundAOut = live ? world->joints.jointGroundA[slot] : origin;
    }
    if (groundBOut != NULL)
    {
        *groundBOut = live ? world->joints.jointGroundB[slot] : origin;
    }
}
