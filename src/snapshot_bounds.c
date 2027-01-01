// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Restore's magnitude checks. Every value a live record holds must be
// within the bound its create, setter and replay op keep (src/core.h),
// asked through the same predicates where they exist, so a restored world
// steps within the bounds a world the API built does. The block checks
// have made every float finite.
//
// Positions are bounded by M3_POSITION_LIMIT, where creates place every
// body and soft particle and the step holds it.

#include "snapshot_bounds.h"

#include "body.h"
#include "body_state.h"
#include "joint.h"
#include "joint_solver.h"
#include "journal.h"
#include "shape.h"
#include "vehicle.h"
#include "world.h"

#include "maul3d/softbody.h"

#include <stddef.h>
#include <string.h>

#define M3_IN(field) m3InField(inc, offsetof(m3World, field))

static m3Vec3 InV3(const uint8_t* block, int32_t i)
{
    m3Vec3 v;
    memcpy(&v, block + sizeof(m3Vec3) * (size_t)i, sizeof(v));
    return v;
}

static m3Pos3 InPos(const uint8_t* block, int32_t i)
{
    m3Pos3 p;
    memcpy(&p, block + sizeof(m3Pos3) * (size_t)i, sizeof(p));
    return p;
}

M3_NODISCARD static bool InRange(float x, float lo, float hi)
{
    return x >= lo && x <= hi; // false for NaN
}

// --- The world ---------------------------------------------------------------

// The world's tuning as its setters took it, and the gust phase the step
// wraps back each time it passes a turn, which lands within a turn of it.
M3_NODISCARD static bool WorldValid(const m3Incoming* inc)
{
    m3Vec3 gravity = InV3(M3_IN(gravity), 0);
    m3Vec3 windDir = InV3(M3_IN(windDir), 0);
    return (m3GravityCheck(gravity) == m3_success) &&
           (m3ContactTuningCheck(m3InF32(M3_IN(contactHertz), 0),
                                 m3InF32(M3_IN(contactDampingRatio), 0),
                                 m3InF32(M3_IN(contactPushMaxSpeed), 0)) == m3_success) &&
           m3InF32(M3_IN(restitutionThreshold), 0) >= 0.0f &&
           (m3SpeedCapCheck(m3InF32(M3_IN(maximumLinearSpeed), 0)) == m3_success) &&
           (m3SpeedCapCheck(m3InF32(M3_IN(maximumAngularSpeed), 0)) == m3_success) &&
           m3InF32(M3_IN(hitEventThreshold), 0) >= 0.0f &&
           (m3WindCheck(windDir, m3InF32(M3_IN(windSpeed), 0), m3InF32(M3_IN(windGustHertz), 0),
                        m3InF32(M3_IN(windGustScale), 0)) == m3_success) &&
           (m3InF32(M3_IN(windSpeed), 0) == 0.0f ||
            m3AbsF(m3Dot3(windDir, windDir) - 1.0f) <= 1.0e-5f) &&
           m3WithinF(m3InF32(M3_IN(windPhase), 0), 4.0f * M3_PI) &&
           m3WindDragCheck(m3InF32(M3_IN(windDrag), 0)) == m3_success;
}

// --- Bodies and shapes ---------------------------------------------------------

// A live body's position within reach, its velocities by its type, its
// scales and damping, the force and torque it holds for the step, its
// sleep threshold, positive since create and the setter store the
// default for zero, the time it has spent below it, and a servo target
// within reach of a kinematic body.
M3_NODISCARD static bool BodiesValid(const m3Incoming* inc)
{
    const uint8_t* alive = M3_IN(bodies.bodyPool.alive);
    const uint8_t* types = M3_IN(bodies.types);
    const uint8_t* poses = M3_IN(bodies.transforms);
    const uint8_t* linear = M3_IN(bodies.linearVelocities);
    const uint8_t* angular = M3_IN(bodies.angularVelocities);
    const uint8_t* gravityScales = M3_IN(bodies.gravityScales);
    const uint8_t* linearDamping = M3_IN(bodies.linearDamping);
    const uint8_t* angularDamping = M3_IN(bodies.angularDamping);
    const uint8_t* forces = M3_IN(bodies.bodyForce);
    const uint8_t* torques = M3_IN(bodies.bodyTorque);
    const uint8_t* sleepThresholds = M3_IN(bodies.bodySleepThreshold);
    const uint8_t* sleepTimes = M3_IN(bodies.sleepTimes);
    const uint8_t* moves = M3_IN(bodies.stillMoves);
    const uint8_t* turns = M3_IN(bodies.stillTurns);
    const uint8_t* hasTarget = M3_IN(bodies.bodyHasTarget);
    const uint8_t* targets = M3_IN(bodies.bodyTarget);
    for (int32_t b = 0; b < m3InUsed(inc, m3_pool_body); ++b)
    {
        if (alive[b] == 0)
        {
            continue;
        }
        m3Transform pose;
        memcpy(&pose, poses + sizeof(m3Transform) * (size_t)b, sizeof(pose));
        if (!m3BoundedPos3(pose.p) ||
            m3BodyVelocityCheck(types[b], InV3(linear, b)) != m3_success ||
            m3BodySpinCheck(types[b], InV3(angular, b)) != m3_success ||
            m3BodyParamCheck(m3_bodyParamGravityScale, m3InF32(gravityScales, b)) != m3_success ||
            m3BodyParamCheck(m3_bodyParamLinearDamping, m3InF32(linearDamping, b)) != m3_success ||
            m3BodyParamCheck(m3_bodyParamAngularDamping, m3InF32(angularDamping, b)) !=
                m3_success ||
            !m3WithinV3(InV3(forces, b), M3_FORCE_LIMIT) ||
            !m3WithinV3(InV3(torques, b), M3_FORCE_LIMIT) ||
            !(m3InF32(sleepThresholds, b) > 0.0f) || m3InF32(sleepTimes, b) < 0.0f ||
            !m3IsAtItsPlace(InV3(moves, b), InV3(turns, b), m3InF32(sleepThresholds, b)))
        {
            return false;
        }
        if (hasTarget[b] != 0)
        {
            m3Transform target;
            memcpy(&target, targets + sizeof(m3Transform) * (size_t)b, sizeof(target));
            if (!m3TargetFits(types[b], pose.p, target))
            {
                return false;
            }
        }
    }
    return true;
}

// A live shape's material and offset as its def or setters took them.
M3_NODISCARD static bool ShapesValid(const m3Incoming* inc)
{
    const uint8_t* alive = M3_IN(shapes.shapePool.alive);
    const uint8_t* density = M3_IN(shapes.shapeDensity);
    const uint8_t* friction = M3_IN(shapes.shapeFriction);
    const uint8_t* restitution = M3_IN(shapes.shapeRestitution);
    const uint8_t* rolling = M3_IN(shapes.shapeRollingResistance);
    const uint8_t* surface = M3_IN(shapes.shapeSurfaceVel);
    const uint8_t* offsets = M3_IN(shapes.shapeLocalPos);
    for (int32_t s = 0; s < m3InUsed(inc, m3_pool_shape); ++s)
    {
        if (alive[s] != 0 &&
            (!m3DensityF(m3InF32(density, s)) ||
             m3ShapeScalarCheck(m3_opSetShapeFriction, m3InF32(friction, s)) != m3_success ||
             m3ShapeScalarCheck(m3_opSetShapeRestitution, m3InF32(restitution, s)) != m3_success ||
             m3ShapeScalarCheck(m3_opSetShapeRolling, m3InF32(rolling, s)) != m3_success ||
             m3SurfaceVelocityCheck(InV3(surface, s)) != m3_success ||
             !m3LocalV3(InV3(offsets, s))))
        {
            return false;
        }
    }
    return true;
}

// --- Joints --------------------------------------------------------------------

typedef struct JointFields
{
    const uint8_t* types;
    const uint8_t* flags;
    const uint8_t* motors;
    const uint8_t* limits;
    const uint8_t* springs;
    const uint8_t* targetQ;
    const uint8_t* breaks;
    const uint8_t* groundA;
    const uint8_t* groundB;
} JointFields;

// A joint's drive by its type: a spring as its setter took it (all zeros
// until first set, then kept when switched off), and the motor, limit and
// steering slots each type uses, the gear, pulley and motor joint reusing
// them for their own values. Every other type keeps the motor slot's
// third value at its create's 0.
M3_NODISCARD static bool JointDriveValid(const JointFields* f, int32_t j)
{
    uint8_t type = f->types[j];
    uint8_t flags = f->flags[j];
    m3Vec3 motor = InV3(f->motors, j);
    m3Vec3 limits = InV3(f->limits, j);
    m3Vec3 spring = InV3(f->springs, j);
    bool never = m3JointHasSpring(type) ? spring.x == 0.0f && spring.y == 0.0f
                                        : m3UnusedF(spring.x) && m3UnusedF(spring.y);
    bool springNeverSet = (flags & M3_JOINT_SPRING) == 0 && never;
    if (!springNeverSet &&
        !m3JointSpringFits(type, (flags & M3_JOINT_SPRING) != 0, spring.x, spring.y))
    {
        return false;
    }
    if (type == (uint8_t)m3_gearJoint)
    {
        // The ratio, and each body's spin at create, which m3GearSpin
        // keeps within a half turn.
        return m3WithinF(motor.z, M3_RATIO_LIMIT) && motor.z != 0.0f && m3WithinF(motor.x, M3_PI) &&
               m3WithinF(motor.y, M3_PI);
    }
    if (type == (uint8_t)m3_motorJoint)
    {
        // The motor slot holds the aim, within the create's reach.
        return m3JointLimitsCheck(type, (flags & M3_JOINT_LIMIT) != 0, limits.x, limits.y) ==
                   m3_success &&
               m3WithinF(motor.x, M3_SERVO_AIM_LIMIT) && m3WithinF(motor.y, M3_SERVO_AIM_LIMIT) &&
               m3WithinF(motor.z, M3_SERVO_AIM_LIMIT);
    }
    if (m3JointMotorCheck(motor.x, motor.y) != m3_success)
    {
        return false;
    }
    if (type == (uint8_t)m3_pulleyJoint)
    {
        return motor.z > 0.0f && motor.z <= M3_RATIO_LIMIT && m3BoundedPos3(InPos(f->groundA, j)) &&
               m3BoundedPos3(InPos(f->groundB, j));
    }
    if (type == (uint8_t)m3_wheelJoint)
    {
        m3Quat steer;
        memcpy(&steer, f->targetQ + sizeof(m3Quat) * (size_t)j, sizeof(steer));
        return m3JointSteerFits(type, (flags & M3_JOINT_STEER) != 0, motor.z, steer.x, steer.y,
                                steer.z);
    }
    return m3UnusedF(motor.z);
}

// A joint's target as its setter took it: an angle within a half turn on
// a revolute joint, any travel on a prismatic or wheel joint, and none on
// a type that takes no scalar target.
M3_NODISCARD static bool TargetScalarFits(uint8_t type, float scalar)
{
    if (type == (uint8_t)m3_revoluteJoint)
    {
        return scalar >= -M3_PI && scalar <= M3_PI;
    }
    return type == (uint8_t)m3_prismaticJoint || type == (uint8_t)m3_wheelJoint ||
           m3UnusedF(scalar);
}

// A generic joint's axis ranges as its def took them: on each limited
// axis of the three whose modes start at bit shift of the packed modes,
// the lower bound at most the upper. Every other joint packs no mode.
M3_NODISCARD static bool GenericRangesFit(uint32_t modes, int32_t shift, m3Vec3 lower, m3Vec3 upper)
{
    const float lo[3] = {lower.x, lower.y, lower.z};
    const float hi[3] = {upper.x, upper.y, upper.z};
    for (int32_t k = 0; k < 3; ++k)
    {
        if (((modes >> (shift + 2 * k)) & 3u) == (uint32_t)m3_axisLimited && !(lo[k] <= hi[k]))
        {
            return false;
        }
    }
    return true;
}

// A generic joint's drive springs as its create and spring calls keep
// them, by the check both run; every other joint keeps them off and zero.
M3_NODISCARD static bool GenericSpringsFit(const m3Incoming* inc, int32_t j, uint8_t type,
                                           uint16_t modes)
{
    uint8_t on = M3_IN(joints.jointGenSpringOn)[j];
    m3GenericSprings springs;
    memcpy(&springs, M3_IN(joints.jointGenSprings) + (size_t)j * sizeof(springs), sizeof(springs));
    if (type == (uint8_t)m3_genericJoint)
    {
        return m3GenericSpringsCheck(modes, on, &springs) == m3_success;
    }
    bool zero = on == 0;
    for (int32_t a = 0; a < 6 && zero; ++a)
    {
        zero = m3UnusedF(springs.hertz[a]) && m3UnusedF(springs.dampingRatio[a]) &&
               m3UnusedF(springs.target[a]);
    }
    return zero;
}

// A generic joint's soft limits as its create and SetLimitSoftness keep
// them, by the check both run; every other joint keeps them zero.
M3_NODISCARD static bool GenericLimitSoftnessFits(const m3Incoming* inc, int32_t j, uint8_t type,
                                                  uint16_t modes)
{
    m3GenericLimitSoftness soft;
    memcpy(&soft, M3_IN(joints.jointGenLimitSoft) + (size_t)j * sizeof(soft), sizeof(soft));
    if (type == (uint8_t)m3_genericJoint)
    {
        return m3GenericLimitSoftnessCheck(modes, &soft) == m3_success;
    }
    bool zero = true;
    for (int32_t a = 0; a < 6 && zero; ++a)
    {
        zero = m3UnusedF(soft.hertz[a]) && m3UnusedF(soft.dampingRatio[a]);
    }
    return zero;
}

// A joint's limits as its create and SetLimits keep them: ordered while
// the limit is on, a spherical cone as its create and cone calls keep it,
// and a pulley's rope constant, a sum of lengths, not negative. A
// motor joint's limit slots hold its budgets, checked with its drive. A
// distance joint's hold its length range, always on, and its spring's rest
// length, as its create, SetLengthRange and SetLength keep them.
M3_NODISCARD static bool JointLimitsFit(uint8_t type, uint8_t flags, m3Vec3 limits)
{
    if (type == (uint8_t)m3_motorJoint)
    {
        return true;
    }
    if (type == (uint8_t)m3_distanceJoint)
    {
        return (flags & M3_JOINT_LIMIT) != 0 && m3DistanceLengthsFit(limits.x, limits.y) &&
               m3DistanceRestLengthFits(limits.z);
    }
    return !((flags & M3_JOINT_LIMIT) != 0 && !(limits.x <= limits.y)) &&
           !(type == (uint8_t)m3_sphericalJoint && !m3SphericalConeFits(limits.z)) &&
           !(type == (uint8_t)m3_pulleyJoint && limits.z < 0.0f);
}

// A joint's slots its type does not use, as its create leaves them and no
// setter writes them: the third break and spring values; the limit range
// off the types with a limit, a distance range or a servo's budgets; the
// cone slot off the spherical, distance and pulley joints; the motor
// values off the types with a motor, the servo's aim and the gear's spins;
// the ground anchors off a pulley; the generic ranges off a generic joint;
// and the motor flag off the types with a motor, the cone or steering
// flag off the spherical and wheel joints, and the limit flag off the
// types with a limit and the distance joint.
M3_NODISCARD static bool JointUnusedSlotsClear(const JointFields* f, int32_t j,
                                               const m3Vec3 genericRanges[4])
{
    uint8_t type = f->types[j];
    uint8_t flags = f->flags[j];
    m3Vec3 limits = InV3(f->limits, j);
    m3Vec3 motor = InV3(f->motors, j);
    bool limited = m3JointHasLimits(type);
    bool ranged = limited || type == (uint8_t)m3_distanceJoint || type == (uint8_t)m3_motorJoint;
    bool coned = type == (uint8_t)m3_sphericalJoint || type == (uint8_t)m3_distanceJoint ||
                 type == (uint8_t)m3_pulleyJoint;
    bool motored =
        m3JointHasMotor(type) || type == (uint8_t)m3_motorJoint || type == (uint8_t)m3_gearJoint;
    bool pulley = type == (uint8_t)m3_pulleyJoint;
    m3Pos3 groundA = InPos(f->groundA, j);
    m3Pos3 groundB = InPos(f->groundB, j);
    bool grounded = pulley || (m3UnusedPos3(groundA) && m3UnusedPos3(groundB));
    bool generic = type == (uint8_t)m3_genericJoint;
    for (int32_t k = 0; k < 4 && !generic; ++k)
    {
        if (!m3UnusedV3(genericRanges[k]))
        {
            return false;
        }
    }
    return m3UnusedF(InV3(f->breaks, j).z) && m3UnusedF(InV3(f->springs, j).z) &&
           (ranged || (m3UnusedF(limits.x) && m3UnusedF(limits.y))) &&
           (coned || m3UnusedF(limits.z)) &&
           (motored || (m3UnusedF(motor.x) && m3UnusedF(motor.y))) && grounded &&
           ((flags & M3_JOINT_MOTOR) == 0 || m3JointHasMotor(type)) &&
           ((flags & M3_JOINT_CONE) == 0 || type == (uint8_t)m3_sphericalJoint ||
            type == (uint8_t)m3_wheelJoint) &&
           ((flags & M3_JOINT_LIMIT) == 0 || limited || type == (uint8_t)m3_distanceJoint);
}

// The impulses a joint's type has no row for, which its solver leaves at zero.
M3_NODISCARD static bool JointImpulsesFit(const m3Incoming* inc, uint8_t type, int32_t j)
{
    enum
    {
        X = 1,
        Y = 2,
        Z = 4,
        XYZ = 7
    };
    // What each type uses: of the point, of the alignment and the motor, of the
    // limits, of the turn and of the springs.
    static const uint8_t used[][5] = {
        [m3_sphericalJoint] = {XYZ, 0, XYZ, 0, XYZ},
        [m3_revoluteJoint] = {XYZ, XYZ, X | Y, 0, X},
        [m3_prismaticJoint] = {0, XYZ, X | Y, XYZ, X},
        [m3_weldJoint] = {XYZ, 0, 0, XYZ, 0},
        [m3_distanceJoint] = {0, 0, X | Y, 0, X},
        [m3_genericJoint] = {XYZ, XYZ, XYZ, XYZ, XYZ},
        [m3_wheelJoint] = {X | Y, XYZ, X | Y, 0, X | Y},
        [m3_filterJoint] = {0, 0, 0, 0, 0},
        [m3_parallelJoint] = {0, X | Y, 0, 0, 0},
        [m3_motorJoint] = {XYZ, 0, 0, XYZ, 0},
        [m3_gearJoint] = {0, Z, 0, 0, 0},
        [m3_pulleyJoint] = {0, Z, 0, 0, 0},
    };
    const uint8_t* impulses[5] = {
        M3_IN(joints.jointImpulse), M3_IN(joints.jointPerpImpulse), M3_IN(joints.jointLimitImpulse),
        M3_IN(joints.jointAngularImpulse), M3_IN(joints.jointSpringImpulse)};
    for (int32_t k = 0; k < 5; ++k)
    {
        m3Vec3 v = InV3(impulses[k], j);
        if (((used[type][k] & X) == 0 && !m3UnusedF(v.x)) ||
            ((used[type][k] & Y) == 0 && !m3UnusedF(v.y)) ||
            ((used[type][k] & Z) == 0 && !m3UnusedF(v.z)))
        {
            return false;
        }
    }
    return true;
}

// A live joint's anchors in its bodies' frames, its break thresholds, its
// target, its generic ranges, its limits, its drive and the slots its type
// does not use.
M3_NODISCARD static bool JointsValid(const m3Incoming* inc)
{
    const uint8_t* alive = M3_IN(joints.jointPool.alive);
    const uint8_t* localA = M3_IN(joints.jointLocalA);
    const uint8_t* localB = M3_IN(joints.jointLocalB);
    const uint8_t* targets = M3_IN(joints.jointTargetScalar);
    const uint8_t* modes = M3_IN(joints.jointGenericModes);
    const uint8_t* linLower = M3_IN(joints.jointGenLinLower);
    const uint8_t* linUpper = M3_IN(joints.jointGenLinUpper);
    const uint8_t* angLower = M3_IN(joints.jointGenAngLower);
    const uint8_t* angUpper = M3_IN(joints.jointGenAngUpper);
    JointFields f = {
        M3_IN(joints.jointType),   M3_IN(joints.jointFlags),   M3_IN(joints.jointMotor),
        M3_IN(joints.jointLimits), M3_IN(joints.jointSpring),  M3_IN(joints.jointTargetQ),
        M3_IN(joints.jointBreak),  M3_IN(joints.jointGroundA), M3_IN(joints.jointGroundB)};
    for (int32_t j = 0; j < m3InUsed(inc, m3_pool_joint); ++j)
    {
        if (alive[j] == 0)
        {
            continue;
        }
        m3Vec3 thresholds = InV3(f.breaks, j);
        const m3Vec3 ranges[4] = {InV3(linLower, j), InV3(linUpper, j), InV3(angLower, j),
                                  InV3(angUpper, j)};
        if (!m3LocalV3(InV3(localA, j)) || !m3LocalV3(InV3(localB, j)) || thresholds.x < 0.0f ||
            thresholds.y < 0.0f || !TargetScalarFits(f.types[j], m3InF32(targets, j)) ||
            !GenericRangesFit(m3InU16(modes, j), 0, InV3(linLower, j), InV3(linUpper, j)) ||
            !GenericRangesFit(m3InU16(modes, j), 6, InV3(angLower, j), InV3(angUpper, j)) ||
            !JointLimitsFit(f.types[j], f.flags[j], InV3(f.limits, j)) || !JointDriveValid(&f, j) ||
            !JointUnusedSlotsClear(&f, j, ranges) || !JointImpulsesFit(inc, f.types[j], j) ||
            !GenericSpringsFit(inc, j, f.types[j], m3InU16(modes, j)) ||
            !GenericLimitSoftnessFits(inc, j, f.types[j], m3InU16(modes, j)))
        {
            return false;
        }
    }
    return true;
}

// --- Characters, vehicles, soft bodies and water -------------------------------

// A live character's capsule and walker within the bounds its create and
// stance changes keep: the cosine of a slope limit of at most 1.5 rad,
// and a ground normal that is none or a contact's unit normal.
M3_NODISCARD static bool CharactersValid(const m3Incoming* inc)
{
    const uint8_t* alive = M3_IN(characters.charPool.alive);
    const uint8_t* radius = M3_IN(characters.charRadius);
    const uint8_t* halfHeight = M3_IN(characters.charHalfHeight);
    const uint8_t* mass = M3_IN(characters.charMass);
    const uint8_t* pushMax = M3_IN(characters.charPushMax);
    const uint8_t* cosSlope = M3_IN(characters.charCosSlope);
    const uint8_t* ground = M3_IN(characters.charGroundNormal);
    for (int32_t c = 0; c < m3InUsed(inc, m3_pool_character); ++c)
    {
        m3Vec3 n = InV3(ground, c);
        if (alive[c] != 0 && (!(m3InF32(radius, c) > 0.0f && m3LocalF(m3InF32(radius, c))) ||
                              !InRange(m3InF32(halfHeight, c), 0.0f, M3_LOCAL_LIMIT) ||
                              !InRange(m3InF32(mass, c), M3_MIN_MASS, M3_MASS_LIMIT) ||
                              !InRange(m3InF32(pushMax, c), 0.0f, M3_RATIO_LIMIT) ||
                              !InRange(m3InF32(cosSlope, c), m3ComputeCosSin(1.5f).c, 1.0f) ||
                              !(m3Dot3(n, n) <= 1.01f)))
        {
            return false;
        }
    }
    return true;
}

typedef struct VehicleFields
{
    const uint8_t* wheelCount;
    const uint8_t* anchor;
    const uint8_t* dir;
    const uint8_t* rest;
    const uint8_t* travel;
    const uint8_t* hertz;
    const uint8_t* zeta;
    const uint8_t* radius;
    const uint8_t* brakeShare;
    const uint8_t* lon;
    const uint8_t* compression;
} VehicleFields;

// Vehicle v's wheels as their def kept them, the compression each held at
// the last step, within its rest length, and the contact speed each
// carries to the next step's differential: a point on the chassis against
// one on a kinematic body, within twice the kinematic limit.
M3_NODISCARD static bool WheelsValid(const VehicleFields* f, int32_t v)
{
    for (int32_t w = 0; w < m3InI32(f->wheelCount, v); ++w)
    {
        int32_t k = v * M3_MAX_VEHICLE_WHEELS + w;
        m3WheelDef wheel;
        memset(&wheel, 0, sizeof(wheel));
        wheel.anchor = InV3(f->anchor, k);
        wheel.direction = InV3(f->dir, k);
        wheel.restLength = m3InF32(f->rest, k);
        wheel.travel = m3InF32(f->travel, k);
        wheel.springHertz = m3InF32(f->hertz, k);
        wheel.springDampingRatio = m3InF32(f->zeta, k);
        wheel.radius = m3InF32(f->radius, k);
        wheel.brakeShare = m3InF32(f->brakeShare, k);
        // Create stores the direction normalized, which leaves its squared
        // length within a few ulps of 1, far inside this band.
        float d2 = m3Dot3(wheel.direction, wheel.direction);
        if (m3WheelDefCheck(&wheel) != m3_success ||
            !(d2 > 1.0f - 1.0e-5f && d2 < 1.0f + 1.0e-5f) ||
            !InRange(m3InF32(f->compression, k), 0.0f, wheel.restLength) ||
            !m3WithinF(m3InF32(f->lon, k), 2.0f * M3_KINEMATIC_SPEED_LIMIT))
        {
            return false;
        }
    }
    return true;
}

// Vehicle v's drivetrain, when it has one, as its setter took it.
M3_NODISCARD static bool DrivetrainValid(const m3Incoming* inc, int32_t v)
{
    if (M3_IN(vehicles.vehDtActive)[v] == 0)
    {
        return true;
    }
    m3DrivetrainDef def;
    memset(&def, 0, sizeof(def));
    def.curveCount = m3InI32(M3_IN(vehicles.vehDtCurveCount), v);
    for (int32_t c = 0; c < M3_MAX_DRIVETRAIN_CURVE_POINTS; ++c)
    {
        def.curveRpm[c] =
            m3InF32(M3_IN(vehicles.vehDtCurveRpm), v * M3_MAX_DRIVETRAIN_CURVE_POINTS + c);
        def.curveTorque[c] =
            m3InF32(M3_IN(vehicles.vehDtCurveTorque), v * M3_MAX_DRIVETRAIN_CURVE_POINTS + c);
    }
    def.gearCount = m3InI32(M3_IN(vehicles.vehDtGearCount), v);
    for (int32_t g = 0; g < M3_MAX_DRIVETRAIN_GEARS; ++g)
    {
        def.gearRatio[g] = m3InF32(M3_IN(vehicles.vehDtGearRatio), v * M3_MAX_DRIVETRAIN_GEARS + g);
    }
    def.reverseRatio = m3InF32(M3_IN(vehicles.vehDtReverse), v);
    def.finalDrive = m3InF32(M3_IN(vehicles.vehDtFinal), v);
    def.shiftUpRpm = m3InF32(M3_IN(vehicles.vehDtShiftUp), v);
    def.shiftDownRpm = m3InF32(M3_IN(vehicles.vehDtShiftDown), v);
    def.clutchSteps = m3InI32(M3_IN(vehicles.vehDtClutchSteps), v);
    def.differentialMode = m3InI32(M3_IN(vehicles.vehDtDiffMode), v);
    def.differentialCoupling = m3InF32(M3_IN(vehicles.vehDtDiffCouple), v);
    return m3DrivetrainDefValid(&def);
}

// A live vehicle's forces and grips as its create took them, its commands
// as their setters clamp them, its wheels and its drivetrain.
M3_NODISCARD static bool VehiclesValid(const m3Incoming* inc)
{
    const uint8_t* alive = M3_IN(vehicles.vehPool.alive);
    VehicleFields f = {M3_IN(vehicles.vehWheelCount),      M3_IN(vehicles.vehWheelAnchor),
                       M3_IN(vehicles.vehWheelDir),        M3_IN(vehicles.vehWheelRest),
                       M3_IN(vehicles.vehWheelTravel),     M3_IN(vehicles.vehWheelHertz),
                       M3_IN(vehicles.vehWheelZeta),       M3_IN(vehicles.vehWheelRadius),
                       M3_IN(vehicles.vehWheelBrake),      M3_IN(vehicles.vehWheelLon),
                       M3_IN(vehicles.vehWheelCompression)};
    for (int32_t v = 0; v < m3InUsed(inc, m3_pool_vehicle); ++v)
    {
        if (alive[v] == 0)
        {
            continue;
        }
        if (m3InF32(M3_IN(vehicles.vehMaxSteer), v) < 0.0f ||
            !InRange(m3InF32(M3_IN(vehicles.vehDriveForce), v), 0.0f, M3_FORCE_LIMIT) ||
            !InRange(m3InF32(M3_IN(vehicles.vehBrakeForce), v), 0.0f, M3_FORCE_LIMIT) ||
            !InRange(m3InF32(M3_IN(vehicles.vehTireGrip), v), 0.0f, M3_RATIO_LIMIT) ||
            !InRange(m3InF32(M3_IN(vehicles.vehLeanGain), v), 0.0f, M3_RATIO_LIMIT) ||
            !m3WithinF(m3InF32(M3_IN(vehicles.vehThrottle), v), 1.0f) ||
            !m3WithinF(m3InF32(M3_IN(vehicles.vehSteer), v), 1.0f) ||
            !InRange(m3InF32(M3_IN(vehicles.vehBrake), v), 0.0f, 1.0f) ||
            !m3WithinF(m3InF32(M3_IN(vehicles.vehTrackLeft), v), 1.0f) ||
            !m3WithinF(m3InF32(M3_IN(vehicles.vehTrackRight), v), 1.0f) || !WheelsValid(&f, v) ||
            !DrivetrainValid(inc, v))
        {
            return false;
        }
    }
    return true;
}

// Soft body s's rest values as its create took them: each edge's length
// and each tet's volume within what its points allow, and the lattice's
// closed volume.
M3_NODISCARD static bool SoftRestValid(const m3Incoming* inc, int32_t s)
{
    const uint8_t* edgeRest = M3_IN(softBodies.softEdgeRest);
    const uint8_t* tetRest = M3_IN(softBodies.softTetRestV6);
    if (!InRange(m3InF32(M3_IN(softBodies.softRestVolume), s), 0.0f, M3_SOFT_SHAPE_LIMIT))
    {
        return false;
    }
    for (int32_t e = 0; e < m3InI32(M3_IN(softBodies.softEdgeCount), s); ++e)
    {
        if (!InRange(m3InF32(edgeRest, s * M3_MAX_SOFTBODY_EDGES + e), 0.0f, M3_SOFT_EDGE_LIMIT))
        {
            return false;
        }
    }
    for (int32_t t = 0; t < m3InI32(M3_IN(softBodies.softTetCount), s); ++t)
    {
        if (!m3WithinF(m3InF32(tetRest, s * M3_MAX_SOFTBODY_TETS + t), M3_SOFT_TET_LIMIT))
        {
            return false;
        }
    }
    return true;
}

// A live soft body's particle scalars as its create took them: each
// particle within M3_POSITION_LIMIT, where its create placed it and the
// step holds it, now, a substep ago and in its bind pose, its
// inverse mass that of a mass within the floor and ceiling, or zero when
// pinned, and a pending kick within the speed limit the step held it to;
// its rest values; its anchors in their bodies' frames.
M3_NODISCARD static bool SoftBodiesValid(const m3Incoming* inc)
{
    const uint8_t* alive = M3_IN(softBodies.softPool.alive);
    const uint8_t* counts = M3_IN(softBodies.softParticleCount);
    const uint8_t* positions = M3_IN(softBodies.softPos);
    const uint8_t* previous = M3_IN(softBodies.softPrev);
    const uint8_t* binds = M3_IN(softBodies.softBindPos);
    const uint8_t* invMass = M3_IN(softBodies.softInvMass);
    const uint8_t* kicks = M3_IN(softBodies.softKick);
    const uint8_t* anchorCount = M3_IN(softBodies.softAnchorCount);
    const uint8_t* anchorLocal = M3_IN(softBodies.softAnchorLocal);
    for (int32_t s = 0; s < m3InUsed(inc, m3_pool_soft); ++s)
    {
        if (alive[s] == 0)
        {
            continue;
        }
        float radius = m3InF32(M3_IN(softBodies.softRadius), s);
        if (!(radius > 0.0f && m3LocalF(radius)) ||
            !m3WithinF(m3InF32(M3_IN(softBodies.softGravityScale), s), M3_RATIO_LIMIT) ||
            m3InF32(M3_IN(softBodies.softCompliance), s) < 0.0f ||
            m3InF32(M3_IN(softBodies.softBendCompliance), s) < 0.0f ||
            m3InF32(M3_IN(softBodies.softMaxDeviation), s) < 0.0f ||
            m3InF32(M3_IN(softBodies.softPressure), s) > M3_SOFTBODY_PRESSURE_LIMIT ||
            !SoftRestValid(inc, s))
        {
            return false;
        }
        for (int32_t i = 0; i < m3InI32(counts, s); ++i)
        {
            int32_t k = s * M3_MAX_SOFTBODY_PARTICLES + i;
            float w = m3InF32(invMass, k);
            if (!m3BoundedPos3(InPos(positions, k)) || !m3BoundedPos3(InPos(previous, k)) ||
                !m3BoundedPos3(InPos(binds, k)) ||
                (w != 0.0f && !InRange(w, 1.0f / M3_MASS_LIMIT, 1.0f / M3_MIN_MASS)) ||
                !m3WithinV3(InV3(kicks, k), M3_SPEED_LIMIT))
            {
                return false;
            }
        }
        for (int32_t a = 0; a < m3InI32(anchorCount, s); ++a)
        {
            if (!m3LocalV3(InV3(anchorLocal, s * M3_MAX_SOFTBODY_ANCHORS + a)))
            {
                return false;
            }
        }
    }
    return true;
}

// A live water volume as its create took it.
M3_NODISCARD static bool WaterValid(const m3Incoming* inc)
{
    const uint8_t* alive = M3_IN(water.waterPool.alive);
    for (int32_t v = 0; v < m3InUsed(inc, m3_pool_water); ++v)
    {
        if (alive[v] == 0)
        {
            continue;
        }
        m3Pos3 lo = InPos(M3_IN(water.waterLo), v);
        m3Pos3 hi = InPos(M3_IN(water.waterHi), v);
        if (!m3BoundedPos3(lo) || !m3BoundedPos3(hi) || !(hi.x > lo.x) || !(hi.y > lo.y) ||
            !(hi.z > lo.z) || !m3DensityF(m3InF32(M3_IN(water.waterDensity), v)) ||
            m3InF32(M3_IN(water.waterLinDrag), v) < 0.0f ||
            m3InF32(M3_IN(water.waterAngDrag), v) < 0.0f ||
            !m3WithinV3(InV3(M3_IN(water.waterFlow), v), M3_SPEED_LIMIT))
        {
            return false;
        }
    }
    return true;
}

bool m3SnapshotBoundsValid(const m3Incoming* inc)
{
    return WorldValid(inc) && BodiesValid(inc) && ShapesValid(inc) && JointsValid(inc) &&
           CharactersValid(inc) && VehiclesValid(inc) && SoftBodiesValid(inc) && WaterValid(inc);
}
