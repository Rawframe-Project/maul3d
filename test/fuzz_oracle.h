// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The value oracle for a restored world: every value a caller can read
// back must be one a caller could have set. FuzzValuesHold reads each live
// body, shape and joint, the world and the scene's character through the
// public getters and gives each value to its own setter, which must take
// it without counting a misuse. Where a create may keep a value no setter
// takes (a limit range left unordered while off, a servo's aim at a gap
// past the setter's reach), the oracle checks the create's rule instead.
// The character's own body keeps its type, which SetType refuses for that
// body whatever the type, and its capsule keeps its geometry, which only
// the stance changes. The oracle changes the world (a setter moves,
// wakes and renames bodies and zeroes warm impulses), so a target runs it
// last.

#ifndef MAUL3D_TEST_FUZZ_ORACLE_H
#define MAUL3D_TEST_FUZZ_ORACLE_H

#include "maul3d/body.h"
#include "maul3d/character.h"
#include "maul3d/joint.h"
#include "maul3d/shape.h"
#include "maul3d/world.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#define FUZZ_ORACLE_CAPACITY 64

// The reach of a motor joint's aim at create, M3_SERVO_AIM_LIMIT in
// src/joint.h: the gap between two anchors on bodies within
// M3_POSITION_LIMIT, under 3.5e15 on every axis in any frame.
#define FUZZ_SERVO_AIM_LIMIT 4.0e15f

static inline uint64_t FuzzMisuse(const m3World* world)
{
    return m3World_GetCounters(world).misuseCount;
}

static inline void FuzzWorldValues(m3World* world)
{
    m3World_SetGravity(world, m3World_GetGravity(world));
    m3World_EnableSleep(world, m3World_IsSleepEnabled(world));
    m3World_EnableContinuous(world, m3World_IsContinuousEnabled(world));
    m3Vec3 direction;
    float speed = 0.0f;
    float gustHertz = 0.0f;
    float gustScale = 0.0f;
    m3World_GetWind(world, &direction, &speed, &gustHertz, &gustScale);
    m3World_SetWind(world, direction, speed, gustHertz, gustScale);
    m3World_SetWindDrag(world, m3World_GetWindDrag(world));
}

static inline void FuzzShapeValues(m3World* world, m3ShapeId shape)
{
    m3Shape_SetFriction(world, shape, m3Shape_GetFriction(world, shape));
    m3Shape_SetRestitution(world, shape, m3Shape_GetRestitution(world, shape));
    m3Shape_SetRollingResistance(world, shape, m3Shape_GetRollingResistance(world, shape));
    (void)m3Shape_SetDensity(world, shape, m3Shape_GetDensity(world, shape));
    m3Shape_EnableHitEvents(world, shape, m3Shape_IsHitEventsEnabled(world, shape));
    m3Shape_EnablePreSolveEvents(world, shape, m3Shape_IsPreSolveEventsEnabled(world, shape));
    uint64_t category = 0;
    uint64_t mask = 0;
    int32_t group = 0;
    m3Shape_GetFilter(world, shape, &category, &mask, &group);
    (void)m3Shape_SetFilter(world, shape, category, mask, group);
}

// A sphere's and a capsule's geometry, the only kinds whose geometry a
// setter changes.
static inline void FuzzShapeGeometry(m3World* world, m3ShapeId shape)
{
    m3ShapeType type = m3Shape_GetType(world, shape);
    if (type == m3_sphereShape)
    {
        m3Sphere sphere = m3Shape_GetSphere(world, shape);
        (void)m3Shape_SetSphere(world, shape, &sphere);
    }
    else if (type == m3_capsuleShape)
    {
        m3Capsule capsule = m3Shape_GetCapsule(world, shape);
        (void)m3Shape_SetCapsule(world, shape, &capsule);
    }
}

// Whether a body is the character's own: the kinematic body the character
// stands on, at the character's position.
static inline bool FuzzCharacterBody(const m3World* world, m3BodyId body, m3CharacterId hero)
{
    if (!m3Character_IsValid(world, hero) || m3Body_GetType(world, body) != m3_kinematicBody)
    {
        return false;
    }
    m3Pos3 at = m3Body_GetPosition(world, body);
    m3Pos3 heroAt = m3Character_GetPosition(world, hero);
    return at.x == heroAt.x && at.y == heroAt.y && at.z == heroAt.z;
}

static inline void FuzzBodyValues(m3World* world, m3BodyId body, m3CharacterId hero)
{
    m3Transform pose = m3Body_GetTransform(world, body);
    m3Body_SetTransform(world, body, pose.p, pose.q);
    if (!FuzzCharacterBody(world, body, hero))
    {
        (void)m3Body_SetType(world, body, m3Body_GetType(world, body));
    }
    m3Body_Enable(world, body, m3Body_IsEnabled(world, body));
    char name[M3_MAX_BODY_NAME_BYTES];
    int32_t length = m3Body_GetName(world, body, name, M3_MAX_BODY_NAME_BYTES);
    (void)m3Body_SetName(world, body, name, length);
    // A static body takes no velocity.
    if (m3Body_GetType(world, body) != m3_staticBody)
    {
        m3Body_SetLinearVelocity(world, body, m3Body_GetLinearVelocity(world, body));
        m3Body_SetAngularVelocity(world, body, m3Body_GetAngularVelocity(world, body));
    }
    m3Body_SetGravityScale(world, body, m3Body_GetGravityScale(world, body));
    m3Body_SetLinearDamping(world, body, m3Body_GetLinearDamping(world, body));
    m3Body_SetAngularDamping(world, body, m3Body_GetAngularDamping(world, body));
    m3Body_SetSleepThreshold(world, body, m3Body_GetSleepThreshold(world, body));
    m3Body_SetMotionLocks(world, body, m3Body_GetMotionLocks(world, body));
    m3Body_EnableBullet(world, body, m3Body_IsBulletEnabled(world, body));
    m3Body_EnableSleep(world, body, m3Body_IsSleepEnabled(world, body));
    m3Body_EnableFastRotation(world, body, m3Body_IsFastRotationEnabled(world, body));
    m3Body_SetDominance(world, body, m3Body_GetDominance(world, body));
    // Only a dynamic body sleeps or wakes.
    if (m3Body_GetType(world, body) == m3_dynamicBody)
    {
        m3Body_SetAwake(world, body, m3Body_IsAwake(world, body));
    }
    m3ShapeId shapes[FUZZ_ORACLE_CAPACITY];
    int32_t count = m3Body_GetShapes(world, body, shapes, FUZZ_ORACLE_CAPACITY);
    bool own = FuzzCharacterBody(world, body, hero);
    for (int32_t i = 0; i < count && i < FUZZ_ORACLE_CAPACITY; ++i)
    {
        FuzzShapeValues(world, shapes[i]);
        if (!own)
        {
            FuzzShapeGeometry(world, shapes[i]);
        }
    }
}

// A unit rotation within the 10% the motor joint's setter allows.
static inline bool FuzzUnitQuat(m3Quat q)
{
    float n = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
    return isfinite(n) && n >= 0.81f && n <= 1.21f;
}

// The types each part belongs to, as the joint calls take them.
static inline bool FuzzHasLimits(m3JointType type)
{
    return type == m3_revoluteJoint || type == m3_prismaticJoint || type == m3_sphericalJoint ||
           type == m3_wheelJoint;
}

static inline bool FuzzHasMotor(m3JointType type)
{
    return type == m3_revoluteJoint || type == m3_prismaticJoint || type == m3_wheelJoint ||
           type == m3_genericJoint;
}

static inline bool FuzzHasSpring(m3JointType type)
{
    return type == m3_revoluteJoint || type == m3_prismaticJoint || type == m3_sphericalJoint ||
           type == m3_wheelJoint || type == m3_motorJoint || type == m3_distanceJoint;
}

// Each part's values go in before its switch, as a caller turning the
// part on would set them. False when a value fails the create's own rule
// where the oracle checks that instead.
static inline bool FuzzJointValues(m3World* world, m3JointId joint)
{
    m3JointType type = m3Joint_GetType(world, joint);
    if (FuzzHasLimits(type))
    {
        float lower = 0.0f;
        float upper = 0.0f;
        m3Joint_GetLimits(world, joint, &lower, &upper);
        bool enabled = m3Joint_IsLimitEnabled(world, joint);
        // A def may leave a range unordered while its limit is off; the
        // setter takes only an ordered one.
        if (enabled || lower <= upper)
        {
            m3Joint_SetLimits(world, joint, lower, upper);
        }
        else if (!isfinite(lower) || !isfinite(upper))
        {
            return false;
        }
        m3Joint_EnableLimit(world, joint, enabled);
    }
    if (FuzzHasMotor(type))
    {
        m3Joint_SetMotorSpeed(world, joint, m3Joint_GetMotorSpeed(world, joint));
        m3Joint_SetMaxMotorEffort(world, joint, m3Joint_GetMaxMotorEffort(world, joint));
        m3Joint_EnableMotor(world, joint, m3Joint_IsMotorEnabled(world, joint));
    }
    if (FuzzHasSpring(type))
    {
        m3Joint_SetSpringHertz(world, joint, m3Joint_GetSpringHertz(world, joint));
        m3Joint_SetSpringDampingRatio(world, joint, m3Joint_GetSpringDampingRatio(world, joint));
        m3Joint_EnableSpring(world, joint, m3Joint_IsSpringEnabled(world, joint));
    }
    if (type == m3_revoluteJoint)
    {
        m3RevoluteJoint_SetTargetAngle(world, joint, m3RevoluteJoint_GetTargetAngle(world, joint));
    }
    else if (type == m3_prismaticJoint || type == m3_wheelJoint)
    {
        m3Joint_SetTargetTranslation(world, joint, m3Joint_GetTargetTranslation(world, joint));
    }
    else if (type == m3_sphericalJoint)
    {
        m3SphericalJoint_SetTargetRotation(world, joint,
                                           m3SphericalJoint_GetTargetRotation(world, joint));
    }
    if (type == m3_distanceJoint)
    {
        float minLength = 0.0f;
        float maxLength = 0.0f;
        m3DistanceJoint_GetLengthRange(world, joint, &minLength, &maxLength);
        m3DistanceJoint_SetLengthRange(world, joint, minLength, maxLength);
        m3DistanceJoint_SetLength(world, joint, m3DistanceJoint_GetLength(world, joint));
    }
    else if (type == m3_motorJoint)
    {
        m3MotorJoint_SetMaxForce(world, joint, m3MotorJoint_GetMaxForce(world, joint));
        m3MotorJoint_SetMaxTorque(world, joint, m3MotorJoint_GetMaxTorque(world, joint));
        // The create aims at the bodies' gap, which may lie past the
        // setter's reach of M3_LOCAL_LIMIT but not past the create's.
        m3Vec3 linear = m3MotorJoint_GetLinearOffset(world, joint);
        m3Quat angular = m3MotorJoint_GetAngularOffset(world, joint);
        if (fabsf(linear.x) <= M3_LOCAL_LIMIT && fabsf(linear.y) <= M3_LOCAL_LIMIT &&
            fabsf(linear.z) <= M3_LOCAL_LIMIT)
        {
            m3MotorJoint_SetOffsets(world, joint, linear, angular);
        }
        else if (!(fabsf(linear.x) <= FUZZ_SERVO_AIM_LIMIT) ||
                 !(fabsf(linear.y) <= FUZZ_SERVO_AIM_LIMIT) ||
                 !(fabsf(linear.z) <= FUZZ_SERVO_AIM_LIMIT) || !FuzzUnitQuat(angular))
        {
            return false;
        }
    }
    else if (type == m3_sphericalJoint)
    {
        // No caller can leave a negative angle, with the cone on or off.
        float angle = m3SphericalJoint_GetConeAngle(world, joint);
        bool enabled = m3SphericalJoint_IsConeEnabled(world, joint);
        if (!(angle >= 0.0f) || !isfinite(angle))
        {
            return false;
        }
        m3SphericalJoint_SetConeAngle(world, joint, angle);
        m3SphericalJoint_EnableCone(world, joint, enabled);
    }
    else if (type == m3_wheelJoint)
    {
        m3WheelJoint_SetTargetSteeringAngle(world, joint,
                                            m3WheelJoint_GetTargetSteeringAngle(world, joint));
        m3WheelJoint_SetSteeringHertz(world, joint, m3WheelJoint_GetSteeringHertz(world, joint));
        m3WheelJoint_SetSteeringDampingRatio(world, joint,
                                             m3WheelJoint_GetSteeringDampingRatio(world, joint));
        m3WheelJoint_SetMaxSteeringTorque(world, joint,
                                          m3WheelJoint_GetMaxSteeringTorque(world, joint));
        m3WheelJoint_EnableSteering(world, joint, m3WheelJoint_IsSteeringEnabled(world, joint));
    }
    m3Joint_EnableConnectedCollision(world, joint,
                                     m3Joint_IsConnectedCollisionEnabled(world, joint));
    return true;
}

// Whether every value the world holds is one a caller could have set: the
// setters take them all without a misuse, and the values they cannot take
// meet the create's rule. The character id is the scene's; a world without
// it skips it.
// A generic joint's springs and soft limits, axis by axis: each value goes
// back to its setter, a spring's switch last, on every axis that carries
// any. An axis that cannot carry one holds zeros, which no setter is asked
// for.
static inline void FuzzGenericSprings(m3World* world, m3JointId joint)
{
    if (m3Joint_GetType(world, joint) != m3_genericJoint)
    {
        return;
    }
    for (int32_t axis = 0; axis < 6; ++axis)
    {
        bool on = m3GenericJoint_IsSpringEnabled(world, joint, axis);
        float hertz = m3GenericJoint_GetSpringHertz(world, joint, axis);
        float damping = m3GenericJoint_GetSpringDampingRatio(world, joint, axis);
        float target = m3GenericJoint_GetTarget(world, joint, axis);
        if (on || hertz != 0.0f || damping != 0.0f || target != 0.0f)
        {
            m3GenericJoint_SetSpringHertz(world, joint, axis, hertz);
            m3GenericJoint_SetSpringDampingRatio(world, joint, axis, damping);
            m3GenericJoint_SetTarget(world, joint, axis, target);
            m3GenericJoint_EnableSpring(world, joint, axis, on);
        }
        float limitHertz = m3GenericJoint_GetLimitHertz(world, joint, axis);
        float limitDamping = m3GenericJoint_GetLimitDampingRatio(world, joint, axis);
        if (limitHertz != 0.0f || limitDamping != 0.0f)
        {
            m3GenericJoint_SetLimitSoftness(world, joint, axis, limitHertz, limitDamping);
        }
    }
}

static inline bool FuzzValuesHold(m3World* world, m3CharacterId hero)
{
    uint64_t misuse = FuzzMisuse(world);
    FuzzWorldValues(world);
    m3BodyId bodies[FUZZ_ORACLE_CAPACITY];
    int32_t bodyCount = m3World_GetBodies(world, bodies, FUZZ_ORACLE_CAPACITY);
    for (int32_t i = 0; i < bodyCount && i < FUZZ_ORACLE_CAPACITY; ++i)
    {
        FuzzBodyValues(world, bodies[i], hero);
    }
    bool createRules = true;
    m3JointId joints[FUZZ_ORACLE_CAPACITY];
    int32_t jointCount = m3World_GetJoints(world, joints, FUZZ_ORACLE_CAPACITY);
    for (int32_t i = 0; i < jointCount && i < FUZZ_ORACLE_CAPACITY; ++i)
    {
        createRules = FuzzJointValues(world, joints[i]) && createRules;
        FuzzGenericSprings(world, joints[i]);
    }
    if (m3Character_IsValid(world, hero))
    {
        float halfHeight = 0.0f;
        float radius = 0.0f;
        m3Character_GetStance(world, hero, &halfHeight, &radius);
        // The stand-up veto refuses with m3_errorState and counts no
        // misuse; a value the setter refuses counts one.
        (void)m3Character_SetStance(world, hero, halfHeight, radius);
    }
    return createRules && FuzzMisuse(world) == misuse && bodyCount <= FUZZ_ORACLE_CAPACITY &&
           jointCount <= FUZZ_ORACLE_CAPACITY;
}

#endif
