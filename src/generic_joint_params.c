// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The generic joint's drive springs and soft limits, one per axis (0 to 2
// linear, 3 to 5 angular): their rules, their setters and their getters.
// Each spring setter records the axis's whole spring, the part it sets and
// the rest as the joint holds it; the soft limit setter records its axis's
// two values. Replay drives the same internal setters.

#include "body_state.h"
#include "fpenv.h"
#include "joint.h"
#include "journal.h"
#include "misuse.h"
#include "world_internal.h"

#include <string.h>

// A free or limited linear axis, or a free or limited angular axis whose
// other two are both locked or both free: the rule a limited angular axis
// follows, which keeps the angle the spring measures well posed. When
// another angular axis is limited the other two are never alike.
bool m3GenericSpringAxisFits(uint16_t modes, int32_t axis)
{
    if (axis < 0 || axis > 5 || ((modes >> (2 * axis)) & 3u) == (uint32_t)m3_axisLocked)
    {
        return false;
    }
    if (axis < 3)
    {
        return true;
    }
    uint32_t others[2];
    int32_t count = 0;
    for (int32_t k = 3; k < 6; ++k)
    {
        if (k != axis)
        {
            others[count++] = (modes >> (2 * k)) & 3u;
        }
    }
    return others[0] == others[1] && others[0] != (uint32_t)m3_axisLimited;
}

m3Result m3GenericSpringsCheck(uint16_t modes, uint32_t on, const m3GenericSprings* springs)
{
    m3Result result = m3CheckValid(on <= 0x3Fu);
    int32_t angular = 0;
    for (int32_t a = 0; a < 6; ++a)
    {
        int32_t enable = (int32_t)((on >> a) & 1u);
        float target = springs->target[a];
        if (enable == 0 && springs->hertz[a] == 0.0f && springs->dampingRatio[a] == 0.0f &&
            target == 0.0f)
        {
            continue;
        }
        angular += a >= 3 ? 1 : 0;
        result = m3BothChecks(result, m3CheckValid(m3GenericSpringAxisFits(modes, a)));
        result = m3BothChecks(
            result, m3JointSpringCheck(enable, springs->hertz[a], springs->dampingRatio[a]));
        result =
            m3BothChecks(result, m3CheckValid(m3FiniteF(target) &&
                                              (a < 3 || (target >= -M3_PI && target <= M3_PI))));
    }
    return m3BothChecks(result, m3CheckValid(angular <= 1));
}

bool m3GenericJointSetSpringInternal(m3World* world, int32_t j, int32_t axis,
                                     const m3GenericSpring* spring)
{
    m3Joints* joints = &world->joints;
    if (joints->jointType[j] != (uint8_t)m3_genericJoint || axis < 0 || axis > 5)
    {
        return false;
    }
    uint32_t bit = 1u << axis;
    uint32_t on = (joints->jointGenSpringOn[j] & ~bit) | (spring->enable != 0 ? bit : 0u);
    m3GenericSprings springs = joints->jointGenSprings[j];
    springs.hertz[axis] = spring->hertz;
    springs.dampingRatio[axis] = spring->dampingRatio;
    springs.target[axis] = spring->target;
    if (m3GenericSpringsCheck(joints->jointGenericModes[j], on, &springs) != m3_success)
    {
        return false;
    }
    joints->jointGenSpringOn[j] = (uint8_t)on;
    joints->jointGenSprings[j] = springs;
    // A stale warm start toward an old target kicks.
    if (axis < 3)
    {
        float* impulse[3] = {&joints->jointSpringImpulse[j].x, &joints->jointSpringImpulse[j].y,
                             &joints->jointSpringImpulse[j].z};
        *impulse[axis] = 0.0f;
    }
    else
    {
        joints->jointLimitImpulse[j].z = 0.0f;
    }
    int32_t bodies[2] = {joints->jointBodyA[j], joints->jointBodyB[j]};
    for (int32_t k = 0; k < 2; ++k)
    {
        if (bodies[k] >= 0 && world->bodies.types[bodies[k]] == (uint8_t)m3_dynamicBody)
        {
            m3SetAwakeInternal(world, bodies[k], 1);
        }
    }
    return true;
}

// The spring one axis of a generic joint holds, or false after counting
// one misuse for a stale id, another type of joint or an axis past 5.
M3_NODISCARD static bool GenericSpringHeld(const m3World* world, m3JointId joint, int32_t axis,
                                           int32_t* slotOut, m3GenericSpring* spring)
{
    int32_t slot = m3JointSlot(world, joint);
    if (slot < 0 || world->joints.jointType[slot] != (uint8_t)m3_genericJoint || axis < 0 ||
        axis > 5)
    {
        m3Refuse(world, m3_errorInvalid);
        return false;
    }
    const m3GenericSprings* springs = &world->joints.jointGenSprings[slot];
    spring->enable = (int32_t)((world->joints.jointGenSpringOn[slot] >> axis) & 1u);
    spring->hertz = springs->hertz[axis];
    spring->dampingRatio = springs->dampingRatio[axis];
    spring->target = springs->target[axis];
    *slotOut = slot;
    return true;
}

typedef enum GenericSpringPart
{
    PART_SWITCH,
    PART_HERTZ,
    PART_DAMPING,
    PART_TARGET
} GenericSpringPart;

static M3_NOINLINE void GenericJointSetSpring(m3World* world, m3JointId joint, int32_t axis,
                                              GenericSpringPart part, bool enable, float value)
{
    if (m3WorldBusy(world))
    {
        m3Refuse(world, m3_errorBusy);
        return;
    }
    int32_t slot;
    m3GenericSpring spring;
    if (!GenericSpringHeld(world, joint, axis, &slot, &spring))
    {
        return;
    }
    spring.enable = part == PART_SWITCH ? (enable ? 1 : 0) : spring.enable;
    spring.hertz = part == PART_HERTZ ? value : spring.hertz;
    spring.dampingRatio = part == PART_DAMPING ? value : spring.dampingRatio;
    spring.target = part == PART_TARGET ? value : spring.target;
    if (!m3GenericJointSetSpringInternal(world, slot, axis, &spring))
    {
        m3Refuse(world, m3_errorInvalid);
        return;
    }
    if (world->recorder.journalActive != 0)
    {
        m3OpGenericJointSetSpring record;
        memset(&record, 0, sizeof(record));
        record.id = joint;
        record.axis = axis;
        record.spring = spring;
        m3JournalRecord(world, m3_opGenericJointSetSpring, &record, (int32_t)sizeof(record));
    }
}

static M3_NOINLINE void GenericJointEnableSpring(m3World* world, m3JointId joint, int32_t axis,
                                                 bool enable)
{
    GenericJointSetSpring(world, joint, axis, PART_SWITCH, enable, 0.0f);
}

void m3GenericJoint_EnableSpring(m3World* world, m3JointId joint, int32_t axis, bool enable)
{
    uint64_t env = m3FloatEnvEnter();
    GenericJointEnableSpring(world, joint, axis, enable);
    m3FloatEnvLeave(env);
}

void m3GenericJoint_SetSpringHertz(m3World* world, m3JointId joint, int32_t axis, float hertz)
{
    uint64_t env = m3FloatEnvEnter();
    GenericJointSetSpring(world, joint, axis, PART_HERTZ, false, hertz);
    m3FloatEnvLeave(env);
}

void m3GenericJoint_SetSpringDampingRatio(m3World* world, m3JointId joint, int32_t axis,
                                          float dampingRatio)
{
    uint64_t env = m3FloatEnvEnter();
    GenericJointSetSpring(world, joint, axis, PART_DAMPING, false, dampingRatio);
    m3FloatEnvLeave(env);
}

void m3GenericJoint_SetTarget(m3World* world, m3JointId joint, int32_t axis, float target)
{
    uint64_t env = m3FloatEnvEnter();
    GenericJointSetSpring(world, joint, axis, PART_TARGET, false, target);
    m3FloatEnvLeave(env);
}

// The getters read the stored values as they are. A null world reads the
// defaults and counts nothing.
static m3GenericSpring GenericSpringRead(const m3World* world, m3JointId joint, int32_t axis)
{
    m3GenericSpring spring = {0, 0.0f, 0.0f, 0.0f};
    int32_t slot;
    if (world != NULL && !GenericSpringHeld(world, joint, axis, &slot, &spring))
    {
        spring = (m3GenericSpring){0, 0.0f, 0.0f, 0.0f};
    }
    return spring;
}

bool m3GenericJoint_IsSpringEnabled(const m3World* world, m3JointId joint, int32_t axis)
{
    return GenericSpringRead(world, joint, axis).enable != 0;
}

float m3GenericJoint_GetSpringHertz(const m3World* world, m3JointId joint, int32_t axis)
{
    return GenericSpringRead(world, joint, axis).hertz;
}

float m3GenericJoint_GetSpringDampingRatio(const m3World* world, m3JointId joint, int32_t axis)
{
    return GenericSpringRead(world, joint, axis).dampingRatio;
}

float m3GenericJoint_GetTarget(const m3World* world, m3JointId joint, int32_t axis)
{
    return GenericSpringRead(world, joint, axis).target;
}

// --- Soft limits ------------------------------------------------------------

m3Result m3GenericLimitSoftnessCheck(uint16_t modes, const m3GenericLimitSoftness* soft)
{
    m3Result result = m3_success;
    for (int32_t a = 0; a < 6; ++a)
    {
        if (soft->hertz[a] == 0.0f && soft->dampingRatio[a] == 0.0f)
        {
            continue; // a rigid limit, or no limit
        }
        bool limited = ((modes >> (2 * a)) & 3u) == (uint32_t)m3_axisLimited;
        result = m3BothChecks(result, m3CheckValid(limited));
        result = m3BothChecks(result, m3JointSpringCheck(1, soft->hertz[a], soft->dampingRatio[a]));
    }
    return result;
}

bool m3GenericJointSetLimitSoftnessInternal(m3World* world, int32_t j, int32_t axis, float hertz,
                                            float dampingRatio)
{
    m3Joints* joints = &world->joints;
    if (joints->jointType[j] != (uint8_t)m3_genericJoint || axis < 0 || axis > 5 ||
        ((joints->jointGenericModes[j] >> (2 * axis)) & 3u) != (uint32_t)m3_axisLimited)
    {
        return false; // only a limited axis has a limit to soften or harden
    }
    m3GenericLimitSoftness soft = joints->jointGenLimitSoft[j];
    soft.hertz[axis] = hertz;
    soft.dampingRatio[axis] = dampingRatio;
    if (m3GenericLimitSoftnessCheck(joints->jointGenericModes[j], &soft) != m3_success)
    {
        return false;
    }
    joints->jointGenLimitSoft[j] = soft;
    // A rigid limit's stored push would kick a soft one, and the reverse.
    if (axis < 3)
    {
        float* lower[3] = {&joints->jointImpulse[j].x, &joints->jointImpulse[j].y,
                           &joints->jointImpulse[j].z};
        float* upper[3] = {&joints->jointPerpImpulse[j].x, &joints->jointPerpImpulse[j].y,
                           &joints->jointPerpImpulse[j].z};
        *lower[axis] = 0.0f;
        *upper[axis] = 0.0f;
    }
    else
    {
        float* lower[3] = {&joints->jointAngularImpulse[j].x, &joints->jointAngularImpulse[j].y,
                           &joints->jointAngularImpulse[j].z};
        *lower[axis - 3] = 0.0f;
        joints->jointLimitImpulse[j].x = 0.0f;
    }
    int32_t bodies[2] = {joints->jointBodyA[j], joints->jointBodyB[j]};
    for (int32_t k = 0; k < 2; ++k)
    {
        if (bodies[k] >= 0 && world->bodies.types[bodies[k]] == (uint8_t)m3_dynamicBody)
        {
            m3SetAwakeInternal(world, bodies[k], 1);
        }
    }
    return true;
}

static M3_NOINLINE void GenericJointSetLimitSoftness(m3World* world, m3JointId joint, int32_t axis,
                                                     float hertz, float dampingRatio)
{
    if (m3WorldBusy(world))
    {
        m3Refuse(world, m3_errorBusy);
        return;
    }
    int32_t slot = m3JointSlot(world, joint);
    if (slot < 0 || !m3GenericJointSetLimitSoftnessInternal(world, slot, axis, hertz, dampingRatio))
    {
        m3Refuse(world, m3_errorInvalid);
        return;
    }
    if (world->recorder.journalActive != 0)
    {
        m3OpGenericJointSetLimitSoftness record;
        memset(&record, 0, sizeof(record));
        record.id = joint;
        record.axis = axis;
        record.hertz = hertz;
        record.dampingRatio = dampingRatio;
        m3JournalRecord(world, m3_opGenericJointSetLimitSoftness, &record, (int32_t)sizeof(record));
    }
}

void m3GenericJoint_SetLimitSoftness(m3World* world, m3JointId joint, int32_t axis, float hertz,
                                     float dampingRatio)
{
    uint64_t env = m3FloatEnvEnter();
    GenericJointSetLimitSoftness(world, joint, axis, hertz, dampingRatio);
    m3FloatEnvLeave(env);
}

// A soft limit's stored value on one axis, or 0 after counting one misuse
// for a stale id, another type of joint or an axis past 5. A null world
// reads 0 and counts nothing.
static float GenericLimitRead(const m3World* world, m3JointId joint, int32_t axis, bool damping)
{
    if (world == NULL)
    {
        return 0.0f;
    }
    int32_t slot = m3JointSlot(world, joint);
    if (slot < 0 || world->joints.jointType[slot] != (uint8_t)m3_genericJoint || axis < 0 ||
        axis > 5)
    {
        m3Refuse(world, m3_errorInvalid);
        return 0.0f;
    }
    const m3GenericLimitSoftness* soft = &world->joints.jointGenLimitSoft[slot];
    return damping ? soft->dampingRatio[axis] : soft->hertz[axis];
}

float m3GenericJoint_GetLimitHertz(const m3World* world, m3JointId joint, int32_t axis)
{
    return GenericLimitRead(world, joint, axis, false);
}

float m3GenericJoint_GetLimitDampingRatio(const m3World* world, m3JointId joint, int32_t axis)
{
    return GenericLimitRead(world, joint, axis, true);
}
