// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Bodies: internal declarations.

#ifndef MAUL3D_SRC_BODY_H
#define MAUL3D_SRC_BODY_H

#include "world_internal.h"

// What a force, torque or impulse may add, and the velocities a body of a
// type may hold (src/body_motion.c): the public calls and replay refuse
// what these refuse, before anything changes.
M3_NODISCARD bool m3ForceFits(const m3World* world, int32_t index, m3Vec3 force);
M3_NODISCARD bool m3TorqueFits(const m3World* world, int32_t index, m3Vec3 torque);
M3_NODISCARD bool m3ForceAtPointFits(const m3World* world, int32_t index, m3Vec3 force,
                                     m3Pos3 point);
M3_NODISCARD bool m3LinearImpulseFits(const m3World* world, int32_t index, m3Vec3 impulse);
M3_NODISCARD bool m3AngularImpulseFits(const m3World* world, int32_t index, m3Vec3 impulse);
M3_NODISCARD bool m3ImpulseAtPointFits(const m3World* world, int32_t index, m3Vec3 impulse,
                                       m3Pos3 point);
m3Result m3BodyVelocityCheck(uint8_t type, m3Vec3 velocity);
m3Result m3BodySpinCheck(uint8_t type, m3Vec3 velocity);

// The checks the body setters and replay share (src/body.c): a pose
// within M3_POSITION_LIMIT with a near-unit rotation, a servo target within reach of a kinematic
// body, a type change that keeps the velocities within the new type's limit, and a gravity scale or
// damping in range (an m3BodyParam).
M3_NODISCARD bool m3PoseValid(m3Transform pose);
M3_NODISCARD bool m3TargetValid(const m3World* world, int32_t index, m3Transform pose);
// The same for a body of this type at now, as restore reads it.
M3_NODISCARD bool m3TargetFits(uint8_t type, m3Pos3 now, m3Transform pose);
m3Result m3TypeChangeCheck(const m3World* world, int32_t index, int32_t type);
m3Result m3BodyParamCheck(int32_t param, float value);
// A sleep threshold, m/s: finite and not negative (src/body_sleep.c).
M3_NODISCARD bool m3SleepThresholdValid(float threshold);

void m3ApplyForceInternal(m3World* world, int32_t index, m3Vec3 force);
void m3ApplyForceKeepAsleepInternal(m3World* world, int32_t index, m3Vec3 force);

void m3SetTransformInternal(m3World* world, int32_t index, m3Transform pose);

void m3SetTargetTransformInternal(m3World* world, int32_t index, m3Transform pose);

void m3SetTypeInternal(m3World* world, int32_t index, uint8_t type);

void m3SetEnabledInternal(m3World* world, int32_t index, int enabled);

void m3SetMotionLocksInternal(m3World* world, int32_t index, uint8_t locks);

void m3SetSleepControlsInternal(m3World* world, int32_t index, float threshold, int canSleep);

// The six lock flags as bits 0..5: linear x, y, z, then angular x, y, z.
uint8_t m3LockBits(m3MotionLocks locks);

void m3SetAllowFastRotationInternal(m3World* world, int32_t index, int32_t allow);

// Stores a name the caller checked: byteCount bytes, then zeros.
void m3SetBodyNameInternal(m3World* world, int32_t index, const char* name, int32_t byteCount);

#define M3_SLEEP_VELOCITY_DEFAULT 0.05f

void m3ApplyTorqueInternal(m3World* world, int32_t index, m3Vec3 torque);

void m3ApplyLinearImpulseInternal(m3World* world, int32_t index, m3Vec3 impulse);

void m3ApplyAngularImpulseInternal(m3World* world, int32_t index, m3Vec3 impulse);

void m3ApplyForceAtPointInternal(m3World* world, int32_t index, m3Vec3 force, m3Pos3 point);

void m3ApplyImpulseAtPointInternal(m3World* world, int32_t index, m3Vec3 impulse, m3Pos3 point);

// Internal mutation functions: the ONLY paths that change state. The
// public API validates, journals, then calls these; replay calls them
// directly, so a replayed world takes the identical code path.
int32_t m3CreateBodyInternal(m3World* world, const m3BodyDef* def);

// wake false leaves what lay on it, and what was joined to it, asleep.
void m3DestroyBodyInternal(m3World* world, int32_t index, bool wake);

void m3SetLinearVelocityInternal(m3World* world, int32_t index, m3Vec3 velocity);

void m3SetAngularVelocityInternal(m3World* world, int32_t index, m3Vec3 velocity);

// Gravity scale and damping (m3BodyParam), the bullet flag and user
// data: the paths the setters and replay share.
void m3SetBodyParamInternal(m3World* world, int32_t index, int32_t param, float value);
void m3SetBulletInternal(m3World* world, int32_t index, int bullet);
// Sets a body's contact dominance and wakes it when it is dynamic.
void m3SetDominanceInternal(m3World* world, int32_t index, int8_t dominance);

#endif // MAUL3D_SRC_BODY_H
