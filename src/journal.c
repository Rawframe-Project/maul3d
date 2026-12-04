// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Journal recording and the atomic replay entry point. The per-op
// handlers live in journal_replay*.c.

#include "journal.h"

#include "misuse.h"
#include "state_prefix.h"
#include "world_internal.h"

#include <stddef.h>
#include <string.h>

void m3JournalRecordParts(m3World* world, int32_t op, const m3JournalPart* parts, int32_t partCount)
{
    if (world->recorder.journalActive == 0)
    {
        return;
    }
    // Start set the buffer and put the cursor past the header, each record
    // keeps it within the capacity, and stop clears them together.
    M3_ASSERT(world->recorder.journalBuffer != NULL &&
              world->recorder.journalCursor >= M3_JOURNAL_HEADER_BYTES &&
              world->recorder.journalCursor <= world->recorder.journalCapacity);
    M3_ASSERT(op >= m3_opStep && op < m3_opCount); // the engine's own op numbers
    int64_t bytes = 0;
    for (int32_t i = 0; i < partCount; ++i)
    {
        bytes += parts[i].bytes;
    }
    if (world->recorder.journalCursor + 8 + bytes > world->recorder.journalCapacity)
    {
        // Loud overflow: latch and stop recording; the stop then
        // returns m3_errorCapacity.
        world->recorder.journalOverflow = 1;
        world->recorder.journalActive = 0;
        return;
    }
    uint8_t* out = world->recorder.journalBuffer + world->recorder.journalCursor;
    int32_t payloadBytes = (int32_t)bytes;
    memcpy(out, &op, 4);
    memcpy(out + 4, &payloadBytes, 4);
    int32_t at = 8;
    for (int32_t i = 0; i < partCount; ++i)
    {
        memcpy(out + at, parts[i].data, (size_t)parts[i].bytes);
        at += parts[i].bytes;
    }
    world->recorder.journalCursor += at;
}

void m3JournalRecord(m3World* world, int32_t op, const void* payload, int32_t bytes)
{
    m3JournalPart part = {payload, bytes};
    m3JournalRecordParts(world, op, &part, 1);
}

void m3JournalBodyDef(m3BodyDef* out, const m3BodyDef* def)
{
    memset(out, 0, sizeof(*out));
    out->type = def->type;
    out->position = def->position;
    out->rotation = def->rotation;
    out->linearVelocity = def->linearVelocity;
    out->angularVelocity = def->angularVelocity;
    out->gravityScale = def->gravityScale;
    out->linearDamping = def->linearDamping;
    out->angularDamping = def->angularDamping;
    out->userData = def->userData;
    out->enableBullet = def->enableBullet;
    out->motionLocks = def->motionLocks;
    out->enableSleep = def->enableSleep;
    out->sleepThreshold = def->sleepThreshold;
    out->enable = def->enable;
    out->enableFastRotation = def->enableFastRotation;
    out->internalValue = def->internalValue;
    out->dominance = def->dominance;
}

void m3JournalCharacterDef(m3CharacterDef* out, const m3CharacterDef* def)
{
    memset(out, 0, sizeof(*out));
    out->position = def->position;
    out->radius = def->radius;
    out->halfHeight = def->halfHeight;
    out->maxSlopeAngle = def->maxSlopeAngle;
    out->snapDistance = def->snapDistance;
    out->skin = def->skin;
    out->stepHeight = def->stepHeight;
    out->mass = def->mass;
    out->pushMaxMassRatio = def->pushMaxMassRatio;
    out->userData = def->userData;
    out->internalValue = def->internalValue;
}

void m3JournalSoftBodyDef(m3SoftBodyDef* out, const m3SoftBodyDef* def)
{
    out->position = def->position;
    out->countX = def->countX;
    out->countY = def->countY;
    out->countZ = def->countZ;
    out->spacing = def->spacing;
    out->particleMass = def->particleMass;
    out->compliance = def->compliance;
    out->radius = def->radius;
    out->gravityScale = def->gravityScale;
    out->userData = def->userData;
    out->bendCompliance = def->bendCompliance;
    out->pressure = def->pressure;
    out->maxDeviation = def->maxDeviation;
    out->internalValue = def->internalValue;
}

static void JournalWheelDef(m3WheelDef* out, const m3WheelDef* def)
{
    out->anchor = def->anchor;
    out->direction = def->direction;
    out->restLength = def->restLength;
    out->travel = def->travel;
    out->springHertz = def->springHertz;
    out->springDampingRatio = def->springDampingRatio;
    out->radius = def->radius;
    out->steerable = def->steerable;
    out->driven = def->driven;
    out->brakeShare = def->brakeShare;
}

void m3JournalVehicleDef(m3VehicleDef* out, const m3VehicleDef* def)
{
    memset(out, 0, sizeof(*out));
    out->chassisId = def->chassisId;
    out->wheelCount = def->wheelCount;
    for (int32_t w = 0; w < M3_MAX_VEHICLE_WHEELS; ++w)
    {
        JournalWheelDef(&out->wheels[w], &def->wheels[w]);
    }
    out->maxSteerAngle = def->maxSteerAngle;
    out->driveForce = def->driveForce;
    out->brakeForce = def->brakeForce;
    out->tireGrip = def->tireGrip;
    out->leanStabilization = def->leanStabilization;
    out->userData = def->userData;
    out->internalValue = def->internalValue;
}

void m3JournalWaterVolumeDef(m3WaterVolumeDef* out, const m3WaterVolumeDef* def)
{
    memset(out, 0, sizeof(*out));
    out->bounds.lowerBound = def->bounds.lowerBound;
    out->bounds.upperBound = def->bounds.upperBound;
    out->density = def->density;
    out->linearDrag = def->linearDrag;
    out->angularDrag = def->angularDrag;
    out->flow = def->flow;
    out->internalValue = def->internalValue;
}

void m3JournalShapeDef(m3ShapeDef* out, const m3ShapeDef* def)
{
    memset(out, 0, sizeof(*out));
    out->density = def->density;
    out->friction = def->friction;
    out->restitution = def->restitution;
    out->categoryBits = def->categoryBits;
    out->maskBits = def->maskBits;
    out->groupIndex = def->groupIndex;
    out->rollingResistance = def->rollingResistance;
    out->surfaceVelocity = def->surfaceVelocity;
    out->userData = def->userData;
    out->isSensor = def->isSensor;
    out->enableHitEvents = def->enableHitEvents;
    out->enablePreSolveEvents = def->enablePreSolveEvents;
    out->localPosition = def->localPosition;
    out->localRotation = def->localRotation;
    out->internalValue = def->internalValue;
}

void m3JournalJointDef(m3JointDef* out, const m3JointDef* def)
{
    memset(out, 0, sizeof(*out));
    out->type = def->type;
    out->bodyIdA = def->bodyIdA;
    out->bodyIdB = def->bodyIdB;
    out->localAnchorA = def->localAnchorA;
    out->localAnchorB = def->localAnchorB;
    out->localAxisA = def->localAxisA;
    out->localAxisB = def->localAxisB;
    out->enableLimit = def->enableLimit;
    out->lowerLimit = def->lowerLimit;
    out->upperLimit = def->upperLimit;
    out->enableMotor = def->enableMotor;
    out->motorSpeed = def->motorSpeed;
    out->maxMotorEffort = def->maxMotorEffort;
    out->enableCone = def->enableCone;
    out->coneAngle = def->coneAngle;
    out->enableConnectedCollision = def->enableConnectedCollision;
    memcpy(out->genericLinear, def->genericLinear, sizeof(out->genericLinear));
    memcpy(out->genericAngular, def->genericAngular, sizeof(out->genericAngular));
    out->genericMotorAxis = def->genericMotorAxis;
    memcpy(out->genericLinearLower, def->genericLinearLower, sizeof(out->genericLinearLower));
    memcpy(out->genericLinearUpper, def->genericLinearUpper, sizeof(out->genericLinearUpper));
    memcpy(out->genericAngularLower, def->genericAngularLower, sizeof(out->genericAngularLower));
    memcpy(out->genericAngularUpper, def->genericAngularUpper, sizeof(out->genericAngularUpper));
    out->genericSpring = def->genericSpring;
    memcpy(out->genericSpringHertz, def->genericSpringHertz, sizeof(out->genericSpringHertz));
    memcpy(out->genericSpringDampingRatio, def->genericSpringDampingRatio,
           sizeof(out->genericSpringDampingRatio));
    memcpy(out->genericTarget, def->genericTarget, sizeof(out->genericTarget));
    memcpy(out->genericLimitHertz, def->genericLimitHertz, sizeof(out->genericLimitHertz));
    memcpy(out->genericLimitDampingRatio, def->genericLimitDampingRatio,
           sizeof(out->genericLimitDampingRatio));
    out->ratio = def->ratio;
    out->groundAnchorA = def->groundAnchorA;
    out->groundAnchorB = def->groundAnchorB;
    out->maxForce = def->maxForce;
    out->maxTorque = def->maxTorque;
    out->minLength = def->minLength;
    out->maxLength = def->maxLength;
    out->length = def->length;
    out->enableSpring = def->enableSpring;
    out->springHertz = def->springHertz;
    out->springDampingRatio = def->springDampingRatio;
    out->internalValue = def->internalValue;
}

void m3JournalDrivetrainDef(m3DrivetrainDef* out, const m3DrivetrainDef* def)
{
    memset(out, 0, sizeof(*out));
    out->curveCount = def->curveCount;
    memcpy(out->curveRpm, def->curveRpm, sizeof(out->curveRpm));
    memcpy(out->curveTorque, def->curveTorque, sizeof(out->curveTorque));
    out->gearCount = def->gearCount;
    memcpy(out->gearRatio, def->gearRatio, sizeof(out->gearRatio));
    out->reverseRatio = def->reverseRatio;
    out->finalDrive = def->finalDrive;
    out->shiftUpRpm = def->shiftUpRpm;
    out->shiftDownRpm = def->shiftDownRpm;
    out->clutchSteps = def->clutchSteps;
    out->enableAutoShift = def->enableAutoShift;
    out->differentialMode = def->differentialMode;
    out->differentialCoupling = def->differentialCoupling;
    out->internalValue = def->internalValue;
}

void m3JournalExplosionDef(m3ExplosionDef* out, const m3ExplosionDef* def)
{
    out->position = def->position;
    out->filter.categoryBits = def->filter.categoryBits;
    out->filter.maskBits = def->filter.maskBits;
    out->radius = def->radius;
    out->falloff = def->falloff;
    out->impulsePerArea = def->impulsePerArea;
    out->voxelCarve = def->voxelCarve;
    out->softPush = def->softPush;
    out->internalValue = def->internalValue;
}

m3Result m3World_StartJournal(m3World* world, void* buffer, int64_t capacity)
{
    if (m3WorldBusy(world))
    {
        return m3Refuse(world, m3_errorBusy);
    }
    // The buffer holds at least the tape's header, which is written now,
    // and no more than this target's memory can.
    if (world == NULL || buffer == NULL || capacity < M3_JOURNAL_HEADER_BYTES ||
        !m3SizeFitsMemory(capacity))
    {
        return m3Refuse(world, m3_errorInvalid);
    }
    if (world->recorder.journalActive != 0)
    {
        return m3Refuse(world, m3_errorState);
    }
    m3StatePrefix header =
        m3MakeStatePrefix(M3_JOURNAL_MAGIC, M3_JOURNAL_VERSION, M3_JOURNAL_HEADER_BYTES);
    memcpy(buffer, &header, sizeof(header));
    world->recorder.journalBuffer = (uint8_t*)buffer;
    world->recorder.journalCapacity = capacity;
    world->recorder.journalCursor = M3_JOURNAL_HEADER_BYTES;
    world->recorder.journalActive = 1;
    world->recorder.journalOverflow = 0;
    return m3_success;
}

m3Result m3World_StopJournal(m3World* world, int64_t* bytesOut)
{
    // A stop made from the world's own callback writes nothing: the call in
    // progress may have written bytesOut. Every other failure clears it.
    if (m3WorldBusy(world))
    {
        return m3Refuse(world, m3_errorBusy);
    }
    if (bytesOut != NULL)
    {
        *bytesOut = 0;
    }
    if (world == NULL || bytesOut == NULL)
    {
        return m3Refuse(world, m3_errorInvalid);
    }
    // An overflow stops the recording but leaves the journal to stop, so
    // the stop can report it.
    bool overflow = world->recorder.journalOverflow != 0;
    if (world->recorder.journalActive == 0 && !overflow)
    {
        return m3Refuse(world, m3_errorState);
    }
    int64_t bytes = world->recorder.journalCursor;
    world->recorder.journalBuffer = NULL;
    world->recorder.journalCapacity = 0;
    world->recorder.journalCursor = 0;
    world->recorder.journalActive = 0;
    world->recorder.journalOverflow = 0;
    if (overflow)
    {
        return m3_errorCapacity; // the buffer filled up: the tape is unusable
    }
    *bytesOut = bytes;
    return m3_success;
}
