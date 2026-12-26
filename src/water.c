// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Water volumes: creation, destruction, the sleepers they wake and the
// buoyancy field the step applies.

#include "water.h"

#include "body_state.h"
#include "broad_phase.h"
#include "fpenv.h"
#include "journal.h"
#include "misuse.h"
#include "world_internal.h"

#include <stddef.h>
#include <string.h>

#define M3_WATER_COOKIE ((int32_t)(M3_COOKIE ^ ((int32_t)sizeof(m3WaterVolumeDef) << 8) ^ 7))

m3WaterVolumeDef m3DefaultWaterVolumeDef(void)
{
    m3WaterVolumeDef def;
    memset(&def, 0, sizeof(def));
    def.bounds.upperBound = (m3Pos3){1.0, 1.0, 1.0};
    def.density = 1000.0f;
    def.linearDrag = 2.0f;
    def.angularDrag = 1.0f;
    def.internalValue = M3_WATER_COOKIE;
    return def;
}

static void WakeAroundWater(m3World* world, int32_t slot)
{
    // The tide moves things: sleepers touching the volume wake on
    // create AND destroy (without water under it, a sleeper falls).
    double lo[3] = {world->water.waterLo[slot].x, world->water.waterLo[slot].y,
                    world->water.waterLo[slot].z};
    double hi[3] = {world->water.waterHi[slot].x, world->water.waterHi[slot].y,
                    world->water.waterHi[slot].z};
    m3WakeShapesIn(world, lo, hi);
}

int32_t m3CreateWaterVolumeInternal(m3World* world, const m3WaterVolumeDef* def)
{
    // The full wall, here because replay hands this function
    // raw journal bytes.
    m3Result result = m3BothChecks(m3CheckPosition(def->bounds.lowerBound),
                                   m3CheckPosition(def->bounds.upperBound));
    result = m3BothChecks(result, m3CheckPositive(def->density, M3_DENSITY_LIMIT));
    result = m3BothChecks(result, m3CheckWithinV3(def->flow, M3_SPEED_LIMIT));
    result =
        m3BothChecks(result, m3CheckValid(m3FiniteF(def->linearDrag) && def->linearDrag >= 0.0f &&
                                          m3FiniteF(def->angularDrag) && def->angularDrag >= 0.0f));
    if (result == m3_success && !(def->bounds.upperBound.x > def->bounds.lowerBound.x &&
                                  def->bounds.upperBound.y > def->bounds.lowerBound.y &&
                                  def->bounds.upperBound.z > def->bounds.lowerBound.z))
    {
        result = m3_errorInvalid; // an empty or inverted box
    }
    if (result != m3_success)
    {
        return (int32_t)result;
    }
    int32_t slot = m3IdPoolAlloc(&world->water.waterPool);
    if (slot < 0)
    {
        return M3_CREATE_FULL; // every slot taken: loud at the caller
    }
    world->water.waterLo[slot] = def->bounds.lowerBound;
    world->water.waterHi[slot] = def->bounds.upperBound;
    world->water.waterDensity[slot] = def->density;
    world->water.waterLinDrag[slot] = def->linearDrag;
    world->water.waterAngDrag[slot] = def->angularDrag;
    world->water.waterFlow[slot] = def->flow;
    WakeAroundWater(world, slot);
    return slot;
}

void m3DestroyWaterVolumeInternal(m3World* world, int32_t slot)
{
    WakeAroundWater(world, slot);
    world->water.waterLo[slot] = (m3Pos3){0.0, 0.0, 0.0};
    world->water.waterHi[slot] = (m3Pos3){0.0, 0.0, 0.0};
    world->water.waterDensity[slot] = 0.0f;
    world->water.waterLinDrag[slot] = 0.0f;
    world->water.waterAngDrag[slot] = 0.0f;
    world->water.waterFlow[slot] = (m3Vec3){0.0f, 0.0f, 0.0f};
    m3IdPoolFree(&world->water.waterPool, slot);
}

static M3_NOINLINE m3Result CreateWaterVolumeWorker(m3World* world, const m3WaterVolumeDef* def,
                                                    m3WaterVolumeId* volumeOut)
{
    if (volumeOut == NULL)
    {
        return m3Refuse(world, m3_errorInvalid);
    }
    *volumeOut = m3_nullWaterVolumeId;
    if (m3WorldBusy(world))
    {
        return m3Refuse(world, m3_errorBusy);
    }
    if (world == NULL || def == NULL || def->internalValue != M3_WATER_COOKIE)
    {
        return m3Refuse(world, m3_errorInvalid);
    }
    int32_t slot = m3CreateWaterVolumeInternal(world, def);
    if (slot < 0)
    {
        return m3CreateRefusal(world, slot);
    }
    m3WaterVolumeId id = {slot + 1, world->water.waterPool.generations[slot]};
    if (world->recorder.journalActive != 0)
    {
        m3OpCreateWaterVolume record;
        memset(&record, 0, sizeof(record));
        m3JournalWaterVolumeDef(&record.def, def);
        record.expected = id;
        m3JournalRecord(world, m3_opCreateWaterVolume, &record, (int32_t)sizeof(record));
    }
    *volumeOut = id;
    return m3_success;
}

m3Result m3CreateWaterVolume(m3World* world, const m3WaterVolumeDef* def,
                             m3WaterVolumeId* volumeOut)
{
    uint64_t env = m3FloatEnvEnter();
    m3Result result = CreateWaterVolumeWorker(world, def, volumeOut);
    m3FloatEnvLeave(env);
    return result;
}

static int32_t WaterSlot(const m3World* world, m3WaterVolumeId id)
{
    int32_t index = id.index1 - 1;
    if (world == NULL || !m3IdPoolValid(&world->water.waterPool, index, id.generation))
    {
        return -1;
    }
    return index;
}

bool m3WaterVolume_IsValid(const m3World* world, m3WaterVolumeId volume)
{
    return WaterSlot(world, volume) >= 0;
}

static M3_NOINLINE m3Result DestroyWaterVolumeWorker(m3World* world, m3WaterVolumeId volume)
{
    if (m3WorldBusy(world))
    {
        return m3Refuse(world, m3_errorBusy);
    }
    int32_t slot = WaterSlot(world, volume);
    if (slot < 0)
    {
        return m3Refuse(world, m3MissingId(world, volume.index1));
    }
    if (world->recorder.journalActive != 0)
    {
        m3JournalRecord(world, m3_opDestroyWaterVolume, &volume, (int32_t)sizeof(volume));
    }
    m3DestroyWaterVolumeInternal(world, slot);
    return m3_success;
}

m3Result m3DestroyWaterVolume(m3World* world, m3WaterVolumeId volume)
{
    uint64_t env = m3FloatEnvEnter();
    m3Result result = DestroyWaterVolumeWorker(world, volume);
    m3FloatEnvLeave(env);
    return result;
}

// The part of one shape's box inside one water volume: buoyancy
// opposing gravity at the clipped box's centroid (a half-submerged
// crate rights itself, an off-center bite spins it), and the drag and
// flow weighted by the submerged fraction. Returns that fraction.
static float SubmergeShape(const m3World* world, int32_t k, const double slo[3],
                           const double shi[3], const double com[3], m3Buoyancy* b)
{
    const double wlo[3] = {world->water.waterLo[k].x, world->water.waterLo[k].y,
                           world->water.waterLo[k].z};
    const double whi[3] = {world->water.waterHi[k].x, world->water.waterHi[k].y,
                           world->water.waterHi[k].z};
    double clo[3];
    double chi[3];
    for (int32_t a = 0; a < 3; ++a)
    {
        clo[a] = slo[a] > wlo[a] ? slo[a] : wlo[a];
        chi[a] = shi[a] < whi[a] ? shi[a] : whi[a];
    }
    if (chi[0] <= clo[0] || chi[1] <= clo[1] || chi[2] <= clo[2])
    {
        return 0.0f;
    }
    double shapeVol = (shi[0] - slo[0]) * (shi[1] - slo[1]) * (shi[2] - slo[2]);
    double subVol = (chi[0] - clo[0]) * (chi[1] - clo[1]) * (chi[2] - clo[2]);
    float frac = (float)(subVol / shapeVol);
    frac = frac > 1.0f ? 1.0f : frac;
    m3Vec3 f = m3MulSV3(-(float)subVol * world->water.waterDensity[k], world->gravity);
    m3Vec3 r = {(float)(0.5 * (clo[0] + chi[0]) - com[0]),
                (float)(0.5 * (clo[1] + chi[1]) - com[1]),
                (float)(0.5 * (clo[2] + chi[2]) - com[2])};
    b->force = m3Add3(b->force, f);
    b->torque = m3Add3(b->torque, m3Cross3(r, f));
    b->flow = m3Add3(b->flow, m3MulSV3(frac, world->water.waterFlow[k]));
    b->lin += world->water.waterLinDrag[k] * frac;
    b->ang += world->water.waterAngDrag[k] * frac;
    return frac;
}

bool m3HasWater(const m3World* world)
{
    bool any = false;
    for (int32_t k = 0; k < world->water.waterPool.maxIndex && !any; ++k)
    {
        any = world->water.waterPool.alive[k] != 0;
    }
    return any;
}

// Whether a body can be in any water at all, asked of the ball that holds it. A
// world may have a lake at one end, and most of its bodies elsewhere.
M3_NODISCARD static bool NearWater(const m3World* world, const double com[3], double reach)
{
    bool near = false;
    for (int32_t k = 0; k < world->water.waterPool.maxIndex && !near; ++k)
    {
        const m3Pos3* lo = &world->water.waterLo[k];
        const m3Pos3* hi = &world->water.waterHi[k];
        near = world->water.waterPool.alive[k] != 0 && com[0] + reach > lo->x &&
               com[0] - reach < hi->x && com[1] + reach > lo->y && com[1] - reach < hi->y &&
               com[2] + reach > lo->z && com[2] - reach < hi->z;
    }
    return near;
}

m3Buoyancy m3BuoyancyOf(const m3World* world, int32_t i)
{
    m3Buoyancy field;
    memset(&field, 0, sizeof(field));
    m3Vec3 rlc = m3RotateVec3(world->bodies.transforms[i].q, world->bodies.localCenters[i]);
    const double com[3] = {world->bodies.transforms[i].p.x + (double)rlc.x,
                           world->bodies.transforms[i].p.y + (double)rlc.y,
                           world->bodies.transforms[i].p.z + (double)rlc.z};
    // Twice the margin, for the rounding of the boxes.
    if (!NearWater(world, com, (double)(world->bodies.maxExtents[i] + 2.0f * M3_AABB_MARGIN)))
    {
        return field;
    }
    float fracSum = 0.0f;
    for (int32_t shape = world->bodies.bodyShapeHead[i]; shape >= 0;
         shape = world->shapes.shapeNext[shape])
    {
        double slo[3];
        double shi[3];
        m3ShapeFatAabb(world, shape, slo, shi);
        if (!((shi[0] - slo[0]) * (shi[1] - slo[1]) * (shi[2] - slo[2]) > 0.0))
        {
            continue; // a plane's infinite box never swims
        }
        for (int32_t k = 0; k < world->water.waterPool.maxIndex; ++k)
        {
            if (world->water.waterPool.alive[k] != 0)
            {
                fracSum += SubmergeShape(world, k, slo, shi, com, &field);
            }
        }
    }
    if (fracSum > 0.0f)
    {
        field.flow = m3MulSV3(1.0f / fracSum, field.flow);
    }
    return field;
}
