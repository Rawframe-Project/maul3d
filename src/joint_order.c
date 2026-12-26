// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Puts the joints of a step into waves and into eights, and runs their passes.

#include "joint_order.h"

#include "world_internal.h"

#include <string.h>

// Joints that can share an eight: a ball by its twist range and its cone, a
// hinge by its limits.
#define LANE_KINDS 8

int64_t m3JointOrderScratchBytes(int64_t bodies, int64_t joints)
{
    return 3 * m3StackBytes(joints, (int64_t)sizeof(int32_t)) + m3StackBytes(joints, 1) +
           m3StackBytes(bodies, 1) + m3StackBytes(joints, (int64_t)sizeof(m3JointKept));
}

// The wave of a joint, one past the last of its dynamic bodies' joints before
// it, and marks the bodies with it.
static uint8_t NextWave(const m3World* world, const m3JointConstraint* c, uint8_t* next)
{
    bool movesA = world->bodies.types[c->bodyA] == (uint8_t)m3_dynamicBody;
    bool movesB = world->bodies.types[c->bodyB] == (uint8_t)m3_dynamicBody;
    uint8_t a = movesA ? next[c->bodyA] : 0;
    uint8_t b = movesB ? next[c->bodyB] : 0;
    uint8_t wave = a > b ? a : b;
    uint8_t after = wave < M3_JOINT_WAVES ? (uint8_t)(wave + 1) : wave;
    if (movesA)
    {
        next[c->bodyA] = after;
    }
    if (movesB)
    {
        next[c->bodyB] = after;
    }
    return wave;
}

// How many waves from the first run apart, on the workers: those before the
// narrow ones at the end.
static int32_t WavesApart(const m3World* world, const int32_t sizes[M3_JOINT_WAVES + 1])
{
    int32_t apart = world->enqueueTask != NULL ? M3_JOINT_WAVES : 0;
    while (apart > 0 && sizes[apart - 1] < M3_JOINT_WAVE_LEAST)
    {
        apart -= 1;
    }
    return apart;
}

typedef struct Units
{
    const m3JointConstraint* joints;
    m3JointOrder* order;
    int32_t* rest; // of a wave, what fills no eight
    int32_t count;
} Units;

// Adds the units of one wave, whose joints stand in at.
static void AddWave(Units* units, const int32_t* at, int32_t count)
{
    int32_t waiting[LANE_KINDS][M3_LANES];
    int32_t sizes[LANE_KINDS] = {0};
    int32_t rest = 0;
    m3JointOrder* order = units->order;
    for (int32_t i = 0; i < count; ++i)
    {
        const m3JointConstraint* c = &units->joints[at[i]];
        if (!m3JointHasLanes(c))
        {
            units->rest[rest++] = at[i];
            continue;
        }
        int32_t kind = (c->type == (uint8_t)m3_revoluteJoint ? 2 : 0) +
                       ((c->flags & M3_JOINT_LIMIT) != 0 ? 1 : 0) +
                       ((c->flags & M3_JOINT_CONE) != 0 ? 4 : 0);
        waiting[kind][sizes[kind]++] = at[i];
        if (sizes[kind] == M3_LANES)
        {
            m3PackJointLanes(&order->lanes[order->laneCount], units->joints, waiting[kind]);
            order->units[units->count++] = ~order->laneCount;
            order->laneCount += 1;
            sizes[kind] = 0;
        }
    }
    for (int32_t kind = 0; kind < LANE_KINDS; ++kind)
    {
        for (int32_t i = 0; i < sizes[kind]; ++i)
        {
            units->rest[rest++] = waiting[kind][i];
        }
    }
    memcpy(order->units + units->count, units->rest, (size_t)rest * sizeof(int32_t));
    units->count += rest;
}

// Where the joints stand by wave: their places in at, those of wave w from
// from[w] to from[w + 1], each wave in the order of the slots.
typedef struct Waves
{
    int32_t* at;
    int32_t* rest; // room for as many
    int32_t from[M3_JOINT_WAVES + 2];
    int32_t sizes[M3_JOINT_WAVES + 1];
} Waves;

M3_NODISCARD static bool SortByWave(m3World* world, const m3JointConstraint* joints, int32_t count,
                                    Waves* out)
{
    m3Stack* scratch = &world->scratch;
    int32_t bodies = world->bodies.bodyPool.maxIndex;
    memset(out, 0, sizeof(*out));
    out->at = (int32_t*)m3StackAlloc(scratch, count * (int32_t)sizeof(int32_t));
    out->rest = (int32_t*)m3StackAlloc(scratch, count * (int32_t)sizeof(int32_t));
    uint8_t* waves = (uint8_t*)m3StackAlloc(scratch, count);
    uint8_t* next = (uint8_t*)m3StackAlloc(scratch, bodies);
    if (out->at == NULL || out->rest == NULL || waves == NULL || next == NULL)
    {
        return false;
    }
    memset(next, 0, (size_t)bodies);
    for (int32_t i = 0; i < count; ++i)
    {
        waves[i] = NextWave(world, &joints[i], next);
        out->sizes[waves[i]] += 1;
    }
    int32_t place[M3_JOINT_WAVES + 1];
    for (int32_t w = 0; w <= M3_JOINT_WAVES; ++w)
    {
        place[w] = out->from[w];
        out->from[w + 1] = out->from[w] + out->sizes[w];
    }
    for (int32_t i = 0; i < count; ++i)
    {
        out->at[place[waves[i]]++] = i;
    }
    return true;
}

// A joint is solved in an eight or alone, so what the eights are and what the
// others keep share the room of one m3JointKept a joint: the eights come first,
// and the others' after the last of them.
_Static_assert(sizeof(m3JointLanes) <= M3_LANES * sizeof(m3JointKept), "an eight fits its joints");

static void GiveRoom(m3JointOrder* order, m3JointConstraint* joints)
{
    void* after = order->lanes + order->laneCount;
    m3JointKept* kept = (m3JointKept*)after;
    order->kept = kept;
    for (int32_t i = 0; i < order->starts[M3_JOINT_WAVES + 1]; ++i)
    {
        int32_t unit = order->units[i];
        if (unit >= 0)
        {
            joints[unit].kept = kept++;
            joints[unit].kept->stands = false;
        }
    }
}

bool m3OrderJoints(m3World* world, m3JointConstraint* joints, int32_t count, m3JointOrder* out)
{
    memset(out, 0, sizeof(*out));
    if (count == 0)
    {
        return true;
    }
    out->units = (int32_t*)m3StackAlloc(&world->scratch, count * (int32_t)sizeof(int32_t));
    out->lanes = (m3JointLanes*)m3StackAlloc(&world->scratch, count * (int32_t)sizeof(m3JointKept));
    Waves waves;
    if (out->units == NULL || out->lanes == NULL || !SortByWave(world, joints, count, &waves))
    {
        return false;
    }
    int32_t apart = WavesApart(world, waves.sizes);
    out->inOrder = count - waves.from[apart];
    Units units = {joints, out, waves.rest, 0};
    for (int32_t w = 0; w < M3_JOINT_WAVES; ++w)
    {
        out->starts[w] = w <= apart ? units.count : out->starts[apart];
        AddWave(&units, waves.at + waves.from[w], waves.sizes[w]);
    }
    out->starts[M3_JOINT_WAVES] = apart < M3_JOINT_WAVES ? out->starts[apart] : units.count;
    // The joints past the last wave share bodies, so they keep their order.
    int32_t past = waves.sizes[M3_JOINT_WAVES];
    memcpy(out->units + units.count, waves.at + waves.from[M3_JOINT_WAVES],
           (size_t)past * sizeof(int32_t));
    out->starts[M3_JOINT_WAVES + 1] = units.count + past;
    GiveRoom(out, joints);
    return true;
}

void m3WarmStartJoints(m3World* world, m3JointConstraint* joints, const m3JointOrder* order,
                       int32_t begin, int32_t end, const m3Vec3* deltaPos, const m3Quat* deltaRot)
{
    for (int32_t i = begin; i < end; ++i)
    {
        int32_t unit = order->units[i];
        if (unit < 0)
        {
            m3WarmStartJointLanes(world, joints, &order->lanes[~unit], deltaPos, deltaRot);
        }
        else
        {
            m3WarmStartJoint(world, &joints[unit], deltaPos, deltaRot);
        }
    }
}

void m3SolveJoints(m3World* world, m3JointConstraint* joints, const m3JointOrder* order,
                   int32_t begin, int32_t end, const m3Vec3* deltaPos, const m3Quat* deltaRot,
                   const m3JointPass* pass)
{
    for (int32_t i = begin; i < end; ++i)
    {
        int32_t unit = order->units[i];
        if (unit < 0)
        {
            m3SolveJointLanes(world, joints, &order->lanes[~unit], deltaPos, deltaRot, pass);
        }
        else
        {
            m3SolveJoint(world, &joints[unit], deltaPos, deltaRot, pass);
        }
    }
}

void m3ForgetJointPoses(const m3JointOrder* order, m3JointConstraint* joints, int32_t count)
{
    for (int32_t i = 0; i < order->laneCount; ++i)
    {
        order->lanes[i].stands = false;
    }
    for (int32_t i = 0; i < count; ++i)
    {
        if (joints[i].kept != NULL) // NULL for one of the eights
        {
            joints[i].kept->stands = false;
        }
    }
}

void m3FinishJointOrder(const m3JointOrder* order, m3JointConstraint* joints)
{
    for (int32_t i = 0; i < order->laneCount; ++i)
    {
        m3UnpackJointLanes(&order->lanes[i], joints);
    }
}
