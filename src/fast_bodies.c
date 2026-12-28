// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Which bodies the sweeps after a step are for. The tree's boxes are renewed
// only once the sweeps are done, so a sweep that asks the tree alone misses a
// body that came into its way within the step. Those that may have left their
// boxes are few, and are listed for the sweeps to ask besides.

#include "fast_bodies.h"

#include "dynamic_tree.h"
#include "parallel.h"
#include "shape_bounds.h"

#include <string.h>

// How far a body's farthest point is from its center of mass. Only a dynamic
// body keeps that; for another it comes from the bounds of its shapes.
static float ExtentOf(const m3World* world, int32_t body)
{
    if (world->bodies.types[body] == (uint8_t)m3_dynamicBody)
    {
        return world->bodies.maxExtents[body];
    }
    const m3Transform* xf = &world->bodies.transforms[body];
    m3Vec3 r = m3RotateVec3(xf->q, world->bodies.localCenters[body]);
    const double center[3] = {xf->p.x + (double)r.x, xf->p.y + (double)r.y, xf->p.z + (double)r.z};
    float extent = 0.0f;
    for (int32_t s = world->bodies.bodyShapeHead[body]; s != -1; s = world->shapes.shapeNext[s])
    {
        if (world->broadphase.proxyIds[s] != M3_TREE_NULL)
        {
            m3Aabb3d box = m3ShapeBounds(world, s);
            float most[3];
            for (int32_t k = 0; k < 3; ++k)
            {
                most[k] = m3MaxF((float)(center[k] - box.lo[k]), (float)(box.hi[k] - center[k]));
            }
            extent = m3MaxF(extent, m3Length3((m3Vec3){most[0], most[1], most[2]}));
        }
    }
    return extent;
}

float m3SweepReach(const m3World* world, int32_t body, const m3Sweep* sweep, m3Vec3 way)
{
    float turn = m3SweepAngularRateBound(sweep);
    return m3Length3(way) + (turn > 0.0f ? turn * ExtentOf(world, body) : 0.0f);
}

typedef struct FastTask
{
    const m3World* world;
    const m3Pos3* com0;
    const m3Quat* rot0;
    uint8_t* marks;
    bool bullets; // some body is a bullet
} FastTask;

// Whether a shape of a body may have been outside its box in the tree. Every
// point of it came along way to where it ends, but for the turn on the way.
M3_NODISCARD static bool MayStray(const FastTask* task, int32_t body, m3Vec3 way, float turn)
{
    const float along[3] = {way.x, way.y, way.z};
    const m3World* world = task->world;
    for (int32_t s = world->bodies.bodyShapeHead[body]; s != -1; s = world->shapes.shapeNext[s])
    {
        int32_t proxy = world->broadphase.proxyIds[s];
        if (proxy == M3_TREE_NULL || world->shapes.shapeSensor[s] != 0)
        {
            continue;
        }
        m3Aabb3d box = m3ShapeBounds(world, s);
        for (int32_t k = 0; k < 3; ++k)
        {
            box.lo[k] -= (double)(m3MaxF(along[k], 0.0f) + turn);
            box.hi[k] += (double)(turn - m3MinF(along[k], 0.0f));
        }
        if (!m3TreeContains(&world->broadphase.tree, proxy, box.lo, box.hi))
        {
            return true;
        }
    }
    return false;
}

// Marks the bodies of a range. A body reads its own move alone.
static void FastRange(int32_t begin, int32_t end, void* context)
{
    const FastTask* task = (const FastTask*)context;
    const m3World* world = task->world;
    for (int32_t i = begin; i < end; ++i)
    {
        bool dynamic = world->bodies.types[i] == (uint8_t)m3_dynamicBody;
        if (world->bodies.bodyPool.alive[i] == 0 || world->bodies.awake[i] == 0 ||
            (!dynamic && (!task->bullets || world->bodies.types[i] == (uint8_t)m3_staticBody)))
        {
            continue; // what sleeps has not moved
        }
        m3Sweep sweep = m3BodySweep(world, i, task->com0, task->rot0, task->com0[i]);
        m3Vec3 way = m3Sub3(sweep.c2, sweep.c1);
        float turn = m3SweepAngularRateBound(&sweep);
        turn *= dynamic || turn == 0.0f ? world->bodies.maxExtents[i] : ExtentOf(world, i);
        float reach = m3Length3(way) + turn;
        if (dynamic && reach > 0.5f * world->bodies.minExtents[i])
        {
            task->marks[i] |= m3_markFast;
        }
        // Up to the margin of its bounds a body stays in its box.
        if (task->bullets && reach > M3_AABB_MARGIN && world->bodies.bulletFlags[i] == 0 &&
            MayStray(task, i, way, turn))
        {
            task->marks[i] |= m3_markStray;
        }
    }
}

void m3MarkFastBodies(m3World* world, const m3Pos3* com0, const m3Quat* rot0, uint8_t* marks,
                      m3Strays* strays)
{
    int32_t count = world->bodies.bodyPool.maxIndex;
    strays->count = 0;
    strays->bullets = memchr(world->bodies.bulletFlags, 1, (size_t)count) != NULL;
    FastTask task = {world, com0, rot0, marks, strays->bullets};
    const int32_t least = 512;
    if (world->enqueueTask != NULL && count > 2 * least)
    {
        m3RunTasks(world, FastRange, &task, count, least);
    }
    else
    {
        FastRange(0, count, &task);
    }
    for (int32_t i = 0; strays->bullets && i < count; ++i)
    {
        if ((marks[i] & m3_markStray) != 0)
        {
            strays->list[strays->count++] = (m3Stray){i, ExtentOf(world, i)};
        }
    }
}
