// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Which bodies the sweeps after a step are for. The tree's boxes are renewed
// only once the sweeps are done, and a body that came into a bullet's way within
// the step would not be found there. The few that may have left their boxes get
// larger ones for as long as the bullets ask.

#include "fast_bodies.h"

#include "broad_phase.h"
#include "dynamic_tree.h"
#include "pair_search.h"
#include "parallel.h"
#include "shape_bounds.h"

#include <math.h>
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
    bool bullets;  // a bullet is awake
    m3Aabb3d ways; // of all bullets that are
} FastTask;

// The box of all of a shape's way: every point of it came along way to where it
// ends, but for the turn on the way.
static m3Aabb3d WayBox(const m3World* world, int32_t shape, m3Vec3 way, float turn)
{
    const float along[3] = {way.x, way.y, way.z};
    m3Aabb3d box = m3ShapeBounds(world, shape);
    for (int32_t k = 0; k < 3; ++k)
    {
        box.lo[k] -= (double)(m3MaxF(along[k], 0.0f) + turn);
        box.hi[k] += (double)(turn - m3MinF(along[k], 0.0f));
    }
    return box;
}

// Whether a bullet can meet a shape that moves.
M3_NODISCARD static bool CanBeMet(const m3World* world, int32_t shape)
{
    return world->broadphase.proxyIds[shape] != M3_TREE_NULL &&
           world->shapes.shapeSensor[shape] == 0;
}

// Grows a box to hold a body's way, wherever it turned.
static void HoldWay(const m3World* world, int32_t body, const m3Pos3* com0, m3Aabb3d* box)
{
    double reach = (double)(world->bodies.maxExtents[body] + M3_AABB_MARGIN);
    m3Pos3 p = world->bodies.transforms[body].p;
    m3Vec3 r = m3RotateVec3(world->bodies.transforms[body].q, world->bodies.localCenters[body]);
    const double from[3] = {com0[body].x, com0[body].y, com0[body].z};
    const double to[3] = {p.x + (double)r.x, p.y + (double)r.y, p.z + (double)r.z};
    for (int32_t k = 0; k < 3; ++k)
    {
        box->lo[k] = fmin(box->lo[k], fmin(from[k], to[k]) - reach);
        box->hi[k] = fmax(box->hi[k], fmax(from[k], to[k]) + reach);
    }
}

// Whether a shape of a body may have been outside its box in the tree, and near
// the way of a bullet.
M3_NODISCARD static bool MayStray(const m3World* world, int32_t body, m3Vec3 way, float turn,
                                  const m3Aabb3d* ways)
{
    bool stray = false;
    for (int32_t s = world->bodies.bodyShapeHead[body]; s != -1 && !stray;
         s = world->shapes.shapeNext[s])
    {
        if (CanBeMet(world, s))
        {
            m3Aabb3d box = WayBox(world, s, way, turn);
            stray = m3BoundsOverlap(&box, ways) &&
                    !m3TreeContains(&world->broadphase.tree, world->broadphase.proxyIds[s], box.lo,
                                    box.hi);
        }
    }
    return stray;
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
            MayStray(world, i, way, turn, &task->ways))
        {
            task->marks[i] |= m3_markStray;
        }
    }
}

bool m3MarkFastBodies(m3World* world, const m3Pos3* com0, const m3Quat* rot0, uint8_t* marks)
{
    int32_t count = world->bodies.bodyPool.maxIndex;
    FastTask task = {world, com0,
                     rot0,  marks,
                     false, {{HUGE_VAL, HUGE_VAL, HUGE_VAL}, {-HUGE_VAL, -HUGE_VAL, -HUGE_VAL}}};
    if (memchr(world->bodies.bulletFlags, 1, (size_t)count) != NULL)
    {
        for (int32_t i = 0; i < count; ++i)
        {
            if (world->bodies.bulletFlags[i] != 0 && world->bodies.awake[i] != 0)
            {
                task.bullets = true;
                HoldWay(world, i, com0, &task.ways);
            }
        }
    }
    const int32_t least = 512;
    if (world->enqueueTask != NULL && count > 2 * least)
    {
        m3RunTasks(world, FastRange, &task, count, least);
    }
    else
    {
        FastRange(0, count, &task);
    }
    return task.bullets;
}

void m3GrowStrays(m3World* world, const m3Pos3* com0, const m3Quat* rot0, const uint8_t* marks)
{
    for (int32_t i = 0; i < world->bodies.bodyPool.maxIndex; ++i)
    {
        if ((marks[i] & m3_markStray) == 0)
        {
            continue;
        }
        m3Sweep sweep = m3BodySweep(world, i, com0, rot0, com0[i]);
        m3Vec3 way = m3Sub3(sweep.c2, sweep.c1);
        float turn = m3SweepReach(world, i, &sweep, (m3Vec3){0.0f, 0.0f, 0.0f});
        for (int32_t s = world->bodies.bodyShapeHead[i]; s != -1; s = world->shapes.shapeNext[s])
        {
            if (CanBeMet(world, s))
            {
                m3Aabb3d box = WayBox(world, s, way, turn);
                m3TreeGrow(&world->broadphase.tree, world->broadphase.proxyIds[s], box.lo, box.hi);
            }
        }
    }
}

void m3RenewStrays(m3World* world, const uint8_t* marks)
{
    for (int32_t i = 0; i < world->bodies.bodyPool.maxIndex; ++i)
    {
        for (int32_t s = (marks[i] & m3_markStray) != 0 ? world->bodies.bodyShapeHead[i] : -1;
             s != -1; s = world->shapes.shapeNext[s])
        {
            if (CanBeMet(world, s))
            {
                m3RenewProxy(world, s);
            }
        }
    }
}
