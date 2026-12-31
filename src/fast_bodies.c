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
#include "softbody_push.h"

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
    const int32_t* movers;
    const m3Starts* starts;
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
static void HoldWay(const m3World* world, int32_t body, const m3Starts* starts, m3Aabb3d* box)
{
    double reach = (double)(world->bodies.maxExtents[body] + M3_AABB_MARGIN);
    m3Pos3 p = world->bodies.transforms[body].p;
    m3Vec3 r = m3RotateVec3(world->bodies.transforms[body].q, world->bodies.localCenters[body]);
    m3Pos3 start = m3CenterBefore(world, body, starts);
    const double from[3] = {start.x, start.y, start.z};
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

// Whether a ball around where a body's center of mass began the step reaches the ways of
// the bullets. It is asked first, since the bounds of a shape take longer.
M3_NODISCARD static bool IsNear(const m3Aabb3d* ways, m3Pos3 center, double radius)
{
    return (center.x + radius >= ways->lo[0]) & (center.x - radius <= ways->hi[0]) &
           (center.y + radius >= ways->lo[1]) & (center.y - radius <= ways->hi[1]) &
           (center.z + radius >= ways->lo[2]) & (center.z - radius <= ways->hi[2]);
}

// Whether a body that moved may have left a box of its own in the tree near some ways. Up to
// the margin of its bounds a body stays in its box.
M3_NODISCARD static bool StraysNear(const m3World* world, int32_t body, m3Pos3 start, m3Vec3 way,
                                    float turn, const m3Aabb3d* ways)
{
    float reach = m3Length3(way) + turn;
    return reach > M3_AABB_MARGIN &&
           (world->bodies.types[body] != (uint8_t)m3_dynamicBody ||
            IsNear(ways, start, (double)(world->bodies.maxExtents[body] + 2.0f * reach))) &&
           MayStray(world, body, way, turn, ways);
}

// Marks the movers of a range. A body reads its own move alone.
static void FastRange(int32_t begin, int32_t end, void* context)
{
    const FastTask* task = (const FastTask*)context;
    const m3World* world = task->world;
    for (int32_t m = begin; m < end; ++m)
    {
        int32_t i = task->movers[m];
        bool dynamic = world->bodies.types[i] == (uint8_t)m3_dynamicBody;
        if (world->bodies.awake[i] == 0 || (!dynamic && !task->bullets))
        {
            continue;
        }
        m3Sweep sweep = m3SweepFrom(world, i, task->starts->centers[i], task->starts->rotations[i],
                                    task->starts->centers[i]);
        m3Vec3 way = m3Sub3(sweep.c2, sweep.c1);
        float turn = m3SweepAngularRateBound(&sweep);
        turn *= dynamic || turn == 0.0f ? world->bodies.maxExtents[i] : ExtentOf(world, i);
        float reach = m3Length3(way) + turn;
        if (dynamic && reach > 0.5f * world->bodies.minExtents[i])
        {
            task->marks[i] |= m3_markFast;
        }
        task->marks[i] |= reach > M3_AABB_MARGIN ? m3_markMoved : 0;
        if (task->bullets && !m3IsBullet(world, i) &&
            StraysNear(world, i, task->starts->centers[i], way, turn, &task->ways))
        {
            task->marks[i] |= m3_markStray;
        }
    }
}

// What a bullet touches, where that is not one body.
enum
{
    NO_BODY = -1,
    SEVERAL = -2,
};

M3_NODISCARD static bool IsAwakeBullet(const m3World* world, int32_t body)
{
    return m3IsBullet(world, body) && world->bodies.bodyPool.alive[body] != 0 &&
           world->bodies.awake[body] != 0;
}

// Whether something ties a body to another: a joint, but for one that only keeps
// two bodies from colliding, or a particle of a soft body.
M3_NODISCARD static bool IsTied(const m3World* world, int32_t body)
{
    const m3Joints* joints = &world->joints;
    bool tied = false;
    for (int32_t j = joints->bodyJointHead[body]; j != -1 && !tied;
         j = joints->jointBodyA[j] == body ? joints->jointNextA[j] : joints->jointNextB[j])
    {
        tied = joints->jointType[j] != (uint8_t)m3_filterJoint;
    }
    const m3SoftBodies* soft = &world->softBodies;
    for (int32_t slot = 0; slot < soft->softPool.maxIndex && !tied; ++slot)
    {
        int32_t anchors = soft->softPool.alive[slot] != 0 ? soft->softAnchorCount[slot] : 0;
        for (int32_t a = 0; a < anchors; ++a)
        {
            tied = tied || soft->softAnchorBody[slot * M3_MAX_SOFTBODY_ANCHORS + a] == body;
        }
    }
    return tied;
}

// Notes for a bullet that it touches a body.
static void NoteTouch(const m3World* world, m3BulletHit* hits, int32_t bullet, int32_t body)
{
    if (m3IsBullet(world, bullet))
    {
        int32_t before = hits[bullet].touches;
        hits[bullet].touches = before == NO_BODY || before == body ? body : SEVERAL;
    }
}

// Marks the bullets that fly free: with no contact, or with one body alone that moves, which
// may take them along like one they come to. Returns whether there is one.
M3_NODISCARD static bool MarkFreeBullets(const m3World* world, const m3ContactPlan* solved,
                                         const uint8_t* soft, uint8_t* marks, m3BulletHit* hits)
{
    const m3Bodies* bodies = &world->bodies;
    int32_t count = bodies->bodyPool.maxIndex;
    if (memchr(bodies->bulletFlags, 1, (size_t)count) == NULL)
    {
        return false;
    }
    for (int32_t i = 0; i < count; ++i)
    {
        hits[i].touches = NO_BODY;
    }
    for (int32_t i = 0; i < solved->count; ++i)
    {
        const m3ContactConstraint* c = &solved->constraints[i];
        NoteTouch(world, hits, c->bodyA, c->bodyB);
        NoteTouch(world, hits, c->bodyB, c->bodyA);
    }
    bool any = false;
    for (int32_t i = 0; i < count; ++i)
    {
        if (IsAwakeBullet(world, i) && hits[i].touches != SEVERAL &&
            (hits[i].touches == NO_BODY || !m3Stands(world, hits[i].touches)) &&
            (soft[i] & M3_SOFT_TOUCHED) == 0 && !IsTied(world, i))
        {
            marks[i] |= m3_markFree;
            any = true;
        }
    }
    return any;
}

bool m3MarkFastBodies(m3World* world, const int32_t* movers, int32_t moverCount,
                      const m3Starts* starts, const m3ContactPlan* solved, const uint8_t* soft,
                      uint8_t* marks, m3BulletHit* hits)
{
    int32_t count = world->bodies.bodyPool.maxIndex;
    FastTask task = {world,  movers,
                     starts, marks,
                     false,  {{HUGE_VAL, HUGE_VAL, HUGE_VAL}, {-HUGE_VAL, -HUGE_VAL, -HUGE_VAL}}};
    if (MarkFreeBullets(world, solved, soft, marks, hits))
    {
        for (int32_t i = 0; i < count; ++i)
        {
            if ((marks[i] & m3_markFree) != 0)
            {
                task.bullets = true;
                HoldWay(world, i, starts, &task.ways);
            }
        }
    }
    const int32_t least = 512;
    if (world->enqueueTask != NULL && moverCount > 2 * least)
    {
        m3RunTasks(world, FastRange, &task, moverCount, least);
    }
    else
    {
        FastRange(0, moverCount, &task);
    }
    return task.bullets;
}

// Grows the boxes of a body in the tree to all of its way.
static void GrowBoxes(m3World* world, int32_t body, const m3Sweep* sweep)
{
    m3Vec3 way = m3Sub3(sweep->c2, sweep->c1);
    float turn = m3SweepReach(world, body, sweep, (m3Vec3){0.0f, 0.0f, 0.0f});
    for (int32_t s = world->bodies.bodyShapeHead[body]; s != -1; s = world->shapes.shapeNext[s])
    {
        if (CanBeMet(world, s))
        {
            m3Aabb3d box = WayBox(world, s, way, turn);
            m3TreeGrow(&world->broadphase.tree, world->broadphase.proxyIds[s], box.lo, box.hi);
        }
    }
}

bool m3GrowStrays(m3World* world, const m3Starts* starts, const uint8_t* marks)
{
    bool any = false;
    M3_EACH_MOVING(world, i, 0, world->bodies.bodyPool.maxIndex)
    {
        any = any || (marks[i] & (m3_markStray | m3_markStopped)) != 0;
        if ((marks[i] & m3_markStray) == 0)
        {
            continue;
        }
        m3Sweep sweep = m3BodySweep(world, i, starts, starts->centers[i]);
        GrowBoxes(world, i, &sweep);
    }
    return any;
}

// Whether a body's way may come to a box, however it turns there: its shapes stay within
// a ball around its center of mass. Of a kinematic one that is not known.
M3_NODISCARD static bool MayReach(const m3World* world, int32_t body, m3Pos3 start, m3Vec3 way,
                                  const m3Aabb3d* box)
{
    const double from[3] = {start.x, start.y, start.z};
    const float along[3] = {way.x, way.y, way.z};
    double reach = (double)(world->bodies.maxExtents[body] + M3_AABB_MARGIN);
    bool meets = true;
    for (int32_t k = 0; k < 3; ++k)
    {
        meets = meets && from[k] + (double)m3MinF(along[k], 0.0f) - reach <= box->hi[k] &&
                from[k] + (double)m3MaxF(along[k], 0.0f) + reach >= box->lo[k];
    }
    return meets || world->bodies.types[body] != (uint8_t)m3_dynamicBody;
}

void m3GrowAcross(m3World* world, const m3Starts* starts, const m3Aabb3d* way, uint8_t* marks)
{
    M3_EACH_MOVING(world, i, 0, world->bodies.bodyPool.maxIndex)
    {
        if ((marks[i] & (m3_markMoved | m3_markStray | m3_markFree)) != m3_markMoved)
        {
            continue;
        }
        m3Sweep sweep = m3BodySweep(world, i, starts, starts->centers[i]);
        m3Vec3 its = m3Sub3(sweep.c2, sweep.c1);
        if (MayReach(world, i, starts->centers[i], its, way) &&
            StraysNear(world, i, starts->centers[i], its,
                       m3SweepReach(world, i, &sweep, (m3Vec3){0.0f, 0.0f, 0.0f}), way))
        {
            marks[i] |= m3_markStray;
            GrowBoxes(world, i, &sweep);
        }
    }
}

void m3RenewStrays(m3World* world, const uint8_t* marks)
{
    M3_EACH_MOVING(world, i, 0, world->bodies.bodyPool.maxIndex)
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
