// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// What a bullet meets may move. If the bullet waited where they met while the
// other went on to where it ends, the two would be apart again when the next step
// looks for their contact. So the bullet goes along with the other to the end of its
// way. Their velocities stay, and the next step's contact changes them.
//
// Only the bullet is ever put elsewhere. The other goes all its way, whatever it touches
// or hangs on, so nothing waits and nothing is pressed or torn. It has to be no lighter
// than the bullet, or a pebble would carry a rock. And the bullet has to fly free: with
// no joint and no contact but one with the body it meets. Where something is ahead on the way
// along, or an axis is locked against it, the bullet does not go. It is swept as any fast body
// then, and one that is slow is run over.

#include "bullets.h"

#include "continuous.h"
#include "fast_bodies.h"
#include "integrate.h"
#include "manifold.h"

// Whether a bullet goes along with a body that moves: that is no lighter as a contact
// counts it, by its mass or by its dominance where that differs. The line is drawn well
// below equal masses, which are common and which rounding would put on either side.
M3_NODISCARD static bool TakesAlong(const m3Bodies* bodies, int32_t body, int32_t bullet)
{
    int32_t over = (int32_t)bodies->dominance[body] - (int32_t)bodies->dominance[bullet];
    return bodies->types[body] == (uint8_t)m3_kinematicBody || over > 0 ||
           (over == 0 && 0.75f * bodies->invMass[body] <= bodies->invMass[bullet]);
}

// Whether a body is one ball around its center of mass, which looks the same however it
// turned.
M3_NODISCARD static bool IsBall(const m3World* world, int32_t body)
{
    int32_t shape = world->bodies.bodyShapeHead[body];
    if (shape == -1 || world->shapes.shapeNext[shape] != -1 ||
        world->shapes.shapeType[shape] != (uint8_t)m3_sphereShape ||
        world->shapes.shapeHasOffset[shape] != 0)
    {
        return false;
    }
    m3Vec3 scratch[2];
    m3DistanceProxy proxy = m3MakeShapeProxy(world, shape, scratch);
    m3Vec3 off = m3Sub3(proxy.points[0], world->bodies.localCenters[body]);
    return m3Dot3(off, off) < 1.0e-8f;
}

// Takes what a body is locked against out of a way that hardly goes there. Returns whether
// no more than that is lost.
M3_NODISCARD static bool KeepLocks(uint32_t locks, m3Vec3* way, float most)
{
    float along[3] = {way->x, way->y, way->z};
    bool kept = true;
    for (int32_t k = 0; k < 3; ++k)
    {
        if ((locks & (1u << k)) != 0)
        {
            kept = kept && m3AbsF(along[k]) <= most;
            along[k] = 0.0f;
        }
    }
    *way = (m3Vec3){along[0], along[1], along[2]};
    return kept;
}

// How a bullet goes along with the body it met: its turn, and the way of its center, which
// is the origin here. Returns whether nothing holds it from that.
M3_NODISCARD static bool WayAlong(const m3Sweeper* first, const m3Sweep* its, m3Vec3* way,
                                  m3Quat* turn)
{
    const m3World* world = first->world;
    const float farthest = 5.0e4f; // from here on the part of the step is coarser than a slop
    uint32_t locks = world->bodies.bodyLocks[first->body];
    m3Vec3 all = m3Sub3(its->c2, its->c1);
    if (!(m3Dot3(all, all) < farthest * farthest))
    {
        return false;
    }
    *turn = (m3Quat){0.0f, 0.0f, 0.0f, 1.0f};
    *way = m3MulSV3(1.0f - first->fraction, all);
    if (!IsBall(world, first->met))
    {
        m3Transform from = m3GetSweepTransform(its, first->fraction);
        m3Transform to = m3GetSweepTransform(its, 1.0f);
        m3Quat q = m3MulQuat(to.q, (m3Quat){-from.q.x, -from.q.y, -from.q.z, from.q.w});
        // Its center goes round with the body, and it turns by itself as far as it may.
        m3Vec3 held =
            m3RotateVec3(q, (m3Vec3){(float)-from.p.x, (float)-from.p.y, (float)-from.p.z});
        m3Vec3 axis = {q.x, q.y, q.z};
        if (KeepLocks(locks >> 3, &axis, 1.0e-4f))
        {
            *turn = m3NormalizeQuat((m3Quat){axis.x, axis.y, axis.z, q.w});
        }
        *way = (m3Vec3){(float)to.p.x + held.x, (float)to.p.y + held.y, (float)to.p.z + held.z};
    }
    return KeepLocks(locks, way, 1.0e-3f);
}

// The box of a body's way from a place on, wherever it turns.
static m3Aabb3d BoxOfWay(const m3World* world, int32_t body, m3Pos3 from, m3Vec3 way)
{
    const double at[3] = {from.x, from.y, from.z};
    const float along[3] = {way.x, way.y, way.z};
    double reach = (double)(world->bodies.maxExtents[body] + M3_AABB_MARGIN);
    m3Aabb3d box;
    for (int32_t k = 0; k < 3; ++k)
    {
        box.lo[k] = at[k] + (double)m3MinF(along[k], 0.0f) - reach;
        box.hi[k] = at[k] + (double)m3MaxF(along[k], 0.0f) + reach;
    }
    return box;
}

// Moves a bullet from its impact along with the body it met there, to the end of that
// one's way. Returns whether nothing is ahead, and else leaves it as it is.
M3_NODISCARD static bool GoesAlong(const m3Sweeper* first, uint8_t* marks)
{
    m3World* world = first->world;
    int32_t body = first->body;
    m3Transform* xf = &world->bodies.transforms[body];
    const m3Transform own = *xf;
    const m3Vec3 spin = world->bodies.angularVelocities[body];
    m3PutBack(first);
    world->bodies.angularVelocities[body] = spin; // it goes on by another's way, not its own
    m3Vec3 arm = m3RotateVec3(xf->q, world->bodies.localCenters[body]);
    m3Sweeper leg = *first;
    leg.base = (m3Pos3){xf->p.x + (double)arm.x, xf->p.y + (double)arm.y, xf->p.z + (double)arm.z};
    m3Sweep its = m3BodySweep(world, first->met, first->starts, leg.base);
    m3Vec3 way;
    m3Quat turn;
    if (!WayAlong(first, &its, &way, &turn))
    {
        *xf = own;
        return false;
    }

    // What the bullet would touch at the end of the way is ahead too: the next step would
    // close the two in on it.
    const float touch = 0.02f;
    float length = m3Length3(way);
    leg.sweep.c1 = (m3Vec3){0.0f, 0.0f, 0.0f};
    leg.sweep.c2 = m3MulSV3(length > 0.0f ? 1.0f + touch / length : 1.0f, way);
    leg.sweep.q1 = xf->q;
    leg.sweep.q2 = m3NormalizeQuat(m3MulQuat(turn, xf->q));
    leg.fraction = 1.0f;
    leg.met = -1;
    leg.bullet = false;
    leg.marked = NULL;
    leg.carrier = first->met;
    leg.from = first->fraction;
    leg.marks = marks;
    m3Aabb3d box = BoxOfWay(world, body, leg.base, leg.sweep.c2);
    m3GrowAcross(world, first->starts, &box, marks);
    m3FindImpact(&leg);
    if (leg.fraction < 1.0f)
    {
        *xf = own;
        return false;
    }
    leg.sweep.c2 = way;
    xf->q = leg.sweep.q2;
    arm = m3RotateVec3(xf->q, world->bodies.localCenters[body]);
    xf->p = (m3Pos3){leg.base.x + (double)way.x - (double)arm.x,
                     leg.base.y + (double)way.y - (double)arm.y,
                     leg.base.z + (double)way.z - (double)arm.z};
    (void)m3HoldInFront(&leg);
    return true;
}

void m3SweepBullets(m3World* world, const m3Starts* starts, const m3ContactPlan* solved,
                    uint8_t* marks, const m3BulletHit* hits)
{
    bool strays = m3GrowStrays(world, starts, marks);
    for (int32_t i = 0; i < world->bodies.bodyPool.maxIndex; ++i)
    {
        if ((marks[i] & m3_markFree) == 0)
        {
            continue;
        }
        const m3Sweeper own = m3MakeSweeper(world, i, starts, solved);
        m3Sweeper sw = own;
        sw.fast = (marks[i] & m3_markFast) != 0;
        if (sw.fast && (hits[i].met < 0 || (marks[hits[i].met] & m3_markStopped) == 0))
        {
            // It has met all but what left its box or was stopped after it.
            sw.met = hits[i].met;
            sw.fraction = hits[i].fraction;
            sw.marked = marks;
        }
        if (sw.marked == NULL || strays)
        {
            m3FindImpact(&sw);
        }
        // One that touches a body goes along with that one only, which is what pushes it.
        bool elsewhere = hits[i].touches >= 0 && hits[i].touches != sw.met;
        if (sw.met < 0 || elsewhere || m3Stands(world, sw.met) ||
            !TakesAlong(&world->bodies, sw.met, i) || !GoesAlong(&sw, marks))
        {
            // A fast one stays where it met something, a slow one goes its way.
            float until = sw.fast ? sw.fraction : 1.0f;
            sw = own;
            sw.fraction = until;
            m3PutBack(&sw);
            if ((marks[i] & (m3_markFast | m3_markDeep)) != 0)
            {
                (void)m3HoldInFront(&sw);
            }
        }
        world->bodies.transforms[i].p = m3HoldPosition(world->bodies.transforms[i].p);
    }
    m3RenewStrays(world, marks);
}
