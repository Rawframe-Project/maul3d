// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// A contact is made while the two are still up to 2 cm apart, and it has the
// direction from the one to the other as the step begins. For a face that is
// the direction they will meet in. At an edge or a corner it turns as the
// body goes on: a ball that falls past an edge gets a plane that leans in its
// way, and one that runs against a low step gets a steeper slope than there
// is.
//
// So a contact with an edge or a corner that is still apart, and would push
// within the step, is asked for anew where the two will be when they meet. If
// they pass each other, the solver leaves it out, and the sweep still holds
// the body.
//
// A contact with a face stays as it is, also where the body will have left the
// face when it meets it: the ground that goes on there may be too far for a
// contact yet, or its edge set aside for this very face (contact_seams.c), and
// the body would have nothing under it for a step.

#include "contact_ahead.h"

#include "contact_surface.h"
#include "manifold.h"
#include "narrowphase.h"

// How often a contact is asked for on the way.
#define LOOKS 8

// A body's motion in the step, with the mean of what gravity adds to it over
// the substeps: each moves the body at the speed it ends with.
typedef struct Motion
{
    int32_t body;
    m3Transform start;
    m3Vec3 v;
    m3Vec3 w;
} Motion;

static Motion MotionOf(const m3World* world, int32_t body, float dt, float h)
{
    Motion m = {body, world->bodies.transforms[body], world->bodies.linearVelocities[body],
                world->bodies.angularVelocities[body]};
    if (world->bodies.types[body] == (uint8_t)m3_dynamicBody)
    {
        float fall = 0.5f * (dt + h) * world->bodies.gravityScales[body];
        m.v = m3Add3(m.v, m3MulSV3(fall, world->gravity));
    }
    uint8_t locks = world->bodies.bodyLocks[body];
    m.v = (m3Vec3){(locks & 1u) != 0 ? 0.0f : m.v.x, (locks & 2u) != 0 ? 0.0f : m.v.y,
                   (locks & 4u) != 0 ? 0.0f : m.v.z};
    m.w = (m3Vec3){(locks & 8u) != 0 ? 0.0f : m.w.x, (locks & 16u) != 0 ? 0.0f : m.w.y,
                   (locks & 32u) != 0 ? 0.0f : m.w.z};
    return m;
}

// Puts a body where it is after a time, turned about its center of mass.
static void MoveTo(m3World* world, const Motion* m, float t)
{
    m3Vec3 center = world->bodies.localCenters[m->body];
    m3Quat q = m3IntegrateRotation(m->start.q, m3MulSV3(t, m->w));
    m3Vec3 from = m3RotateVec3(m->start.q, center);
    m3Vec3 to = m3RotateVec3(q, center);
    m3Transform xf = {{m->start.p.x + (double)(from.x - to.x) + (double)(t * m->v.x),
                       m->start.p.y + (double)(from.y - to.y) + (double)(t * m->v.y),
                       m->start.p.z + (double)(from.z - to.z) + (double)(t * m->v.z)},
                      q};
    world->bodies.transforms[m->body] = xf;
}

// How fast a point of a contact goes: B's against A's.
static m3Vec3 WayOf(const Motion* a, const Motion* b, const m3ManifoldPoint* p)
{
    return m3Sub3(m3Add3(b->v, m3Cross3(b->w, p->anchorB)),
                  m3Add3(a->v, m3Cross3(a->w, p->anchorA)));
}

// When the first of a contact's points meets its plane: at once if one is
// there already, FLT_MAX if none ever is. aside is how fast that point goes
// along the plane.
static float MeetsAt(const m3Manifold* manifold, const Motion* a, const Motion* b, float* aside)
{
    float first = FLT_MAX;
    *aside = 0.0f;
    for (int32_t k = 0; k < manifold->pointCount; ++k)
    {
        const m3ManifoldPoint* p = &manifold->points[k];
        m3Vec3 way = WayOf(a, b, p);
        float closing = -m3Dot3(way, manifold->normal);
        float t =
            p->separation <= 0.0f ? 0.0f : (closing > 0.0f ? p->separation / closing : FLT_MAX);
        if (t < first)
        {
            first = t;
            *aside = m3Length3(m3Add3(way, m3MulSV3(closing, manifold->normal)));
        }
    }
    return first;
}

// Gives a contact the direction and the points of the one the shapes will have
// after a time, as far apart as they are now along it. What it pushed in the
// last step stays with it.
static void TakeOver(m3Manifold* manifold, const m3Manifold* there, const Motion* a,
                     const Motion* b, float t)
{
    m3Manifold now = *manifold;
    manifold->normal = there->normal;
    manifold->pointCount = there->pointCount;
    for (int32_t k = 0; k < there->pointCount; ++k)
    {
        m3ManifoldPoint* p = &manifold->points[k];
        *p = there->points[k];
        p->separation -= t * m3Dot3(WayOf(a, b, p), there->normal);
        for (int32_t o = 0; o < now.pointCount; ++o)
        {
            if (now.points[o].id == p->id)
            {
                p->normalImpulse = now.points[o].normalImpulse;
                p->flags = (uint16_t)(p->flags | (now.points[o].flags & 1u)); // persisted
            }
        }
    }
}

typedef enum Ahead
{
    AHEAD_AS_IT_IS,
    AHEAD_TURNED,
    AHEAD_PASSES,
} Ahead;

static float LeastSeparation(const m3Manifold* manifold)
{
    float least = FLT_MAX;
    for (int32_t k = 0; k < manifold->pointCount; ++k)
    {
        least = m3MinF(least, manifold->points[k].separation);
    }
    return least;
}

// Moves two bodies on from time t to where their shapes meet, plane by plane,
// and leaves them there. Shapes do not reach each other before they reach a
// plane between them, so no look goes past the touch but where a body turns.
static Ahead GoToTheTouch(m3World* world, const int32_t shapes[2], const Motion motions[2],
                          float dt, float* t, m3Manifold* there)
{
    const float touch = 0.0002f; // closer than this they have met
    const float tooFar = 0.005f;
    for (int32_t look = 0; look < LOOKS; ++look)
    {
        MoveTo(world, &motions[0], *t);
        MoveTo(world, &motions[1], *t);
        *there = m3CollidePair(world, shapes[0], shapes[1]);
        float least = LeastSeparation(there);
        if (least < -tooFar)
        {
            return AHEAD_AS_IT_IS; // it turned into the other on the way
        }
        // Bodies that graze each other come closer in ever shorter ways: what
        // the last look sees is near enough.
        if (least <= touch || (look == LOOKS - 1 && there->pointCount > 0))
        {
            return AHEAD_TURNED;
        }
        float aside;
        float more =
            there->pointCount > 0 ? MeetsAt(there, &motions[0], &motions[1], &aside) : 0.25f * dt;
        if (more >= dt - *t)
        {
            return AHEAD_PASSES;
        }
        *t += more;
    }
    return AHEAD_AS_IT_IS;
}

// Whether a contact is with a face of one of its shapes, given the side. The
// middle of its points tells: a single one can lie on the face's border.
M3_NODISCARD static bool OnFace(const m3World* world, const m3Manifold* manifold, int32_t shape,
                                bool isA)
{
    uint8_t type = world->shapes.shapeType[shape];
    if (type == (uint8_t)m3_sphereShape || type == (uint8_t)m3_capsuleShape)
    {
        return false;
    }
    m3Vec3 sum = {0.0f, 0.0f, 0.0f};
    for (int32_t k = 0; k < manifold->pointCount; ++k)
    {
        const m3ManifoldPoint* p = &manifold->points[k];
        sum = m3Add3(sum, isA ? p->anchorA : p->anchorB);
    }
    int32_t body = world->shapes.shapeBody[shape];
    m3Transform xf = world->bodies.transforms[body];
    m3Vec3 center = m3RotateVec3(xf.q, world->bodies.localCenters[body]);
    m3Vec3 at = m3Add3(center, m3MulSV3(1.0f / (float)manifold->pointCount, sum));
    return m3HasFaceAt(world, shape, xf.p, at, isA ? manifold->normal : m3Neg3(manifold->normal));
}

static Ahead Look(m3World* world, m3Manifold* manifold, const int32_t shapes[2], float dt, float h)
{
    const float straight = 0.001f; // a way along the plane that turns nothing
    const float sameNormal = 1.0f - 1.0e-6f;
    Motion motions[2] = {MotionOf(world, world->shapes.shapeBody[shapes[0]], dt, h),
                         MotionOf(world, world->shapes.shapeBody[shapes[1]], dt, h)};
    float aside;
    float t = MeetsAt(manifold, &motions[0], &motions[1], &aside);
    if (t == 0.0f || t >= dt || dt * aside < straight || OnFace(world, manifold, shapes[0], true) ||
        OnFace(world, manifold, shapes[1], false))
    {
        return AHEAD_AS_IT_IS;
    }
    m3Manifold there;
    Ahead ahead = GoToTheTouch(world, shapes, motions, dt, &t, &there);
    world->bodies.transforms[motions[0].body] = motions[0].start;
    world->bodies.transforms[motions[1].body] = motions[1].start;
    if (ahead != AHEAD_TURNED)
    {
        return ahead;
    }
    if (m3Dot3(there.normal, manifold->normal) >= sameNormal)
    {
        return AHEAD_AS_IT_IS;
    }
    TakeOver(manifold, &there, &motions[0], &motions[1], t);
    return AHEAD_TURNED;
}

void m3LookAhead(m3World* world, m3ContactConstraint* constraints, int32_t count, float dt, float h)
{
    // The relax pass follows the last substep's move and looks one substep
    // further, so a contact pushes that long before its shapes meet.
    float within = dt + h;
    for (int32_t i = 0; i < count; ++i)
    {
        int32_t pair = constraints[i].manifoldIndex;
        if (constraints[i].aside)
        {
            continue;
        }
        uint64_t key = world->contacts.pairKeys[pair];
        int32_t shapes[2] = {(int32_t)(key >> 32), (int32_t)(key & 0xFFFFFFFFu)};
        if (Look(world, &world->contacts.manifolds[pair], shapes, within, h) == AHEAD_PASSES)
        {
            constraints[i].aside = true;
        }
    }
}
