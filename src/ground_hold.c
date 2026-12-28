// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Holds a body in front of ground that it would have been pressed through. No middle of
// its shapes gets past a face. Static ground holds every body that the sweeps ask for.
// Ground that moves, a kinematic body or the heavier of two that press, holds a bullet and
// what touches one, since a bullet stops what comes at it, and that presses then.

#include "ground_hold.h"

#include "dynamic_tree.h"
#include "fast_bodies.h"
#include "further.h"
#include "manifold.h"
#include "pair_search.h"
#include "query.h"
#include "raycast.h"
#include "shape_state.h"

#include <float.h>
#include <math.h>
#include <string.h>

// Whether a shape can touch the swept one.
M3_NODISCARD static bool CanTouch(const m3Sweeper* sw, int32_t shape)
{
    return sw->world->shapes.shapeSensor[shape] == 0 && m3PairAllowed(sw->world, sw->shape, shape);
}

// The path of a shape's middle over the step, cast at the ground.
typedef struct MiddleCast
{
    const m3Sweeper* sw;
    m3Pos3 from;
    m3Pos3 to;
    float margin;
    m3CastResult best;
} MiddleCast;

// Ground that holds a point.
typedef struct PointHeld
{
    const m3Sweeper* sw;
    m3Pos3 point;
    bool held;
} PointHeld;

// Whether a body is ground for the middle of the swept one: a static one, or, when it is
// guarded, a kinematic one and what it rests on.
M3_NODISCARD static bool IsGround(const m3Sweeper* sw, int32_t body)
{
    uint8_t type = sw->world->bodies.types[body];
    return sw->guarded ? type == (uint8_t)m3_kinematicBody || body == sw->rests
                       : type == (uint8_t)m3_staticBody;
}

// Which boxes of the tree to ask for ground.
static uint32_t GroundMask(const m3Sweeper* sw)
{
    return sw->guarded ? M3_PROXY_KINEMATIC | M3_PROXY_DYNAMIC : M3_PROXY_STATIC | M3_PROXY_SURFACE;
}

// Where a point that is held to a body from the start of the step on ends it.
static m3Pos3 TakenAlong(const m3Sweeper* sw, int32_t body, m3Pos3 point)
{
    if (sw->world->bodies.types[body] == (uint8_t)m3_staticBody)
    {
        return point;
    }
    m3Sweep its = m3BodySweep(sw->world, body, sw->com0, sw->rot0, point);
    m3Quat back = {-its.q1.x, -its.q1.y, -its.q1.z, its.q1.w};
    m3Vec3 r = m3RotateVec3(its.q2, m3RotateVec3(back, m3Neg3(its.c1)));
    return (m3Pos3){point.x + (double)its.c2.x + (double)r.x,
                    point.y + (double)its.c2.y + (double)r.y,
                    point.z + (double)its.c2.z + (double)r.z};
}

M3_NODISCARD static bool HoldsPoint(int32_t shape, void* context)
{
    PointHeld* query = (PointHeld*)context;
    const m3World* world = query->sw->world;
    query->held = IsGround(query->sw, world->shapes.shapeBody[shape]) &&
                  (query->sw->guarded || m3SweepsAgainst(query->sw, shape)) &&
                  m3PointInShape(world, shape, query->point) &&
                  !m3IsVetoed(query->sw, query->sw->shape, shape);
    return !query->held;
}

// Whether a face lies inside the ground: between two boxes of a voxel
// chunk, two chunks or two bodies side by side, or below a plane or a
// solid it is sunk into. Such a face is no surface, and a middle that comes
// to it is on its way out. The place just in front of it is in solid ground
// then, and still is a little to every side, which a place on the ground's
// surface is not.
M3_NODISCARD static bool InsideGround(const m3Sweeper* sw, const m3CastResult* hit, float margin)
{
    const m3World* world = sw->world;
    m3Pos3 at = m3ShapeWorldTransform(world, hit->shapeId.index1 - 1).p;
    double apart =
        fabs(hit->point.x - at.x) + fabs(hit->point.y - at.y) + fabs(hit->point.z - at.z);
    double off = (double)margin + 4.0 * (double)FLT_EPSILON * apart;
    m3Vec3 n = hit->normal;
    // The corners of a small box: none shares a coordinate with the point,
    // which can lie on the border of two chunks, where each may round it
    // into the other.
    for (int32_t corner = 0; corner < 8; ++corner)
    {
        m3Pos3 p = {hit->point.x + 2.0 * off * (double)n.x + ((corner & 1) != 0 ? off : -off),
                    hit->point.y + 2.0 * off * (double)n.y + ((corner & 2) != 0 ? off : -off),
                    hit->point.z + 2.0 * off * (double)n.z + ((corner & 4) != 0 ? off : -off)};
        PointHeld query = {sw, p, false};
        for (int32_t k = 0; k < world->shapes.planeCount && !query.held; ++k)
        {
            (void)HoldsPoint(world->shapes.planeShapes[k], &query);
        }
        if (!query.held)
        {
            const double box[3] = {p.x, p.y, p.z};
            m3TreeQueryMask(&world->broadphase.tree, box, box, GroundMask(sw), HoldsPoint, &query);
        }
        if (!query.held)
        {
            return false;
        }
    }
    return true;
}

M3_NODISCARD static bool MiddleCallback(int32_t shape, void* context)
{
    MiddleCast* cast = (MiddleCast*)context;
    const m3World* world = cast->sw->world;
    const m3Sweeper* sw = cast->sw;
    int32_t body = world->shapes.shapeBody[shape];
    if (!IsGround(sw, body) || !(sw->guarded ? CanTouch(sw, shape) : m3SweepsAgainst(sw, shape)))
    {
        return true;
    }
    // As seen from ground that moves.
    m3Pos3 from = TakenAlong(sw, body, cast->from);
    m3Vec3 path = {(float)(cast->to.x - from.x), (float)(cast->to.y - from.y),
                   (float)(cast->to.z - from.z)};
    m3CastResult hit = m3PathMeetsShape(world, shape, from, path, cast->margin);
    // Along a face within rounding is not into it. A middle on the border of
    // two chunks goes up between their sides, which are no ground up there.
    float into = -m3Dot3(path, hit.normal);
    hit.hit =
        hit.hit && into > 1.0e-5f * m3Length3(path) && !InsideGround(cast->sw, &hit, cast->margin);
    bool first =
        hit.hit &&
        (!cast->best.hit || hit.fraction < cast->best.fraction ||
         (hit.fraction == cast->best.fraction && hit.shapeId.index1 < cast->best.shapeId.index1));
    if (first && !m3IsVetoed(cast->sw, cast->sw->shape, shape))
    {
        cast->best = hit;
    }
    return true;
}

// The middle of a dynamic shape on a body at p and q.
static m3Pos3 ShapeMiddle(const m3World* world, int32_t shape, m3Pos3 p, m3Quat q)
{
    const m3ShapeGeom* g = &world->shapes.shapeGeom[shape];
    uint8_t type = world->shapes.shapeType[shape];
    m3Vec3 middle = g->v;
    if (type == (uint8_t)m3_hullShape)
    {
        middle = m3ShapeHull(world, shape)->unitCom;
    }
    else if (type == (uint8_t)m3_capsuleShape)
    {
        middle = m3MulSV3(0.5f, m3Add3(g->v, g->v2));
    }
    if (world->shapes.shapeHasOffset[shape] != 0)
    {
        middle = m3Add3(world->shapes.shapeLocalPos[shape],
                        m3RotateVec3(world->shapes.shapeLocalRot[shape], middle));
    }
    m3Vec3 r = m3RotateVec3(q, middle);
    return (m3Pos3){p.x + (double)r.x, p.y + (double)r.y, p.z + (double)r.z};
}

// How fast a point of a body moves along n.
static float SpeedAlong(const m3World* world, int32_t body, m3Pos3 point, m3Vec3 n)
{
    const m3Transform* xf = &world->bodies.transforms[body];
    m3Vec3 center = m3RotateVec3(xf->q, world->bodies.localCenters[body]);
    m3Vec3 r = {(float)(point.x - xf->p.x - (double)center.x),
                (float)(point.y - xf->p.y - (double)center.y),
                (float)(point.z - xf->p.z - (double)center.z)};
    return m3Dot3(m3Add3(world->bodies.linearVelocities[body],
                         m3Cross3(world->bodies.angularVelocities[body], r)),
                  n);
}

// Moves a body by distance along the unit normal n and stops its velocity
// into ground that moves along n at a speed. It goes along a way, on the axes
// it may move on. One locked against that stays.
static void PushAlong(m3World* world, int32_t body, m3Vec3 n, m3Vec3 along, float distance,
                      float speed)
{
    uint8_t locks = world->bodies.bodyLocks[body];
    m3Vec3 way = {(locks & 1u) != 0 ? 0.0f : along.x, (locks & 2u) != 0 ? 0.0f : along.y,
                  (locks & 4u) != 0 ? 0.0f : along.z};
    bool straight = way.x == n.x && way.y == n.y && way.z == n.z;
    float share = straight ? 1.0f : m3Dot3(way, n);
    if (share < 0.01f)
    {
        return;
    }
    m3Transform* xf = &world->bodies.transforms[body];
    xf->p.x += (double)(distance / share * way.x);
    xf->p.y += (double)(distance / share * way.y);
    xf->p.z += (double)(distance / share * way.z);
    m3Vec3* v = &world->bodies.linearVelocities[body];
    *v = m3Sub3(*v, m3MulSV3(m3MinF(m3Dot3(*v, n) - speed, 0.0f) / share, way));
}

// Whether the bodies of a contact touch, and do not only come close.
M3_NODISCARD static bool LiesOn(const m3World* world, const m3ContactConstraint* contact)
{
    const float slop = 0.005f;
    const m3Manifold* manifold = m3ContactManifold(world, contact->manifoldIndex);
    float gap = FLT_MAX;
    for (int32_t k = 0; k < manifold->pointCount; ++k)
    {
        gap = m3MinF(gap, manifold->points[k].separation);
    }
    return gap < slop;
}

// A way without what goes into something from its side.
static m3Vec3 Beside(m3Vec3 way, m3Vec3 into)
{
    return m3Sub3(way, m3MulSV3(m3MaxF(m3Dot3(way, into), 0.0f), into));
}

// Whether ground that moves may not push a body along a way. What the body lies on goes
// before what comes at it: such ground only gives way to what goes its own way as well,
// and any other to all that holds the body. A dynamic body that comes faster than the
// ground does not hold, it presses. along gets the way past what is only at the side.
M3_NODISCARD static bool HeldAgainst(const m3Sweeper* sw, int32_t ground, m3Vec3 way, m3Vec3* along)
{
    const m3Bodies* bodies = &sw->world->bodies;
    const m3ContactPlan* solved = sw->solved;
    const m3Vec3* v = bodies->linearVelocities;
    const float least = 0.02f; // less goes past a face
    const float across = 0.5f; // from here on it goes into it and not past it
    float speed = m3Dot3(v[ground], way);
    uint8_t locks = bodies->bodyLocks[sw->body];
    m3Vec3 locked = {(locks & 1u) != 0 ? way.x : 0.0f, (locks & 2u) != 0 ? way.y : 0.0f,
                     (locks & 4u) != 0 ? way.z : 0.0f};
    float ahead = m3Dot3(sw->stopped, way);
    bool firmly = (ahead > across && sw->stopper < 0) || m3Dot3(locked, locked) > 0.01f;
    bool held = ahead > least && (sw->stopper < 0 || !(-m3Dot3(v[sw->stopper], way) > speed));
    bool lies = false;
    *along = way;
    for (int32_t i = 0; i < solved->count; ++i)
    {
        const m3ContactConstraint* contact = &solved->constraints[i];
        bool first = contact->bodyA == sw->body;
        int32_t other = first ? contact->bodyB : contact->bodyA;
        if (!first && contact->bodyB != sw->body)
        {
            continue;
        }
        m3Vec3 n = first ? contact->normal : m3Neg3(contact->normal);
        float into = m3Dot3(n, way);
        lies = lies || (other == ground && LiesOn(sw->world, contact));
        if (other != ground && into > least && !(-m3Dot3(v[other], way) > speed))
        {
            held = true;
            firmly = firmly || (into > across && bodies->types[other] != (uint8_t)m3_dynamicBody);
            *along = into > across ? *along : Beside(*along, n);
        }
    }
    return firmly || (held && !lies);
}

// Casts one shape's middle from its place at the start to its place now.
// Where that meets a face, lifts the body until the middle is a gap in
// front of it and takes away the velocity into it. True when it lifted.
M3_NODISCARD static bool LiftMiddle(m3Sweeper* sw, int32_t shape, m3Pos3 start)
{
    float gap = 0.25f * m3ShapeThickness(sw->world, shape);
    m3World* world = sw->world;
    const m3Transform* xf = &world->bodies.transforms[sw->body];
    m3Pos3 a = ShapeMiddle(world, shape, start, sw->sweep.q1);
    m3Pos3 b = ShapeMiddle(world, shape, xf->p, xf->q);
    sw->shape = shape;
    MiddleCast cast;
    memset(&cast, 0, sizeof(cast));
    cast.sw = sw;
    cast.from = a;
    cast.to = b;
    cast.margin = 0.02f * gap;
    double pad = (double)cast.margin;
    double lo[3] = {fmin(a.x, b.x) - pad, fmin(a.y, b.y) - pad, fmin(a.z, b.z) - pad};
    double hi[3] = {fmax(a.x, b.x) + pad, fmax(a.y, b.y) + pad, fmax(a.z, b.z) + pad};
    m3TreeQueryMask(&world->broadphase.tree, lo, hi, GroundMask(sw), MiddleCallback, &cast);
    if (!cast.best.hit)
    {
        return false;
    }
    m3Vec3 n = cast.best.normal;
    float height =
        (float)((b.x - cast.best.point.x) * (double)n.x + (b.y - cast.best.point.y) * (double)n.y +
                (b.z - cast.best.point.z) * (double)n.z);
    float lift = gap - height;
    if (!(lift > 0.0f))
    {
        return false;
    }
    int32_t ground = world->shapes.shapeBody[cast.best.shapeId.index1 - 1];
    m3Vec3 along = n;
    if (sw->guarded && HeldAgainst(sw, ground, n, &along))
    {
        return false; // it cannot be pressed into that
    }
    PushAlong(world, sw->body, n, along, lift, SpeedAlong(world, ground, cast.best.point, n));
    return true;
}

// Holds a body in front of static ground. The contacts were found at the
// start and give softly, so within the step a body that touched then can
// sink through what it rests on, or slide under a face that rises beside
// it, and a surface has no inside to push it back out of. No middle of its
// shapes gets past a face: one that would is put a quarter of the shape's
// thickness in front of it, and the body still slides and turns.
// Where the faces leave it no place, it stays where it began. A plane is
// solid all the way down and pushes a body out by itself.
void m3HoldInFront(m3Sweeper* sw)
{
    enum
    {
        ROUNDS = 4
    };
    m3World* world = sw->world;
    int32_t body = sw->body;
    m3Vec3 center = m3RotateVec3(sw->sweep.q1, world->bodies.localCenters[body]);
    m3Pos3 com = sw->base;
    m3Pos3 start = {com.x - (double)center.x, com.y - (double)center.y, com.z - (double)center.z};
    for (int32_t round = 0; round < ROUNDS; ++round)
    {
        bool lifted = false;
        for (int32_t s = world->bodies.bodyShapeHead[body]; s != -1; s = world->shapes.shapeNext[s])
        {
            if (world->shapes.shapeSensor[s] == 0 && LiftMiddle(sw, s, start))
            {
                lifted = true;
            }
        }
        if (!lifted)
        {
            return;
        }
    }
    world->bodies.transforms[body].p = start;
    world->bodies.transforms[body].q = sw->sweep.q1;
}

void m3HoldOnMoving(m3World* world, const m3Pos3* com0, const m3Quat* rot0,
                    const m3ContactPlan* solved, int32_t body, const m3Guard* guard)
{
    m3Transform* xf = &world->bodies.transforms[body];
    const m3Transform before = *xf;
    m3Sweeper sw = m3MakeSweeper(world, body, com0, rot0, solved);
    sw.guarded = true;
    sw.rests = guard->rests;
    sw.stopper = guard->stopper;
    sw.stopped = guard->stopped;
    m3HoldInFront(&sw);
    if (xf->p.x == before.p.x && xf->p.y == before.p.y && xf->p.z == before.p.z)
    {
        return;
    }
    // That may have been through static ground, and a kinematic body may be faster than
    // a dynamic one can.
    m3Vec3 center = m3RotateVec3(before.q, world->bodies.localCenters[body]);
    sw.guarded = false;
    sw.base = (m3Pos3){before.p.x + (double)center.x, before.p.y + (double)center.y,
                       before.p.z + (double)center.z};
    sw.sweep.q1 = before.q;
    m3HoldInFront(&sw);
    xf->p = m3HoldPosition(xf->p);
    m3Vec3* v = &world->bodies.linearVelocities[body];
    *v = m3CapSpeed(*v, M3_SPEED_LIMIT);
}
