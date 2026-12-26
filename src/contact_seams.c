// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// A floor made of several shapes has edges in it that are no edges of the
// floor. A ball or a capsule that stands on one tile a little deep already
// touches the edge of the next, and that contact leans back against its
// way: it slows the body, throws it up or stops it. But the face under the
// body's middle carries it, so an edge level with that face has nothing to
// do: the solver leaves its contact out until the shape's core has come over
// the next tile, which it stands on then. An edge that is higher,
// a step or a curb, pushes as it is.
//
// A hull is told by its points and not by its middle. Its side meets the side
// of the next tile no higher than it is deep in the floor, so all the points
// of that contact are level with the floor. That alone does not make it one: a
// wedge meets an upright wall with the edge of its base, and a box a steep
// bank. So the hull is tried once more, lifted over all that is level and
// moved on: what it still meets there is in its way, and pushes. Once it has
// come further over the tile than it is deep, its contact there is with the
// top of it.
//
// The rule asks only where the shape stands, not on what: a tile, a mesh, a
// terrain, a lift or a raft are all ground. Within one mesh, height field or
// voxel chunk their own rules do most of this (mesh_weld.c, voxel_coverage.c).
// The manifold stays for a game to read, with no impulse.

#include "contact_seams.h"

#include "contact_surface.h"
#include "further.h"
#include "manifold.h"
#include "narrowphase.h"
#include "parallel.h"
#include "shape_state.h"

#include <float.h>

// The face a shape stands on is looked for among this many of its contacts,
// which bounds the search on one that touches thousands of things: the deepest
// of a ball or a capsule, and the first of a hull, whose lists are many and
// short. The others can still be level with one of these.
#define KEPT_CONTACTS 32

// The fewest contacts a worker is given.
#define SHARE_LEAST 256

// How far from the plane of a face something is still level with it, in
// meters: the solver's slop.
#define LEVEL 0.005f

// The list of a shape none of whose contacts can be with a level edge.
#define UNLISTED (-2)

// The contacts of the balls, capsules and hulls that can move with anything
// not round, as one list per shape: the deepest first, or for a hull in the
// order of the step. Two hulls can each be the other's ground, so a contact has an entry for either
// side: twice its place in the step's list, and one more where shape A is the
// ground. Scratch, for one prepare.
typedef struct SeamContacts
{
    int32_t* first; // per shape of a contact, or -1, or UNLISTED
    int32_t* next;  // per entry, or -1
    int32_t* pairs; // per listed contact
    uint8_t* asks;  // per listed contact: whether it is one to ask the rule about
    float dt;       // of the step
} SeamContacts;

// A contact seen from its ground.
typedef struct GroundContact
{
    const m3Manifold* manifold;
    int32_t shape; // what stands on it
    int32_t body;
    int32_t ground; // the other shape
    int32_t groundBody;
    bool groundIsA;
    m3Vec3 normal; // away from the ground
} GroundContact;

M3_NODISCARD static bool IsRound(uint8_t type)
{
    return type == (uint8_t)m3_sphereShape || type == (uint8_t)m3_capsuleShape;
}

// One side of a contact: false unless what stands there is a ball, a capsule
// or a hull that can move, and the ground is not round.
M3_NODISCARD static bool ReadGroundContact(const m3World* world, int32_t pair, bool groundIsA,
                                           GroundContact* out)
{
    uint64_t key = m3ContactKey(world, pair);
    int32_t a = (int32_t)(key >> 32);
    int32_t b = (int32_t)(key & 0xFFFFFFFFu);
    const uint8_t* types = world->shapes.shapeType;
    out->shape = groundIsA ? b : a;
    out->ground = groundIsA ? a : b;
    if (IsRound(types[out->ground]) ||
        (!IsRound(types[out->shape]) && types[out->shape] != (uint8_t)m3_hullShape))
    {
        return false;
    }
    out->body = world->shapes.shapeBody[out->shape];
    if (world->bodies.types[out->body] != (uint8_t)m3_dynamicBody)
    {
        return false;
    }
    out->manifold = m3ContactManifold(world, pair);
    out->groundBody = world->shapes.shapeBody[out->ground];
    out->groundIsA = groundIsA;
    out->normal = groundIsA ? out->manifold->normal : m3Neg3(out->manifold->normal);
    return true;
}

M3_NODISCARD static bool ReadEntry(const m3World* world, const SeamContacts* seams, int32_t entry,
                                   GroundContact* out)
{
    return ReadGroundContact(world, seams->pairs[entry / 2], entry % 2 != 0, out);
}

// Where a contact's point lies on the ground, from the origin of the ball's
// or capsule's body.
static m3Vec3 PointOnGround(const m3World* world, const GroundContact* g, int32_t k)
{
    const m3ManifoldPoint* point = &g->manifold->points[k];
    const m3Transform* xf = &world->bodies.transforms[g->groundBody];
    m3Pos3 origin = world->bodies.transforms[g->body].p;
    m3Vec3 r = m3Add3(m3RotateVec3(xf->q, world->bodies.localCenters[g->groundBody]),
                      g->groundIsA ? point->anchorA : point->anchorB);
    return (m3Vec3){(float)(xf->p.x - origin.x + (double)r.x),
                    (float)(xf->p.y - origin.y + (double)r.y),
                    (float)(xf->p.z - origin.z + (double)r.z)};
}

// The middle of a contact's points: inside a face the points span, where a
// single one of them can lie on its border.
static m3Vec3 MiddleOnGround(const m3World* world, const GroundContact* g)
{
    m3Vec3 sum = {0.0f, 0.0f, 0.0f};
    for (int32_t k = 0; k < g->manifold->pointCount; ++k)
    {
        sum = m3Add3(sum, PointOnGround(world, g, k));
    }
    return m3MulSV3(1.0f / (float)g->manifold->pointCount, sum);
}

// What of a shape is near the ground of one of its contacts: the part of its
// core, a ball's center or the segment in a capsule, that is no higher over
// the contact's plane than a skin that can touch the plane. From the origin
// of its body, the lower end first.
typedef struct Core
{
    m3Vec3 low;
    m3Vec3 high;
    float height; // of the lower end
    m3Vec3 under; // the place on the plane below the middle
} Core;

static Core CoreNear(const m3World* world, const GroundContact* g)
{
    const m3ShapeGeom* geom = &world->shapes.shapeGeom[g->shape];
    bool ball = world->shapes.shapeType[g->shape] == (uint8_t)m3_sphereShape;
    m3Transform xf = m3ShapeWorldTransform(world, g->shape);
    m3Pos3 body = world->bodies.transforms[g->body].p;
    m3Vec3 at = {(float)(xf.p.x - body.x), (float)(xf.p.y - body.y), (float)(xf.p.z - body.z)};
    m3Vec3 a = m3Add3(m3RotateVec3(xf.q, geom->v), at);
    m3Vec3 b = ball ? a : m3Add3(m3RotateVec3(xf.q, geom->v2), at);
    m3Vec3 on = MiddleOnGround(world, g);
    float heightA = m3Dot3(g->normal, m3Sub3(a, on));
    float heightB = m3Dot3(g->normal, m3Sub3(b, on));
    bool aLow = heightA <= heightB;
    Core core = {aLow ? a : b, aLow ? b : a, aLow ? heightA : heightB, on};
    float rise = m3AbsF(heightB - heightA);
    float left = m3MaxF(geom->s + M3_SPECULATIVE_DISTANCE - core.height, 0.0f);
    if (rise > left)
    {
        core.high = m3Add3(core.low, m3MulSV3(left / rise, m3Sub3(core.high, core.low)));
    }
    m3Vec3 middle = m3MulSV3(0.5f, m3Add3(core.low, core.high));
    core.under = m3Sub3(middle, m3MulSV3(m3Dot3(g->normal, m3Sub3(middle, on)), g->normal));
    return core;
}

// Whether the ground of a contact has a face at a place, facing along up.
M3_NODISCARD static bool HasFace(const m3World* world, const GroundContact* g, m3Vec3 at, m3Vec3 up)
{
    return m3HasFaceAt(world, g->ground, world->bodies.transforms[g->body].p, at, up);
}

// How high the highest point of a contact lies over the plane of another
// through a place, or FLT_MAX where one of its points is not level with it.
static float LevelHeight(const m3World* world, const GroundContact* edge, const GroundContact* face,
                         m3Vec3 on)
{
    float highest = -LEVEL;
    for (int32_t k = 0; k < edge->manifold->pointCount; ++k)
    {
        float height = m3Dot3(face->normal, m3Sub3(PointOnGround(world, edge, k), on));
        if (m3AbsF(height) > LEVEL)
        {
            return FLT_MAX;
        }
        highest = m3MaxF(highest, height);
    }
    return highest;
}

// How far a hull reaches over the plane of one of its contacts.
static float HullHeight(const m3World* world, const GroundContact* g, m3Vec3 on)
{
    const m3HullData* hull = m3ShapeHull(world, g->shape);
    m3Transform xf = m3ShapeWorldTransform(world, g->shape);
    m3Pos3 body = world->bodies.transforms[g->body].p;
    m3Vec3 at = {(float)(xf.p.x - body.x), (float)(xf.p.y - body.y), (float)(xf.p.z - body.z)};
    m3Vec3 up = m3InvRotateVec3(xf.q, g->normal);
    float highest = -FLT_MAX;
    for (int32_t i = 0; i < hull->vertexCount; ++i)
    {
        highest = m3MaxF(highest, m3Dot3(up, hull->vertices[i]));
    }
    return highest + m3Dot3(g->normal, m3Sub3(at, on));
}

// Whether a shape is still against the ground of a contact, or the belt on
// it. What rests on a seam can lose a contact's push for a step and must not
// lose the contact for that: such bodies were seen to move at up to 6 cm/s.
// One that goes over the ground is faster, and the hold would drag at it.
M3_NODISCARD static bool RestsOn(const m3World* world, const GroundContact* g)
{
    const float still = 0.1f;
    m3Vec3 belt = m3ContactSurface(world, g->ground, g->manifold).velocity;
    m3Vec3 ground = m3Add3(world->bodies.linearVelocities[g->groundBody], belt);
    m3Vec3 v = m3Sub3(world->bodies.linearVelocities[g->body], ground);
    return m3Dot3(v, v) < still * still;
}

// Whether the core passes over the edge of a contact, seen from above the
// face, so that the shape stands on that ground too. The contact lies where
// the two are nearest, so its normal is square to the edge, and seen from
// above it points along the way from the one to the other: an end of the
// core past the contact on that way is over the ground. It asks where the
// core is, and not how far the contact leans.
//
// An edge that carried in the last step, or that the shape rests on, does
// until the core is a little beside it. A capsule let go by a higher edge
// lies down, which takes its end back by the core's height times the tilt it
// loses: without a hold wider than that it would be lifted and let go in
// turns.
M3_NODISCARD static bool PassesOver(const m3World* world, const GroundContact* edge, m3Vec3 up,
                                    const Core* core)
{
    m3Vec3 way = m3Sub3(m3MulSV3(m3Dot3(edge->normal, up), up), edge->normal);
    m3Vec3 at = PointOnGround(world, edge, 0);
    float carried = 0.0f;
    for (int32_t k = 0; k < edge->manifold->pointCount; ++k)
    {
        carried = m3MaxF(carried, edge->manifold->points[k].normalImpulse);
    }
    float length = m3Length3(m3Sub3(core->high, core->low));
    float tilt = length > 0.0f ? m3Dot3(up, m3Sub3(core->high, core->low)) / length : 0.0f;
    float hold = m3MinF(0.0005f + 1.5f * tilt * core->height, 0.01f);
    bool holds = carried > 0.0f || RestsOn(world, edge);
    float beside = holds ? -hold * m3Length3(way) : 0.0f;
    return m3Dot3(way, m3Sub3(core->low, at)) >= beside ||
           m3Dot3(way, m3Sub3(core->high, at)) >= beside;
}

static float DeepestSeparation(const m3Manifold* manifold)
{
    float deepest = manifold->points[0].separation;
    for (int32_t k = 1; k < manifold->pointCount; ++k)
    {
        deepest = m3MinF(deepest, manifold->points[k].separation);
    }
    return deepest;
}

static float EntryDepth(const m3World* world, const SeamContacts* seams, int32_t entry)
{
    return DeepestSeparation(m3ContactManifold(world, seams->pairs[entry / 2]));
}

// Puts an entry into the list of a ball or a capsule, the deepest first and of
// equal ones the earlier, and takes off what is past the list's length. The
// entries come from the last to the first.
static void KeepContact(const m3World* world, SeamContacts* seams, int32_t shape, int32_t entry)
{
    float depth = EntryDepth(world, seams, entry);
    int32_t* link = &seams->first[shape];
    int32_t before = 0;
    while (before < KEPT_CONTACTS && *link != -1 && EntryDepth(world, seams, *link) < depth)
    {
        link = &seams->next[*link];
        before += 1;
    }
    if (before == KEPT_CONTACTS)
    {
        return;
    }
    seams->next[entry] = *link;
    *link = entry;
    for (; before < KEPT_CONTACTS && *link != -1; ++before)
    {
        link = &seams->next[*link];
    }
    *link = -1;
}

// Whether the points of a contact lie along a line, but for what is level: so
// does a hull touch the side of a floor, and what it lies on or leans against
// it touches over an area. This alone rules out most contacts of a pile.
M3_NODISCARD static bool AlongALine(const m3Manifold* manifold)
{
    const m3ManifoldPoint* p = manifold->points;
    m3Vec3 along = {0.0f, 0.0f, 0.0f};
    float longest = 0.0f;
    for (int32_t k = 1; k < manifold->pointCount; ++k)
    {
        m3Vec3 to = m3Sub3(p[k].anchorA, p[0].anchorA);
        float square = m3Dot3(to, to);
        if (square > longest)
        {
            longest = square;
            along = to;
        }
    }
    for (int32_t k = 1; k < manifold->pointCount; ++k)
    {
        const float wide = 4.0f * LEVEL;
        m3Vec3 beside = m3Cross3(along, m3Sub3(p[k].anchorA, p[0].anchorA));
        if (m3Dot3(beside, beside) > wide * wide * longest)
        {
            return false;
        }
    }
    return true;
}

// Whether a contact pushes: it did in the last step, or its bodies come
// together at one of its points within two steps, as they are gaining speed
// or not. A crate at rest beside a level edge, as
// each one of a neat pile is, loses nothing by the contact. One that is pushed
// off from there is held for a step and then let go.
M3_NODISCARD static bool Pushes(const m3World* world, int32_t a, int32_t b,
                                const m3Manifold* manifold, float dt)
{
    const float still = 0.001f;
    int32_t bodyA = world->shapes.shapeBody[a];
    int32_t bodyB = world->shapes.shapeBody[b];
    m3Vec3 v = m3Sub3(world->bodies.linearVelocities[bodyB], world->bodies.linearVelocities[bodyA]);
    m3Vec3 wA = world->bodies.angularVelocities[bodyA];
    m3Vec3 wB = world->bodies.angularVelocities[bodyB];
    for (int32_t k = 0; k < manifold->pointCount; ++k)
    {
        const m3ManifoldPoint* p = &manifold->points[k];
        m3Vec3 turning = m3Sub3(m3Cross3(wB, p->anchorB), m3Cross3(wA, p->anchorA));
        float closing = -m3Dot3(manifold->normal, m3Add3(v, turning));
        if (p->normalImpulse > 0.0f || (closing > still && p->separation < 2.0f * dt * closing))
        {
            return true;
        }
    }
    return false;
}

// Whether a contact of a hull is one to ask the rule about.
M3_NODISCARD static bool MayBeLevelEdge(const m3World* world, int32_t a, int32_t b,
                                        const m3Manifold* manifold, float dt)
{
    return AlongALine(manifold) && Pushes(world, a, b, manifold, dt);
}

int64_t m3SeamScratchBytes(int64_t shapes, int64_t pairs)
{
    return m3StackBytes(shapes, (int64_t)sizeof(int32_t)) +
           m3StackBytes(2 * pairs, (int64_t)sizeof(int32_t)) +
           m3StackBytes(pairs, (int64_t)sizeof(int32_t)) + m3StackBytes(pairs, 1);
}

// What stands on the ground of an entry.
static int32_t StandingShape(const m3World* world, const SeamContacts* seams, int32_t entry)
{
    uint64_t key = m3ContactKey(world, seams->pairs[entry / 2]);
    return (int32_t)(entry % 2 != 0 ? key & 0xFFFFFFFFu : key >> 32);
}

// Whether a pass over the contacts is worth waking workers for.
M3_NODISCARD static bool IsShared(const m3World* world, int32_t count)
{
    return world->enqueueTask != NULL && count > 2 * SHARE_LEAST;
}

static void RunShared(m3World* world, m3TaskFunction* pass, void* task, int32_t count)
{
    if (IsShared(world, count))
    {
        m3RunTasks(world, pass, task, count, SHARE_LEAST);
    }
    else
    {
        pass(0, count, task);
    }
}

typedef struct AskTask
{
    const m3World* world;
    const SeamContacts* seams;
} AskTask;

// Tells for each contact whether the rule is one to ask: of a hull's as
// MayBeLevelEdge says, of a ball's or a capsule's always.
static void AskRange(int32_t begin, int32_t end, void* context)
{
    const AskTask* task = (const AskTask*)context;
    const uint8_t* types = task->world->shapes.shapeType;
    for (int32_t i = begin; i < end; ++i)
    {
        int32_t pair = task->seams->pairs[i];
        uint64_t key = m3ContactKey(task->world, pair);
        int32_t a = (int32_t)(key >> 32);
        int32_t b = (int32_t)(key & 0xFFFFFFFFu);
        bool asks = IsRound(types[a]) || IsRound(types[b]) ||
                    MayBeLevelEdge(task->world, a, b, m3ContactManifold(task->world, pair),
                                   task->seams->dt);
        task->seams->asks[i] = asks ? 1 : 0;
    }
}

// Opens a list for each ball and capsule, and for each hull with a contact
// that can be with the side of a floor.
static void OpenLists(const m3World* world, SeamContacts* seams, int32_t count)
{
    for (int32_t entry = 0; entry < 2 * count; ++entry)
    {
        seams->first[StandingShape(world, seams, entry)] = UNLISTED;
    }
    const uint8_t* types = world->shapes.shapeType;
    for (int32_t i = 0; i < count; ++i)
    {
        int32_t a = StandingShape(world, seams, 2 * i);
        int32_t b = StandingShape(world, seams, 2 * i + 1);
        if (IsRound(types[a]) || IsRound(types[b]))
        {
            seams->first[a] = IsRound(types[a]) ? -1 : seams->first[a];
            seams->first[b] = IsRound(types[b]) ? -1 : seams->first[b];
        }
        else if (seams->asks[i] != 0)
        {
            seams->first[a] = -1;
            seams->first[b] = -1;
        }
    }
}

// Lists the contacts per shape. False on a short scratch, which the world's
// sizing rules out.
M3_NODISCARD static bool Gather(m3World* world, const m3ContactConstraint* constraints,
                                int32_t count, SeamContacts* out)
{
    int32_t shapes = world->shapes.shapePool.maxIndex;
    int32_t listed = (count > 0 ? count : 1) * (int32_t)sizeof(int32_t);
    out->first = (int32_t*)m3StackAlloc(&world->scratch,
                                        (shapes > 0 ? shapes : 1) * (int32_t)sizeof(int32_t));
    out->next = (int32_t*)m3StackAlloc(&world->scratch, 2 * listed);
    out->pairs = (int32_t*)m3StackAlloc(&world->scratch, listed);
    out->asks = (uint8_t*)m3StackAlloc(&world->scratch, count > 0 ? count : 1);
    if (out->first == NULL || out->next == NULL || out->pairs == NULL || out->asks == NULL)
    {
        return false;
    }
    for (int32_t i = 0; i < count; ++i)
    {
        out->pairs[i] = constraints[i].manifoldIndex;
    }
    AskTask task = {world, out};
    RunShared(world, AskRange, &task, count);
    OpenLists(world, out, count);
    for (int32_t entry = 2 * count - 1; entry >= 0; --entry)
    {
        int32_t shape = StandingShape(world, out, entry);
        GroundContact g;
        out->next[entry] = -1;
        if (out->first[shape] == UNLISTED || !ReadEntry(world, out, entry, &g))
        {
            continue;
        }
        if (IsRound(world->shapes.shapeType[shape]))
        {
            KeepContact(world, out, shape, entry);
            continue;
        }
        out->next[entry] = out->first[shape];
        out->first[shape] = entry;
    }
    return true;
}

// Whether one of the grounds a shape touches has a face under the middle of
// its core, level with the plane the core was read from. It need not be the
// ground that gave the plane: a capsule can lie on that with an end and on
// the edge of the one under its middle.
M3_NODISCARD static bool Carried(const m3World* world, const SeamContacts* seams, int32_t shape,
                                 const Core* core, m3Vec3 up)
{
    for (int32_t i = seams->first[shape]; i != -1; i = seams->next[i])
    {
        GroundContact g;
        if (ReadEntry(world, seams, i, &g) && HasFace(world, &g, core->under, up))
        {
            return true;
        }
    }
    return false;
}

// Whether a ball's or capsule's contact is with an edge beside it, level with
// the face of another contact, while the ground carries the shape's middle.
M3_NODISCARD static bool IsBesideCore(const m3World* world, const SeamContacts* seams,
                                      const GroundContact* edge, const GroundContact* face)
{
    Core core = CoreNear(world, face);
    return LevelHeight(world, edge, face, core.under) <= 0.5f * core.height &&
           !PassesOver(world, edge, face->normal, &core) &&
           HasFace(world, face, MiddleOnGround(world, face), face->normal) &&
           Carried(world, seams, edge->shape, &core, face->normal);
}

// Whether a contact bears a hull: it touches, or pushed in the last step. What
// is still in the air stands on nothing, and needs every contact it nears.
M3_NODISCARD static bool Bears(const m3Manifold* manifold)
{
    const float touching = 0.001f;
    for (int32_t k = 0; k < manifold->pointCount; ++k)
    {
        if (manifold->points[k].normalImpulse > 0.0f || manifold->points[k].separation <= touching)
        {
            return true;
        }
    }
    return false;
}

// Whether a hull's contact can be with the side of a floor, told from the two
// manifolds alone, which rules nearly all out at next to no cost: the other one
// bears it, this one pushes more aside than up, and all points of the one can be level
// with the other. Where
// a point lies on the hull is no further from where it lies on the ground
// than the two are apart.
M3_NODISCARD static bool MayBeSideOf(const GroundContact* edge, const m3Manifold* face,
                                     bool groundIsA)
{
    m3Vec3 up = groundIsA ? face->normal : m3Neg3(face->normal);
    const float mostlyUp = 0.7f; // a slope, that bears it too
    if (m3Dot3(edge->normal, up) > mostlyUp || !Bears(face))
    {
        return false;
    }
    const m3ManifoldPoint* q = &face->points[0];
    float on = m3Dot3(up, groundIsA ? q->anchorB : q->anchorA);
    for (int32_t k = 0; k < edge->manifold->pointCount; ++k)
    {
        const m3ManifoldPoint* p = &edge->manifold->points[k];
        // A slop for the ground's own points, and one for rounding and for a
        // face whose points do not all lie in its plane.
        float most = 2.0f * LEVEL + m3AbsF(p->separation) + m3AbsF(q->separation);
        if (m3AbsF(m3Dot3(up, edge->groundIsA ? p->anchorB : p->anchorA) - on) > most)
        {
            return false;
        }
    }
    return true;
}

// Whether the ground of a hull's contact still pushes it back when it is
// lifted over all that is level with the face it stands on, and moved on
// until it is over the edge. inward is the way across the edge, along the
// face.
M3_NODISCARD static bool StandsInTheWay(m3World* world, const GroundContact* edge,
                                        const GroundContact* face, m3Vec3 inward)
{
    const float over = 0.002f;
    const float against = -0.3f; // more than along the edge
    const float sameWay = 0.95f; // with a face of the floor
    float lift = LEVEL + 0.001f + m3MaxF(-DeepestSeparation(face->manifold), 0.0f);
    float on = over + m3MaxF(DeepestSeparation(edge->manifold), 0.0f);
    m3Vec3 way = m3Add3(m3MulSV3(lift, face->normal), m3MulSV3(on, inward));
    m3Transform* xf = &world->bodies.transforms[edge->body];
    const m3Transform before = *xf;
    xf->p = (m3Pos3){before.p.x + (double)way.x, before.p.y + (double)way.y,
                     before.p.z + (double)way.z};
    m3Manifold ways[1 + M3_MAX_FURTHER];
    m3FurtherList further = {&ways[1], 0, M3_SPECULATIVE_DISTANCE};
    bool many = m3ManyPieces(world->shapes.shapeType[edge->ground]);
    int32_t a = edge->groundIsA ? edge->ground : edge->shape;
    int32_t b = edge->groundIsA ? edge->shape : edge->ground;
    ways[0] = m3CollidePair(world, a, b, many ? &further : NULL);
    *xf = before;
    int32_t count = ways[0].pointCount > 0 ? 1 + further.count : 0;
    for (int32_t w = 0; w < count; ++w)
    {
        m3Vec3 normal = edge->groundIsA ? ways[w].normal : m3Neg3(ways[w].normal);
        if (m3Dot3(normal, face->normal) <= sameWay && m3Dot3(normal, inward) < against)
        {
            return true;
        }
    }
    return false;
}

// Whether a hull's contact is with the side of a ground that is level with the
// face it stands on and goes on behind that side. A step half as high as the
// hull is no part of the floor, however low. Without lift the last question is
// left out, which moves the body for a moment: then it is whether it may be.
M3_NODISCARD static bool IsSideOfFloor(const m3World* world, const GroundContact* edge,
                                       const GroundContact* face, m3World* lift)
{
    m3Vec3 on = MiddleOnGround(world, face);
    float height = LevelHeight(world, edge, face, on);
    if (height == FLT_MAX || height > 0.5f * HullHeight(world, face, on))
    {
        return false;
    }
    m3Vec3 inward =
        m3Sub3(m3MulSV3(m3Dot3(edge->normal, face->normal), face->normal), edge->normal);
    float length = m3Length3(inward);
    if (length <= 0.0f)
    {
        return false;
    }
    const float behind = 0.01f;
    inward = m3MulSV3(1.0f / length, inward);
    m3Vec3 at = m3Sub3(MiddleOnGround(world, edge), on);
    at = m3Add3(on, m3Sub3(at, m3MulSV3(m3Dot3(at, face->normal), face->normal)));
    return HasFace(world, face, on, face->normal) &&
           HasFace(world, edge, m3Add3(at, m3MulSV3(behind, inward)), face->normal) &&
           (lift == NULL || !StandsInTheWay(lift, edge, face, inward));
}

// Whether a contact is with an edge that is level with a face the shape
// touches. A contact with a face of its own ground never is, so of two grounds
// at least one stays, and it holds: only an edge is looked for ahead
// (contact_ahead.c). own says that no other ground has such a face, only the
// edge's own. Without lift, the same world, it reads alone and says no only
// where the full answer is no.
M3_NODISCARD static bool IsLevelEdge(const m3World* world, const SeamContacts* seams, int32_t entry,
                                     m3World* lift, bool* own)
{
    GroundContact edge;
    *own = false;
    int32_t shape = StandingShape(world, seams, entry);
    bool round = IsRound(world->shapes.shapeType[shape]);
    if (seams->first[shape] == UNLISTED || !ReadEntry(world, seams, entry, &edge) ||
        seams->asks[entry / 2] == 0)
    {
        return false;
    }
    bool level = false;
    int32_t left = KEPT_CONTACTS;
    for (int32_t i = seams->first[edge.shape]; i != -1 && left > 0; i = seams->next[i], --left)
    {
        GroundContact face;
        if (i / 2 == entry / 2 ||
            (!round &&
             !MayBeSideOf(&edge, m3ContactManifold(world, seams->pairs[i / 2]), i % 2 != 0)) ||
            !ReadEntry(world, seams, i, &face) || (level && face.ground == edge.ground))
        {
            continue;
        }
        if (round ? IsBesideCore(world, seams, &edge, &face)
                  : IsSideOfFloor(world, &edge, &face, lift))
        {
            if (round && HasFace(world, &edge, MiddleOnGround(world, &edge), edge.normal))
            {
                return false;
            }
            level = true;
            *own = face.ground == edge.ground;
            if (!*own)
            {
                return true;
            }
        }
    }
    return level;
}

// Asks the rule of each contact without lifting a body, which the workers can
// do side by side, and leaves those marked that may be with a level edge. The
// calling thread alone would only ask twice.
static void SiftRange(int32_t begin, int32_t end, void* context)
{
    const AskTask* task = (const AskTask*)context;
    for (int32_t i = begin; i < end; ++i)
    {
        bool own;
        task->seams->asks[i] = task->seams->asks[i] != 0 &&
                               (IsLevelEdge(task->world, task->seams, 2 * i, NULL, &own) ||
                                IsLevelEdge(task->world, task->seams, 2 * i + 1, NULL, &own));
    }
}

bool m3MarkLevelSeams(m3World* world, m3ContactConstraint* constraints, int32_t count, float dt)
{
    SeamContacts seams;
    seams.dt = dt;
    if (!Gather(world, constraints, count, &seams))
    {
        return false;
    }
    AskTask task = {world, &seams};
    if (IsShared(world, count))
    {
        RunShared(world, SiftRange, &task, count);
    }
    for (int32_t i = 0; i < count; ++i)
    {
        for (int32_t entry = 2 * i;
             seams.asks[i] != 0 && entry < 2 * i + 2 && !constraints[i].aside; ++entry)
        {
            constraints[i].aside =
                IsLevelEdge(world, &seams, entry, world, &constraints[i].ownFace);
        }
    }
    return true;
}
