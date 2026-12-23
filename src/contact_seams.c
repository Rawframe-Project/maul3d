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
// The rule asks only where the shape stands, not on what: a tile, a mesh, a
// terrain, a lift or a raft are all ground. Within one mesh, height field or
// voxel chunk their own rules do this (mesh_weld.c, voxel_coverage.c). The
// manifold stays for a game to read, with no impulse.

#include "contact_seams.h"

#include "contact_surface.h"
#include "manifold.h"
#include "raycast.h"
#include "shape_state.h"

// Two unit normals at least this alike are one.
#define SAME_NORMAL (1.0f - 1.0e-6f)

// The face a shape stands on is looked for among this many of its contacts,
// the deepest, which bounds the search on one that touches thousands of
// things. The others can still be level with one of these.
#define KEPT_CONTACTS 32

// The contacts of the balls and capsules that can move with anything not
// round, as one list per shape of its deepest, the deepest first. Scratch,
// for one prepare.
typedef struct SeamContacts
{
    int32_t* first; // per shape, or -1
    int32_t* next;  // per listed contact, or -1
    int32_t* pairs; // per listed contact, or ~pair of shapes that pass each other
} SeamContacts;

// A contact seen from its ground.
typedef struct GroundContact
{
    const m3Manifold* manifold;
    int32_t shape; // the ball or capsule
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

// A contact of a ball or capsule that can move with anything not round.
M3_NODISCARD static bool ReadGroundContact(const m3World* world, int32_t pair, GroundContact* out)
{
    uint64_t key = world->contacts.pairKeys[pair];
    int32_t a = (int32_t)(key >> 32);
    int32_t b = (int32_t)(key & 0xFFFFFFFFu);
    const uint8_t* types = world->shapes.shapeType;
    if (IsRound(types[a]) == IsRound(types[b]))
    {
        return false;
    }
    bool groundIsA = IsRound(types[b]);
    out->manifold = &world->contacts.manifolds[pair];
    out->shape = groundIsA ? b : a;
    out->ground = groundIsA ? a : b;
    out->body = world->shapes.shapeBody[out->shape];
    out->groundBody = world->shapes.shapeBody[out->ground];
    out->groundIsA = groundIsA;
    out->normal = groundIsA ? out->manifold->normal : m3Neg3(out->manifold->normal);
    return world->bodies.types[out->body] == (uint8_t)m3_dynamicBody;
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

// Whether the ground of a contact has a flat face within a centimeter of a
// place, facing along up. A ray across the surface there tells, whatever the
// ground is.
M3_NODISCARD static bool HasFace(const m3World* world, const GroundContact* g, m3Vec3 at, m3Vec3 up)
{
    const float reach = 0.01f;
    m3Vec3 from = m3Add3(at, m3MulSV3(reach, up));
    m3Pos3 body = world->bodies.transforms[g->body].p;
    m3Pos3 origin = {body.x + (double)from.x, body.y + (double)from.y, body.z + (double)from.z};
    m3CastResult hit =
        m3PathMeetsShape(world, g->ground, origin, m3MulSV3(-2.0f * reach, up), 0.0f);
    return hit.hit && m3Dot3(hit.normal, up) >= SAME_NORMAL;
}

// Whether every point of a contact is level with the plane of another. An
// edge half as high as the core is no part of the floor, however small.
M3_NODISCARD static bool LevelWith(const m3World* world, const GroundContact* edge,
                                   const GroundContact* face, const Core* core)
{
    const float linearSlop = 0.005f;
    for (int32_t k = 0; k < edge->manifold->pointCount; ++k)
    {
        float height = m3Dot3(face->normal, m3Sub3(PointOnGround(world, edge, k), core->under));
        if (m3AbsF(height) > linearSlop || height > 0.5f * core->height)
        {
            return false;
        }
    }
    return true;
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

// A contact left out pushed nothing, and must not start as if it had when it
// comes back.
static void ForgetImpulses(m3Manifold* manifold)
{
    for (int32_t k = 0; k < manifold->pointCount; ++k)
    {
        manifold->points[k].normalImpulse = 0.0f;
    }
    manifold->frictionImpulse = (m3Vec3){0.0f, 0.0f, 0.0f};
    manifold->twistImpulse = 0.0f;
    manifold->rollingImpulse = (m3Vec3){0.0f, 0.0f, 0.0f};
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

// Puts a contact into its shape's list, the deepest first and of equal ones
// the earlier, and takes off what is past the list's length.
static void KeepContact(const m3World* world, SeamContacts* seams, int32_t shape, int32_t i)
{
    const m3Manifold* manifolds = world->contacts.manifolds;
    float depth = DeepestSeparation(&manifolds[seams->pairs[i]]);
    int32_t* link = &seams->first[shape];
    int32_t before = 0;
    while (before < KEPT_CONTACTS && *link != -1 &&
           DeepestSeparation(&manifolds[seams->pairs[*link]]) <= depth)
    {
        link = &seams->next[*link];
        before += 1;
    }
    if (before == KEPT_CONTACTS)
    {
        return;
    }
    seams->next[i] = *link;
    *link = i;
    for (; before < KEPT_CONTACTS && *link != -1; ++before)
    {
        link = &seams->next[*link];
    }
    *link = -1;
}

int64_t m3SeamScratchBytes(int64_t shapes, int64_t pairs)
{
    return m3StackBytes(shapes, (int64_t)sizeof(int32_t)) +
           2 * m3StackBytes(pairs, (int64_t)sizeof(int32_t));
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
    out->next = (int32_t*)m3StackAlloc(&world->scratch, listed);
    out->pairs = (int32_t*)m3StackAlloc(&world->scratch, listed);
    if (out->first == NULL || out->next == NULL || out->pairs == NULL)
    {
        return false;
    }
    for (int32_t i = 0; i < shapes; ++i)
    {
        out->first[i] = -1;
    }
    for (int32_t i = 0; i < count; ++i)
    {
        GroundContact g;
        out->next[i] = -1;
        out->pairs[i] = constraints[i].manifoldIndex;
        if (out->pairs[i] >= 0 && ReadGroundContact(world, out->pairs[i], &g))
        {
            KeepContact(world, out, g.shape, i);
        }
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
        if (ReadGroundContact(world, seams->pairs[i], &g) && HasFace(world, &g, core->under, up))
        {
            return true;
        }
    }
    return false;
}

// Whether a pair's contact is with an edge beside a shape, level with a face
// the shape touches, while the ground carries the shape's middle. A contact
// with a face of its own ground never is, so of two grounds at least one
// stays.
M3_NODISCARD static bool IsLevelEdge(const m3World* world, const SeamContacts* seams, int32_t pair)
{
    GroundContact edge;
    if (!ReadGroundContact(world, pair, &edge))
    {
        return false;
    }
    for (int32_t i = seams->first[edge.shape]; i != -1; i = seams->next[i])
    {
        GroundContact face;
        if (seams->pairs[i] == pair || !ReadGroundContact(world, seams->pairs[i], &face))
        {
            continue;
        }
        Core core = CoreNear(world, &face);
        if (LevelWith(world, &edge, &face, &core) &&
            !PassesOver(world, &edge, face.normal, &core) &&
            HasFace(world, &face, MiddleOnGround(world, &face), face.normal) &&
            Carried(world, seams, edge.shape, &core, face.normal))
        {
            return !HasFace(world, &edge, MiddleOnGround(world, &edge), edge.normal);
        }
    }
    return false;
}

int32_t m3SetLevelSeamsAside(m3World* world, m3ContactConstraint* constraints, int32_t count)
{
    SeamContacts seams;
    if (!Gather(world, constraints, count, &seams))
    {
        return -1;
    }
    int32_t kept = 0;
    int32_t aside = count; // filled from the end
    for (int32_t i = 0; i < count; ++i)
    {
        bool passes = seams.pairs[i] < 0;
        int32_t pair = passes ? ~seams.pairs[i] : seams.pairs[i];
        if (passes || IsLevelEdge(world, &seams, pair))
        {
            ForgetImpulses(&world->contacts.manifolds[pair]);
            constraints[--aside].manifoldIndex = pair;
        }
        else
        {
            constraints[kept++].manifoldIndex = pair;
        }
    }
    for (int32_t end = count - 1; aside < end; ++aside, --end)
    {
        int32_t pair = constraints[aside].manifoldIndex;
        constraints[aside].manifoldIndex = constraints[end].manifoldIndex;
        constraints[end].manifoldIndex = pair;
    }
    return kept;
}
