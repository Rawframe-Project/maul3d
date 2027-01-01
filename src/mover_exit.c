// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Where a mover that is in something comes out. No shape can say so for itself: the way
// out of one box of a floor leads into the next, and two shapes that each choose their own
// way choose against each other. So the nearest place where the whole mover is clear is
// looked for once.
//
// Each side of a convex shape is a half-space that is clear of it. The search keeps lists
// of such half-spaces with the shortest way that satisfies each list, and takes the
// shortest of all. Where the mover is clear there, no place is nearer. Where it is not,
// the list branches over the sides of the shape that it is deepest in.

#include "mover_exit.h"

#include "distance.h"
#include "fpenv.h"
#include "manifold.h"
#include "mover_plane.h"
#include "mover_solve.h"
#include "shape_bounds.h"
#include "shape_state.h"

#include <float.h>
#include <math.h>

enum
{
    // A search that ends needs at most 120 of them in every level of the ground search, and one
    // for a mover that is buried whole 25. One that has no end goes through them all in every
    // tick that asks, so there are no more.
    EXIT_NODES = 128,
    EXIT_NODES_BURIED = 64
};

// One half-space of a list, and the shortest way that satisfies it and those before it.
typedef struct ExitNode
{
    m3MoverPlane plane; // from where the mover is
    m3Vec3 way;
    float length2;  // of the way, squared
    int16_t parent; // -1 for the first
    int16_t depth;
    bool taken;
} ExitNode;

typedef struct ExitSearch
{
    const m3World* world;
    const m3MoverProbe* at;
    m3Pos3 place; // where the mover is looked at now
    bool atStart; // also collects the moving bodies, and whether the line is in anything
    bool lost;    // the middle line is in something, so that no side is known to be the right one
    bool free;    // the way may go through what it does not touch where it is
    bool crossed; // the shape is not met at the place, but on the way there
    m3Vec3 way;
    int32_t deepest; // the shape, or -1
    float gap;
    float clear; // a gap below this is an overlap
    float limit2;
    float side; // the least that a side of the shape may be off where the mover is
    m3MoverExit* out;
    int32_t count;
    ExitNode nodes[EXIT_NODES];
} ExitSearch;

bool m3MoverIsHeldBy(const m3World* world, int32_t shape, const m3MoverExit* out)
{
    int32_t body = world->shapes.shapeBody[shape];
    bool holds = world->bodies.types[body] == (uint8_t)m3_staticBody;
    for (int32_t i = 0; i < out->bodyCount && !holds; ++i)
    {
        holds = out->bodies[i] == body;
    }
    return holds;
}

// Whether the mover's middle line meets the core of a shape that has an inside, whose plane is
// this far off. Where the mover begins, a line in the joint of two boxes is in both.
M3_NODISCARD static bool IsInside(const ExitSearch* s, int32_t shape, float gap)
{
    uint8_t type = s->world->shapes.shapeType[shape];
    if (type != (uint8_t)m3_hullShape && type != (uint8_t)m3_sphereShape &&
        type != (uint8_t)m3_capsuleShape)
    {
        return false;
    }
    m3Vec3 scratch[2];
    float core = m3MakeShapeProxy(s->world, shape, scratch).radius;
    return gap <= (s->atStart ? 0.003f : 1.0e-5f) - s->at->radius - core;
}

// Notes a moving body, and keeps the lowest where there are too many.
static void NoteBody(m3MoverExit* out, int32_t body)
{
    int32_t i = out->bodyCount;
    if (i == M3_EXIT_BODIES && body > out->bodies[i - 1])
    {
        return;
    }
    i -= i == M3_EXIT_BODIES ? 1 : 0;
    out->bodyCount = i + 1;
    for (; i > 0 && out->bodies[i - 1] > body; --i)
    {
        out->bodies[i] = out->bodies[i - 1];
    }
    out->bodies[i] = body;
}

// Whether a moving body is the mover's own: a game gives its character one, which goes where the
// character goes, and leaves its plane out of the answer. Nothing says so, but it is about as
// large as the mover and stands where it stands, maybe a tick behind or not crouched yet. It
// must not lead the way. A floor or a lift is larger, and a door is thinner or further aside.
M3_NODISCARD static bool IsItsOwn(const ExitSearch* s, int32_t body)
{
    const m3World* world = s->world;
    double lo[3] = {DBL_MAX, DBL_MAX, DBL_MAX};
    double hi[3] = {-DBL_MAX, -DBL_MAX, -DBL_MAX};
    for (int32_t i = world->bodies.bodyShapeHead[body]; i != -1; i = world->shapes.shapeNext[i])
    {
        if (world->shapes.shapeType[i] == (uint8_t)m3_planeShape)
        {
            return false;
        }
        m3Aabb3d box = m3ShapeBounds(world, i);
        for (int32_t k = 0; k < 3 && world->shapes.shapeSensor[i] == 0; ++k)
        {
            lo[k] = fmin(lo[k], box.lo[k]);
            hi[k] = fmax(hi[k], box.hi[k]);
        }
    }
    double radius = (double)s->at->radius;
    double tall = 1.5 * (radius + (double)s->at->halfHeight);
    m3Pos3 c = s->at->center;
    return lo[0] >= c.x - 2.0 * radius && hi[0] <= c.x + 2.0 * radius && hi[0] - lo[0] >= radius &&
           lo[2] >= c.z - 2.0 * radius && hi[2] <= c.z + 2.0 * radius && hi[2] - lo[2] >= radius &&
           lo[1] >= c.y - tall && hi[1] <= c.y + tall;
}

// A moving body counts only where the mover's middle line is in it: one that presses from
// outside is met by the plane it has.
M3_NODISCARD static bool MeetAtPlace(int32_t shape, void* userContext)
{
    ExitSearch* s = (ExitSearch*)userContext;
    m3MoverPlane plane;
    if (!m3MoverPlaneOf(s->world, shape, s->place, s->at->halfHeight, s->at->radius, 0.0f, &plane))
    {
        return true;
    }
    bool holds = m3MoverIsHeldBy(s->world, shape, s->out);
    if (s->atStart && IsInside(s, shape, plane.separation))
    {
        int32_t body = s->world->shapes.shapeBody[shape];
        bool leads = holds || !IsItsOwn(s, body);
        s->lost = s->lost || leads;
        if (leads && !holds)
        {
            NoteBody(s->out, body);
        }
    }
    if (holds && plane.separation < s->clear &&
        (s->deepest < 0 || plane.separation < s->gap ||
         (plane.separation == s->gap && shape < s->deepest)))
    {
        s->deepest = shape;
        s->gap = plane.separation;
    }
    return true;
}

// Takes the lowest shape that the middle line goes through on its way. One that it is in
// where it is counts for none, and neither does one that the mover overlaps there while the
// line is in another: no side of it is known to be the right one.
M3_NODISCARD static bool MeetOnWay(int32_t shape, void* userContext)
{
    ExitSearch* s = (ExitSearch*)userContext;
    const float touch = 0.001f;
    if (!m3MoverIsHeldBy(s->world, shape, s->out) || (s->deepest >= 0 && s->deepest < shape))
    {
        return true;
    }
    m3MoverPlane plane;
    (void)m3MoverPlaneOf(s->world, shape, s->at->center, s->at->halfHeight, s->at->radius, 0.0f,
                         &plane);
    bool passes =
        IsInside(s, shape, plane.separation) || (s->lost && (s->free || plane.separation < -touch));
    if (!passes && m3MoverLineMeets(s->world, shape, s->at->center, s->at->halfHeight, s->way))
    {
        s->deepest = shape;
        s->crossed = true;
    }
    return true;
}

// Finds the shape that the mover is deepest in at a place, or else one that its line goes
// through on the way there. None leaves -1.
static void LookAt(ExitSearch* s, m3Vec3 way)
{
    const m3World* world = s->world;
    m3Pos3 c = s->at->center;
    s->place = (m3Pos3){c.x + (double)way.x, c.y + (double)way.y, c.z + (double)way.z};
    s->deepest = -1;
    double side = (double)s->at->radius;
    double high = side + (double)s->at->halfHeight;
    double lo[3] = {s->place.x - side, s->place.y - high, s->place.z - side};
    double hi[3] = {s->place.x + side, s->place.y + high, s->place.z + side};
    m3TreeQuery(&world->broadphase.tree, lo, hi, MeetAtPlace, s);
    for (int32_t k = 0; k < world->shapes.planeCount; ++k)
    {
        (void)MeetAtPlace(world->shapes.planeShapes[k], s);
    }
    s->way = way;
    s->crossed = false;
    if (s->deepest < 0 && !s->atStart)
    {
        double tall = (double)s->at->halfHeight;
        double low[3] = {fmin(c.x, s->place.x), fmin(c.y, s->place.y) - tall,
                         fmin(c.z, s->place.z)};
        double top[3] = {fmax(c.x, s->place.x), fmax(c.y, s->place.y) + tall,
                         fmax(c.z, s->place.z)};
        m3TreeQuery(&world->broadphase.tree, low, top, MeetOnWay, s);
    }
}

// Adds a side of the shape to the list of a node: its normal, and how far the mover is from
// it where the node's way ends.
static void Branch(ExitSearch* s, int32_t from, m3Vec3 normal, float gap)
{
    m3MoverPlane list[M3_EXIT_PLANES];
    int32_t depth = from < 0 ? 0 : s->nodes[from].depth;
    m3Vec3 way = from < 0 ? (m3Vec3){0.0f, 0.0f, 0.0f} : s->nodes[from].way;
    m3ShapeId id = {(uint32_t)s->deepest + 1u, s->world->shapes.shapePool.generations[s->deepest]};
    list[0] = (m3MoverPlane){id, normal, gap - m3Dot3(normal, way)};
    if (s->count >= (s->free ? EXIT_NODES_BURIED : EXIT_NODES) || depth >= M3_EXIT_PLANES ||
        list[0].separation < s->side)
    {
        return;
    }
    int32_t n = 1;
    for (int32_t k = from; k >= 0 && n < M3_EXIT_PLANES; k = s->nodes[k].parent)
    {
        list[n] = s->nodes[k].plane;
        n += 1;
    }
    if (m3ClearOfPlanes(list, n, &way) && m3Dot3(way, way) <= s->limit2)
    {
        s->nodes[s->count] =
            (ExitNode){list[0], way, m3Dot3(way, way), (int16_t)from, (int16_t)(depth + 1), false};
        s->count += 1;
    }
}

// A direction square to another.
static m3Vec3 SquareTo(m3Vec3 v)
{
    return m3AbsF(v.x) < m3AbsF(v.y) ? (m3Vec3){v.y, -v.x, 0.0f} : (m3Vec3){-v.z, 0.0f, v.x};
}

// How far a line is from being out of a hull along a way, as a distance below nothing.
static float AlongWay(const m3HullData* hull, const m3Vec3 caps[2], m3Vec3 way)
{
    float top = -FLT_MAX;
    for (int32_t v = 0; v < hull->vertexCount; ++v)
    {
        top = m3MaxF(top, m3Dot3(way, hull->vertices[v]));
    }
    return m3MinF(m3Dot3(way, caps[0]), m3Dot3(way, caps[1])) - top;
}

// The sides of a hull. Besides its faces there is the nearest point's own, where the middle
// line is outside, and else the way that two edges may give.
static void BranchOverHull(ExitSearch* s, int32_t from, const m3Vec3 caps[2], m3Quat turn,
                           bool inside)
{
    const m3HullData* hull = m3ShapeHull(s->world, s->deepest);
    float radius = s->at->radius;
    if (inside)
    {
        m3Vec3 way = m3CollideSegmentHull(hull, caps[0], caps[1], 0.0f).normal;
        Branch(s, from, m3RotateVec3(turn, way), AlongWay(hull, caps, way) - radius);
    }
    for (int32_t f = 0; f < hull->faceCount; ++f)
    {
        m3Vec3 way = hull->faceNormals[f];
        Branch(s, from, m3RotateVec3(turn, way), AlongWay(hull, caps, way) - radius);
    }
}

// The sides of a ball or a rod that the middle line meets: square to both, or to the one
// with a length where the other is a point or runs alike.
static void BranchOverRound(ExitSearch* s, int32_t from, const m3Vec3 caps[2], m3Quat turn)
{
    m3Vec3 scratch[2];
    m3DistanceProxy core = m3MakeShapeProxy(s->world, s->deepest, scratch);
    m3Vec3 rod = m3Sub3(core.points[core.count - 1], core.points[0]);
    m3Vec3 along = m3Sub3(caps[0], caps[1]);
    along = m3Dot3(along, along) > 0.0f ? along : rod;
    float long2 = m3Dot3(along, along);
    m3Vec3 way = {0.0f, 1.0f, 0.0f};
    if (long2 > 0.0f)
    {
        m3Vec3 across = m3Cross3(along, rod);
        float least = 1.0e-4f * long2;
        way = m3Normalize3(m3Dot3(across, across) > least * least ? across : SquareTo(along));
    }
    way = m3RotateVec3(turn, way);
    Branch(s, from, way, -s->at->radius - core.radius);
    Branch(s, from, m3Neg3(way), -s->at->radius - core.radius);
}

static void BranchOverShape(ExitSearch* s, int32_t from)
{
    const m3World* world = s->world;
    int32_t shape = s->deepest;
    m3MoverPlane plane;
    s->side = -FLT_MAX;
    if (s->crossed)
    {
        // On a side where its middle line is already the way, which is straight, does not go
        // through. The one that it sees from where it is is such a side.
        (void)m3MoverPlaneOf(world, shape, s->at->center, s->at->halfHeight, s->at->radius, 0.0f,
                             &plane);
        s->side = m3MinF(plane.separation, -s->at->radius);
        m3Vec3 way = from < 0 ? (m3Vec3){0.0f, 0.0f, 0.0f} : s->nodes[from].way;
        Branch(s, from, plane.normal, plane.separation + m3Dot3(plane.normal, way));
    }
    (void)m3MoverPlaneOf(world, shape, s->place, s->at->halfHeight, s->at->radius, 0.0f, &plane);
    bool inside = IsInside(s, shape, plane.separation);
    if (!inside && !s->crossed)
    {
        Branch(s, from, plane.normal, plane.separation);
    }
    m3Vec3 caps[2];
    m3Quat turn = m3MoverLineIn(world, shape, s->place, s->at->halfHeight, caps);
    if (world->shapes.shapeType[shape] == (uint8_t)m3_hullShape)
    {
        BranchOverHull(s, from, caps, turn, inside);
    }
    else if (inside)
    {
        BranchOverRound(s, from, caps, turn);
    }
}

// The node with the shortest way that is not taken yet, the earlier on ties, or -1.
static int32_t Shortest(const ExitSearch* s)
{
    int32_t best = -1;
    for (int32_t i = 0; i < s->count; ++i)
    {
        if (!s->nodes[i].taken && (best < 0 || s->nodes[i].length2 < s->nodes[best].length2))
        {
            best = i;
        }
    }
    return best;
}

// Goes through the lists until the mover is clear at the end of one. Returns it, or -1.
static int32_t Search(ExitSearch* s)
{
    int32_t node = -1;
    s->count = 0;
    while (s->deepest >= 0)
    {
        BranchOverShape(s, node);
        node = Shortest(s);
        if (node < 0)
        {
            return -1;
        }
        s->nodes[node].taken = true;
        LookAt(s, s->nodes[node].way);
    }
    return node;
}

typedef struct LineLook
{
    const ExitSearch* search;
    m3Pos3 point;
    float room;
    bool clear;
} LineLook;

M3_NODISCARD static bool MeetPoint(int32_t shape, void* userContext)
{
    LineLook* look = (LineLook*)userContext;
    const ExitSearch* s = look->search;
    m3MoverPlane plane;
    look->clear = !(m3MoverIsHeldBy(s->world, shape, s->out) &&
                    m3MoverPlaneOf(s->world, shape, look->point, 0.0f, look->room, 0.0f, &plane) &&
                    plane.separation < 0.0f);
    return look->clear;
}

// Whether a part of the middle line is clear by a quarter of the radius, which is more than the
// joint of two boxes. Then that part is where the mover is, and what stands between it and the
// other side of something holds it. A mover that is wholly in something is nowhere.
M3_NODISCARD static bool PartlyClear(const ExitSearch* s)
{
    enum
    {
        PARTS = 8
    };
    LineLook look = {s, s->at->center, 0.25f * s->at->radius, false};
    for (int32_t i = 0; i <= PARTS && !look.clear; ++i)
    {
        look.point.y = s->at->center.y + (double)s->at->halfHeight * (2.0 * i / PARTS - 1.0);
        const double at[3] = {look.point.x, look.point.y, look.point.z};
        double lo[3];
        double hi[3];
        for (int32_t k = 0; k < 3; ++k)
        {
            lo[k] = at[k] - (double)look.room;
            hi[k] = at[k] + (double)look.room;
        }
        look.clear = true;
        m3TreeQuery(&s->world->broadphase.tree, lo, hi, MeetPoint, &look);
        for (int32_t k = 0; k < s->world->shapes.planeCount && look.clear; ++k)
        {
            (void)MeetPoint(s->world->shapes.planeShapes[k], &look);
        }
    }
    return look.clear;
}

M3_NOINLINE bool m3FindMoverExit(const m3World* world, const m3MoverProbe* at, m3MoverExit* out)
{
    const float least = 0.001f; // a mover that is in by less stands as it is
    const m3Vec3 none = {0.0f, 0.0f, 0.0f};
    ExitSearch s;
    s.world = world;
    s.at = at;
    s.out = out;
    s.clear = -least;
    out->way = none;
    out->bodyCount = 0;
    out->planeCount = 0;
    s.lost = false;
    s.free = false;
    s.atStart = true;
    LookAt(&s, none);
    s.atStart = false;
    if (out->bodyCount > 0)
    {
        LookAt(&s, none); // now that they are known
    }
    if (s.deepest < 0)
    {
        return false;
    }
    s.clear = -0.5f * least;
    // No further than twice its length, nor than out of a cleft of two degrees: what is
    // squeezed by a hair stays where it is.
    float furthest = m3MinF(4.0f * (at->halfHeight + at->radius), -60.0f * s.gap);
    s.limit2 = furthest * furthest;
    // Nothing holds one that is buried whole on this side of it.
    s.free = s.lost && !PartlyClear(&s);
    int32_t node = Search(&s);
    if (node < 0)
    {
        return false;
    }
    out->way = s.nodes[node].way;
    for (int32_t k = node; k >= 0 && out->planeCount < M3_EXIT_PLANES; k = s.nodes[k].parent)
    {
        out->planes[out->planeCount] = s.nodes[k].plane;
        out->planeCount += 1;
    }
    return true;
}
