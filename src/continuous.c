// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Continuous collision. A dynamic body that moved further in a step than
// half its thinnest extent sweeps every shape against what it passed:
// static shapes always, and dynamic and kinematic ones too when it is a
// bullet, with both sweeps in the time of impact. The earliest impact
// pulls the body back to that pose; its velocity stays, and the next
// step's speculative contact turns it into an impulse. An impact at the
// very start is no stop, or a touching body could not slide. A body that
// is past a static face all the same is put back in front of it
// (HoldInFront). Bullets never sweep against bullets. Bodies go in
// ascending index order, so later bodies see earlier pull-backs.

#include "continuous.h"

#include "broad_phase.h"
#include "distance.h"
#include "manifold.h"
#include "query.h"
#include "raycast.h"
#include "shape_state.h"
#include "world_internal.h"

#include <float.h>
#include <math.h>
#include <string.h>

typedef struct Sweeper
{
    m3World* world;
    const m3Pos3* com0;
    const m3Quat* rot0;
    const m3ContactPlan* solved; // the contacts the step solved
    int32_t body;
    int32_t shape;
    m3Pos3 base; // the fast body's start: the sweep frame's origin
    m3Sweep sweep;
    m3Sweep shapeSweep; // the fast shape's own sweep, its local transform composed
    float fraction;     // the earliest impact so far
} Sweeper;

// A body's sweep over the step, relative to base so the kernels see small
// floats.
static m3Sweep RelativeSweep(const m3World* world, int32_t body, const m3Pos3* com0,
                             const m3Quat* rot0, m3Pos3 base)
{
    m3Sweep sweep;
    sweep.localCenter = world->bodies.localCenters[body];
    sweep.c1 = (m3Vec3){(float)(com0[body].x - base.x), (float)(com0[body].y - base.y),
                        (float)(com0[body].z - base.z)};
    m3Vec3 rlc = m3RotateVec3(world->bodies.transforms[body].q, world->bodies.localCenters[body]);
    sweep.c2 = (m3Vec3){(float)(world->bodies.transforms[body].p.x + (double)rlc.x - base.x),
                        (float)(world->bodies.transforms[body].p.y + (double)rlc.y - base.y),
                        (float)(world->bodies.transforms[body].p.z + (double)rlc.z - base.z)};
    sweep.q1 = rot0[body];
    sweep.q2 = world->bodies.transforms[body].q;
    return sweep;
}

// The sweep of one shape of a body: the body's sweep carried through the
// shape's local transform, so the shape's proxy and pieces, which are in
// its own frame, move where the shape sits. The rotations take the local
// rotation on the right, which keeps their angle and blend, and the
// center of mass is read in the shape's frame.
static m3Sweep ShapeSweep(const m3World* world, int32_t shape, m3Sweep sweep)
{
    if (world->shapes.shapeHasOffset[shape] == 0)
    {
        return sweep;
    }
    m3Quat lq = world->shapes.shapeLocalRot[shape];
    sweep.localCenter =
        m3InvRotateVec3(lq, m3Sub3(sweep.localCenter, world->shapes.shapeLocalPos[shape]));
    sweep.q1 = m3MulQuat(sweep.q1, lq);
    sweep.q2 = m3MulQuat(sweep.q2, lq);
    return sweep;
}

static void TakeImpact(Sweeper* sw, const m3TOIInput* input)
{
    m3TOIOutput out = m3TimeOfImpact(input);
    if (out.state == m3_toiStateHit && 0.0f < out.fraction && out.fraction < sw->fraction)
    {
        sw->fraction = out.fraction;
    }
}

// The fast body's path in the frame of a target shape (static meshes,
// grids and voxel chunks keep their pieces in their own frame): its
// center of mass moves on a line through the step, carrying the body
// within its reach, up to the earliest impact so far.
static m3SurfacePath SweptPathIn(const Sweeper* sw, int32_t target)
{
    const m3World* world = sw->world;
    m3Transform xfS = m3ShapeWorldTransform(world, target);
    const m3Transform* xfT = &xfS;
    const m3Transform* xfF = &world->bodies.transforms[sw->body];
    m3Pos3 start = sw->com0[sw->body];
    m3Vec3 rlc = m3RotateVec3(xfF->q, world->bodies.localCenters[sw->body]);
    m3Vec3 c1 =
        m3InvRotateVec3(xfT->q, (m3Vec3){(float)(start.x - xfT->p.x), (float)(start.y - xfT->p.y),
                                         (float)(start.z - xfT->p.z)});
    m3Vec3 c2 = m3InvRotateVec3(xfT->q, (m3Vec3){(float)(xfF->p.x + (double)rlc.x - xfT->p.x),
                                                 (float)(xfF->p.y + (double)rlc.y - xfT->p.y),
                                                 (float)(xfF->p.z + (double)rlc.z - xfT->p.z)});
    return (m3SurfacePath){c1, c2, world->bodies.maxExtents[sw->body] + M3_AABB_MARGIN,
                           sw->fraction};
}

// The box a path covers up to its until.
static void PathBox(const m3SurfacePath* path, m3Vec3* lo, m3Vec3* hi)
{
    m3Vec3 c1 = path->start;
    m3Vec3 c2 = m3Add3(c1, m3MulSV3(path->until, m3Sub3(path->end, c1)));
    float pad = path->reach;
    *lo = (m3Vec3){m3MinF(c1.x, c2.x) - pad, m3MinF(c1.y, c2.y) - pad, m3MinF(c1.z, c2.z) - pad};
    *hi = (m3Vec3){m3MaxF(c1.x, c2.x) + pad, m3MaxF(c1.y, c2.y) + pad, m3MaxF(c1.z, c2.z) + pad};
}

// A sweep against a static surface's pieces: its triangles, or a voxel
// chunk's boxes. Only pieces near the fast body's path are gathered, and
// a piece is tried only while it lies in the path up to the earliest
// impact found so far; one past it cannot come earlier.
typedef struct SurfaceSweep
{
    Sweeper* sw;
    m3SurfacePath path;
    m3Vec3 scratch[2];
    m3TOIInput input;
} SurfaceSweep;

static void SurfaceSweepBegin(Sweeper* sw, int32_t shape, int32_t body, SurfaceSweep* ss)
{
    ss->sw = sw;
    ss->path = SweptPathIn(sw, shape);
    ss->input.proxyB = m3MakeShapeProxy(sw->world, sw->shape, ss->scratch);
    ss->input.sweepA =
        ShapeSweep(sw->world, shape, RelativeSweep(sw->world, body, sw->com0, sw->rot0, sw->base));
    ss->input.sweepB = sw->shapeSweep;
}

static void SweepPiece(SurfaceSweep* ss, const m3Vec3* points, int32_t count, m3Vec3 lo, m3Vec3 hi)
{
    m3Vec3 pathLo;
    m3Vec3 pathHi;
    PathBox(&ss->path, &pathLo, &pathHi);
    if (hi.x < pathLo.x || lo.x > pathHi.x || hi.y < pathLo.y || lo.y > pathHi.y ||
        hi.z < pathLo.z || lo.z > pathHi.z)
    {
        return;
    }
    ss->input.proxyA = (m3DistanceProxy){points, count, 0.0f};
    ss->input.maxFraction = ss->sw->fraction;
    TakeImpact(ss->sw, &ss->input);
    ss->path.until = ss->sw->fraction;
}

M3_NODISCARD static bool SweepTriangle(const m3Vec3 tri[3], void* context)
{
    m3Vec3 tv[3] = {tri[0], tri[1], tri[2]};
    m3Vec3 lo = {m3MinF(tv[0].x, m3MinF(tv[1].x, tv[2].x)),
                 m3MinF(tv[0].y, m3MinF(tv[1].y, tv[2].y)),
                 m3MinF(tv[0].z, m3MinF(tv[1].z, tv[2].z))};
    m3Vec3 hi = {m3MaxF(tv[0].x, m3MaxF(tv[1].x, tv[2].x)),
                 m3MaxF(tv[0].y, m3MaxF(tv[1].y, tv[2].y)),
                 m3MaxF(tv[0].z, m3MaxF(tv[1].z, tv[2].z))};
    SweepPiece((SurfaceSweep*)context, tv, 3, lo, hi);
    return true;
}

// Sweeps against a voxel chunk's merged boxes, unextended: the seam
// extension is a contact device, and a bullet must not stop against
// phantom solid behind a thin welded wall. A sweep grazing a seam at
// worst stops a hair early and leaves the rest to the contacts.
static void SweepVoxels(Sweeper* sw, int32_t shape, int32_t body)
{
    m3World* world = sw->world;
    int32_t slot = world->shapes.shapeVoxelIndex[shape];
    const m3VoxelSurface* surface = &world->voxels.voxelSurface[slot];
    float cell = world->voxels.voxelData[slot].cellSize;
    SurfaceSweep ss;
    SurfaceSweepBegin(sw, shape, body, &ss);
    m3MeshBvhHits gather;
    m3MeshBvhGatherPath(&surface->bvh, &ss.path, &gather);
    for (int32_t g = m3MeshBvhFirstHit(&gather); g >= 0; g = m3MeshBvhNextHit(&gather, g))
    {
        m3Vec3 blo;
        m3Vec3 bhi;
        m3VoxelBoxBounds(surface, cell, g, &blo, &bhi);
        m3Vec3 corners[8];
        for (int32_t k = 0; k < 8; ++k)
        {
            corners[k] = (m3Vec3){(k & 1) != 0 ? bhi.x : blo.x, (k & 2) != 0 ? bhi.y : blo.y,
                                  (k & 4) != 0 ? bhi.z : blo.z};
        }
        SweepPiece(&ss, corners, 8, blo, bhi);
    }
}

// Sweeps against the mesh triangles near the path, in ascending triangle
// order.
static void SweepMesh(Sweeper* sw, int32_t shape, int32_t body)
{
    m3World* world = sw->world;
    const m3MeshData* mesh = &world->meshes.meshData[world->shapes.shapeMeshIndex[shape]];
    SurfaceSweep ss;
    SurfaceSweepBegin(sw, shape, body, &ss);
    m3MeshBvhHits gather;
    m3MeshBvhGatherPath(&world->meshes.meshBvh[world->shapes.shapeMeshIndex[shape]], &ss.path,
                        &gather);
    for (int32_t t = m3MeshBvhFirstHit(&gather); t >= 0; t = m3MeshBvhNextHit(&gather, t))
    {
        m3Vec3 tv[3] = {mesh->vertices[mesh->indices[3 * t + 0]],
                        mesh->vertices[mesh->indices[3 * t + 1]],
                        mesh->vertices[mesh->indices[3 * t + 2]]};
        (void)SweepTriangle(tv, &ss);
    }
}

// Sweeps against a height field grid's triangles near the path, in
// ascending cell order, as for a mesh.
static void SweepHeightField(Sweeper* sw, int32_t shape, int32_t body)
{
    m3World* world = sw->world;
    SurfaceSweep ss;
    SurfaceSweepBegin(sw, shape, body, &ss);
    m3HeightFieldVisitPath(&world->heightFields.hfData[world->shapes.shapeHfIndex[shape]], &ss.path,
                           SweepTriangle, &ss, NULL);
}

// Whether the fast shape sweeps against shape at all: only a pair the
// narrowphase would let touch, never a bullet or a sensor, and moving
// bodies only for a bullet. Static surfaces are always swept.
M3_NODISCARD static bool SweepsAgainst(const Sweeper* sw, int32_t shape)
{
    const m3World* world = sw->world;
    int32_t body = world->shapes.shapeBody[shape];
    uint8_t type = world->shapes.shapeType[shape];
    if (world->bodies.bulletFlags[body] != 0 || world->shapes.shapeSensor[shape] != 0 ||
        !m3PairAllowed(world, sw->shape, shape))
    {
        return false;
    }
    if (type == (uint8_t)m3_voxelChunkShape || type == (uint8_t)m3_meshShape ||
        type == (uint8_t)m3_heightFieldShape)
    {
        return true;
    }
    return world->bodies.types[body] == (uint8_t)m3_staticBody ||
           world->bodies.bulletFlags[sw->body] != 0;
}

M3_NODISCARD static bool SweepCallback(int32_t shape, void* context)
{
    Sweeper* sw = (Sweeper*)context;
    m3World* world = sw->world;
    if (!SweepsAgainst(sw, shape))
    {
        return true;
    }
    int32_t body = world->shapes.shapeBody[shape];
    uint8_t type = world->shapes.shapeType[shape];
    if (type == (uint8_t)m3_voxelChunkShape)
    {
        SweepVoxels(sw, shape, body);
        return true;
    }
    if (type == (uint8_t)m3_meshShape)
    {
        SweepMesh(sw, shape, body);
        return true;
    }
    if (type == (uint8_t)m3_heightFieldShape)
    {
        SweepHeightField(sw, shape, body);
        return true;
    }
    m3Vec3 scratchA[2];
    m3Vec3 scratchB[2];
    m3TOIInput input;
    input.proxyA = m3MakeShapeProxy(world, shape, scratchA);
    input.proxyB = m3MakeShapeProxy(world, sw->shape, scratchB);
    input.sweepA =
        ShapeSweep(world, shape, RelativeSweep(world, body, sw->com0, sw->rot0, sw->base));
    input.sweepB = sw->shapeSweep;
    input.maxFraction = sw->fraction;
    TakeImpact(sw, &input);
    return true;
}

// Planes stay out of the tree: conservative advancement against the
// plane's analytic distance, the fast proxy's lowest point minus its
// radius target. A body already within the target at the start belongs
// to the discrete speculative contact; pulling it back to its start
// every step would erase its integration while its velocity stayed.
static void SweepPlane(const m3World* world, Sweeper* sw, int32_t planeShape)
{
    double planeOffset;
    m3Vec3 n = m3PlaneWorld(world, planeShape, &planeOffset);
    float offset =
        (float)planeOffset -
        (float)((double)n.x * sw->base.x + (double)n.y * sw->base.y + (double)n.z * sw->base.z);
    m3Vec3 scratch[2];
    m3DistanceProxy proxy = m3MakeShapeProxy(world, sw->shape, scratch);
    const float linearSlop = 0.005f;
    float target = m3MaxF(linearSlop, proxy.radius - linearSlop);
    float tolerance = 0.25f * linearSlop;
    // The gap closes no faster than the travel plus the fastest turn of
    // the farthest point.
    float rate = m3Length3(m3Sub3(sw->sweep.c2, sw->sweep.c1)) +
                 m3SweepAngularRateBound(&sw->sweep) * world->bodies.maxExtents[sw->body];
    if (!(rate > 0.0f))
    {
        return;
    }
    float t = 0.0f;
    for (int32_t iteration = 0; iteration < 25; ++iteration)
    {
        m3Transform xf = m3GetSweepTransform(&sw->shapeSweep, t);
        float lowest = FLT_MAX;
        for (int32_t k = 0; k < proxy.count; ++k)
        {
            m3Vec3 r = m3RotateVec3(xf.q, proxy.points[k]);
            lowest = m3MinF(lowest, n.x * ((float)xf.p.x + r.x) + n.y * ((float)xf.p.y + r.y) +
                                        n.z * ((float)xf.p.z + r.z));
        }
        float gap = lowest - offset;
        if (gap <= 0.0f)
        {
            return; // started behind or overlapped: the contacts own it
        }
        if (gap <= target + tolerance)
        {
            if (t > 0.0f && t < sw->fraction)
            {
                sw->fraction = t;
            }
            return;
        }
        t += (gap - target) / rate;
        if (t >= sw->fraction)
        {
            return;
        }
    }
}

// Whether a body moved further than half its thinnest extent: the travel
// of its center of mass plus the arc its farthest point can sweep.
M3_NODISCARD static bool MovedFast(const m3World* world, int32_t body, const m3Sweep* sweep)
{
    float motion = m3Length3(m3Sub3(sweep->c2, sweep->c1)) +
                   m3SweepAngularRateBound(sweep) * world->bodies.maxExtents[body];
    return motion > 0.5f * world->bodies.minExtents[body];
}

// Sweeps one shape of the fast body against the tree and the planes it
// meets.
static void SweepShape(Sweeper* sw, int32_t shape)
{
    m3World* world = sw->world;
    sw->shape = shape;
    sw->shapeSweep = ShapeSweep(world, shape, sw->sweep);
    double pad = (double)(world->bodies.maxExtents[sw->body] + M3_AABB_MARGIN);
    m3Pos3 a = sw->com0[sw->body];
    m3Pos3 b = {sw->base.x + (double)sw->sweep.c2.x, sw->base.y + (double)sw->sweep.c2.y,
                sw->base.z + (double)sw->sweep.c2.z};
    double lo[3] = {fmin(a.x, b.x) - pad, fmin(a.y, b.y) - pad, fmin(a.z, b.z) - pad};
    double hi[3] = {fmax(a.x, b.x) + pad, fmax(a.y, b.y) + pad, fmax(a.z, b.z) + pad};
    // Only a bullet sweeps against moving bodies; everything else meets
    // statics and static surfaces, and skips subtrees holding neither.
    uint32_t targets = world->bodies.bulletFlags[sw->body] != 0
                           ? 0xFFFFFFFFu
                           : (M3_PROXY_STATIC | M3_PROXY_SURFACE);
    m3TreeQueryMask(&world->broadphase.tree, lo, hi, targets, SweepCallback, sw);
    for (int32_t k = 0; k < world->shapes.planeCount; ++k)
    {
        if (SweepsAgainst(sw, world->shapes.planeShapes[k]))
        {
            SweepPlane(world, sw, world->shapes.planeShapes[k]);
        }
    }
}

// Whether the step found two shapes touching and did not solve them: the
// host's pre-solve callback let them pass, as a one-way platform does.
// Both lists are in ascending pair order.
M3_NODISCARD static bool Vetoed(const Sweeper* sw, int32_t shapeA, int32_t shapeB)
{
    const m3Contacts* contacts = &sw->world->contacts;
    uint64_t low = (uint64_t)(shapeA < shapeB ? shapeA : shapeB);
    uint64_t high = (uint64_t)(shapeA < shapeB ? shapeB : shapeA);
    uint64_t key = low << 32 | high;
    int32_t pair = 0;
    for (int32_t to = contacts->pairCount; pair < to;)
    {
        int32_t middle = pair + (to - pair) / 2;
        bool below = contacts->pairKeys[middle] < key;
        pair = below ? middle + 1 : pair;
        to = below ? to : middle;
    }
    if (pair == contacts->pairCount || contacts->pairKeys[pair] != key ||
        contacts->manifolds[pair].pointCount == 0)
    {
        return false;
    }
    int32_t at = 0;
    for (int32_t to = sw->solved->count; at < to;)
    {
        int32_t middle = at + (to - at) / 2;
        bool below = sw->solved->constraints[middle].manifoldIndex < pair;
        at = below ? middle + 1 : at;
        to = below ? to : middle;
    }
    return at == sw->solved->count || sw->solved->constraints[at].manifoldIndex != pair;
}

// The path of a shape's middle over the step, cast at the static shapes the
// shape sweeps against.
typedef struct MiddleCast
{
    const Sweeper* sw;
    m3Pos3 from;
    m3Vec3 path;
    float margin;
    m3CastResult best;
} MiddleCast;

// Static ground that holds a point.
typedef struct PointHeld
{
    const Sweeper* sw;
    m3Pos3 point;
    bool held;
} PointHeld;

M3_NODISCARD static bool HoldsPoint(int32_t shape, void* context)
{
    PointHeld* query = (PointHeld*)context;
    const m3World* world = query->sw->world;
    query->held = world->bodies.types[world->shapes.shapeBody[shape]] == (uint8_t)m3_staticBody &&
                  SweepsAgainst(query->sw, shape) && m3PointInShape(world, shape, query->point) &&
                  !Vetoed(query->sw, query->sw->shape, shape);
    return !query->held;
}

// Whether a face lies inside the ground: between two boxes of a voxel
// chunk, two chunks or two bodies side by side, or below a plane or a
// solid it is sunk into. Such a face is no surface, and a middle that comes
// to it is on its way out. The place just in front of it is in solid ground
// then, and still is a little to every side, which a place on the ground's
// surface is not.
M3_NODISCARD static bool InsideGround(const Sweeper* sw, const m3CastResult* hit, float margin)
{
    const m3World* world = sw->world;
    m3Pos3 at = m3ShapeWorldTransform(world, hit->shapeId.index1 - 1).p;
    double apart =
        fabs(hit->point.x - at.x) + fabs(hit->point.y - at.y) + fabs(hit->point.z - at.z);
    double off = (double)margin + 4.0 * (double)FLT_EPSILON * apart;
    m3Vec3 n = hit->normal;
    for (int32_t side = 0; side < 6; ++side)
    {
        double step = (side & 1) != 0 ? off : -off;
        m3Pos3 p = {hit->point.x + 2.0 * off * (double)n.x + (side / 2 == 0 ? step : 0.0),
                    hit->point.y + 2.0 * off * (double)n.y + (side / 2 == 1 ? step : 0.0),
                    hit->point.z + 2.0 * off * (double)n.z + (side / 2 == 2 ? step : 0.0)};
        PointHeld query = {sw, p, false};
        for (int32_t k = 0; k < world->shapes.planeCount && !query.held; ++k)
        {
            (void)HoldsPoint(world->shapes.planeShapes[k], &query);
        }
        if (!query.held)
        {
            const double box[3] = {p.x, p.y, p.z};
            m3TreeQueryMask(&world->broadphase.tree, box, box, M3_PROXY_STATIC | M3_PROXY_SURFACE,
                            HoldsPoint, &query);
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
    if (world->bodies.types[world->shapes.shapeBody[shape]] != (uint8_t)m3_staticBody ||
        !SweepsAgainst(cast->sw, shape))
    {
        return true;
    }
    m3CastResult hit = m3PathMeetsShape(world, shape, cast->from, cast->path, cast->margin);
    hit.hit = hit.hit && !InsideGround(cast->sw, &hit, cast->margin);
    bool first =
        hit.hit &&
        (!cast->best.hit || hit.fraction < cast->best.fraction ||
         (hit.fraction == cast->best.fraction && hit.shapeId.index1 < cast->best.shapeId.index1));
    if (first && !Vetoed(cast->sw, cast->sw->shape, shape))
    {
        cast->best = hit;
    }
    return true;
}

// How far a dynamic shape's middle is from its nearest side. A body's
// thinnest extent is measured from the body's center, which need not lie
// in the shape at all.
static float ShapeThickness(const m3World* world, int32_t shape)
{
    if (world->shapes.shapeType[shape] != (uint8_t)m3_hullShape)
    {
        return world->shapes.shapeGeom[shape].s;
    }
    const m3HullData* hull = &world->hulls.hullData[world->shapes.shapeHullIndex[shape]];
    float thickness = FLT_MAX;
    for (int32_t f = 0; f < hull->faceCount; ++f)
    {
        thickness =
            m3MinF(thickness, hull->faceOffsets[f] - m3Dot3(hull->faceNormals[f], hull->unitCom));
    }
    return m3MaxF(thickness, 0.0f);
}

// The middle of a dynamic shape on a body at p and q.
static m3Pos3 ShapeMiddle(const m3World* world, int32_t shape, m3Pos3 p, m3Quat q)
{
    const m3ShapeGeom* g = &world->shapes.shapeGeom[shape];
    uint8_t type = world->shapes.shapeType[shape];
    m3Vec3 middle = g->v;
    if (type == (uint8_t)m3_hullShape)
    {
        middle = world->hulls.hullData[world->shapes.shapeHullIndex[shape]].unitCom;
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

// Moves a body by distance along the unit normal n and stops its velocity
// into it, along the axes it may move on. One locked against that stays.
static void PushAlong(m3World* world, int32_t body, m3Vec3 n, float distance)
{
    uint8_t locks = world->bodies.bodyLocks[body];
    m3Vec3 way = {(locks & 1u) != 0 ? 0.0f : n.x, (locks & 2u) != 0 ? 0.0f : n.y,
                  (locks & 4u) != 0 ? 0.0f : n.z};
    float share = (locks & 7u) != 0 ? m3Dot3(way, way) : 1.0f;
    if (share < 0.01f)
    {
        return;
    }
    m3Transform* xf = &world->bodies.transforms[body];
    xf->p.x += (double)(distance / share * way.x);
    xf->p.y += (double)(distance / share * way.y);
    xf->p.z += (double)(distance / share * way.z);
    m3Vec3* v = &world->bodies.linearVelocities[body];
    *v = m3Sub3(*v, m3MulSV3(m3MinF(m3Dot3(*v, n), 0.0f) / share, way));
}

// Casts one shape's middle from its place at the start to its place now.
// Where that meets a face, lifts the body until the middle is a gap in
// front of it and takes away the velocity into it. True when it lifted.
M3_NODISCARD static bool LiftMiddle(Sweeper* sw, int32_t shape, m3Pos3 start)
{
    float gap = 0.25f * ShapeThickness(sw->world, shape);
    m3World* world = sw->world;
    const m3Transform* xf = &world->bodies.transforms[sw->body];
    m3Pos3 a = ShapeMiddle(world, shape, start, sw->rot0[sw->body]);
    m3Pos3 b = ShapeMiddle(world, shape, xf->p, xf->q);
    sw->shape = shape;
    MiddleCast cast;
    memset(&cast, 0, sizeof(cast));
    cast.sw = sw;
    cast.from = a;
    cast.path = (m3Vec3){(float)(b.x - a.x), (float)(b.y - a.y), (float)(b.z - a.z)};
    cast.margin = 0.02f * gap;
    double pad = (double)cast.margin;
    double lo[3] = {fmin(a.x, b.x) - pad, fmin(a.y, b.y) - pad, fmin(a.z, b.z) - pad};
    double hi[3] = {fmax(a.x, b.x) + pad, fmax(a.y, b.y) + pad, fmax(a.z, b.z) + pad};
    m3TreeQueryMask(&world->broadphase.tree, lo, hi, M3_PROXY_STATIC | M3_PROXY_SURFACE,
                    MiddleCallback, &cast);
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
    PushAlong(world, sw->body, n, lift);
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
static void HoldInFront(Sweeper* sw)
{
    enum
    {
        ROUNDS = 4
    };
    m3World* world = sw->world;
    int32_t body = sw->body;
    m3Vec3 center = m3RotateVec3(sw->rot0[body], world->bodies.localCenters[body]);
    m3Pos3 com = sw->com0[body];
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
    world->bodies.transforms[body].q = sw->rot0[body];
}

// Marks the bodies with a solved contact in which one of their shapes lies
// deeper in a static one than half its own thickness. The middle of a shape
// that moved less than that can only have got past a face it was so deep
// in: any axis overlaps it by its thickness less how near its middle is to
// the face. A plane needs no help.
static void MarkDeepBodies(const m3World* world, const m3ContactPlan* solved, uint8_t* deep)
{
    memset(deep, 0, (size_t)world->bodies.bodyPool.maxIndex);
    for (int32_t i = 0; i < solved->count; ++i)
    {
        const m3ContactConstraint* contact = &solved->constraints[i];
        bool stillA = world->bodies.types[contact->bodyA] == (uint8_t)m3_staticBody;
        int32_t still = stillA ? contact->bodyA : contact->bodyB;
        int32_t body = stillA ? contact->bodyB : contact->bodyA;
        uint64_t key = world->contacts.pairKeys[contact->manifoldIndex];
        int32_t shapes[2] = {(int32_t)(key >> 32), (int32_t)(key & 0xFFFFFFFFu)};
        if (deep[body] != 0 || world->bodies.types[still] != (uint8_t)m3_staticBody ||
            world->shapes.shapeType[shapes[stillA ? 0 : 1]] == (uint8_t)m3_planeShape)
        {
            continue;
        }
        const m3Manifold* manifold = &world->contacts.manifolds[contact->manifoldIndex];
        float deepest = 0.0f;
        for (int32_t k = 0; k < manifold->pointCount; ++k)
        {
            deepest = m3MinF(deepest, manifold->points[k].separation);
        }
        deep[body] =
            deepest < 0.0f && deepest <= -0.5f * ShapeThickness(world, shapes[stillA ? 1 : 0]) ? 1
                                                                                               : 0;
    }
}

static Sweeper MakeSweeper(m3World* world, int32_t body, const m3Pos3* com0, const m3Quat* rot0,
                           const m3ContactPlan* solved)
{
    Sweeper sw;
    memset(&sw, 0, sizeof(sw));
    sw.solved = solved;
    sw.world = world;
    sw.com0 = com0;
    sw.rot0 = rot0;
    sw.body = body;
    sw.base = com0[body];
    sw.fraction = 1.0f;
    sw.sweep = RelativeSweep(world, body, com0, rot0, sw.base);
    return sw;
}

void m3SolveContinuousPhase(m3World* world, const m3Pos3* com0, const m3Quat* rot0,
                            const m3ContactPlan* solved, uint8_t* deep)
{
    MarkDeepBodies(world, solved, deep);
    for (int32_t i = 0; i < world->bodies.bodyPool.maxIndex; ++i)
    {
        if (world->bodies.bodyPool.alive[i] == 0 ||
            world->bodies.types[i] != (uint8_t)m3_dynamicBody)
        {
            continue;
        }
        Sweeper sw = MakeSweeper(world, i, com0, rot0, solved);
        bool fast = MovedFast(world, i, &sw.sweep);
        if (!fast && deep[i] == 0)
        {
            continue;
        }
        for (int32_t s = world->bodies.bodyShapeHead[i]; s != -1 && fast;
             s = world->shapes.shapeNext[s])
        {
            if (world->shapes.shapeSensor[s] == 0) // a fast sensor blocks nothing
            {
                SweepShape(&sw, s);
            }
        }
        if (sw.fraction < 1.0f)
        {
            m3Transform xf = m3GetSweepTransform(&sw.sweep, sw.fraction);
            world->bodies.transforms[i].q = xf.q;
            world->bodies.transforms[i].p.x = sw.base.x + xf.p.x;
            world->bodies.transforms[i].p.y = sw.base.y + xf.p.y;
            world->bodies.transforms[i].p.z = sw.base.z + xf.p.z;
        }
        HoldInFront(&sw);
        world->bodies.transforms[i].p = m3HoldPosition(world->bodies.transforms[i].p);
    }
}
