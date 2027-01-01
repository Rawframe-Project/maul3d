// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The query surface: multi-hit rays, point containment, sphere and box
// overlaps and contact readback. Shape casts live in shape_cast.c,
// convex proxy overlaps in query_proxy.c and the mover kit in mover.c.
// Pure observers: no query moves a bit of simulation state, and every
// result orders canonically (fraction then shape index, or plain
// ascending shape index), so twin worlds answer identically.

#include "query.h"

#include "body_state.h"
#include "distance.h"
#include "fpenv.h"
#include "further.h"
#include "manifold.h"
#include "misuse.h"
#include "ray_seam.h"
#include "raycast.h"
#include "shape_state.h"
#include "world_internal.h"

#include <float.h>
#include <string.h>

// ------------------------------------------------------------------
// Multi-hit ray: every shape's entry point, sorted.
// ------------------------------------------------------------------

typedef struct m3RayAllContext
{
    const m3World* world;
    m3Pos3 origin;
    m3Vec3 translation;
    m3HitList list;
    m3QueryFilter filter;
    m3RaySeams seams;
    int32_t stopCount; // the hulls that stop the ray at a seam, and where
    m3CastResult stops[M3_RAY_PASSES];
} m3RayAllContext;

// The single-shape ray test lives in raycast.c; queries reuse it
// through this internal hook.

void m3HitListAdd(m3HitList* list, const m3CastResult* hit)
{
    // Insertion sort by (fraction, shape index): capacities are
    // small and the order is the contract.
    list->total += 1;
    int32_t pos = list->count;
    while (pos > 0)
    {
        const m3CastHit* prev = &list->hits[pos - 1];
        int after = hit->fraction > prev->fraction ||
                    (hit->fraction == prev->fraction && hit->shapeId.index1 > prev->shapeId.index1);
        if (after)
        {
            break;
        }
        pos -= 1;
    }
    if (pos >= list->capacity)
    {
        return; // beyond capacity: the far end drops, deterministically
    }
    int32_t last = list->count < list->capacity ? list->count : list->capacity - 1;
    for (int32_t k = last; k > pos; --k)
    {
        list->hits[k] = list->hits[k - 1];
    }
    list->hits[pos] = (m3CastHit){hit->shapeId,  hit->point,    hit->normal,
                                  hit->fraction, hit->material, hit->element};
    if (list->count < list->capacity)
    {
        list->count += 1;
    }
}

// Adds where the ray meets a shape: at a seam, or else where it meets the shape alone.
static void RayAllAdd(m3RayAllContext* ctx, int32_t shape)
{
    for (int32_t k = 0; k < ctx->stopCount; ++k)
    {
        if (ctx->stops[k].shapeId.index1 == (uint32_t)shape + 1u)
        {
            m3HitListAdd(&ctx->list, &ctx->stops[k]);
            return;
        }
    }
    m3CastResult hit =
        m3RayTestOneShape(ctx->world, shape, ctx->origin, ctx->translation, &ctx->seams);
    if (hit.hit)
    {
        m3HitListAdd(&ctx->list, &hit);
    }
}

// Every hit counts, so the sweep always goes to the end of the ray.
static float RayAllCallback(int32_t shape, void* userContext)
{
    m3RayAllContext* ctx = (m3RayAllContext*)userContext;
    if (ctx->world->bodies.bodyEnabled[ctx->world->shapes.shapeBody[shape]] == 0)
    {
        return 1.0f; // disabled bodies vanish from queries
    }
    if (!m3FilterPass(ctx->filter.categoryBits, ctx->filter.maskBits,
                      ctx->world->shapes.shapeCategory[shape], ctx->world->shapes.shapeMask[shape]))
    {
        return 1.0f; // filtered out
    }
    RayAllAdd(ctx, shape);
    return 1.0f;
}

static void RayAllGather(m3RayAllContext* ctx)
{
    const m3World* world = ctx->world;
    ctx->list.count = 0;
    ctx->list.total = 0;
    ctx->seams.count = 0;
    const double from[3] = {ctx->origin.x, ctx->origin.y, ctx->origin.z};
    const double delta[3] = {(double)ctx->translation.x, (double)ctx->translation.y,
                             (double)ctx->translation.z};
    m3TreeSweep(&world->broadphase.tree, from, delta, m3SweepPad(delta, 0.0), 1.0f, RayAllCallback,
                ctx);
    for (int32_t k = 0; k < world->shapes.planeCount; ++k)
    {
        int32_t s = world->shapes.planeShapes[k];
        if (m3FilterPass(ctx->filter.categoryBits, ctx->filter.maskBits,
                         world->shapes.shapeCategory[s], world->shapes.shapeMask[s]))
        {
            RayAllAdd(ctx, s);
        }
    }
}

static M3_NOINLINE int32_t WorldCastRayAllWorker(const m3World* world, m3Pos3 origin,
                                                 m3Vec3 translation, m3QueryFilter filter,
                                                 m3CastHit* hitsOut, int32_t capacity)
{
    if (world == NULL || !m3ListOutputValid(hitsOut, capacity) || !m3FinitePos3(origin) ||
        !(m3Dot3(translation, translation) > 0.0f) ||
        !(translation.x >= -M3_CAST_LIMIT && translation.x <= M3_CAST_LIMIT) ||
        !(translation.y >= -M3_CAST_LIMIT && translation.y <= M3_CAST_LIMIT) ||
        !(translation.z >= -M3_CAST_LIMIT && translation.z <= M3_CAST_LIMIT))
    {
        return m3RefuseList(world, hitsOut, capacity, sizeof(*hitsOut));
    }
    m3RayAllContext ctx;
    ctx.world = world;
    ctx.origin = origin;
    ctx.translation = translation;
    ctx.list = (m3HitList){hitsOut, capacity, 0, 0};
    ctx.filter = filter;
    ctx.stopCount = 0;
    ctx.seams.slack = 0.0f;
    RayAllGather(&ctx);
    // Rare. It finds no fewer hits than before, so it writes over all of them.
    if (m3LooksAgain(&ctx.seams))
    {
        RayAllGather(&ctx);
        m3SeamStop stops[M3_RAY_PASSES];
        int32_t count = m3FindSeamStops(&ctx.seams, translation, stops);
        for (int32_t k = 0; k < count; ++k)
        {
            ctx.stops[k] = m3CastResultAt(world, stops[k].shape, origin, translation,
                                          stops[k].fraction, stops[k].normal);
        }
        ctx.stopCount = count;
        if (count > 0)
        {
            RayAllGather(&ctx);
        }
    }
    return ctx.list.total;
}

int32_t m3World_CastRayAll(const m3World* world, m3Pos3 origin, m3Vec3 translation,
                           m3QueryFilter filter, m3CastHit* hitsOut, int32_t capacity)
{
    uint64_t env = m3FloatEnvEnter();
    int32_t result = WorldCastRayAllWorker(world, origin, translation, filter, hitsOut, capacity);
    m3FloatEnvLeave(env);
    return result;
}

// ------------------------------------------------------------------
// Point containment and overlaps.
// ------------------------------------------------------------------

static int PointInVoxel(const m3World* world, int32_t shape, m3Pos3 point);

bool m3PointInShape(const m3World* world, int32_t shape, m3Pos3 point)
{
    m3Transform xfS7 = m3ShapeWorldTransform(world, shape);
    const m3Transform* xf = &xfS7;
    m3Vec3 local =
        m3InvRotateVec3(xf->q, (m3Vec3){(float)(point.x - xf->p.x), (float)(point.y - xf->p.y),
                                        (float)(point.z - xf->p.z)});
    uint8_t type = world->shapes.shapeType[shape];
    if (type == (uint8_t)m3_sphereShape)
    {
        m3Vec3 d = m3Sub3(local, world->shapes.shapeGeom[shape].v);
        float r = world->shapes.shapeGeom[shape].s;
        return m3Dot3(d, d) <= r * r;
    }
    if (type == (uint8_t)m3_capsuleShape)
    {
        m3Vec3 p1 = world->shapes.shapeGeom[shape].v;
        m3Vec3 axis = m3Sub3(world->shapes.shapeGeom[shape].v2, p1);
        float len2 = m3Dot3(axis, axis);
        float t = len2 > 0.0f ? m3Dot3(m3Sub3(local, p1), axis) / len2 : 0.0f;
        t = m3MaxF(0.0f, m3MinF(1.0f, t));
        m3Vec3 closest = m3Add3(p1, m3MulSV3(t, axis));
        m3Vec3 d = m3Sub3(local, closest);
        float r = world->shapes.shapeGeom[shape].s;
        return m3Dot3(d, d) <= r * r;
    }
    if (type == (uint8_t)m3_hullShape)
    {
        const m3HullData* hull = m3ShapeHull(world, shape);
        for (int32_t f = 0; f < hull->faceCount; ++f)
        {
            if (m3Dot3(hull->faceNormals[f], local) - hull->faceOffsets[f] > 0.0f)
            {
                return false;
            }
        }
        return true;
    }
    if (type == (uint8_t)m3_planeShape)
    {
        // Solid half space: at or below the surface.
        return m3Dot3(world->shapes.shapeGeom[shape].v, local) - world->shapes.shapeGeom[shape].s <=
               0.0f;
    }
    if (type == (uint8_t)m3_voxelChunkShape)
    {
        return PointInVoxel(world, shape, point) != 0;
    }
    return false; // meshes are open surfaces: no interior
}

// Solid voxels are CLOSED volumes: containment is a grid lookup.
static int PointInVoxel(const m3World* world, int32_t shape, m3Pos3 point)
{
    m3Transform xfS = m3ShapeWorldTransform(world, shape);
    const m3Transform* xf = &xfS;
    m3Vec3 local =
        m3InvRotateVec3(xf->q, (m3Vec3){(float)(point.x - xf->p.x), (float)(point.y - xf->p.y),
                                        (float)(point.z - xf->p.z)});
    int32_t slot = world->shapes.shapeVoxelIndex[shape];
    float cell = world->voxels.voxelData[slot].cellSize;
    int32_t x = m3CellFromF(local.x / cell, 2.0e9f);
    int32_t y = m3CellFromF(local.y / cell, 2.0e9f);
    int32_t z = m3CellFromF(local.z / cell, 2.0e9f);
    if (local.x < 0.0f || local.y < 0.0f || local.z < 0.0f || x >= M3_VOXEL_DIM ||
        y >= M3_VOXEL_DIM || z >= M3_VOXEL_DIM)
    {
        return 0;
    }
    return m3VoxelGet(&world->voxels.voxelData[slot], x, y, z) ? 1 : 0;
}

static M3_NOINLINE m3ShapeId WorldTestPointWorker(const m3World* world, m3Pos3 point,
                                                  m3QueryFilter filter)
{
    if (world == NULL || !m3FinitePos3(point))
    {
        m3Refuse(world, m3_errorInvalid);
        return m3_nullShapeId;
    }
    int32_t maxShape = world->shapes.shapePool.maxIndex;
    for (int32_t s = 0; s < maxShape; ++s)
    {
        // Disabled bodies vanish from queries.
        if (world->shapes.shapePool.alive[s] != 0 &&
            world->bodies.bodyEnabled[world->shapes.shapeBody[s]] != 0 &&
            m3FilterPass(filter.categoryBits, filter.maskBits, world->shapes.shapeCategory[s],
                         world->shapes.shapeMask[s]) &&
            m3PointInShape(world, s, point))
        {
            return (m3ShapeId){s + 1, world->shapes.shapePool.generations[s]};
        }
    }
    return m3_nullShapeId;
}

m3ShapeId m3World_TestPoint(const m3World* world, m3Pos3 point, m3QueryFilter filter)
{
    uint64_t env = m3FloatEnvEnter();
    m3ShapeId result = WorldTestPointWorker(world, point, filter);
    m3FloatEnvLeave(env);
    return result;
}

// Keeps the `capacity` lowest shape slots offered, ascending, in the
// caller's result array: a bounded max-heap on the slot while
// collecting, sorted in place at the end. No cap beyond the caller's
// capacity, and the kept set does not depend on tree visit order.

static void SelectionSiftDown(m3ShapeId* heap, int32_t size, int32_t i)
{
    for (;;)
    {
        int32_t largest = i;
        int32_t left = 2 * i + 1;
        int32_t right = left + 1;
        if (left < size && heap[left].index1 > heap[largest].index1)
        {
            largest = left;
        }
        if (right < size && heap[right].index1 > heap[largest].index1)
        {
            largest = right;
        }
        if (largest == i)
        {
            return;
        }
        m3ShapeId swap = heap[i];
        heap[i] = heap[largest];
        heap[largest] = swap;
        i = largest;
    }
}

void m3SelectionOffer(m3ShapeSelection* sel, const m3World* world, int32_t shape)
{
    m3ShapeId id = {shape + 1, world->shapes.shapePool.generations[shape]};
    sel->total += 1;
    if (sel->size < sel->capacity)
    {
        int32_t i = sel->size++;
        sel->ids[i] = id;
        while (i > 0 && sel->ids[(i - 1) / 2].index1 < sel->ids[i].index1)
        {
            m3ShapeId swap = sel->ids[i];
            sel->ids[i] = sel->ids[(i - 1) / 2];
            sel->ids[(i - 1) / 2] = swap;
            i = (i - 1) / 2;
        }
    }
    else if (sel->capacity > 0 && id.index1 < sel->ids[0].index1)
    {
        sel->ids[0] = id;
        SelectionSiftDown(sel->ids, sel->size, 0);
    }
}

// Sorts the kept ids ascending and returns how many were offered.
int32_t m3SelectionFinish(m3ShapeSelection* sel)
{
    for (int32_t end = sel->size - 1; end > 0; --end)
    {
        m3ShapeId swap = sel->ids[0];
        sel->ids[0] = sel->ids[end];
        sel->ids[end] = swap;
        SelectionSiftDown(sel->ids, end, 0);
    }
    return sel->total;
}

typedef struct m3OverlapContext
{
    const m3World* world;
    m3Pos3 center;
    float radius; // < 0 = pure AABB gather
    double lo[3];
    double hi[3];
    m3ShapeSelection selection;
    m3QueryFilter filter;
} m3OverlapContext;

// A sphere against triangles in the surface's frame: whether any comes
// within its radius.
typedef struct SphereReach
{
    m3Vec3 center;
    float radius;
    bool reached;
} SphereReach;

// Tries one triangle; false once one is reached, which ends the visit.
M3_NODISCARD static bool SphereMissesTriangle(const m3Vec3 tri[3], void* context)
{
    SphereReach* reach = (SphereReach*)context;
    m3DistanceInput input;
    memset(&input, 0, sizeof(input));
    input.proxyA = (m3DistanceProxy){tri, 3, 0.0f};
    input.proxyB = (m3DistanceProxy){&reach->center, 1, 0.0f};
    input.q = m3MakeIdentityQuat();
    reach->reached = m3ShapeDistance(&input).distance <= reach->radius;
    return !reach->reached;
}

static int SphereReachesShape(const m3World* world, int32_t shape, m3Pos3 center, float radius)
{
    uint8_t type = world->shapes.shapeType[shape];
    if (type == (uint8_t)m3_planeShape)
    {
        m3Transform xfS3 = m3ShapeWorldTransform(world, shape);
        const m3Transform* xf = &xfS3;
        m3Vec3 local = m3InvRotateVec3(xf->q, (m3Vec3){(float)(center.x - xf->p.x),
                                                       (float)(center.y - xf->p.y),
                                                       (float)(center.z - xf->p.z)});
        float d =
            m3Dot3(world->shapes.shapeGeom[shape].v, local) - world->shapes.shapeGeom[shape].s;
        return d <= radius;
    }
    if (type == (uint8_t)m3_voxelChunkShape)
    {
        // Reach against the merged boxes: exact clamp per candidate
        // (boxes are axis-aligned in the chunk frame).
        m3Transform xfS4 = m3ShapeWorldTransform(world, shape);
        const m3Transform* xf = &xfS4;
        m3Vec3 local = m3InvRotateVec3(xf->q, (m3Vec3){(float)(center.x - xf->p.x),
                                                       (float)(center.y - xf->p.y),
                                                       (float)(center.z - xf->p.z)});
        int32_t slot = world->shapes.shapeVoxelIndex[shape];
        const m3VoxelSurface* surface = &world->voxels.voxelSurface[slot];
        float cell = world->voxels.voxelData[slot].cellSize;
        m3MeshBvhHits gather;
        m3Vec3 blo = {local.x - radius, local.y - radius, local.z - radius};
        m3Vec3 bhi = {local.x + radius, local.y + radius, local.z + radius};
        m3MeshBvhGather(&surface->bvh, blo, bhi, &gather);
        for (int32_t g = m3MeshBvhFirstHit(&gather); g >= 0; g = m3MeshBvhNextHit(&gather, g))
        {
            m3Vec3 lo;
            m3Vec3 hi;
            m3VoxelBoxBounds(surface, cell, g, &lo, &hi);
            m3Vec3 closest = {m3ClampF(local.x, lo.x, hi.x), m3ClampF(local.y, lo.y, hi.y),
                              m3ClampF(local.z, lo.z, hi.z)};
            m3Vec3 d = m3Sub3(local, closest);
            if (m3Dot3(d, d) <= radius * radius)
            {
                return 1;
            }
        }
        return 0;
    }
    if (type == (uint8_t)m3_heightFieldShape)
    {
        // Distance to any terrain triangle within reach.
        m3Transform xfS6 = m3ShapeWorldTransform(world, shape);
        const m3Transform* xfH = &xfS6;
        m3Vec3 localH = m3InvRotateVec3(xfH->q, (m3Vec3){(float)(center.x - xfH->p.x),
                                                         (float)(center.y - xfH->p.y),
                                                         (float)(center.z - xfH->p.z)});
        SphereReach reach = {localH, radius, false};
        m3HeightFieldVisit(&world->heightFields.hfData[world->shapes.shapeHfIndex[shape]],
                           (m3Vec3){localH.x - radius, localH.y - radius, localH.z - radius},
                           (m3Vec3){localH.x + radius, localH.y + radius, localH.z + radius},
                           SphereMissesTriangle, &reach);
        return reach.reached;
    }
    if (type == (uint8_t)m3_meshShape)
    {
        // Distance to any triangle within reach.
        m3Transform xfS5 = m3ShapeWorldTransform(world, shape);
        const m3Transform* xf = &xfS5;
        m3Vec3 local = m3InvRotateVec3(xf->q, (m3Vec3){(float)(center.x - xf->p.x),
                                                       (float)(center.y - xf->p.y),
                                                       (float)(center.z - xf->p.z)});
        const m3MeshData* mesh = &world->meshes.meshData[world->shapes.shapeMeshIndex[shape]];
        m3MeshBvhHits gather;
        m3Vec3 blo = {local.x - radius, local.y - radius, local.z - radius};
        m3Vec3 bhi = {local.x + radius, local.y + radius, local.z + radius};
        const m3MeshBvh* bvh = &world->meshes.meshBvh[world->shapes.shapeMeshIndex[shape]];
        m3MeshBvhGather(bvh, blo, bhi, &gather);
        SphereReach reach = {local, radius, false};
        for (int32_t t = m3MeshBvhFirstHit(&gather); t >= 0; t = m3MeshBvhNextHit(&gather, t))
        {
            m3Vec3 tri[3] = {mesh->vertices[mesh->indices[3 * t + 0]],
                             mesh->vertices[mesh->indices[3 * t + 1]],
                             mesh->vertices[mesh->indices[3 * t + 2]]};
            if (!SphereMissesTriangle(tri, &reach))
            {
                return 1;
            }
        }
        return 0;
    }
    // Convex families: GJK distance between the sphere point and the
    // shape core, radii applied analytically.
    m3Vec3 scratch[2];
    m3DistanceProxy proxy = m3MakeShapeProxy(world, shape, scratch);
    m3Transform xfS8 = m3ShapeWorldTransform(world, shape);
    const m3Transform* xf = &xfS8;
    m3Vec3 local =
        m3InvRotateVec3(xf->q, (m3Vec3){(float)(center.x - xf->p.x), (float)(center.y - xf->p.y),
                                        (float)(center.z - xf->p.z)});
    m3Vec3 point = local;
    m3DistanceInput input;
    memset(&input, 0, sizeof(input));
    input.proxyA = proxy;
    input.proxyB.points = &point;
    input.proxyB.count = 1;
    input.proxyB.radius = 0.0f;
    input.q = m3MakeIdentityQuat();
    input.p = (m3Vec3){0.0f, 0.0f, 0.0f};
    input.useRadii = false;
    m3DistanceOutput out = m3ShapeDistance(&input);
    return out.distance - proxy.radius <= radius;
}

M3_NODISCARD static bool OverlapCallback(int32_t shape, void* userContext)
{
    {
        m3OverlapContext* fctx = (m3OverlapContext*)userContext;
        if (fctx->world->bodies.bodyEnabled[fctx->world->shapes.shapeBody[shape]] == 0)
        {
            return true; // disabled bodies vanish from queries
        }
        if (!m3FilterPass(fctx->filter.categoryBits, fctx->filter.maskBits,
                          fctx->world->shapes.shapeCategory[shape],
                          fctx->world->shapes.shapeMask[shape]))
        {
            return true; // filtered out
        }
    }
    m3OverlapContext* ctx = (m3OverlapContext*)userContext;
    if (ctx->radius >= 0.0f && !SphereReachesShape(ctx->world, shape, ctx->center, ctx->radius))
    {
        return true;
    }
    m3SelectionOffer(&ctx->selection, ctx->world, shape);
    return true;
}

static int32_t OverlapGather(const m3World* world, m3OverlapContext* ctx, m3ShapeId* idsOut,
                             int32_t capacity)
{
    ctx->selection = (m3ShapeSelection){idsOut, capacity, 0, 0};
    m3TreeQuery(&world->broadphase.tree, ctx->lo, ctx->hi, OverlapCallback, ctx);
    for (int32_t k = 0; k < world->shapes.planeCount; ++k)
    {
        int32_t s = world->shapes.planeShapes[k];
        if (world->bodies.bodyEnabled[world->shapes.shapeBody[s]] != 0 &&
            m3FilterPass(ctx->filter.categoryBits, ctx->filter.maskBits,
                         world->shapes.shapeCategory[s], world->shapes.shapeMask[s]))
        {
            int include;
            if (ctx->radius >= 0.0f)
            {
                include = SphereReachesShape(world, s, ctx->center, ctx->radius);
            }
            else
            {
                // Half space versus box: the box reaches the plane
                // iff its most-negative corner along the normal does.
                m3Transform xfS6 = m3ShapeWorldTransform(world, s);
                const m3Transform* xf = &xfS6;
                m3Vec3 n = m3RotateVec3(xf->q, world->shapes.shapeGeom[s].v); // world normal
                double off = (double)world->shapes.shapeGeom[s].s + (double)n.x * xf->p.x +
                             (double)n.y * xf->p.y + (double)n.z * xf->p.z;
                double minProj = (n.x >= 0.0f ? ctx->lo[0] : ctx->hi[0]) * (double)n.x +
                                 (n.y >= 0.0f ? ctx->lo[1] : ctx->hi[1]) * (double)n.y +
                                 (n.z >= 0.0f ? ctx->lo[2] : ctx->hi[2]) * (double)n.z;
                include = minProj <= off;
            }
            if (include)
            {
                m3SelectionOffer(&ctx->selection, world, s);
            }
        }
    }
    return m3SelectionFinish(&ctx->selection);
}

static M3_NOINLINE int32_t WorldOverlapAabbWorker(const m3World* world, m3WorldAabb box,
                                                  m3QueryFilter filter, m3ShapeId* idsOut,
                                                  int32_t capacity)
{
    m3Pos3 lo = box.lowerBound;
    m3Pos3 hi = box.upperBound;
    if (world == NULL || !m3ListOutputValid(idsOut, capacity) || !m3FinitePos3(lo) ||
        !m3FinitePos3(hi) || hi.x < lo.x || hi.y < lo.y || hi.z < lo.z)
    {
        return m3RefuseList(world, idsOut, capacity, sizeof(*idsOut));
    }
    m3OverlapContext ctx;
    memset(&ctx, 0, sizeof(ctx));
    ctx.filter = filter; // after the memset: a zeroed filter filters everything
    ctx.world = world;
    ctx.radius = -1.0f;
    ctx.lo[0] = lo.x;
    ctx.lo[1] = lo.y;
    ctx.lo[2] = lo.z;
    ctx.hi[0] = hi.x;
    ctx.hi[1] = hi.y;
    ctx.hi[2] = hi.z;
    return OverlapGather(world, &ctx, idsOut, capacity);
}

int32_t m3World_OverlapAabb(const m3World* world, m3WorldAabb box, m3QueryFilter filter,
                            m3ShapeId* idsOut, int32_t capacity)
{
    uint64_t env = m3FloatEnvEnter();
    int32_t result = WorldOverlapAabbWorker(world, box, filter, idsOut, capacity);
    m3FloatEnvLeave(env);
    return result;
}

static M3_NOINLINE int32_t WorldOverlapSphereWorker(const m3World* world, m3Pos3 center,
                                                    float radius, m3QueryFilter filter,
                                                    m3ShapeId* idsOut, int32_t capacity)
{
    if (world == NULL || !m3ListOutputValid(idsOut, capacity) || !m3FiniteF(radius) ||
        !(radius > 0.0f) || !m3FinitePos3(center))
    {
        return m3RefuseList(world, idsOut, capacity, sizeof(*idsOut));
    }
    m3OverlapContext ctx;
    memset(&ctx, 0, sizeof(ctx));
    ctx.filter = filter; // after the memset: a zeroed filter filters everything
    ctx.world = world;
    ctx.center = center;
    ctx.radius = radius;
    ctx.lo[0] = center.x - (double)radius;
    ctx.lo[1] = center.y - (double)radius;
    ctx.lo[2] = center.z - (double)radius;
    ctx.hi[0] = center.x + (double)radius;
    ctx.hi[1] = center.y + (double)radius;
    ctx.hi[2] = center.z + (double)radius;
    return OverlapGather(world, &ctx, idsOut, capacity);
}

int32_t m3World_OverlapSphere(const m3World* world, m3Pos3 center, float radius,
                              m3QueryFilter filter, m3ShapeId* idsOut, int32_t capacity)
{
    uint64_t env = m3FloatEnvEnter();
    int32_t result = WorldOverlapSphereWorker(world, center, radius, filter, idsOut, capacity);
    m3FloatEnvLeave(env);
    return result;
}

// --- Contact readback ------------------------------------------------

static float PushOf(const m3Manifold* manifold)
{
    float push = 0.0f;
    for (int32_t k = 0; k < manifold->pointCount; ++k)
    {
        push += manifold->points[k].normalImpulse;
    }
    return push;
}

// Of a pair's manifolds the one that pushed most, its own on ties.
static int32_t StrongestOf(const m3World* world, int32_t pair)
{
    const m3Contacts* contacts = &world->contacts;
    uint64_t key = contacts->pairKeys[pair];
    int32_t strongest = pair;
    float most = PushOf(&contacts->manifolds[pair]);
    for (int32_t k = m3FirstFurther(contacts, key);
         k < contacts->furtherCount && contacts->furtherKeys[k] == key; ++k)
    {
        float push = PushOf(&contacts->furtherManifolds[k]);
        if (push > most)
        {
            most = push;
            strongest = contacts->pairCount + k;
        }
    }
    return strongest;
}

static void FillContactData(const m3World* world, int32_t contact, m3ContactData* out)
{
    const m3Manifold* manifold = m3ContactManifold(world, contact);
    uint64_t key = m3ContactKey(world, contact);
    int32_t shapeA = (int32_t)(key >> 32);
    int32_t shapeB = (int32_t)(key & 0xFFFFFFFFu);
    out->shapeIdA = (m3ShapeId){shapeA + 1, world->shapes.shapePool.generations[shapeA]};
    out->shapeIdB = (m3ShapeId){shapeB + 1, world->shapes.shapePool.generations[shapeB]};
    out->normal = manifold->normal;
    int32_t count = manifold->pointCount;
    out->pointCount = count;
    int32_t bodyA = world->shapes.shapeBody[shapeA];
    m3Vec3 rcA = m3RotateVec3(world->bodies.transforms[bodyA].q, world->bodies.localCenters[bodyA]);
    for (int32_t k = 0; k < count; ++k)
    {
        const m3ManifoldPoint* point = &manifold->points[k];
        // Anchors are measured from body A's center in world axes:
        // COM plus anchor is the world contact point at read time.
        out->points[k] =
            (m3Pos3){world->bodies.transforms[bodyA].p.x + (double)(rcA.x + point->anchorA.x),
                     world->bodies.transforms[bodyA].p.y + (double)(rcA.y + point->anchorA.y),
                     world->bodies.transforms[bodyA].p.z + (double)(rcA.z + point->anchorA.z)};
        out->separations[k] = point->separation;
        out->normalImpulses[k] = point->normalImpulse;
    }
    for (int32_t k = count; k < 4; ++k)
    {
        out->points[k] = (m3Pos3){0.0, 0.0, 0.0};
        out->separations[k] = 0.0f;
        out->normalImpulses[k] = 0.0f;
    }
}

// A list being filled, which counts on past its end.
typedef struct ContactList
{
    m3ContactData* out;
    int32_t capacity;
    int32_t total;
} ContactList;

static void AddContact(const m3World* world, ContactList* list, int32_t contact)
{
    if (list->total < list->capacity)
    {
        FillContactData(world, contact, &list->out[list->total]);
    }
    list->total += 1;
}

// Adds a touching pair: its strongest manifold, or all of them.
static void AddPair(const m3World* world, ContactList* list, int32_t pair, bool everyWay)
{
    const m3Contacts* contacts = &world->contacts;
    if (!everyWay)
    {
        AddContact(world, list, StrongestOf(world, pair));
        return;
    }
    AddContact(world, list, pair);
    uint64_t key = contacts->pairKeys[pair];
    for (int32_t k = m3FirstFurther(contacts, key);
         k < contacts->furtherCount && contacts->furtherKeys[k] == key; ++k)
    {
        AddContact(world, list, contacts->pairCount + k);
    }
}

static M3_NOINLINE int32_t WorldGetContactDataWorker(const m3World* world, m3ContactData* dataOut,
                                                     int32_t capacity)
{
    if (world == NULL || !m3ListOutputValid(dataOut, capacity))
    {
        return m3RefuseList(world, dataOut, capacity, sizeof(*dataOut));
    }
    const uint8_t* sensor = world->shapes.shapeSensor;
    ContactList list = {dataOut, capacity, 0};
    for (int32_t i = 0; i < world->contacts.pairCount; ++i)
    {
        uint64_t key = world->contacts.pairKeys[i];
        if (world->contacts.manifolds[i].pointCount == 0 || sensor[(int32_t)(key >> 32)] != 0 ||
            sensor[(int32_t)(key & 0xFFFFFFFFu)] != 0)
        {
            continue;
        }
        AddPair(world, &list, i, false);
    }
    return list.total;
}

int32_t m3World_GetContactData(const m3World* world, m3ContactData* dataOut, int32_t capacity)
{
    uint64_t env = m3FloatEnvEnter();
    int32_t result = WorldGetContactDataWorker(world, dataOut, capacity);
    m3FloatEnvLeave(env);
    return result;
}

static M3_NOINLINE int32_t ShapeContactsWorker(const m3World* world, m3ShapeId shape,
                                               m3ContactData* dataOut, int32_t capacity,
                                               bool everyWay)
{
    if (world == NULL || !m3ListOutputValid(dataOut, capacity))
    {
        return m3RefuseList(world, dataOut, capacity, sizeof(*dataOut));
    }
    int32_t slot = m3ShapeSlot(world, shape);
    if (slot < 0)
    {
        return m3RefuseList(world, dataOut, capacity, sizeof(*dataOut));
    }
    ContactList list = {dataOut, capacity, 0};
    for (int32_t i = 0; i < world->contacts.pairCount; ++i)
    {
        uint64_t key = world->contacts.pairKeys[i];
        int32_t shapeA = (int32_t)(key >> 32);
        int32_t shapeB = (int32_t)(key & 0xFFFFFFFFu);
        if ((shapeA == slot || shapeB == slot) && world->contacts.manifolds[i].pointCount > 0)
        {
            AddPair(world, &list, i, everyWay);
        }
    }
    return list.total;
}

int32_t m3Shape_GetContactData(const m3World* world, m3ShapeId shape, m3ContactData* dataOut,
                               int32_t capacity)
{
    uint64_t env = m3FloatEnvEnter();
    int32_t result = ShapeContactsWorker(world, shape, dataOut, capacity, false);
    m3FloatEnvLeave(env);
    return result;
}

int32_t m3Shape_GetContactManifolds(const m3World* world, m3ShapeId shape, m3ContactData* dataOut,
                                    int32_t capacity)
{
    uint64_t env = m3FloatEnvEnter();
    int32_t result = ShapeContactsWorker(world, shape, dataOut, capacity, true);
    m3FloatEnvLeave(env);
    return result;
}

static M3_NOINLINE int32_t BodyContactsWorker(const m3World* world, m3BodyId body,
                                              m3ContactData* dataOut, int32_t capacity,
                                              bool everyWay)
{
    if (world == NULL || !m3ListOutputValid(dataOut, capacity))
    {
        return m3RefuseList(world, dataOut, capacity, sizeof(*dataOut));
    }
    int32_t bodyIndex = m3BodySlot(world, body);
    if (bodyIndex < 0)
    {
        return m3RefuseList(world, dataOut, capacity, sizeof(*dataOut));
    }
    ContactList list = {dataOut, capacity, 0};
    for (int32_t i = 0; i < world->contacts.pairCount; ++i)
    {
        uint64_t key = world->contacts.pairKeys[i];
        int32_t shapeA = (int32_t)(key >> 32);
        int32_t shapeB = (int32_t)(key & 0xFFFFFFFFu);
        if ((world->shapes.shapeBody[shapeA] == bodyIndex ||
             world->shapes.shapeBody[shapeB] == bodyIndex) &&
            world->contacts.manifolds[i].pointCount > 0)
        {
            AddPair(world, &list, i, everyWay);
        }
    }
    return list.total;
}

int32_t m3Body_GetContactData(const m3World* world, m3BodyId body, m3ContactData* dataOut,
                              int32_t capacity)
{
    uint64_t env = m3FloatEnvEnter();
    int32_t result = BodyContactsWorker(world, body, dataOut, capacity, false);
    m3FloatEnvLeave(env);
    return result;
}

int32_t m3Body_GetContactManifolds(const m3World* world, m3BodyId body, m3ContactData* dataOut,
                                   int32_t capacity)
{
    uint64_t env = m3FloatEnvEnter();
    int32_t result = BodyContactsWorker(world, body, dataOut, capacity, true);
    m3FloatEnvLeave(env);
    return result;
}
