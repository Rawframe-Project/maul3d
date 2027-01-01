// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The mover kit: casting a character capsule, gathering its collision
// planes and solving a translation against them.

#include "mover.h"

#include "distance.h"
#include "fpenv.h"
#include "manifold.h"
#include "misuse.h"
#include "query.h"
#include "shape_state.h"
#include "world_internal.h"

#include <float.h>
#include <string.h>

// --- The mover toolkit -----------------------------------------------
//
// Pure queries plus a pure solver: nothing here journals, mutates,
// or hashes. Hosts compose them into their own movers; the engine
// keeps its kinematic controller as the built-in path.

M3_NODISCARD static M3_NOINLINE bool WorldCastMoverWorker(const m3World* world, m3Pos3 center,
                                                          float halfHeight, float radius,
                                                          m3Vec3 translation, m3CastHit* hitOut)
{
    if (hitOut == NULL)
    {
        m3Refuse(world, m3_errorInvalid);
        return false;
    }
    m3ClearCastHit(hitOut);
    if (world == NULL || !m3FinitePos3(center) || !m3FiniteF(halfHeight) || halfHeight < 0.0f ||
        !m3FiniteF(radius) || !(radius > 0.0f) || !m3FiniteV3(translation))
    {
        m3Refuse(world, m3_errorInvalid);
        return false;
    }
    m3Vec3 points[2] = {{0.0f, halfHeight, 0.0f}, {0.0f, -halfHeight, 0.0f}};
    return m3TakeCastHit(m3CastConvexClosestEx(world, center, points, 2, radius, translation, -1),
                         hitOut);
}

bool m3World_CastMover(const m3World* world, m3Pos3 center, float halfHeight, float radius,
                       m3Vec3 translation, m3CastHit* hitOut)
{
    uint64_t env = m3FloatEnvEnter();
    bool result = WorldCastMoverWorker(world, center, halfHeight, radius, translation, hitOut);
    m3FloatEnvLeave(env);
    return result;
}

typedef struct m3MoverCollideCtx
{
    const m3World* world;
    m3Pos3 center;
    float halfHeight;
    float radius;
    float skin;
    m3MoverPlane* planes; // bounded max-heap on the shape slot while collecting
    int32_t capacity;
    int32_t count; // kept, at most capacity
    int32_t total; // every plane offered
} m3MoverCollideCtx;

static void MoverPlaneSiftDown(m3MoverPlane* heap, int32_t size, int32_t i)
{
    for (;;)
    {
        int32_t largest = i;
        int32_t left = 2 * i + 1;
        int32_t right = left + 1;
        if (left < size && heap[left].shapeId.index1 > heap[largest].shapeId.index1)
        {
            largest = left;
        }
        if (right < size && heap[right].shapeId.index1 > heap[largest].shapeId.index1)
        {
            largest = right;
        }
        if (largest == i)
        {
            return;
        }
        m3MoverPlane swap = heap[i];
        heap[i] = heap[largest];
        heap[largest] = swap;
        i = largest;
    }
}

// Keeps the planes of the `capacity` lowest shape slots offered.
static void MoverOfferPlane(m3MoverCollideCtx* ctx, m3MoverPlane plane)
{
    ctx->total += 1;
    if (ctx->count < ctx->capacity)
    {
        int32_t i = ctx->count++;
        ctx->planes[i] = plane;
        while (i > 0 && ctx->planes[(i - 1) / 2].shapeId.index1 < ctx->planes[i].shapeId.index1)
        {
            m3MoverPlane swap = ctx->planes[i];
            ctx->planes[i] = ctx->planes[(i - 1) / 2];
            ctx->planes[(i - 1) / 2] = swap;
            i = (i - 1) / 2;
        }
    }
    else if (ctx->capacity > 0 && plane.shapeId.index1 < ctx->planes[0].shapeId.index1)
    {
        ctx->planes[0] = plane;
        MoverPlaneSiftDown(ctx->planes, ctx->count, 0);
    }
}

// The distance from the mover's segment, caps in the shape's frame, to
// one convex piece of a shape.
static m3DistanceOutput PieceDistance(m3DistanceProxy piece, const m3Vec3 caps[2])
{
    m3DistanceInput input;
    memset(&input, 0, sizeof(input));
    input.proxyA = piece;
    input.proxyB.points = caps;
    input.proxyB.count = 2;
    input.proxyB.radius = 0.0f;
    input.q = m3MakeIdentityQuat();
    input.p = (m3Vec3){0.0f, 0.0f, 0.0f};
    input.useRadii = false;
    return m3ShapeDistance(&input);
}

// The nearest of a static surface's pieces within reach of the segment:
// its triangles or a voxel chunk's boxes, tried in the surface's own
// order, the first nearest kept.
typedef struct NearestCtx
{
    const m3Vec3* caps;
    m3DistanceOutput best;
    bool found;
} NearestCtx;

// How far lo..hi lies from the stretch between a and b, on one axis.
static float GapAlong(float lo, float hi, float a, float b)
{
    return m3MaxF(0.0f, m3MaxF(lo - m3MaxF(a, b), m3MinF(a, b) - hi));
}

// Whether a piece is surely no nearer than the best so far, by the boxes around it and the
// segment. The slack is far more than the search for a distance is off by.
M3_NODISCARD static bool LiesFurther(const NearestCtx* near, const m3DistanceProxy* piece)
{
    m3Vec3 lo = piece->points[0];
    m3Vec3 hi = lo;
    for (int32_t i = 1; i < piece->count; ++i)
    {
        m3Vec3 p = piece->points[i];
        lo = (m3Vec3){m3MinF(lo.x, p.x), m3MinF(lo.y, p.y), m3MinF(lo.z, p.z)};
        hi = (m3Vec3){m3MaxF(hi.x, p.x), m3MaxF(hi.y, p.y), m3MaxF(hi.z, p.z)};
    }
    m3Vec3 a = near->caps[0];
    m3Vec3 b = near->caps[1];
    m3Vec3 gap = {GapAlong(lo.x, hi.x, a.x, b.x), GapAlong(lo.y, hi.y, a.y, b.y),
                  GapAlong(lo.z, hi.z, a.z, b.z)};
    float wide = m3MaxF(m3MaxF(m3MaxF(-lo.x, hi.x), m3MaxF(-lo.y, hi.y)), m3MaxF(-lo.z, hi.z));
    float best = near->best.distance;
    float reach = best + 1.0e-3f * m3MaxF(best, wide);
    return best == 0.0f || m3Dot3(gap, gap) > reach * reach;
}

static void OfferPiece(NearestCtx* near, m3DistanceProxy piece)
{
    if (near->found && LiesFurther(near, &piece))
    {
        return;
    }
    m3DistanceOutput out = PieceDistance(piece, near->caps);
    if (!near->found || out.distance < near->best.distance)
    {
        near->best = out;
        near->found = true;
    }
}

M3_NODISCARD static bool OfferTriangle(const m3Vec3 tri[3], void* context)
{
    NearestCtx* near = (NearestCtx*)context;
    m3Vec3 tv[3] = {tri[0], tri[1], tri[2]};
    OfferPiece(near, (m3DistanceProxy){tv, 3, 0.0f});
    return true;
}

static void NearestOfSurface(const m3World* world, int32_t shape, m3Vec3 lo, m3Vec3 hi,
                             NearestCtx* near)
{
    uint8_t type = world->shapes.shapeType[shape];
    if (type == (uint8_t)m3_heightFieldShape)
    {
        m3HeightFieldVisit(&world->heightFields.hfData[world->shapes.shapeHfIndex[shape]], lo, hi,
                           OfferTriangle, near);
        return;
    }
    m3MeshBvhHits gather;
    if (type == (uint8_t)m3_meshShape)
    {
        int32_t index = world->shapes.shapeMeshIndex[shape];
        const m3MeshData* mesh = &world->meshes.meshData[index];
        m3MeshBvhGather(&world->meshes.meshBvh[index], lo, hi, &gather);
        for (int32_t t = m3MeshBvhFirstHit(&gather); t >= 0; t = m3MeshBvhNextHit(&gather, t))
        {
            m3Vec3 tv[3] = {mesh->vertices[mesh->indices[3 * t + 0]],
                            mesh->vertices[mesh->indices[3 * t + 1]],
                            mesh->vertices[mesh->indices[3 * t + 2]]};
            if (m3TriangleTouchesBox(tv, lo, hi))
            {
                (void)OfferTriangle(tv, near);
            }
        }
        return;
    }
    int32_t slot = world->shapes.shapeVoxelIndex[shape];
    const m3VoxelSurface* surface = &world->voxels.voxelSurface[slot];
    float cell = world->voxels.voxelData[slot].cellSize;
    m3MeshBvhGather(&surface->bvh, lo, hi, &gather);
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
        OfferPiece(near, (m3DistanceProxy){corners, 8, 0.0f});
    }
}

// The distance from the mover's segment to a shape, and the radius of
// the shape's core it was measured to. A mesh, a grid or a voxel chunk
// is measured to its nearest piece within reach; one with none in reach
// reads as out of reach.
static m3DistanceOutput NearestPiece(const m3World* world, int32_t shape, const m3Vec3 caps[2],
                                     float reach, float* coreRadiusOut)
{
    uint8_t type = world->shapes.shapeType[shape];
    *coreRadiusOut = 0.0f;
    if (type != (uint8_t)m3_meshShape && type != (uint8_t)m3_heightFieldShape &&
        type != (uint8_t)m3_voxelChunkShape)
    {
        m3Vec3 scratch[2];
        m3DistanceProxy proxy = m3MakeShapeProxy(world, shape, scratch);
        *coreRadiusOut = proxy.radius;
        return PieceDistance(proxy, caps);
    }
    m3Vec3 lo = {m3MinF(caps[0].x, caps[1].x) - reach, m3MinF(caps[0].y, caps[1].y) - reach,
                 m3MinF(caps[0].z, caps[1].z) - reach};
    m3Vec3 hi = {m3MaxF(caps[0].x, caps[1].x) + reach, m3MaxF(caps[0].y, caps[1].y) + reach,
                 m3MaxF(caps[0].z, caps[1].z) + reach};
    NearestCtx near;
    memset(&near, 0, sizeof(near));
    near.caps = caps;
    NearestOfSurface(world, shape, lo, hi, &near);
    if (!near.found)
    {
        near.best.distance = FLT_MAX;
    }
    return near.best;
}

// The plane of a shape that lies within skin of the mover; false for one
// further away. Sensors and disabled bodies are invisible.
M3_NODISCARD static bool PlaneOfShape(const m3World* world, int32_t shape, m3Pos3 center,
                                      float halfHeight, float radius, float skin,
                                      m3MoverPlane* plane)
{
    if (world->shapes.shapeSensor[shape] != 0 ||
        world->bodies.bodyEnabled[world->shapes.shapeBody[shape]] == 0)
    {
        return false;
    }
    float gap;
    if (world->shapes.shapeType[shape] == (uint8_t)m3_planeShape)
    {
        double off;
        m3Vec3 n = m3PlaneWorld(world, shape, &off);
        // Closest capsule feature to the half-space.
        float dCenter =
            (float)((double)n.x * center.x + (double)n.y * center.y + (double)n.z * center.z) -
            (float)off;
        gap = dCenter - halfHeight * (n.y > 0.0f ? n.y : -n.y) - radius;
        plane->normal = n;
    }
    else
    {
        m3Transform xfS = m3ShapeWorldTransform(world, shape);
        m3Vec3 local = m3InvRotateVec3(xfS.q, (m3Vec3){(float)(center.x - xfS.p.x),
                                                       (float)(center.y - xfS.p.y),
                                                       (float)(center.z - xfS.p.z)});
        m3Vec3 axis = m3InvRotateVec3(xfS.q, (m3Vec3){0.0f, 1.0f, 0.0f});
        m3Vec3 caps[2] = {m3Add3(local, m3MulSV3(halfHeight, axis)),
                          m3Sub3(local, m3MulSV3(halfHeight, axis))};
        float coreRadius = 0.0f;
        m3DistanceOutput out = NearestPiece(world, shape, caps, radius + skin, &coreRadius);
        gap = out.distance - coreRadius - radius;
        // Deep overlap: GJK gives no direction; push up (the deterministic
        // fallback a grounded mover wants).
        plane->normal =
            out.distance > 1.0e-6f ? m3RotateVec3(xfS.q, out.normal) : (m3Vec3){0.0f, 1.0f, 0.0f};
    }
    plane->separation = gap;
    plane->shapeId = (m3ShapeId){shape + 1, world->shapes.shapePool.generations[shape]};
    return gap <= skin;
}

M3_NODISCARD static bool MoverGatherCallback(int32_t shape, void* userContext)
{
    m3MoverCollideCtx* ctx = (m3MoverCollideCtx*)userContext;
    m3MoverPlane plane;
    if (PlaneOfShape(ctx->world, shape, ctx->center, ctx->halfHeight, ctx->radius, ctx->skin,
                     &plane))
    {
        MoverOfferPlane(ctx, plane);
    }
    return true;
}

typedef struct TightestCtx
{
    const m3World* world;
    const m3MoverProbe* probe;
    m3MoverPlane best;
    bool found;
} TightestCtx;

M3_NODISCARD static bool OfferTightest(int32_t shape, void* userContext)
{
    TightestCtx* ctx = (TightestCtx*)userContext;
    const m3World* world = ctx->world;
    const m3MoverProbe* probe = ctx->probe;
    int32_t body = world->shapes.shapeBody[shape];
    m3QueryFilter all = m3DefaultQueryFilter();
    m3MoverPlane plane;
    if (body == probe->ignoreBody ||
        !m3FilterPass(all.categoryBits, all.maskBits, world->shapes.shapeCategory[shape],
                      world->shapes.shapeMask[shape]) ||
        !PlaneOfShape(world, shape, probe->center, probe->halfHeight, probe->radius, probe->skin,
                      &plane))
    {
        return true;
    }
    bool pushable =
        world->bodies.types[body] == (uint8_t)m3_dynamicBody && plane.normal.y < probe->cosSlope;
    bool nearer = !ctx->found || plane.separation < ctx->best.separation ||
                  (plane.separation == ctx->best.separation &&
                   plane.shapeId.index1 < ctx->best.shapeId.index1);
    float facing = m3Dot3(plane.normal, probe->toward);
    bool met =
        m3Dot3(probe->toward, probe->toward) == 0.0f || facing < -0.1f * m3Length3(probe->toward);
    if ((!pushable || probe->dynamicWalls) && nearer && met)
    {
        ctx->best = plane;
        ctx->found = true;
    }
    return true;
}

bool m3TightestMoverPlane(const m3World* world, const m3MoverProbe* probe, m3MoverPlane* planeOut)
{
    TightestCtx ctx;
    memset(&ctx, 0, sizeof(ctx));
    ctx.world = world;
    ctx.probe = probe;
    double reach = (double)(probe->halfHeight + probe->radius + probe->skin);
    m3Pos3 c = probe->center;
    double lo[3] = {c.x - reach, c.y - reach, c.z - reach};
    double hi[3] = {c.x + reach, c.y + reach, c.z + reach};
    m3TreeQuery(&world->broadphase.tree, lo, hi, OfferTightest, &ctx);
    for (int32_t k = 0; k < world->shapes.planeCount; ++k)
    {
        (void)OfferTightest(world->shapes.planeShapes[k], &ctx);
    }
    *planeOut = ctx.best;
    return ctx.found;
}

static M3_NOINLINE int32_t WorldCollideMoverWorker(const m3World* world, m3Pos3 center,
                                                   float halfHeight, float radius, float skin,
                                                   m3MoverPlane* planesOut, int32_t capacity)
{
    if (world == NULL || !m3ListOutputValid(planesOut, capacity) || !m3FinitePos3(center) ||
        !m3FiniteF(halfHeight) || halfHeight < 0.0f || !m3FiniteF(radius) || !(radius > 0.0f) ||
        !m3FiniteF(skin) || skin < 0.0f)
    {
        return m3RefuseList(world, planesOut, capacity, sizeof(*planesOut));
    }
    m3MoverCollideCtx ctx;
    memset(&ctx, 0, sizeof(ctx));
    ctx.world = world;
    ctx.center = center;
    ctx.halfHeight = halfHeight;
    ctx.radius = radius;
    ctx.skin = skin;
    ctx.planes = planesOut;
    ctx.capacity = capacity;
    double reach = (double)(halfHeight + radius + skin);
    double lo[3] = {center.x - reach, center.y - reach, center.z - reach};
    double hi[3] = {center.x + reach, center.y + reach, center.z + reach};
    m3TreeQuery(&world->broadphase.tree, lo, hi, MoverGatherCallback, &ctx);
    // The infinite planes never enter the tree: test them directly.
    for (int32_t k = 0; k < world->shapes.planeCount; ++k)
    {
        (void)MoverGatherCallback(world->shapes.planeShapes[k], &ctx);
    }
    // Ascending shape order keeps the plane list canonical.
    for (int32_t end = ctx.count - 1; end > 0; --end)
    {
        m3MoverPlane swap = planesOut[0];
        planesOut[0] = planesOut[end];
        planesOut[end] = swap;
        MoverPlaneSiftDown(planesOut, end, 0);
    }
    return ctx.total;
}

int32_t m3World_CollideMover(const m3World* world, m3Pos3 center, float halfHeight, float radius,
                             float skin, m3MoverPlane* planesOut, int32_t capacity)
{
    uint64_t env = m3FloatEnvEnter();
    int32_t result =
        WorldCollideMoverWorker(world, center, halfHeight, radius, skin, planesOut, capacity);
    m3FloatEnvLeave(env);
    return result;
}

// The move is the translation d closest to the wish w that keeps every
// plane clear, n_i . d + s_i >= 0: a small strictly convex problem, so
// its optimum is unique. At the optimum d = w + sum lambda_j n_j over the
// planes it rests on, each with lambda_j >= 0 (a plane pushes, never
// pulls), and in 3D it rests on at most three. The candidate rest sets
// are tried smallest first, in plane order; the first that clears every
// plane with pushes that are not negative is the optimum. Planes that
// contradict each other leave no such point, and the candidate that
// overlaps least is taken instead.

// How far a move may stand inside a plane and still count as clear.
#define M3_MOVER_TOLERANCE 1.0e-5f

typedef struct MoverCandidate
{
    m3Vec3 d;
    float clearance; // the smallest n . d + s over all planes
    uint32_t pressed;
} MoverCandidate;

// Solves the k by k Gram system G lambda = r (k up to 3) by Cramer's
// rule; false when it is degenerate.
M3_NODISCARD static bool SolveGram(const float g[3][3], const float r[3], int32_t k,
                                   float lambda[3])
{
    if (k == 1)
    {
        lambda[0] = r[0] / g[0][0];
        return g[0][0] > 1.0e-10f;
    }
    if (k == 2)
    {
        float det = g[0][0] * g[1][1] - g[0][1] * g[1][0];
        lambda[0] = (g[1][1] * r[0] - g[0][1] * r[1]) / det;
        lambda[1] = (g[0][0] * r[1] - g[1][0] * r[0]) / det;
        return det > 1.0e-10f;
    }
    m3Vec3 c0 = {g[0][0], g[1][0], g[2][0]};
    m3Vec3 c1 = {g[0][1], g[1][1], g[2][1]};
    m3Vec3 c2 = {g[0][2], g[1][2], g[2][2]};
    m3Vec3 rv = {r[0], r[1], r[2]};
    float det = m3Dot3(c0, m3Cross3(c1, c2));
    if (!(det > 1.0e-10f))
    {
        return false;
    }
    lambda[0] = m3Dot3(rv, m3Cross3(c1, c2)) / det;
    lambda[1] = m3Dot3(c0, m3Cross3(rv, c2)) / det;
    lambda[2] = m3Dot3(c0, m3Cross3(c1, rv)) / det;
    return true;
}

// The point closest to the wish on the k planes of set, pushed by each.
// False when the set is degenerate or a push would pull.
M3_NODISCARD static bool RestOn(m3Vec3 wish, const m3MoverPlane* planes, const int32_t* set,
                                int32_t k, m3Vec3* d, uint32_t* pressed)
{
    float g[3][3];
    float r[3];
    float lambda[3] = {0.0f, 0.0f, 0.0f};
    for (int32_t i = 0; i < k && i < 3; ++i)
    {
        for (int32_t j = 0; j < k && j < 3; ++j)
        {
            g[i][j] = m3Dot3(planes[set[i]].normal, planes[set[j]].normal);
        }
        r[i] = -(planes[set[i]].separation + m3Dot3(planes[set[i]].normal, wish));
    }
    if (k > 0 && !SolveGram(g, r, k, lambda))
    {
        return false;
    }
    *d = wish;
    *pressed = 0;
    for (int32_t j = 0; j < k && j < 3; ++j)
    {
        if (!(lambda[j] >= 0.0f))
        {
            return false;
        }
        *d = m3Add3(*d, m3MulSV3(lambda[j], planes[set[j]].normal));
        *pressed |= lambda[j] > 0.0f ? 1u << set[j] : 0u;
    }
    return true;
}

// Keeps the first clear candidate, or until one appears, the one that
// overlaps least.
static void Consider(m3Vec3 wish, const m3MoverPlane* planes, int32_t count, const int32_t* set,
                     int32_t k, MoverCandidate* best)
{
    MoverCandidate c;
    if (!RestOn(wish, planes, set, k, &c.d, &c.pressed))
    {
        return;
    }
    c.clearance = FLT_MAX;
    for (int32_t i = 0; i < count; ++i)
    {
        c.clearance = m3MinF(c.clearance, m3Dot3(planes[i].normal, c.d) + planes[i].separation);
    }
    if (best->clearance < -M3_MOVER_TOLERANCE && c.clearance > best->clearance)
    {
        *best = c;
    }
}

static M3_NOINLINE m3MoverMove SolveMoverWorker(m3Vec3 wish, const m3MoverPlane* planes,
                                                int32_t count)
{
    m3MoverMove move = {wish, 0};
    if (planes == NULL || count <= 0 || !m3FiniteV3(wish))
    {
        m3Refuse(NULL, m3_errorInvalid);
        return move;
    }
    count = count < M3_MAX_MOVER_PLANES ? count : M3_MAX_MOVER_PLANES;
    MoverCandidate best = {wish, -FLT_MAX, 0};
    int32_t set[3] = {0, 0, 0};
    Consider(wish, planes, count, set, 0, &best);
    for (set[0] = 0; set[0] < count; ++set[0])
    {
        Consider(wish, planes, count, set, 1, &best);
    }
    for (set[0] = 0; set[0] < count; ++set[0])
    {
        for (set[1] = set[0] + 1; set[1] < count; ++set[1])
        {
            Consider(wish, planes, count, set, 2, &best);
        }
    }
    for (set[0] = 0; set[0] < count; ++set[0])
    {
        for (set[1] = set[0] + 1; set[1] < count; ++set[1])
        {
            for (set[2] = set[1] + 1; set[2] < count; ++set[2])
            {
                Consider(wish, planes, count, set, 3, &best);
            }
        }
    }
    move.translation = best.d;
    move.pressed = best.pressed;
    return move;
}

m3MoverMove m3SolveMover(m3Vec3 wish, const m3MoverPlane* planes, int32_t count)
{
    uint64_t env = m3FloatEnvEnter();
    m3MoverMove result = SolveMoverWorker(wish, planes, count);
    m3FloatEnvLeave(env);
    return result;
}

static M3_NOINLINE m3Vec3 ClipMoverVelocityWorker(m3Vec3 velocity, const m3MoverPlane* planes,
                                                  int32_t count, uint32_t pressed)
{
    if (planes == NULL || count <= 0 || pressed == 0)
    {
        return velocity;
    }
    m3MoverPlane touching[M3_MAX_MOVER_PLANES];
    int32_t n = 0;
    for (int32_t i = 0; i < count && i < M3_MAX_MOVER_PLANES; ++i)
    {
        if ((pressed & (1u << i)) != 0)
        {
            touching[n] = planes[i];
            touching[n].separation = 0.0f;
            n += 1;
        }
    }
    return m3SolveMover(velocity, touching, n).translation;
}

m3Vec3 m3ClipMoverVelocity(m3Vec3 velocity, const m3MoverPlane* planes, int32_t count,
                           uint32_t pressed)
{
    uint64_t env = m3FloatEnvEnter();
    m3Vec3 result = ClipMoverVelocityWorker(velocity, planes, count, pressed);
    m3FloatEnvLeave(env);
    return result;
}
