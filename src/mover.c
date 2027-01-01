// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The mover kit: casting a character capsule, gathering its collision
// planes, and the plane that the engine's own character needs.

#include "mover.h"

#include "fpenv.h"
#include "misuse.h"
#include "mover_exit.h"
#include "mover_plane.h"
#include "query.h"
#include "shape_state.h"
#include "world_internal.h"

#include <string.h>

// --- The mover toolkit -----------------------------------------------
//
// Pure queries plus a pure solver: nothing here journals, mutates,
// or hashes. Hosts compose them into their own movers; the engine
// keeps its kinematic controller as the built-in path.

M3_NODISCARD static M3_NOINLINE bool
WorldCastMoverWorker(const m3World* world, m3Pos3 center, float halfHeight, float radius,
                     m3Vec3 translation, const m3QueryFilter* filter, m3CastHit* hitOut)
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
    return m3TakeCastHit(
        m3CastConvexClosestEx(world, center, points, 2, radius, translation, -1, filter), hitOut);
}

bool m3World_CastMoverFiltered(const m3World* world, m3Pos3 center, float halfHeight, float radius,
                               m3Vec3 translation, m3QueryFilter filter, m3CastHit* hitOut)
{
    uint64_t env = m3FloatEnvEnter();
    bool result =
        WorldCastMoverWorker(world, center, halfHeight, radius, translation, &filter, hitOut);
    m3FloatEnvLeave(env);
    return result;
}

bool m3World_CastMover(const m3World* world, m3Pos3 center, float halfHeight, float radius,
                       m3Vec3 translation, m3CastHit* hitOut)
{
    uint64_t env = m3FloatEnvEnter();
    bool result =
        WorldCastMoverWorker(world, center, halfHeight, radius, translation, NULL, hitOut);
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
    const m3QueryFilter* filter; // NULL for all
    const m3MoverExit* exit;     // NULL for a mover that is in nothing
    m3MoverPlane* planes;        // bounded max-heap on the shape slot while collecting
    int32_t capacity;
    int32_t count; // kept, at most capacity
    int32_t total; // every plane offered
    float deepest; // the least separation of a static shape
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

// A mover that is in something sees what holds it from the place where it comes out, and has
// these planes carried back to where it is. Seen from one clear place they agree.
M3_NODISCARD static bool MoverGatherCallback(int32_t shape, void* userContext)
{
    m3MoverCollideCtx* ctx = (m3MoverCollideCtx*)userContext;
    if (!m3MoverSees(ctx->world, shape, ctx->filter))
    {
        return true;
    }
    for (int32_t i = 0; ctx->exit != NULL && i < ctx->exit->planeCount; ++i)
    {
        if (ctx->exit->planes[i].shapeId.index1 == (uint32_t)shape + 1u)
        {
            MoverOfferPlane(ctx, ctx->exit->planes[i]);
            return true;
        }
    }
    bool held = ctx->exit != NULL && m3MoverIsHeldBy(ctx->world, shape, ctx->exit);
    m3Vec3 way = held ? ctx->exit->way : (m3Vec3){0.0f, 0.0f, 0.0f};
    m3Pos3 c = ctx->center;
    m3Pos3 from = {c.x + (double)way.x, c.y + (double)way.y, c.z + (double)way.z};
    m3MoverPlane plane;
    if (m3MoverPlaneOf(ctx->world, shape, from, ctx->halfHeight, ctx->radius, ctx->skin, &plane))
    {
        plane.separation -= held ? m3Dot3(plane.normal, way) : 0.0f;
        // A mover is always deep in a body of its own, which asks for no way out. With a filter
        // it has none here.
        int32_t body = ctx->world->shapes.shapeBody[shape];
        bool holds =
            ctx->filter != NULL || ctx->world->bodies.types[body] == (uint8_t)m3_staticBody;
        ctx->deepest = holds ? m3MinF(ctx->deepest, plane.separation) : ctx->deepest;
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
        !m3MoverPlaneOf(world, shape, probe->center, probe->halfHeight, probe->radius, probe->skin,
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

// Gathers the planes of all shapes around the mover, and around where it comes out.
static void GatherPlanes(m3MoverCollideCtx* ctx)
{
    const m3World* world = ctx->world;
    ctx->count = 0;
    ctx->total = 0;
    ctx->deepest = 0.0f;
    double reach = (double)(ctx->halfHeight + ctx->radius + ctx->skin) +
                   (ctx->exit != NULL ? (double)m3Length3(ctx->exit->way) : 0.0);
    m3Pos3 c = ctx->center;
    double lo[3] = {c.x - reach, c.y - reach, c.z - reach};
    double hi[3] = {c.x + reach, c.y + reach, c.z + reach};
    m3TreeQuery(&world->broadphase.tree, lo, hi, MoverGatherCallback, ctx);
    // The infinite planes never enter the tree: test them directly.
    for (int32_t k = 0; k < world->shapes.planeCount; ++k)
    {
        (void)MoverGatherCallback(world->shapes.planeShapes[k], ctx);
    }
}

static M3_NOINLINE int32_t WorldCollideMoverWorker(const m3World* world, m3Pos3 center,
                                                   float halfHeight, float radius, float skin,
                                                   const m3QueryFilter* filter,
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
    ctx.filter = filter;
    // Most movers stand clear. One that is in something looks for where it comes out, and
    // takes the planes anew. So the first look goes into an array of its own: the caller's
    // keeps what it held behind the planes that count.
    m3MoverPlane first[M3_MAX_MOVER_PLANES];
    ctx.planes = first;
    ctx.capacity = capacity < M3_MAX_MOVER_PLANES ? capacity : M3_MAX_MOVER_PLANES;
    GatherPlanes(&ctx);
    const float least = 0.001f;
    m3MoverExit exit;
    if (ctx.deepest < -least)
    {
        m3MoverProbe at;
        memset(&at, 0, sizeof(at));
        at.center = center;
        at.halfHeight = halfHeight;
        at.radius = radius;
        at.filter = filter;
        if (m3FindMoverExit(world, &at, &exit))
        {
            ctx.exit = &exit;
        }
    }
    bool all = ctx.total <= M3_MAX_MOVER_PLANES || capacity <= M3_MAX_MOVER_PLANES;
    ctx.planes = planesOut;
    ctx.capacity = capacity;
    if (ctx.exit != NULL || !all)
    {
        GatherPlanes(&ctx);
    }
    else if (ctx.count > 0)
    {
        memcpy(planesOut, first, (size_t)ctx.count * sizeof(first[0]));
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
        WorldCollideMoverWorker(world, center, halfHeight, radius, skin, NULL, planesOut, capacity);
    m3FloatEnvLeave(env);
    return result;
}

int32_t m3World_CollideMoverFiltered(const m3World* world, m3Pos3 center, float halfHeight,
                                     float radius, float skin, m3QueryFilter filter,
                                     m3MoverPlane* planesOut, int32_t capacity)
{
    uint64_t env = m3FloatEnvEnter();
    int32_t result = WorldCollideMoverWorker(world, center, halfHeight, radius, skin, &filter,
                                             planesOut, capacity);
    m3FloatEnvLeave(env);
    return result;
}
