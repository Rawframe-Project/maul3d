// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Broadphase v2: the fat-AABB dynamic tree behind the same module
// contract as the 2a scan (pairs out in canonical ascending key
// order). Planes are infinite, so they stay out of the tree and take
// a dedicated pass; spheres refresh their proxies in shape order,
// query the tree, and every emitted key list is sorted once at the
// end (unique keys, so any correct sort yields the identical result).
// The 2a brute-force scan stays below as the referee: on any scene
// both paths must produce the same list, and a test holds that gate.

#include "broad_phase.h"

#include "further.h"
#include "key_sort.h"
#include "moving.h"
#include "pair_rank.h"
#include "pair_search.h"
#include "parallel.h"
#include "shape_bounds.h"
#include "shape_state.h"
#include "tree_rebuild.h"
#include "world_internal.h"

#include <string.h>

// A moved leaf is reinserted this far beyond its fresh bounds, so a slow body stays inside
// it for many steps. Towards where the body goes it reaches as far as that is in a tenth of a
// second, and no further than two meters: a body that falls would leave any narrow box in each
// step, and one wide on all sides would touch every neighbor. Only the tree shape and the
// candidate list see this; pairs are decided on the fresh bounds, so it moves no result.
#define M3_TREE_MARGIN 0.05
static const float k_aheadTime = 0.1f; // seconds
static const float k_aheadMost = 2.0f; // meters

int64_t m3PairUpdateScratchBytes(int32_t shapeCapacity, int32_t pairCapacity)
{
    return m3TreeRebuildScratchBytes(shapeCapacity) +
           m3StackBytes(pairCapacity, (int64_t)sizeof(uint64_t)) +     // the sort's spare keys
           2 * m3StackBytes(pairCapacity, (int64_t)sizeof(uint32_t)) + // ranks of full tables
           m3StackBytes(shapeCapacity, (int64_t)sizeof(m3Aabb3d)) +    // and the boxes for them
           m3StackBytes(shapeCapacity, 1) + m3PairSearchScratchBytes(shapeCapacity, pairCapacity);
}

uint32_t m3ProxyKind(uint8_t bodyType, uint8_t type)
{
    uint32_t kind =
        bodyType == (uint8_t)m3_staticBody
            ? M3_PROXY_STATIC
            : (bodyType == (uint8_t)m3_kinematicBody ? M3_PROXY_KINEMATIC : M3_PROXY_DYNAMIC);
    bool surface = type == (uint8_t)m3_meshShape || type == (uint8_t)m3_voxelChunkShape;
    return kind | (surface ? M3_PROXY_SURFACE : 0u);
}

uint32_t m3ProxyMask(const m3World* world, int32_t shape)
{
    return m3ProxyKind(world->bodies.types[world->shapes.shapeBody[shape]],
                       world->shapes.shapeType[shape]);
}

void m3ShapeFatAabb(const m3World* world, int32_t shape, double lo[3], double hi[3])
{
    // A height field takes a wider margin, which water's part of its box
    // shows a caller (docs/user/water.md).
    m3Aabb3d box = world->shapes.shapeType[shape] == (uint8_t)m3_heightFieldShape
                       ? m3HeightFieldBounds(world, shape, 0.1)
                       : m3ShapeBounds(world, shape);
    lo[0] = box.lo[0];
    lo[1] = box.lo[1];
    lo[2] = box.lo[2];
    hi[0] = box.hi[0];
    hi[1] = box.hi[1];
    hi[2] = box.hi[2];
}

// Drops the frozen keys that destroyed shapes left, before the buffer is
// sorted: each sits below its slot's mark, while the keys a slot's next
// shape filed since sit above it.
static void DropDeadFrozenKeys(m3World* world)
{
    m3Contacts* contacts = &world->contacts;
    if (contacts->frozenDeadCount == 0)
    {
        return;
    }
    int32_t w = 0;
    for (int32_t k = 0; k < contacts->sleepingPairCount; ++k)
    {
        uint64_t key = contacts->sleepingPairKeys[k];
        if (k < contacts->frozenDeadBefore[(int32_t)(key >> 32)] ||
            k < contacts->frozenDeadBefore[(int32_t)(key & 0xFFFFFFFFu)])
        {
            continue;
        }
        contacts->sleepingPairKeys[w++] = key;
    }
    contacts->sleepingPairCount = w;
    contacts->frozenChanged = 1;
    memset(contacts->frozenDeadBefore, 0, (size_t)world->shapes.shapeCapacity * sizeof(int32_t));
    contacts->frozenDeadCount = 0;
}

// Discoveries append unsorted and may duplicate (both sides of a pair can
// freeze in different events); one canonical sort plus unique restores
// the invariant. Rare: only steps with freeze events pay it. spare is the
// sort's second buffer, or null outside the pair update.
static void SortFrozenKeys(m3World* world, uint64_t* spare)
{
    m3Contacts* contacts = &world->contacts;
    if (contacts->frozenDirty == 0)
    {
        return;
    }
    m3SortKeys(contacts->sleepingPairKeys, spare, contacts->sleepingPairCount);
    int32_t w = 0;
    for (int32_t k = 0; k < contacts->sleepingPairCount; ++k)
    {
        if (w == 0 || contacts->sleepingPairKeys[k] != contacts->sleepingPairKeys[w - 1])
        {
            contacts->sleepingPairKeys[w++] = contacts->sleepingPairKeys[k];
        }
    }
    contacts->sleepingPairCount = w;
    contacts->frozenDirty = 0;
    contacts->frozenChanged = 1;
    contacts->coldQuiet = 0; // somebody fell asleep, and pairs that were hot are cold
}

// Files a key in the frozen buffer, which keeps those that rank first as the pair table does. A
// body that falls asleep only adds to it. When that finds no room, the next step files the
// pairs of all sleeping bodies anew, and so does every step after it until all have room.
// So what the buffer holds follows from where the bodies are now, and a world that was
// restored holds the same.
static void FileFrozenKey(m3World* world, uint64_t key, bool anew)
{
    m3Contacts* contacts = &world->contacts;
    uint64_t* keys = contacts->sleepingPairKeys;
    int32_t room = contacts->pairCapacity;
    // Should one of the two move by the next step, it has woken.
    world->bodies.wasHot[world->shapes.shapeBody[(int32_t)(key >> 32)]] = 0;
    world->bodies.wasHot[world->shapes.shapeBody[(int32_t)(key & 0xFFFFFFFFu)]] = 0;
    if (contacts->sleepingPairCount < room)
    {
        keys[contacts->sleepingPairCount++] = key;
        if (anew && contacts->sleepingPairCount == room)
        {
            m3HeapPairs(world, keys, contacts->frozenRanks, room);
        }
        return;
    }
    contacts->pairsFullQuery = 1;
    if (!anew)
    {
        return;
    }
    contacts->pairsDropped += 1;
    m3PushPairHeap(world, keys, contacts->frozenRanks, room, key);
}

// Whether a body files its own cold pairs when all are filed anew.
M3_NODISCARD static bool Sleeps(const m3World* world, int32_t body)
{
    return world->bodies.bodyPool.alive[body] != 0 &&
           world->bodies.types[body] != (uint8_t)m3_staticBody && world->bodies.awake[body] == 0;
}

typedef struct m3FreezeCtx
{
    m3World* world;
    m3Aabb3d selfBounds;
    int32_t self;
    bool anew; // all sleeping bodies file theirs, so of two the lower shape does
} m3FreezeCtx;

M3_NODISCARD static bool FreezeHit(int32_t other, void* context)
{
    m3FreezeCtx* ctx = (m3FreezeCtx*)context;
    // A pair with a body that is awake is hot, and the step's own search finds it.
    if (other == ctx->self || !m3PairAllowed(ctx->world, ctx->self, other) ||
        m3PairHot(ctx->world, ctx->self, other) ||
        (ctx->anew && other < ctx->self && Sleeps(ctx->world, ctx->world->shapes.shapeBody[other])))
    {
        return true;
    }
    m3Aabb3d fresh = ctx->anew ? *m3RankBox(ctx->world, other) : m3ShapeBounds(ctx->world, other);
    if (!m3BoundsOverlap(&ctx->selfBounds, &fresh))
    {
        return true;
    }
    int32_t i = ctx->self;
    uint64_t key = i < other ? (((uint64_t)i << 32) | (uint64_t)other)
                             : (((uint64_t)other << 32) | (uint64_t)i);
    FileFrozenKey(ctx->world, key, ctx->anew);
    return true;
}

// The freeze step can CREATE tight overlaps (the solver pushes two
// bodies together in the very step their island falls asleep) that
// were never in any pair list. The sleep pass calls this for every
// body it just froze so the frozen buffer holds the true overlap
// set; the harvest dedupes. Without it the replay scrubber's seeks
// diverged: a restored world's full query saw pairs the linear run
// had never discovered.
static void DiscoverShapePairs(m3World* world, int32_t sh, bool anew)
{
    if (world->broadphase.proxyIds[sh] != M3_TREE_NULL)
    {
        m3FreezeCtx ctx;
        ctx.world = world;
        ctx.self = sh;
        ctx.anew = anew;
        ctx.selfBounds = anew ? *m3RankBox(world, sh) : m3ShapeBounds(world, sh);
        m3TreeQuery(&world->broadphase.tree, ctx.selfBounds.lo, ctx.selfBounds.hi, FreezeHit, &ctx);
    }
    // Planes live outside the tree and pair unconditionally: a
    // frozen body keeps its ground pair through the buffer.
    for (int32_t k = 0; k < world->shapes.planeCount; ++k)
    {
        int32_t p2 = world->shapes.planeShapes[k];
        if (!m3PairAllowed(world, p2, sh))
        {
            continue;
        }
        uint64_t key =
            p2 < sh ? (((uint64_t)p2 << 32) | (uint64_t)sh) : (((uint64_t)sh << 32) | (uint64_t)p2);
        FileFrozenKey(world, key, anew);
    }
    world->contacts.frozenDirty = 1;
}

static void DiscoverBodyPairs(m3World* world, int32_t body, bool anew)
{
    for (int32_t sh = world->bodies.bodyShapeHead[body]; sh >= 0; sh = world->shapes.shapeNext[sh])
    {
        if (world->shapes.shapePool.alive[sh] != 0)
        {
            DiscoverShapePairs(world, sh, anew);
        }
    }
    world->contacts.frozenDirty = 1;
}

void m3FreezeDiscoverPairs(m3World* world, int32_t body)
{
    // The pairs of an earlier sleep go. It may have moved since, with no pair update in
    // between to drop them: a host moves it, or a long step wakes it and sends it to sleep.
    for (int32_t s = world->bodies.bodyShapeHead[body]; s >= 0; s = world->shapes.shapeNext[s])
    {
        m3ForgetFrozenPairs(world, s);
    }
    DiscoverBodyPairs(world, body, false);
}

void m3ShapeJoinsColdPairs(m3World* world, int32_t shape)
{
    int32_t body = world->shapes.shapeBody[shape];
    if (world->bodies.types[body] == (uint8_t)m3_staticBody)
    {
        m3WakeAroundShape(world, shape);
    }
    else if (world->bodies.awake[body] == 0)
    {
        DiscoverShapePairs(world, shape, false);
    }
}

M3_NODISCARD static bool WakeHit(int32_t other, void* context)
{
    m3FreezeCtx* ctx = (m3FreezeCtx*)context;
    m3World* world = ctx->world;
    int32_t body = world->shapes.shapeBody[other];
    if (world->bodies.types[body] == (uint8_t)m3_dynamicBody && world->bodies.awake[body] == 0)
    {
        m3Aabb3d fresh = m3ShapeBounds(world, other);
        if (m3BoundsOverlap(&ctx->selfBounds, &fresh))
        {
            world->bodies.awake[body] = 1;
            world->bodies.sleepTimes[body] = 0.0f;
        }
    }
    return true;
}

M3_NODISCARD static bool SeamHit(int32_t other, void* context)
{
    m3FreezeCtx* ctx = (m3FreezeCtx*)context;
    m3World* world = ctx->world;
    if (other != ctx->self && world->shapes.shapeType[other] == (uint8_t)m3_heightFieldShape)
    {
        m3Aabb3d fresh = m3ShapeBounds(world, other);
        if (m3BoundsOverlap(&ctx->selfBounds, &fresh))
        {
            m3RestartStillness(world, world->shapes.shapeBody[other]);
        }
    }
    return true;
}

void m3RestartSeams(m3World* world, int32_t shape)
{
    if (world->shapes.shapeType[shape] != (uint8_t)m3_heightFieldShape)
    {
        return;
    }
    m3FreezeCtx ctx;
    ctx.world = world;
    ctx.self = shape;
    ctx.selfBounds = m3ShapeBounds(world, shape);
    m3TreeQueryMask(&world->broadphase.tree, ctx.selfBounds.lo, ctx.selfBounds.hi, M3_PROXY_STATIC,
                    SeamHit, &ctx);
}

// Whether a wheel's ray, from its anchor to where the wheel ends, passes a
// region.
M3_NODISCARD static bool WheelOver(const m3World* world, int32_t wheel, const m3Transform* chassis,
                                   const double lo[3], const double hi[3])
{
    const m3Vehicles* cars = &world->vehicles;
    m3Vec3 at = m3RotateVec3(chassis->q, cars->vehWheelAnchor[wheel]);
    m3Vec3 way = m3MulSV3(cars->vehWheelRest[wheel] + cars->vehWheelRadius[wheel],
                          m3RotateVec3(chassis->q, cars->vehWheelDir[wheel]));
    const double from[3] = {chassis->p.x + (double)at.x, chassis->p.y + (double)at.y,
                            chassis->p.z + (double)at.z};
    const double to[3] = {from[0] + (double)way.x, from[1] + (double)way.y,
                          from[2] + (double)way.z};
    bool over = true;
    for (int32_t k = 0; k < 3; ++k)
    {
        double low = from[k] < to[k] ? from[k] : to[k];
        double high = from[k] < to[k] ? to[k] : from[k];
        over =
            over && low - (double)M3_AABB_MARGIN <= hi[k] && high + (double)M3_AABB_MARGIN >= lo[k];
    }
    return over;
}

void m3WakeCarsOver(m3World* world, const double lo[3], const double hi[3])
{
    const m3Vehicles* cars = &world->vehicles;
    for (int32_t v = 0; v < cars->vehPool.maxIndex; ++v)
    {
        int32_t chassis = cars->vehPool.alive[v] != 0 ? cars->vehChassis[v] : -1;
        if (chassis < 0 || world->bodies.bodyPool.alive[chassis] == 0 ||
            world->bodies.bodyPool.generations[chassis] != cars->vehChassisGen[v] ||
            world->bodies.awake[chassis] != 0)
        {
            continue;
        }
        bool over = false;
        for (int32_t w = 0; w < cars->vehWheelCount[v] && !over; ++w)
        {
            over = WheelOver(world, v * M3_MAX_VEHICLE_WHEELS + w,
                             &world->bodies.transforms[chassis], lo, hi);
        }
        if (over)
        {
            world->bodies.awake[chassis] = 1;
            world->bodies.sleepTimes[chassis] = 0.0f;
        }
    }
}

void m3WakeAroundShape(m3World* world, int32_t shape)
{
    m3RestartSeams(world, shape);
    if (world->shapes.shapeType[shape] == (uint8_t)m3_planeShape)
    {
        for (int32_t b = 0; b < world->bodies.bodyPool.maxIndex; ++b)
        {
            if (world->bodies.bodyPool.alive[b] != 0 &&
                world->bodies.types[b] == (uint8_t)m3_dynamicBody && world->bodies.awake[b] == 0)
            {
                world->bodies.awake[b] = 1;
                world->bodies.sleepTimes[b] = 0.0f;
            }
        }
        return;
    }
    if (world->broadphase.proxyIds[shape] == M3_TREE_NULL)
    {
        return;
    }
    m3FreezeCtx ctx;
    ctx.world = world;
    ctx.self = shape;
    ctx.selfBounds = m3ShapeBounds(world, shape);
    m3TreeQuery(&world->broadphase.tree, ctx.selfBounds.lo, ctx.selfBounds.hi, WakeHit, &ctx);
    m3WakeCarsOver(world, ctx.selfBounds.lo, ctx.selfBounds.hi);
}

void m3WakeAroundBody(m3World* world, int32_t body)
{
    for (int32_t sh = world->bodies.bodyShapeHead[body]; sh >= 0; sh = world->shapes.shapeNext[sh])
    {
        if (world->shapes.shapePool.alive[sh] != 0)
        {
            m3WakeAroundShape(world, sh);
        }
    }
}

// Groups the pair indices by their higher shape slot, a counting sort.
static void BuildPairIndex(m3World* world)
{
    m3Contacts* contacts = &world->contacts;
    int32_t capacity = world->shapes.shapeCapacity;
    memset(contacts->highStarts, 0, (size_t)capacity * sizeof(int32_t));
    for (int32_t i = 0; i < contacts->pairCount; ++i)
    {
        contacts->highStarts[(int32_t)(contacts->pairKeys[i] & 0xFFFFFFFFu)] += 1;
    }
    int32_t sum = 0;
    for (int32_t s = 0; s < capacity; ++s)
    {
        int32_t count = contacts->highStarts[s];
        contacts->highStarts[s] = sum;
        sum += count;
    }
    // Each slot's start advances to its end as its pairs land, which is
    // the next slot's start; one shift puts the starts back.
    for (int32_t i = 0; i < contacts->pairCount; ++i)
    {
        int32_t high = (int32_t)(contacts->pairKeys[i] & 0xFFFFFFFFu);
        contacts->pairsByHigh[contacts->highStarts[high]++] = i;
    }
    for (int32_t s = capacity - 1; s > 0; --s)
    {
        contacts->highStarts[s] = contacts->highStarts[s - 1];
    }
    if (capacity > 0)
    {
        contacts->highStarts[0] = 0;
    }
    contacts->pairIndexFresh = 1;
}

static void ClearPair(m3Contacts* contacts, int32_t pair, bool contact)
{
    if (contact)
    {
        memset(&contacts->manifolds[pair], 0, sizeof(m3Manifold));
    }
    memset(&contacts->tests[pair], 0, sizeof(m3FullTest));
}

// Clears what the pairs of a shape hold: their full tests, and their contacts
// too if asked.
static void ClearPairsOf(m3World* world, int32_t shape, bool contact)
{
    m3Contacts* contacts = &world->contacts;
    // The run of keys with the shape in the high half, found by binary
    // search: the keys are sorted outside the pair update.
    uint64_t low = (uint64_t)shape << 32;
    int32_t lo = 0;
    int32_t hi = contacts->pairCount;
    while (lo < hi)
    {
        int32_t mid = lo + (hi - lo) / 2;
        if (contacts->pairKeys[mid] < low)
        {
            lo = mid + 1;
        }
        else
        {
            hi = mid;
        }
    }
    for (int32_t i = lo;
         i < contacts->pairCount && (contacts->pairKeys[i] >> 32) == (uint64_t)shape; ++i)
    {
        ClearPair(contacts, i, contact);
    }
    if (contacts->pairIndexFresh == 0)
    {
        BuildPairIndex(world);
    }
    int32_t end = shape + 1 < world->shapes.shapeCapacity ? contacts->highStarts[shape + 1]
                                                          : contacts->pairCount;
    for (int32_t k = contacts->highStarts[shape]; k < end; ++k)
    {
        ClearPair(contacts, contacts->pairsByHigh[k], contact);
    }
}

void m3ForgetFullTests(m3World* world, int32_t shape)
{
    ClearPairsOf(world, shape, false);
}

void m3ForgetShapePairs(m3World* world, int32_t shape)
{
    ClearPairsOf(world, shape, true);
    m3FurtherForget(world, shape);
    m3ForgetFrozenPairs(world, shape);
}

void m3ForgetFrozenPairs(m3World* world, int32_t shape)
{
    m3Contacts* contacts = &world->contacts;
    if (contacts->sleepingPairCount > contacts->frozenDeadBefore[shape])
    {
        contacts->frozenDeadCount += contacts->frozenDeadBefore[shape] == 0 ? 1 : 0;
        contacts->frozenDeadBefore[shape] = contacts->sleepingPairCount;
    }
}

// Gives a shape's leaf a new box around its bounds. It goes in
// FAT, like creation does: a tight box would make every moving shape leave
// its own again the very next step (a remove, an insert, and a rebalance
// per shape per step), and approaching bodies could not pair until their
// exact boxes touched, without the speculative window the solver is built
// around.
static void PutProxy(m3World* world, int32_t shape, const m3Aabb3d* tight)
{
    m3Aabb3d fat = *tight;
    m3Vec3 v = world->bodies.linearVelocities[world->shapes.shapeBody[shape]];
    const float ways[3] = {v.x, v.y, v.z};
    for (int32_t k = 0; k < 3; ++k)
    {
        float ahead = m3MaxF(-k_aheadMost, m3MinF(k_aheadTime * ways[k], k_aheadMost));
        fat.lo[k] -= (double)M3_TREE_MARGIN - (double)m3MinF(ahead, 0.0f);
        fat.hi[k] += (double)M3_TREE_MARGIN + (double)m3MaxF(ahead, 0.0f);
    }
    m3TreeMove(&world->broadphase.tree, world->broadphase.proxyIds[shape], fat.lo, fat.hi);
    world->broadphase.moved[shape] = 1;
}

// Moves a shape's leaf once its bounds have left the leaf's box.
static void RefreshProxy(m3World* world, int32_t shape, const m3Aabb3d* tight)
{
    int32_t proxy = world->broadphase.proxyIds[shape];
    if (!m3TreeContains(&world->broadphase.tree, proxy, tight->lo, tight->hi))
    {
        PutProxy(world, shape, tight);
    }
}

void m3RenewProxy(m3World* world, int32_t shape)
{
    m3Aabb3d tight = m3ShapeBounds(world, shape);
    PutProxy(world, shape, &tight);
}

void m3RefreshBodyProxies(m3World* world, int32_t body)
{
    for (int32_t s = world->bodies.bodyShapeHead[body]; s != -1; s = world->shapes.shapeNext[s])
    {
        if (world->broadphase.proxyIds[s] != M3_TREE_NULL)
        {
            m3Aabb3d tight = m3ShapeBounds(world, s);
            RefreshProxy(world, s, &tight);
        }
    }
}

typedef struct LeavesTask
{
    const m3World* world;
    const int32_t* bodies;
    uint8_t* leaves;
} LeavesTask;

// Tells for each body whether one of its shapes has left its leaf's box.
static void LeavesRange(int32_t begin, int32_t end, void* context)
{
    const LeavesTask* task = (const LeavesTask*)context;
    const m3World* world = task->world;
    for (int32_t i = begin; i < end; ++i)
    {
        bool leaves = false;
        for (int32_t s = world->bodies.bodyShapeHead[task->bodies[i]]; s != -1 && !leaves;
             s = world->shapes.shapeNext[s])
        {
            int32_t proxy = world->broadphase.proxyIds[s];
            if (proxy != M3_TREE_NULL)
            {
                m3Aabb3d tight = m3ShapeBounds(world, s);
                leaves = !m3TreeContains(&world->broadphase.tree, proxy, tight.lo, tight.hi);
            }
        }
        task->leaves[i] = leaves ? 1 : 0;
    }
}

// Few bodies leave their boxes in a step, and moving one leaf changes the box
// of no other. So the workers find them, and the calling thread moves them in
// the list's order, which the tree's form hangs on.
void m3RefreshProxiesOf(m3World* world, const int32_t* bodies, int32_t count, uint8_t* leaves)
{
    const int32_t least = 256;
    bool shared = world->enqueueTask != NULL && count > 2 * least;
    if (shared)
    {
        LeavesTask task = {world, bodies, leaves};
        m3RunTasks(world, LeavesRange, &task, count, least);
    }
    for (int32_t i = 0; i < count; ++i)
    {
        if (!shared || leaves[i] != 0)
        {
            m3RefreshBodyProxies(world, bodies[i]);
        }
    }
}

// Plane pass: a plane is infinite and stands for good, and pairs with every
// allowed shape that moves. The rest is cold and rides the frozen buffer.
static void EmitPlanePairs(m3World* world, const m3PairScan* scan)
{
    for (int32_t k = 0; k < world->shapes.planeCount; ++k)
    {
        int32_t plane = world->shapes.planeShapes[k];
        for (int32_t m = 0; m < scan->movingCount; ++m)
        {
            if (m3PairAllowed(world, plane, scan->moving[m]))
            {
                m3EmitPair(world, plane, scan->moving[m]);
            }
        }
    }
}

// Whether a body that rested in the last step can move now: only then does the frozen
// buffer hold a pair that is hot.
M3_NODISCARD static bool SomeoneWoke(m3World* world)
{
    m3Bodies* bodies = &world->bodies;
    const uint64_t ones = 0x0101010101010101u;
    uint64_t woke = 0;
    for (int32_t at = 0; at < bodies->bodyPool.maxIndex; at += 8)
    {
        int32_t left = bodies->bodyPool.maxIndex - at;
        uint64_t types = m3EightBytes(bodies->types + at, left);
        uint64_t before = m3EightBytes(bodies->wasHot + at, left);
        // Awake, and not static.
        uint64_t hot = (types | (types >> 1)) & m3EightBytes(bodies->awake + at, left) & ones;
        woke |= hot & ~before;
        for (int32_t k = 0; hot != before && k < 8 && k < left; ++k)
        {
            bodies->wasHot[at + k] = (uint8_t)((hot >> (8 * k)) & 1u);
        }
    }
    return woke != 0;
}

// Drops the pairs from the frozen buffer that have become hot, so that a wake
// needs no bookkeeping anywhere else.
static void DropHotKeys(m3World* world)
{
    m3Contacts* contacts = &world->contacts;
    int32_t w = 0;
    for (int32_t k = 0; k < contacts->sleepingPairCount; ++k)
    {
        uint64_t key = contacts->sleepingPairKeys[k];
        contacts->sleepingPairKeys[w] = key;
        w += m3PairHot(world, (int32_t)(key >> 32), (int32_t)(key & 0xFFFFFFFFu)) ? 0 : 1;
    }
    contacts->sleepingPairCount = w;
    contacts->frozenChanged = 1;
}

#ifndef NDEBUG
// Whether every pair of the frozen buffer is of live shapes, and cold.
M3_NODISCARD static bool FrozenKeysHold(const m3World* world)
{
    bool hold = true;
    for (int32_t k = 0; k < world->contacts.sleepingPairCount; ++k)
    {
        int32_t i = (int32_t)(world->contacts.sleepingPairKeys[k] >> 32);
        int32_t j = (int32_t)(world->contacts.sleepingPairKeys[k] & 0xFFFFFFFFu);
        hold = hold && world->shapes.shapePool.alive[i] != 0 &&
               world->shapes.shapePool.alive[j] != 0 && !m3PairHot(world, i, j);
    }
    return hold;
}
#define ASSERT_FROZEN_KEYS(world) M3_ASSERT(FrozenKeysHold(world))
#else
#define ASSERT_FROZEN_KEYS(world) ((void)(world))
#endif

void m3ListHotPairs(m3World* world)
{
    m3Contacts* contacts = &world->contacts;
    int32_t count = 0;
    for (int32_t i = 0; i < contacts->pairCount; ++i)
    {
        uint64_t key = contacts->pairKeys[i];
        contacts->hotPairs[count] = i;
        count += m3PairHot(world, (int32_t)(key >> 32), (int32_t)(key & 0xFFFFFFFFu)) ? 1 : 0;
    }
    contacts->hotCount = count;
}

// Whether the hot pairs, which are sorted and are all there is so far, make the last step's
// list again with the cold ones. Then that list takes the place of the new one.
M3_NODISCARD static bool ListStands(m3Contacts* contacts)
{
    bool stands = contacts->frozenChanged == 0 && contacts->pairCount == contacts->hotCount &&
                  contacts->stashPairCount == contacts->pairCount + contacts->sleepingPairCount;
    for (int32_t i = 0; i < contacts->pairCount && stands; ++i)
    {
        stands = contacts->pairKeys[i] == contacts->stashPairKeys[contacts->hotPairs[i]];
    }
    if (stands)
    {
        uint64_t* keys = contacts->pairKeys;
        contacts->pairKeys = contacts->stashPairKeys;
        contacts->stashPairKeys = keys;
        contacts->pairCount = contacts->stashPairCount;
    }
    return stands;
}

// Adds the cold pairs to the hot ones, which are sorted and are all there is so far, and
// lists the places of the hot ones. False, with nothing done, when the table is too small
// for all.
M3_NODISCARD static bool MergeColdPairs(m3World* world)
{
    m3Contacts* contacts = &world->contacts;
    int32_t hot = contacts->pairCount;
    int32_t cold = contacts->sleepingPairCount;
    if (cold > contacts->pairCapacity - hot || contacts->pairsHeaped != 0)
    {
        return false;
    }
    // From the back, so that a hot key is moved before its place is written.
    int32_t left = cold;
    for (int32_t i = hot - 1; i >= 0; --i)
    {
        uint64_t key = contacts->pairKeys[i];
        // Most hot keys have no cold one between them and the next.
        bool behind = left == 0 || contacts->sleepingPairKeys[left - 1] < key;
        int32_t from = behind ? left : 0;
        for (int32_t to = left; from < to;)
        {
            int32_t middle = from + (to - from) / 2;
            bool below = contacts->sleepingPairKeys[middle] < key;
            from = below ? middle + 1 : from;
            to = below ? to : middle;
        }
        if (!behind)
        {
            memcpy(contacts->pairKeys + i + 1 + from, contacts->sleepingPairKeys + from,
                   (size_t)(left - from) * sizeof(uint64_t));
        }
        contacts->pairKeys[i + from] = key;
        contacts->hotPairs[i] = i + from;
        left = from;
    }
    memcpy(contacts->pairKeys, contacts->sleepingPairKeys, (size_t)left * sizeof(uint64_t));
    contacts->hotCount = hot;
    contacts->pairCount = hot + cold;
    return true;
}

void m3MendLeaves(m3World* world)
{
    for (int32_t s = 0; s < world->shapes.shapePool.maxIndex; ++s)
    {
        if (world->shapes.shapePool.alive[s] != 0 && world->broadphase.proxyIds[s] != M3_TREE_NULL)
        {
            m3Aabb3d now = m3ShapeBounds(world, s);
            RefreshProxy(world, s, &now);
        }
    }
}

bool m3StandingLeavesHold(const m3World* world)
{
    bool hold = true;
    for (int32_t s = 0; s < world->shapes.shapePool.maxIndex; ++s)
    {
        if (world->shapes.shapePool.alive[s] != 0 &&
            world->broadphase.proxyIds[s] != M3_TREE_NULL &&
            world->bodies.types[world->shapes.shapeBody[s]] == (uint8_t)m3_staticBody)
        {
            m3Aabb3d now = m3ShapeBounds(world, s);
            hold = hold && m3TreeContains(&world->broadphase.tree, world->broadphase.proxyIds[s],
                                          now.lo, now.hi);
        }
    }
    return hold;
}

// Takes room for the ranks and boxes of a table that turns out to be full.
M3_NODISCARD static bool TakeRanks(m3World* world, float dt)
{
    m3Contacts* contacts = &world->contacts;
    int32_t bytes = contacts->pairCapacity * (int32_t)sizeof(uint32_t);
    contacts->pairRanks = (uint32_t*)m3StackAlloc(&world->scratch, bytes);
    contacts->frozenRanks = (uint32_t*)m3StackAlloc(&world->scratch, bytes);
    contacts->rankDt = dt;
    int32_t shapes = world->shapes.shapePool.maxIndex > 0 ? world->shapes.shapePool.maxIndex : 1;
    contacts->rankBoxes =
        (m3Aabb3d*)m3StackAlloc(&world->scratch, shapes * (int32_t)sizeof(m3Aabb3d));
    contacts->rankBoxed = (uint8_t*)m3StackAlloc(&world->scratch, shapes);
    if (contacts->pairRanks == NULL || contacts->frozenRanks == NULL ||
        contacts->rankBoxes == NULL || contacts->rankBoxed == NULL)
    {
        return false;
    }
    memset(contacts->rankBoxed, 0, (size_t)shapes);
    return true;
}

// Counts what a step dropped while its table had no room for two bodies that come near. Whether a
// dropped one touches nobody can say: it was never looked at closer.
static void CountTouchingDrops(m3Contacts* contacts, uint64_t before)
{
    bool full = contacts->pairsHeaped != 0 &&
                (contacts->pairCount == 0 || contacts->pairRanks[0] < (uint32_t)M3_RANK_NEAR);
    contacts->touchingDropped += full ? contacts->pairsDropped - before : 0u;
}

bool m3UpdatePairs(m3World* world, float dt)
{
    const uint64_t before = world->contacts.pairsDropped;
    // Once a step, not after every move: a full walk per insert would
    // make large debug scenes quadratic.
    M3_ASSERT(m3TreeValidate(&world->broadphase.tree));
    if (!TakeRanks(world, dt))
    {
        return false;
    }
    DropDeadFrozenKeys(world);
    if (world->contacts.pairsFullQuery != 0)
    {
        // A restore invalidated the buffer, or a pair found no room in
        // it: rebuild it as the pure function it is of the CURRENT
        // sleeping state, by running the same discovery every freeze
        // runs. Equality with the linear run is by construction, not by
        // bookkeeping.
        world->contacts.sleepingPairCount = 0;
        world->contacts.frozenChanged = 1;
        world->contacts.pairsFullQuery = 0;
        for (int32_t b = 0; b < world->bodies.bodyPool.maxIndex; ++b)
        {
            if (Sleeps(world, b))
            {
                DiscoverBodyPairs(world, b, true);
            }
        }
    }
    // Both key buffers sort through one spare, which
    // m3PairUpdateScratchBytes counts.
    uint64_t* spare = (uint64_t*)m3StackAlloc(&world->scratch, world->contacts.pairCapacity *
                                                                   (int32_t)sizeof(uint64_t));
    SortFrozenKeys(world, spare);
    world->contacts.pairCount = 0;
    world->contacts.pairsHeaped = 0;
    m3PairScan scan;
    if (spare == NULL || !m3BeginPairScan(world, dt, &scan))
    {
        return false;
    }
    M3_ASSERT(m3StandingLeavesHold(world));

    // Refresh proxies in shape order: a leaf moves only when its tight
    // bounds escape the fat bounds, so the tree shape (and therefore
    // everything downstream) is a pure function of the op history. What
    // stands or sleeps stays in its leaf: whatever moved it last brought
    // the leaf along.
    for (int32_t k = 0; k < scan.movingCount; ++k)
    {
        RefreshProxy(world, scan.moving[k], &scan.bounds[scan.moving[k]]);
    }

    m3RebuildWornTree(world);

    EmitPlanePairs(world, &scan);
    m3FindTreePairs(world, &scan);
    if (SomeoneWoke(world))
    {
        DropHotKeys(world);
    }
    ASSERT_FROZEN_KEYS(world);
    // The searches find only hot pairs, so with the frozen ones none is there twice.
    // Keys are integers, so the order is the one any sort gives.
    if (world->contacts.pairsHeaped == 0)
    {
        m3SortKeys(world->contacts.pairKeys, spare, world->contacts.pairCount);
    }
    if (!ListStands(&world->contacts) && !MergeColdPairs(world))
    {
        for (int32_t k = 0; k < world->contacts.sleepingPairCount; ++k)
        {
            m3PushPair(world, world->contacts.sleepingPairKeys[k]);
        }
        m3SortKeys(world->contacts.pairKeys, spare, world->contacts.pairCount);
        m3ListHotPairs(world);
    }
    CountTouchingDrops(&world->contacts, before);
    world->contacts.frozenChanged = 0;
    world->contacts.pairIndexFresh = 0;
    return true;
}

// The brute-force scan: the result the tree must match.
void m3UpdatePairsBruteForce(m3World* world)
{
    if (!TakeRanks(world, 0.0f))
    {
        return;
    }
    world->contacts.pairIndexFresh = 0;
    world->contacts.pairCount = 0;
    world->contacts.pairsHeaped = 0;
    int32_t maxShape = world->shapes.shapePool.maxIndex;
    for (int32_t i = 0; i < maxShape; ++i)
    {
        if (world->shapes.shapePool.alive[i] == 0)
        {
            continue;
        }
        for (int32_t j = i + 1; j < maxShape; ++j)
        {
            if (world->shapes.shapePool.alive[j] == 0 || !m3PairAllowed(world, i, j))
            {
                continue;
            }
            uint8_t typeI = world->shapes.shapeType[i];
            uint8_t typeJ = world->shapes.shapeType[j];
            int candidate;
            if (typeI == (uint8_t)m3_planeShape || typeJ == (uint8_t)m3_planeShape)
            {
                candidate = typeI != typeJ;
            }
            else
            {
                m3Aabb3d a = m3ShapeBounds(world, i);
                m3Aabb3d b = m3ShapeBounds(world, j);
                candidate = m3BoundsOverlap(&a, &b);
            }
            if (candidate)
            {
                m3EmitPair(world, i, j);
            }
        }
    }
    // A full table leaves its heap's order.
    m3SortKeys(world->contacts.pairKeys, NULL, world->contacts.pairCount);
}
