// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The search for a step's pairs: which two shapes may pair at all, and which
// of them have boxes that overlap. The boxes in the tree are fat, so the list
// of those that overlap there lasts for many steps, and each step tells the
// pairs from it with the fresh boxes. Where that list has no room every shape
// that moves asks the tree.

#include "pair_search.h"

#include "key_sort.h"
#include "parallel.h"
#include "shape_bounds.h"
#include "shape_state.h"
#include "world_internal.h"

#include <string.h>

// Fresh bounds of one shape for this step, memoized: a sleeping shape
// skipped the prefill and fills on first touch. Same function, same
// inputs, same bits as the prefill would have written; a short scratch
// (no cache) computes directly.
static m3Aabb3d FreshBounds(const m3World* world, m3Aabb3d* cache, uint8_t* cacheValid,
                            int32_t shape)
{
    if (cache == NULL)
    {
        return m3ShapeBounds(world, shape);
    }
    if (cacheValid[shape] == 0)
    {
        cache[shape] = m3ShapeBounds(world, shape);
        cacheValid[shape] = 1;
    }
    return cache[shape];
}

// The pair rule every part that pairs shapes asks: no self pairs, no
// disabled bodies, no static-static pairs, no sensor pairs, the filter
// and groups, and no jointed bodies unless the joint says otherwise.
bool m3PairAllowed(const m3World* world, int32_t i, int32_t j)
{
    int32_t bodyI = world->shapes.shapeBody[i];
    int32_t bodyJ = world->shapes.shapeBody[j];
    if (bodyI == bodyJ)
    {
        return false;
    }
    if (world->bodies.bodyEnabled[bodyI] == 0 || world->bodies.bodyEnabled[bodyJ] == 0)
    {
        return false; // disabled bodies vanish
    }
    if (world->bodies.types[bodyI] == (uint8_t)m3_staticBody &&
        world->bodies.types[bodyJ] == (uint8_t)m3_staticBody)
    {
        return false;
    }

    // Sensors do not sense other sensors.
    if (world->shapes.shapeSensor[i] != 0 && world->shapes.shapeSensor[j] != 0)
    {
        return false;
    }
    // Filters: a shared nonzero group overrides the bits,
    // positive forcing and negative forbidding; otherwise each
    // category must land in the other's mask.
    int32_t gi = world->shapes.shapeGroup[i];
    if (gi != 0 && gi == world->shapes.shapeGroup[j])
    {
        if (gi < 0)
        {
            return false;
        }
    }
    else if (!m3FilterPass(world->shapes.shapeCategory[i], world->shapes.shapeMask[i],
                           world->shapes.shapeCategory[j], world->shapes.shapeMask[j]))
    {
        return false;
    }
    // Jointed bodies skip contact unless the joint says otherwise
    // so chained links do not fight. Walk the shorter list.
    for (int32_t jt = world->joints.bodyJointHead[bodyI]; jt != -1;
         jt = world->joints.jointBodyA[jt] == bodyI ? world->joints.jointNextA[jt]
                                                    : world->joints.jointNextB[jt])
    {
        int32_t other = world->joints.jointBodyA[jt] == bodyI ? world->joints.jointBodyB[jt]
                                                              : world->joints.jointBodyA[jt];
        if (other == bodyJ && world->joints.jointConnectedCollision[jt] == 0)
        {
            return false;
        }
    }
    return true;
}

// Adds a pair to the table. A full table keeps the lowest keys: it turns
// into a max-heap once, and from then on a lower key takes the highest
// one's place and the higher of the two is dropped. Which pairs are kept
// depends on the pair set alone, not on the order they are found in, so
// every walk and every task split keeps the same ones.
void m3PushPairFull(m3World* world, uint64_t key)
{
    m3Contacts* contacts = &world->contacts;
    if (contacts->pairsHeaped == 0)
    {
        m3HeapKeys(contacts->pairKeys, contacts->pairCount);
        contacts->pairsHeaped = 1;
    }
    contacts->pairsDropped += 1;
    if (contacts->pairCount > 0 && key < contacts->pairKeys[0])
    {
        contacts->pairKeys[0] = key;
        m3SiftDownKey(contacts->pairKeys, contacts->pairCount, 0);
    }
}

void m3EmitPair(m3World* world, int32_t i, int32_t j)
{
    m3PushPair(world,
               i < j ? (((uint64_t)i << 32) | (uint64_t)j) : (((uint64_t)j << 32) | (uint64_t)i));
}

typedef struct m3QueryCtx
{
    m3World* world;
    m3Aabb3d* cache;     // per-step fresh bounds
    uint8_t* cacheValid; // sleepers fill lazily on first hit
    m3Aabb3d selfBounds;
    int32_t self;
} m3QueryCtx;

M3_NODISCARD static bool QueryHit(int32_t other, void* context)
{
    m3QueryCtx* ctx = (m3QueryCtx*)context;
    if (other == ctx->self)
    {
        return true;
    }
    // Emit each pair once. Both-awake pairs use the larger-index
    // rule (both directions get queried, one emits). Static and
    // sleeping shapes never query, so their awake partner emits
    // from EITHER side; the referee caught pair (sleeper, awake)
    // with the sleeper on the smaller index silently vanishing.
    if (other < ctx->self)
    {
        int32_t otherBody = ctx->world->shapes.shapeBody[other];
        int32_t otherQueries = ctx->world->bodies.types[otherBody] != (uint8_t)m3_staticBody &&
                               ctx->world->bodies.awake[otherBody] != 0;
        if (otherQueries)
        {
            return true; // the other side owns this emit
        }
    }
    if (!m3PairAllowed(ctx->world, ctx->self, other))
    {
        return true;
    }
    if (!m3PairHot(ctx->world, ctx->self, other))
    {
        return true; // cold: rides the frozen buffer
    }
    // The stored leaf bounds are stale-but-containing (a leaf only
    // moves when its fresh bounds escape), so the tree can return a
    // SUPERSET of the true fat overlaps. Re-test with fresh bounds so
    // the pair list equals the brute-force referee STRUCTURALLY, not
    // by luck.
    m3Aabb3d fresh = FreshBounds(ctx->world, ctx->cache, ctx->cacheValid, other);
    if (!m3BoundsOverlap(&ctx->selfBounds, &fresh))
    {
        return true;
    }
    m3EmitPair(ctx->world, ctx->self, other);
    return true;
}

// The direct tree pass: each awake shape queries the tree; the j > i
// rule emits every overlap exactly once. A static shape only ever
// pairs hot with an awake one, which finds it from its side.
static void QueryAwakeShapes(m3World* world, m3Aabb3d* cache, uint8_t* cacheValid)
{
    for (int32_t i = 0; i < world->shapes.shapePool.maxIndex; ++i)
    {
        if (world->shapes.shapePool.alive[i] == 0 || world->broadphase.proxyIds[i] == M3_TREE_NULL)
        {
            continue;
        }
        if (world->bodies.types[world->shapes.shapeBody[i]] == (uint8_t)m3_staticBody ||
            world->bodies.awake[world->shapes.shapeBody[i]] == 0)
        {
            continue; // a static or frozen shape discovers nothing new
        }
        m3QueryCtx ctx;
        ctx.world = world;
        ctx.cache = cache;
        ctx.cacheValid = cacheValid;
        ctx.selfBounds = FreshBounds(world, cache, cacheValid, i);
        ctx.self = i;
        m3TreeQuery(&world->broadphase.tree, ctx.selfBounds.lo, ctx.selfBounds.hi, QueryHit, &ctx);
    }
}

typedef struct m3CandidateCtx
{
    m3World* world;
    int32_t self;
    int32_t overflow;
} m3CandidateCtx;

M3_NODISCARD static bool CandidateHit(int32_t other, void* context)
{
    m3CandidateCtx* ctx = (m3CandidateCtx*)context;
    m3World* world = ctx->world;
    m3Broadphase* bp = &world->broadphase;
    if (other == ctx->self || (bp->moved[other] != 0 && other < ctx->self))
    {
        return true; // itself, or a pair the other mover already added
    }
    if (world->bodies.types[world->shapes.shapeBody[other]] == (uint8_t)m3_staticBody &&
        world->bodies.types[world->shapes.shapeBody[ctx->self]] == (uint8_t)m3_staticBody)
    {
        return true;
    }
    if (bp->candidateCount == M3_CANDIDATES_PER_PAIR * world->contacts.pairCapacity)
    {
        ctx->overflow = 1;
        return false;
    }
    int32_t i = ctx->self;
    uint64_t key = i < other ? (((uint64_t)i << 32) | (uint64_t)other)
                             : (((uint64_t)other << 32) | (uint64_t)i);
    bp->candidateKeys[bp->candidateCount++] = key;
    return true;
}

// Brings the candidate list up to date: every pair of tree leaves that
// overlap, static-static aside. A leaf changes only when it moves, so
// only pairs touching a moved leaf are dropped and requeried, and a
// body resting inside its leaf costs no query at all. Returns 0 when
// the list does not fit; the next update then starts over.
static int UpdateCandidates(m3World* world)
{
    m3Broadphase* bp = &world->broadphase;
    int32_t maxShape = world->shapes.shapePool.maxIndex;
    if (bp->candidatesFresh == 0)
    {
        bp->candidateCount = 0;
        memset(bp->moved, 1, (size_t)world->shapes.shapeCapacity);
    }
    else if (memchr(bp->moved, 1, (size_t)world->shapes.shapeCapacity) == NULL)
    {
        return 1; // no leaf changed: the list stands
    }
    int32_t kept = 0;
    for (int32_t k = 0; k < bp->candidateCount; ++k)
    {
        uint64_t key = bp->candidateKeys[k];
        if (bp->moved[key >> 32] == 0 && bp->moved[key & 0xFFFFFFFFu] == 0)
        {
            bp->candidateKeys[kept++] = key;
        }
    }
    bp->candidateCount = kept;
    int fits = 1;
    for (int32_t i = 0; i < maxShape && fits; ++i)
    {
        if (bp->moved[i] == 0 || world->shapes.shapePool.alive[i] == 0 ||
            bp->proxyIds[i] == M3_TREE_NULL)
        {
            continue;
        }
        const m3TreeNode* leaf = &bp->tree.nodes[bp->proxyIds[i]];
        uint32_t targets = (leaf->mask & M3_PROXY_STATIC) != 0
                               ? (M3_PROXY_KINEMATIC | M3_PROXY_DYNAMIC)
                               : 0xFFFFFFFFu;
        m3CandidateCtx ctx = {world, i, 0};
        m3TreeQueryMask(&bp->tree, leaf->lo, leaf->hi, targets, CandidateHit, &ctx);
        fits = ctx.overflow == 0;
    }
    memset(bp->moved, 0, (size_t)world->shapes.shapeCapacity);
    bp->candidatesFresh = (uint8_t)fits;
    return fits;
}

typedef struct CandidateTask
{
    const m3World* world;
    const m3Aabb3d* cache;
    const uint8_t* cacheValid;
    uint8_t* emits; // per candidate
} CandidateTask;

// The bounds of a shape for a task, which fills no cache.
static m3Aabb3d SharedBounds(const CandidateTask* task, int32_t shape)
{
    return task->cache != NULL && task->cacheValid[shape] != 0 ? task->cache[shape]
                                                               : m3ShapeBounds(task->world, shape);
}

// Marks the hot candidates whose fresh bounds overlap: the same pairs the
// direct pass finds. Cold pairs ride the frozen buffer.
static void MarkCandidates(int32_t begin, int32_t end, void* context)
{
    const CandidateTask* task = (const CandidateTask*)context;
    const m3World* world = task->world;
    for (int32_t k = begin; k < end; ++k)
    {
        uint64_t key = world->broadphase.candidateKeys[k];
        int32_t i = (int32_t)(key >> 32);
        int32_t j = (int32_t)(key & 0xFFFFFFFFu);
        // A destroy marks its shape moved, so no dead shape survives.
        M3_ASSERT(world->shapes.shapePool.alive[i] != 0 && world->shapes.shapePool.alive[j] != 0);
        task->emits[k] = 0;
        if (m3PairHot(world, i, j))
        {
            m3Aabb3d a = SharedBounds(task, i);
            m3Aabb3d b = SharedBounds(task, j);
            task->emits[k] = m3BoundsOverlap(&a, &b) && m3PairAllowed(world, i, j) ? 1 : 0;
        }
    }
}

// The same in one pass, for a world without the host's tasks or with little to
// do, which keeps the bounds of a sleeping shape it had to make.
static void EmitInOnePass(m3World* world, m3Aabb3d* cache, uint8_t* cacheValid)
{
    const m3Broadphase* bp = &world->broadphase;
    for (int32_t k = 0; k < bp->candidateCount; ++k)
    {
        int32_t i = (int32_t)(bp->candidateKeys[k] >> 32);
        int32_t j = (int32_t)(bp->candidateKeys[k] & 0xFFFFFFFFu);
        M3_ASSERT(world->shapes.shapePool.alive[i] != 0 && world->shapes.shapePool.alive[j] != 0);
        if (!m3PairHot(world, i, j))
        {
            continue;
        }
        m3Aabb3d a = FreshBounds(world, cache, cacheValid, i);
        m3Aabb3d b = FreshBounds(world, cache, cacheValid, j);
        if (m3BoundsOverlap(&a, &b) && m3PairAllowed(world, i, j))
        {
            m3PushPair(world, bp->candidateKeys[k]);
        }
    }
}

static void EmitCandidates(m3World* world, m3Aabb3d* cache, uint8_t* cacheValid)
{
    int32_t count = world->broadphase.candidateCount;
    CandidateTask task = {world, cache, cacheValid, NULL};
    const int32_t least = 256;
    if (world->enqueueTask != NULL && count > 4 * least)
    {
        task.emits = (uint8_t*)m3StackAlloc(&world->scratch, count);
    }
    if (task.emits == NULL)
    {
        EmitInOnePass(world, cache, cacheValid);
        return;
    }
    // Marked on the tasks, then added in their order.
    m3RunTasks(world, MarkCandidates, &task, count, least);
    for (int32_t k = 0; k < count; ++k)
    {
        if (task.emits[k] != 0)
        {
            m3PushPair(world, world->broadphase.candidateKeys[k]);
        }
    }
}

typedef struct BoundsTask
{
    const m3World* world;
    m3Aabb3d* cache;
    uint8_t* cacheValid;
} BoundsTask;

static void BoundsRange(int32_t begin, int32_t end, void* context)
{
    const BoundsTask* task = (const BoundsTask*)context;
    const m3World* world = task->world;
    for (int32_t i = begin; i < end; ++i)
    {
        // A sleeping body's shape has not moved since its island froze: its
        // bounds are made when something asks for them.
        bool wanted = world->shapes.shapePool.alive[i] != 0 &&
                      world->broadphase.proxyIds[i] != M3_TREE_NULL &&
                      world->bodies.awake[world->shapes.shapeBody[i]] != 0;
        task->cacheValid[i] = wanted ? 1 : 0;
        if (wanted)
        {
            task->cache[i] = m3ShapeBounds(world, i);
        }
    }
}

void m3FillBounds(m3World* world, m3Aabb3d* cache, uint8_t* cacheValid)
{
    BoundsTask task = {world, cache, cacheValid};
    int32_t shapes = world->shapes.shapePool.maxIndex;
    const int32_t least = 128;
    if (world->enqueueTask != NULL && shapes > 4 * least)
    {
        m3RunTasks(world, BoundsRange, &task, shapes, least);
    }
    else
    {
        BoundsRange(0, shapes, &task);
    }
}

int64_t m3PairSearchScratchBytes(int32_t pairCapacity)
{
    return m3StackBytes((int64_t)M3_CANDIDATES_PER_PAIR * pairCapacity, 1);
}

// Whether any body is awake and can move: without one no pair is hot.
M3_NODISCARD static bool AnyMoves(const m3World* world)
{
    for (int32_t b = 0; b < world->bodies.bodyPool.maxIndex; ++b)
    {
        if (world->bodies.awake[b] != 0 && world->bodies.types[b] != (uint8_t)m3_staticBody &&
            world->bodies.bodyPool.alive[b] != 0)
        {
            return true;
        }
    }
    return false;
}

void m3FindTreePairs(m3World* world, m3Aabb3d* cache, uint8_t* cacheValid)
{
    if (!AnyMoves(world))
    {
        return; // the leaves that changed stay marked
    }
    // The candidate list when it fits, else every awake shape queries the tree
    // directly. Both yield the same pairs.
    if (UpdateCandidates(world))
    {
        EmitCandidates(world, cache, cacheValid);
    }
    else
    {
        QueryAwakeShapes(world, cache, cacheValid);
    }
}
