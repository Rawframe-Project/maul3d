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
#include "shape_bounds.h"
#include "shape_state.h"
#include "tree_rebuild.h"
#include "world_internal.h"

#include <string.h>

// A moved leaf is reinserted this far beyond its fresh bounds, so a
// slow body stays inside it for many steps. Only the tree shape and
// the candidate list see this margin; pairs are decided on the fresh
// bounds, so it moves no result.
#define M3_TREE_MARGIN 0.1

int64_t m3PairUpdateScratchBytes(int32_t shapeCapacity, int32_t pairCapacity)
{
    return m3StackBytes(shapeCapacity, (int64_t)sizeof(m3Aabb3d)) + m3StackBytes(shapeCapacity, 1) +
           m3TreeRebuildScratchBytes(shapeCapacity) +
           m3StackBytes(pairCapacity, (int64_t)sizeof(uint64_t)); // the sort's spare keys
}

uint32_t m3ProxyMask(const m3World* world, int32_t shape)
{
    uint8_t bodyType = world->bodies.types[world->shapes.shapeBody[shape]];
    uint8_t type = world->shapes.shapeType[shape];
    uint32_t kind =
        bodyType == (uint8_t)m3_staticBody
            ? M3_PROXY_STATIC
            : (bodyType == (uint8_t)m3_kinematicBody ? M3_PROXY_KINEMATIC : M3_PROXY_DYNAMIC);
    bool surface = type == (uint8_t)m3_meshShape || type == (uint8_t)m3_voxelChunkShape;
    return kind | (surface ? M3_PROXY_SURFACE : 0u);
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

static int Overlap(const m3Aabb3d* a, const m3Aabb3d* b)
{
    return a->lo[0] <= b->hi[0] && b->lo[0] <= a->hi[0] && a->lo[1] <= b->hi[1] &&
           b->lo[1] <= a->hi[1] && a->lo[2] <= b->hi[2] && b->lo[2] <= a->hi[2];
}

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

// A pair is hot when either endpoint is an awake dynamic
// body. Cold pairs (sleeping-sleeping, static-sleeping, plane-
// sleeping) cannot change until something wakes, so they ride the
// frozen buffer instead of being re-discovered every step.
static int PairHot(const m3World* world, int32_t i, int32_t j)
{
    // Kinematic bodies (characters, platforms) move without ever
    // sleeping: they are hot whenever awake, or a walker would glide
    // through a sleeping crate it had never met (the first cut said
    // "dynamic" here and five suites said otherwise).
    int32_t bodyI = world->shapes.shapeBody[i];
    int32_t bodyJ = world->shapes.shapeBody[j];
    if (world->bodies.types[bodyI] != (uint8_t)m3_staticBody && world->bodies.awake[bodyI] != 0)
    {
        return 1;
    }
    return world->bodies.types[bodyJ] != (uint8_t)m3_staticBody && world->bodies.awake[bodyJ] != 0;
}

// Adds a pair to the table. A full table keeps the lowest keys: it turns
// into a max-heap once, and from then on a lower key takes the highest
// one's place and the higher of the two is dropped. Which pairs are kept
// depends on the pair set alone, not on the order they are found in, so
// every walk and every task split keeps the same ones.
static void PushPair(m3World* world, uint64_t key)
{
    m3Contacts* contacts = &world->contacts;
    if (contacts->pairCount < contacts->pairCapacity)
    {
        contacts->pairKeys[contacts->pairCount++] = key;
        return;
    }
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

static void EmitPair(m3World* world, int32_t i, int32_t j)
{
    PushPair(world,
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
    if (!PairHot(ctx->world, ctx->self, other))
    {
        return true; // cold: rides the frozen buffer
    }
    // The stored leaf bounds are stale-but-containing (a leaf only
    // moves when its fresh bounds escape), so the tree can return a
    // SUPERSET of the true fat overlaps. Re-test with fresh bounds so
    // the pair list equals the brute-force referee STRUCTURALLY, not
    // by luck.
    m3Aabb3d fresh = FreshBounds(ctx->world, ctx->cache, ctx->cacheValid, other);
    if (!Overlap(&ctx->selfBounds, &fresh))
    {
        return true;
    }
    EmitPair(ctx->world, ctx->self, other);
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
    if (bp->candidateCount == world->contacts.pairCapacity)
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

// Emits the hot candidates whose fresh bounds overlap: the same pairs
// the direct pass finds.
static void EmitCandidates(m3World* world, m3Aabb3d* cache, uint8_t* cacheValid)
{
    const m3Broadphase* bp = &world->broadphase;
    for (int32_t k = 0; k < bp->candidateCount; ++k)
    {
        int32_t i = (int32_t)(bp->candidateKeys[k] >> 32);
        int32_t j = (int32_t)(bp->candidateKeys[k] & 0xFFFFFFFFu);
        // A destroy marks its shape moved, so no dead shape survives.
        M3_ASSERT(world->shapes.shapePool.alive[i] != 0 && world->shapes.shapePool.alive[j] != 0);
        if (!PairHot(world, i, j) || !m3PairAllowed(world, i, j))
        {
            continue; // cold pairs ride the frozen buffer
        }
        m3Aabb3d a = FreshBounds(world, cache, cacheValid, i);
        m3Aabb3d b = FreshBounds(world, cache, cacheValid, j);
        if (Overlap(&a, &b))
        {
            EmitPair(world, i, j);
        }
    }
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
}

// Files a key in the frozen buffer. A full buffer keeps the lowest keys,
// as the pair table does: it drops its dead keys and its duplicates
// first, then a key below its highest takes that one's place. Which keys
// it keeps then depends on the keys alone, not on the order a discovery
// meets them in, which follows the tree's shape.
static void FileFrozenKey(m3World* world, uint64_t key)
{
    m3Contacts* contacts = &world->contacts;
    if (contacts->sleepingPairCount == contacts->pairCapacity)
    {
        DropDeadFrozenKeys(world);
        SortFrozenKeys(world, NULL);
    }
    int32_t count = contacts->sleepingPairCount;
    if (count < contacts->pairCapacity)
    {
        contacts->sleepingPairKeys[contacts->sleepingPairCount++] = key;
        contacts->frozenDirty = 1;
        return;
    }
    // Full and sorted: find where the key belongs.
    uint64_t* keys = contacts->sleepingPairKeys;
    int32_t lo = 0;
    int32_t hi = count;
    while (lo < hi)
    {
        int32_t mid = lo + (hi - lo) / 2;
        if (keys[mid] < key)
        {
            lo = mid + 1;
        }
        else
        {
            hi = mid;
        }
    }
    if (lo < count && keys[lo] == key)
    {
        return; // already filed
    }
    contacts->pairsDropped += 1; // not carried while frozen
    if (lo == count || count == 0)
    {
        return; // above every kept key
    }
    memmove(keys + lo + 1, keys + lo, (size_t)(count - 1 - lo) * sizeof(uint64_t));
    keys[lo] = key; // the highest key falls off the end
}

typedef struct m3FreezeCtx
{
    m3World* world;
    m3Aabb3d selfBounds;
    int32_t self;
} m3FreezeCtx;

M3_NODISCARD static bool FreezeHit(int32_t other, void* context)
{
    m3FreezeCtx* ctx = (m3FreezeCtx*)context;
    if (other == ctx->self || !m3PairAllowed(ctx->world, ctx->self, other))
    {
        return true;
    }
    m3Aabb3d fresh = m3ShapeBounds(ctx->world, other);
    if (!Overlap(&ctx->selfBounds, &fresh))
    {
        return true;
    }
    int32_t i = ctx->self;
    uint64_t key = i < other ? (((uint64_t)i << 32) | (uint64_t)other)
                             : (((uint64_t)other << 32) | (uint64_t)i);
    FileFrozenKey(ctx->world, key);
    return true;
}

// The freeze step can CREATE tight overlaps (the solver pushes two
// bodies together in the very step their island falls asleep) that
// were never in any pair list. The sleep pass calls this for every
// body it just froze so the frozen buffer holds the true overlap
// set; the harvest dedupes. Without it the replay scrubber's seeks
// diverged: a restored world's full query saw pairs the linear run
// had never discovered.
static void DiscoverShapePairs(m3World* world, int32_t sh)
{
    if (world->broadphase.proxyIds[sh] != M3_TREE_NULL)
    {
        m3FreezeCtx ctx;
        ctx.world = world;
        ctx.self = sh;
        ctx.selfBounds = m3ShapeBounds(world, sh);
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
        FileFrozenKey(world, key);
    }
    world->contacts.frozenDirty = 1;
}

void m3FreezeDiscoverPairs(m3World* world, int32_t body)
{
    for (int32_t sh = world->bodies.bodyShapeHead[body]; sh >= 0; sh = world->shapes.shapeNext[sh])
    {
        if (world->shapes.shapePool.alive[sh] != 0)
        {
            DiscoverShapePairs(world, sh);
        }
    }
    world->contacts.frozenDirty = 1;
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
        DiscoverShapePairs(world, shape);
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
        if (Overlap(&ctx->selfBounds, &fresh))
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
        if (Overlap(&ctx->selfBounds, &fresh))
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

void m3ForgetShapePairs(m3World* world, int32_t shape)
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
        memset(&contacts->manifolds[i], 0, sizeof(m3Manifold));
    }
    if (contacts->pairIndexFresh == 0)
    {
        BuildPairIndex(world);
    }
    int32_t end = shape + 1 < world->shapes.shapeCapacity ? contacts->highStarts[shape + 1]
                                                          : contacts->pairCount;
    for (int32_t k = contacts->highStarts[shape]; k < end; ++k)
    {
        memset(&contacts->manifolds[contacts->pairsByHigh[k]], 0, sizeof(m3Manifold));
    }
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

// Moves a shape's leaf once its bounds have left the leaf's box. It goes in
// FAT, like creation does: a tight box would make every moving shape leave
// its own again the very next step (a remove, an insert, and a rebalance
// per shape per step), and approaching bodies could not pair until their
// exact boxes touched, without the speculative window the solver is built
// around.
static void RefreshProxy(m3World* world, int32_t shape, const m3Aabb3d* tight)
{
    int32_t proxy = world->broadphase.proxyIds[shape];
    if (m3TreeContains(&world->broadphase.tree, proxy, tight->lo, tight->hi))
    {
        return;
    }
    m3Aabb3d fat = *tight;
    for (int32_t k = 0; k < 3; ++k)
    {
        fat.lo[k] -= (double)M3_TREE_MARGIN;
        fat.hi[k] += (double)M3_TREE_MARGIN;
    }
    m3TreeMove(&world->broadphase.tree, proxy, fat.lo, fat.hi);
    world->broadphase.moved[shape] = 1;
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

void m3UpdatePairs(m3World* world)
{
    // Once a step, not after every move: a full walk per insert would
    // make large debug scenes quadratic.
    M3_ASSERT(m3TreeValidate(&world->broadphase.tree));
    DropDeadFrozenKeys(world);
    if (world->contacts.pairsFullQuery != 0)
    {
        // A restore invalidated the buffer: rebuild it as the pure
        // function it is of the CURRENT sleeping state, by running
        // the same discovery every freeze runs. Equality with the
        // linear run is by construction, not by bookkeeping.
        world->contacts.sleepingPairCount = 0;
        for (int32_t b = 0; b < world->bodies.bodyPool.maxIndex; ++b)
        {
            if (world->bodies.bodyPool.alive[b] != 0 &&
                world->bodies.types[b] != (uint8_t)m3_staticBody && world->bodies.awake[b] == 0)
            {
                m3FreezeDiscoverPairs(world, b);
            }
        }
        world->contacts.pairsFullQuery = 0;
    }
    // Both key buffers sort through one spare, which
    // m3PairUpdateScratchBytes counts.
    uint64_t* spare = (uint64_t*)m3StackAlloc(&world->scratch, world->contacts.pairCapacity *
                                                                   (int32_t)sizeof(uint64_t));
    SortFrozenKeys(world, spare);
    world->contacts.pairCount = 0;
    world->contacts.pairsHeaped = 0;
    int32_t maxShape = world->shapes.shapePool.maxIndex;

    // Fresh bounds, once per shape per step: the refresh,
    // the self query, and every hit re-test read this cache. Pure
    // memoization: the values are what computing each bound per
    // call gives, so the pair set cannot move by a bit. A short
    // scratch falls back to the direct computes, same values.
    m3Aabb3d* cache =
        (m3Aabb3d*)m3StackAlloc(&world->scratch, maxShape > 0 ? maxShape * (int32_t)sizeof(m3Aabb3d)
                                                              : (int32_t)sizeof(m3Aabb3d));
    uint8_t* cacheValid = (uint8_t*)m3StackAlloc(&world->scratch, maxShape > 0 ? maxShape : 1);
    if (cache == NULL || cacheValid == NULL)
    {
        cache = NULL; // both or neither: the fallback path stays whole
        cacheValid = NULL;
    }
    if (cache != NULL)
    {
        memset(cacheValid, 0, (size_t)(maxShape > 0 ? maxShape : 1));
        for (int32_t i = 0; i < maxShape; ++i)
        {
            // A sleeping body's shape has not moved since its
            // island froze; skip the prefill (lazy on first hit) and
            // the whole refresh walk below skips it too.
            if (world->shapes.shapePool.alive[i] != 0 &&
                world->broadphase.proxyIds[i] != M3_TREE_NULL &&
                world->bodies.awake[world->shapes.shapeBody[i]] != 0)
            {
                cache[i] = m3ShapeBounds(world, i);
                cacheValid[i] = 1;
            }
        }
    }

    // Refresh proxies in shape order: a leaf moves only when its tight
    // bounds escape the fat bounds, so the tree shape (and therefore
    // everything downstream) is a pure function of the op history.
    for (int32_t i = 0; i < maxShape; ++i)
    {
        if (world->shapes.shapePool.alive[i] == 0 ||
            world->broadphase.proxyIds[i] == M3_TREE_NULL ||
            world->bodies.awake[world->shapes.shapeBody[i]] == 0)
        {
            // A frozen body stays in its leaf: the step that froze it
            // brought the leaf along.
            continue;
        }
        m3Aabb3d tight = cache != NULL ? cache[i] : m3ShapeBounds(world, i);
        RefreshProxy(world, i, &tight);
    }

    m3RebuildWornTree(world);

    // Plane pass: infinite shapes pair with every allowed sphere.
    for (int32_t k = 0; k < world->shapes.planeCount; ++k)
    {
        int32_t p = world->shapes.planeShapes[k];
        for (int32_t s = 0; s < maxShape; ++s)
        {
            if (world->shapes.shapePool.alive[s] == 0 ||
                world->shapes.shapeType[s] == (uint8_t)m3_planeShape || !m3PairAllowed(world, p, s))
            {
                continue;
            }
            if (!PairHot(world, p, s))
            {
                continue; // cold: rides the frozen buffer
            }
            EmitPair(world, p, s);
        }
    }

    // Tree pass: the candidate list when it fits, else every awake
    // shape queries the tree directly. Both yield the same pairs.
    if (UpdateCandidates(world))
    {
        EmitCandidates(world, cache, cacheValid);
    }
    else
    {
        QueryAwakeShapes(world, cache, cacheValid);
    }

    // Merge the frozen buffer: only pairs that are STILL
    // cold and alive emit; the same walk compacts the buffer, so a
    // wake or a destroy needs no bookkeeping anywhere else. The
    // fresh passes emit only hot pairs, so the union is
    // duplicate-free.
    {
        int32_t w = 0;
        for (int32_t k = 0; k < world->contacts.sleepingPairCount; ++k)
        {
            uint64_t key = world->contacts.sleepingPairKeys[k];
            int32_t i = (int32_t)(key >> 32);
            int32_t j = (int32_t)(key & 0xFFFFFFFFu);
            if (world->shapes.shapePool.alive[i] == 0 || world->shapes.shapePool.alive[j] == 0 ||
                PairHot(world, i, j))
            {
                continue;
            }
            world->contacts.sleepingPairKeys[w++] = key;
            PushPair(world, key);
        }
        world->contacts.sleepingPairCount = w;
    }

    // One sort restores the canonical ascending order. Keys are
    // integers, so the order is the one any sort gives.
    m3SortKeys(world->contacts.pairKeys, spare, world->contacts.pairCount);
    world->contacts.pairIndexFresh = 0;
}

// The brute-force scan: the result the tree must match.
void m3UpdatePairsBruteForce(m3World* world)
{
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
                candidate = Overlap(&a, &b);
            }
            if (candidate)
            {
                EmitPair(world, i, j);
            }
        }
    }
    // A full table leaves its heap's order.
    m3SortKeys(world->contacts.pairKeys, NULL, world->contacts.pairCount);
}
