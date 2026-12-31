// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The search for a step's pairs: which two shapes may pair at all, and which
// of them have boxes that overlap. The boxes in the tree are fat, so the list
// of those that overlap there lasts for many steps, and each step tells the
// pairs from it with the fresh boxes. Where that list has no room every shape
// that moves asks the tree.

#include "pair_search.h"

#include "fpenv.h"
#include "key_sort.h"
#include "moving.h"
#include "parallel.h"
#include "shape_bounds.h"
#include "shape_state.h"
#include "world_internal.h"

#include <string.h>

// What filled says of a shape: its bounds are there, and it goes further in the
// step than a contact holds bodies apart, taken for two that do so together.
enum
{
    k_filled = 1,
    k_fast = 2
};

// How far a hull's body goes in the step; the other shapes are not looked for
// on their way.
static m3Vec3 WayOf(const m3World* world, int32_t shape, float dt)
{
    m3Vec3 v = world->bodies.linearVelocities[world->shapes.shapeBody[shape]];
    return world->shapes.shapeType[shape] == (uint8_t)m3_hullShape ? m3MulSV3(dt, v)
                                                                   : (m3Vec3){0.0f, 0.0f, 0.0f};
}

// Takes a way into a box, or out of it again with a sign of -1: as far along
// each axis as a contact holds what it meets there (contact_meet.c).
static void GrowAlong(m3Aabb3d* box, m3Vec3 way, double sign)
{
    const float along[3] = {way.x, way.y, way.z};
    for (int32_t k = 0; k < 3; ++k)
    {
        box->lo[k] += sign * (double)m3MaxF(m3MinF(along[k], 0.0f), -M3_MEET_REACH);
        box->hi[k] += sign * (double)m3MinF(m3MaxF(along[k], 0.0f), M3_MEET_REACH);
    }
}

// Whether two shapes meet by the way of the one against the other, from their
// fresh boxes, which each have their own way in them. Bodies that go fast side by
// side do not, or a stack that is carried along would pair each of its boxes with
// all that lie ahead of it.
M3_NODISCARD static M3_NOINLINE bool MeetOnTheWay(const m3World* world, float dt, int32_t i,
                                                  int32_t j, const m3Aabb3d* ofI,
                                                  const m3Aabb3d* ofJ)
{
    m3Aabb3d a = *ofI;
    m3Aabb3d b = *ofJ;
    m3Vec3 wayI = WayOf(world, i, dt);
    m3Vec3 wayJ = WayOf(world, j, dt);
    GrowAlong(&a, wayI, -1.0);
    GrowAlong(&b, wayJ, -1.0);
    if (world->shapes.shapeType[i] == world->shapes.shapeType[j]) // only hulls have a way
    {
        GrowAlong(&a, m3Sub3(wayI, wayJ), 1.0);
    }
    return m3BoundsOverlap(&a, &b);
}

// Whether two shapes may meet in the step. Only for those that go far is their
// own way more than what a contact holds them apart anyway. Each pair the tree
// finds comes through here, so the slow part stays out of the callers.
M3_NODISCARD static inline bool MayMeet(const m3World* world, const m3PairScan* scan, int32_t i,
                                        int32_t j, const m3Aabb3d* a, const m3Aabb3d* b)
{
    bool fast = scan->filled[i] == k_fast || scan->filled[j] == k_fast;
    return m3BoundsOverlap(a, b) && (!fast || MeetOnTheWay(world, scan->dt, i, j, a, b));
}

// Fresh bounds of one shape for this step: a shape that stands or sleeps is
// filled in when something first asks.
static const m3Aabb3d* FreshBounds(const m3World* world, m3PairScan* scan, int32_t shape)
{
    if (scan->filled[shape] == 0)
    {
        scan->bounds[shape] = m3ShapeBounds(world, shape);
        scan->filled[shape] = k_filled;
    }
    return &scan->bounds[shape];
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
    m3PairScan* scan;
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
    const m3Aabb3d* fresh = FreshBounds(ctx->world, ctx->scan, other);
    if (!MayMeet(ctx->world, ctx->scan, ctx->self, other, &ctx->selfBounds, fresh))
    {
        return true;
    }
    m3EmitPair(ctx->world, ctx->self, other);
    return true;
}

// The direct tree pass: each shape that moves queries the tree; the j > i
// rule emits every overlap exactly once. A static shape only ever
// pairs hot with an awake one, which finds it from its side.
static void QueryMovingShapes(m3World* world, m3PairScan* scan)
{
    for (int32_t k = 0; k < scan->movingCount; ++k)
    {
        int32_t i = scan->moving[k];
        m3QueryCtx ctx = {world, scan, scan->bounds[i], i};
        m3TreeQuery(&world->broadphase.tree, ctx.selfBounds.lo, ctx.selfBounds.hi, QueryHit, &ctx);
    }
}

typedef struct m3CandidateCtx
{
    const m3World* world;
    int32_t self;
    int32_t overflow;
    uint64_t* keys; // where the pairs go
    int32_t count;
    int32_t room;
} m3CandidateCtx;

M3_NODISCARD static bool CandidateHit(int32_t other, void* context)
{
    m3CandidateCtx* ctx = (m3CandidateCtx*)context;
    const m3World* world = ctx->world;
    const m3Broadphase* bp = &world->broadphase;
    if (other == ctx->self || (bp->moved[other] != 0 && other < ctx->self))
    {
        return true; // itself, or a pair the other mover already added
    }
    if (world->bodies.types[world->shapes.shapeBody[other]] == (uint8_t)m3_staticBody &&
        world->bodies.types[world->shapes.shapeBody[ctx->self]] == (uint8_t)m3_staticBody)
    {
        return true;
    }
    if (ctx->count == ctx->room)
    {
        ctx->overflow = 1;
        return false;
    }
    int32_t i = ctx->self;
    uint64_t key = i < other ? (((uint64_t)i << 32) | (uint64_t)other)
                             : (((uint64_t)other << 32) | (uint64_t)i);
    ctx->keys[ctx->count++] = key;
    return true;
}

// The first shape from i on whose leaf has changed, or end.
static int32_t NextMoved(const m3Broadphase* bp, int32_t i, int32_t end)
{
    const void* at = i < end ? memchr(bp->moved + i, 1, (size_t)(end - i)) : NULL;
    return at != NULL ? (int32_t)((const uint8_t*)at - bp->moved) : end;
}

// Finds the candidates of a shape whose leaf has changed. False when there are
// more than room.
M3_NODISCARD static bool QueryLeaf(const m3World* world, int32_t shape, uint64_t* keys,
                                   int32_t room, int32_t* count)
{
    const m3Broadphase* bp = &world->broadphase;
    const m3TreeNode* leaf = &bp->tree.nodes[bp->proxyIds[shape]];
    uint32_t targets =
        (leaf->mask & M3_PROXY_STATIC) != 0 ? (M3_PROXY_KINEMATIC | M3_PROXY_DYNAMIC) : 0xFFFFFFFFu;
    m3CandidateCtx ctx = {world, shape, 0, keys, 0, room};
    m3TreeQueryMask(&bp->tree, leaf->lo, leaf->hi, targets, CandidateHit, &ctx);
    *count = ctx.count;
    return ctx.overflow == 0;
}

// Adds what the shapes from the list find, one after the other. False when
// the candidates do not fit.
M3_NODISCARD static bool QueryInOrder(m3World* world, const int32_t* shapes, int32_t count)
{
    m3Broadphase* bp = &world->broadphase;
    int32_t capacity = M3_CANDIDATES_PER_PAIR * world->contacts.pairCapacity;
    for (int32_t k = 0; k < count; ++k)
    {
        int32_t found;
        if (!QueryLeaf(world, shapes[k], bp->candidateKeys + bp->candidateCount,
                       capacity - bp->candidateCount, &found))
        {
            return false;
        }
        bp->candidateCount += found;
    }
    return true;
}

typedef struct LeafTask
{
    const m3World* world;
    const int32_t* shapes;
    uint64_t* slots; // a run of each shape's own: how many it found, then their keys
    int32_t each;
} LeafTask;

#define FOUND_TOO_MANY UINT64_MAX

static void LeafRange(int32_t begin, int32_t end, void* context)
{
    const LeafTask* task = (const LeafTask*)context;
    for (int32_t k = begin; k < end; ++k)
    {
        uint64_t* slot = task->slots + (int64_t)k * task->each;
        int32_t found;
        bool fits = QueryLeaf(task->world, task->shapes[k], slot + 1, task->each - 1, &found);
        slot[0] = fits ? (uint64_t)found : FOUND_TOO_MANY;
    }
}

// The same on the workers, who write into the room behind the list, a run for
// each shape. One that finds more than its run holds asks again afterwards.
// The list is the same set of keys either way, and it is sorted next.
M3_NODISCARD static bool QueryMoved(m3World* world, int32_t* shapes, int32_t count)
{
    m3Broadphase* bp = &world->broadphase;
    const int32_t least = 128;
    const int32_t most = 32;
    int32_t room = M3_CANDIDATES_PER_PAIR * world->contacts.pairCapacity - bp->candidateCount;
    int32_t each = count > 0 && room / count < most ? room / count : most;
    if (world->enqueueTask == NULL || count <= 4 * least || each < most / 4)
    {
        return QueryInOrder(world, shapes, count);
    }
    LeafTask task = {world, shapes, bp->candidateKeys + bp->candidateCount, each};
    m3RunTasks(world, LeafRange, &task, count, least);
    int32_t again = 0;
    for (int32_t k = 0; k < count; ++k)
    {
        const uint64_t* slot = task.slots + (int64_t)k * each;
        if (slot[0] == FOUND_TOO_MANY)
        {
            shapes[again++] = shapes[k];
            continue;
        }
        int32_t found = (int32_t)slot[0];
        memmove(bp->candidateKeys + bp->candidateCount, slot + 1, (size_t)found * sizeof(uint64_t));
        bp->candidateCount += found;
    }
    return QueryInOrder(world, shapes, again);
}

// Sorts the candidates from kept on into those before, which are sorted: then
// the pairs come out in their order and cost no sort. The room behind the list
// is the second buffer; without enough of it the list stays as it is, and the
// pairs are sorted.
static void SortNewCandidates(m3World* world, int32_t kept)
{
    m3Broadphase* bp = &world->broadphase;
    int32_t added = bp->candidateCount - kept;
    int32_t room = M3_CANDIDATES_PER_PAIR * world->contacts.pairCapacity - bp->candidateCount;
    if (added > 0 && added <= room)
    {
        uint64_t* spare = bp->candidateKeys + bp->candidateCount;
        m3SortKeys(bp->candidateKeys + kept, spare, added);
        m3MergeKeys(bp->candidateKeys, spare, kept, bp->candidateCount);
    }
}

// Brings the candidate list up to date: every pair of tree leaves that
// overlap, static-static aside. A leaf changes only when it moves, so
// only pairs touching a moved leaf are dropped and requeried, and a
// body resting inside its leaf costs no query at all. False when
// the list does not fit; the next update then starts over.
M3_NODISCARD static bool UpdateCandidates(m3World* world)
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
        return true; // no leaf changed: the list stands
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
    int32_t top = world->scratch.top;
    int32_t* shapes =
        (int32_t*)m3StackAlloc(&world->scratch, (maxShape + 1) * (int32_t)sizeof(int32_t));
    int32_t moved = 0;
    for (int32_t i = NextMoved(bp, 0, maxShape); i < maxShape && shapes != NULL;
         i = NextMoved(bp, i + 1, maxShape))
    {
        if (world->shapes.shapePool.alive[i] != 0 && bp->proxyIds[i] != M3_TREE_NULL)
        {
            shapes[moved++] = i;
        }
    }
    bool fits = shapes != NULL && QueryMoved(world, shapes, moved);
    world->scratch.top = top; // the list is spent
    SortNewCandidates(world, kept);
    memset(bp->moved, 0, (size_t)world->shapes.shapeCapacity);
    bp->candidatesFresh = fits ? 1 : 0;
    return fits;
}

typedef struct CandidateTask
{
    const m3World* world;
    const m3PairScan* scan;
    uint8_t* emits; // per candidate
} CandidateTask;

// The bounds of a shape for a task, which fills none in.
static m3Aabb3d SharedBounds(const CandidateTask* task, int32_t shape)
{
    return task->scan->filled[shape] != 0 ? task->scan->bounds[shape]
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
            bool near = MayMeet(world, task->scan, i, j, &a, &b);
            task->emits[k] = near && m3PairAllowed(world, i, j) ? 1 : 0;
        }
    }
}

// The same in one pass, for a world without the host's tasks or with little to
// do, which keeps the bounds of a sleeping shape it had to make.
static void EmitInOnePass(m3World* world, m3PairScan* scan)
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
        const m3Aabb3d* a = FreshBounds(world, scan, i);
        const m3Aabb3d* b = FreshBounds(world, scan, j);
        if (MayMeet(world, scan, i, j, a, b) && m3PairAllowed(world, i, j))
        {
            m3PushPair(world, bp->candidateKeys[k]);
        }
    }
}

static void EmitCandidates(m3World* world, m3PairScan* scan)
{
    int32_t count = world->broadphase.candidateCount;
    CandidateTask task = {world, scan, NULL};
    const int32_t least = 256;
    if (world->enqueueTask != NULL && count > 4 * least)
    {
        task.emits = (uint8_t*)m3StackAlloc(&world->scratch, count);
    }
    if (task.emits == NULL)
    {
        EmitInOnePass(world, scan);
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

// Marks the shapes of the tree that an awake body carries along, body by body,
// then lists them in ascending order. What stands costs the marks alone, eight
// at a time.
static void ListMoving(const m3World* world, m3PairScan* scan)
{
    int32_t shapes = world->shapes.shapePool.maxIndex;
    memset(scan->filled, 0, (size_t)shapes);
    M3_EACH_MOVING(world, b, 0, world->bodies.bodyPool.maxIndex)
    {
        if (world->bodies.awake[b] == 0)
        {
            continue;
        }
        for (int32_t s = world->bodies.bodyShapeHead[b]; s != -1; s = world->shapes.shapeNext[s])
        {
            scan->filled[s] = world->broadphase.proxyIds[s] != M3_TREE_NULL ? 1 : 0;
        }
    }
    int32_t count = 0;
    for (int32_t at = 0; at < shapes; at += 8)
    {
        uint64_t marks = 0;
        int32_t end = shapes - at < 8 ? shapes - at : 8;
        memcpy(&marks, scan->filled + at, (size_t)end);
        for (int32_t k = 0; marks != 0 && k < end; ++k)
        {
            scan->moving[count] = at + k;
            count += scan->filled[at + k];
        }
    }
    scan->movingCount = count;
}

typedef struct BoundsTask
{
    const m3World* world;
    m3PairScan* scan;
} BoundsTask;

// A hull's box also takes in the way its body goes in the step.
static void FillOnTheWay(const m3World* world, m3PairScan* scan, int32_t shape)
{
    m3Vec3 way = WayOf(world, shape, scan->dt);
    m3Aabb3d box = m3ShapeBounds(world, shape);
    GrowAlong(&box, way, 1.0);
    scan->bounds[shape] = box;
    bool fast = 2.0f * m3Dot3(way, way) > M3_AABB_MARGIN * M3_AABB_MARGIN;
    scan->filled[shape] = fast ? k_fast : k_filled;
}

static void BoundsRange(int32_t begin, int32_t end, void* context)
{
    const BoundsTask* task = (const BoundsTask*)context;
    for (int32_t k = begin; k < end; ++k)
    {
        FillOnTheWay(task->world, task->scan, task->scan->moving[k]);
    }
}

bool m3BeginPairScan(m3World* world, float dt, m3PairScan* scan)
{
    int32_t shapes = world->shapes.shapePool.maxIndex;
    int32_t room = shapes > 0 ? shapes : 1;
    scan->bounds = (m3Aabb3d*)m3StackAlloc(&world->scratch, room * (int32_t)sizeof(m3Aabb3d));
    scan->filled = (uint8_t*)m3StackAlloc(&world->scratch, room);
    // One more: the list is written ahead of its count.
    scan->moving = (int32_t*)m3StackAlloc(&world->scratch, (room + 1) * (int32_t)sizeof(int32_t));
    if (scan->bounds == NULL || scan->filled == NULL || scan->moving == NULL)
    {
        return false;
    }
    ListMoving(world, scan);
    scan->dt = dt;
    BoundsTask task = {world, scan};
    const int32_t least = 128;
    if (world->enqueueTask != NULL && scan->movingCount > 4 * least)
    {
        m3RunTasks(world, BoundsRange, &task, scan->movingCount, least);
    }
    else
    {
        BoundsRange(0, scan->movingCount, &task);
    }
    return true;
}

int64_t m3PairSearchScratchBytes(int32_t shapeCapacity, int32_t pairCapacity)
{
    int64_t list = m3StackBytes((int64_t)shapeCapacity + 1, (int64_t)sizeof(int32_t));
    int64_t emits = m3StackBytes((int64_t)M3_CANDIDATES_PER_PAIR * pairCapacity, 1);
    // The list of the shapes that move, and then that of the leaves that have
    // changed, which is spent before the marks of the candidates are made.
    return m3StackBytes(shapeCapacity, (int64_t)sizeof(m3Aabb3d)) + m3StackBytes(shapeCapacity, 1) +
           list + (list > emits ? list : emits);
}

void m3FindTreePairs(m3World* world, m3PairScan* scan)
{
    if (scan->movingCount == 0)
    {
        return; // the leaves that changed stay marked
    }
    // The candidate list when it fits, else every awake shape queries the tree
    // directly, as it does when few move: to go through the list would cost more. Both
    // yield the same pairs. The leaves that changed meanwhile stay marked for the list.
    const int32_t aQuery = 64; // what one costs, in candidates looked at
    bool few = scan->movingCount < world->broadphase.candidateCount / aQuery;
    if (!few && UpdateCandidates(world))
    {
        EmitCandidates(world, scan);
    }
    else
    {
        QueryMovingShapes(world, scan);
    }
}
