// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The narrow phase over a step's pairs: each pair's manifolds are made from
// its shapes' poses and take over what the old ones pushed by feature id, or
// are kept when nothing can have changed them. The contact of two hulls goes on
// from its last full test while they hardly move (kept_contact.c). Pairs are updated in pair
// order and each writes only its own places, so any split of the range is
// safe. The further manifolds are collected after that, in one serial pass.

#include "contact_update.h"

#include "allocator.h"
#include "contact_meet.h"
#include "further.h"
#include "kept_contact.h"
#include "narrowphase.h"
#include "parallel.h"

#include <float.h>
#include <string.h>

// The place of the first old key that is not below key.
static int32_t FirstOld(const uint64_t* oldKeys, int32_t oldCount, uint64_t key)
{
    int32_t lo = 0;
    int32_t hi = oldCount;
    while (lo < hi)
    {
        int32_t mid = (lo + hi) / 2;
        if (oldKeys[mid] < key)
        {
            lo = mid + 1;
        }
        else
        {
            hi = mid;
        }
    }
    return lo;
}

// The manifolds of one pair: the first and the further ones.
typedef struct Ways
{
    m3Manifold* way[1 + M3_MAX_FURTHER];
    int32_t count;
} Ways;

// What the pair pass reads and where it writes. Of a pair's own manifold
// each worker writes manifolds[i], of its further ones the places from
// M3_MAX_FURTHER * i on. The world's table of further ones is still that of
// the last step.
typedef struct PairPass
{
    m3World* world;
    const m3OldContacts* old;
    m3Manifold* found; // NULL in a world without ground in many pieces
    uint8_t* foundCounts;
    float dt;
} PairPass;

// What a pair had after the last step. None when it is new or touched
// nothing.
static Ways OldWays(const PairPass* pass, uint64_t key, int32_t old)
{
    Ways ways;
    ways.count = 0;
    if (old < 0)
    {
        return ways;
    }
    ways.way[ways.count++] = (m3Manifold*)&pass->old->manifolds[old];
    const m3Contacts* contacts = &pass->world->contacts;
    for (int32_t from = m3FirstFurther(contacts, key);
         from < contacts->furtherCount && contacts->furtherKeys[from] == key &&
         ways.count <= M3_MAX_FURTHER;
         ++from)
    {
        ways.way[ways.count++] = &contacts->furtherManifolds[from];
    }
    return ways;
}

// Takes back the pushes that stopped a blow: the next step starts without them.
static void ForgetSpent(const Ways* ways)
{
    for (int32_t w = 0; w < ways->count; ++w)
    {
        m3ManifoldPoint* first = &ways->way[w]->points[0];
        if ((first->flags & M3_PUSH_SPENT) != 0u)
        {
            m3ForgetImpulses(ways->way[w]);
            first->flags = (uint16_t)(first->flags & ~M3_PUSH_SPENT);
        }
    }
}

// The manifold that pushes most nearly as another one does, the earlier of
// equals.
static int32_t NearestWay(const Ways* ways, m3Vec3 normal)
{
    int32_t nearest = 0;
    float best = -FLT_MAX;
    for (int32_t w = 0; w < ways->count; ++w)
    {
        float along = m3Dot3(ways->way[w]->normal, normal);
        if (along > best)
        {
            best = along;
            nearest = w;
        }
    }
    return nearest;
}

// The push a point had in the last step, by its feature id: in the manifold
// nearest to its own, then in the others.
static void CarryPoint(m3ManifoldPoint* point, const Ways* old, int32_t nearest)
{
    for (int32_t w = 0; w < old->count; ++w)
    {
        int32_t at = w == 0 ? nearest : (w <= nearest ? w - 1 : w);
        const m3Manifold* from = old->way[at];
        for (int32_t o = 0; o < from->pointCount; ++o)
        {
            if (from->points[o].id == point->id)
            {
                point->normalImpulse = from->points[o].normalImpulse;
                point->flags |= 1; // persisted
                return;
            }
        }
    }
}

// Two normals this near each other push the same way.
static const float k_sameWay = 0.98f;

// Carries impulses forward. The friction goes with a manifold and not with
// its points: each old one hands it to the nearest new one, once. Between a
// pair's only manifolds it goes over whichever way they push.
static void CarryWays(const Ways* now, const Ways* old)
{
    for (int32_t w = 0; w < now->count && old->count > 0; ++w)
    {
        m3Manifold* m = now->way[w];
        int32_t nearest = old->count > 1 ? NearestWay(old, m->normal) : 0;
        for (int32_t k = 0; k < m->pointCount; ++k)
        {
            CarryPoint(&m->points[k], old, nearest);
        }
        const m3Manifold* from = old->way[nearest];
        bool only = now->count == 1 && old->count == 1;
        if (only ||
            (NearestWay(now, from->normal) == w && m3Dot3(from->normal, m->normal) > k_sameWay))
        {
            m->frictionImpulse = from->frictionImpulse;
            m->twistImpulse = from->twistImpulse;
            m->rollingImpulse = from->rollingImpulse;
        }
    }
}

// What two shapes touch now or, for the kinds that are looked for on their way,
// within the step. Which kind a pair is of comes first: most pairs of a ragdoll
// are of the others, and how fast they go need not be asked.
static m3Manifold Collide(m3World* world, int32_t shapeA, int32_t shapeB, float dt,
                          m3FurtherList* further)
{
    if (m3MayKeep(world->shapes.shapeType, world->shapes.shapeSensor, shapeA, shapeB) &&
        m3MayComeFar(world, shapeA, shapeB, dt))
    {
        return m3CollideOnTheWay(world, shapeA, shapeB, dt, further);
    }
    return m3CollidePair(world, shapeA, shapeB, further);
}

// A pair's manifolds from its shapes' poses and what they meet within the step,
// with what the old ones pushed.
static m3Manifold Rebuild(m3World* world, int32_t shapeA, int32_t shapeB, const Ways* old, float dt,
                          m3FurtherList* further)
{
    m3Manifold fresh = Collide(world, shapeA, shapeB, dt, further);
    if (fresh.pointCount > 0)
    {
        Ways now;
        now.way[0] = &fresh;
        now.count = 1;
        for (int32_t k = 0; further != NULL && k < further->count; ++k)
        {
            now.way[now.count++] = &further->manifolds[k];
        }
        CarryWays(&now, old);
    }
    return fresh;
}

// The contact of a pair that can touch in one direction only: gone on from its
// last full test where that can be, else tested anew. One that keeps its arms
// but not its normal takes the normal of a new test, as long as that has the
// same face. The test it now goes on from is written to test, which holds the
// last one.
static m3Manifold Renew(m3World* world, int32_t shapeA, int32_t shapeB, const Ways* old, float dt,
                        m3FullTest* test)
{
    m3Manifold kept;
    bool goesOn = old->count > 0 && m3KeepContact(world, shapeA, shapeB, test, old->way[0], &kept);
    if (goesOn && m3NormalStands(world, shapeA, shapeB, test))
    {
        return kept;
    }
    m3Manifold fresh = Rebuild(world, shapeA, shapeB, old, dt, NULL);
    if (goesOn && m3HasArea(&fresh) && m3Dot3(fresh.normal, old->way[0]->normal) > k_sameWay)
    {
        m3Manifold last = *old->way[0];
        last.normal = fresh.normal;
        if (m3KeepContact(world, shapeA, shapeB, test, &last, &kept))
        {
            return kept;
        }
    }
    *test = m3RecordFullTest(world, shapeA, shapeB, &fresh);
    return fresh;
}

// A pair keeps its manifolds (PairStill) when both bodies have sat still at
// one pose through two passes since anything about them last changed, and
// every point of the previous manifolds carried its impulse. A rebuild
// would then give the same bits again: the same poses, shapes, centers
// and materials give the same points, and carrying from those manifolds
// gives back their impulses and persisted flags. A pair new since the
// last pass, or one whose points did not all carry, rebuilds once more. So
// does one that had no room for all its manifolds.
// A voxel chunk's cells change under a still body, so its pairs always
// rebuild. A height field's contacts near its border also follow the
// fields beside it: whatever changes one of those restarts this field's
// body (m3RestartSeams).
M3_NODISCARD static bool BodiesStill(const m3World* world, int32_t shapeA, int32_t shapeB)
{
    const m3Bodies* b = &world->bodies;
    return b->stillPasses[world->shapes.shapeBody[shapeA]] >= 2 &&
           b->stillPasses[world->shapes.shapeBody[shapeB]] >= 2 &&
           world->shapes.shapeType[shapeA] != (uint8_t)m3_voxelChunkShape &&
           world->shapes.shapeType[shapeB] != (uint8_t)m3_voxelChunkShape;
}

// Whether a rebuild would give the bits of one of the pair's manifolds again,
// on still bodies.
M3_NODISCARD static bool AllCarried(const m3Manifold* previous)
{
    if ((previous->points[0].flags & M3_WAYS_LEFT_OUT) != 0u)
    {
        return false;
    }
    for (int32_t k = 0; k < previous->pointCount; ++k)
    {
        if ((previous->points[k].flags & 1u) == 0u)
        {
            return false;
        }
    }
    return true;
}

M3_NODISCARD static bool PairStill(const m3World* world, int32_t shapeA, int32_t shapeB,
                                   const Ways* previous)
{
    bool still = previous->count > 0 && BodiesStill(world, shapeA, shapeB);
    for (int32_t w = 0; w < previous->count && still; ++w)
    {
        still = AllCarried(previous->way[w]);
    }
    return still;
}

// Whether kept manifolds have the bits a rebuild gives, checked in every
// build with assertions; Release builds compile the check out, and the
// helpers with it.
#ifndef NDEBUG
// Whether two objects hold the same bytes: the same bits, a negative
// zero told from a positive one.
M3_NODISCARD static bool SameBytes(const void* a, const void* b, size_t size)
{
    const uint8_t* x = (const uint8_t*)a;
    const uint8_t* y = (const uint8_t*)b;
    for (size_t k = 0; k < size; ++k)
    {
        if (x[k] != y[k])
        {
            return false;
        }
    }
    return true;
}

M3_NODISCARD static bool KeptAsRenewed(m3World* world, int32_t shapeA, int32_t shapeB,
                                       const Ways* kept, m3FullTest test)
{
    m3Manifold renewed = Renew(world, shapeA, shapeB, kept, 0.0f, &test);
    return SameBytes(&renewed, kept->way[0], sizeof(renewed));
}

M3_NODISCARD static bool KeptAsRebuilt(m3World* world, int32_t shapeA, int32_t shapeB,
                                       const Ways* kept)
{
    m3Manifold room[M3_MAX_FURTHER];
    // Both are at rest, so the reach has nothing of the step in it.
    m3FurtherList further = {room, 0, M3_FURTHER_REACH};
    m3Manifold rebuilt = Rebuild(world, shapeA, shapeB, kept, 0.0f, &further);
    bool same =
        SameBytes(&rebuilt, kept->way[0], sizeof(rebuilt)) && further.count == kept->count - 1;
    for (int32_t w = 1; w < kept->count && same; ++w)
    {
        same = SameBytes(&room[w - 1], kept->way[w], sizeof(rebuilt));
    }
    return same;
}
#define ASSERT_RENEWED(world, a, b, kept, test)                                                    \
    M3_ASSERT(KeptAsRenewed((world), (a), (b), (kept), (test)))
#define ASSERT_REBUILT(world, a, b, kept) M3_ASSERT(KeptAsRebuilt((world), (a), (b), (kept)))
#else
#define ASSERT_RENEWED(world, a, b, kept, test) ((void)0)
#define ASSERT_REBUILT(world, a, b, kept)       ((void)0)
#endif

// A pair that can touch in one direction only: renewed, or kept as it is when
// it is still. old is its place after the last step, or -1.
static void UpdateOnly(const PairPass* pass, int32_t pair, uint64_t key, int32_t old)
{
    m3World* world = pass->world;
    int32_t shapeA = (int32_t)(key >> 32);
    int32_t shapeB = (int32_t)(key & 0xFFFFFFFFu);
    Ways previous;
    previous.count = old >= 0 ? 1 : 0;
    previous.way[0] = old >= 0 ? (m3Manifold*)&pass->old->manifolds[old] : NULL;
    ForgetSpent(&previous);
    m3FullTest* test = &world->contacts.tests[pair];
    if (old < 0)
    {
        memset(test, 0, sizeof(*test));
    }
    else if (pass->old->turned == NULL)
    {
        *test = world->contacts.stashTests[old];
    }
    if (old >= 0 && BodiesStill(world, shapeA, shapeB) && AllCarried(previous.way[0]))
    {
        ASSERT_RENEWED(world, shapeA, shapeB, &previous, *test);
        if (pass->old->turned == NULL)
        {
            world->contacts.manifolds[pair] = *previous.way[0];
        }
        return;
    }
    m3Manifold last;
    if (old >= 0 && pass->old->turned != NULL)
    {
        // The new manifold is written where the last one lies.
        last = *previous.way[0];
        previous.way[0] = &last;
    }
    world->contacts.manifolds[pair] = Renew(world, shapeA, shapeB, &previous, pass->dt, test);
}

// One pair in a world with ground in many pieces. A sensor only asks whether
// it touches, so it has no further manifolds.
static void UpdatePair(const PairPass* pass, int32_t pair, uint64_t key, int32_t old)
{
    m3World* world = pass->world;
    int32_t shapeA = (int32_t)(key >> 32);
    int32_t shapeB = (int32_t)(key & 0xFFFFFFFFu);
    const uint8_t* types = world->shapes.shapeType;
    const uint8_t* sensors = world->shapes.shapeSensor;
    pass->foundCounts[pair] = 0;
    if (!(m3ManyPieces(types[shapeA]) || m3ManyPieces(types[shapeB])) || sensors[shapeA] != 0 ||
        sensors[shapeB] != 0)
    {
        UpdateOnly(pass, pair, key, old);
        return;
    }
    memset(&world->contacts.tests[pair], 0, sizeof(m3FullTest));
    Ways previous = OldWays(pass, key, old);
    ForgetSpent(&previous);
    m3FurtherList further = {pass->found + (size_t)pair * M3_MAX_FURTHER, 0,
                             m3FurtherReach(world, shapeA, shapeB, pass->dt)};
    if (PairStill(world, shapeA, shapeB, &previous))
    {
        ASSERT_REBUILT(world, shapeA, shapeB, &previous);
        if (pass->old->turned == NULL)
        {
            world->contacts.manifolds[pair] = *previous.way[0];
        }
        for (int32_t w = 1; w < previous.count; ++w)
        {
            further.manifolds[further.count++] = *previous.way[w];
        }
    }
    else
    {
        m3Manifold last;
        if (previous.count > 0 && pass->old->turned != NULL)
        {
            // The new manifold is written where the last one lies.
            last = *previous.way[0];
            previous.way[0] = &last;
        }
        world->contacts.manifolds[pair] =
            Rebuild(world, shapeA, shapeB, &previous, pass->dt, &further);
    }
    pass->foundCounts[pair] = (uint8_t)further.count;
}

static void UpdateOne(const PairPass* pass, int32_t pair, uint64_t key, int32_t old)
{
    if (pass->found == NULL)
    {
        UpdateOnly(pass, pair, key, old);
    }
    else
    {
        UpdatePair(pass, pair, key, old);
    }
}

// The pairs of a list that is the last step's: each keeps its place, and what
// is still there is not even copied.
static void RenewInPlace(const PairPass* pass, int32_t begin, int32_t end)
{
    const m3Contacts* contacts = &pass->world->contacts;
    for (int32_t i = begin; i < end; ++i)
    {
        bool touched = contacts->manifolds[i].pointCount > 0;
        UpdateOne(pass, i, contacts->pairKeys[i], i);
        bool touches = contacts->manifolds[i].pointCount > 0;
        pass->old->turned[i] = (uint8_t)(touches == touched ? m3_turnNone
                                         : touches          ? m3_turnBegan
                                                            : m3_turnEnded);
    }
}

// Collects the further manifolds in pair order. When their table is full, or
// they and the pairs would be more than the pairs' own capacity, the pairs
// that come later keep their first one only.
static void GatherFurther(const PairPass* pass)
{
    m3Contacts* contacts = &pass->world->contacts;
    int32_t before = contacts->furtherCount;
    int32_t room = m3FurtherRoom(contacts, contacts->pairCount);
    int32_t count = 0;
    for (int32_t i = 0; i < contacts->pairCount; ++i)
    {
        for (int32_t k = 0; k < pass->foundCounts[i]; ++k)
        {
            if (count == room)
            {
                contacts->furtherDropped += 1;
                contacts->manifolds[i].points[0].flags |= M3_WAYS_LEFT_OUT;
                continue;
            }
            contacts->furtherKeys[count] = contacts->pairKeys[i];
            contacts->furtherManifolds[count++] = pass->found[(size_t)i * M3_MAX_FURTHER + k];
        }
    }
    contacts->furtherCount = count;
    m3FurtherClear(pass->world, count, before);
}

// Whether two poses are the same bits.
M3_NODISCARD static bool SamePose(const m3Transform* a, const m3Transform* b)
{
    uint64_t x[5];
    uint64_t y[5];
    _Static_assert(sizeof(a->p) + sizeof(a->q) == sizeof(x), "a pose is five words");
    memcpy(x, &a->p, sizeof(a->p));
    memcpy(x + 3, &a->q, sizeof(a->q));
    memcpy(y, &b->p, sizeof(b->p));
    memcpy(y + 3, &b->q, sizeof(b->q));
    return ((x[0] ^ y[0]) | (x[1] ^ y[1]) | (x[2] ^ y[2]) | (x[3] ^ y[3]) | (x[4] ^ y[4])) == 0;
}

// Before the pairs, serially: each body's run of passes still at one
// pose. A static or sleeping body at the same pose bits as at the last
// pass extends its run; any other body restarts it at this pose.
static void UpdateStillness(m3World* world)
{
    m3Bodies* b = &world->bodies;
    for (int32_t i = 0; i < b->bodyPool.maxIndex; ++i)
    {
        bool resting = b->types[i] == (uint8_t)m3_staticBody || b->awake[i] == 0;
        const m3Transform* pose = &b->transforms[i];
        if (resting && SamePose(pose, &b->stillPose[i]))
        {
            b->stillPasses[i] = (uint8_t)(b->stillPasses[i] < 2 ? b->stillPasses[i] + 1 : 2);
        }
        else
        {
            b->stillPasses[i] = 0;
            b->stillPose[i] = *pose;
        }
    }
}

// The task-function shim: the host calls back into the range worker. Each
// pair writes only its own places, so any split gives the same bits.
static void ContactTask(int32_t startIndex, int32_t endIndex, void* taskContext)
{
    const PairPass* pass = (const PairPass*)taskContext;
    const uint64_t* keys = pass->world->contacts.pairKeys;
    if (pass->old->turned != NULL)
    {
        RenewInPlace(pass, startIndex, endIndex);
        return;
    }
    // Both lists are in key order, so one walks along the other.
    const uint64_t* oldKeys = pass->old->keys;
    int32_t oldCount = pass->old->count;
    int32_t at = startIndex < endIndex ? FirstOld(oldKeys, oldCount, keys[startIndex]) : 0;
    for (int32_t i = startIndex; i < endIndex; ++i)
    {
        while (at < oldCount && oldKeys[at] < keys[i])
        {
            at += 1;
        }
        UpdateOne(pass, i, keys[i], at < oldCount && oldKeys[at] == keys[i] ? at : -1);
    }
}

int64_t m3ContactUpdateScratchBytes(int64_t pairs)
{
    return m3StackBytes(pairs, M3_MAX_FURTHER * (int64_t)sizeof(m3Manifold)) +
           m3StackBytes(pairs, 1);
}

m3Result m3UpdateContacts(m3World* world, const m3OldContacts* old, float dt)
{
    UpdateStillness(world);
    int32_t pairs = world->contacts.pairCount;
    PairPass pass = {world, old, NULL, NULL, dt};
    if (world->contacts.furtherKeys != NULL)
    {
        pass.found =
            (m3Manifold*)m3StackAlloc(&world->scratch, (pairs > 0 ? pairs : 1) * M3_MAX_FURTHER *
                                                           (int32_t)sizeof(m3Manifold));
        pass.foundCounts = (uint8_t*)m3StackAlloc(&world->scratch, pairs > 0 ? pairs : 1);
        if (pass.found == NULL || pass.foundCounts == NULL)
        {
            return m3_errorCapacity; // the world's sizing rules it out
        }
    }
    const int32_t least = 16;
    if (world->enqueueTask != NULL && pairs > least)
    {
        m3RunTasks(world, ContactTask, &pass, pairs, least);
    }
    else
    {
        ContactTask(0, pairs, &pass);
    }
    if (pass.found != NULL)
    {
        GatherFurther(&pass);
    }
    return m3_success;
}
