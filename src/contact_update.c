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
#include "moving.h"
#include "narrowphase.h"
#include "parallel.h"

#include <float.h>
#include <string.h>

// The manifolds of one pair: the first and the further ones.
typedef struct Ways
{
    m3Manifold* way[1 + M3_MAX_FURTHER];
    int32_t count;
} Ways;

// What the pair pass reads and where it writes. Each pair's own manifold lies in its place
// with what the last step left there, and is written over. The further ones of the k-th
// pair of the pass go to the places from M3_MAX_FURTHER * k on: the world's table of them
// is still that of the last step.
typedef struct PairPass
{
    m3World* world;
    uint8_t* turned;
    const int32_t* visit; // the places of the pairs to look at, or NULL for all
    int32_t count;
    m3Manifold* found; // NULL in a world without ground in many pieces
    uint8_t* foundCounts;
    m3Manifold* kept; // of the pairs the pass leaves out, while the table is made anew
    uint64_t* keptKeys;
    float dt;
} PairPass;

static int32_t PlaceOf(const PairPass* pass, int32_t k)
{
    return pass->visit != NULL ? pass->visit[k] : k;
}

// What a pair had after the last step. None when it is new or touched
// nothing.
static Ways OldWays(const PairPass* pass, uint64_t key, int32_t pair)
{
    m3Contacts* contacts = &pass->world->contacts;
    Ways ways;
    ways.count = 0;
    if (pass->turned[pair] == m3_turnNew)
    {
        return ways;
    }
    ways.way[ways.count++] = &contacts->manifolds[pair];
    for (int32_t from = m3FirstFurther(contacts, key);
         from < contacts->furtherCount && contacts->furtherKeys[from] == key &&
         ways.count <= M3_MAX_FURTHER;
         ++from)
    {
        ways.way[ways.count++] = &contacts->furtherManifolds[from];
    }
    return ways;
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
// A voxel chunk's cells change under a still body, and its contacts also follow
// the chunks beside it: whatever changes one restarts the bodies of all
// (voxel_coverage.c). A height field's contacts near its border also follow the
// fields beside it: whatever changes one of those restarts this field's
// body (m3RestartSeams).
M3_NODISCARD static bool BodiesStill(const m3World* world, int32_t shapeA, int32_t shapeB)
{
    const m3Bodies* b = &world->bodies;
    return b->stillPasses[world->shapes.shapeBody[shapeA]] >= M3_STILL &&
           b->stillPasses[world->shapes.shapeBody[shapeB]] >= M3_STILL;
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
// it is still. Returns whether it was kept.
M3_NODISCARD static bool UpdateOnly(const PairPass* pass, int32_t pair, uint64_t key)
{
    m3World* world = pass->world;
    int32_t shapeA = (int32_t)(key >> 32);
    int32_t shapeB = (int32_t)(key & 0xFFFFFFFFu);
    bool isNew = pass->turned[pair] == m3_turnNew;
    m3Manifold* manifold = &world->contacts.manifolds[pair];
    m3FullTest* test = &world->contacts.tests[pair];
    Ways previous;
    previous.count = isNew ? 0 : 1;
    previous.way[0] = manifold;
    if (!isNew && BodiesStill(world, shapeA, shapeB) && AllCarried(manifold))
    {
        ASSERT_RENEWED(world, shapeA, shapeB, &previous, *test);
        return true;
    }
    // The new manifold is written where the last one lies.
    m3Manifold last = *manifold;
    previous.way[0] = &last;
    *manifold = Renew(world, shapeA, shapeB, &previous, pass->dt, test);
    return false;
}

// The k-th pair of the pass in a world with ground in many pieces. A sensor only asks
// whether it touches, so it has no further manifolds. Returns whether the pair was kept.
M3_NODISCARD static bool UpdatePair(const PairPass* pass, int32_t k, int32_t pair, uint64_t key)
{
    m3World* world = pass->world;
    int32_t shapeA = (int32_t)(key >> 32);
    int32_t shapeB = (int32_t)(key & 0xFFFFFFFFu);
    const uint8_t* types = world->shapes.shapeType;
    const uint8_t* sensors = world->shapes.shapeSensor;
    pass->foundCounts[k] = 0;
    if (!(m3ManyPieces(types[shapeA]) || m3ManyPieces(types[shapeB])) || sensors[shapeA] != 0 ||
        sensors[shapeB] != 0)
    {
        return UpdateOnly(pass, pair, key);
    }
    memset(&world->contacts.tests[pair], 0, sizeof(m3FullTest));
    Ways previous = OldWays(pass, key, pair);
    m3FurtherList further = {pass->found + (size_t)k * M3_MAX_FURTHER, 0,
                             m3FurtherReach(world, shapeA, shapeB, pass->dt)};
    bool still = PairStill(world, shapeA, shapeB, &previous);
    if (still)
    {
        ASSERT_REBUILT(world, shapeA, shapeB, &previous);
        for (int32_t w = 1; w < previous.count; ++w)
        {
            further.manifolds[further.count++] = *previous.way[w];
        }
    }
    else
    {
        // The new manifold is written where the last one lies.
        m3Manifold last = world->contacts.manifolds[pair];
        previous.way[0] = &last;
        world->contacts.manifolds[pair] =
            Rebuild(world, shapeA, shapeB, &previous, pass->dt, &further);
    }
    pass->foundCounts[k] = (uint8_t)further.count;
    return still;
}

// The place of a pair in the list, or of the first one behind it.
static int32_t PairAt(const m3Contacts* contacts, uint64_t key)
{
    int32_t from = 0;
    for (int32_t to = contacts->pairCount; from < to;)
    {
        int32_t middle = from + (to - from) / 2;
        bool below = contacts->pairKeys[middle] < key;
        from = below ? middle + 1 : from;
        to = below ? to : middle;
    }
    return from;
}

// Puts a further manifold behind the others, or notes at its pair that it found no room.
static void AddFurther(const PairPass* pass, int32_t pair, const m3Manifold* manifold, int32_t room)
{
    m3Contacts* contacts = &pass->world->contacts;
    if (contacts->furtherCount == room)
    {
        contacts->furtherDropped += 1;
        contacts->coldQuiet = 0; // should the pair be cold, it may find room in the next step
        contacts->manifolds[pair].points[0].flags |= M3_WAYS_LEFT_OUT;
        pass->turned[pair] |= M3_TURN_REMADE;
        return;
    }
    contacts->furtherKeys[contacts->furtherCount] = contacts->pairKeys[pair];
    contacts->furtherManifolds[contacts->furtherCount++] = *manifold;
}

// Puts aside the further manifolds of the pairs that the pass leaves out, in pair order.
// Returns how many.
static int32_t PutAsideFurther(const PairPass* pass)
{
    const m3Contacts* contacts = &pass->world->contacts;
    int32_t count = 0;
    int32_t k = 0;
    for (int32_t i = 0; i < contacts->furtherCount && pass->visit != NULL; ++i)
    {
        uint64_t key = contacts->furtherKeys[i];
        while (k < pass->count && contacts->pairKeys[pass->visit[k]] < key)
        {
            k += 1;
        }
        // One whose pair is gone goes too. A pair that is new is hot, and so among the others.
        int32_t pair = PairAt(contacts, key);
        if (pair < contacts->pairCount && contacts->pairKeys[pair] == key &&
            (k == pass->count || contacts->pairKeys[pass->visit[k]] != key))
        {
            pass->keptKeys[count] = key;
            pass->kept[count++] = contacts->furtherManifolds[i];
        }
    }
    return count;
}

// Collects the further manifolds in pair order. When their table is full, or
// they and the pairs would be more than the pairs' own capacity, the pairs
// that come later keep their first one only.
static void GatherFurther(const PairPass* pass)
{
    m3Contacts* contacts = &pass->world->contacts;
    int32_t before = contacts->furtherCount;
    int32_t room = m3FurtherRoom(contacts, contacts->pairCount);
    int32_t aside = PutAsideFurther(pass);
    contacts->furtherCount = 0;
    int32_t next = 0;
    for (int32_t k = 0; k < pass->count; ++k)
    {
        int32_t pair = PlaceOf(pass, k);
        for (; next < aside && pass->keptKeys[next] < contacts->pairKeys[pair]; ++next)
        {
            AddFurther(pass, PairAt(contacts, pass->keptKeys[next]), &pass->kept[next], room);
        }
        for (int32_t f = 0; f < pass->foundCounts[k]; ++f)
        {
            AddFurther(pass, pair, &pass->found[(size_t)k * M3_MAX_FURTHER + f], room);
        }
    }
    for (; next < aside; ++next)
    {
        AddFurther(pass, PairAt(contacts, pass->keptKeys[next]), &pass->kept[next], room);
    }
    m3FurtherClear(pass->world, contacts->furtherCount, before);
}

// Extends or restarts a body's run of passes still at one pose.
static void StillOne(m3World* world, int32_t body)
{
    m3Bodies* b = &world->bodies;
    bool resting = b->types[body] == (uint8_t)m3_staticBody || b->awake[body] == 0;
    const m3Transform* pose = &b->transforms[body];
    if (resting && m3SamePose(pose, &b->stillPose[body]))
    {
        b->stillPasses[body] =
            (uint8_t)(b->stillPasses[body] < M3_STILL ? b->stillPasses[body] + 1 : M3_STILL);
    }
    else
    {
        b->stillPasses[body] = 0;
        b->stillPose[body] = *pose;
    }
}

#ifndef NDEBUG
// Whether every body that stands or sleeps and counts as still is at the pose it had.
M3_NODISCARD static bool StillnessHolds(const m3World* world)
{
    const m3Bodies* b = &world->bodies;
    bool hold = true;
    for (int32_t i = 0; i < b->bodyPool.maxIndex; ++i)
    {
        hold = hold &&
               ((b->bodyPool.alive[i] != 0 && m3CanMove(world, i)) ||
                b->stillPasses[i] < M3_STILL || m3SamePose(&b->transforms[i], &b->stillPose[i]));
    }
    return hold;
}
#define ASSERT_STILLNESS(world) M3_ASSERT(StillnessHolds(world))
#else
#define ASSERT_STILLNESS(world) ((void)(world))
#endif

// Before the pairs, serially: each body's run of passes still at one
// pose. A static or sleeping body at the same pose bits as at the last
// pass extends its run; any other body restarts it at this pose. Whoever moves
// a body that stands or sleeps restarts it (m3MovedAtRest), so one that has
// been still for long enough is not looked at again.
static void UpdateStillness(m3World* world)
{
    ASSERT_STILLNESS(world);
    const uint64_t ones = 0x0101010101010101u;
    int32_t count = world->bodies.bodyPool.maxIndex;
    for (int32_t at = 0; at < count; at += 8)
    {
        int32_t some = count - at < 8 ? count - at : 8;
        uint64_t passes = m3EightBytes(world->bodies.stillPasses + at, some);
        uint64_t rests = (passes >> 1) & ~m3MovingBytes(world, at, some);
        uint64_t left = ~rests & (some == 8 ? ones : ones >> (8 * (8 - some)));
        for (; left != 0; left &= left - 1)
        {
            StillOne(world, at + (__builtin_ctzll(left) >> 3));
        }
    }
}

// The task-function shim: the host calls back into the range worker. Each
// pair writes only its own places, so any split gives the same bits.
static void ContactTask(int32_t startIndex, int32_t endIndex, void* taskContext)
{
    const PairPass* pass = (const PairPass*)taskContext;
    const m3Contacts* contacts = &pass->world->contacts;
    for (int32_t k = startIndex; k < endIndex; ++k)
    {
        int32_t i = PlaceOf(pass, k);
        bool touched = contacts->manifolds[i].pointCount > 0; // a new one has none yet
        bool kept = pass->found != NULL ? UpdatePair(pass, k, i, contacts->pairKeys[i])
                                        : UpdateOnly(pass, i, contacts->pairKeys[i]);
        bool touches = contacts->manifolds[i].pointCount > 0;
        uint32_t turn = touches == touched ? m3_turnNone : touches ? m3_turnBegan : m3_turnEnded;
        pass->turned[i] = (uint8_t)(turn | (kept ? 0u : M3_TURN_REMADE));
    }
}

int64_t m3ContactUpdateScratchBytes(int64_t pairs)
{
    return m3StackBytes(pairs, M3_MAX_FURTHER * (int64_t)sizeof(m3Manifold)) +
           m3StackBytes(pairs, 1) + m3StackBytes(pairs, (int64_t)sizeof(uint64_t));
}

// Takes what the pass needs for further manifolds from the scratch. A pair has no more of
// them than M3_MAX_FURTHER, so those of the pairs left out fit behind those of the others.
M3_NODISCARD static bool TakeFurtherRoom(m3World* world, PairPass* pass)
{
    int32_t pairs = world->contacts.pairCount > 0 ? world->contacts.pairCount : 1;
    int32_t further = world->contacts.furtherCount > 0 ? world->contacts.furtherCount : 1;
    pass->found = (m3Manifold*)m3StackAlloc(&world->scratch,
                                            pairs * M3_MAX_FURTHER * (int32_t)sizeof(m3Manifold));
    pass->foundCounts = (uint8_t*)m3StackAlloc(&world->scratch, pairs);
    pass->keptKeys = (uint64_t*)m3StackAlloc(&world->scratch, further * (int32_t)sizeof(uint64_t));
    if (pass->found == NULL || pass->foundCounts == NULL || pass->keptKeys == NULL)
    {
        return false;
    }
    pass->kept = pass->found + (size_t)pass->count * M3_MAX_FURTHER;
    return true;
}

// Whether every cold pair of a pass over all pairs was kept.
M3_NODISCARD static bool ColdWereKept(const m3Contacts* contacts, const uint8_t* turned)
{
    bool kept = true;
    int32_t next = 0;
    for (int32_t i = 0; i < contacts->pairCount && kept; ++i)
    {
        bool hot = next < contacts->hotCount && contacts->hotPairs[next] == i;
        next += hot ? 1 : 0;
        kept = hot || (turned[i] & M3_TURN_REMADE) == 0;
    }
    return kept;
}

m3Result m3UpdateContacts(m3World* world, m3PairChanges* changes, float dt)
{
    UpdateStillness(world);
    m3Contacts* contacts = &world->contacts;
    bool quiet = contacts->coldQuiet != 0;
    PairPass pass = {.world = world, .turned = changes->turned, .dt = dt};
    pass.visit = quiet ? contacts->hotPairs : NULL;
    pass.count = quiet ? contacts->hotCount : contacts->pairCount;
    if (contacts->furtherKeys != NULL && !TakeFurtherRoom(world, &pass))
    {
        return m3_errorCapacity; // the world's sizing rules it out
    }
    const int32_t least = 16;
    if (world->enqueueTask != NULL && pass.count > least)
    {
        m3RunTasks(world, ContactTask, &pass, pass.count, least);
    }
    else
    {
        ContactTask(0, pass.count, &pass);
    }
    if (pass.found != NULL)
    {
        GatherFurther(&pass);
    }
    if (!quiet)
    {
        contacts->coldQuiet = ColdWereKept(contacts, changes->turned) ? 1 : 0;
    }
    changes->looked = pass.visit;
    changes->lookedCount = pass.count;
    return m3_success;
}
