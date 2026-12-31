// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The contacts of a step's pairs, moved from their places in the last step's list to those
// in this one's.

#include "pair_list.h"

#include "broad_phase.h"
#include "pair_search.h"

#include <string.h>

// Neighbors in both lists whose places moved by as much.
typedef struct PairRun
{
    int32_t from;
    int32_t to;
    int32_t count;
} PairRun;

int64_t m3PairListScratchBytes(int64_t pairs)
{
    return m3StackBytes(pairs, 1) + m3StackBytes(pairs, (int64_t)sizeof(uint64_t)) +
           m3StackBytes(pairs, (int64_t)sizeof(PairRun));
}

static void MoveRun(m3Contacts* contacts, const PairRun* run)
{
    memmove(&contacts->manifolds[run->to], &contacts->manifolds[run->from],
            (size_t)run->count * sizeof(m3Manifold));
    memmove(&contacts->tests[run->to], &contacts->tests[run->from],
            (size_t)run->count * sizeof(m3FullTest));
}

// How many keys two lists share from their beginnings on.
static int32_t SharedKeys(const uint64_t* a, const uint64_t* b, int32_t count)
{
    int32_t same = 0;
    while (same + 32 <= count && memcmp(a + same, b + same, 32 * sizeof(uint64_t)) == 0)
    {
        same += 32;
    }
    while (same < count && a[same] == b[same])
    {
        same += 1;
    }
    return same;
}

// Notes that the pair at a place is new.
static void AddNew(m3World* world, m3PairChanges* changes, int32_t at)
{
    uint64_t key = world->contacts.pairKeys[at];
    changes->turned[at] = m3_turnNew;
    if (!m3PairHot(world, (int32_t)(key >> 32), (int32_t)(key & 0xFFFFFFFFu)))
    {
        world->contacts.coldQuiet = 0; // it had no room before
    }
}

// Moves what the pairs keep from their places among the old keys to those among the new.
// Runs keep their order, so those that move down go first, from the front, and those that
// move up after them, from the back: none is written over before it has moved.
static void KeepPlaces(m3World* world, const uint64_t* oldKeys, int32_t oldCount,
                       m3PairChanges* changes, PairRun* up)
{
    m3Contacts* contacts = &world->contacts;
    const uint64_t* keys = contacts->pairKeys;
    int32_t count = contacts->pairCount;
    int32_t upCount = 0;
    int32_t at = 0;
    int32_t old = 0;
    while (at < count || old < oldCount)
    {
        int32_t room = count - at < oldCount - old ? count - at : oldCount - old;
        PairRun run = {old, at, SharedKeys(oldKeys + old, keys + at, room)};
        if (run.to < run.from && run.count > 0)
        {
            MoveRun(contacts, &run);
        }
        else if (run.to > run.from && run.count > 0)
        {
            up[upCount++] = run;
        }
        old += run.count;
        at += run.count;
        for (; old < oldCount && (at == count || oldKeys[old] < keys[at]); ++old)
        {
            // Nothing has moved to this place yet: what moves down ends below it.
            changes->gone[changes->goneCount] = oldKeys[old];
            changes->goneCount += contacts->manifolds[old].pointCount > 0 ? 1 : 0;
        }
        for (; at < count && (old == oldCount || keys[at] < oldKeys[old]); ++at)
        {
            AddNew(world, changes, at);
        }
    }
    while (upCount > 0)
    {
        MoveRun(contacts, &up[--upCount]);
    }
    for (int32_t i = 0; i < count; ++i)
    {
        if (changes->turned[i] == m3_turnNew)
        {
            memset(&contacts->manifolds[i], 0, sizeof(m3Manifold));
            memset(&contacts->tests[i], 0, sizeof(m3FullTest));
        }
    }
}

bool m3FindStepPairs(m3World* world, float dt, m3PairChanges* changes)
{
    m3Contacts* contacts = &world->contacts;
    uint64_t* oldKeys = contacts->pairKeys;
    int32_t oldCount = contacts->pairCount;
    contacts->pairKeys = contacts->stashPairKeys;
    contacts->stashPairKeys = oldKeys;
    contacts->stashPairCount = oldCount;
    bool found = m3UpdatePairs(world, dt); // a full table keeps the lowest keys
    contacts->stashPairCount = -1;
    if (!found)
    {
        return false;
    }
    m3StackReset(&world->scratch); // what the search took is spent
    int32_t count = contacts->pairCount;
    int32_t most = count > oldCount ? count : oldCount;
    changes->turned = (uint8_t*)m3StackAlloc(&world->scratch, most > 0 ? most : 1);
    changes->gone =
        (uint64_t*)m3StackAlloc(&world->scratch, (most > 0 ? most : 1) * (int32_t)sizeof(uint64_t));
    changes->goneCount = 0;
    PairRun* up =
        (PairRun*)m3StackAlloc(&world->scratch, (most > 0 ? most : 1) * (int32_t)sizeof(PairRun));
    if (changes->turned == NULL || changes->gone == NULL || up == NULL)
    {
        return false;
    }
    memset(changes->turned, 0, (size_t)count);
    if (contacts->pairKeys == oldKeys)
    {
        return true; // the very same list
    }
    if (count != oldCount ||
        memcmp(contacts->pairKeys, oldKeys, (size_t)count * sizeof(uint64_t)) != 0)
    {
        KeepPlaces(world, oldKeys, oldCount, changes, up);
    }
    return true;
}
