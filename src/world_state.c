// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The walks built on the state table: allocate, free, and lay out, write
// and land a snapshot's blocks.

#include "world_state.h"

#include "allocator.h"
#include "state_table.h"
#include "world_internal.h"

#include <stddef.h>
#include <string.h>

static void** FieldPointer(m3World* world, const m3StateArray* entry)
{
    return (void**)((uint8_t*)world + entry->offset);
}

bool m3StateAllocate(m3World* world)
{
    for (int32_t i = 0; i < m3_stateTableCount; ++i)
    {
        const m3StateArray* entry = &m3_stateTable[i];
        if ((entry->flags & M3_STATE_POINTER) == 0 || (entry->flags & M3_STATE_BORROWED) != 0)
        {
            continue;
        }
        int64_t elements = m3ExtentCount(world, NULL, entry->extent);
        void* array = m3AllocArray(&world->heap, elements, (int64_t)entry->elementSize);
        if (array == NULL)
        {
            return false;
        }
        if ((entry->flags & M3_STATE_LINK) != 0)
        {
            memset(array, 0xFF, (size_t)(elements * (int64_t)entry->elementSize)); // -1
        }
        *FieldPointer(world, entry) = array;
        world->memoryBytes += elements * (int64_t)entry->elementSize;
    }
    return true;
}

void m3StateFree(m3World* world)
{
    for (int32_t i = 0; i < m3_stateTableCount; ++i)
    {
        const m3StateArray* entry = &m3_stateTable[i];
        if ((entry->flags & M3_STATE_POINTER) == 0 || (entry->flags & M3_STATE_BORROWED) != 0)
        {
            continue;
        }
        void** field = FieldPointer(world, entry);
        m3Free(&world->heap, *field);
        *field = NULL;
    }
}

M3_NODISCARD static bool InSnapshot(const m3StateArray* entry)
{
    return (entry->flags & M3_STATE_SNAPSHOT) != 0;
}

m3StateLayout m3StateLayoutOf(const m3World* world)
{
    m3StateLayout layout;
    memset(&layout, 0, sizeof(layout));
    for (int32_t p = 0; p < m3_pool_count; ++p)
    {
        const m3IdPool* pool = m3StatePoolOf(world, (m3StatePool)p);
        layout.counts.used[p] = pool->maxIndex;
        layout.counts.queued[p] = pool->freeCount;
    }
    layout.counts.pairs = world->contacts.pairCount;
    layout.counts.nodes = m3TreeNodesUsed(&world->broadphase.tree);
    return layout;
}

int64_t m3StateArrayBytes(const m3World* world, const m3StateLayout* layout,
                          const m3StateArray* entry)
{
    int64_t elements = 0;
    if ((entry->flags & M3_STATE_RING) != 0 && !layout->whole)
    {
        elements = layout->counts.queued[m3ExtentPool(entry->extent)];
    }
    else
    {
        elements = m3ExtentCount(world, layout->whole ? NULL : &layout->counts, entry->extent);
    }
    // No product nears int64_t: an extent is at most an int32_t capacity times
    // a per-slot cap of a few thousand.
    return elements * (int64_t)entry->elementSize;
}

int64_t m3StateBytes(const m3World* world, const m3StateLayout* layout)
{
    int64_t total = 0;
    for (int32_t i = 0; i < m3_stateTableCount; ++i)
    {
        const m3StateArray* entry = &m3_stateTable[i];
        total += InSnapshot(entry) ? m3StateArrayBytes(world, layout, entry) : 0;
    }
    return total;
}

int64_t m3StateBlockAt(const m3World* world, const m3StateLayout* layout, size_t fieldOffset)
{
    int64_t cursor = 0;
    for (int32_t i = 0; i < m3_stateTableCount; ++i)
    {
        const m3StateArray* entry = &m3_stateTable[i];
        if (!InSnapshot(entry))
        {
            continue;
        }
        if (entry->offset == fieldOffset)
        {
            return cursor;
        }
        cursor += m3StateArrayBytes(world, layout, entry);
    }
    return -1;
}

int64_t m3StateFieldAt(const m3World* world, size_t fieldOffset)
{
    m3StateLayout layout = m3StateLayoutOf(world);
    return m3StateBlockAt(world, &layout, fieldOffset);
}

static uint8_t* FieldBytes(const m3World* world, const m3StateArray* entry)
{
    uint8_t* field = (uint8_t*)world + entry->offset;
    return (entry->flags & M3_STATE_POINTER) != 0 ? *(uint8_t**)field : field;
}

int64_t m3StateWrite(const m3World* world, const m3StateLayout* layout, uint8_t* out)
{
    int64_t cursor = 0;
    for (int32_t i = 0; i < m3_stateTableCount; ++i)
    {
        const m3StateArray* entry = &m3_stateTable[i];
        if (!InSnapshot(entry))
        {
            continue;
        }
        int64_t bytes = m3StateArrayBytes(world, layout, entry);
        if ((entry->flags & M3_STATE_RING) != 0 && !layout->whole)
        {
            const m3IdPool* pool = m3StatePoolOf(world, m3ExtentPool(entry->extent));
            for (int32_t k = 0; k < pool->freeCount; ++k)
            {
                memcpy(out + cursor + 4 * (size_t)k, &pool->freeQueue[m3IdPoolRingAt(pool, k)], 4);
            }
        }
        else if (bytes > 0)
        {
            memcpy(out + cursor, FieldBytes(world, entry), (size_t)bytes);
        }
        cursor += bytes;
    }
    return cursor;
}

// Puts a slot array's places from the new mark up to the old one back to what
// they hold before a create first reaches them. Past the old mark they do.
static void ClearRest(const m3World* world, const m3StateArray* entry, const m3StateCounts* before,
                      const m3StateCounts* now)
{
    int64_t from = m3ExtentCount(world, now, entry->extent);
    int64_t to = m3ExtentCount(world, before, entry->extent);
    if (m3ExtentPool(entry->extent) != m3_pool_count && from < to)
    {
        memset(FieldBytes(world, entry) + from * entry->elementSize,
               (entry->flags & M3_STATE_LINK) != 0 ? 0xFF : 0,
               (size_t)((to - from) * entry->elementSize));
    }
}

// The free rings, once the cursors that say where they begin have landed.
static void LandRings(m3World* world, const m3StateLayout* layout, const uint8_t* in)
{
    int64_t cursor = 0;
    for (int32_t i = 0; i < m3_stateTableCount; ++i)
    {
        const m3StateArray* entry = &m3_stateTable[i];
        if (InSnapshot(entry) && (entry->flags & M3_STATE_RING) != 0)
        {
            const m3IdPool* pool = m3StatePoolOf(world, m3ExtentPool(entry->extent));
            for (int32_t k = 0; k < pool->freeCount; ++k)
            {
                int32_t at = m3IdPoolRingAt(pool, k);
                memcpy(&pool->freeQueue[at], in + cursor + 4 * (size_t)(layout->whole ? at : k), 4);
            }
        }
        cursor += InSnapshot(entry) ? m3StateArrayBytes(world, layout, entry) : 0;
    }
}

void m3StateLand(m3World* world, const m3StateLayout* layout, const m3StateCounts* before,
                 const uint8_t* in)
{
    int64_t cursor = 0;
    for (int32_t i = 0; i < m3_stateTableCount; ++i)
    {
        const m3StateArray* entry = &m3_stateTable[i];
        if (!InSnapshot(entry))
        {
            continue;
        }
        if ((entry->flags & M3_STATE_RING) == 0)
        {
            int64_t bytes =
                m3ExtentCount(world, &layout->counts, entry->extent) * (int64_t)entry->elementSize;
            if (bytes > 0)
            {
                memcpy(FieldBytes(world, entry), in + cursor, (size_t)bytes);
            }
            ClearRest(world, entry, before, &layout->counts);
        }
        cursor += m3StateArrayBytes(world, layout, entry);
    }
    LandRings(world, layout, in);
    m3TreeChainRest(&world->broadphase.tree, layout->counts.nodes, before->nodes);
}
