// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// A snapshot's header: which release, which build and which world shape
// wrote the bytes, how many there are, and how much of each array they hold.
// It is the prefix, the configuration hash at 16, the capacities at 24, the
// snapshot's own size at 64 and the counts at 72, written field by field: as
// a struct its fields would need padding.

#include "snapshot_header.h"

#include "further.h"
#include "world_internal.h"

#include <string.h>

#define M3_SNAPSHOT_CAPACITIES 10
#define M3_SNAPSHOT_SIZE_AT    64
#define M3_SNAPSHOT_COUNTS_AT  72

_Static_assert(M3_SNAPSHOT_COUNTS_AT + sizeof(m3StateCounts) == M3_SNAPSHOT_HEADER_BYTES,
               "the snapshot header is its fields, with nothing between them");

// The form of 1.12: no size and no counts, and every array at its capacity.
#define M3_WHOLE_ABI          (UINT32_C(0x80000000) | (1u << 16) | 12u)
#define M3_WHOLE_VERSION      13u
#define M3_WHOLE_HEADER_BYTES 64

// Every capacity that sizes a block: the eight pools, the pair table and
// the further manifolds.
static void WorldCapacities(const m3World* world, int32_t capacities[M3_SNAPSHOT_CAPACITIES])
{
    capacities[0] = world->bodies.bodyCapacity;
    capacities[1] = world->shapes.shapeCapacity;
    capacities[2] = world->meshes.meshCapacity;
    capacities[3] = world->joints.jointCapacity;
    capacities[4] = world->voxels.voxelCapacity;
    capacities[5] = world->characters.characterCapacity;
    capacities[6] = world->vehicles.vehicleCapacity;
    capacities[7] = world->softBodies.softBodyCapacity;
    capacities[8] = world->contacts.pairCapacity;
    capacities[9] = world->contacts.furtherCapacity;
}

uint64_t m3SnapshotConfig(uint32_t format)
{
    // Everything that changes what the serialized bytes MEAN within one
    // minor version, and nothing that does not (SIMD backend and worker
    // count are deliberately absent: the format is portable across them).
    // The minor version itself is the prefix's abiVersion.
    uint64_t h = M3_HASH_INIT;
    int32_t version = (int32_t)format;
    int32_t solverRev = M3_SOLVER_REV;
    int32_t realSize = (int32_t)sizeof(float);
    int32_t posSize = (int32_t)sizeof(double);
    const char* fpPolicy = "contract-off;no-fast-math;no-fuse-4wide";
    h = m3Hash64(h, &version, 4);
    h = m3Hash64(h, &solverRev, 4);
    h = m3Hash64(h, &realSize, 4);
    h = m3Hash64(h, &posSize, 4);
    h = m3Hash64(h, fpPolicy, (int64_t)strlen(fpPolicy));
    return h;
}

void m3WriteSnapshotHeader(const m3World* world, const m3StateLayout* layout, int64_t size,
                           uint8_t* out)
{
    m3StatePrefix prefix =
        m3MakeStatePrefix(M3_SNAPSHOT_MAGIC, M3_SNAPSHOT_VERSION, M3_SNAPSHOT_HEADER_BYTES);
    uint64_t config = m3SnapshotConfig(M3_SNAPSHOT_VERSION);
    int32_t capacities[M3_SNAPSHOT_CAPACITIES];
    WorldCapacities(world, capacities);
    memcpy(out, &prefix, sizeof(prefix));
    memcpy(out + 16, &config, sizeof(config));
    memcpy(out + 24, capacities, sizeof(capacities));
    memcpy(out + M3_SNAPSHOT_SIZE_AT, &size, sizeof(size));
    memcpy(out + M3_SNAPSHOT_COUNTS_AT, &layout->counts, sizeof(layout->counts));
}

// Whether the counts fit the world, before anything is placed by them.
M3_NODISCARD static bool CountsFit(const m3World* world, const m3StateCounts* counts)
{
    for (int32_t p = 0; p < m3_pool_count; ++p)
    {
        if (counts->used[p] < 0 ||
            counts->used[p] > m3StatePoolOf(world, (m3StatePool)p)->capacity ||
            counts->queued[p] < 0 || counts->queued[p] > counts->used[p])
        {
            return false;
        }
    }
    return counts->pairs >= 0 && counts->pairs <= world->contacts.pairCapacity &&
           counts->nodes >= 0 && counts->nodes <= world->broadphase.tree.capacity;
}

static int32_t ReadCursor(const m3World* world, const m3SnapshotView* view, const int32_t* field)
{
    size_t offset = (size_t)((const uint8_t*)field - (const uint8_t*)world);
    int32_t value;
    memcpy(&value, view->blocks + m3StateBlockAt(world, &view->layout, offset), sizeof(value));
    return value;
}

// The counts of the whole form, from the cursors among its blocks.
static void ReadCursors(const m3World* world, m3SnapshotView* view)
{
    m3StateCounts counts;
    for (int32_t p = 0; p < m3_pool_count; ++p)
    {
        const m3IdPool* pool = m3StatePoolOf(world, (m3StatePool)p);
        counts.used[p] = ReadCursor(world, view, &pool->maxIndex);
        counts.queued[p] = ReadCursor(world, view, &pool->freeCount);
    }
    counts.pairs = ReadCursor(world, view, &world->contacts.pairCount);
    counts.nodes = world->broadphase.tree.capacity;
    view->layout.counts = counts;
}

M3_NODISCARD static bool IsWhole(const uint8_t* raw, int64_t size)
{
    m3StatePrefix prefix;
    if (size < M3_WHOLE_HEADER_BYTES)
    {
        return false;
    }
    memcpy(&prefix, raw, sizeof(prefix));
    return prefix.magic == M3_SNAPSHOT_MAGIC && prefix.abiVersion == M3_WHOLE_ABI &&
           prefix.formatVersion == M3_WHOLE_VERSION && prefix.headerBytes == M3_WHOLE_HEADER_BYTES;
}

m3Result m3ReadSnapshotHeader(const m3World* world, const void* data, int64_t size,
                              m3SnapshotView* view)
{
    memset(view, 0, sizeof(*view));
    if (data == NULL)
    {
        return m3_errorFormat;
    }
    const uint8_t* raw = (const uint8_t*)data;
    bool whole = IsWhole(raw, size);
    if (!whole)
    {
        m3Result prefix = m3CheckStatePrefix(data, size, M3_SNAPSHOT_MAGIC, M3_SNAPSHOT_VERSION,
                                             M3_SNAPSHOT_HEADER_BYTES);
        if (prefix != m3_success)
        {
            return prefix;
        }
    }
    uint64_t config;
    memcpy(&config, raw + 16, sizeof(config));
    if (config != m3SnapshotConfig(whole ? M3_WHOLE_VERSION : M3_SNAPSHOT_VERSION))
    {
        return m3_errorVersion; // another build, or another solver revision
    }
    int32_t capacities[M3_SNAPSHOT_CAPACITIES];
    WorldCapacities(world, capacities);
    if (memcmp(raw + 24, capacities, sizeof(capacities)) != 0)
    {
        return m3_errorFormat; // another world shape
    }
    view->raw = raw;
    view->size = size;
    view->tail = whole ? M3_WHOLE_HEADER_BYTES : M3_SNAPSHOT_HEADER_BYTES;
    view->blocks = raw + view->tail;
    view->layout.whole = whole;
    if (whole)
    {
        if (size - view->tail < m3StateBytes(world, &view->layout))
        {
            return m3_errorFormat;
        }
        ReadCursors(world, view);
    }
    else
    {
        memcpy(&view->size, raw + M3_SNAPSHOT_SIZE_AT, sizeof(view->size));
        memcpy(&view->layout.counts, raw + M3_SNAPSHOT_COUNTS_AT, sizeof(view->layout.counts));
    }
    // A buffer may be longer than the snapshot in it.
    if (!CountsFit(world, &view->layout.counts) || view->size > size)
    {
        return m3_errorFormat;
    }
    view->tail += m3StateBytes(world, &view->layout);
    return view->tail <= view->size ? m3_success : m3_errorFormat;
}
