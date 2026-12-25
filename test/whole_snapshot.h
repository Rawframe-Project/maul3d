// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// A world's snapshot as 1.12 wrote it: format 13, a header of 64 bytes without
// size and counts, and every array, ring and table at the world's capacity.

#ifndef MAUL3D_TEST_WHOLE_SNAPSHOT_H
#define MAUL3D_TEST_WHOLE_SNAPSHOT_H

#include "snapshot_header.h"
#include "snapshot_walk.h"
#include "world_state.h"

#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define WHOLE_HEADER 64

// The caller frees it; null when memory or the snapshot fails.
static inline uint8_t* WholeSnapshot(const m3World* world, int64_t* sizeOut)
{
    m3StateLayout layout = m3StateLayoutOf(world);
    layout.whole = true;
    int64_t most = m3World_GetSnapshotSize(world);
    int64_t own = 0;
    *sizeOut = WHOLE_HEADER + m3WalkOut(world, &layout, NULL, m3_walkMeasure);
    uint8_t* data = (uint8_t*)malloc((size_t)(most > *sizeOut ? most : *sizeOut));
    if (data == NULL || m3World_Snapshot(world, data, most, &own) != m3_success)
    {
        free(data);
        return NULL;
    }
    // The magic and the capacities stay where they are.
    uint32_t words[3] = {UINT32_C(0x80000000) | (1u << 16) | 12u, 13u, WHOLE_HEADER};
    uint64_t config = m3SnapshotConfig(13u);
    memcpy(data + 4, words, sizeof(words));
    memcpy(data + 16, &config, sizeof(config));
    (void)m3WalkOut(world, &layout, data + WHOLE_HEADER, m3_walkWrite);
    return data;
}

#endif
