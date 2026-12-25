// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The world's state table: every array the world owns or snapshots,
// with its element size, its length and whether it is snapshot state.
// Allocation, release, the snapshot walk and the memory footprint all
// come from the one table in state_table.c, so a new array is one struct
// field and one table row.
//
// A world's snapshot is the header, the fixed prefix this table walks,
// and the variable tail of mesh, hull and height field content. Its size
// has no cap of its own: every size is computed in 64 bits, from the one
// per-array size the walk copies, and each array stays within INT32_MAX
// bytes (m3AllocArray), so a world that fits memory fits its snapshot.

#ifndef MAUL3D_SRC_WORLD_STATE_H
#define MAUL3D_SRC_WORLD_STATE_H

#include "state_table.h"
#include "world_internal.h"

// Allocates every owned array, sized from the capacities already set in
// the world, and adds them to its memory footprint. Returns false when
// an allocation is refused; m3StateFree releases whatever was allocated.
M3_NODISCARD bool m3StateAllocate(m3World* world);
void m3StateFree(m3World* world);

// How a snapshot's blocks lie. Each array holds what is in use of it by the
// counts, and a free ring its entries in their order. The whole form holds every
// place of the capacities: no snapshot is written so, but the most one can take
// is measured by it (m3SnapshotMostOf).
typedef struct m3StateLayout
{
    m3StateCounts counts;
    bool whole;
} m3StateLayout;

// The layout of the world's own snapshot.
m3StateLayout m3StateLayoutOf(const m3World* world);

// The bytes of all blocks, and of one array.
int64_t m3StateBytes(const m3World* world, const m3StateLayout* layout);
int64_t m3StateArrayBytes(const m3World* world, const m3StateLayout* layout,
                          const m3StateArray* entry);

// Where the blocks hold a field (its offset in m3World): the byte position of
// its own, or -1 when the field is not snapshot state. Restore reads incoming
// state through it before any of it lands.
int64_t m3StateBlockAt(const m3World* world, const m3StateLayout* layout, size_t fieldOffset);

// The same in the world's own snapshot.
int64_t m3StateFieldAt(const m3World* world, size_t fieldOffset);

// Writes the world's blocks and returns their bytes.
int64_t m3StateWrite(const m3World* world, const m3StateLayout* layout, uint8_t* out);

// Lands checked blocks. before is what the world has in use: the places past
// the new counts go back to what they hold before a create reaches them, so
// that the world is the one that wrote the snapshot, there too.
void m3StateLand(m3World* world, const m3StateLayout* layout, const m3StateCounts* before,
                 const uint8_t* in);

#endif // MAUL3D_SRC_WORLD_STATE_H
