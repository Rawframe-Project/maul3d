// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// A snapshot's header (src/snapshot_header.c).

#ifndef MAUL3D_SRC_SNAPSHOT_HEADER_H
#define MAUL3D_SRC_SNAPSHOT_HEADER_H

#include "state_prefix.h"
#include "world_state.h"

// An incoming snapshot whose header is this world's.
typedef struct m3SnapshotView
{
    const uint8_t* raw;    // from its first byte
    const uint8_t* blocks; // its state blocks
    int64_t tail;          // where the content after them starts
    int64_t size;          // where it ends, at most the caller's buffer
    m3StateLayout layout;
} m3SnapshotView;

// What the bytes of a snapshot mean besides the format: the solver revision and
// the sizes of this build.
uint64_t m3SnapshotConfig(uint32_t format);

void m3WriteSnapshotHeader(const m3World* world, const m3StateLayout* layout, int64_t size,
                           uint8_t* out);

// Reads and checks a header: m3_errorVersion for another release, build or
// solver revision, m3_errorFormat for another world shape or for counts and
// sizes that fit neither the world nor the buffer. After it every block lies
// inside the buffer. A snapshot of 1.12 is read in its whole form.
m3Result m3ReadSnapshotHeader(const m3World* world, const void* data, int64_t size,
                              m3SnapshotView* view);

#endif
