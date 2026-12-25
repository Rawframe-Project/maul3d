// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The incoming snapshot as restore's whole-structure checks read it, and
// the per-record checks (snapshot_values.c). Every read goes through
// memcpy: the incoming bytes are unaligned.

#ifndef MAUL3D_SRC_SNAPSHOT_VALUES_H
#define MAUL3D_SRC_SNAPSHOT_VALUES_H

#include "world_internal.h"
#include "world_state.h"

#include <stddef.h>
#include <string.h>

// The world the snapshot restores into, how the incoming blocks lie, those
// blocks (the bytes after the header), which m3StateValidate has passed, and
// scratch as long as the largest pool's part in use.
typedef struct m3Incoming
{
    const m3World* world;
    const m3StateLayout* layout;
    const uint8_t* in;
    int32_t* scratch;
} m3Incoming;

// The incoming block of the world field at offset (an m3World member).
static inline const uint8_t* m3InField(const m3Incoming* inc, size_t offset)
{
    int64_t at = m3StateBlockAt(inc->world, inc->layout, offset);
    M3_ASSERT(at >= 0); // every field read here is snapshot state
    return inc->in + at;
}

// How many places of a pool the snapshot holds.
static inline int32_t m3InUsed(const m3Incoming* inc, m3StatePool pool)
{
    return inc->layout->counts.used[pool];
}

// Whether a link names a live place, alive being the pool's flags.
M3_NODISCARD static inline bool m3InAlive(const m3Incoming* inc, m3StatePool pool,
                                          const uint8_t* alive, int32_t place)
{
    return place >= 0 && place < m3InUsed(inc, pool) && alive[place] != 0;
}

static inline int32_t m3InI32(const uint8_t* block, int32_t i)
{
    int32_t value;
    memcpy(&value, block + 4 * (size_t)i, sizeof(value));
    return value;
}

static inline uint16_t m3InU16(const uint8_t* block, int32_t i)
{
    uint16_t value;
    memcpy(&value, block + 2 * (size_t)i, sizeof(value));
    return value;
}

static inline uint32_t m3InU32(const uint8_t* block, int32_t i)
{
    uint32_t value;
    memcpy(&value, block + 4 * (size_t)i, sizeof(value));
    return value;
}

static inline uint64_t m3InU64(const uint8_t* block, int32_t i)
{
    uint64_t value;
    memcpy(&value, block + 8 * (size_t)i, sizeof(value));
    return value;
}

static inline float m3InF32(const uint8_t* block, int32_t i)
{
    float value;
    memcpy(&value, block + 4 * (size_t)i, sizeof(value));
    return value;
}

// A rotation the engine could hold, at an offset in entry i of a block: of unit
// length but for its rounding, as every call leaves it (m3UnitQuat). Rotation
// code assumes unit length; a long one scales what it rotates.
M3_NODISCARD static inline bool m3InUnitQuat(const uint8_t* block, size_t stride, size_t at,
                                             int32_t i)
{
    m3Quat q;
    memcpy(&q, block + stride * (size_t)i + at, sizeof(q));
    float qq = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
    return qq >= 0.99999f && qq <= 1.00001f;
}

// Whether every live record's values are ones its setters accept.
M3_NODISCARD bool m3SnapshotValuesValid(const m3Incoming* inc);

#endif // MAUL3D_SRC_SNAPSHOT_VALUES_H
