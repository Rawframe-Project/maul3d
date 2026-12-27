// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// What a restore checks in each block of a snapshot by itself, by the state
// table: indices in range, flags that are flags, counts that fit, finite
// floats. The structures as wholes are snapshot_links.c's.

#include "state_check.h"

#include "body_state.h"
#include "manifold.h"
#include "state_table.h"
#include "world_state.h"

#include <stddef.h>
#include <string.h>

M3_NODISCARD static bool InRange(int64_t value, int64_t lo, int64_t hi)
{
    return value >= lo && value <= hi;
}

M3_NODISCARD static bool CheckInt32s(const uint8_t* data, size_t count, int64_t lo, int64_t hi)
{
    for (size_t i = 0; i < count; ++i)
    {
        int32_t value;
        memcpy(&value, data + 4 * i, sizeof(value));
        if (!InRange(value, lo, hi))
        {
            return false;
        }
    }
    return true;
}

M3_NODISCARD static bool CheckUint16s(const uint8_t* data, size_t count, int64_t range)
{
    for (size_t i = 0; i < count; ++i)
    {
        uint16_t value;
        memcpy(&value, data + 2 * i, sizeof(value));
        if ((int64_t)value >= range)
        {
            return false;
        }
    }
    return true;
}

M3_NODISCARD static bool CheckBytes(const uint8_t* data, size_t count, uint8_t max)
{
    for (size_t i = 0; i < count; ++i)
    {
        if (data[i] > max)
        {
            return false;
        }
    }
    return true;
}

// Each slot as the setter writes it: valid name text, then zeros to the
// slot's end, its last byte always one of them. The getter measures the
// slot up to its first zero, so a slot with no zero would read past it.
M3_NODISCARD static bool CheckBodyNames(const uint8_t* data, size_t count)
{
    for (size_t slot = 0; slot + M3_BODY_NAME_CAPACITY <= count; slot += M3_BODY_NAME_CAPACITY)
    {
        int32_t length;
        if (!m3BodyNameSlotValid(data + slot, &length))
        {
            return false;
        }
    }
    return true;
}

M3_NODISCARD static bool CheckFinite(const uint8_t* data, size_t bytes, size_t width)
{
    for (size_t at = 0; at + width <= bytes; at += width)
    {
        bool finite;
        if (width == sizeof(float))
        {
            float f;
            memcpy(&f, data + at, sizeof(f));
            finite = m3FiniteF(f);
        }
        else
        {
            double d;
            memcpy(&d, data + at, sizeof(d));
            finite = m3FiniteD(d);
        }
        if (!finite)
        {
            return false;
        }
    }
    return true;
}

// One voxel chunk, unaligned in a snapshot: a finite cell size, a filled
// count that the occupancy bits agree with (fracture and mass read it
// without recounting), and cells whose fill and payload agree with them.
M3_NODISCARD static bool VoxelChunkValid(const uint8_t* at)
{
    float cellSize;
    int32_t filledCount;
    memcpy(&cellSize, at + offsetof(m3VoxelChunkData, cellSize), sizeof(float));
    memcpy(&filledCount, at + offsetof(m3VoxelChunkData, filledCount), sizeof(int32_t));
    const uint8_t* occupancy = at + offsetof(m3VoxelChunkData, occupancy);
    int32_t filled = 0;
    for (int32_t byte = 0; byte < M3_VOXEL_COUNT / 8; ++byte)
    {
        for (uint32_t bits = occupancy[byte]; bits != 0; bits &= bits - 1)
        {
            filled += 1;
        }
    }
    return m3FiniteF(cellSize) && filledCount == filled &&
           m3VoxelCellsAgree(occupancy, at + offsetof(m3VoxelChunkData, payload),
                             at + offsetof(m3VoxelChunkData, fill));
}

M3_NODISCARD static bool CheckStructs(const m3World* world, const m3StateArray* array,
                                      const uint8_t* data, size_t count, int64_t range)
{
    for (size_t i = 0; i < count; ++i)
    {
        const uint8_t* at = data + i * array->elementSize;
        bool ok = true;
        switch ((m3Check)array->check)
        {
        case m3_check_manifold:
        {
            // Every float finite: the next step carries the impulses
            // into its warm start.
            m3Manifold m;
            memcpy(&m, at, sizeof(m));
            ok = InRange(m.pointCount, 0, M3_MANIFOLD_MAX_POINTS) &&
                 CheckFinite(at, sizeof(m3Vec3), sizeof(float)) &&
                 CheckFinite(at + offsetof(m3Manifold, frictionImpulse),
                             offsetof(m3Manifold, points) - offsetof(m3Manifold, frictionImpulse),
                             sizeof(float));
            for (int32_t k = 0; ok && k < M3_MANIFOLD_MAX_POINTS; ++k)
            {
                ok = CheckFinite(at + offsetof(m3Manifold, points) +
                                     (size_t)k * sizeof(m3ManifoldPoint),
                                 offsetof(m3ManifoldPoint, id), sizeof(float));
            }
            ok = ok && m3PastPointsClear(&m);
            break;
        }
        case m3_check_pairKey:
        {
            uint64_t key;
            memcpy(&key, at, sizeof(key));
            ok = (int64_t)(key >> 32) < range && (int64_t)(key & 0xFFFFFFFFu) < range;
            break;
        }
        case m3_check_treeNode:
        {
            m3TreeNode node;
            memcpy(&node, at, sizeof(node));
            ok = InRange(node.parent, -1, range - 1) && InRange(node.child1, -1, range - 1) &&
                 InRange(node.child2, -1, range - 1) &&
                 InRange(node.userData, -1, world->shapes.shapeCapacity - 1) &&
                 CheckFinite(at, 6 * sizeof(double), sizeof(double));
            break;
        }
        case m3_check_voxel:
            ok = VoxelChunkValid(at);
            break;
        case m3_check_transform:
        {
            m3Transform xf;
            memcpy(&xf, at, sizeof(xf));
            ok = m3FinitePos3(xf.p) && m3FiniteQuat(xf.q);
            break;
        }
        default:
            ok = false;
            break;
        }
        if (!ok)
        {
            return false;
        }
    }
    return true;
}

// The bound of the values an array holds. An index in an array names a place in
// use, or 0, as an empty record has it, where there is none; what walks the
// structures asks for a live one. A cursor beside the arrays and a link of the
// tree's free chain can name the first place never used, or its end.
static int64_t RangeOf(const m3World* world, const m3StateLayout* layout, const m3StateArray* array)
{
    bool cursor = (array->flags & M3_STATE_POINTER) == 0;
    bool counted = array->check == (uint8_t)m3_check_countEach;
    bool node = array->check == (uint8_t)m3_check_treeNode;
    if (cursor || counted || node)
    {
        return m3ExtentCount(world, NULL, array->range);
    }
    int64_t used = m3ExtentCount(world, &layout->counts, array->range);
    return used > 0 ? used : 1;
}

M3_NODISCARD static bool CheckBlock(const m3World* world, const m3StateLayout* layout,
                                    const m3StateArray* array, const uint8_t* data, size_t count)
{
    int64_t range = RangeOf(world, layout, array);
    switch ((m3Check)array->check)
    {
    case m3_check_none:
        return true;
    case m3_check_index:
        return CheckInt32s(data, count, 0, range - 1);
    case m3_check_indexOrNone:
        return CheckInt32s(data, count, -1, range - 1);
    case m3_check_index16:
        return CheckUint16s(data, count, range);
    case m3_check_countEach:
        return CheckInt32s(data, count, 0, range);
    case m3_check_bool:
        return CheckBytes(data, count, 1);
    case m3_check_bodyType:
        return CheckBytes(data, count, (uint8_t)m3_dynamicBody);
    case m3_check_shapeType:
        return CheckBytes(data, count, (uint8_t)(M3_SHAPE_TYPE_COUNT - 1));
    case m3_check_jointType:
        return CheckBytes(data, count, (uint8_t)m3_pulleyJoint);
    case m3_check_bodyName:
        return CheckBodyNames(data, count);
    case m3_check_finite32:
        return CheckFinite(data, count * array->elementSize, sizeof(float));
    case m3_check_finite64:
        return CheckFinite(data, count * array->elementSize, sizeof(double));
    case m3_check_manifold:
    case m3_check_pairKey:
    case m3_check_treeNode:
    case m3_check_voxel:
    case m3_check_transform:
        return CheckStructs(world, array, data, count, range);
    }
    return false;
}

bool m3StateValidate(const m3World* world, const m3StateLayout* layout, const uint8_t* in)
{
    size_t cursor = 0;
    for (int32_t i = 0; i < m3_stateTableCount; ++i)
    {
        const m3StateArray* entry = &m3_stateTable[i];
        if ((entry->flags & M3_STATE_SNAPSHOT) == 0)
        {
            continue;
        }
        // A free ring is checked with its pool (snapshot_links.c), which knows
        // where its entries are.
        size_t elements = (size_t)m3ExtentCount(world, &layout->counts, entry->extent);
        if ((entry->flags & M3_STATE_RING) == 0 &&
            !CheckBlock(world, layout, entry, in + cursor, elements))
        {
            return false;
        }
        cursor += (size_t)m3StateArrayBytes(world, layout, entry);
    }
    return true;
}
