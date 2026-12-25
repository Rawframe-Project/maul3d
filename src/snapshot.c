// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Snapshot v1: the portable half of the rollback spine. The format is
// a padding-free little-endian header plus the persistent arrays as
// canonical field blocks, walked by ONE function in ONE order (the
// Maul2D single-source-of-truth rule: the size IS the walk). This is
// the deliberate opposite of a build-locked raw world image: no
// pointers, no layout hash, no SIMD width anywhere in the bytes. The
// header's config hash covers exactly the things that change the
// MEANING of the bytes within a minor version (format version, solver
// revision, precision, FP policy) and restore refuses a mismatch loudly.

#include "snapshot.h"

#include "broad_phase.h"
#include "fpenv.h"
#include "further.h"
#include "heightfield_paint.h"
#include "hull.h"
#include "misuse.h"
#include "shape.h"
#include "snapshot_links.h"
#include "snapshot_mass.h"
#include "snapshot_walk.h"
#include "state_prefix.h"
#include "voxel_coverage.h"
#include "world_internal.h"
#include "world_state.h"

#include <stddef.h>
#include <string.h>

// The math types are canonical field data only because they are
// provably padding-free; a change here is a format version bump.
_Static_assert(sizeof(m3Vec3) == 12, "m3Vec3 must be padding-free");
_Static_assert(sizeof(m3Quat) == 16, "m3Quat must be padding-free");
_Static_assert(sizeof(m3Pos3) == 24, "m3Pos3 must be padding-free");
_Static_assert(sizeof(m3Transform) == 40, "m3Transform must be padding-free");
_Static_assert(sizeof(m3Mat3) == 36, "m3Mat3 must be padding-free");

// The header says which release, which build and which world shape wrote
// the bytes; everything else, pool cursors included, is the state table's.
// It is the prefix, the configuration hash at 16 and the capacities at
// 24, written field by field: as a struct its fields would need padding.
#define M3_SNAPSHOT_CAPACITIES 10

typedef struct m3SnapshotHeader
{
    m3StatePrefix prefix;
    uint64_t configHash;
    int32_t capacities[M3_SNAPSHOT_CAPACITIES];
} m3SnapshotHeader;

_Static_assert(sizeof(m3StatePrefix) + sizeof(uint64_t) +
                       M3_SNAPSHOT_CAPACITIES * sizeof(int32_t) ==
                   M3_SNAPSHOT_HEADER_BYTES,
               "the snapshot header is its fields, with nothing between them");

static void WriteHeader(uint8_t* out, const m3SnapshotHeader* header)
{
    memcpy(out, &header->prefix, sizeof(header->prefix));
    memcpy(out + 16, &header->configHash, sizeof(header->configHash));
    memcpy(out + 24, header->capacities, sizeof(header->capacities));
}

static void ReadHeader(const uint8_t* in, m3SnapshotHeader* header)
{
    memcpy(&header->prefix, in, sizeof(header->prefix));
    memcpy(&header->configHash, in + 16, sizeof(header->configHash));
    memcpy(header->capacities, in + 24, sizeof(header->capacities));
}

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

static uint64_t ConfigHash(void)
{
    // Everything that changes what the serialized bytes MEAN within one
    // minor version, and nothing that does not (SIMD backend and worker
    // count are deliberately absent: the format is portable across them).
    // The minor version itself is the prefix's abiVersion.
    uint64_t h = M3_HASH_INIT;
    int32_t version = (int32_t)M3_SNAPSHOT_VERSION;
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

static M3_NOINLINE int64_t WorldSnapshotSizeWorker(const m3World* world)
{
    if (world == NULL)
    {
        m3Refuse(world, m3_errorInvalid);
        return -1;
    }
    return m3SnapshotBytes(world);
}

int64_t m3World_GetSnapshotSize(const m3World* world)
{
    uint64_t env = m3FloatEnvEnter();
    int64_t result = WorldSnapshotSizeWorker(world);
    m3FloatEnvLeave(env);
    return result;
}

// Zeroes a refused snapshot's buffer over its whole capacity, so no
// bytes an earlier snapshot left there read as this one. A capacity that
// cannot be a block of this target is left alone.
static void ClearSnapshotBuffer(void* buffer, int64_t capacity)
{
    if (buffer != NULL && capacity > 0 && m3SizeFitsMemory(capacity))
    {
        memset(buffer, 0, (size_t)capacity);
    }
}

static M3_NOINLINE m3Result WorldSnapshotWorker(const m3World* world, void* buffer,
                                                int64_t capacity, int64_t* bytesOut)
{
    if (bytesOut != NULL)
    {
        *bytesOut = 0; // cleared before any check, the world's included
    }
    if (world == NULL || buffer == NULL || bytesOut == NULL)
    {
        ClearSnapshotBuffer(buffer, capacity);
        return m3Refuse(world, m3_errorInvalid);
    }
    int64_t size = m3SnapshotBytes(world);
    if (capacity < size)
    {
        // A buffer sized with m3World_GetSnapshotSize always fits, so a short
        // one is the caller's bug as well as a capacity refusal.
        ClearSnapshotBuffer(buffer, capacity);
        m3Refuse(world, m3_errorInvalid);
        return m3_errorCapacity;
    }

    m3SnapshotHeader header;
    memset(&header, 0, sizeof(header));
    header.prefix =
        m3MakeStatePrefix(M3_SNAPSHOT_MAGIC, M3_SNAPSHOT_VERSION, M3_SNAPSHOT_HEADER_BYTES);
    header.configHash = ConfigHash();
    WorldCapacities(world, header.capacities);

    uint8_t* bytes = (uint8_t*)buffer;
    WriteHeader(bytes, &header);
    int64_t written = m3WalkOut(world, bytes + M3_SNAPSHOT_HEADER_BYTES, m3_walkWrite, 1);
    // One walk measures and writes, so the write fills exactly the size the
    // capacity check used.
    M3_ASSERT((int64_t)M3_SNAPSHOT_HEADER_BYTES + written == size);
    (void)written;
    *bytesOut = size; // at most capacity
    return m3_success;
}

m3Result m3World_Snapshot(const m3World* world, void* buffer, int64_t capacity, int64_t* bytesOut)
{
    uint64_t env = m3FloatEnvEnter();
    m3Result result = WorldSnapshotWorker(world, buffer, capacity, bytesOut);
    m3FloatEnvLeave(env);
    return result;
}

M3_NODISCARD static bool BytesZero(const uint8_t* bytes, size_t count)
{
    for (size_t i = 0; i < count; ++i)
    {
        if (bytes[i] != 0)
        {
            return false;
        }
    }
    return true;
}

// The rules a mesh create and its paint enforce, read from one slot's
// content in the buffer: vertices within M3_GEOMETRY_LIMIT, indices into them, and paint
// that passes the material wall. The BVH build and every contact index
// the vertices through these, and contacts mix the paint into friction.
M3_NODISCARD static bool MeshContentFits(const uint8_t* content, int32_t vc, int32_t tc)
{
    for (int32_t i = 0; i < vc; ++i)
    {
        m3Vec3 vertex;
        memcpy(&vertex, content + (size_t)i * sizeof(m3Vec3), sizeof(vertex));
        if (!m3WithinV3(vertex, M3_GEOMETRY_LIMIT))
        {
            return false;
        }
    }
    const uint8_t* indices = content + (size_t)vc * sizeof(m3Vec3);
    for (int32_t i = 0; i < 3 * tc; ++i)
    {
        uint16_t index;
        memcpy(&index, indices + 2 * (size_t)i, sizeof(index));
        if (index >= (uint32_t)vc)
        {
            return false;
        }
    }
    // Paint as m3MeshShape_SetMaterials leaves it: the same wall, with the
    // table entries past the count zero, or no paint at all with every
    // entry and group byte zero.
    const uint8_t* paint = indices + 7 * (size_t)tc;
    int32_t materialCount;
    memcpy(&materialCount, paint, sizeof(materialCount));
    const uint8_t* table = paint + sizeof(materialCount);
    m3MeshSurfaceMaterial materials[M3_MAX_MESH_MATERIALS];
    memcpy(materials, table, sizeof(materials));
    const uint8_t* groups = table + sizeof(materials);
    if (materialCount != 0 && !m3MeshMaterialsValid(materials, materialCount, groups, tc))
    {
        return false;
    }
    size_t used = (size_t)materialCount * sizeof(m3MeshSurfaceMaterial);
    if (!BytesZero(table + used, sizeof(materials) - used))
    {
        return false;
    }
    return materialCount != 0 || BytesZero(groups, (size_t)tc);
}

// The variable-size tail (mesh, hull and heightfield content) parsed
// straight from the buffer: every count within its cap and every section
// inside the buffer, before any byte lands.
// Each tail parser walks its section of the buffer from cursor and
// returns where it ends, or -1 when a count is out of range or a section
// runs past the buffer.
static int64_t MeshTailEnd(const m3World* world, const uint8_t* raw, int64_t size, int64_t cursor)
{
    for (int32_t m = 0; m < world->meshes.meshCapacity; ++m)
    {
        if (size - cursor < 8)
        {
            return -1;
        }
        int32_t vc;
        int32_t tc;
        memcpy(&vc, raw + cursor, 4);
        memcpy(&tc, raw + cursor + 4, 4);
        cursor += 8;
        // A live mesh has the vertices and the triangle a create needs;
        // an empty slot has neither.
        if (vc < 0 || vc > M3_MAX_MESH_VERTICES || tc < 0 || tc > M3_MAX_MESH_TRIANGLES ||
            (vc == 0) != (tc == 0) || (vc > 0 && vc < M3_MESH_MIN_VERTICES))
        {
            return -1; // corrupt counts refuse before any write
        }
        if (tc > 0)
        {
            // Content plus the material section: the
            // count word, the fixed eight-entry table, and a group
            // byte per triangle.
            int64_t content = (int64_t)vc * (int64_t)sizeof(m3Vec3) + 6LL * tc + (int64_t)tc + 4 +
                              (int64_t)(M3_MAX_MESH_MATERIALS * sizeof(m3MeshSurfaceMaterial)) +
                              (int64_t)tc;
            if (size - cursor < content)
            {
                return -1;
            }
            if (!MeshContentFits(raw + cursor, vc, tc))
            {
                return -1;
            }
            cursor += content;
        }
    }
    return cursor;
}

// Each mesh's edge flags as its geometry bakes them: the flags are
// derived, and the contact welding reads them, so a mesh whose stored
// flags differ is one the library never wrote. The tail is the one
// MeshTailEnd checked, read from cursor; its arrays are copied to aligned
// scratch for the bake.
M3_NODISCARD static m3Result MeshEdgesFit(m3World* world, const uint8_t* raw, int64_t cursor)
{
    for (int32_t m = 0; m < world->meshes.meshCapacity; ++m)
    {
        m3MeshData mesh;
        memset(&mesh, 0, sizeof(mesh));
        memcpy(&mesh.vertexCount, raw + cursor, 4);
        memcpy(&mesh.triangleCount, raw + cursor + 4, 4);
        cursor += 8;
        if (mesh.triangleCount == 0)
        {
            continue;
        }
        const uint8_t* content = raw + cursor;
        int64_t vertexBytes = (int64_t)mesh.vertexCount * (int64_t)sizeof(m3Vec3);
        int64_t indexBytes = 6LL * mesh.triangleCount;
        cursor += vertexBytes + indexBytes + 2LL * mesh.triangleCount + 4 +
                  (int64_t)(M3_MAX_MESH_MATERIALS * sizeof(m3MeshSurfaceMaterial));
        if (!m3MeshDataAlloc(&world->heap, &mesh))
        {
            return m3_errorCapacity;
        }
        int32_t* scratch = (int32_t*)m3AllocArray(&world->heap, m3MeshEdgeScratchCount(&mesh),
                                                  (int64_t)sizeof(int32_t));
        if (scratch == NULL)
        {
            m3MeshDataFree(&world->heap, &mesh);
            return m3_errorCapacity;
        }
        memcpy(mesh.vertices, content, (size_t)vertexBytes);
        memcpy(mesh.indices, content + vertexBytes, (size_t)indexBytes);
        m3BakeMeshEdgeFlags(&mesh, scratch);
        bool same = memcmp(mesh.edgeFlags, content + vertexBytes + indexBytes,
                           (size_t)mesh.triangleCount) == 0;
        m3Free(&world->heap, scratch);
        m3MeshDataFree(&world->heap, &mesh);
        if (!same)
        {
            return m3_errorFormat;
        }
    }
    return m3_success;
}

// What follows the four counts of a hull slot that holds one.
static int64_t HullContentBytes(int32_t vertices, int32_t faces, int32_t indices, int32_t edges)
{
    return 4 + 2LL * (int64_t)sizeof(m3Vec3) + (int64_t)sizeof(m3Mat3) +
           (int64_t)vertices * (int64_t)sizeof(m3Vec3) +
           (int64_t)faces * ((int64_t)sizeof(m3Vec3) + 4 + 1 + 2) + (int64_t)indices +
           (int64_t)edges * (int64_t)sizeof(m3HullHalfEdge);
}

static int64_t HullTailEnd(const m3World* world, const uint8_t* raw, int64_t size, int64_t cursor)
{
    // The hull tail: same pre-validation, four counts per
    // slot, content only where vertices exist.
    for (int32_t hIdx = 0; hIdx < world->shapes.shapeCapacity; ++hIdx)
    {
        if (size - cursor < 16)
        {
            return -1;
        }
        int32_t vc;
        int32_t fc;
        int32_t ic;
        int32_t ec;
        memcpy(&vc, raw + cursor, 4);
        memcpy(&fc, raw + cursor + 4, 4);
        memcpy(&ic, raw + cursor + 8, 4);
        memcpy(&ec, raw + cursor + 12, 4);
        cursor += 16;
        if (vc < 0 || vc > M3_HULL_MAX_VERTS || fc < 0 || fc > M3_HULL_MAX_FACES || ic < 0 ||
            ic > M3_HULL_MAX_FACE_INDICES || ec < 0 || ec > M3_HULL_MAX_HALF_EDGES ||
            (vc == 0 && (fc | ic | ec) != 0))
        {
            return -1; // corrupt counts refuse before any write
        }
        if (vc > 0)
        {
            int64_t content = HullContentBytes(vc, fc, ic, ec);
            if (size - cursor < content)
            {
                return -1;
            }
            // The content lands only if it is a hull the builders make.
            m3HullData incoming;
            memset(&incoming, 0, sizeof(incoming));
            m3Walk walk = {NULL, raw, m3_walkRead, cursor - 16};
            if (!m3WalkHull(&walk, &incoming) || !m3HullDataValid(&incoming))
            {
                return -1;
            }
            cursor += content;
        }
    }
    return cursor;
}

// A height field's paint as m3HeightFieldShape_SetMaterials leaves it:
// the count, the table with its entries past the count zero, and a byte
// per cell, each a group below the count or a hole.
M3_NODISCARD static bool HeightFieldPaintFits(const uint8_t* paint, int32_t cellCount)
{
    int32_t materialCount;
    memcpy(&materialCount, paint, sizeof(materialCount));
    m3MeshSurfaceMaterial materials[M3_MAX_MESH_MATERIALS];
    memcpy(materials, paint + sizeof(materialCount), sizeof(materials));
    const uint8_t* cells = paint + sizeof(materialCount) + sizeof(materials);
    if (!m3HeightFieldPaintValid(materials, materialCount, cells, cellCount))
    {
        return false;
    }
    size_t used = (size_t)materialCount * sizeof(m3MeshSurfaceMaterial);
    return BytesZero(paint + sizeof(materialCount) + used, sizeof(materials) - used);
}

static int64_t HeightFieldTailEnd(const m3World* world, const uint8_t* raw, int64_t size,
                                  int64_t cursor)
{
    // The heightfield tail: three count words per slot,
    // samples only where a grid lives.
    for (int32_t hfIdx = 0; hfIdx < world->shapes.shapeCapacity; ++hfIdx)
    {
        if (size - cursor < 12)
        {
            return -1;
        }
        int32_t hnx;
        int32_t hnz;
        float hcell;
        memcpy(&hnx, raw + cursor, 4);
        memcpy(&hnz, raw + cursor + 4, 4);
        memcpy(&hcell, raw + cursor + 8, 4);
        cursor += 12;
        if (hnx < 0 || hnx > M3_MAX_HEIGHTFIELD_SIZE || hnz < 0 || hnz > M3_MAX_HEIGHTFIELD_SIZE ||
            (hnx == 0) != (hnz == 0) || (hnx > 0 && (hnx < 2 || hnz < 2)))
        {
            return -1;
        }
        if (hnx == 0)
        {
            if (hcell != 0.0f)
            {
                return -1; // an empty slot is all zeros
            }
            continue;
        }
        int64_t cells = (int64_t)(hnx - 1) * (hnz - 1);
        int64_t paint = 4 + (int64_t)sizeof(m3MeshSurfaceMaterial) * M3_MAX_MESH_MATERIALS + cells;
        int64_t content = 8 + (int64_t)hnx * hnz * 4 + paint; // min/max, samples, paint
        if (size - cursor < content)
        {
            return -1;
        }
        // The create door's wall, and the extremes it bakes from the
        // samples.
        float storedMin;
        float storedMax;
        memcpy(&storedMin, raw + cursor, 4);
        memcpy(&storedMax, raw + cursor + 4, 4);
        float lo;
        float hi;
        if (m3HeightFieldSamplesCheck(hnx, hnz, hcell, raw + cursor + 8, &lo, &hi) != m3_success ||
            storedMin != lo || storedMax != hi ||
            !HeightFieldPaintFits(raw + cursor + 8 + (int64_t)hnx * hnz * 4, (int32_t)cells))
        {
            return -1;
        }
        cursor += content;
    }
    return cursor;
}

// Whether an incoming world has ground in many pieces, and so a table of
// further manifolds at the end of its tail.
M3_NODISCARD static bool HoldsFurther(const m3World* world, const uint8_t* raw)
{
    const uint8_t* prefix = raw + M3_SNAPSHOT_HEADER_BYTES;
    return m3FurtherInUse(
        world, prefix + m3StateFieldAt(world, offsetof(m3World, meshes.meshPool.alive)),
        prefix + m3StateFieldAt(world, offsetof(m3World, heightFields.hfPool.alive)),
        prefix + m3StateFieldAt(world, offsetof(m3World, voxels.voxelPool.alive)));
}

// Where the table of further manifolds ends, or -1 for one no step can have
// left.
static int64_t FurtherTailEnd(const m3World* world, const uint8_t* raw, int64_t size,
                              int64_t cursor)
{
    const uint8_t* prefix = raw + M3_SNAPSHOT_HEADER_BYTES;
    if (!HoldsFurther(world, raw))
    {
        return cursor;
    }
    int64_t bytes = 4 + m3FurtherBytes(world);
    if (size - cursor < bytes)
    {
        return -1;
    }
    m3FurtherTable table;
    memcpy(&table.count, raw + cursor, 4);
    table.keys = raw + cursor + 4;
    table.manifolds = table.keys + (size_t)world->contacts.furtherCapacity * sizeof(uint64_t);
    memcpy(&table.pairCount, prefix + m3StateFieldAt(world, offsetof(m3World, contacts.pairCount)),
           4);
    table.pairKeys = prefix + m3StateFieldAt(world, offsetof(m3World, contacts.pairKeys));
    table.firsts = prefix + m3StateFieldAt(world, offsetof(m3World, contacts.manifolds));
    table.types = prefix + m3StateFieldAt(world, offsetof(m3World, shapes.shapeType));
    table.sensors = prefix + m3StateFieldAt(world, offsetof(m3World, shapes.shapeSensor));
    return m3FurtherValid(world, &table) && m3FurtherRestZero(world, &table) ? cursor + bytes : -1;
}

M3_NODISCARD static bool TailFits(const m3World* world, const uint8_t* raw, int64_t size,
                                  int64_t cursor)
{
    cursor = MeshTailEnd(world, raw, size, cursor);
    cursor = cursor < 0 ? -1 : HullTailEnd(world, raw, size, cursor);
    cursor = cursor < 0 ? -1 : HeightFieldTailEnd(world, raw, size, cursor);
    cursor = cursor < 0 ? -1 : FurtherTailEnd(world, raw, size, cursor);
    return cursor == size;
}

// Events are transient observers: a restore clears them.
static void ClearEvents(m3World* world)
{
    world->events.beginEventCount = 0;
    world->events.endEventCount = 0;
    world->events.sensorBeginEventCount = 0;
    world->events.sensorEndEventCount = 0;
    world->events.fragmentEventCount = 0;
    world->contacts.stepVetoCount = 0;
    world->contacts.replayVetoCount = 0;
    world->events.fragmentRecipeCount = 0;
    world->events.fragmentDropped = 0;
    world->events.hitEventCount = 0;
    world->events.hitEventsDropped = 0;
    world->events.moveEventCount = 0;
    world->joints.jointBreakEventCount = 0;
    world->lastInvH = 0.0f; // readback reads 0 until the next step
}

// What the pair update keeps between steps from the pairs it saw, the
// frozen buffer, the destroy's pair index and its dead slots, describes
// the world before the restore: the next update rebuilds it from the tree.
static void ForgetPairMemory(m3World* world)
{
    world->contacts.sleepingPairCount = 0;
    world->contacts.pairsFullQuery = 1;
    world->contacts.pairIndexFresh = 0;
    if (world->contacts.frozenDeadCount > 0)
    {
        memset(world->contacts.frozenDeadBefore, 0,
               (size_t)world->shapes.shapeCapacity * sizeof(int32_t));
        world->contacts.frozenDeadCount = 0;
    }
}

// Frees the stage's arrays, not what they hold.
static void FreeStageArrays(m3World* world, m3RestoreStage* stage)
{
    m3Free(&world->heap, stage->meshes);
    m3Free(&world->heap, stage->meshBvhs);
    m3Free(&world->heap, stage->heightFields);
    m3Free(&world->heap, (void*)stage->voxelTrees);
    m3Free(&world->heap, (void*)stage->hulls);
    memset(stage, 0, sizeof(*stage));
}

void m3RestoreDrop(m3World* world, m3RestoreStage* stage)
{
    m3Heap* heap = &world->heap;
    for (int32_t m = 0; stage->meshes != NULL && m < world->meshes.meshCapacity; ++m)
    {
        m3MeshDataFree(heap, &stage->meshes[m]);
    }
    for (int32_t m = 0; stage->meshBvhs != NULL && m < world->meshes.meshCapacity; ++m)
    {
        m3MeshBvhFree(heap, &stage->meshBvhs[m]);
    }
    for (int32_t h = 0; stage->heightFields != NULL && h < world->shapes.shapeCapacity; ++h)
    {
        m3HeightFieldDataFree(heap, &stage->heightFields[h]);
    }
    for (int32_t v = 0; stage->voxelTrees != NULL && v < world->voxels.voxelCapacity; ++v)
    {
        m3Free(heap, stage->voxelTrees[v]);
    }
    for (int32_t h = 0; stage->hulls != NULL && h < world->shapes.shapeCapacity; ++h)
    {
        m3Free(heap, stage->hulls[h]);
    }
    FreeStageArrays(world, stage);
}

// A zeroed array of count elements, or NULL when refused; no elements
// need no memory.
M3_NODISCARD static bool StageArray(m3Heap* heap, void** out, int32_t count, int32_t elementSize)
{
    *out = count > 0 ? m3AllocZeroed(heap, count * elementSize) : NULL;
    return count <= 0 || *out != NULL;
}

// Whether every live incoming chunk's surface stays within the box
// limit, as every chunk this build lands does. Each is copied out first,
// since the buffer need not be aligned for a chunk.
M3_NODISCARD static bool VoxelSurfacesFit(m3World* world, const uint8_t* raw)
{
    const uint8_t* prefix = raw + M3_SNAPSHOT_HEADER_BYTES;
    const uint8_t* alive =
        prefix + m3StateFieldAt(world, offsetof(m3World, voxels.voxelPool.alive));
    const uint8_t* chunks = prefix + m3StateFieldAt(world, offsetof(m3World, voxels.voxelData));
    for (int32_t v = 0; v < world->voxels.voxelCapacity; ++v)
    {
        if (alive[v] == 0)
        {
            continue;
        }
        memcpy(world->voxels.voxelStage, chunks + (size_t)v * sizeof(m3VoxelChunkData),
               sizeof(m3VoxelChunkData));
        if (!m3VoxelSurfaceFits(world, world->voxels.voxelStage))
        {
            return false;
        }
    }
    return true;
}

// Takes the memory for every hull whose slot in the world has none.
M3_NODISCARD static bool StageHulls(m3World* world, const uint8_t* raw, m3RestoreStage* stage)
{
    int64_t cursor = stage->hullCursor;
    for (int32_t h = 0; h < world->shapes.shapeCapacity; ++h)
    {
        int32_t counts[4];
        memcpy(counts, raw + cursor, sizeof(counts));
        cursor += (int64_t)sizeof(counts);
        if (counts[0] == 0)
        {
            continue;
        }
        cursor += HullContentBytes(counts[0], counts[1], counts[2], counts[3]);
        if (stage->hulls != NULL && world->hulls.hullData[h] == NULL)
        {
            stage->hulls[h] = (m3HullData*)m3AllocZeroed(&world->heap, (int64_t)sizeof(m3HullData));
            if (stage->hulls[h] == NULL)
            {
                return false;
            }
        }
    }
    return true;
}

// Fills the stage from a buffer whose every byte has been checked, so a
// false return means only that the allocator refused.
M3_NODISCARD static bool PrepareRestore(m3World* world, const uint8_t* raw, int64_t size,
                                        int64_t fixed, m3RestoreStage* stage)
{
    m3Heap* heap = &world->heap;
    int32_t meshCap = world->meshes.meshCapacity;
    int32_t shapeCap = world->shapes.shapeCapacity;
    int32_t voxelCap = world->voxels.voxelCapacity;
    memset(stage, 0, sizeof(*stage));
    if (!StageArray(heap, (void**)&stage->meshes, meshCap, (int32_t)sizeof(m3MeshData)) ||
        !StageArray(heap, (void**)&stage->meshBvhs, meshCap, (int32_t)sizeof(m3MeshBvh)) ||
        !StageArray(heap, (void**)&stage->heightFields, shapeCap,
                    (int32_t)sizeof(m3HeightFieldData)) ||
        !StageArray(heap, (void**)&stage->voxelTrees, voxelCap, (int32_t)sizeof(void*)) ||
        !StageArray(heap, (void**)&stage->hulls, shapeCap, (int32_t)sizeof(m3HullData*)))
    {
        return false;
    }
    m3Walk walk = {NULL, raw, m3_walkRead, fixed};
    for (int32_t m = 0; m < meshCap; ++m)
    {
        if (!m3WalkMesh(heap, &walk, &stage->meshes[m]))
        {
            return false;
        }
    }
    stage->hullCursor = walk.cursor;
    walk.cursor = HullTailEnd(world, raw, size, stage->hullCursor);
    if (!StageHulls(world, raw, stage))
    {
        return false;
    }
    for (int32_t h = 0; h < shapeCap; ++h)
    {
        if (!m3WalkHeightField(heap, &walk, &stage->heightFields[h]))
        {
            return false;
        }
    }
    // The derived trees follow the incoming pools, read from the prefix.
    const uint8_t* prefix = raw + M3_SNAPSHOT_HEADER_BYTES;
    const uint8_t* meshAlive =
        prefix + m3StateFieldAt(world, offsetof(m3World, meshes.meshPool.alive));
    for (int32_t m = 0; m < meshCap; ++m)
    {
        if (meshAlive[m] != 0 && !m3MeshBvhBuild(heap, &stage->meshBvhs[m], &stage->meshes[m]))
        {
            return false;
        }
    }
    const uint8_t* voxelAlive =
        prefix + m3StateFieldAt(world, offsetof(m3World, voxels.voxelPool.alive));
    for (int32_t v = 0; v < voxelCap; ++v)
    {
        if (voxelAlive[v] != 0 && world->voxels.voxelTrees[v] == NULL)
        {
            stage->voxelTrees[v] = m3AllocZeroed(heap, M3_VOXEL_TREE_BYTES);
            if (stage->voxelTrees[v] == NULL)
            {
                return false;
            }
        }
    }
    // The world takes the table here, before anything lands: one it has and
    // does not use changes nothing.
    stage->further = HoldsFurther(world, raw) ? raw + walk.cursor : NULL;
    return stage->further == NULL || m3FurtherReserve(world);
}

// Lands the further manifolds. A world without ground in many pieces has
// none, whether it has the table or not.
static void CommitFurther(m3World* world, const uint8_t* table)
{
    m3Contacts* contacts = &world->contacts;
    size_t room = (size_t)contacts->furtherCapacity;
    contacts->furtherCount = 0;
    if (table != NULL)
    {
        memcpy(&contacts->furtherCount, table, 4);
        memcpy(contacts->furtherKeys, table + 4, room * sizeof(uint64_t));
        memcpy(contacts->furtherManifolds, table + 4 + room * sizeof(uint64_t),
               room * sizeof(m3Manifold));
    }
    else if (contacts->furtherKeys != NULL)
    {
        memset(contacts->furtherKeys, 0, room * sizeof(uint64_t));
        memset(contacts->furtherManifolds, 0, room * sizeof(m3Manifold));
    }
}

static void LandHulls(m3World* world, const m3RestoreStage* stage)
{
    m3Walk walk = {NULL, stage->data, m3_walkRead, stage->hullCursor};
    for (int32_t i = 0; i < world->shapes.shapeCapacity; ++i)
    {
        if (stage->hulls != NULL && stage->hulls[i] != NULL)
        {
            world->hulls.hullData[i] = stage->hulls[i]; // the slot had none
        }
        bool landed = m3WalkHullSlot(&walk, world->hulls.hullData[i]);
        M3_ASSERT(landed); // the counts were checked before the stage
        (void)landed;
    }
}

// Lands the checked buffer and the whole stage; allocates nothing. The
// frozen-pair buffer came from a pair list the restore replaced, so the
// next update requeries the whole tree. Mesh BVHs and voxel surfaces are
// pure functions of the restored content, so they match the ones create
// built; voxel surfaces rebuild here, into storage the world keeps for
// them.
void m3RestoreCommit(m3World* world, m3RestoreStage* stage)
{
    const uint8_t* raw = stage->data;
    m3Heap* heap = &world->heap;
    ClearEvents(world);
    m3StateWalk(world, NULL, raw + M3_SNAPSHOT_HEADER_BYTES, 1);
    LandHulls(world, stage);
    // Mass, center, inertia and extents are a function of each body's
    // type and shapes, rebuilt by the function every change to those
    // calls, so they match the source world's bit for bit.
    for (int32_t b = 0; b < world->bodies.bodyPool.maxIndex; ++b)
    {
        if (world->bodies.bodyPool.alive[b] != 0)
        {
            m3RecomputeMass(world, b);
        }
    }
    // A stage array is NULL only for a pool of capacity zero, which the
    // loops then never enter.
    for (int32_t m = 0;
         stage->meshes != NULL && stage->meshBvhs != NULL && m < world->meshes.meshCapacity; ++m)
    {
        m3MeshDataFree(heap, &world->meshes.meshData[m]);
        world->meshes.meshData[m] = stage->meshes[m];
        m3MeshBvhFree(heap, &world->meshes.meshBvh[m]);
        world->meshes.meshBvh[m] = stage->meshBvhs[m];
    }
    for (int32_t h = 0; stage->heightFields != NULL && h < world->shapes.shapeCapacity; ++h)
    {
        m3HeightFieldDataFree(heap, &world->heightFields.hfData[h]);
        world->heightFields.hfData[h] = stage->heightFields[h];
    }
    for (int32_t v = 0; stage->voxelTrees != NULL && v < world->voxels.voxelCapacity; ++v)
    {
        if (stage->voxelTrees[v] != NULL)
        {
            world->voxels.voxelTrees[v] = stage->voxelTrees[v]; // the slot had none
        }
    }
    CommitFurther(world, stage->further);
    FreeStageArrays(world, stage);
    for (int32_t v = 0; v < world->voxels.voxelCapacity; ++v)
    {
        if (world->voxels.voxelPool.alive[v] != 0)
        {
            m3VoxelSurfaceBuild(world, v);
        }
        else
        {
            memset(&world->voxels.voxelSurface[v], 0, sizeof(m3VoxelSurface));
        }
    }
    ForgetPairMemory(world);
    world->broadphase.candidatesFresh = 0;
    m3RebuildPlaneList(world);
    for (int32_t v = 0; v < world->voxels.voxelPool.maxIndex; ++v)
    {
        world->voxels.voxelShape[v] = -1;
    }
    for (int32_t s = 0; s < world->shapes.shapePool.maxIndex; ++s)
    {
        if (world->shapes.shapePool.alive[s] != 0 && world->shapes.shapeVoxelIndex[s] >= 0)
        {
            world->voxels.voxelShape[world->shapes.shapeVoxelIndex[s]] = s;
        }
    }
    m3VoxelCoverageRefreshAll(world);
    // The links check knows the tree fits together, but a leaf's box can be
    // held against its shape only now that the shape's content has landed.
    m3MendStandingLeaves(world);
}

m3Result m3RestorePrepare(m3World* world, const void* data, int64_t size, m3RestoreStage* stage)
{
    memset(stage, 0, sizeof(*stage));
    if (data == NULL)
    {
        return m3_errorFormat;
    }
    m3Result prefix = m3CheckStatePrefix(data, size, M3_SNAPSHOT_MAGIC, M3_SNAPSHOT_VERSION,
                                         M3_SNAPSHOT_HEADER_BYTES);
    if (prefix != m3_success)
    {
        return prefix;
    }
    m3SnapshotHeader header;
    ReadHeader((const uint8_t*)data, &header);
    if (header.configHash != ConfigHash())
    {
        return m3_errorVersion; // another build, or another solver revision
    }
    int32_t capacities[M3_SNAPSHOT_CAPACITIES];
    WorldCapacities(world, capacities);
    if (memcmp(header.capacities, capacities, sizeof(capacities)) != 0)
    {
        return m3_errorFormat; // another world shape
    }
    // Every byte is checked before any lands, so a refusal is atomic: the
    // fixed prefix against its table entries (indices and cursors in
    // range, flags that are flags, finite floats), then the variable
    // tail parsed straight from the buffer.
    int64_t fixed =
        (int64_t)M3_SNAPSHOT_HEADER_BYTES + m3WalkBlocks(world, NULL, NULL, m3_walkMeasure, 0);
    if (size < fixed)
    {
        return m3_errorFormat;
    }
    const uint8_t* raw = (const uint8_t*)data;
    if (!m3StateValidate(world, raw + M3_SNAPSHOT_HEADER_BYTES) ||
        !TailFits(world, raw, size, fixed) || !VoxelSurfacesFit(world, raw))
    {
        return m3_errorFormat;
    }
    // Then the structures as wholes, which the block checks make safe to
    // walk: what a step follows must be what the engine could have written.
    m3Result links = m3SnapshotLinksCheck(world, raw + M3_SNAPSHOT_HEADER_BYTES);
    if (links != m3_success)
    {
        return links;
    }
    m3Result masses = m3SnapshotMassesFit(world, raw, raw + M3_SNAPSHOT_HEADER_BYTES,
                                          MeshTailEnd(world, raw, size, fixed));
    if (masses != m3_success)
    {
        return masses;
    }
    m3Result edges = MeshEdgesFit(world, raw, fixed);
    if (edges != m3_success)
    {
        return edges;
    }
    if (!PrepareRestore(world, raw, size, fixed, stage))
    {
        m3RestoreDrop(world, stage);
        return m3_errorCapacity; // the world is as it was
    }
    stage->data = raw;
    return m3_success;
}

static M3_NOINLINE m3Result WorldRestoreWorker(m3World* world, const void* data, int64_t size)
{
    if (m3WorldBusy(world))
    {
        return m3Refuse(world, m3_errorBusy);
    }
    // A snapshot is untrusted data: bytes that fail a check, a short or
    // truncated buffer included, are refused with m3_errorFormat, bytes
    // another minor version or build wrote with m3_errorVersion, and neither
    // counts misuse. Only arguments a correct program never passes do,
    // a size no buffer of this target can have included.
    if (world == NULL || size < 0 || !m3SizeFitsMemory(size) || (data == NULL && size > 0))
    {
        return m3Refuse(world, m3_errorInvalid);
    }
    m3RestoreStage stage;
    m3Result prepared = m3RestorePrepare(world, data, size, &stage);
    if (prepared != m3_success)
    {
        return prepared;
    }
    m3RestoreCommit(world, &stage);
    return m3_success;
}

m3Result m3World_Restore(m3World* world, const void* data, int64_t size)
{
    uint64_t env = m3FloatEnvEnter();
    m3Result result = WorldRestoreWorker(world, data, size);
    m3FloatEnvLeave(env);
    return result;
}
