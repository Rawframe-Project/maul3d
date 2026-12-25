// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The snapshot walk and the size measures taken with it: one walk sizes,
// writes and reads every byte after the header, so a measure and a walk
// cannot disagree.

#include "snapshot_walk.h"

#include "further.h"
#include "state_prefix.h"
#include "world_internal.h"
#include "world_state.h"

#include <string.h>

// Little-endian only until a big-endian CI cell exists to prove the
// swap path; the walker is the single place a swap would live.
#if defined(__BYTE_ORDER__) && (__BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__)
#error "maul3d snapshots are little-endian only (add the swap in m3WalkBlocks first)"
#endif

static void Block(m3Walk* walk, void* ptr, int32_t bytes)
{
    if (walk->mode == m3_walkWrite)
    {
        memcpy(walk->out + walk->cursor, ptr, (size_t)bytes);
    }
    else if (walk->mode == m3_walkRead)
    {
        memcpy(ptr, walk->in + walk->cursor, (size_t)bytes);
    }
    walk->cursor += bytes;
}

// Counts land first; the read pass sizes the slot through the alloc gate
// before its content arrives. The BVH stays derived and rebuilds after
// restore. A material-free mesh writes zeros for its material table.
bool m3WalkMesh(m3Heap* heap, m3Walk* walk, m3MeshData* mesh)
{
    Block(walk, &mesh->vertexCount, 4);
    Block(walk, &mesh->triangleCount, 4);
    if (walk->mode == m3_walkRead && !m3MeshDataAlloc(heap, mesh))
    {
        return false; // corrupt counts or no memory
    }
    if (mesh->triangleCount == 0)
    {
        return true;
    }
    Block(walk, mesh->vertices, mesh->vertexCount * (int32_t)sizeof(m3Vec3));
    Block(walk, mesh->indices, 3 * mesh->triangleCount * (int32_t)sizeof(uint16_t));
    Block(walk, mesh->edgeFlags, mesh->triangleCount);
    Block(walk, &mesh->materialCount, 4);
    if (walk->mode == m3_walkRead &&
        (mesh->materialCount < 0 || mesh->materialCount > M3_MAX_MESH_MATERIALS))
    {
        return false;
    }
    Block(walk, mesh->materials, (int32_t)sizeof(mesh->materials));
    Block(walk, mesh->triMaterials, mesh->triangleCount);
    return true;
}

M3_NODISCARD static bool HullCountsValid(const m3HullData* hull)
{
    return hull->vertexCount >= 0 && hull->vertexCount <= M3_HULL_MAX_VERTS &&
           hull->faceCount >= 0 && hull->faceCount <= M3_HULL_MAX_FACES && hull->indexCount >= 0 &&
           hull->indexCount <= M3_HULL_MAX_FACE_INDICES && hull->edgeCount >= 0 &&
           hull->edgeCount <= M3_HULL_MAX_HALF_EDGES &&
           (hull->vertexCount != 0 || (hull->faceCount | hull->indexCount | hull->edgeCount) == 0);
}

// Only the used prefix of each hull array travels; an empty slot costs
// 16 bytes. The read pass wipes a lived-in slot so the unused tail is
// canonical zeros. An empty slot already is (create fills prefixes,
// release wipes), and wiping every slot made restore five times slower
// than snapshot.
bool m3WalkHull(m3Walk* walk, m3HullData* hull)
{
    int32_t hadContent = hull->vertexCount; // read before the counts land
    Block(walk, &hull->vertexCount, 4);
    Block(walk, &hull->faceCount, 4);
    Block(walk, &hull->indexCount, 4);
    Block(walk, &hull->edgeCount, 4);
    if (walk->mode == m3_walkRead)
    {
        if (!HullCountsValid(hull))
        {
            return false;
        }
        if (hadContent > 0)
        {
            int32_t vc = hull->vertexCount;
            int32_t fc = hull->faceCount;
            int32_t ic = hull->indexCount;
            int32_t ec = hull->edgeCount;
            memset(hull, 0, sizeof(*hull));
            hull->vertexCount = vc;
            hull->faceCount = fc;
            hull->indexCount = ic;
            hull->edgeCount = ec;
        }
    }
    if (hull->vertexCount > 0)
    {
        Block(walk, &hull->unitMass, 4);
        Block(walk, &hull->unitCom, (int32_t)sizeof(m3Vec3));
        Block(walk, &hull->unitInertiaCom, (int32_t)sizeof(m3Mat3));
        Block(walk, &hull->center, (int32_t)sizeof(m3Vec3));
        Block(walk, hull->vertices, hull->vertexCount * (int32_t)sizeof(m3Vec3));
        Block(walk, hull->faceNormals, hull->faceCount * (int32_t)sizeof(m3Vec3));
        Block(walk, hull->faceOffsets, hull->faceCount * (int32_t)sizeof(float));
        Block(walk, hull->faceVertCounts, hull->faceCount);
        Block(walk, hull->faceVertStart, hull->faceCount * (int32_t)sizeof(uint16_t));
        Block(walk, hull->faceIndices, hull->indexCount);
        Block(walk, hull->edges, hull->edgeCount * (int32_t)sizeof(m3HullHalfEdge));
    }
    return true;
}

bool m3WalkHullSlot(m3Walk* walk, m3HullData* hull)
{
    int32_t counts[4] = {0};
    if (hull != NULL)
    {
        return m3WalkHull(walk, hull);
    }
    Block(walk, counts, (int32_t)sizeof(counts));
    return (counts[0] | counts[1] | counts[2] | counts[3]) == 0;
}

// Counts first, then the baked extremes and the raw samples; the read
// pass refuses hostile counts and sizes through the alloc gate.
bool m3WalkHeightField(m3Heap* heap, m3Walk* walk, m3HeightFieldData* hf)
{
    Block(walk, &hf->nx, 4);
    Block(walk, &hf->nz, 4);
    Block(walk, &hf->cellSize, 4);
    if (walk->mode == m3_walkRead)
    {
        bool valid = hf->nx >= 0 && hf->nx <= M3_MAX_HEIGHTFIELD_SIZE && hf->nz >= 0 &&
                     hf->nz <= M3_MAX_HEIGHTFIELD_SIZE && (hf->nx == 0) == (hf->nz == 0) &&
                     (hf->nx == 0 || (hf->nx >= 2 && hf->nz >= 2));
        if (!valid || !m3HeightFieldDataAlloc(heap, hf))
        {
            return false;
        }
    }
    if (hf->nx > 0)
    {
        Block(walk, &hf->minHeight, 4);
        Block(walk, &hf->maxHeight, 4);
        Block(walk, hf->heights, hf->nx * hf->nz * (int32_t)sizeof(float));
        Block(walk, &hf->materialCount, 4);
        if (walk->mode == m3_walkRead &&
            (hf->materialCount < 0 || hf->materialCount > M3_MAX_MESH_MATERIALS))
        {
            return false;
        }
        Block(walk, hf->materials, (int32_t)sizeof(hf->materials));
        Block(walk, hf->cellMaterials, m3HeightFieldCellCount(hf));
    }
    return true;
}

// The further manifolds: their count, then the entries, only where the world
// has ground in many pieces; in the whole form, the whole table.
static void WalkFurther(m3Walk* walk, m3World* world, const m3StateLayout* layout)
{
    m3Contacts* contacts = &world->contacts;
    if (m3FurtherInUse(&layout->counts, world->meshes.meshPool.alive,
                       world->heightFields.hfPool.alive, world->voxels.voxelPool.alive))
    {
        int32_t room = layout->whole ? contacts->furtherCapacity : contacts->furtherCount;
        Block(walk, &contacts->furtherCount, 4);
        Block(walk, contacts->furtherKeys, room * (int32_t)sizeof(uint64_t));
        Block(walk, contacts->furtherManifolds, room * (int32_t)sizeof(m3Manifold));
    }
}

int32_t m3TailSlots(const m3World* world, const m3StateLayout* layout, m3StatePool pool)
{
    return layout->whole ? m3StatePoolOf(world, pool)->capacity : layout->counts.used[pool];
}

// The snapshot byte stream: the state table's blocks, then the variable-size
// per-slot content (meshes, hulls, height fields) and the further manifolds
// last, so that a restore can place every block and check every size straight
// from the buffer. The walk takes the world writable because a restore reads
// single slots through it.
int64_t m3WalkOut(const m3World* world, const m3StateLayout* layout, uint8_t* out, m3WalkMode mode)
{
    M3_ASSERT(mode != m3_walkRead);
    m3World* w = (m3World*)world;
    m3Walk walk = {out, NULL, mode, 0};
    walk.cursor =
        mode == m3_walkWrite ? m3StateWrite(world, layout, out) : m3StateBytes(world, layout);
    bool ok = true;
    for (int32_t m = 0; ok && m < m3TailSlots(world, layout, m3_pool_mesh); ++m)
    {
        ok = m3WalkMesh(&w->heap, &walk, &w->meshes.meshData[m]);
    }
    for (int32_t i = 0; ok && i < m3TailSlots(world, layout, m3_pool_hull); ++i)
    {
        ok = m3WalkHullSlot(&walk, w->hulls.hullData[i]);
    }
    for (int32_t i = 0; ok && i < m3TailSlots(world, layout, m3_pool_heightField); ++i)
    {
        ok = m3WalkHeightField(&w->heap, &walk, &w->heightFields.hfData[i]);
    }
    M3_ASSERT(ok); // only a read refuses
    WalkFurther(&walk, w, layout);
    return ok ? walk.cursor : -1;
}

int64_t m3SnapshotBytes(const m3World* world)
{
    m3StateLayout layout = m3StateLayoutOf(world);
    return (int64_t)M3_SNAPSHOT_HEADER_BYTES + m3WalkOut(world, &layout, NULL, m3_walkMeasure);
}

// What the places of a pool that are not in use would add, each with an empty
// record of its content.
static int64_t EmptyRecords(const m3World* world, const m3StateLayout* layout, m3StatePool pool,
                            int64_t record)
{
    return (m3StatePoolOf(world, pool)->capacity - layout->counts.used[pool]) * record;
}

// The whole form's size from the world's own: the arrays at their capacities,
// the empty records and the room of the further manifolds, without a walk over
// the places that are not in use.
int64_t m3SnapshotMostOf(const m3World* world, const m3StateLayout* layout, int64_t size)
{
    m3StateLayout whole = *layout;
    whole.whole = true;
    m3World* w = (m3World*)world;
    m3MeshData mesh;
    m3HeightFieldData field;
    memset(&mesh, 0, sizeof(mesh));
    memset(&field, 0, sizeof(field));
    m3Walk meshes = {NULL, NULL, m3_walkMeasure, 0};
    m3Walk hulls = {NULL, NULL, m3_walkMeasure, 0};
    m3Walk fields = {NULL, NULL, m3_walkMeasure, 0};
    m3Walk own = {NULL, NULL, m3_walkMeasure, 0};
    m3Walk room = {NULL, NULL, m3_walkMeasure, 0};
    bool ok = m3WalkMesh(&w->heap, &meshes, &mesh) && m3WalkHullSlot(&hulls, NULL) &&
              m3WalkHeightField(&w->heap, &fields, &field);
    M3_ASSERT(ok); // only a read refuses
    (void)ok;
    WalkFurther(&own, w, layout);
    WalkFurther(&room, w, &whole);
    return size + m3StateBytes(world, &whole) - m3StateBytes(world, layout) +
           EmptyRecords(world, layout, m3_pool_mesh, meshes.cursor) +
           EmptyRecords(world, layout, m3_pool_hull, hulls.cursor) +
           EmptyRecords(world, layout, m3_pool_heightField, fields.cursor) + room.cursor -
           own.cursor;
}

int64_t m3SnapshotMostBytes(const m3World* world)
{
    m3StateLayout layout = m3StateLayoutOf(world);
    int64_t size =
        (int64_t)M3_SNAPSHOT_HEADER_BYTES + m3WalkOut(world, &layout, NULL, m3_walkMeasure);
    return m3SnapshotMostOf(world, &layout, size);
}
