// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Voxel seams: chunk links and face coverage.

#include "voxel_coverage.h"

#include <string.h>

// Where a slot's chunk stands: its body's place and its own turned offset
// from there, kept apart so that the difference of two chunks on one body
// does not depend on where the body is. Not aligned for a free slot and a
// chunk that is turned at all.
typedef struct ChunkPlace
{
    m3Pos3 body;
    m3Vec3 offset;
    float cellSize;
    bool aligned;
} ChunkPlace;

static ChunkPlace PlaceOf(const m3World* world, int32_t slot)
{
    static const m3Quat identity = {0.0f, 0.0f, 0.0f, 1.0f};
    ChunkPlace place = {{0.0, 0.0, 0.0}, {0.0f, 0.0f, 0.0f}, 0.0f, false};
    if (world->voxels.voxelPool.alive[slot] == 0)
    {
        return place;
    }
    int32_t shape = world->voxels.voxelShape[slot];
    const m3Transform* xf = &world->bodies.transforms[world->shapes.shapeBody[shape]];
    m3Quat q = xf->q;
    if (world->shapes.shapeHasOffset[shape] != 0)
    {
        q = m3MulQuat(q, world->shapes.shapeLocalRot[shape]);
        place.offset = m3RotateVec3(xf->q, world->shapes.shapeLocalPos[shape]);
    }
    place.body = xf->p;
    place.cellSize = world->voxels.voxelData[slot].cellSize;
    // NOLINTNEXTLINE(bugprone-suspicious-memory-comparison): bitwise identity
    place.aligned = memcmp(&q, &identity, sizeof(m3Quat)) == 0;
    return place;
}

// The face of chunk a that chunk b sits on, exactly one chunk width along
// exactly one axis (the contract), or -1: 0 and 1 for x, 2 and 3 for y, 4
// and 5 for z, the lower side first.
static int32_t FaceToward(const ChunkPlace* a, const ChunkPlace* b)
{
    if (!a->aligned || !b->aligned || a->cellSize != b->cellSize)
    {
        return -1;
    }
    double extent = (double)((float)M3_VOXEL_DIM * a->cellSize);
    const double d[3] = {(b->body.x - a->body.x) + ((double)b->offset.x - (double)a->offset.x),
                         (b->body.y - a->body.y) + ((double)b->offset.y - (double)a->offset.y),
                         (b->body.z - a->body.z) + ((double)b->offset.z - (double)a->offset.z)};
    for (int32_t axis = 0; axis < 3; ++axis)
    {
        if (d[(axis + 1) % 3] == 0.0 && d[(axis + 2) % 3] == 0.0 &&
            (d[axis] == extent || d[axis] == -extent))
        {
            return 2 * axis + (d[axis] > 0.0 ? 1 : 0);
        }
    }
    return -1;
}

// A slot's six links from every chunk's place, the highest slot where
// several chunks stand in one place; true when one changed.
M3_NODISCARD static bool LinkSlot(m3World* world, int32_t slot, const ChunkPlace* place)
{
    int32_t links[6] = {-1, -1, -1, -1, -1, -1};
    for (int32_t b = 0; place->aligned && b < world->voxels.voxelPool.maxIndex; ++b)
    {
        ChunkPlace other = PlaceOf(world, b);
        int32_t face = b == slot ? -1 : FaceToward(place, &other);
        if (face >= 0)
        {
            links[face] = b;
        }
    }
    int32_t* kept = &world->voxels.voxelNeighbors[(size_t)slot * 6];
    bool changed = memcmp(kept, links, sizeof(links)) != 0;
    memcpy(kept, links, sizeof(links));
    return changed;
}

// Whether one of a slot's links leads to another.
M3_NODISCARD static bool LinksTo(const m3World* world, int32_t slot, int32_t to)
{
    const int32_t* links = &world->voxels.voxelNeighbors[(size_t)slot * 6];
    return links[0] == to || links[1] == to || links[2] == to || links[3] == to || links[4] == to ||
           links[5] == to;
}

// Is the axis-aligned layer just OUTSIDE face `face` of the box
// fully filled? Looks into the slot's own grid, or across the weld
// into the neighbor's border layer when the box touches the chunk
// boundary.
M3_NODISCARD static bool VoxelFaceCovered(const m3World* world, int32_t slot, const uint8_t lo[3],
                                          const uint8_t hi[3], int32_t face)
{
    static const int32_t axisOf[6] = {0, 0, 1, 1, 2, 2};
    static const int32_t signOf[6] = {-1, 1, -1, 1, -1, 1};
    int32_t axis = axisOf[face];
    int32_t sign = signOf[face];
    int32_t layer = sign < 0 ? (int32_t)lo[axis] - 1 : (int32_t)hi[axis] + 1;
    const m3VoxelChunkData* grid = &world->voxels.voxelData[slot];
    if (layer < 0 || layer >= M3_VOXEL_DIM)
    {
        int32_t neighbor = world->voxels.voxelNeighbors[slot * 6 + face];
        if (neighbor < 0)
        {
            return false; // no weld: the face is exposed to the world
        }
        grid = &world->voxels.voxelData[neighbor];
        layer = sign < 0 ? M3_VOXEL_DIM - 1 : 0; // the mirrored border
    }
    int32_t u = (axis + 1) % 3;
    int32_t v = (axis + 2) % 3;
    for (int32_t i = lo[u]; i <= hi[u]; ++i)
    {
        for (int32_t j = lo[v]; j <= hi[v]; ++j)
        {
            int32_t c[3];
            c[axis] = layer;
            c[u] = i;
            c[v] = j;
            if (!m3VoxelGet(grid, c[0], c[1], c[2]))
            {
                return false;
            }
        }
    }
    return true;
}

void m3VoxelCoverageBuild(m3World* world, int32_t slot)
{
    m3VoxelSurface* surface = &world->voxels.voxelSurface[slot];
    for (int32_t b = 0; b < surface->boxCount; ++b)
    {
        uint8_t covered = 0;
        for (int32_t face = 0; face < 6; ++face)
        {
            if (VoxelFaceCovered(world, slot, surface->boxLo[b], surface->boxHi[b], face))
            {
                covered |= (uint8_t)(1u << face);
            }
        }
        surface->boxCovered[b] = covered;
    }
}

void m3VoxelCoverageRefreshAround(m3World* world, int32_t slot)
{
    m3VoxelCoverageBuild(world, slot);
    for (int32_t a = 0; a < world->voxels.voxelPool.maxIndex; ++a)
    {
        // Its border coverage reads THIS grid. Asked from its side: where
        // chunks stand in one place, the slot links back to one of them.
        if (LinksTo(world, a, slot))
        {
            m3VoxelCoverageBuild(world, a);
        }
    }
}

void m3VoxelCoverageRefreshAll(m3World* world)
{
    for (int32_t v = 0; v < world->voxels.voxelCapacity; ++v)
    {
        ChunkPlace place = PlaceOf(world, v);
        (void)LinkSlot(world, v, &place);
        if (world->voxels.voxelPool.alive[v] != 0)
        {
            m3VoxelCoverageBuild(world, v);
        }
    }
}

void m3VoxelRelink(m3World* world, int32_t slot)
{
    ChunkPlace place = PlaceOf(world, slot);
    for (int32_t a = 0; a < world->voxels.voxelPool.maxIndex; ++a)
    {
        ChunkPlace other = PlaceOf(world, a);
        if (a != slot && !LinksTo(world, a, slot) && FaceToward(&other, &place) < 0)
        {
            continue; // the slot's chunk neither was nor is beside it
        }
        bool changed = LinkSlot(world, a, &other);
        if ((changed || a == slot) && world->voxels.voxelPool.alive[a] != 0)
        {
            m3VoxelCoverageBuild(world, a);
        }
    }
}

void m3VoxelBodyMoved(m3World* world, int32_t body)
{
    for (int32_t s = world->bodies.bodyShapeHead[body]; s != -1; s = world->shapes.shapeNext[s])
    {
        if (world->shapes.shapeVoxelIndex[s] >= 0)
        {
            m3VoxelRelink(world, world->shapes.shapeVoxelIndex[s]);
        }
    }
}
