// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Voxel seams: chunk links and face coverage.

#include "voxel_coverage.h"

#include "pair_search.h"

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

// Whether two chunks stand in one place.
M3_NODISCARD static bool SamePlace(const ChunkPlace* a, const ChunkPlace* b)
{
    return a->aligned && b->aligned && a->cellSize == b->cellSize &&
           (b->body.x - a->body.x) + ((double)b->offset.x - (double)a->offset.x) == 0.0 &&
           (b->body.y - a->body.y) + ((double)b->offset.y - (double)a->offset.y) == 0.0 &&
           (b->body.z - a->body.z) + ((double)b->offset.z - (double)a->offset.z) == 0.0;
}

// A slot's six links from every chunk's place, the highest slot where
// several chunks stand in one place, and its twin, the next lower slot in its
// own place; true when one of the six changed.
M3_NODISCARD static bool LinkSlot(m3World* world, int32_t slot, const ChunkPlace* place)
{
    int32_t links[6] = {-1, -1, -1, -1, -1, -1};
    int32_t twin = -1;
    for (int32_t b = 0; place->aligned && b < world->voxels.voxelPool.maxIndex; ++b)
    {
        ChunkPlace other = PlaceOf(world, b);
        int32_t face = b == slot ? -1 : FaceToward(place, &other);
        if (face >= 0)
        {
            links[face] = b;
        }
        twin = b < slot && SamePlace(place, &other) ? b : twin;
    }
    world->voxels.voxelTwin[slot] = twin;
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

int32_t m3VoxelChunkAround(const m3World* world, int32_t slot, const int32_t cell[3])
{
    // Past a border along two axes the way leads over either neighbor, and
    // one of the two can be missing.
    static const uint8_t orders[6][3] = {{0, 1, 2}, {0, 2, 1}, {1, 0, 2},
                                         {1, 2, 0}, {2, 0, 1}, {2, 1, 0}};
    for (int32_t o = 0; o < 6; ++o)
    {
        int32_t at = slot;
        int32_t c[3] = {cell[0], cell[1], cell[2]};
        for (int32_t k = 0; k < 3 && at >= 0; ++k)
        {
            int32_t axis = orders[o][k];
            while (at >= 0 && (c[axis] < 0 || c[axis] >= M3_VOXEL_DIM))
            {
                int32_t up = c[axis] < 0 ? 0 : 1;
                at = world->voxels.voxelNeighbors[(size_t)at * 6 + (size_t)(2 * axis + up)];
                c[axis] += up != 0 ? -M3_VOXEL_DIM : M3_VOXEL_DIM;
            }
        }
        if (at >= 0)
        {
            return at;
        }
    }
    return -1;
}

// The pair rule walks the joints of the first shape's body: a ground can have
// many, and what touches it has few.
M3_NODISCARD static bool HoldsBack(const m3World* world, int32_t slot, int32_t otherShape)
{
    int32_t shape = world->voxels.voxelShape[slot];
    return otherShape < 0 ? world->bodies.bodyEnabled[world->shapes.shapeBody[shape]] != 0
                          : m3PairAllowed(world, otherShape, shape);
}

int32_t m3VoxelHolder(const m3World* world, int32_t slot, int32_t otherShape)
{
    int32_t at = slot;
    while (at >= 0 && !HoldsBack(world, at, otherShape))
    {
        at = world->voxels.voxelTwin[at];
    }
    return at;
}

bool m3VoxelSolidAround(const m3World* world, int32_t slot, const int32_t cell[3],
                        int32_t otherShape)
{
    int32_t at = m3VoxelChunkAround(world, slot, cell);
    at = at >= 0 && at != slot ? m3VoxelHolder(world, at, otherShape) : at;
    // The low four bits count a cell in its own chunk, past a border too.
    return at >= 0 && m3VoxelGet(&world->voxels.voxelData[at], cell[0] & (M3_VOXEL_DIM - 1),
                                 cell[1] & (M3_VOXEL_DIM - 1), cell[2] & (M3_VOXEL_DIM - 1));
}

// The 16 cells of a grid along x at y and z, the first in the lowest bit.
static uint32_t RowOf(const m3VoxelChunkData* grid, int32_t y, int32_t z)
{
    const uint8_t* bytes = &grid->occupancy[2 * (y + M3_VOXEL_DIM * z)];
    return (uint32_t)bytes[0] | (uint32_t)bytes[1] << 8;
}

// Whether a layer of a grid is filled where a box from lo to hi projects
// onto it along y or z.
M3_NODISCARD static bool LayerWhole(const m3VoxelChunkData* grid, const uint8_t lo[3],
                                    const uint8_t hi[3], int32_t axis, int32_t layer)
{
    uint32_t span = (0xFFFFu >> (M3_VOXEL_DIM - 1 - hi[0])) & (0xFFFFu << lo[0]);
    int32_t across = 3 - axis;
    for (int32_t k = lo[across]; k <= hi[across]; ++k)
    {
        uint32_t row = axis == 1 ? RowOf(grid, layer, k) : RowOf(grid, k, layer);
        if ((row & span) != span)
        {
            return false;
        }
    }
    return true;
}

// The layers of a grid along x that are filled where a box projects onto
// them, one bit each. It stops when the one asked for is not.
static uint32_t WholeAlongX(const m3VoxelChunkData* grid, const uint8_t lo[3], const uint8_t hi[3],
                            int32_t first)
{
    uint32_t whole = 0xFFFFu;
    for (int32_t z = lo[2]; z <= hi[2]; ++z)
    {
        for (int32_t y = lo[1]; y <= hi[1]; ++y)
        {
            whole &= RowOf(grid, y, z);
            if ((whole >> first & 1u) == 0)
            {
                return 0;
            }
        }
    }
    return whole;
}

// How many layers of a grid in a row are whole from one on, up or down, at
// most to its border.
static int32_t RunFrom(const m3VoxelChunkData* grid, const uint8_t lo[3], const uint8_t hi[3],
                       int32_t face, int32_t first)
{
    int32_t axis = face / 2;
    int32_t step = (face & 1) != 0 ? 1 : -1;
    if (first < 0 || first >= M3_VOXEL_DIM)
    {
        return 0;
    }
    uint32_t whole = axis == 0 ? WholeAlongX(grid, lo, hi, first) : 0;
    int32_t count = 0;
    for (int32_t layer = first; layer >= 0 && layer < M3_VOXEL_DIM; layer += step)
    {
        if (axis == 0 ? (whole >> layer & 1u) == 0 : !LayerWhole(grid, lo, hi, axis, layer))
        {
            break;
        }
        count += 1;
    }
    return count;
}

uint8_t m3VoxelCoverToward(const m3World* world, int32_t slot, int32_t box, int32_t face,
                           int32_t neighbor)
{
    const uint8_t* lo = world->voxels.voxelSurface[slot].boxLo[box];
    const uint8_t* hi = world->voxels.voxelSurface[slot].boxHi[box];
    bool up = (face & 1) != 0;
    int32_t first = up ? hi[face / 2] + 1 : lo[face / 2] - 1;
    int32_t room = up ? M3_VOXEL_DIM - first : first + 1;
    int32_t count = RunFrom(&world->voxels.voxelData[slot], lo, hi, face, first);
    if (count == room && neighbor >= 0)
    {
        // Whole up to the border, and on into the chunk welded there.
        // Without a weld the solid ends at the border.
        count +=
            RunFrom(&world->voxels.voxelData[neighbor], lo, hi, face, up ? 0 : M3_VOXEL_DIM - 1);
    }
    return (uint8_t)(count < M3_VOXEL_DIM ? count : M3_VOXEL_DIM);
}

// How far the solid behind one face goes, for every box of a slot.
static void CoverFace(m3World* world, int32_t slot, int32_t face)
{
    m3VoxelSurface* surface = &world->voxels.voxelSurface[slot];
    int32_t neighbor = world->voxels.voxelNeighbors[(size_t)slot * 6 + (size_t)face];
    for (int32_t b = 0; b < surface->boxCount; ++b)
    {
        surface->boxCover[b][face] = m3VoxelCoverToward(world, slot, b, face, neighbor);
    }
}

void m3VoxelCoverageBuild(m3World* world, int32_t slot)
{
    for (int32_t face = 0; face < 6; ++face)
    {
        CoverFace(world, slot, face);
    }
}

// Lets the contacts of every chunk be made anew. What one touches also follows the cells
// and the places of those around it, so a change of one is taken as a change of all.
static void RestartChunks(m3World* world)
{
    for (int32_t v = 0; v < world->voxels.voxelPool.maxIndex; ++v)
    {
        if (world->voxels.voxelPool.alive[v] != 0)
        {
            m3RestartStillness(world, world->shapes.shapeBody[world->voxels.voxelShape[v]]);
        }
    }
}

void m3VoxelCoverageRefreshAround(m3World* world, int32_t slot)
{
    RestartChunks(world);
    m3VoxelCoverageBuild(world, slot);
    for (int32_t a = 0; a < world->voxels.voxelPool.maxIndex; ++a)
    {
        // Its faces toward this grid read it, and no other does. Asked from
        // its side: where chunks stand in one place, the slot links back to
        // one of them.
        for (int32_t face = 0; world->voxels.voxelPool.alive[a] != 0 && face < 6; ++face)
        {
            if (world->voxels.voxelNeighbors[(size_t)a * 6 + (size_t)face] == slot)
            {
                CoverFace(world, a, face);
            }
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
    RestartChunks(world);
    ChunkPlace place = PlaceOf(world, slot);
    for (int32_t a = 0; a < world->voxels.voxelPool.maxIndex; ++a)
    {
        ChunkPlace other = PlaceOf(world, a);
        if (a != slot && !LinksTo(world, a, slot) && FaceToward(&other, &place) < 0 &&
            world->voxels.voxelTwin[a] != slot && !SamePlace(&other, &place))
        {
            continue; // the slot's chunk neither was nor is beside it or in its place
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
