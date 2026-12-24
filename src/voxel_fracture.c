// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Voxel fracture: connectivity after an edit and the fragment events it
// emits, and the escape direction for a point buried in a chunk.

#include "shape_state.h"
#include "voxel.h"
#include "voxel_coverage.h"
#include "world_internal.h"

#include <float.h>
#include <string.h>

// Deterministic flood fill: seeds scan in canonical linear order,
// the frontier grows with a fixed six-neighbor order, so island
// labels and event order are pure functions of the grid.
void m3VoxelFractureSweep(m3World* world, int32_t shape, int32_t editLo[3], int32_t editHi[3])
{
    int32_t slot = world->shapes.shapeVoxelIndex[shape];
    m3VoxelChunkData* chunk = &world->voxels.voxelData[slot];
    if (chunk->filledCount == 0)
    {
        return;
    }
    static const int32_t offsets[6][3] = {{-1, 0, 0}, {1, 0, 0},  {0, -1, 0},
                                          {0, 1, 0},  {0, 0, -1}, {0, 0, 1}};
    uint8_t visited[M3_VOXEL_COUNT];
    memset(visited, 0, sizeof(visited));
    uint16_t stack[M3_VOXEL_COUNT];
    uint16_t island[M3_VOXEL_COUNT];

    bool removedAny = false;
    for (int32_t seed = 0; seed < M3_VOXEL_COUNT; ++seed)
    {
        int32_t sx = seed % M3_VOXEL_DIM;
        int32_t sy = (seed / M3_VOXEL_DIM) % M3_VOXEL_DIM;
        int32_t sz = seed / (M3_VOXEL_DIM * M3_VOXEL_DIM);
        if (visited[seed] != 0 || !m3VoxelGet(chunk, sx, sy, sz))
        {
            continue;
        }
        // Collect the island.
        int32_t top = 0;
        int32_t count = 0;
        bool anchored = false;
        stack[top++] = (uint16_t)seed;
        visited[seed] = 1;
        while (top > 0)
        {
            uint16_t v = stack[--top];
            island[count++] = v;
            int32_t x = v % M3_VOXEL_DIM;
            int32_t y = (v / M3_VOXEL_DIM) % M3_VOXEL_DIM;
            int32_t z = v / (M3_VOXEL_DIM * M3_VOXEL_DIM);
            if (y == 0)
            {
                anchored = true; // the base layer is the anchor
            }
            for (int32_t n = 0; n < 6; ++n)
            {
                int32_t nx = x + offsets[n][0];
                int32_t ny = y + offsets[n][1];
                int32_t nz = z + offsets[n][2];
                if (nx < 0 || nx >= M3_VOXEL_DIM || ny < 0 || ny >= M3_VOXEL_DIM || nz < 0 ||
                    nz >= M3_VOXEL_DIM)
                {
                    continue;
                }
                int32_t nv = nx + M3_VOXEL_DIM * (ny + M3_VOXEL_DIM * nz);
                if (visited[nv] == 0 && m3VoxelGet(chunk, nx, ny, nz))
                {
                    visited[nv] = 1;
                    stack[top++] = (uint16_t)nv;
                }
            }
        }
        if (anchored)
        {
            continue; // grounded islands stand
        }

        // An unanchored island: remove it from the grid (part of the
        // edit's state transition) and emit the event.
        float cell = chunk->cellSize;
        m3Vec3 com = {0.0f, 0.0f, 0.0f};
        int64_t fillSum = 0;
        uint8_t lo[3] = {255, 255, 255};
        uint8_t hi[3] = {0, 0, 0};
        for (int32_t k = 0; k < count; ++k)
        {
            uint16_t v = island[k];
            int32_t x = v % M3_VOXEL_DIM;
            int32_t y = (v / M3_VOXEL_DIM) % M3_VOXEL_DIM;
            int32_t z = v / (M3_VOXEL_DIM * M3_VOXEL_DIM);
            float w = (float)chunk->fill[v]; // fill-weighted
            fillSum += (int64_t)chunk->fill[v];
            chunk->occupancy[v >> 3] &= (uint8_t)~(1u << (v & 7));
            chunk->payload[v] = 0;
            chunk->fill[v] = 0;
            m3Vec3 center = {((float)x + 0.5f) * cell, ((float)y + 0.5f) * cell,
                             ((float)z + 0.5f) * cell};
            com = m3Add3(com, m3MulSV3(w, center));
            lo[0] = x < lo[0] ? (uint8_t)x : lo[0];
            lo[1] = y < lo[1] ? (uint8_t)y : lo[1];
            lo[2] = z < lo[2] ? (uint8_t)z : lo[2];
            hi[0] = x > hi[0] ? (uint8_t)x : hi[0];
            hi[1] = y > hi[1] ? (uint8_t)y : hi[1];
            hi[2] = z > hi[2] ? (uint8_t)z : hi[2];
        }
        chunk->filledCount -= count;
        removedAny = true;
        for (int32_t k = 0; k < 3; ++k)
        {
            editLo[k] = lo[k] < editLo[k] ? lo[k] : editLo[k];
            editHi[k] = hi[k] > editHi[k] ? hi[k] : editHi[k];
        }
        // Every occupied cell has a fill of 1 or more: restore and replay
        // refuse a chunk whose cells disagree (m3VoxelCellsAgree).
        M3_ASSERT(fillSum > 0);
        com = m3MulSV3(1.0f / (float)fillSum, com);

        if (world->events.fragmentEventCount >= M3_FRAGMENT_EVENT_CAP)
        {
            world->events.fragmentDropped += 1; // loud: the state moved, the
                                                // event did not fit
            continue;
        }
        m3FragmentEvent* ev = &world->events.fragmentEvents[world->events.fragmentEventCount];
        memset(ev, 0, sizeof(*ev));
        ev->chunkShapeId = (m3ShapeId){shape + 1, world->shapes.shapePool.generations[shape]};
        ev->voxelCount = count;
        if (world->events.fragmentRecipeCount + count <= M3_FRAGMENT_RECIPE_CAP)
        {
            ev->recipeStart = world->events.fragmentRecipeCount;
            ev->recipeCount = count;
            for (int32_t k = 0; k < count; ++k)
            {
                world->events.fragmentRecipe[world->events.fragmentRecipeCount + k] = island[k];
            }
            world->events.fragmentRecipeCount += count;
        }
        else
        {
            ev->recipeStart = -1; // recipe overflow: bounds and count
                                  // still describe the island, loudly
            ev->recipeCount = 0;
        }
        ev->localCenter = com;
        m3Transform xf = m3ShapeWorldTransform(world, shape);
        m3Vec3 r = m3RotateVec3(xf.q, com);
        ev->worldCenter =
            (m3Pos3){xf.p.x + (double)r.x, xf.p.y + (double)r.y, xf.p.z + (double)r.z};
        ev->mass = ((float)fillSum / 255.0f) * cell * cell * cell;
        for (int32_t k = 0; k < 3; ++k)
        {
            ev->lowerBound[k] = lo[k];
            ev->upperBound[k] = hi[k];
        }
        world->events.fragmentEventCount += 1;
    }

    if (removedAny)
    {
        // The surface follows the grid, always (the derived law).
        m3VoxelSurfaceBuild(world, slot);
        m3VoxelCoverageRefreshAround(world, slot);
    }
}

// The axis a face of a cell looks along: -x, +x, -y, +y, -z, +z.
static m3Vec3 FaceNormal(int32_t face)
{
    float sign = (face & 1) != 0 ? 1.0f : -1.0f;
    return (m3Vec3){face / 2 == 0 ? sign : 0.0f, face / 2 == 1 ? sign : 0.0f,
                    face / 2 == 2 ? sign : 0.0f};
}

// How far a point is from a face of a cell, along the way it looks.
static float WayToFace(m3Vec3 point, const int32_t at[3], int32_t face, float cell)
{
    const float p[3] = {point.x, point.y, point.z};
    int32_t axis = face / 2;
    return (face & 1) != 0 ? (float)(at[axis] + 1) * cell - p[axis]
                           : p[axis] - (float)at[axis] * cell;
}

// The way out for a point whose chunk has none: straight on along each axis
// through the chunks welded on, the shortest to an empty cell. A way ends
// where it is no shorter than the best so far, or where the chunks do.
static float WayThroughChunks(const m3World* world, int32_t slot, int32_t otherShape, m3Vec3 point,
                              const int32_t start[3], m3Vec3* outNormal)
{
    float cell = world->voxels.voxelData[slot].cellSize;
    float shortest = FLT_MAX;
    for (int32_t face = 0; face < 6; ++face)
    {
        int32_t axis = face / 2;
        int32_t step = (face & 1) != 0 ? 1 : -1;
        int32_t at[3] = {start[0], start[1], start[2]}; // counted from the slot's grid
        int32_t chunk = slot;                           // the one with the next cell
        bool filled = true;
        while (filled && WayToFace(point, at, face, cell) < shortest)
        {
            int32_t next[3] = {at[0] & (M3_VOXEL_DIM - 1), at[1] & (M3_VOXEL_DIM - 1),
                               at[2] & (M3_VOXEL_DIM - 1)};
            next[axis] += step;
            if (next[axis] < 0 || next[axis] >= M3_VOXEL_DIM)
            {
                chunk = world->voxels.voxelNeighbors[(size_t)chunk * 6 + (size_t)face];
                chunk = m3VoxelHolder(world, chunk, otherShape);
                next[axis] &= M3_VOXEL_DIM - 1;
            }
            filled = chunk >= 0 &&
                     m3VoxelGet(&world->voxels.voxelData[chunk], next[0], next[1], next[2]);
            at[axis] += filled ? step : 0;
        }
        float way = WayToFace(point, at, face, cell);
        if (!filled && way < shortest)
        {
            shortest = way;
            *outNormal = FaceNormal(face);
        }
    }
    return shortest;
}

// Whether a chunk is whole and goes on whole on every side: then no cell of
// it has an open face.
M3_NODISCARD static bool WholeAllAround(const m3World* world, int32_t slot, int32_t otherShape)
{
    if (world->voxels.voxelData[slot].filledCount != M3_VOXEL_COUNT)
    {
        return false;
    }
    // A whole chunk is one box.
    const uint8_t* cover = world->voxels.voxelSurface[slot].boxCover[0];
    const int32_t* next = &world->voxels.voxelNeighbors[(size_t)slot * 6];
    bool all = true;
    for (int32_t face = 0; face < 6 && all; ++face)
    {
        all = cover[face] != 0 && m3VoxelHolder(world, next[face], otherShape) == next[face];
    }
    return all;
}

// Whether the solid goes on past a chunk's border: the cell there is in a
// welded neighbor, and filled.
M3_NODISCARD static bool GoesOnPast(const m3World* world, int32_t slot, int32_t otherShape,
                                    int32_t face, int32_t x, int32_t y, int32_t z)
{
    int32_t next = world->voxels.voxelNeighbors[(size_t)slot * 6 + (size_t)face];
    next = m3VoxelHolder(world, next, otherShape);
    return next >= 0 && m3VoxelGet(&world->voxels.voxelData[next], x & (M3_VOXEL_DIM - 1),
                                   y & (M3_VOXEL_DIM - 1), z & (M3_VOXEL_DIM - 1));
}

// Interior depenetration: a body center INSIDE the solid
// (spawn mistakes, monster impulses) escapes through the nearest
// exposed face of its chunk, found by a deterministic BFS over the grid
// (fixed seed, fixed neighbor order), or past the chunks welded on when it
// has none. Returns false when the point is not inside solid. The out
// parameters name the exit: a chunk-frame axis normal and how far the point
// is from it that way.
bool m3VoxelEscape(const m3World* world, int32_t slot, int32_t otherShape, m3Vec3 localPoint,
                   m3Vec3* outNormal, float* outWay)
{
    const m3VoxelChunkData* chunk = &world->voxels.voxelData[slot];
    float cell = chunk->cellSize;
    int32_t sx = m3CellFromF(localPoint.x / cell, 2.0e9f);
    int32_t sy = m3CellFromF(localPoint.y / cell, 2.0e9f);
    int32_t sz = m3CellFromF(localPoint.z / cell, 2.0e9f);
    if (localPoint.x < 0.0f || localPoint.y < 0.0f || localPoint.z < 0.0f || sx >= M3_VOXEL_DIM ||
        sy >= M3_VOXEL_DIM || sz >= M3_VOXEL_DIM || !m3VoxelGet(chunk, sx, sy, sz))
    {
        return false;
    }
    const int32_t from[3] = {sx, sy, sz};
    if (WholeAllAround(world, slot, otherShape))
    {
        *outWay = WayThroughChunks(world, slot, otherShape, localPoint, from, outNormal);
        return true;
    }
    static const int32_t offsets[6][3] = {{-1, 0, 0}, {1, 0, 0},  {0, -1, 0},
                                          {0, 1, 0},  {0, 0, -1}, {0, 0, 1}};
    uint8_t visited[M3_VOXEL_COUNT];
    memset(visited, 0, sizeof(visited));
    uint16_t queue[M3_VOXEL_COUNT];
    int32_t head = 0;
    int32_t tail = 0;
    int32_t start = sx + M3_VOXEL_DIM * (sy + M3_VOXEL_DIM * sz);
    queue[tail++] = (uint16_t)start;
    visited[start] = 1;
    while (head < tail)
    {
        uint16_t v = queue[head++];
        int32_t x = v % M3_VOXEL_DIM;
        int32_t y = (v / M3_VOXEL_DIM) % M3_VOXEL_DIM;
        int32_t z = v / (M3_VOXEL_DIM * M3_VOXEL_DIM);
        for (int32_t n = 0; n < 6; ++n)
        {
            int32_t nx = x + offsets[n][0];
            int32_t ny = y + offsets[n][1];
            int32_t nz = z + offsets[n][2];
            bool past = nx < 0 || nx >= M3_VOXEL_DIM || ny < 0 || ny >= M3_VOXEL_DIM || nz < 0 ||
                        nz >= M3_VOXEL_DIM;
            bool exit = past ? !GoesOnPast(world, slot, otherShape, n, nx, ny, nz)
                             : !m3VoxelGet(chunk, nx, ny, nz);
            if (exit)
            {
                const int32_t at[3] = {x, y, z};
                *outNormal = FaceNormal(n);
                *outWay = WayToFace(localPoint, at, n, cell);
                return true;
            }
            if (past)
            {
                continue; // solid continues into a welded neighbor: no exit this way
            }
            int32_t nv = nx + M3_VOXEL_DIM * (ny + M3_VOXEL_DIM * nz);
            if (visited[nv] == 0)
            {
                visited[nv] = 1;
                queue[tail++] = (uint16_t)nv;
            }
        }
    }
    *outWay = WayThroughChunks(world, slot, otherShape, localPoint, from, outNormal);
    return true;
}
