// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Voxel chunks: internal declarations.

#ifndef MAUL3D_SRC_VOXEL_H
#define MAUL3D_SRC_VOXEL_H

#include "world_internal.h"

int32_t m3VoxelCarveSphereInternal(m3World* world, int32_t shape, m3Vec3 center, float radius);

// Fracture: after a clearing edit, flood fill the chunk in
// canonical order; islands with no voxel in the y = 0 base layer
// are removed from the grid (part of the SAME state transition, so
// replay and rollback re-derive identical grids) and emitted as
// fragment events with their recipes. The edit's cells lo to hi grow to
// take in what came loose: the bodies on it have lost their hold too.
void m3VoxelFractureSweep(m3World* world, int32_t shape, int32_t editLo[3], int32_t editHi[3]);

void m3VoxelBoundsHull(m3Vec3 lo, m3Vec3 hi, m3HullData* out);

// Whether a cell lies in a chunk, 0 to M3_VOXEL_DIM - 1 on every axis: the
// check the public edits and their replay ops ask before an internal.
M3_NODISCARD bool m3VoxelCoordsValid(int32_t x, int32_t y, int32_t z);

// Voxel edit internals: apply without journaling (replay
// drives these); the public entries validate, call, then journal what
// landed. The cell must be one m3VoxelCoordsValid accepts. An edit
// whose surface would pass the box limit changes nothing, counts in
// voxelEditsRefused (the carve in voxelCarvesDropped) and returns false
// (-1 for the box clear and the carve).
M3_NODISCARD bool m3VoxelSetInternal(m3World* world, int32_t shape, int32_t x, int32_t y, int32_t z,
                                     uint16_t payload);

M3_NODISCARD bool m3VoxelClearInternal(m3World* world, int32_t shape, int32_t x, int32_t y,
                                       int32_t z);

int32_t m3VoxelClearBoxInternal(m3World* world, int32_t shape, const int32_t lo[3],
                                const int32_t hi[3]);

M3_NODISCARD bool m3VoxelSetFillInternal(m3World* world, int32_t shape, int32_t x, int32_t y,
                                         int32_t z, uint8_t fill);

// For a shape, or for a soft body where otherShape is -1: chunks that do not
// hold it back are open to it.
M3_NODISCARD bool m3VoxelEscape(const m3World* world, int32_t slot, int32_t otherShape,
                                m3Vec3 localPoint, m3Vec3* outNormal, float* outWay);

#endif // MAUL3D_SRC_VOXEL_H
