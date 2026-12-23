// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Voxel seams: the links between neighboring chunks and the coverage of
// their touching faces, rebuilt whenever a chunk's content or neighbors
// change.

#ifndef MAUL3D_SRC_VOXEL_COVERAGE_H
#define MAUL3D_SRC_VOXEL_COVERAGE_H

#include "world_internal.h"

// Seam welding. Links derive from EXACT places, each chunk's own in
// the world, its offset on its body included: two chunks weld when both
// carry the bit-exact identity rotation, cell sizes match, and their
// places differ by exactly one chunk extent along one axis (grid-laid
// level geometry; rotated assemblies still collide, just without seam
// suppression, documented in the public header). Coverage reads the box
// list of the slot and the GRIDS of the slot and its welded neighbors;
// both are pure functions of world state and rebuild wherever content
// lands.
void m3VoxelCoverageBuild(m3World* world, int32_t slot);

// The slot whose chunk holds a cell counted from another slot's own grid,
// over as many welds as it takes, or -1 where none leads there.
int32_t m3VoxelChunkAround(const m3World* world, int32_t slot, const int32_t cell[3]);

// The chunk in a slot's place that holds back what touches a chunk beside it:
// a shape, or a soft body, which takes no filter, where the shape is -1. The
// slot's own if it does, else the next of those that stand in the same place,
// as a door for each team in one opening, or -1. A chunk that lets the shape
// through by its filter, or whose body is disabled, is as air to it.
int32_t m3VoxelHolder(const m3World* world, int32_t slot, int32_t otherShape);

// How far the solid behind a face of a box goes, with another slot's chunk
// welded there, or none where that is -1.
uint8_t m3VoxelCoverToward(const m3World* world, int32_t slot, int32_t box, int32_t face,
                           int32_t neighbor);

// Whether a cell counted from a slot's own grid is solid for a shape that
// touches the slot's chunk. Where no weld leads it is not.
M3_NODISCARD bool m3VoxelSolidAround(const m3World* world, int32_t slot, const int32_t cell[3],
                                     int32_t otherShape);

// A chunk's cells changed: its coverage and that of the chunks welded to
// it.
void m3VoxelCoverageRefreshAround(m3World* world, int32_t slot);

// Every link and every chunk's coverage from the world as it is, which is
// what a restore needs. Compares every two chunks.
void m3VoxelCoverageRefreshAll(m3World* world);

// A slot's chunk was made, moved or destroyed: brings the links and the
// coverage of the chunks it is or was beside to what
// m3VoxelCoverageRefreshAll gives. Walks the chunks once, and once more
// for each of those.
void m3VoxelRelink(m3World* world, int32_t slot);

// A body was put somewhere else: relinks the chunks it carries.
void m3VoxelBodyMoved(m3World* world, int32_t body);

#endif
