// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The part of a height field a convex shape can touch, laid out as a
// small mesh for the welded mesh pipeline, with the cells of the fields
// that go on past its border.

#ifndef MAUL3D_SRC_HEIGHTFIELD_WINDOW_H
#define MAUL3D_SRC_HEIGHTFIELD_WINDOW_H

#include "world_internal.h"

#define M3_HF_WINDOW         16 // the field's cells per axis, halo included
#define M3_HF_WINDOW_CORNERS ((M3_HF_WINDOW + 1) * (M3_HF_WINDOW + 1))

// The cells of other fields a window takes in: a ring around the largest
// one. Each has at most four corners of its own.
#define M3_HF_GHOST_CELLS      (4 * (M3_HF_WINDOW + 1))
#define M3_HF_BUFFER_CORNERS   (M3_HF_WINDOW_CORNERS + 4 * M3_HF_GHOST_CELLS)
#define M3_HF_BUFFER_TRIANGLES (2 * (M3_HF_WINDOW * M3_HF_WINDOW + M3_HF_GHOST_CELLS))

// The other fields one window looks at, the lowest shape slots first. Up
// to three meet a grid's corner in a level; the rest is room for overlaps.
#define M3_HF_SEAM_FIELDS 8

// The arrays of the largest window, about 31 KB. Each call keeps its own
// on its stack: height field pairs run in the narrow phase's parallel
// task ranges, so a buffer they shared, the step scratch included, would
// be written from several threads at once.
typedef struct m3HfWindowBuffer
{
    m3Vec3 verts[M3_HF_BUFFER_CORNERS];
    uint16_t tris[3 * M3_HF_BUFFER_TRIANGLES];
    uint8_t flags[M3_HF_BUFFER_TRIANGLES];
    uint8_t groups[M3_HF_BUFFER_TRIANGLES]; // each triangle's cell's material group
    int32_t bake[2 * M3_HF_BUFFER_CORNERS + 1 + 3 * M3_HF_BUFFER_TRIANGLES];
    // The ghosts as their own field's pair has them: each triangle in that
    // field's frame, and each cell's field by its place in ghostXf.
    m3Vec3 ghostTris[2 * M3_HF_GHOST_CELLS][3];
    uint8_t ghostField[M3_HF_GHOST_CELLS];
    m3Transform ghostXf[M3_HF_SEAM_FIELDS];
    int32_t ghostFieldCount;
} m3HfWindowBuffer;

// The field's cells first to last in x and z, at most M3_HF_WINDOW a side.
typedef struct m3HfCells
{
    int32_t x0;
    int32_t x1;
    int32_t z0;
    int32_t z1;
} m3HfCells;

// Lays the cells of field hfShape out as a mesh in the buffer, split by
// the diagonal parity rule, its edge flags baked, and returns how many
// triangles it has. A hole cell gives none, so the edges around it bake as
// the rim they are, and every triangle wears its cell's material group.
//
// Past them the mesh holds ghosts: the cells of other fields that touch a
// corner the window has on the field's border, taken where otherShape
// collides with those fields too. The border's edges then bake as the
// flat, hollow or ridged edges the ground has there. A ghost belongs to
// its own field's pair, so its contacts only claim the features it shares.
int32_t m3HeightFieldWindow(const m3World* world, int32_t hfShape, int32_t otherShape,
                            m3HfCells cells, m3HfWindowBuffer* buffer, m3MeshData* window);

#endif // MAUL3D_SRC_HEIGHTFIELD_WINDOW_H
