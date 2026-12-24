// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Rough ground of ground_search as a mesh, a height field or a voxel chunk,
// and how far a place is from it, computed from its own triangles and columns
// and not by the library.

#ifndef MAUL3D_TOOLS_GROUND_SEARCH_GROUND_H
#define MAUL3D_TOOLS_GROUND_SEARCH_GROUND_H

#include "ground_search.h"

enum
{
    GROUND_CELLS = 16, // of a side
    GROUND_CORNERS = GROUND_CELLS + 1
};

typedef enum GroundKind
{
    GROUND_MESH,
    GROUND_FIELD,
    GROUND_VOXELS,
    GROUND_KINDS
} GroundKind;

// Ground of square cells. A mesh and a field have a height at every corner,
// voxels a whole number of cells in every column.
typedef struct RoughGround
{
    GroundKind kind;
    double cell;
    double bump;
    float heights[GROUND_CORNERS * GROUND_CORNERS];
    int32_t tops[GROUND_CELLS * GROUND_CELLS];
} RoughGround;

typedef struct GroundPoint
{
    double x;
    double y;
    double z;
} GroundPoint;

GroundPoint SearchMinus(GroundPoint a, GroundPoint b);

double SearchDot(GroundPoint a, GroundPoint b);

// Makes the ground's kind, cells and bumps, one scene like the other.
void SearchPickGround(SearchRandom* random, int32_t scene, RoughGround* ground);

void SearchMakeGround(m3World* world, SearchRandom* random, RoughGround* ground);

// A corner of a mesh or a field.
GroundPoint SearchCorner(const RoughGround* ground, int32_t x, int32_t z);

// How far a place is from the ground, less than none in it.
double SearchOver(const RoughGround* ground, GroundPoint p);

// How deep a place is in the ground, 0 above it. Only the cells beside it are
// looked at, so it is fast, and right where it is less than a cell deep.
double SearchUnder(const RoughGround* ground, GroundPoint p);

#endif
