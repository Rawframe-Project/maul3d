// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// A height field's paint: a material group or a hole for each cell, and
// the materials the groups name (m3HeightFieldShape_SetMaterials).

#ifndef MAUL3D_SRC_HEIGHTFIELD_PAINT_H
#define MAUL3D_SRC_HEIGHTFIELD_PAINT_H

#include "world_internal.h"

// Journal payload for a height field's paint: the fixed head below,
// followed by cellCount paint bytes.
typedef struct m3SetHeightFieldMaterialsOp
{
    m3ShapeId id;
    int32_t materialCount;
    int32_t cellCount;
    m3MeshSurfaceMaterial materials[M3_MAX_MESH_MATERIALS];
} m3SetHeightFieldMaterialsOp;

// Whether paint is one the setter could leave: 0 to M3_MAX_MESH_MATERIALS
// materials, each finite with its friction, restitution and rolling
// resistance not negative, and every cell byte a group below the count (0
// when there are none) or M3_HEIGHTFIELD_HOLE.
M3_NODISCARD bool m3HeightFieldPaintValid(const m3MeshSurfaceMaterial* materials,
                                          int32_t materialCount, const uint8_t* cells,
                                          int32_t cellCount);

// Paints the height field of shape when the check takes the paint: the
// table entries past the count zero, the body's still pairs restarted and
// every sleeping body the shape overlaps woken, since a hole or a new
// surface changes what rests on it. False, changing nothing, otherwise.
M3_NODISCARD bool m3SetHeightFieldPaintInternal(m3World* world, int32_t shape,
                                                const m3MeshSurfaceMaterial* materials,
                                                int32_t materialCount, const uint8_t* cells);

#endif // MAUL3D_SRC_HEIGHTFIELD_PAINT_H
