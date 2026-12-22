// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Shape lookups.

#include "shape_state.h"

#include <float.h>

int32_t m3ShapeSlot(const m3World* world, m3ShapeId shapeId)
{
    int32_t index = shapeId.index1 - 1;
    if (world == NULL || !m3IdPoolValid(&world->shapes.shapePool, index, shapeId.generation))
    {
        return -1;
    }
    return index;
}

float m3ShapeThickness(const m3World* world, int32_t shape)
{
    if (world->shapes.shapeType[shape] != (uint8_t)m3_hullShape)
    {
        return world->shapes.shapeGeom[shape].s;
    }
    const m3HullData* hull = &world->hulls.hullData[world->shapes.shapeHullIndex[shape]];
    float thickness = FLT_MAX;
    for (int32_t f = 0; f < hull->faceCount; ++f)
    {
        thickness =
            m3MinF(thickness, hull->faceOffsets[f] - m3Dot3(hull->faceNormals[f], hull->unitCom));
    }
    return m3MaxF(thickness, 0.0f);
}
