// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// A height field's paint: its check, its internal setter, which replay
// drives too, and the public setter, which records the paint after it
// lands.

#include "heightfield_paint.h"

#include "broad_phase.h"
#include "fpenv.h"
#include "journal.h"
#include "misuse.h"
#include "shape_state.h"

#include <string.h>

M3_NODISCARD static bool SurfaceValid(const m3MeshSurfaceMaterial* m)
{
    return m3FiniteF(m->friction) && m->friction >= 0.0f && m3FiniteF(m->restitution) &&
           m->restitution >= 0.0f && m3FiniteF(m->rollingResistance) &&
           m->rollingResistance >= 0.0f && m3FiniteV3(m->surfaceVelocity);
}

bool m3HeightFieldPaintValid(const m3MeshSurfaceMaterial* materials, int32_t materialCount,
                             const uint8_t* cells, int32_t cellCount)
{
    if (materialCount < 0 || materialCount > M3_MAX_MESH_MATERIALS || cellCount <= 0)
    {
        return false;
    }
    for (int32_t k = 0; k < materialCount; ++k)
    {
        if (!SurfaceValid(&materials[k]))
        {
            return false;
        }
    }
    int32_t groups = materialCount > 0 ? materialCount : 1;
    for (int32_t c = 0; c < cellCount; ++c)
    {
        if (cells[c] != M3_HEIGHTFIELD_HOLE && cells[c] >= groups)
        {
            return false;
        }
    }
    return true;
}

bool m3SetHeightFieldPaintInternal(m3World* world, int32_t shape,
                                   const m3MeshSurfaceMaterial* materials, int32_t materialCount,
                                   const uint8_t* cells)
{
    if (world->shapes.shapeType[shape] != (uint8_t)m3_heightFieldShape)
    {
        return false;
    }
    m3HeightFieldData* hf = &world->heightFields.hfData[world->shapes.shapeHfIndex[shape]];
    int32_t cellCount = m3HeightFieldCellCount(hf);
    if (!m3HeightFieldPaintValid(materials, materialCount, cells, cellCount))
    {
        return false;
    }
    hf->materialCount = materialCount;
    memset(hf->materials, 0, sizeof(hf->materials));
    if (materialCount > 0)
    {
        memcpy(hf->materials, materials, (size_t)materialCount * sizeof(m3MeshSurfaceMaterial));
    }
    memcpy(hf->cellMaterials, cells, (size_t)cellCount);
    // A contact point carries its cell's group, and a hole takes cells
    // away: the pairs of the height field's body rebuild, and whatever
    // sleeps on it wakes to find out.
    m3RestartStillness(world, world->shapes.shapeBody[shape]);
    m3WakeAroundShape(world, shape);
    return true;
}

static M3_NOINLINE void HeightFieldSetMaterialsWorker(m3World* world, m3ShapeId shape,
                                                      const m3MeshSurfaceMaterial* materials,
                                                      int32_t materialCount, const uint8_t* cells)
{
    if (m3WorldBusy(world))
    {
        m3Refuse(world, m3_errorBusy);
        return;
    }
    if (world == NULL)
    {
        m3Refuse(world, m3_errorInvalid);
        return;
    }
    int32_t slot = m3ShapeSlot(world, shape);
    if (slot < 0)
    {
        m3Refuse(world, m3MissingId(world, shape.index1));
        return;
    }
    if (cells == NULL || (materials == NULL && materialCount != 0) ||
        !m3SetHeightFieldPaintInternal(world, slot, materials, materialCount, cells))
    {
        m3Refuse(world, m3_errorInvalid);
        return; // refused: nothing journals
    }
    if (world->recorder.journalActive != 0)
    {
        // Recorded in two parts, so no allocation can drop the op from
        // the tape after the paint lands.
        const m3HeightFieldData* hf = &world->heightFields.hfData[world->shapes.shapeHfIndex[slot]];
        m3SetHeightFieldMaterialsOp head;
        memset(&head, 0, sizeof(head));
        head.id = shape;
        head.materialCount = materialCount;
        head.cellCount = m3HeightFieldCellCount(hf);
        memcpy(head.materials, hf->materials, sizeof(head.materials));
        m3JournalPart parts[2] = {{&head, (int32_t)sizeof(head)}, {cells, head.cellCount}};
        m3JournalRecordParts(world, m3_opSetHeightFieldMaterials, parts, 2);
    }
}

void m3HeightFieldShape_SetMaterials(m3World* world, m3ShapeId shape,
                                     const m3MeshSurfaceMaterial* materials, int32_t materialCount,
                                     const uint8_t* cellMaterials)
{
    uint64_t env = m3FloatEnvEnter();
    HeightFieldSetMaterialsWorker(world, shape, materials, materialCount, cellMaterials);
    m3FloatEnvLeave(env);
}
