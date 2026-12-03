// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Rebuilds of the broadphase tree over its leaves.

#ifndef MAUL3D_SRC_TREE_REBUILD_H
#define MAUL3D_SRC_TREE_REBUILD_H

#include "world_internal.h"

// The buffers of a rebuild of the broadphase tree over count leaves.
typedef struct m3TreeRebuildBuffers
{
    int32_t count;
    double (*los)[3];
    double (*his)[3];
    int32_t* uds;
    uint32_t* masks;
    int32_t* order; // the tree's sort buffer, twice count
    int32_t* outNodes;
} m3TreeRebuildBuffers;

// The leaves of the broadphase tree, one a shape with a proxy.
int32_t m3ProxyCount(const m3World* world);

// Rebuilds the broadphase tree over its leaves, collected in shape-slot
// order with their current fat bounds, into balanced halves, and points
// each shape at its new leaf. The buffers hold m3ProxyCount entries.
void m3RebuildTreeWith(m3World* world, const m3TreeRebuildBuffers* buffers);

// The step scratch a rebuild takes for a world of shapeCapacity shapes.
int64_t m3TreeRebuildScratchBytes(int32_t shapeCapacity);

// Rebuilds a tree worn by as many leaf changes as it has leaves, from the
// step scratch; a short scratch keeps the tree as it is.
void m3RebuildWornTree(m3World* world);

#endif // MAUL3D_SRC_TREE_REBUILD_H
