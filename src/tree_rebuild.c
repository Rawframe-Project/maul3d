// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Rebuilds of the broadphase tree: the one m3World_RebuildBroadphase asks
// for, and the one a step makes once the tree is worn.

#include "tree_rebuild.h"

#include <string.h>

int64_t m3TreeRebuildScratchBytes(int32_t shapeCapacity)
{
    return 2 * m3StackBytes(shapeCapacity, 3 * (int64_t)sizeof(double)) +
           2 * m3StackBytes(shapeCapacity, (int64_t)sizeof(int32_t)) +
           m3StackBytes(shapeCapacity, (int64_t)sizeof(uint32_t)) +
           m3StackBytes(2 * (int64_t)shapeCapacity, (int64_t)sizeof(int32_t));
}

int32_t m3ProxyCount(const m3World* world)
{
    int32_t count = 0;
    for (int32_t s = 0; s < world->shapes.shapePool.maxIndex; ++s)
    {
        count += world->shapes.shapePool.alive[s] != 0 && world->broadphase.proxyIds[s] >= 0;
    }
    return count;
}

void m3RebuildTreeWith(m3World* world, const m3TreeRebuildBuffers* buffers)
{
    // Fatness is state, and keeping each leaf's bounds keeps every pair
    // decision downstream where it was.
    int32_t n = 0;
    for (int32_t s = 0; s < world->shapes.shapePool.maxIndex; ++s)
    {
        if (world->shapes.shapePool.alive[s] == 0 || world->broadphase.proxyIds[s] < 0)
        {
            continue;
        }
        const m3TreeNode* leaf = &world->broadphase.tree.nodes[world->broadphase.proxyIds[s]];
        memcpy(buffers->los[n], leaf->lo, sizeof(leaf->lo));
        memcpy(buffers->his[n], leaf->hi, sizeof(leaf->hi));
        buffers->uds[n] = s;
        buffers->masks[n] = leaf->mask;
        n += 1;
    }
    M3_ASSERT(n == buffers->count);
    // n leaves already sit in the tree, so it has the 2n - 1 nodes.
    bool rebuilt = m3TreeRebuild(&world->broadphase.tree, buffers->los, buffers->his, buffers->uds,
                                 buffers->masks, n, buffers->order, buffers->outNodes);
    M3_ASSERT(rebuilt);
    (void)rebuilt;
    for (int32_t i = 0; i < n; ++i)
    {
        world->broadphase.proxyIds[buffers->uds[i]] = buffers->outNodes[i];
    }
}

// Rebuilds a tree worn by as many leaf changes as it has leaves, from the
// step scratch: a world rebuilds on its first step and after its bodies
// have moved enough to spoil the greedy insertions, and a world at rest
// never. The wear is state, so a restored world rebuilds on the same
// step as the one it was taken of.
void m3RebuildWornTree(m3World* world)
{
    const m3Tree* tree = &world->broadphase.tree;
    int32_t leaves = (tree->nodeCount + 1) / 2;
    if (leaves < 2 || tree->wear < leaves)
    {
        return;
    }
    m3Stack* stack = &world->scratch;
    m3TreeRebuildBuffers b;
    b.count = leaves;
    b.los = (double (*)[3])m3StackAlloc(stack, leaves * 3 * (int32_t)sizeof(double));
    b.his = (double (*)[3])m3StackAlloc(stack, leaves * 3 * (int32_t)sizeof(double));
    b.uds = (int32_t*)m3StackAlloc(stack, leaves * (int32_t)sizeof(int32_t));
    b.masks = (uint32_t*)m3StackAlloc(stack, leaves * (int32_t)sizeof(uint32_t));
    b.order = (int32_t*)m3StackAlloc(stack, 2 * leaves * (int32_t)sizeof(int32_t));
    b.outNodes = (int32_t*)m3StackAlloc(stack, leaves * (int32_t)sizeof(int32_t));
    // The world's sizing makes room; a short scratch keeps the old tree.
    if (b.los != NULL && b.his != NULL && b.uds != NULL && b.masks != NULL && b.order != NULL &&
        b.outNodes != NULL)
    {
        m3RebuildTreeWith(world, &b);
    }
}
