// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
// Copyright (c) 2025 Erin Catto (Box3D)
//
// The broadphase tree over fat leaf boxes, AVL balanced, in double
// bounds because world positions are double and a float tree degrades
// far from the origin. The tree is snapshot state: its shape is a pure
// function of the operation history, and restoring it byte for byte
// keeps rollback exact.
//
// Altered from Box3D's types.h and dynamic_tree.c.
// Theirs: what a node holds.
// Ours: boxes in double, the mask of a subtree and the wear.
// Their license is in LICENSES/MIT-box3d.txt.

#ifndef MAUL3D_SRC_DYNAMIC_TREE_H
#define MAUL3D_SRC_DYNAMIC_TREE_H

#include "allocator.h"

#include "maul3d/base.h"

#define M3_TREE_NULL (-1)

typedef struct m3TreeNode
{
    double lo[3];
    double hi[3];
    int32_t parent; // the free-list next when the node is free
    int32_t child1;
    int32_t child2;
    int32_t userData; // the shape index on leaves, -1 on interior nodes
    int32_t height;   // -1 = free, 0 = leaf
    uint32_t mask;    // the leaf's kind bits; for a subtree, all of its leaves' OR'd
} m3TreeNode;

_Static_assert(sizeof(m3TreeNode) == 72, "tree node must be padding-free");

typedef struct m3Tree
{
    m3TreeNode* nodes; // fixed capacity, allocated by the world
    int32_t capacity;
    int32_t root;      // M3_TREE_NULL when empty
    int32_t freeList;  // head of the free chain
    int32_t nodeCount; // nodes in the tree
    int32_t wear;      // leaves inserted, moved or removed since the last rebuild, up to capacity
} m3Tree;

// Deep enough for any AVL tree over an int32 node count.
#define M3_TREE_STACK_CAPACITY 64

m3Tree m3TreeCreate(m3Heap* heap, int32_t capacity);

// The nodes from the first to the last one the tree has taken since it was
// made. The ones behind them are the end of the free chain, in ascending
// order, each what m3TreeFreshNode gives; m3TreeChainRest makes those from one
// place to another so.
int32_t m3TreeNodesUsed(const m3Tree* tree);
m3TreeNode m3TreeFreshNode(int32_t id, int32_t capacity);
void m3TreeChainRest(m3Tree* tree, int32_t from, int32_t to);
void m3TreeDestroy(m3Heap* heap, m3Tree* tree);

/// Insert a leaf with fat bounds. Returns the node id, or M3_TREE_NULL
/// when the pool is exhausted (loud at the caller).
int32_t m3TreeInsert(m3Tree* tree, const double lo[3], const double hi[3], int32_t userData,
                     uint32_t mask);
void m3TreeRemove(m3Tree* tree, int32_t nodeId);

/// Moves a leaf to new fat bounds. The node id stays the same, and a move
/// never needs a free node.
void m3TreeMove(m3Tree* tree, int32_t nodeId, const double lo[3], const double hi[3]);

// Grows a leaf's box to hold another one too, and nothing else of the tree but
// the boxes above it. m3TreeMove gives the leaf a box of its own again.
void m3TreeGrow(m3Tree* tree, int32_t nodeId, const double lo[3], const double hi[3]);

/// Changes a leaf's kind bits.
void m3TreeSetMask(m3Tree* tree, int32_t nodeId, uint32_t mask);

/// True when the leaf's fat bounds still contain the given tight
/// bounds (no move needed).
M3_NODISCARD bool m3TreeContains(const m3Tree* tree, int32_t nodeId, const double lo[3],
                                 const double hi[3]);

/// True when the node's fat bounds overlap the given bounds: the test a
/// query applies to every leaf.
M3_NODISCARD bool m3TreeOverlaps(const m3Tree* tree, int32_t nodeId, const double lo[3],
                                 const double hi[3]);

/// Query every leaf overlapping the bounds, in stack order; the callback
/// returns false to stop early. The order follows the tree's shape,
/// which depends on its history (insertions, moves, rebuilds), not only
/// on hashed state, so a caller whose effects depend on the order visits
/// the leaves in slot order instead.
typedef bool (*m3TreeQueryFunction)(int32_t userData, void* context);
void m3TreeQuery(const m3Tree* tree, const double lo[3], const double hi[3], m3TreeQueryFunction fn,
                 void* context);

/// The same, visiting only leaves whose kind bits meet mask; a subtree
/// without such a leaf is skipped whole.
void m3TreeQueryMask(const m3Tree* tree, const double lo[3], const double hi[3], uint32_t mask,
                     m3TreeQueryFunction fn, void* context);

/// A sweep's leaf test: it tests the leaf and returns the fraction the
/// sweep still has to reach, no more than it was given.
typedef float (*m3TreeSweepFunction)(int32_t userData, void* context);

/// Visits the leaves a box swept from origin along delta could reach, the
/// box grown by pad on every side, nearest entry first. A leaf or subtree
/// the sweep enters only past the fraction is skipped, and each leaf's
/// test lowers the fraction to what it returns, starting at
/// maxFraction. A leaf entered exactly at the fraction is still visited.
/// Which leaves are visited follows the tree's shape, so a caller keeps
/// a result that a skipped leaf could not have changed: a closest hit
/// with ties to the lower index.
void m3TreeSweep(const m3Tree* tree, const double origin[3], const double delta[3], double pad,
                 float maxFraction, m3TreeSweepFunction fn, void* context);

/// The pad a ray or a shape cast sweeps with: the query's own extent, none
/// for a ray, two linear slops for a time of impact that stops as much as a slop short
/// of the surface it meets, and a hundred-thousandth of the sweep's
/// length for the rounding of a hit computed in float.
static inline double m3SweepPad(const double delta[3], double extent)
{
    double length = 0.0;
    for (int32_t k = 0; k < 3; ++k)
    {
        length += delta[k] < 0.0 ? -delta[k] : delta[k];
    }
    return extent + 2.0 * 0.005 + 1.0e-5 * length;
}

/// Rebuilds the whole tree top down from leaf bounds and payloads given
/// in canonical order: a median split along the axis where the centroids
/// spread widest (ties keep the input order), so the shape is a pure
/// function of the input list. Writes each input's new leaf id to
/// outNodes. order is the caller's scratch of 2 * count entries, so the
/// rebuild takes no memory and cannot fail halfway. Returns false, with
/// the old tree untouched, when count exceeds the capacity.
M3_NODISCARD bool m3TreeRebuild(m3Tree* tree, const double (*los)[3], const double (*his)[3],
                                const int32_t* userDatas, const uint32_t* masks, int32_t count,
                                int32_t* order, int32_t* outNodes);

/// Test oracle: links both ways, heights, AVL balance, box containment
/// and the node count.
M3_NODISCARD bool m3TreeValidate(const m3Tree* tree);

#endif // MAUL3D_SRC_DYNAMIC_TREE_H
