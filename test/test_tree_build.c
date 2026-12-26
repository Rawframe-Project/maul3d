// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The build of a whole tree (m3TreeRebuild): each node holds the first half of
// its leaves along the axis their centroids spread widest on, and the other
// half, whatever order and places the leaves come in.

#include "dynamic_tree.h"
#include "test_harness.h"

#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>

#define MOST_LEAVES 5000

typedef enum Layout
{
    LAYOUT_RANDOM,
    LAYOUT_ONE_PLACE,
    LAYOUT_ASCENDING,
    LAYOUT_DESCENDING,
    LAYOUT_PIPES, // up and down again
    LAYOUT_GRID,  // many share each coordinate
    LAYOUT_COMB,  // the middle one of three is always near an end
    LAYOUTS
} Layout;

static double s_los[MOST_LEAVES][3];
static double s_his[MOST_LEAVES][3];
static int32_t s_users[MOST_LEAVES];
static uint32_t s_masks[MOST_LEAVES];
static int32_t s_order[2 * MOST_LEAVES];
static int32_t s_nodes[MOST_LEAVES];
static m3TreeNode s_pool[2 * MOST_LEAVES];

static uint64_t s_rng = 0x7EEull;

static double Random(double lo, double hi)
{
    s_rng = s_rng * 6364136223846793005ull + 1442695040888963407ull;
    return lo + (hi - lo) * (double)(s_rng >> 40) / 16777216.0;
}

static double PlaceOf(Layout layout, int32_t i, int32_t count, int32_t axis)
{
    int32_t half = count / 2;
    int32_t cell = axis == 0 ? i % 7 : (axis == 1 ? i / 7 % 5 : i / 35);
    switch (layout)
    {
    case LAYOUT_RANDOM:
        return Random(-50.0, 50.0);
    case LAYOUT_ONE_PLACE:
        return 3.0;
    case LAYOUT_ASCENDING:
        return axis == 0 ? (double)i : 0.0;
    case LAYOUT_DESCENDING:
        return axis == 1 ? (double)(count - i) : 0.0;
    case LAYOUT_PIPES:
        return axis == 2 ? (double)(i < half ? i : count - i) : 0.0;
    case LAYOUT_GRID:
        return (double)cell;
    default:
        return axis != 0
                   ? 0.0
                   : (double)(i % 2 == 0 && i < half ? i : (i < half ? half + i : 2 * (i - half)));
    }
}

static void LayOut(Layout layout, int32_t count)
{
    for (int32_t i = 0; i < count; ++i)
    {
        for (int32_t k = 0; k < 3; ++k)
        {
            double at = PlaceOf(layout, i, count, k);
            double size = layout == LAYOUT_RANDOM ? Random(0.1, 2.0) : 0.5;
            s_los[i][k] = at - size;
            s_his[i][k] = at + size;
        }
        s_users[i] = i;
        s_masks[i] = 1;
    }
}

static double Middle(int32_t leaf, int32_t axis)
{
    return s_los[leaf][axis] + s_his[leaf][axis];
}

// Writes the leaves below a node and returns how many there are.
static int32_t LeavesOf(const m3Tree* tree, int32_t node, int32_t* leaves)
{
    const m3TreeNode* n = &tree->nodes[node];
    if (n->height == 0)
    {
        leaves[0] = n->userData;
        return 1;
    }
    int32_t count = LeavesOf(tree, n->child1, leaves);
    return count + LeavesOf(tree, n->child2, leaves + count);
}

static int32_t Widest(const int32_t* leaves, int32_t count)
{
    int32_t widest = 0;
    double most = -1.0;
    for (int32_t k = 0; k < 3; ++k)
    {
        double lo = Middle(leaves[0], k);
        double hi = lo;
        for (int32_t i = 1; i < count; ++i)
        {
            double at = Middle(leaves[i], k);
            lo = at < lo ? at : lo;
            hi = at > hi ? at : hi;
        }
        widest = hi - lo > most ? k : widest;
        most = hi - lo > most ? hi - lo : most;
    }
    return widest;
}

static bool Before(int32_t a, int32_t b, int32_t axis)
{
    return Middle(a, axis) < Middle(b, axis) || (Middle(a, axis) == Middle(b, axis) && a < b);
}

// How many nodes below this one do not split their leaves at the middle.
static int32_t CountWrong(const m3Tree* tree, int32_t node)
{
    const m3TreeNode* n = &tree->nodes[node];
    if (n->height == 0)
    {
        return 0;
    }
    int32_t wrong = CountWrong(tree, n->child1) + CountWrong(tree, n->child2);
    int32_t* leaves = s_order; // the build is done with it
    int32_t first = LeavesOf(tree, n->child1, leaves);
    int32_t count = first + LeavesOf(tree, n->child2, leaves + first);
    int32_t axis = Widest(leaves, count);
    int32_t last = leaves[0];
    int32_t next = leaves[first];
    for (int32_t i = 1; i < first; ++i)
    {
        last = Before(last, leaves[i], axis) ? leaves[i] : last;
    }
    for (int32_t i = first + 1; i < count; ++i)
    {
        next = Before(leaves[i], next, axis) ? leaves[i] : next;
    }
    return wrong + (first == count / 2 && Before(last, next, axis) ? 0 : 1);
}

static void TestEachNodeSplitsAtTheMiddle(void)
{
    static const int32_t counts[8] = {1, 2, 3, 7, 8, 100, 1001, MOST_LEAVES};
    int32_t wrong = 0;
    for (int32_t k = 0; k < 8 * LAYOUTS; ++k)
    {
        int32_t count = counts[k % 8];
        LayOut((Layout)(k / 8), count);
        m3Tree tree = {s_pool, 2 * MOST_LEAVES, M3_TREE_NULL, M3_TREE_NULL, 0, 0};
        CHECK(m3TreeRebuild(&tree, (const double (*)[3])s_los, (const double (*)[3])s_his, s_users,
                            s_masks, count, s_order, s_nodes),
              "the tree has room");
        CHECK(m3TreeValidate(&tree), "and is whole");
        wrong += CountWrong(&tree, tree.root);
    }
    CHECK(wrong == 0, "each node splits its leaves at the middle");
}

int main(void)
{
    TestEachNodeSplitsAtTheMiddle();
    if (s_failures == 0)
    {
        printf("test_tree_build: all checks passed\n");
    }
    return s_failures == 0 ? 0 : 1;
}
