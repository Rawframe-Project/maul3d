// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Sorting of 64-bit keys, as the pair table keeps them.

#ifndef MAUL3D_SRC_KEY_SORT_H
#define MAUL3D_SRC_KEY_SORT_H

#include <stdint.h>

// Moves the key at slot down a max-heap of count keys until no child is
// higher.
void m3SiftDownKey(uint64_t* keys, int32_t count, int32_t slot);

// Orders count keys as a max-heap.
void m3HeapKeys(uint64_t* keys, int32_t count);

// Sorts count keys ascending. Keys are integers, so the order is the one
// any sort gives. With spare, a second buffer of count keys, it is a radix
// sort over their bytes: a byte every key shares costs no scatter, so a
// pair table's keys, two shape slots in the halves of a key, take one
// scatter per byte of the largest slot in each half, and keys that already lie
// in a few ascending runs are merged; a few keys are put in one by one. With a null spare it is a
// heap sort in place. Neither calls libc's qsort, which may allocate.
void m3SortKeys(uint64_t* keys, uint64_t* spare, int32_t count);

// Merges two ascending runs of keys, [0, first) and [first, count), in place.
// spare holds count - first keys. Every key stays, whatever their order was.
void m3MergeKeys(uint64_t* keys, uint64_t* spare, int32_t first, int32_t count);

#endif // MAUL3D_SRC_KEY_SORT_H
