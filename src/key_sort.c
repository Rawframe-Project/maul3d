// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen

#include "key_sort.h"

#include <string.h>

void m3SiftDownKey(uint64_t* keys, int32_t count, int32_t slot)
{
    for (;;)
    {
        int32_t high = slot;
        int32_t left = 2 * slot + 1;
        int32_t right = left + 1;
        high = left < count && keys[left] > keys[high] ? left : high;
        high = right < count && keys[right] > keys[high] ? right : high;
        if (high == slot)
        {
            return;
        }
        uint64_t swap = keys[slot];
        keys[slot] = keys[high];
        keys[high] = swap;
        slot = high;
    }
}

void m3HeapKeys(uint64_t* keys, int32_t count)
{
    for (int32_t slot = count / 2 - 1; slot >= 0; --slot)
    {
        m3SiftDownKey(keys, count, slot);
    }
}

static void HeapSort(uint64_t* keys, int32_t count)
{
    m3HeapKeys(keys, count);
    for (int32_t last = count - 1; last > 0; --last)
    {
        uint64_t high = keys[0];
        keys[0] = keys[last];
        keys[last] = high;
        m3SiftDownKey(keys, last, 0);
    }
}

static void RadixSort(uint64_t* keys, uint64_t* spare, int32_t count)
{
    uint64_t any = 0;
    for (int32_t i = 0; i < count; ++i)
    {
        any |= keys[i];
    }
    uint64_t* from = keys;
    uint64_t* to = spare;
    for (int32_t shift = 0; shift < 64; shift += 8)
    {
        if (((any >> shift) & 0xFFu) == 0)
        {
            continue; // every key's byte is zero
        }
        int32_t start[256];
        memset(start, 0, sizeof(start));
        for (int32_t i = 0; i < count; ++i)
        {
            start[(from[i] >> shift) & 0xFFu] += 1;
        }
        bool shared = false;
        int32_t sum = 0;
        for (int32_t d = 0; d < 256; ++d)
        {
            int32_t n = start[d];
            shared = shared || n == count;
            start[d] = sum;
            sum += n;
        }
        if (shared)
        {
            continue; // every key's byte is the same
        }
        for (int32_t i = 0; i < count; ++i)
        {
            uint64_t key = from[i];
            to[start[(key >> shift) & 0xFFu]++] = key;
        }
        uint64_t* swap = from;
        from = to;
        to = swap;
    }
    if (from != keys)
    {
        memcpy(keys, from, (size_t)count * sizeof(uint64_t));
    }
}

void m3SortKeys(uint64_t* keys, uint64_t* spare, int32_t count)
{
    if (count < 2)
    {
        return;
    }
    if (spare == NULL)
    {
        HeapSort(keys, count);
        return;
    }
    RadixSort(keys, spare, count);
}
