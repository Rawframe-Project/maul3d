// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// m3SortKeys, the pair table's sort (src/key_sort.c), with a spare
// buffer and in place, against libc's sort: keys in every byte, the pair table's shape slots,
// repeats, one byte shared by every key, and the short and empty lists.

#include "key_sort.h"
#include "test_harness.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define KEY_COUNT 3000

static uint64_t s_rng = 0x5EEDull;

static uint64_t NextKey(void)
{
    s_rng ^= s_rng << 13;
    s_rng ^= s_rng >> 7;
    s_rng ^= s_rng << 17;
    return s_rng;
}

static int CompareKeys(const void* a, const void* b)
{
    uint64_t ka = *(const uint64_t*)a;
    uint64_t kb = *(const uint64_t*)b;
    return ka < kb ? -1 : (ka > kb ? 1 : 0);
}

// Sorts the first count keys by radix, in place and with libc, and
// reports whether the three agree.
static bool SortsAsLibcDoes(const uint64_t* keys, int32_t count)
{
    static uint64_t radix[KEY_COUNT];
    static uint64_t heap[KEY_COUNT];
    static uint64_t spare[KEY_COUNT];
    static uint64_t libc[KEY_COUNT];
    memcpy(radix, keys, (size_t)count * sizeof(uint64_t));
    memcpy(heap, keys, (size_t)count * sizeof(uint64_t));
    memcpy(libc, keys, (size_t)count * sizeof(uint64_t));
    m3SortKeys(radix, spare, count);
    m3SortKeys(heap, NULL, count);
    qsort(libc, (size_t)count, sizeof(uint64_t), CompareKeys);
    return memcmp(radix, libc, (size_t)count * sizeof(uint64_t)) == 0 &&
           memcmp(heap, libc, (size_t)count * sizeof(uint64_t)) == 0;
}

static void TestSortKeys(void)
{
    static uint64_t keys[KEY_COUNT];
    int32_t wrong = 0;
    for (int32_t round = 0; round < 40; ++round)
    {
        int32_t count = round < 20 ? 3 * round : KEY_COUNT - 37 * round;
        for (int32_t i = 0; i < count; ++i)
        {
            uint64_t r = NextKey();
            switch (round % 4)
            {
            case 0: // any bits
                keys[i] = r;
                break;
            case 1: // two shape slots below 2,000, the lower one first
            {
                uint64_t a = r % 2000u;
                uint64_t b = (r >> 20) % 2000u;
                keys[i] = a < b ? (a << 32) | b : (b << 32) | a;
                break;
            }
            case 2: // a few values, repeated
                keys[i] = (r % 5u) << 40;
                break;
            default: // one byte every key shares, the rest random
                keys[i] = (r & ~(0xFFull << 16)) | (0xA5ull << 16);
                break;
            }
        }
        wrong += SortsAsLibcDoes(keys, count) ? 0 : 1;
    }
    CHECK(wrong == 0, "both sorts order keys as libc's sort does");
}

// Keys that lie in ascending runs, one to six of them, which are merged up to
// four; the last run is one key alone every other time.
static void TestSortRuns(void)
{
    static uint64_t keys[KEY_COUNT];
    int32_t wrong = 0;
    for (int32_t round = 0; round < 48; ++round)
    {
        int32_t runs = 1 + round % 6;
        int32_t count = 60 + 61 * round;
        int32_t from = 0;
        for (int32_t r = 0; r < runs; ++r)
        {
            int32_t last = round % 2 != 0 ? count - 1 : count;
            int32_t end = r == runs - 1 ? count : last * (r + 1) / runs;
            uint64_t key = NextKey() % 900u;
            for (int32_t i = from; i < end; ++i)
            {
                keys[i] = key;
                key += NextKey() % 3u; // repeats, too
            }
            from = end;
        }
        wrong += SortsAsLibcDoes(keys, count) ? 0 : 1;
    }
    CHECK(wrong == 0, "and merge runs to the same order");
}

int main(void)
{
    TestSortKeys();
    TestSortRuns();
    if (s_failures == 0)
    {
        printf("test_key_sort: all checks passed\n");
    }
    return s_failures == 0 ? 0 : 1;
}
