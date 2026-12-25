// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// A snapshot holds what is in use of a world and nothing past it: it is small
// for a small world, a world restored from it is the one that wrote it in what
// it leaves out too, whatever stood there before, the whole form of 1.12
// lands on the same world, and a header that says otherwise is refused.

#include "fuzz_scene.h"
#include "helpers.h"
#include "state_table.h"
#include "test_harness.h"
#include "whole_snapshot.h"
#include "world_internal.h"
#include "world_state.h"

#include "maul3d/replay.h"

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define COUNTS_AT 72
#define SIZE_AT   64

typedef struct Bytes
{
    uint8_t* data;
    int64_t size;
} Bytes;

static uint8_t* Room(int64_t size)
{
    uint8_t* data = (uint8_t*)malloc((size_t)size);
    if (data == NULL)
    {
        (void)printf("FAIL: no memory for the test\n");
        exit(1);
    }
    memset(data, 0xA5, (size_t)size);
    return data;
}

static Bytes Take(const m3World* world)
{
    int64_t room = m3World_GetSnapshotSize(world);
    Bytes b = {Room(room), 0};
    b.size = Snapshot(world, b.data, room);
    CHECK(b.size > 0 && b.size <= room, "a snapshot fits the size asked for");
    return b;
}

static bool Same(Bytes a, Bytes b)
{
    return a.size == b.size && memcmp(a.data, b.data, (size_t)a.size) == 0;
}

// Room for three of the shared scene, and one of them, played, with places
// freed in every order the session leaves.
static m3WorldDef Def(void)
{
    m3WorldDef def = FuzzWorldDef();
    def.bodyCapacity *= 4;
    def.shapeCapacity *= 4;
    def.jointCapacity *= 4;
    def.meshCapacity *= 4;
    def.voxelCapacity *= 4;
    def.characterCapacity *= 4;
    def.vehicleCapacity *= 4;
    def.softBodyCapacity *= 4;
    def.pairCapacity *= 4;
    return def;
}

// Bodies that go and come back until the ring of free places starts in its
// middle and is not in ascending order.
static void Churn(m3World* world)
{
    m3BodyDef bd = m3DefaultBodyDef();
    m3BodyId bodies[8];
    for (int32_t i = 0; i < 8; ++i)
    {
        bodies[i] = NewBody(world, &bd);
    }
    const int32_t gone[6] = {5, 1, 6, 0, 3, 2};
    for (int32_t i = 0; i < 6; ++i)
    {
        DestroyBody(world, bodies[gone[i]]);
    }
    (void)NewBody(world, &bd);
    (void)NewBody(world, &bd);
    CHECK(world->bodies.bodyPool.freeHead > 0 && world->bodies.bodyPool.freeCount > 2,
          "places are free, and not from the ring's start");
}

static m3World* Played(void)
{
    m3WorldDef def = Def();
    m3World* world = NewWorld(&def);
    FuzzScene scene;
    CHECK(FuzzBuild(world, &scene), "the scene is built");
    FuzzSession(world, &scene);
    Churn(world);
    return world;
}

// The same world with two scenes more, one of them played.
static m3World* Fuller(void)
{
    m3World* world = Played();
    FuzzScene scene;
    CHECK(FuzzBuild(world, &scene), "a second one is");
    FuzzSession(world, &scene);
    CHECK(FuzzBuild(world, &scene), "and a third");
    FuzzStep(world, 3);
    return world;
}

// What a world has in its places, those never used included, and in its tree.
// Pairs behind the last one are no state, and a ring's are where its head is.
static bool PlacesSame(const m3World* a, const m3World* b)
{
    bool same = true;
    for (int32_t i = 0; i < m3_stateTableCount; ++i)
    {
        const m3StateArray* entry = &m3_stateTable[i];
        bool places = m3ExtentPool(entry->extent) != m3_pool_count ||
                      entry->extent == (uint8_t)m3_extent_treeNode;
        if (!places || (entry->flags & M3_STATE_SNAPSHOT) == 0 ||
            (entry->flags & M3_STATE_POINTER) == 0 || (entry->flags & M3_STATE_RING) != 0)
        {
            continue;
        }
        const uint8_t* const* inA = (const uint8_t* const*)((const uint8_t*)a + entry->offset);
        const uint8_t* const* inB = (const uint8_t* const*)((const uint8_t*)b + entry->offset);
        size_t bytes = (size_t)(m3ExtentCount(a, NULL, entry->extent) * entry->elementSize);
        if (bytes > 0 && memcmp(*inA, *inB, bytes) != 0)
        {
            (void)printf("the array at %u of m3World differs\n", entry->offset);
            same = false;
        }
    }
    return same;
}

// One of each thing that takes a place, and steps.
static void GoOn(m3World* world, int32_t* places)
{
    FuzzScene scene;
    CHECK(FuzzBuild(world, &scene), "a scene more is built");
    FuzzStep(world, 20);
    for (int32_t p = 0; p < m3_pool_count; ++p)
    {
        const m3IdPool* pool = m3StatePoolOf(world, (m3StatePool)p);
        places[p] = pool->maxIndex + 1000 * pool->freeCount;
    }
}

// The world that lands goes on as the one that wrote the snapshot.
static void CheckLands(m3World* source, m3World* into, Bytes snapshot, const char* what)
{
    CHECK(Restore(into, snapshot.data, snapshot.size), what);
    CHECK(m3World_Hash(into) == m3World_Hash(source), "the hash is the source's");
    Bytes own = Take(source);
    Bytes again = Take(into);
    CHECK(Same(own, again), "and so is every byte of its own snapshot");
    CHECK(PlacesSame(source, into), "and every place never used");
    free(own.data);
    free(again.data);
}

static void TestLandsAnywhere(void)
{
    m3World* source = Played();
    Bytes snapshot = Take(source);
    m3WorldDef def = Def();
    m3World* empty = NewWorld(&def);
    m3World* fuller = Fuller();
    CheckLands(source, empty, snapshot, "it lands in an empty world");
    CheckLands(source, fuller, snapshot, "and in one with more in it");

    int32_t places[3][m3_pool_count];
    GoOn(source, places[0]);
    GoOn(empty, places[1]);
    GoOn(fuller, places[2]);
    CHECK(memcmp(places[0], places[1], sizeof(places[0])) == 0 &&
              memcmp(places[0], places[2], sizeof(places[0])) == 0,
          "the next creates take the same places");
    CHECK(m3World_Hash(source) == m3World_Hash(empty) &&
              m3World_Hash(source) == m3World_Hash(fuller),
          "and all three go on to the same bits");
    Bytes a = Take(source);
    Bytes b = Take(empty);
    Bytes c = Take(fuller);
    CHECK(Same(a, b) && Same(a, c), "with the same snapshots");

    // Back to nothing, from a world where everything has stood.
    m3World* bare = NewWorld(&def);
    Bytes nothing = Take(bare);
    CheckLands(bare, fuller, nothing, "an empty world's lands in a full one");
    free(nothing.data);
    m3DestroyWorld(bare);

    free(a.data);
    free(b.data);
    free(c.data);
    free(snapshot.data);
    m3DestroyWorld(source);
    m3DestroyWorld(empty);
    m3DestroyWorld(fuller);
}

static void TestSize(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    m3World* world = NewWorld(&def);
    int64_t most = m3World_GetSnapshotSize(world);
    int64_t before = SnapshotBytes(world);
    CHECK(before < 32 * 1024, "an empty world takes little");
    m3BodyDef bd = m3DefaultBodyDef();
    m3ShapeDef sd = m3DefaultShapeDef();
    for (int32_t i = 0; i < 10; ++i)
    {
        bd.position.x = 2.0 * i;
        m3Sphere ball = {{0.0f, 0.0f, 0.0f}, 0.5f};
        NewSphereShape(world, NewBody(world, &bd), &sd, &ball);
    }
    CHECK(SnapshotBytes(world) < before + 10 * 2048, "and ten bodies ten bodies more");
    CHECK(m3World_GetSnapshotSize(world) == most, "the size to ask for does not move with them");

    m3DestroyWorld(world);
}

// Any buffer it fits in will do, and what is behind it is cleared.
static void TestAnyBuffer(void)
{
    m3World* world = Played();
    Bytes own = Take(world);
    uint8_t* buffer = Room(own.size + 12);
    uint64_t misuse = m3World_GetCounters(world).misuseCount;
    int64_t bytes = 0;
    CHECK(m3World_Snapshot(world, buffer, own.size, &bytes) == m3_success && bytes == own.size,
          "a buffer of its own size is enough");
    CHECK(m3World_Snapshot(world, buffer, own.size + 8, &bytes) == m3_success &&
              bytes == own.size && memcmp(buffer, own.data, (size_t)own.size) == 0,
          "and so is a larger one");
    static const uint8_t zeros[8] = {0};
    CHECK(memcmp(buffer + own.size, zeros, 8) == 0 && buffer[own.size + 8] == 0xA5,
          "whose rest is cleared, and nothing past it");
    CHECK(m3World_Snapshot(world, buffer, own.size - 1, &bytes) == m3_errorCapacity && bytes == 0,
          "a byte less is too little");
    CHECK(m3World_Snapshot(world, NULL, 0, &bytes) == m3_errorCapacity && bytes == own.size,
          "no buffer at all asks how much it takes");
    buffer[0] = 0xA5;
    CHECK(m3World_Snapshot(world, buffer, 0, &bytes) == m3_errorCapacity && bytes == own.size &&
              buffer[0] == 0xA5,
          "and so does one of no length, which is left alone");
    CHECK(m3World_GetCounters(world).misuseCount == misuse, "which is no misuse");
    CHECK(m3World_Snapshot(world, NULL, own.size, &bytes) == m3_errorInvalid && bytes == 0 &&
              m3World_GetCounters(world).misuseCount == misuse + 1,
          "a null buffer with a length is one");
    CHECK(m3World_Snapshot(world, buffer, -1, &bytes) == m3_errorCapacity &&
              m3World_GetCounters(world).misuseCount == misuse + 2,
          "and less than nothing is one");
    free(buffer);
    free(own.data);
    m3DestroyWorld(world);
}

static Bytes TakeWhole(const m3World* world)
{
    Bytes b = {NULL, 0};
    b.data = WholeSnapshot(world, &b.size);
    if (b.data == NULL)
    {
        (void)printf("FAIL: no whole snapshot\n");
        exit(1);
    }
    return b;
}

static bool Refused(m3World* world, const uint8_t* data, int64_t size, m3Result with)
{
    uint64_t hash = m3World_Hash(world);
    uint64_t misuse = m3World_GetCounters(world).misuseCount;
    return m3World_Restore(world, data, size) == with && m3World_Hash(world) == hash &&
           m3World_GetCounters(world).misuseCount == misuse;
}

// Content that would land in a slot no create has reached: a mesh, a hull and
// a height field, each as good as the first one's.
static void TestContentPastTheMark(void)
{
    m3World* source = Played();
    m3World* target = Fuller();
    for (int32_t kind = 0; kind < 3; ++kind)
    {
        m3StateLayout layout = m3StateLayoutOf(source);
        int32_t mesh = layout.counts.used[m3_pool_mesh];
        int32_t hull = layout.counts.used[m3_pool_hull];
        int32_t field = layout.counts.used[m3_pool_heightField];
        CHECK(mesh > 0 && hull > 0 && field > 0, "the scene has each");
        m3MeshData noMesh = source->meshes.meshData[mesh];
        m3HullData* noHull = source->hulls.hullData[hull];
        m3HeightFieldData noField = source->heightFields.hfData[field];
        if (kind == 0)
        {
            source->meshes.meshData[mesh] = source->meshes.meshData[0];
        }
        else if (kind == 1)
        {
            source->hulls.hullData[hull] = source->hulls.hullData[0];
        }
        else
        {
            source->heightFields.hfData[field] = source->heightFields.hfData[0];
        }
        Bytes whole = TakeWhole(source);
        source->meshes.meshData[mesh] = noMesh;
        source->hulls.hullData[hull] = noHull;
        source->heightFields.hfData[field] = noField;
        CHECK(Refused(target, whole.data, whole.size, m3_errorFormat), "content past the mark");
        free(whole.data);
    }
    m3DestroyWorld(source);
    m3DestroyWorld(target);
}

static void TestWholeForm(void)
{
    m3World* source = Played();
    m3World* fuller = Fuller();
    Bytes whole = TakeWhole(source);
    // The two forms differ in their headers alone where every place is in use.
    CHECK(m3World_GetSnapshotSize(source) == whole.size + M3_SNAPSHOT_HEADER_BYTES - WHOLE_HEADER,
          "the most a snapshot takes is the whole form's size");
    CheckLands(source, fuller, whole, "a snapshot of 1.12 lands");
    CHECK(Refused(fuller, whole.data, whole.size - 1, m3_errorFormat), "one byte short does not");
    CHECK(Refused(fuller, whole.data, 64, m3_errorFormat), "nor its header alone");

    free(whole.data);
    m3DestroyWorld(source);
    m3DestroyWorld(fuller);
}

// A forged one of 1.12 is refused.
static void TestWholeFormForged(void)
{
    m3World* source = Played();
    m3World* fuller = Fuller();
    Bytes whole = TakeWhole(source);

    // No other release's: its minor, its format and its revision all count.
    for (int32_t at = 4; at < 24; at += 4)
    {
        uint32_t word;
        memcpy(&word, whole.data + at, sizeof(word));
        uint32_t other = word - 1;
        memcpy(whole.data + at, &other, sizeof(other));
        CHECK(m3World_Restore(fuller, whole.data, whole.size) != m3_success, "another's does not");
        memcpy(whole.data + at, &word, sizeof(word));
    }

    m3StateLayout layout = m3StateLayoutOf(source);
    layout.whole = true;

    // The further manifolds behind the count are zero, to the last byte.
    whole.data[whole.size - 1] = 1;
    CHECK(Refused(fuller, whole.data, whole.size, m3_errorFormat), "an entry behind the count");
    whole.data[whole.size - 1] = 0;

    // A cursor past its pool places nothing.
    int64_t cursor = m3StateBlockAt(source, &layout, offsetof(m3World, bodies.bodyPool.maxIndex));
    int32_t values[3] = {-1, source->bodies.bodyCapacity + 1, 1 << 30};
    for (int32_t i = 0; i < 3; ++i)
    {
        int32_t was;
        memcpy(&was, whole.data + 64 + cursor, sizeof(was));
        memcpy(whole.data + 64 + cursor, &values[i], sizeof(was));
        CHECK(Refused(fuller, whole.data, whole.size, m3_errorFormat), "a cursor past its pool");
        memcpy(whole.data + 64 + cursor, &was, sizeof(was));
    }
    CHECK(Restore(fuller, whole.data, whole.size), "as it was, it lands again");
    free(whole.data);
    m3DestroyWorld(source);
    m3DestroyWorld(fuller);
}

// One word of the header at a value that is not its own.
static void CheckWordRefused(m3World* target, Bytes own, int32_t at, int32_t value)
{
    int32_t was;
    memcpy(&was, own.data + at, sizeof(was));
    memcpy(own.data + at, &value, sizeof(value));
    CHECK(Refused(target, own.data, own.size, m3_errorFormat), "a count that is not its own");
    memcpy(own.data + at, &was, sizeof(was));
}

// Every word of the counts, at values around its own and past every bound.
static void TestForgedCounts(void)
{
    m3World* source = Played();
    m3World* target = Fuller();
    Bytes own = Take(source);
    for (int32_t at = COUNTS_AT; at < COUNTS_AT + (int32_t)sizeof(m3StateCounts); at += 4)
    {
        int32_t was;
        memcpy(&was, own.data + at, sizeof(was));
        CheckWordRefused(target, own, at, was - 1);
        CheckWordRefused(target, own, at, was + 1);
        CheckWordRefused(target, own, at, -1);
        CheckWordRefused(target, own, at, 1 << 30);
        CheckWordRefused(target, own, at, INT32_MAX);
        CheckWordRefused(target, own, at, INT32_MIN);
    }
    CHECK(Restore(target, own.data, own.size), "as it was, it lands");
    free(own.data);
    m3DestroyWorld(source);
    m3DestroyWorld(target);
}

// The size in the header, a part of the bytes, and more than all of them.
static void TestForgedSize(void)
{
    m3World* source = Played();
    m3World* target = Fuller();
    Bytes own = Take(source);
    const int64_t sizes[] = {own.size - 1, own.size + 1, 0, -1, INT64_MAX, INT64_MIN};
    for (size_t i = 0; i < sizeof(sizes) / sizeof(sizes[0]); ++i)
    {
        memcpy(own.data + SIZE_AT, &sizes[i], sizeof(sizes[i]));
        CHECK(Refused(target, own.data, own.size, m3_errorFormat), "a size that is not its own");
    }
    memcpy(own.data + SIZE_AT, &own.size, sizeof(own.size));
    for (int64_t cut = 0; cut < own.size; cut += cut < 200 ? 1 : 997)
    {
        CHECK(Refused(target, own.data, cut, m3_errorFormat), "a part of it");
    }
    uint8_t* longer = Room(own.size + 100);
    memcpy(longer, own.data, (size_t)own.size);
    CHECK(Restore(target, longer, own.size + 100), "the buffer may be longer than what is in it");
    CHECK(m3World_Hash(target) == m3World_Hash(source), "and it lands");
    free(longer);
    free(own.data);
    m3DestroyWorld(source);
    m3DestroyWorld(target);
}

// A program written for 1.12 keeps as many bytes as m3World_GetSnapshotSize
// says, and hands so many back, to a restore or in a replay container: what
// lies behind the snapshot's own end is passed over.
static void TestKeptBySizeAsked(void)
{
    m3World* source = Played();
    m3World* target = Fuller();
    int64_t asked = m3World_GetSnapshotSize(source);
    uint8_t* kept = Room(asked);
    int64_t own = Snapshot(source, kept, asked);
    CHECK(own > 0 && own < asked, "the snapshot is shorter than the size asked for");
    int64_t set = 0;
    for (int64_t i = own; i < asked; ++i)
    {
        set += kept[i] != 0 ? 1 : 0;
        kept[i] = 0xA5;
    }
    CHECK(set == 0, "nothing of the host's own memory goes with it");
    CHECK(m3World_Restore(target, kept, asked) == m3_success &&
              m3World_Hash(target) == m3World_Hash(source),
          "it lands whole");

    static uint8_t tape[1 << 16];
    CHECK(StartJournal(source, tape, sizeof(tape)), "a tape runs");
    FuzzStep(source, 5);
    int64_t tapeBytes = StopJournal(source);
    int64_t size = m3GetEncodedReplaySize(asked, tapeBytes);
    uint8_t* container = Room(size);
    int64_t written = 0;
    CHECK(m3EncodeReplay(kept, asked, tape, tapeBytes, m3World_Hash(source), container, size,
                         &written) == m3_success,
          "a container takes it");
    m3ReplayView view;
    CHECK(m3DecodeReplay(container, written, &view) == m3_success &&
              Restore(target, view.snapshot, view.snapshotBytes) &&
              ReplayJournal(target, view.journal, view.journalBytes) &&
              m3World_Hash(target) == view.finalHash,
          "and plays to the same bits");
    free(container);
    free(kept);
    m3DestroyWorld(source);
    m3DestroyWorld(target);
}

int main(void)
{
    TestSize();
    TestAnyBuffer();
    TestLandsAnywhere();
    TestWholeForm();
    TestWholeFormForged();
    TestContentPastTheMark();
    TestForgedCounts();
    TestForgedSize();
    TestKeptBySizeAsked();
    if (s_failures == 0)
    {
        (void)printf("test_compact: all checks passed\n");
    }
    return s_failures;
}
