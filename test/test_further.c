// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The table of further manifolds: when a world takes it, that a snapshot,
// a hash and a destroy treat it as the state it is, and that a restore
// refuses every table a step could not have left. The tests put its entries
// in by hand; test_ways.c has the steps that fill it.

#include "further.h"
#include "helpers.h"
#include "test_harness.h"
#include "world_internal.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum
{
    ROOM = 8
};

// Two crates asleep on nothing yet, on a mesh and beside a plain box.
typedef struct Scene
{
    m3World* world;
    m3ShapeId ground;
    m3BodyId floor;
    int32_t pair; // the first touching pair with the ground
} Scene;

static m3WorldDef SceneDef(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 8;
    def.shapeCapacity = 8;
    def.furtherCapacity = ROOM;
    return def;
}

static Scene MakeSceneOf(const m3WorldDef* def)
{
    static const float heights[25];
    Scene s = {NewWorld(def), {0}, {0}, -1};
    m3BodyDef bd = m3DefaultBodyDef();
    m3ShapeDef sd = m3DefaultShapeDef();
    s.floor = NewBody(s.world, &bd);
    s.ground = NewHeightFieldMeshShape(s.world, s.floor, &sd, heights, 5, 5, 1.0f);
    bd.type = m3_dynamicBody;
    for (int32_t i = 0; i < 2; ++i)
    {
        bd.position = (m3Pos3){1.0 + 2.0 * i, 0.25, 2.0};
        (void)NewBoxShape(s.world, NewBody(s.world, &bd), &sd, (m3Vec3){0.25f, 0.25f, 0.25f});
    }
    for (int32_t i = 0; i < 5; ++i)
    {
        (void)m3World_Step(s.world, 1.0f / 60.0f, 4);
    }
    for (int32_t i = s.world->contacts.pairCount - 1; i >= 0; --i)
    {
        s.pair = s.world->contacts.manifolds[i].pointCount > 0 ? i : s.pair;
    }
    CHECK(s.pair == 0 && s.world->contacts.pairCount == 2, "both crates touch the mesh");
    return s;
}

static Scene MakeScene(void)
{
    m3WorldDef def = SceneDef();
    return MakeSceneOf(&def);
}

// A manifold like the pair's first one that pushes along a normal.
static void Put(m3World* world, int32_t at, int32_t pair, m3Vec3 normal)
{
    m3Contacts* contacts = &world->contacts;
    contacts->furtherKeys[at] = contacts->pairKeys[pair];
    contacts->furtherManifolds[at] = contacts->manifolds[pair];
    contacts->furtherManifolds[at].normal = normal;
    contacts->furtherCount = at + 1 > contacts->furtherCount ? at + 1 : contacts->furtherCount;
}

// The bytes of one entry in a snapshot.
#define ENTRY (int64_t)(sizeof(uint64_t) + sizeof(m3Manifold))

static const m3Vec3 s_ways[4] = {
    {1.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 1.0f}, {-1.0f, 0.0f, 0.0f}, {0.0f, 0.0f, -1.0f}};

// A world takes the table with its first shape of many pieces, and the most
// its snapshot takes grows then and not from step to step.
static void TestTakenWithGround(void)
{
    static uint8_t cells[4096] = {1};
    static const float heights[4];
    for (int32_t kind = 0; kind < 4; ++kind)
    {
        m3WorldDef def = SceneDef();
        m3World* world = NewWorld(&def);
        m3BodyDef bd = m3DefaultBodyDef();
        m3ShapeDef sd = m3DefaultShapeDef();
        m3BodyId floor = NewBody(world, &bd);
        CHECK(world->contacts.furtherKeys == NULL, "a new world has none");
        int64_t before = m3World_GetSnapshotSize(world);
        m3ShapeId ground = kind == 0 ? NewBoxShape(world, floor, &sd, (m3Vec3){1.0f, 1.0f, 1.0f})
                           : kind == 1
                               ? NewHeightFieldMeshShape(world, floor, &sd, heights, 2, 2, 1.0f)
                           : kind == 2 ? NewHeightFieldShape(world, floor, &sd, heights, 2, 2, 1.0f)
                                       : NewVoxelChunkShape(world, floor, &sd, cells, NULL, 0.25f);
        CHECK(m3Shape_IsValid(world, ground), "the ground is made");
        CHECK((world->contacts.furtherKeys != NULL) == (kind != 0), "ground in pieces brings it");
        int64_t with = m3World_GetSnapshotSize(world);
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
        CHECK(m3World_GetSnapshotSize(world) == with, "a step leaves the most a snapshot takes");
        DestroyShape(world, ground);
        CHECK(m3World_GetSnapshotSize(world) == before, "a world without ground writes none");
        m3DestroyWorld(world);
    }
    m3WorldDef def = SceneDef();
    def.pairCapacity = 41;
    def.furtherCapacity = 0;
    m3World* world = NewWorld(&def);
    CHECK(world->contacts.furtherCapacity == 11, "a quarter of the pairs by default");
    m3DestroyWorld(world);
    def.furtherCapacity = -1;
    CHECK(m3CreateWorld(&def, &world) == m3_errorInvalid, "less than none is refused");
    def.furtherCapacity = M3_MAX_PAIR_CAPACITY + 1;
    CHECK(m3CreateWorld(&def, &world) == m3_errorLimit, "and more than the limit");
}

// The table rides a snapshot into a world that never had one, counts in the
// hash, and goes when a snapshot without it lands.
static void TestIsState(void)
{
    Scene s = MakeScene();
    int64_t room = m3World_GetSnapshotSize(s.world);
    uint8_t* bare = (uint8_t*)malloc((size_t)room);
    uint8_t* full = (uint8_t*)malloc((size_t)room);
    CHECK(bare != NULL && full != NULL, "room for two snapshots");
    uint64_t without = m3World_Hash(s.world);
    int64_t bareSize = Snapshot(s.world, bare, room);
    CHECK(bareSize > 0, "one without entries");
    Put(s.world, 0, 0, s_ways[0]);
    Put(s.world, 1, 1, s_ways[1]);
    CHECK(m3World_GetCounters(s.world).furtherCount == 2, "the counters show them");
    uint64_t with = m3World_Hash(s.world);
    CHECK(with != without, "they count in the hash");
    int64_t size = Snapshot(s.world, full, room);
    CHECK(size == bareSize + 2 * ENTRY, "one with two is two longer");
    m3WorldDef def = SceneDef();
    m3World* other = NewWorld(&def);
    CHECK(Restore(other, full, size) && m3World_Hash(other) == with, "it lands in a new world");
    CHECK(other->contacts.furtherCount == 2 &&
              memcmp(&other->contacts.furtherManifolds[1], &s.world->contacts.furtherManifolds[1],
                     sizeof(m3Manifold)) == 0,
          "with its entries");
    CHECK(Restore(other, bare, bareSize) && m3World_Hash(other) == without,
          "and leaves with the next");
    m3World* empty = NewWorld(&def);
    int64_t emptySize = SnapshotBytes(empty);
    CHECK(Restore(other, full, size) && Snapshot(empty, bare, size) == emptySize &&
              Restore(other, bare, emptySize) && other->contacts.furtherCount == 0 &&
              m3World_Hash(other) == m3World_Hash(empty),
          "and with a world that has no ground");
    def.furtherCapacity = ROOM + 1;
    m3World* larger = NewWorld(&def);
    CHECK(m3World_Restore(larger, full, size) == m3_errorFormat, "another room is another world");
    m3DestroyWorld(larger);
    m3DestroyWorld(empty);
    m3DestroyWorld(other);
    m3DestroyWorld(s.world);
    free(bare);
    free(full);
}

// A destroyed shape takes its pairs' entries, the others close up, and the
// world still makes a snapshot it reads.
static void TestDestroyForgets(void)
{
    Scene s = MakeScene();
    Put(s.world, 0, 0, s_ways[0]);
    Put(s.world, 1, 0, s_ways[1]);
    Put(s.world, 2, 1, s_ways[2]);
    uint64_t second = s.world->contacts.pairKeys[1];
    int32_t crate = (int32_t)(s.world->contacts.pairKeys[0] & 0xFFFFFFFFu);
    DestroyShape(s.world, (m3ShapeId){crate + 1, s.world->shapes.shapePool.generations[crate]});
    CHECK(s.world->contacts.furtherCount == 1 && s.world->contacts.furtherKeys[0] == second,
          "the other crate's stays");
    int64_t size = SnapshotBytes(s.world);
    uint8_t* bytes = (uint8_t*)malloc((size_t)size);
    CHECK(bytes != NULL && Snapshot(s.world, bytes, size) == size && Restore(s.world, bytes, size),
          "the rest is zero");
    DestroyShape(s.world, s.ground);
    CHECK(s.world->contacts.furtherCount == 0, "none without the ground");
    free(bytes);
    m3DestroyWorld(s.world);
}

typedef enum Forgery
{
    FORGE_NOTHING,
    FORGE_THREE,
    FORGE_FOUR,
    FORGE_ORDER,
    FORGE_SAME_WAY,
    FORGE_FIRST_WAY,
    FORGE_LONG_NORMAL,
    FORGE_NO_POINT,
    FORGE_FIVE_POINTS,
    FORGE_NOT_FINITE,
    FORGE_PAST_POINTS,
    FORGE_NO_PAIR,
    FORGE_UNTOUCHED_PAIR,
    FORGE_COUNT_OVER_ROOM,
    FORGE_COUNT_BELOW_NONE,
    FORGERIES
} Forgery;

static void Forge(m3World* world, Forgery forgery)
{
    m3Contacts* contacts = &world->contacts;
    m3Manifold* put = contacts->furtherManifolds;
    Put(world, 0, 0, s_ways[0]);
    Put(world, 1, 1, s_ways[1]);
    switch (forgery)
    {
    case FORGE_THREE:
    case FORGE_FOUR:
        for (int32_t i = 0; i < (forgery == FORGE_THREE ? 3 : 4); ++i)
        {
            Put(world, i, 0, s_ways[i]);
        }
        break;
    case FORGE_ORDER:
        Put(world, 0, 1, s_ways[0]);
        Put(world, 1, 0, s_ways[1]);
        break;
    case FORGE_SAME_WAY:
        Put(world, 1, 0, s_ways[0]);
        break;
    case FORGE_FIRST_WAY:
        put[0].normal = contacts->manifolds[0].normal;
        break;
    case FORGE_LONG_NORMAL:
        put[0].normal.x = 1.1f;
        break;
    case FORGE_NO_POINT:
        put[1].pointCount = 0;
        break;
    case FORGE_FIVE_POINTS:
        put[1].pointCount = 5;
        break;
    case FORGE_NOT_FINITE:
        put[1].points[3].normalImpulse = strtof("nan", NULL);
        break;
    case FORGE_PAST_POINTS:
        put[1].pointCount = 1; // of four
        break;
    case FORGE_NO_PAIR:
        contacts->furtherKeys[1] += 1;
        break;
    case FORGE_UNTOUCHED_PAIR:
        memset(&contacts->manifolds[1], 0, sizeof(m3Manifold));
        break;
    default:
        break;
    }
}

static void TestForgedTablesRefused(void)
{
    for (int32_t f = 0; f < FORGERIES; ++f)
    {
        Scene s = MakeScene();
        Scene target = MakeScene();
        Forge(s.world, (Forgery)f);
        int64_t size = SnapshotBytes(s.world);
        uint8_t* bytes = (uint8_t*)malloc((size_t)size);
        CHECK(bytes != NULL && Snapshot(s.world, bytes, size) == size, "the bytes are written");
        int64_t table = 4 + s.world->contacts.furtherCount * ENTRY; // the last of them
        int32_t count = f == FORGE_COUNT_OVER_ROOM ? ROOM + 1 : -1;
        if (f == FORGE_COUNT_OVER_ROOM || f == FORGE_COUNT_BELOW_NONE)
        {
            memcpy(bytes + size - table, &count, sizeof(count));
        }
        uint64_t before = m3World_Hash(target.world);
        bool fits = f == FORGE_NOTHING || f == FORGE_THREE;
        m3Result result = m3World_Restore(target.world, bytes, size);
        if (result != (fits ? m3_success : m3_errorFormat))
        {
            (void)printf("forgery %d gave %d\n", f, (int)result);
        }
        CHECK(result == (fits ? m3_success : m3_errorFormat), "only a table a step can leave");
        CHECK(fits || m3World_Hash(target.world) == before, "a refusal changes nothing");
        CHECK(m3World_Restore(target.world, bytes, size - table) == m3_errorFormat,
              "nor may the table be missing");
        free(bytes);
        m3DestroyWorld(target.world);
        m3DestroyWorld(s.world);
    }
}

// The entries and the pairs share the pairs' capacity: a table with one more
// than is left there is refused, though it has room itself.
static void TestSharesPairRoom(void)
{
    for (int32_t count = 1; count <= 2; ++count)
    {
        Scene s = MakeScene();
        s.world->contacts.pairCapacity = 3;
        CHECK(m3FurtherRoom(&s.world->contacts, 2) == 1, "one place is left beside two pairs");
        s.world->contacts.pairCapacity = 64;
        CHECK(m3FurtherRoom(&s.world->contacts, 2) == ROOM, "else the table's own room");
        m3DestroyWorld(s.world);
        m3WorldDef def = SceneDef();
        def.pairCapacity = 3;
        s = MakeSceneOf(&def);
        m3World* target = NewWorld(&def);
        for (int32_t i = 0; i < count; ++i)
        {
            Put(s.world, i, i, s_ways[i]);
        }
        int64_t size = SnapshotBytes(s.world);
        uint8_t* bytes = (uint8_t*)malloc((size_t)size);
        CHECK(bytes != NULL && Snapshot(s.world, bytes, size) == size, "the bytes are written");
        CHECK(m3World_Restore(target, bytes, size) == (count == 1 ? m3_success : m3_errorFormat),
              "no more than the pairs leave room for");
        s.world->contacts.furtherCount = 0;
        free(bytes);
        m3DestroyWorld(target);
        m3DestroyWorld(s.world);
    }
}

int main(void)
{
    TestTakenWithGround();
    TestSharesPairRoom();
    TestIsState();
    TestDestroyForgets();
    TestForgedTablesRefused();
    if (s_failures == 0)
    {
        (void)printf("test_further: all checks passed\n");
    }
    return s_failures;
}
