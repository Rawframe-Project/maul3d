// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The voxel chunk gate: state in the grid, everything else
// derived. The greedy merge produces the analytically-known box
// counts, bodies rest on voxel floors at analytic heights (negative
// world positions included), the chunk rides snapshot and journal
// like every other state, unanchored voxels fragment on the first
// clearing edit, fragment events fill to their cap and count the
// rest, the chunk pool fills, refuses and recycles, and the refusals
// are loud.

#include "helpers.h"
#include "test_harness.h"
#include "voxel.h"
#include "voxel_coverage.h"
#include "world.h"
#include "world_internal.h"

#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static m3World* SmallWorld(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 16;
    def.shapeCapacity = 16;
    def.voxelCapacity = 2;
    return NewWorld(&def);
}

// One byte per voxel, x fastest (the create contract).
static void FillSlab(uint8_t* voxels, int32_t yTop)
{
    memset(voxels, 0, M3_VOXEL_COUNT);
    for (int32_t z = 0; z < M3_VOXEL_DIM; ++z)
    {
        for (int32_t y = 0; y < yTop; ++y)
        {
            for (int32_t x = 0; x < M3_VOXEL_DIM; ++x)
            {
                voxels[x + M3_VOXEL_DIM * (y + M3_VOXEL_DIM * z)] = 1;
            }
        }
    }
}

static const m3VoxelSurface* SurfaceOf(m3World* worldId, m3ShapeId shape)
{
    m3World* world = worldId;
    return &world->voxels.voxelSurface[world->shapes.shapeVoxelIndex[shape.index1 - 1]];
}

// Content equality for the pointer-based BVH: derived data
// must match by VALUE, since the struct carries heap pointers.
static int VoxBvhSame(const m3MeshBvh* a, const m3MeshBvh* b)
{
    if (a->nodeCount != b->nodeCount)
    {
        return 0;
    }
    if (a->nodeCount == 0)
    {
        return 1;
    }
    int32_t orderLen = 0;
    for (int32_t i = 0; i < a->nodeCount; ++i)
    {
        if (a->nodes[i].count > 0 && a->nodes[i].start + a->nodes[i].count > orderLen)
        {
            orderLen = a->nodes[i].start + a->nodes[i].count;
        }
    }
    return memcmp(a->nodes, b->nodes, (size_t)a->nodeCount * sizeof(m3MeshBvhNode)) == 0 &&
           memcmp(a->order, b->order, (size_t)orderLen * sizeof(uint16_t)) == 0;
}

// Surfaces embed the pointer-based BVH: compare the value
// region up to the tree, then the tree by content.
static int SurfaceSame(const m3VoxelSurface* a, const m3VoxelSurface* b)
{
    return memcmp(a, b, offsetof(m3VoxelSurface, bvh)) == 0 && VoxBvhSame(&a->bvh, &b->bvh);
}

static void TestGreedyMergeAnalytics(void)
{
    m3World* world = SmallWorld();
    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &gd);
    m3ShapeDef sd = m3DefaultShapeDef();
    static uint8_t voxels[M3_VOXEL_COUNT];

    // A full chunk merges into exactly one box.
    memset(voxels, 1, sizeof(voxels));
    m3ShapeId full = NewVoxelChunkShape(world, ground, &sd, voxels, NULL, 1.0f);
    CHECK(m3Shape_IsValid(world, full), "the full chunk creates");
    CHECK(SurfaceOf(world, full)->boxCount == 1, "a full chunk is one box");

    // A one-voxel-thick floor merges into one slab box.
    m3BodyDef gd2 = m3DefaultBodyDef();
    gd2.position = (m3Pos3){100.0, 0.0, 0.0};
    m3BodyId ground2 = NewBody(world, &gd2);
    FillSlab(voxels, 1);
    m3ShapeId slab = NewVoxelChunkShape(world, ground2, &sd, voxels, NULL, 1.0f);
    CHECK(m3Shape_IsValid(world, slab), "the slab creates");
    CHECK(SurfaceOf(world, slab)->boxCount == 1, "a flat floor is one box");
    m3DestroyWorld(world);

    // Two disjoint voxels are two boxes; payload rides along.
    m3World* w2 = SmallWorld();
    m3BodyId g3 = NewBody(w2, &gd);
    memset(voxels, 0, sizeof(voxels));
    static uint16_t payload[M3_VOXEL_COUNT];
    memset(payload, 0, sizeof(payload));
    voxels[0] = 1;
    payload[0] = 7;
    int32_t far = 15 + M3_VOXEL_DIM * (15 + M3_VOXEL_DIM * 15);
    voxels[far] = 1;
    payload[far] = 9;
    m3ShapeId two = NewVoxelChunkShape(w2, g3, &sd, voxels, payload, 0.5f);
    CHECK(m3Shape_IsValid(w2, two), "the two-voxel chunk creates");
    CHECK(SurfaceOf(w2, two)->boxCount == 2, "two isolated voxels are two boxes");
    m3World* wp = w2;
    const m3VoxelChunkData* chunk =
        &wp->voxels.voxelData[wp->shapes.shapeVoxelIndex[two.index1 - 1]];
    CHECK(chunk->payload[0] == 7 && chunk->payload[far] == 9, "payload is carried as state");
    CHECK(chunk->filledCount == 2, "the filled count is exact");
    m3DestroyWorld(w2);
}

static void TestRestingOnVoxelFloor(void)
{
    // A 3-voxel-high floor with cell 0.5: the top face sits at
    // y = 1.5 in the chunk frame. A ball of radius 0.4 rests at
    // 1.9, a unit box rests with its center at 2.0, a lying capsule
    // of radius 0.2 rests at 1.7. Analytic, all three families.
    uint64_t hashes[2];
    for (int32_t run = 0; run < 2; ++run)
    {
        m3World* world = SmallWorld();
        m3BodyDef gd = m3DefaultBodyDef();
        gd.position = (m3Pos3){-4.0, 0.0, -4.0};
        m3BodyId ground = NewBody(world, &gd);
        m3ShapeDef sd = m3DefaultShapeDef();
        static uint8_t voxels[M3_VOXEL_COUNT];
        FillSlab(voxels, 3);
        CHECK(m3Shape_IsValid(world, NewVoxelChunkShape(world, ground, &sd, voxels, NULL, 0.5f)),
              "the floor chunk creates");

        m3BodyDef bd = m3DefaultBodyDef();
        bd.type = m3_dynamicBody;
        bd.position = (m3Pos3){0.0, 2.6, 0.0};
        m3BodyId ball = NewBody(world, &bd);
        m3Sphere sphere = {{0.0f, 0.0f, 0.0f}, 0.4f};
        NewSphereShape(world, ball, &sd, &sphere);

        bd.position = (m3Pos3){-2.0, 2.8, -2.0};
        m3BodyId crate = NewBody(world, &bd);
        NewBoxShape(world, crate, &sd, (m3Vec3){0.5f, 0.5f, 0.5f});

        bd.position = (m3Pos3){2.0, 2.4, 2.0};
        m3BodyId pill = NewBody(world, &bd);
        m3Capsule capsule = {{-0.3f, 0.0f, 0.0f}, {0.3f, 0.0f, 0.0f}, 0.2f};
        NewCapsuleShape(world, pill, &sd, &capsule);

        for (int32_t i = 0; i < 240; ++i)
        {
            (void)m3World_Step(world, 1.0f / 60.0f, 4);
        }
        m3Pos3 pBall = m3Body_GetPosition(world, ball);
        m3Pos3 pCrate = m3Body_GetPosition(world, crate);
        m3Pos3 pPill = m3Body_GetPosition(world, pill);
        CHECK(pBall.y > 1.85 && pBall.y < 1.95, "the ball rests at the analytic height");
        CHECK(pCrate.y > 1.95 && pCrate.y < 2.05, "the crate rests flat at the analytic height");
        CHECK(pPill.y > 1.65 && pPill.y < 1.75, "the capsule rests at the analytic height");
        hashes[run] = m3World_Hash(world);
        m3DestroyWorld(world);
    }
    CHECK(hashes[0] == hashes[1], "voxel resting scenes are bit-deterministic twins");
}

static void TestSnapshotJournalAndDerivedRebuild(void)
{
    static uint8_t journal[262144];
    m3World* world = SmallWorld();
    CHECK(StartJournal(world, journal, (int32_t)sizeof(journal)), "the journal arms");

    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &gd);
    m3ShapeDef sd = m3DefaultShapeDef();
    static uint8_t voxels[M3_VOXEL_COUNT];
    FillSlab(voxels, 2);
    // A tower in one corner makes the surface non-trivial.
    for (int32_t y = 2; y < 10; ++y)
    {
        voxels[3 + M3_VOXEL_DIM * (y + M3_VOXEL_DIM * 3)] = 1;
    }
    m3ShapeId chunkShape = NewVoxelChunkShape(world, ground, &sd, voxels, NULL, 0.5f);
    CHECK(m3Shape_IsValid(world, chunkShape), "the tower chunk creates");

    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){1.5, 3.0, 1.5};
    m3BodyId ball = NewBody(world, &bd);
    m3Sphere sphere = {{0.0f, 0.0f, 0.0f}, 0.3f};
    NewSphereShape(world, ball, &sd, &sphere);
    for (int32_t i = 0; i < 90; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    int64_t bytes = StopJournal(world);
    CHECK(bytes > 0, "the voxel session records");

    // Journal replay re-mints the chunk and rebuilds the surface.
    m3World* replayed = SmallWorld();
    CHECK(ReplayJournal(replayed, journal, bytes), "the voxel session replays");
    CHECK(m3World_Hash(replayed) == m3World_Hash(world), "the replay is bit-identical");
    CHECK(SurfaceSame(SurfaceOf(replayed, chunkShape), SurfaceOf(world, chunkShape)),
          "the replayed surface is byte-identical");
    m3DestroyWorld(replayed);

    // Snapshot, scrub the derived surface, restore: bit-identical
    // state AND a byte-identical rebuilt surface (the derived law).
    int64_t snapBytes = SnapshotBytes(world);
    uint8_t* snap = (uint8_t*)malloc((size_t)snapBytes);
    CHECK(Snapshot(world, snap, snapBytes) == snapBytes, "the voxel snapshot writes");
    m3VoxelSurface* before = (m3VoxelSurface*)malloc(sizeof(m3VoxelSurface));
    memcpy(before, SurfaceOf(world, chunkShape), sizeof(m3VoxelSurface));
    uint64_t hashBefore = m3World_Hash(world);

    m3World* wp = world;
    // The tree's storage is the world's, kept for the slot, so the scrub
    // frees nothing.
    memset(&wp->voxels.voxelSurface[wp->shapes.shapeVoxelIndex[chunkShape.index1 - 1]], 0,
           sizeof(m3VoxelSurface));
    for (int32_t i = 0; i < 30; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(Restore(world, snap, snapBytes), "the voxel snapshot restores");
    CHECK(m3World_Hash(world) == hashBefore, "the restore is bit-identical");
    // The value region IS the surface; the embedded tree is its
    // pure function (build determinism holds elsewhere in this
    // suite), and saved copies must not chase stale pointers.
    CHECK(memcmp(SurfaceOf(world, chunkShape), before, offsetof(m3VoxelSurface, bvh)) == 0,
          "the restore re-derives a byte-identical surface");
    free(before);
    free(snap);
    m3DestroyWorld(world);
}

static void TestQueriesAgainstVoxels(void)
{
    m3World* world = SmallWorld();
    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &gd);
    m3ShapeDef sd = m3DefaultShapeDef();
    static uint8_t voxels[M3_VOXEL_COUNT];
    FillSlab(voxels, 4);
    m3ShapeId chunkShape = NewVoxelChunkShape(world, ground, &sd, voxels, NULL, 1.0f);
    CHECK(m3Shape_IsValid(world, chunkShape), "the query chunk creates");

    // A downward ray hits the top face at the analytic fraction.
    m3CastHit hit = {0};
    bool landed =
        m3World_CastRayClosest(world, (m3Pos3){8.0, 10.0, 8.0}, (m3Vec3){0.0f, -10.0f, 0.0f},
                               m3DefaultQueryFilter(), &hit);
    CHECK(landed && hit.shapeId.index1 == chunkShape.index1, "the ray hits the chunk");
    CHECK(hit.fraction > 0.599f && hit.fraction < 0.601f, "the ray fraction is analytic");
    CHECK(hit.normal.y > 0.99f, "the entry normal is the top face");

    // A ray born inside the slab misses (the ray contract).
    landed = m3World_CastRayClosest(world, (m3Pos3){8.0, 2.0, 8.0}, (m3Vec3){0.0f, -5.0f, 0.0f},
                                    m3DefaultQueryFilter(), &hit);
    CHECK(!landed, "a ray born inside reports a miss");

    // Containment: inside a filled voxel, above the slab, outside.
    CHECK(m3World_TestPoint(world, (m3Pos3){8.0, 3.5, 8.0}, m3DefaultQueryFilter()).index1 ==
              chunkShape.index1,
          "a point in a filled voxel is inside");
    CHECK(m3World_TestPoint(world, (m3Pos3){8.0, 4.5, 8.0}, m3DefaultQueryFilter()).index1 == 0,
          "a point above the slab is outside");
    CHECK(m3World_TestPoint(world, (m3Pos3){-1.0, 1.0, 8.0}, m3DefaultQueryFilter()).index1 == 0,
          "a point before the chunk origin is outside");

    // Overlaps: the sphere reach and the AABB both see the chunk.
    m3ShapeId found[4];
    int32_t n = m3World_OverlapSphere(world, (m3Pos3){8.0, 4.3, 8.0}, 0.5f, m3DefaultQueryFilter(),
                                      found, 4);
    CHECK(n == 1 && found[0].index1 == chunkShape.index1, "the sphere reach finds the chunk");
    n = m3World_OverlapSphere(world, (m3Pos3){8.0, 5.5, 8.0}, 0.5f, m3DefaultQueryFilter(), found,
                              4);
    CHECK(n == 0, "out of reach finds nothing");
    m3DestroyWorld(world);
}

static void TestVoxelRefusals(void)
{
    m3World* world = SmallWorld();
    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &gd);
    m3BodyDef dd = m3DefaultBodyDef();
    dd.type = m3_dynamicBody;
    m3BodyId mover = NewBody(world, &dd);
    m3ShapeDef sd = m3DefaultShapeDef();
    static uint8_t voxels[M3_VOXEL_COUNT];
    memset(voxels, 1, sizeof(voxels));

    CHECK(!m3Shape_IsValid(world, NewVoxelChunkShape(world, mover, &sd, voxels, NULL, 1.0f)),
          "a dynamic body refuses a chunk (3-1 is static level geometry)");
    m3ShapeDef sensor = m3DefaultShapeDef();
    sensor.isSensor = true;
    CHECK(!m3Shape_IsValid(world, NewVoxelChunkShape(world, ground, &sensor, voxels, NULL, 1.0f)),
          "a sensor chunk refuses (sensor volumes are convex)");
    CHECK(!m3Shape_IsValid(world, NewVoxelChunkShape(world, ground, &sd, voxels, NULL, 0.0f)),
          "zero cell size refuses");
    CHECK(!m3Shape_IsValid(world, NewVoxelChunkShape(world, ground, &sd, NULL, NULL, 1.0f)),
          "a null grid refuses");
    memset(voxels, 0, sizeof(voxels));
    CHECK(!m3Shape_IsValid(world, NewVoxelChunkShape(world, ground, &sd, voxels, NULL, 1.0f)),
          "an empty grid refuses");

    // Pool exhaustion: capacity 2 fills, the third refuses.
    memset(voxels, 1, sizeof(voxels));
    m3BodyDef g2 = m3DefaultBodyDef();
    g2.position = (m3Pos3){40.0, 0.0, 0.0};
    m3BodyId ground2 = NewBody(world, &g2);
    CHECK(m3Shape_IsValid(world, NewVoxelChunkShape(world, ground, &sd, voxels, NULL, 1.0f)),
          "chunk one fills");
    CHECK(m3Shape_IsValid(world, NewVoxelChunkShape(world, ground2, &sd, voxels, NULL, 1.0f)),
          "chunk two fills");
    CHECK(!m3Shape_IsValid(world, NewVoxelChunkShape(world, ground, &sd, voxels, NULL, 1.0f)),
          "the voxel pool refuses past capacity");
    (void)m3World_Step(world, 1.0f / 60.0f, 4);
    CHECK(m3World_Hash(world) != 0, "the refused world still steps");
    m3DestroyWorld(world);
}

// A snapshot is untrusted input: a chunk whose filled count disagrees
// with its occupancy bits is refused, and the target world is untouched.
static void TestSnapshotRefusesInconsistentChunk(void)
{
    m3World* world = SmallWorld();
    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &gd);
    m3ShapeDef sd = m3DefaultShapeDef();
    static uint8_t voxels[M3_VOXEL_COUNT];
    FillSlab(voxels, 2);
    m3ShapeId chunkShape = NewVoxelChunkShape(world, ground, &sd, voxels, NULL, 0.5f);
    CHECK(m3Shape_IsValid(world, chunkShape), "the slab creates");
    m3World* wp = world;
    m3VoxelChunkData* chunk =
        &wp->voxels.voxelData[wp->shapes.shapeVoxelIndex[chunkShape.index1 - 1]];
    chunk->occupancy[M3_VOXEL_COUNT / 8 - 1] ^= 1; // a bit the count does not know
    int64_t size = SnapshotBytes(world);
    void* snap = malloc((size_t)size);
    CHECK(Snapshot(world, snap, size) == size, "the damaged world still snapshots");
    chunk->occupancy[M3_VOXEL_COUNT / 8 - 1] ^= 1;

    m3World* twin = SmallWorld();
    uint64_t untouched = m3World_Hash(twin);
    CHECK(!Restore(twin, snap, size), "a chunk whose count disagrees is refused");
    CHECK(m3World_Hash(twin) == untouched, "the refused restore leaves the world untouched");
    free(snap);
    m3DestroyWorld(twin);
    m3DestroyWorld(world);
}

static void TestEditsCarveAndWake(void)
{
    // The headline: a crate sleeps on a voxel floor, the
    // floor under it is carved away, the crate wakes and falls to
    // the lower level. Analytic before and after heights.
    m3World* world = SmallWorld();
    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &gd);
    m3ShapeDef sd = m3DefaultShapeDef();
    static uint8_t voxels[M3_VOXEL_COUNT];
    FillSlab(voxels, 4); // floor top at y = 4 with cell 1
    m3ShapeId chunkShape = NewVoxelChunkShape(world, ground, &sd, voxels, NULL, 1.0f);
    CHECK(m3Shape_IsValid(world, chunkShape), "the carve floor creates");

    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){8.0, 4.6, 8.0};
    m3BodyId crate = NewBody(world, &bd);
    NewBoxShape(world, crate, &sd, (m3Vec3){0.5f, 0.5f, 0.5f});

    for (int32_t i = 0; i < 240; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    m3Pos3 p = m3Body_GetPosition(world, crate);
    CHECK(p.y > 4.45 && p.y < 4.55, "the crate rests on the intact floor");
    m3World* wp = world;
    int32_t crateSlot = crate.index1 - 1;
    CHECK(wp->bodies.awake[crateSlot] == 0, "the crate fell asleep");

    // Carve a 4x1x4 pocket in the top layer under the crate.
    int32_t lo[3] = {6, 3, 6};
    int32_t hi[3] = {9, 3, 9};
    int32_t cleared = 0;
    CHECK(m3VoxelChunkShape_ClearBox(world, chunkShape, lo, hi, &cleared) == m3_success &&
              cleared == 16,
          "the carve clears sixteen voxels");
    CHECK(wp->bodies.awake[crateSlot] == 1, "the vanishing floor wakes the sleeper");

    for (int32_t i = 0; i < 240; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    p = m3Body_GetPosition(world, crate);
    CHECK(p.y > 3.45 && p.y < 3.55, "the crate settles one voxel lower in the pocket");

    // Single-voxel edits reshape the surface analytically: refill
    // one pocket voxel and the surface gains a box.
    int32_t before = SurfaceOf(world, chunkShape)->boxCount;
    CHECK_ACCEPTS(world,
                  CHECK(m3VoxelChunkShape_SetVoxel(world, chunkShape, 6, 3, 6, 42) == m3_success,
                        "a refill lands"),
                  "a refill lands");
    CHECK(SurfaceOf(world, chunkShape)->boxCount == before + 1, "the refill adds one box");
    const m3VoxelChunkData* chunk =
        &wp->voxels.voxelData[wp->shapes.shapeVoxelIndex[chunkShape.index1 - 1]];
    CHECK(chunk->payload[6 + M3_VOXEL_DIM * (3 + M3_VOXEL_DIM * 6)] == 42,
          "the refill carries its payload");

    // A payload-only set changes state but not one derived byte.
    static m3VoxelSurface surfBefore;
    memcpy(&surfBefore, SurfaceOf(world, chunkShape), sizeof(m3VoxelSurface));
    uint64_t hashBefore = m3World_Hash(world);
    CHECK_ACCEPTS(world,
                  CHECK(m3VoxelChunkShape_SetVoxel(world, chunkShape, 6, 3, 6, 43) == m3_success,
                        "the payload update lands"),
                  "the payload update lands");
    CHECK(m3World_Hash(world) != hashBefore, "payload is state: the hash moves");
    CHECK(memcmp(&surfBefore, SurfaceOf(world, chunkShape), offsetof(m3VoxelSurface, bvh)) == 0,
          "payload is not geometry: the surface does not move");
    m3DestroyWorld(world);
}

static void TestEditRefusalsAndEmptyEnd(void)
{
    m3World* world = SmallWorld();
    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &gd);
    m3ShapeDef sd = m3DefaultShapeDef();
    static uint8_t voxels[M3_VOXEL_COUNT];
    memset(voxels, 0, sizeof(voxels));
    voxels[0] = 1;
    m3ShapeId chunkShape = NewVoxelChunkShape(world, ground, &sd, voxels, NULL, 1.0f);
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){0.5, 3.0, 0.5};
    m3BodyId ball = NewBody(world, &bd);
    m3Sphere sphere = {{0.0f, 0.0f, 0.0f}, 0.4f};
    m3ShapeId ballShape = NewSphereShape(world, ball, &sd, &sphere);

    CHECK_REFUSES(
        world,
        CHECK(m3VoxelChunkShape_SetVoxel(world, chunkShape, 16, 0, 0, 0) == m3_errorInvalid,
              "out-of-range x refuses"),
        "out-of-range x refuses");
    CHECK_REFUSES(
        world,
        CHECK(m3VoxelChunkShape_ClearVoxel(world, chunkShape, 0, -1, 0) == m3_errorInvalid,
              "negative y refuses"),
        "negative y refuses");
    CHECK_REFUSES(world,
                  CHECK(m3VoxelChunkShape_SetVoxel(world, ballShape, 0, 0, 0, 0) == m3_errorInvalid,
                        "a non-voxel shape refuses edits"),
                  "a non-voxel shape refuses edits");
    int32_t lo[3] = {2, 0, 0};
    int32_t hi[3] = {1, 0, 0};
    int32_t cleared = -1;
    CHECK_REFUSES(
        world,
        CHECK(m3VoxelChunkShape_ClearBox(world, chunkShape, lo, hi, &cleared) == m3_errorInvalid,
              "an inverted region is m3_errorInvalid"),
        "an inverted region refuses");
    CHECK(cleared == 0, "a refused box clear writes zero");
    int32_t origin[3] = {0, 0, 0};
    int32_t past[3] = {0, 0, 16};
    cleared = -1;
    CHECK_REFUSES(world,
                  CHECK(m3VoxelChunkShape_ClearBox(world, chunkShape, origin, past, &cleared) ==
                            m3_errorInvalid,
                        "a region past the chunk is m3_errorInvalid"),
                  "a region past the chunk refuses");
    CHECK(cleared == 0, "a refused box clear writes zero");
    int32_t corner[3] = {0, 0, 0};
    CHECK_REFUSES(world,
                  CHECK(m3VoxelChunkShape_ClearBox(world, chunkShape, corner, corner, NULL) ==
                            m3_errorInvalid,
                        "a NULL clearedOut is m3_errorInvalid"),
                  "a NULL clearedOut refuses");
    CHECK(m3VoxelChunkShape_ClearBox(NULL, chunkShape, corner, corner, &cleared) == m3_errorInvalid,
          "a NULL world is m3_errorInvalid");
    m3ShapeId stale = chunkShape;
    stale.generation += 1;
    CHECK_REFUSES(world,
                  CHECK(m3VoxelChunkShape_ClearVoxel(world, stale, 0, 0, 0) == m3_errorStale,
                        "a stale id refuses edits"),
                  "a stale id refuses edits");

    // Clear the last voxel: the chunk stays a valid shape that
    // collides with nothing, and the ball falls straight through
    // where the floor voxel used to be.
    CHECK_ACCEPTS(world,
                  CHECK(m3VoxelChunkShape_ClearVoxel(world, chunkShape, 0, 0, 0) == m3_success,
                        "the last voxel clears"),
                  "the last voxel clears");
    CHECK(m3Shape_IsValid(world, chunkShape), "the empty chunk stays a valid shape");
    CHECK(SurfaceOf(world, chunkShape)->boxCount == 0, "the empty surface has no boxes");
    for (int32_t i = 0; i < 90; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    m3Pos3 p = m3Body_GetPosition(world, ball);
    CHECK(p.y < -5.0, "the ball falls through the vanished floor");
    m3DestroyWorld(world);
}

// The two bytes after an event's bounds are padding, and a snapshot stores
// the event array as it is. Fracture writes each event into zeroed
// storage, so two worlds whose event arrays start painted with different
// patterns emit byte-identical events.
static void TestFragmentEventPaddingIsZeroed(void)
{
    uint8_t emitted[2][sizeof(m3FragmentEvent)];
    const uint8_t fills[2] = {0xA5, 0x5A};
    for (int32_t run = 0; run < 2; ++run)
    {
        m3World* world = SmallWorld();
        m3BodyDef gd = m3DefaultBodyDef();
        m3BodyId ground = NewBody(world, &gd);
        m3ShapeDef sd = m3DefaultShapeDef();
        static uint8_t voxels[M3_VOXEL_COUNT];
        memset(voxels, 0, sizeof(voxels));
        for (int32_t x = 2; x <= 6; ++x)
        {
            voxels[x + M3_VOXEL_DIM * M3_VOXEL_DIM * 8] = 1; // a bar on the base layer
        }
        voxels[2 + M3_VOXEL_DIM * (1 + M3_VOXEL_DIM * 8)] = 1; // a stub on top of it
        m3ShapeId chunk = NewVoxelChunkShape(world, ground, &sd, voxels, NULL, 1.0f);
        memset(world->events.fragmentEvents, fills[run],
               M3_FRAGMENT_EVENT_CAP * sizeof(m3FragmentEvent));
        CHECK_ACCEPTS(world,
                      CHECK(m3VoxelChunkShape_ClearVoxel(world, chunk, 2, 0, 8) == m3_success,
                            "the cut lands"),
                      "the cut lands");
        m3FragmentEvents events = m3World_GetFragmentEvents(world);
        CHECK(events.fragmentCount == 1, "the cut strands the stub");
        memcpy(emitted[run], &events.fragmentEvents[0], sizeof(m3FragmentEvent));
        m3DestroyWorld(world);
    }
    CHECK(memcmp(emitted[0], emitted[1], sizeof(m3FragmentEvent)) == 0,
          "an event holds the same bytes whatever its storage held");
}

static void TestFractureBridge(void)
{
    // Two pillars on the base layer carry a span at y = 8. Cutting
    // one joint leaves the span anchored through the other pillar
    // (zero events: the negative case matters). Cutting the second
    // joint strands the middle span: exactly one island, eight
    // voxels, hand-counted, removed from the grid and delivered
    // with its recipe.
    m3World* world = SmallWorld();
    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &gd);
    m3ShapeDef sd = m3DefaultShapeDef();
    static uint8_t voxels[M3_VOXEL_COUNT];
    memset(voxels, 0, sizeof(voxels));
    for (int32_t y = 0; y <= 8; ++y)
    {
        voxels[2 + M3_VOXEL_DIM * (y + M3_VOXEL_DIM * 8)] = 1;  // pillar at x = 2
        voxels[13 + M3_VOXEL_DIM * (y + M3_VOXEL_DIM * 8)] = 1; // pillar at x = 13
    }
    for (int32_t x = 3; x <= 12; ++x)
    {
        voxels[x + M3_VOXEL_DIM * (8 + M3_VOXEL_DIM * 8)] = 1; // the span
    }
    m3ShapeId bridge = NewVoxelChunkShape(world, ground, &sd, voxels, NULL, 1.0f);
    CHECK(m3Shape_IsValid(world, bridge), "the bridge creates");
    m3World* wp = world;
    const m3VoxelChunkData* chunk =
        &wp->voxels.voxelData[wp->shapes.shapeVoxelIndex[bridge.index1 - 1]];
    CHECK(chunk->filledCount == 28, "the bridge is twenty-eight voxels");

    // Cut the left joint: still anchored through the right pillar.
    int32_t count = 0;
    CHECK_ACCEPTS(world,
                  CHECK(m3VoxelChunkShape_ClearVoxel(world, bridge, 3, 8, 8) == m3_success,
                        "the left cut lands"),
                  "the left cut lands");
    count = m3World_GetFragmentEvents(world).fragmentCount;
    CHECK(count == 0, "a span anchored through one pillar drops nothing");

    // Snapshot here: the rollback must re-derive the same fracture.
    int64_t snapBytes = SnapshotBytes(world);
    uint8_t* snap = (uint8_t*)malloc((size_t)snapBytes);
    CHECK(Snapshot(world, snap, snapBytes) == snapBytes, "the pre-cut snapshot writes");

    uint64_t hashes[2];
    for (int32_t run = 0; run < 2; ++run)
    {
        // Cut the right joint: the middle span (x = 4..11) hangs.
        CHECK_ACCEPTS(world,
                      CHECK(m3VoxelChunkShape_ClearVoxel(world, bridge, 12, 8, 8) == m3_success,
                            "the right cut lands"),
                      "the right cut lands");
        const m3FragmentEvent* events = m3World_GetFragmentEvents(world).fragmentEvents;
        count = m3World_GetFragmentEvents(world).fragmentCount;
        CHECK(count == 1, "the stranded span is exactly one island");
        CHECK(events[0].voxelCount == 8, "the island is the hand-counted eight voxels");
        CHECK(events[0].chunkShapeId.index1 == bridge.index1, "the event names its chunk");
        CHECK(events[0].lowerBound[0] == 4 && events[0].upperBound[0] == 11 &&
                  events[0].lowerBound[1] == 8 && events[0].upperBound[1] == 8,
              "the island bounds are analytic");
        CHECK(events[0].mass > 7.99f && events[0].mass < 8.01f, "unit cells weigh eight");
        CHECK(events[0].localCenter.x > 7.99f && events[0].localCenter.x < 8.01f &&
                  events[0].localCenter.y > 8.49f && events[0].localCenter.y < 8.51f,
              "the island center of mass is analytic");
        CHECK(events[0].recipeStart >= 0 && events[0].recipeCount == 8, "the recipe fits");
        const uint16_t* recipe = m3World_GetFragmentEvents(world).recipe;
        bool exact = true;
        for (int32_t k = 0; k < 8; ++k)
        {
            uint16_t v = recipe[events[0].recipeStart + k];
            int32_t x = v % M3_VOXEL_DIM;
            int32_t y = (v / M3_VOXEL_DIM) % M3_VOXEL_DIM;
            int32_t z = v / (M3_VOXEL_DIM * M3_VOXEL_DIM);
            if (x != 4 + k || y != 8 || z != 8)
            {
                exact = false;
            }
        }
        CHECK(exact, "the recipe decodes to exactly the stranded voxels in canonical order");
        CHECK(chunk->filledCount == 18, "the island left the grid with the cut");
        CHECK(m3World_GetFragmentEvents(world).fragmentsDropped == 0, "nothing was dropped");

        // The pillars remain and still collide: a ray finds one.
        m3CastHit hit = {0};
        bool found =
            m3World_CastRayClosest(world, (m3Pos3){2.5, 20.0, 8.5}, (m3Vec3){0.0f, -15.0f, 0.0f},
                                   m3DefaultQueryFilter(), &hit);
        CHECK(found, "the surviving pillar still answers rays");

        hashes[run] = m3World_Hash(world);
        if (run == 0)
        {
            // A step clears the transient streams.
            (void)m3World_Step(world, 1.0f / 60.0f, 4);
            count = m3World_GetFragmentEvents(world).fragmentCount;
            CHECK(count == 0, "the next step clears fragment events");
            // Roll back to before the second cut and do it again.
            CHECK(Restore(world, snap, snapBytes), "the fracture rollback lands");
            count = m3World_GetFragmentEvents(world).fragmentCount;
            CHECK(count == 0, "restore clears fragment events");
            CHECK(chunk->filledCount == 27, "the rollback restores the pre-cut grid");
        }
    }
    CHECK(hashes[0] == hashes[1], "cut, roll back, recut: the fracture is bit-identical");
    free(snap);
    m3DestroyWorld(world);
}

static void TestFractureTwoIslands(void)
{
    // A column with two arms joined through one connector voxel:
    // clearing the connector strands BOTH arms in one edit. Two
    // events, canonical order (the lower linear seed first).
    m3World* world = SmallWorld();
    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &gd);
    m3ShapeDef sd = m3DefaultShapeDef();
    static uint8_t voxels[M3_VOXEL_COUNT];
    memset(voxels, 0, sizeof(voxels));
    for (int32_t y = 0; y <= 5; ++y)
    {
        voxels[8 + M3_VOXEL_DIM * (y + M3_VOXEL_DIM * 8)] = 1; // the column
    }
    voxels[6 + M3_VOXEL_DIM * (5 + M3_VOXEL_DIM * 8)] = 1; // arm A: x 6..7
    voxels[7 + M3_VOXEL_DIM * (5 + M3_VOXEL_DIM * 8)] = 1;
    voxels[9 + M3_VOXEL_DIM * (5 + M3_VOXEL_DIM * 8)] = 1; // arm B: x 9..10
    voxels[10 + M3_VOXEL_DIM * (5 + M3_VOXEL_DIM * 8)] = 1;
    m3ShapeId tee = NewVoxelChunkShape(world, ground, &sd, voxels, NULL, 1.0f);
    CHECK(m3Shape_IsValid(world, tee), "the tee creates");

    CHECK_ACCEPTS(world,
                  CHECK(m3VoxelChunkShape_ClearVoxel(world, tee, 8, 5, 8) == m3_success,
                        "the connector clears"),
                  "the connector clears");
    const m3FragmentEvent* events = m3World_GetFragmentEvents(world).fragmentEvents;
    int32_t count = m3World_GetFragmentEvents(world).fragmentCount;
    CHECK(count == 2, "both arms strand in one edit");
    CHECK(events[0].voxelCount == 2 && events[1].voxelCount == 2, "each arm is two voxels");
    CHECK(events[0].lowerBound[0] == 6 && events[1].lowerBound[0] == 9,
          "events arrive in canonical seed order: the lower island first");
    m3DestroyWorld(world);
}

static void TestSeamWeldingCoverage(void)
{
    // White-box: welded borders read as covered, unwelded borders
    // as exposed, and destroying the neighbor un-welds.
    m3World* world = SmallWorld();
    m3ShapeDef sd = m3DefaultShapeDef();
    static uint8_t voxels[M3_VOXEL_COUNT];
    FillSlab(voxels, 4);

    m3BodyDef gd = m3DefaultBodyDef();
    gd.position = (m3Pos3){0.0, 0.0, 0.0};
    m3BodyId groundA = NewBody(world, &gd);
    m3ShapeId chunkA = NewVoxelChunkShape(world, groundA, &sd, voxels, NULL, 1.0f);
    gd.position = (m3Pos3){16.0, 0.0, 0.0}; // exactly one extent: welds
    m3BodyId groundB = NewBody(world, &gd);
    m3ShapeId chunkB = NewVoxelChunkShape(world, groundB, &sd, voxels, NULL, 1.0f);

    const m3VoxelSurface* surfA = SurfaceOf(world, chunkA);
    CHECK(surfA->boxCount == 1, "the slab is one box");
    CHECK(surfA->boxCover[0][1] == M3_VOXEL_DIM, "the welded +x border goes on a chunk far");
    CHECK(surfA->boxCover[0][0] == 0, "the open -x border reads exposed");
    CHECK(surfA->boxCover[0][3] == 0, "the top face reads exposed");
    CHECK(surfA->boxCover[0][2] == 0, "the world-facing bottom reads exposed");

    // Destroying the neighbor un-welds the border.
    DestroyBody(world, groundB);
    CHECK(!m3Shape_IsValid(world, chunkB), "the neighbor chunk went with its body");
    CHECK(SurfaceOf(world, chunkA)->boxCover[0][1] == 0,
          "the border is exposed again after the neighbor vanishes");
    m3DestroyWorld(world);
}

// An edit wakes what touches the cells, and not what lies 5 cm beside them:
// the tree's box for a crate stands out by 5 cm, and further ahead of it.
static void TestAnEditWakesWhatItTouches(void)
{
    m3World* world = SmallWorld();
    m3BodyDef gd = m3DefaultBodyDef();
    m3ShapeDef sd = m3DefaultShapeDef();
    static uint8_t voxels[M3_VOXEL_COUNT];
    FillSlab(voxels, 4);
    m3ShapeId chunk = NewVoxelChunkShape(world, NewBody(world, &gd), &sd, voxels, NULL, 1.0f);
    m3BodyId crates[2];
    for (int32_t i = 0; i < 2; ++i)
    {
        m3BodyDef bd = m3DefaultBodyDef();
        bd.type = m3_dynamicBody;
        bd.position = (m3Pos3){i == 0 ? 6.5 : 7.55, 4.5, 8.5}; // the cell at 6 ends at 7
        crates[i] = NewBody(world, &bd);
        NewBoxShape(world, crates[i], &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
    }
    for (int32_t i = 0; i < 240; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(!m3Body_IsAwake(world, crates[0]) && !m3Body_IsAwake(world, crates[1]), "both sleep");
    CHECK(m3VoxelChunkShape_SetVoxel(world, chunk, 6, 3, 8, 0) == m3_success, "a cell goes");
    CHECK(m3Body_IsAwake(world, crates[0]), "the crate on it wakes");
    CHECK(!m3Body_IsAwake(world, crates[1]), "the one 5 cm beside it sleeps on");
    m3DestroyWorld(world);
}

// A chunk's offset on its body counts wherever the chunk is placed: in
// what an edit wakes, where a fragment is reported and what it welds to.
static void TestOffsetChunkWakesAndFragments(void)
{
    m3World* world = SmallWorld();
    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &gd);
    m3ShapeDef sd = m3DefaultShapeDef();
    static uint8_t voxels[M3_VOXEL_COUNT];
    FillSlab(voxels, 4);
    voxels[2 + M3_VOXEL_DIM * (8 + M3_VOXEL_DIM * 2)] = 1; // falls out at the first edit
    sd.localPosition = (m3Vec3){40.0f, 3.0f, -20.0f};
    sd.localRotation = (m3Quat){0.0f, 0.70710678f, 0.0f, 0.70710678f}; // x to -z, z to x
    m3ShapeId chunk = NewVoxelChunkShape(world, ground, &sd, voxels, NULL, 1.0f);
    sd = m3DefaultShapeDef();
    NewBoxShape(world, ground, &sd, (m3Vec3){16.0f, 0.5f, 16.0f});

    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){48.0, 7.6, -28.0}; // over the chunk's middle
    m3BodyId onChunk = NewBody(world, &bd);
    NewBoxShape(world, onChunk, &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
    bd.position = (m3Pos3){8.0, 1.1, 8.0}; // where the chunk would be without its offset
    m3BodyId elsewhere = NewBody(world, &bd);
    NewBoxShape(world, elsewhere, &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
    for (int32_t i = 0; i < 240; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(!m3Body_IsAwake(world, onChunk) && !m3Body_IsAwake(world, elsewhere), "both boxes sleep");

    int32_t lo[3] = {6, 0, 6};
    int32_t hi[3] = {9, 3, 9};
    int32_t cleared = 0;
    CHECK(m3VoxelChunkShape_ClearBox(world, chunk, lo, hi, &cleared) == m3_success && cleared == 64,
          "a shaft opens under the box on the chunk");
    CHECK(m3Body_IsAwake(world, onChunk), "the edit wakes the box over the cleared cells");
    CHECK(!m3Body_IsAwake(world, elsewhere), "and none where the body alone would put them");
    m3FragmentEvents events = m3World_GetFragmentEvents(world);
    CHECK(events.fragmentCount == 1, "the loose cell is a fragment");
    // Cell (2, 8, 2) has its center at (2.5, 8.5, 2.5): turned, (2.5, 8.5, -2.5).
    m3Pos3 c = events.fragmentEvents[0].worldCenter;
    CHECK(fabs(c.x - 42.5) < 1.0e-4 && fabs(c.y - 11.5) < 1.0e-4 && fabs(c.z + 22.5) < 1.0e-4,
          "reported where the cell stood in the world");
    for (int32_t i = 0; i < 60; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(m3Body_GetPosition(world, onChunk).y < 5.0, "the box falls into the shaft");
    m3DestroyWorld(world);
}

static bool WeldedTowardX(m3World* world, m3ShapeId chunk)
{
    return SurfaceOf(world, chunk)->boxCover[0][1] != 0;
}

static void TestWeldsFollowTheChunks(void)
{
    static uint8_t voxels[M3_VOXEL_COUNT];
    FillSlab(voxels, 4);
    m3BodyDef gd = m3DefaultBodyDef();
    m3ShapeDef sd = m3DefaultShapeDef();

    m3World* world = SmallWorld();
    m3BodyId level = NewBody(world, &gd);
    m3ShapeId a = NewVoxelChunkShape(world, level, &sd, voxels, NULL, 1.0f);
    sd.localPosition = (m3Vec3){16.0f, 0.0f, 0.0f};
    NewVoxelChunkShape(world, level, &sd, voxels, NULL, 1.0f);
    CHECK(WeldedTowardX(world, a), "chunks side by side on one body weld");
    // Wherever the body stands: at 0.9 the second chunk's place, 16.9, is a
    // rounding short of one width from the first.
    static const double kPlaces[4] = {0.9, -1234.7, 1.0e6 + 0.3, 0.0};
    for (int32_t i = 0; i < 4; ++i)
    {
        m3Body_SetTransform(world, level, (m3Pos3){kPlaces[i], 0.1, 0.0}, m3MakeIdentityQuat());
        CHECK(WeldedTowardX(world, a), "and keep the weld when the body moves");
        m3Body_SetTransform(world, level, (m3Pos3){kPlaces[i], 0.1, 0.0},
                            (m3Quat){0.0f, 0.70710678f, 0.0f, 0.70710678f});
        CHECK(!WeldedTowardX(world, a), "a turned body's chunks do not weld");
        m3Body_SetTransform(world, level, (m3Pos3){kPlaces[i], 0.1, 0.0}, m3MakeIdentityQuat());
        CHECK(WeldedTowardX(world, a), "and do again when it turns back");
    }
    m3BodyDef away = m3DefaultBodyDef();
    away.position = (m3Pos3){0.9, 50.0, 0.0};
    m3BodyId other = NewBody(world, &away);
    DestroyBody(world, level);
    sd.localPosition = (m3Vec3){0.0f, 0.0f, 0.0f};
    a = NewVoxelChunkShape(world, other, &sd, voxels, NULL, 1.0f);
    sd.localPosition = (m3Vec3){16.0f, 0.0f, 0.0f};
    NewVoxelChunkShape(world, other, &sd, voxels, NULL, 1.0f);
    CHECK(WeldedTowardX(world, a), "chunks made on a body away from the origin weld");
    m3DestroyWorld(world);

    world = SmallWorld();
    sd.localPosition = (m3Vec3){0.0f, 0.0f, 0.0f};
    a = NewVoxelChunkShape(world, NewBody(world, &gd), &sd, voxels, NULL, 1.0f);
    gd.position = (m3Pos3){16.0, 0.0, 0.0};
    sd.localPosition = (m3Vec3){0.0f, 0.0f, 5.0f};
    m3BodyId next = NewBody(world, &gd);
    NewVoxelChunkShape(world, next, &sd, voxels, NULL, 1.0f);
    CHECK(!WeldedTowardX(world, a), "chunks their offsets hold apart do not");

    // Moving the neighbor welds and parts them, as a restore finds them.
    for (int32_t step = 0; step < 2; ++step)
    {
        m3Body_SetTransform(world, next, (m3Pos3){16.0, 0.0, step == 0 ? -5.0 : 40.0},
                            m3MakeIdentityQuat());
        CHECK(WeldedTowardX(world, a) == (step == 0), "a weld follows a moved chunk");
        int64_t size = SnapshotBytes(world);
        uint8_t* snap = (uint8_t*)malloc((size_t)size);
        CHECK(snap != NULL && Snapshot(world, snap, size) == size, "a snapshot is taken");
        m3World* again = SmallWorld();
        CHECK(Restore(again, snap, size), "and restores");
        CHECK(WeldedTowardX(again, a) == WeldedTowardX(world, a), "to the same welds");
        free(snap);
        m3DestroyWorld(again);
    }
    m3DestroyWorld(world);
}

static uint32_t Roll(uint32_t* state, uint32_t below)
{
    *state = *state * 1664525u + 1013904223u;
    return (*state >> 8) % below;
}

// The links and the coverage follow each create, destroy, move and edit by
// looking at the chunks around it only. They must be what a rebuild of the
// whole world gives, as a restore builds them, also where several chunks
// stand in one place.
static void TestRelinkGivesAFullRebuild(void)
{
    enum
    {
        CHUNKS = 20,
        ROUNDS = 3000
    };
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = CHUNKS;
    def.shapeCapacity = 2 * CHUNKS;
    def.voxelCapacity = 2 * CHUNKS;
    m3World* world = NewWorld(&def);
    static uint8_t voxels[M3_VOXEL_COUNT];
    FillSlab(voxels, 4);
    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId bodies[CHUNKS];
    m3ShapeId chunks[2 * CHUNKS];
    for (int32_t i = 0; i < CHUNKS; ++i)
    {
        bodies[i] = NewBody(world, &gd);
        chunks[2 * i] = m3_nullShapeId;
        chunks[2 * i + 1] = m3_nullShapeId;
    }
    static int32_t links[2 * CHUNKS * 6];
    static int32_t twins[2 * CHUNKS];
    int32_t shared = 0;
    static uint8_t covered[2 * CHUNKS][M3_MAX_VOXEL_SURFACE_BOXES][6];
    uint32_t state = 7;
    int32_t welds = 0;
    int32_t wrong = 0;
    for (int32_t round = 0; round < ROUNDS; ++round)
    {
        int32_t i = (int32_t)Roll(&state, 2 * CHUNKS);
        uint32_t act = Roll(&state, 8);
        if (!m3Shape_IsValid(world, chunks[i]))
        {
            m3ShapeDef sd = m3DefaultShapeDef();
            sd.localPosition = (m3Vec3){16.0f * (float)Roll(&state, 2), 0.0f, 0.0f};
            chunks[i] = NewVoxelChunkShape(world, bodies[i / 2], &sd, voxels, NULL, 1.0f);
        }
        else if (act == 0)
        {
            CHECK(m3DestroyShape(world, chunks[i]) == m3_success, "a chunk goes");
        }
        else if (act < 5)
        {
            m3Pos3 p = {0.9 + 16.0 * (double)Roll(&state, 3), 16.0 * (double)Roll(&state, 2),
                        16.0 * (double)Roll(&state, 2)};
            m3Body_SetTransform(world, bodies[i / 2], p,
                                Roll(&state, 6) == 0
                                    ? (m3Quat){0.0f, 0.70710678f, 0.0f, 0.70710678f}
                                    : m3MakeIdentityQuat());
        }
        else
        {
            int32_t x = Roll(&state, 2) == 0 ? 0 : M3_VOXEL_DIM - 1;
            int32_t y = (int32_t)Roll(&state, 4);
            int32_t z = (int32_t)Roll(&state, M3_VOXEL_DIM);
            CHECK((act < 7
                       ? m3VoxelChunkShape_ClearVoxel(world, chunks[i], x, y, z)
                       : m3VoxelChunkShape_SetVoxel(world, chunks[i], x, y, z, 1)) == m3_success,
                  "an edit lands");
        }
        memcpy(links, world->voxels.voxelNeighbors, sizeof(links));
        memcpy(twins, world->voxels.voxelTwin, sizeof(twins));
        for (int32_t v = 0; v < 2 * CHUNKS; ++v)
        {
            memcpy(covered[v], world->voxels.voxelSurface[v].boxCover, sizeof(covered[v]));
        }
        m3VoxelCoverageRefreshAll(world);
        bool same = memcmp(links, world->voxels.voxelNeighbors, sizeof(links)) == 0 &&
                    memcmp(twins, world->voxels.voxelTwin, sizeof(twins)) == 0;
        for (int32_t v = 0; v < 2 * CHUNKS; ++v)
        {
            const m3VoxelSurface* s = &world->voxels.voxelSurface[v];
            same = same && (world->voxels.voxelPool.alive[v] == 0 ||
                            memcmp(covered[v], s->boxCover, (size_t)s->boxCount * 6) == 0);
            welds += links[6 * v + 1] >= 0 ? 1 : 0;
            shared += twins[v] >= 0 ? 1 : 0;
        }
        wrong += same ? 0 : 1;
    }
    CHECK(welds > ROUNDS, "the chunks weld often");
    CHECK(shared > ROUNDS, "and often share a place");
    CHECK(wrong == 0, "what changes around one chunk is what a full rebuild gives");
    m3DestroyWorld(world);
}

static void TestEscapeStopsAtWeldedBorder(void)
{
    // A point in the corner cell of chunk A, whose -x neighbor is a
    // welded solid chunk. The escape search must not step across the
    // border (it once indexed its visited set at -1 there) and finds
    // the open bottom face instead.
    m3World* world = SmallWorld();
    m3ShapeDef sd = m3DefaultShapeDef();
    static uint8_t voxels[M3_VOXEL_COUNT];
    FillSlab(voxels, 4);
    m3BodyDef gd = m3DefaultBodyDef();
    gd.position = (m3Pos3){0.0, 0.0, 0.0};
    NewVoxelChunkShape(world, NewBody(world, &gd), &sd, voxels, NULL, 1.0f);
    gd.position = (m3Pos3){16.0, 0.0, 0.0};
    m3ShapeId chunkA = NewVoxelChunkShape(world, NewBody(world, &gd), &sd, voxels, NULL, 1.0f);

    m3World* w = world;
    int32_t slot = w->shapes.shapeVoxelIndex[chunkA.index1 - 1];
    m3Vec3 normal = {0.0f, 0.0f, 0.0f};
    float way = 0.0f;
    bool found = m3VoxelEscape(w, slot, -1, (m3Vec3){0.5f, 0.5f, 0.5f}, &normal, &way);
    CHECK(found, "the corner cell has an exit");
    CHECK(normal.x == 0.0f && normal.y == -1.0f && normal.z == 0.0f,
          "through the open bottom, not across the welded border");
    CHECK(way == 0.5f, "half a cell below the point");
    found = m3VoxelEscape(w, slot, -1, (m3Vec3){15.25f, 1.5f, 8.0f}, &normal, &way);
    CHECK(found && normal.x == 1.0f && way == 0.75f, "the way is counted from the point");
    m3DestroyWorld(world);
}

// A static chunk with cells of 25 cm whose corner is at the origin.
static void AddFineChunk(m3World* world, const uint8_t* voxels)
{
    m3BodyDef bd = m3DefaultBodyDef();
    m3ShapeDef sd = m3DefaultShapeDef();
    NewVoxelChunkShape(world, NewBody(world, &bd), &sd, voxels, NULL, 0.25f);
}

// A ball, a crate or a lying capsule (kind 0 to 2) of a radius.
static m3BodyId AddSmall(m3World* world, int32_t kind, float radius, m3Pos3 at, float friction)
{
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = at;
    m3BodyId body = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.friction = friction;
    m3Sphere ball = {{0.0f, 0.0f, 0.0f}, radius};
    m3Capsule capsule = {{0.0f, 0.0f, -radius}, {0.0f, 0.0f, radius}, radius};
    if (kind == 0)
    {
        NewSphereShape(world, body, &sd, &ball);
    }
    else if (kind == 1)
    {
        NewBoxShape(world, body, &sd, (m3Vec3){radius, radius, radius});
    }
    else
    {
        NewCapsuleShape(world, body, &sd, &capsule);
    }
    return body;
}

// A floor over cavities is as good as a whole one: what is put on it lies
// where it is, and what slides goes on. The boxes below its top layer reach
// no further up than the solid above them.
static void TestFloorOverCavities(void)
{
    static uint8_t voxels[M3_VOXEL_COUNT];
    for (int32_t i = 0; i < 12; ++i)
    {
        bool slides = i >= 6;
        FillSlab(voxels, 4);
        for (int32_t v = 0; v < M3_VOXEL_COUNT; ++v)
        {
            int32_t x = v % M3_VOXEL_DIM;
            int32_t y = v / M3_VOXEL_DIM % M3_VOXEL_DIM;
            int32_t z = v / (M3_VOXEL_DIM * M3_VOXEL_DIM);
            bool column = i / 3 % 2 == 0 ? (x + z) % 2 == 0 : (x + 2 * z) % 5 == 0;
            voxels[v] = y < 3 && column ? 0 : voxels[v];
        }
        m3World* world = SmallWorld();
        AddFineChunk(world, voxels);
        m3Pos3 at = {slides ? 0.6 : 2.03, 1.3, 1.96};
        m3BodyId body = AddSmall(world, i % 3, 0.3f, at, slides ? 0.0f : 0.6f);
        if (slides)
        {
            m3Body_SetLinearVelocity(world, body, (m3Vec3){2.0f, 0.0f, 0.0f});
        }
        for (int32_t k = 0; k < (slides ? 75 : 180); ++k)
        {
            (void)m3World_Step(world, 1.0f / 60.0f, 4);
        }
        m3Pos3 p = m3Body_GetPosition(world, body);
        CHECK(fabs(p.y - at.y) < 0.005, "a floor over cavities holds at its top");
        CHECK(fabs(p.x - at.x - (slides ? 2.5 : 0.0)) < 0.02 && fabs(p.z - at.z) < 0.01,
              "and pushes nothing aside or back");
        m3DestroyWorld(world);
    }
}

// Past a floor's end there is nothing to stand on, also where a wall goes
// down there: a floor of two layers ends at one that goes a layer deeper.
static void TestFloorEndsAtADeeperWall(void)
{
    static uint8_t voxels[M3_VOXEL_COUNT];
    memset(voxels, 0, sizeof(voxels));
    for (int32_t v = 0; v < M3_VOXEL_COUNT; ++v)
    {
        int32_t x = v % M3_VOXEL_DIM;
        int32_t y = v / M3_VOXEL_DIM % M3_VOXEL_DIM;
        voxels[v] = (y >= 6 && y < 8 && x < 7) || (y >= 2 && y < 8 && x == 7) ? 1 : 0;
    }
    for (int32_t i = 0; i < 4; ++i)
    {
        m3World* world = SmallWorld();
        AddFineChunk(world, voxels);
        m3Pos3 at = {i < 2 ? 1.9 : 2.2, 2.3, 2.0}; // the wall ends at 2
        m3BodyId body = AddSmall(world, i % 2, 0.3f, at, 0.6f);
        for (int32_t k = 0; k < 120; ++k)
        {
            (void)m3World_Step(world, 1.0f / 60.0f, 4);
        }
        double y = m3Body_GetPosition(world, body).y;
        CHECK(i < 2 ? fabs(y - at.y) < 0.005 : y < 1.0, "a body stands on the wall, not beside it");
        m3DestroyWorld(world);
    }
}

// A chunk with cells of 25 cm on a body of its own, a number of chunks from
// the origin.
static void AddChunkAt(m3World* world, const int32_t at[3], const uint8_t* voxels)
{
    m3BodyDef bd = m3DefaultBodyDef();
    bd.position = (m3Pos3){4.0 * at[0], 4.0 * at[1], 4.0 * at[2]};
    m3ShapeDef sd = m3DefaultShapeDef();
    NewVoxelChunkShape(world, NewBody(world, &bd), &sd, voxels, NULL, 0.25f);
}

// A wall two cells thick with one cell in each of two chunks, and a body
// whose middle is where they meet: the nearest way out is the opposite one
// for each. One of them has the body, and it gets out.
static void TestMiddleBetweenTwoChunks(void)
{
    static uint8_t wall[2][M3_VOXEL_COUNT];
    for (int32_t i = 0; i < 9; ++i)
    {
        int32_t axis = i % 3;
        for (int32_t v = 0; v < M3_VOXEL_COUNT; ++v)
        {
            const int32_t c[3] = {v % M3_VOXEL_DIM, v / M3_VOXEL_DIM % M3_VOXEL_DIM,
                                  v / (M3_VOXEL_DIM * M3_VOXEL_DIM)};
            wall[0][v] = c[axis] == M3_VOXEL_DIM - 1 ? 1 : 0;
            wall[1][v] = c[axis] == 0 ? 1 : 0;
        }
        m3World* world = SmallWorld();
        m3World_SetGravity(world, (m3Vec3){0.0f, 0.0f, 0.0f});
        const int32_t low[3] = {0, 0, 0};
        const int32_t high[3] = {axis == 0, axis == 1, axis == 2};
        AddChunkAt(world, low, wall[0]);
        AddChunkAt(world, high, wall[1]);
        double p[3] = {2.1, 2.1, 2.1};
        p[axis] = 4.0;
        m3BodyId body = AddSmall(world, i / 3, 0.2f, (m3Pos3){p[0], p[1], p[2]}, 0.0f);
        for (int32_t k = 0; k < 180; ++k)
        {
            (void)m3World_Step(world, 1.0f / 60.0f, 4);
        }
        m3Pos3 at = m3Body_GetPosition(world, body);
        const double now[3] = {at.x, at.y, at.z};
        CHECK(fabs(now[axis] - 4.0) > 0.44, "a body between two chunks leaves the wall");
        m3DestroyWorld(world);
    }
}

// A sensor that goes from one whole chunk into the next touches each as long
// as it reaches into it, also with its middle in the other.
static void TestSensorCrossesABorder(void)
{
    static uint8_t voxels[M3_VOXEL_COUNT];
    memset(voxels, 1, sizeof(voxels));
    m3World* world = SmallWorld();
    m3World_SetGravity(world, (m3Vec3){0.0f, 0.0f, 0.0f});
    const int32_t low[3] = {0, 0, 0};
    const int32_t high[3] = {1, 0, 0};
    AddChunkAt(world, low, voxels);
    AddChunkAt(world, high, voxels);
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){3.0, 2.0, 2.0};
    bd.linearVelocity = (m3Vec3){1.0f, 0.0f, 0.0f};
    m3BodyId body = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.isSensor = true;
    m3Sphere ball = {{0.0f, 0.0f, 0.0f}, 0.5f};
    NewSphereShape(world, body, &sd, &ball);
    int32_t begins = 0;
    int32_t ends = 0;
    for (int32_t k = 0; k < 120; ++k)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
        begins += m3World_GetSensorEvents(world).beginCount;
        ends += m3World_GetSensorEvents(world).endCount;
        double x = m3Body_GetPosition(world, body).x;
        CHECK(x > 3.45 || begins == 1, "it touches the chunk it is in");
        CHECK(x < 3.55 || begins == 2, "and the next one from its edge on");
        CHECK(x > 4.45 || ends == 0, "it leaves none while it reaches into it");
        CHECK(x < 4.6 || ends == 1, "and then the first alone");
    }
    m3DestroyWorld(world);
}

// A floor of one layer goes on in the next chunk with four. The side of the
// thick part is open below the thin one, but at the top there is no edge:
// what comes over the border fast stays down, wherever its steps end.
static void TestThinFloorMeetsAThickOne(void)
{
    static uint8_t thin[M3_VOXEL_COUNT];
    static uint8_t thick[M3_VOXEL_COUNT];
    FillSlab(thick, 4);
    for (int32_t v = 0; v < M3_VOXEL_COUNT; ++v)
    {
        thin[v] = v / M3_VOXEL_DIM % M3_VOXEL_DIM == 3 ? 1 : 0;
    }
    for (int32_t i = 0; i < 48; ++i)
    {
        m3World* world = SmallWorld();
        const int32_t low[3] = {0, 0, 0};
        const int32_t high[3] = {1, 0, 0};
        AddChunkAt(world, low, thin);
        AddChunkAt(world, high, thick);
        float radius = i / 3 % 2 == 0 ? 0.12f : 0.18f;
        m3Pos3 at = {3.0 + 0.02 * (i / 6), 1.0 + (double)radius, 2.1};
        m3BodyId body = AddSmall(world, i % 3, radius, at, 0.0f);
        m3Body_SetLinearVelocity(world, body, (m3Vec3){10.0f, 0.0f, 0.0f});
        double top = at.y;
        for (int32_t k = 0; k < 20; ++k)
        {
            (void)m3World_Step(world, 1.0f / 60.0f, 4);
            top = fmax(top, m3Body_GetPosition(world, body).y);
        }
        CHECK(top - at.y < 0.001, "nothing is thrown up where a floor gets thicker");
        CHECK(m3Body_GetLinearVelocity(world, body).x > 9.99f, "and nothing is slowed down");
        m3DestroyWorld(world);
    }
}

// The same with cells of 10 cm and balls of up to 10 cells: the lowest place
// of such a ball is many cells before the border when it touches the edge.
static void TestLargeBallsOverSmallCells(void)
{
    static uint8_t thin[M3_VOXEL_COUNT];
    static uint8_t thick[M3_VOXEL_COUNT];
    FillSlab(thick, 4);
    for (int32_t v = 0; v < M3_VOXEL_COUNT; ++v)
    {
        thin[v] = v / M3_VOXEL_DIM % M3_VOXEL_DIM == 3 ? 1 : 0;
    }
    const float cell = 0.1f;
    const double wide = (double)(16.0f * cell);
    for (int32_t i = 0; i < 30; ++i)
    {
        m3WorldDef def = m3DefaultWorldDef();
        def.voxelCapacity = 4;
        m3World* world = NewWorld(&def);
        for (int32_t k = 0; k < 4; ++k)
        {
            m3BodyDef bd = m3DefaultBodyDef();
            bd.position = (m3Pos3){wide * k, 0.0, 0.0};
            m3ShapeDef sd = m3DefaultShapeDef();
            m3ShapeId chunk = NewVoxelChunkShape(world, NewBody(world, &bd), &sd,
                                                 k < 2 ? thin : thick, NULL, cell);
            CHECK(chunk.index1 != 0, "the floor has all its chunks");
        }
        static const float radii[3] = {0.25f, 0.5f, 1.0f};
        float radius = radii[i % 3];
        const int32_t place = i / 3;
        m3Pos3 at = {1.5 + 0.017 * place, (double)(4.0f * cell) + (double)radius, 0.83};
        m3BodyId ball = AddSmall(world, 0, radius, at, 0.0f);
        m3Body_SetLinearVelocity(world, ball, (m3Vec3){10.0f, 0.0f, 0.0f});
        double top = at.y;
        for (int32_t k = 0; k < 18; ++k)
        {
            (void)m3World_Step(world, 1.0f / 60.0f, 4);
            top = fmax(top, m3Body_GetPosition(world, ball).y);
        }
        CHECK(top - at.y < 0.001, "a ball of many cells stays down over a border");
        CHECK(m3Body_GetLinearVelocity(world, ball).x > 9.99f, "and keeps its speed");
        m3DestroyWorld(world);
    }
}

// The box of a chunk is moved out to below a wide ball's lowest place, over
// the chunk between. If that place is on a chunk that the ball does not
// collide with, there is no solid there: the contact ends where the solid
// does.
static void TestWideBallOverAChunkThatLetsThrough(void)
{
    static uint8_t thin[M3_VOXEL_COUNT];
    static uint8_t thick[M3_VOXEL_COUNT];
    FillSlab(thick, 4);
    for (int32_t v = 0; v < M3_VOXEL_COUNT; ++v)
    {
        thin[v] = v / M3_VOXEL_DIM % M3_VOXEL_DIM == 3 ? 1 : 0;
    }
    m3WorldDef def = m3DefaultWorldDef();
    def.voxelCapacity = 3;
    m3World* world = NewWorld(&def);
    m3BodyDef bd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &bd);
    m3ShapeId chunks[3];
    for (int32_t k = 0; k < 3; ++k)
    {
        m3ShapeDef sd = m3DefaultShapeDef();
        sd.localPosition = (m3Vec3){2.0f * (float)k, 0.0f, 0.0f};
        sd.maskBits = k == 0 ? 0 : sd.maskBits;
        chunks[k] = NewVoxelChunkShape(world, ground, &sd, k == 1 ? thin : thick, NULL, 0.125f);
        CHECK(chunks[k].index1 != 0, "the ground has its three chunks");
    }
    m3Pos3 at = {1.7, 0.5 + 150.0, 1.1};
    m3BodyId ball = AddSmall(world, 0, 150.0f, at, 0.6f);
    m3MotionLocks locks = {.linearX = true, .angularX = true, .angularY = true, .angularZ = true};
    m3Body_SetMotionLocks(world, ball, locks);
    (void)m3World_Step(world, 1.0f / 60.0f, 4);
    m3ContactData contacts[4];
    int32_t count = m3Body_GetContactData(world, ball, contacts, 4);
    bool found = false;
    for (int32_t c = 0; c < count && c < 4; ++c)
    {
        if (contacts[c].shapeIdA.index1 == chunks[2].index1)
        {
            found = true;
            CHECK(fabs(contacts[c].points[0].x - 2.0) < 0.01, "the edge of the solid");
        }
    }
    CHECK(found, "the last chunk has a contact");
    m3DestroyWorld(world);
}

// Two floors with a trench each meet at a border, and the box on either side
// of it is covered only in part by the other floor. A crate that stands on
// its edge there leans on both boxes. Neither lets go of it for the other.
static void TestCrateStandsOnItsEdgeOverABorder(void)
{
    static uint8_t floors[2][M3_VOXEL_COUNT];
    for (int32_t v = 0; v < M3_VOXEL_COUNT; ++v)
    {
        int32_t y = v / M3_VOXEL_DIM % M3_VOXEL_DIM;
        int32_t z = v / (M3_VOXEL_DIM * M3_VOXEL_DIM);
        floors[0][v] = y >= 2 && y < 4 && z != 8 ? 1 : 0;
        floors[1][v] = y >= 1 && y < 4 && z != 3 ? 1 : 0;
    }
    for (int32_t i = 0; i < 6; ++i)
    {
        m3World* world = SmallWorld();
        const int32_t low[3] = {0, 0, 0};
        const int32_t high[3] = {1, 0, 0};
        AddChunkAt(world, low, floors[0]);
        AddChunkAt(world, high, floors[1]);
        float lean = 0.25f * (float)(i + 1);
        double height = 0.15 * (double)(sinf(lean) + cosf(lean));
        double aside = 0.15 * (double)(cosf(lean) - sinf(lean));
        m3Pos3 at = {4.0 + aside, 1.0 + height - 0.002, 1.5};
        m3BodyId crate = AddSmall(world, 1, 0.15f, at, 0.6f);
        m3Body_SetTransform(world, crate, at,
                            (m3Quat){0.0f, 0.0f, sinf(0.5f * lean), cosf(0.5f * lean)});
        m3MotionLocks locks = {.angularX = true, .angularY = true, .angularZ = true};
        m3Body_SetMotionLocks(world, crate, locks);
        for (int32_t k = 0; k < 120; ++k)
        {
            (void)m3World_Step(world, 1.0f / 60.0f, 4);
        }
        m3Pos3 now = m3Body_GetPosition(world, crate);
        CHECK(fabs(now.y - at.y) < 0.006, "a crate on its edge over a border stays up");
        CHECK(fabs(now.x - at.x) < 0.02, "and in its place");
        m3DestroyWorld(world);
    }
}

// Where the floor goes on in a chunk that a body does not collide with, the
// edge is one for that body: a ball that cannot move aside rests on it.
static void TestEdgeBesideAChunkThatLetsThrough(void)
{
    static uint8_t thin[M3_VOXEL_COUNT];
    static uint8_t thick[M3_VOXEL_COUNT];
    FillSlab(thick, 4);
    for (int32_t v = 0; v < M3_VOXEL_COUNT; ++v)
    {
        thin[v] = v / M3_VOXEL_DIM % M3_VOXEL_DIM == 3 ? 1 : 0;
    }
    m3World* world = SmallWorld();
    m3BodyDef bd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.localPosition = (m3Vec3){4.0f, 0.0f, 0.0f};
    NewVoxelChunkShape(world, ground, &sd, thick, NULL, 0.25f);
    sd.localPosition = (m3Vec3){0.0f, 0.0f, 0.0f};
    sd.maskBits = 0;
    NewVoxelChunkShape(world, ground, &sd, thin, NULL, 0.25f);
    m3Pos3 at = {3.9, 1.0 + sqrt(0.2 * 0.2 - 0.1 * 0.1), 2.1};
    m3BodyId ball = AddSmall(world, 0, 0.2f, at, 0.6f);
    m3MotionLocks locks = {.linearX = true, .angularX = true, .angularY = true, .angularZ = true};
    m3Body_SetMotionLocks(world, ball, locks);
    for (int32_t k = 0; k < 120; ++k)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(fabs(m3Body_GetPosition(world, ball).y - at.y) < 0.006, "a ball rests on a true edge");
    m3DestroyWorld(world);
}

// A chunk beside others that does not hold a body back, for each reason
// there is: its mask, its group, or that its body is disabled.
enum
{
    OPEN_MASK,
    OPEN_GROUP,
    OPEN_DISABLED,
    OPEN_KINDS,
    NO_CHUNK = OPEN_KINDS, // the world that each of them has to equal
};

// Four chunks around the point (4, 0, 4), all with the same cells. The one
// farthest along x and z is open, and so is the one along x alone if beside.
static m3World* ChunksWithAnOpenOne(const uint8_t* voxels, int32_t kind, bool beside)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.voxelCapacity = 4;
    m3World* world = NewWorld(&def);
    for (int32_t c = 0; c < 4; ++c)
    {
        bool open = c == 3 || (beside && c == 1);
        if (open && kind == NO_CHUNK)
        {
            continue;
        }
        m3BodyDef bd = m3DefaultBodyDef();
        bd.position =
            (m3Pos3){4.0 * (c % 2), 0.0, 4.0 * (c / 2)}; // NOLINT(bugprone-integer-division)
        m3BodyId body = NewBody(world, &bd);
        m3ShapeDef sd = m3DefaultShapeDef();
        sd.maskBits = open && kind == OPEN_MASK ? 0 : sd.maskBits;
        sd.groupIndex = open && kind == OPEN_GROUP ? -7 : 0;
        m3ShapeId chunk = NewVoxelChunkShape(world, body, &sd, voxels, NULL, 0.25f);
        CHECK(chunk.index1 != 0, "the ground has its four chunks");
        if (open && kind == OPEN_DISABLED)
        {
            m3Body_Enable(world, body, false);
        }
    }
    return world;
}

// A ball, a crate or a capsule of the group that OPEN_GROUP lets through.
static m3BodyId AddOfGroup(m3World* world, int32_t kind, m3Pos3 at)
{
    m3BodyId body = AddSmall(world, kind, 0.2f, at, 0.6f);
    m3ShapeId shape;
    CHECK(m3Body_GetShapes(world, body, &shape, 1) == 1, "a body has one shape");
    CHECK(m3Shape_SetFilter(world, shape, 1, UINT64_MAX, -7) == m3_success, "the filter is set");
    return body;
}

// How high a body comes to rest that cannot move aside.
static double RestsAt(m3World* world, int32_t kind, m3Pos3 at)
{
    m3BodyId body = AddOfGroup(world, kind, at);
    m3MotionLocks locks = {.linearX = true, .linearZ = true};
    locks.angularX = locks.angularY = locks.angularZ = true;
    m3Body_SetMotionLocks(world, body, locks);
    for (int32_t k = 0; k < 90; ++k)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    return m3Body_GetPosition(world, body).y;
}

// The ground ends where the next chunk is open: a ball past the border rests
// on the edge and falls beside it, a crate lies on the rest of the floor.
static void TestGroundEndsAtAnOpenChunk(void)
{
    static uint8_t slab[M3_VOXEL_COUNT];
    FillSlab(slab, 4);
    for (int32_t k = 0; k < 2 * OPEN_KINDS; ++k)
    {
        bool beside = k % 2 == 0;
        for (int32_t i = 1; i < 6; ++i)
        {
            double out = 0.05 * i;
            m3Pos3 at = {4.0 + out, 1.21, beside ? 6.1 : 4.0 + out};
            m3World* world = ChunksWithAnOpenOne(slab, k / 2, beside);
            double ball = RestsAt(world, 0, at);
            m3DestroyWorld(world);
            world = ChunksWithAnOpenOne(slab, k / 2, beside);
            double crate = RestsAt(world, 1, at);
            m3DestroyWorld(world);
            if (i < 4)
            {
                CHECK(fabs(ball - 1.0 - sqrt(0.04 - out * out)) < 0.006,
                      "a ball rests on the edge");
                CHECK(fabs(crate - 1.2) < 0.006, "a crate lies on the floor beside it");
            }
            else
            {
                CHECK(ball < 0.0 && crate < 0.0, "past the edge both fall");
            }
        }
    }
}

// Where a ball, a crate or a capsule that starts beside or in an open chunk
// is after two seconds, over the ground or buried in it.
static m3Pos3 WayBesideAnOpenChunk(const uint8_t* voxels, int32_t open, int32_t shape, m3Pos3 at)
{
    m3World* world = ChunksWithAnOpenOne(voxels, open, true);
    m3BodyId body = AddOfGroup(world, shape, at);
    m3Body_SetLinearVelocity(world, body, (m3Vec3){2.0f, 0.0f, 0.3f});
    for (int32_t k = 0; k < 120; ++k)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    m3Pos3 end = m3Body_GetPosition(world, body);
    m3DestroyWorld(world);
    return end;
}

// An open chunk is as good as none, to the bit: for what slides over the
// border, what is buried beside it and leaves into it, and what is in it.
static void TestOpenChunkIsAsNone(void)
{
    static uint8_t voxels[2][M3_VOXEL_COUNT];
    FillSlab(voxels[0], 4);
    memset(voxels[1], 1, sizeof(voxels[1]));
    static const m3Pos3 starts[4] = {
        {2.0, 1.21, 2.1}, {3.6, 2.1, 2.1}, {3.6, 0.5, 3.7}, {6.1, 3.0, 5.0}};
    for (int32_t i = 0; i < 2 * 3 * 4; ++i)
    {
        const uint8_t* ground = voxels[i % 2];
        m3Pos3 none = WayBesideAnOpenChunk(ground, NO_CHUNK, i / 2 % 3, starts[i / 6]);
        for (int32_t open = 0; open < OPEN_KINDS; ++open)
        {
            m3Pos3 end = WayBesideAnOpenChunk(ground, open, i / 2 % 3, starts[i / 6]);
            CHECK(end.x == none.x && end.y == none.y && end.z == none.z,
                  "an open chunk is as good as none");
        }
    }
}

// Three chunks in a row. In the middle place stands a chunk for each team that
// has a bit, the ones for team 2 first if turned round.
static m3World* WallWithDoors(const uint8_t* voxels, uint32_t teams, bool turned)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.voxelCapacity = 4;
    m3World* world = NewWorld(&def);
    m3BodyDef bd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &bd);
    for (uint32_t c = 0; c < 4; ++c)
    {
        uint32_t team = c < 2 ? 0 : (c == 2) != turned ? 1 : 2;
        if (team != 0 && (teams & team) == 0)
        {
            continue;
        }
        m3ShapeDef sd = m3DefaultShapeDef();
        sd.localPosition = (m3Vec3){team != 0 ? 4.0f : 8.0f * (float)c, 0.0f, 0.0f};
        sd.categoryBits = 1u << team;
        m3ShapeId chunk = NewVoxelChunkShape(world, ground, &sd, voxels, NULL, 0.25f);
        CHECK(chunk.index1 != 0, "the wall has its chunks");
    }
    return world;
}

// A door for each team in one opening: a body goes as it does where only the
// door that holds it stands there, to the bit, whichever was made first. It
// slides over both borders or comes out of the solid beside them.
static void TestDoorForEachTeam(void)
{
    static uint8_t voxels[2][M3_VOXEL_COUNT];
    FillSlab(voxels[0], 4);
    memset(voxels[1], 1, sizeof(voxels[1]));
    for (uint32_t i = 0; i < 2 * 2 * 2 * 3 * 4; ++i)
    {
        uint32_t team = 1 + i % 2;
        bool turned = i / 2 % 2 != 0;
        bool buried = i / 4 % 2 != 0;
        int32_t kind = (int32_t)(i / 8 % 3);
        float speed = buried ? 0.0f : 1.0f + 3.0f * (float)(i / 24);
        double x = buried ? 3.8 + 0.1 * (double)(i / 24) : 2.0;
        m3Pos3 ends[2];
        for (uint32_t both = 0; both < 2; ++both)
        {
            m3World* world = WallWithDoors(voxels[i / 4 % 2], both != 0 ? 3 : team, turned);
            m3BodyId body = AddSmall(world, kind, 0.2f, (m3Pos3){x, buried ? 3.0 : 1.2, 2.1}, 0.0f);
            m3ShapeId shape;
            CHECK(m3Body_GetShapes(world, body, &shape, 1) == 1, "a body has one shape");
            CHECK(m3Shape_SetFilter(world, shape, 1, 1u | 1u << team, 0) == m3_success, "a team");
            m3Body_SetLinearVelocity(world, body, (m3Vec3){speed, 0.0f, 0.0f});
            for (int32_t k = 0; k < 60; ++k)
            {
                (void)m3World_Step(world, 1.0f / 60.0f, 4);
            }
            ends[both] = m3Body_GetPosition(world, body);
            m3DestroyWorld(world);
        }
        CHECK(ends[0].x == ends[1].x && ends[0].y == ends[1].y && ends[0].z == ends[1].z,
              "the other team's door changes nothing");
        CHECK(buried ||
                  (fabs(ends[1].y - 1.2) < 0.001 && fabs(ends[1].x - x - (double)speed) < 0.01),
              "a body slides over the borders of its door");
    }
}

// Bodies set into 5 x 3 x 5 whole chunks, up to a whole chunk below the
// top, where the chunk that holds them has no open face: they come out on
// top, a crate with all of itself. Where chunks meet, one of them has a
// body's middle, however each rounds it.
static void TestBuriedBodiesComeOut(void)
{
    static uint8_t voxels[M3_VOXEL_COUNT];
    static const double at[4][2] = {{10.1, 9.9}, {8.0, 10.1}, {12.0, 8.0}, {10.1, 11.9}};
    static const double deep[3] = {0.5, 3.0, 4.9};
    enum
    {
        BODIES = 36
    };
    m3WorldDef def = m3DefaultWorldDef();
    def.voxelCapacity = 75;
    def.bodyCapacity = 128;
    def.shapeCapacity = 128;
    m3World* world = NewWorld(&def);
    memset(voxels, 1, sizeof(voxels));
    for (int32_t i = 0; i < 75; ++i)
    {
        const int32_t cell[3] = {i % 5, i / 25, i / 5 % 5};
        AddChunkAt(world, cell, voxels);
    }
    m3BodyId bodies[BODIES];
    for (int32_t i = 0; i < BODIES; ++i)
    {
        const double* place = at[i / 3 % 4];
        m3Pos3 p = {place[0], 12.0 - deep[i / 12], place[1]};
        bodies[i] = AddSmall(world, i % 3, 0.25f, p, 0.6f);
        m3ShapeId shape;
        CHECK(m3Body_GetShapes(world, bodies[i], &shape, 1) == 1, "each has its shape");
        // The bodies do not see each other.
        CHECK(m3Shape_SetFilter(world, shape, 2, 1, 0) == m3_success, "and its filter");
    }
    for (int32_t k = 0; k < 720; ++k)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    for (int32_t i = 0; i < BODIES; ++i)
    {
        m3Pos3 p = m3Body_GetPosition(world, bodies[i]);
        CHECK(fabs(p.y - 12.25) < 0.01, "a buried body comes to lie on the top");
    }
    m3DestroyWorld(world);
}

// Adds a chunk with cells of 25 cm, filled up to a height, whose corner
// is a number of chunks from the origin. pit leaves the column in its
// corner toward the origin empty down to its lowest cell.
static void AddSlabAt(m3World* world, int32_t cx, int32_t cz, int32_t top, bool pit)
{
    static uint8_t voxels[M3_VOXEL_COUNT];
    FillSlab(voxels, top);
    for (int32_t y = 1; pit && y < M3_VOXEL_DIM; ++y)
    {
        voxels[M3_VOXEL_DIM * y] = 0;
    }
    m3BodyDef bd = m3DefaultBodyDef();
    bd.position = (m3Pos3){4.0 * cx, 0.0, 4.0 * cz};
    m3ShapeDef sd = m3DefaultShapeDef();
    NewVoxelChunkShape(world, NewBody(world, &bd), &sd, voxels, NULL, 0.25f);
}

// Where four chunks meet, three of them whole and the fourth not there or
// with a pit in its corner. A box of the first goes on through both its
// neighbors, and what it claims beyond them is no ground: a body falls into
// the gap, and lies on a bottom of one cell without being pushed through.
static void TestPitWhereFourChunksMeet(void)
{
    for (int32_t i = 0; i < 8; ++i)
    {
        bool pit = i % 4 >= 2;
        int32_t top = i < 4 ? 4 : 8;
        m3WorldDef def = m3DefaultWorldDef();
        def.voxelCapacity = 4;
        m3World* world = NewWorld(&def);
        AddSlabAt(world, 0, 0, top, false);
        AddSlabAt(world, 1, 0, top, false);
        AddSlabAt(world, 0, 1, top, false);
        if (pit)
        {
            AddSlabAt(world, 1, 1, top, true);
        }
        m3Pos3 at = {4.125, 0.25 * top + 0.03, 4.125};
        m3BodyId body = AddSmall(world, i % 2, 0.12f, at, 0.0f); // reaches both walls
        for (int32_t k = 0; k < 120; ++k)
        {
            (void)m3World_Step(world, 1.0f / 60.0f, 4);
        }
        double y = m3Body_GetPosition(world, body).y;
        CHECK(pit ? fabs(y - 0.37) < 0.01 : y < 0.0, "a body falls to the bottom, and no further");
        m3DestroyWorld(world);
    }
}

// What a cut takes away with it, a pillar's top, wakes the body on it too.
static void TestCutPillarWakesWhatItHeld(void)
{
    static uint8_t voxels[4096];
    for (int32_t i = 0; i < 4096; ++i)
    {
        int32_t y = i / 16 % 16;
        bool pillar = i % 16 / 2 == 3 && i / 256 / 2 == 3;
        voxels[i] = y < 1 || (pillar && y < 12) ? 1 : 0;
    }
    for (int32_t cut = 0; cut < 3; ++cut)
    {
        m3World* world = SmallWorld();
        m3BodyDef bodyDef = m3DefaultBodyDef();
        m3BodyId ground = NewBody(world, &bodyDef);
        m3ShapeDef shapeDef = m3DefaultShapeDef();
        m3ShapeId chunk = NewVoxelChunkShape(world, ground, &shapeDef, voxels, NULL, 0.25f);
        bodyDef.type = m3_dynamicBody;
        bodyDef.position = (m3Pos3){1.75, 3.2, 1.75};
        m3BodyId crate = NewBody(world, &bodyDef);
        NewBoxShape(world, crate, &shapeDef, (m3Vec3){0.2f, 0.2f, 0.2f});
        bodyDef.position = (m3Pos3){3.2, 0.45, 3.2};
        m3BodyId apart = NewBody(world, &bodyDef);
        NewBoxShape(world, apart, &shapeDef, (m3Vec3){0.2f, 0.2f, 0.2f});
        for (int32_t i = 0; i < 120; ++i)
        {
            (void)m3World_Step(world, 1.0f / 60.0f, 4);
        }
        CHECK(!m3Body_IsAwake(world, crate), "the crate sleeps on the pillar");
        const int32_t lo[3] = {6, 1, 6};
        const int32_t hi[3] = {7, 1, 7};
        if (cut == 0)
        {
            for (int32_t i = 0; i < 4; ++i)
            {
                CHECK(m3VoxelChunkShape_ClearVoxel(world, chunk, 6 + i % 2, 1, 6 + i / 2) ==
                          m3_success,
                      "cell by cell");
            }
        }
        else if (cut == 1)
        {
            int32_t cleared = 0;
            CHECK(m3VoxelChunkShape_ClearBox(world, chunk, lo, hi, &cleared) == m3_success &&
                      cleared == 4,
                  "as a box");
        }
        else
        {
            m3Vec3 foot = {1.75f, 0.375f, 1.75f};
            CHECK(m3VoxelCarveSphereInternal(world, chunk.index1 - 1, foot, 0.2f) == 4,
                  "as a bite");
        }
        CHECK(m3Body_IsAwake(world, crate), "a pillar cut at its foot wakes what lies on its top");
        CHECK(!m3Body_IsAwake(world, apart), "and not what lies apart from it");
        for (int32_t i = 0; i < 90; ++i)
        {
            (void)m3World_Step(world, 1.0f / 60.0f, 4);
        }
        CHECK(m3Body_GetPosition(world, crate).y < 0.5, "which falls to the ground");
        m3DestroyWorld(world);
    }
}

// How high column x, z of a ground stands, in cells of 25 cm.
typedef int32_t (*ColumnHeight)(int32_t x, int32_t z);

static int32_t FourPillars(int32_t x, int32_t z)
{
    return (x == 4 || x == 11) && (z == 5 || z == 10) ? 8 : 4;
}

// More pillars than a contact lists before it merges them.
static int32_t ManyPillars(int32_t x, int32_t z)
{
    return (x + z) % 2 == 0 ? 8 : 4;
}

static int32_t RoughGround(int32_t x, int32_t z)
{
    return (x * 7 + z * 13 + x * z) % 3 == 0 ? 8 : 7;
}

// Lets a slab of 2.4 by 0.2 by 2 m down on a ground whose highest columns are
// 2 m high, askew by a little.
static void SlabComesToRest(ColumnHeight height, const char* what)
{
    static uint8_t voxels[4096];
    memset(voxels, 0, sizeof(voxels));
    for (int32_t i = 0; i < 4096; ++i)
    {
        voxels[i] = i / 16 % 16 < height(i % 16, i / 256) ? 1 : 0;
    }
    m3World* world = SmallWorld();
    m3BodyDef bodyDef = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &bodyDef);
    m3ShapeDef shapeDef = m3DefaultShapeDef();
    CHECK(m3Shape_IsValid(world, NewVoxelChunkShape(world, ground, &shapeDef, voxels, NULL, 0.25f)),
          "the pillars stand");
    bodyDef.type = m3_dynamicBody;
    bodyDef.position = (m3Pos3){2.03, 2.12, 1.98};
    bodyDef.rotation = m3NormalizeQuat((m3Quat){0.0f, 0.06f, 0.0f, 1.0f});
    m3BodyId slab = NewBody(world, &bodyDef);
    NewBoxShape(world, slab, &shapeDef, (m3Vec3){1.2f, 0.1f, 1.0f});
    for (int32_t i = 0; i < 120; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    m3Pos3 p = m3Body_GetPosition(world, slab);
    CHECK(!m3Body_IsAwake(world, slab), what);
    CHECK(fabs(p.y - 2.1) < 0.002, "on the columns and not in them");
    m3ContactData contact;
    CHECK(m3Body_GetContactData(world, slab, &contact, 1) == 1 && contact.pointCount == 4,
          "one contact of four points");
    double wide = 0.0;
    int32_t carrying = 0;
    for (int32_t k = 0; k < contact.pointCount; ++k)
    {
        wide = fmax(wide, fabs(contact.points[k].x - contact.points[0].x));
        carrying += contact.normalImpulses[k] > 0.0f ? 1 : 0;
    }
    CHECK(carrying >= 3, "of which three or more carry");
    CHECK(wide > 1.5, "on columns far from each other");
    const m3Manifold* m = &world->contacts.manifolds[0];
    for (int32_t k = 1; k < m->pointCount; ++k)
    {
        for (int32_t i = 0; i < k; ++i)
        {
            CHECK(m->points[k].id != m->points[i].id, "each by its own id");
        }
    }
    m3DestroyWorld(world);
}

// A body on several boxes of a chunk is held by all of them at once.
static void TestSlabRestsOnManyColumns(void)
{
    SlabComesToRest(FourPillars, "a slab on four pillars falls asleep");
    SlabComesToRest(ManyPillars, "a slab on a field of pillars falls asleep");
    SlabComesToRest(RoughGround, "a slab on rough ground falls asleep");
}

// A crate on a plate of cells so small that the floor a step below is within
// reach of a contact: the points on the plate carry it, not those in the air.
static void TestCrateOnSmallPlate(void)
{
    static uint8_t voxels[4096];
    for (int32_t i = 0; i < 4096; ++i)
    {
        int32_t x = i % 16;
        int32_t z = i / 256;
        bool plate = x >= 6 && x < 10 && z >= 6 && z < 10;
        voxels[i] = i / 16 % 16 < (plate ? 9 : 8) ? 1 : 0;
    }
    m3World* world = SmallWorld();
    m3BodyDef bodyDef = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &bodyDef);
    m3ShapeDef shapeDef = m3DefaultShapeDef();
    CHECK(m3Shape_IsValid(world, NewVoxelChunkShape(world, ground, &shapeDef, voxels, NULL, 0.01f)),
          "the plate is made");
    bodyDef.type = m3_dynamicBody;
    bodyDef.position = (m3Pos3){0.08, 0.131, 0.08};
    m3BodyId crate = NewBody(world, &bodyDef);
    NewBoxShape(world, crate, &shapeDef, (m3Vec3){0.04f, 0.04f, 0.04f});
    for (int32_t i = 0; i < 120; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    CHECK(!m3Body_IsAwake(world, crate), "a crate on a small plate falls asleep");
    m3ContactData contact;
    CHECK(m3Body_GetContactData(world, crate, &contact, 1) == 1 && contact.pointCount == 4,
          "one contact of four points");
    for (int32_t k = 0; k < contact.pointCount; ++k)
    {
        CHECK(contact.separations[k] < 0.001f, "all of them on the plate");
    }
    m3DestroyWorld(world);
}

// A slab over more columns than a contact lists, and against a wall. The
// wall is deeper in it than all the listed columns and the last row of
// columns deeper than the wall. The whole length of the slab is held.
static void TestSlabBesideWallIsHeldAtBothEnds(void)
{
    static uint8_t voxels[4096];
    for (int32_t i = 0; i < 4096; ++i)
    {
        int32_t x = i % 16;
        int32_t column = (x + i / 256) % 2 != 0 ? 8 : 4;
        voxels[i] = i / 16 % 16 < (x == 0 ? 12 : column) ? 1 : 0;
    }
    m3World* world = SmallWorld();
    m3BodyDef bodyDef = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &bodyDef);
    m3ShapeDef shapeDef = m3DefaultShapeDef();
    CHECK(m3Shape_IsValid(world, NewVoxelChunkShape(world, ground, &shapeDef, voxels, NULL, 0.25f)),
          "the columns stand");
    bodyDef.type = m3_dynamicBody;
    bodyDef.position = (m3Pos3){1.7485, 2.0988, 2.0};
    bodyDef.rotation = m3NormalizeQuat((m3Quat){0.0004f / 1.5f, 0.0f, 0.0f, 1.0f});
    NewBoxShape(world, NewBody(world, &bodyDef), &shapeDef, (m3Vec3){1.5f, 0.1f, 0.75f});
    CHECK(m3World_Step(world, 1.0f / 60.0f, 4) == m3_success, "one step");
    const m3Manifold* m = &world->contacts.manifolds[0];
    CHECK(m->pointCount == 4 && m->normal.y > 0.99f, "the floor holds it");
    float least = m->points[0].anchorA.z;
    float most = least;
    for (int32_t k = 0; k < m->pointCount; ++k)
    {
        least = m3MinF(least, m->points[k].anchorA.z);
        most = m3MaxF(most, m->points[k].anchorA.z);
    }
    CHECK(most - least > 1.4f, "from one end to the other");
    m3DestroyWorld(world);
}

// A long plank that leans over the end of two welded chunks touches a box
// of the far one, which goes on through the near one to its end. What is in
// front of the contact lies two chunks away, in no chunk at all.
static void TestPlankLeansOverTheEnd(void)
{
    static const float half[2][3] = {{5.0f, 0.05f, 0.3f}, {0.3f, 0.05f, 5.0f}};
    for (int32_t i = 0; i < 4; ++i)
    {
        bool alongZ = i % 2 != 0;
        float lean = i < 2 ? 0.5f : -0.5f; // down past the low end or the high one
        double end = i < 2 ? 0.0 : 8.0;
        m3World* world = SmallWorld();
        AddSlabAt(world, 0, 0, 4, false);
        AddSlabAt(world, alongZ ? 0 : 1, alongZ ? 1 : 0, 4, false);
        m3BodyDef bd = m3DefaultBodyDef();
        bd.type = m3_dynamicBody;
        double out = -0.049 * sin((double)lean);
        double up = 1.0 + 0.049 * cos((double)lean);
        bd.position = alongZ ? (m3Pos3){2.0, up, end + out} : (m3Pos3){end + out, up, 2.0};
        float s = sinf(0.5f * lean);
        float c = cosf(0.5f * lean);
        bd.rotation = alongZ ? (m3Quat){-s, 0.0f, 0.0f, c} : (m3Quat){0.0f, 0.0f, s, c};
        m3BodyId plank = NewBody(world, &bd);
        m3ShapeDef sd = m3DefaultShapeDef();
        const float* h = half[alongZ ? 1 : 0];
        NewBoxShape(world, plank, &sd, (m3Vec3){h[0], h[1], h[2]});
        (void)m3World_Step(world, 1.0f / 600.0f, 1);
        m3ContactData contact[2];
        CHECK(m3Body_GetContactData(world, plank, contact, 2) > 0, "the end carries the plank");
        CHECK(contact[0].pointCount > 0 && fabs(contact[0].points[0].y - 1.0) < 0.05,
              "at the edge of its top");
        m3DestroyWorld(world);
    }
}

static void TestRollingAcrossSeams(void)
{
    // The headline: a ball rolls across an INTRA-chunk box seam and
    // then a CHUNK-chunk border, and neither seam kicks it. Chunk A
    // is built so the greedy merge must split it into two boxes with
    // a flush internal wall (the lower layer is missing under the
    // second half); the walking surface is flat at y = 4 the whole
    // way. Twin worlds for determinism.
    uint64_t hashes[2];
    for (int32_t run = 0; run < 2; ++run)
    {
        m3WorldDef def = m3DefaultWorldDef();
        def.bodyCapacity = 8;
        def.shapeCapacity = 8;
        def.voxelCapacity = 2;
        m3World* world = NewWorld(&def);
        m3ShapeDef sd = m3DefaultShapeDef();
        static uint8_t voxels[M3_VOXEL_COUNT];

        // Chunk A: x 0..7 filled y 0..3; x 8..15 filled y 1..3 only.
        memset(voxels, 0, sizeof(voxels));
        for (int32_t z = 0; z < M3_VOXEL_DIM; ++z)
        {
            for (int32_t x = 0; x < M3_VOXEL_DIM; ++x)
            {
                for (int32_t y = x < 8 ? 0 : 1; y <= 3; ++y)
                {
                    voxels[x + M3_VOXEL_DIM * (y + M3_VOXEL_DIM * z)] = 1;
                }
            }
        }
        m3BodyDef gd = m3DefaultBodyDef();
        gd.position = (m3Pos3){0.0, 0.0, 0.0};
        m3BodyId groundA = NewBody(world, &gd);
        m3ShapeId chunkA = NewVoxelChunkShape(world, groundA, &sd, voxels, NULL, 1.0f);
        CHECK(SurfaceOf(world, chunkA)->boxCount == 2, "the split floor is two boxes");

        // Chunk B: a full-width slab, welded at x = 16.
        FillSlab(voxels, 4);
        gd.position = (m3Pos3){16.0, 0.0, 0.0};
        m3BodyId groundB = NewBody(world, &gd);
        m3ShapeId chunkB = NewVoxelChunkShape(world, groundB, &sd, voxels, NULL, 1.0f);
        CHECK(m3Shape_IsValid(world, chunkB), "chunk B creates");

        m3BodyDef bd = m3DefaultBodyDef();
        bd.type = m3_dynamicBody;
        bd.position = (m3Pos3){4.0, 4.5, 8.0};
        m3BodyId ball = NewBody(world, &bd);
        m3ShapeDef ballDef = m3DefaultShapeDef();
        ballDef.friction = 0.2f; // keep it rolling the whole runway
        m3Sphere sphere = {{0.0f, 0.0f, 0.0f}, 0.5f};
        NewSphereShape(world, ball, &ballDef, &sphere);
        m3Body_SetLinearVelocity(world, ball, (m3Vec3){4.0f, 0.0f, 0.0f});

        double maxHeightDeviation = 0.0;
        float maxVerticalSpeed = 0.0f;
        for (int32_t i = 0; i < 420; ++i)
        {
            (void)m3World_Step(world, 1.0f / 60.0f, 4);
            m3Pos3 p = m3Body_GetPosition(world, ball);
            double dev = p.y - 4.5;
            if (dev < 0.0)
            {
                dev = -dev;
            }
            if (dev > maxHeightDeviation)
            {
                maxHeightDeviation = dev;
            }
            m3Vec3 v = m3Body_GetLinearVelocity(world, ball);
            float vy = v.y < 0.0f ? -v.y : v.y;
            if (i > 30 && vy > maxVerticalSpeed)
            {
                maxVerticalSpeed = vy; // after the initial settle
            }
        }
        m3Pos3 p = m3Body_GetPosition(world, ball);
        CHECK(p.x > 20.0, "the ball crossed both seams and kept going");
        CHECK(maxHeightDeviation < 0.05, "no seam lifted or dropped the ball");
        CHECK(maxVerticalSpeed < 0.25f, "no seam kicked the ball vertically");
        m3Vec3 v = m3Body_GetLinearVelocity(world, ball);
        CHECK(v.x > 1.0f, "the roll survived with real forward speed");
        hashes[run] = m3World_Hash(world);
        m3DestroyWorld(world);
    }
    CHECK(hashes[0] == hashes[1], "the seam crossing is bit-deterministic");
}

static void TestVoxelMeetsHeightfield(void)
{
    // The junction contract: a ball resting where a voxel block and
    // a heightfield floor meet settles clean (two ordinary pairs,
    // no special case), sleeps, and twins agree.
    uint64_t hashes[2];
    for (int32_t run = 0; run < 2; ++run)
    {
        m3World* world = SmallWorld();
        m3ShapeDef sd = m3DefaultShapeDef();
        m3BodyDef gd = m3DefaultBodyDef();
        gd.position = (m3Pos3){-8.0, 0.0, -8.0};
        m3BodyId field = NewBody(world, &gd);
        float heights[16 * 16];
        for (int32_t i = 0; i < 16 * 16; ++i)
        {
            heights[i] = 0.0f; // a flat field: the junction is exact
        }
        CHECK(m3Shape_IsValid(world,
                              NewHeightFieldMeshShape(world, field, &sd, heights, 16, 16, 1.0f)),
              "the field creates");

        static uint8_t voxels[M3_VOXEL_COUNT];
        FillSlab(voxels, 2); // a low voxel block ON the field
        m3BodyDef vd = m3DefaultBodyDef();
        vd.position = (m3Pos3){0.0, 0.0, -3.0};
        m3BodyId block = NewBody(world, &vd);
        CHECK(m3Shape_IsValid(world, NewVoxelChunkShape(world, block, &sd, voxels, NULL, 0.5f)),
              "the block creates");

        // The ball drops right at the wall base: it touches the
        // heightfield floor and the voxel wall at once.
        m3BodyDef bd = m3DefaultBodyDef();
        bd.type = m3_dynamicBody;
        bd.position = (m3Pos3){-0.8, 1.5, -1.0};
        m3BodyId ball = NewBody(world, &bd);
        m3Sphere sphere = {{0.0f, 0.0f, 0.0f}, 0.4f};
        NewSphereShape(world, ball, &sd, &sphere);

        for (int32_t i = 0; i < 300; ++i)
        {
            (void)m3World_Step(world, 1.0f / 60.0f, 4);
        }
        m3Pos3 p = m3Body_GetPosition(world, ball);
        CHECK(p.y > 0.35 && p.y < 0.45, "the ball rests on the field at the wall base");
        m3World* wp = world;
        CHECK(wp->bodies.awake[ball.index1 - 1] == 0,
              "the junction rest is stable enough to sleep");
        hashes[run] = m3World_Hash(world);
        m3DestroyWorld(world);
    }
    CHECK(hashes[0] == hashes[1], "the junction scene is bit-deterministic");
}

static void TestBulletVsVoxelWall(void)
{
    // The two-sided promise of voxel CCD: a one-voxel wall stops a
    // two-hundred-per-second bullet, and the SAME wall with its
    // voxel cleared the step before is a real hole. Twins.
    uint64_t hashes[2];
    for (int32_t run = 0; run < 2; ++run)
    {
        for (int32_t withHole = 0; withHole < 2; ++withHole)
        {
            m3WorldDef def = m3DefaultWorldDef();
            def.gravity = (m3Vec3){0.0f, 0.0f, 0.0f}; // pure flight
            def.bodyCapacity = 8;
            def.shapeCapacity = 8;
            def.voxelCapacity = 1;
            m3World* world = NewWorld(&def);
            m3ShapeDef sd = m3DefaultShapeDef();
            static uint8_t voxels[M3_VOXEL_COUNT];
            memset(voxels, 0, sizeof(voxels));
            // A one-voxel-thick wall at x = 8 spanning the chunk,
            // anchored through the base layer (a floor column under
            // it keeps fracture out of this test's way).
            for (int32_t z = 0; z < M3_VOXEL_DIM; ++z)
            {
                for (int32_t y = 0; y < M3_VOXEL_DIM; ++y)
                {
                    voxels[8 + M3_VOXEL_DIM * (y + M3_VOXEL_DIM * z)] = 1;
                }
            }
            m3BodyDef gd = m3DefaultBodyDef();
            m3BodyId ground = NewBody(world, &gd);
            m3ShapeId wall = NewVoxelChunkShape(world, ground, &sd, voxels, NULL, 1.0f);
            CHECK(m3Shape_IsValid(world, wall), "the wall creates");

            if (withHole != 0)
            {
                // Open the hole on the bullet's exact path, THEN
                // fire: destruction opens real holes. The clear is
                // a 3x3 window so the bullet's radius fits.
                int32_t lo[3] = {8, 7, 7};
                int32_t hi[3] = {8, 9, 9};
                int32_t cleared = 0;
                CHECK(m3VoxelChunkShape_ClearBox(world, wall, lo, hi, &cleared) == m3_success &&
                          cleared == 9,
                      "the window opens");
            }

            m3BodyDef bd = m3DefaultBodyDef();
            bd.type = m3_dynamicBody;
            bd.enableBullet = true;
            bd.position = (m3Pos3){2.0, 8.5, 8.5};
            bd.linearVelocity = (m3Vec3){200.0f, 0.0f, 0.0f};
            m3BodyId bullet = NewBody(world, &bd);
            m3Sphere slug = {{0.0f, 0.0f, 0.0f}, 0.2f};
            NewSphereShape(world, bullet, &sd, &slug);

            for (int32_t i = 0; i < 30; ++i)
            {
                (void)m3World_Step(world, 1.0f / 60.0f, 4);
            }
            m3Pos3 p = m3Body_GetPosition(world, bullet);
            if (withHole != 0)
            {
                CHECK(p.x > 20.0, "the bullet flies through the opened window");
            }
            else
            {
                CHECK(p.x < 8.6, "the one-voxel wall stops the bullet");
            }
            if (withHole != 0)
            {
                hashes[run] = m3World_Hash(world);
            }
            m3DestroyWorld(world);
        }
    }
    CHECK(hashes[0] == hashes[1], "the shot through the window is bit-deterministic");
}

static void TestShapeCastsAgainstVoxels(void)
{
    m3World* world = SmallWorld();
    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &gd);
    m3ShapeDef sd = m3DefaultShapeDef();
    static uint8_t voxels[M3_VOXEL_COUNT];
    FillSlab(voxels, 4); // top face at y = 4
    m3ShapeId chunkShape = NewVoxelChunkShape(world, ground, &sd, voxels, NULL, 1.0f);

    // A sphere cast straight down: center stops at 4 + r, so the
    // fraction is (10 - 4.3 - slop band) / 8 within the TOI band.
    m3CastHit hit = {0};
    bool found =
        m3World_CastSphereClosest(world, (m3Pos3){8.0, 10.0, 8.0}, 0.3f,
                                  (m3Vec3){0.0f, -8.0f, 0.0f}, m3DefaultQueryFilter(), &hit);
    CHECK(found && hit.shapeId.index1 == chunkShape.index1, "the sphere cast hits the chunk");
    CHECK(hit.fraction > 0.70f && hit.fraction < 0.72f, "the voxel cast fraction is analytic");

    // A capsule cast onto the top face, and a start-overlapped cast.
    found = m3World_CastCapsuleClosest(world, (m3Pos3){8.0, 6.0, 8.0}, (m3Vec3){-0.4f, 0.0f, 0.0f},
                                       (m3Vec3){0.4f, 0.0f, 0.0f}, 0.2f,
                                       (m3Vec3){0.0f, -4.0f, 0.0f}, m3DefaultQueryFilter(), &hit);
    CHECK(found && hit.fraction > 0.44f && hit.fraction < 0.46f,
          "the capsule cast fraction is analytic");
    found = m3World_CastSphereClosest(world, (m3Pos3){8.0, 3.9, 8.0}, 0.3f,
                                      (m3Vec3){0.0f, -2.0f, 0.0f}, m3DefaultQueryFilter(), &hit);
    CHECK(found && hit.fraction == 0.0f, "a cast born inside the chunk reports zero");

    // A box cast lands on the chunk face at the same analytic
    // height as the sphere (generic casts see voxels through
    // the shared branch).
    m3Quat identity = {0.0f, 0.0f, 0.0f, 1.0f};
    found =
        m3World_CastBoxClosest(world, (m3Pos3){8.0, 10.0, 8.0}, (m3Vec3){0.4f, 0.4f, 0.4f},
                               identity, (m3Vec3){0.0f, -8.0f, 0.0f}, m3DefaultQueryFilter(), &hit);
    CHECK(found && hit.shapeId.index1 == chunkShape.index1, "the box cast hits the chunk");
    CHECK(hit.fraction > 0.69f && hit.fraction < 0.71f, "the voxel box-cast fraction is analytic");

    // A cast that misses the chunk entirely.
    found = m3World_CastSphereClosest(world, (m3Pos3){40.0, 10.0, 8.0}, 0.3f,
                                      (m3Vec3){0.0f, -8.0f, 0.0f}, m3DefaultQueryFilter(), &hit);
    CHECK(!found, "a cast beside the chunk misses");
    m3DestroyWorld(world);
}

static void TestFillWeightsFragments(void)
{
    // Gap 6: half-destroyed voxels weigh half, and the fragment
    // center of mass leans toward the heavy end. A hanging two-arm
    // island with fills 255 and 85 (a 3:1 ratio) has its analytic
    // weighted center at the quarter point.
    m3World* world = SmallWorld();
    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &gd);
    m3ShapeDef sd = m3DefaultShapeDef();
    static uint8_t voxels[M3_VOXEL_COUNT];
    memset(voxels, 0, sizeof(voxels));
    for (int32_t y = 0; y <= 5; ++y)
    {
        voxels[8 + M3_VOXEL_DIM * (y + M3_VOXEL_DIM * 8)] = 1; // column
    }
    voxels[9 + M3_VOXEL_DIM * (5 + M3_VOXEL_DIM * 8)] = 1;  // arm near
    voxels[10 + M3_VOXEL_DIM * (5 + M3_VOXEL_DIM * 8)] = 1; // arm far
    m3ShapeId tee = NewVoxelChunkShape(world, ground, &sd, voxels, NULL, 1.0f);

    CHECK_ACCEPTS(world,
                  CHECK(m3VoxelChunkShape_SetFill(world, tee, 9, 5, 8, 255) == m3_success,
                        "the near arm keeps full fill"),
                  "the near arm keeps full fill");
    CHECK_ACCEPTS(world,
                  CHECK(m3VoxelChunkShape_SetFill(world, tee, 10, 5, 8, 85) == m3_success,
                        "the far arm wears to a third"),
                  "the far arm wears to a third");

    CHECK_ACCEPTS(world,
                  CHECK(m3VoxelChunkShape_ClearVoxel(world, tee, 8, 5, 8) == m3_success,
                        "the connector clears"),
                  "the connector clears");
    const m3FragmentEvent* events = m3World_GetFragmentEvents(world).fragmentEvents;
    int32_t count = m3World_GetFragmentEvents(world).fragmentCount;
    CHECK(count == 1, "the two-arm island strands as one fragment");
    // Mass: (255 + 85) / 255 cells = 4/3 of a unit cell.
    CHECK(events[0].mass > 1.32f && events[0].mass < 1.34f, "the fragment weighs its fills");
    // Weighted COM: (3 * 9.5 + 1 * 10.5) / 4 = 9.75 along x.
    CHECK(events[0].localCenter.x > 9.74f && events[0].localCenter.x < 9.76f,
          "the center of mass leans toward the full voxel");
    m3DestroyWorld(world);
}

static void TestSetFillContracts(void)
{
    m3World* world = SmallWorld();
    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &gd);
    m3ShapeDef sd = m3DefaultShapeDef();
    static uint8_t voxels[M3_VOXEL_COUNT];
    FillSlab(voxels, 2);
    m3ShapeId chunkShape = NewVoxelChunkShape(world, ground, &sd, voxels, NULL, 1.0f);

    CHECK_REFUSES(
        world,
        CHECK(m3VoxelChunkShape_SetFill(world, chunkShape, 0, 5, 0, 100) == m3_errorInvalid,
              "fill on an empty voxel refuses"),
        "fill on an empty voxel refuses");
    CHECK_REFUSES(world,
                  CHECK(m3VoxelChunkShape_SetFill(world, chunkShape, 0, 0, 0, 0) == m3_errorInvalid,
                        "zero fill refuses (that is a clear)"),
                  "zero fill refuses (that is a clear)");
    CHECK_REFUSES(
        world,
        CHECK(m3VoxelChunkShape_SetFill(world, chunkShape, 16, 0, 0, 100) == m3_errorInvalid,
              "out-of-range fill refuses"),
        "out-of-range fill refuses");

    // Fill is state (the hash moves) and never geometry (the
    // surface does not move by a single byte).
    static m3VoxelSurface before;
    memcpy(&before, SurfaceOf(world, chunkShape), sizeof(m3VoxelSurface));
    uint64_t hashBefore = m3World_Hash(world);
    CHECK_ACCEPTS(world,
                  CHECK(m3VoxelChunkShape_SetFill(world, chunkShape, 3, 1, 3, 77) == m3_success,
                        "the fill lands"),
                  "the fill lands");
    CHECK(m3World_Hash(world) != hashBefore, "fill is state: the hash moves");
    CHECK(memcmp(&before, SurfaceOf(world, chunkShape), offsetof(m3VoxelSurface, bvh)) == 0,
          "fill is not geometry: the surface is untouched");

    // And it rides the snapshot like every other bit of state.
    int64_t snapBytes = SnapshotBytes(world);
    uint8_t* snap = (uint8_t*)malloc((size_t)snapBytes);
    CHECK(Snapshot(world, snap, snapBytes) == snapBytes, "the fill snapshot writes");
    uint64_t at77 = m3World_Hash(world);
    CHECK_ACCEPTS(world,
                  CHECK(m3VoxelChunkShape_SetFill(world, chunkShape, 3, 1, 3, 200) == m3_success,
                        "the second fill lands"),
                  "the second fill lands");
    CHECK(Restore(world, snap, snapBytes), "the fill rollback lands");
    CHECK(m3World_Hash(world) == at77, "fill rides the rollback delta");
    free(snap);
    m3DestroyWorld(world);
}

// The way out of the ground goes through a mound, which the chunk holds as
// a box of its own: the face between the two is no ground.
static void TestRecoveryThroughAMound(void)
{
    m3World* world = SmallWorld();
    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &gd);
    m3ShapeDef sd = m3DefaultShapeDef();
    static uint8_t voxels[M3_VOXEL_COUNT];
    FillSlab(voxels, 4);
    for (int32_t y = 4; y < 6; ++y)
    {
        for (int32_t z = 4; z < 13; ++z)
        {
            for (int32_t x = 4; x < 13; ++x)
            {
                voxels[x + M3_VOXEL_DIM * (y + M3_VOXEL_DIM * z)] = 1;
            }
        }
    }
    (void)NewVoxelChunkShape(world, ground, &sd, voxels, NULL, 1.0f);
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){8.5, 3.5, 8.5};
    m3BodyId ball = NewBody(world, &bd);
    m3Sphere sphere = {{0.0f, 0.0f, 0.0f}, 0.4f};
    NewSphereShape(world, ball, &sd, &sphere);
    for (int32_t i = 0; i < 600; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    double y = m3Body_GetPosition(world, ball).y;
    CHECK(y > 6.3 && y < 6.5, "a ball buried under a mound comes out on top");
    m3DestroyWorld(world);
}

static void TestEmbeddedRecovery(void)
{
    // Gap 7: a ball born INSIDE a solid voxel block walks out
    // through the nearest exposed face with bounded speed, then
    // rests on the surface. Never a launch, never a NaN, twins.
    uint64_t hashes[2];
    for (int32_t run = 0; run < 2; ++run)
    {
        m3World* world = SmallWorld();
        m3BodyDef gd = m3DefaultBodyDef();
        m3BodyId ground = NewBody(world, &gd);
        m3ShapeDef sd = m3DefaultShapeDef();
        static uint8_t voxels[M3_VOXEL_COUNT];
        FillSlab(voxels, 6); // a solid slab, top face at y = 6
        m3ShapeId block = NewVoxelChunkShape(world, ground, &sd, voxels, NULL, 1.0f);
        CHECK(m3Shape_IsValid(world, block), "the solid block creates");

        m3BodyDef bd = m3DefaultBodyDef();
        bd.type = m3_dynamicBody;
        bd.position = (m3Pos3){8.5, 4.5, 8.5}; // buried: nearest exit is up
        m3BodyId ball = NewBody(world, &bd);
        m3Sphere sphere = {{0.0f, 0.0f, 0.0f}, 0.4f};
        NewSphereShape(world, ball, &sd, &sphere);

        float maxSpeed = 0.0f;
        for (int32_t i = 0; i < 600; ++i)
        {
            (void)m3World_Step(world, 1.0f / 60.0f, 4);
            m3Vec3 v = m3Body_GetLinearVelocity(world, ball);
            float speed2 = v.x * v.x + v.y * v.y + v.z * v.z;
            if (speed2 > maxSpeed)
            {
                maxSpeed = speed2;
            }
        }
        m3Pos3 p = m3Body_GetPosition(world, ball);
        CHECK(p.y > 6.3 && p.y < 6.5, "the buried ball surfaces and rests on top");
        CHECK(maxSpeed < 100.0f, "the recovery speed stays bounded (no launch)");
        // PointInside finds the ball's own sphere (a center is
        // always inside its own shape); the assertion is that the
        // CHUNK no longer contains it.
        CHECK(m3World_TestPoint(world, p, m3DefaultQueryFilter()).index1 != block.index1,
              "the rest position is outside the solid block");
        hashes[run] = m3World_Hash(world);
        m3DestroyWorld(world);
    }
    CHECK(hashes[0] == hashes[1], "the embedded recovery is bit-deterministic");
}

static void TestNegativeAndEdgeCoordinates(void)
{
    // Chunks live at strongly negative world positions; edits touch
    // the extreme voxels; the weld triggers on exact negative
    // deltas; rays arrive from the negative side.
    m3World* world = SmallWorld();
    m3ShapeDef sd = m3DefaultShapeDef();
    static uint8_t voxels[M3_VOXEL_COUNT];
    memset(voxels, 0, sizeof(voxels));
    for (int32_t z = 0; z < M3_VOXEL_DIM; ++z)
    {
        for (int32_t x = 0; x < M3_VOXEL_DIM; ++x)
        {
            voxels[x + M3_VOXEL_DIM * (0 + M3_VOXEL_DIM * z)] = 1;
        }
    }
    m3BodyDef gd = m3DefaultBodyDef();
    gd.position = (m3Pos3){-32.0, -16.0, -32.0};
    m3BodyId groundA = NewBody(world, &gd);
    m3ShapeId chunkA = NewVoxelChunkShape(world, groundA, &sd, voxels, NULL, 1.0f);
    gd.position = (m3Pos3){-16.0, -16.0, -32.0}; // exactly +16: welds
    m3BodyId groundB = NewBody(world, &gd);
    m3ShapeId chunkB = NewVoxelChunkShape(world, groundB, &sd, voxels, NULL, 1.0f);
    CHECK(m3Shape_IsValid(world, chunkA) && m3Shape_IsValid(world, chunkB),
          "negative chunks create");
    CHECK(SurfaceOf(world, chunkA)->boxCover[0][1] != 0, "the weld holds at negative coordinates");

    // Edits on the extreme voxels of a negative-position chunk.
    CHECK_ACCEPTS(world,
                  CHECK(m3VoxelChunkShape_ClearVoxel(world, chunkA, 0, 0, 0) == m3_success,
                        "the corner voxel clears"),
                  "the corner voxel clears");
    CHECK_ACCEPTS(world,
                  CHECK(m3VoxelChunkShape_SetVoxel(world, chunkA, 0, 0, 0, 3) == m3_success,
                        "the corner voxel refills"),
                  "the corner voxel refills");
    CHECK_ACCEPTS(world,
                  CHECK(m3VoxelChunkShape_ClearVoxel(world, chunkA, 15, 0, 15) == m3_success,
                        "the far corner clears"),
                  "the far corner clears");
    CHECK_ACCEPTS(world,
                  CHECK(m3VoxelChunkShape_SetVoxel(world, chunkA, 15, 0, 15, 4) == m3_success,
                        "the far corner refills"),
                  "the far corner refills");

    // A ball dropped at negative coordinates rests on the floor at
    // the analytic height (-16 + 1 + radius).
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){-24.0, -13.0, -24.0};
    m3BodyId ball = NewBody(world, &bd);
    m3Sphere sphere = {{0.0f, 0.0f, 0.0f}, 0.4f};
    NewSphereShape(world, ball, &sd, &sphere);
    for (int32_t i = 0; i < 180; ++i)
    {
        (void)m3World_Step(world, 1.0f / 60.0f, 4);
    }
    m3Pos3 p = m3Body_GetPosition(world, ball);
    CHECK(p.y > -14.65 && p.y < -14.55, "the ball rests at the negative analytic height");

    // A ray from deeper negative space finds the floor (aimed away
    // from the resting ball, which would otherwise catch it first).
    m3CastHit hit = {0};
    bool found = m3World_CastRayClosest(world, (m3Pos3){-28.0, -5.0, -28.0},
                                        (m3Vec3){0.0f, -20.0f, 0.0f}, m3DefaultQueryFilter(), &hit);
    CHECK(found && hit.shapeId.index1 == chunkA.index1, "the negative-side ray lands");
    CHECK(hit.fraction > 0.49f && hit.fraction < 0.51f, "the negative-side fraction is analytic");
    m3DestroyWorld(world);
}

static void TestAnchorConventionPinned(void)
{
    // The documented contract: voxels with no path to the chunk's
    // base layer survive creation and fragment on the FIRST
    // clearing edit anywhere in the chunk. Floating platforms
    // belong at their own chunk's base.
    m3World* world = SmallWorld();
    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &gd);
    m3ShapeDef sd = m3DefaultShapeDef();
    static uint8_t voxels[M3_VOXEL_COUNT];
    memset(voxels, 0, sizeof(voxels));
    // A floating 2x1x2 platform at y = 7 and one grounded stud.
    voxels[0] = 1; // (0, 0, 0): anchored
    for (int32_t z = 4; z <= 5; ++z)
    {
        for (int32_t x = 4; x <= 5; ++x)
        {
            voxels[x + M3_VOXEL_DIM * (7 + M3_VOXEL_DIM * z)] = 1;
        }
    }
    m3ShapeId chunkShape = NewVoxelChunkShape(world, ground, &sd, voxels, NULL, 1.0f);
    CHECK(m3Shape_IsValid(world, chunkShape), "the floating platform survives creation");
    m3World* wp = world;
    const m3VoxelChunkData* chunk =
        &wp->voxels.voxelData[wp->shapes.shapeVoxelIndex[chunkShape.index1 - 1]];
    CHECK(chunk->filledCount == 5, "all five voxels stand before any edit");

    // Clearing an EMPTY voxel is a no-op: no occupancy change, no
    // sweep (pinned as contract; the wake pass still runs).
    CHECK_ACCEPTS(world,
                  CHECK(m3VoxelChunkShape_ClearVoxel(world, chunkShape, 15, 15, 15) == m3_success,
                        "an empty clear is a quiet no-op"),
                  "an empty clear is a quiet no-op");
    int32_t count = m3World_GetFragmentEvents(world).fragmentCount;
    CHECK(count == 0, "a no-op clear does not sweep");
    CHECK(chunk->filledCount == 5, "a no-op clear moves nothing");

    // The first occupancy-changing clear sweeps the whole grid:
    // one platform voxel goes directly, the three others fragment.
    CHECK_ACCEPTS(world,
                  CHECK(m3VoxelChunkShape_ClearVoxel(world, chunkShape, 4, 7, 4) == m3_success,
                        "the platform corner clears"),
                  "the platform corner clears");
    const m3FragmentEvent* events = m3World_GetFragmentEvents(world).fragmentEvents;
    count = m3World_GetFragmentEvents(world).fragmentCount;
    CHECK(count == 1, "the rest of the unanchored platform fragments");
    CHECK(events[0].voxelCount == 3, "the island is the three remaining platform voxels");
    CHECK(chunk->filledCount == 1, "only the grounded stud remains");
    m3DestroyWorld(world);
}

static void TestJournalCompositionRefusal(void)
{
    // An edits-only journal replayed into a FRESH world names a
    // chunk that does not exist there: refused, atomically. The
    // supported composition is snapshot-seeded replay (the soak's
    // segment pattern), proven here in miniature.
    static uint8_t journal[65536];
    m3World* world = SmallWorld();
    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &gd);
    m3ShapeDef sd = m3DefaultShapeDef();
    static uint8_t voxels[M3_VOXEL_COUNT];
    memset(voxels, 0, sizeof(voxels));
    for (int32_t x = 0; x < 4; ++x)
    {
        voxels[x] = 1;
    }
    m3ShapeId chunkShape = NewVoxelChunkShape(world, ground, &sd, voxels, NULL, 1.0f);

    int64_t snapBytes = SnapshotBytes(world);
    uint8_t* snap = (uint8_t*)malloc((size_t)snapBytes);
    CHECK(Snapshot(world, snap, snapBytes) == snapBytes, "the seed snapshot writes");

    CHECK(StartJournal(world, journal, (int32_t)sizeof(journal)), "the journal arms");
    CHECK_ACCEPTS(world,
                  CHECK(m3VoxelChunkShape_ClearVoxel(world, chunkShape, 0, 0, 0) == m3_success,
                        "the journaled edit lands"),
                  "the journaled edit lands");
    (void)m3World_Step(world, 1.0f / 60.0f, 4);
    int64_t bytes = StopJournal(world);
    CHECK(bytes > 0, "the edits-only session records");
    uint64_t liveHash = m3World_Hash(world);

    m3World* fresh = SmallWorld();
    uint64_t freshHash = m3World_Hash(fresh);
    CHECK(!ReplayJournal(fresh, journal, bytes),
          "an edits-only journal refuses a world without its chunk");
    CHECK(m3World_Hash(fresh) == freshHash, "the refusal is atomic");
    CHECK(Restore(fresh, snap, snapBytes), "the seed restores");
    CHECK(ReplayJournal(fresh, journal, bytes), "the seeded replay lands");
    CHECK(m3World_Hash(fresh) == liveHash, "seed plus journal equals the live world");
    m3DestroyWorld(fresh);
    free(snap);
    m3DestroyWorld(world);
}

static void TestVoxelPoolSweep(void)
{
    // Fill, refuse, recycle, stale: the pool contract. The
    // generation-retirement rule itself is pool-generic and is
    // proven by churn on the same m3IdPool code in test_core;
    // re-churning 65535 generations of full chunk builds
    // would buy no new proof at real sanitizer cost.
    m3World* world = SmallWorld();
    m3ShapeDef sd = m3DefaultShapeDef();
    static uint8_t voxels[M3_VOXEL_COUNT];
    memset(voxels, 1, sizeof(voxels));
    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId a = NewBody(world, &gd);
    gd.position = (m3Pos3){40.0, 0.0, 0.0};
    m3BodyId b = NewBody(world, &gd);
    gd.position = (m3Pos3){80.0, 0.0, 0.0};
    m3BodyId c = NewBody(world, &gd);

    m3ShapeId one = NewVoxelChunkShape(world, a, &sd, voxels, NULL, 1.0f);
    m3ShapeId two = NewVoxelChunkShape(world, b, &sd, voxels, NULL, 1.0f);
    CHECK(m3Shape_IsValid(world, one) && m3Shape_IsValid(world, two), "the pool fills");
    CHECK(!m3Shape_IsValid(world, NewVoxelChunkShape(world, c, &sd, voxels, NULL, 1.0f)),
          "the third chunk refuses past capacity");
    DestroyBody(world, b); // cascades the chunk, frees the slot
    m3ShapeId three = NewVoxelChunkShape(world, c, &sd, voxels, NULL, 1.0f);
    CHECK(m3Shape_IsValid(world, three), "the freed slot recycles");
    CHECK(!m3Shape_IsValid(world, two), "the destroyed chunk id is stale");
    CHECK_REFUSES(world,
                  CHECK(m3VoxelChunkShape_ClearVoxel(world, two, 0, 0, 0) == m3_errorStale,
                        "a stale chunk refuses edits"),
                  "a stale chunk refuses edits");
    (void)m3World_Step(world, 1.0f / 60.0f, 4);
    CHECK(m3World_Hash(world) != 0, "the sweep leaves a healthy world");
    m3DestroyWorld(world);
}

static void TestFractureStorms(void)
{
    // Storm one: clearing the anchor layer strands EVERYTHING above
    // as one island (3840 voxels, recipe fits).
    m3World* world = SmallWorld();
    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &gd);
    m3ShapeDef sd = m3DefaultShapeDef();
    static uint8_t voxels[M3_VOXEL_COUNT];
    memset(voxels, 1, sizeof(voxels)); // a full chunk
    m3ShapeId full = NewVoxelChunkShape(world, ground, &sd, voxels, NULL, 1.0f);
    int32_t lo[3] = {0, 0, 0};
    int32_t hi[3] = {15, 0, 15};
    int32_t cleared = 0;
    CHECK(m3VoxelChunkShape_ClearBox(world, full, lo, hi, &cleared) == m3_success && cleared == 256,
          "the anchor layer clears");
    const m3FragmentEvent* events = m3World_GetFragmentEvents(world).fragmentEvents;
    int32_t count = m3World_GetFragmentEvents(world).fragmentCount;
    CHECK(count == 1, "everything above the anchor is one island");
    CHECK(events[0].voxelCount == 4096 - 256, "the island is the whole upper block");
    CHECK(events[0].recipeStart >= 0, "a 3840-voxel recipe still fits the buffer");
    m3World* wp = world;
    CHECK(wp->voxels.voxelData[wp->shapes.shapeVoxelIndex[full.index1 - 1]].filledCount == 0,
          "the storm empties the grid");
    CHECK(m3World_GetFragmentEvents(world).fragmentsDropped == 0, "storm one drops nothing");
    m3DestroyWorld(world);

    // Storm two: 448 isolated floating studs in one chunk; the
    // sweep after one clear must remove ALL of them, emit the
    // event-capacity's worth, and count the dropped rest loudly.
    m3World* world2 = SmallWorld();
    m3BodyId ground2 = NewBody(world2, &gd);
    memset(voxels, 0, sizeof(voxels));
    voxels[0] = 1; // the anchored stud that receives the edit
    int32_t studs = 0;
    for (int32_t z = 0; z < M3_VOXEL_DIM; z += 2)
    {
        for (int32_t y = 2; y < M3_VOXEL_DIM; y += 2)
        {
            for (int32_t x = 0; x < M3_VOXEL_DIM; x += 2)
            {
                voxels[x + M3_VOXEL_DIM * (y + M3_VOXEL_DIM * z)] = 1;
                studs += 1;
            }
        }
    }
    CHECK(studs == 448, "the storm grid holds 448 isolated studs");
    m3ShapeId cloud = NewVoxelChunkShape(world2, ground2, &sd, voxels, NULL, 1.0f);
    CHECK_ACCEPTS(world2,
                  CHECK(m3VoxelChunkShape_ClearVoxel(world2, cloud, 0, 0, 0) == m3_success,
                        "the trigger clear lands"),
                  "the trigger clear lands");
    count = 0;
    events = m3World_GetFragmentEvents(world2).fragmentEvents;
    count = m3World_GetFragmentEvents(world2).fragmentCount;
    CHECK(count == M3_FRAGMENT_EVENT_CAP, "events fill to the cap");
    CHECK(m3World_GetFragmentEvents(world2).fragmentsDropped == 448 - M3_FRAGMENT_EVENT_CAP,
          "the surplus is counted loudly");
    m3World* wp2 = world2;
    CHECK(wp2->voxels.voxelData[wp2->shapes.shapeVoxelIndex[cloud.index1 - 1]].filledCount == 0,
          "EVERY stud left the grid: the removal never truncates");
    CHECK(events[0].voxelCount == 1 && events[0].lowerBound[1] == 2,
          "the first event is the lowest canonical seed");
    m3DestroyWorld(world2);
}

static uint64_t Refused(const m3World* world)
{
    return m3World_GetCounters(world).voxelEditsRefused;
}

static uint64_t Dropped(const m3World* world)
{
    return m3World_GetCounters(world).voxelCarvesDropped;
}

static const m3VoxelChunkData* ChunkOf(const m3World* world, m3ShapeId shape)
{
    return &world->voxels.voxelData[world->shapes.shapeVoxelIndex[shape.index1 - 1]];
}

// An edit whose surface would merge into more boxes than a slot's tree
// holds is refused whole: the grid, the hash and the journal stay as
// they were, no misuse is counted and voxelEditsRefused counts it. The
// world's box limit is lowered to the slab's one box to reach it.
static void TestBoxLimitRefusesEdits(void)
{
    static uint8_t journal[65536];
    static uint8_t voxels[M3_VOXEL_COUNT];
    m3World* world = SmallWorld();
    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &gd);
    m3ShapeDef sd = m3DefaultShapeDef();
    FillSlab(voxels, 1);
    m3ShapeId slab = NewVoxelChunkShape(world, ground, &sd, voxels, NULL, 1.0f);
    CHECK(SurfaceOf(world, slab)->boxCount == 1, "the slab is one box");
    m3BodyDef dd = m3DefaultBodyDef();
    dd.type = m3_dynamicBody;
    dd.position = (m3Pos3){10.0, 2.0, 7.5};
    m3BodyId ball = NewBody(world, &dd);
    m3Sphere sphere = {{0.0f, 0.0f, 0.0f}, 0.5f};
    NewSphereShape(world, ball, &sd, &sphere);
    int64_t seedBytes = SnapshotBytes(world);
    uint8_t* seed = (uint8_t*)malloc((size_t)seedBytes);
    CHECK(Snapshot(world, seed, seedBytes) == seedBytes, "the seed snapshot writes");

    world->voxels.voxelBoxLimit = 1; // a surface at the limit still fits
    static m3VoxelChunkData before;
    before = *ChunkOf(world, slab);
    uint64_t hash = m3World_Hash(world);
    CHECK(StartJournal(world, journal, (int32_t)sizeof(journal)), "the journal arms");
    CHECK_ACCEPTS(world,
                  CHECK(m3VoxelChunkShape_SetVoxel(world, slab, 6, 1, 6, 7) == m3_errorLimit,
                        "a set past the limit is m3_errorLimit"),
                  "a set past the limit counts no misuse");
    CHECK(Refused(world) == 1, "the refused set is counted");
    CHECK_ACCEPTS(world,
                  CHECK(m3VoxelChunkShape_ClearVoxel(world, slab, 5, 0, 5) == m3_errorLimit,
                        "a clear past the limit is m3_errorLimit"),
                  "a clear past the limit counts no misuse");
    CHECK(Refused(world) == 2, "the refused clear is counted");
    int32_t lo[3] = {8, 0, 8};
    int32_t hi[3] = {9, 0, 9};
    int32_t cleared = -1;
    CHECK_ACCEPTS(world,
                  CHECK(m3VoxelChunkShape_ClearBox(world, slab, lo, hi, &cleared) == m3_errorLimit,
                        "a box clear past the limit is m3_errorLimit"),
                  "a box clear past the limit counts no misuse");
    CHECK(cleared == 0, "and clears nothing");
    CHECK(Refused(world) == 3, "the refused box clear is counted");
    CHECK(memcmp(ChunkOf(world, slab), &before, sizeof(before)) == 0,
          "the refused edits leave the grid as it was");
    CHECK(m3World_Hash(world) == hash, "the refused edits leave the hash as it was");
    CHECK(SurfaceOf(world, slab)->boxCount == 1, "the surface is the slab's");

    // A payload change leaves the surface alone, so the limit never
    // refuses it.
    CHECK_ACCEPTS(world,
                  CHECK(m3VoxelChunkShape_SetVoxel(world, slab, 0, 0, 0, 9) == m3_success,
                        "a payload set lands at the limit"),
                  "a payload set lands at the limit");
    CHECK(Refused(world) == 3 && ChunkOf(world, slab)->payload[0] == 9,
          "the payload set lands uncounted");
    CHECK(Dropped(world) == 0, "no refused edit counts as a dropped carve");

    // The explosion skips the chunk's carve and keeps its impulses.
    m3ExplosionDef blast = m3DefaultExplosionDef();
    blast.position = (m3Pos3){10.0, 0.5, 7.5};
    blast.radius = 3.0f;
    blast.falloff = 0.0f;
    blast.impulsePerArea = 5.0f;
    blast.voxelCarve = 1.0f;
    before = *ChunkOf(world, slab);
    CHECK_ACCEPTS(world, m3World_Explode(world, &blast), "a refused carve counts no misuse");
    CHECK(Dropped(world) == 1, "the skipped carve counts as dropped");
    CHECK(Refused(world) == 3, "and not as a refused edit");
    CHECK(memcmp(ChunkOf(world, slab), &before, sizeof(before)) == 0,
          "the refused carve leaves the grid as it was");
    CHECK(m3Body_GetLinearVelocity(world, ball).y > 0.0f, "the blast still pushes the ball");
    int64_t bytes = StopJournal(world);

    // The journal holds the payload set and the blast, nothing refused:
    // replayed from the seed under the same limit, it lands the world.
    m3World* twin = SmallWorld();
    CHECK(Restore(twin, seed, seedBytes), "the seed restores");
    twin->voxels.voxelBoxLimit = 1;
    CHECK(ReplayJournal(twin, journal, bytes), "the journal of what landed replays");
    CHECK(m3World_Hash(twin) == m3World_Hash(world), "the replay equals the live world");
    m3DestroyWorld(twin);

    // A recorder with room landed an edit that a world at the limit
    // cannot: its replay refuses, atomically.
    world->voxels.voxelBoxLimit = M3_MAX_VOXEL_SURFACE_BOXES;
    CHECK(StartJournal(world, journal, (int32_t)sizeof(journal)), "the journal arms again");
    CHECK(m3VoxelChunkShape_SetVoxel(world, slab, 6, 1, 6, 7) == m3_success,
          "with room the set lands");
    bytes = StopJournal(world);
    CHECK(SurfaceOf(world, slab)->boxCount == 2, "with room the set lands as a second box");
    twin = SmallWorld();
    CHECK(Restore(twin, seed, seedBytes), "the seed restores again");
    twin->voxels.voxelBoxLimit = 1;
    hash = m3World_Hash(twin);
    CHECK(!ReplayJournal(twin, journal, bytes), "a replayed edit past the limit refuses");
    CHECK(m3World_Hash(twin) == hash, "the refused replay leaves the world as it was");

    // A snapshot whose chunk passes the limit is not one this world
    // could have taken.
    int64_t size = SnapshotBytes(world);
    uint8_t* snap = (uint8_t*)malloc((size_t)size);
    CHECK(Snapshot(world, snap, size) == size, "the two-box world snapshots");
    CHECK(m3World_Restore(twin, snap, size) == m3_errorFormat,
          "a snapshot chunk past the limit is refused");
    CHECK(m3World_Hash(twin) == hash, "the refused restore leaves the world as it was");

    // And a chunk create past it is refused for capacity.
    m3BodyDef g2 = m3DefaultBodyDef();
    g2.position = (m3Pos3){40.0, 0.0, 0.0};
    m3BodyId ground2 = NewBody(twin, &g2);
    memset(voxels, 0, sizeof(voxels));
    voxels[0] = 1;
    voxels[M3_VOXEL_COUNT - 1] = 1;
    uint64_t misuse = m3World_GetCounters(twin).misuseCount;
    m3ShapeId two = m3_nullShapeId;
    CHECK(m3CreateVoxelChunkShape(twin, ground2, &sd, voxels, NULL, 1.0f, &two) == m3_errorCapacity,
          "a chunk past the limit is refused for capacity");
    CHECK(m3World_GetCounters(twin).misuseCount == misuse, "the refused create counts no misuse");
    voxels[M3_VOXEL_COUNT - 1] = 0;
    CHECK(m3Shape_IsValid(twin, NewVoxelChunkShape(twin, ground2, &sd, voxels, NULL, 1.0f)),
          "a chunk at the limit creates");
    free(snap);
    free(seed);
    m3DestroyWorld(twin);
    m3DestroyWorld(world);
}

// The checkerboard is the greedy merge's worst case: every voxel its own
// box, 2048 of them, filling the slot's tree exactly. One slot, so a
// sanitizer sees any write past the slot's reserved tree.
static void TestCheckerboardFillsTheTree(void)
{
    static uint8_t voxels[M3_VOXEL_COUNT];
    for (int32_t z = 0; z < M3_VOXEL_DIM; ++z)
    {
        for (int32_t y = 0; y < M3_VOXEL_DIM; ++y)
        {
            for (int32_t x = 0; x < M3_VOXEL_DIM; ++x)
            {
                voxels[x + M3_VOXEL_DIM * (y + M3_VOXEL_DIM * z)] = (uint8_t)((x + y + z + 1) & 1);
            }
        }
    }
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 4;
    def.shapeCapacity = 4;
    def.voxelCapacity = 1;
    m3World* world = NewWorld(&def);
    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &gd);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3ShapeId board = NewVoxelChunkShape(world, ground, &sd, voxels, NULL, 1.0f);
    CHECK(m3Shape_IsValid(world, board), "the checkerboard creates");
    CHECK(SurfaceOf(world, board)->boxCount == M3_MAX_VOXEL_SURFACE_BOXES,
          "the checkerboard is the box limit exactly");

    // (0, 15, 0) is empty and (0, 14, 0) is filled: a ray down the
    // column stops on top of the second.
    m3CastHit hit = {0};
    bool found = m3World_CastRayClosest(world, (m3Pos3){0.5, 20.0, 0.5},
                                        (m3Vec3){0.0f, -10.0f, 0.0f}, m3DefaultQueryFilter(), &hit);
    CHECK(found && hit.shapeId.index1 == board.index1 && fabs(hit.point.y - 15.0) < 1.0e-4,
          "a ray strikes the top of the column's highest voxel");

    // A restore rebuilds the full surface into the same slot. No clear
    // here: past the base layer every voxel is its own island, so a
    // clear would fracture them all away.
    int64_t size = SnapshotBytes(world);
    uint8_t* snap = (uint8_t*)malloc((size_t)size);
    CHECK(Snapshot(world, snap, size) == size, "the checkerboard snapshots");
    uint64_t hash = m3World_Hash(world);
    CHECK(m3VoxelChunkShape_SetVoxel(world, board, 0, 15, 0, 1) == m3_success,
          "a set on the full tree is m3_success");
    CHECK(Refused(world) == 0 && SurfaceOf(world, board)->boxCount <= M3_MAX_VOXEL_SURFACE_BOXES,
          "a set on the full tree lands");
    found = m3World_CastRayClosest(world, (m3Pos3){0.5, 20.0, 0.5}, (m3Vec3){0.0f, -10.0f, 0.0f},
                                   m3DefaultQueryFilter(), &hit);
    CHECK(found && fabs(hit.point.y - 16.0) < 1.0e-4, "the rebuilt tree answers");
    CHECK(Restore(world, snap, size), "the checkerboard restores");
    CHECK(m3World_Hash(world) == hash &&
              SurfaceOf(world, board)->boxCount == M3_MAX_VOXEL_SURFACE_BOXES,
          "the restore rebuilds the full surface");
    free(snap);
    m3DestroyWorld(world);
}

// A box clear called back in from the world's own pre-solve callback is
// refused with m3_errorBusy and leaves the caller's count as it was: the
// call in progress may own it.
typedef struct BusyClear
{
    m3World* world;
    m3ShapeId chunk;
    int32_t calls;
    int32_t busy;
    int32_t kept;
} BusyClear;

static bool ClearFromPreSolve(m3ShapeId shapeA, m3ShapeId shapeB, m3Pos3 point, m3Vec3 normal,
                              void* context)
{
    (void)shapeA;
    (void)shapeB;
    (void)point;
    (void)normal;
    BusyClear* probe = (BusyClear*)context;
    probe->calls += 1;
    const int32_t lo[3] = {0, 0, 0};
    const int32_t hi[3] = {3, 0, 3};
    int32_t count = 7;
    probe->busy +=
        m3VoxelChunkShape_ClearBox(probe->world, probe->chunk, lo, hi, &count) == m3_errorBusy ? 1
                                                                                               : 0;
    probe->kept += count == 7 ? 1 : 0;
    return true;
}

static void TestClearBoxBusyKeepsCount(void)
{
    static uint8_t voxels[M3_VOXEL_COUNT];
    m3World* world = SmallWorld();
    m3BodyDef gd = m3DefaultBodyDef();
    m3BodyId ground = NewBody(world, &gd);
    m3ShapeDef sd = m3DefaultShapeDef();
    FillSlab(voxels, 1);
    m3ShapeId slab = NewVoxelChunkShape(world, ground, &sd, voxels, NULL, 1.0f);
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){1.5, 1.45, 1.5};
    m3ShapeDef presolve = m3DefaultShapeDef();
    presolve.enablePreSolveEvents = true;
    m3Sphere ball = {{0.0f, 0.0f, 0.0f}, 0.5f};
    NewSphereShape(world, NewBody(world, &bd), &presolve, &ball);
    BusyClear probe = {world, slab, 0, 0, 0};
    m3World_SetPreSolveCallback(world, ClearFromPreSolve, &probe);
    (void)m3World_Step(world, 1.0f / 60.0f, 4);
    CHECK(probe.calls > 0, "the pre-solve callback ran");
    CHECK(probe.busy == probe.calls, "every box clear it made is m3_errorBusy");
    CHECK(probe.kept == probe.calls, "and leaves the caller's count as it was");
    CHECK(ChunkOf(world, slab)->filledCount == 256, "and clears nothing");
    m3DestroyWorld(world);
}

int main(void)
{
    TestEscapeStopsAtWeldedBorder();
    TestGreedyMergeAnalytics();
    TestRestingOnVoxelFloor();
    TestSnapshotJournalAndDerivedRebuild();
    TestQueriesAgainstVoxels();
    TestVoxelRefusals();
    TestSnapshotRefusesInconsistentChunk();
    TestEditsCarveAndWake();
    TestAnEditWakesWhatItTouches();
    TestEditRefusalsAndEmptyEnd();
    TestClearBoxBusyKeepsCount();
    TestFractureBridge();
    TestFractureTwoIslands();
    TestSeamWeldingCoverage();
    TestOffsetChunkWakesAndFragments();
    TestWeldsFollowTheChunks();
    TestRelinkGivesAFullRebuild();
    TestFloorOverCavities();
    TestFloorEndsAtADeeperWall();
    TestMiddleBetweenTwoChunks();
    TestSensorCrossesABorder();
    TestThinFloorMeetsAThickOne();
    TestLargeBallsOverSmallCells();
    TestCrateStandsOnItsEdgeOverABorder();
    TestEdgeBesideAChunkThatLetsThrough();
    TestGroundEndsAtAnOpenChunk();
    TestOpenChunkIsAsNone();
    TestDoorForEachTeam();
    TestWideBallOverAChunkThatLetsThrough();
    TestBuriedBodiesComeOut();
    TestPitWhereFourChunksMeet();
    TestPlankLeansOverTheEnd();
    TestCutPillarWakesWhatItHeld();
    TestSlabRestsOnManyColumns();
    TestCrateOnSmallPlate();
    TestSlabBesideWallIsHeldAtBothEnds();
    TestRollingAcrossSeams();
    TestVoxelMeetsHeightfield();
    TestBulletVsVoxelWall();
    TestShapeCastsAgainstVoxels();
    TestFillWeightsFragments();
    TestSetFillContracts();
    TestEmbeddedRecovery();
    TestRecoveryThroughAMound();
    TestNegativeAndEdgeCoordinates();
    TestAnchorConventionPinned();
    TestJournalCompositionRefusal();
    TestVoxelPoolSweep();
    TestFractureStorms();
    TestFragmentEventPaddingIsZeroed();
    TestBoxLimitRefusesEdits();
    TestCheckerboardFillsTheTree();
    if (s_failures == 0)
    {
        printf("test_voxel: all green\n");
        return 0;
    }
    printf("test_voxel: %d failure(s)\n", s_failures);
    return 1;
}
