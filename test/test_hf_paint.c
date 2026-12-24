// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// A height field's paint: a crate falls through a hole where it rests on
// a whole cell, and a sleeping crate wakes and falls when its cell
// becomes one; rays, sphere casts and overlaps pass a hole, a cast hit
// reports its cell's group, an icy cell lets a crate slide further than
// a grippy one, the setter refuses what it must, and rollback and replay
// run through painted terrain. Restore takes paint only in a form the
// setter leaves.

#include "helpers.h"
#include "state_prefix.h"
#include "test_harness.h"
#include "world_internal.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum
{
    SAMPLES = 5, // a flat 4 x 4 cell field over x and z in [0, 4]
    CELLS = (SAMPLES - 1) * (SAMPLES - 1),
    HOLE_CELL = 5, // cell (1, 1), around (1.5, 1.5)
    TAPE_BYTES = 1 << 16
};

typedef struct Terrain
{
    m3World* world;
    m3ShapeId field;
} Terrain;

static Terrain BuildTerrain(bool gravity)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.gravity = gravity ? def.gravity : (m3Vec3){0.0f, 0.0f, 0.0f};
    Terrain t;
    t.world = NewWorld(&def);
    static const float flat[SAMPLES * SAMPLES] = {0};
    m3BodyDef gd = m3DefaultBodyDef();
    m3ShapeDef sd = m3DefaultShapeDef();
    t.field =
        NewHeightFieldShape(t.world, NewBody(t.world, &gd), &sd, flat, SAMPLES, SAMPLES, 1.0f);
    return t;
}

static m3BodyId Crate(m3World* world, double x, double z)
{
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){x, 0.5, z};
    m3BodyId body = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    (void)NewBoxShape(world, body, &sd, (m3Vec3){0.3f, 0.3f, 0.3f});
    return body;
}

static void StepFor(m3World* world, int32_t steps)
{
    for (int32_t i = 0; i < steps; ++i)
    {
        CHECK(m3World_Step(world, 1.0f / 60.0f, 4) == m3_success, "the world steps");
    }
}

static void PaintHole(m3World* world, m3ShapeId field)
{
    uint8_t cells[CELLS] = {0};
    cells[HOLE_CELL] = M3_HEIGHTFIELD_HOLE;
    m3HeightFieldShape_SetMaterials(world, field, NULL, 0, cells);
}

static void TestHolesLetThingsThrough(void)
{
    Terrain whole = BuildTerrain(true);
    Terrain holed = BuildTerrain(true);
    PaintHole(holed.world, holed.field);
    m3BodyId a = Crate(whole.world, 1.5, 1.5);
    m3BodyId b = Crate(holed.world, 1.5, 1.5);
    StepFor(whole.world, 120);
    StepFor(holed.world, 120);
    double restY = m3Body_GetPosition(whole.world, a).y;
    double fallY = m3Body_GetPosition(holed.world, b).y;
    printf("  a crate rests at %.3f on the whole cell and falls to %.3f through the hole\n", restY,
           fallY);
    CHECK(restY > 0.25 && restY < 0.35, "a crate rests on a whole cell");
    CHECK(fallY < -1.0, "and falls through a hole");

    m3QueryFilter filter = m3DefaultQueryFilter();
    m3CastHit hit;
    CHECK(!m3World_CastRayClosest(holed.world, (m3Pos3){1.5, 5.0, 1.5}, (m3Vec3){0.0f, -6.0f, 0.0f},
                                  filter, &hit),
          "a ray down the hole meets nothing");
    CHECK(m3World_CastRayClosest(holed.world, (m3Pos3){2.5, 5.0, 2.5}, (m3Vec3){0.0f, -6.0f, 0.0f},
                                 filter, &hit),
          "a ray beside it meets the ground");
    CHECK(!m3World_CastSphereClosest(holed.world, (m3Pos3){1.5, 5.0, 1.5}, 0.2f,
                                     (m3Vec3){0.0f, -6.0f, 0.0f}, filter, &hit),
          "a small sphere cast passes the hole");
    m3ShapeId ids[4];
    CHECK(m3World_OverlapSphere(holed.world, (m3Pos3){1.5, 0.0, 1.5}, 0.1f, filter, ids, 4) == 0,
          "and a small sphere in it overlaps nothing");
    m3DestroyWorld(holed.world);
    m3DestroyWorld(whole.world);
}

// A crate asleep on a whole cell wakes when its cell becomes a hole, and
// falls through it: the paint wakes what rests on the field and drops
// the pair's kept contacts.
static void TestPaintWakesASleeper(void)
{
    Terrain t = BuildTerrain(true);
    m3BodyId crate = Crate(t.world, 1.5, 1.5);
    int32_t steps = 0;
    while (m3Body_IsAwake(t.world, crate) && steps < 600)
    {
        StepFor(t.world, 1);
        ++steps;
    }
    CHECK(!m3Body_IsAwake(t.world, crate), "the crate falls asleep on its cell");
    StepFor(t.world, 30); // its pair with the field is kept still by now
    PaintHole(t.world, t.field);
    CHECK(m3Body_IsAwake(t.world, crate), "painting its cell a hole wakes it");
    StepFor(t.world, 60);
    double y = m3Body_GetPosition(t.world, crate).y;
    printf("  a crate asleep after %d steps falls to %.3f once its cell is a hole\n", steps, y);
    CHECK(y < -1.0, "and it falls through");
    m3DestroyWorld(t.world);
}

// Ice on the cells with x below 2, grip on the rest.
static void PaintIceAndGrip(m3World* world, m3ShapeId field)
{
    const m3MeshSurfaceMaterial materials[2] = {{0.0f, 0.0f, 0.0f, {0.0f, 0.0f, 0.0f}},
                                                {1.0f, 0.0f, 0.0f, {0.0f, 0.0f, 0.0f}}};
    uint8_t cells[CELLS];
    for (int32_t c = 0; c < CELLS; ++c)
    {
        cells[c] = (uint8_t)((c % (SAMPLES - 1)) < 2 ? 0 : 1);
    }
    m3HeightFieldShape_SetMaterials(world, field, materials, 2, cells);
}

static void TestCellsWearTheirMaterials(void)
{
    Terrain t = BuildTerrain(true);
    PaintIceAndGrip(t.world, t.field);
    m3QueryFilter filter = m3DefaultQueryFilter();
    m3CastHit hit;
    CHECK(m3World_CastRayClosest(t.world, (m3Pos3){0.5, 5.0, 0.5}, (m3Vec3){0.0f, -6.0f, 0.0f},
                                 filter, &hit) &&
              hit.material == 0,
          "a ray on an icy cell reports group 0");
    CHECK(m3World_CastRayClosest(t.world, (m3Pos3){3.5, 5.0, 0.5}, (m3Vec3){0.0f, -6.0f, 0.0f},
                                 filter, &hit) &&
              hit.material == 1,
          "a ray on a grippy cell reports group 1");
    CHECK(m3World_CastSphereClosest(t.world, (m3Pos3){3.5, 5.0, 0.5}, 0.2f,
                                    (m3Vec3){0.0f, -6.0f, 0.0f}, filter, &hit) &&
              hit.material == 1,
          "and so does a sphere cast");
    m3BodyId icy = Crate(t.world, 0.5, 0.5);
    m3BodyId grippy = Crate(t.world, 2.5, 2.5);
    StepFor(t.world, 30);
    m3Body_SetLinearVelocity(t.world, icy, (m3Vec3){0.0f, 0.0f, 1.0f});
    m3Body_SetLinearVelocity(t.world, grippy, (m3Vec3){0.0f, 0.0f, 1.0f});
    m3Pos3 icy0 = m3Body_GetPosition(t.world, icy);
    m3Pos3 grippy0 = m3Body_GetPosition(t.world, grippy);
    StepFor(t.world, 60);
    double icySlide = m3Body_GetPosition(t.world, icy).z - icy0.z;
    double grippySlide = m3Body_GetPosition(t.world, grippy).z - grippy0.z;
    printf("  a shove slides a crate %.3f m on ice and %.3f m on grip\n", icySlide, grippySlide);
    CHECK(icySlide > 0.5 && grippySlide < 0.3,
          "an icy cell lets a crate slide, a grippy one holds");
    m3DestroyWorld(t.world);
}

static void TestSetterRefuses(void)
{
    Terrain t = BuildTerrain(false);
    PaintIceAndGrip(t.world, t.field);
    uint64_t before = m3World_GetCounters(t.world).misuseCount;
    const m3MeshSurfaceMaterial good[2] = {{0.5f, 0.0f, 0.0f, {0.0f, 0.0f, 0.0f}},
                                           {0.5f, 0.0f, 0.0f, {0.0f, 0.0f, 0.0f}}};
    const m3MeshSurfaceMaterial bad[2] = {{-0.5f, 0.0f, 0.0f, {0.0f, 0.0f, 0.0f}},
                                          {0.5f, 0.0f, 0.0f, {0.0f, 0.0f, 0.0f}}};
    uint8_t cells[CELLS] = {0};
    m3BodyDef bd = m3DefaultBodyDef();
    m3ShapeDef sd = m3DefaultShapeDef();
    m3ShapeId box = NewBoxShape(t.world, NewBody(t.world, &bd), &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
    m3HeightFieldShape_SetMaterials(t.world, box, good, 2, cells);     // not a height field
    m3HeightFieldShape_SetMaterials(t.world, t.field, good, 9, cells); // too many
    m3HeightFieldShape_SetMaterials(t.world, t.field, bad, 2, cells);  // a negative friction
    m3HeightFieldShape_SetMaterials(t.world, t.field, NULL, 2, cells); // no materials
    m3HeightFieldShape_SetMaterials(t.world, t.field, good, 2, NULL);  // no cells
    cells[3] = 2;
    m3HeightFieldShape_SetMaterials(t.world, t.field, good, 2, cells); // a group past the count
    cells[3] = 1;
    m3HeightFieldShape_SetMaterials(t.world, t.field, NULL, 0, cells); // a group with no materials
    m3HeightFieldShape_SetMaterials(t.world, m3_nullShapeId, good, 2, cells);
    m3QueryFilter filter = m3DefaultQueryFilter();
    m3CastHit hit;
    CHECK(m3World_GetCounters(t.world).misuseCount == before + 8 &&
              m3World_CastRayClosest(t.world, (m3Pos3){3.5, 5.0, 0.5}, (m3Vec3){0.0f, -6.0f, 0.0f},
                                     filter, &hit) &&
              hit.material == 1,
          "each refusal counts one misuse and leaves the paint as it was");
    m3HeightFieldShape_SetMaterials(NULL, t.field, good, 2, cells);
    m3DestroyWorld(t.world);
}

static void TestRollbackAndReplay(void)
{
    uint8_t* tape = (uint8_t*)malloc(TAPE_BYTES);
    m3WorldDef def = m3DefaultWorldDef();
    m3World* world = NewWorld(&def);
    CHECK(tape != NULL && StartJournal(world, tape, TAPE_BYTES), "the journal starts");
    if (tape == NULL)
    {
        m3DestroyWorld(world);
        return;
    }
    static const float flat[SAMPLES * SAMPLES] = {0};
    m3BodyDef gd = m3DefaultBodyDef();
    m3ShapeDef sd = m3DefaultShapeDef();
    m3ShapeId field =
        NewHeightFieldShape(world, NewBody(world, &gd), &sd, flat, SAMPLES, SAMPLES, 1.0f);
    PaintIceAndGrip(world, field);
    (void)Crate(world, 0.5, 0.5);
    (void)Crate(world, 1.5, 1.5);
    StepFor(world, 20);
    PaintHole(world, field); // the second crate falls
    StepFor(world, 10);
    int64_t size = m3World_GetSnapshotSize(world);
    uint8_t* snap = (uint8_t*)malloc((size_t)size);
    CHECK(snap != NULL && Snapshot(world, snap, size) == size, "snapshot taken");
    StepFor(world, 30);
    int64_t bytes = StopJournal(world);
    uint64_t hash = m3World_Hash(world);
    m3World* again = NewWorld(&def);
    CHECK(ReplayJournal(again, tape, bytes) && m3World_Hash(again) == hash,
          "the tape replays onto the same hash");
    m3DestroyWorld(again);
    if (snap != NULL)
    {
        CHECK(Restore(world, snap, size), "the snapshot restores");
        StepFor(world, 30);
        CHECK(m3World_Hash(world) == hash, "and continues as the original");
        free(snap);
    }
    free(tape);
    m3DestroyWorld(world);
}

// The height field's paint sits near the end of a snapshot: its count, its
// table and its cell bytes, then one empty height field record of 12
// bytes for every later shape slot and the table of further manifolds.
static void TestRestoreHoldsThePaint(void)
{
    Terrain t = BuildTerrain(false);
    PaintIceAndGrip(t.world, t.field);
    int64_t size = m3World_GetSnapshotSize(t.world);
    uint8_t* clean = (uint8_t*)malloc((size_t)size);
    uint8_t* edited = (uint8_t*)malloc((size_t)size);
    CHECK(clean != NULL && edited != NULL && Snapshot(t.world, clean, size) == size,
          "snapshot taken");
    int32_t slot = t.world->shapes.shapeHfIndex[t.field.index1 - 1];
    size_t after = 12 * (size_t)(t.world->shapes.shapeCapacity - slot - 1) + 4 +
                   (size_t)t.world->contacts.furtherCapacity * (8 + sizeof(m3Manifold));
    size_t cellsAt = (size_t)size - after - CELLS;
    size_t tableAt = cellsAt - sizeof(m3MeshSurfaceMaterial) * M3_MAX_MESH_MATERIALS;
    const struct
    {
        const char* name;
        size_t at;
        uint8_t value;
        bool refused;
    } cases[] = {
        {"a cell in the last group restores", cellsAt + 3, 1, false},
        {"a cell past the groups is refused", cellsAt + 3, 2, true},
        {"a hole restores", cellsAt + 3, M3_HEIGHTFIELD_HOLE, false},
        {"a table entry past the count is refused", tableAt + 2 * sizeof(m3MeshSurfaceMaterial), 1,
         true},
    };
    uint64_t hash = m3World_Hash(t.world);
    for (size_t c = 0; clean != NULL && edited != NULL && c < sizeof(cases) / sizeof(cases[0]); ++c)
    {
        memcpy(edited, clean, (size_t)size);
        edited[cases[c].at] = cases[c].value;
        m3Result result = m3World_Restore(t.world, edited, size);
        CHECK(result == (cases[c].refused ? m3_errorFormat : m3_success), cases[c].name);
        CHECK(Restore(t.world, clean, size) && m3World_Hash(t.world) == hash,
              "the clean snapshot restores the world");
    }
    free(edited);
    free(clean);
    m3DestroyWorld(t.world);
}

int main(void)
{
    TestHolesLetThingsThrough();
    TestPaintWakesASleeper();
    TestCellsWearTheirMaterials();
    TestSetterRefuses();
    TestRollbackAndReplay();
    TestRestoreHoldsThePaint();
    if (s_failures == 0)
    {
        printf("test_hf_paint: all checks passed\n");
    }
    return s_failures == 0 ? 0 : 1;
}
