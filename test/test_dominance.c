// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Contact dominance: in a contact between two dynamic bodies, the side with
// the higher dominance acts as if it were static toward the lower one. A
// heavy crate cannot push a dominant light one, and a dominant crate
// pushes another without losing speed, while equal dominance of any value
// steps as the default does. A def and its setter build the same body, a
// set that changes nothing records nothing, and rollback and replay carry
// a change. Replay takes only a value the setter can take.

#include "helpers.h"
#include "journal.h"
#include "state_prefix.h"
#include "test_harness.h"

#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum
{
    TAPE_BYTES = 1 << 16
};

typedef struct Pair
{
    m3World* world;
    m3BodyId mover; // starts at x = -2, moving toward +x
    m3BodyId still; // starts at rest at the origin
} Pair;

static m3World* QuietWorld(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.gravity = (m3Vec3){0.0f, 0.0f, 0.0f};
    return NewWorld(&def);
}

static m3BodyId Crate(m3World* world, double x, float density, int8_t dominance)
{
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){x, 0.0, 0.0};
    bd.dominance = dominance;
    m3BodyId body = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.density = density;
    (void)NewBoxShape(world, body, &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
    return body;
}

static Pair BuildPair(float moverDensity, int8_t moverRank, float stillDensity, int8_t stillRank)
{
    Pair p;
    p.world = QuietWorld();
    p.mover = Crate(p.world, -2.0, moverDensity, moverRank);
    p.still = Crate(p.world, 0.0, stillDensity, stillRank);
    m3Body_SetLinearVelocity(p.world, p.mover, (m3Vec3){4.0f, 0.0f, 0.0f});
    return p;
}

static void StepFor(m3World* world, int32_t steps)
{
    for (int32_t i = 0; i < steps; ++i)
    {
        CHECK(m3World_Step(world, 1.0f / 60.0f, 4) == m3_success, "the world steps");
    }
}

static void TestHigherSideIsNotPushed(void)
{
    // A heavy crate runs into a light one that outranks it.
    Pair p = BuildPair(50.0f, 0, 1.0f, 1);
    m3Pos3 before = m3Body_GetPosition(p.world, p.still);
    StepFor(p.world, 60);
    m3Pos3 after = m3Body_GetPosition(p.world, p.still);
    m3Vec3 v = m3Body_GetLinearVelocity(p.world, p.still);
    CHECK(memcmp(&before, &after, sizeof(before)) == 0 && v.x == 0.0f && v.y == 0.0f && v.z == 0.0f,
          "the dominant light crate is not pushed");
    CHECK(m3Body_GetLinearVelocity(p.world, p.mover).x < 1.0f, "the heavy one is stopped");
    m3DestroyWorld(p.world);

    // The same crates with equal dominance: the light one is pushed.
    Pair even = BuildPair(50.0f, 0, 1.0f, 0);
    StepFor(even.world, 60);
    CHECK(m3Body_GetPosition(even.world, even.still).x > 0.5, "without it the light crate moves");
    m3DestroyWorld(even.world);

    // A light dominant crate runs into a heavy one and keeps its speed.
    Pair ram = BuildPair(1.0f, 3, 50.0f, -2);
    StepFor(ram.world, 60);
    m3Vec3 rv = m3Body_GetLinearVelocity(ram.world, ram.mover);
    CHECK(rv.x == 4.0f && rv.y == 0.0f && rv.z == 0.0f,
          "the dominant crate pushes the heavy one without losing speed");
    CHECK(m3Body_GetPosition(ram.world, ram.still).x > 0.5, "and the heavy one is pushed");
    m3DestroyWorld(ram.world);
}

static void TestEqualDominanceIsTheDefault(void)
{
    Pair plain = BuildPair(2.0f, 0, 1.0f, 0);
    Pair ranked = BuildPair(2.0f, 5, 1.0f, 5);
    StepFor(plain.world, 60);
    StepFor(ranked.world, 60);
    m3Transform a[2] = {m3Body_GetTransform(plain.world, plain.mover),
                        m3Body_GetTransform(plain.world, plain.still)};
    m3Transform b[2] = {m3Body_GetTransform(ranked.world, ranked.mover),
                        m3Body_GetTransform(ranked.world, ranked.still)};
    CHECK(memcmp(a, b, sizeof(a)) == 0, "equal dominance of any value steps as the default");
    m3DestroyWorld(ranked.world);
    m3DestroyWorld(plain.world);
}

static void TestSetterAndReads(void)
{
    m3World* byDef = QuietWorld();
    m3World* bySetter = QuietWorld();
    m3BodyId a = Crate(byDef, 0.0, 1.0f, -7);
    m3BodyId b = Crate(bySetter, 0.0, 1.0f, 0);
    m3Body_SetDominance(bySetter, b, -7);
    CHECK(m3Body_GetDominance(byDef, a) == -7 && m3Body_GetDominance(bySetter, b) == -7,
          "the def and the setter give the same dominance");
    CHECK(m3World_Hash(byDef) == m3World_Hash(bySetter), "and the same world");
    uint64_t before = m3World_GetCounters(bySetter).misuseCount;
    m3BodyDef bd = m3DefaultBodyDef();
    m3BodyId gone = NewBody(bySetter, &bd);
    DestroyBody(bySetter, gone);
    m3Body_SetDominance(bySetter, gone, 1);
    CHECK(m3Body_GetDominance(bySetter, gone) == 0 &&
              m3World_GetCounters(bySetter).misuseCount == before + 2,
          "a stale id is refused and read as 0, each counting one misuse");
    m3Body_SetDominance(NULL, b, 1);
    CHECK(m3Body_GetDominance(NULL, b) == 0, "a null world reads 0");
    m3DestroyWorld(bySetter);
    m3DestroyWorld(byDef);
}

// The offset of the last record of an op on a tape, past its header.
static int32_t LastRecord(const uint8_t* tape, int64_t bytes, int32_t wanted)
{
    int32_t found = -1;
    for (int32_t at = M3_JOURNAL_HEADER_BYTES; at + 8 <= bytes;)
    {
        int32_t op;
        int32_t size;
        memcpy(&op, tape + at, sizeof(op));
        memcpy(&size, tape + at + 4, sizeof(size));
        found = op == wanted ? at + 8 : found;
        at += 8 + size;
    }
    return found;
}

// A change of dominance mid-run, recorded from the start and snapshotted
// before it: the tape replays onto the same hash, the snapshot continues
// as the original, and a set that changes nothing is not on the tape.
static void TestRollbackAndReplay(void)
{
    uint8_t* tape = (uint8_t*)malloc(TAPE_BYTES);
    m3World* world = QuietWorld();
    CHECK(tape != NULL && StartJournal(world, tape, TAPE_BYTES), "the journal starts");
    if (tape == NULL)
    {
        m3DestroyWorld(world);
        return;
    }
    m3BodyId mover = Crate(world, -2.0, 50.0f, 0);
    m3BodyId still = Crate(world, 0.0, 1.0f, 0);
    m3Body_SetLinearVelocity(world, mover, (m3Vec3){4.0f, 0.0f, 0.0f});
    m3Body_SetDominance(world, mover, 0);
    StepFor(world, 10);
    int64_t size = m3World_GetSnapshotSize(world);
    uint8_t* snap = (uint8_t*)malloc((size_t)size);
    CHECK(snap != NULL && Snapshot(world, snap, size) == size, "snapshot taken");
    m3Body_SetDominance(world, still, -4);
    StepFor(world, 40);
    int64_t bytes = StopJournal(world);
    uint64_t hash = m3World_Hash(world);
    m3World* again = QuietWorld();
    CHECK(ReplayJournal(again, tape, bytes) && m3World_Hash(again) == hash,
          "the tape replays onto the same hash");
    m3DestroyWorld(again);
    int32_t set = LastRecord(tape, bytes, (int32_t)m3_opSetDominance);
    int32_t count = 0;
    for (int32_t at = M3_JOURNAL_HEADER_BYTES; at + 8 <= bytes;)
    {
        int32_t op;
        int32_t sz;
        memcpy(&op, tape + at, sizeof(op));
        memcpy(&sz, tape + at + 4, sizeof(sz));
        count += op == (int32_t)m3_opSetDominance ? 1 : 0;
        at += 8 + sz;
    }
    CHECK(set >= 0 && count == 1, "only the set that changed the dominance is on the tape");
    if (set >= 0)
    {
        int32_t wide = 256;
        memcpy(tape + set + offsetof(m3OpBodyByte, value), &wide, sizeof(wide));
        m3World* refused = QuietWorld();
        CHECK(m3World_ReplayJournal(refused, tape, bytes) == m3_errorFormat,
              "a dominance past one byte is refused");
        m3DestroyWorld(refused);
    }
    if (snap != NULL)
    {
        CHECK(Restore(world, snap, size), "the snapshot restores");
        m3Body_SetDominance(world, still, -4);
        StepFor(world, 40);
        CHECK(m3World_Hash(world) == hash, "and continues as the original");
        free(snap);
    }
    free(tape);
    m3DestroyWorld(world);
}

int main(void)
{
    TestHigherSideIsNotPushed();
    TestEqualDominanceIsTheDefault();
    TestSetterAndReads();
    TestRollbackAndReplay();
    if (s_failures == 0)
    {
        printf("test_dominance: all checks passed\n");
    }
    return s_failures == 0 ? 0 : 1;
}
