// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Still pairs: once both bodies of a pair have sat still at one pose
// through two narrowphase passes and every point of its manifold has
// carried, the pair keeps its manifold instead of rebuilding it
// (src/narrowphase.c), and builds with assertions check every kept
// manifold against a rebuild. Two piles of one history step side by
// side, the second forced to rebuild every pair, and must reach the same
// bits through every change that reaches a still body or its pairs: a
// part's density moving the center, a sphere's radius, a shape added to
// the static floor, a static mesh repainted, a floor shape added into a
// sleeping box, two touching sleeping boxes let collide (a new pair of
// two still bodies that no change to either announces), the floor moved,
// a new joint, another gravity, and a push. And a contact that comes and goes
// while the pairs stay the same is reported in the step it does.

#include "helpers.h"
#include "test_harness.h"
#include "world_internal.h"

#include <stdio.h>
#include <string.h>

typedef struct Pile
{
    m3World* world;
    m3BodyId floor;
    m3BodyId dumbbell;
    m3ShapeId bell;   // one of the dumbbell's two boxes
    m3ShapeId pebble; // a sphere
    m3BodyId tower;   // a box at the bottom of a tower
    m3ShapeId deck;   // a static mesh, painted in two groups, a box on it
    m3ShapeId shy;    // one of two touching boxes kept apart by their group
} Pile;

static m3WorldDef PileDef(void)
{
    m3WorldDef def = m3DefaultWorldDef();
    def.bodyCapacity = 64;
    def.shapeCapacity = 64;
    return def;
}

static m3BodyId Dynamic(m3World* world, double x, double y, double z)
{
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){x, y, z};
    return NewBody(world, &bd);
}

// Paints the deck's two triangles with groups of different friction, in
// the given order.
static void PaintDeck(m3World* world, m3ShapeId deck, int32_t order)
{
    const m3MeshSurfaceMaterial groups[2] = {{0.2f, 0.0f, 0.0f, {0.0f, 0.0f, 0.0f}},
                                             {0.9f, 0.0f, 0.0f, {0.0f, 0.0f, 0.0f}}};
    const uint8_t paint[2] = {(uint8_t)order, (uint8_t)(1 - order)};
    m3MeshShape_SetMaterials(world, deck, groups, 2, paint);
}

static Pile BuildPile(void)
{
    m3WorldDef def = PileDef();
    Pile p;
    p.world = NewWorld(&def);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3BodyDef fd = m3DefaultBodyDef();
    fd.position = (m3Pos3){0.0, -1.0, 0.0};
    p.floor = NewBody(p.world, &fd);
    (void)NewBoxShape(p.world, p.floor, &sd, (m3Vec3){20.0f, 1.0f, 20.0f});
    for (int32_t t = 0; t < 4; ++t)
    {
        for (int32_t level = 0; level < 3; ++level)
        {
            m3BodyId box = Dynamic(p.world, -4.0 + 2.5 * (double)t, 0.5 + 1.0 * (double)level, 0.0);
            (void)NewBoxShape(p.world, box, &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
            if (t == 0 && level == 0)
            {
                p.tower = box;
            }
        }
    }
    for (int32_t k = 0; k < 4; ++k)
    {
        m3BodyId ball = Dynamic(p.world, -4.0 + 2.5 * (double)k, 0.4, 3.0);
        m3Sphere sphere = {{0.0f, 0.0f, 0.0f}, 0.4f};
        m3ShapeId shape = NewSphereShape(p.world, ball, &sd, &sphere);
        if (k == 0)
        {
            p.pebble = shape;
        }
        m3BodyId rod = Dynamic(p.world, -4.0 + 2.5 * (double)k, 0.3, -3.0);
        m3Capsule capsule = {{-0.5f, 0.0f, 0.0f}, {0.5f, 0.0f, 0.0f}, 0.3f};
        (void)NewCapsuleShape(p.world, rod, &sd, &capsule);
    }
    // Two boxes off the body's origin: a density change moves the center,
    // and with it every anchor of the body's manifolds.
    p.dumbbell = Dynamic(p.world, 0.0, 0.5, 6.0);
    sd.localPosition = (m3Vec3){-0.8f, 0.0f, 0.0f};
    p.bell = NewBoxShape(p.world, p.dumbbell, &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
    sd.localPosition = (m3Vec3){0.8f, 0.0f, 0.0f};
    (void)NewBoxShape(p.world, p.dumbbell, &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
    // A static deck one meter up, its two triangles painted apart, and a
    // box across both.
    sd.localPosition = (m3Vec3){0.0f, 0.0f, 0.0f};
    m3BodyDef dd = m3DefaultBodyDef();
    dd.position = (m3Pos3){8.0, 1.0, 8.0};
    m3BodyId deck = NewBody(p.world, &dd);
    const m3Vec3 corners[4] = {
        {-2.0f, 0.0f, -2.0f}, {2.0f, 0.0f, -2.0f}, {2.0f, 0.0f, 2.0f}, {-2.0f, 0.0f, 2.0f}};
    const uint16_t triangles[6] = {0, 2, 1, 0, 3, 2};
    p.deck = NewMeshShape(p.world, deck, &sd, corners, 4, triangles, 2);
    PaintDeck(p.world, p.deck, 0);
    m3BodyId crate = Dynamic(p.world, 8.0, 1.5, 8.0);
    (void)NewBoxShape(p.world, crate, &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
    // Two boxes side by side in one negative group, which never collide.
    sd.groupIndex = -1;
    m3BodyId left = Dynamic(p.world, 12.0, 0.5, -6.0);
    p.shy = NewBoxShape(p.world, left, &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
    m3BodyId right = Dynamic(p.world, 13.0, 0.5, -6.0);
    (void)NewBoxShape(p.world, right, &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
    return p;
}

static void Step(m3World* world, int32_t steps)
{
    for (int32_t i = 0; i < steps; ++i)
    {
        CHECK(m3World_Step(world, 1.0f / 60.0f, 4) == m3_success, "the world steps");
    }
}

// Whether every live body has sat still through two passes.
static bool AllStill(const m3World* world)
{
    for (int32_t b = 0; b < world->bodies.bodyPool.maxIndex; ++b)
    {
        if (world->bodies.bodyPool.alive[b] != 0 && world->bodies.stillPasses[b] < 2)
        {
            return false;
        }
    }
    return true;
}

// Keeps every body of a world short of two still passes, so that its
// next pass rebuilds every pair: the bits a kept pair must match.
static void Forget(m3World* world)
{
    for (int32_t b = 0; b < world->bodies.bodyPool.maxIndex; ++b)
    {
        world->bodies.stillPasses[b] = 0;
    }
}

// Steps two worlds of one history, the second rebuilding every pair.
static void StepBoth(m3World* kept, m3World* rebuilt, int32_t steps)
{
    for (int32_t i = 0; i < steps; ++i)
    {
        Step(kept, 1);
        Forget(rebuilt);
        Step(rebuilt, 1);
    }
}

// The same change in the pile that keeps its manifolds and in the one
// that rebuilds them, then the same steps.
typedef void Change(m3World* world, const Pile* pile);

static void HeavierBell(m3World* world, const Pile* pile)
{
    CHECK(m3Shape_SetDensity(world, pile->bell, 3.0f) == m3_success, "the bell is heavier");
}

static void SmallerPebble(m3World* world, const Pile* pile)
{
    m3Sphere sphere = {{0.0f, 0.0f, 0.0f}, 0.3f};
    CHECK(m3Shape_SetSphere(world, pile->pebble, &sphere) == m3_success, "the pebble shrinks");
}

static void RepaintDeck(m3World* world, const Pile* pile)
{
    PaintDeck(world, pile->deck, 1);
}

static void FloorPressesTower(m3World* world, const Pile* pile)
{
    // A shape added to the floor into the side of a sleeping box: a new
    // pair between two still bodies, built fresh, whose points have not
    // carried yet.
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.localPosition = (m3Vec3){-4.0f, 1.5f, 0.75f};
    (void)NewBoxShape(world, pile->floor, &sd, (m3Vec3){0.3f, 0.3f, 0.3f});
}

static void JoinShy(m3World* world, const Pile* pile)
{
    // The two sleeping boxes may now collide: a new pair of two still
    // bodies, which no change to either body's shapes or pose announces.
    CHECK(m3Shape_SetFilter(world, pile->shy, 1ull, ~0ull, 0) == m3_success, "the filter opens");
}

static void LowerFloor(m3World* world, const Pile* pile)
{
    m3Body_SetTransform(world, pile->floor, (m3Pos3){0.0, -1.001, 0.0},
                        (m3Quat){0.0f, 0.0f, 0.0f, 1.0f});
}

static void FloorGrows(m3World* world, const Pile* pile)
{
    // A shape added to the static floor wakes nothing, and rebuilds the
    // floor's mass data.
    m3ShapeDef sd = m3DefaultShapeDef();
    sd.localPosition = (m3Vec3){15.0f, 1.5f, 15.0f};
    (void)NewBoxShape(world, pile->floor, &sd, (m3Vec3){0.5f, 0.5f, 0.5f});
}

static void PushTower(m3World* world, const Pile* pile)
{
    m3Body_ApplyLinearImpulse(world, pile->tower, (m3Vec3){3.0f, 0.0f, 0.0f});
}

static void TurnGravity(m3World* world, const Pile* pile)
{
    (void)pile;
    m3World_SetGravity(world, (m3Vec3){1.0f, -9.0f, 0.0f});
}

static void JoinTowerToDumbbell(m3World* world, const Pile* pile)
{
    m3SphericalJointDef jd = m3DefaultSphericalJointDef();
    jd.bodyIdA = pile->tower;
    jd.bodyIdB = pile->dumbbell;
    jd.localAnchorB =
        m3Body_GetLocalPoint(world, pile->dumbbell, m3Body_GetPosition(world, pile->tower));
    (void)NewSphericalJoint(world, &jd);
}

static void TestStillPairsKeepTheirBits(void)
{
    Pile kept = BuildPile();
    Pile rebuilt = BuildPile();
    int32_t settled = 0;
    while (m3World_GetCounters(kept.world).awakeCount > 0 && settled < 3000)
    {
        StepBoth(kept.world, rebuilt.world, 1);
        ++settled;
    }
    CHECK(m3World_GetCounters(kept.world).awakeCount == 0, "the pile falls asleep");
    StepBoth(kept.world, rebuilt.world, 3);
    CHECK(AllStill(kept.world), "every body has sat still through two passes: pairs are kept");
    CHECK(m3World_Hash(kept.world) == m3World_Hash(rebuilt.world),
          "a settled pile keeps the bits of one that rebuilds every pair");

    static const struct
    {
        Change* change;
        const char* name;
    } changes[] = {
        {HeavierBell, "a part's density moves the center of a still body"},
        {SmallerPebble, "a still sphere's radius changes"},
        {FloorGrows, "a shape is added to the static floor"},
        {RepaintDeck, "a static mesh under a sleeping box is repainted"},
        {FloorPressesTower, "a floor shape is added into a sleeping box"},
        {JoinShy, "two touching sleeping boxes start to collide"},
        {LowerFloor, "the static floor moves"},
        {JoinTowerToDumbbell, "a new joint ties two still bodies"},
        {TurnGravity, "gravity turns"},
        {PushTower, "a push wakes a tower"},
    };
    for (size_t c = 0; c < sizeof(changes) / sizeof(changes[0]); ++c)
    {
        StepBoth(kept.world, rebuilt.world, 4);
        changes[c].change(kept.world, &kept);
        changes[c].change(rebuilt.world, &rebuilt);
        StepBoth(kept.world, rebuilt.world, 30);
        if (m3World_Hash(kept.world) != m3World_Hash(rebuilt.world))
        {
            printf("  parted after: %s\n", changes[c].name);
        }
        CHECK(m3World_Hash(kept.world) == m3World_Hash(rebuilt.world),
              "kept and rebuilt manifolds reach the same bits");
    }
    m3DestroyWorld(rebuilt.world);
    m3DestroyWorld(kept.world);
}

// Whether a body has a contact with a point.
static bool Touches(const m3World* world, int32_t body)
{
    const m3Contacts* contacts = &world->contacts;
    const int32_t* bodies = world->shapes.shapeBody;
    for (int32_t k = 0; k < contacts->pairCount; ++k)
    {
        uint64_t key = contacts->pairKeys[k];
        if ((bodies[key >> 32] == body || bodies[key & 0xFFFFFFFFu] == body) &&
            contacts->manifolds[k].pointCount > 0)
        {
            return true;
        }
    }
    return false;
}

// A ball goes up and down over the floor beside the sleeping pile, a little too
// little to leave the pair list and a little too much to keep its contact. The
// list stays the same for long, so that the manifolds stay in their places, and
// each step still reports what began and what ended.
static void TestContactsTurnInAStillList(void)
{
    Pile pile = BuildPile();
    m3World* world = pile.world;
    while (m3World_GetCounters(world).awakeCount > 0 && world->stepCount < 3000)
    {
        Step(world, 1);
    }
    m3BodyDef bd = m3DefaultBodyDef();
    bd.type = m3_dynamicBody;
    bd.position = (m3Pos3){-15.0, 0.515, 0.0};
    bd.gravityScale = 0.0f;
    m3BodyId ball = NewBody(world, &bd);
    m3ShapeDef sd = m3DefaultShapeDef();
    m3Sphere sphere = {{0.0f, 0.0f, 0.0f}, 0.5f};
    NewSphereShape(world, ball, &sd, &sphere);
    int32_t begun = 0;
    int32_t ended = 0;
    int32_t sameList = 0;
    bool touched = false;
    bool told = true;
    for (int32_t i = 0; i < 80; ++i)
    {
        m3Body_SetLinearVelocity(world, ball, (m3Vec3){0.0f, i / 4 % 2 == 0 ? 0.12f : -0.12f, 0});
        const m3Contacts* contacts = &world->contacts;
        uint64_t before[256];
        int32_t count = contacts->pairCount;
        CHECK(count <= 256, "the pairs fit");
        memcpy(before, contacts->pairKeys, (size_t)count * sizeof(uint64_t));
        Step(world, 1);
        bool touches = Touches(world, (int32_t)ball.index1 - 1);
        m3ContactEvents events = m3World_GetContactEvents(world);
        int32_t begins = touches && !touched;
        int32_t ends = touched && !touches;
        told = told && events.beginCount == begins && events.endCount == ends;
        begun += events.beginCount;
        ended += events.endCount;
        sameList += count > 0 && contacts->pairCount == count &&
                    memcmp(contacts->pairKeys, before, (size_t)count * sizeof(uint64_t)) == 0;
        touched = touches;
    }
    CHECK(told, "every step reports the contacts that began and ended in it, and no other");
    CHECK(begun >= 8 && ended >= 8, "the ball's contact comes and goes");
    CHECK(sameList >= 70, "while the pairs stay the same");
    CHECK(m3World_GetCounters(world).awakeCount == 1, "and the pile sleeps on");
    m3DestroyWorld(world);
}

int main(void)
{
    TestStillPairsKeepTheirBits();
    TestContactsTurnInAStillList();
    if (s_failures == 0)
    {
        printf("test_still_pairs: all checks passed\n");
    }
    return s_failures == 0 ? 0 : 1;
}
